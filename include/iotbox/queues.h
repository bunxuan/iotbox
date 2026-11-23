// queues.h — 并发底座：统一队列契约 IQueue + 两种实现(热路径无锁环 / 冷路径块数组)
//
// 冷热分层选型原则(见架构文档"队列不搬大对象 + 冷热分层")：
//   * 热/定频/定长(帧句柄、检测任务、检测结果) -> SpscRing：真无锁、cache 友好、零分配；
//   * 冷/可突发/量小(信令事件、指令、落盘写)   -> BlockArrayQueue：动态伸缩、削峰、背压。
// 二者实现同一个 IQueue<T>，由 ILink/RuntimeManager 按 UnitProfile 选择。
// 结论：换实现 = 换一份数据(profile)，上层业务代码零改动。
//
// 5 条团队硬规约在此文件的体现：
//   #1 队列不搬大对象     —— 这里只搬 FrameHandle/Task 等小值，大帧在 L3 帧池；
//   #2 块大小取 2 的幂     —— SpscRing 用 static_assert 强制 CAP 为 2 的幂；
//   #3 生产者/消费者各占 cache 线 —— head_/tail_ 及每个 Slot 都 alignas(64)；
//   #4 水位替代无限增长     —— watermark() + BlockArrayQueue.maxBlocks_ 封顶；
//   #5 背压策略显式枚举     —— DropPolicy 由构造传入，不写死。
#ifndef IOTBOX_QUEUES_H
#define IOTBOX_QUEUES_H

#include <atomic>
#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstddef>
#include <list>
#include <memory>
#include <mutex>
#include <thread>
#include <chrono>
#include <vector>
#include <functional>

#include "iotbox/common.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  统一队列契约：所有实现都提供"非阻塞推 / 带超时弹 / 水位 / 并发模式"四件事。
// ————————————————————————————————————————————————
template <class T>
class IQueue {
public:
    virtual ~IQueue() = default;
    virtual bool        tryPush(T&& v)                  = 0;  // 满时按 DropPolicy 处理并返回是否成功
    virtual bool        waitPop(T& out, int timeoutMs)  = 0;  // 空则最多等 timeoutMs；超时返回 false
    virtual std::size_t watermark() const               = 0;  // 当前滞留元素数，供动态调参/告警
    virtual QueueMode   mode() const                    = 0;  // SPSC / MPMC，供装配期校验选路合法性
    // S-2: 资源回收钩子。队列在背压下静默丢弃某元素时, 用它归还该元素隐含持有的资源(如帧槽)。
    //   默认空实现: SpscRing 满即返回 false 由生产者负责, 不会静默丢, 故无需覆盖; 仅 BlockArrayQueue 触发。
    virtual void        setDiscardHook(std::function<void(T&)>) {}
};

// 队列句柄：统一以接口指针(shared_ptr)持有，便于在 DirectLink/QueueLink 间共享与热替换。
template <class T>
using QueueHandle = std::shared_ptr<IQueue<T>>;

// ============================================================
//  热路径：Disruptor 式"2 的幂 + 每槽序号"的无锁单生产者单消费者环
//
//  内存序最小必修(acquire/release + happens-before)：
//    写侧：先 s.data = v(普通写)，再 s.seq.store(t+1, release)
//          —— release 保证：任何读者只要 acquire 到 seq==t+1，就一定看得见 data。
//    读侧：s.seq.load(acquire)==h+1 命中后，才去读 s.data
//          —— 与写侧 release 配对，建立 happens-before，杜绝读到"序号新但数据旧"。
//    head_/tail_ 用 relaxed 足够：它们的跨线程可见性由每槽 seq 的 release/acquire 保证。
//
//  为什么每槽带独立 seq：这样 head/tail 即使短暂不一致，也能靠 seq 判定槽位是否可安全读写，
//  避免经典"环形缓冲头尾指针竞争"要引入额外 CAS。
// ============================================================
template <class T, std::size_t CAP>
class SpscRing final : public IQueue<T> {
    static_assert((CAP & (CAP - 1)) == 0, "CAP 必须是 2 的幂(硬规约#2)");
    static constexpr std::size_t MASK = CAP - 1;   // 取模用位掩码，替代昂贵的 % 运算
    static constexpr int SPIN = 64;                // G-4: 自旋窗口(次), 超过转退避睡眠

    // 每个槽独占至少一条 cache 线(alignas 64)，生产写尾、消费写头不会互相伪共享(硬规约#3)
    struct alignas(64) Slot {
        std::atomic<std::size_t> seq{0};   // 该槽的"就绪序号"，是同步的唯一锚点
        T data{};                          // 槽内数据(只放小值/句柄，遵守硬规约#1)
    };

public:
    SpscRing() {
        // 初始化：第 i 个槽的 seq=i，表示"可写序号等于其下标"，与 head/tail 从 0 起一致
        for (std::size_t i = 0; i < CAP; ++i)
            slots_[i].seq.store(i, std::memory_order_relaxed);
    }

    QueueMode mode() const override { return QueueMode::SPSC; }

    // 仅允许"单生产者线程"调用，故 tail_ 无竞争，用 relaxed 即可
    bool tryPush(T&& v) override {
        const std::size_t t = tail_.load(std::memory_order_relaxed);            // 本地镜像尾
        if (t - head_.load(std::memory_order_acquire) >= CAP)                   // 环满
            return false;                                                       // 交上层按 DropPolicy 处理
        Slot& s = slots_[t & MASK];
        s.data = std::move(v);                              // 先写数据 ...
        s.seq.store(t + 1, std::memory_order_release);      // ... 再 release 序号(数据随之可见)
        tail_.store(t + 1, std::memory_order_relaxed);      // 推进尾
        return true;
    }

    // 仅允许"单消费者线程"调用
    bool waitPop(T& out, int timeoutMs) override {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeoutMs);
        // G-4: 退避策略。前 SPIN 次纯自旋+yield 抢低延迟(帧到达即取), 超过则转短睡,
        // 避免在 SCHED_FIFO 实时优先级下持续忙等把小核 A55 功耗/温度拉满、饿死低优先级线程。
        int spin = 0;
        for (;;) {
            const std::size_t h = head_.load(std::memory_order_relaxed);        // 本地镜像头
            Slot& s = slots_[h & MASK];
            if (s.seq.load(std::memory_order_acquire) == h + 1) {   // acquire: 命中即保证 data 可见
                out = std::move(s.data);
                s.seq.store(h + CAP, std::memory_order_release);    // 标记"下一圈可写"，交还生产者
                head_.store(h + 1, std::memory_order_relaxed);      // 推进头
                return true;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) return false;                     // 超时空返回
            if (++spin <= SPIN) {
                std::this_thread::yield();                         // 有界自旋窗口: 低延迟
            } else {
                // 进入退避睡眠: 每轮最多睡 min(剩余时间, 1ms), 让出核给同 Lane 其它单元
                auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
                std::this_thread::sleep_for(std::min<std::chrono::milliseconds>(remain, std::chrono::milliseconds(1)));
            }
        }
    }

    std::size_t watermark() const override {
        // S-1(arm64 修正): 无锁近似水位, 但必须防"无符号下溢"。
        //   tail/head 用独立 relaxed load, 弱序下可能读到 head 新、tail 旧 -> tail-head 回绕成 ~2^64,
        //   一旦作为伸缩/告警输入会假性暴冲。先取 tail 再取 head 并做有符号钳制: 结果为负视作 0。
        const std::size_t t = tail_.load(std::memory_order_relaxed);
        const std::size_t h = head_.load(std::memory_order_relaxed);
        return (t >= h) ? (t - h) : 0u;                            // 钳制: 瞬时不一致时给保守下界 0
    }

private:
    alignas(64) std::atomic<std::size_t> head_{0};   // 消费位(独占 cache 线)
    alignas(64) std::atomic<std::size_t> tail_{0};   // 生产位(独占 cache 线)
    Slot slots_[CAP];                                 // 环本体，编译定长，零堆分配
};

// ============================================================
//  冷路径：块数组队列(BlockArray)
//  结构 = 若干"定长块"组成的双向链：尾块满 -> 动态申请新块；头块取空 -> 立即归还。
//  负载高自动扩(多挂几块)、低自动缩(还掉空块)，永不做"整体 realloc 拷贝"，
//  从而在"信令/指令/落盘"这类偶发突发下把内存抖动降到最低。
//
//  正确性优先：本实现用 mutex+condvar，可安全 MPMC。
//  若热路径确需无锁 MPMC，请改用成熟库(moodycamel/folly/boost::lockfree/DPDK rte_ring)，
//  对照见架构文档"读库对照"一节——先手写一遍这里，再读那些库才知道它们在解决什么。
// ============================================================
template <class T>
class BlockArrayQueue final : public IQueue<T> {
    // 块：一段预 reserve 的定长区，避免块内 vector 频繁 realloc
    struct Block {
        std::vector<T> items;
        explicit Block(std::size_t cap) { items.reserve(cap); }
    };

public:
    // blockSize: 每块容量(建议 2 的幂)；maxBlocks: 块数封顶(0=不封顶, 不推荐)；
    // drop: 达封顶时的背压策略；mode: 对外声明的并发模式(默认 MPMC)。
    explicit BlockArrayQueue(std::uint32_t blockSize = 1024,
                             std::uint32_t maxBlocks = 0,
                             DropPolicy drop = DropPolicy::BLOCK,
                             QueueMode m = QueueMode::MPMC)
        : blockSize_(blockSize ? blockSize : 1u),
          maxBlocks_(maxBlocks), drop_(drop), mode_(m) {}

    QueueMode mode() const override { return mode_; }

    // S-2: 注册"被丢弃元素回收回调"。队列丢弃一个元素时(背压/拒绝)会调用它, 让上层有机会
    //   归还该元素隐含的资源(典型: 帧任务携带 FrameHandle, 丢任务须 pool.release 否则池漏空)。
    //   约定: 在启动消费者线程之前设置, 运行期只读, 故不加锁。
    void setDiscardHook(std::function<void(T&)> f) override { onDiscard_ = std::move(f); }

    bool tryPush(T&& v) override {
        std::lock_guard<std::mutex> g(m_);
        if (atCapLocked()) {                                       // 到达块数封顶(硬规约#4)
            if (drop_ == DropPolicy::DISCARD_OLDEST) {
                dropOneOldestLocked();                             // 丢"最旧的一个"(逐元素, 触发回收钩子)
            } else if (drop_ == DropPolicy::DISCARD_NEWEST) {
                if (onDiscard_) onDiscard_(v);                     // 新来者被拒 -> 也要回收它隐含的资源
                return false;                                      // 丢新来者
            }
            // BLOCK：无锁 try 语义下仍返回 false，由带等待的 push 路径或上层处理背压
            if (drop_ == DropPolicy::BLOCK) return false;
        }
        if (blocks_.empty() || blocks_.back()->items.size() >= blockSize_)   // 尾块已满/无块
            blocks_.push_back(std::make_unique<Block>(blockSize_));          // 动态申请尾块
        blocks_.back()->items.emplace_back(std::move(v));                    // 就地构造入队
        ++size_;
        cv_.notify_one();                                                      // 唤醒一个等待的消费者
        return true;
    }

    bool waitPop(T& out, int timeoutMs) override {
        std::unique_lock<std::mutex> lk(m_);
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                          [&] { return size_ > 0; }))                          // 谓词防虚假唤醒
            return false;                                                      // 超时空返回
        out = std::move(blocks_.front()->items[headPos_++]);                   // 从头块顺序取
        --size_;
        if (headPos_ >= blocks_.front()->items.size()) {                       // 头块耗尽
            blocks_.pop_front();                                               // 归还头块(自动缩容)
            headPos_ = 0;                                                      // 消费位回到新头块起点
        }
        return true;
    }

    std::size_t watermark() const override {
        std::lock_guard<std::mutex> g(m_);
        return size_;                                                          // 精确长度(有锁, 冷路径可接受)
    }

private:
    bool atCapLocked() const { return maxBlocks_ && blocks_.size() >= maxBlocks_; }
    // 精确丢弃"最旧的一个元素": 触发回收钩子 -> 前进头游标 -> 头块空则整块归还; size 恰好 -1。
    //   (旧实现 pop 整块却只 --size_, 水位记账错位; 帧语义下也必须逐帧丢, 不能成块丢。)
    void dropOneOldestLocked() {
        if (blocks_.empty()) return;
        T& victim = blocks_.front()->items[headPos_];
        if (onDiscard_) onDiscard_(victim);                    // 先回收该元素隐含资源(如 release 帧)
        ++headPos_;
        if (headPos_ >= blocks_.front()->items.size()) {       // 该头块已消费完
            blocks_.pop_front();
            headPos_ = 0;
        }
        if (size_ > 0) --size_;                                // 精确扣减一
    }

    mutable std::mutex m_;                    // 保护以下所有非原子字段
    std::condition_variable cv_;              // 消费者等待/生产者唤醒
    std::list<std::unique_ptr<Block>> blocks_;// 块数组(链)：头缩尾扩, O(1) 增删块
    std::uint32_t blockSize_;                 // 每块容量
    std::uint32_t maxBlocks_;                 // 块数封顶(0=不封顶)
    DropPolicy    drop_;                      // 封顶时的背压策略
    QueueMode     mode_;                      // 对外声明的并发模式
    std::size_t   size_    = 0;               // 当前元素总数(水位来源)
    std::size_t   headPos_ = 0;               // 头块内的消费游标
    std::function<void(T&)> onDiscard_;       // S-2: 元素被丢弃时的资源回收钩子(默认空)
};

} // namespace iotbox

#endif // IOTBOX_QUEUES_H
