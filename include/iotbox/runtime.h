// runtime.h — 统一运行时：无锁快照 + ILink(直通/队列双模, 直通带看门狗降级)
//            + IWorkerUnit(单线程 actor, 预留线程池) + Lane(线程通道) + RuntimeManager(总闸)
//
// 并发模型（本框架的灵魂）：
//   "单元 = 单线程 actor，单元之间只经 ILink 传数据，绝不共享可变状态。"
//     同 Lane(同一线程) 的相邻单元 -> DirectLink：直通函数调用，零入队/零唤醒；
//     跨 Lane / 多线程单元 / 落盘   -> QueueLink：块数组或环形缓冲，保隔离与背压。
//   两者对上层业务同形——都是 link->submit(item)，业务代码不关心底下是直通还是队列。
//
// DirectLink 的看门狗(承接《交互下钻设计.md》第二节)：
//   DirectLink 在生产者线程栈上同步调用 handler，故只能"止损未来"，不能"救回当下"。
//   热路径只做两件事：RAII Guard 记录本次耗时 + 写一个 inSince 心跳时间戳；
//   判定与降级放到 RuntimeManager 的低频 tick 里做(p99 判慢、时间戳判卡、Schmitt 迟滞防抖)。
//   一旦降级，后续 submit 改走预建的 fallback 队列，恢复隔离；满足回切条件再原子换回直通。
#ifndef IOTBOX_RUNTIME_H
#define IOTBOX_RUNTIME_H

#include <atomic>
#include <array>
#include <deque>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <functional>

#include "iotbox/common.h"
#include "iotbox/queues.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  无锁快照：状态是"最新值"不是"消息"——不进队列、不加读锁，用 seqlock。
//  适用：设备状态/指标这类"只要最新、允许极小概率读到旧值"的多读单写场景。
// ————————————————————————————————————————————————
struct MetricsSnapshot { std::int64_t v0 = 0, v1 = 0, v2 = 0; };   // 三个泛化指标槽(温度/转速/电流...)
struct DeviceStatus {
    DeviceState     state   = DeviceState::UNKNOWN;   // 设备在线态
    std::int64_t    ts      = 0;                       // 最近发布时间戳
    std::uint32_t   version = 0;                       // 单调版本, 供读方判新旧
    MetricsSnapshot metrics;                           // 附带指标
};

// seqlock：单写者发布、任意读者取一致快照，读者永不阻塞写者，写者从不等读者。
//   ★ aarch64 弱内存序(G-2)：写侧靠"奇数标记 -> release 栅栏 -> 数据 -> release 偶数"三点定序,
//     读侧靠"acquire 读 seq -> 拷数据 -> acquire 栅栏 -> 再读 seq 比对"发现撕裂重试。
//     说明：非原子的 data_ 并发读写在纯 C++ 模型下仍是"良性 data race(seqlock 通例)";
//     撕裂读必被 seq 复核丢弃。生产若字段能压进单个 64 位, 建议改为一个 std::atomic<uint64_t> 打包快照,
//     或把 payload 各量以 relaxed atomic 存取, 彻底消除形式竞态。
class DeviceStatusCache final {
public:
    // 单写者(该设备轮询线程)发布。seq 为奇=正在写、偶=可安全读。
    void publish(const DeviceStatus& s) {
        const std::uint32_t v = seq_.load(std::memory_order_relaxed);
        seq_.store(v + 1, std::memory_order_relaxed);                 // 进入写：置奇数
        std::atomic_thread_fence(std::memory_order_release);          // 奇数标记先于数据改动全局可见
        data_ = s;
        data_.version = v + 2;
        seq_.store(v + 2, std::memory_order_release);                 // 退出写：置偶数(release 保证上面的数据先于偶数可见)
    }
    // 多读者：拷贝快照前后各读一次 seq，两次相等才认为无撕裂；写中(奇数)重试, 且重试有界防活锁。
    DeviceStatus snapshot() const {
        DeviceStatus d;
        for (int guard = 0; guard < MAX_RETRY; ++guard) {
            const std::uint32_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 & 1u) { std::this_thread::yield(); continue; }      // 写进行中 -> 让位重试
            d = data_;                                                 // 取一份数据(可能被写者打断, 靠下步校验)
            std::atomic_thread_fence(std::memory_order_acquire);       // 数据拷贝必须先于第二次 seq 读
            const std::uint32_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) return d;                                    // 两次 seq 相同 => 期间无写 => 快照一致
        }
        // 极端高频写者下超过重试上限: 返回最后一份 best-effort 拷贝(状态类数据容忍一次旧值)。
        return d;
    }
private:
    static constexpr int MAX_RETRY = 64;                               // 有界重试上限(防读者活锁)
    DeviceStatus data_;                                  // 被保护的数据(非原子, 靠 seq 协议保证一致读)
    std::atomic<std::uint32_t> seq_{0};                  // 序列号
};

class RuntimeManager;   // 前置声明, 破除与 IWorkerUnit/DirectLink 的相互引用

// 看门狗注册表：DirectLink 构造时把自身看门狗登记进来, 由 RuntimeManager 统一低频 tick。
class IWatchdog {
public:
    virtual ~IWatchdog() = default;
    virtual void tick(std::uint64_t nowMs) = 0;          // 由监控线程周期调用
    virtual bool degraded() const = 0;                   // 当前是否处于降级(走队列)状态
};
class IWatchdogRegistry {
public:
    virtual ~IWatchdogRegistry() = default;
    virtual void add(IWatchdog* w) = 0;
};

// ————————————————————————————————————————————————
//  DirectLink 看门狗（A3 测慢+卡 / B3 Schmitt 迟滞 / C3 原子标志选路）
//  热路径成本：一次时钟 + 一次原子 store(进), 一次时钟 + 一次环写入(出)。极轻。
// ————————————————————————————————————————————————
class DirectLinkWatchdog final : public IWatchdog {
public:
    struct Config {
        double   thetaHi  = 40.0;   // 降级线(p99, ms)：约 = 该阶段预算 x2
        double   thetaLo  = 16.0;   // 回切线(p99, ms)：约 = 预算 x0.8, 必须 < thetaHi(留滞回带)
        int      K        = 5;      // 连续 K 次超 thetaHi 才降级(防单点噪声)
        std::uint64_t dwellMs = 1000;   // 降级后至少观察 dwell 才允许回切(防 flapping)
        std::uint64_t hardMs  = 80;     // 单次调用超过此值判"卡死"(约 帧周期 x2)
    };

    // 注: 不用 `Config c = {}` 默认实参 —— GCC 下聚合体的 {} 无法隐式转换成参数类型,
    //     改为无参构造转委托。语义相同, 且两个构造都能被 `DirectLinkWatchdog wd;` 选中。
    DirectLinkWatchdog() : DirectLinkWatchdog(Config{}) {}
    explicit DirectLinkWatchdog(Config c) : cfg_(c) {
        // G-6: 样本环用原子槽数组, 生产者线程只写、监控线程只读, 每槽原子 => 无撕裂(值可轻微滞后, p99 可容忍)。
        ring_ = std::make_unique<std::atomic<std::uint64_t>[]>(WIN);
        for (std::size_t i = 0; i < WIN; ++i) ring_[i].store(0, std::memory_order_relaxed);
    }

    // RAII Guard：进出各一次, 覆盖一次 handler 调用。
    struct Guard {
        DirectLinkWatchdog* w;
        std::uint64_t t0;
        explicit Guard(DirectLinkWatchdog* x) : w(x) {
            t0 = w->nowMs();
            w->inSince_.store(t0, std::memory_order_relaxed);   // 进入: 记心跳
        }
        ~Guard() {
            std::uint64_t now = w->nowMs();
            w->push(now - t0);                                  // 记录本次耗时进环
            w->inSince_.store(0, std::memory_order_relaxed);    // 退出: 清心跳
        }
    };
    Guard scope() { return Guard{this}; }

    // 由监控线程低频调用：判卡(p99 之外的绝对超时) -> 判慢 -> 迟滞回切
    void tick(std::uint64_t nowMs) override {
        const std::uint64_t in = inSince_.load(std::memory_order_relaxed);
        if (in != 0 && nowMs - in > cfg_.hardMs) { degrade(nowMs); return; }  // 卡死: 立即止损后续
        const double p = percentile99();                                       // 取窗口 p99
        if (!degraded_.load(std::memory_order_relaxed)) {
            if (p > cfg_.thetaHi) { if (++overRun_ >= cfg_.K) degrade(nowMs); }
            else overRun_ = 0;                                                 // 未超阈则清零连击计数
        } else {
            if (p < cfg_.thetaLo && nowMs - lastAct_ >= cfg_.dwellMs) restore(nowMs);
        }
    }
    bool degraded() const override { return degraded_.load(std::memory_order_relaxed); }
    void setConfig(const Config& c) { cfg_ = c; }         // 只换阈值/窗口, 不重建对象(含原子不可拷贝)

    // 由 RuntimeManager 在降级发生时回调外部动作(如重建/换链), 这里用标准 function 解耦
    std::function<void()> onDegrade;
    std::function<void()> onRestore;

private:
    void degrade(std::uint64_t t) {
        bool exp = false;
        if (degraded_.compare_exchange_strong(exp, true)) { lastAct_ = t; overRun_ = 0; if (onDegrade) onDegrade(); }
    }
    void restore(std::uint64_t t) {
        bool exp = true;
        if (degraded_.compare_exchange_strong(exp, false)) { lastAct_ = t; if (onRestore) onRestore(); }
    }
    void push(std::uint64_t ms) {                     // 生产者线程: 无锁写入定长环(覆盖最旧), 供 tick 统计
        const std::uint64_t p = pos_.load(std::memory_order_relaxed);
        ring_[p % WIN].store(ms, std::memory_order_relaxed);
        pos_.fetch_add(1, std::memory_order_relaxed);
    }
    double percentile99() {                            // 冷路径(仅 tick): 拷贝窗口排序取 p99
        const std::uint64_t p = pos_.load(std::memory_order_relaxed);
        const std::size_t n = (static_cast<std::size_t>(p) < WIN) ? static_cast<std::size_t>(p) : WIN;
        if (n == 0) return 0.0;
        std::array<std::uint64_t, WIN> tmp{};          // 栈上定长缓冲: 监控线程不触堆
        for (std::size_t i = 0; i < n; ++i)
            tmp[i] = ring_[(p - 1 - i) % WIN].load(std::memory_order_relaxed);
        std::sort(tmp.begin(), tmp.begin() + n);
        const std::size_t idx = static_cast<std::size_t>((n - 1) * 0.99);
        return static_cast<double>(tmp[idx]);
    }
    static std::uint64_t nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static constexpr std::size_t WIN = 64;            // 最近 64 个样本窗口
    Config cfg_;
    std::unique_ptr<std::atomic<std::uint64_t>[]> ring_;  // G-6: 耗时样本环(每槽原子, 单写单读)
    std::atomic<std::uint64_t> pos_{0};               // 环写入游标(原子, 供监控线程一致读取)
    int  overRun_ = 0;                                // 连续超阈计数
    std::uint64_t lastAct_ = 0;                       // 上次降级/回切时刻
    std::atomic<std::uint64_t> inSince_{0};           // 进入 handler 的心跳时间戳(0=空闲)
    std::atomic<bool> degraded_{false};               // 是否已降级(选路依据)
};

// ————————————————————————————————————————————————
//  统一链路契约：生产者把数据交给消费者的唯一出口。
// ————————————————————————————————————————————————
template <class T>
class ILink {
public:
    virtual ~ILink() = default;
    virtual LinkKind kind() const = 0;
    virtual bool     submit(T item) = 0;             // 交数据: 直通=同步调 handler, 队列=tryPush
};

// 直通链路：在生产者当前线程栈上同步调用 handler。可选 fallback 队列 + 看门狗实现降级。
template <class T>
class DirectLink final : public ILink<T> {
public:
    // handler: 同线程消费入口；
    // fallback: 看门狗判定慢/卡后, 后续 submit 改投此队列(可为空表示不支持降级)。
    explicit DirectLink(std::function<void(T&)> handler,
                        QueueHandle<T> fallback = nullptr,
                        IWatchdogRegistry* reg = nullptr)
        : h_(std::move(handler)), fallback_(std::move(fallback)) {
        if (fallback_) {                              // 只有具备降级队列时才挂看门狗
            wd_.onDegrade = [this]{ /* 降级仅靠 degraded() 标志改变选路, 无需换指针 */ };
            if (reg) reg->add(&wd_);                  // 交给 RuntimeManager 统一 tick
        }
    }
    LinkKind kind() const override { return LinkKind::DIRECT; }

    bool submit(T item) override {
        if (!h_) return false;
        // 已降级 或 无 handler -> 走队列隔离(止损未来)
        if (wd_.degraded() || !h_) {
            return fallback_ ? fallback_->tryPush(std::move(item)) : false;
        }
        auto g = wd_.scope();          // 有 fallback 才有意义; 无 fallback 时开销也极小(一次时钟)
        h_(item);                      // 零入队/零唤醒; 消费者耗时直接回压生产者
        return true;
    }
    DirectLinkWatchdog& watchdog() { return wd_; }
    void configureWatchdog(const DirectLinkWatchdog::Config& c) { wd_.setConfig(c); }

private:
    std::function<void(T&)> h_;        // 直通消费函数
    QueueHandle<T>          fallback_; // 降级队列(块数组)
    DirectLinkWatchdog      wd_;       // 内建看门狗
};

// 队列链路：跨线程解耦，本质是把 item tryPush 进对方 Lane 的输入队列。
template <class T>
class QueueLink final : public ILink<T> {
public:
    explicit QueueLink(QueueHandle<T> q) : q_(std::move(q)) {}
    LinkKind kind() const override { return LinkKind::QUEUE; }
    bool submit(T item) override { return q_ ? q_->tryPush(std::move(item)) : false; }
    QueueHandle<T>& queue() { return q_; }
private:
    QueueHandle<T> q_;
};

// 选路工厂：同 Lane 且都是单线程单元 -> Direct, 否则 -> Queue；defaultLink 可强制覆盖。
//   注意：DirectLink 仍拿到队列句柄作 fallback, 以便运行期看门狗可降级(见交互下钻设计)。
template <class T>
std::unique_ptr<ILink<T>> makeLink(bool sameLane,
                                   QueueHandle<T> q,
                                   std::function<void(T&)> directHandler,
                                   LinkMode mode = LinkMode::AUTO,
                                   IWatchdogRegistry* reg = nullptr) {
    const bool direct = (mode == LinkMode::PREFER_DIRECT) ||
                        (mode == LinkMode::AUTO && sameLane && directHandler);
    if (direct) return std::make_unique<DirectLink<T>>(std::move(directHandler), std::move(q), reg);
    return std::make_unique<QueueLink<T>>(std::move(q));
}

// ————————————————————————————————————————————————
//  业务单元接口：起步单线程, resizeThreads 预留线程池动态扩展。
// ————————————————————————————————————————————————
class IWorkerUnit {
public:
    virtual ~IWorkerUnit() = default;
    virtual UnitId id() const = 0;
    virtual void   init(RuntimeManager& rt) = 0;             // 申请本单元输入队列/缓冲句柄
    virtual void   configure(const UnitProfile& p) = 0;      // 线程数(默认1)、块大小、选路倾向
    virtual int    post(const Task& t) = 0;                  // 投递: 入本单元输入队列
    virtual int    start() = 0;                              // 起线程: 1 -> N
    virtual int    resizeThreads(int n) = 0;                 // ★扩展预留: 单线程 -> 线程池
    virtual void   stop() = 0;
    virtual void   handleNow(Task& t) = 0;                   // 处理一个任务(直通入口 & 循环体共用)
};

// actor 基座：把"输入队列 + 动态线程池 + 循环体"沉淀为通用能力，子类只写 handleNow(纯业务)。
//   这正体现"封装每个业务=单线程, 但接口可扩到线程池"：默认 1 线程, resizeThreads 现场增减。
class WorkerUnitBase : public IWorkerUnit {
public:
    ~WorkerUnitBase() override { stop(); }

    void init(RuntimeManager& rt) override;                 // 建输入队列(MPMC 块数组)
    void configure(const UnitProfile& p) override { profile_ = p; }

    int post(const Task& t) override;                       // 拷贝入队(生产者侧)
    int start() override;                                   // 起 profile_.thread.initThreads 个线程
    int resizeThreads(int n) override;                      // 运行期动态扩/缩工作线程
    void stop() override;                                   // 关停并 join 全部线程
    void handleNow(Task&) override {}                       // 子类覆写: 真正的处理逻辑

    QueueHandle<Task>& inputQueue() { return input_; }      // 供装配期把本单元接入总线(跨 Lane 队列)

protected:
    // 线程体: 从输入队列 waitPop -> handleNow, 直到停止或线程编号被回收(缩容时自退)
    void runLoop(std::size_t slot);

    UnitProfile         profile_{};
    QueueHandle<Task>   input_;                 // 本单元输入队列
    std::uint32_t       threads_ = 1;           // 目标线程数(与 target_ 同步)
    std::atomic<std::size_t> target_{1};        // 允许存活的线程槽上限(缩容靠它劝退)
    std::atomic<bool>   running_{false};
    std::mutex          poolMtx_;               // 保护 threads_ 向量
    std::vector<std::thread> pool_;             // 工作线程池
};

// ————————————————————————————————————————————————
//  Lane(线程通道)：一条 OS 线程 co-schedule 若干单线程单元。
//  用途：装配期判断两单元是否"同 Lane" -> 决定 makeLink 走直通还是队列。
// ————————————————————————————————————————————————
class ILane {
public:
    virtual ~ILane() = default;
    virtual void attach(IWorkerUnit* u) = 0;
    virtual int  threadCount() const = 0;
    virtual bool sameLane(const ILane* other) const = 0;
};
class Lane final : public ILane {
public:
    explicit Lane(int threads = 1) : threads_(threads) {}
    void attach(IWorkerUnit* u) override { units_.push_back(u); }
    int  threadCount() const override { return threads_; }
    bool sameLane(const ILane* o) const override { return this == o; }   // 同对象即同 Lane
private:
    std::vector<IWorkerUnit*> units_;   // 挂在本通道上的单元(逻辑分组, 供选路判断)
    int threads_;                       // 该 Lane 期望占用线程数
};

// ————————————————————————————————————————————————
//  运行时总管：线程 + 缓冲 统一管理 + 动态伸缩总闸 + 看门狗统一 tick。
//  "一切经 RuntimeManager 分配": 队列/线程/块池/Lane 装配期一次性布线, 运行期只按水位增减。
// ————————————————————————————————————————————————
class RuntimeManager final : public IWatchdogRegistry {
public:
    ~RuntimeManager();

    void init(const ResourceProfileSet& ps);            // 记录画像 + 起监控线程
    void applyProfile(const ResourceProfileSet& ps);    // 运行期热下发(灰度/调优)
    const ResourceProfileSet& profiles() const { return profiles_; }

    // 缓冲侧：冷热分层选队列实现, 统一以 QueueHandle 交出。
    //   SPSC -> SpscRing(编译期容量; G-3: 按 profile.blockSize 就近取 2 的幂档位, 不再写死 1024)
    //   MPMC -> BlockArrayQueue(动态块数组, 冷路径/突发/需背压)
    //   注: SPSC 无 DropPolicy —— 满即 tryPush 返回 false, 由调用方(生产者)按背压处理;
    //       故 maxBlocks/drop 仅对 MPMC 分支有意义。
    template <class T>
    QueueHandle<T> createQueue(const QueueProfile& p, QueueMode mode) {
        if (mode == QueueMode::SPSC) {
            const std::size_t want = nextPow2Clamp(p.blockSize);   // 就近取 2 的幂档位
            switch (want) {
                case 64:    return std::make_shared<SpscRing<T, 64>>();
                case 128:   return std::make_shared<SpscRing<T, 128>>();
                case 256:   return std::make_shared<SpscRing<T, 256>>();
                case 512:   return std::make_shared<SpscRing<T, 512>>();
                case 1024:  return std::make_shared<SpscRing<T, 1024>>();
                case 2048:  return std::make_shared<SpscRing<T, 2048>>();
                default:    return std::make_shared<SpscRing<T, 4096>>();
            }
        }
        return std::make_shared<BlockArrayQueue<T>>(
            p.blockSize, p.maxBlocks, p.drop, QueueMode::MPMC);// 冷路径: 块数组
    }

    // 线程侧：起步独占 1 线程, 扩展时向单元 resizeThreads 领取/归还
    ThreadHandle bindThread(IWorkerUnit* u) { u->start(); return ++threadCounter_; }
    int  acquireThreads(IWorkerUnit* u, int n) { return u ? u->resizeThreads(n) : 0; }
    void releaseThreads(IWorkerUnit* u, int n) { if (u) u->resizeThreads(n); }

    // 水位驱动自动伸缩: 记录每个单元的策略, 监控线程周期读输入队列 watermark 决定增减
    void setAutoScale(IWorkerUnit* u, const ScalePolicy& pol);
    void add(IWatchdog* w) override { watchdogs_.push_back(w); }   // IWatchdogRegistry 契约

    ILane& createLane(int threads = 1) {
        lanes_.push_back(std::make_unique<Lane>(threads));
        return *lanes_.back();
    }

    std::uint64_t nowMs() const;
    void stopMonitor();                                  // 停监控线程(供 shutdown)

private:
    // G-3: 把期望 block 数就近上取到支持的 2 的幂档位 [64..4096]。
    static std::size_t nextPow2Clamp(std::uint32_t v) {
        std::size_t p = 64;
        while (p < static_cast<std::size_t>(v) && p < 4096) p <<= 1;
        return p;
    }
    void monitorLoop();                                  // 周期: tick 看门狗 + 评估水位伸缩

    ResourceProfileSet profiles_{};
    std::uint64_t threadCounter_ = 0;
    std::vector<std::unique_ptr<ILane>> lanes_;
    std::vector<IWatchdog*> watchdogs_;                  // 全部直通链路看门狗(非拥有)
    struct ScaleEntry { IWorkerUnit* unit; ScalePolicy pol; };
    std::vector<ScaleEntry> scales_;                     // 需按水位伸缩的单元
    std::mutex mtx_;                                     // 保护 scales_/watchdogs_
    std::atomic<bool> monitorOn_{false};
    std::thread monitor_;                                // 单条监控线程(低频)
};

} // namespace iotbox

#endif // IOTBOX_RUNTIME_H
