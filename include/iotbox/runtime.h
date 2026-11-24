// runtime.h — 统一运行时：无锁状态快照 + 单线程 actor 基座 + 有界队列工厂
//
// 并发模型（本框架的唯一规则）：
//   "单元 = 常驻线程上的顺序处理者；单元之间只经有界队列传数据，绝不共享可变状态。"
//
//   线程数在装配期由 ResourceProfile 定死，运行期不增不减、不改拓扑。
//   过载的唯一出口是队列策略（DISCARD_OLDEST / DISCARD_NEWEST / BLOCK），不是加线程：
//   帧的截止期是毫秒级，改线程数的生效时间也是毫秒级，加线程只是把排队换个地方。
//   需要"零入队"时，正确做法是把两个单元合并成一个（同一个 handleNow 内顺序调用），
//   而不是引入同线程直通链路——那等于用"生产者被拖住"换掉"队列吸收抖动"。
#ifndef IOTBOX_RUNTIME_H
#define IOTBOX_RUNTIME_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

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

class RuntimeManager;   // 前置声明: 单元 init 时向资源工厂要队列

// ————————————————————————————————————————————————
//  业务单元契约：一个单元 = 一条输入队列 + N 条常驻线程 + 一个纯处理函数。
//  线程数由画像在装配期给定；接口不提供运行期增减，避免"拓扑可变"带来的隐藏状态。
// ————————————————————————————————————————————————
class IWorkerUnit {
public:
    virtual ~IWorkerUnit() = default;
    virtual UnitId id() const = 0;
    virtual void   init(RuntimeManager& rt) = 0;             // 申请本单元输入队列
    virtual void   configure(const UnitProfile& p) = 0;      // 队列容量/丢弃策略/线程数
    virtual int    post(const Task& t) = 0;                  // 投递: 入本单元输入队列
    virtual int    start() = 0;                              // 起 profile.thread.initThreads 条常驻线程
    virtual void   stop() = 0;                               // 置停止标志并 join
    virtual void   handleNow(Task& t) = 0;                   // 子类只写这一个纯业务函数
};

// actor 基座：把"输入队列 + 固定线程 + 循环体"沉淀成通用能力，子类只写 handleNow。
class WorkerUnitBase : public IWorkerUnit {
public:
    ~WorkerUnitBase() override { stop(); }

    void init(RuntimeManager& rt) override;                  // 建输入队列(MPMC 块数组)
    void configure(const UnitProfile& p) override { profile_ = p; }

    int  post(const Task& t) override;                       // 拷贝入队(生产者侧)
    int  start() override;                                   // 起 threads_ 条线程(幂等)
    void stop() override;                                    // 关停并 join 全部线程
    void handleNow(Task&) override {}                        // 子类覆写: 真正的处理逻辑

    QueueHandle<Task>& inputQueue() { return input_; }       // 装配期接线/观测用

protected:
    void runLoop();                                          // waitPop(50ms) -> handleNow

    UnitProfile         profile_{};
    QueueHandle<Task>   input_;                 // 本单元输入队列
    std::uint32_t       threads_ = 1;           // 装配期定死的线程数
    std::atomic<bool>   running_{false};
    std::mutex          poolMtx_;               // 保护 pool_ 的一次性构建
    std::vector<std::thread> pool_;             // 常驻线程(起好后不再变动)
};

// ————————————————————————————————————————————————
//  资源工厂：装配期唯一建队列的地方。不持有线程、不起后台线程、不做运行期决策。
// ————————————————————————————————————————————————
class RuntimeManager final {
public:
    void init(const ResourceProfileSet& ps) { profiles_ = ps; }   // 只记画像, 不起线程
    const ResourceProfileSet& profiles() const { return profiles_; }

    // 缓冲侧：冷热分层选队列实现, 统一以 QueueHandle 交出。
    //   SPSC -> SpscRing(编译期容量; G-3: 按 profile.blockSize 就近取 2 的幂档位)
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

private:
    // G-3: 把期望 block 数就近上取到支持的 2 的幂档位 [64..4096]。
    static std::size_t nextPow2Clamp(std::uint32_t v) {
        std::size_t p = 64;
        while (p < static_cast<std::size_t>(v) && p < 4096) p <<= 1;
        return p;
    }

    ResourceProfileSet profiles_{};
};

} // namespace iotbox

#endif // IOTBOX_RUNTIME_H
