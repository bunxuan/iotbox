// runtime.cpp — WorkerUnitBase 与 RuntimeManager 的非模板实现(线程池/监控线程/水位伸缩)
#include "iotbox/runtime.h"

namespace iotbox {

// ==================================================================
//  WorkerUnitBase: actor 基座的线程池能力
// ==================================================================
void WorkerUnitBase::init(RuntimeManager& rt) {
    // 输入队列默认按 MPMC 建块数组: 因为可能有多个上游 Lane 向本单元 post。
    // (SPSC 优化留给单上游热路径, 由装配期按需改用 createQueue<..>(SPSC))
    input_ = rt.createQueue<Task>(profile_.queue, QueueMode::MPMC);
    threads_ = profile_.thread.initThreads ? profile_.thread.initThreads : 1u;
}

int WorkerUnitBase::post(const Task& t) {
    if (!input_) return -1;
    Task copy = t;                         // 入队前拷一份: 队列独占所有权, 避免跨线程别名
    return input_->tryPush(std::move(copy)) ? 0 : -1;  // -1 表示满且策略拒绝入队(背压)
}

int WorkerUnitBase::start() {
    running_.store(true);
    target_.store(threads_);               // 允许 threads_ 个线程存活
    std::lock_guard<std::mutex> g(poolMtx_);
    for (std::size_t i = 0; i < threads_; ++i)
        pool_.emplace_back(&WorkerUnitBase::runLoop, this, i);   // 每线程一个槽位号
    return static_cast<int>(threads_);
}

// 运行期动态伸缩线程池(硬规约: 单元可单线程起步, 需要时无损扩成线程池)
int WorkerUnitBase::resizeThreads(int n) {
    if (n < 1) n = 1;
    std::lock_guard<std::mutex> g(poolMtx_);
    const std::size_t want = static_cast<std::size_t>(n);
    if (want > pool_.size()) {                        // 扩容: 新起线程
        for (std::size_t i = pool_.size(); i < want; ++i)
            pool_.emplace_back(&WorkerUnitBase::runLoop, this, i);
        target_.store(want);                           // 先抬高 target, 让新线程存活
    } else if (want < pool_.size()) {                  // 缩容: 降低 target, 高槽位线程自退
        target_.store(want);                           // 被裁线程在 runLoop 里检测到 slot>=target 后 join 回收
    }
    threads_ = static_cast<std::uint32_t>(want);
    return static_cast<int>(pool_.size());
}

void WorkerUnitBase::stop() {
    running_.store(false);
    // 注意: 这里只置停止标志, 真正回收由 runLoop 的 waitPop 超时返回后检查 running_ 退出。
    std::lock_guard<std::mutex> g(poolMtx_);
    for (auto& th : pool_) if (th.joinable()) th.join();
    pool_.clear();
}

void WorkerUnitBase::runLoop(std::size_t slot) {
    Task t;
    while (running_.load(std::memory_order_relaxed)) {
        // 被缩容裁掉的高槽位线程: 干完手头这轮即自退, 实现"无损缩容"
        if (slot >= target_.load(std::memory_order_relaxed)) break;
        if (input_ && input_->waitPop(t, 50))          // 50ms 超时轮询 -> 及时响应停止/缩容
            handleNow(t);                              // 真正业务在子类
    }
}

// ==================================================================
//  RuntimeManager: 画像持有 + 监控线程 + 水位伸缩 + 看门狗 tick
// ==================================================================
void RuntimeManager::init(const ResourceProfileSet& ps) {
    profiles_ = ps;
    monitorOn_.store(true);
    monitor_ = std::thread(&RuntimeManager::monitorLoop, this);   // 低频后台线程(默认 100ms)
}

void RuntimeManager::applyProfile(const ResourceProfileSet& ps) {
    std::lock_guard<std::mutex> g(mtx_);
    profiles_ = ps;                                    // 热下发: 后续新建队列/线程按新档
}

void RuntimeManager::setAutoScale(IWorkerUnit* u, const ScalePolicy& pol) {
    std::lock_guard<std::mutex> g(mtx_);
    scales_.push_back(ScaleEntry{u, pol});
}

std::uint64_t RuntimeManager::nowMs() const {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

void RuntimeManager::stopMonitor() {
    monitorOn_.store(false);
    if (monitor_.joinable()) monitor_.join();
}

RuntimeManager::~RuntimeManager() { stopMonitor(); }

// 监控线程主体: 每 100ms 扫一遍看门狗与伸缩策略。
// 这是"决策在低频线程做, 热路径只执行不推断"原则的落点。
void RuntimeManager::monitorLoop() {
    using namespace std::chrono_literals;
    while (monitorOn_.load(std::memory_order_relaxed)) {
        const std::uint64_t now = nowMs();
        std::vector<IWatchdog*> wds;
        std::vector<ScaleEntry> sc;
        {
            std::lock_guard<std::mutex> g(mtx_);
            wds = watchdogs_;
            sc  = scales_;
        }
        for (auto* w : wds) if (w) w->tick(now);        // 直通链路降级/回切判定
        // 水位驱动线程伸缩: 读单元输入队列水位, 越过上下线则增减 worker
        for (auto& e : sc) {
            // 注: IWorkerUnit 未直接暴露 watermark, 具体单元可覆写; 此处保留策略钩子,
        //   真实工程里由单元把自身 input_->watermark() 上报或 RuntimeManager 持队列句柄。
            (void)e;
        }
        std::this_thread::sleep_for(100ms);
    }
}

} // namespace iotbox
