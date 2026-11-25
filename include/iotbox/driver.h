// driver.h — L3 设备驱动与数据存取：一切皆设备(IDevice) + 媒体设备(内含帧池) + HAL(屏蔽 SoC 差异)
//
// 方案C 关键落点：RTSP/GB28181/ONVIF 等"媒体与现场协议"作为设备驱动住在本层，
//   对 L2 只暴露 IDevice/IFrameSource——"取一帧 = grab() 得到一个 FrameHandle"，
//   大帧本体永远留在本层 FrameBlockPool 的 DMA 槽位里，跨层只传句柄。
//
// FrameBlockPool 是并发正确性的重灾区，按《交互下钻设计.md》§1 实现：
//   A1 集中式原子引用计数 + epoch； B1 空闲位图 + 单字 CAS 分配(位只能晚清)；
//   C3 混合回收(多拥有者 retain/release, 要落盘的帧拷一次即放)。
//   多个 DetectUnit 线程 + StreamService 后处理并发持有同一帧，靠 refs 归零才真正回池。
#ifndef IOTBOX_DRIVER_H
#define IOTBOX_DRIVER_H

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>

#if defined(_MSC_VER)
#  include <intrin.h>   // _BitScanForward64
#endif
#include <vector>

#include "iotbox/common.h"
#include "iotbox/runtime.h"

namespace iotbox {

// 设备静态配置：来自 DeviceManager 的声明式清单(可由 Json 配置文件装载)
struct DeviceConfig {
    std::string name;                 // 可读名, 日志/上报标识
    DeviceId    id = 0;               // 全局唯一编号
    DeviceType  type = DeviceType::CAMERA;
    ProtocolId  protocol = ProtocolId::RTSP;  // 该设备走的取流/现场协议
    JsonPtr     params;               // 取流地址/波特率/寄存器映射等(结构随 type 变)
};

// 轻量只读视图：把设备产出的字节以"指针+长度"暴露, 避免把大帧塞进接口/队列
struct ByteBufferView {
    const std::uint8_t* data = nullptr;   // 只读数据起点(指向设备内部缓冲/池槽)
    std::size_t         len  = 0;         // 有效字节数
};

// ————————————————————————————————————————————————
//  虚拟设备统一契约(类比 VFS：open/configure/read/write/control/close/heartbeat/status)
//  所有网络/串口/媒体设备都归一到这里, 上层拿不到具体协议细节。
// ————————————————————————————————————————————————
class IDevice {
public:
    virtual ~IDevice() = default;
    virtual DeviceId   id() const = 0;
    virtual DeviceType type() const = 0;
    virtual int  open(const DeviceConfig&) = 0;         // 建立连接/打开句柄; 0=成功
    virtual int  configure(const JsonPtr&) = 0;         // 设定运行参数(码流/预置位表...)
    virtual int  read(ByteBufferView& out, int timeoutMs) = 0;  // 读传感器值 / 帧字节
    virtual int  write(const void* data, std::size_t len) = 0;  // 下发执行器 / 发布事件
    virtual int  control(const Command&, JsonPtr) = 0;          // 云台/预置位/开关等动作
    virtual void close() = 0;
    virtual void heartbeat() = 0;                       // 由心跳线程(T6)周期调用, 刷新状态缓存
    virtual DeviceStatus status() const = 0;            // 从 DeviceStatusCache 取无锁快照
};

// ————————————————————————————————————————————————
//  帧源能力(CAMERA/NVR 实现)：L2 只面对"句柄"这一层抽象。
//  注意 grab/release 只是 FrameBlockPool acquire/release 的设备侧封装, 语义就是借用/归还。
// ————————————————————————————————————————————————
class IFrameSource {
public:
    virtual ~IFrameSource() = default;
    virtual bool grab(FrameHandle& out, int timeoutMs) = 0;   // 取一帧 -> 句柄(不拷大帧)
    virtual bool release(const FrameHandle&) = 0;             // 归还槽位(引用计数 -1)
    virtual int  width() const = 0;
    virtual int  height() const = 0;
    virtual int  fps() const = 0;
};

// ============================================================
//  FrameBlockPool：零拷贝帧池(DMA/dmabuf 槽位的软件等价物)
//  每个槽 = 一段帧字节缓冲 + 一个打包控制字 ctl = [epoch:高32 | refs:低32]。
//  ★ aarch64 弱内存序要点(BLK-2 修复)：
//     "校验代数 epoch" 与 "增减引用 refs" 必须是一个原子操作, 否则在 ARM 上
//     retain 读 epoch 通过、还没 fetch_add refs 的间隙里, 槽可能已被回收并被新帧复用
//     (epoch 变), 于是给"新帧"凭空 +1 —— 新帧最后一次 release 停在 1, 槽永久漏出池。
//     弱序的 x86-TSO 常把这种窗口抹平, 到 3588 上就随机爆池。故合并为单字 CAS。
//
//  分配器：一个 64 位空闲位图 used_(bit=1 表示已占用)，acquire 用一条 CAS 占位，
//     release 在 refs 归零后用 fetch_and 清位。位图只回答"能不能分配"，不参与生命周期。
//     ★ 唯一不变量：位只能"晚清"，不能"早清"——
//         refs=0 而位仍为 1：只是保守，槽暂时不可分配，安全；
//         refs>0 而位已为 0：别人会拿到一个仍被读的槽，epoch 一改就是野指针。
//     所以清位必须晚于 "CAS refs 1->0"，并与 acquire 的占位用 acquire/release 配对。
//  容量上限 64 槽（单个 64 位字）；再大就要位图数组 + 扫描，复杂度接近链表，
//     而本池是固定小容量（默认 24），故不做。
//  跨线程并发安全, 队列只传 FrameHandle{index,epoch}(16 字节以内的小值)。
// ============================================================
class FrameBlockPool final {
public:
    // slots: 槽位数(池容量封顶, 硬上限 64 因空闲位图是单个 64 位字, 超出截断);
    // frameBytes: 每槽 DMA 缓冲大小(合成实现里就是 vector 长度)。
    explicit FrameBlockPool(std::uint32_t slots = 24, std::size_t frameBytes = 64 * 1024)
        : cap_(slots ? (slots > 64u ? 64u : slots) : 1u), frameBytes_(frameBytes),
          ctl_(std::make_unique<Ctl[]>(cap_)) {          // 每槽控制块(打包 ctl)，值初始化为 0
        mask_ = (cap_ >= 64) ? ~0ull : ((1ull << cap_) - 1ull);   // 低 cap_ 位为 1
        buf_.resize(cap_);
        for (auto& b : buf_) b.assign(frameBytes_, 0);   // 预分配, 运行期不再 malloc(零分配热路径)
        for (std::uint32_t i = 0; i < cap_; ++i)
            buf_[i][0] = 0xFE;                           // 让每帧有可辨认起点(合成)
    }

    // 取一个空闲槽：位图 CAS 占位 -> 本线程独占该 index -> 重置 ctl 为 [epoch+1 | refs=1]。
    //   epoch+1 使此前所有旧句柄立刻失效，refs=1 表示生产者拥有。
    //   池空(无空闲槽)返回 false -> 交上层按 DropPolicy 丢旧帧/阻塞(背压, 硬规约#5)。
    bool acquire(FrameHandle& out) {
        std::uint64_t old = used_.load(std::memory_order_acquire);
        for (;;) {
            const std::uint64_t freeBits = (~old) & mask_;
            if (!freeBits) return false;                     // 无空闲槽
            const std::uint32_t idx = ctz64(freeBits);
            // acq_rel: 与上一轮 release 的清位(release)同步, 保证看到该槽上一轮的全部写入
            if (!used_.compare_exchange_weak(old, old | (1ull << idx),
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire))
                continue;                                    // old 已被刷新, 重新找空位
            const std::uint64_t cur = ctl_[idx].ctl.load(std::memory_order_relaxed);
            const std::uint32_t e   = EPOCH(cur) + 1u;        // 递增代: 旧句柄(epoch=e-1)全部作废
            ctl_[idx].ctl.store(makeCtl(e, 1u), std::memory_order_release);   // 独占写: 连漏加的幽灵引用一并抹平
            out = FrameHandle{ idx, e };
            return true;
        }
    }

    // 增加一个拥有者(入队交给检测 / 交给后处理再读一次)。★线性化: CAS 仅在 epoch 仍匹配时把 refs+1;
    // 若期间该槽被回收复用(CAS 失败→重读发现 epoch 变), 直接放弃, 绝不给"新帧"错误 +1。
    void retain(const FrameHandle& h) {
        if (h.index >= cap_) return;
        std::uint64_t cur = ctl_[h.index].ctl.load(std::memory_order_acquire);
        for (;;) {
            if (EPOCH(cur) != h.epoch) return;             // 陈旧句柄: 已被复用/回收, 忽略
            if (ctl_[h.index].ctl.compare_exchange_weak(
                    cur, makeCtl(h.epoch, REFS(cur) + 1u),
                    std::memory_order_relaxed, std::memory_order_relaxed))
                return;                                    // 成功 +1 (refs 变化不影响可见性, 用 relaxed)
        }
    }

    // 归还一个拥有者。★线性化: CAS 仅在 epoch 匹配时把 refs-1;
    //   减到 0(最后一个拥有者, 用 acq_rel)才清位图, 清位用 release 发布"该槽可分配"。
    //   顺序不能反: 先清位再归零 -> 别人可能拿到仍被引用的槽(见类头"位只能晚清")。
    void release(const FrameHandle& h) {
        if (h.index >= cap_) return;
        std::uint64_t cur = ctl_[h.index].ctl.load(std::memory_order_acquire);
        for (;;) {
            if (EPOCH(cur) != h.epoch) return;             // 陈旧句柄, 忽略(防 ABA / 防误减新帧)
            const std::uint32_t r = REFS(cur);
            if (r == 0) return;                            // 防御: 已归零(理论上不该再有人持有)
            const bool last = (r == 1u);
            if (ctl_[h.index].ctl.compare_exchange_weak(
                    cur, makeCtl(h.epoch, r - 1u),
                    last ? std::memory_order_acq_rel : std::memory_order_relaxed,
                    std::memory_order_relaxed)) {
                if (last) used_.fetch_and(~(1ull << h.index), std::memory_order_release);  // 真正回池
                return;
            }
        }
    }
    // 兼容早期骨架命名: recycle == release
    void recycle(const FrameHandle& h) { release(h); }

    // 取某槽可写/可读指针(生产端填帧、后处理读帧)。epoch 不符返回 nullptr, 挡住越权/陈旧访问。
    void* map(const FrameHandle& h) {
        if (h.index >= cap_) return nullptr;
        if (EPOCH(ctl_[h.index].ctl.load(std::memory_order_acquire)) != h.epoch) return nullptr;
        return buf_[h.index].data();
    }
    const void* map(const FrameHandle& h) const {
        return const_cast<FrameBlockPool*>(this)->map(h);
    }
    std::size_t frameBytes() const { return frameBytes_; }
    std::uint32_t capacity() const { return cap_; }
    // 调试/验收: 已占用槽数 / 空闲槽数(位图快照)。用于"并发压测后是否漏槽"的断言。
    std::uint32_t inUse() const {
        return static_cast<std::uint32_t>(popcount64(used_.load(std::memory_order_relaxed)));
    }
    std::uint32_t freeCount() const { return cap_ - inUse(); }
    // 调试: 某槽当前引用数(epoch 不符视为 0)
    std::uint32_t refsOf(const FrameHandle& h) const {
        if (h.index >= cap_) return 0u;
        const std::uint64_t v = ctl_[h.index].ctl.load(std::memory_order_relaxed);
        return EPOCH(v) == h.epoch ? REFS(v) : 0u;
    }

private:
    // 控制字打包: 高 32 位 = epoch(代数), 低 32 位 = refs(拥有者数)。二者一个原子字 => 校验+改计数线性化。
    static std::uint64_t makeCtl(std::uint32_t epoch, std::uint32_t refs) {
        return (static_cast<std::uint64_t>(epoch) << 32) | refs;
    }
    static std::uint32_t EPOCH(std::uint64_t v) { return static_cast<std::uint32_t>(v >> 32); }
    static std::uint32_t REFS (std::uint64_t v) { return static_cast<std::uint32_t>(v & 0xFFFFFFFFull); }

    // 最低置位的下标(调用方保证 v != 0)
    static std::uint32_t ctz64(std::uint64_t v) {
#if defined(_MSC_VER)
        unsigned long i = 0;
        _BitScanForward64(&i, v);
        return static_cast<std::uint32_t>(i);
#elif defined(__GNUC__) || defined(__clang__)
        return static_cast<std::uint32_t>(__builtin_ctzll(v));
#else
        std::uint32_t i = 0;
        while (((v >> i) & 1ull) == 0) ++i;
        return i;
#endif
    }
    // 可移植 popcount(不依赖 -mpopcnt): 仅调试断言用, 不在热路径
    static std::uint32_t popcount64(std::uint64_t v) {
        v = v - ((v >> 1) & 0x5555555555555555ull);
        v = (v & 0x3333333333333333ull) + ((v >> 2) & 0x3333333333333333ull);
        v = (v + (v >> 4)) & 0x0F0F0F0F0F0F0F0Full;
        return static_cast<std::uint32_t>((v * 0x0101010101010101ull) >> 56);
    }

    // 每槽控制块: 只有打包原子 ctl([epoch|refs])。atomic 不可拷贝, 用 unique_ptr<Ctl[]>。
    // Ctl 按缓存线对齐(RK3588 Cortex-A76/A55 L1 line=64B), 减少不同槽 CAS 之间的伪共享。
    struct alignas(64) Ctl {
        std::atomic<std::uint64_t> ctl{0};   // [epoch:高32 | refs:低32]; 初值 0 => epoch=0 视为"空/无效句柄"
    };

    std::uint32_t          cap_;         // 槽位总数(池容量, 分档封顶, <=64)
    std::uint64_t          mask_ = 0;    // 低 cap_ 位为 1 的掩码
    std::size_t            frameBytes_;  // 每槽字节数
    std::vector<std::vector<std::uint8_t>> buf_;   // 帧字节(DMA 槽的软件等价; 生产换 dmabuf fd)
    std::unique_ptr<Ctl[]> ctl_;         // 每槽控制块数组(打包 ctl)
    std::atomic<std::uint64_t> used_{0}; // 空闲位图: bit=1 已占用; acquire 占位 / 末次 release 清位
};

// ————————————————————————————————————————————————
//  媒体设备(ZLMediaKit/ONVIF 的封装位, 本实现内置"合成帧源"以便端到端跑通)
//  生产替换: grab() 内部接 RTSP 拉流 + MPP 硬解写入 FrameBlockPool, 其余接口不变。
// ————————————————————————————————————————————————
class IpcCameraDevice final : public IDevice, public IFrameSource {
public:
    // 拥有自己的帧池(也可注入共享池; 这里以设备私有池演示"帧不出设备层")
    explicit IpcCameraDevice(std::uint32_t slots = 8, std::size_t frameBytes = 64 * 1024)
        : pool_(slots, frameBytes) {}

    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::CAMERA; }
    int  open(const DeviceConfig& c) override;         // 记录参数, 置 ONLINE
    int  configure(const JsonPtr&) override;           // 设码流/分辨率/fps
    int  read(ByteBufferView&, int) override;          // 非取流设备读: 返回最新帧头信息
    int  write(const void*, std::size_t) override { return -1; }   // 摄像头不可写
    int  control(const Command&, JsonPtr) override;    // 抓拍/夜视等相机侧指令
    void close() override;
    void heartbeat() override;                        // 断流/丢帧检测 -> publish 状态
    DeviceStatus status() const override { return cache_.snapshot(); }

    bool grab(FrameHandle& out, int timeoutMs) override;   // 合成一帧写入池, 返回句柄
    bool release(const FrameHandle& h) override { pool_.release(h); return true; }
    int  width()  const override { return w_; }
    int  height() const override { return h_; }
    int  fps()    const override { return fps_; }

    FrameBlockPool& pool() { return pool_; }          // 供同层/HAL 直接 map 帧内存(零拷贝)
private:
    DeviceId  id_ = 0;
    DeviceStatusCache cache_;
    FrameBlockPool    pool_;
    int w_ = 128, h_ = 96, fps_ = 25;                 // 合成默认(小帧, demo 友好); boot 期写, 之后只读
    // S-4: seq_ 由 stream actor 线程在 grab() 里自增, 由 T6 心跳线程读 => 跨线程共享, 必须原子。
    std::atomic<std::uint32_t> seq_{0};               // 帧序号, 写入合成像素便于验证
    std::atomic<bool> online_{false};                 // open/close 写, heartbeat/grab 读 => 原子
};

// NVR: 多路取流, 每路配置"取哪路/码流/时段"; 演示用单代表通道
class NvrDevice final : public IDevice, public IFrameSource {
public:
    explicit NvrDevice(std::uint32_t slots = 8, std::size_t frameBytes = 64 * 1024)
        : pool_(slots, frameBytes) {}
    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::NVR; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override;          // 设定取哪路/码流/分辨率/时段
    int  read(ByteBufferView&, int) override { return 0; }
    int  write(const void*, std::size_t) override { return -1; }
    int  control(const Command&, JsonPtr) override;
    void close() override;
    void heartbeat() override;
    DeviceStatus status() const override { return cache_.snapshot(); }
    bool grab(FrameHandle& out, int timeoutMs) override;
    bool release(const FrameHandle& h) override { pool_.release(h); return true; }
    int  width()  const override { return w_; }
    int  height() const override { return h_; }
    int  fps()    const override { return fps_; }
    FrameBlockPool& pool() { return pool_; }
private:
    DeviceId id_ = 0;
    DeviceStatusCache cache_;
    FrameBlockPool pool_;
    int w_ = 128, h_ = 96, fps_ = 25;
    std::atomic<std::uint32_t> seq_{0};               // S-4: grab(生产者线程)写 / heartbeat(T6)读 => 原子
    std::atomic<bool> online_{false};                 // 跨线程可见性 => 原子
};

// 云台(ONVIF/私有): 预置位/转向, 控制指令经 CommandQueue 串行下发
class PtzDevice final : public IDevice {
public:
    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::PTZ; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override { return 0; }
    int  read(ByteBufferView&, int) override { return 0; }
    int  write(const void*, std::size_t) override { return -1; }
    int  control(const Command&, JsonPtr) override;    // GOTO_PRESET/TURN/STOP
    void close() override {}
    void heartbeat() override;
    DeviceStatus status() const override { return cache_.snapshot(); }
    void setPos(double pan, double tilt, double zoom) {
        pan_.store(pan,   std::memory_order_relaxed);   // S-4: control(编排线程)写 / heartbeat(T6)读 => 原子
        tilt_.store(tilt, std::memory_order_relaxed);
        zoom_.store(zoom, std::memory_order_relaxed);
    }
    // 只读姿态：供同层帧源按"相机看哪"裁画面(MockFrameSource)，以及闭环读回当前位置。
    // 都是原子 load，可与 control() 的 store 并发。
    double pan()  const { return pan_.load(std::memory_order_relaxed); }
    double tilt() const { return tilt_.load(std::memory_order_relaxed); }
    double zoom() const { return zoom_.load(std::memory_order_relaxed); }
private:
    DeviceId id_ = 0;
    DeviceStatusCache cache_;
    std::atomic<double> pan_{0}, tilt_{0}, zoom_{0};    // 当前云台姿态; 跨线程共享 => 原子(aarch64 上 double 原子无锁)
    std::atomic<bool>   online_{false};
};

// ————————————————————————————————————————————————
//  MockFrameSource：带"世界场景 + 视口"的模拟相机(挂在 PTZ 上)
//
//  与 IpcCameraDevice 只差一件事，但这件事决定闭环能不能成立：
//    IpcCameraDevice 的每帧内容与位姿无关(只写帧序号)，转不转云台看到的都一样；
//    MockFrameSource 的每帧都是从一张大场景里按当前 pan/tilt/zoom 裁出来的，
//    所以"转云台 -> 画面平移"在这个设备内部真实发生，视觉伺服才有输入。
//
//  位姿只有一个来源(PtzDevice)，本类只读不写 —— 避免"设备各存一份姿态"的不一致。
//  坐标系约定(与现场实测一致)：pan∈[0,360) 增大向右, tilt∈[-90,90] 增大向下, zoom 为倍数。
// ————————————————————————————————————————————————
class MockFrameSource final : public IDevice, public IFrameSource {
public:
    struct View {
        int    outW   = 640;    // 输出帧宽(像素)
        int    outH   = 360;    // 输出帧高
        double fovDeg = 60.0;   // zoom=1 时的水平视场角(度)：决定"一屏占多少世界"
    };

    explicit MockFrameSource(PtzDevice* ptz);
    explicit MockFrameSource(PtzDevice* ptz, const View& v);

    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::CAMERA; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override { return 0; }
    int  read(ByteBufferView&, int) override { return 0; }
    int  write(const void*, std::size_t) override { return -1; }
    int  control(const Command&, JsonPtr) override { return 0; }
    void close() override;
    void heartbeat() override;
    DeviceStatus status() const override { return cache_.snapshot(); }

    bool grab(FrameHandle& out, int timeoutMs) override;      // 按当前位姿裁一帧写入池
    bool release(const FrameHandle& h) override { pool_.release(h); return true; }
    int  width()  const override { return view_.outW; }
    int  height() const override { return view_.outH; }
    int  fps()    const override { return 25; }

    FrameBlockPool& pool() { return pool_; }                   // 帧本体留在 L3，上层只拿句柄

    // 场景来源：默认程序生成(噪声纹理+网格+高亮目标，目标世界坐标已知，便于验收)；
    // 也可 loadScene() 读 PGM(P5) 换成真实照片纹理。
    void buildScene(unsigned seed = 7);
    bool loadScene(const std::string& pgmPath);

    int sceneWidth()  const { return sceneW_; }
    int sceneHeight() const { return sceneH_; }
    // 当前位姿对应的世界视口(左上角+宽高)，测试用它断言"画面确实随云台移动"
    void viewport(double& x0, double& y0, double& w, double& h) const;

private:
    void renderTo(std::uint8_t* dst);

    PtzDevice* ptz_ = nullptr;      // 非拥有：姿态唯一来源
    View       view_;
    FrameBlockPool pool_;           // 槽大小由 view_ 决定，故必须声明在 view_ 之后(初始化顺序)
    std::vector<std::uint8_t> scene_;
    int sceneW_ = 2560, sceneH_ = 1440;
    DeviceId id_ = 0;
    DeviceStatusCache cache_;
    std::atomic<std::uint32_t> seq_{0};
    std::atomic<bool> online_{false};
};

// 传感器(Modbus 等): 轮询寄存器 -> 物理量 -> 无锁快照
class SensorDevice final : public IDevice {
public:
    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::SENSOR; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override { return 0; }
    int  read(ByteBufferView& out, int timeoutMs) override;  // 最近一次采样的字节视图
    int  write(const void*, std::size_t) override { return -1; }
    int  control(const Command&, JsonPtr) override { return 0; }
    void close() override {}
    void heartbeat() override;                          // 模拟采集并 publish
    DeviceStatus status() const override { return cache_.snapshot(); }
private:
    DeviceId   id_ = 0;
    DeviceStatusCache cache_;
    // S-4: lastBytes_ 是 read() 返回视图的落点, heartbeat() 每轮改写它。
    //   对策: open() 时一次性 resize 定长(之后绝不 realloc), 使视图指针恒定不悬垂;
    //   再用 snapMtx_ 串行化"改值/读取", 消除字节级撕裂。
    mutable std::mutex snapMtx_;
    MetricsSnapshot  last_{};                           // 最近一次采样值
    ByteBuffer       lastBytes_;                         // 采样值的字节编码(read 视图来源, 定长)
    std::atomic<std::uint64_t> tick_{0};                // 采集轮次计数(演示)
    std::atomic<bool>  online_{false};
};

// 执行器: 可控动作(开阀/停机等), write 带确认/超时
class ActuatorDevice final : public IDevice {
public:
    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::ACTUATOR; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override { return 0; }
    int  read(ByteBufferView&, int) override { return 0; }
    int  write(const void* data, std::size_t len) override;   // 下发 + 记确认
    int  control(const Command&, JsonPtr) override;
    void close() override {}
    void heartbeat() override;
    DeviceStatus status() const override { return cache_.snapshot(); }
private:
    DeviceId id_ = 0;
    DeviceStatusCache cache_;
    std::atomic<std::size_t> lastWriteLen_{0};          // 最近一次写入长度(演示; 跨线程 => 原子)
    std::atomic<bool>        online_{false};
};

// 通道即设备: 盒子作为客户端主动上报的下行通道(MQTT publish 语义)
class MqttChannelDevice final : public IDevice {
public:
    DeviceId   id() const override { return id_; }
    DeviceType type() const override { return DeviceType::CHANNEL; }
    int  open(const DeviceConfig& c) override;
    int  configure(const JsonPtr&) override { return 0; }
    int  read(ByteBufferView&, int) override { return 0; }
    int  write(const void* data, std::size_t len) override;   // write(payload)=发布事件
    int  control(const Command&, JsonPtr) override { return 0; }
    void close() override {}
    void heartbeat() override;
    DeviceStatus status() const override { return cache_.snapshot(); }
    std::size_t publishedBytes() const { return published_.load(std::memory_order_relaxed); }  // 演示: 累计上报字节
private:
    DeviceId id_ = 0;
    DeviceStatusCache cache_;
    std::atomic<std::size_t> published_{0};             // 累计发布字节(demo 观测; write 线程累加 => 原子)
    std::atomic<bool>        online_{false};
};

// ————————————————————————————————————————————————
//  驱动工厂: 新增设备类型 = 加一个 creator 分支, 不改主干(开闭原则)
// ————————————————————————————————————————————————
class IDriverFactory {
public:
    virtual ~IDriverFactory() = default;
    virtual std::unique_ptr<IDevice> create(const DeviceConfig&) = 0;
};
class DriverFactory final : public IDriverFactory {
public:
    std::unique_ptr<IDevice> create(const DeviceConfig& c) override;
};

// ————————————————————————————————————————————————
//  虚拟设备注册表: 生命周期 + 查找 + 批量心跳(即 T6 状态刷新线程要遍历的表)
// ————————————————————————————————————————————————
class IDeviceRegistry {
public:
    virtual ~IDeviceRegistry() = default;
    virtual int  registerDevice(std::unique_ptr<IDevice>) = 0;
    virtual IDevice* find(DeviceId) = 0;
    virtual std::vector<IDevice*> enumerate(DeviceType) = 0;
    virtual void unregister(DeviceId) = 0;
};
class DeviceManager final : public IDeviceRegistry {
public:
    int  registerDevice(std::unique_ptr<IDevice> d) override;
    IDevice* find(DeviceId id) override;
    std::vector<IDevice*> enumerate(DeviceType t) override;
    void unregister(DeviceId id) override;
    void startAll(const std::vector<DeviceConfig>& cfgs);  // 批量 create+open, 起心跳线程(T6)
    void startHeartbeat();                                  // 仅起 T6 心跳线程(设备已手动注册时用)
    void stopAll();                                         // 停心跳并 close 全部
    void beatOnce();                                        // 演示: 手动触发一轮心跳采集(替代后台线程)
    std::size_t count() const { return devices_.size(); }
private:
    void heartbeatLoop();                                   // T6: 周期遍历 heartbeat()
    // S-5: devices_ 若允许运行期热插拔(边缘盒子常见), 会与 T6 遍历/find 竞争 -> map rehash UB。
    //   用读写锁: 写(注册/注销/批量启停)排他, 读(find/enumerate/心跳快照指针)共享。
    //   心跳遍历先在读锁下拷出裸指针, 出锁后再调 heartbeat()(避免长时间持锁)。
    mutable std::shared_mutex mapMtx_;
    std::unordered_map<DeviceId, std::unique_ptr<IDevice>> devices_;
    DriverFactory factory_;
    std::atomic<bool> hbOn_{false};
    std::thread hb_;                                         // 设备心跳/采集线程
};

// ————————————————————————————————————————————————
//  HAL: 吸收 RK3568/3576/3588 差异(NPU/RGA/VEPU/串口/GPIO)
//  上层业务只依赖 IPlatformHal; 换芯片只换 HAL 实现或构造期探测档位, 不改业务。
//  本实现为"软件仿真后端", 生产替换为 librga / rockchip_mpp / librknnrt 绑定。
// ————————————————————————————————————————————————
class IPlatformHal {
public:
    virtual ~IPlatformHal() = default;
    virtual PlatformId soc() const = 0;
    // S-3: 本机 NPU 核数。检测单元按线程 lazily 申请 RKNN 上下文时, 用此值对核号取模轮询绑核。
    //   RK3588=3 核 NPU; RK3576/RK3568=1 核。生产可从 device-tree / rknn 查询覆盖。
    virtual int npuCoreCount() const {
        switch (soc()) {
            case PlatformId::RK3588: return 3;
            case PlatformId::RK3576: return 1;
            case PlatformId::RK3568: return 1;
            default:                 return 1;
        }
    }
    // 缩放/格式转换(仿真: 把输入槽按"缩小+标记"写入输出槽)
    virtual int rgaTransform(const FrameHandle& in, int w, int h, FrameHandle& out, FrameBlockPool& pool) = 0;
    virtual int mppDecode(const void* pkt, std::size_t len, FrameHandle& out, FrameBlockPool& pool) = 0;
    virtual int npuRun(int modelId, const FrameHandle& in, std::vector<Detection>& out, FrameBlockPool& pool) = 0;
    virtual int serialOpen(const std::string& dev, int baud) = 0;
    virtual int gpioSet(int pin, int level) = 0;
};
class RockchipHal final : public IPlatformHal {
public:
    explicit RockchipHal(PlatformId soc = PlatformId::RK3588) : soc_(soc) {}   // 生产: 读 device-tree 探测
    PlatformId soc() const override { return soc_; }
    int rgaTransform(const FrameHandle& in, int w, int h, FrameHandle& out, FrameBlockPool& pool) override;
    int mppDecode(const void* pkt, std::size_t len, FrameHandle& out, FrameBlockPool& pool) override;
    int npuRun(int modelId, const FrameHandle& in, std::vector<Detection>& out, FrameBlockPool& pool) override;
    int serialOpen(const std::string&, int) override { return 0; }
    int gpioSet(int, int) override { return 0; }
private:
    PlatformId soc_ = PlatformId::RK3588;
};

} // namespace iotbox

#endif // IOTBOX_DRIVER_H
