// common.h — 全系统共享的基础类型、统一消息模型与统一资源结构(ResourceProfile)
//
// 定位：方案C(媒体即设备) 的"公共契约层"。这里放的是被三层反复引用、且必须全局一致
//       的东西：ID/句柄、枚举、归一消息 Message、以及分档资源画像 ResourceProfile。
//       任何跨层传递的数据都应能用本文件的类型表达，避免层间出现私有结构。
//
// 设计要点：
//   1) 结构统一、数值分档：所有单元用同一个 ResourceProfileSet 描述，芯片差异只改数值。
//   2) 显式枚举、禁裸 int：队列模式/丢弃策略/权限等都以 enum class 表达，编译期防错。
//   3) 零拷贝句柄思想：队列里只传 FrameHandle/句柄，大帧本体永远待在 L3 帧池。
//
// 目标：C++17，仅依赖标准库，可独立编译。
#ifndef IOTBOX_COMMON_H
#define IOTBOX_COMMON_H

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <functional>

#include "iotbox/json.h"   // Json/JsonPtr 的完整定义（配置树、结构化载荷的通用载体）

namespace iotbox {

// ————————————————————————————————————————————————
//  通用 ID 与句柄：用不同的整型宽度区分语义，也便于日志中一眼分辨
// ————————————————————————————————————————————————
using UnitId       = std::uint32_t;   // 业务单元编号（IWorkerUnit）
using DeviceId     = std::uint64_t;   // 虚拟设备编号（全局唯一，跨重启稳定）
using EndpointId   = std::uint64_t;   // 表示层端点编号（一个 Server/Client 一个）
using ConnId       = std::uint64_t;   // 连接/会话编号（端点内的一条 TCP/MQTT 连接）
using MsgId        = std::uint64_t;   // 消息全局单调编号（用于追踪/去重/回序）
using BufferHandle = std::uint64_t;   // 缓冲/内存块句柄（RuntimeManager 侧记账用）
using ThreadHandle = std::uint64_t;   // 线程句柄（RuntimeManager 领取/归还线程）

// 帧句柄：队列里只传这个 8 字节小结构，绝不把 MB 级大帧塞进队列(硬规约#1)。
//   index —— FrameBlockPool 内的槽位下标；
//   epoch —— 该槽位的"代数"，每次被重新分配就 +1，用于识别"陈旧句柄"防止 ABA 误用；
//   以 epoch!=0 作为"句柄有效"的判据（0 保留表示空句柄）。
struct FrameHandle {
    std::uint32_t index = 0;   // 池内槽位
    std::uint32_t epoch = 0;   // 版本号, 防句柄复用错读
    explicit operator bool() const { return epoch != 0; }
};

// ————————————————————————————————————————————————
//  枚举：全系统显式枚举，语义自解释
// ————————————————————————————————————————————————
enum class MsgType     { EVENT, COMMAND, REPLY, HEARTBEAT };        // 消息四态
enum class ProtocolId  { MQTT, HTTP, WEBSOCKET, PRIVATE_TCP,        // L1 信令协议
                         RTSP, GB28181, ONVIF };                    // L3 媒体/现场协议
enum class DeviceType  { CAMERA, NVR, PTZ, SENSOR, ACTUATOR, CHANNEL };
enum class DeviceState { ONLINE, OFFLINE, FAULT, UNKNOWN };
enum class LinkKind    { DIRECT, QUEUE };                           // 链路两模
enum class LinkMode    { AUTO, PREFER_DIRECT, FORCE_QUEUE };        // 选路倾向
enum class QueueMode   { SPSC, MPMC };                              // 队列并发形态
enum class DropPolicy  { DISCARD_OLDEST, DISCARD_NEWEST, BLOCK };   // 背压策略显式(硬规约#5)
enum class ScaleMode   { NONE, WATERMARK, LOAD };                   // 线程自动伸缩依据
enum class Permission  { NONE, READ, CONTROL, OPERATOR, ADMIN };    // RBAC 五级角色
enum class PlatformId  { RK3568, RK3576, RK3588, GENERIC };         // 芯片档位

// 业务单元种类：装配与画像都按这个枚举给每个单元配一份 profile
enum class UnitKind {
    PRESENTATION, ORCHESTRATOR, STREAM, DETECT, CONTROL,
    STORAGE_TS, STORAGE_MEDIA, STORAGE_LOG
};

// 通用字节缓冲：编解码字节流、ROI 切片输出等跨层共用的小载体
struct ByteBuffer { std::vector<std::uint8_t> data; };

// ————————————————————————————————————————————————
//  统一消息模型：L1 把所有信令协议解析后都归一成 Message，
//  上层完全不感知原始协议(MQTT/HTTP/WS/TCP 的差异止步于 L1)。
// ————————————————————————————————————————————————
struct Payload {
    std::string               topic;    // 归一主题, 如 evt/detect / cmd/inspection / evt/alarm
    std::vector<std::uint8_t> bytes;    // 二进制载荷(例如帧句柄的序列化、切片 JPEG)
    JsonPtr                   json;     // 结构化载荷(指令参数、检测框列表等)
};

struct Message {
    MsgId        id        = 0;                 // 全局消息号（由发布端或总线赋）
    MsgType      type      = MsgType::EVENT;    // 事件/指令/应答/心跳
    EndpointId   source    = 0;                 // 来源端点（0 表示内部产生）
    ProtocolId   origin    = ProtocolId::MQTT;  // 原始协议（溯源用，不影响后续处理）
    std::int64_t timestamp = 0;                 // 产生时刻（毫秒 epoch）
    Payload      payload;                       // 载荷
};

// 语义别名：从消息流视角，指令、事件、单元间工作项都是 Message，
//          这样任何 ILink/IQueue 都能承载它们，无需为每种语义造新队列类型。
using Command = Message;   // 指令即 type==COMMAND 的 Message
using Event   = Message;   // 事件即 type==EVENT 的 Message
using Task    = Message;   // 单元之间投递的工作项，现阶段复用 Message

// 一次目标检测结果：由 HAL.npuRun / DetectUnit 产出，供 PolicyEngine 判定、Orchestrator 联动、
// Postprocessor 画框。放在 common 层是为了让 driver.h(HAL) 与 business.h(编排/策略) 都能引用同一份。
struct Detection {
    DeviceId    device = 0;    // 产生该结果的设备(相机/NVR)
    std::string label;         // 类别名(如 person / helmet / smoke)
    float       score = 0.f;   // 置信度 [0,1]
    float       x = 0, y = 0, w = 0, h = 0;   // 归一化包围盒(相对帧宽高)
};

// ————————————————————————————————————————————————
//  统一资源结构：一个单元的"队列 + 线程 + 选路"三要素画像。
//  硬规约#2/#3/#4：块大小取 2 的幂、生产者/消费者各占 cache 线、
//                 用水位替代无限增长、背压策略显式枚举 —— 全部落在这里的数值上。
// ————————————————————————————————————————————————
struct QueueProfile {
    std::uint32_t blockSize = 1024;          // 块数组每块容量，建议 2 的幂(硬规约#2)
    std::uint32_t maxBlocks = 0;             // 块数封顶，0=不封顶(不推荐)；分档给出防 OOM
    std::uint32_t lowWater  = 0;             // 低水位：回收空块 / 可减线程的触发线
    std::uint32_t highWater = 0;             // 高水位：背压 / 丢帧 / 增线程的触发线
    DropPolicy    drop      = DropPolicy::BLOCK;  // 队满策略：丢旧/丢新/阻塞(硬规约#5)
};

struct ThreadProfile {
    std::uint32_t initThreads = 1;           // 起步线程数：单线程单元=1，Detect=N
    std::uint32_t maxThreads  = 1;           // 线程池扩展上限(预留 resizeThreads 用)
    ScaleMode     autoScale   = ScaleMode::NONE;  // 是否随负载自动增减线程
};

// 按输入队列水位自动伸缩线程的策略(RuntimeManager 周期评估)
struct ScalePolicy {
    std::uint32_t highWaterToGrow  = 0;      // 水位高于此 -> acquireThreads(+step)
    std::uint32_t lowWaterToShrink = 0;      // 水位低于此 -> releaseThreads(-step)
    std::uint32_t step             = 1;      // 每次增减的线程数
    std::uint32_t maxThreads       = 1;      // 该单元允许的最大线程数(总闸)
};

// 单个单元的完整画像
struct UnitProfile {
    UnitKind      kind        = UnitKind::PRESENTATION;
    QueueProfile  queue;                      // 缓冲侧
    ThreadProfile thread;                     // 线程侧
    LinkMode      defaultLink = LinkMode::AUTO;  // 到下游的默认选路倾向
};

// 整套画像：每个单元一份、结构完全一致；芯片差异只体现在数值(块大小/封顶/线程数)。
// 这就是"分档只换数据、不换代码"的落点：RuntimeManager 全程只认这个结构。
struct ResourceProfileSet {
    PlatformId platform = PlatformId::GENERIC;
    UnitProfile presentation, orchestrator, stream, detect,
                control, storageTs, storageMedia, storageLog;
};

// ————————————————————————————————————————————————
//  画像提供者：四级覆盖链 代码默认 < 平台档位 < 配置文件 < 运行期下发，
//  四级最终都收敛成同一个 ResourceProfileSet，便于热替换与灰度。
// ————————————————————————————————————————————————
class IProfileProvider {
public:
    virtual ~IProfileProvider() = default;
    virtual ResourceProfileSet forPlatform(PlatformId p) const = 0;
};

// 内置默认档：RK3568(小内存, 减半) / RK3588(全量)。结构一致，只换数值。
class DefaultProfileProvider final : public IProfileProvider {
public:
    ResourceProfileSet forPlatform(PlatformId p) const override {
        ResourceProfileSet s;
        s.platform = p;
        const bool small = (p == PlatformId::RK3568);
        const std::uint32_t blk = small ? 256u : 1024u;   // 块大小(2 的幂)
        const std::uint32_t cap = small ? 8u   : 24u;     // 队列封顶块数
        // 统一的调参 lambda：把"结构一致、数值分档"这件事收敛到一处，避免散点魔数
        auto tune = [&](UnitProfile& u, DropPolicy d, std::uint32_t initT) {
            u.queue.blockSize = blk; u.queue.maxBlocks = cap;
            u.queue.highWater = cap * blk * 3 / 4;   // 75% 处触发高水位
            u.queue.lowWater  = cap * blk / 8;       // 12.5% 处触发低水位
            u.queue.drop = d; u.thread.initThreads = initT;
            u.thread.maxThreads = small ? initT + 1 : initT * 2;
        };
        tune(s.presentation, DropPolicy::DISCARD_OLDEST, 1);
        tune(s.orchestrator, DropPolicy::BLOCK,          1);   // 指令不丢 -> 阻塞
        tune(s.stream,       DropPolicy::DISCARD_OLDEST, 1);   // 实时预览 -> 丢旧保新
        tune(s.detect,       DropPolicy::DISCARD_OLDEST, small ? 2u : 3u); // 唯一多线程单元
        tune(s.control,      DropPolicy::BLOCK,          1);   // 控制指令不丢
        tune(s.storageTs,    DropPolicy::BLOCK,          1);
        tune(s.storageMedia, DropPolicy::DISCARD_NEWEST, 1);   // 存储来不过来就丢新, 保护已有
        tune(s.storageLog,   DropPolicy::BLOCK,          1);
        return s;
    }
};

} // namespace iotbox

#endif // IOTBOX_COMMON_H
