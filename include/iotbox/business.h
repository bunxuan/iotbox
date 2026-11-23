// business.h — L2 业务层。上层=编排者(只发号施令); 下层=三大能力服务(流媒体/AI检测/设备控制)。
//
// 每个服务封成一个 IWorkerUnit：单线程起步, resizeThreads 预留线程池;
//   唯有 DetectUnit(AI 目标检测)天生多线程(多 NPU 核/多模型), 但用同一 IWorkerUnit 抽象。
// 策略与机制分离：InspectionOrchestrator 只决定"做什么"(走到哪、看哪、何时判定),
//   StreamService/DetectUnit/DeviceControlService 与各 IDevice 只负责"怎么做"。
//
// 帧的跨单元流转：Task(Message) 里只带 8 字节 FrameHandle；帧本体始终在 L3 帧池。
//   引用纪律(demo 采用): 生产者 grab(refs=1) -> retain 后入队再 release 本地句柄
//   (refs 仍=1, 交给队列的消费者) -> 消费者用完 release(refs=0 回池)。
//   多消费者共享同一帧则各自 retain/release(见《交互下钻设计.md》§1)。
#ifndef IOTBOX_BUSINESS_H
#define IOTBOX_BUSINESS_H

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "iotbox/common.h"
#include "iotbox/queues.h"
#include "iotbox/runtime.h"
#include "iotbox/driver.h"
#include "iotbox/presentation.h"
#include "iotbox/preset_align.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  帧句柄 / 检测结果 在 Message 里的打包(仅 8 字节句柄或几个字段, 不搬大帧)
// ————————————————————————————————————————————————
void        packHandle(Message& m, const FrameHandle& h);   // 句柄 -> payload.bytes
FrameHandle unpackHandle(const Message& m);                 // payload.bytes -> 句柄
void        packDetection(Message& m, DeviceId dev, const Detection& d);  // 结果 -> payload.json
Detection   unpackDetection(const Message& m);

// ————————————————————————————————————————————————
//  巡检数据模型(JSON 可序列化)
// ————————————————————————————————————————————————
// 预置位状态：自动对齐只能产出 DRAFT，绝不直接覆盖正式表。
// 正式表里的预置位默认 CONFIRMED（手写配置/人工确认过的），语义不变。
enum class PresetStatus { DRAFT, CONFIRMED };

struct Preset {
    std::string  id;
    std::string  name;
    double       pan = 0, tilt = 0, zoom = 0;
    PresetStatus status = PresetStatus::CONFIRMED;
};struct Waypoint { DeviceId deviceId = 0; std::string presetId; int dwellMs = 3000; int frames = 3;
                  JsonPtr focusParams; };                  // 巡检路径中的一个驻留点
struct Route    { std::string id; std::vector<Waypoint> waypoints; };  // 一条巡检路线
struct InspectionTask {
    Route route;
    std::string schedule;              // cron 或触发条件
    std::vector<DeviceId> cameraSet;   // 本次涉及的相机
    JsonPtr alarmPolicy;               // 本次采用的告警策略
};

// ————————————————————————————————————————————————
//  上层 · 编排辅助器
// ————————————————————————————————————————————————
class PresetManager final {                    // 预置位表(设备 -> 一组预置位)
public:
    void setPreset(DeviceId, const Preset&);
    const Preset* find(DeviceId, const std::string& presetId) const;
    bool gotoPreset(DeviceId, const std::string& presetId);   // -> PtzDevice.control(GOTO_PRESET)
    void bindPtz(DeviceId cam, DeviceId ptz) { camPtz_[cam] = ptz; }  // 相机与云台的从属关系
    DeviceId ptzFor(DeviceId cam) const {                              // 查该相机对应云台(无则返回 0)
        auto it = camPtz_.find(cam); return it == camPtz_.end() ? 0 : it->second;
    }

    // —— 自动对齐产出：只进 DRAFT 区，与正式表同表不同态，确认后才生效 ——
    // 返回生成的候选 id；同名/同参数重复产出时复用已有 id，避免候选表无限膨胀。
    std::string addDraft(DeviceId cam, const Preset& p);
    bool        confirm(DeviceId cam, const std::string& id);
    std::size_t candidateCount(DeviceId cam) const;
private:
    std::unordered_map<DeviceId, std::vector<Preset>> table_;   // 预置位表
    std::unordered_map<DeviceId, DeviceId> camPtz_;             // 相机 -> 其云台设备
};

class StreamParamManager final {               // 取流参数装配
public:
    // 设定从 NVR/摄像头取哪路/码流/分辨率/时段 -> 目标设备.configure(mediaParams)
    bool configureSource(DeviceId, const JsonPtr& mediaParams);
};

class PolicyEngine final {                     // 告警策略(演示: 类别->是否告警 + 分数门限)
public:
    void addRule(const std::string& label, float minScore);   // 命中该类别且分数达标即告警
    bool evaluate(const Detection& det) const;                // 命中规则返回 true
    std::size_t ruleCount() const { return rules_.size(); }
private:
    struct Rule { std::string label; float minScore; };
    std::vector<Rule> rules_;
};

// 巡检执行的阶段(编排状态机的状态)
enum class InspPhase { IDLE, MOVING, CAPTURING, DETECTING, DONE };

// 前向声明: InspectionOrchestrator 用指针持有控制服务, 而服务在本文件后半才定义。
// 不加这一行, GCC 会把它当成未声明类型(int*)。
class DeviceControlService;

// ————————————————————————————————————————————————
//  上层 · 编排者(单线程 actor)
//  收外部指令(cmd/inspection) -> 走到预置位 -> 令取流 -> 收检测结果 -> 判定 -> 联动/落盘
// ————————————————————————————————————————————————
class InspectionOrchestrator final : public WorkerUnitBase {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager& rt) override;             // 建输入队列 + 订阅检测回流
    void   handleNow(Task& t) override;                   // 统一处理入口(cmd/inspection 或 evt/detect)
    void   submitTask(const InspectionTask&);             // 外部注入一个巡检任务(演示直接调用)
    void   onDetection(const Detection&);                 // 结果 -> 策略 -> 联动/上报/落盘

    // 装配期依赖注入(显式布线, 便于阅读依赖方向)
    void attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                class StreamService* stream, class DetectUnit* detect,
                DeviceControlService* control, class StorageUnit* evStore);

    // —— 装配期配置辅助(供 boot 灌入预置位/云台映射/告警规则) ——
    void addPreset(DeviceId cam, const Preset& p) { presets_.setPreset(cam, p); }
    void bindPtz(DeviceId cam, DeviceId ptz)      { presets_.bindPtz(cam, ptz); }
    void addAlarmRule(const std::string& label, float minScore) { policy_.addRule(label, minScore); }

    // —— 预置位自动对齐：与巡检并列的独立任务入口 ——
    // 不塞进 runInspection 的原因：巡检状态机是 MOVING/CAPTURING/DETECTING(取几帧看有没有人)，
    // 对齐状态机是 ALIGNING/ZOOMING/CONVERGED(一步步逼近目标)，两者的"进度"含义完全不同。
    // 共用同一个编排者，是为了共用设备控制能力与消息入口，不是为了共用状态。
    void              submitPresetAlign(const PresetAlignTask& t);
    void              attachAlign(PresetAlignController* c) { align_ = c; }
    PresetAlignPhase  presetAlignPhase() const { return alignPhase_; }
    PresetAlignResult lastPresetAlignResult() const { return alignResult_; }
    int               presetAlignSteps() const { return alignSteps_; }
    std::size_t       presetCandidates(DeviceId cam) const { return presets_.candidateCount(cam); }

    InspPhase phase() const { return phase_; }
    std::size_t alarms() const { return alarmCount_; }
private:
    void runInspection(const InspectionTask& t);          // 逐 waypoint 推进(demo 内同步驱动)

    // —— 对齐推进：一次一步，自投递驱动；返回 false 表示已结束 ——
    void runPresetAlign();                                // 第 0 步：起控制器 + 投递首条 progress
    void onPresetAlignProgress();                         // 第 N 步：tick + 继续投递 / 收尾
    void finishPresetAlign(const PresetAlignResult& r);    // 落候选预置位 + 发布结果

    UnitId        id_ = 0;
    RuntimeManager* rt_ = nullptr;
    DeviceManager*  devices_ = nullptr;
    IMessageBus*    bus_ = nullptr;
    StreamService*  stream_ = nullptr;
    DetectUnit*     detect_ = nullptr;
    DeviceControlService* control_ = nullptr;
    StorageUnit*    evStore_ = nullptr;        // 事件落盘单元
    PresetAlignController* align_ = nullptr;   // 非拥有：装配根注入

    PresetManager      presets_;
    StreamParamManager streamParams_;
    PolicyEngine       policy_;

    // 两类任务各自的 pending 槽：submit 只写自己的槽，互不覆盖。
    // 注意：这是"一次只跑一个同类任务"的简化，不做 taskId 排队(真机接外部下发时应改成队列)。
    InspectionTask  pending_;                 // 巡检任务
    PresetAlignTask pendingPresetAlign_;      // 对齐任务（提交槽）
    // 运行槽：runPresetAlign 时从提交槽固化。否则运行期再 submit 一次，
    // 正在跑的这次会在收尾时读到新任务的 presetName/cameraId，产出错的候选。
    PresetAlignTask runningPresetAlign_;

    InspPhase  phase_ = InspPhase::IDLE;
    std::size_t alarmCount_ = 0;

    PresetAlignPhase  alignPhase_ = PresetAlignPhase::IDLE;
    PresetAlignResult alignResult_;
    int               alignSteps_ = 0;
};

// ————————————————————————————————————————————————
//  下层 · 帧预处理 / 后处理(在 StreamService 线程内, 经 HAL 调用 RGA)
// ————————————————————————————————————————————————
struct FrameMeta { int width = 0, height = 0; std::int64_t pts = 0; };
class FramePreprocessor final {
public:
    // RGA: 缩放/裁剪/NV12->RGB。成功产出 out(新槽), 失败返回 false。
    bool run(const FrameHandle& in, FrameHandle& out, IPlatformHal* hal, FrameBlockPool& pool);
};
class FramePostprocessor final {
public:
    void annotate(const FrameHandle& frame, const Detection& det);   // 画框/文字(仿真: 标记)
    void slice(const FrameHandle& roi, ByteBuffer& out);             // ROI 切片 -> 字节
};

class IStreamService {
public:
    virtual ~IStreamService() = default;
    virtual bool requestCapture(DeviceId, int frames) = 0;   // 请某设备取 N 帧送检
};
class StreamService final : public WorkerUnitBase, public IStreamService {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;
    bool   requestCapture(DeviceId, int frames) override;    // 投递一个 capture 任务到自身队列
    void   handleNow(Task&) override;                        // 直通/队列共用: 取帧->预处理->送检
    void   attach(IFrameSource* src, FrameBlockPool* pool, IPlatformHal* hal,
                  DetectUnit* detect);                       // 注入帧源/帧池/HAL/下游检测

    std::size_t framesPumped() const { return pumped_; }
private:
    UnitId         id_ = 0;
    IFrameSource*  src_ = nullptr;      // 取帧入口(即相机/NVR 虚拟设备)
    FrameBlockPool* pool_ = nullptr;    // 帧池(引用计数/回收在此)
    IPlatformHal*  hal_ = nullptr;      // RGA/MPP 加速
    DetectUnit*    detect_ = nullptr;   // 下游: 检测单元
    FramePreprocessor pre_;
    FramePostprocessor post_;
    DeviceId       device_ = 0;         // 当前服务的设备(单路演示)
    std::size_t    pumped_ = 0;         // 累计泵出的帧数
};

// ————————————————————————————————————————————————
//  下层 · AI 目标检测(唯一多线程单元; 同 IWorkerUnit 抽象, initThreads=N)
// ————————————————————————————————————————————————
class RknnInferenceEngine final {         // 一个 RKNN 上下文(绑定某个 NPU 核)
public:
    bool load(const std::string& modelPath, int coreId);   // rknn_init, 绑 NPU 核
    bool infer(IPlatformHal* hal, const FrameHandle& in, std::vector<Detection>& out, FrameBlockPool& pool);
    int  core() const { return coreId_; }
private:
    std::string model_;                    // 模型路径(演示仅记录)
    int modelId_ = -1;                     // 句柄化模型 id(仿真)
    int coreId_  = 0;                      // 绑定的 NPU 核号
};

class IObjectDetector {
public:
    virtual ~IObjectDetector() = default;
    virtual void detect(const FrameHandle&, std::vector<Detection>& out) = 0;
};
class DetectUnit final : public WorkerUnitBase, public IObjectDetector {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;              // 探测 NPU 核数; 引擎改按需创建
    int    start() override;                            // resizeThreads(profile.thread.initThreads)
    void   detect(const FrameHandle&, std::vector<Detection>&) override;  // 同步单次检测(旁路, 加锁串行)
    void   handleNow(Task&) override;                   // 每线程 lazily 绑一个专属 RKNN 上下文并行消费一帧

    // 注入依赖, 并接线背压丢帧钩子(S-2): 检测输入队列满而静默丢弃某帧时, 自动归还其帧槽,
    //   否则被丢任务持有的引用会永久漏出帧池(池耗尽)。
    void   attach(FrameBlockPool* pool, IPlatformHal* hal, InspectionOrchestrator* orch, DeviceId dev);
    std::size_t detections() const { return detections_.load(); }
private:
    // ★ S-3(RK3588 适配): RKNN context 非线程安全, 多线程共用同一 context 会在 NPU 上串扰/崩溃。
    //   旧实现用固定 engines_ 数组 + nextEngine_%size(), 一旦真实工作线程数 > 数组长度,
    //   就有两个线程摸到同一个 context。改为用户线程首次进 handleNow 时 lazily new 一个专属
    //   engine(thread_local), 引擎数天然 == 活跃线程数, 永不共享; 核号用原子游标对 coreCount_ 取模
    //   轮询分配(线程数可多于核数, 多余线程时分复用同一核, 但仍各持独立 context)。
    UnitId         id_ = 0;
    FrameBlockPool* pool_ = nullptr;
    IPlatformHal*   hal_  = nullptr;
    InspectionOrchestrator* orch_ = nullptr;   // 结果回流目标(向编排者投递)
    DeviceId        device_ = 0;                // 结果归属设备
    std::string     modelPath_ = "models/yolo.rknn";   // 模型路径(演示; 每个 lazily 引擎都 load 它)
    int             coreCount_ = 1;             // SoC NPU 核数(RK3588=3/RK3568=1), init 时向 HAL 探测
    std::atomic<std::size_t> coreCursor_{0};    // 线程首绑 engine 时的核号轮询游标
    std::mutex               bypassMtx_;        // 串行化 detect() 旁路同步检测(非流水线)
    std::unique_ptr<RknnInferenceEngine> bypass_;   // 仅供 detect() 用的独立上下文
    std::atomic<std::size_t> detections_{0};    // 累计检测数
};

// ————————————————————————————————————————————————
//  下层 · 设备控制服务(单线程单元; 读传感器/控执行器经 DeviceManager 取 IDevice)
//  写类指令经本单元串行化(commandQueue_), 防并发对同一设备的竞态下发。
// ————————————————————————————————————————————————
class IDeviceControlService {
public:
    virtual ~IDeviceControlService() = default;
    virtual int readSensor(DeviceId, MetricsSnapshot&) = 0;
    virtual int control(DeviceId, const std::string& action, double pan, double tilt, double zoom) = 0;
};
class DeviceControlService final : public WorkerUnitBase, public IDeviceControlService {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;
    int    readSensor(DeviceId, MetricsSnapshot&) override;    // 从设备无锁快照读
    int    control(DeviceId, const std::string& action, double pan, double tilt, double zoom) override;
    void   handleNow(Task&) override;                          // 消费串行化下来的控制指令
    void   attach(DeviceManager* dev) { devices_ = dev; }
private:
    UnitId         id_ = 0;
    DeviceManager* devices_ = nullptr;   // 虚拟设备注册表(取 IDevice)
};

} // namespace iotbox

#endif // IOTBOX_BUSINESS_H
