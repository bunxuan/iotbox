// business.cpp — L2 业务层实现：句柄打包 / 编排状态机 / 流媒体取帧 / 多线程检测 / 设备控制
#include "iotbox/business.h"
#include "iotbox/data.h"     // StorageUnit 的 post 在编排联动里被调用, 需要其完整定义

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace iotbox {

// ==================================================================
//  句柄 / 检测结果 与 Message 的互转(只搬 8 字节句柄或几个标量, 从不搬大帧)
// ==================================================================
void packHandle(Message& m, const FrameHandle& h) {
    m.payload.bytes.resize(8);
    std::memcpy(m.payload.bytes.data(),     &h.index, 4);   // 前 4 字节: 槽下标
    std::memcpy(m.payload.bytes.data() + 4, &h.epoch, 4);   // 后 4 字节: 代数
}
FrameHandle unpackHandle(const Message& m) {
    FrameHandle h;                                          // 默认 {0,0}=空句柄
    if (m.payload.bytes.size() >= 8) {
        std::memcpy(&h.index, m.payload.bytes.data(),     4);
        std::memcpy(&h.epoch, m.payload.bytes.data() + 4, 4);
    }
    return h;
}
static JsonPtr detectionToJson(DeviceId dev, const Detection& d) {
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["label"]  = Json(d.label);
    j["score"]  = Json(static_cast<double>(d.score));
    j["x"] = Json(d.x); j["y"] = Json(d.y); j["w"] = Json(d.w); j["h"] = Json(d.h);
    return makeJson(std::move(j));
}
void packDetection(Message& m, DeviceId dev, const Detection& d) {
    m.type = MsgType::EVENT;
    m.payload.json = detectionToJson(dev, d);
}
Detection unpackDetection(const Message& m) {
    Detection d;
    if (m.payload.json) {
        const Json& j = *m.payload.json;
        d.device = static_cast<DeviceId>(j["device"].asInt(0));
        d.label  = j["label"].asString("");
        d.score  = static_cast<float>(j["score"].asNumber(0));
        d.x = static_cast<float>(j["x"].asNumber(0)); d.y = static_cast<float>(j["y"].asNumber(0));
        d.w = static_cast<float>(j["w"].asNumber(0)); d.h = static_cast<float>(j["h"].asNumber(0));
    }
    return d;
}

// ==================================================================
//  PresetManager / StreamParamManager / PolicyEngine
// ==================================================================
void PresetManager::setPreset(DeviceId d, const Preset& p) { table_[d].push_back(p); }
const Preset* PresetManager::find(DeviceId d, const std::string& id) const {
    auto it = table_.find(d);
    if (it == table_.end()) return nullptr;
    for (const auto& p : it->second) if (p.id == id) return &p;
    return nullptr;
}
bool PresetManager::gotoPreset(DeviceId, const std::string&) {
    // 真正的下发由编排者经 DeviceControlService 完成(此处仅表示"预置位存在")
    return true;
}

// —— 候选预置位：自动对齐的产物只能落在这里，进不了正式表 ——
std::string PresetManager::addDraft(DeviceId cam, const Preset& p) {
    auto& v = table_[cam];

    // 同一机位重复产出的候选复用已有 id：否则每跑一次对齐就多一条，候选表很快没法看
    for (const auto& e : v) {
        if (e.status == PresetStatus::DRAFT && e.name == p.name &&
            std::fabs(e.pan - p.pan) < 0.5 &&
            std::fabs(e.tilt - p.tilt) < 0.5 &&
            std::fabs(e.zoom - p.zoom) < 0.05) {
            return e.id;
        }
    }

    Preset np = p;
    np.status = PresetStatus::DRAFT;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "draft-%s-%zu", p.name.c_str(), v.size() + 1);
    np.id = buf;
    v.push_back(np);
    return np.id;
}

bool PresetManager::confirm(DeviceId cam, const std::string& id) {
    auto it = table_.find(cam);
    if (it == table_.end()) return false;
    for (auto& e : it->second) {
        if (e.id == id) { e.status = PresetStatus::CONFIRMED; return true; }
    }
    return false;
}

std::size_t PresetManager::candidateCount(DeviceId cam) const {
    auto it = table_.find(cam);
    if (it == table_.end()) return 0;
    std::size_t n = 0;
    for (const auto& e : it->second) if (e.status == PresetStatus::DRAFT) ++n;
    return n;
}

bool StreamParamManager::configureSource(DeviceId, const JsonPtr&) { return true; }

void PolicyEngine::addRule(const std::string& label, float minScore) { rules_.push_back(Rule{label, minScore}); }
bool PolicyEngine::evaluate(const Detection& det) const {
    for (const auto& r : rules_)
        if (r.label == det.label && det.score >= r.minScore) return true;   // 类别匹配且达分
    return false;
}

// ==================================================================
//  InspectionOrchestrator(编排者)
// ==================================================================
void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    WorkerUnitBase::init(rt);                 // 建本单元输入队列
    // 默认策略: 检出 person 且置信度>=0.6 即告警(演示)
    if (policy_.ruleCount() == 0) policy_.addRule("person", 0.6f);
}
void InspectionOrchestrator::attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                                    StreamService* stream, DetectUnit* detect,
                                    DeviceControlService* control, StorageUnit* evStore) {
    rt_ = &rt; devices_ = dev; bus_ = bus;
    stream_ = stream; detect_ = detect; control_ = control; evStore_ = evStore;
}
void InspectionOrchestrator::submitTask(const InspectionTask& t) {
    pending_ = t;                              // 富结构暂存, 不入队序列化
    Task msg; msg.type = MsgType::COMMAND; msg.payload.topic = "cmd/inspection";
    post(msg);                                 // 触发: 投进编排者自身输入队列
}

// ==================================================================
//  预置位自动对齐 —— 独立任务入口
//
//  形状和 submitTask 一样(暂存 + 投一条 topic 触发)，但状态机完全是另一套：
//    巡检:   MOVING -> CAPTURING -> DETECTING (取 N 帧看有没有目标)
//    对齐:   ALIGNING -> ZOOMING -> CONVERGED (一步步逼近，每步由上一帧的结果决定)
//  共用编排者只是为了共用设备控制与消息入口，不是为了共用状态。
// ==================================================================
void InspectionOrchestrator::submitPresetAlign(const PresetAlignTask& t) {
    pendingPresetAlign_ = t;                   // 只写自己的槽，不碰 pending_
    Task msg; msg.type = MsgType::COMMAND; msg.payload.topic = "cmd/preset-align";
    post(msg);
}

void InspectionOrchestrator::runPresetAlign() {
    alignSteps_  = 0;
    alignResult_ = PresetAlignResult{};
    runningPresetAlign_ = pendingPresetAlign_;  // 固化本次任务，避免运行期再 submit 把参数换掉

    if (!align_) {
        PresetAlignResult r;
        r.reason = "未注入 PresetAlignController";
        finishPresetAlign(r);
        return;
    }

    alignPhase_ = PresetAlignPhase::ALIGNING;
    align_->start(runningPresetAlign_);
    onPresetAlignProgress();                    // 先同步推第一步，省一次空投递
}

// 一次一步：tick 只做"取一帧 -> 算误差 -> 动一下"，绝不阻塞。
// 之所以不让控制器一把跑完：本函数跑在编排者(单线程 actor)上，
// 一把跑完的话 cmd/inspection 与 evt/detect 会全部堵在输入队列里。
void InspectionOrchestrator::onPresetAlignProgress() {
    if (!align_) return;

    PresetAlignObservation obs;
    if (align_->tick(obs)) {
        ++alignSteps_;
        alignPhase_ = obs.phase;

        // 进度只发布、不等待：接前端/日志时订阅这个 topic，闭环不因消费者慢而变慢
        Event e;
        e.type = MsgType::EVENT;
        e.payload.topic = "evt/preset-align-progress";
        if (bus_) bus_->publish(e);

        Task next;
        next.type = MsgType::EVENT;
        next.payload.topic = "evt/preset-align-progress";
        post(next);                             // 自投递：下一轮由 actor 自己取
        return;
    }

    finishPresetAlign(align_->result());
}

void InspectionOrchestrator::finishPresetAlign(const PresetAlignResult& r) {
    alignResult_ = r;
    alignPhase_  = r.ok ? PresetAlignPhase::CONVERGED : PresetAlignPhase::FAILED;

    // 只在成功时产出候选，且只进 DRAFT —— 正式预置位必须由上层/人工确认后覆盖
    if (r.ok && !runningPresetAlign_.presetName.empty()) {
        Preset np;
        np.name = runningPresetAlign_.presetName;
        np.pan  = r.pan;
        np.tilt = r.tilt;
        np.zoom = r.zoom;
        alignResult_.candidatePresetId = presets_.addDraft(runningPresetAlign_.cameraId, np);
    }

    Event e;
    e.type = MsgType::EVENT;
    e.payload.topic = r.ok ? "evt/preset-align-result" : "evt/preset-align-failed";
    if (bus_) bus_->publish(e);
}
void InspectionOrchestrator::handleNow(Task& t) {
    const std::string& topic = t.payload.topic;
    if (topic == "cmd/inspection") {
        runInspection(pending_);
    } else if (topic == "evt/detect") {
        onDetection(unpackDetection(t));       // 检测回流 -> 判定联动
    } else if (topic == "cmd/preset-align") {
        runPresetAlign();                      // 预置位对齐：独立状态机，与巡检互不干扰
    } else if (topic == "evt/preset-align-progress") {
        onPresetAlignProgress();               // 自投递推进：一次一步
    }
}
void InspectionOrchestrator::runInspection(const InspectionTask& t) {
    phase_ = InspPhase::MOVING;
    for (const auto& wp : t.route.waypoints) {
        // 1) 走到预置位: 查相机对应云台, 经控制服务串行下发 goto
        const Preset* p = presets_.find(wp.deviceId, wp.presetId);
        if (p) {
            const DeviceId ptz = presets_.ptzFor(wp.deviceId);
            if (control_ && ptz) control_->control(ptz, "goto", p->pan, p->tilt, p->zoom);
        }
        // 2) 设定取流参数
        streamParams_.configureSource(wp.deviceId, wp.focusParams);
        // 3) 请求取 wp.frames 帧送检(异步: 投进流媒体单元队列)
        phase_ = InspPhase::CAPTURING;
        if (stream_) stream_->requestCapture(wp.deviceId, wp.frames > 0 ? wp.frames : 1);
    }
    phase_ = InspPhase::DETECTING;             // 结果将以 evt/detect 异步回流到 onDetection
}
void InspectionOrchestrator::onDetection(const Detection& d) {
    if (!policy_.evaluate(d)) return;          // 未命中策略 -> 忽略
    ++alarmCount_;
    // 命中: 生成告警事件上总线(供上报/观察) + 落一条事件日志(供倒查)
    Event e; e.type = MsgType::EVENT; e.payload.topic = "evt/alarm";
    e.timestamp = static_cast<std::int64_t>(alarmCount_);
    e.payload.json = detectionToJson(d.device, d);
    if (bus_) bus_->publish(e);
    if (evStore_) {
        Task s = e; s.payload.topic = "store/write";   // 转成落盘任务投存储单元
        evStore_->post(s);
    }
}

// ==================================================================
//  帧预处理 / 后处理
// ==================================================================
bool FramePreprocessor::run(const FrameHandle& in, FrameHandle& out, IPlatformHal* hal, FrameBlockPool& pool) {
    if (!hal) return false;
    // RGA: 缩放/格式转换, 产出新的 out 槽(演示不改变尺寸参数, 生产传目标宽高)
    return hal->rgaTransform(in, 0, 0, out, pool) == 0 && static_cast<bool>(out);
}
void FramePostprocessor::annotate(const FrameHandle&, const Detection&) {
    // 生产: 用 Cairo/RGA 把框画到帧上(demo 省略, 保持零拷贝帧不被破坏)
}
void FramePostprocessor::slice(const FrameHandle& roi, ByteBuffer& out) {
    (void)roi;
    out.data.clear();                          // 生产: 按检测框裁 ROI 编码 JPEG
}

// ==================================================================
//  StreamService(取帧 -> 预处理 -> 送检)
// ==================================================================
void StreamService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
void StreamService::attach(IFrameSource* src, FrameBlockPool* pool, IPlatformHal* hal, DetectUnit* detect) {
    src_ = src; pool_ = pool; hal_ = hal; detect_ = detect;
}
bool StreamService::requestCapture(DeviceId dev, int frames) {
    device_ = dev;
    Task t; t.type = MsgType::COMMAND; t.payload.topic = "stream/capture";
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["frames"] = Json(static_cast<std::int64_t>(frames));
    t.payload.json = makeJson(std::move(j));
    return post(t) == 0;                        // 投进自身队列, 由本单元线程处理
}
void StreamService::handleNow(Task& t) {
    if (t.payload.topic != "stream/capture" || !src_ || !pool_ || !detect_) return;
    const int frames = t.payload.json ? static_cast<int>((*t.payload.json)["frames"].asInt(1)) : 1;
    for (int i = 0; i < frames; ++i) {
        FrameHandle raw;
        if (!src_->grab(raw, 0)) break;         // 池空则丢弃本轮(背压, 硬规约#5)
        // 预处理: RGA 产出新的 proc 槽
        FrameHandle proc;
        const bool ok = pre_.run(raw, proc, hal_, *pool_);
        pool_->release(raw);                     // raw 已被 proc 取代 -> 归还(refs0 回池)
        if (!ok) continue;
        // 交给检测: retain 后入队, 再 release 本地句柄 —— 净效果队列里持 1 个引用
        pool_->retain(proc);
        Task d; d.type = MsgType::EVENT; d.payload.topic = "detect/frame";
        packHandle(d, proc);
        detect_->post(d);
        pool_->release(proc);                    // 本地不再持有, 所有权已移交给检测队列
        ++pumped_;
    }
}

// ==================================================================
//  RknnInferenceEngine + DetectUnit(多线程消费同一输入队列)
// ==================================================================
bool RknnInferenceEngine::load(const std::string& modelPath, int coreId) {
    model_ = modelPath; coreId_ = coreId; modelId_ = coreId + 100;   // 仿真: 用核号派生模型 id
    return true;
}
bool RknnInferenceEngine::infer(IPlatformHal* hal, const FrameHandle& in,
                                std::vector<Detection>& out, FrameBlockPool& pool) {
    if (!hal) return false;
    hal->npuRun(modelId_, in, out, pool);       // 前向 + NMS(仿真只读帧产假结果)
    return true;
}
void DetectUnit::init(RuntimeManager& rt) {
    WorkerUnitBase::init(rt);                   // 建输入队列(供多 worker 共同 waitPop)
    // S-3(RK3588 适配): 不再在此预建固定数量引擎。
    //   旧写法按 profile_.thread.initThreads new N 个 engine, 但 init 早于 start()/resizeThreads,
    //   运行期真实线程数可能 > N, 于是多个线程摸到同一 RKNN context -> NPU 上串扰/崩溃。
    //   改由 handleNow 里每个工作线程 lazily 建自己的专属上下文(见下), 引擎数天然 == 活跃线程数。
}
void DetectUnit::attach(FrameBlockPool* pool, IPlatformHal* hal, InspectionOrchestrator* orch, DeviceId dev) {
    pool_ = pool; hal_ = hal; orch_ = orch; device_ = dev;
    // 探测本机 NPU 核数(绑核轮询用); 无 HAL 或异常值兜底为 1。
    coreCount_ = hal ? hal->npuCoreCount() : 1;
    if (coreCount_ < 1) coreCount_ = 1;
    // S-2: 接线背压丢帧钩子 —— detect 输入队列满而按 DropPolicy 静默丢弃某帧任务时,
    //   必须归还该任务持有的帧槽引用, 否则帧池被漏光的引用耗尽, 最终 grab 恒失败(全链路卡死)。
    if (input_) {
        FrameBlockPool* p = pool_;
        input_->setDiscardHook([p](Task& t) {
            if (!p) return;
            const FrameHandle h = unpackHandle(t);
            if (h) p->release(h);            // 仅 detect/frame 带有效句柄; 其它 topic 句柄为空, 跳过
        });
    }
}
int DetectUnit::start() {
    // 唯一天生多线程单元: 按画像 initThreads 起 N 个消费者并行从同一队列取帧
    return resizeThreads(static_cast<int>(profile_.thread.initThreads ? profile_.thread.initThreads : 1u));
}
void DetectUnit::handleNow(Task& t) {
    if (t.payload.topic != "detect/frame" || !pool_) return;
    FrameHandle h = unpackHandle(t);
    // S-3: 每个工作线程首次进入时 lazily 建一个专属 RKNN 上下文(thread_local), 线程结束自动析构。
    //   核号用原子游标对 coreCount_ 取模轮询分配; 线程数多于核数时多余线程时分复用同一核,
    //   但各自持有独立 context, 绝不共享(避免 RKNN 多线程共用 context 的串扰)。
    thread_local std::unique_ptr<RknnInferenceEngine> eng;
    if (!eng) {
        const std::size_t c = coreCursor_.fetch_add(1, std::memory_order_relaxed)
                              % static_cast<std::size_t>(coreCount_);
        eng = std::make_unique<RknnInferenceEngine>();
        eng->load(modelPath_, static_cast<int>(c));   // 绑定第 c 个 NPU 核
    }
    std::vector<Detection> dets;
    eng->infer(hal_, h, dets, *pool_);
    pool_->release(h);                          // 推理读完 -> 归还本帧(若无人共享则回池)
    for (auto& d : dets) {
        Task r; r.payload.topic = "evt/detect";
        packDetection(r, device_, d);
        if (orch_) orch_->post(r);              // 结果回流编排者(经其输入队列, 线程安全)
        detections_.fetch_add(1);
    }
}
void DetectUnit::detect(const FrameHandle& h, std::vector<Detection>& out) {
    if (!pool_) return;
    // 旁路同步检测(非流水线, 低频复核): 用一把锁串行化独占 bypass_ 上下文, 与多线程流水线的
    //   thread_local 引擎互不干扰, 同样保证"一个 context 同一时刻只被一个线程用"。
    std::lock_guard<std::mutex> g(bypassMtx_);
    if (!bypass_) {
        bypass_ = std::make_unique<RknnInferenceEngine>();
        bypass_->load(modelPath_, 0);           // 固定绑 0 核(不参与流水线竞争)
    }
    bypass_->infer(hal_, h, out, *pool_);
    pool_->release(h);
}

// ==================================================================
//  DeviceControlService(读传感器 / 串行化控制下发)
// ==================================================================
void DeviceControlService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
int DeviceControlService::readSensor(DeviceId id, MetricsSnapshot& out) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    out = d->status().metrics;                   // 走无锁快照, 不阻塞设备采集线程
    return 0;
}
int DeviceControlService::control(DeviceId id, const std::string& action,
                                  double pan, double tilt, double zoom) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    // demo 采用同步直通以保证巡检步骤顺序; 生产可改 post() 进 commandQueue_ 串行下发。
    Command cmd; cmd.type = MsgType::COMMAND; cmd.payload.topic = "cmd/device";
    Json a = Json::object();
    a["action"] = Json(action); a["pan"] = Json(pan); a["tilt"] = Json(tilt); a["zoom"] = Json(zoom);
    return d->control(cmd, makeJson(std::move(a)));
}
void DeviceControlService::handleNow(Task& t) {
    // 若走队列化控制路径(生产), 控制指令在此消费并串行执行
    (void)t;
}

} // namespace iotbox
