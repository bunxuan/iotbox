// iotbox.cpp — 应用装配根实现：按依赖方向造对象 -> 注依赖 -> 接总线 -> 起停线程
#include "iotbox/iotbox.h"

namespace iotbox {

// ============================================================
//  boot: 组合根。顺序遵循依赖方向, 后建的可引用先建的。
// ============================================================
void IotBox::boot(const JsonPtr& config, PlatformId soc) {
    // 1) 运行时 + 画像：一次性把"块大小/封顶/线程数"按芯片档定好, 之后只换数据不改代码
    const ResourceProfileSet ps = profiler_.forPlatform(soc);
    runtime_.init(ps);

    // 2) 各单元先 configure(领到画像) 再 init(据画像建队列/引擎)
    orchestrator_.configure(ps.orchestrator);
    stream_.configure(ps.stream);
    detect_.configure(ps.detect);
    control_.configure(ps.control);
    storageTs_.configure(ps.storageTs);
    storageMedia_.configure(ps.storageMedia);
    storageLog_.configure(ps.storageLog);

    // 3) L3 虚拟设备：手动注册以保留具体类型指针(相机=帧源+帧池的拥有者)
    camId_ = 1001; ptzId_ = 2001; mockCamId_ = 1003;
    const DeviceId sensorId = 3001;
    auto cam = std::make_unique<IpcCameraDevice>();
    { DeviceConfig c; c.id = camId_; c.name = "cam-01"; c.type = DeviceType::CAMERA; cam->open(c); }
    IpcCameraDevice* camPtr = cam.get();                 // 记下裸指针(unique_ptr 稍后 move 进注册表)
    devices_.registerDevice(std::move(cam));

    // 云台先建：mock 场景相机要按它的位姿裁画面，依赖方向是"帧源读云台"，不能反过来
    PtzDevice* ptzPtr = nullptr;
    { auto p = std::make_unique<PtzDevice>(); DeviceConfig c; c.id = ptzId_; c.name = "ptz-01";
      c.type = DeviceType::PTZ; p->open(c); ptzPtr = p.get(); devices_.registerDevice(std::move(p)); }

    // mock 场景相机：帧内容随 ptz 位姿真实变化，视觉闭环靠它当"传感器"。
    // 生产替换 = 换成接 RTSP 的相机（实现同一 IFrameSource），控制器与编排一行不改。
    { auto m = std::make_unique<MockFrameSource>(ptzPtr);
      DeviceConfig c; c.id = mockCamId_; c.name = "mock-cam"; c.type = DeviceType::CAMERA;
      m->open(c); mockCamPtr_ = m.get(); devices_.registerDevice(std::move(m)); }

    { auto s = std::make_unique<SensorDevice>(); DeviceConfig c; c.id = sensorId; c.name = "sensor-01";
      c.type = DeviceType::SENSOR; s->open(c); devices_.registerDevice(std::move(s)); }

    // 4) 鉴权：放行接入设备
    auth_.allowDevice(camId_);
    auth_.allowDevice(sensorId);

    // 5) L1 表示层：注册 codec/端点, 绑定总线
    presentation_.init(config, &bus_, &auth_);

    // 6) 单元 init：现在 runtime_/profile_ 就绪, 各 actor 建好自己的输入队列
    orchestrator_.init(runtime_);
    stream_.init(runtime_);
    detect_.init(runtime_);
    control_.init(runtime_);
    storageTs_.init(runtime_);
    storageMedia_.init(runtime_);
    storageLog_.init(runtime_);

    // 7) L3 数据：文件前缀落盘(demo); 生产换 root 目录 + DB
    data_.init("iotbox_data_");
    storageTs_.attach(&data_);
    storageMedia_.attach(&data_);
    storageLog_.attach(&data_);

    // 8) 依赖注入(显式布线, 让"谁用谁"一目了然)
    IFrameSource* src = dynamic_cast<IFrameSource*>(camPtr);   // 相机既是 IDevice 也是帧源
    FrameBlockPool& pool = camPtr->pool();                      // 帧池始终留在设备层(L3)
    stream_.attach(src, &pool, &hal_, &detect_);                // 取帧 -> 预处理 -> 送检
    detect_.attach(&pool, &hal_, &orchestrator_, camId_);       // 多线程推理 -> 结果回流编排
    control_.attach(&devices_);                                 // 控制 -> 注册表取设备
    orchestrator_.attach(runtime_, &devices_, &bus_, &stream_, &detect_, &control_, &storageLog_);

    // 8b) 预置位对齐控制器：只认 IFrameSource / FrameBlockPool / PtzDevice 三个 L3 契约。
    //     它不上设备表(不是设备)，也不进 WorkerUnit(不占线程)，纯粹是编排者手里的一件"工具"。
    align_.reset(new MockPresetAlignController(mockCamPtr_, &mockCamPtr_->pool(), ptzPtr));
    orchestrator_.attachAlign(align_.get());

    // 9) 编排策略与预置位(演示一条两点路线)
    orchestrator_.addAlarmRule("person", 0.6f);
    Preset pA; pA.id = "pA"; pA.name = "gate";  pA.pan = 0;   pA.tilt = 0;   pA.zoom = 1;
    Preset pB; pB.id = "pB"; pB.name = "yard";  pB.pan = 90;  pB.tilt = 10;  pB.zoom = 2;
    orchestrator_.addPreset(camId_, pA);
    orchestrator_.addPreset(camId_, pB);
    orchestrator_.bindPtz(camId_, ptzId_);                     // 相机由云台 ptzId_ 转向

    // 10) 总线接线：
    //   出向: 告警事件 -> 只投递到表示层 egress 邮箱(G-1), 由独立上报线程编解码发送,
    //         避免把网络 I/O 压回编排 actor 线程而阻塞巡检状态机。
    bus_.subscribe("evt/alarm", [this](const Message& m){ presentation_.enqueueEgress(m); });
    //   入向: 外部 cmd/inspection 经队列订阅到编排者输入队列(跨 Lane, 异步解耦)
    bus_.subscribe("cmd/inspection", orchestrator_.inputQueue());
}

// ============================================================
//  run: 起全部工作线程(单元线程 + 设备心跳 + 运行时监控)
// ============================================================
void IotBox::run() {
    stream_.start();
    detect_.start();          // 唯一多线程单元: 起 N 个消费者并行取帧
    control_.start();
    storageTs_.start();
    storageMedia_.start();
    storageLog_.start();
    orchestrator_.start();
    devices_.startHeartbeat();// T6: 周期刷新各设备无锁快照
    presentation_.start();    // T1/T2: 网络 I/O 与信令解析
}

void IotBox::submitInspection(const InspectionTask& t) {
    orchestrator_.submitTask(t);   // 直接投递(与外部经总线 cmd/inspection 两条入口殊途同归)
}

void IotBox::submitPresetAlign(const PresetAlignTask& t) {
    orchestrator_.submitPresetAlign(t);   // 与巡检同一入口层，但走独立状态机
}

// ============================================================
//  shutdown: 逆序关停, 先停生产再停消费, 最后收设备/监控线程
// ============================================================
void IotBox::shutdown() {
    // BLK-3(RK3588 适配): 关停严格逆依赖方向。相机(L3 虚拟设备)拥有 FrameBlockPool, 其析构会销毁帧池;
    //   必须先 join 掉所有会摸设备/帧池的 L2 线程(帧生产者 stream_ 与消费者 detect_/control_),
    //   再拆设备。旧实现先 devices_.stopAll() 关掉了相机与帧池, 而 detect_/stream_ 线程仍在
    //   retain/release 帧句柄 -> 对已析构池的野指针访问(UB), 在 ARM 弱序下更易崩。
    //   正确顺序: L1 入口 -> 帧生产者 -> 帧消费者 -> 编排 -> 存储 -> 设备(含帧池) -> 监控线程。
    presentation_.stop();     // 1) 断外部入口(含停 T-Egress 上报线程并排干残留)
    stream_.stop();           // 2) 停帧生产者: 不再 grab/retain 新帧
    detect_.stop();           // 3) 停帧消费者: 对帧池的 release 全部 join
    control_.stop();          // 4) 停设备控制消费者
    orchestrator_.stop();     // 5) 停编排(不再产 detect 任务/告警)
    storageTs_.stop();        // 6) 排干落盘消费者
    storageMedia_.stop();
    storageLog_.stop();
    devices_.stopAll();       // 7) 最后拆设备(此刻无人再引用设备/帧池 -> 安全 close + 析构帧池)
    runtime_.stopMonitor();   // 8) 停运行时监控线程
}

} // namespace iotbox
