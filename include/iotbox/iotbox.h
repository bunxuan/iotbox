// iotbox.h — 伞形头 + 应用装配根(IotBox)
// 包含顺序即依赖方向: common <- queues <- runtime <- {driver, presentation} <- {business, data}
//
// IotBox 是"组合根(Composition Root)": 三层之间不互相 new, 全部由这里在 boot() 里
// 按依赖方向造好、注入、接线; run() 起各单元线程; shutdown() 逆序优雅关停。
// 好处: 换实现(ZLMediaKit/SRS、3568/3588、MySQL/PG) 只改装配, 不动业务代码。
#ifndef IOTBOX_H
#define IOTBOX_H

#include "iotbox/common.h"
#include "iotbox/queues.h"
#include "iotbox/runtime.h"
#include "iotbox/driver.h"
#include "iotbox/presentation.h"
#include "iotbox/business.h"
#include "iotbox/data.h"

namespace iotbox {

class IotBox final {
public:
    // 生命周期
    void boot(const JsonPtr& config, PlatformId soc);   // 建画像 -> 装设备 -> 注依赖 -> 接总线
    void run();                                         // 起各单元工作线程 + 设备心跳 + 监控
    void shutdown();                                    // 逆序停线程、关设备、停监控

    // 演示驱动
    void submitInspection(const InspectionTask& t);     // 下发一次巡检任务
    void submitPresetAlign(const PresetAlignTask& t);   // 下发一次预置位自动对齐（视觉闭环）

    // 对齐结果观测（demo 打印用；生产走 evt/preset-align-result 总线事件）
    PresetAlignResult lastPresetAlignResult() const { return orchestrator_.lastPresetAlignResult(); }
    PresetAlignPhase  presetAlignPhase()      const { return orchestrator_.presetAlignPhase(); }
    std::size_t       presetCandidates()      const { return orchestrator_.presetCandidates(mockCamId_); }
    DeviceId          mockCameraId()          const { return mockCamId_; }
    DeviceId          mockPtzId()             const { return ptzId_; }

    // 观测计数器(验证端到端数据流动)
    std::size_t alarms()     const { return orchestrator_.alarms(); }
    std::size_t pumped()     const { return stream_.framesPumped(); }
    std::size_t detections() const { return detect_.detections(); }
    std::size_t flushed()    const { return storageLog_.flushed(); }
    std::size_t devices()    const { return devices_.count(); }

    // 供 demo 直接引用装配好的相机(取帧/帧池观测)
    DeviceId cameraId() const { return camId_; }

private:
    // —— 基础设施 ——
    RuntimeManager       runtime_;     // 线程 + 缓冲 总管
    DefaultProfileProvider profiler_;  // 芯片档位画像提供者
    MessageBus           bus_;         // L1<->L2 唯一通道
    AuthService          auth_;        // 鉴权
    RockchipHal          hal_;         // HAL(RGA/MPP/NPU)

    // —— L1 ——
    PresentationLayer    presentation_;

    // —— L3 ——
    DeviceManager        devices_;     // 虚拟设备注册表
    DataManager          data_;        // 数据存取门面

    // —— L2(三服务 + 编排) ——
    InspectionOrchestrator orchestrator_;
    StreamService          stream_;
    DetectUnit             detect_;
    DeviceControlService   control_;

    // —— L3 落盘单元(时序/媒体/事件 各一, 可各扩到 N 线程) ——
    StorageUnit          storageTs_, storageMedia_, storageLog_;

    DeviceId camId_ = 0;               // 演示相机设备号
    DeviceId ptzId_ = 0;               // 演示云台设备号

    // —— mock 视觉闭环（生产时换成真相机 + 真云台，控制器接口不变）——
    DeviceId mockCamId_ = 0;
    MockFrameSource* mockCamPtr_ = nullptr;                  // 非拥有：unique_ptr 归 DeviceManager
    std::unique_ptr<MockPresetAlignController> align_;       // 控制器不是设备，不进设备表
};

} // namespace iotbox

#endif // IOTBOX_H
