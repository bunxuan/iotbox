// preset_align.h — 预置位自动对齐（视觉闭环）的类型与控制器契约
//
// 为什么单独一个头，而不是塞进 business.h：
//   编排者只需要"提交任务 / 推进 / 收结果"三个动作，控制器的内部（找目标、算误差、
//   调增益、判收敛）对它没有意义。分开之后 business.h 只多十行，而这里可以独立演进
//   （Mock -> Python 真机 -> NPU 检测，接口不变）。
//
// 边界（和整份架构一致）：
//   控制器只认 IFrameSource / FrameBlockPool / PtzDevice 三个 L3 契约，
//   不认识队列、总线、线程、HTTP、ONVIF。换后端不改编排。
#ifndef IOTBOX_PRESET_ALIGN_H
#define IOTBOX_PRESET_ALIGN_H

#include <string>
#include <vector>

#include "iotbox/common.h"
#include "iotbox/driver.h"

namespace iotbox {

// 目标框：归一化坐标，和 Detection 同一约定。
// 用归一化而非像素，是因为 zoom 一变输出尺寸就变，像素坐标立刻失效。
struct TargetBox {
    float x = 0, y = 0, w = 0, h = 0;
    float score = 0;
    bool  found = false;

    float cx() const { return x + w * 0.5f; }
    float cy() const { return y + h * 0.5f; }
};

enum class PresetAlignPhase { IDLE, ALIGNING, ZOOMING, CONVERGED, FAILED };

// 一次对齐任务的输入。startPan/startTilt 相当于"先回预置位 1"，
// 真机上这步要换成 PTZ 的 goto preset，mock 里直接写位姿即可。
struct PresetAlignTask {
    DeviceId    cameraId    = 0;
    DeviceId    ptzId       = 0;
    std::string presetName  = "auto";
    float       startPan    = 90.f;    // 起始机位（度）：故意偏离目标，让闭环有活干
    float       startTilt   = 0.f;
    // 起始倍率：一般取 <1 先广角找目标，找到后再拉到 targetZoom。
    // 这不是偷懒——真机上"目标一开始就不在视野里"是常态，先缩小找回是唯一可靠办法。
    float       startZoom   = 1.0f;
    float       targetZoom  = 1.0f;
    int         maxSteps    = 12;
    float       posTol      = 0.03f;   // 归一化位置容差（中心偏差）
    float       zoomTol     = 0.12f;   // 倍率相对容差
    int         stableFrames = 2;      // 连续 N 步都在死区内才算收敛（防单帧噪声）
    std::string imagePath;             // mock 专属：可选 PGM 场景；空=用程序生成的场景
};

// 单步观测：给日志/前端展示"这一步看到了什么、偏多少"。
struct PresetAlignObservation {
    int              step  = 0;
    PresetAlignPhase phase = PresetAlignPhase::IDLE;
    TargetBox        box;
    float            errX = 0, errY = 0;    // 目标中心 - 画面中心（归一化）
    double           pan = 0, tilt = 0, zoom = 1;
};

struct PresetAlignResult {
    bool        ok = false;
    int         steps = 0;
    double      pan = 0, tilt = 0, zoom = 1;
    float       residualX = 0, residualY = 0;
    float       similarity = 0;         // mock 用残差换算；真机换成 NCC/仿射复核
    std::string reason;
    std::string candidatePresetId;      // 候选预置位（DRAFT，不覆盖正式表）
    // 逐步轨迹：真机现场排查"为什么没收敛"靠的就是它（哪一步开始不动、误差是否单调）
    std::vector<PresetAlignObservation> traj;
};

// ————————————————————————————————————————————————
//  控制器契约：一次一步，绝不阻塞。
//
//  为什么是 tick() 而不是 start() 跑完：
//    编排者是单线程 actor，start() 里跑完整个闭环（真机 10 秒/步 x 8 步）会把
//    cmd/inspection 与 evt/detect 全堵在输入队列里。tick 每步只做一次"取帧-算-动"，
//    由编排者自投递驱动，期间仍能处理别的消息；停机时队列一关自投递自然停止。
// ————————————————————————————————————————————————
class PresetAlignController {
public:
    virtual ~PresetAlignController() = default;

    virtual void start(const PresetAlignTask& task) = 0;
    virtual bool tick(PresetAlignObservation& obs) = 0;      // false = 已结束
    virtual PresetAlignResult result() const = 0;
    virtual PresetAlignPhase  phase()  const = 0;
};

// ————————————————————————————————————————————————
//  Mock 实现：像素找最亮块 + 视场角比例修正 + 死区/稳定帧收敛。
//
//  这一版刻意"简单到能一眼看完"，它验证的是**控制流**（状态机、符号、收敛判据），
//  不是控制律参数。上真机时必须换成《永耀实测》那套：帧间仿射配准 + 实测脉宽表 +
//  一次一轴，因为真云台的单步幅度不可预测，比例增益没有意义。
// ————————————————————————————————————————————————
class MockPresetAlignController final : public PresetAlignController {
public:
    MockPresetAlignController(IFrameSource* src, FrameBlockPool* pool, PtzDevice* ptz);

    void start(const PresetAlignTask& task) override;
    bool tick(PresetAlignObservation& obs) override;
    PresetAlignResult  result() const override { return _result; }
    PresetAlignPhase   phase()  const override { return _phase; }

private:
    TargetBox locate(const std::uint8_t* px, int w, int h) const;
    void      fail(const char* why);
    void      converged(const TargetBox& box);

    IFrameSource*   _src  = nullptr;
    FrameBlockPool* _pool = nullptr;
    PtzDevice*      _ptz  = nullptr;

    PresetAlignTask   _task;
    PresetAlignResult _result;

    PresetAlignPhase _phase = PresetAlignPhase::IDLE;
    int   _step   = 0;
    int   _stable = 0;
    float _prevErr = 1e9f;   // 上一步的残差，用于判"没有进展"
    int   _stall  = 0;
};

} // namespace iotbox

#endif // IOTBOX_PRESET_ALIGN_H
