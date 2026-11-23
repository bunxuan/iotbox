#include "iotbox/preset_align.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace iotbox {
namespace {

double wrap360(double v) {
    while (v < 0.0)      v += 360.0;
    while (v >= 360.0)   v -= 360.0;
    return v;
}
double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

} // namespace

MockPresetAlignController::MockPresetAlignController(IFrameSource* src, FrameBlockPool* pool, PtzDevice* ptz)
    : _src(src), _pool(pool), _ptz(ptz) {}

void MockPresetAlignController::start(const PresetAlignTask& task) {
    _task   = task;
    _result = PresetAlignResult{};
    _step   = 0;
    _stable = 0;
    _prevErr = 1e9f;
    _stall  = 0;
    _phase  = PresetAlignPhase::ALIGNING;

    // mock 专属：允许用一张真实照片(PGM)替换程序生成的场景。
    // 用 dynamic_cast 隔离，控制器对外的契约里没有"场景"这个概念。
    if (!_task.imagePath.empty()) {
        if (auto* mock = dynamic_cast<MockFrameSource*>(_src)) mock->loadScene(_task.imagePath);
    }

    // 回到起始机位。真机上这一步是 PTZ.gotoPreset(1)，这里直接写位姿等价。
    // 起始倍率一般 <1：先用广角把目标圈进画面，再逐步拉近。
    if (_ptz) _ptz->setPos(task.startPan, task.startTilt, task.startZoom > 0.f ? task.startZoom : 1.0f);
}

bool MockPresetAlignController::tick(PresetAlignObservation& obs) {
    if (_phase != PresetAlignPhase::ALIGNING && _phase != PresetAlignPhase::ZOOMING) return false;
    if (!_src || !_pool || !_ptz) { fail("依赖未注入"); return false; }
    if (_step >= _task.maxSteps)  { fail("超过最大步数"); return false; }

    const int W = _src->width(), H = _src->height();
    if (W <= 0 || H <= 0) { fail("帧源尺寸非法"); return false; }

    // —— 取一帧，算一次误差，立刻归还句柄 ——
    FrameHandle h;
    if (!_src->grab(h, 0)) { fail("取帧失败（帧池耗尽或设备离线）"); return false; }
    const auto* px = static_cast<const std::uint8_t*>(_pool->map(h));
    const TargetBox box = locate(px, W, H);
    _pool->release(h);                       // 像素读完就还，不把句柄带进下一步

    obs.step  = _step;
    obs.phase = _phase;
    obs.box   = box;
    obs.pan   = _ptz->pan();
    obs.tilt  = _ptz->tilt();
    obs.zoom  = _ptz->zoom();
    obs.errX  = box.found ? (box.cx() - 0.5f) : 0.0f;
    obs.errY  = box.found ? (box.cy() - 0.5f) : 0.0f;

    ++_step;
    _result.traj.push_back(obs);             // 轨迹留给收尾打印/落盘，现场排查靠它

    if (!box.found) { fail("目标不在画面内"); return false; }

    const bool posOk = std::fabs(obs.errX) <= _task.posTol &&
                       std::fabs(obs.errY) <= _task.posTol;

    if (posOk) {
        // 位置先到位，再一次性把倍率设到目标值；倍率变化会让位置漂，所以下一步重测。
        const double z = _ptz->zoom();
        if (_task.targetZoom > 0.0 &&
            std::fabs(z - _task.targetZoom) > _task.zoomTol * _task.targetZoom) {
            _ptz->setPos(_ptz->pan(), _ptz->tilt(), _task.targetZoom);
            _phase = PresetAlignPhase::ZOOMING;
            return true;
        }
        if (++_stable >= (_task.stableFrames > 0 ? _task.stableFrames : 1)) {
            converged(box);
            return false;
        }
        _phase = PresetAlignPhase::ALIGNING;  // 倍率已到位，回到"位置稳定确认"
        return true;                         // 稳定帧数不够，再测一步
    }

    _stable = 0;

    // 停滞检测：连续三步残差都不下降，说明方向符号写反或执行器根本没动。
    // 真机上这是最有价值的一条——没有它，符号错了会一路转到限位才停。
    const float err = std::max(std::fabs(obs.errX), std::fabs(obs.errY));
    if (err >= _prevErr - 0.002f) {
        if (++_stall >= 3) { fail("连续三步无进展（检查方向符号/执行器）"); return false; }
    } else {
        _stall = 0;
    }
    _prevErr = err;

    // —— 控制量：按当前视场角比例修正，一步把目标拉向中心 ——
    const double fovH = 60.0 / std::max(0.2, _ptz->zoom());   // 当前水平视场(度)
    const double fovV = fovH * static_cast<double>(H) / static_cast<double>(W);
    constexpr double kDamp = 0.6;                             // <1 留阻尼：0.8 太快，两步就到，看不出收敛过程

    // 符号推导：目标偏右(errX>0) -> pan 增大(相机右转) -> 视口右移 -> 画面内容左移 -> 误差变小。
    // 这个正号必须实测确认，写反了会"收敛"到画面边缘然后被停滞检测拦下。
    const double pan  = wrap360(_ptz->pan() + kDamp * obs.errX * fovH);
    const double tilt = clampd(_ptz->tilt() + kDamp * obs.errY * fovV, -90.0, 90.0);
    _ptz->setPos(pan, tilt, _ptz->zoom());
    return true;
}

// 在画面里找最亮的一块。阈值 180 落在"背景 25~85 / 目标 210~250"之间。
// 稀疏采样(kStep=2)足够定位，全图扫描纯浪费——真机上这里换成检测/配准的输出。
TargetBox MockPresetAlignController::locate(const std::uint8_t* px, int w, int h) const {
    TargetBox b;
    if (!px || w <= 0 || h <= 0) return b;

    constexpr int kTh = 180;
    constexpr int kStep = 2;

    long n = 0;
    int minx = w, maxx = -1, miny = h, maxy = -1;
    for (int y = 0; y < h; y += kStep) {
        const std::uint8_t* row = px + static_cast<std::size_t>(y) * w;
        for (int x = 0; x < w; x += kStep) {
            if (row[x] <= kTh) continue;
            ++n;
            if (x < minx) minx = x;
            if (x > maxx) maxx = x;
            if (y < miny) miny = y;
            if (y > maxy) maxy = y;
        }
    }
    if (n < 20) return b;    // 点太少就当没找到：宁可失败，也不给一个坏框

    b.x = static_cast<float>(minx) / static_cast<float>(w);
    b.y = static_cast<float>(miny) / static_cast<float>(h);
    b.w = static_cast<float>(maxx - minx + kStep) / static_cast<float>(w);
    b.h = static_cast<float>(maxy - miny + kStep) / static_cast<float>(h);
    b.score = 1.0f;
    b.found = true;
    return b;
}

void MockPresetAlignController::converged(const TargetBox& box) {
    _phase = PresetAlignPhase::CONVERGED;
    _result.ok          = true;
    _result.reason      = "ok";
    _result.steps       = _step;
    _result.pan         = _ptz->pan();
    _result.tilt        = _ptz->tilt();
    _result.zoom        = _ptz->zoom();
    _result.residualX   = box.cx() - 0.5f;
    _result.residualY   = box.cy() - 0.5f;

    // mock 用残差换算一个"复核分"；真机这里必须是 NCC 相似度或仿射内点数，
    // 否则"对准了错的目标"也会拿到高分。
    const float e = std::max(std::fabs(_result.residualX), std::fabs(_result.residualY));
    _result.similarity = 1.0f - std::min(1.0f, e / 0.5f);

    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s_p%.1f_t%.1f_z%.2f",
                  _task.presetName.c_str(), _result.pan, _result.tilt, _result.zoom);
    _result.candidatePresetId = buf;
}

void MockPresetAlignController::fail(const char* why) {
    _phase = PresetAlignPhase::FAILED;
    _result.ok     = false;
    _result.reason = why;
    _result.steps  = _step;
    if (_ptz) {
        _result.pan  = _ptz->pan();
        _result.tilt = _ptz->tilt();
        _result.zoom = _ptz->zoom();
    }
}

} // namespace iotbox
