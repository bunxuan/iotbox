"""离线云台仿真：用合成场景代替真机，验证流程状态机。

不联网、不碰摄像头。把 MockRig 传进 align_loop.run_capture() 即可。
"""
import os
import random

import cv2
import numpy as np

W, H = 3600, 2025          # 合成场景尺寸
FW, FH = 960, 540          # 输出帧尺寸


def build_scene(seed=7, twins=False):
    rng = np.random.default_rng(seed)
    # 纹理底：噪声 + 模糊，保证全图都有 SIFT 特征
    base = rng.normal(110, 45, (H, W)).clip(0, 255).astype(np.uint8)
    base = cv2.GaussianBlur(base, (0, 0), 3)
    scene = cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)

    # 柜体网格
    for gy in range(2):
        for gx in range(4):
            x0 = 260 + gx * 800
            y0 = 300 + gy * 800
            cv2.rectangle(scene, (x0, y0), (x0 + 560, y0 + 640), (40, 40, 40), 6)
            for k in range(9):
                yy = y0 + 50 + k * 66
                cv2.line(scene, (x0 + 30, yy), (x0 + 520, yy), (70, 70, 70), 2)
            # 每格内部不同的随机图案 -> 每个柜体独一无二
            for _ in range(26):
                px = int(rng.integers(x0 + 20, x0 + 540))
                py = int(rng.integers(y0 + 20, y0 + 620))
                r = int(rng.integers(6, 22))
                col = tuple(int(v) for v in rng.integers(60, 230, 3))
                if rng.random() < 0.5:
                    cv2.circle(scene, (px, py), r, col, -1)
                else:
                    cv2.rectangle(scene, (px, py), (px + r, py + r), col, -1)

    if twins:
        # 在 (1250, 700) 复制一份到 (2450, 700)，两块完全一样
        patch = scene[380:1020, 940:1500].copy()
        scene[380:1020, 2140:2700] = patch

    return scene


class MockRig:
    """和 align_loop.Rig 同接口的假云台。"""

    def __init__(self, scene, preset=(1200, 900, 1.0), step=(20, 200),
                 zoom_step=(1.03, 1.10), fail_rate=0.0, noise=3.0, seed=1):
        self.scene = scene
        self.preset = preset
        self.cx, self.cy, self.z = preset
        self.step = step
        self.zoom_step = zoom_step
        self.fail_rate = fail_rate
        self.noise = noise
        self.rng = random.Random(seed)
        self.sid, self.ch = "MOCK", "MOCK"
        self.commands = []
        self.snaps = []
        self.n = 0

    # ---- 投影 ----
    def render(self):
        w, h = FW / self.z, FH / self.z
        x0 = int(round(self.cx - w / 2)); y0 = int(round(self.cy - h / 2))
        x0 = max(0, min(W - int(w) - 1, x0)); y0 = max(0, min(H - int(h) - 1, y0))
        crop = self.scene[y0:y0 + int(h), x0:x0 + int(w)]
        frame = cv2.resize(crop, (FW, FH))
        if self.noise > 0:
            noise = np.random.normal(0, self.noise, frame.shape)
            frame = (frame.astype(np.float32) + noise).clip(0, 255).astype(np.uint8)
        return frame, x0, y0

    def world(self, fx, fy):
        """帧坐标 -> 场景坐标"""
        w, h = FW / self.z, FH / self.z
        x0 = self.cx - w / 2; y0 = self.cy - h / 2
        return x0 + fx * w / FW, y0 + fy * h / FH

    # ---- 与 Rig 一致的接口 ----
    def snap(self, name, retries=3):
        frame, x0, y0 = self.render()
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mock_" + name)
        cv2.imwrite(p, frame)
        self.n += 1
        self.snaps.append((name, self.cx, self.cy, self.z, len(self.commands)))
        return p

    def _maybe_fail(self):
        return self.rng.random() < self.fail_rate

    def ptz(self, cmd):
        self.commands.append(cmd)
        if self._maybe_fail():
            return {"code": 0, "data": True, "mock": "ignored"}
        s = self.rng.uniform(*self.step) / self.z
        if cmd == "ptzLeft":
            self.cx -= s
        elif cmd == "ptzRight":
            self.cx += s
        elif cmd == "ptzUp":
            self.cy -= s
        elif cmd == "ptzDown":
            self.cy += s
        elif cmd == "ptzZoomIn":
            self.z *= self.rng.uniform(*self.zoom_step)
        elif cmd == "ptzZoomOut":
            self.z /= self.rng.uniform(*self.zoom_step)
        self.z = max(1.0, min(2.5, self.z))
        self.cx = max(FW / self.z / 2, min(W - FW / self.z / 2, self.cx))
        self.cy = max(FH / self.z / 2, min(H - FH / self.z / 2, self.cy))
        return {"code": 0, "data": True}

    def goto(self, idx):
        self.commands.append(f"goto{idx}")
        self.cx, self.cy, self.z = self.preset
        return {"code": 0, "data": True}

    def goto_direct(self, idx):
        """和 align_loop.Rig.goto_direct()一致的直连预置位接口。"""
        return self.goto(idx)

    def ptz_direct(self, cmd, ms=400, spd=129):
        """直连脉冲接口。

        平移复用 ptz() 的随机误差；变倍按脉宽表近似成倍率，
        这样离线闭环可验证步骤、收敛和复核逻辑。
        """
        if cmd == "stop":
            return {"code": 0, "data": True}

        self.commands.append(f"{cmd}@{ms}ms")
        if self._maybe_fail():
            return {"code": 0, "data": True, "mock": "ignored"}

        if cmd in ("ptzLeft", "ptzRight", "ptzUp", "ptzDown",
                   "ptzZoomIn", "ptzZoomOut"):
            if cmd in ("ptzLeft", "ptzRight", "ptzUp", "ptzDown"):
                s = self.rng.uniform(*self.step) / self.z
                if cmd == "ptzLeft":
                    self.cx -= s
                elif cmd == "ptzRight":
                    self.cx += s
                elif cmd == "ptzUp":
                    self.cy -= s
                elif cmd == "ptzDown":
                    self.cy += s
                self.cx = max(FW / self.z / 2, min(W - FW / self.z / 2, self.cx))
                self.cy = max(FH / self.z / 2, min(H - FH / self.z / 2, self.cy))
                return {"code": 0, "data": True, "pulse_ms": ms}

            pulse_table = [
                (150, 0.10), (200, 0.11), (250, 0.20),
                (300, 0.22), (400, 0.28), (600, 0.52),
                (800, 0.60), (1000, 0.94), (1200, 1.20),
            ]
            gain = pulse_table[0][1]
            for pulse, table_gain in pulse_table:
                if pulse <= ms:
                    gain = table_gain
                else:
                    break

            ratio = float(np.exp(gain))
            if cmd == "ptzZoomIn":
                self.z *= ratio
            else:
                self.z /= ratio

            self.z = max(1.0, min(2.5, self.z))
            self.cx = max(FW / self.z / 2, min(W - FW / self.z / 2, self.cx))
            self.cy = max(FH / self.z / 2, min(H - FH / self.z / 2, self.cy))
            return {"code": 0, "data": True, "pulse_ms": ms}

        if cmd == "stop":
            return {"code": 0, "data": True}

        return {"code": 0, "data": True}

    def pose(self):
        return self.cx, self.cy, self.z
