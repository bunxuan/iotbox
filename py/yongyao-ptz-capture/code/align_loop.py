"""闭环对准采集：严格按照 调整机位 → 框选 → 对准放大 → 复核 → 保存 → 回位

执行器：LiveGBS 国标方向点动 / 变倍点动（无角度、无倍率反馈、单步幅度不可预测）
测量：SIFT + RANSAC，逐帧增量仿射，累乘得到相对基准的「平移 + 缩放」

底线：
  · 目标丢失（出画 / 匹配失败）→ 先缩小找回；找不回则回锚点重来；仍不行就不出图
  · 复核不通过 → 不出图
  · 只在预测位置比对，绝不全局搜索、绝不切换到相似目标
"""
import json
import math
import os
import time
import urllib.request

import cv2
import numpy as np

API = "http://localhost:9005/yongyao-intelligent"
TOKEN = "mo9GVjLZJxCS5ywMn7qrW4IPfcZ/XH8EGUuhxUUm4PA="
LGBS = "https://spjk.p-weishi.com:61999"
LGBS_USER = "admin"
LGBS_PWD = "3f7a7f1313a53a020187e8a58775a7c0"

WORK = os.path.dirname(os.path.abspath(__file__))
_sift = cv2.SIFT_create(4000)

# 每次云台动作后的固定等待秒数（实测动作 1~6 秒完成，10 秒留余量）
STEP_WAIT = 10.0
# 变倍动作短，实测 0.4~1.7 秒完成，等待可短
ZOOM_WAIT = 3.0

# 变倍脉宽 → log(放大倍数)，2026-11-23 实测标定（见 work/变倍脉宽标定.md）
ZOOM_TABLE = [(150, 0.10), (200, 0.11), (250, 0.20), (300, 0.22),
              (400, 0.28), (600, 0.52), (800, 0.60), (1000, 0.94), (1200, 1.20)]


def pick_zoom_ms(need):
    """need = |ln(倍数)|，选一个预期增量不超过 need 的较大脉宽（宁小勿大）。"""
    best = ZOOM_TABLE[0][0]
    for ms, gain in ZOOM_TABLE:
        if gain <= need * 1.05:
            best = ms
    return best


# 1.0 = 正常等待；0 = 仿真测试时完全不等待
_SLEEP = 1.0


def _sleep(sec):
    if _SLEEP > 0:
        time.sleep(sec * _SLEEP)


class Rig:
    def __init__(self, sid, ch):
        self.sid, self.ch = sid, ch
        self.lt = self._login()
        try:
            self.bt = self._backend_login()
        except Exception:  # noqa: BLE001
            self.bt = None

    def _backend_login(self):
        """后端 token 有有效期，每次新建 Rig 时重新取。"""
        u = f"{API}/common/login?username=yykj&password=yykj@2024"
        with urllib.request.urlopen(u, timeout=15) as r:
            j = json.loads(r.read().decode("utf-8"))
        if j.get("code") != 0:
            raise RuntimeError("后端登录失败：" + str(j.get("msg")))
        return j["data"]

    def _login(self):
        u = f"{LGBS}/api/v1/login?username={LGBS_USER}&password={LGBS_PWD}"
        with urllib.request.urlopen(u, timeout=15) as r:
            return json.loads(r.read().decode("utf-8"))["URLToken"]

    def _api(self, path, retries=3):
        last = None
        for i in range(retries):
            try:
                req = urllib.request.Request(API + path, headers={"Authorization": self.bt})
                with urllib.request.urlopen(req, timeout=25) as r:
                    return json.loads(r.read().decode("utf-8"))
            except Exception as exc:  # noqa: BLE001
                last = exc
                if "401" in str(exc):
                    try:
                        self.bt = self._backend_login()
                    except Exception:  # noqa: BLE001
                        pass
                time.sleep(1.0 + i)
        raise RuntimeError(f"{path} 失败：{last}")

    def ptz(self, cmd):
        return self._api(f"/device/{cmd}?deviceSerial={self.sid}&channelSerial={self.ch}")

    def goto_direct(self, idx):
        """直连 LiveGBS 跳预置位，不经过后端。"""
        u = (f"{LGBS}/api/v1/control/preset?serial={self.sid}&code={self.ch}"
             f"&command=goto&preset={idx}&token={self.lt}")
        with urllib.request.urlopen(u, timeout=15) as r:
            r.read()
        return {"code": 0, "data": True}

    # ---- 直连 LiveGBS：绕过后端写死的 50ms 脉宽，自己控制按住时长 ----
    _CMD = {"ptzLeft": "left", "ptzRight": "right", "ptzUp": "up", "ptzDown": "down",
            "ptzZoomIn": "zoomin", "ptzZoomOut": "zoomout"}

    def ptz_direct(self, cmd, ms=400, spd=129):
        """直连 LiveGBS 云台控制。

        speed 按官方文档取 1~255（默认 129）；项目代码里写死 0，等于把速度设成 0。
        """
        # 注意：LiveGBS 要求 command 必须排在 speed/token 之前，否则 400
        c = self._CMD.get(cmd, cmd)
        base = (f"{LGBS}/api/v1/control/ptz?serial={self.sid}&code={self.ch}"
                f"&command={c}&speed={spd}&token={self.lt}")
        stop = (f"{LGBS}/api/v1/control/ptz?serial={self.sid}&code={self.ch}"
                f"&command=stop&speed={spd}&token={self.lt}")
        try:
            with urllib.request.urlopen(base, timeout=10) as r:
                r.read()
            time.sleep(ms / 1000.0)
        finally:
            try:
                with urllib.request.urlopen(stop, timeout=10) as r:
                    r.read()
            except Exception:  # noqa: BLE001
                pass
        return {"code": 0, "data": True, "pulse_ms": ms}

    def goto(self, idx):
        return self._api(f"/device/gotoPreset?deviceSerial={self.sid}&channelSerial={self.ch}&index={idx}")

    def snap(self, name, retries=3):
        u = f"{LGBS}/api/v1/device/channelsnap?serial={self.sid}&code={self.ch}&stime=now&token={self.lt}"
        last = None
        for i in range(retries):
            try:
                with urllib.request.urlopen(u, timeout=25) as r:
                    data = r.read()
                if len(data) > 2000:
                    p = os.path.join(WORK, name)
                    with open(p, "wb") as f:
                        f.write(data)
                    return p
                last = f"图太小 {len(data)} 字节"
            except Exception as exc:  # noqa: BLE001
                last = exc
            time.sleep(1.0 + i)
        raise RuntimeError(f"抓图失败 {name}：{last}")


def mask_osd(img):
    """把上下 OSD 带置黑。时间戳、Z 值、通道名是固定叠加，会污染匹配。"""
    if img is None:
        return None
    out = img.copy()
    h = out.shape[0]
    out[:int(h * 0.07), :] = 0
    out[int(h * 0.80):, :] = 0
    return out


def affine_img(ga, gb):
    """两张灰度图之间的 3x3 仿射与内点数；失败返回 (None, n)。"""
    if ga is None or gb is None:
        return None, 0
    ka, da = _sift.detectAndCompute(ga, None)
    kb, db = _sift.detectAndCompute(gb, None)
    if da is None or db is None:
        return None, 0
    good = [m for m, n in cv2.BFMatcher().knnMatch(da, db, k=2)
            if m.distance < 0.8 * n.distance]
    if len(good) < 15:
        return None, len(good)
    pa = np.float32([ka[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
    pb = np.float32([kb[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
    M, inl = cv2.estimateAffinePartial2D(pa, pb, method=cv2.RANSAC, ransacReprojThreshold=4.0)
    if M is None or inl is None or inl.sum() < 25:
        return None, int(inl.sum()) if inl is not None else 0
    return np.vstack([M, [0, 0, 1]]), int(inl.sum())


def affine(f1, f2):
    """读文件版，自动遮 OSD。"""
    return affine_img(mask_osd(cv2.imread(f1, cv2.IMREAD_GRAYSCALE)),
                      mask_osd(cv2.imread(f2, cv2.IMREAD_GRAYSCALE)))


def settle_and_snap(rig, name, log, tries=5):
    """等画面稳定再抓图，避免抓到转动中的帧。"""
    prev = rig.snap(name + "_0.jpg")
    for i in range(1, tries + 1):
        _sleep(1.2)
        cur = rig.snap(f"{name}_{i}.jpg")
        M, _ = affine(prev, cur)
        if M is None:
            prev = cur
            continue
        if abs(M[0, 2]) < 2 and abs(M[1, 2]) < 2 and abs(M[0, 0] - 1) < 0.004:
            return cur
        log(f"      画面仍在动（{M[0,2]:+.1f},{M[1,2]:+.1f} 缩放{M[0,0]:.3f}）")
        prev = cur
    return prev


def _ncc(a, b):
    if a is None or b is None or a.size == 0:
        return 0.0
    if a.shape != b.shape:
        b = cv2.resize(b, (a.shape[1], a.shape[0]))
    a = a.astype(np.float32) - float(a.mean())
    b = b.astype(np.float32) - float(b.mean())
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-6 or nb < 1e-6:
        return 0.0
    return float((a * b).sum() / (na * nb))


def run_capture(rig, box, zoom=1.2, preset=1, out_dir=None,
                pos_th=100.0, zoom_tol=0.10, max_steps=25,
                sim_th=0.40, log=print,
                frame_w=960.0, frame_h=540.0, cx=480.0, cy=270.0):
    out_dir = out_dir or os.path.join(WORK, "captures")
    os.makedirs(out_dir, exist_ok=True)

    x1, y1, x2, y2 = [int(round(v)) for v in box]
    if x2 - x1 < 20 or y2 - y1 < 20:
        return dict(ok=False, reason="选框太小（<20px）", saved=None, steps=0, traj=[])
    tx, ty = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    bw = x2 - x1
    want_w = bw * zoom

    def home():
        rig.goto(preset)
        _sleep(4)

    log(f"① 调整机位 → 预置位 {preset}")
    home()
    ref_path = settle_and_snap(rig, "cap_ref", log)
    ref = cv2.imread(ref_path, cv2.IMREAD_GRAYSCALE)
    patch_ref = ref[y1:y2, x1:x2]
    if patch_ref.size == 0:
        return dict(ok=False, reason="选框越界", saved=None, steps=0, traj=[])
    log(f"② 框选 ({x1},{y1})-({x2},{y2})  宽 {bw}px，目标 {zoom:.2f} 倍 → {want_w:.0f}px")

    C = np.eye(3)
    prev = ref_path
    traj = []
    steps = 0
    lost = 0
    restarts = 0
    over_run = 0
    stall = 0
    last_res = 1e9
    last_score = 1e9
    reason = "max_steps"
    match_failed = False

    while steps < max_steps:
        s = math.hypot(C[0, 0], C[1, 0])
        p = C @ np.array([tx, ty, 1.0])
        dx, dy = p[0] - cx, p[1] - cy
        w_now = bw * s
        ratio = want_w / max(w_now, 1.0)
        res = max(abs(dx), abs(dy))
        in_frame = 0 <= p[0] <= frame_w and 0 <= p[1] <= frame_h
        traj.append([steps, round(float(p[0])), round(float(p[1])), round(float(w_now)),
                     round(float(dx)), round(float(dy))])
        log(f"③ [{steps}] 偏差 ({dx:+.0f},{dy:+.0f}) 框宽 {w_now:.0f}px 需放大 {ratio:.2f}x"
            + ("" if in_frame else "  【出画】"))

        pos_ok = abs(dx) <= pos_th and abs(dy) <= pos_th
        zoom_ok = abs(math.log(ratio)) <= zoom_tol
        if pos_ok and zoom_ok and not match_failed:
            reason = "ok"
            break

        # 倍率过冲：先尝试缩小救回（实测 zoomout 与 zoomin 对称），救不回再回位
        if ratio < 0.90:
            over_run += 1
            over_log = abs(math.log(ratio))
            if over_log <= 0.45 and over_run <= 3:
                ms = pick_zoom_ms(over_log)
                rig.ptz_direct("ptzZoomOut", ms, 129)
                log(f"   倍率过冲（已到目标的 {1/ratio:.2f} 倍），缩小 {ms}ms 救回 {over_run}/3")
                _sleep(ZOOM_WAIT)
                shot = rig.snap(f"cap_ovs{over_run}.jpg")
                M, ip = affine(prev, shot)
                steps += 1
                if M is not None:
                    C = M @ C
                    prev = shot
                    continue
                log("   缩小后仍匹配不上，回位重来")
            if over_run > 3:
                reason = "多次过冲，放弃"
                break
            log(f"   回位重来（过冲 {1/ratio:.2f} 倍）")
            home()
            prev = settle_and_snap(rig, f"cap_ov{over_run}", log)
            C = np.eye(3)
            lost = 0
            match_failed = False
            steps += 1
            continue

        # 目标丢失：先缩小找回
        if (not in_frame) or match_failed:
            lost += 1
            if lost > 2:
                if restarts >= 1:
                    reason = "目标丢失，缩小与回锚点均未找回"
                    break
                log("   连续丢失，回锚点重来")
                home()
                prev = settle_and_snap(rig, f"cap_rs{restarts+1}", log)
                C = np.eye(3)
                lost = 0
                match_failed = False
                restarts += 1
                steps += 1
                continue
            log("   → 缩小找回")
            rig.ptz("ptzZoomOut")
            _sleep(3)
            shot = settle_and_snap(rig, f"cap_lz{steps+1}", log)
            M, _ = affine(prev, shot)
            if M is not None:
                C = M @ C
                match_failed = False
            prev = shot
            steps += 1
            continue

        score = res + 200.0 * abs(math.log(ratio))
        if score >= last_score - 3:
            stall += 1
            if stall == 1:
                log("   没有进展，多等 4 秒再试")
                _sleep(4)
            elif stall >= 3:
                reason = "执行器无响应，无法到位"
                log("   连续三轮没有实际进展，放弃")
                break
        else:
            stall = 0
        last_score = score
        last_res = res

        wait = STEP_WAIT
        if not pos_ok:
            if abs(dx) >= abs(dy) and abs(dx) > pos_th:
                cmd = "ptzRight" if dx > 0 else "ptzLeft"
            else:
                cmd = "ptzDown" if dy > 0 else "ptzUp"
            rig.ptz(cmd)
            log(f"  → {cmd}（平移）")
        else:
            # 变倍：按 2026-11-23 标定的脉宽表选步长，宁小勿大
            need = math.log(ratio)
            cmd = "ptzZoomIn" if need > 0 else "ptzZoomOut"
            ms = pick_zoom_ms(abs(need))
            rig.ptz_direct(cmd, ms, 129)
            log(f"  → {cmd} @ {ms}ms（差 {abs(need):.2f} log ≈ {ratio:.2f}x）")
            wait = ZOOM_WAIT

        _sleep(wait)
        shot = rig.snap(f"cap_s{steps+1}.jpg")
        log(f"    等待 {wait:.0f}s 后抓图")
        M, ip = affine(prev, shot)
        steps += 1
        if M is None:
            log(f"   匹配失败（内点 {ip}）")
            match_failed = True
            prev = shot
            continue
        C = M @ C
        # 绝对重锚：直接对基准帧匹配一次，抵消逐轮累乘的漂移
        M_abs, ip_abs = affine(ref_path, shot)
        if M_abs is not None:
            s_abs = math.hypot(M_abs[0, 0], M_abs[1, 0])
            if ip_abs >= 50 and 0.45 <= s_abs <= 2.4:
                C = M_abs
                log(f"    重锚：对基准帧内点 {ip_abs}，尺度 {s_abs:.3f}")
        prev = shot

    if reason != "ok":
        log(f"④ 未完成对准（{reason}），不出图")
        home()
        return dict(ok=False, reason=reason, saved=None, steps=steps, traj=traj)

    # ④ 复核
    log("④ 复核")
    cur_path = settle_and_snap(rig, "cap_final", log)
    cur = cv2.imread(cur_path, cv2.IMREAD_GRAYSCALE)
    C_inv = np.linalg.inv(C)
    aligned = cv2.warpAffine(cur, C_inv[:2, :], (int(frame_w), int(frame_h)))
    sim = _ncc(patch_ref, aligned[y1:y2, x1:x2])
    s = math.hypot(C[0, 0], C[1, 0])
    p = C @ np.array([tx, ty, 1.0])
    dx, dy = p[0] - cx, p[1] - cy
    ratio = want_w / max(bw * s, 1.0)
    log(f"   相似度 {sim:.3f}（阈值 {sim_th:.2f}），偏差 ({dx:+.0f},{dy:+.0f})，"
        f"框宽 {bw*s:.0f}px，需放大 {ratio:.2f}x")

    if sim < sim_th:
        log("   复核不通过：不是同一个目标，拒绝出图（不切换到相似目标）")
        home()
        return dict(ok=False, reason=f"复核不通过（相似度 {sim:.3f}）",
                    saved=None, steps=steps, traj=traj, sim=sim)
    if abs(dx) > pos_th or abs(dy) > pos_th or abs(math.log(ratio)) > zoom_tol:
        log("   复核不通过：位置或倍率未达标，拒绝出图")
        home()
        return dict(ok=False, reason="复核不通过（位置/倍率未达标）",
                    saved=None, steps=steps, traj=traj, sim=sim)

    # ⑤ 保存
    half_w, half_h = bw * s / 2.0, (y2 - y1) * s / 2.0
    bx1 = max(0, int(p[0] - half_w)); bx2 = min(int(frame_w), int(p[0] + half_w))
    by1 = max(0, int(p[1] - half_h)); by2 = min(int(frame_h), int(p[1] + half_h))
    ts = time.strftime("%Y%m%d-%H%M%S")
    full_out = os.path.join(out_dir, f"full-{ts}.jpg")
    crop_out = os.path.join(out_dir, f"target-{ts}.jpg")
    color = cv2.imread(cur_path)
    cv2.imwrite(full_out, color)
    cv2.imwrite(crop_out, color[by1:by2, bx1:bx2])
    meta = {
        "device": rig.sid, "channel": rig.ch, "preset": preset,
        "box": [x1, y1, x2, y2], "zoom_requested": zoom,
        "zoom_achieved": round(float(s), 4), "sim": round(sim, 4),
        "offset": [round(float(dx), 1), round(float(dy), 1)],
        "crop": [bx1, by1, bx2, by2], "steps": steps,
        "traj": traj, "time": ts,
    }
    with open(os.path.join(out_dir, f"meta-{ts}.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    log(f"⑤ 保存 {os.path.basename(full_out)} / {os.path.basename(crop_out)}"
        f"（{bx2-bx1}×{by2-by1}）")

    log("⑥ 回位")
    home()
    return dict(ok=True, reason="ok", saved=crop_out, full=full_out,
                steps=steps, traj=traj, sim=sim,
                residual=(float(dx), float(dy)), width=float(bw * s), scale=float(s))


if __name__ == "__main__":
    import sys
    rig = Rig("05740102011111102101", "34020000001320000001")
    b = [float(v) for v in sys.argv[1:5]] if len(sys.argv) > 4 else [60, 80, 180, 200]
    z = float(sys.argv[5]) if len(sys.argv) > 5 else 1.2
    out = run_capture(rig, b, z)
    print("\n结果:", out["reason"], "| 步数:", out["steps"])


# ============ 角度闭环（依赖页面的 /lastpt 实时读数）============

PAGE = "http://127.0.0.1:8900"


def _last_pt():
    try:
        with urllib.request.urlopen(PAGE + "/lastpt", timeout=5) as r:
            return json.loads(r.read().decode())
    except Exception:  # noqa: BLE001
        return {}


def read_angle(prev_p=None, after_ts=0, need=3, timeout=9,
               min_score=0.7, max_jump=25):
    """读当前角度，五道校验：置信度、范围、跳变、ts 新鲜、三值一致。"""
    vals = []
    t0 = time.time()
    while len(vals) < need and time.time() - t0 < timeout:
        c = _last_pt()
        p = c.get("p")
        if p is None or (c.get("score") or 0) < min_score:
            time.sleep(0.3)
            continue
        if c.get("ts", 0) <= after_ts:
            time.sleep(0.3)
            continue
        if prev_p is not None and abs(p - prev_p) > max_jump:
            time.sleep(0.3)
            continue
        vals.append(p)
        time.sleep(0.32)
    if len(vals) >= need and len(set(vals)) == 1:
        return vals[0]
    return None


def move_to(rig, target_p, target_t=None, tol=5, max_rounds=6,
            pulse_ms=15, log=print):
    """把云台转到指定角度（±tol）。需要页面开着实时读数。

    返回 (成功, 最终读数, 轮数)
    """
    c = _last_pt()
    if c.get("p") is None:
        rig.ptz_direct("ptzLeft", pulse_ms, 129)   # 唤醒，制造 OSD
        time.sleep(1.3)
    cur = read_angle(after_ts=0)
    if cur is None:
        log("  起始角度读不到")
        return False, None, 0
    log(f"  起点 P{cur} → 目标 P{target_p}（±{tol}）")
    for r in range(1, max_rounds + 1):
        dp = target_p - cur
        dt = (target_t - c.get("t")) if (target_t is not None and c.get("t") is not None) else 0
        if abs(dp) <= tol:
            log(f"  到位 P{cur}，误差 {dp:+d}，{r-1} 轮")
            return True, cur, r - 1
        cmd = "ptzRight" if dp > 0 else "ptzLeft"
        ts0 = _last_pt().get("ts", 0)
        rig.ptz_direct(cmd, pulse_ms, 129)
        time.sleep(1.0)
        nxt = read_angle(prev_p=cur, after_ts=ts0)
        if nxt is None:
            log(f"  轮{r} 读数不可信，重试")
            continue
        log(f"  轮{r}: P{cur} → P{nxt}（差 {dp:+d}）")
        cur = nxt
        c = _last_pt()
    log(f"  未收敛，停在 P{cur}")
    return False, cur, max_rounds
