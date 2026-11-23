"""脉宽 → 放大倍数 单步标定。

每次试次：回预置位1 → 等稳 → 抓基准帧 → 单发一条 zoomin（指定脉宽）→ 抓结果帧。
测量：裁掉 OSD 上下带，用 SIFT 仿射求尺度 + 中心缩放 NCC 复核。
读数：8901 GPU OCR，动作期间反复抓 Z，确认指令是否真被执行。

用法：python pulse_zoom_test.py [--pulses 100,300,600] [--reps 2]
"""
import argparse
import base64
import json
import os
import time
import urllib.request

import cv2
import numpy as np

import align_loop as L

OUT = os.path.join(L.WORK, "pt")
GPU = "http://127.0.0.1:8901/readpt"
SID = "05740102011111102101"
CH = "34020000001320000001"


def ocr(path):
    b64 = base64.b64encode(open(path, "rb").read()).decode()
    req = urllib.request.Request(GPU, data=json.dumps({"img": b64}).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=15) as r:
            return json.loads(r.read().decode())
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc)[:50]}


def crop_scene(path):
    """裁掉上下 OSD 带，只留中间纯画面。"""
    im = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if im is None:
        return None
    h = im.shape[0]
    return im[int(h * 0.07):int(h * 0.80), :]


def scale_sift(pa, pb):
    a, b = crop_scene(pa), crop_scene(pb)
    if a is None or b is None:
        return None, 0, 0.0
    ka, da = L._sift.detectAndCompute(a, None)
    kb, db = L._sift.detectAndCompute(b, None)
    if da is None or db is None:
        return None, 0, 0.0
    good = [m for m, n in cv2.BFMatcher().knnMatch(da, db, k=2) if m.distance < 0.8 * n.distance]
    if len(good) < 15:
        return None, len(good), 0.0
    p1 = np.float32([ka[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
    p2 = np.float32([kb[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
    M, inl = cv2.estimateAffinePartial2D(p1, p2, method=cv2.RANSAC, ransacReprojThreshold=4.0)
    if M is None or inl is None:
        return None, 0, 0.0
    return float(M[0, 0]), int(inl.sum()), float(np.median(np.abs(M[0, 0] - 1)))


def ncc(a, b):
    a = a.astype(np.float32) - a.mean()
    b = b.astype(np.float32) - b.mean()
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    return 0.0 if na < 1e-6 or nb < 1e-6 else float((a * b).sum() / (na * nb))


def scale_ncc(pa, pb, lo=0.80, hi=4.00, step=0.02):
    A, B = crop_scene(pa), crop_scene(pb)
    if A is None or B is None or A.shape != B.shape:
        return None, 0.0
    best_s, best_v = 1.0, -2.0
    s = lo
    while s <= hi + 1e-6:
        M = np.float32([[s, 0, (1 - s) * A.shape[1] / 2], [0, s, (1 - s) * A.shape[0] / 2]])
        v = ncc(cv2.warpAffine(A, M, (A.shape[1], A.shape[0]), flags=cv2.INTER_LINEAR), B)
        if v > best_v:
            best_v, best_s = v, s
        s += step
    return round(best_s, 3), round(best_v, 4)


def snap_stable(rig, tag, log, tries=8):
    prev = rig.snap(tag + "_s0.jpg")
    for i in range(1, tries + 1):
        time.sleep(1.5)
        cur = rig.snap(f"{tag}_s{i}.jpg")
        M, n, _ = scale_sift(prev, cur)
        if M is not None and abs(M - 1) < 0.004 and n >= 40:
            return cur
        prev = cur
    log(f"    {tag} 未完全静止，用最后一帧")
    return prev


def read_z(path, tries=3):
    for _ in range(tries):
        r = ocr(path)
        if r.get("ok") and "z" in r:
            return r["z"], r.get("score", 0)
        time.sleep(0.3)
    return None, 0


def trial(rig, pulse, i, log):
    log(f"\n── 试次 {i}  脉宽 {pulse}ms ──")
    rig.goto_direct(1)
    time.sleep(2.0)
    before = snap_stable(rig, f"p{pulse}_{i}_before", log)
    zb, _ = read_z(before)
    log(f"    基准帧 Z={zb}")

    t0 = time.time()
    rig.ptz_direct("ptzZoomIn", ms=pulse, spd=129)
    cost = time.time() - t0

    # 动作期间抓 Z，最多 6 秒
    zs = []
    for k in range(6):
        shot = rig.snap(f"p{pulse}_{i}_live{k}.jpg")
        z, sc = read_z(shot, tries=1)
        if z is not None:
            zs.append(z)
        time.sleep(0.4)
    time.sleep(2.0)
    after = snap_stable(rig, f"p{pulse}_{i}_after", log)

    s1, inl, _ = scale_sift(before, after)
    s2, v2 = scale_ncc(before, after)
    ze, _ = read_z(after)
    moved = bool((s1 is not None and abs(np.log(s1)) > 0.02) or (zb is not None and zs and max(zs) != zb))
    log(f"    耗时 {cost:.2f}s  Z 序列 {zs}  末帧 Z={ze}")
    log(f"    SIFT 尺度 {s1}  内点 {inl}   |   NCC 尺度 {s2}  匹配度 {v2}  → {'动了' if moved else '没动'}")
    return dict(pulse=pulse, rep=i, z_before=zb, z_seq=zs, z_after=ze,
                scale_sift=None if s1 is None else round(s1, 4), inliers=inl,
                scale_ncc=s2, ncc=v2, cost=round(cost, 2), moved=moved,
                before=os.path.basename(before), after=os.path.basename(after))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pulses", default="100,300,600")
    ap.add_argument("--reps", type=int, default=2)
    a = ap.parse_args()
    pulses = [int(x) for x in a.pulses.split(",")]
    os.makedirs(OUT, exist_ok=True)
    rig = L.Rig(SID, CH)
    log = lambda m: print(m, flush=True)  # noqa: E731
    rows = []
    for pulse in pulses:
        for i in range(1, a.reps + 1):
            try:
                rows.append(trial(rig, pulse, i, log))
            except Exception as exc:  # noqa: BLE001
                log(f"    试次失败：{exc}")
                rows.append(dict(pulse=pulse, rep=i, error=str(exc)[:120]))
    with open(os.path.join(OUT, "result.json"), "w", encoding="utf-8") as f:
        json.dump(rows, f, ensure_ascii=False, indent=1, default=str)
    log("\n===== 汇总 =====")
    log(f"{'脉宽':>6} {'次':>3} {'SIFT尺度':>10} {'内点':>5} {'NCC尺度':>8} {'匹配度':>7} {'Z前':>4} {'Z序':>10} {'动了':>4}")
    for r in rows:
        if "error" in r:
            log(f"{r['pulse']:>6} {r['rep']:>3}  ERROR {r['error']}")
            continue
        log(f"{r['pulse']:>6} {r['rep']:>3} {str(r['scale_sift']):>10} {r['inliers']:>5} "
            f"{str(r['scale_ncc']):>8} {r['ncc']:>7} {str(r['z_before']):>4} "
            f"{str(r['z_seq']):>10} {'Y' if r['moved'] else 'N':>4}")
    rig.goto_direct(1)
    log("\n已回预置位 1")


if __name__ == "__main__":
    main()
