"""读 OSD 里的云台角度：P（水平）和 T（俯仰）。

只用固定区域 + 固定字体模板匹配，不依赖通用 OCR。
"""
import glob
import os

import cv2
import numpy as np

WORK = os.path.dirname(os.path.abspath(__file__))
TPL_DIR = os.path.join(WORK, "osd_tpl")
THRESH = 180
CW, CH = 16, 20

# 文字行的固定范围（960x540 帧）
BAND_Y = (484, 506)
P_X = (130, 218)      # P 值四位（P + 3 位数字）
T_X = (220, 300)      # T 值（T + 2 位数字）
MIN_W = 4


def _chars(gray, x0, x1):
    band = gray[BAND_Y[0]:BAND_Y[1], x0:x1]
    _, th = cv2.threshold(band, THRESH, 255, cv2.THRESH_BINARY)
    cols = (th > 0).sum(axis=0)
    out, run = [], None
    for i, v in enumerate(cols):
        if v > 0 and run is None:
            run = i
        elif v == 0 and run is not None:
            if i - run >= MIN_W:
                out.append((x0 + run, i - run, band[:, run:i]))
            run = None
    if run is not None and len(cols) - run >= MIN_W:
        out.append((x0 + run, len(cols) - run, band[:, run:]))
    return out


def _norm(patch):
    """直接缩放到固定尺寸后二值化（band 高度固定，位置稳定，无需 bbox）。"""
    p = cv2.resize(patch, (CW, CH), interpolation=cv2.INTER_AREA)
    return (p > 150).astype(np.float32)


def load_tpl():
    d = {}
    for f in glob.glob(os.path.join(TPL_DIR, "*.png")):
        img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if img.shape != (CH, CW):
            img = cv2.resize(img, (CW, CH), interpolation=cv2.INTER_AREA)
        d[os.path.basename(f)[:-4]] = (img > THRESH).astype(np.float32)
    return d


def save_tpl(label, patch):
    os.makedirs(TPL_DIR, exist_ok=True)
    m = _norm(patch)
    cv2.imwrite(os.path.join(TPL_DIR, label + ".png"), (m * 255).astype(np.uint8))


def _cls(patch, tpl):
    p = _norm(patch)
    best, sc = "?", -1.0
    for k, t in tpl.items():
        if k in "PT":
            continue
        v = float((p * t).sum() / (np.linalg.norm(p) * np.linalg.norm(t) + 1e-6))
        if v > sc:
            best, sc = k, v
    return best, sc


def read_p(frame, tpl=None):
    """返回水平角整数，读不出返回 None。"""
    g = cv2.imread(frame, cv2.IMREAD_GRAYSCALE) if isinstance(frame, str) else frame
    if g is None:
        return None
    tpl = tpl or load_tpl()
    cs = _chars(g, *P_X)
    if not cs:
        return None
    digits = cs[1:] if len(cs) >= 4 else cs
    s, scores = "", []
    for c in digits[:3]:
        ch, sc = _cls(c[2], tpl)
        s += ch
        scores.append(sc)
    return int(s) if s.isdigit() and min(scores) > 0.55 else None


def read_t(frame, tpl=None):
    """返回俯仰角整数，读不出返回 None。"""
    g = cv2.imread(frame, cv2.IMREAD_GRAYSCALE) if isinstance(frame, str) else frame
    if g is None:
        return None
    tpl = tpl or load_tpl()
    cs = _chars(g, *T_X)
    if len(cs) < 2:
        return None
    digits = cs[1:] if cs[0][1] < 6 else cs
    s, scores = "", []
    for c in digits[:2]:
        ch, sc = _cls(c[2], tpl)
        s += ch
        scores.append(sc)
    return int(s) if s.isdigit() and min(scores) > 0.55 else None


if __name__ == "__main__":
    import sys
    tpl = load_tpl()
    print("模板:", sorted(tpl.keys()))
    for f in sys.argv[1:]:
        print(f"{os.path.basename(f)}: P={read_p(f, tpl)} T={read_t(f, tpl)}")
