"""用"中心缩放"假设测变倍倍数：比 SIFT 仿射更稳。"""
import cv2
import numpy as np


def zoom_center(img, s):
    """以画面中心为原点放大 s 倍（s>1 放大）。"""
    h, w = img.shape[:2]
    M = np.float32([[s, 0, (1 - s) * w / 2], [0, s, (1 - s) * h / 2]])
    return cv2.warpAffine(img, M, (w, h), flags=cv2.INTER_LINEAR)


def ncc(a, b):
    a = a.astype(np.float32) - a.mean()
    b = b.astype(np.float32) - b.mean()
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    return 0.0 if na < 1e-6 or nb < 1e-6 else float((a * b).sum() / (na * nb))


def fit_zoom(before, after, lo=0.80, hi=2.60, step=0.02):
    """返回 (最佳倍数, 该倍数下的 NCC, 全部曲线)。"""
    A = cv2.imread(before, cv2.IMREAD_GRAYSCALE)
    B = cv2.imread(after, cv2.IMREAD_GRAYSCALE)
    if A is None or B is None:
        return None, 0, []
    if A.shape != B.shape:
        B = cv2.resize(B, (A.shape[1], A.shape[0]))
    curve = []
    best_s, best_v = 1.0, -2.0
    s = lo
    while s <= hi + 1e-6:
        v = ncc(zoom_center(A, s), B)
        curve.append((round(s, 2), round(v, 4)))
        if v > best_v:
            best_v, best_s = v, s
        s += step
    return round(best_s, 3), round(best_v, 4), curve


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 3:
        print("用法: python zoom_fit.py before.jpg after.jpg")
        sys.exit(1)
    s, v, curve = fit_zoom(sys.argv[1], sys.argv[2])
    print(f"最佳倍数 {s}  匹配度 {v}")
    top = sorted(curve, key=lambda x: -x[1])[:6]
    print("前 6 名:", top)
