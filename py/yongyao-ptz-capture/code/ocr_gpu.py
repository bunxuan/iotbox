"""GPU 版 OSD 读数服务（独立进程，用 yolov11 环境跑）

监听 8901，收 {"img": "data:image/jpeg;base64,..."}，返回 {"ok":true,"p":..,"t":..,"z":..}

启动（必须先加 cuDNN/cuBLAS 到 PATH）：
  export PATH="/c/Users/zhuta/AppData/Roaming/Python/Python310/site-packages/nvidia/cudnn/bin:/c/Users/zhuta/AppData/Roaming/Python/Python310/site-packages/nvidia/cublas/bin:$PATH"
  /c/Anaconda/envs/yolov11/python.exe ocr_gpu.py
"""
import base64
import json
import re
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler

import cv2
import numpy as np
from rapidocr_onnxruntime import RapidOCR

ENG = None
LOCK = threading.Lock()


def engine():
    global ENG
    if ENG is None:
        ENG = RapidOCR(det_use_cuda=True, cls_use_cuda=True, rec_use_cuda=True)
    return ENG


def read_pt(im):
    h, w = im.shape[:2]
    crop = im[int(h * 0.84):int(h * 0.98), int(w * 0.07):int(w * 0.45)]
    crop = cv2.resize(crop, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    _, th = cv2.threshold(gray, 150, 255, cv2.THRESH_BINARY)
    with LOCK:
        res, _ = engine()(th)
    items = [(t, float(s)) for _, t, s in (res or [])]
    if not items:
        return {"ok": False, "raw": "", "error": "无文本", "score": 0.0}
    txt_best, score = max(items, key=lambda x: x[1])
    txt = txt_best.replace(' ', '')
    clean = re.sub(r'[^PTZ0-9]', '', txt)
    mp = re.search(r'P(\d+)T+(\d+)', clean)
    mz = re.search(r'[Z2](\d{2,3})', clean)
    if not mp and not mz:
        return {"ok": False, "raw": txt, "error": "未识别到 P/T 或 Z", "score": score}
    if mp:
        p, t = int(mp.group(1)[:3]), int(mp.group(2))
        if not (0 <= p <= 359 and -90 <= t <= 90):
            return {"ok": False, "raw": txt, "error": "超范围", "score": score}
        return {"ok": True, "raw": txt, "p": p, "t": t, "score": score}
    return {"ok": True, "raw": txt, "z": int(mz.group(1)), "score": score}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, payload, code=200):
        body = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/health"):
            return self._json({"ok": True})
        return self._json({"error": "not found"}, 404)

    def do_POST(self):
        if not self.path.startswith("/readpt"):
            return self._json({"error": "not found"}, 404)
        n = int(self.headers.get("Content-Length", "0"))
        try:
            d = json.loads(self.rfile.read(n).decode())
            b64 = d["img"]
            if ',' in b64:
                b64 = b64.split(',', 1)[1]
            im = cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), cv2.IMREAD_COLOR)
            if im is None:
                return self._json({"ok": False, "error": "图片解码失败"})
            return self._json(read_pt(im))
        except Exception as exc:  # noqa: BLE001
            return self._json({"ok": False, "error": str(exc)}, 500)


if __name__ == "__main__":
    print("预热模型…", flush=True)
    engine()
    print("GPU OCR 服务就绪: http://127.0.0.1:8901", flush=True)
    HTTPServer(("127.0.0.1", 8901), H).serve_forever()
