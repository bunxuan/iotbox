"""演示服务：静态页 + 闭环对准接口。

启动：python align_server.py
页面：http://127.0.0.1:8900/align.html
"""
import base64
import json
import os
import re
import threading
import time
import urllib.request
from http.server import HTTPServer, SimpleHTTPRequestHandler

import align_loop as L

WORK = os.path.dirname(os.path.abspath(__file__))
SID = "05740102011111102101"
CH = "34020000001320000001"

STATE = {
    "running": False,
    "log": [],
    "result": None,
    "started_at": None,
}
LOCK = threading.Lock()
_rig = None
_ocr = None
_ocr_lock = threading.Lock()
_LAST = {"p": None, "t": None, "z": None, "score": None, "ts": 0}
_FRAME = {"jpg": None, "ts": 0}
GPU_OCR = "http://127.0.0.1:8901"


def get_rig():
    global _rig
    if _rig is None:
        _rig = L.Rig(SID, CH)
    return _rig


def _log(msg):
    with LOCK:
        STATE["log"].append(str(msg))


def run(box, zoom):
    """执行一次完整采集：对准 → 复核 → 保存 → 回位。"""
    try:
        res = L.run_capture(get_rig(), box, zoom, preset=1, log=_log)
    except Exception as exc:  # noqa: BLE001
        _log("异常：" + str(exc)[:200])
        res = dict(ok=False, reason="异常 " + str(exc)[:80], saved=None, steps=0)
    res["rounds"] = res.get("steps", 0)
    if res.get("saved"):
        res["saved"] = os.path.basename(res["saved"])
    with LOCK:
        STATE["result"] = res
        STATE["running"] = False


def read_pt_from_b64(b64):
    """只转发 GPU 服务。GPU 服务不在就报错，不加载本地 CPU 模型。"""
    try:
        req = urllib.request.Request(
            GPU_OCR + "/readpt",
            data=json.dumps({"img": b64}).encode(),
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read().decode())
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": "GPU OCR 未启动: " + str(exc)[:60]}


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=WORK, **kw)

    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.send_header('Pragma', 'no-cache')
        super().end_headers()

    def _json(self, payload, code=200):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/currentframe"):
            with LOCK:
                fr = _FRAME.get("jpg")
            if not fr:
                return self._json({"ok": False, "error": "no frame"}, 404)
            body = base64.b64decode(fr)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.startswith("/lastpt"):
            with LOCK:
                return self._json(dict(_LAST))
        if self.path.startswith("/status"):
            with LOCK:
                return self._json({
                    "running": STATE["running"],
                    "log": STATE["log"][-60:],
                    "result": STATE["result"],
                })
        return super().do_GET()

    def do_POST(self):
        if self.path.startswith("/preset"):
            n = int(self.headers.get("Content-Length", "0"))
            try:
                d = json.loads(self.rfile.read(n).decode() or "{}")
            except Exception:
                d = {}
            idx = int(d.get("index", 1))
            try:
                get_rig().goto(idx)
                return self._json({"ok": True, "index": idx})
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "error": str(exc)}, 500)

        if self.path.startswith("/frame"):
            n = int(self.headers.get("Content-Length", "0"))
            try:
                d = json.loads(self.rfile.read(n).decode())
                b64 = d["img"]
                if ',' in b64:
                    b64 = b64.split(',', 1)[1]
                with LOCK:
                    _FRAME.update({"jpg": b64, "ts": time.time()})
                return self._json({"ok": True})
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "error": str(exc)}, 500)

        if self.path.startswith("/storept"):
            n = int(self.headers.get("Content-Length", "0"))
            try:
                d = json.loads(self.rfile.read(n).decode("utf-8"))
            except Exception:
                d = {}
            with LOCK:
                _LAST.update({"p": d.get("p"), "t": d.get("t"),
                              "z": d.get("z"), "score": d.get("score"),
                              "ts": time.time()})
            return self._json({"ok": True})

        if self.path.startswith("/readpt"):
            n = int(self.headers.get("Content-Length", "0"))
            try:
                payload = json.loads(self.rfile.read(n).decode("utf-8"))
                return self._json(read_pt_from_b64(payload["img"]))
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "error": str(exc)}, 500)

        if self.path.startswith("/ptz"):
            n = int(self.headers.get("Content-Length", "0"))
            try:
                p = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            except Exception:
                p = {}
            cmd = p.get("cmd", "stop")
            ms = int(p.get("ms", 0))
            try:
                rig = get_rig()
                if cmd == "stop":
                    rig.ptz_direct("stop", 0, 129)
                else:
                    rig.ptz(cmd)   # 走后端，与页面原逻辑一致
                return self._json({"ok": True, "cmd": cmd})
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "error": str(exc)}, 500)

        if not self.path.startswith("/align"):
            return self._json({"error": "not found"}, 404)
        n = int(self.headers.get("Content-Length", "0"))
        try:
            payload = json.loads(self.rfile.read(n).decode("utf-8"))
            box = [float(v) for v in payload["box"]]
            zoom = float(payload.get("zoom", 1.2))
            if len(box) != 4 or box[2] <= box[0] or box[3] <= box[1]:
                raise ValueError("box 非法")
            if not 0.5 <= zoom <= 2.5:
                raise ValueError("放大倍数必须在 0.5~2.5")
        except Exception as exc:  # noqa: BLE001
            return self._json({"started": False, "error": str(exc)}, 400)
        with LOCK:
            if STATE["running"]:
                return self._json({"started": False, "error": "正在对准，请等待"}, 409)
            STATE["running"] = True
            STATE["log"] = []
            STATE["result"] = None
            STATE["started_at"] = time.time()
        threading.Thread(target=run, args=(box, zoom), daemon=True).start()
        return self._json({"started": True})


if __name__ == "__main__":
    port = 8900
    print(f"服务启动：http://127.0.0.1:{port}/align.html")
    HTTPServer(("127.0.0.1", port), Handler).serve_forever()
