# 永耀云台采集工具

单目标训练图采集工具。流程：调整机位 → 框选 → 对准放大 → 复核 → 保存 → 回位。

设备：海康网络球机，经 LiveGBS 国标平台接入。

---

## 一、组成

| 文件 | 作用 | 端口 |
|---|---|---|
| `code/align_server.py` | 主服务：页面、云台转发、读数中转、出图 | 8900 |
| `code/align.html` | 操作页：起流、云台按钮、框选、自动对准、录制 | — |
| `code/align_loop.py` | 采集闭环：角度闭环、变倍闭环、复核、保存 | — |
| `code/ocr_gpu.py` | OSD 读数服务（GPU），输出 P/T/Z | 8901 |
| `code/osd_read.py` | OSD 读数（CPU 版，备用） | — |
| `code/pulse_zoom_test.py` | 变倍脉宽标定脚本 | — |
| `code/zoom_fit.py` | 中心缩放倍数测量 | — |
| `code/mock_rig.py` | 离线仿真，不需要真机 | — |
| `code/mpegts.js` | 页面播放器依赖 | — |

文档在 `docs/`：

- `云台精确控制实测结论.md` 能力边界、延迟、踩坑
- `变倍脉宽标定.md` 脉宽与放大倍数的实测曲线
- `自动对准闭环.md` 闭环接线与实测记录
- `永耀项目协议与接口清单.md` 四段接口全表

---

## 二、启动

### 1. 前置

- 后端服务：`yongyao-intelligent-starter.jar`，监听 9005，上下文 `/yongyao-intelligent`
- LiveGBS：`https://spjk.p-weishi.com:61999` 可访问
- Python：主服务用 3.10+，OCR 需 `onnxruntime-gpu` 与 cuDNN 9

### 2. 装依赖

```bash
pip install -r requirements.txt
```

### 3. 起 OCR（GPU）

```bash
export PATH="/c/Users/<user>/AppData/Roaming/Python/Python310/site-packages/nvidia/cudnn/bin:/c/Users/<user>/AppData/Roaming/Python/Python310/site-packages/nvidia/cublas/bin:$PATH"
python code/ocr_gpu.py
```

CPU 环境改用 `osd_read.py`，速度约慢 5 倍。

### 4. 起主服务

```bash
cd code
python align_server.py
```

打开 `http://127.0.0.1:8900/align.html`。

### 5. 页面操作

1. 点「起流」，等画面出现
2. 用方向键把镜头调到机位，或点「⌂ 回预置位1」
3. 在画面上拖框，圈住目标
4. 填放大倍数（0.5~2.5），点「自动对准」
5. 出图后查看右侧缩略图；日志区显示每步偏差

---

## 三、参数

`align_loop.run_capture` 的主要参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `pos_th` | 100 | 位置容差，像素 |
| `zoom_tol` | 0.10 | 倍数容差，±10%。单步最小 1.10 倍，做不到更细 |
| `max_steps` | 25 | 最大步数 |
| `sim_th` | 0.40 | 复核相似度阈值，低于此值不出图 |
| `STEP_WAIT` | 10 秒 | 平移后等待 |
| `ZOOM_WAIT` | 3 秒 | 变倍后等待 |

变倍脉宽由 `ZOOM_TABLE` 决定，按实测标定，不要凭经验改。

---

## 四、已知限制

| 限制 | 原因 |
|---|---|
| 变倍单步最小 1.10 倍 | 150ms 以下在死区内 |
| 变倍单条抖动 ±7% | 设备执行不稳定，只能闭环逼近 |
| 静止时读不到角度 | OSD 只在动作期间显示 |
| 读一次角度要转约 5° | 同上，是本机制的固有代价 |
| ±1° 定位做不到 | 单步最小 5° |
| 尺度超过 2.4 倍时重锚失效 | 两帧重叠太少，SIFT 内点不足 |

目标丢失时的规则：先缩小找回；找不回回锚点重来；仍不行就不出图。**不切换到相似目标。**

---

## 五、自检

```bash
# 服务是否活着
curl http://127.0.0.1:8901/health
curl -o /dev/null -w "%{http_code}\n" http://127.0.0.1:8900/align.html

# 直接触发一次采集（框 470,170 - 610,350，放大 1.2 倍）
curl -X POST http://127.0.0.1:8900/align \
  -H "Content-Type: application/json" \
  -d '{"box":[470,170,610,350],"zoom":1.2}'
curl http://127.0.0.1:8900/status
```

正常结果：`ok: true`，`steps` 1~3，`sim` 大于 0.95。

---

## 六、重新标定变倍

设备更换或镜头保养后重跑：

```bash
cd code
python -u pulse_zoom_test.py --pulses 150,200,300,600,800 --reps 2
```

把结果填回 `align_loop.ZOOM_TABLE`。
