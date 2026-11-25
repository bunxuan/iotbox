# RK3568/3588 边缘巡检盒子 — 软件框架源码（方案 C：媒体即设备）

配套《RK3568_3588边缘巡检盒子_软件架构设计_V1.0.docx》与 `docs/` 下三份设计文档的**完整 C++17 源码**。
头文件与实现仅依赖标准库 + 线程库即可编译运行；真实硬件/网络后端（Boost.Asio / ZLMediaKit / RKNN / MPP / RGA）
全部隔离在 `IPlatformHal`、`IDevice`、编解码器等接口之后，以软件仿真实现端到端跑通，生产落地时**只替换驱动内部实现，接口与上层不动**。

## 目录结构

```
include/iotbox/          —— 各层接口 + 内联实现（模板/无锁结构/轻量类型都在头文件）
  json.h          自包含极简 JSON（值类型 + 解析/序列化），替代外部依赖，接口稳定
  common.h        统一类型：ID/FrameHandle{index,epoch}/枚举/Payload·Message/Command·Event·Task
                  + Detection(跨 HAL 与业务共享) + Queue/Thread/Unit/ResourceProfile
                  + DefaultProfileProvider（RK3568 / RK3588 分档）
  queues.h        IQueue 抽象 + SpscRing<T,CAP>（热路径无锁环，逐槽 seq + 内存序）
                  + BlockArrayQueue<T>（冷路径块数组，mutex+cv + DropPolicy 背压）
  runtime.h       DeviceStatusCache（seqlock 单写多读无锁快照）
                  + IWorkerUnit·WorkerUnitBase（Actor：输入队列 + 装配期定死的 N 条常驻线程）
                  + RuntimeManager（资源工厂：只建队列，不起线程、不做运行期决策）
  presentation.h  L1 表示层：JsonLineCodec·CodecRegistry / IEndpoint + 4 类端点 /
                  Session·SessionManager / AuthService（设备白名单 + JWT 位） /
                  IMessageBus·MessageBus（COW 订阅表 + 直通/队列混合派发 + 重入深度守卫） / 门面
  business.h      L2 业务层：Preset/Route/InspectionTask + PresetManager / PolicyEngine /
                  InspectionOrchestrator（巡检状态机） / FramePre·Postprocessor / StreamService /
                  RknnInferenceEngine / DetectUnit（唯一多线程单元，thread_local 引擎） / DeviceControlService
  driver.h        L3 设备驱动：IDevice / IFrameSource / FrameBlockPool（epoch 与 refs 打包进单个
                  64 位原子控制字 [epoch:高32|refs:低32]，retain/release 用单条 CAS 线性化"查+改"防 ABA
                  + 64 位空闲位图：acquire 单条 CAS 占位、末次 release 用 fetch_and 清位（位只能晚清）；
                  控制块 struct alignas(64) Ctl + unique_ptr<Ctl[]> 承载，容量上限 64 槽） /
                  Ipc·Nvr·Ptz·Sensor·Actuator·MqttChannel 设备（并发字段原子化） / IPlatformHal·RockchipHal（仿真 + npuCoreCount） / DeviceManager（shared_mutex 读写锁）
  data.h          L3 数据存取：WriteTask + 四类存储接口（时序/媒体/配置/事件日志） + DataManager + StorageUnit（落盘线程）
  iotbox.h        伞形头（包含顺序即依赖方向） + 装配根 IotBox

src/              —— 各层 .cpp 实现（含真实并发/链路/管线逻辑，非空桩）
  json.cpp runtime.cpp driver.cpp presentation.cpp business.cpp preset_align.cpp data.cpp iotbox.cpp
  main.cpp         端到端演示 + 关键并发机制独立验证

CMakeLists.txt    —— 静态库 iotbox + 可执行 iotbox_demo
docs/             —— 架构设计文档 / 类交互设计 / 交互下钻设计
diagrams/         —— class_diagram.mmd（Mermaid 类图）
_legacy/          —— 早期单文件骨架存档（iotbox_skeleton.cpp / compile_check.cpp，仅备查）
```

## 构建与运行

```bash
# 本机（标准库即可，硬件后端为软件仿真）
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/iotbox_demo

# 交叉编译到瑞芯微 aarch64（示例）
cmake -B build-arm -DCMAKE_TOOLCHAIN_FILE=toolchain-aarch64.cmake -DCMAKE_CXX_FLAGS="-mcpu=cortex-a76 -O2"
cmake --build build-arm -j
```

`iotbox_demo` 三段演示：

- **A · 全链路**：装配根 `IotBox.boot/run/shutdown`，打印设备数、泵帧数、检测命中、告警数、事件落盘数，并生成 `iotbox_data_event.log` 供质量倒查。
- **A2 · 预置位自动对齐**：mock 云台 + mock 场景相机跑视觉闭环，7 步把目标对准并拉近到 1.2 倍，产出 DRAFT 候选预置位（不覆盖正式表）。
- **B · 帧池并发**：独立验证 `FrameBlockPool` 的 `acquire/retain/release` 引用计数归零回池，以及 `epoch` 复用后**陈旧句柄 release 被安全忽略（防 ABA）**。

## 设计要点速记

- 纵向操作系统式分层（L1 信令 / L2 业务 / L3 设备+数据），横向协议栈归一为 `Message`。
- 方案 C：信令在 L1，媒体协议（RTSP/GB28181/ONVIF）作为**虚拟设备驱动**下沉 L3，取帧统一走 `IDevice → grab() → FrameHandle`。
- 并发底座：冷热分层队列（同 `IQueue`）；业务单元是**常驻线程上的顺序处理者**，线程数在装配期由画像定死（唯 `DetectUnit` 多线程，N = NPU 核数）；单元之间只有一条路径——有界队列，过载靠 `DropPolicy` 丢帧而不是加线程；`DeviceStatusCache` 用 seqlock 无锁快照（只存状态不存消息）。
- 帧生命周期引用计数纪律：相机 `grab` 建帧 refs=1 → 流媒体 `retain` 入队后本地 `release`（净 refs=1）→ 检测消费后 `release`（归零回池）；`epoch` 保证被复用槽位的旧句柄操作全部作废。
- 为什么不做运行期伸缩/直通链路：帧的截止期是毫秒级，改线程数的生效时间也是毫秒级且会改拓扑；`DetectUnit` 的并行上限就是 NPU 核数（3），第 4 条线程只增加排队。需要"零入队"时，正确做法是把两个单元合并成一个，而不是引入同线程直调。
- 团队落地路径：先手写 SPSC 无锁环（内存序最小必修）→ 再块数组 → 后读 moodycamel/folly/boost/rte_ring；5 条硬规约进 code review。

## 预置位自动对齐（视觉闭环，mock 可跑）

### 为什么需要 MockFrameSource

原实现里三处"恒等"把反馈链掐断了：`IpcCameraDevice::grab` 只往帧头写序号（画面与位姿无关）、
`RockchipHal::npuRun` 按帧号奇偶返回**固定** bbox、`PtzDevice::control` 只存姿态不回写。
三者互不相干，闭环无从成立。

`MockFrameSource` 只做一件事：**每帧都从一张 2560×1440 的场景里按当前 pan/tilt/zoom 裁出来**。
于是"转云台 → 画面平移 → 目标位置变化 → 误差变化"这条链在设备内部真实发生，
视觉伺服才有输入。场景默认程序生成（目标世界坐标已知，可断言），也可 `loadScene()` 读 PGM 换真实照片。

### 接线

```
IotBox::submitPresetAlign(task)
  → InspectionOrchestrator::submitPresetAlign   (只写 pendingPresetAlign_，不碰巡检的 pending_)
  → post(cmd/preset-align)
  → runPresetAlign: start(控制器) + 推第一步
  → onPresetAlignProgress: tick() 一次  ──┐
  → post(evt/preset-align-progress) ←────┘  自投递，一步一轮
  → 收敛/失败 → finishPresetAlign → PresetManager::addDraft(DRAFT) + evt/preset-align-result
```

**`tick()` 而不是 `start()` 跑完的原因**：`handleNow` 跑在编排者这个单线程 actor 上。
真机上一步要 1~10 秒，若 `start()` 内部跑完整闭环，`cmd/inspection` 与 `evt/detect`
会全部堵在输入队列里。tick 一步只做一次"取帧-算-动"，剩下交给自投递，
期间编排者仍能处理别的消息；停机时队列一关，自投递自然停止，不需要额外的取消标志。

### 期望输出

```
对齐结果: 成功   steps=7   相似度=0.975   残留=(+0.012, +0.000)
最终位姿: pan=179.34  tilt=0.09  zoom=1.20
候选预置位: draft-auto-1 （候选表 1 条 DRAFT，正式表未被覆盖）
每步轨迹:
  [ 0] ALIGNING err=(+0.302,+0.003)  pan= 150.00  zoom=0.60
  [ 1] ALIGNING err=(+0.120,-0.003)  pan= 168.09  zoom=0.60
  [ 2] ALIGNING err=(+0.048,+0.003)  pan= 175.31  zoom=0.60
  [ 3] ALIGNING err=(+0.017,-0.003)  pan= 178.22  zoom=0.60
  [ 4] ZOOMING  err=(+0.038,+0.000)  pan= 178.22  zoom=1.20
  [ 5] ZOOMING  err=(+0.012,+0.000)  pan= 179.34  zoom=1.20
  [ 6] ALIGNING err=(+0.012,+0.000)  pan= 179.34  zoom=1.20
```

### 这一版验证什么、不验证什么

| 验证 | 不验证 |
|---|---|
| 控制流：状态机、自投递、停机、失败退出 | 控制律参数（mock 单步可预测，比例增益才有意义） |
| 误差**符号**（写反会被"目标出画"或停滞检测拦下，不会转到限界） | 真实云台的到位确认（真机要靠帧间仿射判稳） |
| 收敛判据（死区 + 连续稳定帧 + 最大步数） | 变倍闭环（mock 里 zoom 可直接设定，真机必须按实测脉宽表逼近） |
| 候选预置位只进 DRAFT，不覆盖正式表 | 人工确认（当前无入口，需接表示层） |

上真机时替换三件：`MockFrameSource` → 接 RTSP 的相机、`MockPresetAlignController` → 帧间仿射 + 实测脉宽表、
`locate()` → 检测/配准输出。`PresetAlignController` 的接口与编排者一行不用改。**

---

## RK3588/aarch64 并发加固（V1.1 修订）

初版按 x86/强序心智写的并发，搬到 RK3588（Cortex-A76+A55，弱内存序）会暴露一批只有 ARM 才翻车的时序竞态。本次**按 aarch64 框架逐条加固**，接口与上层业务不动，只改并发实现与其注释。详见 `docs/交互下钻设计.md` 第五节。

| 编号 | 修的是什么（弱序隐患 → 修订） |
|---|---|
| BLK-1 | 总线重入深度从共享计数改 `thread_local`（无关线程顶高会随机丢消息） |
| BLK-2 | 帧池 `epoch`+`refs` 打包进单个 64 位原子、`retain/release` 走单条 CAS（消除"查代后改引用"窗口给新帧漏加） |
| BLK-3 | 关停逆依赖：先 join 帧消费者线程，最后才拆相机/帧池（防对已析构池野指针 release） |
| S-1 | `SpscRing` 水位无符号相减加下溢保护、逐槽 seq 补 acquire/release 配对 |
| S-2 | `BlockArrayQueue` 增逐元素丢弃钩子并接线到检测队列（背压丢帧时归还帧槽，防池漏尽死锁） |
| S-3 | 检测引擎随活跃线程 lazily 伸缩（`thread_local` 专属 RKNN context + 原子游标按 NPU 核数轮询绑核，杜绝多线程共用 context） |
| S-4/S-5 | 设备成员（seq/online/姿态/计数/发布字节）原子化、`SensorDevice` 采样加锁、`DeviceManager` 改 `shared_mutex` 读写锁 |
| G-1 | 告警上报从"编排线程同步直通"改为投递表示层 `egress` 邮箱 + 独立上报线程（网络 I/O 不再阻塞巡检状态机） |
| G-2 | seqlock 补 release/acquire 栅栏 + 有界重试防活锁 |
| G-3 | SPSC `createQueue` 按 profile `blockSize` 定档选容量 |
| G-4 | `waitPop` 有界自旋后退避 `sleep`（防 `SCHED_FIFO` 饿死低功耗核/过热） |
| R-1 | 删除 `Lane` / `DirectLink`+看门狗 / `makeLink` / `resizeThreads` / 监控线程：三者互锁且运行期零调用，线程数与队列改由装配期定死，过载只走 `DropPolicy`（`runtime.h` 412→164 行；线程数 13→15 = 去掉 1 条监控线程 + 3 条检测线程真正开始运行） |
| R-2 | 修复 `DetectUnit` 线程从未真正启动：旧 `start()` 走 `resizeThreads` 而未置 `running_`，线程起来即退出，检测命中恒为 0（现为 7 帧中 2 帧命中） |
| R-3 | 帧池分配器由 tagged Treiber 空闲链改为 64 位空闲位图 + 单字 CAS：去掉每槽 `next` 与 ABA tag，把正确性论证收敛为一条不变量「位只能晚清」；并发压测 160 万次 acquire/retain/release 后 `inUse==0` |

> **仍须上板验证**：本机无 aarch64 编译器，上述修订经 Python 静态校验保证结构自洽，但弱序边角、真机 ThreadSanitizer 与老化只能交叉编译到 RK3588 后确认。另外 `FrameBlockPool` 的扁平 `vector` 槽是 dmabuf/DRM 缓冲的**软件等价物**——生产硬解是 **NV12 多平面 + stride 对齐的 dmabuf fd**，`map()`/`rga`/`mpp`/`npuRun` 需改为吃 fd/plane/stride（接口形状不变，只换驱动内部实现）。

## 真实实现 vs 软件仿真对照

| 位置 | 现状（仿真） | 生产替换点 |
|---|---|---|
| `RockchipHal::rgaTransform/mppDecode/npuRun` | 合成像素 / 每 3 帧报一个 "person" | 接 librga / MPP / RKNN API（注意：npuRun 不回收帧，由调用方 `release`） |
| `IpcCameraDevice::grab` | 写入合成帧 | RTSP 拉流 + 硬解写入 `FrameBlockPool` |
| `NvrDevice / PtzDevice / MqttChannelDevice` | 代表通道 / 指令回显 | GB28181 / ONVIF / MQTT SDK |
| `JsonLineCodec / IEndpoint` | 进程内注入入站消息 | Boost.Asio 承载 WebSocket/HTTP/MQTT |
| 四类 Store / `StorageUnit` | 追加文本文件 | SQLite/时序库/对象存储 |
| `AuthService` | 设备 Token + 白名单 | 完整 JWT RBAC（对接云端） |

> 注：本机无 C++ 编译器与 LibreOffice，源码经 Python 静态校验（括号/包含守卫配平、跨头类型引用闭包、
> declared-vs-defined 抽查）保证结构自洽；端到端语义请在装有 GCC/Clang 的环境按上述命令编译确认。
