// driver.cpp — L3 设备实现：媒体设备合成帧、现场设备、驱动工厂、注册表(含心跳线程)、HAL 仿真后端
#include "iotbox/driver.h"

#include <chrono>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>

namespace iotbox {

namespace {
// 往帧槽写一段"合成像素"：以帧序号做可辨认填充，便于端到端验证帧确实流动。
// 生产替换: 这里由 MPP 硬解把 RTSP/GB28181 码流解码后写入同一槽(零拷贝 DMA)。
void writeSynthetic(FrameBlockPool& pool, const FrameHandle& h, std::uint32_t seq) {
    void* p = pool.map(h);
    if (!p) return;
    std::uint8_t* b = static_cast<std::uint8_t*>(p);
    const std::size_t n = pool.frameBytes();
    if (n >= 8) {
        std::memcpy(b, &seq, sizeof(seq));          // 头 4 字节: 帧序号
        b[4] = 0xAD; b[5] = 0xDE;                   // 魔数: 标记这是一帧有效合成数据
        // 填充少量内容代表像素, demo 不铺满大帧以省内存
        for (std::size_t i = 8; i < n && i < 64; ++i) b[i] = static_cast<std::uint8_t>(seq + i);
    }
}
} // namespace

// ============================================================
//  媒体设备：IPC 摄像头
// ============================================================
int IpcCameraDevice::open(const DeviceConfig& c) {
    id_ = c.id;
    online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; s.ts = static_cast<std::int64_t>(c.id);
    cache_.publish(s);
    return 0;
}
int IpcCameraDevice::configure(const JsonPtr& params) {
    // 生产: 解析 RTSP URL / 分辨率 / 帧率并下发给 ZLMediaKit 会话
    if (params) {
        w_   = static_cast<int>((*params)["width"].asInt(w_));
        h_   = static_cast<int>((*params)["height"].asInt(h_));
        fps_ = static_cast<int>((*params)["fps"].asInt(fps_));
    }
    return 0;
}
int IpcCameraDevice::read(ByteBufferView& out, int) {
    // 摄像头的主用法是 grab 取帧句柄; read 仅回一个"最新帧序号"的头部视图供非流式探测
    static std::uint8_t hdr[4];
    const std::uint32_t s = seq_.load(std::memory_order_relaxed);   // 原子读(与 grab 的写跨线程)
    std::memcpy(hdr, &s, 4);
    out.data = hdr; out.len = 4;
    return 0;
}
int IpcCameraDevice::control(const Command& cmd, JsonPtr) {
    // 例: 抓拍、切换夜视; 演示只回执成功
    (void)cmd;
    return 0;
}
void IpcCameraDevice::close() {
    online_.store(false, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::OFFLINE; cache_.publish(s);
}
void IpcCameraDevice::heartbeat() {
    // 生产: 检查取流是否断流/长时间无帧 -> 若异常置 FAULT
    DeviceStatus s;
    s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.ts    = static_cast<std::int64_t>(seq_.   load(std::memory_order_relaxed));   // 用帧号当"存活计数器"
    cache_.publish(s);                            // 单写者发布无锁快照
}
bool IpcCameraDevice::grab(FrameHandle& out, int) {
    if (!online_.load(std::memory_order_relaxed)) return false;
    if (!pool_.acquire(out)) return false;        // 池空 -> 交上层按 DropPolicy 丢旧/阻塞(背压)
    const std::uint32_t s = seq_.fetch_add(1, std::memory_order_relaxed) + 1u;   // 原子推进帧序号
    writeSynthetic(pool_, out, s);                // 生产者拥有 refs=1, 填入合成帧
    return true;
}

// ============================================================
//  媒体设备：NVR(多路)
// ============================================================
int NvrDevice::open(const DeviceConfig& c) {
    id_ = c.id; online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; cache_.publish(s);
    return 0;
}
int NvrDevice::configure(const JsonPtr& params) {
    if (params) {
        w_   = static_cast<int>((*params)["width"].asInt(w_));
        h_   = static_cast<int>((*params)["height"].asInt(h_));
        fps_ = static_cast<int>((*params)["fps"].asInt(fps_));
    }
    return 0;
}
int NvrDevice::control(const Command& cmd, JsonPtr) { (void)cmd; return 0; }
void NvrDevice::close() { online_.store(false, std::memory_order_release); DeviceStatus s; s.state = DeviceState::OFFLINE; cache_.publish(s); }
void NvrDevice::heartbeat() {
    DeviceStatus s; s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.ts = static_cast<std::int64_t>(seq_.load(std::memory_order_relaxed)); cache_.publish(s);
}
bool NvrDevice::grab(FrameHandle& out, int) {
    if (!online_.load(std::memory_order_relaxed)) return false;
    if (!pool_.acquire(out)) return false;
    const std::uint32_t s = seq_.fetch_add(1, std::memory_order_relaxed) + 1u;
    writeSynthetic(pool_, out, s);
    return true;
}

// ============================================================
//  云台 PtzDevice
// ============================================================
int PtzDevice::open(const DeviceConfig& c) {
    id_ = c.id; online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; cache_.publish(s);
    return 0;
}
int PtzDevice::control(const Command& cmd, JsonPtr args) {
    // 约定: payload.json 携带 action=goto/turn/stop 与 pan/tilt/zoom
    if (args) {
        const std::string act = (*args)["action"].asString("goto");
        if (act == "goto") {
            // 以"当前姿态"为默认值读取, 再用原子 store 写回(与 heartbeat() 的 load 并发安全)
            pan_.store((*args)["pan"].asNumber(pan_.load(std::memory_order_relaxed)),   std::memory_order_relaxed);
            tilt_.store((*args)["tilt"].asNumber(tilt_.load(std::memory_order_relaxed)), std::memory_order_relaxed);
            zoom_.store((*args)["zoom"].asNumber(zoom_.load(std::memory_order_relaxed)), std::memory_order_relaxed);
        }
    }
    (void)cmd;
    return 0;
}
void PtzDevice::heartbeat() {
    DeviceStatus s; s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.metrics.v0 = static_cast<std::int64_t>(pan_.load(std::memory_order_relaxed) * 100);   // 姿态也进快照, 供上层无锁读
    s.metrics.v1 = static_cast<std::int64_t>(tilt_.load(std::memory_order_relaxed) * 100);
    cache_.publish(s);
}

// ============================================================
//  MockFrameSource：世界场景 + 视口 —— 视觉闭环的"传感器"
//  这里唯一的职责是"按位姿产出一帧真实随动画面"，不做任何业务判断。
// ============================================================
MockFrameSource::MockFrameSource(PtzDevice* ptz)
    : MockFrameSource(ptz, View{}) {}

MockFrameSource::MockFrameSource(PtzDevice* ptz, const View& v)
    : ptz_(ptz)
    , view_(v)
    , pool_(8, static_cast<std::size_t>(v.outW) * static_cast<std::size_t>(v.outH))
{
    buildScene(7);
}

int MockFrameSource::open(const DeviceConfig& c) {
    id_ = c.id;
    online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; s.ts = static_cast<std::int64_t>(c.id);
    cache_.publish(s);
    return 0;
}
void MockFrameSource::close() {
    online_.store(false, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::OFFLINE; cache_.publish(s);
}
void MockFrameSource::heartbeat() {
    DeviceStatus s;
    s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.ts    = static_cast<std::int64_t>(seq_.load(std::memory_order_relaxed));
    cache_.publish(s);
}
bool MockFrameSource::grab(FrameHandle& out, int) {
    if (!online_.load(std::memory_order_relaxed)) return false;
    if (!pool_.acquire(out)) return false;              // 池空 -> 交上层按背压处理
    auto* p = static_cast<std::uint8_t*>(pool_.map(out));
    if (!p) { pool_.release(out); return false; }
    renderTo(p);
    seq_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

// 视口推导：世界宽代表 360°，一屏只占 fovDeg/360，zoom 再除以倍数。
//   pan 增大 -> 视口右移 -> 画面内容左移（与现场实测"P 增大向右转"一致）
//   tilt 增大 -> 视口下移
void MockFrameSource::viewport(double& x0, double& y0, double& w, double& h) const {
    const double pan  = ptz_ ? ptz_->pan()  : 180.0;
    const double tilt = ptz_ ? ptz_->tilt() : 0.0;
    const double zoom = ptz_ ? std::max(0.2, ptz_->zoom()) : 1.0;

    w = static_cast<double>(sceneW_) * (view_.fovDeg / 360.0) / zoom;
    h = w * static_cast<double>(view_.outH) / static_cast<double>(view_.outW);
    if (h > sceneH_) { h = sceneH_; w = h * view_.outW / view_.outH; }

    const double cx = pan / 360.0 * sceneW_;
    const double cy = (tilt + 90.0) / 180.0 * sceneH_;

    x0 = std::max(0.0, std::min(static_cast<double>(sceneW_) - w, cx - w * 0.5));
    y0 = std::max(0.0, std::min(static_cast<double>(sceneH_) - h, cy - h * 0.5));
}

void MockFrameSource::renderTo(std::uint8_t* dst) {
    double x0, y0, vw, vh;
    viewport(x0, y0, vw, vh);

    const int W = view_.outW, H = view_.outH;
    for (int y = 0; y < H; ++y) {
        int sy = static_cast<int>(y0 + (y + 0.5) * vh / H);
        sy = sy < 0 ? 0 : (sy >= sceneH_ ? sceneH_ - 1 : sy);
        const std::uint8_t* row  = scene_.data() + static_cast<std::size_t>(sy) * sceneW_;
        std::uint8_t*       drow = dst + static_cast<std::size_t>(y) * W;
        for (int x = 0; x < W; ++x) {
            int sx = static_cast<int>(x0 + (x + 0.5) * vw / W);
            sx = sx < 0 ? 0 : (sx >= sceneW_ ? sceneW_ - 1 : sx);
            drow[x] = row[sx];
        }
    }
}

// 合成场景：低频噪声底 + 网格 + 中心高亮目标块。
// 目标世界坐标固定 (sceneW/2, sceneH/2)，因此"收敛到 pan=180/tilt=0"是可断言的 ground truth。
void MockFrameSource::buildScene(unsigned seed) {
    scene_.assign(static_cast<std::size_t>(sceneW_) * sceneH_, 48);

    std::uint32_t st = seed ? seed : 1u;
    auto rnd = [&st]() { st = st * 1664525u + 1013904223u; return (st >> 16) & 0xFFFFu; };

    // 8x8 块级噪声：直接逐像素随机的话，缩放后是雪花，找块与配准都不稳
    constexpr int kCell = 8;
    for (int y = 0; y < sceneH_; y += kCell) {
        for (int x = 0; x < sceneW_; x += kCell) {
            const auto v = static_cast<std::uint8_t>(40 + rnd() % 46);
            const int ye = std::min(y + kCell, sceneH_);
            const int xe = std::min(x + kCell, sceneW_);
            for (int yy = y; yy < ye; ++yy) {
                std::uint8_t* row = &scene_[static_cast<std::size_t>(yy) * sceneW_];
                for (int xx = x; xx < xe; ++xx) row[xx] = v;
            }
        }
    }
    // 网格线：给画面提供结构，便于人眼确认"确实在平移"
    for (int x = 0; x < sceneW_; x += 160)
        for (int y = 0; y < sceneH_; ++y) scene_[static_cast<std::size_t>(y) * sceneW_ + x] = 25;
    for (int y = 0; y < sceneH_; y += 160) {
        std::uint8_t* row = &scene_[static_cast<std::size_t>(y) * sceneW_];
        for (int x = 0; x < sceneW_; ++x) row[x] = 25;
    }

    // 目标：220x220 @ 灰度 210，内部 60x60 @ 250（偏心细节让质心更稳）
    const int cx = sceneW_ / 2, cy = sceneH_ / 2;
    const int half = 110;
    for (int y = cy - half; y < cy + half; ++y) {
        if (y < 0 || y >= sceneH_) continue;
        std::uint8_t* row = &scene_[static_cast<std::size_t>(y) * sceneW_];
        for (int x = cx - half; x < cx + half; ++x) {
            if (x < 0 || x >= sceneW_) continue;
            const bool inner = (x > cx - 30 && x < cx + 30 && y > cy - 30 && y < cy + 30);
            row[x] = inner ? 250 : 210;
        }
    }
}

// PGM(P5) 灰度图：8 位无压缩，读真实照片只需 ffmpeg 转一下，无需引入图像库
bool MockFrameSource::loadScene(const std::string& pgmPath) {
    std::ifstream f(pgmPath, std::ios::binary);
    if (!f) return false;

    auto nextToken = [&f]() -> std::string {
        std::string t;
        while (f) {
            int c = f.get();
            if (c == '#') { while (f && c != '\n') c = f.get(); continue; }   // 跳过注释行
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
            if (c == EOF) return t;
            t.push_back(static_cast<char>(c));
            while (f) {
                int d = f.peek();
                if (d == ' ' || d == '\t' || d == '\r' || d == '\n' || d == EOF) break;
                t.push_back(static_cast<char>(f.get()));
            }
            return t;
        }
        return t;
    };

    if (nextToken() != "P5") return false;
    const int w = std::atoi(nextToken().c_str());
    const int h = std::atoi(nextToken().c_str());
    const int mx = std::atoi(nextToken().c_str());
    if (w <= 8 || h <= 8 || mx <= 0 || mx > 255) return false;
    f.get();                                  // 头部后的单个空白字节

    std::vector<std::uint8_t> buf(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    f.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    if (!f) return false;

    scene_  = std::move(buf);
    sceneW_ = w;
    sceneH_ = h;
    return true;
}

// ============================================================
//  传感器 SensorDevice(Modbus 轮询 -> 物理量 -> 快照)
// ============================================================
int SensorDevice::open(const DeviceConfig& c) {
    id_ = c.id; online_.store(true, std::memory_order_release);
    {   // 一次性把编码缓冲定长(= MetricsSnapshot 大小), 之后 heartbeat 只原地覆盖字节,
        // 使 read() 返回的视图指针恒定有效(消除 S-4 的悬垂/重分配竞态)。
        std::lock_guard<std::mutex> g(snapMtx_);
        lastBytes_.data.resize(sizeof(last_));
    }
    DeviceStatus s; s.state = DeviceState::ONLINE; cache_.publish(s);
    return 0;
}
int SensorDevice::read(ByteBufferView& out, int) {
    std::lock_guard<std::mutex> g(snapMtx_);
    out.data = lastBytes_.data.data();      // 视图指向设备内部定长缓冲(指针稳定, 不 realloc)
    out.len  = lastBytes_.data.size();
    return 0;
}
void SensorDevice::heartbeat() {
    const std::uint64_t t = tick_.fetch_add(1, std::memory_order_relaxed) + 1u;
    {
        std::lock_guard<std::mutex> g(snapMtx_);   // 与 read() 串行化, 消除字节级撕裂
        // 生产: modbus 读寄存器换算物理量; 这里生成一个随 tick 变化的模拟量
        last_.v0 = static_cast<std::int64_t>(20 + (t % 10));       // 例如 温度
        last_.v1 = static_cast<std::int64_t>(50 + (t % 50));       // 例如 湿度
        std::memcpy(lastBytes_.data.data(), &last_, sizeof(last_));    // 定长原地覆盖, 不 resize
    }
    DeviceStatus s; s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.ts = static_cast<std::int64_t>(t); s.metrics = last_;
    cache_.publish(s);
}

// ============================================================
//  执行器 ActuatorDevice
// ============================================================
int ActuatorDevice::open(const DeviceConfig& c) {
    id_ = c.id; online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; cache_.publish(s);
    return 0;
}
int ActuatorDevice::write(const void*, std::size_t len) {
    if (!online_.load(std::memory_order_relaxed)) return -1;
    lastWriteLen_.store(len, std::memory_order_relaxed);   // 演示: 记录写入长度(生产为下发+等确认/超时回滚)
    return 0;
}
int ActuatorDevice::control(const Command& cmd, JsonPtr) { (void)cmd; return 0; }
void ActuatorDevice::heartbeat() {
    DeviceStatus s; s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.metrics.v0 = static_cast<std::int64_t>(lastWriteLen_.load(std::memory_order_relaxed)); cache_.publish(s);
}

// ============================================================
//  上报通道 MqttChannelDevice
// ============================================================
int MqttChannelDevice::open(const DeviceConfig& c) {
    id_ = c.id; online_.store(true, std::memory_order_release);
    DeviceStatus s; s.state = DeviceState::ONLINE; cache_.publish(s);
    return 0;
}
int MqttChannelDevice::write(const void*, std::size_t len) {
    if (!online_.load(std::memory_order_relaxed)) return -1;
    published_.fetch_add(len, std::memory_order_relaxed);   // 演示: 累计上报字节(原子累加)
    return 0;
}
void MqttChannelDevice::heartbeat() {
    DeviceStatus s; s.state = online_.load(std::memory_order_relaxed) ? DeviceState::ONLINE : DeviceState::FAULT;
    s.metrics.v0 = static_cast<std::int64_t>(published_.load(std::memory_order_relaxed)); cache_.publish(s);
}

// ============================================================
//  驱动工厂
// ============================================================
std::unique_ptr<IDevice> DriverFactory::create(const DeviceConfig& c) {
    switch (c.type) {
        case DeviceType::CAMERA:   return std::make_unique<IpcCameraDevice>();
        case DeviceType::NVR:      return std::make_unique<NvrDevice>();
        case DeviceType::PTZ:      return std::make_unique<PtzDevice>();
        case DeviceType::SENSOR:   return std::make_unique<SensorDevice>();
        case DeviceType::ACTUATOR: return std::make_unique<ActuatorDevice>();
        case DeviceType::CHANNEL:  return std::make_unique<MqttChannelDevice>();
    }
    return nullptr;
}

// ============================================================
//  虚拟设备注册表 + 心跳线程(T6)
// ============================================================
int DeviceManager::registerDevice(std::unique_ptr<IDevice> d) {
    if (!d) return -1;
    const DeviceId id = d->id();
    std::unique_lock<std::shared_mutex> g(mapMtx_);   // S-5: 写(插入/覆盖)排他
    devices_[id] = std::move(d);
    return 0;
}
IDevice* DeviceManager::find(DeviceId id) {
    std::shared_lock<std::shared_mutex> g(mapMtx_);   // 读共享
    auto it = devices_.find(id);
    return it == devices_.end() ? nullptr : it->second.get();
}
std::vector<IDevice*> DeviceManager::enumerate(DeviceType t) {
    std::shared_lock<std::shared_mutex> g(mapMtx_);
    std::vector<IDevice*> r;
    for (auto& kv : devices_) if (kv.second->type() == t) r.push_back(kv.second.get());
    return r;
}
void DeviceManager::unregister(DeviceId id) {
    std::unique_lock<std::shared_mutex> g(mapMtx_);   // 写排他(运行期热拔)
    devices_.erase(id);
}

void DeviceManager::startAll(const std::vector<DeviceConfig>& cfgs) {
    // 声明式: 按配置清单批量 create + open, 让"加设备"退化为"加一行配置"
    {
        std::unique_lock<std::shared_mutex> g(mapMtx_);   // 批量写排他
        for (const auto& c : cfgs) {
            auto dev = factory_.create(c);
            if (!dev) continue;
            dev->open(c);
            dev->configure(c.params);
            devices_[c.id] = std::move(dev);
        }
    }
    // 起 T6 心跳/采集线程: 周期遍历所有设备刷新无锁快照
    hbOn_.store(true);
    hb_ = std::thread(&DeviceManager::heartbeatLoop, this);
}
void DeviceManager::startHeartbeat() {
    if (hbOn_.exchange(true)) return;              // 已在跑 -> 幂等返回
    hb_ = std::thread(&DeviceManager::heartbeatLoop, this);
}
void DeviceManager::stopAll() {
    // 先停线程再拆表: 必须在【未持有 mapMtx_ 写锁】时 join, 否则心跳线程正等读锁会死锁。
    hbOn_.store(false);
    if (hb_.joinable()) hb_.join();
    std::unique_lock<std::shared_mutex> g(mapMtx_);
    for (auto& kv : devices_) kv.second->close();
    devices_.clear();
}
void DeviceManager::beatOnce() {                 // 供无后台线程的确定性演示调用
    std::vector<IDevice*> snapshot;
    {   std::shared_lock<std::shared_mutex> g(mapMtx_);
        snapshot.reserve(devices_.size());
        for (auto& kv : devices_) snapshot.push_back(kv.second.get());
    }
    for (auto* d : snapshot) d->heartbeat();     // 出锁后再调, 避免长时间持表锁
}
void DeviceManager::heartbeatLoop() {
    using namespace std::chrono_literals;
    while (hbOn_.load(std::memory_order_relaxed)) {
        // 读锁下只拷裸指针, 出锁后调用各设备 heartbeat()(其内部各有自己的锁/IO, 可能耗时)。
        std::vector<IDevice*> snapshot;
        {   std::shared_lock<std::shared_mutex> g(mapMtx_);
            snapshot.reserve(devices_.size());
            for (auto& kv : devices_) snapshot.push_back(kv.second.get());
        }
        for (auto* d : snapshot) d->heartbeat();
        std::this_thread::sleep_for(200ms);      // 200ms 一轮采集/探活
    }
}

// ============================================================
//  HAL 仿真后端(生产替换为 librga / mpp / rknn)
// ============================================================
int RockchipHal::rgaTransform(const FrameHandle& in, int w, int h, FrameHandle& out, FrameBlockPool& pool) {
    // 仿真: 申请一个输出槽, 把输入槽前若干字节"搬"过去并盖上新尺寸标记。
    // 生产: rga_im_submit 做 NV12->RGB / 缩放, 直接输出到另一 DMA 槽(零拷贝)。
    (void)w; (void)h;
    if (!pool.acquire(out)) return -1;
    const void* src = pool.map(in);
    void*       dst = pool.map(out);
    if (src && dst) std::memcpy(dst, src, 64 < pool.frameBytes() ? 64 : pool.frameBytes());
    return 0;
}
int RockchipHal::mppDecode(const void* pkt, std::size_t len, FrameHandle& out, FrameBlockPool& pool) {
    (void)pkt; (void)len;
    // 仿真: 解码即"从码流产出一帧", 这里只申请槽并标记
    return pool.acquire(out) ? 0 : -1;
}
int RockchipHal::npuRun(int modelId, const FrameHandle& in, std::vector<Detection>& out, FrameBlockPool& pool) {
    (void)modelId;
    // 仿真: 读帧头序号, 依奇偶产出一个假检测, 让告警链路可跑通。
    // 生产: rknn_run 前向 + 后处理 NMS, 输出真实 Detection 列表。
    const auto* b = static_cast<const std::uint8_t*>(pool.map(in));
    std::uint32_t seq = 0;
    if (b) std::memcpy(&seq, b, sizeof(seq));
    // 只读帧、不在此释放: 槽的引用计数由调用方 DetectUnit 统一 retain/release
    if (seq % 3 == 0) {                              // 每 3 帧造一次命中
        Detection d; d.label = "person"; d.score = 0.8f;
        d.x = 0.1f; d.y = 0.1f; d.w = 0.3f; d.h = 0.5f;
        out.push_back(d);
    }
    return 0;
}

} // namespace iotbox
