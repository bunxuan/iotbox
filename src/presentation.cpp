// presentation.cpp — L1 表示层实现：codec 攒包解析 / 端点管理 / 会话清理 / 鉴权 / 混合分派总线 / 门面
#include "iotbox/presentation.h"

#include <algorithm>
#include <cctype>

namespace iotbox {

// ==================================================================
//  JsonLineCodec — 行分帧: feed 攒粘包/补半包, decode 逐条取整帧
// ==================================================================
int JsonLineCodec::feed(const ByteBuffer& chunk) {
    // 把任意切分的原始字节追加进内部缓冲; 一次 feed 可能带来 0~多条完整帧。
    // 生产 MQTT/HTTP 的 codec 里, 这里是"按协议头长度字段切帧", 语义相同。
    buf_.append(reinterpret_cast<const char*>(chunk.data.data()), chunk.data.size());
    return static_cast<int>(chunk.data.size());   // 全部字节已吞入缓冲
}
bool JsonLineCodec::decode(Message& out) {
    const std::size_t nl = buf_.find('\n');        // 一条消息 = 一行
    if (nl == std::string::npos) return false;     // 尚无完整帧(半包), 等下一次 feed
    std::string line = buf_.substr(0, nl);         // 取到换行前
    buf_.erase(0, nl + 1);                         // 消费掉这一行
    // 去掉首尾空白
    while (!line.empty() && std::isspace(static_cast<unsigned char>(line.front()))) line.erase(line.begin());
    while (!line.empty() && std::isspace(static_cast<unsigned char>(line.back())))  line.pop_back();
    if (line.empty()) return decode(out);          // 空行: 递归取下一条

    JsonPtr j = Json::parse(line);
    if (!j) return false;                          // 非法 JSON: 丢该帧(生产应计数告警)
    out = Message{};
    out.type = MsgType::COMMAND;
    out.origin = proto_;
    out.payload.topic = (*j)["topic"].asString("cmd/unknown");
    out.payload.json  = j;
    // 约定 topic 以 "evt/" 开头的入站视作事件上报回执
    if (out.payload.topic.rfind("evt/", 0) == 0) out.type = MsgType::EVENT;
    return true;
}
bool JsonLineCodec::encode(const Message& m, ByteBuffer& out) {
    Json obj = Json::object();
    obj["topic"] = Json(m.payload.topic);          // 归一主题
    if (m.payload.json) obj["body"] = *m.payload.json;   // 结构化载荷内联
    obj["ts"] = Json(static_cast<std::int64_t>(m.timestamp));
    const std::string s = obj.dump() + "\n";       // 行分帧出口
    out.data.assign(s.begin(), s.end());
    return true;
}

// ==================================================================
//  EndpointManager
// ==================================================================
void EndpointManager::startAll() {
    for (auto& e : list_) {
        // 生产: e->listen(addr) 或 e->connect(addr); demo 视为已就绪
        if (!e->listen("")) e->connect("");
    }
}
void EndpointManager::stopAll() { for (auto& e : list_) e->close(); }
IEndpoint* EndpointManager::byProtocol(ProtocolId p) {
    for (auto& e : list_) if (e->protocol() == p) return e.get();
    return nullptr;
}

// ==================================================================
//  SessionManager — 清理超时未心跳的会话
// ==================================================================
void SessionManager::sweepExpired(std::int64_t now, std::int64_t ttlMs) {
    std::lock_guard<std::mutex> g(mtx_);
    for (auto it = sessions_.begin(); it != sessions_.end();) {
        if (now - it->second.lastHeartbeat > ttlMs) it = sessions_.erase(it);  // 过期 -> 删
        else ++it;
    }
}

// ==================================================================
//  AuthService — 设备白名单 + 极简 jwt(演示)
// ==================================================================
bool AuthService::checkDeviceToken(const Message& m) {
    // 约定: 设备消息 source 携带 DeviceId, 命中白名单即通过(生产加时间戳签名/HMAC 防重放)
    return std::find(deviceWhitelist_.begin(), deviceWhitelist_.end(), m.source) != deviceWhitelist_.end();
}
bool AuthService::checkJwt(const std::string& token, Permission& outRole) {
    // 演示格式: "role:admin" / "role:operator" ...  生产换真实 JWT 验签
    if (token.rfind("role:", 0) != 0) return false;
    const std::string r = token.substr(5);
    if (r == "admin")         outRole = Permission::ADMIN;
    else if (r == "operator") outRole = Permission::OPERATOR;
    else if (r == "control")  outRole = Permission::CONTROL;
    else if (r == "read")     outRole = Permission::READ;
    else return false;
    return true;
}

// ==================================================================
//  MessageBus — 混合分派(同Lane直通/跨Lane入队) + COW 无锁读 + 重入深度保护
//  见《交互下钻设计.md》§3.3
// ==================================================================
// 写订阅: COW——复制旧表 + 追加新项, 原子换指针; 读者永远持一份不可变快照, 无锁遍历。
void MessageBus::subscribe(const std::string& topic, Handler h) {
    std::lock_guard<std::mutex> g(mapMtx_);
    auto old = table_[topic];
    auto nv  = std::make_shared<std::vector<Sub>>();
    if (old) *nv = *old;                              // 拷旧订阅
    nv->push_back(Sub{ std::move(h), nullptr, true });// 新: 直通
    table_[topic] = nv;
}
void MessageBus::subscribe(const std::string& topic, QueueHandle<Message> q) {
    std::lock_guard<std::mutex> g(mapMtx_);
    auto old = table_[topic];
    auto nv  = std::make_shared<std::vector<Sub>>();
    if (old) *nv = *old;
    nv->push_back(Sub{ nullptr, std::move(q), false });// 新: 队列(跨 Lane)
    table_[topic] = nv;
}
MessageBus::Subs MessageBus::snapshot(const std::string& topic) const {
    std::lock_guard<std::mutex> g(mapMtx_);           // 仅在"取指针"这一瞬持锁
    auto it = table_.find(topic);
    return it == table_.end() ? nullptr : it->second;  // 之后遍历都在快照上, 不阻塞写者
}
void MessageBus::publish(const Message& m) {
    if (!m.timestamp) { /* 允许 0 时间戳, 交给调用方 */ }
    // BLK-1: 每线程独立重入计数(而非共享 atomic), 避免并发 publish 互相顶高深度导致随机丢消息。
    static thread_local int depth = 0;
    Subs subs = snapshot(m.payload.topic);             // 无锁读快照
    if (!subs) return;
    for (const auto& s : *subs) {
        if (s.direct) {
            // 直调分支: 重入深度保护, 超限则若有队列就转投队列, 否则丢弃(防递归爆栈)
            if (++depth > MAXR) {
                --depth;
                if (s.queue) s.queue->tryPush(Message(m));
                continue;
            }
            if (s.handler) s.handler(m);
            --depth;
        } else {
            // 队列分支: 交给对方 Lane 的输入队列, 按 topic 建队列时已定 DropPolicy
            if (s.queue) {
                Message copy = m;                      // 入队拷一份, 保证所有权独占
                s.queue->tryPush(std::move(copy));
            }
        }
    }
}
std::size_t MessageBus::subscriberCount(const std::string& topic) const {
    Subs subs = snapshot(topic);
    return subs ? subs->size() : 0;
}

// ==================================================================
//  PresentationLayer — 装配 & 收包流水线
// ==================================================================
void PresentationLayer::init(const JsonPtr& config, IMessageBus* bus, IAuthService* auth) {
    bus_  = bus;
    auth_ = auth;
    // 注册信令 codec(演示统一用行分帧 JSON; 生产每种协议各自实现)
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::MQTT));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::HTTP));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::WEBSOCKET));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::PRIVATE_TCP));
    // 建四类信令端点并接到收包流水线
    auto mqtt = std::make_shared<MqttEndpoint>();
    auto http = std::make_shared<HttpEndpoint>();
    auto ws   = std::make_shared<WebSocketEndpoint>();
    auto tcp  = std::make_shared<TcpEndpoint>();
    // 四个端点是不同具体类型, 必须先收敛成 IEndpoint 基类指针数组再遍历
    // (直接写 {mqtt, http, ws, tcp} 会因类型不同而推导失败)。
    const std::shared_ptr<IEndpoint> eps[] = {mqtt, http, ws, tcp};
    for (const auto& e : eps) { endpoints_.add(e); wireEndpoint(e); }
    (void)config;
}
void PresentationLayer::wireEndpoint(const std::shared_ptr<IEndpoint>& e) {
    const ProtocolId p = e->protocol();
    // 收包回调: 把原始字节交给"按协议的 codec", 攒包解析后 publish 到总线。
    IEndpoint* raw = e.get();
    raw->onReceive([this, p](ConnId c, const ByteBuffer& b) { injectInbound(p, c, b); });
}
void PresentationLayer::injectInbound(ProtocolId p, ConnId c, const ByteBuffer& raw) {
    IProtocolCodec* codec = codecs_.get(p);
    if (!codec) return;
    codec->feed(raw);                                   // 1) 喂字节, 处理粘包/半包
    Message m;
    while (codec->decode(m)) {                          // 2) 一次 feed 可能解出多帧
        // 3) 会话与鉴权: 建立/刷新会话
        Session& sess = sessions_.create(c);
        sess.lastHeartbeat = m.timestamp;
        if (auth_ && !sess.authed) {
            Permission role = Permission::NONE;
            const std::string tok = m.payload.json ? (*m.payload.json)["token"].asString("") : "";
            if (auth_->checkJwt(tok, role)) { sess.authed = true; sess.role = role; }
            else if (auth_->checkDeviceToken(m)) { sess.authed = true; sess.role = Permission::READ; }
        }
        if (!sess.authed) continue;                     // 未鉴权 -> 丢弃(不进 L2)
        m.source = c;
        if (bus_) bus_->publish(m);                     // 4) 归一消息进总线 -> L2
    }
}
int PresentationLayer::report(const Message& m) {
    // 主动上报: 按总线事件来源协议选出端口, 编码后发送(告警/心跳)
    IEndpoint* ep = endpoints_.byProtocol(m.origin);
    if (!ep) ep = endpoints_.byProtocol(ProtocolId::MQTT);   // 缺省走 MQTT
    if (!ep) return -1;
    ByteBuffer out;
    IProtocolCodec* codec = codecs_.get(ep->protocol());
    if (!codec || !codec->encode(m, out)) return -2;
    return ep->send(m.source, out);
}
// G-1 上报邮箱容量上限: 与"水位替代无限增长"硬规约一致, 满则丢最旧(告警上报允许极小概率丢旧值,
//   生产可改为落盘重试队列)。这里取一个足够宽松、又防失控的定值。
static constexpr std::size_t EGRESS_CAP = 1024;

void PresentationLayer::start() {
    endpoints_.startAll();
    // 起 T-Egress 上报消费线程: 总线直通只入队, 本线程负责编码 + send, 把网络 I/O 移出 L2 线程。
    if (!egressOn_.exchange(true)) {
        egressTh_ = std::thread(&PresentationLayer::egressLoop, this);
    }
}
void PresentationLayer::stop() {
    endpoints_.stopAll();
    // 先让 egress 线程退出等待, 再把残留邮箱项在本线程内同步排干, 避免丢最后几条上报。
    if (egressOn_.exchange(false)) {
        egressCv_.notify_all();
        if (egressTh_.joinable()) egressTh_.join();
    }
    for (;;) {
        Message m;
        {
            std::lock_guard<std::mutex> g(egressMtx_);
            if (egressQ_.empty()) break;
            m = std::move(egressQ_.front());
            egressQ_.pop_front();
        }
        report(m);
    }
}

void PresentationLayer::enqueueEgress(const Message& m) {
    {
        std::lock_guard<std::mutex> g(egressMtx_);
        if (egressQ_.size() >= EGRESS_CAP) egressQ_.pop_front();   // 满则丢最旧(有界, 防失控增长)
        egressQ_.push_back(m);                                      // 拷一份入队, 所有权交给消费者
    }
    egressCv_.notify_one();                                          // 唤醒 egress 线程
}

void PresentationLayer::egressLoop() {
    for (;;) {
        Message m;
        {
            std::unique_lock<std::mutex> lk(egressMtx_);
            egressCv_.wait(lk, [this]{ return !egressOn_.load() || !egressQ_.empty(); });
            if (egressQ_.empty()) {
                if (!egressOn_.load()) break;                        // 停机且已排空 -> 退出
                continue;
            }
            m = std::move(egressQ_.front());
            egressQ_.pop_front();
        }                                            // 出锁后再做慢操作(网络 send), 不阻塞生产者入队
        report(m);
    }
}

} // namespace iotbox
