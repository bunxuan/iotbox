// presentation.h — L1 表示层(网络 + 表示合一)：只处理"对外信令协议"的统一管理与解析
//
// 信令协议：MQTT / HTTP / WebSocket / 私有TCP（媒体协议不在这里，见 driver.h 的虚拟设备）
// 职责链：开各类 Server & Client -> 字节流经 codec 解析归一成 Message -> 鉴权/会话 ->
//         经 IMessageBus 与 L2 交换。协议差异止步于此，L2 只认归一后的 Message。
//
// 引入成熟框架的位置(生产)：端点基于 Boost.Asio, 全部端点跑在同一 io_context；
//   MQTT/HTTP/WS 用对应库的 codec 实现替换下面 IProtocolCodec 的样例实现即可, 主干不动。
#ifndef IOTBOX_PRESENTATION_H
#define IOTBOX_PRESENTATION_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "iotbox/common.h"
#include "iotbox/runtime.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  可插拔协议编解码器：新增协议 = 加一个 codec, 不动主干(开闭原则)。
//  关键: feed() 负责处理 TCP 粘包/半包——把任意切分的字节攒成完整帧再交 decode()。
// ————————————————————————————————————————————————
class IProtocolCodec {
public:
    virtual ~IProtocolCodec() = default;
    virtual ProtocolId protocol() const = 0;
    virtual int  feed(const ByteBuffer& chunk) = 0;          // 投喂字节, 返回本次消费字节数
    virtual bool decode(Message& out) = 0;                   // 缓冲内若有完整帧 -> 归一消息(可能需多次调用)
    virtual bool encode(const Message&, ByteBuffer& out) = 0;// 消息 -> 待发送字节
};

// 行分帧 JSON 编解码器(演示样例)：一条消息 = 一行以 '\n' 结尾的 JSON。
//   真实里 MQTT/HTTP 各自实现, 但"feed 攒包 + decode 取整帧"的两段式接口一致。
class JsonLineCodec final : public IProtocolCodec {
public:
    explicit JsonLineCodec(ProtocolId p = ProtocolId::MQTT) : proto_(p) {}
    ProtocolId protocol() const override { return proto_; }
    int  feed(const ByteBuffer& chunk) override;
    bool decode(Message& out) override;
    bool encode(const Message&, ByteBuffer& out) override;
private:
    ProtocolId  proto_;
    std::string buf_;          // 粘包缓冲区: 存放"收到但尚不成帧"的半包字节
};

// codec 注册表: 按 ProtocolId 索引, 供 PresentationLayer 依来源端点取用
class CodecRegistry final {
public:
    void add(std::shared_ptr<IProtocolCodec> c) { map_[static_cast<int>(c->protocol())] = std::move(c); }
    IProtocolCodec* get(ProtocolId p) const {
        auto it = map_.find(static_cast<int>(p));
        return it == map_.end() ? nullptr : it->second.get();
    }
private:
    std::unordered_map<int, std::shared_ptr<IProtocolCodec>> map_;
};

// ————————————————————————————————————————————————
//  端点: 统一"服务端"与"客户端"。生产基于 Boost.Asio, demo 用可注入的收字节口模拟。
// ————————————————————————————————————————————————
class IEndpoint {
public:
    using RecvCb = std::function<void(ConnId, const ByteBuffer&)>;   // 收到一帧原始字节的回调
    virtual ~IEndpoint() = default;
    virtual ProtocolId protocol() const = 0;
    virtual bool listen(const std::string& addr) = 0;                // 服务端: 监听
    virtual bool connect(const std::string& addr) = 0;               // 客户端: 主动连
    virtual void close() = 0;
    virtual int  send(ConnId, const ByteBuffer&) = 0;                // 向连接发字节
    virtual void onReceive(RecvCb cb) = 0;                           // 注册收包回调
    // 演示注入: 模拟"网络收到一段字节", 触发 onReceive(生产由 Asio 读完成回调触发)
    void simulateInbound(ConnId c, const ByteBuffer& b) { if (recv_) recv_(c, b); }
protected:
    RecvCb recv_;
};

// 四种信令端点。demo 内部行为一致(委托 recv_), 差异留给真实协议实现填充。
class TcpEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::PRIVATE_TCP; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
class HttpEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::HTTP; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
class WebSocketEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::WEBSOCKET; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
class MqttEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::MQTT; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { ++sent_; return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
    std::size_t sentCount() const { return sent_; }
private:
    std::size_t sent_ = 0;   // 演示: 累计发送次数(观测上报是否发出)
};

// 端点总管: 装配期登记全部 Server/Client, 统一启停(你说的"开启各协议 Server/Client 并统一管理")
class EndpointManager final {
public:
    void add(std::shared_ptr<IEndpoint> e) { list_.push_back(std::move(e)); }
    void startAll();                                 // 按配置批量起 Server/Client
    void stopAll();
    IEndpoint* byProtocol(ProtocolId p);             // 供上报时按协议选出口
    auto& endpoints() { return list_; }
private:
    std::vector<std::shared_ptr<IEndpoint>> list_;
};

// ————————————————————————————————————————————————
//  会话与鉴权
// ————————————————————————————————————————————————
struct Session {
    ConnId        conn = 0;                    // 归属连接
    bool          authed = false;              // 是否已鉴权
    Permission    role = Permission::NONE;     // 鉴权后的角色(RBAC)
    std::vector<std::string> subscriptions;    // 已订阅主题(MQTT 语义)
    std::int64_t  lastHeartbeat = 0;           // 最近心跳时刻, 供过期清理
};
class ISessionManager {
public:
    virtual ~ISessionManager() = default;
    virtual Session& create(ConnId) = 0;
    virtual Session* get(ConnId) = 0;
    virtual void drop(ConnId) = 0;
    virtual void sweepExpired(std::int64_t now, std::int64_t ttlMs) = 0;  // 清理超时未心跳会话
};
class SessionManager final : public ISessionManager {
public:
    Session& create(ConnId c) override { return sessions_[c]; }
    Session* get(ConnId c) override { auto it = sessions_.find(c); return it==sessions_.end()?nullptr:&it->second; }
    void drop(ConnId c) override { sessions_.erase(c); }
    void sweepExpired(std::int64_t now, std::int64_t ttlMs) override;
    std::size_t count() const { return sessions_.size(); }
private:
    std::mutex mtx_;                                     // 会话表跨连接线程访问, 需加锁
    std::unordered_map<ConnId, Session> sessions_;
};

class IAuthService {
public:
    virtual ~IAuthService() = default;
    virtual bool checkDeviceToken(const Message&) = 0;               // 设备侧: 白名单 + 时间戳签名
    virtual bool checkJwt(const std::string& token, Permission& outRole) = 0;  // 人/平台侧
};
// 演示鉴权: 设备 token 白名单 + 极简"jwt"(角色:权限 字符串)。生产换 libjwt/国密。
class AuthService final : public IAuthService {
public:
    void allowDevice(DeviceId id) { deviceWhitelist_.insert(id); }
    bool checkDeviceToken(const Message& m) override;
    bool checkJwt(const std::string& token, Permission& outRole) override;
private:
    std::set<DeviceId> deviceWhitelist_;   // 允许接入的设备白名单
};

// ————————————————————————————————————————————————
//  统一消息总线: L1 与 L2 之间唯一通道(归一 Message 的发布/订阅)。
//  按《交互下钻设计.md》§3 实现混合分派 + COW 无锁读 + 重入深度保护:
//    同 Lane 订阅 -> 直通 handler(快);  跨 Lane 订阅 -> 入对方队列(隔离/背压)。
// ————————————————————————————————————————————————
class IMessageBus {
public:
    using Handler = std::function<void(const Message&)>;
    virtual ~IMessageBus() = default;
    // 直通订阅(同线程, 立即回调): 适合与发布者同 Lane 的轻量监听者
    virtual void subscribe(const std::string& topic, Handler h) = 0;
    // 队列订阅(跨线程): 消息进对方 Lane 的输入队列, 由对方线程处理
    virtual void subscribe(const std::string& topic, QueueHandle<Message> q) = 0;
    virtual void publish(const Message& m) = 0;
};

class MessageBus final : public IMessageBus {
public:
    void subscribe(const std::string& topic, Handler h) override;
    void subscribe(const std::string& topic, QueueHandle<Message> q) override;
    void publish(const Message& m) override;
    std::size_t subscriberCount(const std::string& topic) const;
private:
    // 单个订阅项: 要么直通(有 handler 且 direct), 要么入队(有 queue)
    struct Sub {
        Handler            handler;   // 直通回调(direct 时有值)
        QueueHandle<Message> queue;   // 队列出口(跨 Lane 时有值)
        bool               direct;    // 布线期决定: true=同Lane直通, false=跨Lane入队
    };
    using Subs = std::shared_ptr<const std::vector<Sub>>;   // 不可变订阅表快照(COW)

    Subs snapshot(const std::string& topic) const;          // 无锁读: 拿当前 shared_ptr 快照
    mutable std::mutex      mapMtx_;                        // 仅写(增订阅)时加锁; 读走快照不阻塞
    std::unordered_map<std::string, Subs> table_;           // topic -> 订阅表(COW 换指针)
    // BLK-1: 重入深度是"每线程栈"的概念, 绝不能用跨线程共享计数(高并发下会被无关线程顶高 -> 随机丢消息)。
    //   改为在 publish() 内用 thread_local 计数器, 故这里不再持有 depth_ 成员; MAXR 仍是每线程上限。
    static constexpr int    MAXR = 8;                       // 允许的最大重入层数(每线程)
};

// ————————————————————————————————————————————————
//  表示层门面: 装配端点/codec/会话/鉴权/总线, 管理生命周期, 并串起收包->解析->鉴权->发布。
// ————————————————————————————————————————————————
class PresentationLayer final {
public:
    void init(const JsonPtr& config, IMessageBus* bus, IAuthService* auth);  // 注册codec+建端点+绑bus
    void start();                                                            // 起 T1 网络I/O + T2 解析/路由 + T-Egress 上报线程
    void stop();
    // 演示: 从某协议端点注入一段原始字节, 走完整"codec.feed->decode->鉴权->publish"链
    void injectInbound(ProtocolId p, ConnId c, const ByteBuffer& raw);
    // 上报出口: 把待发 Message 编码后经对应端点发出(告警/心跳主动上报)
    int  report(const Message& m);
    // G-1: 异步上报入队。总线直通订阅回调在"发布者(编排 actor)线程"上只把消息拷进邮箱即刻返回,
    //   真正的编码 + 网络 send 由本层 egress 线程完成 —— 网络 I/O 不再占用/阻塞巡检状态机线程。
    void enqueueEgress(const Message& m);
    CodecRegistry&   codecs()   { return codecs_; }
    EndpointManager& endpoints(){ return endpoints_; }
private:
    void wireEndpoint(const std::shared_ptr<IEndpoint>& e);   // 把端点收包接到本层解析流水线
    void egressLoop();                                         // egress 线程体: 弹邮箱 -> report

    CodecRegistry     codecs_;
    EndpointManager   endpoints_;
    SessionManager    sessions_;
    IMessageBus*      bus_ = nullptr;   // 到 L2 的唯一通道(不拥有)
    IAuthService*     auth_ = nullptr;  // 鉴权服务(不拥有)

    // G-1 上报邮箱: 生产者=总线直通(任意线程), 消费者=egress 线程, 用互斥+条件变量解耦。
    std::mutex              egressMtx_;
    std::condition_variable egressCv_;
    std::deque<Message>     egressQ_;
    std::atomic<bool>       egressOn_{false};
    std::thread             egressTh_;   // 专用上报线程(T-Egress)
};

} // namespace iotbox

#endif // IOTBOX_PRESENTATION_H
