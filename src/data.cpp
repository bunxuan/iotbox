// data.cpp — 文件后端落盘实现：四类 Store + DataManager 路由 + StorageUnit 消费
#include "iotbox/data.h"

#include <cstdio>          // std::rename(FILE*, 临时文件原子替换)
#include <cstdlib>         // std::strtoll
#include <fstream>
#include <sstream>

namespace iotbox {

// 统一的行序列化：把一条 Message 记成一行可读文本(demo), 生产替换为 SQL/二进制分片。
static std::string lineOf(const Message& m) {
    std::ostringstream os;
    os << m.timestamp << "|" << m.payload.topic << "|";
    if (m.payload.json) os << m.payload.json->dump();
    return os.str();
}

// ==================================================================
//  FileTimeSeriesStore —— 指标以 "ts|topic|json" 追加; 查询按时间戳过滤
// ==================================================================
int FileTimeSeriesStore::append(const WriteTask& t) {
    std::ofstream f(root_ + "ts.log", std::ios::app);   // 生产: 批量 + 按月分区表
    if (!f) return -1;
    f << lineOf(t.data) << "\n";
    return 0;
}
int FileTimeSeriesStore::queryRange(std::int64_t from, std::int64_t to, std::vector<Message>& out) {
    std::ifstream f(root_ + "ts.log");
    std::string line;
    while (std::getline(f, line)) {
        std::istringstream ls(line);
        std::string tsStr;
        std::getline(ls, tsStr, '|');
        const std::int64_t ts = std::strtoll(tsStr.c_str(), nullptr, 10);
        if (ts < from || ts > to) continue;             // 落在区间外 -> 跳过
        Message m; m.timestamp = ts;
        std::getline(ls, m.payload.topic, '|');
        std::string rest; std::getline(ls, rest);
        if (!rest.empty()) m.payload.json = Json::parse(rest);
        out.push_back(std::move(m));
    }
    return static_cast<int>(out.size());
}
void FileTimeSeriesStore::retention(std::int64_t) {
    // 生产: 把过期分片 move 到冷存储/回收站, 绝不硬删(数据可追溯)
}

// ==================================================================
//  FileMediaStore —— 抓拍图/录像片段按二进制落文件
// ==================================================================
int FileMediaStore::saveImage(const WriteTask& t) {
    if (t.path.empty()) return -1;
    std::ofstream f(root_ + t.path, std::ios::binary);   // 生产: 对象存储 + 去重
    if (!f) return -2;
    f.write(reinterpret_cast<const char*>(t.data.payload.bytes.data()),
            static_cast<std::streamsize>(t.data.payload.bytes.size()));
    return 0;
}
int FileMediaStore::saveClip(const WriteTask& t) { return saveImage(t); }   // 演示同路

// ==================================================================
//  FileConfigStore —— 临时文件 + rename 实现"原子替换", 断电不留半截配置
// ==================================================================
int FileConfigStore::put(const std::string& key, const JsonPtr& v) {
    const std::string finalPath = root_ + key + ".cfg";
    const std::string tmpPath   = finalPath + ".tmp";
    {
        std::ofstream f(tmpPath, std::ios::trunc);        // 先写临时文件
        if (!f) return -1;
        f << (v ? v->dump() : std::string("null"));
        f.flush();
    }
    return std::rename(tmpPath.c_str(), finalPath.c_str()); // 原子重命名替换旧值
}
JsonPtr FileConfigStore::get(const std::string& key) {
    std::ifstream f(root_ + key + ".cfg");
    if (!f) return nullptr;
    std::stringstream ss; ss << f.rdbuf();
    return Json::parse(ss.str());
}

// ==================================================================
//  FileEventLogStore —— 告警/事件倒查依据(append + grep)
// ==================================================================
int FileEventLogStore::appendEvent(const Message& m) {
    std::ofstream f(root_ + "event.log", std::ios::app);
    if (!f) return -1;
    f << lineOf(m) << "\n";
    return 0;
}
int FileEventLogStore::search(const std::string& q, std::vector<Message>& out) {
    std::ifstream f(root_ + "event.log");
    std::string line;
    while (std::getline(f, line)) {
        if (line.find(q) == std::string::npos) continue;  // 关键词过滤(生产用索引库)
        Message m;
        std::istringstream ls(line);
        std::string tsStr; std::getline(ls, tsStr, '|');
        m.timestamp = std::strtoll(tsStr.c_str(), nullptr, 10);
        std::getline(ls, m.payload.topic, '|');
        std::string rest; std::getline(ls, rest);
        if (!rest.empty()) m.payload.json = Json::parse(rest);
        out.push_back(std::move(m));
    }
    return static_cast<int>(out.size());
}

// ==================================================================
//  DataManager —— 门面 + 按 table 路由
// ==================================================================
void DataManager::init(const std::string& root) {
    ts_    = std::make_unique<FileTimeSeriesStore>(root);
    media_ = std::make_unique<FileMediaStore>(root);
    cfg_   = std::make_unique<FileConfigStore>(root);
    log_   = std::make_unique<FileEventLogStore>(root);
}
int DataManager::write(const WriteTask& t) {
    int r = -1;
    switch (t.table) {
        case 0: r = ts_    ? ts_->append(t)      : -1; break;
        case 1: r = media_ ? media_->saveImage(t): -1; break;
        case 3: r = log_   ? log_->appendEvent(t.data) : -1; break;
        case 2: { // 配置: key 取 path, 值取 json
            r = cfg_ ? cfg_->put(t.path.empty() ? std::string("cfg") : t.path, t.data.payload.json) : -1;
            break;
        }
        default: break;
    }
    if (r == 0) ++written_;
    return r;
}
void DataManager::flush() { /* 生产: 提交各 store 的批量缓冲; demo 每条即落盘, 无需额外刷 */ }

// ==================================================================
//  StorageUnit —— 消费落盘队列(actor), 盘慢时由队列策略(DISCARD_NEWEST)保护已有数据
// ==================================================================
void StorageUnit::init(RuntimeManager& rt) {
    WorkerUnitBase::init(rt);          // 输入队列: 块数组, 天然削峰 + 背压
}
void StorageUnit::handleNow(Task& t) {
    if (!store_) return;
    // 演示统一按"事件日志"落盘(topic==store/write); 生产按 topic/字段分派到 ts/media/cfg。
    WriteTask w;
    w.table = 3;                       // eventlog
    w.data  = t;
    if (t.payload.topic == "store/media") w.table = 1;   // 抓拍走媒体
    else if (t.payload.topic == "store/ts") w.table = 0; // 指标走时序
    if (store_->write(w) == 0) ++flushed_;
}
void StorageUnit::batchFlush() { if (store_) store_->flush(); }

} // namespace iotbox
