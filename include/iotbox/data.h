// data.h — L3 数据存取：存储接口 + 专职落盘线程(StorageUnit, 1~N 线程)
//
// 思路：业务侧只 post(Message 落盘任务) -> 进落盘单元输入队列; 盘慢则水位升高 ->
//       RuntimeManager 依画像增派落盘线程(与检测单元同一伸缩机制)。
//   本实现用"追加文本/二进制到 root 下文件"演示落盘语义; 生产替换为
//   MySQL(时序表按月分区) / 对象存储(媒体) / etcd 或本地 KV(配置) / 事件库。
//   四类 Store 各自独立, DataManager 只是聚合门面。
#ifndef IOTBOX_DATA_H
#define IOTBOX_DATA_H

#include <memory>
#include <string>
#include <vector>

#include "iotbox/common.h"
#include "iotbox/queues.h"
#include "iotbox/runtime.h"

namespace iotbox {

// 落盘任务描述：table 选目标库, data 携带记录体, path 仅媒体文件用。
struct WriteTask {
    int         table = 0;    // 0=ts 1=media 2=cfg 3=eventlog
    Message     data;         // 记录体(topic + bytes/json)
    std::string path;         // 媒体文件目标路径(仅 media)
};

// —— 四类存储接口 ——
class ITimeSeriesStore {
public: virtual ~ITimeSeriesStore() = default;
    virtual int append(const WriteTask&) = 0;
    virtual int queryRange(std::int64_t from, std::int64_t to, std::vector<Message>& out) = 0;
    virtual void retention(std::int64_t keepUntil) = 0;   // 过期分片移入回收, 不硬删
};
class IMediaStore {
public: virtual ~IMediaStore() = default;
    virtual int saveImage(const WriteTask&) = 0;
    virtual int saveClip(const WriteTask&) = 0;
};
class IConfigStore {
public: virtual ~IConfigStore() = default;
    virtual int put(const std::string& key, const JsonPtr&) = 0;  // 原子替换(临时文件+rename)
    virtual JsonPtr get(const std::string& key) = 0;
};
class IEventLogStore {
public: virtual ~IEventLogStore() = default;
    virtual int appendEvent(const Message&) = 0;
    virtual int search(const std::string& q, std::vector<Message>& out) = 0;
};

// —— 数据管理门面 ——
class IDataManager {
public:
    virtual ~IDataManager() = default;
    virtual ITimeSeriesStore* ts() = 0;
    virtual IMediaStore*      media() = 0;
    virtual IConfigStore*     config() = 0;
    virtual IEventLogStore*   events() = 0;
    virtual int  write(const WriteTask&) = 0;   // 统一入口: 按 table 路由到对应 store
    // 把各 store 的批量缓冲落盘(StorageUnit::batchFlush 通过门面调用, 故必须在此契约里)
    virtual void flush() = 0;
};

// 文件后端的四类 Store 实现(逐类见 data.cpp)
class FileTimeSeriesStore final : public ITimeSeriesStore {
public: explicit FileTimeSeriesStore(std::string root) : root_(std::move(root)) {}
    int append(const WriteTask&) override;
    int queryRange(std::int64_t from, std::int64_t to, std::vector<Message>& out) override;
    void retention(std::int64_t keepUntil) override;
private: std::string root_;
};
class FileMediaStore final : public IMediaStore {
public: explicit FileMediaStore(std::string root) : root_(std::move(root)) {}
    int saveImage(const WriteTask&) override;
    int saveClip(const WriteTask&) override;
private: std::string root_;
};
class FileConfigStore final : public IConfigStore {
public: explicit FileConfigStore(std::string root) : root_(std::move(root)) {}
    int put(const std::string& key, const JsonPtr&) override;
    JsonPtr get(const std::string& key) override;
private: std::string root_;
};
class FileEventLogStore final : public IEventLogStore {
public: explicit FileEventLogStore(std::string root) : root_(std::move(root)) {}
    int appendEvent(const Message&) override;
    int search(const std::string& q, std::vector<Message>& out) override;
private: std::string root_;
};

class DataManager final : public IDataManager {
public:
    ITimeSeriesStore* ts() override     { return ts_.get(); }
    IMediaStore*      media() override  { return media_.get(); }
    IConfigStore*     config() override { return cfg_.get(); }
    IEventLogStore*   events() override { return log_.get(); }
    int write(const WriteTask&) override;
    void init(const std::string& root);   // 建 root 下目录并实例化四类 store
    void flush() override;                // 把各 store 缓冲落盘(演示为 no-op, 生产刷 DB)
    std::size_t written() const { return written_; }   // 累计写入条数(观测)
private:
    std::unique_ptr<ITimeSeriesStore> ts_;
    std::unique_ptr<IMediaStore>      media_;
    std::unique_ptr<IConfigStore>     cfg_;
    std::unique_ptr<IEventLogStore>   log_;
    std::size_t written_ = 0;             // 成功写入计数
};

// ————————————————————————————————————————————————
//  落盘单元: WorkerUnitBase 特化。1 线程起步, 盘慢可 resizeThreads 扩到 N。
//  handleNow 把消息转成 WriteTask 交 DataManager 落盘; batchFlush 供攒批/定时刷。
// ————————————————————————————————————————————————
class StorageUnit final : public WorkerUnitBase {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;         // 建输入队列(块数组, 削峰)
    void   handleNow(Task&) override;              // 消费写队列 -> DataManager.write
    void   batchFlush();                           // 攒满一个块或定时刷盘(demo: 触发 flush)
    void   attach(IDataManager* store) { store_ = store; }
    std::size_t flushed() const { return flushed_; }
private:
    UnitId        id_ = 0;
    IDataManager* store_ = nullptr;   // 落盘目标门面
    std::size_t   flushed_ = 0;        // 已处理落盘条数
};

} // namespace iotbox

#endif // IOTBOX_DATA_H
