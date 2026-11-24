// json.h — 轻量 JSON 值类型（全系统配置 / 结构化载荷 / 落盘记录 的通用载体）
//
// 为什么自造而不引第三方：
//   * 框架骨架强调"零外部依赖可独立编译"，nlohmann/rapidjson 留给真实工程替换。
//   * 本类的定位是"够用的配置树"，不是高性能 JSON 解析器；接口刻意做得极简。
//   * 生产落地时，只要把 Json 换成 nlohmann::json 或 rapidjson::Document，
//     上层 JsonPtr 的使用点几乎不用改（都是 shared_ptr<Json> 传引用）。
//
// 线程模型：
//   Json 视为"构造后只读"的值对象。配置树在 boot() 阶段一次性构建，之后各线程只读，
//   因此不需要内部加锁。若要运行期并发改写，请在调用方自行加锁或做 COW。
#ifndef IOTBOX_JSON_H
#define IOTBOX_JSON_H

#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace iotbox {

// 一个动态类型 JSON 值：null / bool / number / string / array / object
class Json final {
public:
    enum class Type { NUL, BOOL, NUMBER, STRING, ARRAY, OBJECT };

    // —— 构造 ——
    Json() : type_(Type::NUL) {}
    Json(bool b) : type_(Type::BOOL), b_(b) {}
    Json(std::int64_t n) : type_(Type::NUMBER), num_(static_cast<double>(n)) {}
    Json(int n) : type_(Type::NUMBER), num_(static_cast<double>(n)) {}
    Json(double n) : type_(Type::NUMBER), num_(n) {}
    Json(const char* s) : type_(Type::STRING), str_(s) {}
    Json(std::string s) : type_(Type::STRING), str_(std::move(s)) {}

    // 便捷工厂：构造对象/数组节点
    static Json object() { Json j; j.type_ = Type::OBJECT; return j; }
    static Json array()  { Json j; j.type_ = Type::ARRAY;  return j; }

    Type type() const { return type_; }
    bool isNull()   const { return type_ == Type::NUL; }
    bool isObject() const { return type_ == Type::OBJECT; }
    bool isArray()  const { return type_ == Type::ARRAY; }

    // —— 读取（取不到时给默认值，绝不抛异常，便于配置缺省）——
    bool        asBool  (bool        def = false) const;
    double      asNumber(double      def = 0.0)  const;
    std::int64_t asInt   (std::int64_t def = 0)   const;
    std::string asString (const std::string& def = "") const;

    // 对象成员访问：operator[] 对非对象自动升格为对象，便于链式赋值
    Json&       operator[](const std::string& key);
    const Json& operator[](const std::string& key) const;
    bool        has(const std::string& key) const;

    // 数组元素访问
    Json&       operator[](std::size_t i);
    void        push_back(Json v);
    std::size_t size() const;

    // 便捷取子节点（不存在返回静态 NUL 单例引用，避免空指针）
    const Json& at(const std::string& key) const;

    // —— 序列化 / 解析（用于落盘与调试打印；非严格 RFC，够用即可）——
    std::string dump() const;
    static std::shared_ptr<Json> parse(const std::string& text);

private:
    void dumpTo(std::string& out) const;

    Type        type_ = Type::NUL;
    bool        b_    = false;
    double      num_  = 0.0;
    std::string str_;
    // 用有序 map：dump 结果稳定，便于 diff 与测试断言
    std::map<std::string, Json> obj_;
    std::vector<Json>           arr_;
};

using JsonPtr = std::shared_ptr<Json>;

// 构造一个堆上 Json 的简写，供各处 makeJson(...) 使用
inline JsonPtr makeJson(Json j) { return std::make_shared<Json>(std::move(j)); }

} // namespace iotbox

#endif // IOTBOX_JSON_H
