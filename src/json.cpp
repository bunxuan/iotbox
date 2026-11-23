// json.cpp — Json 值类型的实现（读写 / 序列化 / 极简解析）
#include "iotbox/json.h"

#include <cctype>
#include <cstdlib>

namespace iotbox {

// 一个进程级静态 NUL，供 at() 在 key 缺失时安全返回引用（避免悬垂/空指针）
static const Json kNull;

// —— 读取：类型不符或为空则回落默认值 ——
bool Json::asBool(bool def) const {
    if (type_ == Type::BOOL)   return b_;
    if (type_ == Type::NUMBER) return num_ != 0.0;
    return def;
}
double Json::asNumber(double def) const {
    if (type_ == Type::NUMBER) return num_;
    if (type_ == Type::BOOL)   return b_ ? 1.0 : 0.0;
    return def;
}
std::int64_t Json::asInt(std::int64_t def) const {
    return (type_ == Type::NUMBER) ? static_cast<std::int64_t>(num_) : def;
}
std::string Json::asString(const std::string& def) const {
    return (type_ == Type::STRING) ? str_ : def;
}

// —— 对象访问 ——
Json& Json::operator[](const std::string& key) {
    if (type_ != Type::OBJECT) { type_ = Type::OBJECT; }   // 惰性升格为对象
    return obj_[key];
}
const Json& Json::operator[](const std::string& key) const {
    auto it = obj_.find(key);
    return it == obj_.end() ? kNull : it->second;
}
bool Json::has(const std::string& key) const {
    return type_ == Type::OBJECT && obj_.count(key) > 0;
}
const Json& Json::at(const std::string& key) const { return (*this)[key]; }

// —— 数组访问 ——
Json& Json::operator[](std::size_t i) {
    if (type_ != Type::ARRAY) { type_ = Type::ARRAY; }
    if (i >= arr_.size()) arr_.resize(i + 1);
    return arr_[i];
}
void Json::push_back(Json v) {
    if (type_ != Type::ARRAY) { type_ = Type::ARRAY; }
    arr_.push_back(std::move(v));
}
std::size_t Json::size() const {
    if (type_ == Type::ARRAY)  return arr_.size();
    if (type_ == Type::OBJECT) return obj_.size();
    return 0;
}

// —— 序列化：递归拼接；字符串做最小转义（引号/反斜杠/换行/制表）——
void Json::dumpTo(std::string& out) const {
    auto escape = [](const std::string& s) {
        std::string r;
        r.reserve(s.size() + 2);
        for (char c : s) {
            switch (c) {
                case '"':  r += "\\\""; break;
                case '\\': r += "\\\\"; break;
                case '\n': r += "\\n";  break;
                case '\t': r += "\\t";  break;
                default:   r += c;      break;
            }
        }
        return r;
    };
    switch (type_) {
        case Type::NUL:    out += "null"; break;
        case Type::BOOL:   out += (b_ ? "true" : "false"); break;
        case Type::NUMBER: {
            // 整数值不输出小数点，便于配置可读
            if (num_ == static_cast<double>(static_cast<std::int64_t>(num_)))
                out += std::to_string(static_cast<std::int64_t>(num_));
            else
                out += std::to_string(num_);
            break;
        }
        case Type::STRING: out += "\"" + escape(str_) + "\""; break;
        case Type::ARRAY: {
            out += "[";
            for (std::size_t i = 0; i < arr_.size(); ++i) {
                if (i) out += ",";
                arr_[i].dumpTo(out);
            }
            out += "]";
            break;
        }
        case Type::OBJECT: {
            out += "{";
            bool first = true;
            for (auto& kv : obj_) {
                if (!first) out += ",";
                first = false;
                out += "\"" + escape(kv.first) + "\":";
                kv.second.dumpTo(out);
            }
            out += "}";
            break;
        }
    }
}
std::string Json::dump() const { std::string s; dumpTo(s); return s; }

// —— 极简递归下降解析器 ——
// 支持：对象/数组/字符串/数字/true/false/null。够读配置，不追求极速与严格 Unicode。
namespace {
struct Parser {
    const std::string& s;
    std::size_t p = 0;
    explicit Parser(const std::string& t) : s(t) {}

    void skip() { while (p < s.size() && std::isspace(static_cast<unsigned char>(s[p]))) ++p; }
    bool eof() const { return p >= s.size(); }
    char peek() const { return p < s.size() ? s[p] : '\0'; }

    bool parseValue(Json& out) {
        skip();
        if (eof()) return false;
        char c = peek();
        if (c == '{') return parseObject(out);
        if (c == '[') return parseArray(out);
        if (c == '"') { std::string str; if (!parseString(str)) return false; out = Json(str); return true; }
        if (c == 't' || c == 'f') return parseBool(out);
        if (c == 'n') return parseNull(out);
        return parseNumber(out);
    }
    bool parseObject(Json& out) {
        out = Json::object();
        ++p; // {
        skip();
        if (peek() == '}') { ++p; return true; }
        while (!eof()) {
            skip();
            std::string key;
            if (peek() != '"' || !parseString(key)) return false;
            skip();
            if (peek() != ':') return false;
            ++p;
            Json val;
            if (!parseValue(val)) return false;
            out[key] = std::move(val);
            skip();
            if (peek() == ',') { ++p; continue; }
            if (peek() == '}') { ++p; return true; }
            return false;
        }
        return false;
    }
    bool parseArray(Json& out) {
        out = Json::array();
        ++p; // [
        skip();
        if (peek() == ']') { ++p; return true; }
        while (!eof()) {
            Json val;
            if (!parseValue(val)) return false;
            out.push_back(std::move(val));
            skip();
            if (peek() == ',') { ++p; continue; }
            if (peek() == ']') { ++p; return true; }
            return false;
        }
        return false;
    }
    bool parseString(std::string& out) {
        ++p; // 开引号
        out.clear();
        while (!eof()) {
            char c = s[p++];
            if (c == '"') return true;
            if (c == '\\') {
                if (eof()) return false;
                char e = s[p++];
                switch (e) {
                    case '"':  out += '"';  break;
                    case '\\': out += '\\'; break;
                    case '/':  out += '/';  break;
                    case 'n':  out += '\n'; break;
                    case 't':  out += '\t'; break;
                    case 'r':  out += '\r'; break;
                    default:   out += e;    break;   // 简化：其余转义按字面
                }
            } else {
                out += c;
            }
        }
        return false;
    }
    bool parseNumber(Json& out) {
        std::size_t start = p;
        if (peek() == '-' || peek() == '+') ++p;
        while (!eof() && (std::isdigit(static_cast<unsigned char>(peek())) || peek() == '.' ||
                          peek() == 'e' || peek() == 'E' || peek() == '-' || peek() == '+'))
            ++p;
        if (p == start) return false;
        out = Json(std::strtod(s.substr(start, p - start).c_str(), nullptr));
        return true;
    }
    bool parseBool(Json& out) {
        if (s.compare(p, 4, "true") == 0)  { p += 4; out = Json(true);  return true; }
        if (s.compare(p, 5, "false") == 0) { p += 5; out = Json(false); return true; }
        return false;
    }
    bool parseNull(Json& out) {
        if (s.compare(p, 4, "null") == 0) { p += 4; out = Json(); return true; }
        return false;
    }
};
} // namespace

std::shared_ptr<Json> Json::parse(const std::string& text) {
    Parser ps(text);
    auto j = std::make_shared<Json>();
    if (!ps.parseValue(*j)) return nullptr;   // 解析失败返回空指针，调用方判空
    return j;
}

} // namespace iotbox
