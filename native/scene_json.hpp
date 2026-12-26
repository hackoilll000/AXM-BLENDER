#ifndef AXM_SCENE_JSON_HPP
#define AXM_SCENE_JSON_HPP

#include <string>
#include <vector>
#include <map>
#include <cctype>
#include <cstdlib>
#include <stdexcept>
#include <fstream>
#include <sstream>

namespace axm {

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool b = false;
    double n = 0.0;
    std::string s;
    std::vector<JsonValue> arr;
    std::map<std::string, JsonValue> obj;

    bool is_null() const { return type == Type::Null; }
    bool is_bool() const { return type == Type::Bool; }
    bool is_num() const { return type == Type::Number; }
    bool is_str() const { return type == Type::String; }
    bool is_arr() const { return type == Type::Array; }
    bool is_obj() const { return type == Type::Object; }

    bool has(const std::string& k) const { return type == Type::Object && obj.count(k) > 0; }
    const JsonValue& get(const std::string& k) const {
        static const JsonValue empty;
        if (type != Type::Object) return empty;
        auto it = obj.find(k);
        return it != obj.end() ? it->second : empty;
    }
    double as_num(double def = 0.0) const { return type == Type::Number ? n : def; }
    float as_f(float def = 0.0f) const { return type == Type::Number ? static_cast<float>(n) : def; }
    int as_i(int def = 0) const { return type == Type::Number ? static_cast<int>(n) : def; }
    bool as_b(bool def = false) const { return type == Type::Bool ? b : def; }
    std::string as_s(const std::string& def = "") const { return type == Type::String ? s : def; }
};

class JsonParser {
public:
    explicit JsonParser(std::string src) : s(std::move(src)) {}

    JsonValue parse() {
        skip_ws();
        JsonValue v = parse_value(0);
        skip_ws();
        return v;
    }

private:
    std::string s;
    size_t i = 0;

    void skip_ws() {
        while (i < s.size()) {
            char c = s[i];
            if (std::isspace(static_cast<unsigned char>(c))) { i++; continue; }
            // Allow // and # comments in .axmscene files
            if (c == '#') { while (i < s.size() && s[i] != '\n') i++; continue; }
            if (c == '/' && i + 1 < s.size() && s[i + 1] == '/') { while (i < s.size() && s[i] != '\n') i++; continue; }
            break;
        }
    }

    char peek() const { return i < s.size() ? s[i] : '\0'; }

    JsonValue parse_value(int depth) {
        if (depth > 64) throw std::runtime_error("JSON nesting too deep");
        skip_ws();
        char c = peek();
        if (c == '{') return parse_object(depth + 1);
        if (c == '[') return parse_array(depth + 1);
        if (c == '"') { JsonValue v; v.type = JsonValue::Type::String; v.s = parse_string(); return v; }
        if (c == 't' && s.compare(i, 4, "true") == 0) { i += 4; JsonValue v; v.type = JsonValue::Type::Bool; v.b = true; return v; }
        if (c == 'f' && s.compare(i, 5, "false") == 0) { i += 5; JsonValue v; v.type = JsonValue::Type::Bool; v.b = false; return v; }
        if (c == 'n' && s.compare(i, 4, "null") == 0) { i += 4; return JsonValue{}; }
        if (c == '-' || c == '+' || std::isdigit(static_cast<unsigned char>(c))) return parse_number();
        throw std::runtime_error(std::string("Unexpected JSON token at pos ") + std::to_string(i));
    }

    std::string parse_string() {
        if (peek() != '"') throw std::runtime_error("Expected '\"'");
        i++;
        std::string out;
        while (i < s.size()) {
            char c = s[i++];
            if (c == '"') return out;
            if (c == '\\' && i < s.size()) {
                char e = s[i++];
                if (e == '"' || e == '\\' || e == '/') out += e;
                else if (e == 'n') out += '\n';
                else if (e == 'r') out += '\r';
                else if (e == 't') out += '\t';
                else out += e;
            } else {
                out += c;
            }
        }
        throw std::runtime_error("Unterminated JSON string");
    }

    JsonValue parse_number() {
        size_t start = i;
        if (peek() == '-' || peek() == '+') i++;
        while (i < s.size() && (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.' || s[i] == 'e' || s[i] == 'E' || s[i] == '+' || s[i] == '-')) {
            if ((s[i] == '+' || s[i] == '-') && i > start && s[i - 1] != 'e' && s[i - 1] != 'E') break;
            i++;
        }
        JsonValue v;
        v.type = JsonValue::Type::Number;
        v.n = std::strtod(s.substr(start, i - start).c_str(), nullptr);
        return v;
    }

    JsonValue parse_array(int depth) {
        i++; // [
        JsonValue v;
        v.type = JsonValue::Type::Array;
        skip_ws();
        if (peek() == ']') { i++; return v; }
        while (i < s.size()) {
            v.arr.push_back(parse_value(depth));
            skip_ws();
            if (peek() == ',') { i++; skip_ws(); if (peek() == ']') { i++; return v; } continue; }
            if (peek() == ']') { i++; return v; }
            throw std::runtime_error("Expected ',' or ']' in JSON array");
        }
        throw std::runtime_error("Unterminated JSON array");
    }

    JsonValue parse_object(int depth) {
        i++; // {
        JsonValue v;
        v.type = JsonValue::Type::Object;
        skip_ws();
        if (peek() == '}') { i++; return v; }
        while (i < s.size()) {
            skip_ws();
            std::string key = parse_string();
            skip_ws();
            if (peek() != ':') throw std::runtime_error("Expected ':' in JSON object");
            i++;
            v.obj[key] = parse_value(depth);
            skip_ws();
            if (peek() == ',') { i++; skip_ws(); if (peek() == '}') { i++; return v; } continue; }
            if (peek() == '}') { i++; return v; }
            throw std::runtime_error("Expected ',' or '}' in JSON object");
        }
        throw std::runtime_error("Unterminated JSON object");
    }
};

inline JsonValue load_json_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) throw std::runtime_error("Failed to open scene file: " + path);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    JsonParser p(ss.str());
    return p.parse();
}

} // namespace axm

#endif
