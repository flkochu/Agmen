// json.hpp — un lector de JSON mínimo para los vectores de prueba (tests/vectors/*.json). Solo para las pruebas: el
// archivo es nuestro, así que ante algo raro lanza y ya.
#pragma once

#include <charconv>
#include <cstddef>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace json {

struct Field;

struct Value {
    enum class Kind { Null, Bool, Number, Text, List, Object };
    Kind kind = Kind::Null;
    bool truth = false;
    double number = 0.0;
    std::string text;
    std::vector<Value> items;    // List
    std::vector<Field> fields;   // Object, en su orden

    [[nodiscard]] const Value* find(std::string_view key) const;
    [[nodiscard]] bool has(std::string_view key) const { return find(key) != nullptr; }
    [[nodiscard]] const Value& operator[](std::string_view key) const {
        const Value* v = find(key);
        if (v == nullptr) throw std::runtime_error("JSON: falta '" + std::string(key) + "'");
        return *v;
    }
};

struct Field {
    std::string name;
    Value value;
};

inline const Value* Value::find(std::string_view key) const {
    for (const auto& f : fields) {
        if (f.name == key) return &f.value;
    }
    return nullptr;
}

class Reader {
public:
    explicit Reader(std::string_view data) : s_(data) {}

    Value read() {
        Value v = value();
        space();
        if (i_ != s_.size()) fail("sobra texto al final");
        return v;
    }

private:
    [[noreturn]] void fail(const std::string& why) const {
        throw std::runtime_error("JSON, byte " + std::to_string(i_) + ": " + why);
    }
    void space() {
        while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\n' || s_[i_] == '\r' || s_[i_] == '\t')) ++i_;
    }
    [[nodiscard]] char peek() const { return i_ < s_.size() ? s_[i_] : '\0'; }
    bool eat(char c) {
        space();
        if (peek() != c) return false;
        ++i_;
        return true;
    }
    void need(char c) {
        if (!eat(c)) fail(std::string("se esperaba '") + c + "'");
    }
    bool word(std::string_view w) {
        if (s_.substr(i_, w.size()) != w) return false;
        i_ += w.size();
        return true;
    }

    std::string text() {
        need('"');
        std::string out;
        while (peek() != '"') {
            if (i_ >= s_.size()) fail("un texto sin terminar");
            if (s_[i_] != '\\') {
                out += s_[i_++];
                continue;
            }
            ++i_;
            const char c = peek();
            ++i_;
            if (c == 'u') {
                unsigned code = 0;
                const auto r = std::from_chars(s_.data() + i_, s_.data() + i_ + 4, code, 16);
                if (r.ptr != s_.data() + i_ + 4 || (code >= 0xD800 && code < 0xE000)) fail("un \\u que no sé leer");
                i_ += 4;
                const auto put = [&](unsigned byte) { out += static_cast<char>(static_cast<unsigned char>(byte)); };
                if (code < 0x80) {
                    put(code);
                } else if (code < 0x800) {
                    put(0xC0U | (code >> 6)), put(0x80U | (code & 0x3FU));
                } else {
                    put(0xE0U | (code >> 12)), put(0x80U | ((code >> 6) & 0x3FU)), put(0x80U | (code & 0x3FU));
                }
            } else {
                out += c == 'n' ? '\n' : c == 't' ? '\t' : c == 'r' ? '\r' : c;
            }
        }
        ++i_;
        return out;
    }

    Value value() {
        space();
        Value v;
        if (peek() == '{') {
            v.kind = Value::Kind::Object;
            ++i_;
            if (eat('}')) return v;
            do {
                space();
                std::string key = text();
                need(':');
                v.fields.push_back(Field{std::move(key), value()});
            } while (eat(','));
            need('}');
        } else if (peek() == '[') {
            v.kind = Value::Kind::List;
            ++i_;
            if (eat(']')) return v;
            do {
                v.items.push_back(value());
            } while (eat(','));
            need(']');
        } else if (peek() == '"') {
            v.kind = Value::Kind::Text;
            v.text = text();
        } else if (word("null")) {
        } else if (word("true")) {
            v.kind = Value::Kind::Bool;
            v.truth = true;
        } else if (word("false")) {
            v.kind = Value::Kind::Bool;
        } else {
            v.kind = Value::Kind::Number;
            const auto r = std::from_chars(s_.data() + i_, s_.data() + s_.size(), v.number);
            if (r.ec != std::errc{}) fail("no es un valor");
            i_ = static_cast<std::size_t>(r.ptr - s_.data());
        }
        return v;
    }

    std::string_view s_;
    std::size_t i_ = 0;
};

inline Value load(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("no se pudo abrir " + path);
    const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return Reader(data).read();
}

}  // namespace json
