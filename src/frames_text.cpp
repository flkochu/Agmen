#include "frames_text.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iterator>
#include <map>
#include <utility>

namespace agmen::frames::text {

namespace {

struct Range {
    char32_t first, last;
};
struct Class {
    char32_t first, last;
    int value;
};
struct Parts {
    char32_t code, a, b;
    int joins;
};
struct Fold {
    char32_t first, last, step;
    int add;
};
struct LongFold {
    char32_t code, a, b, c;
};

#include "frames_unicode.inc"

/// El último renglón de la tabla que empieza en `c` o antes, si lo hay.
template <class Row, std::size_t N, class Key>
const Row* at_or_before(const Row (&table)[N], char32_t c, Key key) {
    const Row* it = std::upper_bound(std::begin(table), std::end(table), c,
                                     [&](char32_t x, const Row& row) { return x < key(row); });
    return it == std::begin(table) ? nullptr : it - 1;
}

template <class Row, std::size_t N>
const Row* in_range(const Row (&table)[N], char32_t c) {
    const Row* row = at_or_before(table, c, [](const Row& r) { return r.first; });
    return row != nullptr && c <= row->last ? row : nullptr;
}

template <class Row, std::size_t N>
const Row* exact(const Row (&table)[N], char32_t c) {
    const Row* row = at_or_before(table, c, [](const Row& r) { return r.code; });
    return row != nullptr && row->code == c ? row : nullptr;
}

int combining(char32_t c) {
    const Class* row = c < 0x300 ? nullptr : in_range(kClasses, c);
    return row == nullptr ? 0 : row->value;
}

// Las sílabas del coreano se parten y se arman con una fórmula (Unicode, capítulo 3.12).
constexpr char32_t kSyllable = 0xAC00, kLead = 0x1100, kVowel = 0x1161, kTail = 0x11A7;
constexpr char32_t kLeads = 19, kVowels = 21, kTails = 28;

void split(char32_t c, std::u32string& out) {
    if (c >= kSyllable && c < kSyllable + kLeads * kVowels * kTails) {
        const char32_t i = c - kSyllable;
        out += kLead + i / (kVowels * kTails);
        out += kVowel + i % (kVowels * kTails) / kTails;
        if (i % kTails != 0) out += kTail + i % kTails;
        return;
    }
    const Parts* row = c < 0xC0 ? nullptr : exact(kParts, c);
    if (row == nullptr) {
        out += c;
        return;
    }
    split(row->a, out);
    if (row->b != 0) split(row->b, out);
}

/// El carácter que forman los dos, o 0.
char32_t join(char32_t a, char32_t b) {
    if (a >= kLead && a < kLead + kLeads && b >= kVowel && b < kVowel + kVowels) {
        return kSyllable + ((a - kLead) * kVowels + (b - kVowel)) * kTails;
    }
    if (a >= kSyllable && a < kSyllable + kLeads * kVowels * kTails && (a - kSyllable) % kTails == 0 && b > kTail &&
        b < kTail + kTails) {
        return a + (b - kTail);
    }
    static const std::map<std::pair<char32_t, char32_t>, char32_t> joins = [] {
        std::map<std::pair<char32_t, char32_t>, char32_t> out;
        for (const Parts& row : kParts) {
            if (row.joins != 0) out.emplace(std::pair{row.a, row.b}, row.code);
        }
        return out;
    }();
    const auto it = joins.find({a, b});
    return it == joins.end() ? 0 : it->second;
}

/// str.casefold(): para comparar sin mayúsculas.
std::u32string casefold(std::u32string_view text) {
    std::u32string out;
    for (const char32_t c : text) {
        if (const Fold* row = in_range(kFolds, c); row != nullptr && (c - row->first) % row->step == 0) {
            out += static_cast<char32_t>(static_cast<std::int64_t>(c) + row->add);
        } else if (const LongFold* more = exact(kLongFolds, c); more != nullptr) {
            out += more->a;
            out += more->b;
            if (more->c != 0) out += more->c;
        } else {
            out += c;
        }
    }
    return out;
}

/// ¿Es un espacio, para str.strip()?
bool space(char32_t c) {
    return (c >= 9 && c <= 13) || (c >= 28 && c <= 32) || c == 0x85 || c == 0xA0 || c == 0x1680 ||
           (c >= 0x2000 && c <= 0x200A) || c == 0x2028 || c == 0x2029 || c == 0x202F || c == 0x205F || c == 0x3000;
}

/// \xNN, \uNNNN o \UNNNNNNNN, como los escribe Python.
void escape(char32_t c, std::string& out) {
    static constexpr char kHex[] = "0123456789abcdef";
    const int digits = c < 0x100 ? 2 : c < 0x10000 ? 4 : 8;
    out += digits == 2 ? "\\x" : digits == 4 ? "\\u" : "\\U";
    for (int i = digits - 1; i >= 0; --i) out += kHex[(c >> (4 * i)) & 15U];
}

/// Los primeros `limit` caracteres; si no caben todos, el último es "…". Lo que no se ve, '?'.
std::string cut(std::u32string_view text, std::size_t limit) {
    std::u32string out(text.substr(0, text.size() <= limit ? limit : limit - 1));
    for (char32_t& c : out) {
        if (!printable(c)) c = U'?';
    }
    if (text.size() > limit) out += U'…';
    return encode(out);
}

/// "'nombre'", cortado a 80 (`_q` de frames_config.py).
std::string quoted(std::string_view name) { return "'" + clip(name, 80) + "'"; }

// --- difflib.get_close_matches(name, options, n=1) -------------------------------------------------------------

struct Matcher {
    std::u32string b;
    std::map<char32_t, std::vector<std::size_t>> where;   // dónde está cada carácter de b

    explicit Matcher(std::u32string word) : b(std::move(word)) {
        for (std::size_t j = 0; j < b.size(); ++j) where[b[j]].push_back(j);
        if (b.size() >= 200) {   // "autojunk": los que se repiten mucho no cuentan para empezar
            std::erase_if(where, [&](const auto& kv) { return kv.second.size() > b.size() / 100 + 1; });
        }
    }

    struct Match {
        std::size_t a, b, size;
    };

    [[nodiscard]] Match longest(const std::u32string& a, std::size_t alo, std::size_t ahi, std::size_t blo,
                                std::size_t bhi) const {
        Match best{alo, blo, 0};
        std::map<std::size_t, std::size_t> length;   // j → cuánto mide el pedazo igual que termina en a[i], b[j]
        for (std::size_t i = alo; i < ahi; ++i) {
            std::map<std::size_t, std::size_t> next;
            if (const auto it = where.find(a[i]); it != where.end()) {
                for (const std::size_t j : it->second) {
                    if (j < blo) continue;
                    if (j >= bhi) break;
                    const auto before = j == 0 ? length.end() : length.find(j - 1);
                    const std::size_t k = (before == length.end() ? 0 : before->second) + 1;
                    next[j] = k;
                    if (k > best.size) best = {i + 1 - k, j + 1 - k, k};
                }
            }
            length.swap(next);
        }
        while (best.a > alo && best.b > blo && a[best.a - 1] == b[best.b - 1]) {
            --best.a, --best.b, ++best.size;
        }
        while (best.a + best.size < ahi && best.b + best.size < bhi && a[best.a + best.size] == b[best.b + best.size]) {
            ++best.size;
        }
        return best;
    }

    [[nodiscard]] double ratio(const std::u32string& a) const {
        std::size_t same = 0;
        std::vector<std::array<std::size_t, 4>> todo{{0, a.size(), 0, b.size()}};
        while (!todo.empty()) {
            const auto [alo, ahi, blo, bhi] = todo.back();
            todo.pop_back();
            const Match m = longest(a, alo, ahi, blo, bhi);
            if (m.size == 0) continue;
            same += m.size;
            if (alo < m.a && blo < m.b) todo.push_back({alo, m.a, blo, m.b});
            if (m.a + m.size < ahi && m.b + m.size < bhi) todo.push_back({m.a + m.size, ahi, m.b + m.size, bhi});
        }
        const std::size_t total = a.size() + b.size();
        return total == 0 ? 1.0 : 2.0 * static_cast<double>(same) / static_cast<double>(total);
    }

    /// Lo más que puede dar ratio(), sin buscar pedazos: para no calcularlo con los que no se parecen.
    [[nodiscard]] double at_most(const std::u32string& a) const {
        const std::size_t total = a.size() + b.size();
        return total == 0 ? 1.0 : 2.0 * static_cast<double>(std::min(a.size(), b.size())) / static_cast<double>(total);
    }
};

constexpr double kSimilar = 0.6;

}  // namespace

std::u32string decode(std::string_view text) {
    std::u32string out;
    out.reserve(text.size());
    for (std::size_t i = 0; i < text.size();) {
        const auto c = static_cast<unsigned char>(text[i]);
        const std::size_t n = c < 0x80 ? 1 : c >= 0xC2 && c <= 0xDF ? 2 : (c & 0xF0U) == 0xE0 ? 3 : c >= 0xF0 && c <= 0xF4 ? 4 : 0;
        char32_t code = n == 1 ? c : n == 2 ? c & 0x1FU : n == 3 ? c & 0x0FU : c & 0x07U;
        bool ok = n != 0 && i + n <= text.size();
        for (std::size_t k = 1; ok && k < n; ++k) {
            const auto more = static_cast<unsigned char>(text[i + k]);
            ok = (more & 0xC0U) == 0x80U;
            code = (code << 6) | (more & 0x3FU);
        }
        ok = ok && !(n == 3 && (code < 0x800 || (code >= 0xD800 && code < 0xE000))) &&
             !(n == 4 && (code < 0x10000 || code > 0x10FFFF));
        out += ok ? code : char32_t{0xFFFD};
        i += ok ? n : 1;
    }
    return out;
}

std::string encode(std::u32string_view text) {
    std::string out;
    out.reserve(text.size());
    const auto put = [&](char32_t byte) { out += static_cast<char>(static_cast<unsigned char>(byte)); };
    for (const char32_t c : text) {
        if (c < 0x80) {
            put(c);
        } else if (c < 0x800) {
            put(0xC0U | (c >> 6)), put(0x80U | (c & 0x3FU));
        } else if (c < 0x10000) {
            put(0xE0U | (c >> 12)), put(0x80U | ((c >> 6) & 0x3FU)), put(0x80U | (c & 0x3FU));
        } else {
            put(0xF0U | (c >> 18)), put(0x80U | ((c >> 12) & 0x3FU));
            put(0x80U | ((c >> 6) & 0x3FU)), put(0x80U | (c & 0x3FU));
        }
    }
    return out;
}

bool printable(char32_t c) { return in_range(kNotPrintable, c) == nullptr; }

std::u32string nfc(std::u32string_view text) {
    std::u32string out;
    for (const char32_t c : text) split(c, out);
    for (std::size_t i = 0; i < out.size();) {   // los signos de una misma letra, en su orden
        std::size_t end = i + 1;
        if (combining(out[i]) != 0) {
            while (end < out.size() && combining(out[end]) != 0) ++end;
            std::stable_sort(out.begin() + static_cast<std::ptrdiff_t>(i), out.begin() + static_cast<std::ptrdiff_t>(end),
                             [](char32_t a, char32_t b) { return combining(a) < combining(b); });
        }
        i = end;
    }
    std::size_t base = out.size(), end = 0;   // la última letra (sin clase), y lo que ya quedó
    int last = 0;                             // la clase del último signo que quedó después de ella
    for (std::size_t i = 0; i < out.size(); ++i) {
        const char32_t c = out[i];
        const int own = combining(c);
        if (base < end && (last < own || (last == 0 && base + 1 == end))) {
            if (const char32_t both = join(out[base], c); both != 0) {
                out[base] = both;
                continue;
            }
        }
        if (own == 0) base = end;
        last = own;
        out[end++] = c;
    }
    out.resize(end);
    return out;
}

std::string nfc(std::string_view text) { return encode(nfc(decode(text))); }

std::string clip(std::string_view text, std::size_t limit) { return cut(decode(text), limit); }

std::string show(std::string_view name) { return clip(name, 96); }

std::string repr(std::string_view text) {
    const char q = text.find('\'') != std::string_view::npos && text.find('"') == std::string_view::npos ? '"' : '\'';
    std::string out(1, q);
    for (const char32_t c : decode(text)) {
        if (c == U'\\' || c == static_cast<char32_t>(q)) {
            out += '\\';
            out += static_cast<char>(c);
        } else if (c == U'\n' || c == U'\r' || c == U'\t') {
            out += c == U'\n' ? "\\n" : c == U'\r' ? "\\r" : "\\t";
        } else if (!printable(c)) {
            escape(c, out);
        } else {
            out += encode(std::u32string_view(&c, 1));
        }
    }
    out += q;
    return clip(out, 60);
}

std::string codes(std::string_view name) {
    std::string out;
    for (const char32_t c : decode(name)) {
        if (c < 0x80) {
            out += static_cast<char>(c);
        } else {
            escape(c, out);
        }
    }
    return clip(out, 80);
}

std::string some(const std::vector<std::string>& names, std::size_t limit) {
    std::string out;
    for (std::size_t i = 0; i < std::min(limit, names.size()); ++i) out += (i == 0 ? "" : ", ") + names[i];
    if (names.size() > limit) out += " y " + std::to_string(names.size() - limit) + " más";
    return out;
}

std::string similar(std::string_view name, const std::vector<std::string_view>& options) {
    const auto plain = [](std::string_view text) { return casefold(nfc(decode(text))); };
    const std::u32string mine = plain(name);
    for (const std::string_view o : options) {
        if (plain(o) == mine) return std::string(o);
    }
    const Matcher matcher(decode(name));
    std::string_view best;
    double score = 0.0;
    for (const std::string_view o : options) {
        const std::u32string word = decode(o);
        if (matcher.at_most(word) < kSimilar) continue;
        const double r = matcher.ratio(word);
        if (r >= kSimilar && (r > score || (r == score && o > best))) best = o, score = r;
    }
    return std::string(best);
}

std::string meant(std::string_view name, std::string_view near) {
    const std::u32string a = decode(name), b = decode(near);
    if (nfc(a) == nfc(b)) {
        return "Hay uno que se ve igual, pero está escrito con otros caracteres: aquí es '" + codes(name) +
               "' y en su [[frame]] es '" + codes(near) +
               "'. Vuelve a escribirlo con el teclado, o cópialo de su [[frame]]";
    }
    const auto foreign = [](char32_t c) { return c >= 0x80 && in_range(kLatin, c) == nullptr; };
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
        if (a[i] != b[i] && (foreign(a[i]) || foreign(b[i]))) {   // una "а" cirílica se ve como la nuestra
            return "¿Quisiste decir " + quoted(near) + "? Pueden verse iguales y no lo son: aquí es '" + codes(name) +
                   "' y allá, '" + codes(near) + "'";
        }
    }
    return "¿Quisiste decir " + quoted(near) + "?";
}

std::string name_problem(std::string_view name) {
    constexpr std::size_t kNameMax = 200;
    const std::u32string text = decode(name);
    const auto first = std::find_if_not(text.begin(), text.end(), space);
    if (first == text.end()) return "name está vacío. Ponle un nombre al marco, ej. name = \"base_link\"";
    if (text.size() > kNameMax) {
        return "el nombre " + quoted(name) + " mide " + std::to_string(text.size()) + " caracteres y el máximo es " +
               std::to_string(kNameMax) + ". Acórtalo";
    }
    if (!std::all_of(text.begin(), text.end(), printable)) {
        return "el nombre " + repr(name) +
               " tiene un carácter que no se ve (un control, un salto de línea o un espacio raro): nadie podría "
               "escribirlo igual. Bórralo";
    }
    if (space(text.front()) || space(text.back())) {
        return "el nombre " + repr(name) +
               " empieza o termina con un espacio: casi no se nota, y nadie lo escribiría igual. Bórralo";
    }
    if (name.find('/') != std::string_view::npos) {
        std::string other(name);
        const auto from = other.find_first_not_of('/');
        other = from == std::string::npos ? "base_link" : other.substr(from, other.find_last_not_of('/') - from + 1);
        std::replace(other.begin(), other.end(), '/', '_');
        return "el nombre " + quoted(name) +
               " lleva '/', que está reservado (para varios robots, RFC 0013 §4). Usa otro signo, ej. " + repr(other);
    }
    if (const std::u32string typed = nfc(text); typed != text) {
        return "el nombre " + quoted(name) + " trae una tilde (u otro signo) en un carácter aparte: es '" + codes(name) +
               "', y se ve igual que '" + codes(encode(typed)) +
               "', que es otro nombre. Pasa al copiar un texto de macOS o de un PDF. Vuelve a escribirlo con el teclado";
    }
    return {};
}

std::string fixed(double value, int digits) {
    if (!std::isfinite(value)) return std::isnan(value) ? "nan" : value > 0 ? "inf" : "-inf";
    char buf[400];   // el float64 más grande mide 309 cifras
    const auto end = std::to_chars(buf, buf + sizeof buf, value, std::chars_format::fixed, digits).ptr;
    return {buf, end};
}

std::string general(double value, int digits) {
    if (!std::isfinite(value)) return fixed(value, 0);
    char buf[64];
    const auto end = std::to_chars(buf, buf + sizeof buf, value, std::chars_format::general, digits).ptr;
    return {buf, end};
}

std::string number(double value) {
    if (!std::isfinite(value)) return fixed(value, 0);
    const double size = std::abs(value);
    const bool plain = size == 0.0 || (size >= 1e-4 && size < 1e16);
    char buf[64];
    const auto end = std::to_chars(buf, buf + sizeof buf, value,
                                   plain ? std::chars_format::fixed : std::chars_format::scientific).ptr;
    std::string out(buf, end);
    if (plain && out.find('.') == std::string::npos) out += ".0";
    return out;
}

std::string seconds(std::int64_t ns, int digits) {
    constexpr std::uint64_t kSec = 1'000'000'000;
    if (ns > -(std::int64_t{1} << 51) && ns < std::int64_t{1} << 51) return fixed(static_cast<double>(ns) / 1e9, digits) + " s";
    // Una hora de hoy no cabe exacta en un double: de las cifras del entero, y a la mitad exacta, al par.
    std::uint64_t size = ns < 0 ? 0 - static_cast<std::uint64_t>(ns) : static_cast<std::uint64_t>(ns), unit = 1;
    for (int i = digits; i < 9; ++i) unit *= 10;
    const std::uint64_t over = size % unit, up = over * 2 > unit || (over * 2 == unit && size / unit % 2 == 1) ? 1 : 0;
    size = (size / unit + up) * unit;
    std::string rest = std::to_string(size % kSec);
    rest.insert(0, 9 - rest.size(), '0');
    return (ns < 0 ? "-" : "") + std::to_string(size / kSec) + "." + rest.substr(0, static_cast<std::size_t>(digits)) + " s";
}

}  // namespace agmen::frames::text
