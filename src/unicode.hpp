// unicode.hpp — qué caracteres se ven, igual que en Python (interno). Las demás tablas, en frames_text.cpp.
#pragma once

namespace agmen::unicode {

struct Range {
    char32_t first, last;
};

/// str.isprintable() de Python, con la versión de Unicode de src/unicode_printable.inc.
[[nodiscard]] bool printable(char32_t c);

}  // namespace agmen::unicode
