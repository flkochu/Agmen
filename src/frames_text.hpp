// frames_text.hpp — los textos de la biblioteca de marcos (interno: no se instala).
//
// Los nombres de los marcos se comparan, se miden y se muestran por carácter, no por byte, con las reglas
// de Unicode de Python: str.isprintable, unicodedata.normalize("NFC"), str.casefold y
// difflib.get_close_matches. Así C++ y Python aceptan los mismos nombres y dicen lo mismo.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "unicode.hpp"

namespace agmen::frames::text {

/// UTF-8 → códigos. Un byte que no es UTF-8 sale como U+FFFD (Python no tiene ese caso: su str siempre es texto).
[[nodiscard]] std::u32string decode(std::string_view text);
[[nodiscard]] std::string encode(std::u32string_view text);

using unicode::printable;
/// Cada letra y su tilde en un solo carácter (Unicode NFC), como lo escribe un teclado.
[[nodiscard]] std::u32string nfc(std::u32string_view text);
[[nodiscard]] std::string nfc(std::string_view text);

/// Lo que no se ve sale como '?', y se corta a `limit` caracteres (`_clip` de python/agmen/run.py).
[[nodiscard]] std::string clip(std::string_view text, std::size_t limit = 40);
/// Un nombre para un texto (`_show` de frames_math.py): como clip, a 96.
[[nodiscard]] std::string show(std::string_view name);
/// Como lo escribe Python con repr(), cortado a 60 caracteres.
[[nodiscard]] std::string repr(std::string_view text);
/// Con lo que no es ASCII en \uXXXX: para dos nombres que en pantalla se ven iguales.
[[nodiscard]] std::string codes(std::string_view name);
/// "a, b, c y 4 más". Los nombres ya vienen listos para mostrarse.
[[nodiscard]] std::string some(const std::vector<std::string>& names, std::size_t limit);

/// El nombre más parecido, o "" si ninguno se parece.
[[nodiscard]] std::string similar(std::string_view name, const std::vector<std::string_view>& options);
/// "¿Quisiste decir 'near'?"; y si en pantalla los dos se ven iguales, en qué se distinguen.
[[nodiscard]] std::string meant(std::string_view name, std::string_view near);
/// Por qué un texto no vale como nombre de marco (`_check_name` de frames_config.py); "" si vale.
[[nodiscard]] std::string name_problem(std::string_view name);

/// Un número con `digits` decimales, siempre con punto (printf usa el del idioma del programa).
[[nodiscard]] std::string fixed(double value, int digits);
/// Como el formato 'g' de Python y de printf, con `digits` cifras.
[[nodiscard]] std::string general(double value, int digits = 6);
/// Como lo escribe Python con str(): "0.0", "1e-05".
[[nodiscard]] std::string number(double value);
/// "12.340 s"
[[nodiscard]] std::string seconds(std::int64_t ns, int digits = 3);

}  // namespace agmen::frames::text
