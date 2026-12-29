"""Genera src/unicode_printable.inc (del núcleo) y src/frames_unicode.inc: las tablas de Unicode con las que C++ revisa y
compara los nombres igual que Python (str.isprintable, unicodedata.normalize("NFC"), str.casefold). C++ no las trae.

    python scripts/generar_unicode.py

No se corre en el CI: la versión de Unicode es la del Python que lo corre, y cambia de uno a otro. Está escrita en el
archivo. Lo que se agrega entre una versión y la siguiente son sobre todo letras de alfabetos poco usados.
"""

from __future__ import annotations

import sys
import unicodedata
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
SURROGATES = range(0xD800, 0xE000)
HANGUL = range(0xAC00, 0xD7A4)                       # las sílabas del coreano: se arman con una fórmula
ALL = range(sys.maxunicode + 1)


def ranges(wanted) -> list[tuple[int, int]]:
    """Los tramos seguidos de los códigos que cumplen."""
    out: list[tuple[int, int]] = []
    for cp in ALL:
        if wanted(cp):
            if out and out[-1][1] == cp - 1:
                out[-1] = out[-1][0], cp
            else:
                out.append((cp, cp))
    return out


def classes() -> list[tuple[int, int, int]]:
    out: list[tuple[int, int, int]] = []
    for cp in ALL:
        c = unicodedata.combining(chr(cp))
        if c:
            if out and out[-1][1] == cp - 1 and out[-1][2] == c:
                out[-1] = out[-1][0], cp, c
            else:
                out.append((cp, cp, c))
    return out


def decompositions() -> list[tuple[int, int, int, int]]:
    """(código, sus dos partes, o una y un 0, y si las dos partes se vuelven a unir en él)."""
    out = []
    for cp in ALL:
        text = unicodedata.decomposition(chr(cp)) if cp not in HANGUL else ""
        if text and not text.startswith("<"):
            a, b = ([int(x, 16) for x in text.split()] + [0])[:2]
            out.append((cp, a, b, int(b != 0 and unicodedata.normalize("NFC", chr(a) + chr(b)) == chr(cp))))
    return out


def folds() -> tuple[list[tuple[int, int, int, int]], list[tuple[int, ...]]]:
    """Los que cambian por uno: (primero, último, de cuánto en cuánto, cuánto se suma); y los que cambian por varios."""
    one, many = [], []
    for cp in ALL:
        if cp in SURROGATES:
            continue
        to = [ord(c) for c in chr(cp).casefold()]
        if to == [cp]:
            continue
        if len(to) > 1:
            many.append((cp, *to, *[0] * (3 - len(to))))
            continue
        delta = to[0] - cp
        if one and one[-1][3] == delta:
            first, last, step, _ = one[-1]
            if first == last and cp - last in (1, 2) or cp - last == step:
                one[-1] = first, cp, cp - last, delta
                continue
        one.append((cp, cp, 1, delta))
    return one, many


def number(x: int) -> str:
    return str(x) if x < 10 else hex(x)


def table(kind: str, name: str, rows, comment: str) -> str:
    lines, line = [], "   "
    for row in rows:
        cell = "{" + ", ".join(map(number, row)) + "}"
        if len(line) + len(cell) + 2 > 118:
            lines.append(line)
            line = "   "
        line += " " + cell + ","
    lines.append(line)
    return f"// {comment}\nconstexpr {kind} {name}[] = {{\n" + "\n".join(lines) + "\n};\n"


def write(name: str, who: str, *tables: str) -> None:
    head = (f"// Lo escribe scripts/generar_unicode.py: no lo cambies a mano.\n"
            f"// Unicode {unicodedata.unidata_version}. Lo incluye src/{who}.\n")
    (SRC / name).write_text("\n".join((head, *tables)), encoding="utf-8", newline="\n")
    print(f"{SRC / name}: {(SRC / name).stat().st_size} bytes")


def main() -> None:
    one, many = folds()
    write("unicode_printable.inc", "hubproto.cpp",
          table("Range", "kNotPrintable", ranges(lambda cp: not chr(cp).isprintable()), "str.isprintable() dice que no."))
    write("frames_unicode.inc", "frames_text.cpp",
          table("Range", "kLatin", ranges(lambda cp: cp > 127 and unicodedata.name(chr(cp), "").startswith("LATIN")),
                "Los que se llaman LATIN …, fuera de ASCII."),
          table("Class", "kClasses", classes(), "La clase de los signos que se combinan (las tildes sueltas)."),
          table("Parts", "kParts", decompositions(), "Lo que se parte en dos (o en uno), y si se vuelve a unir."),
          table("Fold", "kFolds", one, "str.casefold(), de uno a uno."),
          table("LongFold", "kLongFolds", many, "str.casefold(), de uno a varios."))


if __name__ == "__main__":
    main()
