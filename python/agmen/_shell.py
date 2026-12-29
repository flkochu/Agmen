"""agmen._shell — los comandos que Agmen te sugiere copiar, con las comillas que pide tu terminal.

Un archivo puede llamarse `mi robot.toml`, `robot(1).toml`, `l'odo.toml` o `a&b.toml`. Pegado sin comillas, el comando
falla o corre otra cosa. Todo comando sugerido que lleve un dato (una ruta, un topic…) se arma aquí, con shell_command().
"""

from __future__ import annotations

import os
import re
import shlex

_SAFE_POSIX = re.compile(r"[\w@%+=:,./-]+")       # las de shlex.quote, y además las letras con acento
# Sin , ni @: en PowerShell separan y expanden. La ~ solo se expande al principio (y sale en rutas: C:\Users\RUNNER~1).
_SAFE_WINDOWS = re.compile(r"[\w+=:./\\-][\w+=:./\\~-]*")
# Dentro de comillas dobles PowerShell cambia $ y `, cmd cambia %NOMBRE%, y las comillas (para PowerShell también “ ” „)
# las cierran: no hay una forma que valga en los dos.
_NOT_BOTH = re.compile("[$`%\"\u201c\u201d\u201e]")
_SINGLE = re.compile("(['\u2018\u2019\u201a\u201b])")   # las que cierran una comilla simple en PowerShell
_POWERSHELL_ONLY = " (cópialo en PowerShell, no en cmd)"


def _quote_windows(text: str) -> str:
    if _SAFE_WINDOWS.fullmatch(text):
        return text
    if text.endswith("\\"):      # \" sería una comilla para el programa: "C:\mi robot\\"
        text += "\\" * (len(text) - len(text.rstrip("\\")))
    return "'" + _SINGLE.sub(r"\1\1", text) + "'" if _NOT_BOTH.search(text) else f'"{text}"'


def _quote_posix(text: str) -> str:
    return text if _SAFE_POSIX.fullmatch(text) else shlex.quote(text)


def shell_command(*parts: str, windows: bool | None = None, elsewhere: bool = False) -> str:
    """El comando para copiar y pegar, cada parte con comillas si las necesita. `windows`: para qué sistema (None: este).

    En Windows vale igual en cmd y en PowerShell. Con $, `, % o " no hay una forma que valga en los dos: sale la de
    PowerShell, y lo dice. `elsewhere`: se va a copiar en otra computadora, que puede tener otro sistema: comillas
    dobles si valen igual en todos."""
    windows = os.name == "nt" if windows is None else windows
    if elsewhere and not re.search(r"[!\\]", "".join(parts)) and not _NOT_BOTH.search("".join(parts)):
        windows = True           # sin nada de eso, bash lee las comillas dobles igual que cmd y PowerShell
    if not windows:
        return " ".join(map(_quote_posix, parts))
    quoted = [_quote_windows(p) for p in parts]
    return " ".join(quoted) + (_POWERSHELL_ONLY if any(q.startswith("'") for q in quoted) else "")
