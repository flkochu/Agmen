"""agmen._shell — los comandos que Agmen te sugiere copiar, con las comillas que pide tu terminal.

Un archivo puede llamarse `mi robot.toml`, `robot(1).toml`, `l'odo.toml` o `a&b.toml`. Pegado sin comillas, el comando
falla o corre otra cosa. Todo comando sugerido que lleve un dato (una ruta, un topic…) se arma aquí, con shell_command().
"""

from __future__ import annotations

import os
import re
import shlex

# Las de shlex.quote y las letras con acento. Un = al principio, no: zsh cambia =ls por /bin/ls.
_SAFE_POSIX = re.compile(r"(?!=)[\w@%+=:,./-]+")
# Sin , ni @: en PowerShell separan y expanden. PowerShell parte -x.toml en dos. La ~ solo vale detrás de una letra o un
# número (sale en rutas: C:\Users\RUNNER~1): la de ~/x o a=~/x se expande.
_SAFE_WINDOWS = re.compile(r"(?!=)(?!-(?!-).*[.:])(?:[\w+=:./\\-]|(?<=\w)~)+")
# Dentro de comillas dobles PowerShell cambia $ y `, cmd cambia %NOMBRE%, y las comillas “ ” „ las cierran en PowerShell:
# no hay una forma que valga en los dos.
_NOT_BOTH = re.compile("[$`%\u201c\u201d\u201e]")
# Y esto no tiene ninguna: PowerShell 5.1, el de Windows, pierde las " al pasárselas a un programa; un salto de línea
# termina el comando.
_NO_WAY = re.compile("[\"\0-\x1f]")
_SINGLE = re.compile("(['\u2018\u2019\u201a\u201b])")   # las que cierran una comilla simple en PowerShell
_POWERSHELL_ONLY = " (cópialo en PowerShell, no en cmd)"


def _quote_windows(text: str) -> str:
    if _SAFE_WINDOWS.fullmatch(text):
        return text
    if text.endswith("\\"):      # \" sería una comilla para el programa: "C:\mi robot\\"
        text += "\\" * (len(text) - len(text.rstrip("\\")))
    return "'" + _SINGLE.sub(r"\1\1", text) + "'" if _NOT_BOTH.search(text) else f'"{text}"'


def _quote_posix(text: str) -> str:
    if _SAFE_POSIX.fullmatch(text):
        return text
    return f"'{text}'" if text.startswith("=") and "'" not in text else shlex.quote(text)


def option(name: str, value: str) -> list[str]:
    """La opción y su valor, para shell_command(): --skip motor; --skip=-x si el valor empieza con un guion (separado,
    parecería otra opción)."""
    return [f"{name}={value}"] if value.startswith("-") else [name, value]


def shell_command(*parts: str, windows: bool | None = None, elsewhere: bool = False) -> str:
    """El comando para copiar y pegar, cada parte con comillas si las necesita. `windows`: para qué sistema (None: este).

    En Windows vale igual en cmd y en PowerShell. Con $, ` o % no hay una forma que valga en los dos: sale la de
    PowerShell, y lo dice. Con " o un salto de línea no hay ninguna: en vez del comando, dice qué parte lo impide.
    `elsewhere`: se va a copiar en otra computadora, que puede tener otro sistema: comillas dobles si valen igual en
    todos."""
    windows = os.name == "nt" if windows is None else windows
    if elsewhere and not any(r.search("".join(parts)) for r in (re.compile(r"[!\\]"), _NOT_BOTH, _NO_WAY)):
        windows = True           # sin nada de eso, bash lee las comillas dobles igual que cmd y PowerShell
    if not windows:
        return " ".join(map(_quote_posix, parts))
    bad = next((p for p in parts if _NO_WAY.search(p)), None)
    if bad is not None:
        return (f"{' '.join(parts[:2])} … (no te doy el comando entero: {bad!r} lleva comillas dobles, un salto de "
                f"línea u otro carácter de control, y en Windows no se puede escribir en la terminal; cámbiale el nombre)")
    quoted = [_quote_windows(p) for p in parts]
    return " ".join(quoted) + (_POWERSHELL_ONLY if any(q.startswith("'") for q in quoted) else "")
