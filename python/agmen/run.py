"""agmen.run — lanza y supervisa todos los nodos de un robot desde un archivo.

    agmen run robot.toml

Un solo comando en vez de una terminal por nodo:
  - arranca todos los nodos declarados en robot.toml;
  - junta su salida en una sola terminal, con el nombre de cada nodo en color
    (sin que un nodo que escribe mucho frene a los demás: ver Printer);
  - los reinicia si fallan (si así se pide);
  - con Ctrl+C los detiene a todos de forma ordenada;
  - y expone todo al panel web (agmen.panel).
"""

from __future__ import annotations

import copy
import difflib
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Callable

try:
    import tomllib  # Python 3.11+
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib  # type: ignore[no-redef]

if TYPE_CHECKING:
    from .frames_config import FrameConfig, FrameDetail   # (al correr se importa solo si robot.toml habla de marcos)


class ConfigError(Exception):
    """Error en robot.toml, con un mensaje que dice exactamente qué corregir."""


class NoConnection(str):
    """El error de Launcher.action cuando el nodo es de otra computadora sin conexión (RFC 0011 parte 3c §15):
    es texto como cualquier otro error, pero el panel lo responde con HTTP 409 (no 400: la orden era válida)."""


# ---------------------------------------------------------------------------
# Configuración
# ---------------------------------------------------------------------------

RESTART_POLICIES = ("never", "on-failure", "always")

# Líneas por segundo que se muestran de cada nodo (terminal y panel). Lo que
# pase de ahí se resume en "… N líneas omitidas" en vez de frenar a nadie.
LOG_RATE = 200
LOG_BURST = 400


@dataclass
class NodeConfig:
    name: str
    cmd: list[str]
    restart: str = "never"
    autostart: bool = True
    cwd: Path | None = None
    env: dict[str, str] = field(default_factory=dict)
    profiles: tuple[str, ...] = ()   # en qué perfiles corre (RFC 0011); vacía = en todos
    machine: str = ""                # en qué [[machine]] corre (RFC 0011 §3.4); vacío = donde corre agmen run
    raw: dict = field(default_factory=dict)   # la tabla tal como se escribió en robot.toml (para comparar dos copias)
    by_skip: bool = False            # autostart = False lo puso agmen run --skip, no robot.toml
    joint_gains: str = ""            # AGMEN_JOINT_GAINS para este nodo (RFC 0013 §5.1, B2); vacío = no se le pone


@dataclass
class MachineConfig:
    """Una [[machine]] de robot.toml (RFC 0011 §3.4): una computadora del robot."""
    name: str
    host: str              # IP o nombre, sin el puerto (no se resuelve al leer el archivo)
    port: int = 7391       # donde escucha agmen agent


@dataclass
class TeleopConfig:
    target: str            # topic ("/cmd/teleop") o "ip:puerto" de quien recibe los comandos
    type: str = "MotorCommand"
    max_speed: float = 1.0


@dataclass
class WebConfig:
    enabled: bool = True
    http: str = "127.0.0.1:8080"
    listen: str = "127.0.0.1:7400"   # dónde recibe mensajes Agmen para graficar
    open_browser: bool = True
    teleop: TeleopConfig | None = None
    token: str | None = None         # clave del modo red (si no, se genera una al arrancar)
    allow_origins: list[str] = field(default_factory=list)   # visores en otra página (Foxglove propio, etc.)
    commands: list = field(default_factory=list)   # [[web.command]]: mandos de cualquier tipo (RFC 0012)


@dataclass
class TopicConfig:
    """Un topic esperado ([[topic]] en robot.toml). El hub avisa si alguien usa
    otro parecido ("¿Quisiste decir...?"), si llega con otro tipo, y si uno
    obligatorio se queda sin nadie que lo publique."""
    name: str
    type: str = ""
    required: bool = False
    max_gap_ms: float | None = None   # avisar si pasa más que esto sin llegar (RFC 0012)
    profiles: tuple[str, ...] = ()    # en qué perfiles se espera (RFC 0011); vacía = en todos
    frame: str = ""                   # en qué [[frame]] están medidos sus datos (RFC 0013 §3.6); vacío = no lo dice


@dataclass
class ClockConfig:
    """[clock] en robot.toml (RFC 0006): un solo reloj para todo el robot."""
    mode: str = "real"        # "real" | "sim"
    speed: float = 1.0        # sim: 2.0 = el doble de rápido
    source: str = "agmen"     # quién manda el tiempo: "agmen" o el nombre de tu nodo simulador
    paused: bool = False      # sim con source = "agmen": arrancar en pausa

    def env(self) -> dict[str, str]:
        out = {"AGMEN_CLOCK": self.mode}
        if self.mode == "sim":
            out["AGMEN_CLOCK_SOURCE"] = self.source
        return out


@dataclass
class RecordConfig:
    """[record] en robot.toml (RFC 0010): grabar mientras el robot corre."""
    topics: list[str] = field(default_factory=lambda: ["*"])
    dir: str = "grabaciones"            # relativo a robot.toml
    split: str | None = None            # "1GiB", "10min"…
    compress: str | None = None         # "zstd" | "lz4"
    auto: bool = True                   # grabar siempre con agmen run (si no, con --record o el panel)


@dataclass
class MuxConfig:
    """Un [[mux]] de robot.toml (corre como el nodo `name`: python -m agmen mux)."""
    name: str
    output: str                                    # topic o dirección
    inputs: list[tuple[str, str, int]]             # (nombre, topic o dirección, prioridad)
    hold_ms: float = 300.0
    profiles: tuple[str, ...] = ()                 # en qué perfiles corre (RFC 0011); vacía = en todos
    machine: str = ""                              # en qué [[machine]] corre (RFC 0011 §3.4)


@dataclass
class JointsConfig:
    """Un grupo [[joints]] de robot.toml (RFC 0013 §3.4, D6), ya revisado: los nombres y el orden de
    las articulaciones van aquí una sola vez. agmen run le pasa al hub la lista de cada topic del grupo
    (--names) y require_names (--require-names): el hub la compara con la que declara cada nodo (D6 = d)."""
    name: str
    names: tuple[str, ...]                 # ESTE es el orden (en el robot, el simulador y la política)
    state: str = ""                        # topic de JointState<N>; vacío = el grupo no tiene estado
    command: str = ""                      # topic de JointCommand<N>; vacío = el grupo no tiene comando
    kp: tuple[float, ...] | None = None    # una por articulación (N·m/rad); None = no se declararon
    kd: tuple[float, ...] | None = None    # una por articulación (N·m·s/rad); None = no se declararon
    require_names: bool = False            # exigir la lista a quien publique el comando (lo aplica el hub)
    profiles: tuple[str, ...] = ()         # en qué perfiles se usa (RFC 0011); vacía = en todos


@dataclass
class InheritedNames:
    """Una entrada (topic) de un [[mux]] que lleva la lista de un [[joints]] (RFC 0013 D6 = d): la salida del mux
    es un topic del grupo (o la entrada de otro mux que lo es). agmen run le pasa la lista al hub también para esta
    entrada, y require_names si la hereda del command del grupo: quien publica hacia el mux se compara igual que
    quien publica en el comando."""
    topic: str                   # la entrada
    group: str                   # el [[joints]] del que viene la lista
    names: tuple[str, ...]
    require: bool                # require_names del grupo (heredado de su command)
    mux: str                     # el [[mux]] de esta entrada
    input: str                   # el name de la entrada


@dataclass
class RobotConfig:
    name: str
    base_dir: Path
    nodes: list[NodeConfig]
    web: WebConfig
    before: list[list[str]] = field(default_factory=list)
    topics: list[TopicConfig] = field(default_factory=list)
    hub: bool = True                    # ¿arrancar un agmen hub? ([hub] enabled)
    clock: ClockConfig = field(default_factory=ClockConfig)
    record: RecordConfig | None = None  # [record]
    path: Path | None = None            # el robot.toml
    muxes: list[MuxConfig] = field(default_factory=list)   # [[mux]] (también están en nodes, como nodos)
    # Perfiles (RFC 0011): nodes, muxes y topics ya traen solo lo que corre en `profile`.
    profile: str = "real"                                    # el perfil activo
    profiles: tuple[str, ...] = ("real", "sim", "replay")   # los perfiles conocidos
    skipped: list[tuple[str, tuple[str, ...]]] = field(default_factory=list)   # (nodo o mux, perfiles) que no corren
    local: bool = False                                      # [profile.X] local (RFC 0011 §3.4): se ignora machine
    machines: list[MachineConfig] = field(default_factory=list)   # [[machine]] (RFC 0011 §3.4)
    warnings: list[str] = field(default_factory=list)        # avisos (no errores) de robot.toml, ej. un perfil mal escrito
    joints: list[JointsConfig] = field(default_factory=list)   # [[joints]] del perfil activo (RFC 0013 §3.4)
    # Las entradas de [[mux]] (del perfil activo) que heredan la lista de un [[joints]] (RFC 0013 D6 = d).
    inherited: list[InheritedNames] = field(default_factory=list)
    # Los marcos del perfil activo, ya revisados (RFC 0013 §3.6): los de [robot] model y los [[frame]].
    frames: list[FrameConfig] = field(default_factory=list)
    frame_detail: FrameDetail | None = None   # de los marcos, lo que no cabe en warnings: agmen frame list robot.toml
    # Lo que está en robot.toml y no en este perfil: (tabla, nombre) → sus perfiles. ("topic": solo los que dicen frame.)
    elsewhere: dict[tuple[str, str], tuple[str, ...]] = field(default_factory=dict)

    def topics_used(self) -> set[str]:
        """Los topics que este robot.toml dice que usa: [[topic]], los de los [[mux]],
        los de [[joints]], los que mueven un [[frame]], el de [web.teleop] y /clock si el tiempo es simulado. Los
        nodos pueden usar más (eso solo lo sabe el hub cuando corren)."""
        from .mux import state_topic

        out = {t.name for t in self.topics}
        out.update(x for j in self.joints for x in (j.state, j.command) if x)
        out.update(f.topic for f in self.frames if f.topic)
        if self.hub and (self.frames or self.joints):
            out.add("/frames")               # lo publica agmen run (RFC 0013 §3.7)
        for m in self.muxes:
            out.update(x for x in [m.output, *(i[1] for i in m.inputs)] if x.startswith("/"))
            if self.hub:
                out.add(state_topic(m.name))
        if self.web.teleop and self.web.teleop.target.startswith("/"):
            out.add(self.web.teleop.target)
        out.update(c.target for c in self.web.commands if c.target.startswith("/"))
        if self.clock.mode != "real":
            out.add("/clock")
        return out


def _check_keys(table, allowed: set[str], where: str) -> None:
    """Que sea una tabla y que no traiga claves desconocidas."""
    if not isinstance(table, dict):
        header = (re.findall(r"\[+[\w.]+\]+", where) or [where])[-1]
        raise ConfigError(f"{where} es una tabla, y llegó {_show(table)}. Escribe {header} en una línea y sus claves "
                          f"debajo, una por línea (clave = valor)")
    for key in table:
        if key not in allowed:
            hint = difflib.get_close_matches(key, allowed, n=1)
            extra = f" ¿Quisiste decir '{hint[0]}'?" if hint else f" Claves válidas: {', '.join(sorted(allowed))}"
            raise ConfigError(f"clave desconocida '{key}' en {where}.{extra}")


def _parse_cmd(value, where: str) -> list[str]:
    if isinstance(value, list) and value and all(isinstance(v, str) for v in value):
        args = list(value)
    elif isinstance(value, str) and value.strip():
        try:
            args = shlex.split(value, posix=(os.name != "nt"))
        except ValueError:      # comillas o un \ final sin cerrar
            raise ConfigError(f"{where}: no se entiende el comando {_show(value)}: hay una comilla (' o \") sin cerrar, o "
                              "termina en \\. Escríbelo como lista, una parte por texto: "
                              "[\"python\", \"nodo.py\", \"it's\"]") from None
    else:
        raise ConfigError(f"{where}: 'cmd' debe ser un texto (\"./build/bin/motor\") o una lista de textos")
    # "python" / "python3" → el mismo Python que corre agmen. Así robot.toml
    # funciona igual en Windows (donde no existe "python3") y en Linux/macOS.
    if args[0] in ("python", "python3", "py"):
        args[0] = sys.executable
    return args


# Perfiles (RFC 0011): los tres de Agmen se llaman como los tres relojes.
PROFILES = ("real", "sim", "replay")
_PROFILE_NAME = re.compile(r"[A-Za-z0-9_-]+")


def _show(value) -> str:
    """Un valor de robot.toml para un error, acotado."""
    try:
        return _clip(repr(value), 60)
    except ValueError:                   # un entero con más cifras de las que Python escribe
        return "un entero demasiado grande"


def _check_profile_name(name, where: str) -> str:
    if not isinstance(name, str) or not _PROFILE_NAME.fullmatch(name):
        raise ConfigError(f"{where}: {_show(name)} no es un nombre de perfil válido. Usa letras (sin acentos), dígitos, "
                          f"'_' o '-', ej. \"real\", \"sim\" o \"mesa\"")
    return name


def _parse_profiles(raw: dict, where: str) -> tuple[str, ...]:
    """El `profile` de un [[node]], [[mux]] o [[topic]]: vacía = corre en todos."""
    if "profile" not in raw:
        return ()
    value = raw["profile"]
    if isinstance(value, str):
        value = [value]
    if not isinstance(value, list) or not value:
        raise ConfigError(f"{where}: profile es un perfil (profile = \"real\") o una lista no vacía "
                          f"(profile = [\"real\", \"mesa\"]). Sin profile, corre en todos los perfiles")
    out: list[str] = []
    for v in value:
        _check_profile_name(v, f"{where} profile")
        if v not in out:
            out.append(v)
    return tuple(out)


def _runs_in(profiles: tuple[str, ...], profile: str) -> bool:
    return not profiles or profile in profiles


def _fmt_profiles(profiles: tuple[str, ...]) -> str:
    if not profiles:
        return "sin profile, corre en todos los perfiles"
    return ("perfil " if len(profiles) == 1 else "perfiles ") + ", ".join(f"'{p}'" for p in profiles)


def _of_profiles(profiles: tuple[str, ...]) -> str:
    """("sim",) → "del perfil 'sim'"; ("sim", "mesa") → "de los perfiles 'sim', 'mesa'"."""
    return ("del " if len(profiles) == 1 else "de los ") + _fmt_profiles(profiles)


def _typo_warnings(mentions: list[tuple[str, str, tuple[str, ...]]], tables, others: str) -> list[str]:
    """Avisos (RFC 0011 §3.2, reto 1) para un perfil que parece un error de dedo
    de real/sim/replay: no es de Agmen, no tiene [profile.P] y solo lo nombra un
    lugar del archivo. No es error: inventar perfiles se vale (ej. "mesa").
    `others`: las tablas que pueden nombrar un perfil, como las dice _profile_tables."""
    count: dict[str, int] = {}
    for _, _, profiles in mentions:
        for p in profiles:
            count[p] = count.get(p, 0) + 1
    out = []
    for where, name, profiles in mentions:
        for p in profiles:
            if p in PROFILES or p in tables or count[p] != 1:
                continue
            hint = difflib.get_close_matches(p, PROFILES, n=3, cutoff=0.7)
            if not hint:
                continue
            meant = " o ".join(f"'{h}'" for h in hint)   # "rela" se parece a real y a replay: se dicen los dos
            verb = ("se espera" if where.startswith("[[topic]]")
                    else "se usa" if where.startswith(("[[joints]]", "[[frame]]")) else "corre")
            so = (f"Así, '{name}' solo {verb} con --profile {p}" if len(profiles) == 1
                  else f"Así, '{name}' {verb} con --profile {p}"
                  + (f" y no con --profile {hint[0]}" if len(hint) == 1 and hint[0] not in profiles else ""))
            out.append(f"{where}: profile = \"{p}\" y ningún otro {others} nombra ese "
                       f"perfil. ¿Quisiste decir {meant}? {so}. Si el perfil es a propósito, declara "
                       f"[profile.{p}] y este aviso se quita")
    return out


def _profile_tables(joints: bool = False, frames: bool = False) -> str:
    """Las tablas que pueden nombrar un perfil, para los textos: [[joints]] y [[frame]] solo si el archivo las usa."""
    names = ["[[node]]", "[[mux]]", "[[topic]]", *(["[[joints]]"] if joints else []), *(["[[frame]]"] if frames else [])]
    return f"{', '.join(names[:-1])} o {names[-1]}"


def _shared(a: tuple[str, ...], b: tuple[str, ...]) -> str | None:
    """Dónde corren juntos dos perfiles (en texto), o None si nunca."""
    if not a and not b:
        return "en todos los perfiles"
    both = [p for p in a if p in b] if a and b else list(a or b)
    if not both:
        return None
    return ("en el perfil " if len(both) == 1 else "en los perfiles ") + ", ".join(f"'{p}'" for p in both)


def _claim(declared: dict, name: str, kind: str, profiles: tuple[str, ...]) -> None:
    """Revisa (en todo el archivo, no solo en el perfil activo) que dos nodos o
    mux con el mismo nombre nunca corran juntos, y lo anota."""
    for other_kind, other in declared.get(name, []):
        where = _shared(profiles, other)
        if where is None:
            continue
        if not profiles and not other:   # el caso de siempre: sin perfiles
            if kind == other_kind == "nodo":
                raise ConfigError(f"hay dos nodos llamados '{name}': los nombres deben ser únicos (o, si nunca "
                                  f"corren juntos, ponles perfiles distintos: profile = \"real\" en uno y "
                                  f"profile = \"sim\" en el otro)")
            raise ConfigError(f"el mux '{name}' se llama igual que otro nodo: los nombres deben ser únicos")
        raise ConfigError(f"hay dos nodos llamados '{name}' que corren juntos {where} (uno es {other_kind}, "
                          f"{_fmt_profiles(other)}; el otro es {kind}, {_fmt_profiles(profiles)}). Dos nodos pueden "
                          f"llamarse igual solo si sus perfiles no se repiten: cambia el nombre de uno o su profile")
    declared.setdefault(name, []).append((kind, profiles))


def _parse_machines(data: dict) -> list[MachineConfig]:
    """Las [[machine]] (RFC 0011 §3.4). `host` no se resuelve aquí: eso lo hace
    agmen run al arrancar (agmen.machines), con límite de tiempo."""
    from .machines import split_host

    raw_machines = data.get("machine", [])
    if not isinstance(raw_machines, list) or not all(isinstance(m, dict) for m in raw_machines):
        raise ConfigError("'machine' se declara como [[machine]] (una por computadora), ej.\n\n"
                          "  [[machine]]\n  name = \"robot\"\n  host = \"192.168.1.20\"")
    out: list[MachineConfig] = []
    for i, raw in enumerate(raw_machines, start=1):
        where = f"[[machine]] #{i}"
        if "port" in raw:
            raise ConfigError(f"{where}: el puerto va en host, ej. host = \"192.168.1.20:7391\" "
                              f"(sin puerto se usa 7391)")
        _check_keys(raw, {"name", "host"}, where)
        name = raw.get("name")
        if name is None:
            raise ConfigError(f"{where}: falta 'name' (cómo le dices a esa computadora), ej. name = \"robot\"")
        if not isinstance(name, str) or not _PROFILE_NAME.fullmatch(name):
            raise ConfigError(f"{where}: {name!r} no es un nombre de computadora válido. Usa letras (sin acentos), "
                              f"dígitos, '_' o '-', ej. \"robot\" o \"laptop\"")
        where = f"[[machine]] '{name}'"
        same = next((m for m in out if m.name.lower() == name.lower()), None)
        if same is not None:
            if same.name == name:
                raise ConfigError(f"hay dos [[machine]] llamadas '{name}': los nombres deben ser únicos "
                                  f"(una [[machine]] por computadora)")
            raise ConfigError(f"hay dos [[machine]] que solo cambian en mayúsculas ('{same.name}' y '{name}'): "
                              f"así es fácil confundirlas. Ponles nombres distintos, o deja una")
        host = raw.get("host")
        if host is None:
            raise ConfigError(f"{where}: falta 'host' (la IP o el nombre de esa computadora), "
                              f"ej. host = \"192.168.1.20\" o host = \"robot.local\"")
        if not isinstance(host, str):
            raise ConfigError(f"{where}: host es un texto, ej. host = \"192.168.1.20\" o host = \"robot.local\"")
        try:
            address, port = split_host(host)
        except ValueError as e:
            raise ConfigError(f"{where}: host {e}") from None
        twin = next((m for m in out if _same_host(m.host, address) and m.port == port), None)
        if twin is not None:
            raise ConfigError(f"[[machine]] '{twin.name}' y '{name}' tienen el mismo host ({host.strip()}): son la "
                              f"misma computadora. Deja una sola [[machine]] y usa su nombre en machine")
        out.append(MachineConfig(name, address, port))
    return out


def _same_host(a: str, b: str) -> bool:
    """¿Dos host escritos distinto son la misma dirección? ("Robot.local" y "robot.local.",
    "::1" y "0:0::1", "192.168.1.20" y "::ffff:192.168.1.20"). Sin DNS: dos nombres que
    resuelven igual no se detectan aquí."""
    import ipaddress

    from .machines import unwrap

    try:
        return unwrap(ipaddress.ip_address(a)) == unwrap(ipaddress.ip_address(b))
    except ValueError:
        return a.lower().rstrip(".") == b.lower().rstrip(".")


def _parse_machine(raw: dict, where: str, machines: list[MachineConfig]) -> str:
    """El `machine` de un [[node]] o [[mux]]: el name de una [[machine]] declarada."""
    if "machine" not in raw:
        return ""
    value = raw["machine"]
    names = [m.name for m in machines]
    if not isinstance(value, str) or not value:
        raise ConfigError(f"{where}: machine es el name de una [[machine]], ej. machine = \"robot\" "
                          f"(sin machine, corre donde corres agmen run)")
    if value in names:
        return value
    if not names:
        raise ConfigError(f"{where}: machine = '{value}', pero robot.toml no declara ninguna [[machine]]. "
                          f"Declárala:\n\n  [[machine]]\n  name = \"{value}\"\n  host = \"192.168.1.20\"\n\n"
                          f"o quita machine para que corra donde corres agmen run")
    hint = difflib.get_close_matches(value, names, n=1)
    extra = f" ¿Quisiste decir '{hint[0]}'?" if hint else f" Computadoras declaradas: {', '.join(names)}."
    raise ConfigError(f"{where}: machine = '{value}' no es ninguna [[machine]] de robot.toml.{extra} "
                      f"Sin machine, corre donde corres agmen run")


# [[joints]] (RFC 0013 §3.4, D6). Un nombre de articulación viaja después en una línea de texto del hub
# (D6 = d, campo `names`): la regla y los topes son los de agmen.hubproto (una sola definición).
JOINTS_KEYS = {"name", "state", "command", "kp", "kd", "names", "require_names", "profile"}
_JOINT_KIND = {"state": "JointState", "command": "JointCommand"}
_F32_MAX = 3.4028234663852886e38   # el f32 finito más grande
GAINS_ENV = "AGMEN_JOINT_GAINS"   # la misma que agmen.joints.GAINS_ENV (que aquí se importa solo si hace falta)
_GAIN_HELP = {"kp": "de posición (N·m/rad)", "kd": "de velocidad (N·m·s/rad)"}


def _parse_gains(raw: dict, key: str, n: int, where: str) -> tuple[float, ...] | None:
    """kp o kd: un número finito ≥ 0 para todas, o una lista con uno por articulación. Se expande a n valores."""
    if key not in raw:
        return None
    value = raw[key]
    rule = (f"{where}: {key} es la ganancia {_GAIN_HELP[key]} que se usa cuando el comando trae NaN: un número "
            f"≥ 0 para todas (ej. {key} = {20.0 if key == 'kp' else 0.5}) o una lista con uno por articulación "
            f"({n} números, en el orden de names)")

    def number(v, label: str) -> float:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ConfigError(f"{rule}. {label} = {v!r} no es un número")
        try:
            x = float(v)            # TOML admite enteros de cualquier tamaño: 10**400 no cabe ni en f64
        except OverflowError:
            shown = str(v) if len(str(v)) <= 20 else f"{str(v)[:12]}… ({len(str(v))} dígitos)"
            raise ConfigError(f"{rule}. {label} = {shown} no es un número finito (es demasiado grande)") from None
        if not math.isfinite(x):
            raise ConfigError(f"{rule}. {label} = {v} no es un número finito (ni nan ni inf)")
        if x < 0:
            raise ConfigError(f"{rule}. {label} = {v} es negativo")
        if x > _F32_MAX:            # el comando lleva las ganancias en f32 (RFC 0013 §3.4): sería inf en el driver
            raise ConfigError(f"{rule}. {label} = {v:g} no cabe en el f32 del comando (máximo {_F32_MAX:g}); "
                              f"en el driver sería inf")
        return x + 0.0              # -0.0 se guarda como 0.0

    if isinstance(value, list):
        if len(value) != n:
            raise ConfigError(f"{rule}. La lista de {key} tiene {len(value)} y names tiene {n}")
        return tuple(number(v, f"{key}[{i}]") for i, v in enumerate(value))
    return (number(value, key),) * n


def _parse_joints(data: dict, topics: list[TopicConfig]) -> list[JointsConfig]:
    """Los [[joints]] de todo el archivo (de todos los perfiles), revisados ANTES de arrancar
    (RFC 0013 §3.4): nombres repetidos, topics que chocan, ganancias y límites del tipo. Lo que
    solo se sabe al correr (el N del tipo que se anuncia) lo revisa el hub."""
    raw_groups = data.get("joints", [])
    if not isinstance(raw_groups, list) or not all(isinstance(g, dict) for g in raw_groups):
        raise ConfigError("'joints' se declara como [[joints]] (un grupo de articulaciones por tabla), ej.\n\n"
                          "  [[joints]]\n  name = \"patas\"\n  state = \"/patas/estado\"\n"
                          "  command = \"/patas/cmd\"\n  names = [\"cadera\", \"rodilla\"]")
    if not raw_groups:
        return []
    from . import hubproto as hp
    from .hub import builtin_type
    from .joints import max_joints

    out: list[JointsConfig] = []
    for i, raw in enumerate(raw_groups, start=1):
        where = f"[[joints]] #{i}"
        _check_keys(raw, JOINTS_KEYS, where)
        name = raw.get("name")
        if name is None:
            raise ConfigError(f"{where}: falta 'name' (cómo se llama este grupo de articulaciones), "
                              f"ej. name = \"patas\"")
        if not isinstance(name, str) or not _PROFILE_NAME.fullmatch(name):
            raise ConfigError(f"{where}: {name!r} no es un nombre de grupo válido. Usa letras (sin acentos), "
                              f"dígitos, '_' o '-', ej. \"patas\" o \"brazo_izq\"")
        where = f"[[joints]] '{name}'"
        profiles = _parse_profiles(raw, where)
        for other in out:
            shared = _shared(profiles, other.profiles) if other.name == name else None
            if shared is None:
                continue
            if not profiles and not other.profiles:
                raise ConfigError(f"hay dos [[joints]] llamados '{name}': los nombres de grupo deben ser únicos "
                                  f"(o, si nunca se usan juntos, ponles perfiles distintos: profile = \"real\" en "
                                  f"uno y profile = \"sim\" en el otro)")
            raise ConfigError(f"hay dos [[joints]] llamados '{name}' que se usan juntos {shared} (uno: "
                              f"{_fmt_profiles(other.profiles)}; el otro: {_fmt_profiles(profiles)}). Cambia el "
                              f"name de uno, o ponles perfiles que no se repitan")

        # Los topics: al menos uno; válidos; ni entre sí, ni con otro grupo, ni con un tipo que no es el suyo.
        found: dict[str, str] = {}
        for key, kind in _JOINT_KIND.items():
            if key not in raw:
                continue
            topic = raw[key]
            if not isinstance(topic, str):
                raise ConfigError(f"{where}: {key} es el topic de {kind} del grupo, un texto que empieza con '/', "
                                  f"ej. {key} = \"/{name}/{'estado' if key == 'state' else 'cmd'}\"")
            try:
                hp.check_topic(topic)
            except hp.ProtocolError as e:
                raise ConfigError(f"{where} {key}: {e}") from None
            found[key] = topic
        if not found:
            raise ConfigError(f"{where}: falta 'state' (el topic de JointState) o 'command' (el topic de "
                              f"JointCommand). Pon al menos uno, ej. state = \"/{name}/estado\" y "
                              f"command = \"/{name}/cmd\"")
        if found.get("state") is not None and found.get("state") == found.get("command"):
            raise ConfigError(f"{where}: state y command son el mismo topic ('{found['state']}'): el estado "
                              f"(JointState) y el comando (JointCommand) son tipos distintos y un topic tiene un "
                              f"solo tipo. Usa dos topics, ej. state = \"/{name}/estado\" y command = \"/{name}/cmd\"")
        for key, topic in found.items():
            kind = _JOINT_KIND[key]
            fixed = builtin_type(topic)
            if fixed is not None:
                raise ConfigError(f"{where}: {key} = '{topic}' es un topic de Agmen (de tipo {fixed}). Usa otro "
                                  f"topic para {kind}, ej. \"/{name}/{'estado' if key == 'state' else 'cmd'}\"")
            for other in out:
                shared = _shared(profiles, other.profiles)
                if shared is None:
                    continue
                for okey in _JOINT_KIND:
                    if getattr(other, okey) == topic:
                        when = "" if not profiles and not other.profiles else f" (los dos se usan {shared})"
                        raise ConfigError(f"{where}: {key} = '{topic}' ya es el {okey} del [[joints]] "
                                          f"'{other.name}'{when}. Cada grupo usa sus propios topics (dos listas "
                                          f"de nombres en un topic no se pueden distinguir): cambia uno")
            for t in topics:
                if t.name != topic or not t.type or t.type == kind:
                    continue   # sin type en [[topic]] no se sabe el tipo: lo revisa el hub al correr
                shared = _shared(profiles, t.profiles)
                if shared is None:
                    continue
                when = "" if not profiles and not t.profiles else f" (los dos se usan {shared})"
                raise ConfigError(f"{where}: {key} = '{topic}' es un topic de {kind}, pero [[topic]] '{topic}' "
                                  f"dice type = \"{t.type}\"{when}. Un topic, un tipo: corrige el type de "
                                  f"[[topic]] (type = \"{kind}\") o usa otro topic")

        # names: el orden. Una lista no vacía de nombres válidos, sin repetir, que quepa en el tipo.
        if "names" not in raw:
            raise ConfigError(f"{where}: falta 'names', la lista de las articulaciones en orden (ESTE es el orden "
                              f"en el robot, el simulador y la política), ej. names = [\"cadera\", \"rodilla\"]")
        names = raw["names"]
        if not isinstance(names, list) or not names:
            raise ConfigError(f"{where}: names es una lista no vacía de nombres de articulación, en orden, "
                              f"ej. names = [\"cadera\", \"rodilla\"]")
        for key in found:
            kind = _JOINT_KIND[key]
            top = max_joints(kind)
            if len(names) > top:
                raise ConfigError(f"{where}: names tiene {len(names)} articulaciones y un {kind} cabe en un paquete "
                                  f"UDP con hasta {top}. Reparte las articulaciones en varios [[joints]], cada uno "
                                  f"con sus topics")
        # La misma revisión que hace el hub con la lista que declara un nodo (y los mismos topes): textos (no
        # números ni listas), nombres válidos, sin repetir, de hasta hp.JOINT_NAME_MAX caracteres y
        # hp.JOINT_NAMES_MAX en total.
        try:
            hp.check_joint_names(names)
        except hp.ProtocolError as e:
            raise ConfigError(f"{where}: {e}") from None
        for other in out:
            shared = _shared(profiles, other.profiles)
            if shared is None:
                continue
            dup = next((n for n in names if n in other.names), None)
            if dup is not None:
                raise ConfigError(f"la articulación '{dup}' está en dos grupos que se usan juntos {shared}: "
                                  f"[[joints]] '{other.name}' y [[joints]] '{name}'. Una articulación es de un "
                                  f"solo grupo: quítala de uno (o, si los grupos nunca se usan juntos, ponles "
                                  f"perfiles distintos)")

        require = raw.get("require_names", False)
        if not isinstance(require, bool):
            raise ConfigError(f"{where}: require_names es true o false (true = quien publique el comando debe "
                              f"declarar su lista de nombres)")
        if require and "command" not in found:
            raise ConfigError(f"{where}: require_names = true exige la lista de nombres a quien publique el "
                              f"comando, y este grupo no tiene command. Agrega command = \"/{name}/cmd\" o quita "
                              f"require_names")
        out.append(JointsConfig(name=name, names=tuple(names), state=found.get("state", ""),
                                command=found.get("command", ""),
                                kp=_parse_gains(raw, "kp", len(names), where),
                                kd=_parse_gains(raw, "kd", len(names), where),
                                require_names=require, profiles=profiles))
    return out


def _web_uses(web: WebConfig, table: str = "web") -> list[tuple[str, str, str]]:
    """A dónde manda el panel: (qué tabla, topic o dirección, tipo). `table`: "web" o "profile.sim.web"."""
    uses = []
    if web.teleop is not None:
        uses.append((f"[{table}.teleop]", web.teleop.target, "MotorCommand"))
    for c in web.commands:
        uses.append((f"[[{table}.command]] '{c.name}'", c.target, c.layout.name))
    return uses


def _check_reserved(uses, note: str = "") -> None:
    """/frames y /tf son de Agmen (RFC 0013 §3.7): en robot.toml nadie los usa con otro tipo. `uses`: (quién, topic,
    tipo), con el tipo vacío si no se sabe."""
    from .hub import builtin_type

    for who, topic, type_name in uses:
        if topic in ("/frames", "/tf") and type_name and type_name != builtin_type(topic):
            what = "el árbol de marcos del robot" if topic == "/frames" else "los marcos que no se conocen de antemano"
            uses = (f"dice type = \"{_clip(type_name)}\"" if who.endswith(f"'{topic}'") else      # [[topic]] '/frames'
                    f"usa '{topic}' para {_clip(type_name)}")
            raise ConfigError(f"{_clip(who, 120)} {uses}{note}, y ese es un topic de Agmen: {what}, de tipo "
                              f"{builtin_type(topic)}. Usa otro nombre de topic")


def _check_joints_web(joints: list[JointsConfig], web: WebConfig, table: str = "web", note: str = "",
                      carries: dict | None = None) -> list[str]:
    """Un topic de [[joints]] que el panel usa con otro tipo ([web.teleop] manda MotorCommand; cada
    [[web.command]], el tipo de su layout). Se llama una vez por perfil, con el [web] que usa ese perfil
    (`table`: "web" o "profile.sim.web") y los [[joints]] que corren en él; `note` dice en qué perfil.
    `carries` (de inherit_joint_names, del mismo perfil): también las entradas de [[mux]] que heredan la lista,
    que llevan el tipo del topic de [[joints]] al que escribe el mux.

    También el número de articulaciones (RFC 0013 D6 = d): un [[web.command]] cuyo tipo dice N (`f32[N] position`,
    como JointCommand[N]) hacia un topic con una lista de otro largo se publica sin lista (pubsub.declared_names).
    Devuelve ese aviso; si el topic exige la lista (require_names), ConfigError: el hub lo rechazaría siempre."""
    uses = _web_uses(web, table)
    for j in joints:
        for key, kind in _JOINT_KIND.items():
            topic = getattr(j, key)
            for who, target, type_name in uses:
                if topic and target == topic and type_name != kind:
                    raise ConfigError(f"[[joints]] '{j.name}': {key} = '{topic}' es un topic de {kind}, pero "
                                      f"{who} manda {type_name} a ese topic{note}. Un topic, un tipo: usa otro "
                                      f"topic en uno de los dos")
    own = {getattr(j, key) for j in joints for key in _JOINT_KIND}
    for topic, carry in (carries or {}).items():
        if topic in own or not carry.kind:
            continue
        for who, target, type_name in uses:
            if target == topic and type_name != carry.kind:
                raise ConfigError(f"'{topic}' es {carry.origin} y lleva la lista del [[joints]] '{carry.group}' "
                                  f"(el mux reenvía {carry.kind}), pero {who} manda {type_name} a ese topic{note}. "
                                  f"Un topic, un tipo: usa otro topic en uno de los dos")
    from . import hubproto as hp

    # Lo que lleva cada topic: (lista, de qué [[joints]], si se exige). Los [[joints]] primero; luego lo heredado.
    lists: dict[str, tuple[tuple[str, ...], str, bool]] = {}
    for j in joints:
        if j.state:
            lists.setdefault(j.state, (j.names, j.name, False))
        if j.command:
            lists[j.command] = (j.names, j.name, j.require_names)
    for topic, carry in (carries or {}).items():
        lists.setdefault(topic, (carry.names, carry.group, carry.require))
    warnings = []
    for c in web.commands:
        found = lists.get(c.target)
        n = hp.schema_joint_count(c.layout.text) if found is not None else None
        if n is None or n == len(found[0]):
            continue
        names, group, required = found
        what = (f"[[{table}.command]] '{c.name}' manda {c.layout.name} de {n} articulaciones a '{c.target}', y "
                f"[[joints]] '{group}' nombra {_short_names(names)}{note}")
        if required:
            raise ConfigError(f"{what}: el panel no puede declarar esa lista y '{c.target}' la exige "
                              f"(require_names = true), así que el hub rechazaría siempre ese mando. Usa un tipo de "
                              f"{len(names)} articulaciones (ej. JointCommand[{len(names)}]) o corrige names de "
                              f"[[joints]] '{group}'")
        warnings.append(f"{what}: el panel publica ese mando sin la lista y el hub no puede revisar el orden (avisa "
                        f"que el número no coincide). Usa un tipo de {len(names)} articulaciones (ej. "
                        f"JointCommand[{len(names)}]) o corrige names de [[joints]] '{group}'")
    return warnings


@dataclass
class _Carry:
    """Lo que lleva un topic: la lista, de qué [[joints]], si se exige y por qué (para los errores)."""
    names: tuple[str, ...]
    group: str
    require: bool
    origin: str
    kind: str = ""        # el tipo del topic de [[joints]] del que viene: "JointState" o "JointCommand"


def _short_names(names: tuple[str, ...]) -> str:
    from .hub import _names_hint

    return _names_hint(names)


def _is_gains_env(key: str) -> bool:
    """¿Es AGMEN_JOINT_GAINS? En Windows los nombres de las variables no distinguen mayúsculas."""
    return (key.upper() if os.name == "nt" else key) == GAINS_ENV


def joint_gains_text(joints: list[JointsConfig], note: str = "") -> str:
    """El valor de AGMEN_JOINT_GAINS (la gramática, en agmen/joints.py): kp y kd de los [[joints]] con command, para
    que cada nodo cambie los NaN del comando (RFC 0013 §5.1, B2). ConfigError si no cabe en una variable de Windows;
    en todos los sistemas, para que un robot.toml que carga en Linux cargue también allá."""
    groups = [j for j in joints if j.command]
    if not groups:
        return "-"          # lo lanzó agmen run, y no hay ganancias que pasarle
    from .joints import GAINS_MAX, format_gains

    text = format_gains([(j.command, len(j.names), j.kp, j.kd) for j in groups])
    if len(text) > GAINS_MAX:
        size, worst = max((len(format_gains([(j.command, len(j.names), j.kp, j.kd)])), j.name) for j in groups)
        raise ConfigError(f"las ganancias (kp y kd) de los [[joints]] no caben en la variable de entorno {GAINS_ENV}, con "
                          f"la que agmen run se las pasa a cada nodo{note}: ocupan {len(text)} caracteres y caben "
                          f"{GAINS_MAX} (el tope de Windows). El grupo que más ocupa es '{worst}' ({size}). Usa un solo "
                          f"número (ej. kp = 20.0) donde todas las articulaciones de un grupo lleven la misma ganancia, o "
                          f"quita kp y kd de un grupo y dale esas ganancias a su driver")
    return text


def inherit_joint_names(muxes: list[MuxConfig],
                        joints: list[JointsConfig]) -> tuple[list[InheritedNames], dict[str, _Carry], list[str]]:
    """El [[mux]] hereda la lista de [[joints]] (RFC 0013 D6 = d). Un topic lleva la lista L si es state o command
    de un [[joints]] con names = L, o si es una entrada (topic) de un [[mux]] cuya salida lleva L. Es transitivo (la
    entrada de un mux puede ser la salida de otro): se repite hasta que nada cambia. require_names se hereda del
    command. Solo los [[mux]] y [[joints]] que se pasan (los del perfil activo).

    Devuelve (las entradas heredadas, lo que lleva cada topic, los avisos). ConfigError si un topic heredaría dos
    listas distintas, o si una entrada por dirección (sin hub) tendría que cumplir require_names."""
    from . import hubproto as hp

    carries: dict[str, _Carry] = {}
    states = {j.state: j.name for j in joints if j.state}   # topic → su [[joints]] (lleva JointState)
    for j in joints:
        if j.state:
            carries[j.state] = _Carry(j.names, j.name, False, f"el state del [[joints]] '{j.name}'",
                                      _JOINT_KIND["state"])
        if j.command:
            carries[j.command] = _Carry(j.names, j.name, j.require_names, f"el command del [[joints]] '{j.name}'",
                                        _JOINT_KIND["command"])
    inherited: dict[str, InheritedNames] = {}
    changed = True
    while changed:
        changed = False
        for m in muxes:
            out = carries.get(m.output)
            if out is None:
                continue
            for name, listen, _ in m.inputs:
                if not hp.is_topic(listen):
                    continue
                origin = f"la entrada '{name}' del [[mux]] '{m.name}' (que escribe en '{m.output}')"
                if out.require and states.get(listen) == out.group and m.output not in states:
                    # El state lleva JointState y el mux reenvía comandos; y esa entrada se quedaría sin
                    # require_names (el state no lo lleva): el comando se podría mandar sin lista por ahí. (Sin
                    # require_names no se rechaza: test_run.TestMuxHeredaLista.test_la_misma_lista_no_es_choque lo
                    # acepta.)
                    raise ConfigError(
                        f"[[mux]] '{m.name}': la entrada '{name}' escucha '{listen}', que es el state del [[joints]] "
                        f"'{out.group}' (JointState), y la salida '{m.output}' lleva los comandos de ese grupo "
                        f"({out.origin}): el mux reenvía comandos, no estados. Usa otro topic para esa entrada, "
                        f"ej. topic = \"/cmd/politica\"")
                have = carries.get(listen)
                if have is None:
                    carries[listen] = _Carry(out.names, out.group, out.require, origin, out.kind)
                    inherited[listen] = InheritedNames(listen, out.group, out.names, out.require, m.name, name)
                    changed = True
                elif have.names != out.names:
                    raise ConfigError(
                        f"'{listen}' llevaría dos listas de nombres distintas: como {origin} lleva la del [[joints]] "
                        f"'{out.group}' ({_short_names(out.names)}), y como {have.origin} lleva la del [[joints]] "
                        f"'{have.group}' ({_short_names(have.names)}). El hub compara cada topic contra una sola "
                        f"lista: usa otro topic para la entrada '{name}' del [[mux]] '{m.name}'")
                elif out.require and not have.require and listen in inherited:
                    have.require = inherited[listen].require = True   # la misma lista, por otro camino que la exige
                    changed = True
    warnings: list[str] = []
    for m in muxes:
        out = carries.get(m.output)
        if out is None:
            continue
        for name, listen, _ in m.inputs:
            if hp.is_topic(listen):
                continue
            if out.require:
                raise ConfigError(
                    f"[[mux]] '{m.name}': la entrada '{name}' escucha en una dirección ({listen}), sin hub, y la "
                    f"salida '{m.output}' lleva la lista del [[joints]] '{out.group}', que tiene require_names = "
                    f"true: se exige la lista a quien publique el comando, y en una dirección nadie puede revisarla. "
                    f"Usa un topic en esa entrada (topic = \"/...\" en lugar de listen), o quita require_names del "
                    f"[[joints]] '{out.group}'")
            warnings.append(
                f"[[mux]] '{m.name}': la entrada '{name}' escucha en una dirección ({listen}), sin hub, y la salida "
                f"'{m.output}' lleva la lista del [[joints]] '{out.group}': quien mande a esa entrada no declara su "
                f"lista y nadie revisa que use el orden de robot.toml. Para que se revise, usa un topic en esa "
                f"entrada (topic = \"/...\" en lugar de listen)")
    return list(inherited.values()), carries, warnings


def old_hub_text(version: str, subject: str, fix: str) -> str | None:
    """El aviso de un hub anterior a hp.NAMES_SINCE (RFC 0013 D6 = d: un hub anterior ignora `names` y no compara),
    o None si no hay que darlo. `subject` dice de quién es la versión, con el verbo ("el agmen hub que ya corre en
    127.0.0.1:7390 es", "robot (192.168.1.20:7391) tiene"); `fix`, qué hacer. Mientras la versión propia sea
    anterior a hp.NAMES_SINCE no se avisa nada: no hay forma de distinguir un hub viejo de uno como este."""
    from . import _version
    from . import hubproto as hp

    if not hp.version_at_least(_version.__version__, hp.NAMES_SINCE) or hp.version_at_least(version, hp.NAMES_SINCE):
        return None
    # Siempre limpia (sin caracteres de control) y acotada: la versión llega de la red o de otro proceso.
    shown = f"Agmen {_clip(str(version).strip())}" if hp.version_key(version) is not None else \
        f"una versión de Agmen que no se entiende ({_clip(version) or 'vacía'})"
    return (f"{subject} {shown}, anterior a {hp.NAMES_SINCE}: ese agmen hub no compara los nombres de las "
            f"articulaciones (names=), así que ahí no se revisa que los nodos usen el orden de [[joints]] de "
            f"robot.toml (una lista con el orden cambiado entra sin aviso y require_names no se exige). {fix}")


def joint_names_table(config: RobotConfig) -> dict[str, tuple[str, ...]]:
    """{topic: lista de nombres} de los topics que llevan lista en el perfil activo (RFC 0013 D6 = d): el state y el
    command de cada [[joints]] y las entradas de [[mux]] que la heredan. Lo que publica agmen run por su cuenta (los
    mandos del panel, --play) la declara al hub en esos topics, como un nodo. Vacía sin [[joints]]."""
    table: dict[str, tuple[str, ...]] = {}
    for j in config.joints:
        for key in _JOINT_KIND:
            if getattr(j, key):
                table[getattr(j, key)] = j.names
    for e in config.inherited:
        table.setdefault(e.topic, e.names)
    return table


def _clip(text, limit: int = 40) -> str:
    text = "".join(c if c.isprintable() else "?" for c in str(text))
    return text if len(text) <= limit else text[:limit - 1] + "…"


def joints_lines(config: RobotConfig) -> list[str]:
    """Una línea por [[joints]] del perfil activo, para el arranque de agmen run (un comando, una pantalla); y al
    final, si hay marcos, una que los resume, y otra por cada uno que tomó algo del modelo (frames_config)."""
    def gains(key: str, values: tuple[float, ...] | None) -> str:
        if values is None:
            return ""
        if all(v == values[0] for v in values):
            return f"{key} {values[0]:g}"
        return f"{key} por articulación ({min(values):g} a {max(values):g})"

    out = []
    for j in config.joints:
        shown = ", ".join(j.names) if len(j.names) <= 4 else f"{', '.join(j.names[:2])} … {j.names[-1]}"
        parts = [f"articulaciones '{j.name}': {len(j.names)} ({shown})"]
        if j.state:
            parts.append(f"estado {j.state}")
        if j.command:
            parts.append(f"comando {j.command}")
        g = ", ".join(x for x in (gains("kp", j.kp), gains("kd", j.kd)) if x)
        if j.command:
            parts.append(g or "sin kp ni kd (se usan las del driver)")
        elif g:
            parts.append(g)
        if j.require_names:
            parts.append("require_names")
        via = [e for e in config.inherited if e.group == j.name]
        if via:   # RFC 0013 D6 = d: el [[mux]] hereda la lista
            parts.append("la lista vale también en " + ", ".join(
                f"la entrada '{e.input}' del mux '{e.mux}' ({e.topic})" for e in via))
        out.append(" · ".join(parts))
    if config.frames:
        from .frames_config import frames_line, taken_lines

        out += [frames_line(config.frames), *taken_lines(config.frames)]
    return out


# Lo que ningún robot.toml necesita y que Python no aguanta: un entero de miles de cifras (no se puede ni escribir en un
# error) y miles de listas o tablas una dentro de otra (recursión).
INT_DIGITS_MAX = 4000
LEVELS_MAX = 64
_LONG_NUMBER = re.compile(r"[0-9A-Fa-f_]{3000,}")


def _read_toml(path: Path) -> tuple[str, dict]:
    """(el texto, las tablas) de un robot.toml. ConfigError si no se puede leer, no es UTF-8 o no es TOML."""
    try:
        raw = path.read_bytes()
    except OSError as e:
        raise ConfigError(f"no se puede leer {path}: {e.strerror or e}") from None
    how = ("Vuelve a guardarlo en UTF-8: en el Bloc de notas, Archivo > Guardar como… > Codificación: UTF-8; en VS "
           "Code, el botón de la codificación (abajo a la derecha) > Guardar con codificación > UTF-8")
    if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
        raise ConfigError(f"{path.name} está guardado en UTF-16 (\"Unicode\" en Windows), y un robot.toml va en UTF-8. "
                          f"{how}")
    try:
        text = raw.decode("utf-8-sig")       # con o sin BOM (el Bloc de notas lo pone en "UTF-8 con BOM")
    except UnicodeDecodeError as e:
        raw = e.object                       # (utf-8-sig cuenta desde después del BOM)
        line = raw.count(b"\n", 0, e.start) + 1
        char = raw[e.start:e.start + 1].decode("cp1252", "replace")
        seems = f", que en ANSI es '{char}'" if char.isprintable() and char != "\ufffd" else ""
        raise ConfigError(f"{path.name}:{line}: el archivo no está guardado en UTF-8 (el byte 0x{raw[e.start]:02X}{seems}; "
                          f"suele pasar con acentos en Windows). {how}") from None
    text = text.replace("\r\n", "\n").replace("\r", "\n")

    def huge(key: str = "") -> ConfigError:
        found = _LONG_NUMBER.findall(text)   # con uno solo se sabe cuál es, y su línea
        line = text.count("\n", 0, text.index(found[0])) + 1 if len(found) == 1 else 0
        return ConfigError(f"{path.name}{f':{line}' if line else ''}: {f'{_clip(key)!r} trae' if key else 'hay'} un entero "
                           f"de más de {INT_DIGITS_MAX} cifras. Ningún valor de robot.toml es tan grande: corrígelo")

    levels = (f"{path.name}: {{}}hay más de {LEVELS_MAX} listas o tablas una dentro de otra. Ningún valor de robot.toml las "
              f"necesita: quita las que sobran")
    try:
        data = tomllib.loads(text)
    except tomllib.TOMLDecodeError as e:
        raise ConfigError(f"{path.name} no es TOML válido: {e}") from None
    except RecursionError:
        raise ConfigError(levels.format("")) from None
    except ValueError as e:                  # Python no lee un entero decimal de más de 4300 cifras
        raise (huge() if _LONG_NUMBER.search(text) else ConfigError(f"{path.name} no es TOML válido: {e}")) from None
    limit = 10 ** INT_DIGITS_MAX
    pending = [("", data, 0)]                # sin recursión
    while pending:
        key, value, level = pending.pop()
        if isinstance(value, int) and not -limit < value < limit:
            raise huge(key)
        if isinstance(value, (dict, list)):
            if level > LEVELS_MAX:
                raise ConfigError(levels.format(f"en {_clip(key)!r} "))
            pending += ([(k, v, level + 1) for k, v in value.items()] if isinstance(value, dict)
                        else [(key, v, level + 1) for v in value])
    return text, data


def error_in(archivo, e: Exception) -> str:
    """"error en ARCHIVO…: qué pasó": muchos errores ya empiezan con el nombre del archivo y su línea, y no se repite."""
    text, name = str(e), Path(archivo).name
    if text.startswith(f"{name}:"):          # "robot.toml:41: …"
        return f"error en {archivo}{text[len(name):]}"
    if text.startswith(f"{name} "):          # "robot.toml no declara…"
        text = text[len(name) + 1:]
    return f"error en {archivo}: {text}"


def load_config(path: str | Path, profile: str | None = None, *, need_nodes: bool = True) -> RobotConfig:
    """Lee robot.toml y lo resuelve para un perfil (RFC 0011): nodes, muxes y
    topics traen solo lo que corre en él. Sin `profile`, usa [robot] profile o
    "real". `need_nodes`: sin ningún [[node]] es un error (no, si solo se quiere el árbol de marcos)."""
    path = Path(path).resolve()
    if not path.exists():
        raise ConfigError(f"no existe el archivo {path}")
    text, data = _read_toml(path)
    _check_keys(data, {"robot", "node", "mux", "topic", "hub", "web", "clock", "record", "profile", "machine",
                       "joints", "frame"}, path.name)
    robot = data.get("robot", {})
    _check_keys(robot, {"name", "before", "profile", "model"}, "[robot]")
    if not isinstance(robot.get("name", ""), str):
        raise ConfigError(f"[robot] name es el nombre del robot, un texto, ej. name = \"mi_robot\"; llegó "
                          f"{_show(robot['name'])}")
    if not isinstance(robot.get("before", []), list):
        raise ConfigError(f"[robot] before es una lista de comandos que corren antes de los nodos, ej. before = "
                          f"[\"cmake --build build\"]; llegó {_show(robot['before'])}")
    base_dir = path.parent
    machines = _parse_machines(data)

    nodes: list[NodeConfig] = []
    raw_nodes = data.get("node", [])
    if not isinstance(raw_nodes, list) or need_nodes and not raw_nodes:
        raise ConfigError(f"{path.name} no declara ningún nodo. Agrega al menos uno:\n\n"
                          "  [[node]]\n  name = \"motor\"\n  cmd = \"./build/bin/motor\"")
    declared: dict[str, list[tuple[str, tuple[str, ...]]]] = {}
    mentions: list[tuple[str, str, tuple[str, ...]]] = []   # (dónde, nombre, perfiles): para los avisos
    for i, raw in enumerate(raw_nodes, start=1):
        where = f"[[node]] #{i}"
        _check_keys(raw, {"name", "cmd", "restart", "autostart", "cwd", "env", "profile", "machine"}, where)
        name = raw.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ConfigError(f"{where}: falta 'name' (el nombre del nodo)")
        where = f"[[node]] '{name}'"
        profiles = _parse_profiles(raw, where)
        _claim(declared, name, "nodo", profiles)
        mentions.append((where, name, profiles))
        if "cmd" not in raw:
            raise ConfigError(f"{where}: falta 'cmd' (el comando que arranca el nodo)")
        restart = raw.get("restart", "never")
        if restart not in RESTART_POLICIES:
            raise ConfigError(f"{where}: restart = '{restart}' no es válido. Usa: {', '.join(RESTART_POLICIES)}")
        env = raw.get("env", {})
        if not isinstance(env, dict):
            raise ConfigError(f"{where}: 'env' debe ser una tabla, ej. env = {{ NIVEL = \"3\" }}")
        if not isinstance(raw.get("cwd", ""), str) or "\0" in raw.get("cwd", ""):
            raise ConfigError(f"{where}: cwd es la carpeta donde corre, un texto relativo a {path.name}, ej. cwd = "
                              f"\"nodos\"; llegó {_show(raw['cwd'])}")
        nodes.append(NodeConfig(
            name=name,
            cmd=_parse_cmd(raw["cmd"], where),
            restart=restart,
            autostart=bool(raw.get("autostart", True)),
            cwd=(base_dir / raw["cwd"]).resolve() if "cwd" in raw else None,
            env={str(k): str(v) for k, v in env.items()},
            profiles=profiles,
            machine=_parse_machine(raw, where, machines),
            raw=copy.deepcopy(raw),
        ))

    hub_raw = data.get("hub", {})
    _check_keys(hub_raw, {"enabled"}, "[hub]")
    hub_enabled = bool(hub_raw.get("enabled", True))

    # [[mux]]: prioridad de comandos. Cada mux es un nodo más (python -m agmen mux).
    raw_muxes = data.get("mux", [])
    if not isinstance(raw_muxes, list):
        raise ConfigError("'mux' se declara como [[mux]] (puede haber varios)")
    muxes: list[NodeConfig] = []
    mux_configs: list[MuxConfig] = []
    mux_nodes: list[tuple[MuxConfig, NodeConfig]] = []   # cada [[mux]] con su nodo (para --names, más abajo)
    for i, raw in enumerate(raw_muxes, start=1):
        where = f"[[mux]] #{i}"
        _check_keys(raw, {"name", "output", "hold_ms", "input", "profile", "machine"}, where)
        name = raw.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ConfigError(f"{where}: falta 'name', ej. name = \"ruedas\"")
        where = f"[[mux]] '{name}'"
        profiles = _parse_profiles(raw, where)
        _claim(declared, name, "mux", profiles)
        mentions.append((where, name, profiles))
        machine = _parse_machine(raw, where, machines)
        if "output" not in raw:
            raise ConfigError(f"{where}: falta 'output' (a dónde reenviar), ej. output = \"127.0.0.1:7500\"")
        if not isinstance(raw["output"], str):
            raise ConfigError(f"{where}: output es a dónde reenviar, un topic (\"/cmd\") o una dirección "
                              f"(\"127.0.0.1:7500\"); llegó {_show(raw['output'])}")
        hold_ms = raw.get("hold_ms", 300)
        if not isinstance(hold_ms, (int, float)) or hold_ms <= 0 or (isinstance(hold_ms, int) and hold_ms > 1e300):
            raise ConfigError(f"{where}: hold_ms debe ser un número de milisegundos mayor que 0")
        inputs = raw.get("input", [])
        if not isinstance(inputs, list) or not inputs:
            raise ConfigError(f"{where}: no tiene entradas. Agrega al menos una:\n\n"
                              "  [[mux.input]]\n  name = \"teleop\"\n  listen = \"127.0.0.1:7510\"\n"
                              "  priority = 10")
        args = ["--out", str(raw["output"]), "--hold-ms", str(hold_ms)]
        names, prios, listens = set(), set(), {str(raw["output"])}
        mux_inputs: list[tuple[str, str, int]] = []
        for inp in inputs:
            _check_keys(inp, {"name", "listen", "topic", "priority"}, f"{where} [[mux.input]]")
            if ("listen" in inp) == ("topic" in inp):
                raise ConfigError(f"{where}: cada entrada lleva 'topic' (ej. \"/cmd/teleop\") o 'listen' "
                                  f"(una dirección, ej. \"127.0.0.1:7510\"), una de las dos")
            if "topic" in inp:
                inp = {**inp, "listen": inp["topic"]}
            for key in ("name", "listen", "priority"):
                if key not in inp:
                    raise ConfigError(f"{where}: a una entrada le falta '{key}'")
            if not isinstance(inp["name"], (str, int)):
                raise ConfigError(f"{where}: el name de una entrada es un texto, ej. name = \"teleop\"; llegó "
                                  f"{_show(inp['name'])}")
            if not isinstance(inp["listen"], str):
                key = "topic" if "topic" in inp else "listen"
                raise ConfigError(f"{where}: el {key} de la entrada '{inp['name']}' es un texto, ej. "
                                  + ("topic = \"/cmd/teleop\"" if key == "topic" else "listen = \"127.0.0.1:7510\"")
                                  + f"; llegó {_show(inp['listen'])}")
            if not isinstance(inp["priority"], int):
                raise ConfigError(f"{where}: priority debe ser un entero (más alto = manda más)")
            if inp["name"] in names:
                raise ConfigError(f"{where}: hay dos entradas llamadas '{inp['name']}'")
            if inp["priority"] in prios:
                raise ConfigError(f"{where}: dos entradas con priority = {inp['priority']}: "
                                  f"así no se sabe quién manda")
            if inp["listen"] in listens:
                raise ConfigError(f"{where}: {inp['listen']} se usa dos veces (entradas y salida "
                                  f"deben ser puertos distintos)")
            names.add(inp["name"])
            prios.add(inp["priority"])
            listens.add(inp["listen"])
            args += ["--in", f"{inp['name']}={inp['listen']}@{inp['priority']}"]
            mux_inputs.append((str(inp["name"]), str(inp["listen"]), int(inp["priority"])))
        mux_configs.append(MuxConfig(name, str(raw["output"]), mux_inputs, float(hold_ms), profiles, machine))
        if hub_enabled:   # quién manda, en /mux/<nombre> (RFC 0012): necesita el hub, como todo topic
            from .mux import state_topic

            args += ["--name", name, "--state", state_topic(name)]
        muxes.append(NodeConfig(
            name=name,
            cmd=[sys.executable, "-m", "agmen", "mux", *args],
            restart="always",
            env={"PYTHONPATH": os.pathsep.join(
                [str(Path(__file__).resolve().parent.parent), *filter(None, [os.environ.get("PYTHONPATH")])])},
            profiles=profiles,
            machine=machine,
            raw=copy.deepcopy(raw),
        ))
        mux_nodes.append((mux_configs[-1], muxes[-1]))
    nodes = muxes + nodes   # los mux arrancan primero: ya escuchan cuando llegan comandos

    # [[topic]]: los topics que esperas (RFC 0004, D3).
    from . import hubproto as hp
    raw_topics = data.get("topic", [])
    if not isinstance(raw_topics, list):
        raise ConfigError("'topic' se declara como [[topic]] (uno por topic)")
    topics: list[TopicConfig] = []
    places = None   # en qué línea está cada tabla: solo si el archivo habla de marcos (RFC 0013 §3.6)
    for i, raw in enumerate(raw_topics, start=1):
        where = f"[[topic]] #{i}"
        _check_keys(raw, {"name", "type", "required", "max_gap_ms", "profile", "frame"}, where)
        if "name" not in raw:
            raise ConfigError(f"{where}: falta 'name', ej. name = \"/imu\"")
        gap = raw.get("max_gap_ms")
        if gap is not None and (isinstance(gap, bool) or not isinstance(gap, (int, float)) or not 1 <= gap <= 3_600_000):
            raise ConfigError(f"[[topic]] '{raw['name']}': max_gap_ms son los milisegundos que puede pasar sin "
                              f"llegar (ej. max_gap_ms = 200), entre 1 y 3600000")
        try:
            hp.check_topic(str(raw["name"]))
        except hp.ProtocolError as e:
            raise ConfigError(f"{where}: {e}") from None
        profiles = _parse_profiles(raw, f"[[topic]] '{raw['name']}'")
        mentions.append((f"[[topic]] '{raw['name']}'", str(raw["name"]), profiles))
        for t in topics:
            shared = _shared(profiles, t.profiles) if t.name == raw["name"] else None
            if shared is None:
                continue
            if not profiles and not t.profiles:
                raise ConfigError(f"el topic '{raw['name']}' está declarado dos veces")
            raise ConfigError(f"el topic '{raw['name']}' está declarado dos veces y los dos se esperan {shared} "
                              f"(uno: {_fmt_profiles(t.profiles)}; el otro: {_fmt_profiles(profiles)}). "
                              f"Deja uno, o ponles perfiles que no se repitan")
        frame = ""
        if "frame" in raw:
            from .frames_config import Places, topic_frame

            places = places or Places(path.name, text, data, str(path))
            frame = topic_frame(raw, i - 1, places)
        topics.append(TopicConfig(raw["name"], str(raw.get("type", "")), bool(raw.get("required", False)),
                                  float(gap) if gap is not None else None, profiles, frame))

    _check_reserved([*((f"[[topic]] '{t.name}'", t.name, t.type) for t in topics),
                     *((f"[[mux]] '{m.name}'", x, "comandos") for m in mux_configs
                       for x in (m.output, *(i[1] for i in m.inputs)))])

    # [[joints]]: los nombres y el orden de las articulaciones (RFC 0013 §3.4), de todos los perfiles.
    joints_all = _parse_joints(data, topics)   # el estado de un [[mux]] (/mux/…) ya es de Agmen: builtin_type
    for j in joints_all:
        mentions.append((f"[[joints]] '{j.name}'", j.name, j.profiles))

    # [[frame]]: los marcos (RFC 0013 §3.6), de todos los perfiles. El árbol se revisa abajo, con el perfil activo.
    frames_all: list[FrameConfig] = []
    if "frame" in data:
        from .frames_config import Places, parse_frames

        places = places or Places(path.name, text, data, str(path))
        frames_all = parse_frames(data, places)
        mentions += [(f"[[frame]] '{f.name}'", f.name, f.profiles) for f in frames_all]

    # Perfiles conocidos y el activo (RFC 0011 §3.2).
    raw_tables = data.get("profile", {})
    if not isinstance(raw_tables, dict) or not all(isinstance(v, dict) for v in raw_tables.values()):
        raise ConfigError("los perfiles se declaran como tablas, ej.\n\n  [profile.sim]\n  local = true")
    for x, table in raw_tables.items():
        _check_profile_name(x, f"[profile.{x}]")
        _check_keys(table, {"clock", "web", "record", "local"}, f"[profile.{x}]")
        if "local" in table and not isinstance(table["local"], bool):
            raise ConfigError(f"[profile.{x}] local: true o false (true = todo corre en esta computadora)")
    named = ({p for n in nodes for p in n.profiles} | {p for t in topics for p in t.profiles}
             | {p for j in joints_all for p in j.profiles} | {p for f in frames_all for p in f.profiles}
             | set(raw_tables))
    who_names = _profile_tables(bool(joints_all), bool(frames_all))
    known = PROFILES + tuple(sorted(named - set(PROFILES)))

    def check_known(name: str, source_of: str) -> None:
        if name not in known:
            hint = difflib.get_close_matches(name, known, n=1)
            extra = (f" ¿Quisiste decir '{hint[0]}'?" if hint
                     else f" Perfiles conocidos: {', '.join(known)}.")
            raise ConfigError(f"{source_of}{extra} Un perfil existe si "
                              f"algún {who_names} lo nombra en su profile, o si tiene su tabla "
                              f"[profile.{name}]")

    # [robot] profile se revisa siempre, aunque --profile o --sim lo reemplacen.
    default = robot.get("profile", "real")
    _check_profile_name(default, "[robot] profile")
    check_known(default, f"[robot] profile = '{default}': ese perfil no existe en {path.name}.")
    if profile is None:
        profile = default
    else:
        check_known(profile, f"el perfil '{profile}' no existe en {path.name}.")

    # Las tablas [profile.X] se revisan todas (un error de dedo en 'sim' no espera
    # a que corras --sim); la del perfil activo reemplaza a las de arriba.
    for x, table in raw_tables.items():
        if x != profile:
            run_x = [n for n in nodes if _runs_in(n.profiles, x)]
            if "clock" in table:
                _parse_clock(table["clock"], run_x, f"[profile.{x}.clock]",
                             [n for n in nodes if not _runs_in(n.profiles, x)], x)
            if "web" in table:
                _parse_web(table["web"], base_dir, f"[profile.{x}.web]")
            if "record" in table:
                _parse_record(table["record"], f"[profile.{x}.record]")
    active = raw_tables.get(profile, {})
    skipped_nodes = [n for n in nodes if not _runs_in(n.profiles, profile)]
    nodes = [n for n in nodes if _runs_in(n.profiles, profile)]
    mux_all = mux_configs
    mux_configs = [m for m in mux_configs if _runs_in(m.profiles, profile)]
    frames: list[FrameConfig] = []
    frame_warnings: list[str] = []
    frame_detail = None
    if places is not None or "model" in robot:
        # Hay [[frame]], algún [[topic]] con frame o un modelo del robot: el árbol, antes de arrancar (regla 1).
        from .frames_config import Places, check_frames, read_model

        places = places or Places(path.name, text, data, str(path))
        model, source = read_model(robot["model"], base_dir, places) if "model" in robot else ((), None)
        frames, frame_warnings, frame_detail = check_frames(frames_all, profile, known, joints_all, topics, places, model,
                                                            source)
    elsewhere: dict[tuple[str, str], tuple[str, ...]] = {}
    for table, those in (("topic", [t for t in topics if t.frame]), ("frame", frames_all), ("joints", joints_all)):
        for x in those:
            if not _runs_in(x.profiles, profile):
                elsewhere[table, x.name] = (*elsewhere.get((table, x.name), ()), *x.profiles)
    topics = [t for t in topics if _runs_in(t.profiles, profile)]
    joints = [j for j in joints_all if _runs_in(j.profiles, profile)]
    # El [[mux]] hereda la lista de [[joints]] (RFC 0013 D6 = d), con los del perfil activo. El mux la declara al
    # hub (--names) en su salida y en sus entradas que son topics.
    inherited, carries, mux_warnings = inherit_joint_names(mux_configs, joints)
    for mc, node in mux_nodes:
        if any(mc is x for x in mux_configs) and mc.output in carries:
            node.cmd += ["--names", hp.format_joint_names(carries[mc.output].names)]

    top_web = web = _parse_web(data.get("web", {}), base_dir)   # con [profile.X] web no se usa, pero se revisa
    if "web" in active:
        web = _parse_web(active["web"], base_dir, f"[profile.{profile}.web]")
    # El panel contra [[joints]], en cada perfil (como las tablas [profile.X]: un choque en 'sim' no espera
    # a que corras --sim). Primero el activo.
    for x in (profile, *(k for k in known if k != profile)):
        table_x = raw_tables.get(x, {})
        own = "web" in table_x
        web_x = web if x == profile else (_parse_web(table_x["web"], base_dir, f"[profile.{x}.web]") if own
                                          else top_web)
        note = "" if x == profile else f" (en el perfil '{x}', que se revisa aunque ahora uses '{profile}')"
        _check_reserved(_web_uses(web_x, f"profile.{x}.web" if own else "web"), note)
        joints_x = [j for j in joints_all if _runs_in(j.profiles, x)]
        gains_x = joint_gains_text(joints_x, note)
        if x == profile:
            carries_x = carries
        else:
            try:   # (un choque de listas en otro perfil se dice al usar ese perfil, no aquí)
                _, carries_x, _ = inherit_joint_names([m for m in mux_all if _runs_in(m.profiles, x)], joints_x)
            except ConfigError:
                carries_x = None
        if places is not None:   # el topic de un marco, contra lo que mandan el panel y los [[mux]]
            from .frames_config import check_sources, frames_of

            check_sources(frames_of(frames_all, x), _web_uses(web_x, f"profile.{x}.web" if own else "web"),
                          carries_x or {}, note)
        joints_web_x = _check_joints_web(joints_x, web_x, f"profile.{x}.web" if own else "web", note, carries_x)
        if x == profile:   # los avisos, del perfil que corre (los errores, de todos)
            joints_web_warnings = joints_web_x
            for n in nodes:
                n.joint_gains = gains_x

    top_clock = data.get("clock", {})
    if "clock" in active:
        _parse_clock(top_clock, nodes + skipped_nodes)   # no se usa en este perfil, pero se revisa
        clock = _parse_clock(active["clock"], nodes, f"[profile.{profile}.clock]", skipped_nodes, profile)
    elif profile == "sim" and not (isinstance(top_clock, dict) and top_clock.get("mode") == "sim"):
        _parse_clock(top_clock, nodes + skipped_nodes)
        clock = ClockConfig(mode="sim")   # el perfil sim usa el reloj de simulación sin que lo escribas
    else:
        clock = _parse_clock(top_clock, nodes, "[clock]", skipped_nodes, profile)
    for n in nodes:
        n.env.update(clock.env())   # todos con el mismo reloj: nadie lo olvida

    gains_warnings = [f"[[node]] '{n.name}': env trae {GAINS_ENV}, y no se usa: esa variable es interna, la pone agmen "
                      f"run con las ganancias de [[joints]]. Quítala de env y declara kp y kd en [[joints]]"
                      for n in nodes if any(_is_gains_env(k) for k in n.env)]

    before = [_parse_cmd(c, "[robot] before") for c in robot.get("before", [])]
    if "record" in active:
        if "record" in data:
            _parse_record(data["record"])   # no se usa en este perfil, pero se revisa
        record = _parse_record(active["record"], f"[profile.{profile}.record]")
    else:
        record = _parse_record(data["record"]) if "record" in data else None
    return RobotConfig(name=robot.get("name", path.stem), base_dir=base_dir,
                       nodes=nodes, web=web, before=before, topics=topics,
                       hub=hub_enabled, clock=clock, record=record, path=path,
                       muxes=mux_configs, profile=profile, profiles=known,
                       skipped=[(n.name, n.profiles) for n in skipped_nodes],
                       local=bool(active.get("local", False)), machines=machines,
                       warnings=_typo_warnings(mentions, raw_tables, who_names) + mux_warnings
                       + joints_web_warnings + gains_warnings + frame_warnings, joints=joints,
                       inherited=inherited, frames=frames, frame_detail=frame_detail, elsewhere=elsewhere)


def _parse_web(web_raw, base_dir: Path, where: str = "[web]") -> WebConfig:
    if not isinstance(web_raw, dict):
        raise ConfigError(f"{where} es una tabla, ej.\n\n  {where}\n  http = \"127.0.0.1:8080\"")
    sub = where[:-1]   # "[web" → "[web.teleop]"
    _check_keys(web_raw, {"enabled", "http", "listen", "open_browser", "teleop", "token", "allow_origins", "command"},
                where)
    token = web_raw.get("token")
    if token is not None and (not isinstance(token, str) or len(token) < 8):
        raise ConfigError(f"{where} token: debe ser un texto de al menos 8 caracteres (o quítalo y se genera uno solo)")
    for key, example in (("http", "127.0.0.1:8080"), ("listen", "127.0.0.1:7400")):
        if not isinstance(web_raw.get(key, ""), str):
            raise ConfigError(f"{where} {key} es una dirección, un texto con su puerto, ej. {key} = \"{example}\"; llegó "
                              f"{_show(web_raw[key])}")
    origins = web_raw.get("allow_origins", [])
    if not isinstance(origins, list) or not all(isinstance(o, str) for o in origins):
        raise ConfigError(f'{where} allow_origins: una lista de textos, ej. ["https://mi-visor.local"]')
    teleop = None
    if "teleop" in web_raw:
        t = web_raw["teleop"]
        _check_keys(t, {"target", "type", "max_speed"}, f"{sub}.teleop]")
        if "target" not in t:
            raise ConfigError(f"{sub}.teleop]: falta 'target', ej. target = \"/cmd/teleop\"")
        if t.get("type", "MotorCommand") != "MotorCommand":
            raise ConfigError(f"{sub}.teleop] maneja con W A S D y manda MotorCommand. Para otro tipo usa "
                              "[[web.command]]: botones y deslizadores de cualquier tipo de tu .agmen (RFC 0012)")
        if not isinstance(t["target"], str):
            raise ConfigError(f"{sub}.teleop]: target es a dónde manda, un topic (\"/cmd/teleop\") o una dirección "
                              f"(\"127.0.0.1:7500\"); llegó {_show(t['target'])}")
        try:
            max_speed = float(t.get("max_speed", 1.0))
        except (TypeError, ValueError, OverflowError):
            raise ConfigError(f"{sub}.teleop]: max_speed es un número, ej. max_speed = 1.0; llegó "
                              f"{_show(t['max_speed'])}") from None
        teleop = TeleopConfig(target=t["target"], max_speed=max_speed)
    commands = []
    raw_commands = web_raw.get("command", [])
    if not isinstance(raw_commands, list):
        raise ConfigError(f"los mandos del panel se declaran como [{sub}.command]] (uno por tarjeta)")
    from .panel.command import CommandError, parse_command

    for k, raw in enumerate(raw_commands):
        try:
            commands.append(parse_command(raw, k, base_dir))
        except CommandError as e:
            raise ConfigError(str(e) if where == "[web]" else f"{where}: {e}") from None
        except (OSError, ValueError) as e:   # messages con una ruta que el sistema no admite (ValueError: con \0)
            why = getattr(e, "strerror", None) or e
            raise ConfigError(f"[{sub}.command]] #{k + 1}: no se puede leer messages: {why}. Es la ruta de un "
                              f".agmen, relativa a robot.toml") from None
    names_seen = [c.name for c in commands]
    dup = next((n for n in names_seen if names_seen.count(n) > 1), None)
    if dup:
        raise ConfigError(f"hay dos [{sub}.command]] llamados '{dup}': ponles name distintos (es el título de su tarjeta)")
    return WebConfig(
        enabled=bool(web_raw.get("enabled", True)),
        http=web_raw.get("http", "127.0.0.1:8080"),
        listen=web_raw.get("listen", "127.0.0.1:7400"),
        open_browser=bool(web_raw.get("open_browser", True)),
        teleop=teleop,
        token=token,
        allow_origins=origins,
        commands=commands,
    )


def _parse_record(raw, where: str = "[record]") -> RecordConfig:
    if not isinstance(raw, dict):
        raise ConfigError(f"{where} es una tabla, ej.\n\n  {where}\n  topics = [\"/camara\", \"/imu\"]")
    _check_keys(raw, {"topics", "dir", "split", "compress", "auto"}, where)
    topics = raw.get("topics", "*")
    if isinstance(topics, str):
        topics = [topics]
    if not isinstance(topics, list) or not all(isinstance(t, str) and (t == "*" or t.startswith("/")) for t in topics):
        raise ConfigError(f"{where} topics: una lista de topics (\"/camara\") o \"*\" para todos")
    compress = raw.get("compress")
    if compress not in (None, "zstd", "lz4"):
        raise ConfigError(f"{where} compress: \"zstd\" o \"lz4\" (o quítalo para no comprimir)")
    split = raw.get("split")
    if split is not None:
        from .record import parse_split

        try:
            parse_split(str(split))
        except ValueError as e:
            raise ConfigError(f"{where} split: {e}") from None
        except OverflowError:
            raise ConfigError(f"{where} split: {_show(split)} es demasiado grande. Usa un tamaño o un tiempo, ej. split = "
                              f"\"1GiB\" o split = \"10min\"") from None
    return RecordConfig(topics=topics or ["*"], dir=str(raw.get("dir", "grabaciones")),
                        split=str(split) if split is not None else None, compress=compress,
                        auto=bool(raw.get("auto", True)))


def _parse_clock(raw, nodes: list[NodeConfig], where: str = "[clock]",
                 skipped: list[NodeConfig] | tuple = (), profile: str = "") -> ClockConfig:
    """`nodes` son los que corren; `skipped`, los de otros perfiles (para decir
    por qué `source` no sirve en `profile`)."""
    if not isinstance(raw, dict):
        raise ConfigError(f"{where} es una tabla, ej.\n\n  {where}\n  mode = \"sim\"")
    _check_keys(raw, {"mode", "speed", "source", "paused"}, where)
    mode = raw.get("mode", "real")
    if mode not in ("real", "sim"):
        hint = (" (para reproducir una grabación no se toca robot.toml: con agmen run robot.toml --play "
                "archivo.mcap corren los nodos sin profile y los del perfil replay, con el reloj de la "
                "grabación)") if mode == "replay" else ""
        raise ConfigError(f"{where} mode = '{mode}' no es válido. Usa \"real\" o \"sim\"{hint}")
    speed = raw.get("speed", 1.0)
    if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not (0 < speed <= 1000):
        raise ConfigError(f"{where} speed debe ser un número mayor que 0 (0.5 = la mitad de rápido, 2.0 = el doble)")
    source = raw.get("source", "agmen")
    if not isinstance(source, str) or not source:
        raise ConfigError(f"{where} source: \"agmen\" o el nombre del nodo que simula")
    if mode == "real":
        extra = [k for k in ("speed", "source", "paused") if k in raw]
        if extra:
            raise ConfigError(f"{where} {', '.join(extra)} solo aplica con mode = \"sim\" "
                              f"(el tiempo real no se puede acelerar ni pausar)")
    if source != "agmen":
        names = [n.name for n in nodes]
        other = next((n for n in skipped if n.name == source), None)
        if source not in names and other is not None:
            first = other.profiles[0]
            raise ConfigError(f"{where} source = '{source}': el nodo '{source}' es {_of_profiles(other.profiles)} "
                              f"y no corre en '{profile}'. Pon ese reloj en su perfil, ej. [profile.{first}] "
                              f"clock = {{ mode = \"sim\", source = \"{source}\" }}")
        if source not in names:
            hint = difflib.get_close_matches(source, names, n=1)
            extra = f" ¿Quisiste decir '{hint[0]}'?" if hint else ""
            raise ConfigError(f"{where} source = '{source}': no hay un [[node]] con ese nombre.{extra} "
                              f"Usa \"agmen\" para que agmen run mande el tiempo, o el nombre de tu nodo simulador")
        if "speed" in raw or "paused" in raw:
            raise ConfigError(f"{where} speed y paused son para source = \"agmen\": con '{source}', "
                              f"el tiempo lo decide tu simulador")
    return ClockConfig(mode=mode, speed=float(speed), source=source, paused=bool(raw.get("paused", False)))


# La línea de comandos del agmen hub, como mucho (Windows admite 32767 caracteres en CreateProcess): las listas de
# [[joints]] van ahí (--names), y una que no cabe tiene que decirse antes de arrancar, no fallar al lanzar el hub.
HUB_CMD_MAX = 30000


def prepare_hub(config: RobotConfig, ping=None) -> tuple[RobotConfig, str]:
    """Agrega el nodo 'hub' al robot, salvo que ya haya un agmen hub vivo en
    esta máquina (entonces se reutiliza). Devuelve la config y qué se hizo. Los avisos (un hub anterior que no
    compara los nombres de [[joints]]) van al final de `warnings` de la config."""
    config, note, warnings = prepare_hub_apart(config, ping)
    if warnings:
        from dataclasses import replace
        config = replace(config, warnings=[*config.warnings, *warnings])
    return config, note


def prepare_hub_apart(config: RobotConfig, ping=None, machine: str | None = None) -> tuple[RobotConfig, str, list[str]]:
    """Como prepare_hub, pero los avisos van aparte (la config no los lleva): (config, qué se hizo, avisos).
    `machine`: el nombre de esta computadora cuando el aviso se lee en otra (agmen agent: llega a la laptop); así
    dice en cuál corre ese hub y dónde actualizar. Sin `machine`, habla de "esta computadora"."""
    if not config.hub:
        return config, "sin agmen hub ([hub] enabled = false): los topics no funcionarán", []
    if ping is None:
        from .hub import ping
    from .pubsub import hub_address
    alive = ping(hub_address())
    if alive is not None:
        # Ese hub no conoce este robot.toml: ni sus [[topic]] ni las listas de sus [[joints]] (no compara nombres).
        moved = any(f.topic for f in config.frames)
        what = " y ".join(x for x, on in (("[[topic]]", config.topics), ("[[joints]]", config.joints),
                                          ("[[frame]]", moved)) if on)
        note = f" (los {what} de este robot.toml no se revisan)" if what else ""
        # Y si además es anterior a hp.NAMES_SINCE, ni siquiera compara las listas que declaran los nodos (D6 = d).
        if machine is None:
            subject = f"el agmen hub que ya corre en {hub_address()} es"
            fix = ("Actualiza Agmen en esta computadora y detén ese agmen hub (o el agmen run que lo arrancó) para "
                   "que agmen run arranque uno al día")
        else:   # visto desde otra computadora: ahí el hub nuevo lo arranca agmen agent
            where = _clip(machine, 64)
            subject = f"el agmen hub de '{where}' que ya corre en {hub_address()} es"
            fix = (f"Actualiza Agmen en '{where}' y detén ese agmen hub (o el agmen run que lo arrancó) para que "
                   f"agmen agent arranque uno al día")
        old = old_hub_text(alive, subject, fix) if config.joints else None
        return config, f"usando el agmen hub {_clip(alive)} que ya corre en {hub_address()}{note}", \
            [old] if old is not None else []
    args = ["-m", "agmen", "hub", "--listen", hub_address(), "--robot", config.name]
    for t in config.topics:
        args += ["--expect", f"{t.name}={t.type}" if t.type else t.name]
        if t.required:
            args += ["--require", t.name]
    if config.topics:
        # Los topics de [[joints]] también están declarados (RFC 0013 §3.4), con su tipo. El hub compara el
        # NOMBRE del tipo, y es "JointState" o "JointCommand" para cualquier N. Solo si hay [[topic]]: sin
        # ellos el hub no revisa nombres (no avisa de los topics que no se declararon), y así sigue.
        for j in config.joints:
            for key, kind in _JOINT_KIND.items():
                if getattr(j, key):
                    args += ["--expect", f"{getattr(j, key)}={kind}"]
        # Los que mueven un [[frame]] (RFC 0013 §3.6) también: sin tipo, porque vale Odometry, Pose o Transform (y si
        # [[topic]] ya lo declara, con el suyo).
        named = {t.name for t in config.topics}
        for f in config.frames:
            if f.topic and f.topic not in named:
                args += ["--expect", f.topic]
    # Y qué marco mueve cada uno, haya o no [[topic]]: el hub revisa su tipo cuando alguien lo anuncia (§3.6).
    frame_topics = [f for f in config.frames if f.topic]
    for f in frame_topics:
        args += ["--frame-topic", f"{f.topic}={f.name}"]
    # D6 = d: la lista de cada [[joints]] para sus topics, SIEMPRE (haya o no [[topic]]): no es un --expect, así
    # que no enciende el aviso de "no declarado" de los demás topics. require_names, para su command.
    from . import hubproto as hp

    for j in config.joints:
        for key in _JOINT_KIND:
            if getattr(j, key):
                args += ["--names", f"{getattr(j, key)}={hp.format_joint_names(j.names)}"]
        if j.require_names and j.command:
            args += ["--require-names", j.command]
    # Las entradas de [[mux]] que heredan la lista (RFC 0013 D6 = d): el hub compara a quien publica hacia el mux
    # igual que a quien publica en el comando, y les exige la lista si el grupo tiene require_names.
    for e in config.inherited:
        args += ["--names", f"{e.topic}={hp.format_joint_names(e.names)}"]
        if e.require:
            args += ["--require-names", e.topic]
    size = sum(len(a) + 1 for a in [sys.executable, *args])
    if size > HUB_CMD_MAX:
        also = " (y las entradas de [[mux]] que heredan su lista)" if config.inherited else ""
        what = [f"los nombres de [[joints]]{also}"] if config.joints else []
        kinds = [k for k, on in (("[[topic]]", config.topics or not config.joints), ("los [[frame]]", frame_topics)) if on]
        if frame_topics or not what:
            what.append(f"los topics de {' y de '.join(kinds)}")
        raise ConfigError(f"{' y '.join(what)} no caben en la línea de comandos del agmen hub: ocupan "
                          f"{size} caracteres y el máximo es {HUB_CMD_MAX} (lo que admite Windows, con margen). Usa "
                          f"nombres más cortos o menos {'grupos' if len(what) == 1 and config.joints else 'topics'}")
    hub_node = NodeConfig(name="hub", cmd=[sys.executable, *args], restart="always",
                          env={"PYTHONPATH": os.pathsep.join(
                              [str(Path(__file__).resolve().parent.parent),
                               *filter(None, [os.environ.get("PYTHONPATH")])])})
    if any(n.name == "hub" for n in config.nodes):
        raise ConfigError("hay un nodo llamado 'hub': ese nombre lo usa Agmen para el directorio de topics")
    from dataclasses import replace
    return replace(config, nodes=[hub_node, *config.nodes]), f"agmen hub en {hub_address()}", []


def other_robot(config: RobotConfig, query=None) -> list[str]:
    """Si este agmen run va a compartir el hub con otro robot que ya corre en esta
    máquina (PENDIENTES de Arca9, #7): de quién es y qué topics usan los dos. Dos
    robots con los mismos topics se mezclan (lo que publica uno le llega al otro).
    Devuelve los avisos (vacío si no hay nada que decir)."""
    from .pubsub import hub_address

    if query is None:
        from .hub import query
    try:
        msgs = query(hub_address(), timeout=0.5)
    except (ConnectionError, OSError):
        return []
    state = next((f for op, f in msgs if op == "state"), {})
    theirs = {f["name"] for op, f in msgs if op == "topic"
              and (f.get("pubs", "0") != "0" or f.get("subs", "0") != "0" or f.get("expected", "no") != "no")}
    shared = sorted(config.topics_used() & theirs)
    name = state.get("robot", "")
    if not shared:
        return [f"en esta máquina ya corre el robot '{name}': comparten el agmen hub, pero no usan los mismos "
                f"topics"] if name else []
    shown = ", ".join(shared[:4]) + (f" y {len(shared) - 4} más" if len(shared) > 4 else "")
    who = (f"ya hay otro robot en esta máquina, '{name}' (su agmen hub está en {hub_address()}), y los dos usan"
           if name else f"en esta máquina ya hay otros nodos con su agmen hub en {hub_address()} (¿otro robot?), "
                        f"y usan los mismos topics que este:")
    return [f"⚠ {who} {shown}: sus mensajes se van a mezclar (lo que publica uno le llega al otro). Detén el "
            f"otro robot (Ctrl+C en su terminal) o usa otros nombres de topic"]


# ---------------------------------------------------------------------------
# Registro de logs (compartido con el panel web)
# ---------------------------------------------------------------------------

class LogBook:
    """Últimas líneas de todos los nodos, numeradas para que el panel pida 'desde la N'."""

    def __init__(self, maxlen: int = 5000) -> None:
        self.lock = threading.Lock()
        self.lines: deque[dict] = deque(maxlen=maxlen)
        self.next_idx = 0
        self.listeners: list[Callable[[], None]] = []

    def add(self, node: str, text: str, kind: str = "out") -> None:
        with self.lock:
            self.lines.append({"i": self.next_idx, "t": time.time(), "node": node,
                               "text": text, "kind": kind})
            self.next_idx += 1
        for notify in self.listeners:
            notify()

    def since(self, idx: int) -> tuple[list[dict], int]:
        """Las líneas desde la `idx` (en orden). Recorre solo las nuevas, desde el final:
        el agente la llama por cada línea (RFC 0011 §3.4) y no debe recorrer las 5000."""
        with self.lock:
            out = []
            for line in reversed(self.lines):
                if line["i"] < idx:
                    break
                out.append(line)
            out.reverse()
            return out, self.next_idx


# ---------------------------------------------------------------------------
# Nodo supervisado
# ---------------------------------------------------------------------------

class Node:
    """Un proceso hijo con su estado, sus logs y su política de reinicio."""

    def __init__(self, cfg: NodeConfig, base_dir: Path, logs: LogBook, printer) -> None:
        self.cfg = cfg
        self.base_dir = base_dir
        self.logs = logs
        self.printer = printer
        self.lock = threading.RLock()
        self.proc: subprocess.Popen | None = None
        # Quién quiere saber de cada cambio de estado (agmen agent, RFC 0011 §3.4). Se llama
        # con el nodo, ya con su proc y exit_code nuevos, y con self.lock tomado: no debe esperar.
        self.on_state: Callable[[Node], None] | None = None
        self.state = "detenido"          # corriendo | detenido | falló | reiniciando | terminó
        self.started_at: float | None = None
        self.restarts = 0
        self.exit_code: int | None = None
        self.wanted = False              # ¿el usuario quiere que esté corriendo?
        self.closed = False              # agmen run se está cerrando: ya no arranca, lo pida quien lo pida
        self._generation = 0

    @property
    def state(self) -> str:
        return self._state

    @state.setter
    def state(self, value: str) -> None:
        self._state = value
        if self.on_state is not None:
            self.on_state(self)

    # --- estado para el panel ---
    def info(self) -> dict:
        with self.lock:
            running = self.proc is not None and self.proc.poll() is None
            return {
                "name": self.cfg.name,
                "cmd": " ".join(self.cfg.cmd),
                "state": self.state,
                "pid": self.proc.pid if running else None,
                "uptime": (time.time() - self.started_at) if running and self.started_at else None,
                "restarts": self.restarts,
                "exit_code": self.exit_code,
                "restart": self.cfg.restart,
            }

    def _log(self, text: str, kind: str = "out") -> None:
        self.logs.add(self.cfg.name, text, kind)
        self.printer(self.cfg.name, text, kind)

    # --- ciclo de vida ---
    def start(self) -> None:
        with self.lock:
            if self.closed or (self.proc is not None and self.proc.poll() is None):
                return
            self.wanted = True
            self._spawn()

    def _resolve_program(self, cwd: Path) -> list[str]:
        """Rutas relativas ('../../build/bin/motor') se toman respecto a robot.toml
        en TODOS los sistemas (en Windows, por defecto se resolverían desde donde
        corres agmen) y se agrega '.exe' en Windows si hace falta. La ruta se usa
        tal cual, SIN seguir enlaces simbólicos: el 'python' de un entorno
        virtual es un enlace al del sistema, y si se sigue, se pierde el venv."""
        args = list(self.cfg.cmd)
        prog = args[0]
        if ("/" in prog or "\\" in prog) and not os.path.isabs(prog):
            path = Path(os.path.abspath(cwd)) / prog   # sin resolve(): seguiría los enlaces
            if os.name == "nt" and not path.suffix and path.with_suffix(".exe").exists():
                path = path.with_suffix(".exe")
            args[0] = str(path)
        return args

    def _spawn(self) -> None:
        cwd = self.cfg.cwd or self.base_dir
        env = {**os.environ, **self.cfg.env,
               "PYTHONUNBUFFERED": "1", "PYTHONIOENCODING": "utf-8", "AGMEN_NODE": self.cfg.name}
        # Las ganancias de [[joints]] (RFC 0013 §5.1, B2): siempre las de este robot.toml, o ninguna. Nunca las de un
        # agmen run de afuera (os.environ) ni las de `env` del nodo.
        env = {k: v for k, v in env.items() if not _is_gains_env(k)}
        if self.cfg.joint_gains:
            env[GAINS_ENV] = self.cfg.joint_gains
        kwargs: dict = {}
        if os.name == "nt":
            # Grupo propio: el Ctrl+C de la terminal no le llega directo; lo
            # detiene Agmen de forma ordenada.
            kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
        else:
            kwargs["start_new_session"] = True
        read = write = None
        try:
            # El tubo se crea aquí, y no con PIPE, para decirle al nodo cuál es (agmen._write_whole_lines)
            read, write = os.pipe()
            st = os.fstat(write)
            env["AGMEN_RUN_OUTPUT"] = f"{st.st_dev}:{st.st_ino}" if os.name != "nt" else "1"
            self.proc = subprocess.Popen(self._resolve_program(cwd), cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=write,
                                         stderr=subprocess.STDOUT, **kwargs)
            self.proc.stdout, read = open(read, encoding="utf-8", errors="replace"), None
        except OSError as e:
            self.exit_code, self.state = None, "falló"   # el estado al final: on_state ve todo lo nuevo
            self._log(f"no se pudo arrancar '{self.cfg.cmd[0]}': {e.strerror or e}. "
                      f"¿Compilaste el proyecto y la ruta es correcta (relativa a robot.toml)?", "error")
            return
        finally:
            for fd in (read, write):                   # el de escribir es del nodo: si queda abierto aquí, nunca se acaba
                if fd is not None:
                    os.close(fd)
        self._generation += 1
        self.started_at, self.exit_code, self.state = time.time(), None, "corriendo"
        self._log(f"▶ iniciado (pid {self.proc.pid})", "agmen")
        threading.Thread(target=self._pump, args=(self.proc, self._generation), daemon=True).start()

    def _pump(self, proc: subprocess.Popen, generation: int) -> None:
        """Lee la salida del nodo SIN esperar nunca a la terminal ni al panel.

        Si el nodo deja de ser leído, su pipe se llena y el nodo se bloquea en
        su propio print(): su ciclo de control se atrasa. Por eso aquí solo se
        lee y se encola. Si escribe más de LOG_RATE líneas/s, el excedente se
        cuenta y se resume en una sola línea (nadie lee 10 000 líneas/s)."""
        assert proc.stdout is not None
        tokens, last, skipped = float(LOG_BURST), time.monotonic(), 0
        for line in proc.stdout:
            now = time.monotonic()
            tokens = min(float(LOG_BURST), tokens + (now - last) * LOG_RATE)
            last = now
            if tokens < 1.0:
                skipped += 1
                continue
            tokens -= 1.0
            if skipped:
                self._log(f"… {skipped} líneas omitidas (escribe más de {LOG_RATE} líneas/s)", "agmen")
                skipped = 0
            self._log(line.rstrip("\r\n"))
        if skipped:
            self._log(f"… {skipped} líneas omitidas (escribe más de {LOG_RATE} líneas/s)", "agmen")
        code = proc.wait()
        with self.lock:
            if generation != self._generation:
                return  # ya hay un proceso más nuevo
            self.exit_code = code
            ran_for = time.time() - (self.started_at or time.time())
            if not self.wanted:
                self.state = "detenido"
                self._log("■ detenido", "agmen")
                return
            failed = code != 0
            self.state = "falló" if failed else "terminó"
            self._log(f"{'✖ falló' if failed else '✔ terminó'} (código {code})", "agmen" if not failed else "error")
            should_restart = (self.cfg.restart == "always" or (self.cfg.restart == "on-failure" and failed))
            if not should_restart:
                self.wanted = False
                return
            if ran_for > 10:
                self.restarts = 0  # duró bastante: reiniciamos el contador de espera
            delay = min(10.0, 2.0 ** self.restarts)
            self.restarts += 1
            self.state = "reiniciando"
            self._log(f"↻ reiniciando en {delay:.0f} s (reinicio #{self.restarts})", "agmen")
        timer = threading.Timer(delay, self._restart_if_still_wanted, args=(generation,))
        timer.daemon = True  # que no retrase el cierre de agmen
        timer.start()

    def _restart_if_still_wanted(self, generation: int) -> None:
        with self.lock:
            if self.wanted and generation == self._generation:
                self._spawn()

    def stop(self, timeout: float = 3.0) -> None:
        with self.lock:
            self.wanted = False
            proc = self.proc
            if proc is None or proc.poll() is not None:
                self.state = "detenido"
                return
        # 1) pedirlo amablemente (como Ctrl+C), 2) terminar, 3) matar.
        try:
            if os.name == "nt":
                proc.send_signal(signal.CTRL_BREAK_EVENT)
            else:
                os.killpg(proc.pid, signal.SIGINT)
        except (OSError, ProcessLookupError):
            pass
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def restart(self) -> None:
        self.stop()
        with self.lock:
            self.restarts = 0
        self.start()


# ---------------------------------------------------------------------------
# Salida en la terminal
# ---------------------------------------------------------------------------

_COLORS = ["36", "35", "33", "32", "34", "96", "95", "93", "92", "94"]


class Printer:
    """Imprime 'nombre │ línea' con un color por nodo (como docker compose).

    La terminal es un recurso compartido y puede ser lenta (la consola de
    Windows lo es). Si cada nodo escribiera directo en ella, un nodo que
    imprime mucho haría esperar a todos los demás: el sistema dejaría de ser
    paralelo. Por eso los nodos solo encolan y un hilo propio escribe. Si la
    terminal no da abasto, se descartan líneas de la terminal (no del panel) y
    se avisa cuántas, en vez de frenar a los nodos: con la cola llena, la línea
    descartable que llega saca a la descartable MÁS VIEJA de la cola (se ve lo
    más nuevo). Las no descartables nunca se pierden; el orden no cambia.

    La cola guarda las líneas (str) en orden; las descartables, además, en
    `_droppable` (las mismas, de la más vieja a la más nueva). Sacar una es O(1):
    su id va a `_dead` y se salta al escribir; cuando hay más muertas que vivas
    se compacta la cola (O(1) amortizado por línea).

    Marcar por `id()` es válido: una línea muerta sigue referenciada en `_q` hasta
    la compactación (su id no se puede reusar mientras tanto), y `_format` siempre
    crea un objeto nuevo (el f-string con " │ "), así que dos líneas de la cola
    nunca son el mismo objeto aunque digan lo mismo: matar una no mata a la otra.
    """

    def __init__(self, names: list[str], stream=None, max_queue: int = 500) -> None:
        self.stream = stream if stream is not None else sys.stdout
        self.width = max([len(n) for n in names] + [5])
        self.color = {n: _COLORS[i % len(_COLORS)] for i, n in enumerate(names)}
        isatty = getattr(self.stream, "isatty", lambda: False)
        self.use_color = isatty() and "NO_COLOR" not in os.environ
        if self.use_color and os.name == "nt":
            os.system("")  # activa los colores ANSI en la consola de Windows
        self.max_queue = max_queue
        self._q: deque[str] = deque()          # en orden; puede traer muertas (ver _dead)
        self._droppable: deque[str] = deque()  # las descartables vivas de _q, de la más vieja a la más nueva
        self._dead: set[int] = set()           # id() de las de _q que ya se descartaron
        self._live = 0                         # cuántas de _q siguen vivas
        self.dropped = 0
        self.cond = threading.Condition()
        self._closed = False
        self._writing = False
        self._writer = threading.Thread(target=self._write_loop, name="agmen-printer", daemon=True)
        self._writer.start()

    def _format(self, node: str, text: str, kind: str) -> str:
        tag = node.ljust(self.width)
        if self.use_color:
            c = "31" if kind == "error" else self.color.get(node, "37")
            tag = f"\x1b[{c}m{tag}\x1b[0m"
            if kind in ("agmen", "error"):
                text = f"\x1b[2m{text}\x1b[0m" if kind == "agmen" else f"\x1b[31m{text}\x1b[0m"
        return f"{tag} │ {text}"

    def __call__(self, node: str, text: str, kind: str = "out", droppable: bool | None = None) -> None:
        """`droppable`: ¿se puede descartar si la terminal no da abasto? Por defecto, solo las
        líneas "out": los avisos de agmen y los errores de aquí nunca. Lo que llega de otra
        computadora (agmen agent) siempre se puede: un agente roto no llena la memoria aquí."""
        line = self._format(node, text, kind)
        drop = kind == "out" if droppable is None else droppable
        with self.cond:
            if self._live >= self.max_queue and drop:
                self.dropped += 1
                if not self._droppable:
                    return               # la cola está llena solo de no descartables: se va la que llega
                # Lo más nuevo importa más: sale la descartable más vieja y entra esta.
                self._dead.add(id(self._droppable.popleft()))
                self._live -= 1
                if len(self._dead) > self._live:
                    self._q = deque(l for l in self._q if id(l) not in self._dead)
                    self._dead.clear()
            self._q.append(line)
            self._live += 1
            if drop:
                self._droppable.append(line)
            self.cond.notify()

    @property
    def queue(self) -> list[str]:
        """Las líneas que esperan su turno, en orden (una copia: para pruebas y diagnóstico)."""
        with self.cond:
            return [l for l in self._q if id(l) not in self._dead]

    def _emit(self, line: str) -> None:
        try:
            self.stream.write(line + "\n")
        except UnicodeEncodeError:
            self.stream.write(line.replace("│", "|").encode("ascii", "replace").decode() + "\n")

    def _write_loop(self) -> None:
        while True:
            with self.cond:
                while not self._live and not self.dropped and not self._closed:
                    self.cond.wait()
                if self._closed and not self._live and not self.dropped:
                    self.cond.notify_all()
                    return
                if self._dead:
                    lines = [l for l in self._q if id(l) not in self._dead]
                else:
                    lines = list(self._q)
                self._q, self._droppable, self._dead, self._live = deque(), deque(), set(), 0
                dropped, self.dropped = self.dropped, 0
                self._writing = True
            try:
                if dropped:
                    self._emit(self._format("agmen", f"… {dropped} líneas no cupieron en la terminal "
                                                     f"(están en el panel web)", "agmen"))
                for line in lines:
                    self._emit(line)
                self.stream.flush()
            except (OSError, ValueError):
                pass  # terminal cerrada: no tumbar a agmen por eso
            with self.cond:
                self._writing = False
                self.cond.notify_all()   # despierta a flush()/close() si esperan

    def flush(self, timeout: float = 3.0) -> None:
        """Espera a que la cola se vacíe (antes de que otro escriba directo)."""
        end = time.monotonic() + timeout
        with self.cond:
            while (self._live or self.dropped or self._writing) and time.monotonic() < end:
                self.cond.wait(0.05)

    def close(self, timeout: float = 3.0) -> None:
        """Termina de escribir lo pendiente (para que el último mensaje se vea)."""
        with self.cond:
            self._closed = True
            self.cond.notify_all()
        self._writer.join(timeout)


# ---------------------------------------------------------------------------
# Orquestador
# ---------------------------------------------------------------------------

class Launcher:
    def __init__(self, config: RobotConfig, stream=None, *, places: dict | None = None,
                 remotes: dict | None = None) -> None:
        """`places`: dónde corre cada [[machine]] ({nombre: machines.Place}, de
        machines.place_machines), si quien construye el Launcher ya lo decidió; si
        no, se decide aquí. Si ningún nodo dice machine, no se consulta nada.
        `remotes`: {nombre de [[machine]]: agent.AgentLink} de las computadoras que
        no son esta (RFC 0011 §3.4): sus nodos son agent.RemoteNode, nodos como los
        demás cuyas órdenes viajan a su agmen agent. Si un nodo es de otra
        computadora sin AgentLink, o su machine no está declarada, ConfigError antes
        de crear nada (nunca medio robot en silencio)."""
        remotes = remotes or {}
        self.places = self._check_places(config, places, remotes)
        self.config = config
        self.remotes = remotes
        self.logs = LogBook()
        shown = [f"{n.machine}/{n.name}" if n.machine in remotes else n.name for n in config.nodes]
        self.printer = Printer(shown + list(remotes) + ["agmen"], stream=stream)
        self.nodes: dict[str, Node] = {}
        for n in config.nodes:
            if n.machine in remotes:
                from .agent import RemoteNode

                node = RemoteNode(n, config.base_dir, self.logs, self.printer, remotes[n.machine])
                remotes[n.machine].nodes[n.name] = node
            else:
                node = Node(n, config.base_dir, self.logs, self.printer)
            self.nodes[n.name] = node
        for link in remotes.values():
            link.attach(self.logs, self.printer)
        self.stopping = threading.Event()
        self.recording = None    # el control de grabación (RFC 0010); lo pone agmen run
        self._born = time.monotonic()

    @staticmethod
    def _check_places(config: RobotConfig, places: dict | None, remotes: dict | None = None) -> dict:
        used = {n.machine for n in config.nodes if n.machine}
        if not used:
            return {}   # ningún nodo dice machine: todo corre aquí, sin consultar nada
        declared = {m.name for m in config.machines}
        unknown = [n for n in config.nodes if n.machine and n.machine not in declared]
        if unknown:   # una configuración armada desde Python (load_config ya lo revisa en robot.toml)
            n = unknown[0]
            raise ConfigError(f"el nodo '{n.name}' dice machine = '{n.machine}', pero no hay ninguna [[machine]] "
                              f"'{n.machine}' en la configuración"
                              + (f" (hay: {', '.join(sorted(declared))})" if declared else "")
                              + f". Declárala en la configuración ([[machine]] name = \"{n.machine}\" y su "
                                f"host)")
        from .machines import place_machines, remote_error

        if places is None:
            places = place_machines(config)
        missing = sorted(used - set(places))
        if missing:
            raise ValueError(f"Launcher: places no dice dónde corre {', '.join(missing)} "
                             f"(usa machines.place_machines(config))")
        from .machines import Place

        error = remote_error(config, {m: (Place(True, "agent") if m in (remotes or {}) else p)
                                      for m, p in places.items()})
        if error:
            raise ConfigError(error)
        return places

    def say(self, text: str, kind: str = "agmen") -> None:
        self.logs.add("agmen", text, kind)
        self.printer("agmen", text, kind)

    def run_before(self) -> bool:
        for cmd in self.config.before:
            self.say(f"antes de arrancar: {' '.join(cmd)}")
            self.printer.flush()  # este comando escribe directo en la terminal
            result = subprocess.run(cmd, cwd=self.config.base_dir)
            if result.returncode != 0:
                self.say(f"✖ '{' '.join(cmd)}' falló (código {result.returncode}); no se arrancan los nodos", "error")
                return False
        return True

    def start_all(self) -> None:
        for node in self.nodes.values():
            if node.cfg.autostart:
                node.start()
            elif node.cfg.by_skip:
                self.say(f"'{node.cfg.name}' no arranca: lo pediste con --skip; si lo quieres, inícialo desde el panel")
            else:
                self.say(f"'{node.cfg.name}' no arranca solo (autostart = false); inícialo desde el panel")

    def stop_all(self, then=None) -> None:
        """Detiene todos los nodos. `then()` corre después (con los nodos ya
        detenidos) y antes del "listo": ej. cerrar la grabación, que así guarda
        hasta el último mensaje y su resumen sale en el log."""
        if self.stopping.is_set():
            return
        self.stopping.set()
        self.say("deteniendo todos los nodos…")
        # Primero las otras computadoras (detener_todo, sus estado, adios); luego lo de aquí.
        threads = [threading.Thread(target=link.finish) for link in self.remotes.values()]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        local = [n for n in self.nodes.values() if n.cfg.machine not in self.remotes]
        for n in local:   # un "reiniciar" del panel a medias lo arrancaría después de detenido, y quedaría vivo solo
            with n.lock:
                n.closed = True
        threads = [threading.Thread(target=n.stop) for n in local]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        if then is not None:
            then()
        self.say("listo. ¡Hasta luego!")
        self.printer.close()

    def action(self, name: str, what: str) -> str | None:
        """Acción desde el panel. Devuelve un error en texto, o None si salió bien. Si el nodo es de otra
        computadora sin conexión, el error es un NoConnection (el panel responde 409)."""
        node = self.nodes.get(name)
        if node is None:
            return f"no existe el nodo '{name}'"
        if what not in ("start", "stop", "restart"):
            return f"acción desconocida '{what}'"
        refusal = getattr(node, "refusal", None)   # RFC 0011 §15: un nodo de otra computadora sin conexión
        err = refusal(what) if refusal is not None else None
        if err:
            node._log(err, "error", own=True)   # también en la terminal y el log, como siempre
            return NoConnection(err)
        self.say(f"panel web: {what} '{name}'")
        threading.Thread(target=getattr(node, what), daemon=True).start()
        return None

    def nodes_info(self) -> list[dict]:
        """Los nodos para el panel; cada uno con `machine` (RFC 0011 parte 3c §4): el nombre de su
        [[machine]], o None si corre aquí sin [[machine]] (o con [profile.X] local = true)."""
        out = []
        for n in self.nodes.values():
            info = n.info()
            info["machine"] = None if self.config.local else (info.get("machine") or n.cfg.machine or None)
            out.append(info)
        return out

    def machines_info(self) -> list[dict]:
        """Las [[machine]] que usa el perfil activo, en el orden de robot.toml, para el panel (RFC 0011
        parte 3c §4): name, host, here, state ("aquí", "conectado" o "sin conexión"), since (s en ese
        estado), grace_left (s que le quedan seguro a la gracia del robot; None si no aplica) y detail
        (en palabras). Vacía sin [[machine]] o con [profile.X] local = true: el panel se ve como siempre."""
        if self.config.local:
            return []
        from .machines import _address

        out = []
        for m in self.config.machines:
            if m.name not in self.places:
                continue   # ningún nodo de este perfil corre ahí
            link = self.remotes.get(m.name)
            entry = {"name": m.name, "host": _address(m), "here": link is None}
            if link is None:   # es esta computadora (el texto de `detail` lo fijó la §15)
                entry.update(state="aquí", since=round(time.monotonic() - self._born, 1), grace_left=None,
                             detail="aquí (esta computadora)")
            else:
                entry.update(link.status())
            out.append(entry)
        return out
