"""agmen.frames_config — los marcos de referencia de robot.toml ([[frame]] y [[topic]] frame; RFC 0013 §3.6).

Aquí se leen las tablas [[frame]] y se revisa el árbol ANTES de arrancar (regla 1): un padre que no existe, un
ciclo, un marco con dos padres, una articulación que nadie declara... Cada error dice el archivo y la línea. Lo usa
load_config (agmen.run), solo si robot.toml habla de marcos. No publica ni calcula nada: /frames y las consultas
viven aparte.

Tres clases de marco, según quién dice dónde está (FrameConfig.kind), más la raíz:

    "fixed"   xyz y rpy_deg, quat u optical: no cambia. La raíz (sin parent) también es "fixed", sin nada
    "topic"   topic: su pose llega en un mensaje Odometry, Pose o Transform
    "joint"   joint, axis y joint_type: primero la parte fija (xyz, rpy_deg), después el giro o el deslizamiento

Perfiles (RFC 0011): cada tabla se lee y se revisa por sí sola, sea del perfil que sea. El árbol se revisa para el
perfil activo y, como los topics y los nombres de [[joints]], también para los demás perfiles, en lo que toca a las
tablas que nombran ese perfil: un error de dedo en 'sim' no espera a que corras --sim. Lo que solo le falta a un
perfil que ninguna de esas tablas nombra se dice al usarlo.

El modelo del robot (D18): con [robot] model, los marcos de ese archivo (agmen.model) entran al árbol de todos los
perfiles, y robot.toml agrega los suyos. from_model dice qué queda de él en un perfil.
"""

from __future__ import annotations

import difflib
import math
import re
import unicodedata
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING

from .run import (ConfigError, JointsConfig, TopicConfig, _check_keys, _clip, _fmt_profiles, _parse_profiles,
                  _runs_in, _show, tomllib)

if TYPE_CHECKING:
    from .model import Model

FRAME_KEYS = {"name", "parent", "xyz", "rpy_deg", "quat", "optical", "topic", "hold_ms", "joint", "axis",
              "joint_type", "profile", "override"}
JOINT_TYPES = ("revolute", "prismatic")
POSE_TYPES = ("Odometry", "Pose", "Transform")   # los tipos que pueden mover un marco (RFC 0013 §3.6)
IDENTITY = (0.0, 0.0, 0.0, 1.0)                  # sin rotación: x, y, z, w
# El marco óptico de una cámara (§3.2): z al frente, x a la derecha, y abajo, visto desde un marco con x al frente,
# y a la izquierda, z arriba. Es lo mismo que rpy_deg = [-90, 0, -90].
OPTICAL = (-0.5, 0.5, -0.5, 0.5)
QUAT_TOLERANCE = 1e-3                            # cuánto puede apartarse de 1 la longitud de quat
HOLD_MS_MAX = 2**32 - 1                          # hold_ms viaja en /frames como u32 (§3.7)
_ROTATIONS = ("rpy_deg", "quat", "optical")
FREE, UNSUPPORTED = "free", "unsupported"        # clases que solo vienen del modelo, y no llegan a /frames: from_model
_OUT_SHOWN = 5                                   # marcos del modelo que no caben con su explicación, como mucho
_AXIS_TOLERANCE = 0.01                           # cuánto se aparta un eje escrito a mano del del modelo (0.6°)
_REST_SHOWN = 50                                 # ...y de los demás, cuántos nombres
_CYCLE_SHOWN = 12                                # marcos de un ciclo que se escriben, como mucho


@dataclass
class FrameConfig:
    """Un marco del árbol, ya revisado. Los nombres son los de `Frame` en /frames (RFC 0013 §3.7)."""
    name: str
    parent: str = ""                                                # "" = es una raíz
    kind: str = "fixed"                                             # "fixed" | "topic" | "joint"
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0)       # la parte fija, vista desde el padre (m)
    rotation: tuple[float, float, float, float] = IDENTITY          # la parte fija: x, y, z, w; mide 1
    topic: str = ""                                                 # "topic": de dónde llega su pose
    hold_ms: int = 0                                                # "topic": cuánto vale la última muestra
    joint: str = ""                                                 # "joint": la articulación que lo mueve
    joint_type: str = ""                                            # "joint": "revolute" o "prismatic"
    axis: tuple[float, float, float] | None = None                  # "joint": el eje, mide 1; tras la parte fija
    profiles: tuple[str, ...] = ()                                  # en qué perfiles (RFC 0011); vacía = en todos
    override: bool = False                                          # reemplaza al del modelo del robot (D18)
    file: str = field(default="", compare=False)                    # dónde está escrito...
    line: int = field(default=0, compare=False)                     # ...y en qué línea (0 = no se sabe)
    problem: str = field(default="", compare=False)                 # solo del modelo, "unsupported": por qué no cabe
    written: tuple[str, ...] = field(default=(), compare=False)     # qué escribió de la parte fija: "xyz", "giro"
    taken: str = field(default="", compare=False)                   # con override, qué se tomó del modelo (_inherit)
    rest: tuple | None = field(default=None, compare=False)         # solo del modelo: Frame.rest

    @property
    def place(self) -> str:
        return _place(self.file, self.line)


def _place(file: str, line: int) -> str:
    """El principio de un error: "robot.toml:41: ", o "robot.toml: " si la línea no se sabe."""
    return f"{file}:{line}: " if line else f"{file}: " if file else ""


def _q(name) -> str:
    return f"'{_clip(name, 80)}'"


def _hint(name: str, options: Iterable[str]) -> str | None:
    """El nombre más parecido, o None. Primero el que solo cambia en mayúsculas ("IMU" → "imu") o en cómo está escrita
    una tilde."""
    options = list(options)
    same = next((o for o in options if _nfc(o).casefold() == _nfc(name).casefold()), None)
    if same is not None:
        return same
    close = difflib.get_close_matches(name, options, n=1)
    return close[0] if close else None


def _nfc(name: str) -> str:
    """El nombre con cada letra y su tilde en un solo carácter (Unicode NFC), como lo escribe un teclado."""
    return unicodedata.normalize("NFC", name)


def _codes(name: str) -> str:
    """El nombre con lo que no es ASCII en \\uXXXX: 'ca\\u0301mara'. Para dos nombres que en pantalla se ven iguales."""
    return _clip(name.encode("ascii", "backslashreplace").decode("ascii"), 80)


def _meant(name: str, near: str) -> str:
    """"¿Quisiste decir 'near'?"; y si en pantalla los dos se ven iguales, en qué se distinguen."""
    if _nfc(name) == _nfc(near):
        return (f"Hay uno que se ve igual, pero está escrito con otros caracteres: aquí es '{_codes(name)}' y en su "
                f"[[frame]] es '{_codes(near)}'. Vuelve a escribirlo con el teclado, o cópialo de su [[frame]]")
    foreign = [c for a, b in zip(name, near) if a != b for c in (a, b)
               if not c.isascii() and not unicodedata.name(c, "").startswith("LATIN")]
    if foreign:                          # una "а" cirílica se ve como la nuestra
        return (f"¿Quisiste decir {_q(near)}? Pueden verse iguales y no lo son: aquí es '{_codes(name)}' y allá, "
                f"'{_codes(near)}'")
    return f"¿Quisiste decir {_q(near)}?"


def _some(names: Iterable[str], limit: int = 6) -> str:
    names = list(names)
    return ", ".join(_clip(n) for n in names[:limit]) + (f" y {len(names) - limit} más" if len(names) > limit else "")


# --- En qué línea está cada tabla -------------------------------------------------------------------------------

# Lo que hay que reconocer para no confundirse: los textos (también los de varias líneas), los comentarios y los
# corchetes. El archivo ya pasó por tomllib, así que cada texto y cada corchete cierra.
_TOKEN = re.compile(r'"""(?:\\.|[^\\])*?"""(?:"{1,2})?' r"|'''.*?'''(?:'{1,2})?"
                    r'|"(?:\\.|[^"\\\n])*"' r"|'[^'\n]*'" r"|#[^\n]*" r"|[\[\]{}\n]", re.DOTALL)


def table_lines(text: str, key: str) -> list[int]:
    """La línea de cada [[key]] de un TOML válido, en orden. Lo que está dentro de un texto, de un comentario o de una
    lista no cuenta; las tablas escritas en línea (key = [{...}]) no salen."""
    plain = re.compile(rf"\[\[[ \t]*{re.escape(key)}[ \t]*\]\]")
    out, line, depth, start = [], 1, 0, 0            # start: dónde empieza la línea
    for m in _TOKEN.finditer(text):
        token = m.group()
        if token == "\n":
            line += 1
            start = m.end()
        elif token == "[" and depth == 0 and text.startswith("[[", m.start()) and not text[start:m.start()].strip():
            if plain.match(text, m.start()):
                out.append(line)
            else:                                    # [["frame"]] es la misma tabla; [[frame.x]] y [[otra]], no
                end = text.find("\n", m.start())
                header = text[m.start():end if end >= 0 else len(text)]
                if ('"' in header or "'" in header) and tomllib.loads(header) == {key: [{}]}:
                    out.append(line)
            depth += 1
        elif token in "[{":
            depth += 1
        elif token in "]}":
            depth -= 1
        elif token[0] in "\"'":
            breaks = token.count("\n")
            if breaks:
                line += breaks
                start = m.start() + token.rfind("\n") + 1
    return out


class Places:
    """Dónde está cada tabla de robot.toml, para los errores. Si no se puede saber con seguridad (las tablas están
    escritas en línea), no da ninguna línea: nunca una equivocada."""

    def __init__(self, file: str, text: str, data: dict) -> None:
        self.file, self._text, self._data = file, text, data
        self._lines: dict[str, list[int]] = {}

    def line(self, key: str, index: int) -> int:
        """La línea de la tabla [[key]] número `index` (desde 0); 0 si no se sabe."""
        if key not in self._lines:
            lines, n = table_lines(self._text, key), len(self._data[key])
            self._lines[key] = lines if len(lines) == n else [0] * n
        return self._lines[key][index]

    def at(self, key: str, index: int) -> str:
        return _place(self.file, self.line(key, index))

    def at_key(self, key: str, value) -> str:
        """Lo mismo para una línea `key = value` fuera de una lista de tablas (como model, de [robot])."""
        found = []
        plain = _TOKEN.sub(lambda m: "\n" * m[0].count("\n") if m[0][0] in "\"'" and "\n" in m[0] else m[0], self._text)
        for i, text in enumerate(plain.split("\n"), start=1):       # (sin los textos de varias líneas)
            if key in text and "=" in text:
                try:
                    if tomllib.loads(text) == {key: value}:
                        found.append(i)
                except tomllib.TOMLDecodeError:
                    pass
        return _place(self.file, found[0] if len(found) == 1 else 0)


# --- Leer cada tabla --------------------------------------------------------------------------------------------

def rpy_deg_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """rpy_deg → x, y, z, w (§3.2): alabeo sobre x, cabeceo sobre y y guiñada sobre z, en grados, sobre los ejes
    fijos del padre y en ese orden. Como matrices, Rz · Ry · Rx."""
    (sr, cr), (sp, cp), (sy, cy) = ((math.sin(h), math.cos(h)) for h in
                                    (math.radians(math.fmod(a, 360.0)) / 2 for a in (roll, pitch, yaw)))
    return _unit((sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                  cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy))


def _unit(v: Sequence[float]) -> tuple:
    """El mismo vector con longitud 1. Primero entre el mayor: ni 1e300 ni 1e-300 se salen de un f64."""
    top = max(abs(x) for x in v)
    scaled = [x / top for x in v]
    length = math.hypot(*scaled)
    return tuple(x / length + 0.0 for x in scaled)   # + 0.0: -0.0 se guarda como 0.0


def _numbers(raw: dict, key: str, n: int, where: str, help_: str) -> tuple[float, ...]:
    value = raw[key]
    rule = f"{where}: {key} son {n} números, {help_}"
    if not isinstance(value, list) or len(value) != n:
        got = f"una lista de {len(value)}" if isinstance(value, list) else _show(value)
        raise ConfigError(f"{rule}; llegó {got}")
    out = []
    for i, v in enumerate(value):
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ConfigError(f"{rule}; {key}[{i}] = {_show(v)} no es un número")
        try:
            x = float(v)                 # TOML admite enteros de cualquier tamaño: 10**400 no cabe en un f64
        except OverflowError:
            x = math.inf
        if not math.isfinite(x):
            shown = v if isinstance(v, float) else "un entero demasiado grande"
            raise ConfigError(f"{rule}; {key}[{i}] = {shown} no es un número finito")
        out.append(x + 0.0)
    return tuple(out)


def _check_name(name, where: str) -> str:
    example = "ej. name = \"base_link\""
    if not isinstance(name, str):
        raise ConfigError(f"{where}: name es el nombre del marco, un texto, {example}; llegó {_show(name)}")
    if not name.strip():
        raise ConfigError(f"{where}: name está vacío. Ponle un nombre al marco, {example}")
    if not name.isprintable():
        raise ConfigError(f"{where}: el nombre {_show(name)} tiene un carácter que no se ve (un control, un salto de "
                          f"línea o un espacio raro): nadie podría escribirlo igual. Bórralo")
    if name != name.strip():
        raise ConfigError(f"{where}: el nombre {_show(name)} empieza o termina con un espacio: casi no se nota, y "
                          f"nadie lo escribiría igual. Bórralo")
    if "/" in name:
        raise ConfigError(f"{where}: el nombre {_q(name)} lleva '/', que está reservado (para varios robots, RFC 0013 "
                          f"§4). Usa otro signo, ej. {_show(name.strip('/').replace('/', '_') or 'base_link')}")
    _check_nfc(name, where)
    return name


def _check_nfc(name: str, where: str) -> None:
    """Un nombre se escribe de una sola forma. Los nombres se comparan byte por byte en todos lados (robot.toml, el
    modelo, una consulta en Python, C++ o JavaScript, y C++ no trae cómo normalizar): se exige la forma del teclado
    en vez de cambiar el nombre por dentro, que ya no sería el del modelo ni el que escribió el usuario."""
    if _nfc(name) != name:
        raise ConfigError(f"{where}: el nombre {_q(name)} trae una tilde (u otro signo) en un carácter aparte: es "
                          f"'{_codes(name)}', y se ve igual que '{_codes(_nfc(name))}', que es otro nombre. Pasa al "
                          f"copiar un texto de macOS o de un PDF. Vuelve a escribirlo con el teclado")


_AXIS_HELP = "el eje de la articulación, ej. axis = [0, 1, 0] si gira sobre y"


def _parse_frame(raw: dict, where: str) -> FrameConfig:
    """Una tabla [[frame]], revisada por sí sola (sin el árbol). ConfigError sin el archivo ni la línea."""
    if "name" not in raw:
        raise ConfigError(f"{where}: falta 'name' (cómo se llama el marco), ej. name = \"base_link\"")
    name = _check_name(raw["name"], where)
    where = f"[[frame]] {_q(name)}"
    if "rpy" in raw:
        raise ConfigError(f"{where}: no existe 'rpy'. En robot.toml los giros van en grados y la clave lo dice: "
                          f"rpy_deg = [alabeo, cabeceo, guiñada], ej. rpy_deg = [0, 0, 90]. Si tus números están en "
                          f"radianes, multiplícalos por 57.29578")
    _check_keys(raw, FRAME_KEYS, where)
    frame = FrameConfig(name, profiles=_parse_profiles(raw, where))

    if not isinstance(raw.get("override", False), bool):
        raise ConfigError(f"{where}: override es true o false (true = reemplaza al marco del modelo del robot)")
    frame.override = raw.get("override", False)

    # De quién cuelga. Sin parent es una raíz, y no hay respecto a qué ponerla (§5.2).
    if "parent" in raw:
        parent = raw["parent"]
        if not isinstance(parent, str) or not parent.strip():
            raise ConfigError(f"{where}: parent es el nombre del marco del que cuelga, ej. parent = \"base_link\"; "
                              f"llegó {_show(parent)}. Si {_q(name)} es una raíz, quita parent")
        frame.parent = parent
    else:
        extra = [k for k in raw if k not in ("name", "profile", "override")]
        if extra:
            raise ConfigError(f"el marco {_q(name)} no lleva parent, así que es una raíz, y una raíz no lleva "
                              f"{' ni '.join(extra)}: no hay respecto a qué ponerla. Dile de qué marco cuelga "
                              f"(ej. parent = \"base_link\"), o quita {' y '.join(extra)}")
        return frame

    # Una sola clase: fijo, por topic o por articulación.
    if "topic" in raw and "joint" in raw:
        raise ConfigError(f"el marco {_q(name)} lleva topic y joint: o su pose llega por un topic, o lo mueve una "
                          f"articulación, no las dos. Quita uno")
    if "topic" not in raw and "hold_ms" in raw:
        raise ConfigError(f"el marco {_q(name)} lleva hold_ms y no topic: hold_ms dice cuánto sigue valiendo la última "
                          f"muestra de un topic, y este marco no sale de ninguno. Quita hold_ms o agrega topic")
    if "joint" not in raw:
        extra = [k for k in ("axis", "joint_type") if k in raw]
        if extra:
            raise ConfigError(f"el marco {_q(name)} lleva {' y '.join(extra)} y no joint: eso es de un marco que mueve "
                              f"una articulación. Agrega joint = \"<una de [[joints]]>\" o quita {' y '.join(extra)}")
    placed = [k for k in ("xyz", *_ROTATIONS) if k in raw]
    if "topic" in raw and placed:
        raise ConfigError(f"el marco {_q(name)} lleva topic y {' y '.join(placed)}: la pose completa llega en el "
                          f"mensaje de {_show(raw['topic'])}, así que no hay parte fija. Quita {' y '.join(placed)}; si "
                          f"hace falta un desplazamiento fijo, ponlo en otro [[frame]] que cuelgue de {_q(name)}")
    turns = [k for k in _ROTATIONS if k in raw]
    if len(turns) > 1:
        raise ConfigError(f"el marco {_q(name)} lleva {' y '.join(turns)}: son formas distintas de escribir la misma "
                          f"rotación, y no se suman. Deja una")

    if "topic" in raw:
        frame.kind, frame.topic = "topic", _frame_topic(raw["topic"], where)
        frame.hold_ms = _hold_ms(raw.get("hold_ms", 0), where)
        return frame

    # La parte fija.
    frame.written = tuple(dict.fromkeys("xyz" if k == "xyz" else "giro" for k in placed))
    if "xyz" in raw:
        frame.translation = _numbers(raw, "xyz", 3, where, "dónde está visto desde su padre, en metros, "
                                                           "ej. xyz = [0.05, 0.0, 0.03]")
    if "rpy_deg" in raw:
        frame.rotation = rpy_deg_to_quat(*_numbers(
            raw, "rpy_deg", 3, where, "alabeo, cabeceo y guiñada en grados, ej. rpy_deg = [0, 0, 90]"))
    elif "quat" in raw:
        q = _numbers(raw, "quat", 4, where, "x, y, z, w (w al final; MuJoCo la pone al principio), "
                                            "ej. quat = [0, 0, 0, 1]")
        length = math.hypot(*q)
        if abs(length - 1.0) > QUAT_TOLERANCE:
            raise ConfigError(f"{where}: quat = {list(q)} mide {length:.6g} y una rotación mide 1 (se acepta hasta una "
                              f"milésima de diferencia). Escríbelo con más decimales, en el orden x, y, z, w, o usa "
                              f"rpy_deg")
        frame.rotation = _unit(q)
    elif "optical" in raw:
        if raw["optical"] is not True:
            raise ConfigError(f"{where}: optical solo puede ser true (el marco en que se mide una imagen: z al frente, "
                              f"x a la derecha, y abajo). Si no es óptico, quita optical")
        if "joint" in raw:
            raise ConfigError(f"el marco {_q(name)} lleva joint y optical: axis quedaría medido en los ejes de la "
                              f"imagen y no en los del robot. Pon el joint en el marco de la cámara y el óptico en otro "
                              f"[[frame]] que cuelgue de él (parent = \"{_clip(name)}\", optical = true)")
        frame.rotation = OPTICAL
    if "joint" not in raw:
        return frame

    # La articulación.
    frame.kind = "joint"
    if not isinstance(raw["joint"], str) or not raw["joint"].strip():
        raise ConfigError(f"{where}: joint es el nombre de una articulación de [[joints]], ej. joint = \"FR_thigh\"; "
                          f"llegó {_show(raw['joint'])}")
    frame.joint = raw["joint"]
    frame.joint_type = raw.get("joint_type", "")                 # "" y axis None: los completa _complete
    if "joint_type" in raw and frame.joint_type not in JOINT_TYPES:
        near = _hint(frame.joint_type, JOINT_TYPES) if isinstance(frame.joint_type, str) else None
        raise ConfigError(f"{where}: joint_type = {_show(frame.joint_type)} no es válido."
                          + (f" ¿Quisiste decir '{near}'?" if near else "")
                          + " Usa \"revolute\" (gira; es lo que vale si no lo pones) o \"prismatic\" (se desliza)")
    if "axis" in raw:
        axis = _numbers(raw, "axis", 3, where, _AXIS_HELP)
        if not any(axis):
            raise ConfigError(f"{where}: axis = [0, 0, 0] no apunta a ningún lado. Es {_AXIS_HELP}")
        frame.axis = _unit(axis)
    return frame


def _frame_topic(topic, where: str) -> str:
    from . import hubproto as hp
    from .hub import builtin_type

    if not isinstance(topic, str):
        raise ConfigError(f"{where}: topic es de dónde llega su pose, un texto que empieza con '/', "
                          f"ej. topic = \"/odom\"; llegó {_show(topic)}")
    try:
        hp.check_topic(topic)
    except hp.ProtocolError as e:
        raise ConfigError(f"{where} topic: {_clip(e, 300)}") from None
    fixed = builtin_type(topic)
    if fixed is not None:
        raise ConfigError(f"{where}: topic = '{topic}' es un topic de Agmen (de tipo {fixed}). La pose de un marco "
                          f"llega en un topic tuyo de tipo {_types()}, ej. topic = \"/odom\"")
    return topic


def _types() -> str:
    return f"{', '.join(POSE_TYPES[:-1])} o {POSE_TYPES[-1]}"


def _hold_ms(value, where: str) -> int:
    rule = (f"{where}: hold_ms son los milisegundos que sigue valiendo la última muestra, un entero entre 0 y "
            f"{HOLD_MS_MAX}, ej. hold_ms = 1500")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{rule}; llegó {_show(value)}")
    if not 0 <= value <= HOLD_MS_MAX or value != int(value):     # (nan no cumple la primera)
        raise ConfigError(f"{rule}; llegó {_show(value)}")
    return int(value)


def parse_frames(data: dict, places: Places) -> list[FrameConfig]:
    """Las tablas [[frame]] de todo el archivo (de todos los perfiles), cada una revisada por sí sola. El árbol lo
    revisa check_frames, que necesita los perfiles y los [[joints]]."""
    raw_frames = data.get("frame", [])
    if not isinstance(raw_frames, list) or not all(isinstance(f, dict) for f in raw_frames):
        raise ConfigError(f"{places.file}: 'frame' se declara como [[frame]] (una tabla por marco), ej.\n\n"
                          "  [[frame]]\n  name = \"base_link\"\n\n"
                          "  [[frame]]\n  name = \"imu\"\n  parent = \"base_link\"\n  xyz = [0.05, 0.0, 0.03]")
    out = []
    for i, raw in enumerate(raw_frames):
        try:
            frame = _parse_frame(raw, f"[[frame]] #{i + 1}")
        except ConfigError as e:
            raise ConfigError(f"{places.at('frame', i)}{e}") from None
        frame.file, frame.line = places.file, places.line("frame", i)
        out.append(frame)
    return out


def topic_frame(raw: dict, index: int, places: Places) -> str:
    """El `frame` de un [[topic]] (en qué marco están medidos sus datos), sin revisar todavía que exista."""
    from .hub import builtin_type

    value = raw["frame"]
    fixed = builtin_type(raw["name"])
    if fixed is not None:
        raise ConfigError(f"{places.at('topic', index)}el topic {_q(raw['name'])} no lleva frame: es un topic de Agmen (de "
                          f"tipo {fixed}) y no se mide en un marco. Quita la línea frame = {_show(value)}")
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{places.at('topic', index)}el topic {_q(raw['name'])}: frame es el nombre del marco en que "
                          f"están medidos sus datos (un [[frame]]), ej. frame = \"imu\"; llegó {_show(value)}")
    return value


# --- El modelo del robot (D18) ----------------------------------------------------------------------------------

def read_model(value, base_dir: Path, places: Places) -> tuple[list[FrameConfig], Model]:
    """Lee el modelo de [robot] model: (sus marcos, como los de robot.toml; y el modelo). ConfigError si no se puede."""
    from .model import ModelError, load_model

    where = f"{places.at_key('model', value)}[robot] model"
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{where} es la ruta del modelo del robot (un URDF o el XML de MuJoCo), vista desde la carpeta de "
                          f"{places.file}, ej. model = \"robot.xml\"; llegó {_show(value)}")
    try:
        model = load_model(base_dir / value)
    except ModelError as e:
        raise ConfigError(f"{where}: {e}") from None
    frames = [FrameConfig(f.name, f.parent, f.kind, f.translation, f.rotation, joint=f.joint, joint_type=f.joint_type,
                          axis=f.axis, file=f.file, line=f.line, problem=f.problem, rest=f.rest) for f in model.frames]
    return frames, model


def _numbers_text(values) -> str:
    return "[" + ", ".join(f"{v:.4g}" for v in values) + "]"


def _degrees(q) -> tuple:
    from .frames_math import rpy_deg

    return tuple(round(v, 4) + 0.0 for v in rpy_deg(q))


def _off_origin(f: FrameConfig, source: Model) -> str:
    """Un [[frame]] con la articulación que mueve a su cuerpo en el modelo, y que no gira en su origen: un marco solo no la
    puede seguir (§5.2). ConfigError con los [[frame]] que sí; con override, el aviso ("" si no pasa)."""
    joint = next((j for j in source.joint_info if j.name == f.joint and j.frame == f.name and any(j.point)), None)
    if joint is None:
        return ""
    name, on = _q(f.name), "agrega override = true"
    text = (f"{f.place}el marco {name} dice joint = \"{_clip(f.joint, 80)}\", y en el modelo del robot "
            f"({_place(joint.file, joint.line)[:-2]}) esa articulación no gira en el origen de {name}: pasa por "
            f"{_numbers_text(joint.point)}, visto desde él. Un marco solo gira en su origen, y al moverse quedaría en otro "
            f"lugar")
    if f.override:
        return (f"{text}. Vale lo de robot.toml, porque dice override = true; si no era a propósito, quítalo, y el error te "
                f"da los [[frame]] exactos")
    if not joint.tables:
        raise ConfigError(f"{text}. Muévelo con topic; o, en el modelo, pon el origen del cuerpo en la articulación. Si de "
                          f"verdad es así, {on}")
    raise ConfigError(f"{text}. Cambia este [[frame]] por estos, con sus articulaciones en [[joints]]:\n\n{joint.tables}\n"
                      f"Si de verdad es así, {on} al tuyo")


def _is_out(f: FrameConfig, model: dict[str, FrameConfig], here: Iterable[set[str]]) -> bool:
    """¿En algún perfil el modelo dejó fuera al marco que `f` declara? No cabe, o cuelga de uno que no cabe y que nadie
    declara ahí. `here`: los nombres de los [[frame]] de cada perfil en que corre `f`."""
    for names in here:
        up = model.get(f.name)
        while up is not None:
            if up.kind == UNSUPPORTED:
                return True
            up = model.get(up.parent)
            if up is not None and up.name in names:
                break
    return False


def _inherit(f: FrameConfig, model: dict[str, FrameConfig], names: set[str], source: Model | None) -> None:
    """El xyz o el giro que no escribe un [[frame]] que reemplaza a un marco del modelo, con override o porque declara con
    joint a uno que no cabe, se toma de ese marco (§5.2), y `taken` lo dice. La postura es la del modelo con las
    articulaciones de ese marco en cero: la parte fija de un marco "joint". ConfigError si no se puede tomar: el [[frame]]
    cambió parent, o el modelo no dice dónde está. Una raíz no está respecto a nada, y lo que sale de un topic no tiene
    parte fija."""
    old = model.get(f.name)
    missing = [w for w in ("xyz", "giro") if w not in f.written]
    if old is None or not old.parent or not f.parent or f.kind == "topic" or not missing:
        return
    if f.parent not in names:
        return                                       # ese padre no existe: lo dice _Tree
    own = [j.name for j in (source.joint_info if source is not None else ()) if j.frame == f.name]
    # Un marco "joint" está medido con old.joint en cero; si imita a otra (<mimic>), esa es su líder, y no la suya
    mine = old.kind == UNSUPPORTED or (old.rest is not None and f.kind == "joint" and f.joint in own)
    pose = old.rest if mine else (old.translation, old.rotation)
    if f.parent != old.parent or pose is None:
        lacks = " ni ".join({"xyz": "xyz", "giro": "rpy_deg"}[w] for w in missing)
        at = f" ({old.place.removesuffix(': ')})" if old.place else ""
        why = (f"el modelo del robot{at} midió dónde está desde {_q(old.parent)}, y no desde {_q(f.parent)}"
               if f.parent != old.parent else f"el modelo del robot{at} no dice dónde está, porque no cabe en \"una parte "
                                              f"fija y un eje\"")
        raise ConfigError(f"{f.place}el marco {_q(f.name)} reemplaza al del modelo con parent = \"{_clip(f.parent, 80)}\" y "
                          f"no dice {lacks}: {why}. Escribe los dos, xyz y rpy_deg, medidos desde {_q(f.parent)} (lo que "
                          f"sea cero, [0, 0, 0])")
    said = []
    meters = tuple(round(v, 6) + 0.0 for v in pose[0])
    for what, value, text in (("xyz", pose[0], meters), ("giro", pose[1], _degrees(pose[1]))):
        if what in f.written:
            said.append(f"{what} de tu robot.toml")
            continue
        if what == "xyz":
            f.translation = value
        else:
            f.rotation = value
        said.append(f"{what} del modelo {_numbers_text(text)}")
    moved = own if mine else [old.joint] if old.kind == "joint" else []
    zero = (f", con {_some(map(_q, moved))} en 0" if moved else ", con sus articulaciones en 0" if old.kind == UNSUPPORTED
            else ", donde empieza en el modelo" if old.kind == FREE else "")
    f.taken = f"{_clip(f.name, 80)}: {'; '.join(said)}{zero}"


def _complete(f: FrameConfig, model: dict[str, FrameConfig], source: Model | None) -> str:
    """Lo que un [[frame]] con joint no escribe lo toma del modelo (§5.2): joint_type, siempre; axis, solo si reemplaza al
    mismo marco que esa articulación mueve, porque se mide en los ejes del marco. ConfigError si falta axis, o si lo
    escrito contradice al modelo sin override; con override, el aviso ("" si no lo contradice)."""
    joint = next((j for j in source.joint_info if j.name == f.joint), None) if source is not None else None
    same = model.get(f.name)                         # el marco del modelo que reemplaza
    if same is None or same.joint != f.joint:        # (same.joint puede ser su líder, si imita a otra: <mimic>)
        same = joint if joint is not None and joint.frame == f.name else None
    kinds = {x.joint_type for x in (same, joint) if x is not None}
    if same is None:                                 # con un <mimic>, la misma articulación puede mover de dos maneras
        kinds |= {x.joint_type for x in model.values() if x.joint == f.joint}
    else:
        kinds = {same.joint_type}
    known = same or joint or next((x for x in model.values() if x.joint == f.joint), None)
    at = f" ({_place(known.file, known.line)[:-2]})" if known is not None and known.file else ""

    wrong = []                                       # (qué escribió, qué dice el modelo)
    if not f.joint_type:
        f.joint_type = known.joint_type if known is not None else "revolute"
    elif kinds and f.joint_type not in kinds:
        wrong.append((f"joint_type = \"{f.joint_type}\"", f"\"{known.joint_type}\"", "joint_type"))
    if f.axis is None:
        if same is None:
            other = (f". El modelo dice {_numbers_text(joint.axis)}, pero en los ejes de {_q(joint.frame)}{at}, y este es "
                     f"otro marco: escríbelo en los de {_q(f.name)}" if joint is not None and joint.frame else
                     ". No hay uno por defecto: con el eje equivocado el robot se vería en otra postura")
            raise ConfigError(f"{f.place}[[frame]] {_q(f.name)}: falta 'axis', {_AXIS_HELP}{other}")
        f.axis = same.axis
    elif same is not None and not _same_axis(f, same):
        back = " (al revés)" if math.dist(f.axis, [-v for v in same.axis]) <= _AXIS_TOLERANCE else ""
        wrong.append((f"axis = {_numbers_text(f.axis)}", f"{_numbers_text(same.axis)}{back}", "axis"))
    if not wrong:
        return ""
    if f.name in model and not f.override and model[f.name].kind != UNSUPPORTED:
        return ""                                    # antes que esto, ya viene del modelo: lo dice _Tree
    text = (f"{f.place}el marco {_q(f.name)} dice joint = \"{_clip(f.joint, 80)}\" con {' y '.join(w[0] for w in wrong)}, y "
            f"el modelo del robot{at} dice que esa articulación tiene {' y '.join(f'{w[2]} = {w[1]}' for w in wrong)}")
    if f.override:
        return f"{text}. Vale lo de robot.toml, porque dice override = true; si no era a propósito, quita {_and(wrong)}"
    keep = " Si el que está mal es el modelo, corrígelo" + (", o agrega override = true" if f.name in model else "")
    raise ConfigError(f"{text}. Quita {_and(wrong)}: se toma del modelo.{keep}")


def _and(wrong) -> str:
    return " y ".join(w[2] for w in wrong)


def _same_axis(f: FrameConfig, same) -> bool:
    """¿El eje escrito es el del modelo? En los ejes del marco; o, si el [[frame]] giró el marco, el mismo visto desde el
    padre. Un eje al revés no es el mismo: la articulación se movería al contrario."""
    if math.dist(f.axis, same.axis) <= _AXIS_TOLERANCE:
        return True
    if getattr(same, "kind", "") != "joint" or same.parent != f.parent:
        return False
    from .frames_math import rotate

    return math.dist(rotate(f.rotation, f.axis), rotate(same.rotation, same.axis)) <= _AXIS_TOLERANCE


def from_model(model: Sequence[FrameConfig], here: Sequence[FrameConfig]) -> tuple[list[FrameConfig], dict, list]:
    """Lo que un perfil toma del modelo, si sus [[frame]] son `here`: (los marcos que entran al árbol; los que no, nombre
    → (él, por culpa de cuál); los que se mueven libres y nadie dice dónde están).

    Un [[frame]] reemplaza al del modelo que se llama igual si dice override = true. No hace falta para decir lo que el
    modelo no sabe (§5.2):

    - De dónde cuelga su raíz: el [[frame]] trae parent, y no es uno del modelo (ni cuelga de uno), que cuelga de ella.
    - Dónde está un cuerpo que se mueve libre: trae topic. Si nadie lo dice, es una raíz: lo que cuelga de él sí se
      sabe, y dónde está él, no.
    - Dónde está uno que no cabe en "un eje por marco": trae topic o joint. Si nadie lo dice, queda fuera del árbol, con
      lo que cuelga de él.

    Uno de estos dos sin nada que lo mueva quedaría fijo en un lugar falso: _Tree da el error."""
    declared = {f.name: f for f in here}
    names = {f.name for f in model}
    kept, out, free = [], {}, []
    for f in model:                                  # el padre siempre va antes que el hijo
        cause = f if f.kind == UNSUPPORTED else out[f.parent][1] if f.parent in out else None
        mine = declared.get(f.name)
        if mine is not None and (mine.override or (not f.parent and mine.parent and not _under(mine, declared, names))
                                 or (f.kind == FREE and mine.kind == "topic")
                                 or (cause is not None and mine.kind != "fixed")):
            continue
        if cause is not None:
            out[f.name] = f, cause
            continue
        if f.kind == FREE:
            free.append(f)
            f = FrameConfig(f.name, file=f.file, line=f.line)
        kept.append(f)
    return kept, out, free


def _under(f: FrameConfig, declared: dict[str, FrameConfig], names: set[str]) -> str:
    """El marco del modelo del que cuelga `f`, directo o por otros [[frame]]; "" si no cuelga de ninguno."""
    seen = {f.name}
    while f.parent not in names:
        if f.parent in seen or f.parent not in declared:
            return ""
        f = declared[f.parent]
        seen.add(f.name)
    return f.parent


# --- Revisar el árbol -------------------------------------------------------------------------------------------

def frames_of(declared: Sequence[FrameConfig], profile: str) -> list[FrameConfig]:
    """Los [[frame]] de un perfil."""
    return [f for f in declared if _runs_in(f.profiles, profile)]


def check_frames(declared: Sequence[FrameConfig], profile: str, known: Iterable[str], joints: Sequence[JointsConfig],
                 topics: Sequence[TopicConfig], places: Places | None = None, model: Sequence[FrameConfig] = (),
                 source: Model | None = None) -> tuple[list[FrameConfig], list[str]]:
    """Revisa el árbol en cada perfil y devuelve (los marcos del perfil activo, los avisos). ConfigError con el archivo
    y la línea si algo está mal.

    `declared`, `joints` y `topics` son los de TODO el archivo (de todos los perfiles); `profile`, el activo, y
    `known`, todos los conocidos. `model` y `source`: los marcos del modelo del robot y el modelo (D18; ver read_model),
    con las mismas reglas: un [[frame]] con el nombre de uno del modelo es un error, salvo que diga override = true, y
    entonces lo reemplaza."""
    for f in model:
        _check_nfc(f.name, f"{f.place}modelo del robot")
    in_model = {f.name for f in model}
    for f in declared:
        if f.override and f.name not in in_model:
            near = _hint(f.name, in_model)
            why = (f"y el modelo no tiene ninguno llamado {_q(f.name)}." + (f" {_meant(f.name, near)}" if near else "")
                   if model else "y este robot.toml no usa ningún modelo.")
            raise ConfigError(f"{f.place}el marco {_q(f.name)} dice override = true, que reemplaza a un marco del modelo "
                              f"del robot, {why} Quita override")
    by_name = {f.name: f for f in model}
    if source is not None:
        _check_joints_in_model(declared, joints, places, source)
    names = in_model | {f.name for f in declared}
    known = tuple(known)
    here = {x: {f.name for f in frames_of(declared, x)} for x in (profile, *known)}
    changed = [(f, _off_origin(f, source)) for f in declared if f.kind == "joint" and source is not None]
    for f in declared:
        if f.override or (f.kind == "joint" and f.name in by_name and
                          _is_out(f, by_name, (n for x, n in here.items() if _runs_in(f.profiles, x)))):
            _inherit(f, by_name, names, source)
    changed += [(f, _complete(f, by_name, source)) for f in declared if f.kind == "joint"]
    for x in (profile, *(p for p in known if p != profile)):
        tree = _Tree(declared, model, joints, topics, places, x, profile, source)
        tree.check()
        if x == profile:
            active = tree
    return active.frames, [*active.warnings(), *(text for f, text in changed if text and _runs_in(f.profiles, profile)),
                           *(source.notes if source is not None else ())]


_MORE_AXES = {"ball": "es de bola: gira sobre tres ejes", "free": "es libre: se mueve en todas direcciones",
              "planar": "es plana: se mueve sobre tres ejes"}


def _check_joints_in_model(declared, joints, places, source: Model) -> None:
    """Cada nombre de [[joints]] es una articulación del modelo, o de un [[frame]] que la declara (el modelo no la trae).
    Ni unos ni otros nombran una que se mueve sobre más de un eje: su posición no es un número."""
    model_joints, more = source.joints, {j.name: j for j in source.other_joints}
    uses = [(f"{f.place}el marco {_q(f.name)} dice joint = \"{_clip(f.joint, 80)}\"", f.joint) for f in declared]
    uses += [(f"{places.at('joints', i) if places is not None else ''}[[joints]] '{j.name}' nombra {_q(n)}", n)
             for i, j in enumerate(joints) for n in j.names]
    for who, n in uses:
        if n in more:
            at = _place(more[n].file, more[n].line)[:-2]
            raise ConfigError(f"{who}, y en el modelo del robot ({at}) esa articulación {_MORE_AXES[more[n].joint_type]}, "
                              f"y en [[joints]] cada una es un solo número. Quítala de [[joints]] y mueve su marco con "
                              f"topic = \"/…\" ({_types()}); o, en el modelo, escríbela como varias articulaciones de un "
                              f"solo eje")
    known = {*model_joints, *(f.joint for f in declared if f.joint)}
    for i, j in enumerate(joints):
        for n in j.names:
            if n in known:
                continue
            near = _hint(n, model_joints)
            raise ConfigError(
                f"{places.at('joints', i) if places is not None else ''}[[joints]] '{j.name}' nombra {_q(n)}, y el modelo "
                f"del robot no tiene una articulación de un solo eje con ese nombre. "
                + (f"¿Quisiste decir {_q(near)}?" if near is not None and _nfc(near) != _nfc(n) else
                   f"Hay una que se ve igual, escrita con otros caracteres: '{_codes(near)}'" if near is not None else
                   f"Las del modelo: {_some(model_joints)}" if model_joints else "El modelo no tiene ninguna")
                + f". Si no está en el modelo, declara el marco que mueve: [[frame]] con joint = \"{_clip(n, 80)}\" y axis")


def check_sources(frames: Sequence[FrameConfig], uses: Iterable[tuple[str, str, str]], carries: dict, note: str) -> None:
    """El topic de un marco contra quien ya manda otro tipo por él, en un perfil: los mandos del panel (`uses`, de
    run._web_uses) y los topics que llevan la lista de un [[joints]], aunque sea por un [[mux]] (`carries`, de
    run.inherit_joint_names). `note` dice el perfil si no es el activo. Un [[mux]] que escribe en el topic de un marco
    sí vale: así se elige entre dos fuentes de la misma transformación (§3.7)."""
    moved = {f.topic: f for f in frames if f.kind == "topic"}
    for who, target, type_name in uses:
        f = moved.get(target)
        if f is not None and type_name not in POSE_TYPES:
            raise ConfigError(f"{f.place}el marco {_q(f.name)} dice topic = \"{target}\", y {_clip(who, 120)} manda "
                              f"{_clip(type_name)} a ese topic{note}. La pose de un marco llega en {_types()}: usa otro "
                              f"topic en uno de los dos")
    for topic, f in moved.items():
        carry = carries.get(topic)
        if carry is not None:
            raise ConfigError(f"{f.place}el marco {_q(f.name)} dice topic = \"{topic}\", que es {carry.origin} y lleva "
                              f"el {carry.kind} del [[joints]] '{carry.group}'{note}. La pose de un marco llega en "
                              f"{_types()}: usa otro topic")


class _Tree:
    """El árbol en un perfil. En el activo se revisa todo; en otro, solo lo que toca a una tabla que lo nombra en su
    profile (lo que no nombra ningún perfil corre también en el activo, y ahí se revisa)."""

    def __init__(self, declared, model, joints, topics, places, profile: str, active: str, source=None) -> None:
        self.declared, self.all_joints, self.places = [*model, *declared], joints, places
        self.profile, self.active = profile, profile == active
        here = frames_of(declared, profile)
        kept, self.out, self.free = from_model(model, here)
        self.source, self.here = source, {f.name: f for f in here}
        self.frames = kept + here
        self.model = {f.name: f for f in model}
        self.loose = {*self.out, *(f.name for f in self.free)}               # del modelo, sin quien diga dónde están
        self.in_model = {id(f) for f in kept}
        self.joints = [j for j in joints if _runs_in(j.profiles, profile)]
        self.topics = [(i, t) for i, t in enumerate(topics) if _runs_in(t.profiles, profile)]
        self.by_name: dict[str, FrameConfig] = {}
        self.groups: dict[str, JointsConfig] = {}        # articulación → su [[joints]]
        self.also = "" if self.active else f", que se revisa aunque ahora uses '{active}'"
        self.note = f" (en el perfil '{profile}'{self.also})" if self.also else ""

    def mine(self, *items) -> bool:
        return self.active or any(self.profile in i.profiles for i in items)

    def when(self, *items) -> str:
        """ " (en el perfil 'sim')", si alguna de las tablas lleva profile (si no, de perfiles no se habla)."""
        return self.note or (f" (en el perfil '{self.profile}')" if any(i.profiles for i in items) else "")

    def check(self) -> None:
        self._owners()
        for f in self.frames:
            if f.parent and f.parent not in self.by_name and self.mine(f):
                raise ConfigError(self._no_parent(f))
        self._cycles()
        self._joints()
        self._topics()

    def _owners(self) -> None:
        """Un marco, un padre; y un topic o una articulación mueve un solo marco."""
        movers: dict[tuple[str, str], FrameConfig] = {}
        for f in self.frames:
            other = self.by_name.setdefault(f.name, f)
            if f.name in self.loose and id(f) not in self.in_model and self.mine(f):
                raise ConfigError(self._would_be_fixed(f))
            if other is not f and id(other) in self.in_model and self.mine(f):
                raise ConfigError(self._already_in_model(f, other))
            if other is not f and self.mine(f, other):
                parents = [p.parent for p in (other, f)]
                how = (f"las dos veces con padre {_q(f.parent)}" if parents[0] == parents[1] and f.parent else
                       "las dos veces sin padre" if not any(parents) else
                       f"con padres {_q(parents[0])} y {_q(parents[1])}" if all(parents) else
                       f"una vez con padre {_q(parents[0] or parents[1])} y otra sin padre, como raíz")
                raise ConfigError(f"{f.place}el marco {_q(f.name)} está declarado dos veces ({how}): un marco, un "
                                  f"padre{self.when(f, other)}. {self._other(other)}Deja uno, o, si nunca se usan "
                                  f"juntos, ponles perfiles distintos")
            if f.kind not in ("topic", "joint"):
                continue
            what = f.topic if f.kind == "topic" else f.joint
            other = movers.setdefault((f.kind, what), f)
            if other is f or not self.mine(f, other) or (self._mimics(f, what) and self._mimics(other, what)):
                continue
            if f.kind == "topic":
                raise ConfigError(f"{f.place}el topic {_q(what)} mueve a dos marcos, {_q(other.name)} y {_q(f.name)}"
                                  f"{self.when(f, other)}: un mensaje trae una sola pose, así que es un topic por marco. "
                                  f"{self._other(other)}Usa otro topic en uno de los dos")
            raise ConfigError(f"{f.place}la articulación {_q(what)} mueve a dos marcos, {_q(other.name)} y {_q(f.name)}"
                              f"{self.when(f, other)}: una articulación mueve un solo marco. {self._other(other)}Lo que va "
                              f"atornillado a lo que ella mueve es un marco fijo que cuelga de {_q(other.name)}")

    def _mimics(self, f: FrameConfig, joint: str) -> bool:
        """¿En el modelo esa articulación ya mueve a este marco? Con un <mimic>, mueve a varios."""
        return f.name in self.model and f.kind == "joint" and self.model[f.name].joint == joint

    def _already_in_model(self, f: FrameConfig, model: FrameConfig) -> str:
        """Un [[frame]] con el nombre de un marco del modelo (D18), sin override."""
        where = f" ({model.place.removesuffix(': ')})" if model.place else ""
        text = f"{f.place}el marco {_q(f.name)} ya viene del modelo del robot{where}, donde "
        if not model.parent and f.parent:            # (si no cuelga de uno del modelo, lo reemplaza: from_model)
            below = _under(f, self.here, set(self.model))
            by = "" if below == f.parent else f" (que cuelga de {_q(below)})"
            return (f"{f.place}el marco {_q(f.name)} cuelga de {_q(f.parent)}{by}{self.when(f)}, y en el modelo del "
                    f"robot{where} es al revés: {_q(below)} cuelga de {_q(f.name)}, que es la raíz. Quita este [[frame]], o "
                    f"cuélgalo de un marco que no sea del robot (ej. \"odom\"). Si de verdad es así, agrega override = true")
        if not model.parent:
            return (f"{text}es una raíz{self.when(f)}. Quita este [[frame]]; o, para decir de dónde cuelga, ponle parent "
                    f"(y topic, si se mueve)")
        text = (f"{text}cuelga de {_q(model.parent)}{self.when(f)}: un marco, un padre. Quita este [[frame]] y vale el del "
                f"modelo; o agrégale override = true, y este reemplaza al del modelo")
        if f.parent in self.model:
            return text
        top = self.model[f.name]                     # quiso decir dónde está el robot, y ese no es el marco que lo dice
        while top.parent and top.kind != FREE:
            top = self.model[top.parent]
        what = "se mueve libre" if top.kind == FREE else "es la raíz"
        return (f"{text}. Si querías decir dónde está el robot, en el modelo {what} {_q(top.name)}: es a ese al que hay que "
                f"ponerle parent (y topic, si se mueve)")

    def _would_be_fixed(self, f: FrameConfig) -> str:
        """Un [[frame]] sin override para uno que se mueve libre, sin topic; o para uno que no cabe, sin topic ni joint."""
        model = self.model[f.name]
        text = f"{f.place}el marco {_q(f.name)}{self.when(f)} "
        stays = f"quedaría fijo en {_q(f.parent)}" if f.parent else "quedaría como una raíz"
        topic = "topic = \"/…\", por donde llega su pose (Odometry, Pose o Transform)"
        if f.name not in self.out:
            place = f" ({model.place.removesuffix(': ')})" if model.place else ""
            stays = f"lo movería la articulación {_q(f.joint)}" if f.kind == "joint" else stays
            return (f"{text}se mueve libre en el modelo del robot{place}, y este [[frame]] no dice con qué topic: {stays}. "
                    f"Agrega parent y {topic}. Si de verdad es así, agrega override = true")
        cause = self.out[f.name][1]
        why = f", porque cuelga de {_q(cause.name)}" if cause is not model else ""
        return (f"{text}está en el modelo del robot, donde no cabe en \"una parte fija y un eje\"{why} "
                f"({cause.place.removesuffix(': ')}), y este [[frame]] no dice qué lo mueve: {stays}. Agrega "
                f"{topic}, o joint y axis. Si de verdad no se mueve, agrega override = true")

    def _other(self, f: FrameConfig) -> str:
        if id(f) in self.in_model:
            return f"El otro viene del modelo del robot{f' ({_place(f.file, f.line)[:-2]})' if f.file else ''}. "
        return f"El otro está en la línea {f.line}. " if f.line else ""

    def _elsewhere(self, items) -> str:
        """En qué perfiles sí está lo que en este falta: "perfil 'sim'"."""
        return _fmt_profiles(tuple(dict.fromkeys(p for i in items for p in i.profiles)))

    def _no_parent(self, f: FrameConfig) -> str:
        if f.parent in self.out:
            return self._left_out(f"{f.place}el marco {_q(f.name)} cuelga de", f.parent)
        text = f"{f.place}el marco {_q(f.name)} cuelga de {_q(f.parent)}, que no existe"
        others = [o for o in self.declared if o.name == f.parent]
        if others:
            return (f"{text} en el perfil '{self.profile}'{self.also} (está en: {self._elsewhere(others)}). Agrega "
                    f"'{self.profile}' al profile de {_q(f.parent)}, o ponle a {_q(f.name)} los mismos perfiles")
        near = _hint(f.parent, (n for n in self.by_name if n != f.name))
        if near is not None:
            return f"{text}{self.note}. {_meant(f.parent, near)}"
        rest = [n for n in self.by_name if n != f.name]
        return (f"{text}{self.note}. " + (f"Marcos declarados: {_some(rest)}. " if rest else "")
                + f"Si {_q(f.parent)} es la raíz del árbol, declárala, sin parent:\n\n"
                  f"  [[frame]]\n  name = \"{_clip(f.parent, 80)}\"")

    def _left_out(self, text: str, name: str) -> str:
        """robot.toml nombra un marco del modelo que quedó fuera del árbol: por qué, y qué [[frame]] escribir (§5.2)."""
        f, cause = self.out[name]
        why = "" if cause is f else f"cuelga de {_q(cause.name)}, y "
        return (f"{text} {_q(name)}{self.note}, que está en el modelo del robot ({f.place.removesuffix(': ')}) y no cabe en "
                f"el árbol: {why}{cause.problem}")

    def _cycles(self) -> None:
        done: set[str] = set()
        for f in self.frames:
            path: dict[str, int] = {}                # sin recursión: un árbol puede tener miles de niveles
            name = f.name
            while name in self.by_name and name not in done and name not in path:
                path[name] = len(path)
                name = self.by_name[name].parent
            if name in path:
                cycle = [self.by_name[n] for n in list(path)[path[name]:]]   # del hijo al padre
                if self.mine(*cycle):
                    raise ConfigError(self._cycle(cycle))
            done.update(path)

    def _cycle(self, cycle: list[FrameConfig]) -> str:
        order = {id(f): i for i, f in enumerate(self.frames)}
        last = max(range(len(cycle)), key=lambda i: order[id(cycle[i])])     # el que cerró el ciclo al escribirlo
        f = cycle[last]
        fix = ("Uno de ellos tiene otro padre, o es la raíz (sin parent)" if len(cycle) > 1 else
               "Su padre es otro marco; si es la raíz, quita parent")
        if len(cycle) == 1:
            return f"{f.place}el marco {_q(f.name)} cuelga de sí mismo{self.when(f)}. {fix}"
        up = cycle[last:] + cycle[:last]             # él, su padre, el padre de su padre...
        names = [_clip(x.name) for x in up]
        chain = [names[1], names[0], *reversed(names[1:])]                   # del padre al hijo, y de vuelta
        if len(cycle) > _CYCLE_SHOWN:
            who = f"{len(cycle)} marcos"
            half = _CYCLE_SHOWN // 2
            chain = [*chain[:half], f"… ({len(cycle) + 1 - 2 * half} más) …", *chain[-half:]]
        else:
            who = f"{', '.join(_q(n) for n in names[:-1])} y {_q(names[-1])}"
        return f"{f.place}{who} forman un ciclo: {' → '.join(chain)}{self.when(*cycle)}. {fix}"

    def _joints(self) -> None:
        """La articulación de cada marco existe, en un solo [[joints]]. Y ningún topic lleva dos tipos."""
        twice: dict[str, tuple[JointsConfig, JointsConfig]] = {}
        taken: dict[str, tuple[str, JointsConfig]] = {}
        for j in self.joints:
            for n in j.names:
                first = self.groups.setdefault(n, j)
                if first is not j:
                    twice[n] = (first, j)
            for key, kind in (("state", "JointState"), ("command", "JointCommand")):
                if getattr(j, key):
                    taken[getattr(j, key)] = (f"el {key} del [[joints]] '{j.name}' ({kind})", j)
        for f in self.frames:
            if f.kind == "topic" and f.topic in taken and self.mine(f, taken[f.topic][1]):
                who, j = taken[f.topic]
                raise ConfigError(f"{f.place}el marco {_q(f.name)} dice topic = \"{f.topic}\", que es {who}"
                                  f"{self.when(f, j)}. La pose de un marco llega en {_types()}: usa otro topic, o, si lo "
                                  f"mueve una articulación, usa joint y axis en vez de topic")
            if f.kind != "joint":
                continue
            if f.joint in twice and self.mine(f, *twice[f.joint]):
                a, b = twice[f.joint]
                raise ConfigError(f"{f.place}el marco {_q(f.name)} dice joint = \"{_clip(f.joint)}\", que está en dos "
                                  f"grupos, [[joints]] '{a.name}' y '{b.name}'{self.when(f, a, b)}: no se sabe cuál lo "
                                  f"mueve. Quítala de uno")
            if f.joint not in self.groups and self.mine(f) and id(f) not in self.in_model:   # (esas, en warnings)
                raise ConfigError(self._no_joint(f))

    def _no_joint(self, f: FrameConfig) -> str:
        text = f"{f.place}el marco {_q(f.name)} dice joint = \"{_clip(f.joint, 80)}\", que no está en ningún [[joints]]"
        others = [j for j in self.all_joints if f.joint in j.names]
        if others:
            return (f"{text} del perfil '{self.profile}'{self.also} (está en '{others[0].name}', "
                    f"{self._elsewhere(others)}). Agrega '{self.profile}' al profile de ese [[joints]], o ponle al marco "
                    f"los mismos perfiles")
        near = _hint(f.joint, self.groups)
        if near is not None:
            return f"{text}{self.note}. {_meant(f.joint, near)}"
        return (f"{text}{self.note}. " + (f"Articulaciones declaradas: {_some(self.groups)}" if self.groups else
                                          f"Declara su grupo con [[joints]], ej. names = [\"{_clip(f.joint)}\"]"))

    def _topics(self) -> None:
        moved = {f.topic: f for f in self.frames if f.kind == "topic"}
        for i, t in self.topics:
            place = self.places.at("topic", i) if self.places is not None else ""
            f = moved.get(t.name)
            if f is not None and t.type and t.type not in POSE_TYPES and self.mine(t, f):
                raise ConfigError(f"{f.place}el marco {_q(f.name)} dice topic = \"{t.name}\", y [[topic]] '{t.name}' dice "
                                  f"type = \"{_clip(t.type)}\"{self.when(f, t)}. La pose de un marco llega en "
                                  f"{_types()}: corrige el type, o usa otro topic")
            if f is not None and t.frame and self.mine(t, f):    # §5.2: su parent ya dice respecto a qué se mide
                whose = f", línea {f.line}" if f.line else ""
                raise ConfigError(f"{place}el topic '{t.name}' no puede llevar frame{self.when(t, f)}: mueve al marco "
                                  f"{_q(f.name)} ([[frame]]{whose}) y se mide respecto a su padre, {_q(f.parent)}. Quita "
                                  f"la línea frame = \"{_clip(t.frame, 80)}\" de este [[topic]]")
            if not t.frame or t.frame in self.by_name or not self.mine(t):
                continue
            if t.frame in self.out:
                raise ConfigError(self._left_out(f"{place}el topic '{t.name}' dice frame =", t.frame))
            text = f"{place}el topic '{t.name}' dice frame = \"{_clip(t.frame, 80)}\", que no está en [[frame]]"
            others = [o for o in self.declared if o.name == t.frame]
            if others:
                raise ConfigError(f"{text} en el perfil '{self.profile}'{self.also} (está en: {self._elsewhere(others)}). "
                                  f"Agrega '{self.profile}' al profile de ese marco, o ponle al topic los mismos perfiles")
            near = _hint(t.frame, self.by_name)
            raise ConfigError(f"{text}{self.note}. " + (
                _meant(t.frame, near) if near is not None else
                f"Marcos declarados: {_some(self.by_name)}" if self.by_name else
                f"Declara el marco, ej.\n\n  [[frame]]\n  name = \"{_clip(t.frame, 80)}\""))

    def warnings(self) -> list[str]:
        """Lo que falta y no impide arrancar: los marcos cuya articulación no tiene quien diga dónde está (el grupo no
        declara su state, o la articulación del modelo no está en ninguno), y los del modelo que quedan fuera o sueltos."""
        blind: dict[str, list[str]] = {}
        lost: dict[str, list[str]] = {}              # articulación del modelo → sus marcos
        for f in self.frames:
            if f.kind != "joint":
                continue
            if f.joint not in self.groups:
                lost.setdefault(f.joint, []).append(f.name)
            elif not self.groups[f.joint].state:
                blind.setdefault(self.groups[f.joint].name, []).append(f.name)
        out = [f"[[joints]] '{group}' no tiene state, y sus articulaciones mueven marcos ({_some(names)}): nadie va a "
               f"saber dónde están. Agrega state = \"/{group}/estado\", el topic de su JointState"
               for group, names in blind.items()]
        if lost:
            out.append(f"estas articulaciones del modelo no están en ningún [[joints]] del perfil '{self.profile}': "
                       f"{_some(lost)}. Nadie va a saber dónde están los marcos que mueven "
                       f"({_some(n for names in lost.values() for n in names)}) ni lo que cuelga de ellos. Agrégalas a "
                       f"names de un [[joints]] con state, el topic de su JointState")
        if self.free:
            first = self.free[0]
            out.append(f"del modelo, se {'mueve libre' if len(self.free) == 1 else 'mueven libres'} "
                       f"{_some(f.name for f in self.free)}, y ningún [[frame]] dice con qué topic: "
                       f"{'queda como otra raíz' if len(self.free) == 1 else 'quedan como otras raíces'}, sin camino hasta "
                       f"{_q(first.parent)}. Para decirlo: [[frame]] con name = \"{_clip(first.name, 80)}\", parent (ej. "
                       f"\"{_clip(first.parent, 80)}\") y topic (ej. \"/odom\")")
        out += self._unused_joints()
        for f in self.frames:
            urdf = self.source is not None and self.source.format == "urdf"      # (en MuJoCo es "world", que no se mueve)
            if urdf and f.parent and f.kind == "fixed" and not f.written and f.name in self.model and \
                    not self.model[f.name].parent:
                out.append(f"{f.place}{_q(f.name)}, la raíz del modelo del robot, queda fija en {_q(f.parent)}: si el robot "
                           f"se mueve, nadie se va a enterar. Agrega topic = \"/…\", por donde llega su pose ({_types()}); "
                           f"o, si está atornillada ahí, dilo con xyz = [0, 0, 0]")
        causes: dict[str, list[str]] = {}
        for name, (_, cause) in self.out.items():
            causes.setdefault(cause.name, []).extend([name] if name != cause.name else [])
        for name in list(causes)[:_OUT_SHOWN]:
            also = f", con lo que cuelga de él ({_some(causes[name])})" if causes[name] else ""
            f = self.out[name][0]
            out.append(f"{f.place}el marco {_q(name)} del modelo queda fuera de /frames{also}: {f.problem}")
        if len(causes) > _OUT_SHOWN:
            rest = [n for n, (_, cause) in self.out.items() if cause.name in list(causes)[_OUT_SHOWN:]]
            out.append(f"y {len(rest)} más quedan fuera de /frames, porque no caben en \"una parte fija y un eje\" o "
                       f"cuelgan de uno que no cabe: {_some(rest, _REST_SHOWN)}. Al declarar los de arriba, sale el aviso "
                       f"completo de los que siguen")
        return out

    def _unused_joints(self) -> list[str]:
        """Las articulaciones que están en [[joints]] y en el modelo, y ya no mueven ningún marco porque un [[frame]]
        reemplazó al que movían. No cuentan los que quedaron fuera, que ya tienen su aviso, ni los que ahora salen de un
        topic, que se siguen moviendo."""
        moving = {f.joint for f in self.frames if f.kind == "joint"}
        lost: dict[str, list[str]] = {}
        for j in self.source.joint_info if self.source is not None else ():
            if j.name not in self.groups or j.name in moving:
                continue
            frames = [f.name for f in self.model.values() if f.joint == j.name or (f.name == j.frame and not f.joint)]
            still = [n for n in frames if n in self.here and n not in self.out and self.here[n].kind != "topic"]
            if still:                                # (varios, si otros la imitan: basta con decir uno)
                lost.setdefault(still[0], []).append(j.name)
        out = []
        for name, joints in lost.items():
            f = self.here[name]
            who, are, move, turn = (("las articulaciones", "están", "mueven", "muevan") if len(joints) > 1 else
                                    ("la articulación", "está", "mueve", "mueva"))
            how = f"que se mueve solo con {_q(f.joint)}" if f.kind == "joint" else "que está fijo"
            fix = (f"escribe joint = \"{_clip(joints[0])}\" en ese [[frame]]" if f.kind != "joint" and len(joints) == 1 else
                   f"declara otro [[frame]] por cada una (joint, joint_type y axis) entre {_q(name)} y su padre")
            out.append(f"{f.place}{who} {_some(map(_q, joints))} {are} en [[joints]] y en el modelo, y ya no {move} ningún "
                       f"marco: este [[frame]] reemplazó a {_q(name)}, {how}. Si se {move}, ni {_q(name)} ni lo que cuelga "
                       f"de él se enteran. Para que lo {turn}, {fix}")
        return out


# --- El arranque ------------------------------------------------------------------------------------------------

def taken_lines(frames: Sequence[FrameConfig]) -> list[str]:
    """Para el arranque de agmen run: qué tomó del modelo cada [[frame]] que lo corrige y no lo escribió todo (§5.2)."""
    return [f"marco corregido, {f.taken}" for f in frames if f.taken]


def frames_line(frames: Sequence[FrameConfig]) -> str:
    """La línea de los marcos en el arranque de agmen run: cuántos, las raíces y qué los mueve."""
    roots = [f.name for f in frames if not f.parent]
    topics = [f.topic for f in frames if f.kind == "topic"]
    n_joints = sum(f.kind == "joint" for f in frames)
    n_fixed = len(frames) - len(roots) - len(topics) - n_joints
    parts = [f"marcos: {len(frames)} ({'raíz' if len(roots) == 1 else 'raíces'} {_some(roots, 4)})"]
    if topics:
        parts.append(f"{len(topics)} por topic ({_some(topics, 4)})")
    if n_joints:
        parts.append(f"{n_joints} por articulación")
    if n_fixed:
        parts.append(f"{n_fixed} fijo{'s' if n_fixed > 1 else ''}")
    return " · ".join(parts)
