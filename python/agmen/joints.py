"""agmen.joints — estado y comando de N articulaciones (RFC 0013 §3.4, D5 = f, D7 = a).

El número de articulaciones es parte del tipo: `JointState[12]` es la clase del
mensaje para 12 articulaciones (la misma clase cada vez que la pides). Se usan
desde `agmen.msgs`:

    from agmen.msgs import JointCommand, JointState

    Cmd = JointCommand[12]                       # el tipo para 12 articulaciones
    pub = node.publisher(Cmd, "/patas/cmd")
    pub.publish(Cmd(position=objetivo))          # lo demás, por defecto (NaN o 0)

    @node.on(JointState[12], "/patas/estado")
    def estado(s): ...

Es el mismo tipo en la red que `agmen::msgs::JointState<12>` de
`<agmen/joints.hpp>` y que un `.agmen` con
`message JointState { f32[12] position; f32[12] velocity; f32[12] effort }`:
el mismo texto canónico, el mismo schema_id y los mismos bytes
(tests/vectors/joints.txt). Los valores por defecto viven aquí y en el header
de C++, y no viajan.

Con NumPy: `agmen.msgs.types(numpy=True).JointState[12]` recibe los arreglos
como numpy.ndarray de solo lectura, sin copiar (como agmen.load(..., numpy=True)).

Quien aplica el comando (el driver o el puente del simulador) cambia los NaN de
kp y kd por las ganancias de [[joints]] con gains() (RFC 0013 §5.1, B2):

    from agmen.msgs import JointCommand, gains

    g = gains("/patas/cmd", 12)                  # las de robot.toml, que pasa agmen run
    cmd = g.fill(cmd)                            # sin NaN en kp ni en kd

Unidades (RFC 0013 §3.2): giratorias en rad, rad/s y N·m; lineales en m, m/s y
N. Lo que no se mide o no se manda va en NaN: nunca se inventa un valor.
"""

from __future__ import annotations

import math
import numbers
import operator
import os
import re
import struct
import sys
import threading
from dataclasses import dataclass, field, make_dataclass

from . import schema, wire

MAX_PAYLOAD = wire.MAX_DATAGRAM - 64       # lo que cabe en un datagrama UDP, menos el sobre (como agmen gen)

# nombre → (campos en orden con su valor por defecto, qué significan). NaN: "no se mide" / "no se manda".
_KINDS: dict[str, tuple[tuple[tuple[str, float], ...], str]] = {
    "JointState": (
        (("position", math.nan), ("velocity", math.nan), ("effort", math.nan)),
        "Estado de {n} articulaciones: lo que se mide. {size} bytes.\n\n"
        "position: rad (o m); velocity: rad/s (o m/s); effort: N·m (o N). NaN = no se mide.",
    ),
    "JointCommand": (
        (("position", math.nan), ("velocity", 0.0), ("effort", 0.0), ("kp", math.nan), ("kd", math.nan)),
        "Comando de {n} articulaciones (el de cinco números, RFC 0013 D7). {size} bytes.\n\n"
        "Quien lo recibe aplica, por articulación: par = kp·(position − q) + kd·(velocity − dq) + effort.\n"
        "position: objetivo en rad (o m), NaN = sin objetivo de posición; velocity: objetivo en rad/s\n"
        "(o m/s), 0 por defecto; effort: par en N·m (o fuerza en N) que se suma directo, 0 por defecto;\n"
        "kp en N·m/rad y kd en N·m·s/rad, NaN = las declaradas para el grupo ([[joints]]).\n"
        "Los ceros no son un valor por defecto: kp = kd = 0 es par puro, y un robot de patas se cae.",
    ),
}


def max_joints(name: str) -> int:
    """El N más grande con el que el mensaje cabe en un paquete UDP (5453 en JointState, 3272 en JointCommand)."""
    return min(MAX_PAYLOAD // (4 * len(_KINDS[name][0])), schema.MAX_ARRAY)


def schema_body(name: str, n: int) -> str:
    """El texto canónico sin el prefijo: "JointState{f32[12] position;f32[12] velocity;f32[12] effort}"."""
    return name + "{" + ";".join(f"f32[{n}] {f}" for f, _ in _KINDS[name][0]) + "}"


def _check_n(name: str, n) -> int:
    try:
        if isinstance(n, bool):                 # True sería 1: no es un número de articulaciones
            raise TypeError
        n = operator.index(n)                   # int, o numpy.int64 y parecidos; 12.0 o "12", no
    except TypeError:
        raise TypeError(f"{name}[n]: n es cuántas articulaciones y debe ser un entero (ej. {name}[12]); "
                        f"llegó {n!r}") from None
    top = max_joints(name)
    if not 1 <= n <= top:
        size = 4 * len(_KINDS[name][0])
        raise schema.SchemaError(f"{name}[{n}]: n va de 1 a {top} ({name} mide {size}·n bytes y en un paquete "
                                 f"UDP caben {MAX_PAYLOAD}). Con más articulaciones, repártelas en varios "
                                 f"grupos (un topic por grupo)")
    return n


_TYPES: dict[tuple[str, int, bool], type] = {}
# Crear y guardar una clase va con candado: si dos hilos piden JointState[12] por primera vez a la
# vez, los dos reciben LA MISMA clase (si no, `is`, isinstance y pickle fallarían entre hilos).
_TYPES_LOCK = threading.Lock()


def joint_type(name: str, n, numpy: bool = False) -> type:
    """La clase de `name` ("JointState" o "JointCommand") con n articulaciones. La misma cada vez,
    también entre hilos."""
    n = _check_n(name, n)
    key = (name, n, bool(numpy))
    cls = _TYPES.get(key)                   # lo de siempre: ya existe, sin esperar el candado
    if cls is None:
        with _TYPES_LOCK:
            cls = _TYPES.get(key)           # otro hilo pudo crearla mientras esperábamos
            if cls is None:
                cls = _TYPES[key] = _make(name, n, bool(numpy))
    return cls


def _default(value: float, n: int):
    if math.isnan(value):
        # Un NaN nuevo en cada instancia (como el código de agmen gen): con uno compartido, Python 3.11
        # y 3.12 dirían que dos mensajes recién creados son iguales (las listas miran primero si es el
        # mismo objeto); C++ y 3.13, que no.
        return field(default_factory=lambda: [float("nan") for _ in range(n)])
    return field(default_factory=lambda: [value] * n)


def _make(name: str, n: int, numpy: bool) -> type:
    fields, doc = _KINDS[name]
    names = [f for f, _ in fields]
    size = 4 * len(fields) * n

    def __post_init__(self):
        # Una lista o un arreglo de otra longitud se dice aquí, al construir, y no hasta publicar.
        for f in names:
            v = getattr(self, f)
            try:
                if isinstance(v, (str, bytes, bytearray, dict, set, frozenset)):
                    raise TypeError                # tienen len(), pero no son n números en orden
                got = len(v)
            except TypeError:
                raise schema.SchemaError(f"{type(self).__qualname__}: '{f}' debe ser una lista o un arreglo de "
                                         f"{n} números (uno por articulación); llegó {v!r}") from None
            if got != n:
                raise schema.SchemaError(f"{type(self).__qualname__}: '{f}' debe tener {n} elementos (uno por "
                                         f"articulación), tiene {got}")

    def __reduce__(self):
        # pickle no encuentra por nombre una clase armada en ejecución: se rearma con joint_type(name, n).
        return (_rebuild, (name, n, numpy, tuple(getattr(self, f) for f in names)))

    @classmethod
    def from_dict(cls, d: dict):
        return cls(**{f: d[f] for f in names})

    @classmethod
    def decode_payload(cls, payload):
        cls.check_payload_size(payload, cls.LAYOUT.size)
        # numpy=True: los arreglos son numpy.ndarray de solo lectura que apuntan a los bytes, sin copiar.
        return cls.from_dict(cls.LAYOUT.decode(payload, numpy=True) if numpy else cls.LAYOUT.unpack(payload))

    body = schema_body(name, n)
    cls = make_dataclass(
        name,
        [(f, list, _default(v, n)) for f, v in fields],
        bases=(wire.Message,),
        namespace={"SCHEMA": body, "N": n, "__post_init__": __post_init__, "__reduce__": __reduce__,
                   "from_dict": from_dict, "decode_payload": decode_payload,
                   "__doc__": doc.format(n=n, size=size) + f"\n\nagmen/1 {body}"},
    )
    cls.__module__ = "agmen.msgs"
    cls.__qualname__ = f"{name}[{n}]"
    return cls


def _rebuild(name: str, n: int, numpy: bool, values: tuple):
    cls = joint_type(name, n, numpy)
    return cls(**dict(zip([f for f, _ in _KINDS[name][0]], values, strict=True)))


class JointFamily:
    """`JointState` o `JointCommand` sin número: todavía no es un tipo de mensaje.
    `JointState[12]` da la clase para 12 articulaciones."""

    __slots__ = ("_name", "_numpy")

    def __init__(self, name: str, numpy: bool = False) -> None:
        object.__setattr__(self, "_name", name)
        object.__setattr__(self, "_numpy", numpy)

    def __getitem__(self, n) -> type:
        return joint_type(self._name, n, self._numpy)

    def _hint(self) -> str:
        return (f"{self._name} sin número no es un tipo de mensaje: escribe {self._name}[12] (12 = cuántas "
                f"articulaciones; el número es parte del tipo, RFC 0013 D5)")

    def __getattr__(self, attr: str):
        if attr.startswith("__") and attr.endswith("__"):
            raise AttributeError(attr)        # lo que buscan copy, inspect y compañía: que siga su camino
        # Publisher, Subscriber y node.on leen LAYOUT, NAME, SCHEMA_ID...: aquí se dice qué hacer.
        raise TypeError(self._hint())

    def __setattr__(self, attr: str, value) -> None:
        raise TypeError(self._hint())

    def __call__(self, *args, **kwargs):
        raise TypeError(self._hint())

    def __instancecheck__(self, obj) -> bool:
        """isinstance(m, JointState): ¿es un JointState de cualquier N?"""
        return self.__subclasscheck__(type(obj))

    def __subclasscheck__(self, cls) -> bool:
        return any(c is cls for (k, _, _), c in list(_TYPES.items()) if k == self._name)

    def __repr__(self) -> str:
        return f"agmen.msgs.{self._name}  (escribe {self._name}[N], N = cuántas articulaciones)"

    def __reduce__(self):
        return (JointFamily, (self._name, self._numpy))


JointState = JointFamily("JointState")
JointCommand = JointFamily("JointCommand")


# --- Las ganancias de [[joints]] (RFC 0013 §5.1, B2) -------------------------------------------------
#
# agmen run (y agmen agent) pone en cada nodo que lanza la variable de entorno AGMEN_JOINT_GAINS, con los
# [[joints]] con `command` del perfil activo. Es interna, entre agmen run y la biblioteca: no es un formato
# de la red. La misma gramática está en include/agmen/gains.hpp, y las dos se prueban con los mismos textos
# (tests/vectors/ganancias.txt):
#
#   valor  = "-"                          ; lo lanzó agmen run y no hay ningún [[joints]] con command
#          / grupo *( ";" grupo )
#   grupo  = topic "=" n ":" lista ":" lista     ; el command, cuántas articulaciones, kp y kd
#   topic  = un topic válido (hubproto.check_topic): solo letras, dígitos, "_" y "/", que en las líneas del hub
#            tampoco llevan "%XX"
#   n      = de 1 a 3272, en decimal y sin ceros a la izquierda
#   lista  = ""                           ; robot.toml no declara esa ganancia
#          / f32                          ; la misma para todas
#          / f32 *( "," f32 )             ; una por articulación (n números)
#   f32    = 8 dígitos hexadecimales en minúsculas: los bits del f32 (finito y ≥ 0)
#
# Los bits y no "0.5": los dos lenguajes leen el mismo f32, sin redondeos ni locale. Ejemplo, 20 y 0.5 para 12:
#
#   /patas/cmd=12:41a00000:3f000000
#
# Sin la variable (o vacía: en Windows es lo mismo), al nodo no lo lanzó agmen run.

GAINS_ENV = "AGMEN_JOINT_GAINS"
# En Windows una variable no pasa de 32 767 caracteres, contando `NOMBRE=` y el nulo del final.
GAINS_MAX = 32767 - len(GAINS_ENV) - 2
_F32_MAX = 3.4028234663852886e38   # el f32 finito más grande
_GAIN_KEYS = ("kp", "kd")
_N_RE = re.compile(r"[1-9][0-9]{0,3}")
_BITS_RE = re.compile(r"[0-9a-f]{8}")
_GAINS_SAID: dict[tuple[int, str], object] = {}    # (pid, línea) de lo que ya se dijo
_GAINS_SAID_MAX = 256                              # al llenarse se olvida: una línea se puede repetir, nunca callar


class GainsError(ValueError):
    """No se pueden dar las ganancias de un topic: el texto dice por qué y qué hacer."""


def format_gains(groups) -> str:
    """El valor de AGMEN_JOINT_GAINS: `groups` son (topic, n, kp, kd), con kp y kd de n números o None."""
    def values(v) -> str:
        if v is None:
            return ""
        bits = [struct.pack(">f", x).hex() for x in v]
        return bits[0] if all(b == bits[0] for b in bits) else ",".join(bits)

    return ";".join(f"{topic}={n}:{values(kp)}:{values(kd)}" for topic, n, kp, kd in groups) or "-"


def parse_gains(text: str) -> dict[str, tuple[int, tuple[float, ...] | None, tuple[float, ...] | None]]:
    """El valor de AGMEN_JOINT_GAINS → {topic: (n, kp, kd)}. GainsError si está mal escrito (se revisa entero)."""
    from . import hubproto as hp

    def bad(problem: str) -> GainsError:
        return GainsError(f"la variable de entorno {GAINS_ENV} está mal escrita: {problem}. La pone agmen run en cada "
                          f"nodo que lanza: no la escribas a mano. Arreglo: quítala de tu entorno, o lanza el nodo con "
                          f"agmen run (con la misma versión de Agmen que usa el nodo)")

    if text == "-":
        return {}
    out: dict[str, tuple] = {}
    for i, group in enumerate(text.split(";"), start=1):
        topic, eq, rest = group.partition("=")
        parts = rest.split(":")
        if not eq or len(parts) != 3:
            raise bad(f"el grupo {i} no es topic=n:kp:kd")
        try:
            hp.check_topic(topic)
        except hp.ProtocolError:
            raise bad(f"el topic del grupo {i} no es válido") from None
        if topic in out:
            raise bad(f"el topic del grupo {i} está repetido")
        if not _N_RE.fullmatch(parts[0]) or int(parts[0]) > max_joints("JointCommand"):
            raise bad(f"la n del grupo {i} no es un entero de 1 a {max_joints('JointCommand')}")
        n = int(parts[0])
        lists = []
        for key, field_text in zip(_GAIN_KEYS, parts[1:], strict=True):
            if not field_text:
                lists.append(None)
                continue
            values = []
            for bits in field_text.split(","):
                x = struct.unpack(">f", bytes.fromhex(bits))[0] if _BITS_RE.fullmatch(bits) else math.nan
                if not math.isfinite(x) or math.copysign(1.0, x) < 0:
                    raise bad(f"el {key} del grupo {i} no es válido (cada número son los 8 dígitos hexadecimales de un "
                              f"f32 finito y ≥ 0)")
                values.append(x)
            if len(values) not in (1, n):
                raise bad(f"el {key} del grupo {i} trae {len(values)} números y su n es {n}")
            lists.append(tuple(values * n if len(values) == 1 else values))
        out[topic] = (n, *lists)
    return out


def _short(value) -> str:
    """repr, acotado, para un error."""
    try:
        text = repr(value)
    except ValueError:                      # un entero de más de 4300 dígitos
        text = "un entero enorme"
    return text if len(text) <= 40 else text[:39] + "…"


def _has_mask(v) -> bool:
    """¿Es un arreglo con máscara (np.ma), o trae alguno dentro? NumPy la pierde sin avisar al copiarlo a otro arreglo,
    y al motor le llegaría justo lo que se descartó."""
    if "numpy.ma" not in sys.modules:
        return False                        # nadie usa máscaras en este programa: fill() no paga nada
    if schema.is_masked(v):
        return True
    many = isinstance(v, (list, tuple)) or (getattr(v, "dtype", None) == object and v.ndim > 0)
    return many and any(type(x) is not float and schema.is_masked(x) for x in v)


def _fallback(key: str, value, n: int, where: str) -> tuple[float, ...] | None:
    """Las ganancias del driver: None, un número ≥ 0 para todas o una lista con uno por articulación."""
    if value is None:
        return None

    def bad(problem: str) -> GainsError:
        return GainsError(f"{where}: el {key} del driver no vale: {problem}. Es un número ≥ 0 para todas las "
                          f"articulaciones o una lista con uno por articulación ({n} en total)")

    def number(v, label: str) -> float:
        if isinstance(v, bool) or not isinstance(v, numbers.Real):      # int, float y los números de NumPy
            raise bad(f"{label} = {_short(v)} no es un número")
        try:
            x = float(v)
        except OverflowError:
            raise bad(f"{label} es un entero que no cabe en un f32 (máximo {_F32_MAX:g})") from None
        if not math.isfinite(x):
            raise bad(f"{label} = {x:g} no es un número finito")
        if x < 0:
            raise bad(f"{label} = {x:g} es negativo")
        if x > _F32_MAX:
            raise bad(f"{label} = {x:g} no cabe en un f32 (máximo {_F32_MAX:g})")
        return struct.unpack("<f", struct.pack("<f", x))[0] + 0.0       # como queda en el comando; -0.0 es 0.0

    if _has_mask(value):
        raise bad("trae una máscara (np.ma), y una ganancia no puede faltar")
    if isinstance(value, (str, bytes, bytearray, dict, set, frozenset)) or not hasattr(value, "__len__") \
            or getattr(value, "shape", None) == ():
        return (number(value, key),) * n
    if len(value) != n:
        raise bad(f"la lista tiene {len(value)} y las articulaciones son {n}")
    return tuple(number(v, f"{key}[{i}]") for i, v in enumerate(value))


def _show_gain(key: str, values: tuple[float, ...]) -> str:
    if all(v == values[0] for v in values):
        return f"{key} {values[0]:g}"
    return f"{key} por articulación ({min(values):g} a {max(values):g})"


@dataclass(frozen=True, slots=True)
class JointGains:
    """Las ganancias de un grupo, una por articulación (ver gains). Los números son los del f32 del comando."""
    kp: tuple[float, ...]        # N·m/rad (o N/m)
    kd: tuple[float, ...]        # N·m·s/rad (o N·s/m)

    def fill(self, cmd):
        """Un JointCommand nuevo, de la misma clase que `cmd`, con cada NaN de kp y kd cambiado por la ganancia de
        esa articulación. Lo demás queda igual (un NaN en position quiere decir "sin objetivo de posición"). Un campo
        con máscara (np.ma) es un GainsError: lo que no se manda va en NaN."""
        n = len(self.kp)
        cls = type(cmd)

        def number(x, label: str):
            try:
                math.isnan(x)                # lo que se puede leer como número (como al publicar): un None o un texto, no
            except (TypeError, ValueError, OverflowError):
                raise GainsError(f"fill: {label} = {_short(x)} no es un número válido") from None
            return x

        if getattr(cls, "SCHEMA", None) != schema_body("JointCommand", n):
            raise GainsError(f"fill: se esperaba un JointCommand[{n}] (las ganancias son de {n} articulaciones); llegó "
                             f"{cls.__qualname__}")
        np = sys.modules.get("numpy")
        fields = {}
        for name, _ in _KINDS["JointCommand"][0]:
            v = getattr(cmd, name)
            own = getattr(self, name) if name in _GAIN_KEYS else None
            # Se revisa aquí: los campos se pueden cambiar después de crear el mensaje, y crear uno solo mira el largo.
            array = np is not None and isinstance(v, np.ndarray)
            if _has_mask(v):
                from . import arrow

                raise GainsError(f"fill: '{name}': " + arrow.mask_text(
                    f"En un comando, lo que no se manda va en nan: {arrow.fill_nan(v)}"))
            if isinstance(v, (str, bytes, bytearray, dict, set, frozenset)) or not hasattr(v, "__len__") \
                    or (array and (v.ndim != 1 or v.dtype.kind not in "fiubO")):
                got = f"un arreglo de {v.dtype} de forma {v.shape}" if array else _short(v)
                raise GainsError(f"fill: '{name}' debe ser una lista o un arreglo de {n} números (uno por "
                                 f"articulación); llegó {got}")
            if len(v) != n:
                raise GainsError(f"fill: '{name}' debe tener {n} elementos (uno por articulación), tiene {len(v)}")
            if array and v.dtype.kind != "O":     # (uno de objetos, como una lista)
                fields[name] = v.copy() if own is None else np.where(np.isnan(v), np.asarray(own, dtype=v.dtype), v)
            elif own is None:
                fields[name] = [number(x, f"{name}[{i}]") for i, x in enumerate(v)]
            else:
                fields[name] = [own[i] if math.isnan(number(x, f"{name}[{i}]")) else x for i, x in enumerate(v)]
        return cls(**fields)


def gains(topic: str, n: int, *, kp=None, kd=None) -> JointGains:
    """Las ganancias de las `n` articulaciones que reciben sus comandos en `topic` (RFC 0013 §5.1, B2), para el
    driver o el puente del simulador: con ellas se cambian los NaN de kp y kd de cada comando.

        g = gains("/patas/cmd", 12)                    # las de [[joints]] en robot.toml
        g = gains("/patas/cmd", 12, kp=20, kd=0.5)     # con las del driver de respaldo (número o lista)
        cmd = g.fill(cmd)

    Primero, las de [[joints]] (las pasa agmen run); la que [[joints]] no declara sale del respaldo. kp y kd se
    resuelven por separado. Dice una línea con las que aplica y de dónde salen; la misma no se repite, pero si otra
    llamada aplica otras en ese topic, también se dice. Sin [[joints]] ni respaldo, GainsError: nunca ceros
    (kp = kd = 0 es par puro, y un robot de patas se cae)."""
    from . import hubproto as hp

    n = _check_n("JointCommand", n)
    if not isinstance(topic, str):
        raise GainsError(f"gains(topic, n): topic es un texto, ej. \"/patas/cmd\"; llegó {topic!r}")
    try:
        hp.check_topic(topic)
    except hp.ProtocolError as e:
        raise GainsError(str(e)) from None
    where = f"ganancias de '{topic}'"
    backup = {"kp": _fallback("kp", kp, n, where), "kd": _fallback("kd", kd, n, where)}   # se revisa aunque no se use

    text = os.environ.get(GAINS_ENV, "")
    declared: dict[str, tuple[float, ...] | None] = {"kp": None, "kd": None}
    # Por qué no hay ganancias de [[joints]], y qué hacer para que las haya.
    if not text:
        why = "a este nodo no lo lanzó agmen run, que es quien le pasa las de [[joints]]"
        fix = "lánzalo con agmen run y declara kp y kd en el [[joints]] de ese topic"
    else:
        group = parse_gains(text).get(topic)
        if group is None:
            why = f"ningún [[joints]] de este perfil de robot.toml tiene command = \"{topic}\""
            fix = "declara kp y kd en un [[joints]] con ese command"
        else:
            if group[0] != n:
                raise GainsError(f"{where}: el número de articulaciones no coincide: este nodo usa {n} y el [[joints]] "
                                 f"de ese topic en robot.toml nombra {group[0]}. Corrige el número en el nodo, o names "
                                 f"en robot.toml")
            declared["kp"], declared["kd"] = group[1:]
            absent = [k for k in _GAIN_KEYS if declared[k] is None]
            why = f"el [[joints]] de ese topic no declara {' ni '.join(absent)}"
            fix = f"declara {' y '.join(absent)} en ese [[joints]]"

    missing = [k for k in _GAIN_KEYS if declared[k] is None and backup[k] is None]
    if missing:
        raise GainsError(f"{where}: no hay {' ni '.join(missing)}: {why}, y el driver no dio respaldo para "
                         f"{' ni '.join(missing)}. Arreglo: {fix}, o pasa a esta función lo que usa el driver "
                         f"({' y '.join(missing)}). Agmen no pone ceros: kp = kd = 0 es par puro, y un robot de patas "
                         f"se cae")
    used = {k: declared[k] if declared[k] is not None else backup[k] for k in _GAIN_KEYS}
    mine = [k for k in _GAIN_KEYS if declared[k] is None]             # las que salen del driver
    shown = {k: _show_gain(k, used[k]) for k in _GAIN_KEYS}
    source = "de [[joints]] en robot.toml"
    if not mine:
        line = f"[agmen] {where}: {shown['kp']}, {shown['kd']} ({source})"
    else:
        if len(mine) == 2:
            what = f"{shown['kp']}, {shown['kd']} (del driver: {why})"
        else:
            what = ", ".join(f"{shown[k]} ({f'del driver: {why}' if k in mine else source})" for k in _GAIN_KEYS)
        line = f"[agmen] ⚠ {where}: {what}. Para que el simulador y el robot usen las mismas, {fix}"
    if len(_GAINS_SAID) >= _GAINS_SAID_MAX:
        _GAINS_SAID.clear()
    token = object()                      # setdefault es atómico: dos hilos a la vez no la dicen dos veces
    if _GAINS_SAID.setdefault((os.getpid(), line), token) is token:
        print(line, file=sys.stderr, flush=True)
    return JointGains(used["kp"], used["kd"])

__all__ = ["GainsError", "JointCommand", "JointFamily", "JointGains", "JointState", "MAX_PAYLOAD", "gains",
           "joint_type", "max_joints", "schema_body"]
