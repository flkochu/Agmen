"""agmen.frames_math — las cuentas de los marcos de referencia (RFC 0013 §3.6 a §3.8). Funciones puras: ni red, ni
hilos, ni reloj. Lo usan `agmen frame` y la biblioteca de marcos (agmen.frames).

Convenciones (§3.2): metros y radianes, ejes de mano derecha, y una rotación es (x, y, z, w), con w al final.

`Rigid(translation, rotation)` es la pose de un marco (el hijo) visto desde otro (el padre), y también lo que lleva
los puntos del hijo al padre: `apply(padre_desde_hijo, punto_del_hijo)` → el mismo punto, visto desde el padre.

    tree = Tree(mensaje_de_/frames)
    path = tree.path("camara", "odom")          # FrameError (reason, text) si no se puede
    path.topics                                 # lo único que hay que escuchar
    r = path.resolve({"base_link": pose_of(odometria), "FR_hip": 0.3})    # odom ← camara
"""

from __future__ import annotations

import difflib
import math
import unicodedata
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import cached_property
from typing import NamedTuple

FIXED, TOPIC, JOINT = 0, 1, 2                    # FrameKind (agmen/msgs.agmen)
REVOLUTE, PRISMATIC = 0, 1                       # JointType
QUAT_TOLERANCE = 1e-3                            # cuánto puede apartarse de 1 la longitud de un cuaternión (§3.7)

Vector = tuple[float, float, float]
Rotation = tuple[float, float, float, float]     # x, y, z, w


class Rigid(NamedTuple):
    """Una pose, o una transformación: primero gira (rotation) y después se mueve (translation)."""
    translation: Vector = (0.0, 0.0, 0.0)
    rotation: Rotation = (0.0, 0.0, 0.0, 1.0)


IDENTITY = Rigid()


class FrameError(Exception):
    """Una consulta que no se puede contestar: `reason` es uno de los motivos de §3.8 y `text` dice qué hacer."""

    def __init__(self, reason: str, text: str) -> None:
        super().__init__(f"{reason}: {text}")
        self.reason, self.text = reason, text


class BadSample(ValueError):
    """Una pose, una articulación o un marco con números que no valen (NaN, un cuaternión que no mide 1...)."""


# --- Rotaciones y transformaciones ------------------------------------------------------------------------------

def unit(v: Sequence[float]) -> tuple:
    """El mismo vector (o cuaternión), con longitud 1. BadSample si es cero o no es finito."""
    length = math.hypot(*v)
    if 1e-100 < length < 1e100:                              # lo de siempre
        return tuple([x / length for x in v])
    top = max(abs(x) for x in v)
    if not (0.0 < top < math.inf) or any(x != x for x in v):      # (max() con un NaN puede callarlo)
        raise BadSample(f"{tuple(v)} no se puede llevar a longitud 1")
    scaled = [x / top for x in v]
    length = math.hypot(*scaled)
    return tuple(x / length for x in scaled)


def multiply(a: Rotation, b: Rotation) -> Rotation:
    """a · b: primero el giro b y después el giro a, como con matrices."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotate(q: Rotation, v: Sequence[float]) -> Vector:
    """El vector `v` girado por `q` (que mide 1)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def about(axis: Sequence[float], angle: float) -> Rotation:
    """El giro de `angle` radianes alrededor de `axis` (mano derecha)."""
    x, y, z = unit(axis)
    s = math.sin(angle / 2)
    return (x * s, y * s, z * s, math.cos(angle / 2))


def compose(a: Rigid, b: Rigid) -> Rigid:
    """a · b. Con a = abuelo ← padre y b = padre ← hijo, da abuelo ← hijo."""
    x, y, z = rotate(a.rotation, b.translation)
    return Rigid((a.translation[0] + x, a.translation[1] + y, a.translation[2] + z),
                 multiply(a.rotation, b.rotation))


def inverse(t: Rigid) -> Rigid:
    """De hijo → padre a padre → hijo."""
    x, y, z, w = t.rotation
    back = (-x, -y, -z, w)
    px, py, pz = rotate(back, t.translation)
    return Rigid((-px, -py, -pz), back)


def apply(t: Rigid, point: Sequence[float]) -> Vector:
    """Un punto del hijo, visto desde el padre."""
    x, y, z = rotate(t.rotation, point)
    return (t.translation[0] + x, t.translation[1] + y, t.translation[2] + z)


def slerp(a: Rotation, b: Rotation, u: float) -> Rotation:
    """El giro que está a `u` (0 a 1) del camino más corto de `a` a `b`, a velocidad constante (§3.8). `q` y `−q` son la
    misma rotación: si vienen con signos contrarios, se le cambia a `b`. A media vuelta exacta hay dos caminos igual de
    cortos: va por el de los signos que traen."""
    if sum(x * y for x, y in zip(a, b)) < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
    # El ángulo sale de la suma y la resta, no de un arco coseno: así no pierde cifras con dos giros casi iguales.
    angle = 2.0 * math.atan2(math.hypot(*(y - x for x, y in zip(a, b))), math.hypot(*(y + x for x, y in zip(a, b))))
    s = math.sin(angle)
    if s < 1e-12:                                            # el mismo giro
        return a
    ka, kb = math.sin((1.0 - u) * angle) / s, math.sin(u * angle) / s
    return unit([ka * x + kb * y for x, y in zip(a, b)])


def interpolate(a: Rigid | float, b: Rigid | float, u: float) -> Rigid | float:
    """Lo que hay a `u` (0 a 1) entre dos muestras: en línea recta la posición y por el camino más corto el giro. Entre
    dos posiciones de una articulación, en línea recta: una rueda no se "envuelve" (§3.2)."""
    if not isinstance(a, tuple):
        return _line(a, b, u)
    (ax, ay, az), (bx, by, bz) = a.translation, b.translation
    return Rigid((_line(ax, bx, u), _line(ay, by, u), _line(az, bz, u)), slerp(a.rotation, b.rotation, u))


def _line(a: float, b: float, u: float) -> float:
    d = b - a
    return a + d * u if math.isfinite(d) else a * (1.0 - u) + b * u          # la resta de dos muy grandes no cabe


def rpy_deg(q: Rotation) -> Vector:
    """Alabeo, cabeceo y guiñada en grados: lo contrario de rpy_deg de robot.toml (§3.2, Rz · Ry · Rx). Con el cabeceo
    en ±90° hay muchas respuestas (alabeo y guiñada giran sobre lo mismo): da la que tiene alabeo 0."""
    x, y, z, w = unit(q)
    r00, r10 = 1 - 2 * (y * y + z * z), 2 * (x * y + z * w)
    flat = math.hypot(r00, r10)
    pitch = math.atan2(2 * (y * w - x * z), flat)
    if flat < 1e-6:
        roll, yaw = 0.0, math.atan2(2 * (z * w - x * y), 1 - 2 * (x * x + z * z))
    else:
        roll, yaw = math.atan2(2 * (y * z + x * w), 1 - 2 * (x * x + y * y)), math.atan2(r10, r00)
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


# --- De un mensaje a una pose -----------------------------------------------------------------------------------

def rigid(translation, rotation) -> Rigid:
    """Un Rigid desde los campos de un mensaje (Vector3 y Quaternion). BadSample con números que no valen (§3.7)."""
    t = (translation.x, translation.y, translation.z)
    q = (rotation.x, rotation.y, rotation.z, rotation.w)
    if not all(map(math.isfinite, t + q)):
        raise BadSample("trae NaN o infinito")
    length = math.hypot(*q)
    if abs(length - 1.0) > QUAT_TOLERANCE:
        raise BadSample(f"su cuaternión mide {length:.6g} y una rotación mide 1")
    return Rigid(t, unit(q))


def pose_of(message) -> Rigid:
    """La pose que trae un Odometry, un Pose o un Transform: el hijo visto desde el padre."""
    message = getattr(message, "pose", message)              # Odometry
    if hasattr(message, "translation"):                      # Transform
        return rigid(message.translation, message.rotation)
    return rigid(message.position, message.orientation)


def joint_motion(joint_type: int, axis: Sequence[float], position: float) -> Rigid:
    """Lo que mueve una articulación: un giro de `position` rad sobre `axis`, o un deslizamiento de `position` m."""
    if not math.isfinite(position):
        raise BadSample(f"su posición es {position}")
    return _motion(joint_type, unit(axis), position)


def _motion(joint_type: int, axis: Vector, position: float) -> Rigid:
    """joint_motion, con un eje que ya mide 1."""
    x, y, z = axis
    if joint_type == PRISMATIC:
        return Rigid((x * position, y * position, z * position))
    s = math.sin(position / 2)
    return Rigid(rotation=(x * s, y * s, z * s, math.cos(position / 2)))


def parent_from_frame(frame, moved: Rigid | float | None = None) -> Rigid:
    """Un marco (`Frame` de /frames) visto desde su padre. `moved`: la pose que llegó por su topic, o la posición de su
    articulación. Primero la parte fija y después el movimiento de la articulación (§3.6)."""
    return _parent_from(frame)(moved)


def _parent_from(frame):
    """La función moved → parent_from_frame(frame, moved), con lo fijo ya revisado y calculado: se usa en cada consulta."""
    if frame.kind == TOPIC:
        return lambda moved: moved
    fixed = rigid(frame.translation, frame.rotation)
    if frame.kind != JOINT:
        return lambda moved: fixed
    joint_type, axis = frame.joint_type, unit((frame.axis.x, frame.axis.y, frame.axis.z))

    def joint(position):
        if not math.isfinite(position):
            raise BadSample(f"su posición es {position}")
        return compose(fixed, _motion(joint_type, axis, position))

    return joint


# --- El árbol ---------------------------------------------------------------------------------------------------

def similar(name: str, options) -> str | None:
    """El nombre más parecido a `name`, o None."""
    options = list(options)

    def plain(text: str) -> str:                             # sin mayúsculas, y cada tilde junto con su letra
        return unicodedata.normalize("NFC", text).casefold()

    same = next((o for o in options if plain(o) == plain(name)), None)
    if same is not None:
        return same
    close = difflib.get_close_matches(name, options, n=1)
    return close[0] if close else None


def _show(name: str, limit: int = 96) -> str:
    """Un nombre para un texto: acotado y sin lo que no se ve. Lo pudo mandar cualquiera."""
    text = "".join(c if c.isprintable() else "?" for c in name[:limit + 1])
    return text if len(text) <= limit else text[:limit - 1] + "…"


def _some(names, limit: int = 8) -> str:
    names = list(names)
    return ", ".join(map(_show, names[:limit])) + (f" y {len(names) - limit} más" if len(names) > limit else "")


def _join(a: str, b: str) -> str:
    """Cómo unir dos raíces en robot.toml. De las dos, cuelga la que no es la de afuera (map, luego odom, luego world)."""
    outer = ("map", "odom", "world")
    parent, child = sorted((a, b), key=lambda n: outer.index(n) if n in outer else len(outer))
    return (f"Para unirlas, dile a robot.toml de dónde cuelga una: [[frame]] con name = \"{child}\", parent = \"{parent}\" "
            f"y topic = \"/…\" si se mueve, o xyz si no")


@dataclass(frozen=True)
class Path:
    """El camino entre dos marcos: los que hay que subir desde el origen (`up`) y desde el destino (`down`) hasta el
    antepasado común, `top`, que no está en ninguna de las dos listas. `sources`: por cada marco que se mueve, (su
    nombre, el topic del que sale su pose)."""
    source: str
    target: str
    top: str
    up: tuple
    down: tuple
    sources: tuple[tuple[str, str], ...]

    @property
    def frames(self) -> tuple:
        return self.up + self.down

    @cached_property
    def _steps(self) -> tuple:
        """`up` y `down`, como (nombre, su función _parent_from)."""
        return tuple([(f.name, _parent_from(f)) for f in frames] for frames in (self.up, self.down))

    @property
    def moving(self) -> tuple:
        """Los marcos del camino que se mueven: por un topic o por una articulación."""
        return tuple(f for f in self.frames if f.kind != FIXED)

    @property
    def topics(self) -> list[str]:
        """Los topics que hay que escuchar, sin repetir."""
        return list(dict.fromkeys(topic for _, topic in self.sources))

    @property
    def names(self) -> list[str]:
        """Todos los marcos, del origen al destino."""
        return [f.name for f in self.up] + [self.top] + [f.name for f in reversed(self.down)]

    def resolve(self, moved: Mapping[str, Rigid | float]) -> Rigid:
        """destino ← origen: el origen visto desde el destino, y lo que lleva los puntos del origen al destino.
        `moved`: por cada marco de `moving`, su nombre → la pose de su topic o la posición de su articulación."""
        def climb(steps) -> Rigid:
            total = IDENTITY
            for name, parent_from in steps:
                total = compose(parent_from(moved.get(name)), total)
            return total

        up, down = self._steps
        t = compose(inverse(climb(down)), climb(up)) if down else climb(up)
        return Rigid(t.translation, unit(t.rotation))        # miles de productos: que siga midiendo 1


class Tree:
    """Un `FrameTree` (el mensaje de /frames), listo para consultarlo. El que llega por la red pasa antes por
    frames_tree.checked_tree. Uno mal armado da un FrameError, nunca un bucle."""

    def __init__(self, message) -> None:
        self.message = message
        self.frames = {f.name: f for f in message.frames}
        # articulación → (su grupo, en qué lugar de names está)
        self.joints = {n: (g, i) for g in message.joints for i, n in enumerate(g.names)}

    def find(self, name: str):
        """El `Frame` con ese nombre. FrameError UNKNOWN_FRAME, con el más parecido, si no está."""
        frame = self.frames.get(name)
        if frame is None:
            raise FrameError("UNKNOWN_FRAME", f"'{_show(name)}' no está en /frames. " + (self.meant(name) or self.names()))
        return frame

    def meant(self, name: str, others: Iterable[str] = ()) -> str:
        """El marco más parecido a ese nombre, en palabras; "" si ninguno se parece. `others`: más nombres donde buscar."""
        from .frames_config import _meant                    # dice con códigos los nombres que se ven iguales

        near = similar(name, [*self.frames, *others])
        return "" if near is None else _meant(name, near)

    def names(self) -> str:
        return f"Marcos: {_some(self.frames)}" if self.frames else "Ese árbol no tiene ningún marco"

    def ancestry(self, name: str) -> list:
        """El marco, su padre, el padre de su padre... hasta la raíz. FrameError si no llega a una raíz."""
        out, seen = [self.find(name)], {name}
        while out[-1].parent:
            parent = out[-1].parent
            if parent in seen or parent not in self.frames:
                why = "cuelga de sí mismo (un ciclo)" if parent in seen else f"cuelga de '{_show(parent)}', que no está"
                raise FrameError("NO_PATH", f"el árbol de /frames está mal armado: '{_show(out[-1].name)}' {why}. "
                                            f"Revisa a quien lo publica")
            seen.add(parent)
            out.append(self.frames[parent])
        return out

    def path(self, source: str, target: str) -> Path:
        """El camino de `source` a `target`. FrameError: UNKNOWN_FRAME, NO_PATH, o NO_DATA si lo mueve una articulación
        sin quien diga dónde está."""
        return self.between(source, target, self.ancestry(source), self.ancestry(target))

    def between(self, source: str, target: str, ups: list, downs: list) -> Path:
        """El camino, si ya se tiene lo que hay de cada uno hasta su raíz (ancestry)."""
        if ups[-1].name != downs[-1].name:
            a, b = _show(ups[-1].name), _show(downs[-1].name)
            raise FrameError("NO_PATH", f"'{_show(source)}' y '{_show(target)}' no están en el mismo árbol: uno llega a "
                                        f"la raíz '{a}' y el otro a '{b}'. {_join(a, b)}")
        while len(ups) > 1 and len(downs) > 1 and ups[-2].name == downs[-2].name:
            ups.pop()
            downs.pop()
        up, down = tuple(ups[:-1]), tuple(downs[:-1])
        return Path(source, target, ups[-1].name, up, down,
                    tuple((f.name, self.topic_of(f)) for f in up + down if f.kind != FIXED))

    def topic_of(self, frame) -> str:
        """El topic del que sale la pose de un marco que se mueve. FrameError NO_DATA si no hay."""
        if frame.kind == TOPIC:
            return frame.topic
        group = self.joints.get(frame.joint, (None, 0))[0]
        if group is None or not group.state:
            what = f"[[joints]] '{_show(group.name)}' no tiene state" if group is not None else \
                "no está en ningún [[joints]]"
            raise FrameError("NO_DATA", f"nadie dice dónde está la articulación '{_show(frame.joint)}', de donde sale "
                                        f"'{_show(frame.name)}': {what}")
        return group.state
