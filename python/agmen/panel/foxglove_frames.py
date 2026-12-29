"""agmen.panel.foxglove_frames — el árbol de marcos, listo para Foxglove (RFC 0013 §3.7 y §3.10).

Funciones puras: ni red, ni hilos, ni reloj. Reciben un FrameTree ya decodificado (lo que va en /frames, como el
diccionario que da Layout.unpack) y dan lo que necesita el canal /tf de Foxglove (foxglove.FrameTransforms):

    tree = read_tree(row)                  revisa el árbol; lo que no sirve queda fuera y se dice en tree.notices
    tree.fixed_json(t)                     los marcos fijos
    pose_of(kind, row)                     la transformación que trae una Odometry, Pose o Transform
    joint_transform(..., value)            dónde queda un marco movido por una articulación

El árbol puede venir de cualquiera (es un topic): nada de lo que traiga puede tumbar al panel. Un marco que no se
puede ubicar queda fuera junto con los que cuelgan de él, como los del modelo (RFC 0013 §5.2).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

FIXED, TOPIC, JOINT = 0, 1, 2              # agmen.msgs.FrameKind
REVOLUTE, PRISMATIC = 0, 1                 # agmen.msgs.JointType
QUAT_TOLERANCE = 1e-3                      # cuánto puede apartarse de 1 la longitud de un cuaternión (§3.7)
MAX_TREE_BYTES = 1 << 20                   # un robot de 20 marcos son unos pocos KB
MAX_FRAMES = 2000
MAX_NAME = 200
_SHOWN = 5                                 # cuántos marcos nombra un aviso, como mucho


class TreeError(ValueError):
    """El árbol entero no sirve; el texto dice por qué."""


def show(name) -> str:
    """Un nombre que llegó por la red, para un aviso: corto y sin caracteres invisibles."""
    text = ascii(name) if not str(name).isprintable() else f"'{name}'"
    return text if len(text) <= 60 else text[:59] + "…"


# ----------------------------------------------------------------------
# Las cuentas. Vectores (x, y, z) y cuaterniones (x, y, z, w), como en los mensajes
# ----------------------------------------------------------------------
def quat_mul(a, b) -> tuple[float, float, float, float]:
    """a ∘ b: primero b, después a."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, v) -> tuple[float, float, float]:
    """El vector v girado por q (que mide 1)."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty,
            v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


def joint_transform(translation, rotation, axis, joint_type: int, value: float):
    """(traslación, rotación) de un marco visto desde su padre: primero la parte fija y después el giro (value en
    rad) o el deslizamiento (value en m) sobre `axis`, que mide 1 (RFC 0013 §3.6)."""
    if joint_type == PRISMATIC:
        d = rotate(rotation, (axis[0] * value, axis[1] * value, axis[2] * value))
        return (translation[0] + d[0], translation[1] + d[1], translation[2] + d[2]), rotation
    s = math.sin(value / 2)
    return translation, quat_mul(rotation, (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(value / 2)))


def unit(v) -> tuple | None:
    """v con longitud exactamente 1, o None si trae NaN o infinito, o si se aparta de 1 más de una milésima."""
    if not all(map(math.isfinite, v)):
        return None
    n = math.hypot(*v)
    return tuple(c / n for c in v) if abs(n - 1.0) <= QUAT_TOLERANCE else None


def _xyz(d: dict) -> tuple[float, float, float]:
    return d["x"], d["y"], d["z"]


def _xyzw(d: dict) -> tuple[float, float, float, float]:
    return d["x"], d["y"], d["z"], d["w"]


POSE_KINDS = ("Odometry", "Pose", "Transform")      # los tipos que pueden mover un marco (§3.6)


def pose_of(kind: str, row: dict):
    """(traslación, rotación) de una fila de Odometry, Pose o Transform, o None si no se puede usar: trae NaN o
    infinito, o su cuaternión no mide 1 (§3.7: lo que llega mal no entra)."""
    if kind == "Transform":
        t, q = _xyz(row["translation"]), _xyzw(row["rotation"])
    else:
        pose = row["pose"] if kind == "Odometry" else row
        t, q = _xyz(pose["position"]), _xyzw(pose["orientation"])
    q = unit(q)
    return (t, q) if q is not None and all(map(math.isfinite, t)) else None


# ----------------------------------------------------------------------
# JSON de foxglove.FrameTransforms, armado a mano: los nombres ya vienen escritos (head)
# ----------------------------------------------------------------------
def head(parent: str, child: str) -> str:
    return f'"parent_frame_id":{json.dumps(parent)},"child_frame_id":{json.dumps(child)}'


def _place(t, q) -> str:
    return (f'"translation":{{"x":{t[0]!r},"y":{t[1]!r},"z":{t[2]!r}}},'
            f'"rotation":{{"x":{q[0]!r},"y":{q[1]!r},"z":{q[2]!r},"w":{q[3]!r}}}}}')


def _when(t_ns: int) -> str:
    t_ns = max(0, t_ns)
    return f'{{"timestamp":{{"sec":{t_ns // 1_000_000_000},"nsec":{t_ns % 1_000_000_000}}},'


def transform_json(names: str, t, q, t_ns: int) -> str:
    """Un foxglove.FrameTransform; `names` es head(padre, hijo)."""
    return f"{_when(t_ns)}{names},{_place(t, q)}"


def transforms_json(items: list[str]) -> bytes:
    return ('{"transforms":[' + ",".join(items) + "]}").encode()


# ----------------------------------------------------------------------
# El árbol
# ----------------------------------------------------------------------
@dataclass(slots=True)
class JointFrame:
    name: str
    joint: str
    index: int                             # cuál articulación del grupo
    joint_type: int
    translation: tuple
    rotation: tuple
    axis: tuple
    head: str


@dataclass
class Tree:
    """Un FrameTree ya revisado, con lo que hace falta a la mano por topic."""
    frame_of: dict[str, str] = field(default_factory=dict)              # topic → el marco en que se mide
    moved: dict[str, tuple[str, str]] = field(default_factory=dict)     # topic → (padre, hijo) del marco que mueve
    joints: dict[str, list[str]] = field(default_factory=dict)          # topic del estado → nombres, en orden
    joint_frames: dict[str, list[JointFrame]] = field(default_factory=dict)   # topic del estado → lo que mueve
    left_out: dict[str, str] = field(default_factory=dict)              # topic → su marco, si quedó fuera del árbol
    fixed: int = 0                                                      # cuántos marcos fijos (sin las raíces)
    notices: list[tuple[str, str]] = field(default_factory=list)        # (clave, texto): lo que no sirvió
    _fixed_parts: list[str] = field(default_factory=list)

    @property
    def movers(self) -> set[str]:
        """Los topics que mueven algún marco."""
        return {*self.moved, *self.joint_frames}

    @property
    def has_transforms(self) -> bool:
        """¿Hay algo que mandar por /tf? (un árbol con puras raíces, no)."""
        return bool(self.fixed or self.moved or self.joint_frames)

    def fixed_json(self, t_ns: int) -> bytes:
        """Los marcos fijos, como foxglove.FrameTransforms."""
        when = _when(t_ns)
        return transforms_json([when + p for p in self._fixed_parts])

    def joints_json(self, topic: str, position: list, t_ns: int) -> tuple[list[str], list[str]]:
        """Los marcos que mueve el estado de `topic`, con sus N posiciones. Devuelve sus transformaciones en JSON
        y las articulaciones sin posición (NaN o infinito): sus marcos no se mandan."""
        out, missing = [], []
        for f in self.joint_frames.get(topic, ()):
            value = position[f.index]
            if not math.isfinite(value):
                missing.append(f.joint)
                continue
            t, q = joint_transform(f.translation, f.rotation, f.axis, f.joint_type, value)
            out.append(transform_json(f.head, t, q, t_ns))
        return out, missing


def read_tree(row: dict) -> Tree:
    """Un FrameTree decodificado (Layout.unpack) → Tree. TreeError si no sirve entero; un marco suelto que no
    sirve queda fuera, con los que cuelgan de él, y se dice en `notices`."""
    frames = row["frames"]
    if len(frames) > MAX_FRAMES:
        raise TreeError(f"trae {len(frames)} marcos (el máximo es {MAX_FRAMES})")
    tree = Tree()
    said: dict[str, list[str]] = {}        # motivo → los marcos

    where: dict[str, tuple[str, int]] = {}                 # articulación → (topic del estado, su lugar)
    for g in row["joints"]:
        if not g["state"]:
            continue                       # nadie publica su estado: sus marcos no se pueden ubicar
        if g["state"] in tree.joints:
            said.setdefault("[[joints]] con el mismo topic que otro grupo (vale el primero)", []).append(g["name"])
            continue
        tree.joints[g["state"]] = g["names"]
        for i, joint in enumerate(g["names"]):
            where.setdefault(joint, (g["state"], i))

    good: dict[str, dict] = {}
    topics: set[str] = set()
    names: set[str] = set()
    for f in frames:
        why = _frame_problem(f, names, topics, where)
        names.add(f["name"])
        if why:
            said.setdefault(why, []).append(f["name"])
            continue
        good[f["name"]] = f
        if f["parent"] and f["kind"] == TOPIC:
            topics.add(f["topic"])

    # Solo los que llegan a una raíz: así quedan fuera, sin recursión, los ciclos, los huérfanos y sus hijos.
    children: dict[str, list[str]] = {}
    for f in good.values():
        children.setdefault(f["parent"], []).append(f["name"])
    reached: dict[str, None] = dict.fromkeys(children.get("", ()))
    todo = list(reached)
    while todo:
        for c in children.get(todo.pop(), ()):
            reached[c] = None
            todo.append(c)
    lost = [f for n, f in good.items() if n not in reached]
    orphans = [f"{f['name']} (cuelga de {f['parent']})" for f in lost if f["parent"] not in names]
    if orphans:
        said["su padre no existe"] = orphans
    others = [f["name"] for f in lost if f["parent"] in names]
    if others:
        said["no llegan a ninguna raíz (están en un ciclo, o cuelgan de un marco que quedó fuera)"] = others

    for name, f in good.items():           # en el orden del árbol
        if name in reached and f["parent"]:
            _add(tree, f, where)
    for f in frames:
        if f["parent"] and f["kind"] == TOPIC and f["topic"] not in tree.moved:
            tree.left_out.setdefault(f["topic"], f["name"])
    for t in row["topics"]:
        if t["frame"] in reached:          # no basta con que esté declarado: tiene que haber quedado en el árbol
            tree.frame_of.setdefault(t["topic"], t["frame"])
        elif t["frame"] in names:
            tree.left_out.setdefault(t["topic"], t["frame"])
        else:
            said.setdefault("el marco de un topic, que no está en el árbol", []).append(
                f"{t['frame']} (de {t['topic']})")
    for why, who in said.items():
        more = f" y {len(who) - _SHOWN} más" if len(who) > _SHOWN else ""
        tree.notices.append((why, f"/frames: no uso {', '.join(show(n) for n in who[:_SHOWN])}{more}: {why}"))
    return tree


def _frame_problem(f: dict, names: set, topics: set, where: dict) -> str | None:
    """Por qué no sirve este marco (sin mirar de quién cuelga), o None."""
    if not f["name"] or len(f["name"]) > MAX_NAME:
        return f"su nombre está vacío o pasa de {MAX_NAME} caracteres"
    if f["name"] in names:
        return "está declarado dos veces (vale el primero)"
    if not f["parent"]:
        return None                        # una raíz: no hay respecto a qué ponerla
    kind = f["kind"]
    if kind not in (FIXED, TOPIC, JOINT):
        return f"es de una clase que esta versión no conoce (kind = {kind}). ¿El robot tiene un Agmen más nuevo?"
    if kind == TOPIC:
        if not f["topic"]:
            return "lo mueve un topic, pero no dice cuál"
        return "lo mueve un topic que ya mueve a otro marco" if f["topic"] in topics else None
    if not all(map(math.isfinite, _xyz(f["translation"]))) or unit(_xyzw(f["rotation"])) is None:
        return "su parte fija trae NaN o infinito, o un cuaternión que no mide 1"
    if kind == JOINT:
        if f["joint_type"] not in (REVOLUTE, PRISMATIC):
            return (f"su articulación es de un tipo que esta versión no conoce (joint_type = {f['joint_type']}). "
                    f"¿El robot tiene un Agmen más nuevo?")
        if f["joint"] not in where:
            return "su articulación no está en ningún [[joints]] con state"
        if unit(_xyz(f["axis"])) is None:
            return "su eje (axis) no mide 1"
    return None


def _add(tree: Tree, f: dict, where: dict) -> None:
    names = head(f["parent"], f["name"])
    if f["kind"] == TOPIC:
        tree.moved[f["topic"]] = (f["parent"], f["name"])
        return
    t, q = _xyz(f["translation"]), unit(_xyzw(f["rotation"]))
    if f["kind"] == FIXED:
        tree.fixed += 1
        tree._fixed_parts.append(f"{names},{_place(t, q)}")
        return
    topic, index = where[f["joint"]]
    tree.joint_frames.setdefault(topic, []).append(
        JointFrame(f["name"], f["joint"], index, f["joint_type"], t, q, unit(_xyz(f["axis"])), names))
