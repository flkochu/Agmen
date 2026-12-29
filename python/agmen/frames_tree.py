"""agmen.frames_tree — el árbol de marcos de un robot.toml como el mensaje de /frames (`FrameTree`, RFC 0013 §3.7).

    tree = frame_tree(load_config("robot.toml"))     # None si no hay marcos ni articulaciones
    tree.version                                     # el resumen de todo lo demás: tree_version(tree)
    tree_diff(uno, otro)                             # en qué se distinguen dos árboles, en palabras

`tree_version` da el mismo número en cualquier computadora y en cualquier proceso, y no depende del orden en que están
las tablas en el archivo. Así dos computadoras saben si tienen el mismo árbol comparando un número. No calcula poses
(agmen.frames_math) ni publica nada (agmen.frames_pub).
"""

from __future__ import annotations

import hashlib
import json
import struct
from collections.abc import Iterable, Sequence

from .msgs import Frame, FrameKind, FrameTree, JointGroup, JointType, Quaternion, TopicFrame, Vector3

_KINDS = {"fixed": FrameKind.FIXED, "topic": FrameKind.TOPIC, "joint": FrameKind.JOINT}
_JOINTS = {"": JointType.REVOLUTE, "revolute": JointType.REVOLUTE, "prismatic": JointType.PRISMATIC}
VERSION_BITS = 53                    # lo que cabe exacto en un número de JavaScript (el panel, Foxglove)


def frame_tree(config) -> FrameTree | None:
    """El árbol del perfil activo de un RobotConfig, o None si no hay nada que publicar (ni [[frame]], ni [[joints]],
    ni un [[topic]] con frame)."""
    topics = [(t.name, t.frame) for t in config.topics if t.frame]
    if not (config.frames or config.joints or topics):
        return None
    return make_tree(config.name, config.profile, config.frames, config.joints, topics)


def make_tree(robot: str, profile: str, frames: Sequence, joints: Sequence = (),
              topics: Iterable[tuple[str, str]] = ()) -> FrameTree:
    """Arma el mensaje. `frames`: los marcos ya revisados (frames_config.FrameConfig), vengan de robot.toml o del modelo
    del robot; `joints`: los grupos (run.JointsConfig); `topics`: (topic, su marco)."""
    tree = FrameTree(
        robot=robot, profile=profile,
        frames=[Frame(name=f.name, parent=f.parent, kind=_KINDS[f.kind], translation=Vector3(*f.translation),
                      rotation=Quaternion(*f.rotation), topic=f.topic, hold_ms=f.hold_ms, joint=f.joint,
                      joint_type=_JOINTS[f.joint_type], axis=Vector3(*(f.axis or (0.0, 0.0, 0.0)))) for f in frames],
        joints=[JointGroup(name=j.name, state=j.state, command=j.command, names=list(j.names),
                           kp=list(j.kp or ()), kd=list(j.kd or ())) for j in joints],
        topics=[TopicFrame(topic=t, frame=f) for t, f in topics])
    tree.version = tree_version(tree)
    return tree


# --- El resumen -------------------------------------------------------------------------------------------------
# Los números se redondean antes de resumir: seno y coseno pueden cambiar en el último bit de una computadora a otra.
# + 0.0: -0.0 y 0.0 son lo mismo.

def _round(values: Iterable[float], digits: int) -> list[float]:
    return [round(float(v), digits) + 0.0 for v in values]


def _f32(values: Iterable[float]) -> list[float]:
    """Como viajan (f32): el 0.1 de robot.toml y el que llegó por la red dan lo mismo."""
    return [struct.unpack("<f", struct.pack("<f", v))[0] + 0.0 for v in values]


def _frame(f) -> dict:
    t, q, a = f.translation, f.rotation, f.axis
    return {"parent": f.parent, "kind": int(f.kind), "translation": _round((t.x, t.y, t.z), 9),
            "rotation": _round((q.x, q.y, q.z, q.w), 6), "topic": f.topic, "hold_ms": int(f.hold_ms), "joint": f.joint,
            "joint_type": int(f.joint_type), "axis": _round((a.x, a.y, a.z), 6)}


def _group(g) -> dict:
    return {"names": list(g.names), "state": g.state, "command": g.command, "kp": _f32(g.kp), "kd": _f32(g.kd)}


def tree_version(tree: FrameTree) -> int:
    """El número que resume un FrameTree completo, menos `version`: cambia si cambia cualquier otra cosa. Cabe en 53
    bits y nunca es 0. Las listas se ordenan por nombre (el orden de `names` de cada grupo sí cuenta: es el dato)."""
    content = [tree.robot, tree.profile,
               sorted(([f.name, _frame(f)] for f in tree.frames), key=_key),
               sorted(([g.name, _group(g)] for g in tree.joints), key=_key),
               sorted([t.topic, t.frame] for t in tree.topics)]
    digest = hashlib.sha256(_key(content).encode("ascii")).digest()
    return int.from_bytes(digest[:8], "big") >> (64 - VERSION_BITS) or 1


def _key(content) -> str:
    return json.dumps(content, ensure_ascii=True, sort_keys=True, separators=(",", ":"))


# --- En qué se distinguen dos árboles ---------------------------------------------------------------------------

_LABELS = {"parent": "su padre", "kind": "lo que lo mueve", "translation": "dónde está", "rotation": "cómo está girado",
           "topic": "su topic", "hold_ms": "hold_ms", "joint": "su articulación", "joint_type": "joint_type",
           "axis": "axis", "state": "state", "command": "command", "kp": "kp", "kd": "kd"}


def tree_diff(a: FrameTree, b: FrameTree, in_a: str = "la grabación", in_b: str = "robot.toml") -> list[str]:
    """En qué se distinguen dos árboles, una frase por diferencia; vacía si son iguales. Primero los nombres de las
    articulaciones (lo que más daño hace), luego los marcos y los topics. No compara el robot ni el perfil: con otro
    perfil el árbol puede ser el mismo. Los números se comparan redondeados, como en tree_version."""
    from .hub import _where_differ, names_difference

    out = []

    def both(what: str, mine: dict, theirs: dict) -> list[str]:
        """Dice lo que está en uno solo; devuelve lo que está en los dos."""
        for where, names in ((in_a, [n for n in mine if n not in theirs]), (in_b, [n for n in theirs if n not in mine])):
            if names:
                out.append(f"solo en {where}: {what} {_some(names)}")
        return [n for n in mine if n in theirs]

    def changes(x: dict, y: dict) -> str:
        return ", ".join(_LABELS[k] for k in x if k in _LABELS and x[k] != y[k])

    groups_a, groups_b = ({g.name: _group(g) for g in t.joints} for t in (a, b))
    for name in both("[[joints]]", groups_a, groups_b):
        x, y = groups_a[name], groups_b[name]
        if x["names"] != y["names"]:
            mine, theirs = tuple(x["names"]), tuple(y["names"])
            k, shown_a, shown_b = names_difference(mine, theirs)
            out.append(f"los nombres de [[joints]] '{name}': en {in_a}, {shown_a}; en {in_b}, {shown_b} "
                       f"({_where_differ(k, mine, theirs)})")
        what = changes(x, y)
        if what:
            out.append(f"en [[joints]] '{name}' cambia {what}")
    frames_a, frames_b = ({f.name: _frame(f) for f in t.frames} for t in (a, b))
    for name in both("los marcos", frames_a, frames_b):
        what = changes(frames_a[name], frames_b[name])
        if what:
            out.append(f"en el marco '{name}' cambia {what}")
    topics_a, topics_b = ({t.topic: t.frame for t in tree.topics} for tree in (a, b))
    for topic in both("el frame de", topics_a, topics_b):
        if topics_a[topic] != topics_b[topic]:
            out.append(f"el frame de '{topic}': en {in_a}, '{topics_a[topic]}'; en {in_b}, '{topics_b[topic]}'")
    return out


def _some(names: Sequence[str], limit: int = 6) -> str:
    return ", ".join(names[:limit]) + (f" y {len(names) - limit} más" if len(names) > limit else "")
