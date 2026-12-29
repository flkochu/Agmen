"""agmen.frames_tree — el árbol de marcos de un robot.toml como el mensaje de /frames (`FrameTree`, RFC 0013 §3.7).

    tree = frame_tree(load_config("robot.toml"))     # None si no hay marcos ni articulaciones
    tree.version                                     # el resumen de todo lo demás: tree_version(tree)
    tree_diff(uno, otro)                             # en qué se distinguen dos árboles, en palabras
    session_fields(tree), session_diff(texto, tree)  # lo mismo entre dos computadoras (la sesión de agmen agent)

`tree_version` da el mismo número en cualquier computadora y en cualquier proceso, y no depende del orden en que están
las tablas en el archivo. Así dos computadoras saben si tienen el mismo árbol comparando un número. No calcula poses
(agmen.frames_math) ni publica nada (agmen.frames_pub).
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from collections.abc import Collection, Iterable, Sequence
from dataclasses import replace

from .frames_config import _codes, _nfc
from .msgs import Frame, FrameKind, FrameTree, JointGroup, JointType, Quaternion, TopicFrame, Vector3
from .run import _clip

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


def _frame(f, turns: int = 6) -> dict:
    """Un marco sin su nombre. `turns`: a cuántos decimales van el giro y el eje."""
    t, q, a = f.translation, f.rotation, f.axis
    return {"parent": f.parent, "kind": int(f.kind), "translation": _round((t.x, t.y, t.z), 9),
            "rotation": _round((q.x, q.y, q.z, q.w), turns), "topic": f.topic, "hold_ms": int(f.hold_ms),
            "joint": f.joint, "joint_type": int(f.joint_type), "axis": _round((a.x, a.y, a.z), turns)}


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


def tree_diff(a: FrameTree, b: FrameTree, in_a: str = "la grabación", in_b: str = "robot.toml",
              tolerance: float | None = None) -> list[str]:
    """En qué se distinguen dos árboles, una frase por diferencia; vacía si son iguales. Primero los nombres de las
    articulaciones (lo que más daño hace), luego los marcos y los topics. No compara el robot ni el perfil: con otro
    perfil el árbol puede ser el mismo. Los números se comparan redondeados, como en tree_version. Con `tolerance`, dónde
    está, cómo está girado y el eje son iguales si ningún número se aparta más que eso, y se dice cuánto valen."""
    from .hub import _where_differ, names_difference

    out = []
    turns = 6 if tolerance is None else 9

    def both(what: str, mine: dict, theirs: dict) -> list[str]:
        """Dice lo que está en uno solo; devuelve lo que está en los dos."""
        for where, x, y in ((in_a, mine, theirs), (in_b, theirs, mine)):
            names = [n for n in x if n not in y]
            if names:
                out.append(f"solo en {where}: {what} {_some([_apart(n, y) for n in names])}")
        return [n for n in mine if n in theirs]

    def changes(x: dict, y: dict) -> str:
        what = [k for k in x if k in _LABELS and not _same(k, x[k], y[k], tolerance)]
        if tolerance is None:
            return ", ".join(_LABELS[k] for k in what)
        return ", ".join(f"{_LABELS[k]} ({_value(k, x[k], y[k])} en {in_a}, {_value(k, y[k], x[k])} en {in_b})"
                         for k in what)

    groups_a, groups_b = ({g.name: _group(g) for g in t.joints} for t in (a, b))
    for name in both("[[joints]]", groups_a, groups_b):
        x, y = groups_a[name], groups_b[name]
        if x["names"] != y["names"]:
            mine, theirs = tuple(x["names"]), tuple(y["names"])
            k, shown_a, shown_b = names_difference(mine, theirs)
            out.append(f"los nombres de [[joints]] '{_clip(name)}': en {in_a}, {shown_a}; en {in_b}, {shown_b} "
                       f"({_where_differ(k, mine, theirs)})")
        what = changes(x, y)
        if what:
            out.append(f"en [[joints]] '{_clip(name)}' cambia {what}")
    frames_a, frames_b = ({f.name: _frame(f, turns) for f in t.frames} for t in (a, b))
    for name in both("los marcos", frames_a, frames_b):
        what = changes(frames_a[name], frames_b[name])
        if what:
            out.append(f"en el marco '{_clip(name)}' cambia {what}")
    topics_a, topics_b = ({t.topic: t.frame for t in tree.topics} for tree in (a, b))
    for topic in both("el frame de", topics_a, topics_b):
        x, y = topics_a[topic], topics_b[topic]
        if x != y:
            out.append(f"el frame de '{_clip(topic, 80)}': en {in_a}, '{_apart(x, [y])}'; en {in_b}, '{_apart(y, [x])}'")
    return out


def _same(key: str, x, y, tolerance: float | None) -> bool:
    if tolerance is None or key not in ("translation", "rotation", "axis"):
        return x == y

    def close(other) -> bool:
        return all(abs(p - q) <= tolerance for p, q in zip(x, other, strict=True))
    return close(y) or key == "rotation" and close([-v for v in y])   # q y -q son el mismo giro


def _apart(name: str, others: Collection[str]) -> str:
    """El nombre; si entre los otros hay uno distinto que se ve igual (la "á" de un carácter y la de dos), con lo que no
    es ASCII en \\uXXXX."""
    return _codes(name) if any(n != name and _nfc(n) == _nfc(name) for n in others) else _clip(name)


def _value(key: str, x, other) -> str:
    if key == "rotation":
        from .frames_math import rpy_deg
        return "quat " + _numbers(x) if _numbers(rpy_deg(x), 4) == _numbers(rpy_deg(other), 4) else \
            f"rpy_deg {_numbers(rpy_deg(x), 4)}"
    if key in ("translation", "axis"):
        return _numbers(x)
    if key == "kind":
        return ("nada", "un topic", "una articulación")[x]
    if key == "joint_type":
        return ("revolute", "prismatic")[x]
    if key in ("kp", "kd"):
        return _numbers(x[:3], 6) + ("…" if len(x) > 3 else "") if x else "sin poner"
    return f"'{_apart(x, [other])}'" if isinstance(x, str) and x else str(x) or "ninguno"


def _numbers(values: Iterable[float], digits: int = 9) -> str:
    return "[" + ", ".join(f"{round(v, digits) + 0.0:.{digits + 3}g}" for v in values) + "]"


# --- El árbol en la sesión de agmen agent (dos copias de robot.toml) ----------------------------------------------
# La laptop manda el suyo en el campo `marcos` (docs/PROTOCOLO.md) y el agente lo compara con el de su robot.toml.

SESSION_TOLERANCE = 1e-6             # m, y lo mismo en cada número del giro y del eje
SESSION_KEYS = ("version", "robot", "frames", "joints", "topics")
_FRAME_DEFAULTS = {**_frame(Frame(rotation=Quaternion(0.0, 0.0, 0.0, 1.0))), "axis": [0.0, 0.0, 0.0],
                   "translation": [0.0, 0.0, 0.0]}
_GROUP_DEFAULTS = {"state": "", "command": "", "kp": [], "kd": []}


def session_fields(tree: FrameTree | None) -> dict:
    """El árbol como el campo `marcos` de la sesión; {} si no hay. Lo que tiene su valor por defecto no va. De cada
    [[joints]] no van los nombres, ni las ganancias si tiene command: ya van en `nombres` y `ganancias`."""
    if tree is None:
        return {}

    def written(fields: dict, defaults: dict) -> dict:
        return {k: v for k, v in fields.items() if k in defaults and v != defaults[k]}
    return {"version": tree.version, "robot": tree.robot,
            "frames": {f.name: written(_frame(f, 9), _FRAME_DEFAULTS) for f in tree.frames},
            "joints": {g.name: written(_group(_alone(g)), _GROUP_DEFAULTS) for g in tree.joints},
            "topics": {t.topic: t.frame for t in tree.topics}}


def session_summary(fields: dict) -> dict:
    """Lo mismo sin el detalle, para cuando no cabe: alcanza para saber si es el mismo árbol, no para decir qué cambia."""
    return {k: fields[k] for k in ("version", "robot") if k in fields}


def _alone(g: JointGroup) -> JointGroup:
    """El grupo sin lo que la sesión ya compara en otro campo."""
    return replace(g, names=[], **({"kp": [], "kd": []} if g.command else {}))


def parse_session(value) -> tuple[int, str, FrameTree | None] | None:
    """El campo `marcos`, revisado: (version, robot, el árbol o None si no cupo), o None si allá no hay marcos.
    ValueError si no vale; su texto puede citar lo que llegó: límpialo. Cuánto trae ya lo acota el tope de la línea."""
    if value == {} and isinstance(value, dict):
        return None
    _only(value, SESSION_KEYS, "marcos")
    version, robot = value.get("version"), value.get("robot")
    if type(version) is not int or not 0 < version < 1 << VERSION_BITS:
        raise ValueError(f"version no es un entero de 1 a {(1 << VERSION_BITS) - 1}")
    if not isinstance(robot, str):
        raise ValueError("robot no es un texto")
    detail = [k for k in SESSION_KEYS[2:] if k in value]
    if not detail:
        return version, robot, None
    for key in SESSION_KEYS[2:]:
        if not isinstance(value.get(key), dict):
            raise ValueError(f"{key} no es un objeto (frames, joints y topics van juntos)")
        if "" in value[key]:
            raise ValueError(f"{key} trae un nombre vacío")
    frames, joints = [], []
    for name, raw in value["frames"].items():
        f = _filled(raw, _FRAME_DEFAULTS, f"el marco '{_clip(name)}'")
        if f["kind"] > max(_KINDS.values()) or f["joint_type"] > max(_JOINTS.values()) or f["hold_ms"] >= 1 << 32:
            raise ValueError(f"el marco '{_clip(name)}': kind, joint_type o hold_ms no valen")
        frames.append(Frame(name=name, **{**f, "kind": FrameKind(f["kind"]), "joint_type": JointType(f["joint_type"]),
                                          "translation": Vector3(*f["translation"]), "axis": Vector3(*f["axis"]),
                                          "rotation": Quaternion(*f["rotation"])}))
    for name, raw in value["joints"].items():
        joints.append(JointGroup(name=name, **_filled(raw, _GROUP_DEFAULTS, f"el [[joints]] '{_clip(name)}'")))
    for topic, frame in value["topics"].items():
        if not isinstance(frame, str):
            raise ValueError(f"el frame de '{_clip(topic)}' no es un texto")
    return version, robot, FrameTree(robot=robot, version=version, frames=frames, joints=joints,
                                     topics=[TopicFrame(topic=t, frame=f) for t, f in value["topics"].items()])


def _only(value, keys: Collection[str], who: str) -> None:
    """Un objeto con claves conocidas: una que esta versión no conoce no se puede comparar, y se dice."""
    if not isinstance(value, dict):
        raise ValueError(f"{who}: llegó '{_clip(value)}' y se esperaba un objeto")
    for key in value:
        if key not in keys:
            raise ValueError(f"{who}: trae '{_clip(key)}', que esta versión no conoce")


def _filled(raw, defaults: dict, who: str) -> dict:
    """Los campos que llegaron, revisados contra el tipo de su valor por defecto, y los demás con ese valor."""
    _only(raw, defaults, who)
    out = dict(defaults)
    for key, value in raw.items():
        like = defaults[key]
        if isinstance(like, str):
            ok, what = isinstance(value, str), "un texto"
        elif isinstance(like, int):
            ok, what = type(value) is int and value >= 0, "un entero de 0 en adelante"
        else:                                                        # kp y kd ([]) miden lo que midan
            ok = isinstance(value, list) and (not like or len(value) == len(like)) and all(map(_finite, value))
            what = f"una lista de {len(like)} números" if like else "una lista de números"
        if not ok:
            raise ValueError(f"{who}: {key} no es {what}")
        out[key] = value
    return out


def _finite(x) -> bool:
    """Un número que cabe en un f32 (json.loads acepta NaN, Infinity y enteros de cientos de cifras)."""
    return type(x) in (int, float) and abs(x) < 3.4e38 and not math.isnan(x)


def session_diff(theirs: tuple[int, str, FrameTree | None] | None, mine: FrameTree | None,
                 told: Collection[str] = ()) -> list[str]:
    """Qué difiere entre el árbol de la laptop (de parse_session) y el de aquí, en frases; vacía si son el mismo. Primero
    por su `version`. Si no es la misma, número por número y con SESSION_TOLERANCE: el último bit de un seno puede
    cambiar de Windows a Linux o a ARM64. El nombre del robot no cuenta. `told`: los topics de [[joints]] de los que ya
    se dijo que difieren; sus grupos no se repiten."""
    if theirs is None and mine is None:
        return []
    version, robot, tree = theirs or (0, "", FrameTree())
    if mine is not None and version == tree_version(replace(mine, robot=robot)):
        return []
    if tree is None and mine is not None:
        return [] if told else [
            "su robot.toml tiene otros marcos u otras articulaciones (no digo cuáles: el árbol no cabe en el mensaje que "
            "abre la sesión. Corre agmen frame list robot.toml en las dos computadoras y compáralos)"]
    pair = []
    for t in (tree or FrameTree(), mine or FrameTree()):
        pair.append(replace(t, joints=[_alone(g) for g in t.joints if g.state not in told and g.command not in told]))
    if tree is None:
        return ["en tu robot.toml hay marcos o articulaciones, y en su robot.toml no"]
    return tree_diff(*pair, "tu robot.toml", "su robot.toml", SESSION_TOLERANCE)


def _some(names: Sequence[str], limit: int = 6) -> str:
    return ", ".join(names[:limit]) + (f" y {len(names) - limit} más" if len(names) > limit else "")
