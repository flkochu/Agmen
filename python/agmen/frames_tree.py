"""agmen.frames_tree — el árbol de marcos de un robot.toml como el mensaje de /frames (`FrameTree`, RFC 0013 §3.7).

    tree = frame_tree(load_config("robot.toml"))     # None si no hay marcos ni articulaciones
    tree.version                                     # el resumen de todo lo demás: tree_version(tree)
    tree_diff(uno, otro)                             # en qué se distinguen dos árboles, en palabras
    session_fields(tree), session_diff(texto, tree)  # lo mismo entre dos computadoras (la sesión de agmen agent)
    checked_tree(payload)                            # un /frames que llegó: solo lo que sirve, y qué quedó fuera

`tree_version` da el mismo número en cualquier computadora y en cualquier proceso, y no depende del orden en que están
las tablas en el archivo. Así dos computadoras saben si tienen el mismo árbol comparando un número. No calcula poses
(agmen.frames_math) ni publica nada (agmen.frames_pub).
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from collections import Counter
from collections.abc import Collection, Iterable, Mapping, Sequence
from dataclasses import replace
from typing import NamedTuple

from . import frames_math as fm
from . import hubproto as hp
from . import schema, wire
from .msgs import Frame, FrameKind, FrameTree, JointGroup, JointType, Quaternion, TopicFrame, Vector3
from .run import _PROFILE_NAME, ConfigError, _clip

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
    """El número que resume un FrameTree: cambia si cambia cualquier cosa de frames, joints o topics (§3.7). El nombre del
    robot y el perfil no cuentan. Cabe en 53 bits y nunca es 0. Las listas se ordenan por nombre (el orden de `names` de
    cada grupo sí cuenta: es el dato)."""
    content = [sorted(([f.name, _frame(f)] for f in tree.frames), key=_key),
               sorted(([g.name, _group(g)] for g in tree.joints), key=_key),
               sorted([t.topic, t.frame] for t in tree.topics)]
    digest = hashlib.sha256(_key(content).encode("ascii")).digest()
    return int.from_bytes(digest[:8], "big") >> (64 - VERSION_BITS) or 1


def _key(content) -> str:
    return json.dumps(content, ensure_ascii=True, sort_keys=True, separators=(",", ":"))


# --- Un /frames que llegó -----------------------------------------------------------------------------------------
# Lo pudo publicar cualquiera. Lo usan agmen frame, agmen run --play, la biblioteca de marcos y el puente de Foxglove.

LIST_MAX = 2000                      # marcos, grupos o topics de un árbol, como mucho (§5.2)
TF_BYTES_MAX = 1 << 20               # un mensaje de /tf, como mucho (igual que en el puente de Foxglove)
PROBLEMS_MAX = 12                    # cuántos problemas se dicen, como mucho


class BadTree(ValueError):
    """Un /frames que no se puede usar entero: no se puede leer, o pasa de LIST_MAX. Sigue valiendo el anterior."""


class CheckedTree(NamedTuple):
    tree: FrameTree                  # solo lo que sirve; `version` resume lo que llegó, no lo que quedó
    problems: list[str]              # qué quedó fuera y por qué, una frase por causa; vacía si todo sirve


def checked_tree(received: bytes | FrameTree) -> CheckedTree:
    """Revisa un /frames que llegó: el payload, o el mensaje ya leído (que no cambia). Pura: ni red, ni hilos, ni reloj.

    Las reglas son las de robot.toml. Un marco que no las cumple queda fuera con lo que cuelga de él; un grupo de
    articulaciones o el frame de un topic, solo (§5.2). BadTree si no sirve nada.

    Lo que queda se puede usar sin más revisión: nombres únicos, todo marco llega a una raíz, topics que son topics (y
    nunca una dirección), rotaciones que miden 1, ejes que no son cero, y un topic trae poses o articulaciones, no las
    dos. Una articulación que no está en ningún grupo sí se queda: la consulta dice NO_DATA.

    Una regla de robot.toml aquí no se exige: que un topic mueva un solo marco. Si llega uno que mueve dos, los dos valen
    (la pose es la misma y se puede calcular); en robot.toml es un error, porque casi siempre es un descuido."""
    if isinstance(received, FrameTree):
        tree = received
    else:
        try:
            tree = FrameTree.decode_payload(bytes(received))
        except (wire.WireError, schema.SchemaError, ValueError) as e:
            raise BadTree(f"no se puede leer: {_clip(e, 300)}. ¿Lo publica otra versión de Agmen?") from None
    for what, items in (("marcos", tree.frames), ("grupos de articulaciones", tree.joints), ("topics", tree.topics)):
        if len(items) > LIST_MAX:
            raise BadTree(f"trae {len(items)} {what} y el máximo es {LIST_MAX}")
    problems: list[str] = []
    joints = _good_groups(tree, problems)
    frames = _good_frames(tree, joints, problems)
    topics = _good_topics(tree, frames, problems)
    if len(problems) > PROBLEMS_MAX:
        problems[PROBLEMS_MAX:] = [f"y {len(problems) - PROBLEMS_MAX} problemas más"]
    return CheckedTree(replace(tree, version=tree_version(tree), frames=frames, joints=joints, topics=topics), problems)


def _topic_problem(topic: str) -> str | None:
    """Por qué un texto no es un topic tuyo; None si lo es."""
    from .hub import builtin_type

    try:
        hp.check_topic(topic)
    except hp.ProtocolError as e:
        return _clip(e, 300)
    return f"'{topic}' es un topic de Agmen" if builtin_type(topic) is not None else None


def _good_groups(tree: FrameTree, problems: list[str]) -> list[JointGroup]:
    names = Counter(g.name for g in tree.joints)
    topics = Counter(t for g in tree.joints for t in {g.state, g.command})

    def why(g) -> str | None:
        from .joints import max_joints

        if not _PROFILE_NAME.fullmatch(g.name):
            return "ese nombre no vale: letras sin acentos, dígitos, '_' o '-'"
        if names[g.name] > 1:
            return f"está {names[g.name]} veces"
        try:
            hp.check_joint_names(g.names)
        except hp.ProtocolError as e:
            return _clip(e, 300)
        if not g.state and not g.command:
            return "no tiene state ni command"
        if g.state == g.command:
            return "state y command son el mismo topic"
        for topic, kind in ((g.state, "JointState"), (g.command, "JointCommand")):
            if topic:
                problem = _topic_problem(topic)
                if problem:
                    return problem
                if topics[topic] > 1:
                    return f"otro grupo también usa '{_clip(topic)}'"
                if len(g.names) > max_joints(kind):
                    return f"tiene {len(g.names)} articulaciones y en {kind} caben {max_joints(kind)}"
        return None

    good = []
    for g in tree.joints:
        problem = why(g)
        if problem:
            problems.append(f"no uso el [[joints]] '{_clip(g.name)}': {problem}")
            continue
        for key in ("kp", "kd"):
            gains = getattr(g, key)
            if len(gains) not in (0, len(g.names)) or not all(map(math.isfinite, gains)):
                problems.append(f"no uso el {key} del [[joints]] '{g.name}': no es un número por articulación")
                g = replace(g, **{key: []})
        good.append(g)
    return good


def _good_frames(tree: FrameTree, joints: Sequence[JointGroup], problems: list[str]) -> list[Frame]:
    from .frames_config import _check_name       # aquí, y no arriba: el panel carga este módulo aunque no haya marcos

    names = Counter(f.name for f in tree.frames)
    owners = Counter(n for g in joints for n in g.names)
    carried = {t: g.name for g in tree.joints for t in (g.state, g.command) if t}

    def why(f) -> str | None:
        try:
            _check_name(f.name, "")
        except ConfigError as e:
            return str(e).removeprefix(": ")
        if names[f.name] > 1:
            return f"está {names[f.name]} veces"
        if f.kind not in _KINDS.values():
            return f"kind = {int(f.kind)} no existe en esta versión de Agmen"
        try:
            fixed = fm.rigid(f.translation, f.rotation)
            if f.kind == fm.JOINT:
                fm.unit((f.axis.x, f.axis.y, f.axis.z))
        except fm.BadSample as e:
            return f"su parte fija o su eje no sirve: {e}"
        if not f.parent and (f.kind != fm.FIXED or fixed != fm.IDENTITY):
            return "no tiene padre y dice dónde está: no hay respecto a qué ponerlo"
        if f.parent and f.parent not in names:
            return f"cuelga de '{_clip(f.parent)}', que no está"
        if f.kind == fm.TOPIC:
            if fixed != fm.IDENTITY:
                return "lo mueve un topic y además trae una parte fija"
            problem = _topic_problem(f.topic)
            if problem:
                return problem
            if f.topic in carried:
                return f"su topic, '{_clip(f.topic)}', es de las articulaciones de '{_clip(carried[f.topic])}'"
        if f.kind == fm.JOINT:
            if f.joint_type not in _JOINTS.values():
                return f"joint_type = {int(f.joint_type)} no existe en esta versión de Agmen"
            problem = hp.joint_name_problem(f.joint)
            if problem:
                return f"el nombre de su articulación {problem}"
            if owners[f.joint] > 1:
                return f"su articulación, '{f.joint}', está en {owners[f.joint]} [[joints]]"
        return None

    below: dict[str, list[str]] = {}
    for f in tree.frames:
        if f.parent:
            below.setdefault(f.parent, []).append(f.name)
    bad: dict[str, str] = {}
    for f in tree.frames:
        if f.name not in bad:
            problem = why(f)
            if problem:
                bad[f.name] = problem

    def fall(start: Iterable[str], stop: Collection[str]) -> list[str]:
        """Los que cuelgan de `start`, a cualquier profundidad, sin pasar por `stop`."""
        out, stack, seen = [], list(start), set(start)
        while stack:
            for name in below.get(stack.pop(), ()):
                if name not in seen and name not in stop:
                    seen.add(name)
                    out.append(name)
                    stack.append(name)
        return out

    roots = [f.name for f in tree.frames if not f.parent and f.name not in bad]
    good = {*roots, *fall(roots, bad)}
    lost = {n for n in names if n not in good and n not in bad}
    for name, problem in bad.items():
        with_it = [n for n in fall([name], bad) if n in lost]
        lost.difference_update(with_it)
        problems.append(f"no uso el marco '{_clip(name)}': {problem}" + (
            f". Tampoco lo que cuelga de él: {_some([_clip(n) for n in with_it])}" if with_it else ""))
    if lost:
        problems.append(f"no uso los marcos {_some([_clip(n) for n in names if n in lost])}: cuelgan unos de otros en un "
                        f"ciclo, sin raíz")
    return [f for f in tree.frames if f.name in good]


def _good_topics(tree: FrameTree, frames: Sequence[Frame], problems: list[str]) -> list[TopicFrame]:
    count = Counter(t.topic for t in tree.topics)
    there, moves = {f.name for f in frames}, {f.topic: f.name for f in frames if f.kind == fm.TOPIC}
    good, told = [], set()
    for t in tree.topics:
        problem = _topic_problem(t.topic) or (
            f"está {count[t.topic]} veces" if count[t.topic] > 1 else
            f"'{_clip(t.frame)}' no está en el árbol" if t.frame not in there else
            f"ese topic mueve al marco '{_clip(moves[t.topic])}'" if t.topic in moves else None)
        if problem is None:
            good.append(t)
        elif t.topic not in told:
            told.add(t.topic)
            problems.append(f"no uso el frame del topic '{_clip(t.topic)}': {problem}")
    return good


# --- En qué se distinguen dos árboles ---------------------------------------------------------------------------

_LABELS = {"parent": "su padre", "kind": "lo que lo mueve", "translation": "dónde está", "rotation": "cómo está girado",
           "topic": "su topic", "hold_ms": "hold_ms", "joint": "su articulación", "joint_type": "joint_type",
           "axis": "axis", "state": "state", "command": "command", "kp": "kp", "kd": "kd"}


def tree_diff(a: FrameTree, b: FrameTree, in_a: str = "la grabación", in_b: str = "robot.toml",
              tolerance: float | None = None, elsewhere: Mapping[tuple[str, str], tuple[str, ...]] | None = None,
              profile: str = "") -> list[str]:
    """En qué se distinguen dos árboles, una frase por diferencia; vacía si son iguales. Primero los nombres de las
    articulaciones (lo que más daño hace), luego los marcos y los topics. No compara el robot ni el perfil: con otro
    perfil el árbol puede ser el mismo. Los números se comparan redondeados, como en tree_version. Con `tolerance`, dónde
    está, cómo está girado y el eje son iguales si ningún número se aparta más que eso, y se dice cuánto valen.
    `elsewhere`: lo que robot.toml declara para otros perfiles que `profile` (RobotConfig.elsewhere); si solo falta por
    eso, se dice."""
    from .hub import _where_differ, names_difference

    out = []
    turns = 6 if tolerance is None else 9

    def both(what: str, mine: dict, theirs: dict) -> list[str]:
        """Dice lo que está en uno solo; devuelve lo que está en los dos."""
        for where, x, y in ((in_a, mine, theirs), (in_b, theirs, mine)):
            names = [n for n in x if n not in y]
            if names:
                why = _elsewhere(what, names, elsewhere, profile) if x is mine and elsewhere else ""
                out.append(f"solo en {where}: {what} {_some([_apart(n, y) for n in names])}{why}")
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


def _elsewhere(what: str, names: list[str], elsewhere: Mapping, profile: str) -> str:
    """De `names`, los que robot.toml sí declara, pero en un perfil que no es el que corre; "" si ninguno."""
    from .run import _of_profiles

    table = {"[[joints]]": "joints", "los marcos": "frame", "el frame de": "topic"}[what]
    groups: dict[tuple[str, ...], list[str]] = {}
    for n in names:
        if (table, n) in elsewhere:
            groups.setdefault(elsewhere[table, n], []).append(n)
    parts = []
    for profiles, those in groups.items():
        one, everyone = len(those) == 1, len(those) == len(names)
        who = (f"{'ese' if one else 'esos'} [[{table}]]" if everyone else
               f"{'el' if one else 'los'} [[{table}]] {_some([_clip(n) for n in those])}")
        parts.append(f"{who} {'es' if one else 'son'} {_of_profiles(profiles)}")
    return f" ({'; '.join(parts)}, y aquí corre el perfil '{profile}')" if parts else ""


def _same(key: str, x, y, tolerance: float | None) -> bool:
    if tolerance is None or key not in ("translation", "rotation", "axis"):
        return x == y

    def close(other) -> bool:
        return all(abs(p - q) <= tolerance for p, q in zip(x, other, strict=True))
    return close(y) or key == "rotation" and close([-v for v in y])   # q y -q son el mismo giro


def _apart(name: str, others: Collection[str]) -> str:
    """El nombre; si entre los otros hay uno distinto que se ve igual (la "á" de un carácter y la de dos), con lo que no
    es ASCII en \\uXXXX."""
    from .frames_config import _codes, _nfc

    return _codes(name) if any(n != name and _nfc(n) == _nfc(name) for n in others) else _clip(name)


def _value(key: str, x, other) -> str:
    if key == "rotation":
        return "quat " + _numbers(x) if _numbers(fm.rpy_deg(x), 4) == _numbers(fm.rpy_deg(other), 4) else \
            f"rpy_deg {_numbers(fm.rpy_deg(x), 4)}"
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
SESSION_KEYS = ("version", "frames", "joints", "topics")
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
    return {"version": tree.version,
            "frames": {f.name: written(_frame(f, 9), _FRAME_DEFAULTS) for f in tree.frames},
            "joints": {g.name: written(_group(_alone(g)), _GROUP_DEFAULTS) for g in tree.joints},
            "topics": {t.topic: t.frame for t in tree.topics}}


def session_summary(fields: dict) -> dict:
    """Lo mismo sin el detalle, para cuando no cabe: alcanza para saber si es el mismo árbol, no para decir qué cambia."""
    return {k: fields[k] for k in ("version",) if k in fields}


def _alone(g: JointGroup) -> JointGroup:
    """El grupo sin lo que la sesión ya compara en otro campo."""
    return replace(g, names=[], **({"kp": [], "kd": []} if g.command else {}))


def parse_session(value) -> tuple[int, FrameTree | None] | None:
    """El campo `marcos`, revisado: (version, el árbol o None si no cupo), o None si allá no hay marcos.
    ValueError si no vale; su texto puede citar lo que llegó: límpialo. Cuánto trae ya lo acota el tope de la línea."""
    if value == {} and isinstance(value, dict):
        return None
    _only(value, SESSION_KEYS, "marcos")
    version = value.get("version")
    if type(version) is not int or not 0 < version < 1 << VERSION_BITS:
        raise ValueError(f"version no es un entero de 1 a {(1 << VERSION_BITS) - 1}")
    if not any(k in value for k in SESSION_KEYS[1:]):
        return version, None
    for key in SESSION_KEYS[1:]:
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
    return version, FrameTree(version=version, frames=frames, joints=joints,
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


def session_diff(theirs: tuple[int, FrameTree | None] | None, mine: FrameTree | None,
                 told: Collection[str] = ()) -> list[str]:
    """Qué difiere entre el árbol de la laptop (de parse_session) y el de aquí, en frases; vacía si son el mismo. Primero
    por su `version`. Si no es la misma, número por número y con SESSION_TOLERANCE: el último bit de un seno puede
    cambiar de Windows a Linux o a ARM64. `told`: los topics de [[joints]] de los que ya
    se dijo que difieren; sus grupos no se repiten."""
    if theirs is None and mine is None:
        return []
    version, tree = theirs or (0, FrameTree())
    if mine is not None and version == tree_version(mine):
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
