"""agmen.panel.foxglove — cómo ve Foxglove cada mensaje de Agmen (RFC 0002 §4.3 y RFC 0013 §3.10).

Foxglove no conoce el formato `compact`: cada mensaje se convierte a JSON, con el nombre y los campos de su propio
tipo cuando lo hay. Lo usan el puente en vivo (foxglove_live.py) y `agmen export --foxglove` (Exporter, aquí).

    Imagen, ImagenComprimida → foxglove.RawImage, foxglove.CompressedImage    (los mismos campos)
    Pose                     → foxglove.PoseInFrame    si /frames dice en qué marco está el topic
    Odometry                 → foxglove.Odometry       si el topic mueve un marco (así se saben el padre y el hijo)
    JointState<N>            → foxglove.JointStates    si el topic es el estado de un [[joints]] con N nombres
    LaserScan, PointCloud, Grid, PosesInFrame, FrameTransforms
                             → foxglove.… con el mismo nombre                 (los mismos campos, RFC 0013 §3.5)
    los marcos, y el /tf de Agmen → un solo canal /tf, foxglove.FrameTransforms

En los mensajes chicos, el tiempo sale del sobre (t_data); el marco y los nombres, del árbol. Lo que falta no se inventa: sin árbol, o si
el topic no está en él, el mensaje se ofrece con su tipo de Agmen, y View.why dice por qué.
"""

from __future__ import annotations

import json
import math
import re
from collections.abc import Callable
from dataclasses import dataclass

from .. import schema, wire
from ..hub import FRAME_TREE_SCHEMA, POSE_SCHEMAS
from ..ws import MAX_DATA
from . import foxglove_big as big
from . import foxglove_frames as ff
from .summaries import BIG_SCHEMAS

FRAMES_TOPIC, TF_TOPIC = "/frames", "/tf"
# El panel carga este módulo siempre: agmen.msgs y los de marcos, solo al usarlos.
FRAME_TREE = int(FRAME_TREE_SCHEMA, 16)
JOINT_PERIOD_NS = 1_000_000_000 // 30      # los marcos de las articulaciones: 30 veces por segundo, como mucho
FIXED_PERIOD_NS = 1_000_000_000            # los fijos: una vez por segundo
MAX_NOTICES = 100                          # avisos distintos sobre los marcos, como mucho
SOURCE_TIMEOUT_NS = 3_000_000_000          # /frames llega cada segundo: 3 s sin nada es que quien lo publicaba ya no está

# ----------------------------------------------------------------------
# Las imágenes: los mismos campos que en Foxglove (RFC 0008 D4), solo cambia el nombre
# ----------------------------------------------------------------------
_FOX_IMAGE = {
    "Imagen{time timestamp;string frame_id;u32 width;u32 height;string encoding;u32 step;bytes data}":
        "foxglove.RawImage",
    "ImagenComprimida{time timestamp;string frame_id;string format;bytes data}": "foxglove.CompressedImage",
}


def foxglove_name(layout: schema.Layout) -> str:
    return _FOX_IMAGE.get(layout.text[len(schema.PREFIX):], layout.name)


def foxglove_schema(layout: schema.Layout) -> dict:
    """El JSON Schema que se le anuncia a Foxglove de un tipo que no necesita el árbol (en los tipos de Foxglove,
    el tiempo como {sec, nsec})."""
    js = layout.json_schema()
    if foxglove_name(layout) != layout.name:
        js["properties"]["timestamp"] = _TIME
    return js


def foxglove_row(layout: schema.Layout, row: dict) -> dict:
    """Una fila decodificada → el JSON que entiende Foxglove, sin árbol (bytes en base64; tensores como
    {"shape", "data"}; en los tipos de Foxglove, el tiempo como {sec, nsec})."""
    out = big.jsonable(row)
    if foxglove_name(layout) != layout.name:
        out["timestamp"] = _time(int(row.get("timestamp", 0)))
    return out


# ----------------------------------------------------------------------
# Los esquemas de Foxglove que se completan con el árbol. Los mismos nombres y tipos que los oficiales
# (github.com/foxglove/foxglove-sdk, schemas/jsonschema); test_foxglove_marcos.py los compara con una copia
# ----------------------------------------------------------------------
def _list(items: dict) -> dict:
    return {"type": "array", "items": items}


def _obj(required: str | None = None, **props) -> dict:
    return {"type": "object", "properties": props, "required": required.split() if required else list(props)}


def _title(name: str, obj: dict) -> dict:
    return {"$schema": "https://json-schema.org/draft/2020-12/schema", "title": name, **obj}


_NUM, _TEXT = {"type": "number"}, {"type": "string"}
_UINT, _BYTES = {"type": "integer", "minimum": 0}, {"type": "string", "contentEncoding": "base64"}
_TIME = {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}}
_VEC = _obj(x=_NUM, y=_NUM, z=_NUM)
_QUAT = _obj(x=_NUM, y=_NUM, z=_NUM, w=_NUM)
_POSE = _obj(position=_VEC, orientation=_QUAT)
_FIELDS = _list(_obj(name=_TEXT, offset=_UINT, type={"title": "foxglove.NumericType", "oneOf": [
    {"title": name, "const": k} for k, name in enumerate(
        ("UNKNOWN", "UINT8", "INT8", "UINT16", "INT16", "UINT32", "INT32", "FLOAT32", "FLOAT64", "FLOAT16"))]}))

SCHEMAS = {name: _title(name, obj) for name, obj in {
    "foxglove.PoseInFrame": _obj(timestamp=_TIME, frame_id=_TEXT, pose=_POSE),
    "foxglove.Odometry": _obj("timestamp frame_id body_frame_id pose", timestamp=_TIME, frame_id=_TEXT,
                              body_frame_id=_TEXT, pose=_POSE, linear_velocity=_VEC, angular_velocity=_VEC),
    "foxglove.JointStates": _obj(timestamp=_TIME, joints=_list(_obj(
        "name", name=_TEXT, position=_NUM, velocity=_NUM, effort=_NUM))),
    "foxglove.FrameTransforms": _obj(transforms=_list(_obj(
        timestamp=_TIME, parent_frame_id=_TEXT, child_frame_id=_TEXT, translation=_VEC, rotation=_QUAT))),
    "foxglove.LaserScan": _obj(timestamp=_TIME, frame_id=_TEXT, pose=_POSE, start_angle=_NUM, end_angle=_NUM,
                               ranges=_list(_NUM), intensities=_list(_NUM)),
    "foxglove.PointCloud": _obj(timestamp=_TIME, frame_id=_TEXT, pose=_POSE, point_stride=_UINT, fields=_FIELDS,
                                data=_BYTES),
    "foxglove.Grid": _obj(timestamp=_TIME, frame_id=_TEXT, pose=_POSE, column_count=_UINT, cell_size=_obj(x=_NUM, y=_NUM),
                          row_stride=_UINT, cell_stride=_UINT, fields=_FIELDS, data=_BYTES),
    "foxglove.PosesInFrame": _obj(timestamp=_TIME, frame_id=_TEXT, poses=_list(_POSE)),
}.items()}


def _time(t_ns: int) -> dict:
    t_ns = max(0, t_ns)
    return {"sec": t_ns // 1_000_000_000, "nsec": t_ns % 1_000_000_000}


def _finite(d: dict) -> bool:
    return all(map(math.isfinite, d.values()))


# ----------------------------------------------------------------------
# Qué es cada topic
# ----------------------------------------------------------------------
_SMALL = {int(schema_id, 16): name for name, schema_id in POSE_SCHEMAS.items()}
_JOINTS = re.compile(re.escape(schema.PREFIX)
                     + r"JointState\{f32\[(\d+)\] position;f32\[\1\] velocity;f32\[\1\] effort\}")


def kind_of(layout: schema.Layout) -> tuple[str, int]:
    """("Pose" | "Odometry" | "Transform", 0), ("JointState", N) o ("", 0) si es cualquier otro tipo. Por el esquema
    completo, no por el nombre: un tipo tuyo que también se llame Pose no se toca."""
    if layout.schema_id in _SMALL:
        return _SMALL[layout.schema_id], 0
    m = _JOINTS.fullmatch(layout.text)
    return ("JointState", int(m[1])) if m else ("", 0)


@dataclass
class View:
    """Cómo se le ofrece a Foxglove un topic. `convert(fila, t_data)` da su mensaje (los bytes, tal cual), o None si la
    fila no se puede decir en ese tipo (un NaN donde Foxglove pide un número)."""
    name: str
    schema: dict
    convert: Callable[[dict, int], dict | None]
    why: str = ""                          # por qué va con su tipo de Agmen, si Foxglove tiene uno mejor
    no_number: str = "null"                # big.to_json

    def json(self, row: dict, t: int) -> bytes | None:
        out = self.convert(row, t)
        return None if out is None else big.to_json(out, self.no_number)


# Un rayo sin eco es +inf, y JSON no tiene infinito. 1e999 es un número válido en JSON que no cabe en un f64: JSON.parse,
# que es lo que usa Foxglove, lo lee como infinito, y ese rayo no se dibuja. Un null se dibujaría a 0 m, en el láser.
_INFINITE = "1e999"


def _stamped(row: dict, t: int) -> dict:
    return {**row, "timestamp": _time(row["timestamp"])}


def _scan(row: dict, t: int) -> dict | None:
    ok = math.isfinite(row["start_angle"]) and math.isfinite(row["end_angle"]) and _pose_ok(row["pose"])
    return _stamped(row, t) if ok else None


def _cloud(row: dict, t: int) -> dict | None:
    return _stamped(row, t) if _pose_ok(row["pose"]) else None


def _grid(row: dict, t: int) -> dict | None:
    return _stamped(row, t) if _pose_ok(row["pose"]) and _finite(row["cell_size"]) else None


def _poses(row: dict, t: int) -> dict | None:
    return _stamped(row, t) if all(map(_pose_ok, row["poses"])) else None


def _named(row: dict, t: int) -> dict | None:
    """Un FrameTransforms en otro topic que no es /tf (ese va en el canal de los marcos: big.NamedFrames)."""
    ok = all(_finite(x["translation"]) and _finite(x["rotation"]) for x in row["transforms"])
    return {"transforms": [_stamped(x, t) for x in row["transforms"]]} if ok else None


NAMED = BIG_SCHEMAS["FrameTransforms"]
_BIG = {BIG_SCHEMAS[name]: (f"foxglove.{name}", fn) for name, fn in (
    ("LaserScan", _scan), ("PointCloud", _cloud), ("Grid", _grid), ("PosesInFrame", _poses), ("FrameTransforms", _named))}


def view_of(topic: str, layout: schema.Layout, tree: ff.Tree | None) -> View:
    if layout.schema_id in _BIG:
        return _view(*_BIG[layout.schema_id])
    image = foxglove_name(layout) != layout.name
    plain = View(foxglove_name(layout), foxglove_schema(layout), _stamped if image else lambda row, t: row)
    kind, n = kind_of(layout)
    if kind not in ("Pose", "Odometry", "JointState"):
        return plain
    shown = ff.show(topic)
    if tree is None:
        plain.why = (f"Foxglove recibe {shown} como datos, sin dibujarlo: no ha llegado /frames, que dice los marcos y "
                     f"los nombres de las articulaciones. Lo publica agmen run")
        return plain
    if topic in tree.left_out and kind == "JointState":
        plain.why = (f"Foxglove recibe {shown} (JointState) sin nombres: su [[joints]], "
                     f"{ff.show(tree.left_out[topic])}, no se puede usar. El aviso de /frames dice por qué")
        return plain
    if topic in tree.left_out:
        plain.why = (f"Foxglove recibe {shown} ({kind}) como datos, sin dibujarla: su marco "
                     f"{ff.show(tree.left_out[topic])} no se puede usar. El aviso de /frames dice por qué")
        return plain
    if kind == "Pose":
        frame = tree.moved[topic][0][0] if topic in tree.moved else tree.frame_of.get(topic)
        if frame is None:
            plain.why = (f"Foxglove recibe {shown} (Pose) como datos, sin dibujarla: robot.toml no dice en qué marco "
                         f"está. Agrega frame = \"<un marco>\" al [[topic]] de {shown}")
            return plain
        return _view("foxglove.PoseInFrame", lambda row, t: _pose_in_frame(row, t, frame))
    if kind == "Odometry":
        if topic not in tree.moved:
            plain.why = (f"Foxglove recibe {shown} (Odometry) como datos, sin dibujarla: ningún [[frame]] de robot.toml "
                         f"lleva topic = {shown}, así que no se sabe qué marco mueve ni respecto a cuál. Agrega un "
                         f"[[frame]] propio con ese topic, ej. name = \"base_link_ruedas\", "
                         f"parent = {ff.show(tree.frame_of.get(topic, 'odom'))}, "
                         f"topic = {shown}" + (f", y quita frame del [[topic]] de {shown}" if topic in tree.frame_of else ""))
            return plain
        parent, child = tree.moved[topic][0]
        return _view("foxglove.Odometry", lambda row, t: _odometry(row, t, parent, child))
    names = tree.joints.get(topic)
    if names is None:
        plain.why = (f"Foxglove recibe {shown} (JointState) sin nombres: ningún [[joints]] de robot.toml lleva "
                     f"state = {shown}")
        return plain
    if len(names) != n:
        plain.why = (f"Foxglove recibe {shown} (JointState) sin nombres: trae {n} articulaciones y robot.toml "
                     f"nombra {len(names)}")
        return plain
    return _view("foxglove.JointStates", lambda row, t: _joint_states(row, t, names))


def _view(name: str, convert) -> View:
    return View(name, SCHEMAS[name], convert, no_number=_INFINITE if name == "foxglove.LaserScan" else "null")


def _pose_ok(pose: dict) -> bool:
    return _finite(pose["position"]) and _finite(pose["orientation"])


def _pose_in_frame(row: dict, t: int, frame: str) -> dict | None:
    return {"timestamp": _time(t), "frame_id": frame, "pose": row} if _pose_ok(row) else None


def _odometry(row: dict, t: int, parent: str, child: str) -> dict | None:
    if not _pose_ok(row["pose"]):
        return None
    out = {"timestamp": _time(t), "frame_id": parent, "body_frame_id": child, "pose": row["pose"]}
    for k in ("linear_velocity", "angular_velocity"):
        if _finite(row[k]):                # en Foxglove son opcionales: lo que no se mide no va
            out[k] = row[k]
    return out


def _joint_states(row: dict, t: int, names: list[str]) -> dict:
    joints = []
    for i, name in enumerate(names):
        j = {"name": name}
        for k in ("position", "velocity", "effort"):
            if math.isfinite(row[k][i]):   # igual: sin medir, sin campo
                j[k] = row[k][i]
        joints.append(j)
    return {"timestamp": _time(t), "joints": joints}


class Notices:
    """Los avisos sobre los marcos: cada uno se dice una sola vez, y en total MAX_NOTICES, para que un árbol hostil no
    llene los logs. `say(texto)` lo dice; `texts` guarda los ya dichos."""

    def __init__(self, say) -> None:
        self._say = say
        self.keys: set = set()
        self.texts: list[str] = []

    def once(self, key, text: str) -> None:
        if key not in self.keys and len(self.texts) < MAX_NOTICES:
            self.keys.add(key)
            self._tell(text)

    def tree(self, tree: ff.Tree) -> None:
        """Lo que no sirvió de un árbol, una frase cada cosa (frames_tree.checked_tree dice 12 y cuántas más hay)."""
        for problem in tree.problems:
            self.once(problem, f"/frames: {problem}")

    def bad_tree(self, why: str, keeps: str) -> None:
        self.once("arbol-malo", f"/frames no sirve y no se usa ({keeps}): {why}")

    def other_type(self, layout: schema.Layout) -> None:
        self.once("arbol-tipo", f"/frames llega con el tipo {ff.show(layout.name)}, que no es el FrameTree de esta "
                                f"versión de Agmen (¿lo publica otra versión, o un nodo tuyo?): no se usa, y Foxglove "
                                f"no recibe los marcos")

    def why(self, topic: str, view: "View", tree: ff.Tree | None) -> None:
        """Por qué `topic` va con su tipo de Agmen. Sin árbol, una vez para todos los topics; y si ya se dijo que el
        /frames que llega no sirve, no se dice que falta."""
        if tree is not None:
            self.once(("tipo", topic), view.why)
        elif not self.keys & {"arbol-malo", "arbol-tipo"}:
            self.once("arbol-falta", view.why)

    def _tell(self, text: str) -> None:
        if len(self.texts) == MAX_NOTICES - 1:
            text += f". Van {MAX_NOTICES} avisos distintos: ya no digo más"
        self.texts.append(text)
        self._say(text)


def nan_notice(topic: str) -> str:
    return (f"{ff.show(topic)} trae NaN o infinito en una pose, en sus ángulos o en el tamaño de sus celdas: Foxglove no "
            f"puede recibirlo así, y esos mensajes no se le mandan")


def unreadable_notice(topic: str, e: Exception) -> str:
    return f"{ff.show(topic)} trae mensajes que no se pueden leer, y no se le mandan a Foxglove: {ff.clip(str(e), 300)}"


def too_big_notice(topic: str, size: int, to: str) -> str:
    return (f"un mensaje de {ff.show(topic)} mide {size / (1 << 20):.0f} MiB al mandarlo {to}, y el máximo es "
            f"{MAX_DATA >> 20} MiB: los que miden más no se le mandan (entre los nodos no cambia nada). Publica menos datos "
            f"por mensaje, o una imagen comprimida (ImagenComprimida)")


def big_tf_notice(size: int) -> str:
    return (f"un mensaje de {TF_TOPIC} mide {size} bytes (el máximo es {big.MAX_TF_BYTES}): no se manda a Foxglove. ¿Un nodo "
            f"publica ahí marcos de más?")


def own_tf_type_notice(layout: schema.Layout) -> str:
    return (f"el topic {TF_TOPIC} llega con el tipo {ff.show(layout.name)} y debe ser FrameTransforms, de agmen.msgs: no se "
            f"junta con los marcos del robot, que usan ese mismo nombre, y Foxglove no lo ve. Publícalo en otro topic")


def tf_notice(topic: str, child: str) -> str:
    return (f"el marco {ff.show(child)} no se manda a Foxglove mientras {ff.show(topic)} traiga NaN o infinito, o un "
            f"cuaternión que no mide 1")


def tf_type_notice(topic: str, child: str, layout: schema.Layout) -> str:
    return (f"{ff.show(topic)} mueve al marco {ff.show(child)}, pero llega con el tipo {ff.show(layout.name)}: debe ser "
            f"{', '.join(ff.POSE_KINDS[:-1])} o {ff.POSE_KINDS[-1]}. Ese marco no se manda a Foxglove")


def joints_type_notice(topic: str, n: int, layout: schema.Layout) -> str:
    return (f"{ff.show(topic)} mueve marcos con {n} articulaciones, pero llega con {ff.show(layout.text[:200])}: debe "
            f"ser JointState de {n}. Esos marcos no se mandan a Foxglove")


def missing_notice(topic: str, joint: str) -> str:
    return (f"la articulación {ff.show(joint)} llega sin posición (NaN o infinito) en {ff.show(topic)}: los marcos que "
            f"mueve no se mandan a Foxglove mientras siga así")


TWO_SOURCES = ("dos publicadores se alternan en /frames (¿dos agmen run?): Foxglove usa el del que llegó primero, "
               "mientras siga publicando")


class OneSource:
    """Un solo publicador de /frames a la vez: el primero, mientras no se calle SOURCE_TIMEOUT_NS. Uno que se reinicia
    es un solo cambio de source_id, y no se avisa; dos a la vez se alternan, y eso sí (RFC 0013 §3.7)."""

    def __init__(self) -> None:
        self.source: int | None = None
        self.at = 0
        self.other = False                 # habló otro después del que vale
        self.alternate = False             # …y el que vale volvió a hablar: son dos

    def accept(self, source: int, now_ns: int) -> bool:
        """¿Vale este mensaje?"""
        if source != self.source:
            if self.source is not None and now_ns - self.at < SOURCE_TIMEOUT_NS:
                self.other = True
                return False
            self.source, self.other = source, False
        self.alternate = self.alternate or self.other
        self.at = now_ns
        return True


def topic_transforms(topic: str, tree: ff.Tree, layout: schema.Layout, rows: list[dict], t: int, say) -> list[str]:
    """Lo que dice `topic` del marco que mueve, como foxglove.FrameTransform. `say(clave, texto)` avisa una vez."""
    from ..frames_math import BadSample

    child = tree.moved[topic][0][1]
    kind = kind_of(layout)[0]
    if kind not in ff.POSE_KINDS:
        say(("tf-tipo", topic), tf_type_notice(topic, child, layout))
        return []
    out, heads = [], [ff.head(*pair) for pair in tree.moved[topic]]
    for row in rows:
        try:
            pose = ff.pose_of(kind, row)
        except BadSample:
            say(("tf-nan", topic), tf_notice(topic, child))
        else:
            out += [ff.transform_json(names, pose, t) for names in heads]
    return out


def joint_transforms(topic: str, tree: ff.Tree, layout: schema.Layout, payload, t: int, say) -> list[str]:
    """Los marcos que mueve el estado de articulaciones de `topic`, como foxglove.FrameTransform."""
    n = len(tree.joints[topic])
    if kind_of(layout) != ("JointState", n):
        say(("tf-tipo", topic), joints_type_notice(topic, n, layout))
        return []
    rows = layout.unpack_rows(payload)
    if not rows:
        return []
    out, missing = tree.joints_json(topic, rows[-1]["position"], t)      # con varias filas, la más nueva
    for joint in missing:
        say(("tf-articulacion", topic, joint), missing_notice(topic, joint))
    return out


# ----------------------------------------------------------------------
# agmen export --foxglove
# ----------------------------------------------------------------------
class Exporter:
    """Escribe en un MCAP lo mismo que el puente manda en vivo, con el /frames de la grabación.

    Cada mensaje usa el árbol que valía cuando se grabó; los anteriores al primero, el primero. /tf se escribe si se
    exporta también /frames (al exportar todo, siempre). El ritmo es el de la grabación (log_time).

    `layouts`: los topics que se exportan; `recorded`: todos los de la grabación, igual; `trees`: cada
    /frames grabado, (log_time, t_data, source_id, payload)."""

    def __init__(self, writer, layouts: dict[str, schema.Layout],
                 recorded: dict[str, schema.Layout], trees, say) -> None:
        from ..frames_tree import BadTree

        self.w, self.layouts = writer, layouts
        self.notices = Notices(say)
        self.say = self.notices.once
        if FRAMES_TOPIC in recorded and recorded[FRAMES_TOPIC].schema_id != FRAME_TREE:
            self.notices.other_type(recorded[FRAMES_TOPIC])
        self.written = self.transforms = 0
        self.trees: list[tuple[int, int, ff.Tree]] = []        # (log_time, t_data, árbol)
        last = tree = None
        only = OneSource()
        for log_time, t_data, source, payload in trees:
            if not only.accept(source, log_time):
                continue
            if payload != last:            # casi siempre es el mismo, una vez por segundo
                last = payload
                try:
                    tree = ff.read_tree(payload)
                except BadTree as e:
                    self.notices.bad_tree(str(e), "sigo con el anterior" if tree else "Foxglove no recibe los marcos")
                else:
                    self.notices.tree(tree)
            if tree is not None:           # si el nuevo no sirve, sigue el anterior
                self.trees.append((log_time, t_data, tree))
        if only.alternate:
            self.say("arbol-dos", TWO_SOURCES)
        self.at = 0                        # el árbol que vale ahora
        self.tree = self.trees[0][2] if self.trees else None
        self.views: dict[str, View] = {}
        self.chans: dict[tuple[str, str], int] = {}
        has_tf = any(t.has_transforms for _, _, t in self.trees)
        self.tf = has_tf and FRAMES_TOPIC in layouts
        if has_tf and not self.tf:
            self.say("tf-sin-frames", f"no escribo los marcos de robot.toml en {TF_TOPIC}: agrega {FRAMES_TOPIC} a la "
                                      f"lista de topics")
        elif self.tf:
            movers = set().union(*(t.movers for _, _, t in self.trees))
            if TF_TOPIC in recorded and recorded[TF_TOPIC].schema_id == NAMED:
                movers.add(TF_TOPIC)
            missing = sorted(movers & set(recorded) - set(layouts))
            if missing:
                self.say("tf-incompleto", f"en {TF_TOPIC} faltan los marcos que mueven {ff.show_some(missing)}: "
                                          f"agrégalos a la lista de topics")
        self.named = big.NamedFrames()
        for topic in layouts:              # también los topics sin mensajes
            if self._own_tf(topic):
                self._tf_channel()
            elif self._offered(topic):
                self._channel(topic)
        self.next_fixed = self.next_joints = None
        self.pending: dict[str, tuple] = {}
        self.log_time = 0

    def _own_tf(self, topic: str) -> bool:
        """El /tf de Agmen: va dentro del canal /tf de los marcos."""
        return topic == TF_TOPIC and self.layouts[topic].schema_id == NAMED

    def _offered(self, topic: str) -> bool:
        if topic != TF_TOPIC or not self.tf:
            return True
        self.say("tf-tipo-propio", own_tf_type_notice(self.layouts[topic]))
        return False

    def _add_channel(self, topic: str, name: str, js: dict) -> int:
        cid = self.chans.get((topic, name))
        if cid is None:
            sid = self.w.add_schema(name, "jsonschema", json.dumps(js, ensure_ascii=False).encode())
            cid = self.chans[topic, name] = self.w.add_channel(topic, "json", sid)
        return cid

    def _channel(self, topic: str) -> tuple[View, int]:
        view = self.views.get(topic)
        if view is None:
            view = self.views[topic] = view_of(topic, self.layouts[topic], self.tree)
        return view, self._add_channel(topic, view.name, view.schema)

    def _tf_channel(self) -> int:
        return self._add_channel(TF_TOPIC, "foxglove.FrameTransforms", SCHEMAS["foxglove.FrameTransforms"])

    def _write_tf(self, data: bytes, t: int, seq: int = 0) -> None:
        self.w.add_message(self._tf_channel(), self.log_time, max(0, t), seq, data)
        self.transforms += 1

    def message(self, topic: str, log_time: int, env: wire.Envelope, payload) -> None:
        layout = self.layouts[topic]
        own = self._own_tf(topic)
        if env.schema_id != layout.schema_id or not (own or self._offered(topic)):
            return
        self.log_time = log_time
        while self.at + 1 < len(self.trees) and self.trees[self.at + 1][0] <= log_time:
            self.at += 1
            if self.trees[self.at][2] is not self.tree:
                self.flush()
                self.tree, self.next_fixed = self.trees[self.at][2], None
                self.views.clear()
        rows = layout.unpack_rows(payload)
        if own:
            self._named(env, payload, rows)
        else:
            self._message(topic, env, rows)
        if self.tf and self.tree is not None:
            self._transforms(topic, layout, env, payload, rows)

    def _message(self, topic: str, env: wire.Envelope, rows: list[dict]) -> None:
        view, cid = self._channel(topic)
        if view.why and rows:
            self.notices.why(topic, view, self.tree)
        for row in rows:
            data = view.json(row, env.t_data)
            if data is None:
                self.say(("nan", topic), nan_notice(topic))
                continue
            self.w.add_message(cid, self.log_time, max(0, env.t_pub), env.seq & 0xFFFFFFFF, data)
            self.written += 1

    def _named(self, env: wire.Envelope, payload, rows: list[dict]) -> None:
        if len(payload) > big.MAX_TF_BYTES:
            self.say("tf-grande", big_tf_notice(len(payload)))
            return
        items = [x for row in rows for x in self.named.accept(row["transforms"], self.tree, self.log_time, self.say)]
        if items:
            self._write_tf(ff.transforms_json(items), env.t_data, env.seq & 0xFFFFFFFF)

    def _transforms(self, topic: str, layout, env, payload, rows) -> None:
        tree, now = self.tree, self.log_time
        if tree.fixed and (self.next_fixed is None or now >= self.next_fixed):
            started = self.trees[self.at][0] <= now         # antes del primer /frames, el tiempo de este mensaje
            t = self.trees[self.at][1] if started else env.t_data
            self._write_tf(tree.fixed_json(t), t)
            self.next_fixed = now + FIXED_PERIOD_NS
        if topic in tree.moved:
            items = topic_transforms(topic, tree, layout, rows, env.t_data, self.say)
            if items:
                self._write_tf(ff.transforms_json(items), env.t_data, env.seq & 0xFFFFFFFF)
        if topic in tree.joint_frames:
            self.pending[topic] = (layout, bytes(payload), env.t_data)
        if self.pending and (self.next_joints is None or now >= self.next_joints):
            self.flush()

    def flush(self) -> None:
        """Los marcos de las articulaciones que esperan su turno (al final, los últimos)."""
        items, last = [], 0
        for topic, (layout, payload, t) in self.pending.items():
            got = joint_transforms(topic, self.tree, layout, payload, t, self.say)
            items += got
            last = max(last, t) if got else last
        self.pending.clear()
        if items:
            self._write_tf(ff.transforms_json(items), last)
            self.next_joints = self.log_time + JOINT_PERIOD_NS
