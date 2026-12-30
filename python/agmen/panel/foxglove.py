"""agmen.panel.foxglove — cómo ve Foxglove cada mensaje de Agmen (RFC 0002 §4.3 y RFC 0013 §3.10).

Foxglove no conoce el formato `compact`: cada mensaje se convierte a JSON, con el nombre y los campos de su propio
tipo cuando lo hay. Lo usan el puente en vivo (foxglove_live.py) y `agmen export --foxglove` (Exporter, aquí).

    Imagen, ImagenComprimida → foxglove.RawImage, foxglove.CompressedImage    (los mismos campos)
    Pose                     → foxglove.PoseInFrame    si /frames dice en qué marco está el topic
    Odometry                 → foxglove.Odometry       si el topic mueve un marco (así se saben el padre y el hijo)
    JointState<N>            → foxglove.JointStates    si el topic es el estado de un [[joints]] con N nombres
    LaserScan, PointCloud, Grid, PosesInFrame
                             → foxglove.… con el mismo nombre                 (los mismos campos, RFC 0013 §3.5)
    los marcos, y el /tf de Agmen → un solo canal /tf, foxglove.FrameTransforms

En los mensajes chicos, el tiempo sale del sobre (t_data); el marco y los nombres, del árbol. En los grandes, del mensaje.
Lo que falta no se inventa: sin árbol, o si el topic no está en él, el mensaje se ofrece con su tipo de Agmen, y View.why
dice por qué. Lo que Foxglove no podría dibujar bien se dice, y con qué arreglarlo (§5.3).
"""

from __future__ import annotations

import json
import math
import re
import time
from collections.abc import Callable
from dataclasses import dataclass
from types import SimpleNamespace

from .. import schema, wire
from ..hub import FRAME_TREE_SCHEMA, POSE_SCHEMAS, SOURCE_GONE_S
from ..ws import MAX_DATA
from . import foxglove_big as big
from . import foxglove_frames as ff
from .summaries import BIG_SCHEMAS

FRAMES_TOPIC, TF_TOPIC = "/frames", "/tf"
# El panel carga este módulo siempre: agmen.msgs y los de marcos, solo al usarlos.
FRAME_TREE = int(FRAME_TREE_SCHEMA, 16)
JOINT_PERIOD_NS = 1_000_000_000 // 30      # los marcos de las articulaciones: 30 veces por segundo, como mucho
FIXED_PERIOD_NS = 1_000_000_000            # los fijos: una vez por segundo
# Un PosesInFrame en vivo: cada pose tarda unos 10 µs en pasar a JSON, y mientras tanto los marcos de las articulaciones
# esperan (con 100 000 poses, más de un segundo). Un camino o una nube de partículas trae cientos o unos miles.
MAX_POSES, POSE_BYTES = 5000, 56
MAX_NOTICES = 100                          # avisos distintos, como mucho
AGAIN_NS = 60_000_000_000                  # uno que se arregló se dice otra vez si vuelve a pasar tras 60 s
# §3.2 pide avisar si timestamp y t_data difieren más de 1 ms. Uno suelto es normal (armar una nube tarda), y diez seguidos
# ya no.
LATE_IN_A_ROW = 10
SOURCE_TIMEOUT_NS = int(SOURCE_GONE_S * 1e9)      # /frames llega cada segundo: sin nada, quien lo publicaba ya no está

# ----------------------------------------------------------------------
# Las imágenes: los mismos campos que en Foxglove (RFC 0008 D4), solo cambia el nombre
# ----------------------------------------------------------------------
_FOX_IMAGE = {
    "Imagen{time timestamp;string frame_id;u32 width;u32 height;string encoding;u32 step;bytes data}":
        "foxglove.RawImage",
    "ImagenComprimida{time timestamp;string frame_id;string format;bytes data}": "foxglove.CompressedImage",
}


RAW_IMAGE, JPEG_IMAGE = (schema.Layout(schema.PREFIX + text).schema_id for text in _FOX_IMAGE)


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


def _quiet(why: str, text: str) -> None:
    pass


@dataclass
class View:
    """Cómo se le ofrece a Foxglove un topic. `convert(fila, t_data, note)` da su mensaje (los bytes, tal cual), o None
    si la fila no se puede decir en ese tipo (un NaN donde Foxglove pide un número). `note(motivo, texto)`: lo que hay que
    saber de ella; Notices.message lo dice una vez."""
    name: str
    schema: dict
    convert: Callable[[dict, int, Callable], dict | None]
    why: str = ""                          # por qué va con su tipo de Agmen, si Foxglove tiene uno mejor
    no_number: str = "null"                # big.to_json
    needs_tree: bool = True                # ¿`why` podría cambiar cuando llegue /frames?
    big: "_Big | None" = None              # lo que se recuerda de un topic de mensajes grandes

    def json(self, row: dict, t: int, note=_quiet) -> bytes | None:
        out = self.convert(row, t, note)
        return None if out is None else big.to_json(out, self.no_number)


# Un rayo sin eco es +inf, y JSON no tiene infinito. 1e999 es un número válido en JSON que no cabe en un f64: JSON.parse,
# que es lo que usa Foxglove, lo lee como infinito, y ese rayo no se dibuja. Un null se dibujaría a 0 m, en el láser.
_INFINITE = "1e999"
_LAST_GOOD = "ese mensaje no se manda a Foxglove, y lo que ahí se ve es el último bueno"


class _Big:
    """Los mensajes grandes de un topic, que ya traen los campos de Foxglove: se revisan y se les cambia el tiempo."""

    def __init__(self, topic: str, name: str) -> None:
        self.shown, self.name = ff.show(topic), name
        self.frame: str | None = None      # el frame_id del último que se mandó, si falta revisarlo
        self.lost_at: float | None = None  # desde cuándo no se encuentra ese marco
        self.late = 0                      # cuántos seguidos con su timestamp lejos del sobre

    def __call__(self, row: dict, t: int, note) -> dict | None:
        if self.name == "LaserScan" and not (math.isfinite(row["start_angle"]) and math.isfinite(row["end_angle"])):
            note("medidas", f"{self.shown}: su start_angle o su end_angle es NaN o infinito: {_LAST_GOOD}")
            return None
        if self.name == "Grid" and not _finite(row["cell_size"]):
            note("medidas", f"{self.shown}: su cell_size es NaN o infinito: {_LAST_GOOD}")
            return None
        if not self._adds_up(row, note):
            return None
        if not _poses_ok(self.shown, row["poses"] if self.name == "PosesInFrame" else [row["pose"]], note):
            return None
        self.frame = row["frame_id"]
        self._time(row["timestamp"], t, note)
        out = {**row, "timestamp": _time(row["timestamp"])}
        if self.name == "LaserScan":
            bad = sum(map(math.isnan, row["ranges"]))
            if bad:
                note("lecturas", f"{self.shown}: {bad} " + ("lecturas malas (NaN) se ven" if bad > 1 else "lectura mala (NaN) se ve")
                     + " en Foxglove como sin eco; la grabación conserva el original")
            if not all(map(math.isfinite, row["intensities"])):
                note("intensidades", f"{self.shown}: sus intensities traen NaN o infinito, que Foxglove pinta con el color "
                                     f"máximo: el láser se le manda sin intensidades; la grabación conserva el original")
                out["intensities"] = []
        return out

    def _adds_up(self, row: dict, note) -> bool:
        """¿Cuadran sus datos? La misma revisión que as_array() y que el inspector: Foxglove no dice qué está mal, o dibuja
        otra cosa."""
        from .._arrays import _check_scan, check_cloud, check_grid

        try:
            if self.name == "LaserScan":
                _check_scan(row["start_angle"], row["end_angle"], row["ranges"], row["intensities"], self.name)
            elif self.name in ("PointCloud", "Grid"):
                size = {"cell_size": SimpleNamespace(**row["cell_size"])} if self.name == "Grid" else {}
                m = SimpleNamespace(**{**row, **size, "fields": [SimpleNamespace(**f) for f in row["fields"]]})
                (check_grid if size else check_cloud)(m)
        except wire.WireError as e:
            note("cuadra", f"{self.shown} no cuadra: {ff.clip(str(e).split(': ', 1)[1], 400)}: {_LAST_GOOD}")
            return False
        return True

    def _time(self, own: int, t: int, note) -> None:
        """Manda el timestamp del mensaje (§3.2), y se avisa si casi seguro está mal."""
        if own <= 0 < t:
            note("t-cero", f"{self.shown}: su timestamp es {own}, o sea 1970, y así lo recibe Foxglove: puede no dibujarlo, "
                           f"porque busca dónde estaba el robot en 1970. Llénalo con node.now()")
            return
        self.late = self.late + 1 if abs(own - t) > 1_000_000 else 0
        if self.late >= LATE_IN_A_ROW:
            note("t-lejos", f"{self.shown}: su timestamp y el t_data del sobre difieren {abs(own - t) / 1e6:.1f} ms. "
                            f"Foxglove usa timestamp, y los nodos que miran el sobre, t_data: publícalo con "
                            f"pub.publish(msg, t_data=msg.timestamp)")


def _poses_ok(shown: str, poses: list[dict], note) -> bool:
    """¿Sirven todas? La misma regla que en /tf y en robot.toml: sin NaN ni infinito, y un cuaternión que mide 1."""
    from ..frames_math import BadSample

    bad, first, why = 0, 0, ""
    for k, pose in enumerate(poses):
        try:
            ff.pose_of("Pose", pose)
        except BadSample as e:
            bad += 1
            if bad == 1:
                first, why = k, str(e)
    if not bad:
        return True
    which = "su pose no sirve" if len(poses) == 1 else f"{bad} de sus {len(poses)} poses no sirven; la primera es poses[{first}]"
    note("pose", f"{shown}: {which} ({why}): {_LAST_GOOD}")
    return False


def _image(row: dict, t: int, note) -> dict:
    return {**row, "timestamp": _time(row["timestamp"])}


NAMED = BIG_SCHEMAS["FrameTransforms"]
_BIG = {BIG_SCHEMAS[name]: name for name in ("LaserScan", "PointCloud", "Grid", "PosesInFrame")}


def view_of(topic: str, layout: schema.Layout, tree: ff.Tree | None) -> View:
    if layout.schema_id in _BIG:
        name = _BIG[layout.schema_id]
        convert = _Big(topic, name)
        view = _view(f"foxglove.{name}", convert)
        view.big = convert
        return view
    image = foxglove_name(layout) != layout.name
    plain = View(foxglove_name(layout), foxglove_schema(layout), _image if image else lambda row, t, note: row)
    if layout.schema_id == NAMED and topic != TF_TOPIC:       # el de /tf va en el canal de los marcos: big.NamedFrames
        plain.needs_tree = False
        plain.why = (f"Foxglove recibe {ff.show(topic)} (FrameTransforms) como datos, y sus marcos no se mueven: "
                     + ("los marcos que no se mueven se declaran en robot.toml, cada uno como un [[frame]] fijo"
                        if topic == "/tf_static" else f"los marcos con nombre van en {TF_TOPIC}. Publícalo ahí"))
        return plain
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
        return _view("foxglove.PoseInFrame", lambda row, t, note: _pose_in_frame(shown, row, t, frame, note))
    if kind == "Odometry":
        if topic not in tree.moved:
            plain.why = (f"Foxglove recibe {shown} (Odometry) como datos, sin dibujarla: ningún [[frame]] de robot.toml "
                         f"lleva topic = {shown}, así que no se sabe qué marco mueve ni respecto a cuál. Agrega un "
                         f"[[frame]] propio con ese topic, ej. name = \"base_link_ruedas\", "
                         f"parent = {ff.show(tree.frame_of.get(topic, 'odom'))}, "
                         f"topic = {shown}" + (f", y quita frame del [[topic]] de {shown}" if topic in tree.frame_of else ""))
            return plain
        parent, child = tree.moved[topic][0]
        return _view("foxglove.Odometry", lambda row, t, note: _odometry(shown, row, t, parent, child, note))
    names = tree.joints.get(topic)
    if names is None:
        plain.why = (f"Foxglove recibe {shown} (JointState) sin nombres: ningún [[joints]] de robot.toml lleva "
                     f"state = {shown}")
        return plain
    if len(names) != n:
        plain.why = (f"Foxglove recibe {shown} (JointState) sin nombres: trae {n} articulaciones y robot.toml "
                     f"nombra {len(names)}")
        return plain
    return _view("foxglove.JointStates", lambda row, t, note: _joint_states(row, t, names))


def _view(name: str, convert) -> View:
    return View(name, SCHEMAS[name], convert, no_number=_INFINITE if name == "foxglove.LaserScan" else "null")


def _pose_in_frame(shown: str, row: dict, t: int, frame: str, note) -> dict | None:
    return {"timestamp": _time(t), "frame_id": frame, "pose": row} if _poses_ok(shown, [row], note) else None


def _odometry(shown: str, row: dict, t: int, parent: str, child: str, note) -> dict | None:
    if not _poses_ok(shown, [row["pose"]], note):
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
    """Los avisos para quien mira en Foxglove. Cada uno se dice una vez; otra, si dejó de pasar y volvió después de
    AGAIN_NS. En total, MAX_NOTICES distintos, para que un robot hostil no llene los logs. `say(texto)` lo dice; `texts`
    guarda los ya dichos; `total`, cuántas veces pasó algo de esto, dicho o no; `clock` da ns."""

    def __init__(self, say, clock=time.monotonic_ns) -> None:
        self._say, self._clock = say, clock
        self.keys: dict = {}               # aviso → la última vez que pasó
        self.fixed: set = set()            # los que ya no pasan
        self.texts: list[str] = []
        self.total = 0
        self.topics: dict[str, set[str]] = {}            # topic → los motivos de los que ya se dijo algo

    def once(self, key, text: str) -> None:
        """Pasó lo de `key`. Con text = "": ya no pasa."""
        if not text:
            if key in self.keys:
                self.fixed.add(key)
            return
        self.total += 1
        now = self._clock()
        if key not in self.keys:
            if len(self.keys) >= MAX_NOTICES:
                return
            self.keys[key] = now
            self._tell(text)
            return
        again = key in self.fixed and now - self.keys[key] >= AGAIN_NS
        self.keys[key] = now
        self.fixed.discard(key)
        if again:
            self._say(text)

    def message(self, topic: str, found: dict[str, str]) -> None:
        """Se convirtió un mensaje de `topic`: `found` es lo que hay que decir de él, {motivo: texto}."""
        known = self.topics.get(topic)
        if known is None and not found:    # casi siempre
            return
        known = self.topics.setdefault(topic, set())
        for why in known - found.keys():
            self.once(("topic", topic, why), "")
        for why, text in found.items():
            known.add(why)
            self.once(("topic", topic, why), text)

    def tree(self, tree: ff.Tree) -> None:
        """Lo que no sirvió de un árbol, una frase cada cosa (frames_tree.checked_tree dice 12 y cuántas más hay)."""
        for key in ("arbol-malo", *(k for k in list(self.keys) if k[0] == "arbol" and k[1] not in tree.problems)):
            self.once(key, "")
        for problem in tree.problems:
            self.once(("arbol", problem), f"/frames: {problem}")

    def bad_tree(self, why: str, keeps: str) -> None:
        self.once("arbol-malo", f"/frames no sirve y no se usa ({keeps}): {why}")

    def other_type(self, layout: schema.Layout) -> None:
        self.once("arbol-tipo", f"/frames llega con el tipo {ff.show(layout.name)}, que no es el FrameTree de esta "
                                f"versión de Agmen (¿lo publica otra versión, o un nodo tuyo?): no se usa, y Foxglove "
                                f"no recibe los marcos")

    def why(self, topic: str, view: "View", tree: ff.Tree | None) -> None:
        """Por qué `topic` va con su tipo de Agmen. Sin árbol, una vez para todos los topics; y si ya se dijo que el
        /frames que llega no sirve, no se dice que falta."""
        if tree is not None or not view.needs_tree:
            self.once(("tipo", topic), view.why)
        elif not self.keys.keys() & {"arbol-malo", "arbol-tipo"}:
            self.once("arbol-falta", view.why)

    def _tell(self, text: str) -> None:
        if len(self.texts) == MAX_NOTICES - 1:
            text += f". Van {MAX_NOTICES} avisos distintos: ya no digo más"
        self.texts.append(text)
        self._say(text)


def many_poses_notice(topic: str, size: int) -> str:
    n = size // POSE_BYTES
    return (f"{ff.show(topic)} trae unas {n} poses, y en vivo Foxglove recibe hasta {MAX_POSES} por mensaje: ese no se le manda, "
            f"porque convertirlo frenaría los marcos del robot. Publica una de cada {-(-n // MAX_POSES)}; en la grabación y en "
            f"agmen export van todas")


def unreadable_notice(topic: str, e: Exception) -> str:
    return f"{ff.show(topic)} trae mensajes que no se pueden leer, y no se le mandan a Foxglove: {ff.clip(str(e), 300)}"


def slow_notice(topic: str, schema_id: int, size: int, took: float, wait: float) -> str:
    what, fix = {RAW_IMAGE: ("la imagen cruda de ", "Usa JPEG (ImagenComprimida) o baja la resolución"),
                 JPEG_IMAGE: ("la imagen de ", "Baja la resolución o la calidad del JPEG")}.get(
        schema_id, ("", "Publica menos datos por mensaje"))
    mb = lambda n: f"{n / 1e6:.{1 if n >= 1e6 else 2}f} MB"          # noqa: E731
    return (f"tu red no alcanza para {what}{ff.show(topic)} ({mb(size / took)}/s, y un mensaje mide {mb(size)}): no se te "
            f"manda, para que lo demás no te llegue tarde. {fix}. Pruebo otra vez en {wait:.0f} s; si tu red ya "
            "mejoró, quita el topic y vuelve a ponerlo, o recarga la página")


def too_big_notice(topic: str, size: int, to: str) -> str:
    return (f"un mensaje de {ff.show(topic)} mide {size / (1 << 20):.0f} MiB al mandarlo {to}, y el máximo es "
            f"{MAX_DATA >> 20} MiB: los que miden más no se le mandan (entre los nodos no cambia nada). Publica menos datos "
            f"por mensaje, o una imagen comprimida (ImagenComprimida)")


NO_TREE = (f"los marcos de {TF_TOPIC} se mandan a Foxglove sin revisar de qué cuelgan: no ha llegado /frames, que dice los "
           f"del robot. Lo publica agmen run")


def frame_problem(topic: str, frame: str, names: set[str], declared: set[str]) -> str:
    """Por qué Foxglove no podría poner junto al robot los mensajes de `topic`, medidos en `frame`; "" si está bien.
    `names`: los marcos que Foxglove recibe; `declared`: los de robot.toml, sirvan o no."""
    shown = ff.show(topic)
    if not frame:
        return (f"{shown} llega con frame_id vacío: Foxglove no sabe dónde dibujarlo. Pon ahí el marco en que se mide, "
                f"ej. frame_id = \"laser\"")
    if not names or frame in names:        # (si nadie habla de marcos, Foxglove dibuja desde el del mensaje)
        return ""
    if frame in declared:
        return (f"{shown} se mide en el marco {ff.show(frame)}, que está en robot.toml pero no se puede usar: Foxglove no "
                f"lo dibuja junto al robot. El aviso de /frames dice por qué")
    from ..frames_math import similar

    close = similar(ff.clip(frame, 60), names)
    hint = f"¿Quisiste decir {ff.show(close)}?" if close else f"Los que hay: {ff.show_some(sorted(names))}"
    return (f"{shown} se mide en el marco {ff.show(frame)}, que no está en /frames ni en {TF_TOPIC}: Foxglove no puede "
            f"dibujarlo junto al robot. {hint}")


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
    if len(out) == len(rows) * len(heads):
        say(("tf-nan", topic), "")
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
    for f, index, _ in tree.joint_frames[topic] if topic in tree.joint_frames else ():
        if f.joint not in missing:
            say(("tf-articulacion", topic, f.joint), "")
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
        self.log_time = 0
        self.notices = Notices(say, lambda: self.log_time)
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
        self.next_sweep = 0
        self.not_written = 0
        self.frames: dict[str, dict[str, None]] = {}      # topic → los frame_id de sus mensajes
        self.all_frames: set[str] = set()                 # todos los que publicó /tf, con sus padres
        self.knows_tf = TF_TOPIC in layouts or TF_TOPIC not in recorded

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
        if log_time >= self.next_sweep:    # los marcos de /tf que dejaron de llegar
            self.named.expire(log_time, self.say, self.tree)
            self.next_sweep = log_time + 1_000_000_000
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
            found: dict[str, str] = {}
            data = view.json(row, env.t_data, found.__setitem__)
            self.notices.message(topic, found)
            if data is None:
                self.not_written += 1
                continue
            if view.big and len(self.frames.setdefault(topic, {})) < 100:
                self.frames[topic][view.big.frame] = None
            self.w.add_message(cid, self.log_time, max(0, env.t_pub), env.seq & 0xFFFFFFFF, data)
            self.written += 1

    def _named(self, env: wire.Envelope, payload, rows: list[dict]) -> None:
        if len(payload) > big.MAX_TF_BYTES:
            self.notices.message(TF_TOPIC, {"grande": big_tf_notice(len(payload))})
            self.not_written += 1
            return
        self.notices.message(TF_TOPIC, {})
        if self.tree is None:
            self.say("tf-sin-arbol", NO_TREE)
        items = [x for row in rows for x in self.named.accept(row["transforms"], self.tree, self.log_time, self.say,
                                                              env.source_id, env.t_data)]
        self.all_frames.update(n for row in rows for x in row["transforms"] if x["child_frame_id"] in self.named.known
                               for n in (x["child_frame_id"], x["parent_frame_id"]))
        if items:
            self._write_tf(ff.transforms_json(items), env.t_data, env.seq & 0xFFFFFFFF)

    def finish(self) -> None:
        """Al final: los marcos que esperaban su turno, y lo que solo se sabe con la grabación completa."""
        self.flush()
        names = self.all_frames.union(*(t.names for _, _, t in self.trees))
        declared = set().union(*(t.declared for _, _, t in self.trees))
        for topic, frames in self.frames.items():
            for frame in frames:
                if not frame or self.knows_tf:           # sin exportar /tf no se sabe qué marcos trae
                    problem = frame_problem(topic, frame, names, declared)
                    if problem:
                        self.say(("marco", topic), problem)
        lost = self.not_written + self.named.left_out
        if lost:
            self.say("no-escritos", f"mensajes que no se escribieron, o no completos: {lost}. Los avisos de arriba dicen por qué")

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
