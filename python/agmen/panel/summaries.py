"""agmen.panel.summaries — lo que el inspector del panel enseña de un mensaje grande (RFC 0013 §3.5 y §7, bloque 5).

Una nube de 100 000 puntos son 1.2 MB por mensaje: mandarla entera a cada navegador para enseñar unos renglones llena el
WiFi. El navegador pide resúmenes (`"summary": true` al suscribirse) y, de los mensajes grandes de agmen.msgs, recibe en
JSON los renglones de `lines`: cuántos puntos hay, cuántos sirven, qué campos trae cada uno y entre qué valores están.

- `lines(layout, payload)` es una función pura: [(nivel, nombre, texto)].
- `Summaries` las hace en su propio hilo, sin el candado del puente, y solo si alguien las pidió: como mucho MAX_HZ por
  segundo de cada topic, y sin pasar de una quinta parte de un núcleo.

NumPy es opcional: sin él, una nube o un mapa dicen su forma y sus campos, y no el mínimo ni el máximo.
"""

from __future__ import annotations

import json
import math
import threading
import time
from enum import IntEnum

from .. import _arrays, arrow, schema, wire
from ..run import _clip

MAX_HZ = 5.0               # más rápido no se alcanza a leer
IDLE_S = 5.0               # sin nada que resumir, el hilo se acaba
REST = 4                   # descansa 4 veces lo que tardó
LIST_MAX = 12              # marcos o campos de una lista, como mucho
# Los mensajes grandes de agmen.msgs, con su schema_id escrito (lo revisa test_panel_resumen.py): agmen.msgs se carga
# hasta que llega uno.
BIG_SCHEMAS = {"LaserScan": 0xde0034a32f1e5e0c, "PointCloud": 0x09ac145efc4b2b42, "Grid": 0xbb40b4446256d96f,
               "PosesInFrame": 0x1828de147188788b, "FrameTransforms": 0x288813c49b0df461,
               "JointTrajectory": 0x5138fada51a98b70}
_BIG = {schema_id: name for name, schema_id in BIG_SCHEMAS.items()}


def is_big(schema_id: int) -> bool:
    return schema_id in _BIG


# ----------------------------------------------------------------------
# Los renglones
# ----------------------------------------------------------------------
def _n(v: int) -> str:
    return f"{v:,}".replace(",", " ")


def _plural(n: int, one: str, many: str) -> str:
    return f"{_n(n)} {one if n == 1 else many}"


def _num(v: float) -> str:
    return f"{v:.6g}"


def _xyz(v, names: str = "xyz") -> str:
    return " · ".join(f"{k} {_num(getattr(v, k))}" for k in names)


def _pose(name: str, p, level: int = 0) -> list:
    return [(level, name, ""), (level + 1, "position", _xyz(p.position)),
            (level + 1, "orientation", _xyz(p.orientation, "xyzw"))]


def _angle(a: float) -> str:
    return f"{_num(a)} rad ({math.degrees(a):.1f}°)"


def _numpy():
    try:
        import numpy

        return numpy
    except ImportError:
        return None


def _span(values) -> str:
    """El mínimo y el máximo, y cuántos no son un número. `values`: una lista o un arreglo de NumPy."""
    if hasattr(values, "dtype"):
        good = values.reshape(-1)
        if values.dtype.kind == "f" and not (ok := _numpy().isfinite(good)).all():
            good = good[ok]
        total, low, high = values.size, *((good.min(), good.max()) if len(good) else (0, 0))
    else:
        good = [v for v in values if math.isfinite(v)]
        total, low, high = len(values), *((min(good), max(good)) if good else (0, 0))
    if not total:
        return "vacío"
    text = f"de {_num(float(low))} a {_num(float(high))}" if len(good) else "ninguno es un número"
    bad = total - len(good)
    return text + (f" · {_n(bad)} NaN o infinito" if bad and len(good) else "")


def _scan(m) -> list:
    ranges, intensities = m.ranges, m.intensities
    n, good = len(ranges), [(r, k) for k, r in enumerate(ranges) if math.isfinite(r)]
    step = (m.end_angle - m.start_angle) / (n - 1) if n > 1 else 0.0
    at = lambda hit: f"{_num(hit[0])} m, a {_angle(m.start_angle + hit[1] * step)}"       # noqa: E731
    out = [*_pose("pose", m.pose), (0, "start_angle", _angle(m.start_angle)), (0, "end_angle", _angle(m.end_angle)),
           (0, "ranges", _plural(n, "rayo", "rayos")), (1, "con distancia", _n(len(good)))]
    for name, count in (("sin eco (+inf)", sum(r == math.inf for r in ranges)),
                        ("demasiado cerca (-inf)", sum(r == -math.inf for r in ranges)),
                        ("lectura mala (NaN)", sum(r != r for r in ranges))):
        if count:
            out.append((1, name, _n(count)))
    if good:
        out += [(1, "lo más cerca", at(min(good))), (1, "lo más lejos", at(max(good, key=lambda h: h[0])))]
    out.append((0, "intensities", f"{_n(len(intensities))} · {_span(intensities)}" if len(intensities) else "vacío"))
    try:
        _arrays._check_scan(m.start_angle, m.end_angle, ranges, intensities, "LaserScan")
    except wire.WireError as e:
        out.append((0, "⚠", _clip(e, 400)))
    return out


def _fields(fields, values) -> list:
    """Un renglón por campo. `values(nombre)`: sus números, o None si no se pueden sacar."""
    out = [(0, "fields", _plural(len(fields), "campo", "campos"))]
    for f in fields[:LIST_MAX]:
        a = values(f.name)
        kind = f.type.name if isinstance(f.type, IntEnum) else f"tipo {int(f.type)}"
        out.append((1, _clip(f.name), f"{kind} · byte {f.offset}" + ("" if a is None else f" · {_span(a)}")))
    if len(fields) > LIST_MAX:
        out.append((1, "…", f"y {len(fields) - LIST_MAX} más"))
    return out


_NO_NUMPY = (0, "mínimo y máximo", "necesita NumPy en la computadora del panel: pip install numpy")


def _cloud(m) -> list:
    _arrays.check_cloud(m)
    size = memoryview(m.data).nbytes
    out, end = _pose("pose", m.pose), [(0, "data", f"{_n(size)} bytes")]
    if _numpy() is None:
        points = (0, "puntos", f"{_n(size // m.point_stride)} de {m.point_stride} bytes")
        return out + [points] + _fields(m.fields, lambda name: None) + [_NO_NUMPY] + end
    a = m.as_array()
    np = _numpy()
    out.append((0, "puntos", f"{_n(len(a))} de {m.point_stride} bytes"))
    ok = np.ones(len(a), bool)
    for c in "xyz":
        if c in a.dtype.names:
            ok &= np.isfinite(a[c])
    out.append((1, "con posición", _n(int(ok.sum()))))
    return out + _fields(m.fields, lambda name: a[name]) + end


def _grid(m) -> list:
    _arrays.check_grid(m)
    size = memoryview(m.data).nbytes
    rows = size // m.row_stride
    cell = m.cell_size
    out = [*_pose("pose", m.pose), (0, "celdas", f"{_n(rows)} renglones × {_n(m.column_count)} columnas"),
           (1, "mide", f"{_num(m.column_count * cell.x)} × {_num(rows * cell.y)} m"),
           (1, "cell_size", f"{_num(cell.x)} × {_num(cell.y)} m"),
           (1, "cell_stride", _plural(m.cell_stride, "byte", "bytes")), (1, "row_stride", _plural(m.row_stride, "byte", "bytes"))]
    end = [(0, "data", f"{_n(size)} bytes")]
    if _numpy() is None:
        return out + _fields(m.fields, lambda name: None) + [_NO_NUMPY] + end
    a = m.as_array()
    out += _fields(m.fields, lambda name: a if a.dtype.names is None else a[name])
    if [(f.name, f.type) for f in m.fields] == [("occupancy", 2)]:       # 2 es INT8
        free, busy, unknown = (int((a == v).sum()) for v in (0, 100, -1))
        out += [(1, "libres (0)", _n(free)), (1, "ocupadas (100)", _n(busy)), (1, "no se sabe (-1)", _n(unknown)),
                (1, "en medio", _n(a.size - free - busy - unknown))]
    return out + end


def _poses(m) -> list:
    points = [(p.position.x, p.position.y, p.position.z) for p in m.poses]
    out = [(0, "poses", _plural(len(points), "pose", "poses"))]
    if points:
        out += [(1, "largo del camino", f"{_num(sum(map(math.dist, points, points[1:])))} m")]
        out += [(1, k, _span(v)) for k, v in zip("xyz", zip(*points))]
        out += _pose("la primera", m.poses[0], 1) + _pose("la última", m.poses[-1], 1)
    return out


def _named(m) -> list:
    out = [(0, "transforms", _plural(len(m.transforms), "marco", "marcos"))]
    for x in m.transforms[:LIST_MAX]:
        out.append((1, f"{_clip(x.parent_frame_id)} → {_clip(x.child_frame_id)}", _xyz(x.translation)))
    if len(m.transforms) > LIST_MAX:
        out.append((1, "…", f"y {_n(len(m.transforms) - LIST_MAX)} más"))
    return out


def _trajectory(m) -> list:
    t = m.time_from_start
    out = [(0, "joints", _clip(m.joints, 60) or "(vacío)"), (0, "instantes", _n(len(t)))]
    if len(t):
        out.append((1, "time_from_start", f"de {_num(t[0] / 1e9)} a {_num(t[-1] / 1e9)} s"))
    for name in ("positions", "velocities", "accelerations", "effort"):
        x = getattr(m, name)
        shape = " × ".join(map(_n, x.shape))
        values = x if hasattr(x, "dtype") else arrow._flat(x.data)
        out.append((0, name, f"{shape} · {_span(values)}" if len(values) else "vacío"))
    try:
        m.check()
    except wire.WireError as e:            # agmen topic echo tampoco la revisa: quien mueve el robot, sí (§5.3)
        out.append((0, "⚠", _clip(e, 400)))
    return out


_LINES = {"LaserScan": _scan, "PointCloud": _cloud, "Grid": _grid, "PosesInFrame": _poses, "FrameTransforms": _named,
          "JointTrajectory": _trajectory}


def lines(schema_id: int, payload) -> list[tuple[int, str, str]]:
    """Los renglones del inspector para un mensaje grande: (nivel, nombre, texto). Si trae algo que no cuadra, lo dice en
    un renglón con ⚠; no lanza errores por lo que venga en el mensaje."""
    from .. import msgs

    name, out = _BIG[schema_id], []
    try:
        m = getattr(msgs, name).decode_payload(payload)
        if hasattr(m, "timestamp"):
            out.append((0, "timestamp", str(m.timestamp)))
        if hasattr(m, "frame_id"):
            out.append((0, "frame_id", json.dumps(_clip(m.frame_id, 60), ensure_ascii=False)))
        out += _LINES[name](m)
    except (wire.WireError, schema.SchemaError, ValueError, OverflowError) as e:
        out.append((0, "⚠", _clip(e, 400)))
    return out


# ----------------------------------------------------------------------
# El hilo
# ----------------------------------------------------------------------
class Summaries:
    """Guarda el último mensaje grande de cada topic y publicador que alguien quiere ver, y lo resume en su hilo.
    `lock` es el candado del puente; los métodos que terminan en _locked lo piden ya tomado."""

    def __init__(self, lock) -> None:
        self.lock = lock
        self.waiting: dict[tuple[int, int], tuple] = {}      # (topic_id, source_id) → (topic, layout, env, payload, a quién)
        self.wake = threading.Event()
        self.thread: threading.Thread | None = None

    def put_locked(self, topic: str, layout: schema.Layout, env: wire.Envelope, payload, sockets: list) -> None:
        key = (env.topic_id, env.source_id)
        old = self.waiting.pop(key, None)
        sockets = [*sockets, *(s for s in old[4] if s not in sockets)] if old else sockets
        self.waiting[key] = (topic, layout, env, payload, sockets)
        if self.thread is None:
            self.thread = threading.Thread(target=self._run, daemon=True, name="panel-resumenes")
            self.thread.start()
        self.wake.set()

    def _run(self) -> None:
        while True:
            self.wake.wait(IDLE_S)
            with self.lock:
                self.wake.clear()
                if not self.waiting:
                    self.thread = None
                    return
                work, self.waiting = self.waiting, {}
            start = time.perf_counter()        # monotonic avanza a saltos de 15.6 ms en Windows (Python ≤ 3.12)
            for topic, layout, env, payload, sockets in work.values():
                try:
                    msg = summary(topic, layout, env, payload)
                except Exception as e:     # que un error no deje al inspector sin nada, ni calle
                    msg = summary(topic, layout, env, None, f"no pude resumirlo: {type(e).__name__}: {_clip(e, 300)}")
                for ws in sockets:
                    ws.send_text(msg)
            time.sleep(REST * (time.perf_counter() - start))


def summary(topic: str, layout: schema.Layout, env: wire.Envelope, payload, problem: str = "") -> str:
    """Lo que recibe el navegador. Los números de 64 bits van como texto: en JavaScript no caben exactos."""
    return json.dumps({"op": "summary", "topic": topic, "type": layout.name, "schema": layout.text, "seq": str(env.seq),
                       "source": f"{env.source_id:#018x}", "t_data": str(env.t_data),
                       "bytes": env.header_len + env.payload_len,
                       "lines": [(0, "⚠", problem)] if problem else lines(env.schema_id, payload)})
