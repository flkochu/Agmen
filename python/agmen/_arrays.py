"""agmen._arrays — as_array() y from_array() de los mensajes grandes de agmen.msgs (RFC 0013 §3.5).

    nube.as_array()["x"]                         # PointCloud → arreglo con campos con nombre
    PointCloud.from_array(puntos)                # (N, 3): x, y, z · (N, 4): x, y, z, intensity
    mapa.as_array()                              # Grid → (renglones, columnas)
    Grid.from_occupancy(celdas, 0.05, occupied=100)   # mapa de ocupación: -1 no se sabe, 0 libre, 100 ocupado
    laser.as_array(), laser.angles()             # LaserScan → distancias y ángulos
    laser.points()                               # LaserScan → (N, 3): los puntos que vio
    trayectoria.check()                          # antes de mover nada: ¿es coherente?
    trayectoria.as_array()                       # JointTrajectory → positions, (T, N), ya revisada

as_array() apunta a la memoria del mensaje, sin copiar. Lo que llega de la red es de
solo lectura: para cambiarlo, .copy(). La excepción es LaserScan: en agmen.msgs, un `f64[]` llega como
lista de Python y pasarlo a arreglo lo copia; con agmen.msgs.types(numpy=True)
llega como arreglo y no se copia.

Antes de leer se revisa que los datos cuadren: si no, wire.WireError dice qué
pasó. Nunca se lee fuera de `data`. Los números van en little-endian: un arreglo
big-endian se convierte al armar el mensaje (mismos valores, otros bytes).

NumPy se importa al usarlo: el resto de Agmen funciona sin él, y check() y points() también.
"""

from __future__ import annotations

import math
import operator
import struct
import sys
from collections.abc import Sequence
from itertools import chain

from . import arrow, schema, wire

# NumericType → su nombre y su dtype de NumPy. UNKNOWN (0) no tiene.
_TYPES = {1: ("UINT8", "<u1"), 2: ("INT8", "<i1"), 3: ("UINT16", "<u2"), 4: ("INT16", "<i2"), 5: ("UINT32", "<u4"),
          6: ("INT32", "<i4"), 7: ("FLOAT32", "<f4"), 8: ("FLOAT64", "<f8"), 9: ("FLOAT16", "<f2")}
_INT8 = 2
_NAMES = {fmt[1:]: name for name, fmt in _TYPES.values()}      # "f4" → "FLOAT32"
_MAX_STRIDE = 2**31 - 1          # lo más que NumPy deja medir a un elemento
OCCUPANCY = "occupancy"


def _np(what: str):
    try:
        import numpy

        return numpy
    except ImportError:
        raise ImportError(f"{what} necesita NumPy: pip install numpy") from None


# Qué hacer con lo que tapa una máscara: una receta que funciona copiada, nunca un 0 (parecería un dato bueno).

def _fill_nan(value) -> str:
    return f"Llena esos lugares con nan: {arrow.fill_nan(value)}"


def _fill_gone(value) -> str:
    return "Quita esos instantes: ni una posición ni un tiempo pueden faltar"


def _fill_minus_1(value) -> str:
    expr, dt = arrow.mask_expr(value)
    if dt.kind in "ub":                        # ahí no cabe -1 (y en bool, -1 es True)
        expr += ".astype(np.int64)"
    return f"Llena esos lugares con -1 (no se sabe): {expr}.filled(-1)"


def _fill_pixel(value) -> str:
    return f"Llena esos lugares con el valor que quieras que se vea ahí: {arrow.mask_expr(value)[0]}.filled(valor)"


def _fill_map(value) -> str:
    expr, dt = arrow.mask_expr(value)
    if dt.names is not None:
        return _fill_nan(value)
    if dt.kind in "ub":                        # al entero con signo que sigue: Foxglove no tiene int64
        expr += f".astype(np.{'int16' if dt.itemsize == 1 else 'int32' if dt.itemsize == 2 else 'float64'})"
    if dt.kind != "f":
        return f"Llena esos lugares con -1 (no se sabe): {expr}.filled(-1)"
    return (f"Si es un mapa de ocupación, llena esos lugares con -1 (no se sabe): {expr}.filled(-1). Si no, con nan: "
            f"{expr}.filled(np.nan)")


def _no_mask(value, what: str, hint=_fill_nan) -> None:
    """Un arreglo con máscara (np.ma), también dentro de listas, perdería la máscara sin avisar."""
    if schema.mask_depth(value) is not None:
        raise wire.WireError(f"{what}: {arrow.mask_text(hint(value))}")


def _time(timestamp, what: str) -> int:
    """El timestamp de un mensaje: si no lo dan, la hora de Agmen."""
    if timestamp is None:
        return wire.now_ns()
    if schema.is_masked(timestamp):        # operator.index daría lo que tapa la máscara
        raise wire.WireError(f"{what}: timestamp trae una máscara (np.ma): pon la hora en un entero, o no lo des y lleva "
                             f"la hora de Agmen")
    try:
        return operator.index(timestamp)
    except TypeError:
        raise wire.WireError(f"{what}: timestamp es {arrow.short(timestamp)}: son nanosegundos, en un entero. La hora de Agmen "
                             f"es agmen.clock.now_ns() (time.time() da segundos), y es la que lleva si no das "
                             f"timestamp") from None


def _whole(value, what: str) -> int:
    """`value` como entero de Python (un numpy.uint32 daría la vuelta al sumarlo)."""
    if schema.is_masked(value):            # operator.index daría lo que tapa la máscara
        raise wire.WireError(f"{what} trae una máscara (np.ma): debe ser un entero")
    try:
        return operator.index(value)
    except TypeError:
        raise wire.WireError(f"{what} es {arrow.short(value)}: debe ser un entero") from None


def _array(np, value, what: str, hint=_fill_nan):
    _no_mask(value, what, hint)
    try:
        return np.asarray(value)
    except (TypeError, ValueError) as e:
        raise wire.WireError(f"{what}: no pude hacer un arreglo con lo que llegó ({e})") from None


def _has_bool(np, value) -> bool:
    """¿Trae un bool (de Python o de NumPy) en alguna de sus listas, a cualquier nivel? `value` ya se pudo hacer arreglo de
    números, así que sus listas son parejas y terminan."""
    level = [value]
    while level:
        kinds = set(map(type, level))      # por tipos: una lista de números casi no lo nota
        if bool in kinds or np.bool_ in kinds:
            return True
        if any(issubclass(k, np.ndarray) for k in kinds) and any(
                isinstance(x, np.ndarray) and x.dtype.kind == "b" for x in level):
            return True
        deeper = {k for k in kinds if issubclass(k, Sequence)}
        level = list(chain.from_iterable(x for x in level if type(x) in deeper)) if deeper else []
    return False


def _numbers(np, value, what: str, dtype: str, hint=_fill_nan):
    """`value` como arreglo de `dtype` (en little-endian). Solo números reales: ni textos, ni bool, ni complejos.

    El bool se busca en todos los niveles de una lista, porque NumPy lo haría 1.0 junto a los decimales. Lo usan los
    láseres y las trayectorias. Las nubes y los mapas no pasan por aquí: en una lista de 100 000 puntos, buscarlo suma
    40 % al tiempo. Ahí se rechaza un arreglo de puros bool, y uno revuelto con números en una lista entra como 1 o 0."""
    a = _array(np, value, what, hint)
    if not isinstance(value, np.ndarray) and a.dtype.kind in "iuf" and _has_bool(np, value):
        raise wire.WireError(f"{what}: se esperaban números y llegó un bool")
    if a.dtype == object and a.size and set(map(type, a.flat)) <= {int, float}:  # enteros que no caben en un i64
        try:
            a = a.astype("<f8")
        except OverflowError:
            raise wire.WireError(f"{what}: trae un entero que no cabe en un f64") from None
    if a.size and a.dtype.kind not in "iuf":
        raise wire.WireError(f"{what}: se esperaban números y llegó un arreglo de {a.dtype}")
    if a.dtype == dtype:
        return a
    with np.errstate(over="ignore"):       # un f64 que no cabe en f32 queda en inf, y check() lo dice
        return a.astype(dtype, copy=False)


def _view(data, what: str) -> memoryview:
    try:
        return memoryview(data).cast("B")
    except TypeError:
        raise wire.WireError(f"{what}: 'data' debe ser bytes seguidos (bytes o un arreglo contiguo), no "
                             f"{type(data).__name__}") from None


# ---------------------------------------------------------------------------
# PackedElementField ↔ dtype con nombres
# ---------------------------------------------------------------------------

def _dtype(np, fields, stride: int, what: str, stride_name: str):
    """El dtype de un punto o de una celda, ya revisado."""
    return np.dtype(_check_fields(fields, stride, what, stride_name))


def _check_fields(fields, stride: int, what: str, stride_name: str) -> dict:
    """Cada campo cabe en `stride` y ninguno se encima con otro. Da lo que pide numpy.dtype, sin usar NumPy."""
    if not isinstance(fields, (list, tuple)):
        raise wire.WireError(f"{what}: fields es una lista de PackedElementField, no {arrow.short(fields)}")
    if not fields:
        raise wire.WireError(f"{what}: no trae campos (fields está vacío): no se sabe cómo leer 'data'")
    stride = _whole(stride, f"{what}: {stride_name}")
    if not 0 < stride <= _MAX_STRIDE:
        raise wire.WireError(f"{what}: {stride_name} es {arrow.short(stride)}: debe ser de 1 a {_MAX_STRIDE} bytes")
    names, formats, spans, seen = [], [], [], set()
    for f in fields:
        try:
            name, offset, number = f.name, operator.index(f.offset), operator.index(f.type)
        except (AttributeError, TypeError):
            name = None
        if not isinstance(name, str):
            raise wire.WireError(f"{what}: fields es una lista de PackedElementField(nombre, offset, tipo) y "
                                 f"trae {arrow.short(f)}")
        if number == 0:
            raise wire.WireError(f"{what}: el campo '{name}' es de tipo UNKNOWN y no se sabe cómo leerlo: quien "
                                 f"publica debe decir cuál es ({', '.join(_NAMES.values())})")
        if number not in _TYPES:
            raise wire.WireError(f"{what}: el campo '{name}' es de tipo {arrow.short(number)}, que no es un NumericType "
                                 f"({', '.join(_NAMES.values())})")
        kind, fmt = _TYPES[number]
        if not name or name in seen:
            raise wire.WireError(f"{what}: " + (f"el campo '{name}' está dos veces" if name else
                                                "un campo no tiene nombre"))
        end = offset + int(fmt[2])
        if offset < 0 or end > stride:
            raise wire.WireError(f"{what}: el campo '{name}' ({kind}) va del byte {arrow.short(offset)} al "
                                 f"{arrow.short(end)} y {stride_name} es {stride}: se sale")
        seen.add(name)
        names.append(name)
        formats.append(fmt)
        spans.append((offset, end, name))
    ordered = sorted(spans)
    for (_, end, a), (start, _, b) in zip(ordered, ordered[1:]):
        if start < end:
            raise wire.WireError(f"{what}: los campos '{a}' y '{b}' se enciman ('{b}' empieza en el byte {start} y "
                                 f"'{a}' termina en el {end})")
    return {"names": names, "formats": formats, "offsets": [s[0] for s in spans], "itemsize": stride}


def _numeric_type(mod, dt, name: str, what: str):
    kind = _NAMES.get(f"{dt.kind}{dt.itemsize}") if dt.fields is None and dt.subdtype is None else None
    if kind is None:
        why = ("trae varios números: sepáralo en un campo por número (ej. x, y, z)"
               if dt.fields is not None or dt.subdtype is not None else
               f"es {dt} y Foxglove no tiene ese tipo: conviértelo antes con astype() a uno de "
               f"{', '.join(_NAMES)}")
        raise wire.WireError(f"{what}: el campo '{name}' {why}")
    return mod.NumericType[kind]


def _pack(np, mod, a, names, what: str, stride_name: str):
    """→ (fields, bytes por elemento, los bytes). `a` tiene campos con nombre, o
    `names` y una columna por nombre en su última dimensión.

    Los huecos entre campos salen siempre en cero. NumPy no los llena al copiar ni al filtrar (a[a["x"] > 0]), ni los
    quita al escoger campos (a[["x", "y"]]): traen memoria vieja del proceso o los campos que no se querían mandar."""
    if a.dtype.fields is not None:
        fields = [mod.PackedElementField(name, a.dtype.fields[name][1],
                                         _numeric_type(mod, a.dtype.fields[name][0], name, what))
                  for name in a.dtype.names]
        stride = a.dtype.itemsize
    else:
        kind, size = _numeric_type(mod, a.dtype, names[0], what), a.dtype.itemsize
        fields = [mod.PackedElementField(name, k * size, kind) for k, name in enumerate(names)]
        stride = size * len(names)
    _dtype(np, fields, stride, what, stride_name)          # campos encimados, nombres repetidos...
    little = a.dtype.newbyteorder("<")
    if a.dtype.fields is not None and sum(a.dtype.fields[name][0].itemsize for name in names) < stride:
        data = np.zeros(a.shape, dtype=little)
        for name in names:
            data[name] = a[name]
    else:
        data = np.ascontiguousarray(a, dtype=little)
    return fields, stride, data.reshape(-1).view("u1")


def _common(what: str, timestamp, frame_id: str, pose) -> dict:
    out = {"timestamp": _time(timestamp, what), "frame_id": frame_id}
    if pose is not None:
        out["pose"] = pose
    return out


# ---------------------------------------------------------------------------
# PointCloud
# ---------------------------------------------------------------------------

def cloud_as_array(self):
    """Los puntos como numpy.ndarray de N con campos con nombre (nube["x"], nube["intensity"]...), sin copiar.

    Un punto con NaN es un punto sin medida: se entrega tal cual. Para tener (N, 3):
    numpy.lib.recfunctions.structured_to_unstructured(a[["x", "y", "z"]])."""
    np = _np("PointCloud.as_array()")
    fields, data = check_cloud(self)
    dt = np.dtype(fields)
    return np.ndarray((data.nbytes // dt.itemsize,), dtype=dt, buffer=data)


def check_cloud(cloud) -> tuple[dict, memoryview]:
    """¿Cuadran sus datos? Si no, WireError dice por qué. Sin NumPy: también lo usa el panel, para no enseñar ni mandar a
    Foxglove una nube mal armada. Da los campos (para numpy.dtype) y los datos."""
    fields = _check_fields(cloud.fields, cloud.point_stride, "PointCloud", "point_stride")
    data = _view(cloud.data, "PointCloud")
    if data.nbytes % fields["itemsize"]:
        raise wire.WireError(f"PointCloud: 'data' mide {data.nbytes} bytes y no es un número entero de puntos de "
                             f"{fields['itemsize']} bytes (point_stride)")
    return fields, data


def _cloud_from_array(mod, cls, array, fields=None, *, timestamp=None, frame_id="", pose=None):
    what = "PointCloud.from_array"
    np = _np(what)
    a = _array(np, array, what)
    if a.dtype.fields is not None:
        if fields is not None:
            raise wire.WireError(f"{what}: el arreglo ya trae los nombres de sus campos: no pases fields=")
        if a.ndim != 1:
            raise wire.WireError(f"{what}: se esperaba un arreglo de N puntos, no de forma {a.shape}: usa "
                                 f"arreglo.reshape(-1)")
        names = a.dtype.names
    else:
        if a.ndim != 2:
            raise wire.WireError(f"{what}: se esperaba un arreglo (N, campos) o uno con campos con nombre, no de forma "
                                 f"{a.shape}" + (f": usa arreglo.reshape(-1, {a.shape[-1]})" if a.ndim > 2 else ""))
        columns = a.shape[1]
        if fields is None:
            if columns not in (3, 4):
                raise wire.WireError(f"{what}: con {columns} columnas no sé cómo se llaman: pásalas, ej. "
                                     f"fields=(\"x\", \"y\", \"z\", ...)")
            fields = ("x", "y", "z", "intensity")[:columns]
        names = (fields,) if isinstance(fields, str) else fields
        if not isinstance(names, (list, tuple)) or not all(isinstance(c, str) for c in names):
            raise wire.WireError(f"{what}: fields son los nombres de las columnas, en orden, ej. "
                                 f"(\"x\", \"y\", \"z\", \"intensity\"); llegó {arrow.short(fields)}")
        if len(names) != columns:
            raise wire.WireError(f"{what}: fields trae {len(names)} nombres y el arreglo {columns} columnas")
    if sum(c in names for c in "xyz") < 2:
        raise wire.WireError(f"{what}: hacen falta al menos dos de x, y, z para saber dónde está cada punto; llegaron "
                             f"{', '.join(names) or 'ninguno'}")
    packed, stride, data = _pack(np, mod, a, names, what, "point_stride")
    return cls(point_stride=stride, fields=packed, data=data, **_common(what, timestamp, frame_id, pose))


# ---------------------------------------------------------------------------
# Grid
# ---------------------------------------------------------------------------

def grid_as_array(self):
    """El mapa como numpy.ndarray de (renglones, columnas), sin copiar. Con un solo campo, sus números; con
    varios, un arreglo con campos con nombre (mapa["elevation"]).

    El renglón 0 es el de y = 0 (el de abajo, junto a `pose`): una imagen va al revés (numpy.flipud).
    Para navegar con un mapa de ocupación usa occupancy(), que además revisa que lo sea."""
    np = _np("Grid.as_array()")
    fields, columns, row, data = check_grid(self)
    dt = np.dtype(fields)
    cells = np.ndarray((data.nbytes // row, columns), dtype=dt, buffer=data, strides=(row, dt.itemsize))
    return cells[self.fields[0].name] if len(self.fields) == 1 else cells


def check_grid(grid) -> tuple[dict, int, int, memoryview]:
    """¿Cuadran sus datos? Como check_cloud. Da los campos, las columnas, los bytes por renglón y los datos."""
    fields = _check_fields(grid.fields, grid.cell_stride, "Grid", "cell_stride")
    try:
        _check_cell(grid.cell_size.x, grid.cell_size.y, "Grid")
    except (AttributeError, TypeError, OverflowError):
        raise wire.WireError(f"Grid: cell_size es {arrow.short(grid.cell_size)}: debe ser un Vector2(x, y), en "
                             f"metros") from None
    cell = fields["itemsize"]
    columns, row = _whole(grid.column_count, "Grid: column_count"), _whole(grid.row_stride, "Grid: row_stride")
    if columns <= 0:
        raise wire.WireError(f"Grid: column_count es {arrow.short(columns)}: un mapa tiene al menos una columna")
    if row < columns * cell:
        raise wire.WireError(f"Grid: row_stride es {arrow.short(row)} y un renglón de {arrow.short(columns)} columnas de "
                             f"{cell} bytes mide {arrow.short(columns * cell)}")
    data = _view(grid.data, "Grid")
    if data.nbytes % row:
        raise wire.WireError(f"Grid: 'data' mide {data.nbytes} bytes y no es un número entero de renglones de "
                             f"{arrow.short(row)} bytes (row_stride)")
    return fields, columns, row, data


def _check_cell(x, y, what: str) -> None:
    if not (math.isfinite(x) and math.isfinite(y) and x > 0 and y > 0):
        raise wire.WireError(f"{what}: cell_size es ({x:g}, {y:g}): una celda mide más de 0 m por lado")


def _cell_size(mod, value, what: str):
    try:
        x, y = (value.x, value.y) if hasattr(value, "x") else value if hasattr(value, "__len__") else (value, value)
        x, y = float(x), float(y)
    except (TypeError, ValueError, OverflowError):
        raise wire.WireError(f"{what}: cell_size son los metros por celda: un número, o (en x, en y); llegó "
                             f"{arrow.short(value)}") from None
    _check_cell(x, y, what)
    return mod.Vector2(x, y)


def _grid_from_array(mod, cls, array, cell_size, field=None, *, timestamp=None, frame_id="", pose=None,
                     what="Grid.from_array"):
    np = _np(what)
    a = _array(np, array, what, _fill_map)
    if a.ndim != 2:
        raise wire.WireError(f"{what}: se esperaba un arreglo (renglones, columnas), no de forma {a.shape}"
                             + (": para varios valores por celda, usa un arreglo con campos con nombre"
                                if a.ndim > 2 else ""))
    if a.shape[1] == 0:
        raise wire.WireError(f"{what}: el arreglo tiene 0 columnas: un mapa tiene al menos una")
    if a.dtype.fields is not None:
        if field is not None:
            raise wire.WireError(f"{what}: el arreglo ya trae los nombres de sus campos: no pases field=")
        names = a.dtype.names
    else:
        names = ("value" if field is None else field,)
        if not isinstance(names[0], str):
            raise wire.WireError(f"{what}: field es el nombre del valor de cada celda, ej. \"elevation\"; llegó "
                                 f"{arrow.short(field)}")
    size = _cell_size(mod, cell_size, what)
    packed, stride, data = _pack(np, mod, a, names, what, "cell_stride")
    return cls(column_count=a.shape[1], cell_size=size, row_stride=stride * a.shape[1], cell_stride=stride,
               fields=packed, data=data, **_common(what, timestamp, frame_id, pose))


_VALORES = "-1 no se sabe, 0 libre, 100 ocupado"


def _check_occupancy(a, what: str) -> None:
    if a.size and (int(a.min()) < -1 or int(a.max()) > 100):
        bad = int(a.min()) if int(a.min()) < -1 else int(a.max())
        raise wire.WireError(f"{what}: hay una celda en {bad}: van de -1 a 100 ({_VALORES})")


def _occupancy_recipe(np, a, x: str = "a") -> str:
    """Cómo armar un mapa de ocupación con `a` (que no trae enteros), según lo que trae: la llamada completa, para
    copiarla (`x`: cómo se escribe `a`, que pudo llegar como lista). Solo da una receta si es la que le toca: con la otra, una pared podría quedar libre. Ninguna se sale de
    int8."""
    def call(cells: str, occupied: int = 100) -> str:
        return f"Grid.from_occupancy({cells}.astype(np.int8), cell_size, occupied={occupied})"

    if a.dtype.kind == "b":
        return ". Si True es ocupado: " + call(x, 1)
    if a.dtype.kind != "f":
        return ""
    known = a[~np.isnan(a)]
    low, high = (float(known.min()), float(known.max())) if known.size else (0.0, 0.0)
    if low < -1 or high > 100 or ((known < 0) & (known != -1)).any():
        return (f". Van de {low:g} a {high:g}: no son por cientos (0 a 100) ni probabilidades (0 a 1), con -1 en lo que "
                f"no se sabe")
    # -1 y NaN: no se sabe.
    if high <= 1:
        return ". Van de 0 a 1, como probabilidades: " + call(f"np.where({x} >= 0, np.round({x} * 100), -1)")
    if known.size < a.size:
        return ". Ya van de -1 a 100, con NaN: " + call(f"np.where(np.isnan({x}), -1, np.round({x}))")
    return ". Ya van de -1 a 100: " + call(f"np.round({x})")


_OCCUPIED = ("occupied=1 si trae -1, 0 y 1 (no se sabe, libre, ocupado); occupied=100 si va de -1 a 100 (-1 no se sabe, "
             "0 libre, 100 ocupado, y lo de en medio, qué tan probable es, en por ciento)")
_warned_one = False


def _warn_one(what: str) -> None:
    """Un aviso, una vez por proceso, y no un error: un mapa donde lo más ocupado es 1 % existe, y un nodo no debe caerse
    según lo que vea el robot."""
    global _warned_one
    if not _warned_one:
        _warned_one = True
        print(f"[agmen] ⚠ {what}: el valor más alto del mapa es 1, que con occupied=100 es 1 % ocupado (casi libre). Si "
              f"en tu mapa 1 es ocupado, usa occupied=1. (Este aviso sale una sola vez.)", file=sys.stderr, flush=True)


def _grid_from_occupancy(mod, cls, array, cell_size, *, occupied=None, timestamp=None, frame_id="", pose=None):
    what = "Grid.from_occupancy"
    np = _np(what)
    a = _array(np, array, what, _fill_minus_1)
    if a.dtype.kind not in "iu":
        raise wire.WireError(f"{what}: se esperaban enteros ({_VALORES}) y llegó {a.dtype}"
                             f"{_occupancy_recipe(np, a, 'a' if isinstance(array, np.ndarray) else 'np.asarray(a)')}")
    if occupied is None:
        raise wire.WireError(f"{what}: di con occupied= qué número es «ocupado» en tu arreglo: {_OCCUPIED}")
    if not isinstance(occupied, (int, np.integer)) or isinstance(occupied, bool) or occupied not in (1, 100):
        raise wire.WireError(f"{what}: occupied es {arrow.short(occupied)} y solo puede ser 1 o 100: {_OCCUPIED}")
    if occupied == 1:
        bad = (a < -1) | (a > 1)
        if bad.any():
            raise wire.WireError(f"{what}: hay una celda en {int(a[bad][0])} y con occupied=1 solo van -1 (no se sabe), "
                                 f"0 (libre) y 1 (ocupado). Si tu mapa va de -1 a 100, usa occupied=100")
        a = np.where(a == 1, 100, a)
    else:
        _check_occupancy(a, what)
        if a.size and a.max() == 1:
            _warn_one(what)
    return _grid_from_array(mod, cls, a.astype("i1", copy=False), cell_size, OCCUPANCY, timestamp=timestamp,
                            frame_id=frame_id, pose=pose, what=what)


def grid_occupancy(self):
    """El mapa de ocupación como int8 de (renglones, columnas), sin copiar: -1 no se sabe, 0 libre, 100 ocupado.
    Error si esta Grid no es un mapa de ocupación o si una celda trae otro valor."""
    what = "Grid.occupancy()"
    try:
        found = [(f.name, f.type) for f in self.fields]
    except (AttributeError, TypeError):
        return grid_as_array(self)              # da el error de fields mal armado
    if found != [(OCCUPANCY, _INT8)]:
        raise wire.WireError(f"{what}: un mapa de ocupación trae un solo campo, '{OCCUPANCY}' (INT8), y este trae "
                             + (", ".join(f"'{name}' ({kind})" for name, kind in found) or "ninguno"))
    a = grid_as_array(self)
    _check_occupancy(a, what)
    return a


# ---------------------------------------------------------------------------
# LaserScan
# ---------------------------------------------------------------------------

def _origin(pose):
    """La `pose` de un láser, revisada (RFC 0013 §3.7), como un frames_math.Rigid."""
    from . import frames_math as fm        # aquí: un nodo que no usa marcos no lo carga

    try:
        return fm.rigid(pose.position, pose.orientation)
    except fm.BadSample as e:
        raise wire.WireError(f"LaserScan: pose no dice dónde está el láser: {e}. Es {arrow.short(pose)}") from None
    except OverflowError:
        raise wire.WireError("LaserScan: pose no dice dónde está el láser: trae un entero que no cabe en un f64") from None
    except (AttributeError, TypeError):
        raise wire.WireError(f"LaserScan: pose es {arrow.short(pose)}: debe ser una Pose") from None


def scan_points(self, *, keep_invalid: bool = False):
    """Los puntos que vio el láser, (x, y, z) en metros, en el marco `frame_id`: x al frente, y a la izquierda, z = 0.
    Un numpy.ndarray f64 de (N, 3); sin NumPy, una lista de N tuplas. Si `pose` dice que el láser está movido en su
    marco, ya viene aplicada.

        puntos_en_odom = r.apply(laser.points())          # con agmen.frames (RFC 0013 §3.8)

    Solo trae los rayos con una distancia: los inf y NaN se quitan. Con keep_invalid=True se quedan como (nan, nan, nan)
    y el punto k es el del rayo k. Ojo: -inf es "demasiado cerca" y no tiene punto. Para saber si algo estorba, usa
    as_array()."""
    from .frames_math import rotate

    (tx, ty, tz), q = _origin(self.pose)
    # Un punto del láser es (x, y, 0): x veces hacia dónde apunta su eje x, más y veces su eje y.
    (ax, ay, az), (bx, by, bz) = rotate(q, (1.0, 0.0, 0.0)), rotate(q, (0.0, 1.0, 0.0))
    try:
        import numpy as np
    except ImportError:
        out = []
        for k, (r, a) in enumerate(_scan_rays(self)):
            if math.isfinite(r):
                x, y = r * math.cos(a), r * math.sin(a)
                point = (x * ax + y * bx + tx, x * ay + y * by + ty, x * az + y * bz + tz)
                if not all(map(math.isfinite, point)):
                    raise _too_far(k, r)
                out.append(point)
            elif keep_invalid:
                out.append((math.nan,) * 3)
        return out
    ranges = r = _numbers(np, self.ranges, "LaserScan: ranges", "<f8")
    start, end = _check_scan(self.start_angle, self.end_angle, r, self.intensities, "LaserScan")
    a = np.linspace(start, end, len(r))    # como angles()
    ok = np.isfinite(r)
    every = ok.all()
    if not every:
        r, a = r[ok], a[ok]
    out = np.empty((len(r), 3))
    with np.errstate(over="ignore", invalid="ignore"):         # si algo se desborda, se dice abajo
        x, y = r * np.cos(a), r * np.sin(a)
        out[:, 0] = x * ax + y * bx + tx
        out[:, 1] = x * ay + y * by + ty
        out[:, 2] = x * az + y * bz + tz
    good = np.isfinite(out)
    if not good.all():
        k = int(np.flatnonzero(ok)[good.all(axis=1).argmin()])
        raise _too_far(k, float(ranges[k]))
    if every or not keep_invalid:
        return out
    full = np.full((len(ranges), 3), np.nan)
    full[ok] = out
    return full


def _too_far(k: int, r: float):
    return wire.WireError(f"LaserScan: ranges[{k}] es {r:g} m: su punto, en el marco del mensaje, no cabe en un f64. Una "
                          f"distancia así no es de un láser: \"sin eco\" es inf")


def _scan_rays(self) -> list:
    """[(distancia, ángulo)] de cada rayo, en un robot sin NumPy: lo mismo que as_array() y angles()."""
    ranges = self.ranges
    if not isinstance(ranges, Sequence) or isinstance(ranges, (str, bytes, bytearray)) \
            or not all(type(r) is not bool and isinstance(r, (int, float)) for r in ranges):
        raise wire.WireError("LaserScan: ranges: se esperaba una lista de números")
    try:
        ranges = [float(r) for r in ranges]
    except OverflowError:
        raise wire.WireError("LaserScan: ranges: trae un entero que no cabe en un f64") from None
    start, end = _check_scan(self.start_angle, self.end_angle, ranges, self.intensities, "LaserScan")
    last = len(ranges) - 1
    step = (end - start) / last if last > 0 else 0.0
    return [(r, end if 0 < k == last else start + k * step) for k, r in enumerate(ranges)]      # el último, exacto


def _check_scan(start, end, ranges, intensities, what: str) -> tuple[float, float]:
    """Revisa un láser y da sus dos ángulos como float."""
    if getattr(ranges, "ndim", 1) != 1:
        raise wire.WireError(f"{what}: ranges debe ser una lista de distancias, no de forma {ranges.shape}")
    try:
        n = len(intensities)
    except TypeError:
        raise wire.WireError(f"{what}: intensities es una lista de números, o [] si el láser no las da; llegó "
                             f"{arrow.short(intensities)}") from None
    if n not in (0, len(ranges)):
        raise wire.WireError(f"{what}: hay {len(ranges)} distancias y {n} intensidades: debe haber una por rayo, o "
                             f"ninguna")
    try:
        finite = math.isfinite(start) and math.isfinite(end)
    except (TypeError, OverflowError):
        finite = False
    if finite:
        start, end = float(start), float(end)
        if not math.isfinite(end - start):             # -1.7e308 y 1.7e308
            raise wire.WireError(f"{what}: start_angle es {start:g} y end_angle es {end:g}: su diferencia no cabe en un "
                                 f"f64. Van en radianes: una vuelta son 6.28")
    if not finite:
        raise wire.WireError(f"{what}: start_angle es {arrow.short(start, str)} y end_angle es "
                             f"{arrow.short(end, str)}: deben ser números (en radianes)")
    if len(ranges) > 1 and start == end:
        raise wire.WireError(f"{what}: start_angle y end_angle valen lo mismo ({start:g}) y hay {len(ranges)} rayos: "
                             f"no se sabe hacia dónde apunta cada uno")
    return start, end


def scan_as_array(self):
    """Las distancias (m) como numpy.ndarray de f64, una por rayo; los ángulos, en angles().
    +inf = sin eco, -inf = demasiado cerca, NaN = lectura mala: se entregan tal cual.

        r, a = laser.as_array(), laser.angles()
        (r < 0.5).any()                                   # ¿hay algo a menos de 0.5 m?

    Los puntos (x, y, z), en points().

    r < 0.5 cuenta los -inf e ignora los NaN. No filtres antes con isfinite para saber si algo estorba: borra
    justo lo que está demasiado cerca.

    No copia si `ranges` es un arreglo (agmen.msgs.types(numpy=True)), y lo que llegó de la red es de solo lectura:
    para cambiarlo, .copy(). Si es una lista, sí copia."""
    np = _np("LaserScan.as_array()")
    ranges = _numbers(np, self.ranges, "LaserScan: ranges", "<f8")
    _check_scan(self.start_angle, self.end_angle, ranges, self.intensities, "LaserScan")
    return ranges


def scan_angles(self):
    """El ángulo de cada rayo (rad), del primero (start_angle) al último (end_angle), los dos incluidos."""
    ranges = scan_as_array(self)
    start, end = _check_scan(self.start_angle, self.end_angle, ranges, self.intensities, "LaserScan")
    return _np("LaserScan.angles()").linspace(start, end, len(ranges))


def scan_from_array(cls, ranges, start_angle, end_angle, *, intensities=None, timestamp=None, frame_id="", pose=None):
    """Arma un LaserScan con las distancias (m), el ángulo del primer rayo y el del último (rad). Ojo: end_angle es el
    del último rayo, no el siguiente (360 rayos, uno por grado: de 0 a radians(359))."""
    what = "LaserScan.from_array"
    np = _np(what)
    r = _numbers(np, ranges, f"{what}: ranges", "<f8")
    i = _numbers(np, () if intensities is None else intensities, f"{what}: intensities", "<f8")
    try:
        start, end = float(start_angle), float(end_angle)
    except (TypeError, ValueError, OverflowError):
        raise wire.WireError(f"{what}: start_angle y end_angle son números (en radianes); llegaron "
                             f"{arrow.short(start_angle)} y {arrow.short(end_angle)}") from None
    if i.ndim != 1:
        raise wire.WireError(f"{what}: intensities debe ser una lista de números, no de forma {i.shape}")
    _check_scan(start, end, r, i, what)
    return cls(start_angle=start, end_angle=end, ranges=r, intensities=i, **_common(what, timestamp, frame_id, pose))


# ---------------------------------------------------------------------------
# JointTrajectory
# ---------------------------------------------------------------------------

_F32 = struct.Struct("<f")
_MAX_TIME = 2**63 - 1                      # un time o duration: int64, en nanosegundos
_MATRIX = arrow.build(schema.Tensor(schema.Prim("f32"), 2))


def _matrix(value, name: str):
    """→ (forma, datos) de un tensor<f32,2>: numpy.ndarray, agmen.Tensor... Sin NumPy también."""
    try:
        return arrow._tensor_parts(value, _MATRIX, name)
    except schema.SchemaError as e:
        raise wire.WireError(f"JointTrajectory: {e}") from None
    except (TypeError, ValueError) as e:
        raise wire.WireError(f"JointTrajectory: '{name}' no es una matriz de números ({e})") from None


def _travels(data, at):
    """Los números de `data` como van a viajar: en f32. `at(k)` nombra al número k. Un f64 que no cabe llegaría como
    infinito, así que es un error aquí."""
    if hasattr(data, "dtype"):
        np = _np("")
        if data.size and data.dtype.kind not in "iufb":
            raise wire.WireError(f"JointTrajectory: {at(None)}: se esperaban números y llegó un arreglo de {data.dtype}")
        with np.errstate(over="ignore"):
            out = data.astype("<f4", copy=False)
        if out.dtype != data.dtype:
            lost = (np.isinf(out) & ~np.isinf(data)).reshape(-1)
            if lost.any():
                k = int(lost.argmax())
                raise wire.WireError(f"JointTrajectory: {at(k)} es {data.reshape(-1)[k]:g}: no cabe en f32")
        return out
    values = arrow._flat(data)
    for k, v in enumerate(values):
        try:
            _F32.pack(v)
        except OverflowError:
            raise wire.WireError(f"JointTrajectory: {at(k)} es {arrow.short(v)}: no cabe en f32") from None
        except (struct.error, TypeError, ValueError):
            raise wire.WireError(f"JointTrajectory: {at(k)} es {arrow.short(v)}: debe ser un número") from None
    return values


def _first(data, bad):
    """El índice del primer número de `data` que cumple `bad` ("nan" o "inf"), o None."""
    if hasattr(data, "dtype"):
        np = _np("")
        hit = np.isnan(data) if bad == "nan" else np.isinf(data)
        return int(hit.reshape(-1).argmax()) if hit.any() else None
    test = math.isnan if bad == "nan" else math.isinf
    return next((k for k, v in enumerate(data) if test(v)), None)


def trajectory_check(self) -> None:
    """Revisa que la trayectoria sea coherente; si no, wire.WireError dice por qué. Quien mueve el robot la llama con
    cada trayectoria que recibe, antes de moverlo: decodificar no la revisa. (La misma revisión que
    agmen::msgs::check() en C++, <agmen/trajectory.hpp>.)

    - joints dice de qué grupo de [[joints]] es;
    - positions es [T, N], con T instantes en time_from_start y al menos uno;
    - velocities, accelerations y effort son [T, N] o están vacíos;
    - los instantes van en orden, sin repetirse, desde 0 o después, y sumados a timestamp caben en un time;
    - ninguna posición es NaN ni infinita; en los demás, NaN es "no lo mando" e infinito es un error.

    No revisa que N ni los límites sean los de tu robot: eso lo sabe quien lo mueve."""
    if not isinstance(self.joints, str):
        raise wire.WireError(f"JointTrajectory: joints es {arrow.short(self.joints)}: va el nombre de su grupo de [[joints]], como "
                             f"texto")
    if not self.joints:
        raise wire.WireError("JointTrajectory: no dice qué articulaciones mueve (joints está vacío): pon el nombre de "
                             "su grupo de [[joints]]")
    times = self.time_from_start
    _no_mask(times, "JointTrajectory: time_from_start", _fill_gone)
    if schema.is_masked(self.timestamp):
        _whole(self.timestamp, "JointTrajectory: timestamp")
    try:
        T = len(times)
        start = max(operator.index(self.timestamp), 0)
    except TypeError:
        raise wire.WireError(f"JointTrajectory: timestamp son nanosegundos enteros y time_from_start una lista de "
                             f"ellos; llegaron {arrow.short(self.timestamp)} y {arrow.short(times)}") from None
    if T == 0:
        raise wire.WireError("JointTrajectory: no trae ningún instante (time_from_start está vacío)")
    shape, data = _matrix(self.positions, "positions")
    if shape[0] != T:
        raise wire.WireError(f"JointTrajectory: positions tiene forma {list(shape)} y time_from_start trae {T} "
                             f"instantes: debe ser [{T}, N], un renglón por instante")
    N = shape[1]
    if N == 0:
        raise wire.WireError(f"JointTrajectory: positions tiene forma {list(shape)}: no trae ninguna articulación")
    before = -1
    for k, t in enumerate(times):
        try:
            t = operator.index(t)
        except TypeError:
            raise wire.WireError(f"JointTrajectory: time_from_start[{k}] es {arrow.short(t)}: va en nanosegundos "
                                 f"enteros") from None
        if t < 0:
            raise wire.WireError(f"JointTrajectory: time_from_start[{k}] es {arrow.short(t)} ns: no puede ser negativo")
        if t <= before:
            raise wire.WireError(f"JointTrajectory: time_from_start[{k}] es {arrow.short(t)} ns y el anterior {before} ns: cada "
                                 f"instante va después del anterior")
        if start + t > _MAX_TIME:
            raise wire.WireError(f"JointTrajectory: time_from_start[{k}] es {arrow.short(t)} ns y sumado a timestamp "
                                 f"({arrow.short(self.timestamp)}) no cabe en un time (hasta {_MAX_TIME} ns)")
        before = t
    _check_finite("positions", data, N, nan_ok=False)
    for name in ("velocities", "accelerations", "effort"):
        other, data = _matrix(getattr(self, name), name)
        if 0 in other:
            continue                      # vacío: no se manda
        if tuple(other) != tuple(shape):
            raise wire.WireError(f"JointTrajectory: {name} tiene forma {list(other)} y positions {list(shape)}: debe "
                                 f"ser igual, o estar vacío")
        _check_finite(name, data, N, nan_ok=True)


def _check_finite(name: str, data, columns: int, nan_ok: bool) -> None:
    def at(k):
        return name if k is None else f"{name}[{k // columns}, {k % columns}]"

    _no_mask(data, f"JointTrajectory: {name}", _fill_nan if nan_ok else _fill_gone)
    data = _travels(data, at)
    for bad, text in (("nan", "NaN"), ("inf", "infinito")):
        if bad == "nan" and nan_ok:
            continue
        k = _first(data, bad)
        if k is not None:
            raise wire.WireError(f"JointTrajectory: {at(k)} es {text}")


def trajectory_as_array(self):
    """Las posiciones como numpy.ndarray f32 de (T, N), sin copiar, después de revisar la trayectoria con check().
    Lo que llegó de la red es de solo lectura: para cambiarlo, .copy(). Quien mueve el robot sin pasar por aquí llama a
    check()."""
    np = _np("JointTrajectory.as_array()")
    trajectory_check(self)
    shape, data = _matrix(self.positions, "positions")
    return np.asarray(data, dtype="<f4").reshape(shape)


def trajectory_from_array(cls, positions, time_from_start, joints, *, velocities=None, accelerations=None,
                          effort=None, timestamp=None):
    """Arma una JointTrajectory y la revisa con check(). `positions` es (T, N); `time_from_start`, los T instantes en
    nanosegundos desde `timestamp` (cada 20 ms: np.arange(T) * 20_000_000); `joints`, el nombre de su grupo de
    [[joints]] en robot.toml (ej. "brazo"). Lo que no des queda vacío. Quien la recibe y mueve el robot llama a check()."""
    what = "JointTrajectory.from_array"
    np = _np(what)
    times = _array(np, time_from_start, f"{what}: time_from_start", _fill_gone)
    if times.ndim != 1 or (times.size and times.dtype.kind not in "iu"):
        raise wire.WireError(f"{what}: time_from_start es una lista de nanosegundos enteros (cada 20 ms: np.arange(T) * "
                             f"20_000_000), no un arreglo {times.dtype} de forma {times.shape}")
    empty = np.zeros((0, 0), dtype="<f4")
    given = {"positions": positions, "velocities": velocities, "accelerations": accelerations, "effort": effort}
    matrices = {k: empty if v is None else _numbers(np, v, f"{what}: {k}", "<f4",
                                                    _fill_gone if k == "positions" else _fill_nan)
                for k, v in given.items()}
    out = cls(timestamp=_time(timestamp, what), joints=joints,
              time_from_start=times.tolist(), **matrices)
    trajectory_check(out)
    return out


# ---------------------------------------------------------------------------

def attach(mod) -> None:
    """Pone as_array(), from_array() y compañía en los tipos de `mod` (lo llama agmen.msgs.types)."""

    def cloud(cls, array, fields=None, *, timestamp=None, frame_id="", pose=None):
        """Arma un PointCloud desde un numpy.ndarray: (N, 3) son x, y, z; (N, 4), x, y, z, intensity; con otras
        columnas, di sus nombres en `fields`. También uno con campos con nombre: sus nombres, tipos y offsets se
        quedan como están, y los huecos entre campos salen en cero. Usa la memoria del arreglo si es contiguo,
        little-endian y sin huecos; si no, la copia (para quitar los huecos,
        numpy.lib.recfunctions.repack_fields)."""
        return _cloud_from_array(mod, cls, array, fields, timestamp=timestamp, frame_id=frame_id, pose=pose)

    def grid(cls, array, cell_size, field=None, *, timestamp=None, frame_id="", pose=None):
        """Arma una Grid desde un numpy.ndarray de (renglones, columnas), con el renglón 0 en y = 0. `cell_size` son
        los metros por celda: un número, o (en x, en y). `field` es el nombre del valor ("value" si no lo das); un
        arreglo con campos con nombre lleva los suyos, y los huecos entre ellos salen en cero. Usa la memoria del
        arreglo si es contiguo, little-endian y sin huecos; si no, la copia."""
        return _grid_from_array(mod, cls, array, cell_size, field, timestamp=timestamp, frame_id=frame_id, pose=pose)

    def occupancy(cls, array, cell_size, *, occupied=None, timestamp=None, frame_id="", pose=None):
        """Arma un mapa de ocupación desde enteros de (renglones, columnas), con el renglón 0 en y = 0. `occupied` es
        obligatorio y dice qué número es «ocupado» en tu arreglo:

            occupied=1      trae -1 (no se sabe), 0 (libre) y 1 (ocupado); el 1 se publica como 100
            occupied=100    va de -1 a 100: -1 no se sabe, 0 libre, 100 ocupado, y lo de en medio, qué tan probable
                            es que esté ocupado, en por ciento. Es lo que da occupancy()

        Otro valor es un error: nada se recorta. Con decimales o con bool, el error dice cómo convertirlo."""
        return _grid_from_occupancy(mod, cls, array, cell_size, occupied=occupied, timestamp=timestamp, frame_id=frame_id,
                                    pose=pose)

    for f, name in ((cloud, "from_array"), (grid, "from_array"), (occupancy, "from_occupancy")):
        f.__name__ = name
    mod.PointCloud.as_array = cloud_as_array
    mod.PointCloud.from_array = classmethod(cloud)
    mod.Grid.as_array = grid_as_array
    mod.Grid.from_array = classmethod(grid)
    mod.Grid.from_occupancy = classmethod(occupancy)
    mod.Grid.occupancy = grid_occupancy
    mod.LaserScan.as_array = scan_as_array
    mod.LaserScan.angles = scan_angles
    mod.LaserScan.points = scan_points
    mod.LaserScan.from_array = classmethod(scan_from_array)
    mod.JointTrajectory.check = trajectory_check
    mod.JointTrajectory.as_array = trajectory_as_array
    mod.JointTrajectory.from_array = classmethod(trajectory_from_array)
