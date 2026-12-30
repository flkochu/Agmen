"""Genera tests/vectors/grandes.txt: los mensajes estándar grandes (RFC 0013 §3.5), en arrow.

    python tests/vectors/generar_grandes.py > tests/vectors/grandes.txt

Los tipos salen de python/agmen/msgs.agmen. Por cada tipo: su texto canónico, su
schema_id y los bytes de varios valores (el valor por defecto y otros con un
número distinto en cada campo). Además, los casos de la revisión de una
trayectoria: los bytes y el error que deben dar JointTrajectory.check() en Python
y agmen::msgs::check() en C++ (vacío = es coherente).

Lo revisan C++ (tests/test_grandes.cpp), Python (python/test_msgs_grandes.py) y
JavaScript (python/test_panel_js.py). Solo se regenera a propósito: si cambian
los bytes, cambió el formato.

Los valores van en JSON como lo escribe Python (con NaN e Infinity). Un campo
bytes va en hexadecimal; un tensor, como {"shape", "data"}; un enum, como su entero.
"""

import json
import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))

from agmen import idl, schema  # noqa: E402

NAN, INF = math.nan, math.inf
T0 = 1_700_000_000_123_456_789
MS = 1_000_000
MAXIMO = 2**63 - 1            # el mayor time o duration
# NumericType
UINT8, INT8, UINT16, INT16, UINT32, INT32, FLOAT32, FLOAT64, FLOAT16 = range(1, 10)

TIPOS = ["LaserScan", "PackedElementField", "PointCloud", "Grid", "PosesInFrame", "FrameTransform", "FrameTransforms",
         "JointTrajectory"]


def f32(v: float) -> float:
    return struct.unpack("<f", struct.pack("<f", v))[0]


def vec(x, y, z):
    return {"x": x, "y": y, "z": z}


Q1 = {"x": 0.0916432938695913, "y": 0.1832865877391826, "z": 0.2749298816087739, "w": 0.9393727128473789}
Q2 = {"x": -0.24643017856379415, "y": 0.12321508928189707, "z": 0.4928603571275883, "w": 0.8253356149096783}
SIN_GIRO = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
POSE0 = {"position": vec(0.0, 0.0, 0.0), "orientation": SIN_GIRO}
POSE1 = {"position": vec(1.5, -2.25, 0.125), "orientation": Q1}
POSE2 = {"position": vec(-0.5, 4.0, 0.75), "orientation": Q2}


def campos(*xs):
    return [{"name": n, "offset": o, "type": t} for n, o, t in xs]


def tensor(rows, columnas=None):
    n = len(rows[0]) if rows else 0
    return {"shape": [len(rows), n if columnas is None else columnas], "data": [f32(v) for r in rows for v in r]}


VACIO = tensor([])


def tray(tiempos, positions, velocities=VACIO, accelerations=VACIO, effort=VACIO, joints="brazo", timestamp=T0):
    return {"timestamp": timestamp, "joints": joints, "time_from_start": list(tiempos), "positions": positions,
            "velocities": velocities, "accelerations": accelerations, "effort": effort}


# Todos los NumericType en un punto, con un hueco de 1 byte en el 1 y otro al final, y desordenados en fields.
TODOS = campos(("f64", 24, FLOAT64), ("u8", 0, UINT8), ("i8", 1, INT8), ("u16", 2, UINT16), ("i16", 4, INT16),
               ("half", 6, FLOAT16), ("u32", 8, UINT32), ("i32", 12, INT32), ("x", 16, FLOAT32), ("y", 20, FLOAT32))
PUNTO = "<BbHheIiffd"
PUNTOS = struct.pack(PUNTO, 200, -100, 60000, -30000, 1.5, 4_000_000_000, -2_000_000_000, 1.25, -2.5, 1e-300) + \
    struct.pack(PUNTO, 1, 2, 3, 4, -0.5, 5, 6, 7.0, NAN, INF)
XYZI = b"".join(struct.pack("<4f", *p) for p in ((1.0, 2.0, 3.0, 0.5), (-1.5, 0.25, 8.0, 0.75), (NAN, NAN, NAN, 0.0)))

BUENA = tray([0, 20 * MS, 40 * MS], tensor([[0.1, -0.2], [0.3, -0.4], [0.5, -0.6]]))
COMPLETA = tray([0, 20 * MS, 40 * MS], BUENA["positions"], tensor([[1, 2], [3, 4], [5, 6]]),
                tensor([[7, 8], [9, 10], [11, 12]]), tensor([[NAN, 0.5], [NAN, 0.25], [NAN, 0.125]]))

VALORES = [
    ("LaserScan", "ejemplo", {"timestamp": T0, "frame_id": "laser", "pose": POSE1, "start_angle": -1.5, "end_angle": 1.5,
                              "ranges": [1.25, INF, -INF, NAN, 3.5], "intensities": [10.0, 0.0, 1.0, 2.0, 47.5]}),
    ("LaserScan", "sin_intensidades", {"timestamp": T0, "frame_id": "láser", "pose": POSE0, "start_angle": 0.0,
                                       "end_angle": 3.0, "ranges": [0.5, 1.5, 2.5, 3.5], "intensities": []}),
    ("PackedElementField", "ejemplo", {"name": "intensity", "offset": 12, "type": FLOAT32}),
    ("PackedElementField", "float16", {"name": "x", "offset": 2, "type": FLOAT16}),
    ("PointCloud", "xyz_intensity", {"timestamp": T0, "frame_id": "lidar", "pose": POSE1, "point_stride": 16,
                                     "fields": campos(("x", 0, FLOAT32), ("y", 4, FLOAT32), ("z", 8, FLOAT32),
                                                      ("intensity", 12, FLOAT32)), "data": XYZI.hex()}),
    ("PointCloud", "todos_los_tipos", {"timestamp": T0, "frame_id": "lidar", "pose": POSE0,
                                       "point_stride": struct.calcsize(PUNTO), "fields": TODOS, "data": PUNTOS.hex()}),
    ("Grid", "ocupacion", {"timestamp": T0, "frame_id": "map", "pose": POSE2, "column_count": 3,
                           "cell_size": {"x": 0.05, "y": 0.1}, "row_stride": 3, "cell_stride": 1,
                           "fields": campos(("occupancy", 0, INT8)),
                           "data": struct.pack("<6b", -1, 0, 100, 50, -1, 1).hex()}),
    # Renglones con relleno: 2 celdas de 5 bytes y 2 de más por renglón.
    ("Grid", "con_relleno", {"timestamp": T0, "frame_id": "map", "pose": POSE0, "column_count": 2,
                             "cell_size": {"x": 1.0, "y": 1.0}, "row_stride": 12, "cell_stride": 5,
                             "fields": campos(("elevation", 1, FLOAT32), ("clase", 0, UINT8)),
                             "data": b"".join(struct.pack("<BfBfH", k, k + 0.5, k + 1, -k, 0xFFFF)
                                              for k in (1, 3, 5)).hex()}),
    ("PosesInFrame", "camino", {"timestamp": T0, "frame_id": "map", "poses": [POSE0, POSE1, POSE2]}),
    ("FrameTransform", "ejemplo", {"timestamp": T0, "parent_frame_id": "map", "child_frame_id": "etiqueta_7",
                                   "translation": vec(0.1, -0.05, 0.35), "rotation": Q2}),
    ("FrameTransforms", "dos", {"transforms": [
        {"timestamp": T0, "parent_frame_id": "map", "child_frame_id": "etiqueta_7", "translation": vec(0.1, -0.05, 0.35),
         "rotation": Q2},
        {"timestamp": T0 + 5, "parent_frame_id": "cámara", "child_frame_id": "puerta", "translation": vec(4.0, 5.0, 6.0),
         "rotation": Q1}]}),
    ("JointTrajectory", "posiciones", BUENA),
    ("JointTrajectory", "completa", COMPLETA),
]

T3 = [0, 20 * MS, 40 * MS]
P32 = BUENA["positions"]
J = "JointTrajectory: "
# (etiqueta, trayectoria, el error o "")
TRAYECTORIAS = [
    ("buena", BUENA, ""),
    ("completa", COMPLETA, ""),
    ("un_instante", tray([5], tensor([[1.0]])), ""),
    ("vacio_con_columnas", tray(T3, P32, {"shape": [0, 2], "data": []}), ""),
    ("velocidades_sin_columnas", tray(T3, P32, tensor([[], [], []])), ""),
    ("tiempo_maximo", tray([0, 20, MAXIMO - T0], P32), ""),
    ("tiempo_maximo_antes_de_1970", tray([0, 20, MAXIMO], P32, timestamp=-1), ""),
    ("sin_grupo", tray(T3, P32, joints=""),
     J + "no dice qué articulaciones mueve (joints está vacío): pon el nombre de su grupo de [[joints]]"),
    ("sin_nada", tray([], VACIO), J + "no trae ningún instante (time_from_start está vacío)"),
    ("sin_tiempos", tray([], P32), J + "no trae ningún instante (time_from_start está vacío)"),
    ("sin_posiciones", tray(T3, VACIO),
     J + "positions tiene forma [0, 0] y time_from_start trae 3 instantes: debe ser [3, N], un renglón por instante"),
    ("faltan_renglones", tray(T3, tensor([[1, 2], [3, 4]])),
     J + "positions tiene forma [2, 2] y time_from_start trae 3 instantes: debe ser [3, N], un renglón por instante"),
    ("sin_articulaciones", tray(T3, tensor([[], [], []])),
     J + "positions tiene forma [3, 0]: no trae ninguna articulación"),
    ("velocidades_de_otra_forma", tray(T3, P32, tensor([[1, 2, 3]] * 3)),
     J + "velocities tiene forma [3, 3] y positions [3, 2]: debe ser igual, o estar vacío"),
    ("aceleraciones_de_otra_forma", tray(T3, P32, accelerations=tensor([[1, 2]] * 2)),
     J + "accelerations tiene forma [2, 2] y positions [3, 2]: debe ser igual, o estar vacío"),
    ("esfuerzo_al_reves", tray(T3, P32, effort=tensor([[1, 2, 3]] * 2)),
     J + "effort tiene forma [2, 3] y positions [3, 2]: debe ser igual, o estar vacío"),
    ("tiempo_negativo", tray([-1, 0, 1], P32), J + "time_from_start[0] es -1 ns: no puede ser negativo"),
    ("tiempo_repetido", tray([0, 20, 20], P32),
     J + "time_from_start[2] es 20 ns y el anterior 20 ns: cada instante va después del anterior"),
    ("tiempo_hacia_atras", tray([0, 20, 10], P32),
     J + "time_from_start[2] es 10 ns y el anterior 20 ns: cada instante va después del anterior"),
    ("tiempo_se_desborda", tray([0, 20, MAXIMO - T0 + 1], P32),
     J + f"time_from_start[2] es {MAXIMO - T0 + 1} ns y sumado a timestamp ({T0}) no cabe en un time (hasta {MAXIMO} ns)"),
    ("timestamp_al_limite", tray([0, 1, 2], P32, timestamp=MAXIMO),
     J + f"time_from_start[1] es 1 ns y sumado a timestamp ({MAXIMO}) no cabe en un time (hasta {MAXIMO} ns)"),
    ("posicion_nan", tray(T3, tensor([[1, 2], [3, NAN], [5, 6]])), J + "positions[1, 1] es NaN"),
    ("posicion_infinita", tray(T3, tensor([[1, 2], [3, 4], [-INF, 6]])), J + "positions[2, 0] es infinito"),
    ("velocidad_infinita", tray(T3, P32, tensor([[NAN, 2], [3, 4], [5, INF]])), J + "velocities[2, 1] es infinito"),
]


def con_bytes(valores):
    """El valor con `data` en bytes (en el archivo va en hexadecimal)."""
    return {k: bytes.fromhex(v) if k == "data" and isinstance(v, str) else v for k, v in valores.items()}


def por_defecto(tipo: str) -> dict:
    """El valor por defecto, como lo arma el código generado (agmen.msgs), en la forma del archivo."""
    from dataclasses import asdict

    from agmen import Tensor, msgs

    def plano(v):
        if isinstance(v, Tensor):
            return {"shape": list(v.shape), "data": list(v.data)}
        return v.hex() if isinstance(v, bytes) else v

    return {k: plano(v) for k, v in asdict(getattr(msgs, tipo)()).items()}


def main() -> None:
    defs = {s.name: s for s in idl.parse_file(ROOT / "python" / "agmen" / "msgs.agmen").structs}
    print("# Vectores de prueba de los mensajes estándar grandes (RFC 0013 §3.5), en arrow. Generado por")
    print("# generar_grandes.py desde python/agmen/msgs.agmen. Columnas separadas por TAB.")
    print("#")
    print("# tipo         nombre  struct|message  texto_canónico  schema_id")
    for name in TIPOS:
        s = defs[name]
        assert s.arrow, name
        print("\t".join(["tipo", name, s.kind, s.text, f"{s.schema_id:#018x}"]))
    print("#")
    print("# valor        nombre  etiqueta  valores(JSON)  payload_hex")
    layouts = {name: schema.Layout(defs[name].text) for name in TIPOS}
    filas = [(name, "por_defecto", por_defecto(name)) for name in TIPOS] + VALORES
    filas.sort(key=lambda r: TIPOS.index(r[0]))
    for name, etiqueta, valores in filas:
        print("\t".join(["valor", name, etiqueta, json.dumps(valores, ensure_ascii=False),
                         layouts[name].pack(con_bytes(valores)).hex()]))
    print("#")
    print("# trayectoria  etiqueta  payload_hex  error (o - si es coherente)")
    for etiqueta, valores, error in TRAYECTORIAS:
        print("\t".join(["trayectoria", etiqueta, layouts["JointTrajectory"].pack(valores).hex(), error or "-"]))


if __name__ == "__main__":
    main()
