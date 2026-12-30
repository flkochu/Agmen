"""Genera tests/vectors/estandar.txt: los mensajes estándar chicos (RFC 0013 §3.3)
y el árbol de marcos, FrameTree (§3.7).

    python tests/vectors/generar_estandar.py > tests/vectors/estandar.txt

Los tipos salen de python/agmen/msgs.agmen (el mismo archivo del que sale
include/agmen/msgs.hpp). Por cada tipo: su texto canónico, su schema_id y su
tamaño; y los bytes de varios valores: el valor por defecto (con sus NaN) y
otros con números que no son simétricos (para el cuaternión, una rotación que
no es simétrica), así un campo cambiado de lugar se nota.

FrameTree viaja en arrow (lleva texto y listas), así que no tiene tamaño fijo:
va en sus propias filas, `tipo_arrow` y `valor_arrow`. Sus enums van como el
entero que viaja.

Lo revisan C++ (tests/test_msgs.cpp, con los tipos de <agmen/msgs.hpp>),
Python con los dos núcleos (python/test_msgs_estandar.py) y JavaScript
(agmen.js, python/test_panel_js.py). Solo se regenera a propósito: si cambian
los bytes, cambió el formato.

Los valores van en JSON como lo escribe Python: un NaN se escribe NaN (que
JSON no tiene; este archivo solo lo lee Python, con json.loads).
"""

import json
import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))

from agmen import idl, schema  # noqa: E402

TIPOS = ["Vector2", "Vector3", "Quaternion", "Pose", "Transform", "Twist", "Odometry", "Vector3f", "Quaternionf", "Imu"]
NAN = math.nan


def f32(v: float) -> float:
    """El número tal como queda en un f32 (así decodificar da exactamente el valor)."""
    return struct.unpack("<f", struct.pack("<f", v))[0]


def vec(x, y, z):
    return {"x": x, "y": y, "z": z}


def vecf(x, y, z):
    return {"x": f32(x), "y": f32(y), "z": f32(z)}


def quatf(q):
    return {k: f32(v) for k, v in q.items()}


# Dos rotaciones que no son simétricas (ni sobre un eje ni de 90°): cada campo
# vale distinto, así un x y un w cambiados de lugar se notan. Son 0.7 rad sobre
# el eje (1, 2, 3) y 1.2 rad sobre (-1, 0.5, 2), escritas como números para que
# el archivo salga igual en cualquier computadora (sin y cos pueden variar en
# el último bit de una biblioteca de C a otra).
Q1 = {"x": 0.0916432938695913, "y": 0.1832865877391826, "z": 0.2749298816087739, "w": 0.9393727128473789}
Q2 = {"x": -0.24643017856379415, "y": 0.12321508928189707, "z": 0.4928603571275883, "w": 0.8253356149096783}

# (tipo, etiqueta, valores); además, cada tipo lleva su "por_defecto".
EJEMPLOS = [
    ("Vector2", "ejemplo", {"x": 1.5, "y": -2.25}),
    ("Vector3", "ejemplo", vec(1.5, -2.25, 0.125)),
    ("Quaternion", "rotacion", Q1),
    ("Pose", "ejemplo", {"position": vec(1.5, -2.25, 0.125), "orientation": Q1}),
    ("Transform", "ejemplo", {"translation": vec(0.1, -0.05, 0.35), "rotation": Q2}),
    ("Twist", "ejemplo", {"linear": vec(0.5, -0.1, 0.0), "angular": vec(0.01, -0.02, 0.3)}),
    ("Odometry", "ejemplo", {"pose": {"position": vec(12.5, -3.75, 0.0), "orientation": Q2},
                             "linear_velocity": vec(0.4, 0.01, -0.002), "angular_velocity": vec(0.0, 0.003, -0.25)}),
    ("Vector3f", "ejemplo", vecf(0.25, -9.81, 1.5)),
    ("Quaternionf", "rotacion", quatf(Q1)),
    ("Imu", "ejemplo", {"orientation": quatf(Q2), "angular_velocity": vecf(0.01, -0.02, 0.03),
                        "linear_acceleration": vecf(0.1, -0.2, 9.81)}),
    # Una IMU que no estima la orientación: NaN ahí, y lo demás medido.
    ("Imu", "sin_orientacion", {"orientation": {"x": NAN, "y": NAN, "z": NAN, "w": NAN},
                                "angular_velocity": vecf(0.01, -0.02, 0.03),
                                "linear_acceleration": vecf(0.1, -0.2, 9.81)}),
]

# ---- FrameTree (RFC 0013 §3.7) ----
FIXED, TOPIC, JOINT = 0, 1, 2          # FrameKind
REVOLUTE, PRISMATIC = 0, 1             # JointType
SIN_GIRO = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
MEDIA_VUELTA_Z = {"x": 0.0, "y": 0.0, "z": 1.0, "w": 0.0}
OPTICAL = {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}      # z al frente, x a la derecha, y abajo


def marco(name, parent, kind=FIXED, xyz=(0.0, 0.0, 0.0), giro=SIN_GIRO, topic="", hold_ms=0, joint="",
          joint_type=REVOLUTE, axis=(0.0, 0.0, 0.0)):
    return {"name": name, "parent": parent, "kind": kind, "translation": vec(*xyz), "rotation": giro, "topic": topic,
            "hold_ms": hold_ms, "joint": joint, "joint_type": joint_type, "axis": vec(*axis)}


def grupo(name, state, command, names, kp=(), kd=()):
    return {"name": name, "state": state, "command": command, "names": list(names), "kp": [f32(v) for v in kp],
            "kd": [f32(v) for v in kd]}


def arbol(robot, profile, version, frames, joints, topics):
    return {"robot": robot, "profile": profile, "version": version, "frames": frames, "joints": joints,
            "topics": [{"topic": t, "frame": f} for t, f in topics]}


# El robot de dos ruedas de §3.11: odom → base_link → imu, camara → camara_optical.
DOS_RUEDAS = arbol(
    "tortuga", "real", 0x0123456789ABCDEF,
    [marco("odom", ""),
     marco("base_link", "odom", TOPIC, topic="/odom", hold_ms=200),
     marco("imu", "base_link", xyz=(0.05, 0.0, 0.03), giro=MEDIA_VUELTA_Z),
     marco("camara", "base_link", xyz=(0.08, 0.0, 0.06)),
     marco("camara_optical", "camara", giro=OPTICAL)],
    [grupo("ruedas", "/ruedas/estado", "", ["rueda_izquierda", "rueda_derecha"])],
    [("/imu", "imu"), ("/camara", "camara_optical")])


def patas():
    """El robot de 12 servos de §3.11: un marco por articulación, 20 en total, y las ganancias sin declarar."""
    frames = [marco("odom", ""),
              marco("base_link", "odom", TOPIC, topic="/odom", hold_ms=200),
              marco("imu", "base_link", xyz=(-0.02, 0.0, 0.05)),
              marco("camara", "base_link", xyz=(0.25, 0.0, 0.05))]
    names = []
    for pata, x, y in (("FR", 0.19, -0.05), ("FL", 0.19, 0.05), ("RR", -0.19, -0.05), ("RL", -0.19, 0.05)):
        hip, thigh, calf = (f"{pata}_{parte}" for parte in ("hip", "thigh", "calf"))
        frames += [marco(hip, "base_link", JOINT, (x, y, 0.0), joint=hip, axis=(1.0, 0.0, 0.0)),
                   marco(thigh, hip, JOINT, (0.0, 1.6 * y, 0.0), joint=thigh, axis=(0.0, 1.0, 0.0)),
                   marco(calf, thigh, JOINT, (0.0, 0.0, -0.21), joint=calf, axis=(0.0, 1.0, 0.0)),
                   marco(f"{pata}_foot", calf, xyz=(0.0, 0.0, -0.21))]
        names += [hip, thigh, calf]
    return arbol("patas", "sim", 7, frames, [grupo("patas", "/patas/estado", "/patas/cmd", names)],
                 [("/imu", "imu"), ("/camara", "camara")])


# Texto con acentos, un número distinto en cada campo, las ganancias llenas y el u64 más grande.
ACENTOS = arbol(
    "ñandú", "simulación", 2**64 - 1,
    [marco("chasís", "", giro=Q1, xyz=(1.5, -2.25, 0.125)),
     marco("cámara", "chasís", TOPIC, (0.1, -0.05, 0.35), Q2, "/visión/pose", 2**32 - 1),
     marco("teleférico", "cámara", JOINT, (0.01, 0.02, 0.03), Q1, "", 0, "unión_1", PRISMATIC, (0.6, 0.0, -0.8))],
    [grupo("grúa", "/grúa/estado", "/grúa/orden", ["unión_1", "muñeca", "日本 →"], (20.0, 0.1, 5.5), (0.5, 0.01, 0.2)),
     grupo("vacío", "", "", [])],
    [("/visión", "cámara")])

ARBOLES = [("vacio", None), ("dos_ruedas", DOS_RUEDAS), ("patas", patas()), ("acentos", ACENTOS)]


def por_defecto(tipo: str) -> dict:
    """El valor por defecto, como lo arma el código generado (agmen.msgs)."""
    from dataclasses import asdict

    from agmen import msgs

    return asdict(getattr(msgs, tipo)())


def main() -> None:
    f = idl.parse_file(ROOT / "python" / "agmen" / "msgs.agmen")
    defs = {s.name: s for s in f.structs}
    print("# Vectores de prueba de los mensajes estándar chicos (RFC 0013 §3.3). Generado por generar_estandar.py")
    print("# desde python/agmen/msgs.agmen. Columnas separadas por TAB. Los valores, en JSON de Python (NaN = NaN).")
    print("#")
    print("# tipo  nombre  struct|message  texto_canónico  schema_id  tamaño_compact")
    for name in TIPOS:
        s = defs[name]
        assert not s.arrow and s.size, name
        print("\t".join(["tipo", name, s.kind, s.text, f"{s.schema_id:#018x}", str(s.size)]))
    print("#")
    print("# valor  nombre  etiqueta  valores(JSON)  payload_hex")
    filas = [(name, "por_defecto", por_defecto(name)) for name in TIPOS] + EJEMPLOS
    filas.sort(key=lambda r: TIPOS.index(r[0]))                 # estable: por_defecto primero en cada tipo
    for name, etiqueta, valores in filas:
        layout = schema.Layout(defs[name].text)
        payload = layout.pack(valores)
        print("\t".join(["valor", name, etiqueta, json.dumps(valores), payload.hex()]))
    tree = defs["FrameTree"]
    assert tree.arrow
    print("#")
    print("# FrameTree (RFC 0013 §3.7), en arrow: sin tamaño fijo.")
    print("# tipo_arrow   nombre  struct|message  texto_canónico  schema_id")
    print("# valor_arrow  nombre  etiqueta  valores(JSON)  payload_hex")
    print("\t".join(["tipo_arrow", tree.name, tree.kind, tree.text, f"{tree.schema_id:#018x}"]))
    layout = schema.Layout(tree.text)
    for etiqueta, valores in ARBOLES:
        valores = valores or por_defecto("FrameTree")
        print("\t".join(["valor_arrow", tree.name, etiqueta, json.dumps(valores, ensure_ascii=False),
                         layout.pack(valores).hex()]))


if __name__ == "__main__":
    main()
