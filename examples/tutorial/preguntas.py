# preguntas.py — lo que contesta lookup cuando no puede (capítulo 22). Córrelo en otra terminal, con
# el robot de robot_consulta.toml andando.
import time

from agmen import Node
from agmen.frames import LATEST, Frames

SEGUNDO = 1_000_000_000      # los instantes van en nanosegundos

nodo = Node("preguntas")
frames = Frames(nodo)


def espera(source, target, segundos=3.0):
    """Pregunta hasta que haya respuesta, o hasta que pasen `segundos`."""
    fin = time.monotonic() + segundos
    while True:
        r = frames.lookup(source=source, target=target, at=LATEST)
        if r or time.monotonic() > fin:
            return r
        time.sleep(0.05)


def di(pregunta, r):
    print(pregunta)
    print(f"  {r.reason}: {r.text}" if not r else f"  sí: x = {r.transform.translation.x:.3f} m")


r = espera("robot", "odom")
di("¿dónde está el robot?", r)
if r:
    time.sleep(1)                    # para que junte un segundo de historial
    ahora = nodo.now()
    di("¿y la 'camra'?", frames.lookup(source="camra", target="odom", at=LATEST))
    di("¿y visto desde 'world'?", frames.lookup(source="robot", target="world", at=LATEST))
    di("¿y justo ahora?", frames.lookup(source="robot", target="odom", at=ahora))
    di("¿y hace 5 s?", frames.lookup(source="robot", target="odom", at=ahora - 5 * SEGUNDO))
    di("¿y hace 14 s?", frames.lookup(source="robot", target="odom", at=ahora - 14 * SEGUNDO))
    di("¿y la cámara en el robot, hace 14 s?",
       frames.lookup(source="camara", target="robot", at=ahora - 14 * SEGUNDO))
    di("¿y la rueda izquierda?", espera("rueda_izq", "odom"))
nodo.close()
