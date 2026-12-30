# donde_etiqueta.py — ¿dónde está la etiqueta que ve la cámara? (capítulo 22)
from agmen import Node
from agmen.frames import LATEST, Frames

nodo = Node("donde_etiqueta")
frames = Frames(nodo)


@nodo.every(1.0)
def pregunta():
    r = frames.lookup(source="etiqueta_7", target="odom", at=LATEST)
    if r:
        print(f"etiqueta_7 en odom: x = {r.transform.translation.x:.3f} m, de hace {r.age:.1f} s")
    else:
        print(f"{r.reason}: {r.text}")


nodo.spin()
