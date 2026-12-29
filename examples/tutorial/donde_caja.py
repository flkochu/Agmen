# donde_caja.py — ¿dónde está la caja que vio la cámara? (capítulo 22)
from agmen import Node
from agmen.frames import LATEST, Frames
from agmen.msgs import Pose

nodo = Node("donde_caja")
frames = Frames(nodo)      # se crea antes de nodo.spin()
cuenta = 0


@nodo.on(Pose, "/caja")
def caja(s):
    global cuenta
    cuenta += 1
    if cuenta % 20 != 1:   # llegan 20 por segundo: con una basta
        return
    foto = s.envelope.t_data                         # la hora de la foto

    bien = frames.lookup(source="camara_optical", target="odom", at=foto)
    mal = frames.lookup(source="camara_optical", target="odom", at=LATEST)
    ahora = frames.lookup(source="camara_optical", source_time=foto,
                          target="robot", target_time=LATEST, fixed="odom")
    for r in (bien, mal, ahora):
        if not r:
            print(f"{r.reason}: {r.text}")
            return
    p = s.message.position                           # la caja, medida desde la cámara
    print(f"en odom: x = {bien.apply(p).x:.3f} m · "
          f"con LATEST: x = {mal.apply(p).x:.3f} m · "
          f"desde el robot de ahora: x = {ahora.apply(p).x:.3f} m")


nodo.spin()
