# etiquetas.py — un detector de etiquetas de mentira (capítulo 22). La etiqueta 7 está pegada en una
# pared, y este nodo publica en /tf dónde la ve la cámara. Como uno de verdad, tarda 100 ms.
from collections import deque

from agmen import Node
from agmen.msgs import FrameTransform, FrameTransforms, Odometry, Vector3

PARED = 30.0       # la etiqueta está en x = 30 m de odom, y no se mueve
CAMARA_X = 0.105   # la cámara va 10.5 cm adelante del centro del robot

nodo = Node("etiquetas")
tf = nodo.publisher(FrameTransforms, "/tf")
fotos = deque()    # (hora de la foto, a qué distancia estaba la pared)


@nodo.on(Odometry, "/odom")
def foto(s):
    fotos.append((s.envelope.t_data, PARED - s.message.pose.position.x - CAMARA_X))
    if len(fotos) > 2:                               # /odom llega cada 50 ms: dos después son 100 ms
        hora, distancia = fotos.popleft()
        if distancia > 0:                            # si ya la pasó, no la ve, y no publica nada
            tf.publish(FrameTransforms(transforms=[FrameTransform(
                timestamp=hora,                      # la hora de la FOTO
                parent_frame_id="camara_optical",    # quién la ve
                child_frame_id="etiqueta_7",         # el marco nuevo: no está en robot.toml
                translation=Vector3(z=distancia))]))


nodo.spin()
