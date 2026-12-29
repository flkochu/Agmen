# vision.py — una cámara de mentira para el capítulo 22. En el piso hay una caja quieta cada 10 m, y
# esta "cámara" dice a qué distancia ve la siguiente. Como una IA de verdad, tarda: publica 100 ms
# después de la foto.
import math
from collections import deque

from agmen import Node
from agmen.msgs import Odometry, Pose, Vector3

CADA = 10.0        # las cajas están en x = 10, 20, 30… (metros, en odom)
CAMARA_X = 0.105   # la cámara va 10.5 cm adelante del centro del robot

nodo = Node("vision")
caja = nodo.publisher(Pose, "/caja")
fotos = deque()    # (hora de la foto, dónde estaba la cámara)


@nodo.on(Odometry, "/odom")
def foto(s):
    fotos.append((s.envelope.t_data, s.message.pose.position.x + CAMARA_X))
    if len(fotos) > 2:                               # /odom llega cada 50 ms: dos después son 100 ms
        hora, camara = fotos.popleft()
        distancia = CADA * math.ceil(camara / CADA) - camara
        # En el marco óptico de una cámara, z apunta al frente. t_data es la hora de la FOTO.
        caja.publish(Pose(position=Vector3(z=distancia)), t_data=hora)


nodo.spin()
