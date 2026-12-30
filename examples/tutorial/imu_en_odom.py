# imu_en_odom.py — la aceleración de la IMU, vista desde odom (capítulo 22). Usa @frames.on: el
# mensaje se entrega cuando ya se sabe dónde estaba el robot en ese instante.
from agmen import Node
from agmen.frames import Frames
from agmen.wire import ImuSample

nodo = Node("imu_en_odom")
frames = Frames(nodo)
ultima = None


@frames.on(ImuSample, "/imu", target="odom", max_wait=0.2, queue=8)
def imu(s, r):
    global ultima
    ultima = r.apply_vector(s.message.accel)      # una aceleración: solo se gira


@nodo.every(2.0)
def resumen():
    if ultima is None:
        return
    c = frames.subscriptions()[0]
    x, y, z = ultima
    print(f"aceleración en odom: z = {z:.1f} m/s² · entregados {c.delivered} de {c.received} · tirados {c.dropped}")


nodo.spin()
