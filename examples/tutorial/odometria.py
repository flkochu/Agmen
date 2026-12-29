# odometria.py — un /odom de mentira para el capítulo 20: el robot avanza 0.1 m/s
# sobre el eje x del marco odom. Un robot de verdad lo calcula con sus ruedas o con
# un sensor de localización.
from agmen import Node
from agmen.msgs import Odometry, Pose, Quaternion, Vector3

nodo = Node("odometria")
odometria = nodo.publisher(Odometry, "/odom")
x = 0.0


def paso():
    global x
    x += 0.1 * 0.05   # 0.1 m/s durante 50 ms
    odometria.publish(Odometry(pose=Pose(position=Vector3(x=x), orientation=Quaternion()),
                               linear_velocity=Vector3(x=0.1)))


nodo.every(0.05, paso)   # 20 Hz
nodo.spin()
