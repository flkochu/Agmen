# seguir.py — avanza solo mientras sabe dónde está; si no, se detiene (capítulo 22).
from pathlib import Path

import agmen
from agmen import Node
from agmen.frames import LATEST, Frames

MotorCommand = agmen.load(Path(__file__).with_name("motor_command.agmen")).MotorCommand
MAX_EDAD = 0.3       # segundos: una pose más vieja que esto no sirve para moverse

nodo = Node("seguir")
frames = Frames(nodo)
ruedas = nodo.publisher(MotorCommand, "/cmd")
antes = None


@nodo.every(0.05)
def paso():
    global antes
    r = frames.lookup(source="robot", target="odom", at=LATEST)
    if not r:
        porque = r.reason                              # no hay pose: el texto dice qué hacer
    elif abs(r.age) > MAX_EDAD:
        porque = "la última pose es vieja"             # hay pose, pero es de hace rato
    else:
        porque = ""
    v = 0.0 if porque else 0.3
    ruedas.publish(MotorCommand(left=v, right=v))      # el 0 también se publica: es la orden de parar
    if porque != antes:
        print(f"me detengo: {porque}" if porque else "avanzo")
        antes = porque


nodo.spin()
