"""Sensores de mentira para el capítulo 21: un láser, una nube de puntos, un mapa y una trayectoria.

No hay hardware: este script inventa los datos con NumPy. Sirve para ver los
mensajes grandes en `agmen topic echo`, en el panel y en Foxglove sin tener un
láser de verdad. Un robot de verdad los calcula con sus sensores.

Abre tres terminales en la carpeta del repositorio, en este orden:

    agmen hub                                       # 1: el directorio de topics (déjalo corriendo)
    agmen topic echo /laser --count 1               # 2: se queda esperando un mensaje
    python examples/tutorial/sensores_grandes.py    # 3: 20 mensajes de cada uno, a 5 Hz, y se acaba

Si abres el 2 cuando el 3 ya se acabó, se queda esperando: vuelve a correr el 3.
"""

import math
import time

import numpy as np

import agmen
from agmen.msgs import Grid, JointTrajectory, LaserScan, PointCloud

RAYOS = 36                       # un láser de 36 rayos: uno cada 10°
MENSAJES = 20                    # cuántas vueltas publica antes de terminar


def laser(t: float) -> LaserScan:
    # Una pared a 2 m que se acerca y se aleja. El último rayo no toca nada (inf).
    distancias = np.full(RAYOS, 2.0 + 0.5 * math.sin(t))
    distancias[-1] = np.inf
    return LaserScan.from_array(distancias, -math.pi, math.pi, timestamp=agmen.clock.now_ns(), frame_id="laser")


def nube(t: float) -> PointCloud:
    # 500 puntos en un cilindro de 1 m de radio, con la altura de cada uno.
    angulos = np.linspace(0.0, 2 * math.pi, 500, endpoint=False)
    puntos = np.stack([np.cos(angulos), np.sin(angulos), np.full(500, math.sin(t))], axis=1).astype(np.float32)
    return PointCloud.from_array(puntos, timestamp=agmen.clock.now_ns(), frame_id="lidar")


def mapa(t: float) -> Grid:
    # Un mapa de 20 × 20 celdas de 10 cm: -1 no se sabe, 0 libre, 100 ocupado. Un obstáculo que se mueve.
    celdas = np.zeros((20, 20), dtype=np.int8)
    celdas[:, :2] = -1
    celdas[int(10 + 5 * math.sin(t)) % 20, 10] = 100
    return Grid.from_occupancy(celdas, 0.1, occupied=100, timestamp=agmen.clock.now_ns(), frame_id="map")


def trayectoria(t: float) -> JointTrajectory:
    # Tres instantes (0, 0.1 s y 0.2 s) y dos articulaciones del grupo "brazo".
    posiciones = np.array([[0.0, 0.0], [0.1 * math.sin(t), 0.2], [0.2 * math.sin(t), 0.4]], dtype=np.float32)
    return JointTrajectory.from_array(posiciones, np.array([0, 100_000_000, 200_000_000]), "brazo",
                                      timestamp=agmen.clock.now_ns())


def main() -> None:
    pub_laser = agmen.Publisher(LaserScan, "/laser")
    pub_nube = agmen.Publisher(PointCloud, "/nube")
    pub_mapa = agmen.Publisher(Grid, "/mapa")
    pub_trayectoria = agmen.Publisher(JointTrajectory, "/trayectoria")
    for k in range(MENSAJES):
        t = k * 0.2
        pub_laser.publish(laser(t))
        pub_nube.publish(nube(t))
        pub_mapa.publish(mapa(t))
        pub_trayectoria.publish(trayectoria(t))
        time.sleep(0.2)
    print(f"listo: {MENSAJES} mensajes de cada uno (/laser, /nube, /mapa, /trayectoria)")


if __name__ == "__main__":
    main()
