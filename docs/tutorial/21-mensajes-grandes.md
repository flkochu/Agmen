# Capítulo 21 — Mensajes grandes: láser, nube de puntos, mapa y trayectoria

*Disponible desde Agmen 0.15.0 (en desarrollo) · ⏱ 40 minutos*

Un láser da 36 o 360 distancias en cada vuelta. Una cámara 3D da miles de
puntos. Un mapa tiene cientos de celdas. Estos datos son **grandes**: un solo
mensaje puede pesar kilobytes o megabytes, y no caben en un paquete chico.

Agmen tiene un tipo para cada uno. Sus campos tienen los mismos nombres que en
Foxglove, así que lo que publicas aquí también se ve en el panel y en Foxglove,
sin código extra.

Hay tres ideas que te ahorran errores:

1. **Un dato dice cuándo y dónde se midió.** `LaserScan`, `PointCloud`, `Grid` y
   `PosesInFrame` llevan `timestamp` y `frame_id`. El `timestamp` son nanosegundos
   enteros (`agmen.clock.now_ns()`), y el `frame_id` dice en qué marco están los datos
   (capítulo 20). `JointTrajectory` no tiene `frame_id`: lleva `timestamp` y, en
   `joints`, el nombre de su grupo de articulaciones.
2. **`inf` y `nan` son respuestas válidas.** En un láser, `inf` quiere decir "el
   rayo no tocó nada", `-inf` quiere decir "hay algo **demasiado cerca** para
   medirlo" y `nan` quiere decir "la lectura salió mal". Nunca los cambies por
   `0`: el `0` es una distancia de verdad.
3. **Si algo no cuadra, Agmen da error y dice cómo arreglarlo.** No adivina la
   forma de tus datos.

| Mensaje | Qué es | Lo principal |
|---|---|---|
| `LaserScan` | una vuelta de un láser plano | `ranges` (distancias), `start_angle`, `end_angle` |
| `PointCloud` | una nube de puntos | `data` (los bytes de los puntos), `fields` (x, y, z…) |
| `Grid` | un mapa 2D; con un solo campo `occupancy` es un mapa de ocupación | `data`, `column_count`, `cell_size` |
| `PosesInFrame` | un camino: varias poses en un mismo marco | `poses` |
| `JointTrajectory` | una trayectoria de N articulaciones en T instantes | `positions`, de forma `[T, N]` |

`FrameTransforms` (las transformaciones de `/tf`) ya lo viste en el capítulo 20. Cada
transformación lleva su propia hora y sus dos marcos.

Para los ejemplos necesitas NumPy (`pip install numpy`). Un poco más adelante
verás que sin NumPy también funciona, con listas.

## 1. Un láser en Python

El láser de este ejemplo tiene 5 rayos, de -90° a +90°. El primero mide 1.2 m,
el tercero no toca nada, y el último dio una lectura mala:

<!-- tutorial_check: laser-numpy -->
```python
import numpy as np
from agmen import clock
from agmen.msgs import LaserScan

# inf = el rayo no tocó nada; nan = la lectura salió mal.
distancias = np.array([1.2, 1.0, np.inf, 0.4, np.nan])
scan = LaserScan.from_array(distancias, -np.pi / 2, np.pi / 2, timestamp=clock.now_ns(), frame_id="laser")

print(scan.ranges.shape)      # (5,)
print(scan.points().shape)    # (3, 3)  solo los rayos con distancia
print(round(float(scan.angles()[1]), 3))   # -0.785
```

Dos cosas para entender:

- `from_array()` arma el mensaje desde tu arreglo. Los ángulos de inicio y de fin
  dicen dónde está el primer rayo y el último. Los rayos quedan repartidos en
  partes iguales entre los dos.
- `points()` convierte cada distancia en un punto `(x, y, z)`, en metros y en el
  marco del láser. Por defecto deja fuera los rayos sin distancia. Con
  `points(keep_invalid=True)` quedan como `nan`, y el punto k sigue siendo el del
  rayo k.

⚠️ **Para frenar ante un obstáculo, compara las distancias, no los puntos.** `points()`
deja fuera un rayo con algo **demasiado cerca** (`-inf`), igual que a los rayos sin eco.

Un mensaje que llega de la red trae `ranges` como una lista de Python, y
`scan.ranges < 0.5` da error. Usa `scan.as_array()`, que te da un arreglo:

<!-- tutorial_check: comparar-inf -->
```python
import numpy as np
from agmen import wire
from agmen.msgs import LaserScan

# Un mensaje igual al que recibe tu nodo: se hace bytes, como al mandarlo, y se vuelve a leer.
enviado = LaserScan.from_array(np.array([1.0, -np.inf, np.nan, 2.0]), -1.0, 1.0, timestamp=1, frame_id="laser")
_, scan = wire.decode(LaserScan, wire.encode(enviado, 1, topic="/laser"))

print(type(scan.ranges).__name__)    # list
distancias = scan.as_array()
print((distancias < 0.5).any())      # True  el -inf cuenta: hay algo demasiado cerca
print(np.isnan(distancias).any())    # True  hay una lectura mala: en ese rayo no sabes si está libre
print((distancias < 0.5)[2])         # False  por eso va aparte: el nan no cuenta en la comparación
```

- **`-inf` es un obstáculo**, y `distancias < 0.5` lo cuenta. No lo quites antes con `np.isfinite`.
- **`nan` no quiere decir libre.** Ninguna comparación lo cuenta: si todo el láser da `nan`,
  `(distancias < 0.5).any()` dice `False`. Revísalo con `np.isnan` y decide qué hace tu robot.
  Si tienes dudas, frena.
- **Un láser sin rayos tampoco quiere decir libre.** Si `len(scan.ranges)` es 0, no mediste nada.

### Sin NumPy

Si la computadora no tiene NumPy, el mensaje se arma con listas. `points()` da una
lista de tuplas:

<!-- tutorial_check: laser-sin-numpy -->
```python
from agmen.msgs import LaserScan

# Sin NumPy: los mismos datos en una lista de Python.
scan = LaserScan(timestamp=1, frame_id="laser", start_angle=0.0, end_angle=1.0,
                 ranges=[1.0, float("inf"), 2.0], intensities=[])
print(len(scan.points()))                   # 2
print(len(scan.points(keep_invalid=True)))  # 3
```

`from_array()` y `as_array()` sí necesitan NumPy: sin él, dan un error que dice
`pip install numpy`. Para frenar, compara rayo por rayo. Las reglas son las mismas:

<!-- tutorial_check: comparar-sin-numpy -->
```python
import math
from agmen import wire
from agmen.msgs import LaserScan

# Un mensaje igual al que recibe tu nodo: se hace bytes, como al mandarlo, y se vuelve a leer.
enviado = LaserScan(timestamp=1, frame_id="laser", start_angle=-1.0, end_angle=1.0,
                    ranges=[1.0, -math.inf, math.nan, 2.0], intensities=[])
_, scan = wire.decode(LaserScan, wire.encode(enviado, 1, topic="/laser"))

print(any(r < 0.5 for r in scan.ranges))          # True  el -inf cuenta: hay algo demasiado cerca
print(any(math.isnan(r) for r in scan.ranges))    # True  hay una lectura mala: en ese rayo no sabes si está libre
```

## 2. Una nube de puntos

Una nube de puntos es una lista de puntos. Cada punto tiene los mismos campos,
uno tras otro. Con un arreglo de forma `(N, 3)` le dices: x, y y z:

<!-- tutorial_check: nube -->
```python
import numpy as np
from agmen.msgs import PointCloud

# Tres puntos (x, y, z) en metros. Cada coordenada es un float32 de 4 bytes.
puntos = np.array([[1.0, 2.0, 0.5], [1.5, 2.0, 0.6], [2.0, 2.5, 0.7]], dtype=np.float32)
nube = PointCloud.from_array(puntos, timestamp=1, frame_id="lidar")

print(nube.point_stride)      # 12  x, y y z de 4 bytes cada uno
print(nube.as_array()["x"])   # [1.  1.5 2. ]
```

- `point_stride` son los bytes de cada punto. Aquí, 3 números de 4 bytes: 12.
- `as_array()` te da la nube otra vez, como arreglo con campos con nombre. Lees
  `["x"]` y ya no calculas en qué byte está cada cosa.

Si tus puntos traen otra columna, por ejemplo la intensidad, un arreglo de
`(N, 4)` ya se entiende: x, y, z e intensidad. Para otras columnas, dales sus
nombres con `fields=`, en orden.

## 3. Un mapa de ocupación

Un mapa de ocupación dice, en cada celda, si hay algo. En Agmen, `-1` quiere
decir "no se sabe", `0` "libre" y `100` "ocupado". Los valores entre 0 y 100 son
qué tan probable es que esté ocupado, en por ciento. Son los mismos valores que
usa Nav2.

<!-- tutorial_check: mapa -->
```python
import numpy as np
from agmen.msgs import Grid

# -1 = no se sabe, 0 = libre, 100 = ocupado. El renglón 0 es y = 0.
celdas = np.array([[-1, 0, 0], [0, 100, 0]], dtype=np.int8)
mapa = Grid.from_occupancy(celdas, 0.05, occupied=100, timestamp=1, frame_id="map")

print(mapa.as_array().shape)  # (2, 3)
print(mapa.occupancy()[1, 1]) # 100
```

El argumento `occupied=` es obligatorio, y es lo que más confunde. Pregunta:
**¿qué número quiere decir "ocupado" en tu arreglo?**

- `occupied=100`: tu arreglo va de -1 a 100, como el ejemplo.
- `occupied=1`: tu arreglo trae -1, 0 y 1. El `1` se publica como 100.

Si pones otro valor, o un decimal, Agmen da error. Así no se mezclan los dos
casos: un mapa de 0 y 1 leído como "1 % ocupado" sería un mapa casi libre sin que
nadie lo notara. Si el mayor valor de tu mapa es 1 y usas `occupied=100`, Agmen
avisa una vez por proceso, porque puede ser un error tuyo.

## 4. Una trayectoria: revísala antes de mover el robot

Una trayectoria dice a dónde van N articulaciones en T instantes. Su forma es
`[T, N]`: una fila por instante y una columna por articulación. Antes de mover
un motor, llama a `check()`:

<!-- tutorial_check: trayectoria -->
```python
import numpy as np
from agmen.msgs import JointTrajectory

# 3 instantes (0, 20 ms y 40 ms) y 2 articulaciones: la forma es [T, N].
posiciones = np.array([[0.0, 0.0], [0.5, -0.2], [1.0, -0.4]], dtype=np.float32)
t = JointTrajectory.from_array(posiciones, np.array([0, 20_000_000, 40_000_000]), "brazo", timestamp=1)
t.check()
print("trayectoria OK")      # trayectoria OK
```

`check()` revisa que las formas cuadren, que los tiempos vayan en orden, que no
haya `nan` ni infinito en las posiciones y que `joints` no esté vacío. Ahí va el
nombre de un grupo de `[[joints]]` (capítulo 19), pero `check()` no revisa que ese
grupo exista. Si algo falla, lanza un error. Quien mueve el robot debe llamarlo: al
leer un mensaje, Agmen no lo revisa, para que puedas ver también los malos.

⚠️ **`check()` no conoce tu robot.** Una trayectoria puede pasar `check()` y aun así ser
peligrosa. No revisa:

- que el grupo exista en `robot.toml`, ni que N sea su número de articulaciones;
- los límites de cada articulación, ni la velocidad;
- que el primer instante esté cerca de donde está el brazo ahora.

Eso lo tiene que revisar quien mueve el robot, antes de mover.

## 5. Lo que dice el error

Cada error sale con su causa y con lo que puedes hacer. Estos son los más comunes.

Un arreglo con máscara (`np.ma`) guarda cuáles lugares "no valen". La máscara no
viaja por la red, así que Agmen no lo acepta:

<!-- tutorial_check: error-ma -->
```python
import numpy as np
from agmen.msgs import LaserScan

LaserScan.from_array(np.ma.masked_array([1.0, 2.0], mask=[False, True]), 0.0, 1.0)
```

<!-- tutorial_check: error-ma-texto -->
```
agmen.wire.WireError: LaserScan.from_array: ranges: llegó un arreglo con máscara (np.ma) y la máscara no viaja: se publicaría justo lo que descartaste. Llena esos lugares con nan: arreglo.filled(np.nan)
```

Un `timestamp` con decimales tampoco pasa. Los nanosegundos son un entero:

<!-- tutorial_check: error-timestamp -->
```python
import numpy as np
from agmen.msgs import Imagen

Imagen.from_array(np.zeros((2, 2, 3), np.uint8), encoding="bgr8", timestamp=1.5)
```

<!-- tutorial_check: error-timestamp-texto -->
```
agmen.wire.WireError: Imagen.from_array: timestamp es 1.5: son nanosegundos, en un entero. La hora de Agmen es agmen.clock.now_ns() (time.time() da segundos), y es la que lleva si no das timestamp
```

Un tamaño que no cuadra. Una nube de 13 bytes con puntos de 12 no tiene un número
entero de puntos:

<!-- tutorial_check: error-tamano -->
```python
from agmen.msgs import NumericType, PackedElementField, PointCloud, Pose

campos = [PackedElementField(name="x", offset=0, type=NumericType.FLOAT32),
          PackedElementField(name="y", offset=4, type=NumericType.FLOAT32),
          PackedElementField(name="z", offset=8, type=NumericType.FLOAT32)]
nube = PointCloud(timestamp=1, frame_id="lidar", pose=Pose(), point_stride=12, fields=campos, data=b"x" * 13)
nube.as_array()
```

<!-- tutorial_check: error-tamano-texto -->
```
agmen.wire.WireError: PointCloud: 'data' mide 13 bytes y no es un número entero de puntos de 12 bytes (point_stride)
```

Una trayectoria con más instantes que filas:

<!-- tutorial_check: error-forma -->
```python
import numpy as np
from agmen.msgs import JointTrajectory

t = JointTrajectory.from_array(np.zeros((2, 3), np.float32), np.array([0, 10_000_000, 20_000_000]), "brazo")
t.check()
```

<!-- tutorial_check: error-forma-texto -->
```
agmen.wire.WireError: JointTrajectory: positions tiene forma [2, 3] y time_from_start trae 3 instantes: debe ser [3, N], un renglón por instante
```

Y una trayectoria sin el nombre de su grupo:

<!-- tutorial_check: error-joints -->
```python
import numpy as np
from agmen.msgs import JointTrajectory

t = JointTrajectory.from_array(np.zeros((2, 3), np.float32), np.array([0, 10_000_000]), "")
t.check()
```

<!-- tutorial_check: error-joints-texto -->
```
agmen.wire.WireError: JointTrajectory: no dice qué articulaciones mueve (joints está vacío): pon el nombre de su grupo de [[joints]]
```

Dos cosas que conviene saber:

- **Un cuaternión en ceros** (`x`, `y`, `z` y `w` en 0) no da error al crear el
  mensaje. Un cuaternión sano mide 1. Si no mide 1, Foxglove no recibe ese mensaje, y
  el panel lo dice en los logs. El inspector del panel sí lo enseña, para que veas qué trae.
- **`Imagen(timestamp=1.5)` escrito a mano** (sin `from_array()`) todavía no da
  error: se guarda como `1`. Mientras eso se arregla, pasa un entero, como
  `timestamp=agmen.clock.now_ns()`.

## 6. Lo mismo en C++

En C++ no hay `from_array()` ni `as_array()`. Los datos viven en vectores, con los
mismos campos. `agmen::msgs::check()` existe para `JointTrajectory` (está en
`<agmen/trajectory.hpp>`):

```cpp
#include <agmen/msgs.hpp>
#include <agmen/trajectory.hpp>
#include <cmath>
#include <iostream>

namespace m = agmen::msgs;

int main() {
    // Un láser de 5 rayos, de -90° a +90°. inf = nada enfrente; nan = lectura mala.
    m::LaserScan scan;
    scan.timestamp = 1'000'000'000;
    scan.frame_id = "laser";
    scan.start_angle = -1.5707963;
    scan.end_angle = 1.5707963;
    scan.ranges = {1.0, 2.0, INFINITY, NAN, 0.5};
    std::cout << "rayos: " << scan.ranges.size() << ", primero: " << scan.ranges[0] << "\n";

    // Una trayectoria de 2 instantes y 2 articulaciones: tensor<f32,2> es {forma, datos}.
    m::JointTrajectory t;
    t.timestamp = 7;
    t.joints = "brazo";
    t.time_from_start = {0, 20'000'000};
    t.positions.shape = {2, 2};
    t.positions.data = {0.0f, 1.5f, 0.25f, 2.0f};
    m::check(t);   // WireError si algo no cuadra: dice qué
    std::cout << "trayectoria OK: T=" << t.time_from_start.size() << " N=" << t.positions.shape[1] << "\n";

    // Una trayectoria mal armada: la forma no cuadra con los instantes.
    m::JointTrajectory mala = t;
    mala.time_from_start = {0, 20'000'000, 40'000'000};
    try {
        m::check(mala);
    } catch (const std::exception& e) {
        std::cout << "error: " << e.what() << "\n";
    }
    // Un tensor sin llenar nace con forma {0, 0}, como en Python.
    m::JointTrajectory vacia;
    std::cout << "forma vacia: [" << vacia.positions.shape[0] << ", " << vacia.positions.shape[1] << "]\n";
    return 0;
}
```

Se compila con las mismas opciones que el resto de Agmen (`-Wall -Wextra -Werror`).
Esto es lo que imprime:

```
rayos: 5, primero: 1
trayectoria OK: T=2 N=2
error: JointTrajectory: positions tiene forma [2, 2] y time_from_start trae 3 instantes: debe ser [3, N], un renglón por instante
forma vacia: [0, 0]
```

Un `tensor` sin llenar nace con su forma en cero, como en Python. Si antes
generaste un `.hpp` con `tensor`, vuelve a generarlo (ver "Si ya usabas Agmen"
en el CHANGELOG).

## 7. Lo que ves en el panel

El panel no manda a tu navegador una nube de 100 000 puntos: sería demasiado. Para
un mensaje grande manda un **resumen**, y el inspector lo muestra. Así se ve un
láser con cinco rayos, uno sin eco (`+inf`), uno demasiado cerca (`-inf`) y uno
con lectura mala (`nan`). El resumen solo sale en vivo: si abres una grabación en el panel,
el inspector enseña los campos del mensaje, recortados (un láser de 360 rayos sale como
`[360 números]`).

<!-- tutorial_check: resumen-laser -->
```
timestamp: 9
frame_id: "laser"
pose:
  position: x 0 · y 0 · z 0
  orientation: x 0 · y 0 · z 0 · w 1
start_angle: -1 rad (-57.3°)
end_angle: 1 rad (57.3°)
ranges: 5 rayos
  con distancia: 2
  sin eco (+inf): 1
  demasiado cerca (-inf): 1
  lectura mala (NaN): 1
  lo más cerca: 0.5 m, a 1 rad (57.3°)
  lo más lejos: 1 m, a -1 rad (-57.3°)
intensities: vacío
```

Ese texto sale del código que el panel usa para el inspector (`summaries.lines`).
Compruébalo tú mismo:

<!-- tutorial_check: resumen-laser-codigo -->
```python
import numpy as np
from agmen import wire
from agmen.msgs import LaserScan
from agmen.panel import summaries

scan = LaserScan.from_array(np.array([1.0, np.inf, -np.inf, np.nan, 0.5]), -1.0, 1.0,
                            timestamp=9, frame_id="laser")
for nivel, nombre, texto in summaries.lines(LaserScan.SCHEMA_ID, wire.parse(wire.encode(scan, 1, topic="/laser"))[1]):
    print("  " * nivel + f"{nombre}: {texto}")
```

Lo que sale es el texto de arriba. Con el panel abierto, el mensaje aparece como una
lista de renglones, no como megas de números.

El resumen cambia según el tipo: un láser cuenta sus rayos; una nube, sus puntos y
sus campos; un mapa, cuántas celdas hay libres, ocupadas y sin saber; una
trayectoria, sus instantes y su forma.

## 8. Lo que ves en Foxglove

Foxglove recibe cinco de estos mensajes con su tipo oficial: `LaserScan`,
`PointCloud`, `Grid`, `PosesInFrame` y `FrameTransforms` (en `/tf`).
`JointTrajectory` llega como datos, sin dibujo: Foxglove no tiene un tipo para ella.
La puedes ver en un panel **Raw Messages**.

Hay mensajes que no se mandan, y el panel dice por qué en los logs:

- **Un mensaje con `nan` o infinito en una pose, en los ángulos o en el tamaño de
  una celda.** Foxglove no lo puede dibujar: el mensaje no se manda, y lo que ves
  es el último bueno.
- **Un mensaje con un cuaternión que no mide 1**, como uno en ceros.
- **Un mensaje con datos que no cuadran**, como la nube de 13 bytes de la sección 5.
- **Un mensaje que pasa de 64 MiB** ya convertido a JSON.
- **Un `PosesInFrame` con más de 5000 poses** (un camino largo): en vivo, ese mensaje
  no se manda. El aviso dice cómo publicarlo (una de cada tantas).
  En la grabación y con `agmen export` sí van todas.

⚠️ **Que en Foxglove no se vea nada enfrente no quiere decir que esté libre.** Un rayo sin
eco (`+inf`), uno con algo demasiado cerca (`-inf`) y una lectura mala (`nan`) se ven igual:
Foxglove no dibuja ninguno. El aviso cuenta solo las lecturas malas. Para saber cuántos
hay de cada uno, mira el inspector del panel en vivo.

Tres detalles que parecen raros:

- Un rayo sin eco y una lectura mala salen en Foxglove como `1e999`, y uno demasiado
  cerca, como `-1e999`. JSON no tiene un número infinito, y Foxglove los lee como infinito. Un
  lector de JSON muy estricto puede rechazar el archivo exportado.
- Si `intensities` trae un `nan` o un infinito, el láser se manda sin intensidades, y
  sale un aviso.
- Si el `frame_id` no está en `/frames` ni en `/tf`, el mensaje sí llega, pero Foxglove
  no puede dibujarlo junto al robot, y sale un aviso. El capítulo 20 dice cómo declararlo.

## 9. Red lenta: por qué una cámara sin comprimir puede no caber

Una imagen de 640 × 480 a color mide 921 600 bytes (0.92 MB). A 30 cuadros por
segundo son 27 MB/s, más de lo que aguanta un WiFi. Si tu red no alcanza, el
panel no puede mandar todo, y dice por qué con un aviso. El texto sale de esta
llamada, con números de ejemplo (una imagen que tardó 0.5 s en llegar):

<!-- tutorial_check: aviso-lento-codigo -->
```python
from agmen.panel.foxglove import RAW_IMAGE, slow_notice

print(slow_notice("/camara", RAW_IMAGE, 921_600, 0.5, 60))
```

<!-- tutorial_check: aviso-lento -->
```
tu red no alcanza para la imagen cruda de '/camara' (1.8 MB/s, y un mensaje mide 0.92 MB): no se te manda, para que lo demás no te llegue tarde. Usa JPEG (ImagenComprimida) o baja la resolución. Pruebo otra vez en 60 s; si tu red ya mejoró, quita el topic y vuelve a ponerlo, o recarga la página
```

Lo que hay que hacer:

- **Usa JPEG.** Una `ImagenComprimida` pesa mucho menos que la cruda, y el panel la
  muestra a 30 cuadros por segundo (capítulo 14).
- **Baja la resolución** de la cámara.
- **Pruébalo otra vez.** El aviso dice cuándo vuelve a probar el panel. Si tu red
  ya mejoró, quita el topic del panel y vuelve a ponerlo, o recarga la página.

Lo chico, como un `Twist` o un `JointState`, pasa antes que lo grande que espera. Pero no
puede adelantar a una imagen que ya va saliendo: espera a que termine. Y si varios
mensajes grandes del mismo topic se acumulan porque la red no da, solo llega el más nuevo.

Un navegador que no lee no frena a los demás. El panel guarda hasta 128 MiB de mensajes
grandes en espera, entre todos los navegadores y Foxglove. Lo que no cabe se descarta y se
cuenta: deja el ratón sobre el uso de CPU del panel y verás "mensajes que no se mandaron".

**Límite que conviene conocer:** en una red de medio MB/s, la primera imagen sin
comprimir (una de 1080p, de 6.2 MB) tarda unos 12 s en llegar. Mientras tanto, el
panel se congela. Lo medimos en una red simulada, no en una real. Por eso, en una red
así, usa `ImagenComprimida`.

**Si escribes tu propio cliente WebSocket**, contesta cada ping con un pong que lleve los
mismos bytes. Con eso el panel mide tu red. Si no contestas, no recibes los mensajes de
64 KiB o más. Los navegadores y casi todas las librerías de WebSocket lo hacen solos, mientras
sigas leyendo.

## 10. Un sensor de mentira para probar

El repositorio trae `examples/tutorial/sensores_grandes.py`. No necesita hardware:
publica un láser, una nube, un mapa y una trayectoria, 20 veces cada uno.

Abre tres terminales en la carpeta del repositorio, y sigue este orden.

**Terminal 1**, el directorio de topics. Déjalo corriendo (`agmen run` lo trae solo):

<!-- tutorial_check: orden-hub -->
```bash
agmen hub
```

**Terminal 2**, para ver un mensaje de `/laser`. Se queda esperando a que llegue:

<!-- tutorial_check: orden-echo -->
```bash
agmen topic echo /laser --count 1
```

**Terminal 3**, el sensor de mentira. Publica unos 4 segundos y termina:

<!-- tutorial_check: orden-sensor -->
```bash
python examples/tutorial/sensores_grandes.py
```

En la terminal 2 sale el mensaje. Estas son algunas de sus líneas:

<!-- tutorial_check: echo-laser -->
```
  frame_id: 'laser'
  start_angle: -3.14159
  end_angle: 3.14159
  ranges: [2, 2, 2, … 36 elementos]
  intensities: []
```

¿La terminal 2 se quedó esperando? El sensor ya había terminado cuando la abriste. Vuelve a
correr el de la terminal 3. Al final, cierra el hub con Ctrl+C.

`agmen topic echo` resume los campos grandes. Una lista de números sale con sus
primeros valores y el total. Un tensor sale con su tamaño, no con todos sus números:
`positions` de `/trayectoria` sale como `tensor [3, 2] float32`. Para ver todo en una
línea de JSON, usa `--json`.

## 11. Si ya usabas Agmen

Los mensajes de este capítulo son nuevos, pero hay cambios que pueden dar un error en tu
código de antes. Cada error dice cómo arreglarlo.

**Los nombres nuevos quedan ocupados.** Si tu `.agmen` importa `agmen/msgs.agmen` y define un
`Grid`, un `PointCloud` u otro de estos nombres, ahora da error: `LaserScan`, `NumericType`,
`PackedElementField`, `PointCloud`, `Grid`, `PosesInFrame`, `FrameTransform`,
`FrameTransforms` y `JointTrajectory`. Usa el de Agmen, o cámbiale el nombre al tuyo.

**`Imagen.from_array()` no acepta un `timestamp` con decimales.**

**Un arreglo con máscara (`np.ma`) es un error donde antes se publicaba lo tapado:** en
`Imagen.from_array()`, en cualquier lista, arreglo, `bytes` o `tensor` de un mensaje `arrow` (como
`Imagen(data=...)` o un `f64[]` tuyo) y en `gains(...).fill(cmd)` (capítulo 19). También un
`bool` tapado, que antes salía como `False`.

**Tu propio cliente WebSocket tiene que contestar los pings** para recibir lo grande (sección 9).

En C++, si generaste un `.hpp` con `tensor`, vuelve a generarlo con
`python -m agmen gen tu_archivo.agmen --cpp tu_carpeta`. Antes, un tensor sin
llenar daba una excepción al publicarse. Ahora nace con forma `[0, 0]`.

**Cómo se ven los tensores en JSON.** Depende de si NumPy está instalado:

- Sin NumPy, `agmen topic echo --json` escribe un tensor como
  `{"shape": [2, 2], "data": [0.0, 1.5, 0.25, 2.0]}`.
- Con NumPy, lo escribe como listas anidadas: `[[0.0, 1.5], [0.25, 2.0]]`.
- El panel y Foxglove siempre usan `{"shape", "data"}`. En Foxglove esto cambió: antes, si el
  robot tenía NumPy, recibía listas anidadas.

⚠️ En `agmen topic echo --json`, `nan`, `+inf` y `-inf` salen los tres como `null`. No se
distingue un rayo sin eco de uno demasiado cerca: **no uses ese JSON para decidir si algo
estorba**.

## 12. Lo que no está probado

- **La aplicación real de Foxglove** no se probó. Lo que sí se probó es su
  cliente oficial (`@foxglove/ws-protocol`), con `scripts/foxglove_check.py`: ve
  los cinco tipos y cada uno cumple su esquema oficial.
  Tampoco vimos en la aplicación que un rayo infinito no se dibuje: es lo que esperamos.
- **El límite de la red lenta** (sección 9) se midió en una red simulada de 0.5 MB/s, no en
  una red real.

## Lo que aprendiste

- Un mensaje grande tiene un tipo propio: `LaserScan`, `PointCloud`, `Grid`,
  `PosesInFrame`, `FrameTransforms` o `JointTrajectory`.
- `from_array()` y `as_array()` van y vienen de NumPy. `points()` da los puntos de
  un láser, con o sin NumPy.
- `inf` y `nan` son respuestas válidas. Nunca pongas `0` en su lugar.
- `occupied=` dice qué número es "ocupado" en tu mapa. Es obligatorio.
- Para frenar, compara las distancias: `-inf` es un obstáculo, y `nan` no quiere decir libre.
- `check()` antes de mover un robot con una trayectoria. Después, compárala con tu robot: `check()`
  no lo conoce.
- El panel muestra un resumen de los mensajes grandes. Foxglove recibe los suyos.
- Una imagen sin comprimir puede no caber en una red lenta: usa `ImagenComprimida`.
