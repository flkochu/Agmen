# Capítulo 22 — Consultar los marcos: ¿dónde estaba eso cuando lo vi?

*Disponible desde Agmen 0.15.0 (en desarrollo) · ⏱ 1 hora*

En el [capítulo 20](20-marcos.md) declaraste los marcos de tu robot y los viste con
`agmen frame echo`. Ahora tus propios nodos van a hacer esa pregunta, desde Python y desde C++.

## 1. El problema: el robot no te espera

Tu robot avanza. Su cámara toma una foto y una IA busca una caja en ella. La IA tarda 100 ms.
Cuando contesta "la caja está a 9.9 metros de la cámara", el robot **ya no está donde estaba**.

```
  t = 0 ms                          t = 100 ms
  la cámara toma la foto            la IA contesta: "a 9.9 m"
  ────●───────────────────────────────●──────────────────────► tiempo
      el robot estaba aquí            el robot ya va aquí
```

La distancia se midió desde donde estaba la cámara **en la foto**. Si la juntas con la posición
del robot de **ahora**, la caja sale en otro lugar.

¿Es mucho? A 0.1 m/s son 100 ms × 0.1 m/s = 1 cm. A 1 m/s ya son 10 cm. Y si el robot gira a 90
grados por segundo, en 100 ms gira 9 grados: una caja a 10 metros se corre más de metro y medio.

La solución tiene dos partes:

1. **Guardar por dónde ha pasado el robot**, y no solo su última posición.
2. **Preguntar con la hora de la foto**: ¿dónde estaba la cámara en ese instante?

Eso hace `agmen.frames`. Guarda los últimos 10 segundos de cada marco que se mueve, y contesta.

### Pruébalo

El robot de este capítulo es [`robot_consulta.toml`](../../examples/tutorial/robot_consulta.toml).
Tiene los marcos del capítulo 20 y estos nodos:

| Nodo | Qué hace |
|---|---|
| `odometria` | Publica `/odom`: el robot avanza 0.1 m/s. Es el del capítulo 20 |
| `vision` | Una cámara de mentira. En el piso hay una caja cada 10 metros. Publica en `/caja` a qué distancia ve la siguiente, 100 ms después de la foto |
| `donde_caja` | Pregunta dónde está esa caja (sección 2) |
| `seguir` | Avanza solo si sabe dónde está (sección 6) |
| `mundo` e `imu_en_odom` | Solo corren con `--sim` (sección 4) |

Todos los comandos se corren desde la raíz del repositorio. Igual que en el capítulo 20, hace
falta MuJoCo para leer el modelo: `pip install "agmen[sim]"`.

```bash
agmen run examples/tutorial/robot_consulta.toml
```

Salida real, recortada:

<!-- tutorial_check: ver-run -->
```
agmen      │ Agmen 0.14.0 · robot 'robot del tutorial (consultar marcos)' · 5 nodos · agmen hub en 127.0.0.1:7390
agmen      │ perfil real · reloj real · no corren: mundo, imu_en_odom (perfil sim)
agmen      │ articulaciones 'ruedas': 2 (rueda_izq, rueda_der) · estado /ruedas/estado
agmen      │ marcos: 9 (raíces world, map) · 1 por topic (/odom) · 2 por articulación · 4 fijos
agmen      │ ⚠ examples/sim/robot.xml:72: el marco 'rueda_loca' del modelo queda fuera de /frames: la articulación 'rueda_loca' es de bola, y un marco se mueve sobre un solo eje. Escribe en robot.toml un [[frame]] con name = "rueda_loca", parent = "robot" y lo que lo mueve: topic, o joint, joint_type y axis (o, si no se mueve, xyz, rpy_deg y override = true)
agmen      │ todo arrancado. Ctrl+C para detener todo.
donde_caja │ en odom: x = 10.000 m · con LATEST: x = 10.010 m · desde el robot de ahora: x = 9.785 m
donde_caja │ en odom: x = 10.000 m · con LATEST: x = 10.010 m · desde el robot de ahora: x = 9.685 m
donde_caja │ en odom: x = 10.000 m · con LATEST: x = 10.010 m · desde el robot de ahora: x = 9.585 m
```

La caja está quieta en x = 10 m. Mira las tres respuestas:

- **`en odom`** usa la hora de la foto. Sale 10.000 en cada línea: la respuesta correcta.
- **`con LATEST`** usa la última posición del robot, que es de después de la foto. Se equivoca
  por lo que avanzó el robot en ese rato: 1 cm (a veces sale medio, si lo último de `/odom`
  todavía no llega).
- **`desde el robot de ahora`** contesta la pregunta del principio: ¿a qué distancia tengo
  **ahora** lo que la cámara vio hace 100 ms? Baja 10 cm por segundo, porque el robot se acerca.

💡 Antes de esas líneas puede salir una que empieza con `NO_TREE`, `NO_DATA` o `TOO_OLD`. Es
normal: el nodo acaba de arrancar y todavía no tiene con qué contestar (sección 5).

💡 Cuando el robot pasa una caja, la cámara ve la siguiente, y `en odom` cambia a 20.000 m.

**Deja corriendo el robot.** Las secciones 2 y 3 lo usan.

## 2. Preguntar: `Frames` y `lookup`

Este es [`donde_caja.py`](../../examples/tutorial/donde_caja.py), completo:

<!-- tutorial_check: donde_caja.py -->
```python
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
```

Por partes:

- **`Frames(nodo)`** crea la biblioteca para tu nodo. Lee `/frames`, el árbol que publica
  `agmen run`. Se cierra sola con el nodo.
- **`source`** es el marco donde está medido tu dato. **`target`** es el marco donde lo quieres.
  Siempre se escriben con su nombre, para que no se confundan.
- **`at`** es el instante, en nanosegundos del reloj de Agmen. Lo normal es
  `s.envelope.t_data`: la hora que trae el mensaje.
- **`at=LATEST`** quiere decir "lo último que haya". `r.age` dice de hace cuántos segundos es.
- **`if not r`** pregunta si no se pudo contestar. `r.reason` es el motivo, y `r.text` dice qué hacer.
- **`r.apply(p)`** lleva un punto de `source` a `target`.

⚠ `at` es obligatorio. Si lo olvidas, es un error. Agmen no escoge por ti entre "la hora del
dato" y "lo último", porque la diferencia es justo la que viste arriba.

### La hora la pone quien mide

Todo esto funciona porque `vision.py` publica con la hora **de la foto**, y no con la hora en
que terminó de pensar:

<!-- tutorial_check: parte-vision -->
```python
caja.publish(Pose(position=Vector3(z=distancia)), t_data=hora)
```

Sin `t_data=`, Agmen pone la hora de ahora, y nadie puede saber que la foto es de antes. Si tu
nodo recibe un dato, lo procesa y publica un resultado, copia el `t_data` del dato:
`t_data=s.envelope.t_data`.

### Dos instantes

La tercera consulta mezcla dos horas: la cámara **en la foto** y el robot **ahora**.

<!-- tutorial_check: parte-instantes -->
```python
ahora = frames.lookup(source="camara_optical", source_time=foto,
                      target="robot", target_time=LATEST, fixed="odom")
```

`fixed` es un marco que no se movió entre las dos horas: aquí, `odom`, que está fijo en el piso.
Agmen lleva el punto de la cámara a `odom` con la hora de la foto, y de `odom` al robot con la
hora de ahora. Esto supone que la caja no se movió. Si se mueve (una persona, otro robot),
la cuenta no lo sabe.

### Solo escucha lo que hace falta

La primera vez que preguntas de `camara_optical` a `odom`, Agmen mira el camino. Lo único que se
mueve ahí es `robot`, que sale de `/odom`, así que el nodo empieza a escuchar **solo** `/odom`.
Por eso la **primera** pregunta contesta `NO_DATA`: apenas empieza a escuchar.

## 3. Puntos, vectores y poses

No todo se convierte igual. Hay tres funciones:

| Función | Para qué | Qué hace |
|---|---|---|
| `r.apply(p)` | **Puntos**: una caja, un obstáculo, los puntos de un láser | Gira y mueve |
| `r.apply_vector(v)` | **Velocidades, fuerzas, aceleraciones** | Solo gira |
| `r.apply_pose(pose)` | **Poses**: dónde está algo y hacia dónde mira | Gira y mueve, y también cambia la orientación |

⚠ Si le pasas una velocidad a `r.apply`, le suma la distancia entre los dos marcos. No hay
error: sale un número equivocado. Las velocidades van con `r.apply_vector`.

Guarda esto como `convertir.py`. Usa NumPy (`pip install numpy`) solo para el arreglo:

<!-- tutorial_check: convertir.py -->
```python
# convertir.py — puntos, vectores y poses de un marco a otro
import time

import numpy as np

from agmen import Node
from agmen.frames import LATEST, Frames
from agmen.msgs import Pose, Vector3

nodo = Node("convertir")
frames = Frames(nodo)
for _ in range(60):                     # espera a que llegue /frames, 3 s como mucho
    r = frames.lookup(source="camara_optical", target="robot", at=LATEST)
    if r:
        break
    time.sleep(0.05)

print(r.apply((0, 0, 1)))                         # un punto a 1 m de la cámara
print(r.apply(np.array([[0, 0, 1], [0, 0, 2]])))  # muchos puntos: un arreglo N×3
print(r.apply_vector((0, 0, 1)))                  # una velocidad de 1 m/s hacia el frente
print(r.apply_pose(Pose(position=Vector3(z=1))))  # una pose: también cambia el giro
nodo.close()
```

Con el robot corriendo, en **otra terminal**:

```bash
python convertir.py
```

<!-- tutorial_check: ver-convertir -->
```
(1.105, 0.0, 0.02)
[[1.105 0.    0.02 ]
 [2.105 0.    0.02 ]]
(1.0, 0.0, 0.0)
Pose(position=Vector3(x=1.105, y=0.0, z=0.02), orientation=Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5))
```

Para la cámara, el frente es `z`. Para el robot, el frente es `x`. El punto que está a 1 m de la
cámara queda a 1.105 m del centro del robot, porque la cámara va 10.5 cm adelante. La velocidad
cambia de eje, pero sigue midiendo 1.

`apply` devuelve lo mismo que recibe: una tupla da una tupla, un `Vector3` da un `Vector3`, una
lista da una lista, y un arreglo de NumPy da un arreglo (en `float64`).

## 4. Esperar: `@frames.on`

`lookup` **nunca espera**: contesta con lo que tiene. A veces tu dato llega antes que la posición
del robot de ese instante. Podrías preguntar una y otra vez, pero mientras tanto tu nodo no hace
nada más.

Para eso está `@frames.on`. Es como `@nodo.on`, pero guarda cada mensaje hasta que ya se puede
transformar, y entonces llama a tu función con el mensaje **y** con la respuesta.

Guarda esto como `caja_lenta.py`:

<!-- tutorial_check: caja_lenta.py -->
```python
# caja_lenta.py — una IA lenta y un control rápido en el mismo nodo
import time

from agmen import Node
from agmen.frames import Frames
from agmen.msgs import Pose

nodo = Node("caja_lenta")
frames = Frames(nodo)
ia = nodo.group("ia")                   # otro hilo (capítulo 12)
ciclos = 0


@frames.on(Pose, "/caja", target="odom", queue=1, group=ia)
def pensar(s, r):
    time.sleep(0.5)                     # una IA que tarda medio segundo
    print(f"la caja está en x = {r.apply(s.message.position).x:.3f} m de odom")


@nodo.every(0.02)
def control():                          # 50 veces por segundo
    global ciclos
    ciclos += 1


nodo.spin_for(4)
print(f"el control corrió {ciclos} veces en 4 s")
nodo.close()
```

Con el robot corriendo, en la otra terminal:

```bash
python caja_lenta.py
```

Salida real, recortada (la caja sale unas 8 veces). Si tu robot ya pasó la primera caja, en vez de
10.000 te sale 20.000 o 30.000:

<!-- tutorial_check: ver-caja_lenta -->
```
la caja está en x = 10.000 m de odom
la caja está en x = 10.000 m de odom
el control corrió 199 veces en 4 s
```

No tuviste que decir de qué marco viene `/caja`: lo dice `frame = "camara_optical"` en su
`[[topic]]` de `robot_consulta.toml`. Si el mensaje trae su propio `frame_id`, gana ese. Y el
instante es el `timestamp` del mensaje, si lo trae, o su `t_data`.

Tu función solo corre cuando sí hay respuesta: ahí `r` siempre es buena. Las opciones:

| Opción | Qué es | Si no la pones |
|---|---|---|
| `target` | A qué marco llevar el dato | Es obligatoria |
| `max_wait` | Cuántos segundos espera cada mensaje | `0.2` |
| `queue` | Cuántos mensajes guarda mientras espera | `8` |
| `group` | En qué hilo del nodo corre tu función ([capítulo 12](12-nodos-y-reloj.md)) | El principal |

💡 **Función lenta: ponle `group`.** Quita `, group=ia` y corre otra vez el programa: en nuestra
prueba el control bajó de 199 veces a 16, porque los dos se turnan en el mismo hilo.

💡 **Función lenta: ponle `queue=1`.** Con `queue=8` atendería mensajes cada vez más viejos,
porque llegan más rápido de lo que piensa. Con `queue=1` siempre toma el más reciente.
Al arrancar puede salir un aviso de `QUEUE_FULL` que dice "sube queue=": aquí no le hagas caso.

### Cuando de verdad hay que esperar: la IMU

`/caja` llega 100 ms tarde, y para entonces ya se sabe dónde estaba el robot. La IMU no: manda
100 mensajes por segundo, y `/odom` solo 20. Casi todos los datos de la IMU llegan **antes** que
el siguiente `/odom`.

[`imu_en_odom.py`](../../examples/tutorial/imu_en_odom.py) lleva la aceleración de la IMU a `odom`:

<!-- tutorial_check: imu_en_odom.py -->
```python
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
```

La IMU viene de MuJoCo, así que este nodo solo corre en simulación. **Detén el robot con Ctrl+C**
y arráncalo así:

```bash
agmen run examples/tutorial/robot_consulta.toml --sim
```

Salida real, solo las líneas de `imu_en_odom`:

<!-- tutorial_check: ver-imu -->
```
imu_en_odom │ aceleración en odom: z = 9.8 m/s² · entregados 160 de 197 · tirados {'QUEUE_FULL': 25, 'TOO_OLD': 9}
imu_en_odom │ aceleración en odom: z = 9.8 m/s² · entregados 360 de 397 · tirados {'QUEUE_FULL': 25, 'TOO_OLD': 9}
imu_en_odom │ aceleración en odom: z = 9.8 m/s² · entregados 560 de 597 · tirados {'QUEUE_FULL': 25, 'TOO_OLD': 9}
```

Mira los `tirados`. **Son del arranque**: la IMU ya mandaba, y todavía no llegaba `/frames` o `/odom`.
Después ya no suben. Cuántos salen depende de qué nodo arranca primero: si `/odom` llega antes que la
IMU, no se tira ninguno, y sale `tirados {}`. Los pocos que faltan para completar la cuenta están
guardados, esperando. Si se tira alguno, Agmen avisa una vez por motivo. Este es uno de esos avisos,
también real:

<!-- tutorial_check: ver-imu-aviso -->
```
imu_en_odom │ [imu_en_odom] ⚠ @frames.on('/imu', target='odom') tiró un mensaje. TOO_OLD: pediste t = 1.276 s y lo primero que tengo de /odom es de 1.357 s: empecé a escucharlo después. Al arrancar es normal perder los primeros. Los que sigan se cuentan sin repetirlo (frames.subscriptions())
```

💡 **Hay dos cuentas.** `frames.subscriptions()` cuenta lo que `@frames.on` alcanzó a tomar. Si tu
función es lenta, muchos mensajes ni llegan ahí: los reemplaza uno más nuevo antes. Esos están en
`nodo.subscriptions()`, en `replaced`. En una corrida de `caja_lenta.py`, `frames` contó 13 mensajes
recibidos, y el nodo, 86, con 72 reemplazados.

**¿Cuánto poner en `queue`?** Entre dos `/odom` pasan 50 ms, y en ese rato llegan 5 mensajes de
la IMU. Tienen que caber todos: con 8 sobra. Probamos con `queue=2`, y en cada corrida se
tiró entre un tercio y la mitad, de principio a fin, por `QUEUE_FULL`.

**¿Y en `max_wait`?** Más que el tiempo entre dos `/odom`. Probamos con `max_wait=0.02`
(20 ms, menos que los 50 ms), y también se tiró entre un tercio y la mitad, por `NOT_YET`.

⚠ En esta simulación, `/odom` sigue siendo de mentira: no sale de la física de MuJoCo. Sirve para
practicar, no para comparar las dos posiciones.

## 5. Cuando no se puede contestar

**Agmen no inventa una pose.** Si le falta un dato, la respuesta es falsa y dice por qué.

[`preguntas.py`](../../examples/tutorial/preguntas.py) hace a propósito varias preguntas que no
tienen respuesta. Primero córrelo **sin ningún robot**: detén el que tengas con Ctrl+C, y corre:

```bash
python examples/tutorial/preguntas.py
```

<!-- tutorial_check: ver-sin-robot -->
```
¿dónde está el robot?
  NO_TREE: nadie publica /frames: arranca con agmen run, o corre agmen frame publish robot.toml
```

(Arriba sale también un aviso de que no hay `agmen hub`. Es lo mismo: no hay robot).

Ahora arranca el robot, sin `--sim`:

```bash
agmen run examples/tutorial/robot_consulta.toml
```

Y en la **otra terminal**, corre otra vez `python examples/tutorial/preguntas.py`. Salida real:

<!-- tutorial_check: ver-preguntas -->
```
¿dónde está el robot?
  sí: x = 0.355 m
¿y la 'camra'?
  NO_DATA: 'camra' no está en /frames. ¿Quisiste decir 'camara'? Acabo de empezar a escuchar /tf, por si llega por ahí. Pregunta otra vez en un momento, o usa @frames.on, que espera
¿y visto desde 'world'?
  NO_PATH: 'robot' y 'world' no están en el mismo árbol: uno llega a la raíz 'map' y el otro a 'world'. Para unirlas, dile a robot.toml de dónde cuelga una: [[frame]] con name = "world", parent = "map" y topic = "/…" si se mueve, o xyz si no
¿y justo ahora?
  NOT_YET: odom → robot: pediste t = 1798574033.970 s y lo último de /odom es de 1798574033.921 s (llega a 20 Hz). Usa @frames.on, que espera lo justo
¿y hace 5 s?
  TOO_OLD: pediste t = 1798574028.970 s y lo primero que tengo de /odom es de 1798574032.921 s: empecé a escucharlo después
¿y hace 14 s?
  TOO_OLD: pediste hace 14.0 s y solo se guardan 10 s (de /odom)
¿y la cámara en el robot, hace 14 s?
  sí: x = 0.105 m
¿y la rueda izquierda?
  NO_DATA: nadie publica /ruedas/estado, de donde sale rueda_izq: arranca el nodo que lo publica
```

La cámara en el robot sí tiene respuesta, aunque sea de hace 14 s: está atornillada, y un marco
fijo vale para cualquier instante.

Qué hacer en cada caso:

| `r.reason` | Qué pasó | Qué hacer |
|---|---|---|
| `NO_TREE` | No ha llegado `/frames` | Al arrancar, espera un segundo. Si sigue, arranca con `agmen run` |
| `UNKNOWN_FRAME` | Ese marco no está en `robot.toml`, ni llega por `/tf` (sección 10) | Corrige el nombre: `agmen frame list` muestra los de `robot.toml`. Si es de `/tf`, revisa el nodo que lo publica |
| `NO_PATH` | Los dos marcos existen, pero nada los une | Une los dos árboles en `robot.toml`, o pregunta por otro marco |
| `NO_DATA` | No hay datos que sirvan. Por ejemplo: nadie publica el topic, apenas empiezas a escucharlo, o hubo un hueco de más de 1 s. Un nombre mal escrito también empieza así: a los 1.5 s ya dice `UNKNOWN_FRAME` | Lee `r.text`: dice cuál es |
| `NOT_YET` | Pides un instante más nuevo que el último dato | Usa `@frames.on`, o pregunta por la hora de tu dato y no por la de ahora |
| `TOO_OLD` | Pides algo de hace más de 10 s, o de antes de que tu nodo empezara a escuchar | Procesa más rápido. Al arrancar es normal |
| `OTHER_CLOCK` | El topic trae la hora de la simulación y tu nodo usa la real, o al revés | Arranca el nodo con `agmen run` (sección 9) |
| `QUEUE_FULL` | Solo en `@frames.on`: no cupieron los mensajes que esperaban | Sube `queue` |

Si llamas a `r.apply(...)` sin revisar `r`, y no había respuesta, Python lanza un `FrameError` con
ese mismo motivo y ese mismo texto. Nunca sale un número inventado.

## 6. Sin pose, el robot se detiene

¿Qué debe hacer un robot que no sabe dónde está? **Detenerse.** Lo peligroso es seguir con la
última posición, como si nada.

[`seguir.py`](../../examples/tutorial/seguir.py) lo hace, 20 veces por segundo:

<!-- tutorial_check: seguir.py -->
```python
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
```

⚠ **Con `LATEST`, `if not r` no basta.** Si `/odom` se cae, `LATEST` sigue contestando con lo
último que llegó. La respuesta es buena, pero cada vez más vieja. Por eso este nodo revisa las dos
cosas: que haya respuesta, y que `r.age` sea chica.

Compruébalo, con el robot de la sección 5 todavía corriendo. Abre el panel
(`http://127.0.0.1:8080/`), busca `odometria` en **Nodos** y detenlo con **■**. Espera unos 5
segundos y vuelve a iniciarlo con **▶**. En la terminal del robot sale esto (salida real, recortada):

<!-- tutorial_check: ver-seguir -->
```
agmen      │ panel web: stop 'odometria'
odometria  │ ■ detenido
seguir     │ me detengo: la última pose es vieja
agmen      │ panel web: start 'odometria'
seguir     │ [seguir] ⚠ quien publicaba /odom calló 5.2 s y ahora lo publica otro: vacié el historial de robot
donde_caja │ [donde_caja] ⚠ quien publicaba /odom calló 5.2 s y ahora lo publica otro: vacié el historial de robot
seguir     │ avanzo
```

El `/odom` nuevo empieza otra vez en x = 0. Agmen no une lo de antes con lo nuevo: vacía el
historial y lo dice. Si los uniera, durante un momento el robot saldría en un lugar donde nunca
estuvo.

💡 Este robot vuelve a avanzar solo en cuanto recupera su pose. Si en el tuyo eso puede lastimar a
alguien, haz que espere a que una persona le dé permiso.

⚠ **Esto no basta si se cae `seguir`.** Su última orden fue avanzar, y ya nadie manda el 0. Quien
mueve los motores tiene que frenar por su cuenta en cuanto dejan de llegar órdenes, como el
`motor` del [capítulo 2](02-tu-primer-nodo.md), que frena si pasa medio segundo sin ninguna.

## 7. Lo mismo en C++

En C++ es `<agmen/frames.hpp>`. Tiene las mismas reglas, los mismos motivos y los mismos textos.
Este es [`donde_caja.cpp`](../../examples/tutorial/donde_caja.cpp):

<!-- tutorial_check: donde_caja.cpp -->
```cpp
// donde_caja.cpp — ¿dónde está la caja que vio la cámara? En C++ (capítulo 22).
#include <cstdio>

#include <agmen/frames.hpp>

int main() {
    agmen::Node node("donde_caja_cpp");
    agmen::Frames frames(node);   // después del nodo, y antes de node.spin()
    int cuenta = 0;

    // Te entrega cada mensaje cuando ya se puede llevar a odom, en el instante de su foto.
    frames.on<agmen::msgs::Pose>("/caja", [&](const agmen::Sample<agmen::msgs::Pose>& s, const agmen::FrameResult& r) {
        if (cuenta++ % 20 != 0) return;   // llegan 20 por segundo: con una basta
        const auto ahora = frames.lookup({.source = "camara_optical", .source_time = s.envelope.t_data,
                                          .target = "robot", .target_time = agmen::LATEST, .fixed = "odom"});
        if (!ahora) {
            std::printf("%s: %s\n", std::string(ahora.reason).c_str(), ahora.text.c_str());
        } else {
            const auto caja = s.message.position;
            std::printf("en odom: x = %.3f m, desde el robot de ahora: x = %.3f m\n", r.apply(caja).x,
                        ahora.apply(caja).x);
        }
        std::fflush(stdout);
    }, {.target = "odom"});

    node.spin();
}
```

Haz un proyecto como el del [capítulo 2](02-tu-primer-nodo.md):

```
mi_robot/
├── agmen/            ← la carpeta de Agmen
├── CMakeLists.txt
└── donde_caja.cpp
```

`agmen::frames` es una biblioteca aparte. Un nodo que no pregunta por marcos no la lleva:

<!-- tutorial_check: CMakeLists.txt -->
```cmake
cmake_minimum_required(VERSION 3.20)
project(mi_robot LANGUAGES CXX)

add_subdirectory(agmen)          # la carpeta donde está Agmen

add_executable(donde_caja donde_caja.cpp)
target_link_libraries(donde_caja PRIVATE agmen::frames)
```

Compila desde `mi_robot/`:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
```

Y con el robot de la sección 5 corriendo en la otra terminal:

```bash
./build/donde_caja
```

(En Windows, con Visual Studio: `build\Release\donde_caja.exe`). Se detiene con Ctrl+C. Salida
real, recortada (si el robot ya pasó la primera caja, sale 20.000 o más):

<!-- tutorial_check: ver-cpp -->
```
en odom: x = 10.000 m, desde el robot de ahora: x = 8.705 m
en odom: x = 10.000 m, desde el robot de ahora: x = 8.605 m
en odom: x = 10.000 m, desde el robot de ahora: x = 8.505 m
```

Lo que cambia frente a Python:

- Las opciones van entre llaves, con su nombre y **en este orden**: `{.source, .source_time,
  .target, .target_time, .fixed, .at}` en `lookup`, y `{.target, .max_wait, .queue, .group}` en `on`.
- `max_wait` es una duración: `200ms`, no `0.2`. Para escribirla así hace falta
  `using namespace std::chrono_literals;`.
- `r.transform` es un `std::optional`: vacío si no hay respuesta.
- Si falta `.at`, `lookup` lanza `std::invalid_argument` al correr.
- Declara `Frames` **después** del nodo.
- No tiene `Frames.from_recording` (sección 8): eso se hace en Python.

## 8. Preguntarle a una grabación

Para armar un dataset no necesitas el robot. Las mismas preguntas se le pueden hacer a una
grabación ([capítulo 16](16-grabar-y-reproducir.md)).

Detén el robot con Ctrl+C. Arráncalo grabando, déjalo unos 10 segundos y detenlo otra vez con Ctrl+C:

```bash
agmen run examples/tutorial/robot_consulta.toml --record
```

La grabación queda en `examples/tutorial/grabaciones/`. Guarda esto como `caja_grabada.py`:

<!-- tutorial_check: caja_grabada.py -->
```python
# caja_grabada.py — las mismas preguntas, sobre una grabación
import sys

import agmen
from agmen.frames import Frames

rec = agmen.Recording(sys.argv[1])
frames = Frames.from_recording(rec)
xs, sin_pose = [], {}
for s in rec.messages("/caja"):
    r = frames.lookup(source="camara_optical", target="odom", at=s.envelope.t_data)
    if r:
        xs.append(r.apply(s.message.position).x)
    else:
        sin_pose[r.reason] = sin_pose.get(r.reason, 0) + 1
print(f"{len(xs)} mensajes con pose. Sin pose: {sin_pose}")
if xs:
    print(f"la caja está entre x = {min(xs):.3f} y {max(xs):.3f} m")
```

Córrelo con el nombre de tu grabación:

```bash
python caja_grabada.py examples/tutorial/grabaciones/agmen-FECHA_HORA.mcap
```

<!-- tutorial_check: ver-grabada -->
```
147 mensajes con pose. Sin pose: {'TOO_OLD': 2}
la caja está entre x = 10.000 y 10.000 m
```

Los que quedan sin pose son del principio: la grabación tiene esas fotos, pero su `/odom` empieza
un poco después. Puede que en la tuya no haya ninguno.

Aquí no hay límite de 10 segundos: usa todo lo grabado. Tampoco hay `@frames.on`, porque no hay
nada que esperar. Y si en la grabación el tiempo vuelve a empezar (reiniciaste la simulación
mientras grababas), Agmen no escoge por ti: da un error que dice qué tramos hay, y pide uno con
`Frames.from_recording(rec, segment=1)`.

**Si la grabación no está completa**, también te lo dice. Si le falta el final (se fue la luz, o
todavía se está grabando), avisa hasta qué hora se lee bien y contesta solo con eso. Si la parte
que necesita está dañada, no contesta con el resto: da un error que dice hasta dónde se lee bien.

## 9. Los límites

**Guarda 10 segundos**, contados desde lo último que llegó, y solo desde que tu nodo preguntó por
primera vez. Como mucho, 20 000 muestras por marco.

**Entre dos muestras, interpola.** La posición va en línea recta y el giro por el camino más
corto. Si `/odom` dice 0.190 y 50 ms después 0.195, a la mitad contesta 0.1925.

**Nunca extrapola.** No adivina dónde estará el robot después de la última muestra: contesta
`NOT_YET`.

**No rellena huecos.** Si `/odom` calló más de 1 segundo, lo de en medio contesta `NO_DATA`. El
robot pudo haber ido a cualquier lado.

**Un topic, un dueño.** Si dos nodos publican `/odom` a la vez, usa el primero que llegó, tira lo
del otro y avisa. Si reinicias un nodo, el nuevo toma el lugar cuando el anterior lleva callado
entre 1 y 3 segundos.

**Si un topic vuelve a empezar**, Agmen no mezcla lo nuevo con lo viejo de los demás. Contesta
`NO_DATA` hasta que cada topic del camino mande algo otra vez. Por eso, no publiques un marco una
sola vez: si no se mueve, decláralo fijo; si se mueve, repítelo aunque no cambie.

### Marcos lentos: `hold_ms`

Un localizador corrige `map → odom` más o menos una vez por segundo. Si preguntas por la hora de
una foto, casi siempre es más nueva que esa última corrección, y saldría `NOT_YET`. Con
`hold_ms`, dices cuánto tiempo sigue valiendo una muestra:

<!-- tutorial_check: hold-toml -->
```toml
[[frame]]
name = "odom"
parent = "map"
topic = "/correccion"
hold_ms = 1500        # cada corrección vale hasta 1.5 s después
```

Cuando se usa así, `r.held` es `True` y `r.age` dice qué tan vieja es. Es para marcos que cambian
despacio. **No se lo pongas a `/odom` para callar un error**: estarías usando una posición vieja.

### Cuánto cuesta

Medido en una computadora de 4 núcleos a 2.1 GHz con Linux, preguntando de `camara_optical` a
`odom` con el robot corriendo. La mitad de las preguntas tardó menos de esto:

| | Una pregunta |
|---|---|
| Python | 13 a 16 µs |
| C++ | 0.4 µs |

En la tuya cambia. Es tiempo de la pregunta, no de `r.apply`.

### Simulación y reproducción

**Simulación.** Los mismos nodos sirven sin cambiar nada: con `--sim`, `agmen run` les da a todos
el reloj de la simulación. Si la pones en pausa, `max_wait` y `r.age` se detienen con ella.
Probamos una pausa de 5 segundos: `imu_en_odom` no tiró ningún mensaje y `seguir` no se detuvo.

⚠ Un nodo que arrancas **a mano** usa el reloj real, y con el robot en `--sim` contesta
`OTHER_CLOCK`. Compruébalo: arranca el robot en simulación,

```bash
agmen run examples/tutorial/robot_consulta.toml --sim
```

y en la otra terminal corre `python examples/tutorial/preguntas.py`:

<!-- tutorial_check: ver-otro-reloj -->
```
¿dónde está el robot?
  OTHER_CLOCK: /odom llega con reloj de simulación y este nodo usa el real. Con agmen run, todos los nodos usan el mismo
```

(Arriba sale también un aviso que empieza con `[preguntas] ⚠ /odom llega con reloj de simulación`.
Dice lo mismo).

Lo más fácil es ponerlo en `robot.toml` como un `[[node]]`. Si lo quieres a mano, dale el reloj de
la simulación:

```bash
AGMEN_CLOCK=sim python examples/tutorial/preguntas.py
```

En Windows (PowerShell) son dos líneas: `$env:AGMEN_CLOCK = "sim"` y luego
`python examples/tutorial/preguntas.py`. La variable se queda puesta en esa terminal: ciérrala al
terminar.

**Reproducción.** Con `agmen run --play` también contestan igual. Detén el robot con Ctrl+C y
reproduce la grabación de la sección 8. Con `--skip` no arrancas los nodos que publican lo que ya
viene grabado:

```bash
agmen run examples/tutorial/robot_consulta.toml --play examples/tutorial/grabaciones/agmen-FECHA_HORA.mcap --skip odometria --skip vision --skip seguir
```

⚠ **La grabación también trae `/cmd`, y `--play` lo vuelve a publicar.** Si a tu robot le agregaste
un nodo que mueve motores, se movería con las órdenes de ayer, y Agmen no avisa. Ponle
`profile = "real"` en su `[[node]]` (así no arranca con `--play`) o quítalo con `--skip`.

### Varias computadoras: el aviso de relojes

Cada computadora pone su propia hora. Si la Raspberry Pi del robot va 30 ms adelantada, su `/odom`
dice "esto lo medí a las 12:00:00.030" cuando en tu laptop son las 12:00:00.000. Preguntas por un
instante, y te contesta con dónde estaba el robot en **otro**.

Agmen **no corrige** esa diferencia, y no sabe cuál de los dos relojes está bien. Pero **te avisa**
cuando pasa de 10 ms. En la consola de tu nodo sale esto (es una sola línea):

<!-- tutorial_check: ver-relojes -->
```
[pregunta] ⚠ /odom viene de robot, y su reloj va 30.0 ms adelantado respecto al de esta computadora (±0.2 ms): las poses que salen de /odom no son del instante que dicen. No se sabe cuál de los dos relojes está mal: revisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)
```

Léelo por partes:

- **`/odom viene de robot`**: qué topic, y de qué computadora (el `name` de su `[[machine]]`).
- **`30.0 ms adelantado (±0.2 ms)`**: cuánto difieren los relojes, y qué tan segura es la medida.
  La hace `agmen run` ([capítulo 18](18-un-robot-varias-computadoras.md), sección 12).
- **`las poses … no son del instante que dicen`**: Agmen contesta de todos modos, pero la pose y
  `r.age` pueden estar mal.

La consola no lo repite en cada consulta. Para saberlo en tu código, cada respuesta lo trae en
**`r.clock_warning`**: un texto, o `""` si no hay nada que decir. En C++ se llama igual:

<!-- tutorial_check: parte-relojes -->
```python
r = frames.lookup(source="robot", target="odom", at=LATEST)
if r and not r.clock_warning:
    print(f"estoy en x = {r.transform.translation.x:.3f} m, y nadie se ha quejado de los relojes")
```

Si el reloj de la otra computadora va adelantado, casi siempre sale primero este otro texto, y el de
arriba llega unos 30 segundos después (`10.77.0.2` es la IP de la otra computadora):

<!-- tutorial_check: ver-relojes-antes -->
```
[pregunta] ⚠ /odom llega 29.3 ms antes de la hora que trae, y nada se mide antes de que pase: las poses que salen de /odom no son del instante que dicen. Viene de 10.77.0.2: su reloj va adelantado, el de aquí va atrasado, o su nodo pone mal el t_data. Primero revisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)
```

Es que todavía no mide los relojes, pero ya notó algo imposible: un dato que llega antes de
haberse medido. Si el dato es de un nodo de **esta** computadora, no es el reloj: ese nodo pone mal
su `t_data`, y el texto lo dice.

Lo probamos con dos computadoras y la hora de una corrida a propósito. Con cualquiera de estas
diferencias sale el aviso. Pero mira qué contesta la consulta:

| El reloj del robot va | Preguntar por hace 0.1 s | Con `LATEST` |
|---|---|---|
| 30 ms adelantado | Una pose, corrida lo que el robot avanza en 30 ms | Una pose, con `r.age` 30 ms más chica |
| 2 s adelantado | Una pose equivocada, con `r.age` en 0 | `r.age` negativa: casi −2 s |
| 2 s atrasado | `NOT_YET`: el texto dice que los relojes no coinciden | `r.age` de más de 2 s |

Por eso `seguir.py` usa `abs(r.age)`: una edad negativa tampoco es de fiar.

Con el reloj de la otra computadora adelantado, al empezar también puede salir `TOO_OLD`, con el texto
`empecé a escucharlo después`. La causa de verdad la dice `r.clock_warning`.

**Qué hacer:**

1. **Pon en hora las dos computadoras.** En Linux o Raspberry Pi, con `chrony`; en Windows, con
   `w32tm /resync`. El capítulo 18 dice cómo. Cuando ya coinciden,
   `r.clock_warning` vuelve a `""` en menos de medio minuto.
2. **Pregunta donde nacen los datos.** Si el nodo que pregunta corre en la misma computadora que
   publica, no hay dos relojes que comparar.

Que **no** salga un aviso no prueba que los relojes estén bien. Con 10 ms o menos no dice nada. Si
el robot va atrasado, solo se sabe cuando `agmen run` ya midió. Y en simulación o reproducción no
aplica: todos usan el mismo reloj.

## 10. Marcos que no están en `robot.toml`: `/tf`

Hasta aquí, todos los marcos estaban escritos en `robot.toml`. Pero hay cosas que no conoces de
antemano. Por ejemplo, las **etiquetas**: cuadros impresos, como los AprilTag, que una cámara
reconoce y sabe a qué distancia están. ¿Cuáles va a ver tu robot? No lo sabes hasta que las ve.

Para eso está el topic `/tf`. El detector publica ahí un `FrameTransforms`: una lista de marcos,
cada uno con su nombre, su padre y su hora. Los demás nodos preguntan por ese nombre, **igual que
por cualquier otro**. No hay que declarar nada.

### El detector

Es de mentira, así que no necesitas cámara. La etiqueta 7 está en una pared, en x = 30 m:

<!-- tutorial_check: etiquetas.py -->
```python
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
```

Fíjate en los tres datos del marco:

- **`child_frame_id`** es el nombre nuevo. Es el que vas a usar en `lookup`.
- **`parent_frame_id`** es desde dónde se midió. Tiene que ser un marco de `robot.toml`, o uno de
  `/tf` que cuelgue de él. Si no, la respuesta es `NO_PATH`.
- **`timestamp`** es la hora de la **foto**. Lo hicimos mal a propósito, con `nodo.now()`, y la
  etiqueta salió en x = 30.010 en vez de 30.000: el centímetro que el robot avanzó en 100 ms.

### El que pregunta

<!-- tutorial_check: donde_etiqueta.py -->
```python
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
```

### Pruébalo

Son tres terminales. En la primera, detén lo que tengas corriendo y arranca el robot:

```bash
agmen run examples/tutorial/robot_consulta.toml
```

En la segunda, el que pregunta. Todavía no hay detector, y es a propósito:

```bash
python examples/tutorial/donde_etiqueta.py
```

Espera unos 4 segundos. En la tercera, arranca el detector:

```bash
python examples/tutorial/etiquetas.py
```

Déjalo unos 5 segundos y detén **solo el detector**, con Ctrl+C. Sigue mirando la segunda terminal
otros 12 segundos. Salida real; quitamos algunas de las líneas que se repiten:

<!-- tutorial_check: ver-etiqueta -->
```
[donde_etiqueta] 'etiqueta_7' no está en /frames. Desde ahora escucho también /tf, por si llega por ahí
NO_DATA: 'etiqueta_7' no está en /frames. Acabo de empezar a escuchar /tf, por si llega por ahí. Pregunta otra vez en un momento, o usa @frames.on, que espera
NO_DATA: 'etiqueta_7' no está en /frames. Acabo de empezar a escuchar /tf, por si llega por ahí. Pregunta otra vez en un momento, o usa @frames.on, que espera
UNKNOWN_FRAME: 'etiqueta_7' no está en /frames ni llega por /tf. Marcos: world, rueda_izq, rueda_der, camara, camara_optical, imu, map, odom y 1 más
NO_DATA: acabo de empezar a escuchar /odom, de donde sale robot, y todavía no llega nada. Pregunta otra vez en un momento, o usa @frames.on, que espera
etiqueta_7 en odom: x = 30.000 m, de hace 0.1 s
etiqueta_7 en odom: x = 30.000 m, de hace 0.1 s
etiqueta_7 en odom: x = 30.000 m, de hace 0.1 s
etiqueta_7 en odom: x = 30.000 m, de hace 1.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 2.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 3.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 4.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 5.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 6.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 7.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 8.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 9.0 s
etiqueta_7 en odom: x = 30.000 m, de hace 10.0 s
UNKNOWN_FRAME: 'etiqueta_7' no está en /frames, y hace más de 10 s que no llega por /tf: quien lo publica dejó de verlo, o se detuvo
```

Qué pasó, de arriba abajo:

1. `etiqueta_7` no está en `robot.toml`. Tu nodo empieza a escuchar `/tf`, y lo dice una vez.
2. Durante 1.5 segundos contesta `NO_DATA`: a lo mejor la etiqueta está por llegar. Después ya
   dice `UNKNOWN_FRAME`.
3. Llega la etiqueta. Cuelga de la cámara, y la cámara va en el robot, así que ahora también hace
   falta `/odom`. Tarda un momento en empezar a llegar.
4. Contesta. La etiqueta no se mueve: siempre x = 30.000.
5. Sin detector, `LATEST` sigue contestando la última vez que se vio, y `r.age` crece.
6. A los 10 segundos sin noticias, la etiqueta se olvida.

(Si `etiqueta_7` nunca aparece, quizá el robot lleva más de 5 minutos andando y ya la pasó. Vuelve
a arrancarlo).

### Lo que vas a notar

- **Un nombre mal escrito tarda en notarse.** Durante 1.5 s dice `NO_DATA`, y después
  `UNKNOWN_FRAME`. Pero si se parece a uno que ya existe, te lo sugiere desde antes: `¿Quisiste decir
  'etiqueta_7'?`.
- **Lo de `robot.toml` manda siempre.** Si por `/tf` llega un marco llamado `camara`, no se usa: vale
  el que declaraste, y sale un aviso. Ponle otro nombre.
- **Un marco, un dueño.** Si dos detectores publican `etiqueta_7`, vale el primero que llegó, y
  sale un aviso. Dales nombres distintos, como `etiqueta_7_frontal` y `etiqueta_7_trasera`.
- **A los 10 s de no llegar, se olvida.** Si vuelve a llegar, vuelve a existir. Para una etiqueta que
  se mueve, 10 s es mucho: revisa `r.age` antes de usarla.
- **Vale el `timestamp` de cada marco**, no la hora a la que llegó el mensaje. Si lo dejas en 0, se
  usa la hora del mensaje, con un aviso. Si es de más de 1 s después de la hora a la que se mandó,
  ese dato se tira, con otro aviso.
- **Tu primera imagen puede tirarse.** Con `@frames.on`, si llega un mensaje medido desde una
  etiqueta que nadie ha anunciado, se tira con `UNKNOWN_FRAME`. Durante el
  primer segundo y medio de escuchar `/tf` sí la espera, pero solo lo que diga `max_wait`. Si esperara
  siempre, un nombre mal escrito tardaría en notarse.
  Si tu detector publica las dos cosas, que mande primero el marco. Aun así, los primeros mensajes
  se pueden perder; los que siguen ya pasan.
- **`agmen frame list` y `agmen frame echo` solo conocen los marcos de `robot.toml`.** Para ver lo que
  llega por `/tf`: `agmen topic echo /tf`.

¿Y por qué no mandar todo por `/tf`? Porque quien escucha `/tf` recibe **todos** los marcos que van
ahí, aunque pregunte por uno. Y `agmen run` no puede revisar un nombre que no conoce. Si sabes que
un marco va a existir, decláralo con `[[frame]]`.

En una grabación hecha con `--record` también quedan los marcos de `/tf`, y
`Frames.from_recording` los contesta igual.

### En C++

Es la misma pregunta. En el `donde_caja.cpp` de la sección 7, quita `int cuenta = 0;` y todo el
`frames.on(…)`, y pon esto en su lugar:

<!-- tutorial_check: parte-etiqueta-pregunta -->
```cpp
    node.every(std::chrono::seconds(1), [&] {
        const auto r = frames.lookup({.source = "etiqueta_7", .target = "odom", .at = agmen::LATEST});
        if (r) {
            std::printf("etiqueta_7 en odom: x = %.3f m, de hace %.1f s\n", r.transform->translation.x, r.age);
        } else {
            std::printf("%s: %s\n", std::string(r.reason).c_str(), r.text.c_str());
        }
        std::fflush(stdout);
    });
```

Y si tu detector es el que está en C++, publica así. `hora` es la de la foto, en nanosegundos, y
`distancia` va en metros:

<!-- tutorial_check: parte-etiqueta-publica -->
```cpp
    auto tf = node.publisher<agmen::msgs::FrameTransforms>("/tf");   // una sola vez, al principio

    const auto publica = [&](std::int64_t hora, double distancia) {
        agmen::msgs::FrameTransform marco;
        marco.timestamp = hora;
        marco.parent_frame_id = "camara_optical";
        marco.child_frame_id = "etiqueta_7";
        marco.translation.z = distancia;
        agmen::msgs::FrameTransforms mensaje;
        mensaje.transforms.push_back(marco);
        tf.publish(mensaje);
    };
```

## 11. En el navegador

Las mismas cuentas existen en JavaScript, en `frames.js`. El panel ya lo sirve en
`http://127.0.0.1:8080/frames.js`, pero **todavía no lo usa**: no vas a ver nada nuevo en él. Si
haces tu propia página, el principio del archivo explica cómo usarlo. Ahí se pregunta `if (r.ok)`,
y las horas van en `BigInt`.

## 12. Si vienes de ROS 2

| tf2 | Agmen |
|---|---|
| `Buffer` + `TransformListener` | `Frames(nodo)` |
| `lookup_transform(target, source, time)` | `frames.lookup(source=…, target=…, at=…)`: con nombres, sin orden que recordar |
| Tiempo cero (`Time()`): lo último | `at=LATEST`, y `r.age` dice de cuándo es |
| `lookup_transform_full` (dos tiempos y un marco fijo) | `source_time=`, `target_time=` y `fixed=` |
| `tf2_ros::MessageFilter` | `@frames.on` |
| Excepciones (`LookupException`, `ExtrapolationException`…) | Una respuesta falsa, con `r.reason` y `r.text` |
| `StaticTransformBroadcaster` y `/tf_static` | `[[frame]]` fijo en `robot.toml`, o el modelo |
| `TransformBroadcaster` y `/tf` | Si conoces el marco: tu nodo publica `Odometry`, `Pose` o `Transform` en su propio topic, y `[[frame]] topic` dice cuál. Si no lo conoces de antemano: `FrameTransforms` en `/tf` |
| `tf2_echo odom robot` | `agmen frame echo robot odom`: ⚠ el orden es al revés |
| `view_frames` | `agmen frame list` |

En qué se parecen: los dos guardan 10 s (en tf2 se puede cambiar; en Agmen, todavía no), los
dos interpolan, ninguno extrapola, y en los dos cada marco tiene un solo padre.

En qué es distinto:

- En tf2, las transformaciones que se mueven van juntas en `/tf`, y quien escucha las recibe
  todas. En Agmen cada marco declarado sale de su topic, y tu nodo escucha solo los de su camino.
  El `/tf` de Agmen es para los demás, y ahí sí se reciben todos.
- En Agmen los marcos que conoces se declaran antes, y `agmen run` revisa el árbol al arrancar.
- En Agmen un marco de `/tf` se olvida a los 10 s de no llegar, y no puede llamarse como uno de
  `robot.toml`.
- `lookup` de Agmen no tiene `timeout`: nunca espera. Para esperar está `@frames.on`.

Lo que tf2 tiene y Agmen todavía no: escoger cuánto historial guardar. Y si necesitas conectar los dos, todavía no hay un puente con ROS 2.

## Lo que aprendiste

- Un dato vale en el instante en que se midió. Publica con `t_data` y pregunta con esa hora.
- `lookup` contesta ya. `@frames.on` espera lo justo, sin frenar a tu nodo.
- Puntos con `apply`, velocidades con `apply_vector`, poses con `apply_pose`.
- Si no se sabe, Agmen dice por qué. No inventa una pose.
- Sin pose, o con una vieja, el robot se detiene. Con `LATEST`, revisa `r.age`.
- Un marco que no conoces de antemano va por `/tf`, con la hora a la que se midió.
- Si `r.clock_warning` dice algo, los relojes no coinciden: pon en hora las dos computadoras.
- Quien mueve los motores tiene que frenar por su cuenta en cuanto dejan de llegar órdenes.

El diseño y sus porqués están en el [RFC 0013](../rfc/0013-mensajes-estandar-y-marcos.md), §3.8, §5.4 y §5.5.
