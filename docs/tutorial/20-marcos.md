# Capítulo 20 — Marcos de referencia: dónde está cada cosa de tu robot

*Disponible desde Agmen 0.15.0 (en desarrollo) · ⏱ 40 minutos*

Tu robot tiene una cámara. La cámara ve una caja a 30 centímetros. ¿30
centímetros de qué? ¿De la propia cámara, del centro del robot, o de un punto
fijo en el piso del cuarto?

Cada una de esas respuestas es un **marco de referencia**, o **marco**: un punto
de vista con nombre. Este capítulo muestra cómo se declaran los marcos de tu
robot, cómo ver el árbol que forman, y cómo se ve en Foxglove.

Hay tres ideas que te ahorran errores:

1. **Cada marco dice respecto a quién está.** Eso es su *padre*. La cámara está en
   `robot`, `robot` está en `odom`, y `odom` está en `map`. Juntos forman un **árbol**.
2. **Lo que no se mueve se escribe una vez.** Lo que sí se mueve dice de dónde llega
   su posición: de un topic, o del estado de una articulación.
3. **Si no se sabe, Agmen lo dice.** Un marco sin datos responde `NO_DATA`. No
   inventa un cero.

Vamos a usar el robot del tutorial: `examples/tutorial/robot_marcos.toml`. Es el
robot del capítulo 17, en MuJoCo, con sus marcos. Todos los comandos se corren
desde la raíz del repositorio. Para el modelo hace falta MuJoCo: `pip install "agmen[sim]"`.

## 1. El árbol del robot

Abre `robot_marcos.toml`. Tiene cuatro cosas nuevas: `[robot] model`, tres
`[[frame]]`, los `[[topic]]` con `frame` y un `[[joints]]`. Antes de leerlas, mira
el árbol que Agmen arma con todo eso, sin correr nada:

```bash
agmen frame list examples/tutorial/robot_marcos.toml
```

Salida real:

<!-- tutorial_check: salida-list -->
```
⚠ examples/sim/robot.xml:72: el marco 'rueda_loca' del modelo queda fuera de /frames: la articulación 'rueda_loca' es de bola, y un marco se mueve sobre un solo eje. Escribe en robot.toml un [[frame]] con name = "rueda_loca", parent = "robot" y lo que lo mueve: topic, o joint, joint_type y axis (o, si no se mueve, xyz, rpy_deg y override = true)
# robot 'robot del tutorial (marcos)' · perfil real · 9 marcos, 2 articulaciones · versión 1878332689096708 · de examples/tutorial/robot_marcos.toml, no de /frames
marco                       clase         de dónde sale su pose
──────────────────────────  ────────────  ────────────────────────────────────────────────────────────────────────────
world                       raíz
map                         raíz
└─ odom                     fijo          en el mismo lugar que su padre
   └─ robot                 topic         /odom
      ├─ rueda_izq          articulación  rueda_izq, gira sobre (0, 1, 0) · /ruedas/estado[0] · xyz (0.04, 0.09, 0) m
      ├─ rueda_der          articulación  rueda_der, gira sobre (0, 1, 0) · /ruedas/estado[1] · xyz (0.04, -0.09, 0) m
      ├─ camara             fijo          xyz (0.105, 0, 0.02) m
      │  └─ camara_optical  fijo          giro (-90, 0, -90)°
      └─ imu                fijo          en el mismo lugar que su padre

articulaciones  cuántas  estado          comando  nombres, en orden
──────────────  ───────  ──────────────  ───────  ────────────────────
ruedas          2        /ruedas/estado  —        rueda_izq, rueda_der

topic  sus datos están medidos en
─────  ──────────────────────────
/imu   imu
```

Cómo se lee:

- **marco**: el nombre. Las rayas `├─` y `└─` muestran quién cuelga de quién.
- **clase**: `raíz` (no cuelga de nadie), `fijo` (su posición está escrita),
  `topic` (su pose llega en un mensaje) o `articulación` (su posición sale del
  estado de una articulación).
- **de dónde sale su pose**: la respuesta a "¿y cómo sé dónde está?".

Los marcos `world`, `camara`, `imu` y las ruedas no los escribimos a mano: vienen
del modelo de MuJoCo (sección 5). `world` es el piso de MuJoCo. Es otra raíz, y no
hay que hacer nada con él.

La línea `⚠` de arriba es un **aviso**, no un error: el robot arranca. La rueda loca
no tiene marco, y en la sección 6 vemos por qué y cómo arreglarlo.

💡 Para ver el árbol no hace falta ningún nodo: `agmen frame list` y
`agmen frame publish` también leen un `robot.toml` sin `[[node]]`. `agmen run` sí
pide al menos uno.

## 2. Un marco fijo

Un marco fijo tiene su posición escrita. Un láser atornillado al robot, por
ejemplo, es fijo:

<!-- tutorial_check: frame-lidar -->
```toml
[[frame]]
name = "lidar"
parent = "robot"               # respecto a qué está
xyz = [0.0, 0.0, 0.1]          # metros: 10 cm arriba del centro del robot
rpy_deg = [0, 0, 90]           # grados: girado 90° sobre el eje z
```

Este bloque es un ejemplo: **no lo pongas en `robot_marcos.toml`**. Si quieres
probarlo, copia el archivo a `examples/tutorial/mi_robot.toml` (las rutas del
modelo son relativas al archivo, así que la copia funciona igual) y agrégalo ahí.
Corre `agmen frame list examples/tutorial/mi_robot.toml` y verás la línea nueva:

<!-- tutorial_check: salida-lidar -->
```
      └─ lidar              fijo          xyz (0, 0, 0.1) m · giro (0, 0, 90)°
```

El giro se puede escribir de tres formas. Usa solo una:

- `rpy_deg = [alabeo, cabeceo, guiñada]`, en grados (lo más fácil de leer).
- `quat = [x, y, z, w]`, un cuaternión.
- `optical = true`, para el marco óptico de una cámara: z al frente, x a la
  derecha, y hacia abajo. El modelo del robot ya trae el suyo (`camara_optical`, sección 5).

⚠ Un nombre de marco va una sola vez. Si lo escribes otra vez, o si el modelo ya
lo tiene (como `camara`), Agmen lo dice (sección 6.4).

## 3. Un marco que se mueve: `topic`

El robot se mueve por el piso. Su pose, es decir, dónde está respecto a `odom`,
llega en un mensaje. Eso se escribe con `topic`:

```toml
[[frame]]
name = "robot"
parent = "odom"
topic = "/odom"                # su pose llega en un mensaje Odometry por /odom
```

Esa línea ya está en `robot_marcos.toml`. Pero el mensaje lo tiene que publicar un
nodo, y el robot del tutorial todavía no tiene uno. Si pides la pose ahora
(con el árbol publicado: `agmen run`, o `agmen frame publish` de la sección 7), Agmen
responde:

```bash
agmen frame echo robot odom
```

<!-- tutorial_check: salida-echo-no_data -->
```
# robot visto desde odom · robot → odom · escucho /odom · Ctrl+C para salir
# giro: alabeo, cabeceo y guiñada (como rpy_deg)
NO_DATA: nadie publica /odom, de donde sale robot
```

`NO_DATA` no es un fallo del programa: es la respuesta correcta. Nadie dijo dónde
está el robot, y Agmen no lo adivina.

Vamos a darle un `/odom`. El nodo ya viene en el repositorio:
[`examples/tutorial/odometria.py`](../../examples/tutorial/odometria.py). Es un `/odom`
de mentira: el robot avanza 0,1 m/s hacia el frente. Un robot de verdad lo calcula con
sus ruedas o con un sensor de localización. Esto es lo que hace:

<!-- tutorial_check: odometria.py -->
```python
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
```

Agrega el nodo y su topic al final de `robot_marcos.toml`:

<!-- tutorial_check: nodo-odometria -->
```toml
[[node]]
name = "odometria"
cmd = "python odometria.py"

[[topic]]
name = "/odom"
type = "Odometry"
```

Ahora corre el robot en simulación:

```bash
agmen run examples/tutorial/robot_marcos.toml --sim
```

Salida real, recortada (el panel y el puerto pueden ser otros si ya usas el 8080):

<!-- tutorial_check: salida-run -->
```
agmen     │ Agmen 0.14.0 · robot 'robot del tutorial (marcos)' · 3 nodos · agmen hub en 127.0.0.1:7390
agmen     │ perfil sim · reloj de simulación (×1)
agmen     │ articulaciones 'ruedas': 2 (rueda_izq, rueda_der) · estado /ruedas/estado
agmen     │ marcos: 9 (raíces world, map) · 1 por topic (/odom) · 2 por articulación · 4 fijos
agmen     │ ⚠ examples/sim/robot.xml:72: el marco 'rueda_loca' del modelo queda fuera de /frames: la articulación 'rueda_loca' es de bola, y un marco se mueve sobre un solo eje. Escribe en robot.toml un [[frame]] con name = "rueda_loca", parent = "robot" y lo que lo mueve: topic, o joint, joint_type y axis (o, si no se mueve, xyz, rpy_deg y override = true)
agmen     │ panel web: http://127.0.0.1:8080/
agmen     │ Foxglove (solo ver): conéctate a ws://127.0.0.1:8080/ws
hub       │ ▶ iniciado (pid 17405)
mundo     │ ▶ iniciado (pid 17407)
odometria │ ▶ iniciado (pid 17409)
agmen     │ todo arrancado. Ctrl+C para detener todo.
hub       │ [hub] ▶ 'odometria' publica /odom (Odometry)
hub       │ [hub] ▶ 'agmen run' publica /frames (FrameTree)
```

💡 Si tu computadora no tiene pantalla, el mundo dice `sin cámara` y sigue
corriendo. Este capítulo no usa la cámara.

Deja corriendo el robot. En **otra terminal**, pregunta otra vez dónde está:

```bash
agmen frame echo robot odom --max-hz 1
```

<!-- tutorial_check: salida-echo -->
```
# robot visto desde odom · robot → odom · escucho /odom · Ctrl+C para salir
# giro: alabeo, cabeceo y guiñada (como rpy_deg)
xyz (   0.5950,    0.0000,    0.0000) m · giro (   0.00,    0.00,    0.00)° · edad 0.000 s (/odom)
xyz (   0.6950,    0.0000,    0.0000) m · giro (   0.00,    0.00,    0.00)° · edad 0.000 s (/odom)
xyz (   0.7950,    0.0000,    0.0000) m · giro (   0.00,    0.00,    0.00)° · edad 0.000 s (/odom)
```

`echo` lee `ORIGEN DESTINO`: la pose de `ORIGEN` vista desde `DESTINO`. Aquí, el
robot visto desde `odom`. Sale una línea por cada cambio, como mucho `--max-hz`
por segundo. Sale con Ctrl+C.

Ahora pide algo que tiene que pasar por varios marcos. La cámara vista desde `odom`:

```bash
agmen frame echo camara_optical odom --max-hz 1
```

<!-- tutorial_check: salida-echo-camara -->
```
# camara_optical visto desde odom · camara_optical → camara → robot → odom · escucho /odom · Ctrl+C para salir
# giro: alabeo, cabeceo y guiñada (como rpy_deg)
xyz (   1.1000,    0.0000,    0.0200) m · giro ( -90.00,    0.00,  -90.00)° · edad 0.010 s (/odom)
```

La línea `camara_optical → camara → robot → odom` dice el camino. Agmen compone
las transformaciones en ese orden. La parte de `camara` hacia `robot` es fija: sale
del modelo. Solo `robot → odom` depende de `/odom`.

⚠ Sin datos, `echo` dice `NO_DATA` y se queda esperando hasta Ctrl+C: el nodo puede
arrancar después. Con `--count N`, que es para scripts, sale después de N líneas. Y si
pasan 10 segundos seguidos sin una sola pose, sale con el código 1 y dice por qué:

```bash
agmen frame echo robot odom --count 3
```

<!-- tutorial_check: salida-echo-count -->
```
# robot visto desde odom · robot → odom · escucho /odom · Ctrl+C para salir
# giro: alabeo, cabeceo y guiñada (como rpy_deg)
NO_DATA: nadie publica /odom, de donde sale robot
NO_DATA: en 10 s no salió ninguna pose (llevo 0 de 3): de /odom no ha llegado nada que sirva, y de ahí sale robot. Sin --count, espero hasta Ctrl+C
```

## 4. Un marco que se mueve con una articulación

Las ruedas giran. El modelo dice cómo: `rueda_izq` gira sobre el eje `(0, 1, 0)`.
Por eso `rueda_izq` ya es un marco de la clase `articulación`, sin que lo escribas.

Lo que falta es saber en qué orden llega el estado de las dos ruedas. Eso lo dice
`[[joints]]`, el mismo bloque del capítulo 19:

```toml
[[joints]]
name = "ruedas"
state = "/ruedas/estado"
names = ["rueda_izq", "rueda_der"]
```

Si quitas ese bloque, `agmen frame list` avisa. Salida real de esa versión:

<!-- tutorial_check: salida-sin-joints -->
```
⚠ estas articulaciones del modelo no están en ningún [[joints]] del perfil 'real': rueda_izq, rueda_der. Nadie va a saber dónde están los marcos que mueven (rueda_izq, rueda_der) ni lo que cuelga de ellos. Agrégalas a names de un [[joints]] con state, el topic de su JointState
```

Falta la otra mitad: **alguien tiene que publicar `/ruedas/estado`**. En este robot no lo hace
nadie: `mundo.py` publica `/imu` y `/camara`, no el estado de las ruedas. Por eso, con el robot
corriendo, `robot` sí tiene pose y las ruedas no:

```bash
agmen frame echo rueda_izq odom
```

<!-- tutorial_check: salida-echo-rueda -->
```
# rueda_izq visto desde odom · rueda_izq → robot → odom · escucho /ruedas/estado, /odom · Ctrl+C para salir
# giro: alabeo, cabeceo y guiñada (como rpy_deg)
NO_DATA: nadie publica /ruedas/estado, de donde sale rueda_izq
```

Es lo mismo que pasaba con `/odom`: Agmen no inventa que la rueda está en cero. En tu robot, ese
topic lo publica el driver de los motores, con un `JointState[2]` (capítulo 19).

En la mayoría de los robots no escribes `joint` dentro de un `[[frame]]`: el modelo ya
dice qué articulación mueve cada marco. Lo verás en la sección 6.3, cuando el
modelo no alcance.

`joint_type` dice si la articulación **gira** (`"revolute"`, lo normal) o se
**desliza** en línea recta (`"prismatic"`). En el modelo, el tipo sale solo.

## 5. El modelo: `[robot] model`

Un robot que ya tiene modelo no debe escribir su árbol dos veces. Si lo escribe dos
veces, las dos copias se separan tarde o temprano. Por eso `robot_marcos.toml` solo dice:

```toml
[robot]
model = "../sim/robot.xml"
```

Cada vez que arranca, `agmen run` lee el modelo y saca:

- **los cuerpos**: cada uno es un marco. Aquí, `robot`, `rueda_izq`, `rueda_der`
  y `rueda_loca`.
- **dónde está cada articulación**, su eje y su tipo.
- **las cámaras y los sensores**. Aquí, `camara`, `camara_optical` (su marco óptico)
  e `imu`.

En `robot_marcos.toml` queda solo lo que el modelo no sabe: los marcos `map` y `odom`,
qué topic mueve al `robot`, y en qué marco se mide cada topic.

Hay dos tipos de modelo:

- **URDF** (XML de ROS): se lee con la biblioteca estándar de Python. No pide nada.
- **MJCF** (XML de MuJoCo): hace falta el paquete `mujoco`. Si falta, el error dice cómo
  instalarlo. Salida real, con el Python que no tiene MuJoCo:

  <!-- tutorial_check: salida-sin-mujoco -->
  ```
  error en examples/tutorial/robot_marcos.toml:12: [robot] model: examples/sim/robot.xml: es un modelo de MuJoCo, y para leerlo hace falta el paquete mujoco. Instálalo aquí: pip install "agmen[sim]" (o usa un URDF, que no pide nada)
  ```

Esto vale también para la computadora del robot real, aunque ahí no corra ninguna
simulación, porque `agmen run` lee el modelo al arrancar.

Y si la ruta del modelo está mal, el error lo dice con la línea:

<!-- tutorial_check: salida-no_existe -->
```
error en examples/tutorial/mi_robot.toml:12: [robot] model: examples/tutorial/no_existe.xml: el archivo del modelo no existe. Revisa la ruta
```

## 6. Si algo no cabe en "un eje por marco"

Un marco es una parte fija más **un** giro o **un** deslizamiento. Hay cuerpos que
no caben en eso. Agmen no lo adivina: avisa, o da error si tu `robot.toml` lo
nombra. Estos son los casos que más aparecen.

### 6.1 La rueda loca es de bola

La rueda loca gira sobre tres ejes a la vez. Por eso `rueda_loca` queda fuera de
`/frames` (el aviso de la sección 1). Hay dos formas de arreglarlo.

**a) Si un nodo sabe dónde está la rueda**, dale `topic`. Por ejemplo, un nodo que
publique su pose en `/rueda_loca`:

<!-- tutorial_check: frame-loca-topic -->
```toml
[[frame]]
name = "rueda_loca"
parent = "robot"
topic = "/rueda_loca"
```

Con `topic`, el aviso desaparece. Salida real de `agmen frame list`, la línea de la rueda loca:

<!-- tutorial_check: salida-loca-topic -->
```
      └─ rueda_loca         topic         /rueda_loca
```

**b) Si de verdad no se mueve** (la dejas fija a propósito), escribe dónde está,
cómo está girada y `override = true`:

<!-- tutorial_check: frame-loca-fija -->
```toml
[[frame]]
name = "rueda_loca"
parent = "robot"
xyz = [-0.07, 0.0, -0.01975]   # donde está, respecto al centro del robot
rpy_deg = [0, 0, 0]            # sin girar
override = true                # "sí, sé que el modelo dice otra cosa"
```

Con las tres líneas dijiste todo a propósito, y el aviso desaparece. Salida real de
`agmen frame list`:

<!-- tutorial_check: salida-loca-fija -->
```
      └─ rueda_loca         fijo          xyz (-0.07, 0, -0.02) m
```

Si te falta una (por ejemplo, `rpy_deg`), Agmen también la deja fija, pero avisa cada vez
que arranca: si la rueda sí se mueve, nadie se entera. Salida real:

<!-- tutorial_check: salida-loca-incompleta -->
```
⚠ mi_robot.toml:52: el marco 'rueda_loca' ya no se mueve con la articulación de bola 'rueda_loca', y en el modelo del robot (examples/sim/robot.xml:72) sí: queda fijo en 'robot'. Si se mueve, ni 'rueda_loca' ni lo que cuelga de él se enteran. Para que se entere, ponle topic; si de verdad no se mueve, escribe xyz, rpy_deg y override = true
```

Si nombras la rueda loca **sin** `topic` ni `override`, es un error, y `agmen run` no arranca:

<!-- tutorial_check: salida-loca-error -->
```
error en examples/tutorial/mi_robot.toml:52: el marco 'rueda_loca' está en el modelo del robot, donde no cabe en "una parte fija y un eje" (examples/sim/robot.xml:72), y este [[frame]] no dice qué lo mueve: quedaría fijo en 'robot'. Agrega topic = "/…", por donde llega su pose (Odometry, Pose o Transform), o joint. Si de verdad no se mueve, agrega xyz, rpy_deg y override = true
```

### 6.2 Un cuerpo libre: el robot entero

El `robot` del modelo es un cuerpo libre: puede ir a cualquier lado. Si
`robot_marcos.toml` no tuviera el `[[frame]]` de `robot`, Agmen lo dejaría como
otra raíz, con un aviso. Salida real de esa versión:

<!-- tutorial_check: salida-libre -->
```
⚠ del modelo, 'robot' se mueve libre, y ningún [[frame]] dice con qué topic: queda como otra raíz, sin camino hasta 'world'. Para decirlo: [[frame]] con name = "robot", parent (ej. "world") y topic (ej. "/odom")
```

Un cuerpo libre necesita `topic`, porque nada más sabe dónde está. Si escribes
su `[[frame]]` y le falta `topic`, es un error, y `agmen run` no arranca. Si quieres que
quede en un lugar fijo, es otro caso: escribe `xyz`, `rpy_deg` y `override = true`.

### 6.3 Dos articulaciones en el mismo cuerpo

Cuando un cuerpo tiene dos articulaciones que no caben en un solo marco, Agmen
te da los `[[frame]]` exactos para copiar. Para ver ese caso probamos una copia del
modelo a la que le agregamos una segunda articulación (`rueda_izq_2`, con eje `(1, 0, 0)`)
al cuerpo de `rueda_izq`. Esa copia no viene en el repositorio: es solo para este
ejemplo. Con un `[[frame]] rueda_izq` escrito a mano en `mi_robot.toml`, `agmen frame list`
dice:

<!-- tutorial_check: salida-dos-ejes -->
```
⚠ mi_robot.toml:52: el marco 'rueda_izq' ya no se mueve con 'rueda_izq_2', y en el modelo del robot (examples/sim/dos_ejes.xml:57) sí: solo se mueve con 'rueda_izq'. Si se mueve, ni 'rueda_izq' ni lo que cuelga de él se enteran. Sus [[frame]] exactos, abajo
```

Y al final de la salida, las tablas:

<!-- tutorial_check: salida-dos-ejes-tablas -->
```
Los [[frame]] exactos para lo que no cabe en "un eje por marco". Cópialos a examples/tutorial/mi_robot.toml, y pon sus articulaciones en [[joints]]:

# 'rueda_izq', en vez del que tienes (mi_robot.toml:52)
  [[frame]]
  name = "rueda_izq_eje"
  parent = "robot"
  xyz = [0.04, 0.09, 0]
  joint = "rueda_izq"
  joint_type = "revolute"
  axis = [0, 1, 0]

  [[frame]]
  name = "rueda_izq_eje2"
  parent = "rueda_izq_eje"
  xyz = [0, 0, 0.02]
  joint = "rueda_izq_2"
  joint_type = "revolute"
  axis = [1, 0, 0]

  [[frame]]
  name = "rueda_izq"
  parent = "rueda_izq_eje2"
  xyz = [0, 0, -0.02]
  quat = [0, 0, 0, 1]
  override = true
```

La regla es la misma: copia esos bloques a tu `robot.toml`, borra el `[[frame]]` que
escribiste a mano, y pon las articulaciones nuevas en un `[[joints]]` para que
su estado llegue. El último bloque es el marco de la rueda: lleva `override = true`
porque reemplaza al que trae el modelo.

### 6.4 Un marco que contradice al modelo

El modelo dice que la cámara está en `x = 0.105`. Si escribes otra posición para
`camara` sin decir nada más, Agmen se niega:

<!-- tutorial_check: salida-camara-error -->
```
error en examples/tutorial/mi_robot.toml:52: el marco 'camara' ya viene del modelo del robot (examples/sim/robot.xml:49), donde cuelga de 'robot': un marco, un padre. Quita este [[frame]] y vale el del modelo; o agrégale override = true, y este reemplaza al del modelo
```

Si de verdad la moviste (por ejemplo, la pusiste 20 cm adelante en vez de 10.5 cm),
escribe `override = true`. Tu valor gana, y lo que no escribiste se toma del modelo:

<!-- tutorial_check: frame-camara -->
```toml
[[frame]]
name = "camara"
parent = "robot"
xyz = [0.2, 0.0, 0.02]         # 20 cm, no 10.5 cm
override = true
```

Con `override`, `frame list` muestra la cámara en el nuevo lugar (salida real, solo
las líneas de la cámara; el giro de la cámara se toma del modelo, porque no lo escribiste):

<!-- tutorial_check: salida-camara -->
```
      └─ camara             fijo          xyz (0.2, 0, 0.02) m
         └─ camara_optical  fijo          giro (-90, 0, -90)°
```

### 6.5 Un URDF con `<mimic>`

En un URDF, `<mimic>` dice que una articulación sigue a otra. Es común en pinzas,
donde los dos dedos se mueven juntos. Agmen sigue esa cadena: el dedo que imita
sale con la articulación que lo manda. Probamos un URDF de dos dedos de prueba (no
viene en el repositorio):

```
├─ dedo_a  articulación  a, se desliza sobre (0, 1, 0) · ⚠ nadie dice dónde está · xyz (0.05, 0, 0) m
└─ dedo_b  articulación  a, se desliza sobre (0, -1, 0) · ⚠ nadie dice dónde está · xyz (-0.05, 0, 0) m
```

`dedo_b` dice `a`: es la articulación que lo manda. El aviso `nadie dice dónde está`
desaparece cuando la declaras en un `[[joints]]`, como en la sección 4.

## 7. El árbol en vivo

Mientras el robot corre, `agmen frame list` sin archivo muestra el árbol que se
está publicando en `/frames`, el que de verdad usan los demás:

```bash
agmen frame list
```

<!-- tutorial_check: salida-list-vivo -->
```
# robot 'robot del tutorial (marcos)' · perfil sim · 9 marcos, 2 articulaciones · versión 434715949758979 · /frames de 'agmen run' (pid 17377)
marco                       clase         de dónde sale su pose
```

`agmen run` publica `/frames` una vez por segundo, y cada vez que cambia. Si quieres
ver el árbol **sin** correr el robot, usa `agmen frame publish` (publica `/frames`
hasta Ctrl+C):

```bash
agmen frame publish examples/tutorial/robot_marcos.toml
```

<!-- tutorial_check: salida-publish -->
```
# agmen hub en 127.0.0.1:7390 (dentro de este proceso: se cierra con él)
# publico /frames: robot 'robot del tutorial (marcos)' · perfil real · 9 marcos, 2 articulaciones · versión 1878332689096708 · Ctrl+C para salir
hub: ▶ 'agmen frame publish' publica /frames (FrameTree)
```

## 8. El topic dice en qué marco están sus datos: `[[topic]] frame`

Un `[[topic]]` con `frame` dice en qué marco están medidos sus datos. Es la línea
`/imu imu` de la sección 1. La IMU mide en el marco `imu`, así que en `robot.toml`
escribes eso **una vez**, y no en cada mensaje:

```toml
[[topic]]
name = "/imu"
type = "ImuSample"
frame = "imu"
```

Lo que no puedes hacer: poner `frame` a un topic que **mueve** un marco. `/odom`
mueve a `robot`, y ya dice respecto a qué se mide (su `parent`). Si lo pones, Agmen
lo rechaza:

<!-- tutorial_check: salida-odom-frame -->
```
error en examples/tutorial/mi_robot.toml:52: el topic '/odom' no puede llevar frame: mueve al marco 'robot' ([[frame]], línea 26) y se mide respecto a su padre, 'odom'. Quita la línea frame = "robot" de este [[topic]]
```

## 9. Ver el robot en Foxglove

Con el robot corriendo (`agmen run examples/tutorial/robot_marcos.toml --sim`),
abre Foxglove y conéctate a `ws://127.0.0.1:8080/ws`, igual que en el capítulo 10.
Lo que aparece:

- un canal **`/tf`**, con los marcos en el formato de Foxglove (`foxglove.FrameTransforms`);
- **`/odom`**, con el tipo `foxglove.Odometry`.

En `/tf` van los marcos que se saben: los fijos, y `robot`, que llega por `/odom`. Las ruedas
**no salen**, porque nadie publica `/ruedas/estado` (sección 4). Aparecen en cuanto alguien lo haga.

Comprobamos esto con el cliente oficial de Foxglove, el que usa
`scripts/foxglove_check.py`, con un robot de prueba de ese script: `/tf` llega con
sus marcos en las posiciones que dice su `robot.toml`, y `/odom` llega con el tipo
`foxglove.Odometry`. Lo que no hemos revisado es la pantalla de la app. Si algo se
ve distinto, repórtalo.

## 10. El modelo en dos computadoras

En el capítulo 18, la laptop corre `agmen run` y el robot corre `agmen agent` con sus
nodos. Con marcos, las dos deben tener **el mismo árbol**. Si no, cada computadora ubicaría la misma cosa
en un lugar distinto. Por eso, al conectarse, el agente del robot compara su árbol
con el de tu laptop, y si no coinciden, **no arranca nada**. La frase de la diferencia
dice qué marco cambia, y cuánto vale en cada copia:

```
en el marco 'imu' cambia dónde está ([0.05, 0.01, 0.03] en tu robot.toml, [0, 0, 0] en su robot.toml), cómo está girado (rpy_deg [0, 0, 180] en tu robot.toml, rpy_deg [0, 0, 0] en su robot.toml)
```

La frase completa que ves termina con `Haz git pull en robot (o en tu laptop): los dos
robot.toml deben decir lo mismo`. Para que no pase:

- **el mismo `robot.toml`** en las dos: `git pull` en las dos antes de arrancar;
- **el mismo modelo** (`robot.xml` o el URDF) en las dos. El agente del robot también lo lee;
- **MuJoCo instalado en el robot** si el modelo es MJCF (sección 5).

Si el árbol es muy grande para caber en el mensaje de conexión, Agmen solo dice
que el robot tiene "otros marcos u otras articulaciones". Entonces corre
`agmen frame list robot.toml` en las dos computadoras y compara la salida.

## 11. Grabar y reproducir con marcos

Una grabación guarda `/frames` como cualquier topic, así que el árbol viaja adentro.
Además, `agmen run --record` adjunta el `robot.toml` que tenías al grabar. Por eso,
cuando reproduces una grabación, `agmen run --play` usa **el árbol de la grabación**,
no el de hoy, y avisa si son distintos.

Graba unos segundos del robot (capítulo 16), y Ctrl+C. La grabación queda en la
carpeta `grabaciones/` que está junto al `robot.toml`, o sea en
`examples/tutorial/grabaciones/`:

```bash
agmen run examples/tutorial/robot_marcos.toml --sim --record
```

Ahora reprodúcela. Cambia `agmen-FECHA_HORA.mcap` por el nombre que salió al grabar:

```bash
agmen run examples/tutorial/robot_marcos.toml --play examples/tutorial/grabaciones/agmen-FECHA_HORA.mcap --skip odometria
```

`--skip odometria` es importante: sin él, `odometria` y la grabación publican `/odom`
a la vez (el hub los muestra como dos publicadores). Salida real, recortada:

<!-- tutorial_check: salida-play -->
```
agmen     │ ⚠ examples/sim/robot.xml:72: el marco 'rueda_loca' del modelo queda fuera de /frames: la articulación 'rueda_loca' es de bola, y un marco se mueve sobre un solo eje. Escribe en robot.toml un [[frame]] con name = "rueda_loca", parent = "robot" y lo que lo mueve: topic, o joint, joint_type y axis (o, si no se mueve, xyz, rpy_deg y override = true)
agmen     │ ⚠ manda el /frames de la grabación, y es distinto del robot.toml de hoy: solo en la grabación: el frame de /camara (ese [[topic]] es del perfil 'sim', y aquí corre el perfil 'replay')
agmen     │ reloj: reproducción de examples/tutorial/grabaciones/agmen-2026-12-29_09-59-10.mcap (/frames, /imu, /odom; 14.2 s), lo manda agmen run en /clock (pausa y velocidad en el panel)
agmen     │ 'odometria' no arranca: lo pediste con --skip; si lo quieres, inícialo desde el panel
```

El aviso de `/camara` no es un problema: el propio aviso dice que ese `[[topic]]` es del
perfil `sim`, y la reproducción usa el perfil `replay`. Por eso está en la grabación y no
en el árbol de hoy.

Si MuJoCo puede dibujar en tu computadora, la grabación trae también las imágenes de
`/camara`, y el hub avisa que ese topic no está declarado en `robot.toml`. Es por lo mismo.

Lo que **no** se puede hacer: reproducir una grabación en la que las articulaciones
iban en otro orden. Como los números de `/ruedas/estado` son posiciones, cada número
le llegaría a otra rueda. Si cambias el orden de `names` en `robot.toml` y reproduces,
`agmen run` no arranca. (Para esta salida cambiamos el orden en una copia,
`robot_orden.toml`, y reprodujimos la misma grabación, también con `--skip odometria`):

<!-- tutorial_check: salida-orden -->
```
error: --play: la grabación y robot.toml no tienen las mismas articulaciones, y cada número le llegaría a otra. No arranco nada.
  '/ruedas/estado': el /frames de la grabación trae otra lista de articulaciones que robot.toml, y quien lo escuche usaría esa
      en la grabación: rueda_izq, rueda_der
      en robot.toml:   rueda_der, rueda_izq
      la primera diferencia es la articulación 1: 'rueda_izq' en la grabación, 'rueda_der' en robot.toml
  Qué hacer:
    - corrige robot.toml, o usa el del día en que se grabó (viene adjunto en la grabación: agmen.Recording('examples/tutorial/grabaciones/agmen-2026-12-29_09-59-10.mcap').attachments['robot_marcos.toml'], en Python)
    - o reproduce solo lo demás, con los marcos de robot.toml: agmen run examples/tutorial/robot_orden.toml --skip odometria --play examples/tutorial/grabaciones/agmen-2026-12-29_09-59-10.mcap --play-topic /imu --play-topic /odom
```

Las dos salidas del error son las dos opciones. El comando de la segunda se puede copiar
tal cual: conserva las opciones que escribiste, como `--skip odometria`. Sin ella, el nodo y la
grabación publicarían `/odom` a la vez, y la pose del robot saltaría de una a otra. Es la útil si solo
quieres reproducir `/imu` y `/odom`: sin `/frames`, el árbol que usa es el de tu
`robot.toml` de hoy, y el aviso dice que es distinto del de la grabación.

## 12. Errores comunes

| Lo que ves (texto real, recortado) | Qué hacer |
|---|---|
| `el marco 'imu2' cuelga de 'base_lnk', que no existe … ¿Quisiste decir…?` | Corrige el nombre del padre. Agmen busca el más parecido y lo sugiere. |
| `'robot3' y 'robot2' forman un ciclo: … Uno de ellos tiene otro padre, o es la raíz (sin parent)` | Cada uno cuelga del otro, y por ahí no se llega a ninguna raíz. Corrige el `parent` de uno, o quítaselo si es la raíz. Puede haber varias raíces, como `world` y `map` en este robot. |
| `el marco 'imu' está declarado dos veces (con padres 'robot' y 'odom'): un marco, un padre` | Deja un solo `[[frame]]` con ese nombre. Si nunca se usan juntos, ponles perfiles distintos. |
| `el marco 'camara' ya viene del modelo del robot` | Quita tu `[[frame]]`, o agrégale `override = true` si de verdad lo movió. |
| `el topic '/odom' no puede llevar frame` | Quita `frame` de ese `[[topic]]`: el marco ya dice respecto a qué se mide. |
| `joint = "rueda_izqq", que no está en ningún [[joints]]. ¿Quisiste decir 'rueda_izq'?` | Corrige el nombre de la articulación. |
| `clave desconocida 'rotacion' en [[frame]] 'gps'. Claves válidas: …` | La clave correcta es `rpy_deg`. Agmen lista todas. |
| `el nombre … mide 201 caracteres y el máximo es 200` | Acorta el nombre. |
| `el árbol de … trae 2001 marcos y el máximo es 2000` | Un árbol tiene 2000 marcos como mucho, en el modelo y en `robot.toml`. |
| `[robot] model: … el archivo del modelo no existe. Revisa la ruta` | La ruta es relativa al archivo `robot.toml`. |
| `el paquete mujoco … Instálalo aquí: pip install "agmen[sim]"` | Instala MuJoCo en esa computadora, o usa un URDF. |
| `error en …: …toml está guardado en UTF-16` | Guarda el archivo en UTF-8 (en el Bloc de notas: Guardar como, codificación UTF-8). |

## 13. Lo que sigue: preguntar desde tu código

`agmen frame echo ORIGEN DESTINO` te da la respuesta en la terminal. Tus nodos hacen
la misma pregunta con `agmen.frames` (Python) o `<agmen/frames.hpp>` (C++), y además
pueden preguntar por un instante del pasado: el de la foto, no el de ahora. Está en el
[capítulo 22](22-consultar-marcos.md).

## Lo que aprendiste

- Un marco es un punto de vista con nombre, y cada uno dice respecto a quién está.
- Lo fijo se escribe una vez, y lo que se mueve dice de dónde llega su posición.
- El modelo de MuJoCo o de URDF ya dice casi todo: `robot.toml` solo agrega lo que
  el modelo no sabe.
- Si algo no cabe en "un eje por marco", Agmen avisa, y da los `[[frame]]` exactos
  para copiar.
- Lo que no se sabe sale como `NO_DATA`. Nunca como un cero.

Sigue con el [capítulo 19](19-articulaciones.md) si no lo has visto: las
articulaciones son la base de `[[joints]]` y de los marcos que se mueven. Para la
grabación, mira el [capítulo 16](16-grabar-y-reproducir.md); para las
computadoras, el [capítulo 18](18-un-robot-varias-computadoras.md). El diseño de
todo esto está en el [RFC 0013](../rfc/0013-mensajes-estandar-y-marcos.md), §3.6 y §3.7.
