# Changelog

Todos los cambios importantes de Agmen se anotan aquí. Formato basado en
[Keep a Changelog](https://keepachangelog.com/es-ES/1.1.0/); versiones según
[SemVer](https://semver.org/lang/es/). Política completa en
[`docs/VERSIONES.md`](docs/VERSIONES.md).

## [Sin publicar]

**En curso: mensajes estándar y marcos de referencia (RFC 0013, para 0.15.0).**
El bloque 1 del plan salió en la 0.14.0. Del bloque 2 están hechas las plantillas de
articulaciones, `[[joints]]` en `robot.toml`, los nombres declarados al hub, las
ganancias de `[[joints]]` para el driver, la herencia de la lista por el `[[mux]]` y el
aviso de hub anterior (con el capítulo 19
del tutorial). Del bloque 3 están hechos los marcos en `robot.toml`, `/frames`, `/tf` en
Foxglove, `agmen frame` y `[robot] model` (con el capítulo 20 del tutorial). Del bloque 4
están hechas las consultas de marcos en el tiempo, en Python, C++ y JavaScript (con el
capítulo 22 del tutorial), también de los marcos que llegan por `/tf`, y el aviso cuando los
relojes de dos computadoras no coinciden. Del bloque 5 están hechos los mensajes grandes (láser, nube, mapa,
camino y trayectoria), su resumen en el panel y su camino a Foxglove, con el capítulo 21 del
tutorial. Faltan los
bloques 6 y 7. El mapeo de los mensajes chicos a Foxglove
pasa del bloque 1 al bloque 3 (con los marcos): lo decidió el consejo (2 votos contra
1) la noche del 2026-11-16, por delegación de Adán, que puede revertirlo.

### Agregado
- **Mensajes grandes** (RFC 0013 §3.5, bloque 5; capítulo 21 del tutorial) en
  `agmen/msgs.agmen`: `LaserScan` (una vuelta de láser), `PointCloud` (con
  `PackedElementField` y `NumericType`), `Grid` (un mapa 2D), `PosesInFrame` (un camino),
  `FrameTransforms` (con `FrameTransform`) y `JointTrajectory` (un `tensor<f32,2>` de
  `[T, N]`). Los que existen en Foxglove llevan sus mismos campos. `LaserScan`, `PointCloud`,
  `Grid` y `PosesInFrame` dicen su `timestamp` y su `frame_id`. `JointTrajectory` lleva
  `timestamp` y el nombre de su grupo, y `FrameTransforms`, la hora y los dos marcos en cada
  transformación. `NumericType` tiene `FLOAT16 = 9` (RFC 0013 §5.3). Un puente con ROS 2
  traduce por nombre, nunca por número.
- **Python: `as_array()` y `from_array()`** de `LaserScan`, `PointCloud` y `Grid`, y de
  `JointTrajectory`. Con NumPy, usan la memoria del arreglo sin copiarla cuando puede. Sin
  NumPy, los mensajes se arman y se leen con listas (`from_array()` pide NumPy).
- **`LaserScan.angles()` y `LaserScan.points()`**: los puntos `(x, y, z)` del láser en su
  marco, con su `pose` aplicada. `points(keep_invalid=True)` deja los rayos sin distancia
  como `nan`, y el punto k sigue siendo el del rayo k.
- **`Grid.from_occupancy(celdas, tamaño, occupied=…)`** y **`Grid.occupancy()`**: el mapa de
  ocupación (-1 no se sabe, 0 libre, 100 ocupado). `occupied=` es obligatorio: `1` si el
  arreglo trae -1, 0 y 1 (el 1 se publica como 100), `100` si va de -1 a 100. Otro valor es
  un error. Un mapa cuyo máximo es 1 con `occupied=100` avisa una vez por proceso.
- **`JointTrajectory.check()`** en Python y **`agmen::msgs::check()`** en C++
  (`<agmen/trajectory.hpp>`): la forma `[T, N]` contra los instantes, los tiempos en orden,
  las posiciones sin `nan` ni infinito, y `joints` no vacío. No conoce tu robot: no revisa
  que el grupo exista, cuántas articulaciones tiene, los límites, la velocidad ni dónde está
  el brazo. No se llama al decodificar, para que `agmen topic echo` pueda mostrar un mensaje
  malo. Quien mueve el robot lo llama.
- **C++**: los mensajes grandes son `struct` con `std::vector` y, para `tensor`,
  `agmen::Tensor<T>` (`shape` y `data`, en orden de renglones).
- **Panel: el inspector muestra un resumen** de cada mensaje grande (sus campos, el rayo
  más cerca y el más lejos, las celdas libres, ocupadas y sin saber), no sus datos. La
  página pide cada topic grande con `summary: true` (RFC 0002 §5.2).
- **Foxglove recibe `LaserScan`, `PointCloud`, `Grid`, `PosesInFrame` y `FrameTransforms`**
  (este último en `/tf`) con sus esquemas oficiales. `JointTrajectory` llega como datos
  (JSON), sin dibujo: Foxglove no tiene un tipo para ella. Un mensaje que Foxglove no puede
  dibujar no se manda, y el aviso dice por qué: un `nan` o un infinito en una pose, en los
  ángulos o en el tamaño de una celda, un cuaternión que no mide 1, datos que no cuadran con
  sus medidas, o más de 64 MiB en JSON. Si el `frame_id` no está en `/frames` ni en `/tf`,
  se manda y se avisa: no se puede dibujar junto al robot. Un `PosesInFrame` en vivo con más
  de 5000 poses no se manda, y se avisa (la grabación y `agmen export` las escriben todas).
- **Un láser en Foxglove**: un rayo sin eco (`+inf`) y una lectura mala (`nan`) salen como `1e999`, y
  uno demasiado cerca (`-inf`), como `-1e999`. Foxglove no dibuja ninguno: **que no se vea nada
  enfrente no quiere decir que esté libre**. El aviso cuenta solo las lecturas malas. Si
  `intensities` trae `nan` o infinito, el láser va sin intensidades, y se avisa.
- **Red lenta en el panel y en Foxglove**: lo chico pasa antes que lo grande que espera (a
  lo que ya va saliendo no lo puede adelantar). De un topic grande que la red no alcanza,
  llega solo el más nuevo, y dos cámaras van por turnos. Un navegador que no lee no le quita
  la imagen a nadie. Entre todas las conexiones se guardan hasta 128 MiB de mensajes grandes
  en espera. Si la red no alcanza para un topic, el panel lo dice con un mensaje `error` que
  trae `topic` (a Foxglove, con un `status`), deja de mandarlo y vuelve a probar después de
  una pausa (50 veces lo que tardó, hasta 10 min). Quitar el topic y volver a ponerlo la
  termina antes. La página recibe `state.late_ms` (cuánto tarda en llegarle lo que se le
  manda) y `bridge.dropped` (mensajes que no se mandaron).
- **`scripts/foxglove_check.py`** prueba los cinco tipos de Foxglove con el cliente oficial
  (`@foxglove/ws-protocol`). No se probó la aplicación de Foxglove.
- **`examples/tutorial/sensores_grandes.py`**: un sensor de mentira (láser, nube, mapa y
  trayectoria) para ver los mensajes grandes sin hardware. El capítulo 21 lo usa, y
  `tutorial_check` vigila sus bloques.

- **`agmen.frames`: preguntar dónde estaba algo en un instante** (RFC 0013 §3.8 y §5.4, bloque
  4). `Frames(nodo)` y `lookup(source=, target=, at=)`, con la hora del dato o con `LATEST`.
  También entre dos instantes (`source_time`, `target_time` y `fixed`). La respuesta convierte
  puntos (`apply`), velocidades (`apply_vector`) y poses (`apply_pose`). Guarda 10 s por marco e
  interpola entre dos muestras. No extrapola, ni rellena un hueco de más de 1 s. Cuando no puede
  contestar, la respuesta es falsa y dice el motivo (`UNKNOWN_FRAME`, `TOO_OLD`, `NOT_YET`…) y
  qué hacer. El nodo escucha solo los topics de los caminos que consulta.
- **`@frames.on(Tipo, topic, target=…)`**: entrega cada mensaje cuando ya se puede transformar.
  `max_wait` y `queue` limitan la espera, y `group` dice en qué hilo corre. Lo que se tira se
  cuenta (`frames.subscriptions()`) y se avisa una vez por motivo.
- **`Frames.from_recording(rec)`**: las mismas consultas sobre una grabación, con todo su
  historial. Si el tiempo vuelve a empezar dentro de la grabación, pide decir qué tramo
  (`segment=`). Si a la grabación le falta el final, avisa hasta qué hora se lee bien y contesta
  solo con eso. Si la parte que necesita está dañada, no contesta con el resto: es un error que
  dice hasta dónde se lee bien.
- **Lo mismo en C++**: `<agmen/frames.hpp>`, con la biblioteca de CMake `agmen::frames`. Es
  aparte: solo la lleva el nodo que la pide. No trae `from_recording`.
- **Lo mismo en JavaScript**: `frames.js`, que el panel sirve en `/frames.js`. El panel todavía
  no lo usa.
- **Preguntar por un marco que no está en `robot.toml`** (RFC 0013 §5.5, bloque 4): por ejemplo,
  una etiqueta que ve la cámara. Quien la detecta publica un `FrameTransforms` en `/tf`, y los demás
  usan `lookup` y `@frames.on` como con cualquier marco. En Python, C++, `frames.js` y
  `Frames.from_recording`. Lo de `robot.toml` manda siempre; un marco de `/tf` tiene un solo dueño,
  y se olvida a los 10 s de no llegar. Un nombre que no existe contesta `NO_DATA` durante 1.5 s, y
  después `UNKNOWN_FRAME`. Límite: un mensaje medido desde una etiqueta que todavía no se anuncia se
  tira.
- **Las consultas avisan cuando los relojes no coinciden** (RFC 0013 §3.9, bloque 4). Si un topic del
  camino viene de una computadora cuya hora difiere en más de 10 ms, o llega antes de la hora que
  trae, sale un aviso y `r.clock_warning` lo dice en cada respuesta. No corrige la pose. Solo con el
  reloj real.
- **`scripts/marcos_interop.py`**, en el CI: Python y C++ hacen las mismas preguntas en vivo.
- **Capítulo 22 del tutorial** (`docs/tutorial/22-consultar-marcos.md`), con el robot
  `examples/tutorial/robot_consulta.toml` y sus nodos, y un detector de etiquetas de mentira
  (`etiquetas.py` y `donde_etiqueta.py`). `tutorial_check` corre sus comandos,
  compila su ejemplo de C++ y compara las salidas.
- **Marcos de referencia en `robot.toml`** (RFC 0013 §3.6, bloque 3). `[[frame]]` declara
  cada marco con `name` y, salvo la raíz, `parent`. Un marco es fijo (`xyz` con `rpy_deg`,
  `quat` u `optical`), lo mueve un topic (`topic`, con un mensaje `Odometry`, `Pose` o
  `Transform`) o lo mueve una articulación de `[[joints]]` (`joint`, `joint_type` y `axis`).
  También `hold_ms` y `override = true`. `agmen run` revisa el árbol antes de arrancar: un
  padre que no existe (con el nombre más parecido), ciclos, un marco declarado dos veces,
  un `joint` que no está en `[[joints]]` y las claves desconocidas. Un árbol tiene 2000
  marcos como mucho, y un nombre de marco, 200 caracteres.
- **`[robot] model`** (RFC 0013 §3.6, D18): `agmen run` lee al arrancar el modelo MJCF
  (necesita el paquete `mujoco`, el de `agmen[sim]`) o URDF (sin dependencias). Cada cuerpo
  es un marco; cada articulación dice su eje y su tipo; las cámaras salen con su
  `<nombre>_optical` y los sensores del modelo, solos. `<mimic>` de URDF se sigue. Un cuerpo
  que no cabe en "un eje por marco" (una articulación de bola, dos en el mismo cuerpo) queda
  fuera con un aviso, o es un error si `robot.toml` lo nombra. `agmen frame list` da los
  `[[frame]]` exactos para copiar.
- **`/frames`** (`agmen.msgs.FrameTree`, RFC 0013 §3.7): el árbol de marcos. `agmen run` lo
  publica una vez por segundo, cada vez que cambia y a cada suscriptor nuevo; se graba como
  cualquier topic. Un `/frames` con un `kind` o un `joint_type` que no existe se rechaza. La
  `version` cabe en 53 bits, para que Foxglove (JSON) no pierda precisión.
- **`[[topic]] frame`**: dice en qué marco están medidos los datos de un topic (`/imu` en
  `imu`). Va una sola vez en `robot.toml`, no en cada mensaje.
- **`agmen frame list [archivo] [--profile]`, `agmen frame echo ORIGEN DESTINO` y `agmen frame
  publish [archivo]`**: el árbol (de `/frames` o de un `robot.toml`), la pose de un marco vista
  desde otro, en vivo y con su edad, y `/frames` sin `agmen run`. `echo` usa un mismo instante
  para todo el camino: si un topic va más de 10 s atrás de otro, dice `TOO_OLD` en vez de
  juntarlos.
- **Foxglove recibe el canal `/tf`** (`foxglove.FrameTransforms`) con los marcos, y `/odom`
  como `foxglove.Odometry`. Un marco malo queda fuera con lo que cuelga de él; un árbol
  ilegible se rechaza entero y sigue valiendo el anterior. Lo comprobó el cliente oficial de
  Foxglove (`scripts/foxglove_check.py`).
- **La laptop y el robot comparan sus marcos al conectarse** (`marcos` en `sesion`, y
  `marcos: 1` en `sesion_ok`). Si no son iguales, `agmen run` no arranca y dice en qué marco
  difieren. Con una versión anterior, la sesión abre y el lado nuevo avisa una vez.
- **`agmen run --play` compara las articulaciones por topic** con las de la grabación. Si el
  orden o el número no coinciden, no arranca y dice las dos listas y qué hacer (con
  `--play-topic`, sin `/frames`, se usa el árbol de `robot.toml`). El comando que sugiere conserva
  tus demás opciones (`--skip`, `--profile`...). Si el `/frames` de la
  grabación difiere del de hoy, lo avisa.
- **Los nombres de articulación aceptan `:`** (`robot0:slide0`), para los modelos que los
  usan. Un hub anterior a 0.15.0 no los rechaza: ignora el campo `names`, con cualquier nombre,
  y no compara nada (ver PROTOCOLO, `names`).
- **Mensajes estándar `Frame`, `FrameKind`, `JointType`, `JointGroup`, `TopicFrame` y
  `FrameTree`** en `agmen/msgs.agmen` (ver "Cambiado" sobre sus nombres).
- **Capítulo 20 del tutorial** (`docs/tutorial/20-marcos.md`) con el robot
  `examples/tutorial/robot_marcos.toml`: el mismo robot del capítulo 17, con su modelo y sus
  marcos.
- **El `[[mux]]` hereda la lista de `[[joints]]`** (RFC 0013 D6 = d). Si la salida del
  mux es el `command` de un `[[joints]]`, el mux declara su lista al hub en la salida y
  en cada entrada que es un topic. Cadenas de mux también heredan. `agmen run` lo dice al
  arrancar. Quien publica en una entrada (la política, el teleop) declara la misma lista
  con `names=[...]`. Con `require_names`, también se exige en esas entradas.
- **`agmen mux --names a,b,c`** para quien corre el mux a mano: la lista de `[[joints]]`
  en orden. Va con una salida que es un topic. Lo revisa igual que un `Publisher`.
- **El panel web y `agmen run --play` declaran la lista solos** cuando su topic la lleva.
  `[web.teleop]` (que manda `MotorCommand`) hacia un topic con lista es un error al
  cargar `robot.toml`.
- **Errores nuevos de `robot.toml`**: una entrada de `[[mux]]` que es el `state` de un
  grupo con `require_names`; dos listas distintas que llegan al mismo topic por herencia;
  una entrada por dirección (`listen`) cuando el grupo tiene `require_names`. Cada error
  dice qué topic es, de qué grupo viene la lista y qué hacer.
- **Aviso de un hub anterior**: si el hub que ya corre en esta computadora, o el de otra
  computadora (también el que reusa el agente), es anterior a 0.15.0, `agmen run` avisa
  que ese hub no revisa los nombres y qué hacer. Si está en otra computadora, el aviso
  la nombra (`en 'robot'`) y dice dónde actualizar. El aviso sale desde la versión
  0.15.0; con 0.14.0 no sale.
- **`agmen run robot.toml --play` dice qué lista usa**: una vez por topic, `declaro en
  '<topic>' la lista de robot.toml; la grabación no guarda la suya, así que no se revisa
  que coincida con la de cuando se grabó`. El formato de la grabación no cambia.
- **Un mando con otro número de articulaciones que su topic**: si un `[[web.command]]`
  (o una entrada de `[[mux]]` que hereda la lista) manda, por ejemplo,
  `JointCommand[3]` a un topic de `[[joints]]` con 4 nombres, `agmen run` avisa al cargar
  `robot.toml`. Con `require_names = true` es un error al cargar, porque el hub
  rechazaría siempre ese mando.
- **`RawPublisher(topic, names=...)` y `RawSubscriber(where, names=...)`** en Python, para
  herramientas como el mux.
- **`tutorial_check` vigila el capítulo 19**: los bloques marcados con
  `<!-- tutorial_check: … -->` se comparan con la salida real de `agmen run`, de
  `agmen topic` y de los errores de `names=`.
- **Plantillas de articulaciones** (RFC 0013 bloque 2, en curso; solo esta
  parte): `agmen::msgs::JointState<N>` y `JointCommand<N>` en
  `<agmen/joints.hpp>` (C++), y `agmen.msgs.JointState[N]` y `JointCommand[N]`
  (Python), con N el número de articulaciones. Son los mismos bytes y el mismo
  texto canónico que un `.agmen` con `f32[N]`, con el mismo nombre y, por tanto,
  el mismo `schema_id`. `JointState` mide 12·N bytes (posición, velocidad y
  par) y `JointCommand` 20·N (esos tres más `kp` y `kd`). Como los demás
  mensajes con NaN, no se comparan con `==`. Las adelantó el consejo (3 votos a
  0), por delegación de Adán. Tienen capítulo en el tutorial (el 19).
- **`[[joints]]` en `robot.toml`** (RFC 0013 §3.4, D6): un grupo de articulaciones
  con `state` (JointState), `command` (JointCommand), `kp` y `kd` (un número, o una
  lista con uno por articulación), `names` (el orden, una vez) y `require_names`. Con
  `profile` se usa igual que `[[node]]`. `agmen run` lo revisa antes de arrancar
  (nombres repetidos, topics que chocan, ganancias) y muestra una línea por grupo.
- **`names=` en Python y C++**: `Publisher`, `Subscriber`, `node.publisher` y
  `node.on` (Python) aceptan `names=[...]`; en C++, `{.names = {...}}` en
  `Publisher`, `Subscriber`, `node.publisher` y `node.subscribe`. Quien trae su
  propia lista la declara al hub, que la compara. En C++, una lista vacía quiere
  decir "no declaro lista"; en Python, `names=[]` es un error (sin lista es no
  pasar `names`). Para exigir la lista en un topic, `require_names = true`.
- **Campo `names` del hub (`agmen-hub/1`)**: opcional, en `pub`, `sub` y en la
  línea `ep` de `state`, y clave `"names"` en las tablas entre computadoras. El hub
  rechaza la lista que no es igual a la de `robot.toml` o a la de otro endpoint del
  mismo topic, y rechaza un Publisher sin lista si el topic tiene `require_names`.
  Sin lista, la línea es la de siempre. El número de versión del protocolo no cambia.
  Los topes son provisionales: 64 caracteres por nombre y 8192 en el campo.
- **`agmen hub --names TOPIC=a,b,…` y `--require-names TOPIC`**: la lista de cada
  `[[joints]]` y la exigencia de declararla. Los pasa `agmen run`.
- **`agmen topic info`** muestra `articulaciones (N): …` cuando el nodo declaró su
  lista (con más de seis nombres, los tres primeros y el último).
- **Ganancias de `[[joints]]` para el driver** (RFC 0013 §5.1, B2): `agmen.msgs.gains(topic,
  n, kp=…, kd=…)` en Python y `agmen::joint_gains<N>(topic, kp, kd)` en `<agmen/gains.hpp>`
  (C++). Dan `kp` y `kd` por articulación y cambian los `nan` de un `JointCommand` con
  `.fill(cmd)`. `agmen run` y `agmen agent` pasan a cada nodo las ganancias de su
  `[[joints]]`, con la variable interna `AGMEN_JOINT_GAINS`. Si `robot.toml` no las declara,
  sirve el respaldo que pasa el driver, con un aviso que dice por qué. Sin ninguna, es un
  error: nunca se pone cero. Con su sección en el capítulo 19. No cambia ningún byte de la red.
- **Las ganancias de `[[joints]]` se comparan entre computadoras** (RFC 0013 §5.1). La
  laptop manda sus `kp` y `kd` al conectarse, y el agente los compara con los de su
  `robot.toml`. Si no son iguales, `agmen run` no arranca nada y dice qué ganancia
  difiere y en qué computadora. Si una de las dos es anterior y no las compara, la
  sesión abre y la nueva avisa una vez, en la misma línea que los nombres. Con su
  sección en el capítulo 19.
- **Los `names` de `[[joints]]` se comparan entre computadoras** (RFC 0013 §5.1). Si la
  lista de nombres, o su orden, no es igual en la laptop y en el robot, `agmen run` no
  arranca y dice qué topic cambia y qué articulación difiere. También cuenta un topic que
  está solo en una de las dos, y un `require_names` que no es igual. Si una computadora es
  anterior, la sesión abre y la nueva avisa una sola vez que no se compararon los nombres
  (y las ganancias, si tampoco). La 0.14.0 no arranca con un `robot.toml` que tiene
  `[[joints]]` (dice `clave desconocida 'joints'`), así que conviene actualizar las dos
  computadoras a la vez.
- **Los `[[mux]]` se comparan entre computadoras** (RFC 0013 §5.1). La laptop manda los
  `[[mux]]` de su perfil activo al conectarse, y el agente los compara con los de su
  `robot.toml`: salida, `hold_ms`, `machine` y cada entrada (nombre, topic y prioridad). Si
  no son iguales, `agmen run` no arranca y dice qué `[[mux]]` difiere. Quien viene de la
  0.14.0 no los manda ni los compara: la sesión abre, y la computadora nueva avisa una vez,
  solo si su `robot.toml` tiene `[[mux]]`. Con su sección en el capítulo 19.
- **Avisos al reconectar**: si el agente del robot vuelve con un `robot.toml` distinto y
  rechaza la sesión, la laptop lo dice otra vez solo cuando el motivo cambia, y reintenta
  cada 5 s. Al corregirse, reconecta solo. Si cambió el `robot.toml` de la
  laptop, hay que volver a correr `agmen run`, porque solo lo lee al arrancar.
- **`Node.publisher()` acepta `topic=`** (en C++, un segundo argumento): para publicar
  directo a una dirección y decir de qué topic es, como ya podía `Publisher`.
- **Aviso nuevo: "llegó un mensaje de otro topic"**. Un `Subscriber` de un topic lo dice
  una vez por cada quien manda y topic, con qué topic llegó, de dónde y qué hacer.

### Cambiado
- **`agmen info --reparar` ya no modifica tu grabación: escribe una copia al lado.** Antes
  reemplazaba el archivo. Ahora la lee entera:
  - Si está bien y con su índice, lo dice y no crea nada: sirve también para revisarla.
  - Si se leyó todo lo que había, la copia es `vuelta1-reparada.mcap` y termina con código 0.
  - Si algo no se pudo leer, es `vuelta1-rescatada.mcap`, con lo que va antes y después. Dice de
    qué hora a qué hora falta y termina con código 1. En un archivo sin bloques (los hay de otras
    herramientas), después de un mensaje con el largo dañado ya no se busca nada, y lo dice.
  - Si el archivo se sigue grabando, lo dice y termina con código 1.
  - Nunca pisa otro archivo (`-2`, `-3`…). La copia ocupa más o menos lo mismo que la original:
    bórrala tú cuando compruebes la copia. Si tienes un script que usa `--reparar`, cambia el
    nombre del archivo que abre después.
- **`agmen info` dice que solo leyó el índice, no los datos**, y qué correr para revisarlos completos.
- **`Imagen.from_array()` ya no trunca el `timestamp`**: un decimal (`timestamp=1.5`) es
  error y dice que son nanosegundos enteros (`agmen.clock.now_ns()`). Antes se guardaba como
  `1`.
- **Un arreglo con máscara de NumPy (`np.ma`) ahora es error donde antes se publicaba lo
  tapado**: en `Imagen.from_array()`, en cualquier lista, `bytes` o `tensor` de un mensaje
  (`Imagen(data=…)`, un `f64[]` tuyo) y en `gains(...).fill(cmd)`. También un `bool` tapado,
  que antes salía como `False`. La máscara no viaja; el error dice con qué llenar esos
  lugares, por ejemplo `arreglo.filled(np.nan)`. En un mensaje chico (`compact`, como
  `JointState[N]` o `Twist`), un decimal tapado sigue saliendo como `nan`; en uno `arrow`,
  un arreglo de tamaño fijo (`f32[3]`) con máscara también es error.
- **Un cliente WebSocket propio que no contesta los pings ya no recibe mensajes de 64 KiB o
  más** (una imagen, una nube), ni en el panel ni en Foxglove. El panel usa esos pings para
  medir la red, y a los 5 s le dice por qué. Qué hacer: contesta cada ping con un pong que
  lleve los mismos bytes. Los navegadores y casi todas las librerías ya lo hacen solos.
- **En C++, un `tensor` sin llenar nace con su forma en cero**, como en Python. Antes,
  publicar un mensaje tuyo con un `tensor` sin llenar lanzaba una excepción. No cambia ningún
  byte ni el `schema_id`. **Vuelve a generar los `.hpp` que usen `tensor`** con
  `python -m agmen gen ARCHIVO.agmen --cpp CARPETA`.
- **Un `tensor` llega a Foxglove siempre como `{"shape": [...], "data": [...]}`**, en vivo y
  con `agmen export`. Antes, si el robot tenía NumPy, llegaba como listas anidadas: si una
  gráfica tuya de Foxglove leía esas listas, cambia su ruta para leer `data`. `agmen topic
  echo --json` no cambió.
- **`agmen::TypeInfo` (C++, `<agmen/pubsub.hpp>`) tiene un campo más al final, `any`**, apagado.
  Lo usa la biblioteca de marcos y no es parte de la API. Si usas `Publisher<M>`, `Subscriber<M>`
  o `Node`, no tienes que cambiar nada. Vuelve a compilar tus nodos de C++ con la versión nueva.
- **Algunos errores de C++ al leer un mensaje `arrow` dañado dicen `arrow mal formado: …`**, igual
  que en Python. Antes decían `arrow: …`. Afecta a quien busca ese texto; el tipo del error es el
  mismo.
- **Ahora son error, en `robot.toml`, valores que antes cargaban**: `before = ""` (ahora
  `before` es una lista de comandos), `[web] http = 8080` (un número; `http` es un texto con
  su puerto, también con `enabled = false`), y `name = 1.5` en una entrada de `[[mux.input]]`
  (un nombre es un texto). Cada error dice cómo escribirlo.
- **Los nombres `Frame`, `FrameKind`, `JointType`, `JointGroup`, `TopicFrame`, `FrameTree`,
  `LaserScan`, `NumericType`, `PackedElementField`, `PointCloud`, `Grid`, `PosesInFrame`,
  `FrameTransform`, `FrameTransforms` y `JointTrajectory` quedan ocupados** al importar
  `agmen/msgs.agmen`. Un `.agmen` que importa ese archivo y define uno de esos nombres da
  error con las dos salidas: usar el de Agmen, o cambiarle el nombre (cambiarlo cambia su
  `schema_id`).
- **`/frames` y `/tf` ahora son nombres de Agmen.** Si tu `robot.toml` los usa para otra cosa
  (un `[[topic]]` con otro `type`, un `[[mux]]`, el `state` de un `[[joints]]`, el teleop o un
  mando del panel), `agmen run` ya no arranca y dice quién lo usa. Y si un nodo usa
  `/frames` con otro tipo, el hub lo rechaza. Qué hacer: cambia el nombre de ese
  topic, en `robot.toml` y en tus nodos (por ejemplo, `/mis_marcos`). `/tf` con el tipo
  `FrameTransforms` se acepta, y sus marcos van a Foxglove junto con los de `/frames`.
- **Un topic que mueve un marco no lleva `frame`**: `[[topic]] name = "/odom"` con `frame`,
  aunque coincida con el del marco, es un error que pide quitarlo.
- **Un `[[frame]]` que contradice al modelo es un error** sin `override = true`. Con
  `override`, lo que no se escribe (`xyz`, `rpy_deg`) se toma del modelo.
- **Las conexiones WebSocket del panel y de Foxglove aceptan hasta 128 KiB por mensaje** (antes,
  1 MiB), y los POST al panel, lo mismo. Un mensaje más grande cierra la conexión con el código
  1009 y dice cuánto medía.
- **Quien publica directo a la dirección de un `Subscriber` de un topic debe decir ese
  topic.** `Publisher(Tipo, "127.0.0.1:40123")` sin `topic=` dice ser de `"/Tipo"`; si en
  ese puerto escucha un `Subscriber(Tipo, "/imu")`, el mensaje se descarta con un aviso.
  Antes se entregaba. Pasa `topic="/imu"`, o publica al topic. No cambia nada si publicas
  a un topic, ni si quien escucha lo hace por dirección (`Subscriber(Tipo, "127.0.0.1:7500")`).
- **`rejected` de un `Subscriber` también cuenta los mensajes de otro topic**, además de lo
  que ya contaba: mensajes de control que no vienen del hub y lo que llega de una IP que no
  es de una computadora del robot.
- **El error de un hub que no puede abrir su puerto dice quién lo tiene**: otro `agmen hub`,
  o en Linux el proceso, si es tuyo (su número y su programa, nunca sus argumentos: ahí puede ir
  una clave). Si el puerto es de los que el sistema reparte a
  cualquier programa, lo dice y pide usar otro.
- **El rechazo del hub por tipo dice en qué cambia la forma**: en vez de solo los
  dos `schema_id`, muestra los dos esquemas alrededor del campo que cambia, por
  ejemplo `JointState{f32[4] position;…}` contra `JointState{f32[2] position;…}`.
- **Un rechazo del hub llega a Python como `wire.HubRejected`** cuando el núcleo de
  C++ está compilado. Antes llegaba como `WireError` a secas. `HubRejected` es una
  subclase de `WireError`: quien atrapa `WireError` sigue funcionando.
- **Los textos del hub que nombran un nodo o una computadora** quitan los caracteres
  de control y se cortan a 64 caracteres.
- **En C++, `Publisher<M>(to, {})` con llaves vacías ya no compila**: el `{}` es
  ambiguo entre el texto de `topic` y las opciones (`TopicOptions`). Si no pasas
  opciones, omite el argumento.
- **El mux deja pasar los `nan` de `position`, `kp` y `kd` en `JointCommand[N]`** (RFC 0013
  §5.1, B1). Antes los descartaba todos. Ese comando cuenta como hablar y sale con los mismos
  bytes. **El driver ahora los recibe**: debe rellenarlos con `gains(...).fill(cmd)`, o
  tratar `position` en `nan` como "sin objetivo de posición". Un `nan` en `velocity` o
  `effort`, y cualquier infinito, siguen descartándose; el aviso dice qué mandar.
- **El aviso de valor no finito sale una vez por entrada y campo** (antes, una por
  entrada), con un tope de 8 campos por entrada, y dice qué hacer con `position`, `kp`,
  `kd`, `velocity` y `effort` de `JointCommand`.
- **`agmen play` detiene el tiempo de la grabación mientras espera al hub** (RFC 0013 §5.1,
  B7): al crear cada publicador, los primeros mensajes ya no salen en ráfaga. Pausa,
  velocidad y paso siguen valiendo. La espera sigue siendo como mucho 1 s en total, no por
  topic, y la reproducción se alarga lo mismo.

### Corregido
- **El aviso de un `AGMEN_CLOCK` que no existe ya no cuelga al nodo** (Python y C++) si quien lo recibe pregunta la hora.
- **Una imagen de más de 4 MiB llega al panel.** Antes, un mensaje mayor que la cola de
  cada conexión (4 MiB) se descartaba y el panel solo lo contaba en "mensajes que no se
  mandaron", sin decir por qué. Ahora una imagen de 1080p (6.2 MB) llega, y lo que no cabe
  se dice. Límite conocido: en una red de 0.5 MB/s, la primera imagen sin comprimir tarda
  unos 12 s en llegar y el panel se congela ese tiempo. Usa `ImagenComprimida`.
- **Un mensaje grande atrasa mucho menos a los chicos en una red lenta.** Antes, todo iba en una
  sola cola, en orden: varias imágenes en espera dejaban atrás a los demás. Ahora lo chico espera,
  como mucho, a que termine lo que ya va saliendo.
- **El comando que sugiere Agmen para borrar una clave guardada ya sirve tal cual**: lleva tu
  archivo (`agmen run mi_robot.toml --forget-key robot`). Antes salía sin él, y solo servía si tu
  archivo se llama `robot.toml` y estás en su carpeta.
- **`agmen gen --check-files` sugiere el comando con tus `--cpp` y `--python`.** Antes salía sin
  ellos.
- **Las rutas con espacios salen con comillas en esos comandos**, para copiarlos y pegarlos. En
  Windows, si una parte lleva comillas dobles, Agmen dice que no puede dar el comando entero.
- **El panel ya no borra un U+FEFF (un carácter que no se ve) al principio de un texto** de un
  mensaje. Ahora lo conserva, igual que Python.
- **Con `agmen run`, dos avisos de un nodo que salen a la vez ya no quedan pegados en una línea.**
  Antes, si dos hilos escribían al mismo tiempo, salía el texto de los dos junto y luego una línea
  vacía. Ahora cada línea sale en una sola escritura, en Python y en C++. Todavía se pueden mezclar
  las líneas de más de 4096 bytes, el último renglón de un `print` de varios renglones, y en Python
  lo que se imprime antes de importar `agmen` o en un nodo que no lo importa. En Windows, tampoco
  quedan protegidos los procesos que lance el nodo; y si un nodo que no importa `agmen` lanza con su
  propio tubo un Python que sí, lo que ese imprima sin salto de línea sale más tarde; si además espera
  una respuesta por su entrada, puede no salir nunca. Qué hacer: `print("> ", end="", flush=True)`. En Python,
  un texto sin salto de línea al final (`print(x, end="")`) sale con el siguiente salto, con
  `flush=True` o al terminar; si el nodo muere de golpe (`os._exit`, una señal), se pierde.
- **Cerrar una grabación ya no avisa "la grabación sigue abierta" si tu programa ya no usa nada de
  ella.** Podía pasar, muy de vez en cuando, si algo que ya nadie usaba seguía en la memoria de
  Python (visto con Python 3.12.16). Ahora se suelta eso primero.
- **`agmen export vuelta1.mcap --parquet datos/ /imu` ya no da "unrecognized arguments"** en Python
  3.12.3, el de Ubuntu 24.04. En `agmen export`, `play`, `record` y `gen`, los topics (o los archivos)
  pueden ir antes o después de las opciones. Lo que sigue dando ese error es ponerlos después de una
  opción y de un `--` (`agmen export vuelta1.mcap --parquet datos/ -- /imu`) en Python 3.11 y 3.12.3, y en
  cualquiera si ya había otro topic antes de la opción: quita el `--`.
- **Una grabación con el índice del final dañado ya no contesta mal sin avisar.** Antes, un
  índice con un número cambiado podía saltarse bloques enteros, y faltaban mensajes o topics sin
  que nadie lo dijera. Ahora Agmen comprueba ese índice. Si está dañado, no lo usa: lee el archivo
  de principio a fin y lo avisa una vez, también en el panel ("⚠ índice dañado"). En ese caso,
  `Recording.complete` es `False`.
- **`agmen info --reparar` ya no puede borrar mensajes buenos.** Antes escribía encima de la
  grabación aunque no la hubiera podido leer entera, y terminaba con "✓ índice reescrito": a una
  comprimida con zstd, sin el paquete `zstandard`, le quitaba todos los mensajes; a una con un
  bloque dañado en medio, todo lo que iba después; y a una que se seguía grabando, todo lo que
  llegaba desde entonces. Ahora no toca el archivo (mira "Cambiado").
- **Una parte dañada ya dice qué archivo, desde qué hora y qué hacer.** Antes, `agmen play`,
  `agmen export`, `agmen run --play`, `Recording`, `Frames` y el panel decían solo "el chunk está
  dañado (CRC)".
- **Abrir una grabación comprimida sin su paquete ya da siempre el error que dice cuál
  instalar.** Antes, si además estaba cortada, parecía que no traía mensajes.
- **Una grabación sin índice y con una parte dañada ya lo avisa al abrirla**, con `agmen play`,
  `agmen run --play`, `agmen export`, `agmen web`, `Recording` y en el panel: hasta qué hora se
  lee y cómo rescatar lo demás. Antes se detenían ahí sin decir nada.
- **Un hueco de ceros en una grabación (se fue la luz) ya no se lee como un bloque vacío.** Si
  empezaba en el encabezado de un bloque, sus mensajes faltaban sin que nadie lo dijera; ahora
  ese bloque está dañado, también en el panel.
- **Un `robot.toml` con BOM** (lo guarda así el Bloc de notas de Windows) ya carga. Antes
  decía `no es TOML válido`.
- **Un `robot.toml` guardado en UTF-16** dice cómo guardarlo en UTF-8. Antes salía
  `'utf-8' codec can't decode byte 0xff`.
- **Un nodo recién abierto ya no recibe los mensajes de otro topic.** Si un nodo muere sin
  despedirse y el sistema le da su puerto a otro `Subscriber`, los publicadores del topic
  viejo seguían mandando ahí hasta 3 s. Si el tipo era otro, el nodo nuevo se detenía con
  `TIPO INCOMPATIBLE`; si era el mismo, los recibía como si fueran suyos. En Python y C++.
- **Un nodo que se reinicia en el mismo puerto ya no recibe cada mensaje dos veces.** Si
  moría sin despedirse, el hub guardaba el registro viejo 3 s, con la misma dirección que el
  nuevo. Ahora el hub quita el viejo en cuanto se registra quien tiene su puerto, y avisa a
  los publicadores. Solo lo hace si los dos registros salieron de ese mismo puerto: nadie puede sacar
  a un nodo vivo diciendo que su puerto es suyo.
- **Con varias computadoras, si una se pierde al arrancar, las demás siempre reciben la
  despedida.** Si un robot contestaba justo cuando `agmen run` lo estaba cerrando, no se le
  avisaba y sus nodos seguían corriendo hasta que el agente daba por perdida la conexión.
- **Un nodo ya no le quita el puerto al hub.** Si `AGMEN_HUB` usa un puerto de los que
  reparte el sistema (en Linux, de fábrica, del 32768 al 60999), un nodo que abría antes que
  el hub podía tomarlo, y el robot se quedaba sin topics. Con el puerto de fábrica, el 7390,
  no pasaba. En Python y C++.
- **Un nodo del robot con un nombre de más de 64 caracteres, o con un carácter que no se
  ve, nunca arrancaba en un robot de dos computadoras.** El agente cortaba a 64 caracteres
  el nombre que le mandaba la laptop y le cambiaba los caracteres que no se ven, así que no
  coincidía con el de su robot.toml, y rechazaba siempre la sesión.
  Ahora los nombres se comparan tal cual. El tope es de 1 024 caracteres y no se admite
  U+0000: un nombre así se rechaza con un error que dice cuál es.
- **El hub ya no se atrasa si le llegan muchos mensajes grandes y mal hechos.** Leer uno de
  18 KB le costaba 1.4 ms; con mil por segundo se le llenaba el búfer y el sistema tiraba los
  mensajes de los demás. Ahora cuesta unas 20 veces menos. Ya pasaba en la 0.14.0.
- **El `[[mux]]` ya no se queda sordo en un robot de dos computadoras.** Antes, 1 o 2 s
  después de conectarse las dos, el mux decía "nadie manda" y no volvía a recibir nada, ni
  siquiera de un nodo de su misma computadora; reiniciarlo no ayudaba. Ya pasaba en la 0.14.0.
- **Un nodo del robot que manda comandos sin parar a una entrada del `[[mux]]` ya no le quita
  el turno a la entrada de más prioridad.**
- **El mux ya no calla cuando el hub rechaza su salida.** Antes, el rechazo del hub a la
  salida (por ejemplo, con una lista distinta a la de `robot.toml`) no pasaba por el aviso
  del mux: no decía qué hacer y no se contaba como descartado. Ahora el mux avisa una vez
  por segundo como mucho, con el texto del hub sin caracteres de control; dice qué hacer
  como posibilidades (`agmen mux` a mano: pasar `--names` con la lista en ese orden; si lo
  lanzó `agmen run`: si el hub que ya corría es de otro `robot.toml`, reiniciar el robot; si
  otro nodo del topic declara otra lista o usa otro tipo, corregir ese nodo), y cuenta los
  comandos descartados.
- **`agmen play` ya no calla cuando el hub rechaza un topic.** Antes, si el hub
  rechazaba un topic (por ejemplo, `agmen play` sin lista a un topic con `require_names`),
  los mensajes se contaban como reproducidos y no se decía nada. Ahora lo dice una vez
  por topic, con qué hacer; no cuenta esos mensajes como reproducidos y sale con código
  1 si de algún topic no salió nada. Vale para cualquier rechazo del hub, no solo para
  `[[joints]]`. Si el hub no contesta, espera como mucho 1 s de más en total, no por cada topic.
- **Un datagrama con bytes que no son UTF-8 tras leer sus `%XX`** (por ejemplo,
  `%FF`) dejaba sordo al hub. Ahora es un error de esa línea, y el resto se atiende.
- **Una línea mala del hub ya no tira el datagrama entero**, y el nodo ya no se
  queda sin saberlo: el hub lee cada línea por su cuenta, y si trae un `id=`
  legible, le contesta `error` a quien la mandó. Ver `docs/PROTOCOLO.md`.
- **Un error inesperado al atender una línea ya no mata el hilo del hub**, y ya no se
  le contesta `error` al nodo (eso lo detenía con `HubRejected` por un error de Agmen
  que no era suyo). El hub lo dice en su log, con el archivo y la línea de Agmen, la
  primera vez y luego "pasó K veces más" como mucho cada 60 s; las demás líneas del
  datagrama se atienden y el nodo sigue. Ver `docs/PROTOCOLO.md`.
- **Un registro que no cabe en un datagrama ya da un error claro al crearlo**: un
  `Publisher` o `Subscriber` de topic, con o sin `names`, revisa antes de abrir nada que
  su línea de registro quepa en 65 507 bytes. Si no cabe, dice cuánto mide, qué parte
  ocupa más (el nombre del nodo, el esquema o `names`) y qué hacer. Antes, el registro
  no salía y se veía "no hay un agmen hub en esta máquina". Python y C++ dicen lo
  mismo.
- **`names=` con un `set`, `frozenset` o `dict` da `TypeError`** en lugar de aceptar un
  orden que no existe: el orden es lo que el hub compara. Lista y tupla valen.
- **Un nombre de nodo con bytes que no son UTF-8, en Python puro**, da un error claro
  en español que dice qué campo es y cómo arreglarlo (por ejemplo, `AGMEN_NODE` con
  una codificación que no es UTF-8), en lugar de un `UnicodeEncodeError` en inglés.
- **El puente entre computadoras dice una vez cada motivo de rechazo por topic**, y
  ya no una vez por id de endpoint. Antes, un nodo de otra computadora que se cae y
  vuelve en bucle (con un id nuevo cada vez) llenaba la lista de avisos ya dichos, y
  el puente dejaba de decir cualquier aviso nuevo.
- **`agmen play` dice cuántos mensajes salieron antes de que el hub contestara** (RFC 0013
  §5.1, B6). Antes se contaban como reproducidos sin decir nada. Ahora lo dice una vez por
  topic, con qué hacer.
- **Un comando de tamaño o `encoding` equivocado ya no se queda con el mando del mux.** Un
  `JointCommand` de otro tamaño, o que no viene en compact, se descarta como error y no
  toma ni sostiene el mando. El primero de cada entrada se avisa siempre, con los bytes que
  llegaron y los que se esperaban.
- **Un topic o un nombre de computadora con salto de línea al final ya no se acepta en
  Python**, como ya pasaba en C++. Antes `"/patas/cmd\n"` pasaba la revisión.

## [0.14.0] — 2026-12-24

**Simulación y real, y nodos en varias computadoras.** Implementa el
[RFC 0011](docs/rfc/0011-sim-real-y-varias-computadoras.md) con las opciones
recomendadas (D1–D10 = a): perfiles en `robot.toml`, un mundo de MuJoCo de
ejemplo, `agmen agent` en cada computadora, los topics entre computadoras de la
misma red, la prueba de red antes de arrancar, los relojes medidos (no
corregidos) y un banco para medir la latencia y los MB/s entre dos computadoras.

Los objetos de Agmen en Python se pueden usar desde varios hilos a la vez
(`Publisher`, `Subscriber`, `RawPublisher`, `RawSubscriber`, `Node` y
`agmen.clock`). Tutorial, capítulo 12, sección 9.

También salen los primeros mensajes estándar (`Pose`, `Twist`, `Odometry`,
`Imu` y otros) y `= nan` como valor por defecto: el bloque 1 del
[RFC 0013](docs/rfc/0013-mensajes-estandar-y-marcos.md), sin el mapeo de esos
mensajes a Foxglove, que llega con los marcos en la 0.15.0. Los marcos de
referencia y las articulaciones también llegan en la 0.15.0.

**Lo que más fácil rompe código** (la lista completa está en "Cambiado"):

- `POST /api/teleop` exige `left` y `right`.
- `[[mux]]` descarta el mensaje entero si un campo numérico es NaN o infinito, y no reenvía nada hasta conocer el tipo.
- Después de un `fork()` (o `multiprocessing` con `fork`), el hijo no puede usar los objetos del padre: hay que crearlos de nuevo.
- `.agmen`: ya no acepta `inf`, `-inf`, `-nan` ni números que no caben en `f32`; y si importa `agmen/msgs.agmen` no puede definir un tipo llamado como uno estándar.
- Al salir del programa, en *otros* hilos, `receive()` regresa `None`, aunque no le hayas puesto límite.
- C++: `announced()` devuelve una copia, no una referencia `const&`.

### Agregado
- **Perfiles en `robot.toml`** (RFC 0011 §3.2): `profile = "real"`, `"sim"`,
  `"replay"` o un nombre propio (`"mesa"`) en `[[node]]`, `[[mux]]` y
  `[[topic]]`. Sin `profile`, corren en todos. Un perfil puede ser una lista
  (`profile = ["real", "mesa"]`). Dos nodos pueden llamarse igual si nunca
  corren juntos (una `imu` real y una `imu` falsa).
- **`[profile.X]`** con `clock`, `web`, `record` y `local`: cada una reemplaza
  la de arriba, solo en ese perfil. `local = true` hace que todo el perfil corra
  en esta computadora y se ignora `machine` (en la terminal, lo dice).
- **`[robot] profile`**: el perfil por defecto de `agmen run`. Por omisión,
  `real`.
- **Banderas de `agmen run`**: `--sim` (lo mismo que `--profile sim`, con el
  reloj de simulación sin escribir `[clock]`) y `--profile PERFIL`.
- **Letrero del perfil**: la terminal dice `perfil sim · reloj de simulación
  (×1) · no corren: …` cuando el perfil no es `real` o hay nodos que no
  corren. El panel muestra en grande SIMULACIÓN, REPRODUCCIÓN o PERFIL X;
  `/api/state` trae `profile` y `playing`.
- **Avisos y errores con sugerencia**: un perfil que no existe (con la lista
  de los conocidos), un error de dedo (`profile = "rael"` → `¿Quisiste decir
  'real'?`), `--skip` de un nodo de otro perfil (aviso), `--sim` con `--play`
  (error) y el perfil `replay` sin `--play` (error).
- **`perfil` en las grabaciones**: `agmen run --record` lo guarda en
  `agmen.grabacion`, y `agmen info` lo muestra. `agmen record` suelto no lo
  escribe. Las grabaciones sin el campo se leen igual.
- **El mundo de MuJoCo** (RFC 0011 §3.3, `examples/sim/`): el robot del
  tutorial con física, como un nodo más con `profile = "sim"`. Publica `/imu`
  (100 Hz) y `/camara` (`Imagen` de 320 × 240, 15 fps), y escucha `/cmd`, igual
  que el hardware. `agmen run examples/tutorial/robot.toml --sim` lo corre; el
  cerebro, el mux y el panel no cambian. El mundo sigue al reloj de Agmen, así
  que la pausa, el paso y la velocidad del panel funcionan.
  - Cuatro archivos: `mundo.py` (el nodo), `fisica.py` (la clase `Mundo`, sin
    Agmen), `camara.py` (la cámara) y `ver.py` (la ventana de `--ver`).
  - `--ver` abre la ventana de MuJoCo. Sin pantalla, avisa y sigue.
  - Sin OpenGL, el mundo sigue sin cámara y lo dice en una línea.
  - La clase `Mundo` (`fisica.py`) se puede usar sola, sin Agmen (pensada para
    entrenar IA).
- **`agmen[sim]`**: extra de `pip` que trae MuJoCo (`mujoco>=3.2.7`).
- **Capítulo 17 del tutorial**: el mismo robot en simulación y en el mundo
  real.
- **`[[machine]]` y `machine` en `robot.toml`** (RFC 0011 §3.4, parte 3a):
  `[[machine]]` declara una computadora del robot con `name` y `host` (IP o
  nombre, con `:puerto` opcional; por defecto 7391). `machine = "nombre"` en un
  `[[node]]` o un `[[mux]]` dice en cuál corre. Los nombres de `[[machine]]`
  son únicos, y dos `[[machine]]` no pueden tener el mismo `host`. Un nodo sin
  `machine` corre donde corres `agmen run`, como antes.
- **Qué funciona con `machine`**: `agmen run` decide si cada `[[machine]]` es
  esta computadora (una de sus IP, o loopback) y lo dice en la terminal
  (`es esta computadora; sus nodos corren aquí`). Si lo es, sus nodos arrancan
  aquí. Un nombre que no resuelve en 1.5 s se toma como otra computadora, y el
  aviso pide poner la IP en `host`.
- **`agmen agent`** (RFC 0011 §3.4, parte 3b): en la computadora del robot,
  `agmen agent robot.toml` escucha en el puerto de su `[[machine]]` (7391 por
  defecto) y arranca solo los nodos de **su** `robot.toml` que dicen `machine`
  de esa computadora. Imprime su clave (`xxxx-xxxx-xxxx`). Opciones: `--machine
  NOMBRE` (si el archivo tiene varias `[[machine]]` aquí), `--port N` y
  `--new-key`.
- **La clave**: se crea la primera vez y se guarda en la carpeta de Agmen del
  usuario (`agent.key`, solo legible por su dueño). Nunca va en `robot.toml`.
  Laptop y agente se prueban que tienen la misma clave sin enviarla (PBKDF2 y
  HMAC). El protocolo `agmen-agent/1` está en
  [`docs/PROTOCOLO.md`](docs/PROTOCOLO.md).
- **`agmen run` se conecta con cada agente** antes de arrancar nada (ni hub, ni
  `before`, ni nodos locales). Si una conexión falla, no arranca nada, sale con
  código 2 y dice qué hacer. La primera vez pide la clave en la terminal, o la
  toma de `AGMEN_AGENT_KEY`. Ctrl+C (y Ctrl+D en Linux) al pedir la clave
  cancela sin arrancar nada, con código de salida 130. Solo guarda en
  `keys.toml` la que escribiste a mano, y únicamente después de una conexión
  aceptada.
- **`agmen run --forget-key NOMBRE`**: borra la clave guardada de una
  `[[machine]]` y sale.
- **Logs y Ctrl+C con nodos remotos**: los logs de los nodos de otra
  computadora llevan el prefijo `robot/motor │`. Ctrl+C en la laptop detiene
  los nodos de todas las computadoras.
- **Reconectar tras un corte** (RFC 0011 §3.4, parte 3c): si se corta el WiFi, el
  agente da 10 s de gracia (sus nodos siguen) y `agmen run` reintenta solo hasta
  Ctrl+C. Si la laptop vuelve a tiempo, nada se reinicia y los logs que se
  perdieron llegan. Si vuelve tarde, los nodos de esa computadora ya están
  detenidos y ninguno arranca solo; la laptop lo dice y se puede arrancarlos
  desde el panel.
- **Cerrar el agente a propósito**: Ctrl+C o SIGTERM en `agmen agent` detienen
  sus nodos al momento, y la laptop lo dice (`cerraron agmen agent allá`) en vez de
  esperar 10 s. Protocolo: `adios` del agente (ver `docs/PROTOCOLO.md`).
- **Panel con varias computadoras**: una línea por computadora (`aquí`,
  `conectado`, `sin conexión` con cuántos segundos de gracia quedan), los nodos
  de otra computadora como `robot/motor`, y sus botones apagados cuando no hay
  conexión, con el motivo en el texto del botón.
- **`agmen agent --show-key`** imprime la clave guardada y sale. Cuando la salida
  no es una terminal (un servicio), el agente no escribe la clave en el log: dice
  dónde está guardada.
- **Servicio de arranque**: `examples/tutorial/agmen-agent.service`, una unidad
  de systemd de ejemplo (usuario normal, reintentos que no se rinden, tiempo para
  despedirse).
- **Protocolo `agmen-agent/1`, parte 3c**: `sesion_ok` trae `sesion` y `gracia`;
  nuevos `reanudar` y `reanudar_ok` (con los `log` que la laptop no tenía); el
  `adios` del agente; `sesion_error` `sesion` y `ocupado` con los segundos que
  quedan. El agente guarda 2 000 líneas de log (1 MiB) para reanudar.
- **Topics entre computadoras, parte 4a (RFC 0011 §3.5): la base, sin encender**.
  El hub `agmen-hub/1` gana la operación `red` (modo red: `peers=nombre@ip`, que se
  repite cada 2 s y caduca a los 6 s), `pong red=1`, `ok … peers=`, `sub … net=1` y
  las entradas de otra computadora (`sub` y `pub` con `machine`; `addr` en `sub`),
  con sus reglas de aceptación. `query` (`state`) lleva `machine` y `net`. Los dos
  núcleos (C++ y Python) escuchan en la red solo cuando su hub se lo dice, aceptan
  datos solo de las computadoras declaradas, y mandan a otra computadora (UDP los
  chicos, TCP los grandes, sin memoria compartida). Contadores nuevos: `rejected`
  (datos o control que no vienen de una computadora declarada o de su hub) y
  `unreachable` (destinos de otra computadora que no se alcanzan).
  `RawPublisher` (el del `[[mux]]`) ya manda a otra computadora igual que un
  Publisher. En la 4a, un topic todavía no cruzaba entre computadoras: eso llegó con
  la parte 4b (abajo); la vista en herramientas y panel, con la 4c. Protocolo en
  `docs/PROTOCOLO.md` ("Topics y hub: `agmen-hub/1`").
- **Topics entre computadoras, parte 4b (RFC 0011 §3.5, §8 y §9): el puente**.
  `agmen run` (en la laptop, uno por cada agente conectado) y `agmen agent` (en el
  robot) pasan las tablas de sus hubs por la conexión firmada `agmen-agent/1`, cuando
  las dos dicen `tablas`. Mientras la conexión está confirmada, cada lado enciende el
  modo red de su hub, manda sus endpoints locales y registra los del otro como
  entradas de otra computadora (ids `<computadora>.<id>`, con la IP que ve el
  receptor). Así un topic cruza de verdad entre la laptop y cada robot, sin configurar
  nada, y sin reiniciar nodos al reconectar. `agmen-agent/1` gana `tablas` (capacidad),
  `desde` en `sesion`, `sin_tablas` en `sesion_ok`/`reanudar_ok` cuando el agente no
  hace el puente, y el mensaje `tablas` (partes de como mucho 100 endpoints y 48 KiB;
  1 000 endpoints y 1 MiB por tabla). `agmen-hub/1` gana `solo=` en un `sub` de otra
  computadora, y `state` se reparte en varios datagramas (`parte i= de= n=`, de como
  mucho 32 KiB) cuando no cabe en uno; `query` atiende una por datagrama, con topes de
  16 MiB en total y 4 MiB por dirección. En simulación o reproducción, en el robot
  solo cruzan los nodos que arrancó el agente: los demás se avisan una vez. Con dos
  robots, los topics no cruzan entre ellos: `agmen run` lo avisa una vez por topic. Si
  un lado no dice `tablas`, no hay puente, y se dice una vez. Los dos cambios son
  añadidos: quien no los conoce sigue como antes. Protocolo en `docs/PROTOCOLO.md`
  ("El puente de topics"). La prueba de red y lo visible en herramientas y panel llegaron
  con la parte 4c (abajo).
- **La prueba de red, parte 4c (RFC 0011 §3.5 y §6, reto 2)**: antes de arrancar nada,
  `agmen run` prueba el paso de los topics con cada robot, en los dos sentidos, por UDP
  (mensajes chicos) y por TCP (mensajes grandes). Son cuatro comprobaciones por robot. Si
  alguna falla al conectar, no arranca nada: ni los nodos de la laptop, ni el `[robot] before`
  ni el hub de los robots (su agente espera la prueba antes de preparar nada). Despide a los
  agentes y sale con código 2. El mensaje dice qué computadora no recibe de cuál, por dónde
  (UDP, TCP o los dos) y qué hacer según su sistema (Windows, Linux o macOS). Al reconectar
  tras un corte, la prueba solo avisa: nada se detiene. Solo se hace cuando hay puente (los
  dos lados con `[hub]`) y los dos la saben hacer. Con varios robots, las pruebas van a la
  vez, y ningún robot recibe la orden de arrancar hasta que pasan todas. En Windows, avisa
  antes de la primera prueba que Windows puede preguntar por el firewall. Un límite: la
  prueba la hace Python, así que un nodo en C++ puede seguir bloqueado en Windows aunque la
  prueba pase; Agmen lo dice una vez.
- **`agmen run --no-net-check`**: se salta la prueba de red, con un aviso en rojo de que se
  saltó y de que, si un firewall bloquea los topics, Agmen no lo va a decir.
- **De qué computadora es cada topic (parte 4c, RFC 0011 §3.5)**: `agmen topic list` gana la
  columna `publica` (las computadoras que publican cada topic; `aquí` es esta). `agmen topic
  info` dice `· aquí` o `· en <computadora>` en cada emisor y receptor. `agmen node list`
  gana la columna `computadora`. Sin otras computadoras, la salida es la de antes, byte a
  byte. `/api/state` trae `publishers_at` y `subscribers_at` en cada topic, y el panel
  muestra una etiqueta (`robot → laptop`) cuando `robot.toml` tiene `[[machine]]`.
- **`scripts/maquinas_smoke.py` en el CI** (RFC 0011 §6, reto 9): dos "computadoras" en los
  tres sistemas, con `examples/tutorial/robot_dos.toml`. En Linux (x86-64 y ARM64), son
  espacios de nombres de red y de montaje, con su propio `/dev/shm` del kernel: el mismo
  aislamiento de un contenedor, sin imágenes. Ahí el modo `aislado` es obligatorio, y si no
  se puede, el script falla diciendo qué faltó. Fuera del CI, el script usa dos IP de
  loopback (`127.0.0.1` y `127.0.0.2`, con `AGMEN_SHM=0`), salvo que se pida
  `AGMEN_SMOKE_MODO=aislado`. Comprueba la prueba de red, que los nodos corren en el robot,
  los topics en los dos sentidos, un mensaje grande y, en el modo aislado, el firewall con
  UDP bloqueado (si hay `iptables` o `nft`), y que Ctrl+C detiene todo.
- **Protocolo `agmen-agent/1`, parte 4c**: la capacidad `"sonda": 1` (junto a `tablas`), y los
  mensajes `sonda_espera`, `sigue`, `sonda`, `sonda_ok` y `sonda_fin`, más el `sesion_error`
  `sonda`. Son añadidos: quien no los conoce sigue como en la 4b. Formato en
  `docs/PROTOCOLO.md` ("La prueba de red").
- **Capítulo 18 del tutorial**: la sección 10, "La prueba de red: el firewall"; la de topics
  muestra la columna `publica`, `topic info`, `node list` y la etiqueta del panel.
- **Lo que todavía no existe**: sincronizar los relojes entre computadoras (nivel 11; el
  bloque 5 solo los mide y avisa). Dos robots no se pasan topics entre sí. Una laptop a
  la vez por agente.
- **Capítulo 5 del tutorial, sección 7**: resumen de `[[machine]]`, qué corre en
  cada computadora y por qué el hardware va con `profile = "real"`.
- **Capítulo 18 del tutorial, "Un robot, varias computadoras"**: el recorrido de
  dos computadoras con `robot_dos.toml`, la clave, el agente como servicio y qué
  pasa cuando se cae el WiFi, con salidas reales de las pruebas. Desde la parte 4b, su
  sección 10 explica los topics entre la laptop y la Pi (sin salidas de prueba aún).
- **Los relojes de las dos computadoras** (bloque 5, RFC 0011 §3.6): `agmen run` mide cada
  2 s la diferencia entre el reloj de la laptop y el de cada robot, con las cuatro marcas
  de tiempo de NTP. Solo se mide y se avisa: ningún `t_data` cambia.
  - **Avisos**: en sesión real, `agmen run` avisa cuando la diferencia pasa de 10 ms, con
    qué hacer (chrony en Linux o Raspberry Pi, `w32tm /resync` en Windows); dice cuando
    vuelve a estar bien (menos de 8 ms) y recuerda cada 10 minutos mientras siga mal. En
    simulación y reproducción no avisa, y no corrige nada.
  - **`agmen node list`** muestra una línea por computadora (`robot: reloj +2.1 ms
    (±0.6)`), o «sin medir» con su motivo. Sin otras computadoras, la salida es la de
    siempre. En simulación dice `(no afecta en sim)`.
  - **El panel** muestra el reloj de cada computadora, en rojo y con qué hacer si está
    corrido. Las latencias de un topic que sale de otra computadora se corrigen con la
    diferencia en sesión real; si no se pueden corregir, se marcan `(sin corregir)`.
  - **`agmen record`** guarda en un registro de metadatos aparte, `agmen.relojes`, un
    resumen por computadora (diferencia al empezar y al terminar, mínima, máxima,
    incertidumbre y muestras). Se escribe al cerrar cada archivo, y solo si hubo alguna
    medición de otra computadora; `agmen.grabacion` no cambia. `agmen info` lo muestra.
    Formato en `docs/PROTOCOLO.md`.
  - **Protocolo**: `agmen-agent/1` gana la capacidad `"relojes": 1` y las claves `reloj` de
    `ping` y `pong`; `agmen-hub/1` gana `relojes=` y `modo=` en `red`, y la línea `maq` en
    `state`. Todo es añadido: un lado anterior sigue funcionando y la medición queda «sin
    medir». Formato en `docs/PROTOCOLO.md`.
  - **Capítulo 18 del tutorial, sección 12**: los relojes de las dos computadoras, para
    estudiantes.
- **Banco de medición entre dos computadoras** (RFC 0011 §7, punto 7):
  `bench/dos_computadoras.py` mide, entre la laptop y el robot, la ida y vuelta de
  un mensaje (mediana y p99) y los MB/s y mensajes/s de ida, de 64 B a 6 MiB, con su
  tabla al final. Se corre con `bench/dos_computadoras.toml`: `agmen agent` en la
  Raspberry Pi y `agmen run` en la laptop. `--local` lo prueba en una sola máquina
  (dos IP de loopback; sus números no son de una red), y `--rapido` mide solo 64 B,
  el máximo de UDP y 1 MiB, con menos muestras. Capítulo 18 del tutorial, sección 13.
- **Varios hilos sobre el mismo objeto** (Python, con el núcleo de C++ y con
  Python puro): cualquier método o propiedad pública de los objetos de arriba
  se puede llamar desde varios hilos a la vez sin que el programa se caiga,
  se corrompa o se cuelgue. Varios `publish()` a la vez: cada mensaje sale
  entero, una vez, con su `seq`. Varios `receive()` a la vez: se turnan y cada
  mensaje lo recibe un solo hilo.
- **`close()` desde otro hilo**: regresa en menos de 1 s aunque haya hilos
  dentro de `receive()` o `publish()`. Esos hilos reciben `RuntimeError` con
  "ya se cerró". Al regresar, el puerto de un `Subscriber` ya está libre; si
  un hilo atorado no lo deja libre a tiempo, `close()` lo avisa por stderr.
- **Pruebas**: `python/test_hilos.py` (batería de estrés por objeto, con los
  dos núcleos) y `tests/test_hilos.cpp` (ctest `hilos`).
- **ThreadSanitizer**: opción de CMake `AGMEN_TSAN` y un trabajo nuevo en el
  CI que corre la batería con TSan.

- **`fork` y `multiprocessing`** (tutorial, capítulo 12, sección 10): la regla
  de los objetos heredados, el error que verás y un ejemplo que corre.
- **Pruebas del `fork`** (`python/test_fork.py`): el hijo que cierra, suelta o
  termina no toca al padre; la memoria compartida sigue; usar un objeto heredado
  da el error claro; el hijo que crea los suyos habla con el padre. Corre con los
  dos núcleos.
- **Mensajes estándar chicos** (RFC 0013 §3.2 y §3.3) en `agmen/msgs.agmen`, con
  su código de C++ (`agmen::msgs`) y de Python (`agmen.msgs`): `Vector2`,
  `Vector3`, `Quaternion`, `Pose`, `Transform`, `Twist`, `Odometry`, `Vector3f`,
  `Quaternionf` e `Imu`. Son de tamaño fijo, van en `compact` y no llevan texto
  ni marca de tiempo: el instante es el `t_data` del sobre. Unidades SI, ángulos
  en radianes, x al frente, y a la izquierda y z arriba. Miden 16, 24, 32, 56, 56,
  48, 104, 12, 16 y 40 bytes. `ImuSample` y `MotorCommand` no cambian.
- **`= nan` como valor por defecto** en los campos `f32` y `f64`, sueltos y en
  arreglos (`f32 x = nan`, `f64[3] p = nan`). El valor por defecto no viaja ni
  cambia el `schema_id`. `Quaternionf` y la orientación de `Imu` empiezan así:
  lo que no se mide no se inventa. Un mensaje que lleva un NaN no se compara con
  `==`: en C++ nunca es igual a nada, ni a sí mismo; en Python dos mensajes
  distintos con NaN nunca son iguales (`Imu() == Imu()` da falso). Lo mismo
  `a == a` (el mismo objeto) y `copy.deepcopy(a) == a`: dependen de la versión
  de Python (en 3.11 y 3.12 dieron verdadero; en 3.13, el segundo dio falso), así
  que no cuentes con ello. Para saber si algo no se midió, usa `math.isnan`
  (Python) o `std::isnan` (C++). Para comparar dos mensajes enteros, compara sus
  bytes con `encode_payload()` (en C++ escribe en un `agmen::wire::Bytes`).
- **El cuaternión sin adivinar** (RFC 0013 §3.2): `Quaternion.wxyz()` y
  `Quaternion.from_wxyz(...)` (también en `Quaternionf`) en Python;
  `agmen::msgs::wxyz()` y `from_wxyz()` en `<agmen/geometry.hpp>` en C++. Sirven
  para MuJoCo, que pone `w` primero. Solo cambian el orden: no normalizan.
- **Grabaciones**: `agmen.Recording` devuelve los tipos estándar como sus clases
  de `agmen.msgs` (por ejemplo, `/imu` da `agmen.msgs.Imu`).
- **Vectores de prueba compartidos** (`tests/vectors/estandar.txt`): C++, Python
  (con el núcleo de C++ y con el de Python puro) y `agmen.js` del panel los
  prueban con los mismos vectores, NaN incluidos.
- **`scripts/estandar_smoke.py`**: C++ ↔ Python por el hub, `echo`, grabar,
  reproducir y exportar, con NaN. Corre en el CI de Linux x86-64, Windows y Linux
  ARM64.
- **Tutorial**: la sección de `= nan` en el capítulo 11 y la de los mensajes
  chicos en el capítulo 14, con un ejemplo que se corrió. El capítulo completo de
  convenciones y mensajes estándar llega con el bloque 7 del RFC.

### Cambiado
- **La terminal de `agmen run` conserva lo más nuevo.** Cuando las líneas llegan más
  rápido de lo que la terminal las escribe, se descartan las más viejas de la cola y
  entran las nuevas (antes se descartaban las que llegaban, y se perdía el final de
  las ráfagas). Los avisos de Agmen y los errores nunca se descartan. El aviso
  `… N líneas no cupieron en la terminal (están en el panel web)` sale antes de las
  líneas que sí cupieron, como antes. El orden de las líneas no cambia.
- **En Windows con Python 3.12 o anterior, el reloj de Agmen en modo real lee la hora del
  sistema con resolución fina.** Antes, la hora de los nodos en Python puro avanzaba de
  ~15.6 ms en ~15.6 ms. Ahora se lee `GetSystemTimePreciseAsFileTime` (100 ns), el mismo
  reloj del sistema que ya usaban los nodos de C++ y Python 3.13. Si no se puede leer,
  Agmen lo dice una vez y sigue con la hora de siempre.
- **Con la prueba de red, el robot espera antes de preparar nada** (parte 4c, RFC 0011 §5):
  cuando la laptop y el agente hacen la prueba (con puente), el agente no corre su
  `[robot] before` ni arranca su hub hasta que la laptop diga `sigue`. Antes, esto corría al
  conectar. Con agentes o laptops anteriores, o con `--no-net-check`, todo sigue como antes.
- **Al perder una computadora, `agmen run` ya no se detiene**: los nodos de esa
  computadora pasan a `sin conexión` (sin perder su último estado), las órdenes
  sobre ellos se rechazan diciendo por qué, y los demás nodos siguen. Antes, la
  parte 3b detenía todo y salía con error.
- **`agmen run` con nodos en otra computadora** ya no sale con el error de la
  parte 3a: se conecta con `agmen agent` (ver arriba). Si el agente no contesta,
  la clave es mala o los `robot.toml` no dicen lo mismo, sale con código 2, no
  arranca nada y dice qué hacer.
- **El robot del tutorial usa perfiles.** `imu` y `motor` son
  `profile = "real"`, y `mundo` es `profile = "sim"`. Por eso `agmen run
  examples/tutorial/robot.toml` imprime `no corren: mundo (perfil sim)`, y
  `--sim` no arranca el motor.
- **Al salir del programa, los hilos propios ven un cierre.** Desde que el
  programa empieza a salir, en *otros* hilos: `publish()` no manda y regresa
  `False`; `receive()` regresa `None`, aunque no le hayas puesto límite;
  `spin()` y `spin_for()` regresan; crear un `Publisher` o `Subscriber` lanza
  `RuntimeError`; y las funciones de un `Node` ya no se llaman. Si tu hilo
  hace `while True: m = sub.receive(); usar(m.algo)`, revisa `if m is None:
  break`; si no, verás un `AttributeError` de ese hilo al terminar. Lo más
  limpio: detén tus hilos (o `node.stop()`) antes de salir. Y pon
  `daemon=True` al hilo que espera mensajes: Python espera a los hilos que no
  son daemon antes de salir, así que un `receive()` sin límite en uno de ellos
  nunca deja terminar el programa. Tutorial: capítulo 12, sección 8.
- **`--play` ya no arranca los nodos `profile = "real"`.** Usa el perfil
  `replay`: un motor no debe moverse con los datos de una grabación. Para
  correrlos, `agmen run robot.toml --play ARCHIVO.mcap --profile real`
  (con el reloj de la grabación, y `agmen run` avisa). Los `robot.toml` sin
  perfiles no cambian: `--play` arranca los mismos nodos que en 0.13.0, y
  `--skip` funciona igual.
- **Con un solo hilo, tras `close()`**: los errores son los de siempre,
  `RuntimeError` con "ya se cerró", en vez de errores del sistema.
  - `Subscriber.port` y `Subscriber.tcp_port` del núcleo puro: `OSError` pasa
    a `RuntimeError`.
  - `RawSubscriber.receive_raw()`: antes daba `None` o `ValueError`; ahora da
    `RuntimeError`.
  - `RawPublisher.send()`: antes daba `False` o `OSError`; ahora da
    `RuntimeError`.
  - `RawPublisher.set_schema()`: da `RuntimeError`.
- **`RawSubscriber` se turna entre hilos** igual que `Subscriber`.
- **`Subscriber.announced` del núcleo puro** devuelve una copia, como ya hacía
  el nativo.
- **C++**: `announced()` de `SubscriberCore` y de `Subscriber<M>` devuelve una
  copia (`std::map` por valor) en vez de una referencia `const&`. Quien guardaba
  la referencia debe guardar la copia.
- **NumPy se importa al crear el objeto**: un `Publisher` o un `Subscriber` de un
  tipo arrow (como `Imagen`), y la suscripción de un `Node` a ese tipo, importan
  NumPy al crearse, no al recibir la primera imagen. Desde un hilo con otros hilos
  ocupados, ese import podía tardar segundos. Los tipos chicos (`compact`) no lo
  importan.

- **En el hijo, usar un objeto creado antes del `fork` da un error claro.** Antes
  "medio funcionaba": el hijo le robaba mensajes al padre, publicaba con su
  identidad y con números de secuencia repetidos, y las imágenes no llegaban.
  Ahora `publish`, `receive`, `send`, `receive_raw`, `announce`, `fileno`, las
  propiedades (`seq`, `port`, `subscribers`…) y, en `Node`, `spin`, `on`, `every`
  y `publisher` lanzan:
  `RuntimeError: este Publisher es del proceso padre (pid N): después de un fork, crea uno nuevo en el hijo`
  Lo mismo para `Subscriber`, `RawPublisher`, `RawSubscriber` y `Node`. Solo
  siguen funcionando `close()`, `closed`, `repr` y salir de un `with`; en `Node`,
  `stop()`, `close()` y `now()` tampoco dan error. Un hijo de `multiprocessing`
  que recibía por un `Subscriber` heredado debe crear el suyo.
- **Lo que el hijo crea después del `fork` funciona normal**, con su propia
  identidad y su propia memoria compartida. Puede publicar hacia el padre y
  recibir de él.
- **Límites:** es para los objetos de Python. Un programa de C++ que haga
  `fork()` sigue como antes, y en Windows no hay `fork`. El hijo conserva un
  descriptor por cada socket heredado, apuntando a `/dev/null`.
- **Valores no finitos (NaN, infinito) en un actuador** (seguridad). Antes, `[[mux]]`
  dejaba pasar un comando con NaN o infinito, y `examples/tutorial/motor.cpp` lo
  recortaba con `std::clamp`, que con NaN devuelve NaN: el freno de 0.5 s no actuaba
  mientras siguieran llegando mensajes.
  - `[[mux]]` descarta todo mensaje con un campo numérico no finito, de cualquier tipo
    que pase por él. Avisa una vez por entrada (`[agmen] ⚠ mux '…': descarté un comando
    de '…' con un valor no finito (campo=valor). Revisa ese nodo.`) y cuenta los
    descartes en `no_finitos=` de su resumen. Para el actuador, ese origen es como si
    no hubiera mandado: si era el dueño, el freno por silencio actúa.
    Mientras no conoce el tipo (arrancó o se reinició después que el publicador, hasta
    el siguiente anuncio, a lo más ~1 s), no reenvía ningún comando: lo avisa una vez
    (`[agmen] ⚠ mux '…': todavía no conozco el tipo de los mensajes; …`) y los cuenta
    en `sin_tipo=`.
    El tipo lo fija el primer anuncio, no el primer paquete: antes, un dato de otro tipo
    que llegara primero dejaba al mux rechazando el anuncio bueno (y al actuador sin
    mando) hasta reiniciarlo. Un tipo distinto se descarta con un aviso por entrada que
    la nombra (`[agmen] ⚠ mux '…': la entrada '…' manda otro tipo de mensaje …`).
  - El motor del tutorial frena de inmediato ante un valor no finito, no usa ese valor
    y lo dice una vez en stderr.
  - No cambia ningún byte de la red.
- **Un `.agmen` no puede definir otro `Pose`, `Transform`, `Twist`, `Odometry`,
  `Imu`, `Vector2`, `Vector3`, `Vector3f`, `Quaternion` o `Quaternionf`** si
  importa `agmen/msgs.agmen`: ahora da error con dos salidas. Usa el estándar
  (y revisa que sus campos te sirvan; si son otros, cambia el `schema_id`) o
  cambia el nombre de tu tipo. Ojo: cambiar el nombre cambia su `schema_id`, y
  los nodos y las grabaciones que usaban el nombre de antes ya no lo reconocen.
- **Valores que el lector de `.agmen` ahora rechaza**: `inf`, `-inf` y `-nan`; un
  número que no cabe en `f32` (`1e39`); un número que no es 0 y se vuelve 0 en
  `f32` (`1e-60`); y `nan` fuera de un campo `f32` o `f64` (en un `u8`, por
  ejemplo). Un `.agmen` que los tenía deja de compilar: usa un número más
  razonable o `f64`.
- **`POST /api/teleop` exige `left` y `right`** (los scripts lo notan). Antes,
  `{}` mandaba el alto y un campo que faltaba valía 0. Ahora responde 400 y no
  se manda nada al robot. Para frenar, manda `{"left": 0, "right": 0}`.
- **Los números tienen que ser números**: el mando de manejo, la velocidad y el
  paso del reloj, y `max_hz` ya no aceptan texto (`"0.5"`, `"10"`) ni `true` o
  `false`. El panel ya no acepta JSON con `NaN` ni `Infinity`: JSON no los tiene,
  y un script de Python los manda sin avisar.
- **Los `POST` tienen tope de 1 MiB**. Un cuerpo más grande responde 413 sin
  leerse, y no se hace nada. Un cliente que manda de golpe un cuerpo muy grande
  puede ver un corte de conexión en vez del 413: el panel cierra sin leer lo que
  sobra, y eso puede borrarle la respuesta.
- **Los `POST` del panel son más estrictos con el encabezado**:
  - `Content-Length` solo puede traer dígitos: `+30` y `3_0` (antes pasaban)
    responden 400.
  - `Transfer-Encoding` (chunked) o varios `Content-Length` responden 400 y
    cierran la conexión.
  - Sin clave, la respuesta es 401; sin el encabezado `X-Agmen: 1` o con un
    `Origin` de otra página, 403. Las dos salen antes de leer el cuerpo: si lo
    traía, la conexión se cierra.
- **Topics, nodos y acciones tienen largo máximo**: un topic, un nombre de nodo o
  una acción de más de 200 caracteres se rechaza. El op `node` exige `name` y
  `action` como texto.
- **Los errores son más cortos y en español**: repiten lo que mandó el cliente,
  acotado a unos 40 caracteres; los errores de JSON dicen cerca de qué carácter
  fallaron, y cambió el texto de varios. Si un script busca un texto de error
  exacto, hay que revisarlo.
- **Los rechazos de manejo quedan en los logs del panel**: un comando de manejo
  rechazado (por WebSocket o por `POST /api/teleop`) y un mensaje ilegible o
  binario se anotan en los logs: el primero, y luego como mucho uno por segundo,
  con cuántos hubo. Un `POST` solo se anota si quien lo manda pasó la clave y el
  origen.

### Corregido
- **Latido del núcleo de Python puro**: un `Publisher` o un `Subscriber` ya no pierde su
  registro en el hub cuando el programa tiene hilos muy ocupados. Antes, el hilo de
  latido podía quedarse sin turno más de 3 s y el hub daba de baja al objeto hasta el
  siguiente latido. Ahora también late al publicar y al recibir, como el núcleo de C++.
  El periodo y los bytes no cambian.
- **Memoria compartida al salir, núcleo puro**: un `Publisher` de imágenes que no se
  cierra ya no deja sus bloques de memoria compartida ni su registro al terminar el
  programa (salida normal, `sys.exit` o excepción). Con SIGTERM o SIGKILL sigue
  quedando, como antes; la siguiente corrida los barre. Respeta `fork` y `os._exit`.
- **Windows, cierre del hub**: al cerrar, el hilo del hub ya no lanza
  `OSError: [WinError 10038]`. El hub cierra su socket desde su propio hilo
  (`Hub.close()`).
- **Windows, tablas entre computadoras**: ya no toman por propio un proceso ajeno cuando
  Windows reutiliza un identificador de proceso.
- **Pruebas**: una prueba de Ctrl+C mandaba la señal antes de que el nodo estuviera
  listo; otra tolera el ruido del reloj de Windows; `test_cierre` vuelca las pilas de
  los hilos si su Ctrl+C no termina. Ninguna prueba se omitió ni se desactivó.
- **`cmd` con la ruta de un ejecutable** (`cmd = "../venv/bin/python nodo.py"`)
  se corre tal cual, sin seguir los enlaces simbólicos. Antes acababa en el
  Python del sistema y no en el del entorno virtual. `python` a secas sigue
  siendo el Python que corre `agmen`.
- **El botón "paso" del panel** ya no cuenta como ciclos saltados ni imprime
  `⚠ every(…): N ciclos saltados…`. Los atrasos de verdad se siguen contando y
  avisando. Sin cambio en los bytes de la red.
- **El vigilante de `max_gap_ms`** ya no da la alarma falsa `'/imu' no llega`
  al dar pasos: tras cada paso, el topic tiene 0.3 s de reloj real para
  ponerse al día antes de avisar. Un topic que de verdad dejó de llegar se
  avisa como mucho 0.3 s más tarde.
- **Un programa de Python que publica ya no aborta a veces al salir** con
  `terminate called without an active exception` (pasaba con Python 3.12 y el
  núcleo de C++, desde 0.9.0): el hilo de latidos al hub ahora se detiene
  antes de que el intérprete termine. Si tu programa publica o recibe desde un
  hilo propio, al salir ese hilo ya no publica ni recibe (ver *Cambiado*).
- **Un programa con hilos propios ya no aborta al salir** con
  `terminate called without an active exception` (Python 3.12 y el núcleo de
  C++, desde 0.9.0). Pasaba cuando un hilo que publicaba, recibía, giraba un
  `Node` o avisaba estaba dentro de agmen mientras el intérprete terminaba.
  Ahora agmen declara el cierre antes de que Python empiece a apagarse y
  espera hasta 2 s a lo que ya estaba dentro. Si no termina, sale **una**
  línea de aviso que dice cuánto esperó, qué quedó corriendo y qué hacer; el
  programa sale igual, con su código de salida.
  - Límites: en Linux (glibc), una función de un `Node` que tarda más de 2 s
    al salir se queda detenida y el programa sale limpio. En Windows y macOS
    puede terminar con un error de Python al salir; el aviso lo dice.
  - Con un `spin()` girando, el primer Ctrl+C lo usa agmen para detener los
    nodos, así que no acorta la espera de 2 s.
  - Con Python 3.13 nunca hubo aborto; el comportamiento al salir es el mismo
    en 3.12 y 3.13. El CI corre las pruebas del cierre también con 3.13 (job
    `cierre-313`).
- **Núcleo nativo, `Publisher`**: `publish()` mientras otro hilo cerraba el
  `Publisher` tumbaba el programa (SIGSEGV, SIGABRT, `bad_alloc`, destinos
  corruptos).
- **Núcleo nativo, `Subscriber.close()`**: con otro hilo dentro de `receive()`,
  `close()` tardaba lo que el timeout del `receive` o no volvía nunca.
- **Núcleo nativo, `Subscriber.announced`**: leerlo mientras otro hilo recibía
  daba texto a medias (a veces `UnicodeDecodeError`).
- **Núcleo nativo, carreras de datos**: al leer `seq`, `subscribers`,
  `shm_mapped` y `filenos()` mientras otro hilo publicaba, recibía o cerraba.
- **Ambos núcleos, `RawPublisher` y `RawSubscriber`**: tras `close()`, o
  durante él, daban `OSError: [Errno 9] Bad file descriptor`.
- **Ambos núcleos, `RawPublisher.set_schema()`** desde varios hilos a la vez
  dejaba hilos de latido (`agmen-latido-*`) vivos para siempre.
- **Python puro, `Subscriber.port`, `tcp_port` y `listen`** tras o durante
  `close()`: daban `Bad file descriptor` en vez de "ya se cerró".
- **`Publisher` de un tipo arrow por TCP: `publish()` ya no se queda detenido** con
  suscriptores que no contestan. Antes esperaba hasta 1 s por cada uno (en Windows,
  uno local que se cayó; en cualquier sistema, una dirección fija a una computadora
  que no contesta) y lo reintentaba cada segundo. Con 3 suscriptores muertos, un
  `publish()` tardaba de 9 a 15 s; ahora, 50 ms la primera vez y nada después. Con
  un suscriptor sano nada cambia: su primer mensaje le sigue llegando. Con
  dirección fija a otra computadora, el `Publisher` espera hasta 1 s al crearse
  (como antes), una sola vez. Y con cualquier dirección fija, la primera vez que un
  mensaje no puede salir porque no hay conexión (nadie escucha ahí todavía, o esa
  computadora no contesta), Agmen lo avisa una vez por stderr: "no hay conexión con
  …; los mensajes no salen hasta que la haya. Agmen sigue intentando". Antes
  `publish()` devolvía `False` sin decir nada.
- **El hub ya no reintenta cada segundo** a cada suscriptor TCP caído. Antes hacía un
  intento de conexión por segundo a cada uno (40 conexiones en 0.85 s con la misma
  lista); ahora, 1.
- **`pull()` no deja sin correr los `every()`**: a un nodo al que le llegan mensajes
  más rápido de lo que los recibe, sus `every()` dejaban de correr. `pull()` recibía
  hasta 1024 mensajes seguidos; ahora recibe al menos 32 por vuelta y se corta cuando
  le toca al siguiente temporizador (o a los 2 ms si no hay temporizadores, o en
  simulación y reproducción).
- **Cerrar un `Subscriber` de Python puro o un `RawSubscriber` desde otro hilo**: la
  despedida del hub (`bye`) podía no salir, porque el otro hilo cerraba el socket
  antes. Ahora primero se despide.

- **Después de un `fork()` (o de un `multiprocessing.Process` con `fork`), el
  hijo ya no daña al padre.** Antes, con el núcleo de C++, bastaba que el hijo
  terminara con `sys.exit` para dar de baja del hub a los objetos del padre y
  borrar su memoria compartida: el padre dejaba de recibir entre 0.14 y 0.94 s,
  y los suscriptores nuevos ya no podían usar memoria compartida con él. Con el
  núcleo de Python puro, pasaba al llamar `close()` en el hijo. Ahora cerrar,
  soltar o terminar el hijo no manda `bye`, no borra nada del padre y no le
  quita latidos: el padre sigue registrado, recibe y publica sin hueco.
- **En el hijo, cerrar objetos heredados no espera ni se cuelga**, aunque un
  hilo del padre estuviera dentro de `receive()` o `publish()` en el momento del
  `fork`. Antes, `close()` de un `Subscriber` tardaba 0.75 s y avisaba;
  `close()` de un `Publisher` del núcleo puro y `publish()` se colgaban. Ahora
  `close()` vuelve en menos de 0.1 s, sin aviso.
- **El lector de `.agmen` falla antes, no después**: los valores que ahora rechaza (ver "Cambiado")
  pasaban el lector y tronaban después, al compilar el C++ o al cargar en Python.
  Ahora el error dice el archivo, la línea, la columna y qué hacer.
- **El mando de manejo ya no convierte un NaN en velocidad máxima** (el joystick
  del panel por WebSocket y `POST /api/teleop`). Antes, un NaN en la velocidad se
  volvía la velocidad máxima, y además reiniciaba el freno automático ("hombre
  muerto"). Ahora un comando con cualquier valor que no sea un número finito
  (NaN, infinito, texto, `null`, un booleano o un campo que falta) se rechaza
  entero: no se manda nada al robot, quien lo mandó recibe el error y el freno
  automático sigue contando como antes.
- **El WebSocket del panel (`agmen.ws.v1`) contesta un error a un mensaje
  binario**; antes lo ignoraba en silencio. El de Foxglove sigue ignorando los
  binarios, porque es de solo lectura. Un mensaje roto (JSON inválido, un
  `Content-Length` absurdo en un `POST`) responde con un error y no tumba la
  conexión ni el hilo del servidor.
- **Un entero enorme en un mando (`[[web.command]]`) ya no tumba la conexión**:
  en un campo `f32` o `f64` da un error que dice que no cabe.
- **Al cerrar una grabación, el archivo se cierra de verdad.** `Recording.close()`
  y salir del `with` podían dejar el archivo abierto sin avisar; las grabaciones
  de `agmen run`, que llevan `robot.toml` adjunto, pasaban siempre. En Windows eso
  impedía borrar o reemplazar el archivo.
- **Si algo leído de la grabación sigue en uso al cerrar**, Agmen avisa una vez
  qué archivo es y qué hacer (si la grabación se cerró por un error, el aviso
  lo dice, con otro texto). Los mensajes son vistas del archivo, sin copiar: el
  archivo se suelta solo en cuanto nada lo usa. Leer de una grabación ya cerrada
  da un error que dice cómo abrirla de nuevo.
- **Abrir una grabación dañada ya no deja nada abierto**: si la lectura falla
  (por ejemplo, un archivo que no es MCAP), el archivo se cierra y el error dice
  qué pasó, sin el aviso de "sigue en uso".
- **`agmen info --reparar`** ya no deja el archivo a medio escribir si falla a
  medias: lo borra. Y se niega si la salida es la misma grabación que la entrada
  (la sobrescribiría mientras la lee): da otra ruta de salida.
- **En Windows, el núcleo de C++ lee el entorno en UTF-8.** Un nodo con acentos
  en `AGMEN_NODE` (por ejemplo `brazo_ñ`) llegaba al hub en la página de códigos
  del sistema y el hub lo rechazaba; ahora llega igual que desde Python. Si una
  variable no es texto válido, Agmen la toma como vacía y avisa una vez cuál es
  y qué hacer. Leer una variable que no existe no reserva memoria.
- **Un comentario de varias líneas arriba de un `const` ya no rompe el código que
  genera un `.agmen`** (`agmen gen` y `agmen.load`): solo la primera línea salía
  como comentario. Ahora salen todas, arriba de la constante. Tampoco lo rompen un
  comentario que acaba en `\` (C++ se comía la línea siguiente; ahora esa línea sale
  con un punto al final) ni uno con `\` o `"""` arriba de un enum, un struct o un
  mensaje (en Python daba `SyntaxError`).

## [0.13.0] — 2026-11-06

**El panel manda cualquier tipo, y el mux dice quién manda.** Implementa el
[RFC 0012](docs/rfc/0012-mandos-del-panel-y-quien-manda.md) con las opciones
recomendadas (D1–D6 = a), a pedido de Arca9 (los puntos 1 y 2 de su
`pc/agmen/PENDIENTES_AGMEN.md`). Los bytes de la red no cambian: un nodo de
0.13.0 habla con uno de 0.12.x, y el mux reenvía lo mismo que antes.

### Agregado
- **Mandos del panel para cualquier tipo `compact`** (`[[web.command]]` en
  `robot.toml`): una tarjeta con botones que mandan un mensaje fijo y, si
  quieres, deslizadores y casillas de los campos que digas (`[web.command.fields]`,
  con `min` y `max`). El tipo sale del mismo `.agmen` que usan los nodos
  (`messages = "arca9.agmen"`), o es uno de Agmen (`MotorCommand`, `ImuSample`).
  - **Hombre muerto**: el navegador manda solo mientras mantienes presionado
    (20 por segundo); al soltar, cambiar de pestaña o perder la conexión, se
    calla. No se inventa un "alto": el receptor aplica su watchdog.
  - **El panel arma el mensaje**: el navegador pide "el botón 1" o "estos
    campos", y el panel revisa cada valor contra el esquema y su rango (NaN,
    infinitos, decimales en un entero, campos sin control: no). Nunca reenvía
    bytes del navegador.
  - Un botón siempre manda un mensaje completo: lo que no dice sale de
    `[web.command.default]`, y si falta un campo, `agmen run` no arranca.
  - La misma seguridad que el teleop (clave en `--red`, `X-Agmen`, `Origin`,
    máx. ~60 Hz); también por `POST /api/command`, para scripts.
  - La tarjeta dice a qué entrada del mux va y, mientras mandas, si te gana
    otra entrada. El robot del tutorial trae una (**Movimientos**).
- **El mux publica quién manda** en `/mux/<nombre>` (`agmen.msgs.MuxEstado`,
  también en C++): la entrada que manda, su topic y prioridad, desde cuándo,
  la anterior y si se calló (`callada`), el `source_id` que manda y cuántos
  cambios van. Cada vez que cambia y una vez por segundo. `agmen run` lo
  arranca así (`agmen mux --state /mux/<nombre>`); es un topic de Agmen, como
  `/clock`: no hace falta declararlo.
- **El panel muestra quién manda** (tarjeta *¿Quién manda?*) y avisa cuando la
  entrada que mandaba se calla: `⚠ ruedas: 'teleop' se calló → manda 'cerebro'`.
- **`[[topic]] max_gap_ms`**: `agmen run` avisa cuando un topic deja de llegar
  y cuando vuelve, en la terminal y en el panel (`required` solo ve si nadie
  lo publica). Lo mide con el reloj de Agmen: en pausa no avisa.
- `/api/state` trae `commands`, `muxes` y `gaps`.

### Cambiado
- `examples/tutorial/robot.toml`: la tarjeta **Movimientos** y
  `max_gap_ms = 100` en `/imu`. Tutorial: capítulos 5, 6 y 10.
- `scripts/check_version.py` también revisa la línea "Versión actual" del
  README (decía 0.12.0).

### Corregido
- **Al detener una grabación desde el panel (⏹), mientras se cerraba el
  archivo el panel decía "no graba" y 0 mensajes** (o los de la grabación
  anterior), desde 0.12.0. `RecordingControl.stop()` soltaba la grabación
  antes de cerrarla. Ahora sigue diciendo "grabando" hasta que el archivo
  queda cerrado y después da su resumen. Si `agmen run` se detiene (Ctrl+C)
  mientras el panel cierra, espera a que termine en vez de salir con el
  archivo a medias. Lo encontró `test_web` en el CI de Windows, donde cerrar
  tardó más de 0.2 s.

## [0.12.1] — 2026-11-06

Parche: dos errores que encontró Arca9 al usar Agmen (los puntos 4 y 7 de su
`pc/agmen/PENDIENTES_AGMEN.md`). Los bytes de la red no cambian: un nodo de
0.12.1 habla con uno de 0.12.0.

### Corregido
- **NaN e infinitos salen como `null` en el JSON** (`schema.jsonable`): en lo
  que el panel le manda a Foxglove (en vivo y con `agmen export --foxglove`) y
  en `agmen echo --json`. Antes salía `[NaN, 1.0]`, que no es JSON: un lector
  estricto (el `JSON.parse` del navegador, Foxglove) rechazaba el mensaje
  completo, no solo ese número. Arca9 pone NaN en un servo sin lectura
  creíble. Vale también para arreglos de NumPy y tensores.
- **Dos `agmen run` en la misma máquina**: si el `[web] listen` del panel
  (`127.0.0.1:7400`) ya lo usa otro robot o un `agmen web`, el panel lo dice
  con palabras y sigue con los topics. Antes su hilo tronaba con
  `OSError: [Errno 98] Address already in use` y el panel se quedaba sin datos.
- Y el segundo `agmen run` **dice de quién es el hub que reusa y avisa si los
  dos robots usan los mismos topics**, porque sus mensajes se mezclan (el
  `poses.py` de uno le mandaba al puente del otro):

  ```
  ⚠ ya hay otro robot en esta máquina, 'Arca9 (simulado)' (su agmen hub está en 127.0.0.1:7390),
    y los dos usan /arca9/comando, /arca9/estado: sus mensajes se van a mezclar …
  ```

  Para eso `agmen run` arranca el hub con su nombre (`agmen hub --robot`), y
  la línea `state` del hub lo dice (`robot=`). Un hub de 0.12.0 no lo dice: el
  aviso sale igual, sin el nombre.

## [0.12.0] — 2026-11-05

**Nivel 9: grabar y reproducir; tu robot como dataset.** Implementa el
[RFC 0010](docs/rfc/0010-grabar-y-reproducir.md) (D1–D9 = a): las grabaciones
son archivos MCAP con los mensajes de Agmen adentro, sin cambiar un byte. Los
bytes de la red no cambian: un nodo de 0.12.0 habla con uno de 0.11.x.

### Agregado
- **`agmen record`**: graba topics en un `.mcap` (todos, o los que digas) como
  un suscriptor más, por memoria compartida cuando puede. **Nunca frena a
  nadie**: una cola con tope (lo menor entre 256 MiB y ⅛ de la RAM; `--queue`
  la cambia); si el disco no alcanza, descarta, lo avisa y deja escritas las
  pérdidas por topic y por qué (disco, huecos de `seq`, topic sin anuncio).
  Chunks de ~4 MiB o 1 s: si el grabador se cae, se pierde como mucho el
  último segundo. `--split 1GiB|10min`, `--compress zstd|lz4`, `--duration`.
- **`agmen info`**: resume una grabación (duración, topics, tipos, mensajes,
  pérdidas, adjuntos); `--reparar` le reescribe el índice a una cortada.
- **`agmen play`**: reproduce cada mensaje a su tiempo (`--rate`, `--loop`,
  `--start`, `--end`) con los mismos bytes, salvo el campo `clock` = replay,
  y publica `/clock` con la hora de la grabación. Al terminar, el tiempo
  queda en pausa al final.
- **El reloj `replay`** (RFC 0006) en C++ y en Python: como `sim` (sigue
  `/clock`, interpola, nunca va hacia atrás) con el tiempo de una grabación.
  Un nodo con reloj real que recibe un mensaje de una grabación lo avisa.
- **`agmen run`**: `--record`, `[record]` en `robot.toml` (`topics`, `dir`,
  `split`, `compress`, `auto`) y el **botón ⏺ grabar** del panel;
  `--play ARCHIVO.mcap` (todos los nodos en `replay`), `--play-topic` y
  `--skip NODO` (la grabación sustituye al sensor). El panel muestra el reloj
  de la reproducción, con pausa, paso y velocidad.
- **El panel abre grabaciones**: `agmen web vuelta1.mcap`, o arrastrar el
  archivo (o *Grabación → abrir .mcap…*). El navegador lo lee **por partes**
  con el índice de MCAP (`mcap.js`, sin comprimir o lz4; zstd lo descomprime
  `agmen web`) y lo decodifica con `agmen.js`: gráficas, cámara, inspector y
  una barra de tiempo para reproducir, pausar, cambiar la velocidad y saltar.
- **`agmen.Recording`**: una grabación en Python. `messages()` da cada mensaje
  como un `agmen.Sample` (con `.topic` y `.log_time`) con su clase (la tuya, o
  una armada con el esquema grabado); `table(topic)` da una `pyarrow.Table`
  (`t_data`, `t_pub`, `log_time`, `source_id`, `seq` y los campos con su tipo
  de Arrow); `info`, `lost`, `attachments`, `duration`.
- **`agmen export`**: `--parquet CARPETA` (una tabla por topic, escrita por
  partes) y `--foxglove SALIDA.mcap` (los mensajes en JSON, las imágenes como
  `foxglove.RawImage`/`CompressedImage`, como el puente en vivo).
- `agmen._mcap`: lector y escritor de MCAP en Python puro, sin dependencias.
  La biblioteca oficial de MCAP los juzga en el CI (en los dos sentidos), y un
  archivo cortado en cualquier byte se lee hasta el último chunk completo.
- Extras de pip: `agmen[grabar]` (zstandard y lz4) y `agmen[datasets]`
  (pyarrow).
- `tests/vectors/grabacion.mcap` (y `generar_mcap.py`): la leen igual Python,
  JavaScript y la biblioteca oficial. `docs/PROTOCOLO.md` documenta el perfil
  `agmen` de MCAP.
- `bench/grabar.py`: MB/s, pérdidas y CPU del grabador con una cámara de
  640×480 a 4K. `scripts/grabar_smoke.py` en el CI: grabar con `agmen run
  --record` y el botón, `agmen info`, y reproducir con `agmen run --play
  --skip imu`.
- Tutorial, [capítulo 16](docs/tutorial/16-grabar-y-reproducir.md): grabar y
  reproducir, tu robot como dataset.

### Cambiado
- Las herramientas de Agmen se anuncian en el hub con su nombre (`agmen run`,
  `agmen play`, `agmen record`…). Con el núcleo de C++ aparecían como `-m`.
- `[clock] mode = "replay"` en `robot.toml` dice que se usa
  `agmen run --play` (antes decía "llega en el nivel 9").
- `agmen run` detiene los nodos **antes** de cerrar la grabación (se guarda
  hasta el último mensaje) y el resumen sale antes del "listo".

### Corregido
- Windows: crear un bloque de memoria compartida con un nombre que ya existía
  **abría el ajeno** (CreateFileMapping), y dos publicadores podían escribir en
  la misma memoria. Ahora es un error y se usa otro nombre, como `O_EXCL` en
  Linux y `ERROR_ALREADY_EXISTS` en C++. El contador de los nombres es del
  proceso, no de cada publicador.
- `agmen.arrow`: los tipos de extensión de C++ de pyarrow
  (`fixed_shape_tensor`) no se reconocían con `pa.ExtensionType`.
- Windows: un suscriptor de mensajes `arrow` con dirección fija y puerto 0
  (`"127.0.0.1:0"`) podía fallar con `WinError 10013` si el puerto que el
  sistema le dio en UDP caía en un rango TCP reservado (Hyper-V, WSL y Docker
  apartan rangos enteros). Reintentar con otro UDP no servía: Windows da los
  puertos de corrido y caían en el mismo rango. Ahora se pide primero el TCP
  (el sistema nunca da uno reservado) y el UDP se abre en ese número, en C++ y
  en Python. Pasó en el CI de Windows.
- `agmen run` y `agmen web`: el panel ponía `AGMEN_NODE=panel` en el entorno
  de **todo el proceso**, desde su hilo, y lo que se creaba después en ese
  proceso (el reproductor de `--play`, una grabación empezada con el botón ⏺)
  se anunciaba en el hub como `panel`. Ahora el nombre va solo en los
  receptores y en el teleop del panel (`RawSubscriber(..., node=)`,
  `_PurePublisher(..., node=)`).

## [0.11.1] — 2026-11-05

**Parche de 0.11.0.** Tres cosas: la auditoría de robustez del decodificador
con *fuzzing* (PR #2), la decisión D6 (a′) del RFC 0009, ya aceptado (la
memoria compartida aparta según la computadora y se encoge sola), y **macOS
sin soporte oficial**. Los bytes no cambian: un nodo de 0.11.1 habla con uno
de 0.11.0 (solo se rechazan esquemas de más de 32 niveles o tipos fijos de más
de 2 GiB, que no existían).

### Corregido

**El decodificador** (PR #2, `tests/fuzz/`). Todo lo de abajo se podía
provocar con **un solo paquete** desde la red: un anuncio de esquema o un
mensaje `arrow`.

- **Un anuncio con structs anidados tumbaba a cualquier `Subscriber` de C++**
  (desbordamiento de pila): `read_announcement` leía el esquema con
  `wire::schema::check`, recursivo y con 4 KB de pila por nivel, y ~1 500
  niveles (un anuncio de 8 KB, un datagrama) bastaban. Lo encontró
  `fuzz_layout`. Ahora el anuncio se lee con `agmen::schema::Layout`, como en
  Python, y `check()` ya no guarda los nombres de los campos en la pila (eso
  también quita su límite de 256 campos por struct, que hacía que C++ rechazara
  anuncios válidos de Python).
- **En Python, el mismo anuncio (~500 niveles, 2.5 KB) lanzaba `RecursionError`**
  en vez de `WireError`, y `agmen echo`, el panel y `Subscriber` se caían. Y
  `agmen::schema::Layout` (C++) también desbordaba la pila, con ~3 000 niveles.
- **Límites de esquema iguales en C++, Python y JavaScript** (`docs/PROTOCOLO.md`):
  como mucho 32 niveles de structs y arreglos anidados, y un tipo de tamaño fijo
  mide como mucho 2 GiB − 1. Sin ellos:
  - en C++ el tamaño de `u8[1000000][1000000][1000000][1000000]` **daba la vuelta**
    (10²⁴ mod 2⁶⁴): el tamaño y los offsets salían mal, y decodificar podía leer
    fuera del payload;
  - en Python, `Layout("A{u8[1048576][64] x}")` tardaba **18 s** (armaba un formato
    con una letra por elemento) y lo pagaba cualquiera que recibiera el anuncio;
    `atriz{f32[6][1024288][3] m}`, de 27 bytes, lo encontró atheris. Ahora el
    formato se arma la primera vez que llega un dato y los arreglos de números
    van con su cuenta (`"307200f"`).
- `check()` aceptaba `tensor<f32,18446744073709551617>` (el número daba la
  vuelta a 1).
- Python: el tamaño de un arreglo anidado costaba **2^niveles** (`Array.size`
  llamaba dos veces al de su elemento): `u8[1][1]…` de 24 niveles tardaba
  2.5 s y uno de 40 colgaba al receptor.
- Python: un tamaño de arreglo o de tensor de más de 4 300 cifras lanzaba
  `ValueError` (de `int()`), no `SchemaError`.
- **arrow (C++): la forma de un tensor daba la vuelta**: 65536⁴ = 2⁶⁴ se
  contaba como 0 y pasaba un tensor "de 2⁶⁴ elementos" sin datos, al leer y al
  escribir. Ahora se cuenta exacto.
- arrow (Python): un tensor sin datos con una forma enorme
  (`(469762048, 402653184, 0, 67108864)`) lanzaba `ValueError` de NumPy, que no
  puede tener esa forma. Lo encontró atheris. En C++, Python y `agmen.js` vale
  ahora la regla de NumPy, al leer y al escribir: las dimensiones (un 0 cuenta
  como 1) por el tamaño del elemento caben en 63 bits.
- arrow (C++): al leer una columna se reservaba memoria para sus valores
  **antes** de revisar que el mensaje trajera los datos: 131 072 `bool` sin
  sus bits (33 KB) pedían 15 MB, y un mensaje de 64 MiB, decenas de GB
  (`std::bad_alloc`, que no es `WireError`). Ahora se reserva después.
- arrow (C++): codificar un `f64` fuera de rango (`1e30`, NaN) en un `i64`,
  `time`, `duration` o `u64` era comportamiento indefinido; ahora es un
  `SchemaError`, como en los demás enteros (también si no es entero).
- arrow (Python y `agmen.js`): **offsets negativos se aceptaban en silencio**
  (`data[-2:2]` toma bytes del final) y llegaba un texto equivocado; filas o
  columnas con largo negativo terminaban en `IndexError`, `struct.error` o
  `RangeError`. Ahora se rechazan como en C++ (y un cuerpo de largo negativo,
  que ya se rechazaba de rebote, se revisa de frente). `agmen.js` también
  rechaza tensores con dimensiones negativas (`[-1, -2]` "medía" 2).
- **Un paquete mal hecho detenía al `Node`** (C++, y Python con los dos
  núcleos): cualquier `WireError` de una suscripción (un anuncio inválido,
  basura, un `arrow` que no se puede leer) salía de `spin()`. Ahora el paquete
  se descarta, se cuenta (`invalid` en `node.subscriptions()`) y se avisa:
  `⚠ '127.0.0.1:7500': descarté un paquete inválido: …. El nodo sigue.` (el
  primero en el acto, luego uno cada 5 s con la cuenta). Que el hub rechace el
  topic sí lo detiene, como antes: es un error de configuración.
- **arrow (Python sin NumPy): un tensor recibido no se podía volver a
  publicar** (desde 0.10.0): llegaba como un `memoryview` con forma, y el
  codificador solo acepta `agmen.Tensor` o `numpy.ndarray`. Ahora llega como
  `agmen.Tensor`, lo que promete el RFC 0008, con los datos como una vista sin
  copiar. Lo encontró atheris en el CI.

**La memoria compartida** (RFC 0009, D6 = a′). 512 MiB fijos eran la mitad de
una Raspberry Pi 3 (1 GB), y lo que se apartaba en un pico quedaba apartado
hasta que el nodo terminaba.
- **El tope del pool depende de la computadora**: el menor entre 512 MiB, ¼ de
  la RAM física y, en Linux, ½ de `/dev/shm` (en una Raspberry Pi 3, 256 MiB;
  en Docker con el `/dev/shm` de 64 MB, 32 MiB). `AGMEN_SHM_MB` manda, aunque
  pase del ¼, y en C++ ya acepta fracciones como en Python (`0.5`). El aviso
  dice de dónde sale el tope: `… (256.0 MiB, ¼ de la RAM; cámbialo con
  AGMEN_SHM_MB)`.
- **El pool se encoge**: un bloque que nadie tiene prestado y que no se usó en
  5 s se libera (se borra su nombre, se suelta su memoria y sale del
  registro); el de prueba también. Nunca uno prestado ni uno que nombra un
  descriptor en camino. En la ráfaga 4K de las pruebas: 80 MiB apartados → 0
  a los 5 s, sin nada en `/dev/shm`.
- **El suscriptor de C++ suelta los bloques que ya no ve**: cierra los que
  ningún descriptor nombró en 5 s (en `receive()` y en el latido del `Node`).
  Antes los guardaba abiertos mientras durara la conexión, y en Windows la
  memoria de un bloque no se libera mientras alguien lo tenga abierto.

**Otros.**
- **Pickle de un tipo arrow escrito a mano** (`@dataclass` + `wire.Message`):
  una vez recibido, fallaba con `cannot pickle 'memoryview' object`; solo los
  tipos generados (`agmen gen`, `agmen.msgs`) sabían. Ahora `wire.Message` se
  lo da a todos los tipos arrow, también a sus structs anidados (dicts).
- Panel: el aviso "→ ALTO" del hombre muerto se escribe antes de mandar el
  alto (en una máquina lenta, quien ya había recibido el alto todavía no veía
  por qué; falló una vez `test_web` en Windows).

### Cambiado
- **macOS sin soporte oficial** (`docs/VISION.md`, §4): se prueba y se publica
  para **Windows y Linux, x86-64 y ARM64**. El CI ya no corre en
  `macos-latest` y el release ya no compila wheels para macOS (Intel ni Apple
  Silicon). **En una Mac, `pip install agmen` instala la wheel de Python puro**
  (`py3-none-any`): todo funciona igual, más lento. No se borró código:
  `shm.cpp` y `net.cpp` siguen siendo POSIX y `platform.cpp` conserva su
  `#ifdef __APPLE__`.
- `pyproject.toml`: clasificadores `Operating System :: Microsoft :: Windows`
  y `POSIX :: Linux` en vez de `OS Independent`.
- El publicador escribe en el bloque libre que se usó más recientemente (antes,
  en orden circular, que mantenía vivos a todos y el pool nunca se encogía).

### Agregado
- **Fuzzers** en `tests/fuzz/` (README ahí): `fuzz_wire`, `fuzz_layout` y
  `fuzz_arrow` con libFuzzer, ASan y UBSan (`-DAGMEN_FUZZ=ON`, Clang), y
  `fuzz_python.py` con atheris para los mismos tres blancos en Python. Parten
  de los vectores de `tests/vectors/` (`semillas.py`) y, además de buscar
  caídas, revisan que `check()` y `Layout` acepten lo mismo y que lo
  decodificado cumpla su esquema y se vuelva a codificar igual.
- **CI**: job `fuzz`, un minuto por fuzzer de C++ y 30 s por blanco de Python
  en cada push; si encuentra algo, la entrada queda en los artefactos.
- Constantes `wire::schema::kMaxDepth`, `kMaxFixedSize`, `kMaxArray` y
  `kMaxTensorDims`; en Python, `schema.MAX_DEPTH` y `schema.MAX_FIXED_SIZE`.
- `SubscriptionStats::invalid` (C++ y Python): los paquetes mal hechos que el
  `Node` descartó. En Python, `wire.HubRejected` (hija de `WireError`) cuando
  el hub rechaza publicar o escuchar en un topic.
- Memoria compartida: `pub.shm_bytes` (C++ `shm_bytes()`, los dos núcleos de
  Python), lo que un publicador tiene apartado ahora;
  `Subscriber::shm_mapped()` y `forget_idle_blocks()` en C++;
  `shm::limit_bytes()`, `limit_reason()`, `physical_ram()` y `devshm_size()`
  (en Python, `agmen._shm.limit()`).

### Pruebas
- **Pickle con memoria compartida** (`python/test_shm.py`, con los dos
  núcleos): una `Imagen` que llega por memoria compartida (`FLAG_SHM`) se hace
  pickle igual a lo publicado, con todos los protocolos; viaja por un `Pool` de
  `multiprocessing` con `spawn`; y el bloque vuelve al publicador al soltar el
  mensaje original aunque la copia siga viva (y el publicador lo reutiliza sin
  que la copia cambie). También un tipo escrito a mano con un struct anidado.
- **D6 (a′)**, en C++ (`tests/test_shm.cpp`) y con los dos núcleos de Python:
  el tope con 1 GB de RAM fingido (un gancho interno de las pruebas, no una
  variable de entorno), que `AGMEN_SHM_MB` manda, que el publicador lo
  respeta; el pool que se encoge, sin esperar (`trim(ahora + 6 s)`): nunca el
  prestado, y el registro dice lo que existe; y la ráfaga 4K con 5 s de
  silencio de verdad, que revisa también `/dev/shm` y `/proc/self/maps`.
- `tests/fuzz/regresiones/`: cada entrada que rompió un decodificador (las
  hechas a mano salen de `generar.py`). Las corren `ctest`
  (`fuzz_regresiones_*`, en los tres sistemas y sin Clang, con `replay.cpp`),
  `python/test_fuzz.py` y `python/test_panel_js.py` (por `agmen.js`).
- Una prueba con nombre por cada arreglo: `test_wire` (anuncios anidados y de
  300 campos, `check()` y `Layout` con los mismos límites, `static_assert` de
  los tamaños), `test_layout`, `test_arrow` (tensores, `f64` en enteros de 64
  bits, la memoria que pide una columna sin datos) y `python/test_fuzz.py`.
  Todas fallan (o se cuelgan) con el código anterior, menos la del cuerpo
  negativo.
- **Un `Node` en un hilo con la pila normal de Windows (1 MB)** recibe anuncios
  de 300 y 2 500 niveles, basura y un `arrow` ilegible, y luego todos los
  mensajes buenos: `test_node` (C++) y `TestNodo` en `python/test_fuzz.py`
  (con los dos núcleos). Con 0.11.0, el de C++ se caía por la pila y el de
  Python puro se detenía.
- `test_tensor_sin_numpy_se_puede_volver_a_publicar`: decodificar sin NumPy,
  volver a codificar (los mismos bytes) y pickle, también con forma vacía.

## [0.11.0] — 2026-11-05

**Nivel 8: memoria compartida** (RFC 0009, propuesto con las opciones
recomendadas). En la misma computadora, las imágenes y los tensores ya no se
copian entre procesos; tu código no cambia ni una línea.

### Agregado
- **Memoria compartida para los mensajes `arrow` de 4 KiB o más**: el
  publicador escribe el payload **una vez** en un bloque de memoria compartida
  y por la conexión TCP (RFC 0008) manda solo un descriptor de 72 bytes, con la
  bandera `SHM` del sobre (reservada desde el RFC 0001). El suscriptor recibe
  una vista del bloque, sin copiar, y se lo devuelve al publicador cuando ya
  nadie la usa. En Python, `as_array()` y `agmen.load(..., numpy=True)` dan un
  `numpy.ndarray` (de solo lectura) que apunta a la memoria de la cámara.
  Linux y macOS con `shm_open`, Windows con `CreateFileMappingW`; en C++
  (`agmen/shm.hpp`), en el núcleo de C++ para Python (`agmen._core.ShmPayload`)
  y en Python puro (`agmen._shm`), con los mismos bytes y nombres.
- **Se prueba si se puede, y si no, TCP.** Al conectarse, el suscriptor dice que
  puede y el publicador le pide abrir un bloque de prueba. Si no puede (otra
  computadora, otro contenedor sin `--ipc=host`, otro usuario), todo sigue por
  TCP y el suscriptor lo dice una vez: `'/camara' llega por TCP y no por
  memoria compartida: no pude abrir /agm… ¿El publicador está en otra
  computadora o en otro contenedor?`. Un nodo de 0.10 y uno de 0.11 se siguen
  entendiendo por TCP en los dos sentidos.
- **Nadie frena a nadie y la memoria tiene tope**: hasta 4 mensajes (y 64 MiB)
  prestados por suscriptor (del siguiente en adelante se copian al recibir, con
  un aviso); hasta 8 (y 128 MiB) sin devolver por conexión y luego solo el más
  nuevo (D3 del RFC 0008); hasta 64 bloques y 512 MiB por publicador
  (`AGMEN_SHM_MB`). Si no alcanza o `/dev/shm` está lleno (Docker: 64 MB), ese
  mensaje va por TCP y se avisa por qué.
- **Limpieza**: si un suscriptor muere, sus bloques vuelven al cerrarse su
  conexión; si un publicador muere, las vistas que ya se tenían siguen siendo
  válidas y el siguiente publicador que arranca borra sus bloques (registro en
  `$TMPDIR/agmen-shm-<uid>`; en Windows el sistema los borra solo). En Linux se
  reserva el bloque con `posix_fallocate`: un `/dev/shm` lleno es un aviso, no
  un `SIGBUS`.
- `pub.shm_subscribers` y `pub.shm_fallbacks` (C++ y Python);
  `envelope.flags & FLAG_SHM` dice si un mensaje llegó por memoria compartida;
  `AGMEN_SHM=0` lo apaga.
- En C++: `agmen::Payload` (bytes propios o una vista prestada) en
  `RawSample::payload`; `Subscriber<M>::receive_raw()` para leer el mensaje
  directo del bloque; `Envelope::read_from(buf, shm)`; `net::wait_rw`. En
  Python: `wire.parse(buf, shm=False)`.
- **`bench/shm_vs_tcp.py`**: la cámara y los suscriptores en procesos distintos,
  de 640×480 a 4K, con 1 y 3 suscriptores, contra el TCP de 0.10.0. Medido: 4K
  con 3 suscriptores, de 21.9 ms a 5.8 ms de latencia y de 28.9 ms a 2.6 ms de
  CPU de la cámara por imagen; 1920×1080 con 3, de 5.1 ms a 1.9 ms (tabla
  completa en el RFC 0009 §8).
- Tutorial, capítulo 15 (memoria compartida); el ejemplo `examples/vision`
  dice cuántas imágenes llegaron por memoria compartida.

### Cambiado
- Con dirección fija, el suscriptor de C++ escucha TCP en la misma IP que pidió
  para UDP (antes, siempre en `127.0.0.1`; Python ya lo hacía):
  `Subscriber(Imagen, "0.0.0.0:7500")` recibe imágenes de otra computadora.
- El `Publisher` de un tipo arrow lee lo que le dice cada suscriptor por TCP y
  se entera en el acto cuando uno se desconecta.
- Un mensaje chico ya no se adelanta a uno grande que espera en la fila de un
  suscriptor lento: lo reemplaza (D3), como siempre debió ser.
- Un sobre con `SHM` en un paquete que no lo pidió da un error claro (antes:
  "llega en el nivel 8").

### Pruebas
- `tests/test_shm.cpp` (también con ASan/UBSan) y `python/test_shm.py`, con los
  dos núcleos y cruzados (publicador en C++ y suscriptor en Python puro, y al
  revés): bytes del descriptor y los avisos, préstamos y topes, orden, un
  suscriptor que no puede abrir la memoria (como si estuviera en otra
  computadora), `AGMEN_SHM=0`, el tope de memoria, y un proceso que muere sin
  cerrar (lo que deja C++ lo limpia Python).
- `scripts/tutorial_check.py`: en el capítulo 14, el contador de C++ y la IA de
  Python deben recibir casi todas las imágenes por memoria compartida, en los
  cuatro sistemas del CI.
- `scripts/wheel_check.py` revisa que cada wheel (las 5 compiladas y la de
  Python puro) reciba una `Imagen` por memoria compartida; `scripts/py_bench.py`
  dice cuántas imágenes llegaron así.

## [0.10.1] — 2026-11-04

### Corregido
- **Los mensajes ya se pueden mandar a otro proceso con `pickle`**
  (`multiprocessing`, los workers del `DataLoader` de PyTorch). Antes fallaba
  con cualquier tipo de `agmen.load` (`import of module 'agmen_msgs...'
  failed`) y con todo mensaje recibido que trajera `bytes` (`cannot pickle
  memoryview objects`). Ahora `agmen.load` registra el paquete `agmen_msgs`, y
  los mensajes con campos variables convierten sus `memoryview` a `bytes` solo
  al hacer pickle: al recibir siguen llegando sin copiar. Con `spawn` (Windows,
  y el `DataLoader`), el proceso hijo encuentra los tipos porque vuelve a
  correr el `agmen.load` de tu script.
- `agmen.msgs.Imagen` e `ImagenComprimida` se llaman así (antes
  `agmen_msgs.msgs.Imagen`): otro proceso las encuentra con solo importar
  `agmen`.
- `agmen.Tensor` se puede pasar por `pickle` aunque sus datos sean una vista
  sin copiar.

### Pruebas
- `test_idl`: pickle de mensajes recibidos (con `bytes`, `bytes[]`, enums,
  structs y tensores, con y sin `numpy=True`) y un `Pool` de `multiprocessing`
  con `spawn`.
- `tutorial_check`, capítulo 14: espera a que el contador de C++ y la IA estén
  registrados antes de arrancar la cámara, y el contador corre hasta que la
  cámara termina (antes vivía 4 s fijos; si la cámara tardaba en arrancar, el
  contador ya se había ido). Y se compara contra lo que la cámara publicó de
  verdad (`camara.py --seconds` ahora imprime el total al terminar): en macOS
  del CI la cámara no llega a 30 fps, y eso no es culpa de quien recibe.
- `web_smoke`: el ritmo del navegador a 10 imágenes/s se mide entre su primera
  y su última imagen, sin contar lo que tardó la cámara en arrancar.
- `paralelo_check`, grupos: "solo" y "otro grupo" se corren dos veces,
  alternadas, y cuenta la mejor. En una máquina que no sostiene 1 kHz ni con
  el control solo (macOS del CI: 454 a 859 ciclos perdidos de 3000, según la
  vuelta), se exige que con la IA en otro grupo quede más cerca de "solo" que
  de "mismo grupo"; donde sí lo sostiene, sigue el 10 % de siempre.

## [0.10.0] — 2026-11-04

**Nivel 7: imágenes, tensores y texto** (RFC 0008, aceptado). Los mensajes con
campos de tamaño variable viajan con la codificación `arrow` y por TCP; los de
siempre no cambian ni un byte.

### Agregado
- **Tipos de tamaño variable en `.agmen`**: `string`, `bytes`, `T[]` y
  `tensor<T,N>` (también en esquemas escritos a mano). Un `message` con alguno
  va en la codificación **`arrow`** (RFC 0001 §6: un RecordBatch de Arrow IPC
  que `pyarrow`, Polars y DuckDB leen tal cual). Agmen implementa el subconjunto
  que usan sus tipos en C++ (`agmen::arrow`), Python (`agmen.arrow`, la
  referencia) y JavaScript (`agmen.js`), con los mismos bytes
  (`tests/vectors/v1.txt`); en el CI, `pyarrow` lee lo que escribe Agmen y al
  revés.
- **Transporte TCP** para los mensajes `arrow` (hasta 64 MiB;
  `AGMEN_MAX_MESSAGE_MB`): el `Subscriber` escucha también en un puerto TCP que
  registra en el hub (`sub ... tcp=`); el `Publisher` se conecta a cada uno y
  un hilo termina de mandar lo que no cupo de una vez. **Un suscriptor lento
  recibe solo el mensaje más nuevo** y no frena al publicador ni a los demás
  (`Publisher.dropped` cuenta los descartados). Los `compact` siguen por UDP.
- **`agmen.msgs`**: `Imagen` e `ImagenComprimida`, con los mismos campos que
  los tipos de Foxglove. `import "agmen/msgs.agmen"` en tu `.agmen`,
  `from agmen.msgs import Imagen` en Python (`Imagen.from_array()` y
  `as_array()` van y vienen de NumPy sin copiar), `<agmen/msgs.hpp>` en C++.
- **`agmen gen`** genera para los tipos arrow `to_value()`/`from_value()` y, en
  los `message`, `encode_payload`/`decode_payload` con `agmen::arrow::Codec`;
  `agmen.load(..., numpy=True)` da `T[]` y los tensores como NumPy sin copiar;
  `agmen.Tensor` para tensores sin NumPy. Valores por defecto `string s = "hola"`
  y `f32[] x = [1, 2]`.
- **Panel: tarjeta Cámara** para `Imagen` (cruda, en un canvas, 10 imágenes
  por segundo por defecto) e `ImagenComprimida` (JPEG/PNG/WebP, a 30), con
  selector de imágenes por segundo; MB/s por topic; el inspector y
  `agmen echo` resumen los campos grandes (`data: <921 600 bytes>`);
  `agmen topic hz` muestra MB/s. **Foxglove** ve `Imagen` como
  `foxglove.RawImage` e `ImagenComprimida` como `foxglove.CompressedImage`.
- Ejemplo `examples/vision` (capítulo 14): una cámara (OpenCV o un cuadro que
  se mueve), una IA en Python que la mira con NumPy y un contador en C++.
  `scripts/paralelo_check.py` mide una cámara de 640×480 a 30 fps (27 MB/s)
  hacia el panel y dos navegadores, uno que no lee, mientras un control a
  1 kHz no pierde ciclos; `scripts/py_bench.py` mide la imagen de 640×480.
- En C++: `agmen::schema::Layout` lee los tipos variables; `TcpStream`,
  `TcpListener` y `wait_io` en `agmen/net.hpp`; `Subscriber::native_handles()`
  y `tcp_port()`; `wire::is_arrow_v<M>`, `encoding_v<M>`, `max_message()`.

### Corregido
- **macOS no dejaba mandar mensajes de más de 9 KB** (`Message too long`,
  `net.inet.udp.maxdgram`): todos los sockets UDP piden `SO_SNDBUF` de
  65 507 bytes. Prueba en el CI con un `compact` de 60 KB.
- El límite de mensajes por segundo del panel (`max_hz`) dejaba pasar uno de
  cada dos cuadros de una cámara que publica exactamente a ese ritmo.

### Cambiado
- El `[[mux]]` rechaza con un aviso claro los tipos arrow: arbitra comandos
  de actuadores (`compact`).
- El puente del panel sigue en Python (RFC 0008, D6): medido con la cámara de
  27 MB/s, usa ~5 % de un núcleo y el control a 1 kHz no pierde ciclos.

## [0.9.0] — 2026-11-04

**Nivel 6: Python de primera clase** (RFC 0007, aceptado). `pip install agmen`
trae el mismo núcleo de C++ ya compilado; tu código de Python no cambia.

### Agregado
- **`agmen._core`** (nanobind): codificar y decodificar, `Publisher` y
  `Subscriber` (topics, hub, anuncios), el `Node` (temporizadores, colas y
  grupos) y el reloj de Agmen corren en C++. Medido con `Articulaciones` de
  Arca9: codificar 4.9×, decodificar 2.8×, `publish()` 4.5× y recibir 3.1×
  más rápido que Python puro (`scripts/py_bench.py`).
- **El `Node` de Python usa el executor de C++**: espera, temporizadores y colas
  sin el GIL; tus funciones toman el GIL solo mientras corren.
- **Wheels compiladas** para Windows x64, Linux x64 y ARM64, macOS Intel y
  Apple Silicon, con Python 3.11 y una sola wheel (ABI estable) para 3.12 en
  adelante (cibuildwheel; cada una se instala y se prueba antes de subirla).
  En otras computadoras, una wheel de **Python puro** que funciona igual y lo
  avisa una vez.
- **`agmen.load(..., numpy=True)`**: los arreglos de números llegan como
  `numpy.ndarray` de solo lectura que apuntan a los bytes recibidos, sin
  copiar. `pip install agmen[numpy]`.
- `agmen --version` dice qué núcleo usas: `agmen 0.9.0 (núcleo C++)` o
  `(Python puro)`. `AGMEN_BACKEND=pure|native` para elegir.
- En C++: `agmen::schema::Layout` (esquemas leídos en tiempo de ejecución),
  `PublisherCore` / `SubscriberCore` (sin plantilla), `Node::subscribe_raw` y
  `agmen::log` (a dónde van los avisos).
- `Subscriber.port` (Python): el puerto local donde escucha.
- Pruebas: todas las de Python corren con los dos núcleos en el CI;
  `python/test_core.py` compara C++ contra Python puro byte por byte;
  `tests/test_layout.cpp`; `scripts/py_bench.py` y `scripts/wheel_check.py`.
- Tutorial, capítulo 13 (Python rápido y NumPy); el capítulo 0 explica la
  instalación sin compilar.

### Cambiado
- **Python 3.11 o más nuevo** (3.10 dejó de recibir actualizaciones en octubre
  de 2026).
- El paquete se construye con scikit-build-core (antes hatchling). En el
  repositorio, CMake compila `agmen._core` en `python/agmen/` si está nanobind
  (`pip install nanobind`); si no, Python usa la versión pura.
- La cola de un `Node` guarda los mensajes sin decodificar: con `queue = 1`
  solo se decodifica el que se entrega.
- Leer de un `Subscriber` ya no se detiene antes de tiempo por un anuncio o un
  mensaje del hub: sigue leyendo lo que ya llegó.
- El código que genera `agmen.load` ya no copia los arreglos de números, y
  convierte los enums más rápido.

## [0.8.0] — 2026-11-03

**Nivel 5: un nodo con varios ritmos y el reloj de Agmen** (RFC 0006,
aceptado). Lo lento ya no frena a lo rápido dentro de un mismo nodo, y el
mismo código corre en tiempo real o simulado.

### Agregado
- **`agmen::Node` (C++) y `agmen.Node` (Python)**: `every(periodo, f)`
  programa por *deadline*; `subscribe` / `@node.on` llaman a tu función cuando
  llega un mensaje; `spin()` / `spin_for()` / `stop()`; `node.now()` es la
  hora de Agmen. `node.publisher<M>(topic)` publica con `t_data = node.now()`.
- **Grupos**: `node.group("ia")` es otro hilo. Lo del grupo principal corre
  una función a la vez (sin candados); grupos distintos corren al mismo
  tiempo. `agmen::Latest<T>`: el último valor, seguro entre hilos.
- **Ciclos saltados**: si una función tarda más que su periodo, los ciclos
  perdidos se saltan (no se recuperan de golpe), se cuentan y se avisan una
  vez cada 5 s, diciendo qué función del grupo fue la lenta (o que la
  computadora despertó tarde al nodo).
- **Colas por suscripción**: `queue = 1` (por defecto) entrega el más reciente
  y cuenta los reemplazados; `queue = N` guarda hasta N y cuenta los
  descartados.
- **Excepciones**: si tu función lanza, el nodo se detiene y `spin()` la
  relanza. Ctrl+C, SIGTERM y el CTRL_BREAK de `agmen run` lo detienen en orden.
- **El reloj de Agmen** (`agmen/clock.hpp`, `agmen.clock`): `now_ns()`,
  `mono_ns()`, modo `real` o `sim`. En simulación sigue al topic `/clock`
  (`Clock{time t;f64 speed;bool paused}`), interpolando entre mensajes, y
  nunca va hacia atrás.
- **`[clock]` en robot.toml**: `mode = "sim"`, `speed`, `paused` y `source`.
  Con `source = "agmen"`, `agmen run` publica `/clock` 50 veces por segundo;
  con el nombre de un nodo, tu simulador manda el tiempo paso a paso. Todos
  los nodos reciben el mismo reloj (`AGMEN_CLOCK`, `AGMEN_CLOCK_SOURCE`).
- **Panel**: tarjeta *Reloj* (pausa, paso, velocidad; operación `clock` del
  WebSocket) y *Ritmo de los nodos* (temporizadores y colas).
- **`agmen node list`** muestra los temporizadores y las colas de cada
  `Node`; el hub las recibe con la operación nueva `stat`.
- `examples/nodos/`: `doble_ritmo` (control a 1 kHz + IA de 80 ms) y
  `cerebro.py`; tutorial, capítulo 12.
- `scripts/node_check.py` en el CI (sim ×2, pausa desde el panel, simulador
  paso a paso, aviso de otro reloj) y la prueba 6 de `paralelo_check`:
  control a 1 kHz con la IA en otro grupo (en el contenedor de pruebas: 3 de
  3000 ciclos saltados; en el mismo grupo: 2262).

### Cambiado
- `wire::now_ns()` (C++) y `wire.now_ns()` (Python) devuelven la hora de
  Agmen; en modo real es la misma de siempre. `wire::wall_ns()` / `wire.wall_ns()`
  dan la de la computadora.
- El campo `clock` del sobre ya se llena con el modo del proceso, y quien
  recibe un mensaje de otro reloj lo avisa una vez (RFC 0001 §8.8).
- `Publisher` es seguro entre hilos (se puede publicar desde varios grupos).
- `agmen topic echo` muestra el tiempo simulado en segundos y no calcula
  latencia contra un reloj distinto.
- El hub no pide declarar `/clock` en robot.toml (es de Agmen).

## [0.7.0] — 2026-11-03

**Nivel 4: tus mensajes en un archivo `.agmen`** (RFC 0005, aceptado). Escribes
un mensaje una sola vez y Agmen genera el código de C++ y de Python. Los bytes
no cambian.

### Agregado
- **Archivos `.agmen`**: `package`, `import`, `const`, `enum` (con base
  entera), `struct`, `message`, arreglos fijos y valores por defecto. Los
  comentarios pasan al código como documentación. Errores con
  archivo:línea:columna y sugerencias (`'float' no existe en Agmen: usa
  'f32'`, `¿quisiste decir 'TROTAR'?`).
- **`agmen gen`**: escribe el `.hpp` de C++ (`--cpp`) y el `.py` de Python
  (`--python`); `--check` muestra cada tipo con su esquema, `schema_id` y
  tamaño; `--check-files` falla si los archivos generados están viejos.
- **`agmen_add_messages(<target> <archivos>...)` en CMake**: genera los
  headers al compilar y los regenera solo cuando cambias el `.agmen`. Funciona
  también desde tu propio proyecto con `add_subdirectory(agmen)`. Necesita
  Python ≥ 3.10, no `pip install`.
- **`agmen.load("arca9.agmen")`**: los tipos en Python sin compilar nada;
  ejecuta el mismo código que `agmen gen --python`.
- C++ generado: los bytes exactos del layout `compact` (relleno en 0),
  `to_string()` para los enums, un error claro si llega un valor de enum que
  no existe, y `static_assert` de que su `schema_id` es el que calculó
  `agmen gen`. En el núcleo: `agmen::wire::filled<T, N>()` y
  `WireError::Kind::BadValue`.
- `examples/mensajes/arca9.agmen` y `arca9_eco` (un perro robot de 12 servos);
  capítulo 11 del tutorial.
- Pruebas: `tests/test_gen.cpp` (el C++ generado contra los vectores),
  `python/test_idl.py` y `scripts/gen_smoke.py` (C++ generado ↔ Python) en el
  CI.

### Cambiado
- El `MotorCommand` del tutorial sale de `examples/tutorial/motor_command.agmen`
  (antes `motor_command.hpp` escrito a mano) y `cerebro.py` usa `agmen.load`.
  Capítulos 2 y 3 actualizados.

### Sin cambios
- El formato de los datos: un tipo generado y uno escrito a mano con el mismo
  esquema son el mismo tipo.

## [0.6.0] — 2026-11-03

**Nivel 3: el panel por WebSocket** (RFC 0002, aceptado). El robot le manda al
navegador los mismos bytes de Agmen que se mandan los nodos, y el navegador
los decodifica.

### Agregado
- **WebSocket** en el puerto del panel (`/ws`, protocolo `agmen.ws.v1`):
  datos en vivo, estado, logs, manejo y control de nodos por una sola
  conexión. `agmen.ws`: WebSocket (RFC 6455) con solo la librería estándar.
- **El navegador decodifica el formato v1** con `agmen.js`, la tercera
  implementación (C++, Python, JavaScript). `python/test_panel_js.py` la
  compara contra Python con los vectores de `tests/vectors/v1.txt`.
- **Submuestreo por cliente** (`max_hz`): cada pestaña pide lo suyo. Colas
  acotadas por conexión: un navegador lento pierde datos, nunca frena al
  robot (se cuentan en `state.bridge.dropped`).
- Panel: **varios topics graficados a la vez**, **inspector** del último
  mensaje (campo por campo, con `seq`, emisor, hora y tamaño; se puede
  congelar) y la tarjeta **"CPU del panel"**.
- **Modo red local con clave:** `agmen run --red` / `agmen web --red`
  imprime el link `http://IP:8080/?t=…`; sin la clave, 401. Clave fija con
  `[web] token` o `--token`.
- **Hombre muerto en el puente:** si el navegador estaba manejando y deja de
  mandar comandos 300 ms (se cortó la señal) o se cierra la conexión, el
  panel manda ALTO y lo dice en los logs.
- **Compatible con Foxglove** (`foxglove.websocket.v1`, solo lectura): cada
  topic es un canal JSON con su JSON Schema (`schema.Layout.json_schema()`).
  Probado con el cliente oficial `@foxglove/ws-protocol`
  (`scripts/foxglove_check.py`, en el CI). `[web] allow_origins` para otros
  visores.
- `examples/tutorial/mirar_panel.py` y el capítulo 10 del tutorial.
- `scripts/web_smoke.py` mide el costo del puente: ~20 % de un núcleo
  reenviando 1000 mensajes/s a 3 navegadores; unos pocos % a 100 Hz.

### Cambiado
- El panel ya no decodifica en Python: solo revisa el sobre y reenvía los
  bytes.
- `/api/state`: las estadísticas van por topic (`stats.topics`) y agrega
  `cpu_s` y `bridge`.

### Quitado
- `/api/stream` (Server-Sent Events): lo reemplaza el WebSocket. `/api/state`
  y los `POST` siguen para scripts.

### Decidido
- RFC 0002 aceptado: bytes al navegador, puente en Python (en C++ en el
  nivel 7, con las cámaras), clave en red, Foxglove en solo lectura. Nivel
  14 nuevo en el roadmap: un visualizador propio, para cuando Agmen esté
  completo.

## [0.5.0] — 2026-11-03

**Nivel 2: topics.** Los nodos se encuentran solos: `Publisher("/imu")`, sin
IPs ni puertos, con cuantos receptores quieras (RFC 0004, aceptado).

### Agregado
- **`agmen hub`**: el directorio de topics de la máquina. Sabe quién publica
  y quién escucha cada topic, pero **los datos van directo** de nodo a nodo:
  si el hub se cae, siguen fluyendo, y al volver los latidos le reconstruyen
  la tabla en ~1 s. Sin multicast. Protocolo de control `agmen-hub/1`, en
  texto simple.
- **Topics en `Publisher`/`Subscriber`** (C++ y Python): si el texto empieza
  con `/`, es un topic; si no, una dirección (como en 0.4). Registro y
  latido automáticos; el primer mensaje no se pierde; cada receptor nuevo
  recibe el anuncio de esquema directo. En C++, sin hilos (`heartbeat()`
  para ciclos lentos).
- **Un topic, un tipo**: publicar otro tipo en un topic existente falla con
  un error claro que dice qué choca con qué.
- **`agmen topic list | info | echo | hz`** y **`agmen node list`**. `topic
  echo` es un receptor más: no le quita el puerto a nadie.
- **Topics esperados** en `robot.toml` (`[[topic]]` con `type` y `required`):
  el hub avisa de errores de dedo ("¿Quisiste decir '/cmd'?"), de tipos
  equivocados y de topics obligatorios sin emisor. Son avisos: el grafo
  sigue siendo dinámico.
- `agmen run` arranca el hub como el nodo `hub` (o reutiliza uno vivo);
  `agmen web` abre uno dentro de su proceso si no hay. `[hub] enabled`.
- El **panel** escucha todos los topics y deja elegir cuál graficar (por
  defecto, el de más mensajes por segundo), con estadísticas por topic.
- El **mux** acepta topics: entradas `topic = "/cmd/teleop"` y `output = "/cmd"`.
- `tutorial_motor --escuchar /cmd`; el robot del tutorial usa topics.
- `net::Address`, `UdpSocket::send_to()` y `local_port()` en C++.
- Pruebas: `python/test_hub.py` (incluye reiniciar el hub sin cortar los
  datos) y `scripts/topics_smoke.py` en el CI (C++ ↔ Python en el mismo
  topic, choque de tipos, 1000 Hz a 1 y a 5 receptores sin pérdidas).
- Tutorial: capítulo 9 (topics); capítulos 5, 6 y 8 actualizados.
- El publisher de ejemplo reporta al final su peor atraso contra el horario
  (`atraso_max=… ms`). `topics_smoke` revisa ese número (< 500 ms) en vez de
  exigir `retrasos=0`, que en las máquinas virtuales de macOS del CI es
  imposible: su `sleep` despierta tarde seguido aunque nada se atrase.

### Sin cambios
- El formato de los datos (v1) es el mismo de 0.4.0: un nodo 0.4 en modo
  dirección habla con uno 0.5.

## [0.4.0] — 2026-11-02

**Nivel 1: el formato de mensajes v1** (RFC 0001). Un mensaje se describe
con una línea de texto y cualquier herramienta lo entiende sin código extra.

### ⚠ Rompe compatibilidad
- El formato de cable pasa de v0 (cabecera de 32 bytes) a **v1 (sobre de 64
  bytes)**. Los nodos de Agmen 0.1–0.3 y 0.4 no se entienden: un nodo 0.4
  que recibe un mensaje v0 lo rechaza diciendo que el emisor se actualice.
  Recompila tus nodos de C++ y actualiza el paquete de Python.
- `type_id` → `schema_id` (= FNV-1a 64 de `"agmen/1 " + kSchema`); los
  nombres viejos (`type_id_v`, `TYPE_ID`, `Header`) siguen como alias.
  `Header.stamp_ns` → `Envelope.t_data` y `Envelope.t_pub`.

### Agregado
- **Sobre v1** en C++ y Python: `header_len` para crecer sin romper,
  `encoding`, `flags`, `topic_id`, `source_id` aleatorio por instancia, dos
  marcas de tiempo (`t_data`: cuándo pasó; `t_pub`: cuándo se publicó) y
  `clock`. Validación completa del RFC 0001 §8 con errores claros.
- **Esquemas en texto** (`agmen.schema`): forma canónica, `schema_id`,
  layout `compact` como un struct de C (alineación y relleno en 0), arreglos
  `T[N]`/`T[N][M]`, structs anidados, `time`/`duration`, N filas por mensaje.
  Errores con sugerencia (`tipo 'float' no existe en Agmen: usa 'f32'`).
- En **C++**, el esquema se valida **al compilar** (`AGMEN_CHECK_SCHEMA`,
  `agmen::wire::schema::check`) y `compact_size_v<M>` da su tamaño. Si
  `encode_payload` no produce lo que mide el esquema, se detecta.
- En **Python**, basta con `SCHEMA` y los campos de un `@dataclass`:
  `encode_payload`/`decode_payload` salen solos del esquema.
- **`agmen::Publisher<M>` / `agmen::Subscriber<M>`** (C++) y
  **`agmen.Publisher` / `agmen.Subscriber`** (Python): llevan `seq`, marcas de
  tiempo, `source_id` y los anuncios de esquema por ti.
- **Anuncio de esquema** (`encoding = 3`, RFC 0001 anexo A): cada emisor
  manda el texto de su esquema antes del primer dato y una vez por segundo.
  Gracias a eso, `TIPO INCOMPATIBLE` dice exactamente qué esquema llegó.
- **`agmen echo IP:PUERTO`**: muestra cualquier mensaje en la terminal (estilo
  YAML o `--json`), sin código para ese tipo.
- **El panel grafica cualquier tipo**: arma solo una gráfica por grupo de
  campos (`ax ay az`, `q[0…11]`, structs anidados) con el valor actual, y
  muestra topic y esquema.
- **Vectores de prueba compartidos** (`tests/vectors/v1.txt`): C++ y Python
  comparan byte por byte en el CI (reto #3 del RFC 0001).
- Prueba de sintaxis del JavaScript del panel (con Node).
- Tutorial: capítulo 8 (tus propios mensajes y `agmen echo`); capítulos 1–5
  actualizados al formato v1.

### Cambiado
- El mux usa el formato v1: a la salida pone su propio `source_id`, y los
  anuncios de esquema no le quitan el mando a nadie.
- El nodo `motor` del tutorial muestra cada error distinto una sola vez.
- CMake se reconfigura solo cuando cambia `VERSION`.
- `docs/PROTOCOLO.md` describe ahora el formato v1.

## [0.3.0] — 2026-11-02

**¿Quién manda?** Prioridad de comandos entre el panel y el modo autónomo, y
la prueba de que Agmen trabaja en paralelo y no en serie.

### Agregado
- `[[mux]]` en `robot.toml` y el comando `agmen mux`: varias fuentes le
  mandan al mismo actuador y manda la de prioridad más alta que esté
  hablando (`hold_ms`); al callarse, el mando pasa sola a la siguiente.
  Nunca inventa comandos, rechaza tipos distintos y renumera `seq`. Avisa en
  los logs cada cambio de mando y al final cuánto pasó de cada fuente.
- El robot del tutorial usa un mux: manejar desde el panel le gana al
  cerebro, sin apagarlo. `cerebro.py --destino`.
- `scripts/paralelo_check.py`: mide en tu computadora (y en el CI) que los
  nodos usan varios núcleos, que un nodo atorado o que imprime sin parar no
  frena a los demás, que Ctrl+C los detiene a todos a la vez y que el panel
  atiende a varios navegadores al mismo tiempo.
- CI en **Linux ARM64** (`ubuntu-24.04-arm`, el procesador de una Raspberry Pi
  con sistema de 64 bits).
- Tutorial: capítulos 6 (¿Quién manda?) y 7 (¿En paralelo o en serie?).

### Corregido
- Un punto en serie escondido: si un nodo imprimía sin parar en una terminal
  lenta (como la de Windows), los demás nodos se bloqueaban en su `print()` y
  su ciclo se atrasaba (un nodo de 50 Hz llegó a 1.5 s de atraso). Ahora
  la salida de cada nodo se lee sin esperar nunca a la terminal; un hilo
  aparte escribe desde una cola acotada y avisa si se saltó líneas, y cada
  nodo muestra hasta 200 líneas/s (el resto se resume).

### Cambiado
- Roadmap: el formato v1 (nivel 1, RFC 0001) pasa a la versión 0.4.0; los
  topics a 0.5.0 y el panel en C++ a 0.6.0.
- GitHub Actions actualizadas a versiones con Node 24 (adiós a los avisos de
  Node 20).

## [0.2.0] — 2026-10-30

**Todo el robot con un solo comando** y un panel web para controlarlo
(RFC 0003). Se acabaron las diez terminales.

### Agregado
- Comando `agmen` (se instala con `pip install agmen`).
- `agmen run robot.toml`: lanza todos los nodos descritos en un archivo, junta
  sus logs en una sola terminal con color por nodo, los reinicia si fallan
  (`restart = "on-failure"`), compila antes si se pide (`before`) y con Ctrl+C
  los detiene a todos de forma ordenada. Errores de configuración con
  sugerencias ("¿Quisiste decir 'name'?").
- Panel web de control: estado de cada nodo con botones iniciar / detener /
  reiniciar, logs de todos los nodos con filtros, gráficas de sensores y
  **manejo del robot** con teclado (W A S D) o botones táctiles. Al soltar, el
  robot frena.
- `agmen web`: el panel solo, sin administrar nodos.
- `examples/tutorial/robot.toml` y capítulo 5 del tutorial.
- Pruebas `scripts/run_smoke.py` en el CI.

### Cambiado
- `tools/agmen-web/bridge.py` se reemplaza por `agmen web`, incluido en el paquete.

### Corregido (encontrado por el primer CI en GitHub)
- Windows: los nodos de Python ya no truenan al imprimir acentos o "→" cuando
  su salida va a un archivo u otro programa (`agmen.ensure_utf8_output()`).
- macOS: el panel ya no tarda en arrancar por una consulta DNS lenta.

### Seguridad
- El panel rechaza peticiones de otros sitios (protección CSRF), recorta los
  comandos de manejo a la velocidad máxima y limita su frecuencia.

## [0.1.0] — 2026-10-30

Primera versión pública: **Nivel 0**.

### Agregado
- Núcleo en C++20 (`#include <agmen/agmen.hpp>`, `namespace agmen::`) con CMake.
- Formato de cable v0: header de 32 bytes, `type_id` por hash del esquema y
  errores claros (`agmen::wire::WireError`).
- Socket UDP multiplataforma (Windows/Linux/macOS) y sleep de alta resolución
  en Windows.
- Ejemplos `publisher` y `subscriber` con medición de latencia y pérdidas.
- Paquete de Python `agmen` (implementación de referencia del formato).
- Prototipo de interfaz web `tools/agmen-web` (el navegador dibuja; el robot
  solo publica).
- Tutorial: capítulos 0 a 4.
- RFC 0001 (formato de mensajes v1, **aceptado**) y RFC 0002 (interfaz web,
  propuesta).
- CI en Windows (MSVC), Linux (GCC + sanitizers) y macOS (Clang).

[Sin publicar]: https://github.com/flkochu/Agmen/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/flkochu/Agmen/releases/tag/v0.2.0
[0.1.0]: https://github.com/flkochu/Agmen/releases/tag/v0.1.0
