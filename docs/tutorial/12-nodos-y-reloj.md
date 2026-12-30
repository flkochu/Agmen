# Capítulo 12 — Un nodo con varios ritmos y el reloj de Agmen

*Disponible desde Agmen 0.8.0 · ⏱ 25 minutos*

Un robot hace cosas a velocidades muy distintas **dentro del mismo programa**:

- el **control** de los motores, cada milisegundo (1 kHz);
- leer sensores cada vez que llegan;
- **planear** (o una IA) unas pocas veces por segundo, y a veces tarda mucho.

Hasta ahora escribías ese lazo a mano (`receive()`, calcular cuándo toca cada
cosa…). Desde Agmen 0.8 hay un **`Node`** que lo hace por ti, y un **reloj de
Agmen** con el que el mismo código corre en el robot real y en una
simulación más rápida, más lenta o en pausa.

## 1. El nodo

[`examples/nodos/doble_ritmo.cpp`](../../examples/nodos/doble_ritmo.cpp), lo
importante:

```cpp
agmen::Node node("doble_ritmo");
auto pub = node.publisher<MotorCommand>("/cmd");
agmen::Latest<float> plan;   // la IA escribe, el control lee

node.every(1ms, [&] {        // 1 kHz
    const float v = plan.get_or(0.0f);
    pub.publish(MotorCommand{.left = v, .right = v});
});

auto ia = node.group("ia");                               // otro hilo
node.every(100ms, [&] { plan.set(planear(80)); }, ia);    // 10 Hz, tarda 80 ms

node.spin();   // hasta Ctrl+C
```

- **`every(periodo, función)`** llama a tu función cada `periodo`. Programa
  por *deadline*: el ciclo *k* es en `inicio + k·periodo`, así que el atraso
  nunca se acumula.
  Un topic muy rápido tampoco los deja sin correr: en cada vuelta, el nodo
  recibe al menos 32 mensajes y luego le toca al siguiente temporizador.
- **`node.spin()`** corre todo hasta Ctrl+C (o hasta que `agmen run` lo
  detenga). Si una de tus funciones lanza una excepción, el nodo se detiene y
  `spin()` la vuelve a lanzar: nunca falla en silencio. Para detener los
  motores al cerrar, mira el final de la sección 4.
- Si llega un **paquete mal hecho** (basura, un anuncio inválido, un mensaje
  que no se puede decodificar), el nodo no se detiene: lo descarta, lo cuenta
  (`invalid` en `node.subscriptions()`) y avisa
  `⚠ '…': descarté un paquete inválido: …. El nodo sigue.` Un paquete de la
  red no debe poder apagar tu robot.
- `pub.publish(...)` pone `t_data = node.now()`, la hora de Agmen (§4).

## 2. Los grupos: lo lento no frena a lo rápido

Lo que no tiene grupo corre en el **grupo principal**, una función a la vez.
Es lo más simple: no necesitas candados (*mutex*) para compartir variables.

Pero si `planear` tarda 80 ms en el mismo grupo, durante esos 80 ms el control
no puede correr. Compruébalo:

```bash
cmake --build build
./build/bin/doble_ritmo 3                 # la IA en OTRO grupo
./build/bin/doble_ritmo 3 --mismo-grupo   # la IA en el grupo principal
```

```
[doble_ritmo] every(1 ms) (principal): 2996 veces, 3 saltados, peor atraso 3.5 ms
...
[doble_ritmo] ⚠ every(1 ms): 702 ciclos saltados en el último segundo (peor atraso 79.2 ms, grupo principal).
               Lo más lento del grupo principal: every(100 ms) tardó 80.0 ms. Ponlo en otro grupo: node.group("lento")
[doble_ritmo] every(1 ms) (principal): 737 veces, 2262 saltados, peor atraso 79.29 ms
```

Con `node.group("ia")`, la IA tiene **su propio hilo**: los dos corren al
mismo tiempo y el control da sus 3000 ciclos. Esta es la prueba 6 de
`python scripts/paralelo_check.py` (capítulo 7), que corre en el CI.

⚠ Lo de grupos distintos corre **a la vez**: si comparten datos, protégelos.
`agmen::Latest<T>` es un buzón que guarda el último valor y es seguro entre
hilos (`set`, `get`, `get_or`).

💡 **¿Y los ciclos saltados?** Si una función tarda más que su periodo, Agmen
**no** recupera los ciclos perdidos de golpe (sería mandar 80 comandos viejos
seguidos a un motor): se los salta, sigue a su ritmo, los cuenta y te avisa
quién tuvo la culpa.

## 3. Suscribirse: el más reciente

```cpp
node.subscribe<ImuSample>("/imu", [&](const auto& s) { imu = s.message; });
```

Tu función recibe `const agmen::Sample<M>&` (sobre + mensaje) o solo
`const M&`. Si los mensajes llegan más rápido de lo que tu función los
procesa:

| Opción | Qué pasa |
|---|---|
| `queue = 1` (por defecto) | Recibes **el más reciente**; los que se acumularon se reemplazan y se cuentan. Lo correcto para sensores y comandos: nunca actúas con un dato viejo |
| `{.queue = 100}` | Guarda hasta 100; si se llena, descarta el más viejo y lo cuenta |

## 4. Lo mismo en Python

[`examples/nodos/cerebro.py`](../../examples/nodos/cerebro.py):

```python
node = agmen.Node("cerebro")

@node.on(msgs.MotorCommand, "/cmd")      # queue=1: el más reciente
def comando(s):
    ultimo["cmd"] = s.message

@node.every(1.0)                          # cada segundo
def reporte():
    sub = node.subscriptions()[0]
    print(f"t = {node.now() / 1e9:.1f} s · llegaron {sub.received} · reemplazados {sub.replaced}")

node.spin()
```

⚠ **El GIL.** En Python, `node.group("x")` también es otro hilo, pero dos
funciones en **Python puro** no calculan al mismo tiempo. NumPy, PyTorch y
`time.sleep` sí sueltan el GIL mientras trabajan. Si tienes un cálculo pesado
en Python puro, ponlo en **otro nodo** (otro proceso): ahí sí corre en
paralelo de verdad (capítulo 7).

### Detener los motores al cerrar

`spin()` regresa cuando presionas Ctrl+C. Lo que escribas después es lo último
que hace tu nodo: ahí va la orden de detener. Si `pub` publica `MotorCommand`:

```python
try:
    node.spin()
finally:                                  # también si una función tuya falla
    pub.publish(MotorCommand(left=0.0, right=0.0))
```

En C++ es igual: la orden va después de `node.spin()`, y también en un `catch`
por si una función tuya falla.

- **Un segundo Ctrl+C antes de 1 segundo no corta esa orden** (desde Agmen
  0.15.0, en desarrollo). Presionarlo dos veces seguidas ya no deja los motores
  andando.
- **Pasado 1 segundo, otro Ctrl+C sí mata al nodo**, para que puedas cerrar uno
  trabado. Por eso la orden debe ser corta: si tarda más de 1 segundo, ese
  Ctrl+C la puede cortar.
- **Si no se cierra con nada.** Pasa cuando el programa se queda trabado dentro de
  una biblioteca, por ejemplo la de una cámara: en Python puro (`agmen --version`
  lo dice), siempre; con el núcleo de C++, solo si se traba en lo que va después
  de `spin()`. Con `agmen run` no tienes que hacer nada: si un nodo no cierra en unos
  5 segundos, lo mata. Si lo corriste a mano, mátalo desde otra terminal con
  `kill -9` y su número de proceso (lo da `pgrep -f mi_nodo.py`), o en Windows
  desde el Administrador de tareas. El núcleo de C++ se explica en el
  [capítulo 13](13-python-rapido-y-numpy.md).

⚠ Un nodo que muere así ya no manda la orden de detener. Por eso el nodo que
mueve los motores también debe frenar solo cuando dejan de llegarle comandos,
como el `motor` del [capítulo 2](02-tu-primer-nodo.md).

## 5. El reloj de Agmen: simular más rápido, más lento o en pausa

Los nodos nunca leen el reloj de la computadora: usan **el de Agmen**
(`node.now()`, `agmen::clock::now_ns()`). Un solo interruptor en
`robot.toml` decide cuál es, para **todo** el robot
([`examples/nodos/robot.toml`](../../examples/nodos/robot.toml)):

```toml
[clock]
mode = "sim"        # "real" (por defecto) | "sim"
speed = 1.0         # 0.5 = la mitad de rápido, 2.0 = el doble
```

```bash
agmen run examples/nodos/robot.toml
```

💡 Con `agmen run --sim` no hace falta escribir `[clock]`: el perfil `sim`
ya usa el reloj de simulación. Lo explicamos en el
[capítulo 5, sección 6](05-un-solo-comando.md#6-perfiles-el-mismo-robottoml-para-el-robot-y-para-simulación).
Sin `--sim`, este bloque sigue mandando en el perfil `real`.

En el panel aparece la tarjeta **Reloj**: **⏸ pausar**, **paso** (avanza 0.1 s
simulados) y la **velocidad**. Pruébalo:

- A **×2**, el control "de 1 ms" corre cada 0.5 ms reales y `cerebro` reporta
  dos veces por segundo.
- En **pausa**, ningún `every` se dispara y `node.now()` no avanza.
- Los mensajes llevan `clock = sim` en el sobre. Si alguien publica con el
  reloj real en un robot simulado (por ejemplo, un nodo que corriste a mano
  fuera de `agmen run`), el que lo recibe avisa **una vez**:
  `⚠ '/cmd' llega con reloj real y este nodo usa reloj simulación`.

💡 El salto del botón **paso** no cuenta como ciclos saltados: no verás
`⚠ every(…): N ciclos saltados` por dar un paso. Ese aviso sale solo cuando
de verdad hay atraso (una función que tarda más que su periodo, o el sistema
que despierta tarde al nodo). Un paso tampoco cuenta como hueco para el
vigilante de `max_gap_ms`.

### Tu propio simulador manda el tiempo

Si tu simulador (o el de Arca9) calcula la física paso a paso, que sea él
quien diga qué hora es:

```toml
[clock]
mode = "sim"
source = "simulador"     # el nombre de su [[node]]
```

El simulador publica `agmen.clock.Clock` en el topic `/clock` cada vez que
avanza un paso:

```python
pub = agmen.Publisher(agmen.clock.Clock, "/clock")
t += 10_000_000                                # avancé 10 ms
pub.publish(agmen.clock.Clock(t=t), t_data=t)
```

y el tiempo de **todos** los nodos **solo avanza cuando él lo dice**: si el
simulador se tarda, el robot espera.

## 6. Ver los ritmos

```bash
agmen node list
```

```
# temporizadores y suscripciones de agmen.Node
nodo         grupo      qué                corrió            
doble_ritmo  principal  every(1 ms)        13939 veces       a tiempo
doble_ritmo  ia         every(100 ms)      86 veces          a tiempo
cerebro      principal  on(/cmd) cola=1    5813 entregados   73 reemplazados
```

Lo mismo aparece en el panel, en **Ritmo de los nodos**.

## 7. ¿Y mis lazos de siempre?

Siguen funcionando igual. `Publisher`, `Subscriber` y `receive()` no
cambiaron: el `Node` es más cómodo, no obligatorio. Lo único nuevo es que
ahora también ellos usan el reloj de Agmen (en modo real es la misma hora de
siempre).

## 8. Hilos propios y cómo termina el programa

Puedes crear tu propio hilo (`threading.Thread`) que publique o reciba con
Agmen. Dos reglas para que el programa termine bien.

**1. Pon `daemon=True` al hilo que espera mensajes.** Python espera a los
hilos que no son *daemon* antes de salir. Un hilo que espera sin límite no
termina nunca, así que el programa tampoco.

**2. Revisa `None` en el hilo.** Al salir, Agmen hace que `receive()` regrese
`None` en los hilos que siguen vivos.

Guarda este ejemplo como `examples/tutorial/hilo_propio.py`, junto a
`cerebro.py`:

```python
"""Un hilo propio que recibe comandos. Se queda dentro de receive() al salir."""
import threading
import time
from pathlib import Path

import agmen

MotorCommand = agmen.load(Path(__file__).with_name("motor_command.agmen")).MotorCommand
sub = agmen.Subscriber(MotorCommand, "127.0.0.1:7500")


def escuchar():
    while True:
        s = sub.receive()           # sin límite: espera hasta que llega algo
        if s is None:               # Agmen devuelve None cuando el programa está saliendo
            break
        print(f"[hilo] izq={s.message.left:+.2f} der={s.message.right:+.2f}")


# daemon=True: Python no espera a este hilo antes de salir.
threading.Thread(target=escuchar, daemon=True).start()

pub = agmen.Publisher(MotorCommand, "127.0.0.1:7500", topic="/cmd")
for _ in range(3):
    pub.publish(MotorCommand(left=0.6, right=0.6))
    time.sleep(0.1)
print("[main] fin")
```

```bash
python3 examples/tutorial/hilo_propio.py
```

```
[hilo] izq=+0.60 der=+0.60
[hilo] izq=+0.60 der=+0.60
[hilo] izq=+0.60 der=+0.60
[main] fin
```

⚠ Este ejemplo usa el puerto 7500. Si el motor del capítulo 2 sigue
corriendo, ciérralo antes.

Si quitas el `if s is None`, el hilo falla al salir: `s` es `None` y
`s.message` lanza `AttributeError: 'NoneType' object has no attribute
'message'`. El programa termina igual, pero ese error no es lo que querías.

### Qué pasa en los otros hilos al salir

Desde que el programa empieza a salir, las llamadas que hacen otros hilos
cambian así:

| Qué llamas desde otro hilo | Al salir |
|---|---|
| `publish()` | no manda y regresa `False` |
| `receive()` | regresa `None`, aunque no le hayas puesto límite |
| `spin()` / `spin_for()` | regresan |
| crear un `Publisher` o un `Subscriber` | lanza `RuntimeError` (agmen se está cerrando) |
| una función de un `Node` | ya no se llama |

Crea tus `Publisher` y `Subscriber` **antes** de salir, no en el último momento.

### Si un hilo no termina a tiempo

Agmen espera hasta **2 segundos** a lo que ya estaba dentro de agmen. Si no
termina, imprime **una** línea y el programa sale igual, con su código de
salida. Por ejemplo, un `spin()` en un hilo propio, y una función de `Node`
en su propio grupo que duerme 4 segundos (`time.sleep(4)`). El programa
termina a los 0.3 s, pero esa función sigue dentro de agmen:

```
[main] fin
[agmen] ⚠ al salir no terminaron (esperé 2.0 s): 1 en spin(), 1 en una función de un Node. El programa sale igual; esos hilos se quedan detenidos hasta que termine. Para evitarlo, detén tus hilos que usan agmen (o llama a node.stop()) antes de salir, y que las funciones de un Node sean cortas.
```

Lee la línea: dice cuánto esperó, qué quedó corriendo y qué hacer. Para
evitarlo:

- Detén tus hilos (con una bandera, o `node.stop()`) antes de que termine el
  programa.
- Haz las funciones de un `Node` cortas. Lo lento va en otro grupo, como en
  la sección 2.

### Límites que debes saber

- Un hilo que se queda detenido depende de la plataforma. En Linux (con
  glibc) se queda quieto hasta que termina el programa, y la salida es limpia.
  Fuera de Linux, por ejemplo en Windows y macOS, el aviso dice que el
  programa puede terminar con un error de Python al salir.
- Con un `spin()` girando, el primer Ctrl+C lo usa Agmen para detener los
  nodos. Por eso no acorta la espera de 2 segundos.
- Con Python 3.12 y el núcleo de C++ (el que se usa por defecto), un programa
  así podía abortar al salir con `terminate called without an active
  exception`. Con Python 3.13 nunca abortó. Esta corrección llega en la versión
  0.14.0; desde ella, el comportamiento al salir es el
  mismo en los dos.

## 9. Varios hilos, el mismo objeto

Un `Publisher` o un `Subscriber` se pueden usar desde **varios hilos a la
vez**. No necesitas candados para llamar a sus métodos.

### Qué puedes hacer

Desde varios hilos, a la vez, puedes llamar a cualquier método o propiedad de
`Publisher`, `Subscriber`, `RawPublisher`, `RawSubscriber`, `Node` y
`agmen.clock`, sobre el **mismo** objeto. El programa no se cae, no se
corrompe nada y no se cuelga.

- **`publish()` desde varios hilos:** cada mensaje sale entero, una sola vez,
  con su propio `seq`. El orden entre hilos no se garantiza. Dentro de un mismo
  hilo, sí.
- **`receive()` desde varios hilos:** se turnan. Cada mensaje lo recibe **un
  solo hilo**.

Guarda este ejemplo como `hilos_varios.py`, en `examples/tutorial/`, junto a
`motor_command.agmen`:

```python
"""Varios hilos publican y reciben con el mismo Publisher y Subscriber."""
import threading
from pathlib import Path

import agmen

MotorCommand = agmen.load(Path(__file__).with_name("motor_command.agmen")).MotorCommand
sub = agmen.Subscriber(MotorCommand, "127.0.0.1:7520")
pub = agmen.Publisher(MotorCommand, "127.0.0.1:7520", topic="/cmd")

recibidos = []                 # los seq que llegaron
candado = threading.Lock()     # la lista la usan varios hilos: protégela tú


def escuchar():
    while True:
        s = sub.receive(timeout=2.0)   # None: pasaron 2 s sin mensajes
        if s is None:
            break
        with candado:
            recibidos.append(s.envelope.seq)


def publicar(n):
    for _ in range(n):
        pub.publish(MotorCommand(left=0.5, right=0.5))


recs = [threading.Thread(target=escuchar) for _ in range(2)]
pubs = [threading.Thread(target=publicar, args=(50,)) for _ in range(3)]
for t in recs + pubs:
    t.start()
for t in pubs + recs:
    t.join()

print(f"publicados: 150 · recibidos: {len(recibidos)} · seq distintos: {len(set(recibidos))}")
```

```bash
python3 examples/tutorial/hilos_varios.py
```

```
publicados: 150 · recibidos: 150 · seq distintos: 150
```

Agmen cuida sus propias variables. **Tu** lista `recibidos` la comparten dos
hilos, así que la proteges con un `threading.Lock`.

⚠ Por UDP, un mensaje se puede perder si la red se satura. El ejemplo cuenta
lo que llegó; no supone que llegue todo.

⚠ Este ejemplo usa el puerto 7520. Si otro programa lo usa, cámbialo.

### Cerrar desde otro hilo

Puedes llamar a `close()` desde otro hilo, aunque haya hilos dentro de
`receive()` o de `publish()`:

- `close()` regresa en **menos de 1 segundo**.
- Los hilos que estaban dentro reciben un `RuntimeError` con "ya se cerró":

| Objeto | Mensaje |
|---|---|
| `Publisher` | `el Publisher ya se cerró` |
| `Subscriber` | `el Subscriber ya se cerró` |
| `RawPublisher` | `el RawPublisher ya se cerró` |
| `RawSubscriber` | `el RawSubscriber ya se cerró` |

- Cuando regresa `close()` de un `Subscriber`, su puerto ya está libre. Puedes
  abrir otro `Subscriber` en ese mismo puerto.
- Si un hilo se quedó atorado dentro de `receive()` y no sale a tiempo,
  `close()` no espera para siempre: regresa y avisa una vez por stderr
  ("`close()` del Subscriber regresó sin liberar el puerto…"). El puerto se
  libera cuando ese hilo salga.
- Cerrar dos veces, o desde dos hilos a la vez, no hace daño.

💡 Esto es distinto de salir del programa (sección 8). Al salir, `receive()`
regresa `None`. Al cerrar un objeto desde otro hilo, el hilo que esperaba
recibe `RuntimeError`. Un `receive()` sin límite de tiempo también lo recibe.

Las propiedades de solo lectura, como `subscribers` o `seq`, también se pueden
leer mientras otro hilo publica o recibe.

### Lo que no se garantiza

- El orden entre mensajes que publican hilos distintos.
- Usar en el hijo un objeto creado antes de un `fork()`. Ver la sección 10.
- En C++, un `Subscriber` sigue siendo de un solo receptor a la vez. Lo de esta
  sección es la garantía de los objetos de **Python**.

### Ojo con `RawSubscriber`

`receive_raw()` entrega **todos** los paquetes, también los anuncios de
esquema. El publicador repite el anuncio cada segundo y lo manda también a cada
receptor nuevo. Un anuncio tiene `encoding` igual a 3 (`wire.ENC_SCHEMA`) y no
es un mensaje. Si cuentas mensajes por `seq`, sáltatelos:

```python
from agmen import wire
from agmen.pubsub import RawSubscriber

raw = RawSubscriber("127.0.0.1:7521")
paquete = raw.receive_raw(timeout=1.0)     # (bytes, "ip:puerto") o None
if paquete is not None:
    env, _ = wire.parse(paquete[0])
    if env.encoding != wire.ENC_SCHEMA:    # 3 = anuncio de esquema: no es un mensaje
        print("mensaje con seq", env.seq)
```

## 10. `fork` y `multiprocessing`

Regla: **después de un `fork`, los objetos de Agmen que ya existían son del
padre. En el hijo, crea los tuyos.**

El hijo recibe una copia del objeto, pero el registro en el hub y la memoria
compartida siguen siendo del padre. Por eso el hijo no puede usarlos.

Esto aplica a `Publisher`, `Subscriber`, `RawPublisher`, `RawSubscriber` y
`Node`. Con un objeto heredado en el hijo:

- `close()`, salir de un `with` o terminar el hijo: no le hacen nada al padre.
  El padre sigue recibiendo y publicando sin hueco.
- Cualquier otra cosa (`publish()`, `receive()`, las propiedades…) lanza un
  error. Verás esto:

```
RuntimeError: este Publisher es del proceso padre (pid 12345): después de un fork, crea uno nuevo en el hijo
```

El número del pid cambia. La solución es crear el objeto dentro del hijo:

```python
"""Un hijo de fork crea su propio Subscriber y recibe del padre."""
import multiprocessing
import time
from pathlib import Path

import agmen

MotorCommand = agmen.load(Path(__file__).with_name("motor_command.agmen")).MotorCommand
PUERTO = "127.0.0.1:7540"

# Creado ANTES del fork: en el hijo, este Publisher es del padre.
pub = agmen.Publisher(MotorCommand, PUERTO, topic="/cmd")


def hijo(listo):
    # El hijo crea SU propio Subscriber. Usar `pub` aquí daría RuntimeError.
    try:
        pub.publish(MotorCommand(left=0.0, right=0.0))
    except RuntimeError as error:
        print(f"hijo, error esperado: {error}")
    sub = agmen.Subscriber(MotorCommand, PUERTO)
    listo.set()
    s = sub.receive(timeout=3.0)
    if s is None:
        print("hijo: no llegó nada")
    else:
        print(f"hijo recibió: left={s.message.left} right={s.message.right}")
    sub.close()


if __name__ == "__main__":
    contexto = multiprocessing.get_context("fork")  # fork explícito
    listo = contexto.Event()
    p = contexto.Process(target=hijo, args=(listo,))
    p.start()
    listo.wait(5)          # el hijo ya se suscribió...
    time.sleep(0.3)        # ...y le damos un momento para que el padre lo vea
    pub.publish(MotorCommand(left=0.5, right=-0.5))
    p.join()
    pub.close()
```

Guárdalo como `fork_hijo.py` en `examples/tutorial/`, junto a
`motor_command.agmen`, y córrelo desde la raíz del repositorio:

```bash
python3 examples/tutorial/fork_hijo.py
```

Salida (el pid cambia):

```
hijo, error esperado: este Publisher es del proceso padre (pid 12345): después de un fork, crea uno nuevo en el hijo
hijo recibió: left=0.5 right=-0.5
```

Lo que conviene saber:

- Pedimos `fork` de forma explícita con `get_context("fork")`. Así el ejemplo
  no depende de cuál es el método por defecto de tu Python.
- En Windows no hay `fork`. `multiprocessing` arranca el hijo desde cero: no
  hereda nada, y crea sus objetos igual.
- Un hilo del padre que estaba dentro de `receive()` o `publish()` al hacer el
  `fork` no cuelga al hijo. Aun así, el hijo no usa ese objeto: crea el suyo.
- Esta regla es para los objetos de Python. Un programa de C++ que haga
  `fork()` no tiene esta garantía.

## Lo que aprendiste

- Después de un `fork`, los objetos heredados son del padre: en el hijo, crea
  los tuyos.
- `every` para cada ritmo, `subscribe`/`on` para cada mensaje, `spin()` para
  correrlo todo. La orden de detener los motores va después de `spin()`.
- Varios hilos pueden usar el mismo `Publisher` o `Subscriber`. Cada mensaje
  lo recibe un solo hilo, y `close()` despierta a los que esperan.
- Lo lento va en otro grupo (`node.group`): su propio hilo, y el control no
  pierde ciclos. En Python puro, lo pesado va en otro nodo.
- `queue = 1` te da siempre el dato más reciente.
- Con `[clock] mode = "sim"` todo el robot corre en tiempo simulado; desde el
  panel lo pausas, lo avanzas o lo aceleras, o tu simulador manda el tiempo.
- Un hilo propio va como `daemon=True`, y revisa `None` en `receive()`.
  Al salir, `publish()` regresa `False` y `spin()` regresa.

**Siguiente:** [capítulo 13 — Python rápido y NumPy](13-python-rapido-y-numpy.md).
