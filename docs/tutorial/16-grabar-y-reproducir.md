# Capítulo 16 — Grabar y reproducir: tu robot como dataset

*Disponible desde Agmen 0.12.0 · ⏱ 25 minutos*

Hasta ahora, lo que pasaba en tu robot se perdía en cuanto pasaba. Desde la
0.12 (RFC 0010) puedes **grabar** todos los topics en un archivo `.mcap`,
**reproducirlo** con su tiempo original (tus nodos no notan la diferencia),
**verlo** en el panel o en Foxglove y convertirlo en **tablas para entrenar**.

```
  robot ──► agmen record ──► vuelta1.mcap ──► agmen play ──► tus nodos, como si fuera el robot
                                  │
                                  ├──► el panel (en tu navegador) y Foxglove
                                  └──► agmen.Recording y Parquet ──► pandas, PyTorch…
```

## 1. Graba

Con el robot del tutorial (prende el *cerebro* desde el panel, ▶ en *Nodos*,
para que también haya comandos):

```bash
agmen run examples/tutorial/robot.toml --record
```

```
agmen │ ⏺ grabando todos los topics en examples/tutorial/grabaciones/agmen-2026-11-05_15-30-12.mcap
agmen │ ⏺ agmen-2026-11-05_15-30-12.mcap: 160 kB, 10 s · /cmd 20/s, /cmd/cerebro 20/s, /imu 100/s
...
agmen │ ⏹ examples/tutorial/grabaciones/agmen-2026-11-05_15-30-12.mcap: 1680 mensajes, 192 kB, 12.0 s
```

Ctrl+C detiene los nodos y **después** cierra el archivo: se guarda hasta el
último mensaje. La grabación queda en `grabaciones/`, junto a tu `robot.toml`.

Otras formas de grabar:

- **El botón ⏺ grabar** del panel (tarjeta *Grabación*), con `agmen run`.
- **Siempre**, con `[record]` en `robot.toml`:

  ```toml
  [record]
  topics = ["/imu", "/cmd"]     # o "*" (todos, lo normal)
  dir = "grabaciones"           # relativo a robot.toml
  split = "1GiB"                # un archivo nuevo cada 1 GiB (o "10min")
  # auto = false                # no grabar solo: con --record o el botón del panel
  ```
- **Sin `agmen run`**, en otra terminal:

  ```bash
  agmen record                                  # todos los topics → agmen-2026-11-05_15-30-12.mcap
  agmen record -o vuelta1.mcap /camara /imu     # solo esos dos
  ```

  Si tu robot corre en simulación, graba con `agmen run --record` (o corre
  `agmen record` con `AGMEN_CLOCK=sim`): el tiempo de la grabación debe ser el
  del robot. Si no, `agmen record` te lo avisa.

💡 **El grabador nunca frena a nadie.** Recibe como un nodo más (por memoria
compartida si está en la misma computadora) y escribe en otro hilo. Si el
disco no alcanza, descarta, lo dice y lo deja escrito en el archivo:

```
⚠ grabación: se perdieron 37 mensajes de /camara: el disco no alcanza (escribe 21.0 MB/s y llegan 28.1 MB/s).
  Graba menos topics o publica ImagenComprimida
```

## 2. ¿Qué grabé?

```bash
agmen info examples/tutorial/grabaciones/agmen-2026-11-05_15-30-12.mcap
```

```
examples/tutorial/grabaciones/agmen-2026-11-13_22-40-16.mcap  (487 kB, 27.7 s)
  grabado con Agmen 0.13.0 en vm, reloj real, perfil real, 2026-11-13T22:40:16+00:00
  topic         tipo          mensajes  frecuencia
  ────────────  ────────────  ────────  ──────────
  /cmd          MotorCommand  354       12.8/s
  /cmd/cerebro  MotorCommand  359       13.0/s
  /cmd/teleop   MotorCommand  21        0.8/s
  /imu          ImuSample     2769      100.0/s
  /mux/ruedas   MuxEstado     29        1.0/s
  sin pérdidas
  adjuntos: robot.toml
  no leí los datos, solo el índice. Para revisarlos completos, sin tocar el archivo: agmen info --reparar examples/tutorial/grabaciones/agmen-2026-11-13_22-40-16.mcap
```

- El archivo es **MCAP**, el formato de grabaciones de ROS 2 y de Foxglove,
  con **los mismos bytes** que viajaron por la red (sobre y payload): cualquier
  lector de Agmen (C++, Python, el panel) los entiende.
- Trae tu `robot.toml` adjunto: la grabación se explica sola.
- Desde Agmen 0.14.0, si la grabación la hizo `agmen run`, la línea de
  `agmen info` dice también el perfil (`reloj real, perfil real, …`). Con
  `agmen record` suelto no aparece, y las grabaciones de versiones anteriores
  se leen igual.
- Si el grabador se cayó a la mitad (un corte de luz), se pierde como mucho el
  último segundo y el archivo se lee igual. `agmen info` te dice que le falta
  el índice (o que se sigue grabando).
- **Para revisar o arreglar una grabación, `agmen info --reparar vuelta1.mcap`.** La lee
  entera y **nunca toca tu archivo**. Si está bien, te lo dice. Si no, copia al lado todo lo
  que se puede leer, también lo que va después de una parte dañada:
  `vuelta1-reparada.mcap` si se leyó todo lo que había, o `vuelta1-rescatada.mcap` si algo
  no se pudo leer, y te dice de qué hora a qué hora. En un archivo de otra herramienta que no use
  bloques, después de un mensaje con el largo dañado ya no busca nada más, y te lo dice. Borra la original tú, cuando
  compruebes la copia.
- Sin `--reparar`, `agmen info` no lee los datos: puede no ver una parte dañada. Si `agmen
  play`, `agmen export`, el panel o tu programa llegan a ella, el error dice desde qué hora y
  cómo rescatar lo demás.

## 3. Reprodúcela

```bash
agmen play vuelta1.mcap                     # todos los topics, cada mensaje a su tiempo
agmen play vuelta1.mcap --rate 2 --loop     # al doble, una y otra vez
agmen play vuelta1.mcap /imu                # solo la IMU
```

Cada mensaje sale **cuando le toca**, por su topic y con **los mismos bytes**,
salvo el campo `clock` del sobre, que dice `replay`. Y `agmen play` publica
`/clock` con **la hora de la grabación** (el reloj del capítulo 12, en modo
`replay`): `node.now()`, `every()` y el `t_data` de lo que publican tus nodos
están en el tiempo de la grabación. Para eso tus nodos corren con
`AGMEN_CLOCK=replay`… o, mucho más fácil, con `agmen run`:

```bash
agmen run examples/tutorial/robot.toml --play vuelta1.mcap
```

```
agmen │ perfil replay · reloj de la grabación · no corren: imu, motor (perfil real), mundo (perfil sim)
```

- `--play` pone a **todos** los nodos en el tiempo de la grabación: no hay forma
  de olvidar uno.
- El sensor `imu` y el `motor` **no corren**: los dos son `profile = "real"`.
  La grabación sustituye al sensor, y el motor no se mueve con datos de ayer.
  El mux y el panel sí corren, con los datos de ayer.
- Con `--skip imu` solo verás un aviso de que no hace falta: el perfil ya deja
  fuera a ese nodo.
- En el panel, la tarjeta *Reloj* dice **reproducción**, cuánto va y cuánto
  dura, con pausa, paso y velocidad.

> **Cambio desde Agmen 0.14.0.** En la 0.13.0, `--play` arrancaba **todos**
> los nodos. Ahora usa el perfil `replay`, y los nodos con `profile = "real"`
> **no arrancan**. La razón: un motor no debe moverse con los datos de ayer.
> Los `robot.toml` sin perfiles no cambian: `--play` arranca los mismos nodos
> que antes.
>
> Con el archivo del [capítulo 5, sección 6](05-un-solo-comando.md#6-perfiles-el-mismo-robottoml-para-el-robot-y-para-simulación):
>
> ```bash
> agmen run examples/tutorial/perfiles.toml --play vuelta1.mcap
> ```
>
> ```
> agmen │ perfil replay · reloj de la grabación · no corren: imu, motor (perfil real), imu (perfil sim)
> ```
>
> Si de verdad quieres los nodos `real` (por ejemplo, para probar tu cerebro
> con el motor de verdad), dilo con `--profile real`:
>
> ```bash
> agmen run examples/tutorial/perfiles.toml --play vuelta1.mcap --profile real
> ```
>
> Agmen avisa, para que no te sorprenda:
>
> ```
> agmen │ ⚠ corren nodos del perfil real con el reloj de la grabación: imu, motor. Si tocan hardware, se van a mover con datos grabados (también si los arrancas desde el panel): quítalos con --skip, o corre sin --profile real
> ```

🧪 **Prueba tu IA nueva con los datos de ayer.** Graba `/imu` y `/cmd`; luego
reproduce solo la IMU (`--play-topic /imu`) y corre tu cerebro nuevo: compara
el `/cmd` que calcula con el grabado.

⚠ **El reloj nunca va hacia atrás** (capítulo 12): tus nodos ya vieron un
tiempo más adelantado. Para volver al principio, detén `agmen run` y córrelo
otra vez. Si un nodo que corre con el reloj real recibe un mensaje de una
grabación, lo avisa una vez (`'/imu' llega con reloj reproducción…`).

## 4. Mírala en el navegador (y en Foxglove)

```bash
agmen web vuelta1.mcap
```

O **arrastra el `.mcap` al panel** (o *Grabación → abrir .mcap…*). El
navegador la lee y la decodifica solo, sin robot en medio: tienes las
gráficas, la cámara y el inspector de siempre, y una **barra de tiempo** para
reproducir, pausar, cambiar la velocidad y **saltar a cualquier punto**.

- Lee el archivo **por partes**, con el índice de MCAP: una grabación de varios
  GB abre al instante (solo lee lo que muestra).
- Mientras ves una grabación, el panel no maneja el robot (los datos no son de
  ahora). *cerrar* vuelve a lo que llega en vivo.
- Si grabaste con `--compress zstd`, ábrela con `agmen web archivo.mcap` (el
  navegador no trae zstd; Agmen la descomprime). Sin comprimir o con `lz4`,
  arrastrarla también funciona.

**Foxglove** abre MCAP, pero no sabe decodificar los mensajes de Agmen.
Conviértela (es lo mismo que el panel le manda a Foxglove en vivo):

```bash
agmen export vuelta1.mcap --foxglove vuelta1-foxglove.mcap
```

Las imágenes de `agmen.msgs` quedan como `foxglove.RawImage` y
`foxglove.CompressedImage`: el panel *Image* de Foxglove las muestra.

## 5. Tu robot como dataset

En Python, una grabación se lee como si fuera un `Subscriber`:

Úsala con `with`, como un archivo: al salir del bloque, el archivo se cierra.

```python
import agmen

with agmen.Recording("vuelta1.mcap") as rec:    # al salir del with, el archivo se cierra
    rec.topics                         # {"/cmd": MotorCommand, "/cmd/cerebro": MotorCommand, "/imu": ImuSample}
    for s in rec.messages("/imu"):     # un agmen.Sample, más s.topic y s.log_time
        print(s.envelope.t_data, s.message.accel)

    tabla = rec.table("/imu")          # pyarrow.Table: t_data, t_pub, log_time, source_id, seq, ax, ay, …
    df = tabla.to_pandas()
print("filas:", len(df))
```

Los mensajes que lees son **vistas del archivo**, no copias: por eso leer es
rápido, aun con una grabación de varios GB. Si guardas uno para usarlo después
de cerrar, cópialo antes con `copy.deepcopy(msg)` (y un arreglo, con
`arr.copy()`).

Si no lo haces, Agmen avisa una vez, con el archivo y lo que hay que hacer.
Por ejemplo, esta imagen se guarda fuera del `with`:

```python
import agmen

with agmen.Recording("vuelta1.mcap") as rec:
    cam = next(iter(rec.messages("/camara")))    # una imagen: sus bytes son una vista del archivo
print("listo")
```

```
[agmen] ⚠ vuelta1.mcap: la grabación sigue abierta porque algún mensaje (o adjunto) que leíste de ella, o un recorrido de messages() a medias, sigue en uso (son vistas del archivo, sin copiar). En Windows no se podrá borrar ni reemplazar el archivo hasta que lo sueltes. Lo típico: la variable del for sigue apuntando al último mensaje al salir del bucle (for m in rec.messages(...)), o guardaste un arreglo de as_array(), los bytes de una imagen o una tabla de table(). Qué hacer: suelta esa variable (por ejemplo del m, o sal de la función); el archivo se suelta solo en cuanto nada lo use, o con otro close(). Para conservar algo después de cerrar, cópialo antes: copy.deepcopy(msg), arr.copy() o, una tabla, tabla.take(numpy.arange(tabla.num_rows)).
listo
```

Si el `with` se sale por un error y algo leído sigue en uso, el aviso es otro:
dice que la grabación se cerró por un error, y que el error (o el programa)
guarda lo leído. Lo que hay que hacer es el mismo: copiar y soltar.

La forma de evitarlo es copiar lo que quieras conservar. Así no hay aviso:

```python
import copy
import agmen

with agmen.Recording("vuelta1.mcap") as rec:
    cam = copy.deepcopy(next(iter(rec.messages("/camara"))).message)   # una copia: ya no depende del archivo
print("listo, sin aviso:", len(cam.data), "bytes")
```

```
listo, sin aviso: 8 bytes
```

- Cada mensaje llega con **su clase**: la tuya si existe en tu programa
  (`ImuSample`, `Imagen`, tus `@dataclass`), o una que Agmen arma con el
  esquema grabado: no necesitas el código del robot para leerla.
- `table()` da **una fila por mensaje**, con sus tres tiempos (`t_data`:
  cuándo se capturó; `t_pub`: cuándo se publicó; `log_time`: cuándo llegó al
  grabador) y los campos con su tipo de Arrow: `time` como timestamp, arreglos
  como listas, imágenes como bytes.
- `rec.lost["total"]` dice cuántos mensajes se perdieron al grabar (`rec.lost`
  es un diccionario), y la columna `seq` muestra dónde (huecos).

O todo de una vez, una tabla Parquet por topic:

```bash
pip install agmen[datasets]                       # pyarrow
agmen export vuelta1.mcap --parquet vuelta1/      # vuelta1/imu.parquet, vuelta1/cmd.parquet, vuelta1/cmd/cerebro.parquet
```

Parquet lo abren pandas, Polars, DuckDB, PyTorch y Hugging Face. El ejemplo
completo está en [`examples/tutorial/dataset.py`](../../examples/tutorial/dataset.py):

```bash
python examples/tutorial/dataset.py vuelta1.mcap
```

```
Recording('agmen-2026-11-13_22-40-16.mcap', 27.7 s, /cmd: MotorCommand, /cmd/cerebro: MotorCommand, /cmd/teleop: MotorCommand, /imu: ImuSample, /mux/ruedas: MuxEstado)
/cmd: 354 mensajes de MotorCommand
/cmd/cerebro: 359 mensajes de MotorCommand
/cmd/teleop: 21 mensajes de MotorCommand
/imu: 2769 mensajes de ImuSample
/mux/ruedas: 29 mensajes de MuxEstado
/imu: az promedio 9.81 m/s² en 27.7 s
tabla /imu: 2769 filas · t_data, t_pub, log_time, source_id, seq, ax, ay, az, gx, gy, gz
huecos en seq: 0
escribí dataset/cmd.parquet
escribí dataset/cmd/cerebro.parquet
escribí dataset/cmd/teleop.parquet
escribí dataset/imu.parquet
escribí dataset/mux/ruedas.parquet
```

La salida es real: es una grabación de 27.7 segundos del robot del tutorial,
con el cerebro y el teleop encendidos. Con tu grabación, los números serán
otros.

## 6. Cámaras: ¿alcanza el disco?

Una cámara de 640×480 a 30 fps son 28 MB/s; una de 1920×1080, 187 MB/s; una
4K, 746 MB/s. Mídelo en tu robot:

```bash
python bench/grabar.py --rapido                 # en el disco de la computadora
python bench/grabar.py --rapido --dir /media/sd # en la microSD de una Raspberry Pi
```

En una computadora de 4 núcleos con Linux (detalles en el
[RFC 0010, §8](../rfc/0010-grabar-y-reproducir.md#medido)):

| Imagen a 30 fps | Llegan | Grabadas | Perdidas | `publish()` de la cámara |
|---|---:|---:|---:|---|
| 640×480 | 28 MB/s | 150 de 150 | 0 | 0.22 ms |
| 1920×1080 | 187 MB/s | 150 de 150 | 0 | 1.01 ms |
| 3840×2160 | 747 MB/s | 55 de 150 | 95 | 3.82 ms |

Si el disco no alcanza, el grabador descarta (y lo cuenta), pero la cámara
**nunca** se frena. Para grabar la cámara en un robot chico, publica
`ImagenComprimida` (un JPEG de 1080p mide cientos de KB, no 6 MB).

## Lo que aprendiste

- `agmen run --record` (o el botón ⏺, o `[record]`) graba todo el robot en un
  `.mcap`, sin frenar a nadie; las pérdidas se cuentan y quedan escritas.
- `agmen play` y `agmen run --play` reproducen con el tiempo de la grabación:
  tus nodos no notan la diferencia, y `--skip` sustituye a los sensores.
- `agmen web vuelta1.mcap` (o arrastrarla) la muestra en el navegador, con
  barra de tiempo; `agmen export --foxglove`, en Foxglove.
- `agmen.Recording` y `agmen export --parquet` la convierten en tablas para
  entrenar.
- Con perfiles (desde 0.14.0), `--play` usa el perfil `replay`: los nodos
  `real` no arrancan, salvo que pidas `--profile real`.

**Siguiente (nivel 10):** el mismo robot en simulación ya está (el
[capítulo 17](17-simulacion-y-real.md)). Falta un `robot.toml` con nodos en
varias computadoras.
