"""agmen.frames_buffer — el historial de los marcos y las consultas en el tiempo (RFC 0013 §3.8), sin red, sin hilos y sin
reloj: todo entra por argumentos. Lo usa agmen.frames, en vivo y con una grabación. C++ y JavaScript repiten estas reglas
y se comparan con tests/vectors/marcos_consulta.json.

    b = Buffer()
    b.set_tree(mensaje_de_/frames)
    b.lookup("camara", "odom", LATEST)        # la primera vez: NO_DATA. Desde aquí b.topics() pide /odom
    b.add("/odom", t, clock, source_id, odometria)
    r = b.lookup("camara", "odom", t, now)    # FrameResult

Reglas del historial, por topic (todo con el t_data de los mensajes, en ns):

- Se guardan `HISTORY_NS` hasta la última muestra, y la anterior a ese borde, para poder interpolar justo en él.
- Un topic tiene un dueño: el primer source_id que llegó, mientras siga hablando. Lo de otro se descarta y se cuenta, sea
  cual sea su reloj o su tipo. Si el dueño calla más de 3 de sus periodos (entre `SILENCE_NS` y `SILENCE_MAX_NS`; ver Owner),
  pasa al otro y se vacía el historial. Eso se mide con cuándo llegan (`now`, del reloj de Agmen, y `real`, el tiempo real),
  no con el t_data: dos relojes desfasados no parecen un silencio. Mientras se decide, si lo del otro es de más de RESTART_NS
  antes, no se sabe cuál vale: NO_DATA.
- Con el mismo t que la última, la reemplaza. Un poco más vieja (hasta `RESTART_NS`): se descarta y se cuenta. Más vieja que
  eso: quien publica se reinició, se vacía el historial del topic y entra.
- Cuando un topic vuelve a empezar, en los caminos que pasan por él no se usa lo que los otros topics mandaron antes de eso
  (por orden de llegada): sería juntar dos corridas. Mientras falte algo nuevo de uno, NO_DATA, y dice de cuál. Los caminos
  que no pasan por él no cambian. Lo mismo si se empieza a escuchar un topic y su primera hora es de más de RESTART_NS antes
  que lo último de otro. En una grabación esto no hace falta: cada tramo se lee aparte (split_restarts).
- Un número que no vale (NaN, un cuaternión que no mide 1) no entra; en un JointState, solo en el marco de esa articulación.
- Se interpola entre dos muestras seguidas del mismo dueño, si no hay entre ellas un hueco mayor que `GAP_NS` (o que el
  hold_ms del marco, si es mayor). Donde no se interpola, la muestra anterior vale hasta su hold_ms, igual que cuando era la
  última: la misma pregunta contesta lo mismo en vivo, más tarde y en una grabación. En una muestra exacta siempre se contesta.
- Los relojes de dos computadoras (§3.9) no se corrigen: si pasan de RELOJ_UMBRAL_NS (10 ms), la respuesta lo dice en
  `clock_warning`, y sale un aviso por computadora y por causa mientras siga así. Se sabe de dos formas: por la diferencia que
  midió agmen run (set_clocks), según de qué computadora llegó lo del dueño (`host`); o porque una muestra llega antes de su
  t_data, y nada se mide antes de que pase. De eso puede tener la culpa el reloj o el nodo: se dice que es el nodo solo si los
  relojes se midieron mientras llegaban así, y coincidían. Una medida de antes o de después no lo prueba: el reloj cambió en
  medio. Con la red lenta el ± de una medida puede no alcanzar para saber: vale la última que sí alcanzó, hasta
  `CLOCK_MEMORY_NS`. Solo con el reloj real: en simulación y en reproducción la hora es una para todos.
- Con una grabación (`keep` = None) no se tira lo anterior cuando cambia el dueño: queda una marca que no se interpola.

Los marcos que llegan por /tf (`tf` = True; RFC 0013 §5.5) no están en /frames: su nombre y su padre vienen en el mensaje. Cada
uno es como un marco con su propio topic, sin hold_ms: un Feed con un solo Track, con todas las reglas de arriba, y además:

- /tf se pide desde la primera consulta que nombra un marco que no está en /frames, y ya no se deja. Mientras Feed.note del topic
  /tf sea "new" (lo cambia quien escucha, a los 1.5 s), un nombre que no se conoce es NO_DATA; después, UNKNOWN_FRAME.
- Lo de /frames manda: un marco de /tf que se llama igual que uno de /frames no se usa. Y tiene que colgar, directo o por otros
  de /tf, de uno de /frames: si no, NO_PATH.
- Su hora es su `timestamp` (si es 0, la del sobre). Una de más de RESTART_NS después del sobre no entra.
- A los HISTORY_NS de no llegar deja de existir. Se cuenta con el reloj de Agmen, contra ahora: en pausa no se olvida.
- Si cambia de padre, lo de antes ya no vale, tampoco en una grabación: nunca se interpola entre dos padres. Una muestra atrasada
  con el padre anterior es una en desorden, y no cambia nada.
- Entre todos guardan TF_SAMPLES muestras: al pasar, se recorta lo más viejo de los que más tienen, y TOO_OLD lo dice.

Un hilo mete muestras (add, set_tree) y cualquiera consulta. Consultar no toma ningún candado, salvo la primera vez que se
pide un camino: el historial solo crece por el final, y cuando se recorta o se vacía se cambia por otro entero.

EN C++ ESO NO BASTA: aquí funciona porque el GIL ordena cada append, y porque quien lee la lista vieja la mantiene viva. En
C++, `add` y la consulta toman el mismo candado, corto: solo lo que tarda en copiar las muestras que rodean el instante (dos
por marco del camino). La cuenta y los textos van fuera de él.
"""

from __future__ import annotations

import math
import sys
import threading
from array import array
from bisect import bisect_left, bisect_right
from collections import Counter, deque
from dataclasses import dataclass, field
from itertools import islice, starmap
from typing import NamedTuple

from . import frames_math as fm
from . import wire
from .frames_math import FrameError
from .msgs import Frame, Pose, Quaternion, Transform, Vector3
from .frames_tree import LIST_MAX
from .relojes import RELOJ_BIEN_NS, RELOJ_UMBRAL_NS, Reloj, _hacia, fmt_ms, que_hacer_corto
from .run import ConfigError, _clip

SEC = 1_000_000_000
HISTORY_NS = 10 * SEC             # cuánto se guarda de cada marco (como tf2)
RESTART_NS = 1 * SEC              # retroceder más que esto es un reinicio; menos, un paquete en desorden (§3.9)
MAX_SAMPLES = 20_000              # tope por marco, por si el tiempo casi no avanza: 10 s a 2 kHz
COMPACT = 1024                    # muestras ya vencidas que se juntan antes de recortar la lista
TF_TOPIC = "/tf"
TF_SAMPLES = 100_000              # tope de muestras entre todos los marcos de /tf (en Python, de 45 a 90 MB)
TF_COMPACT = 16                   # COMPACT, en los de /tf: son muchos, y cada uno trae pocas
TF_NOTICES = 5                    # de cuántos marcos de /tf se dice cada aviso
TF_PLANS = 256                    # caminos con marcos de /tf que se recuerdan
GAP_NS = 1 * SEC                  # entre dos muestras más separadas que esto no se interpola (o que hold_ms, si es mayor)
SILENCE_NS = 1 * SEC              # el dueño de un topic lo pierde si calla más de 3 de sus periodos: al menos esto…
SILENCE_MAX_NS = 3 * SEC          # …y a lo más esto (también mientras no se conoce su periodo)
DOUBT_NS = 100_000_000            # callado menos que esto (o que 1.5 periodos), otro con una hora de antes no hace dudar
PERIODS = 8                       # con cuántos de los últimos se calcula ese periodo (su mediana)
TREE_SILENCE_NS = 2_500_000_000   # lo mismo para /frames, que sale una vez por segundo
SETTLE_NS = 5 * SEC               # tramos: cuánto tardan todos en volver a empezar después del primero
FOREVER_NS = 5 * 10**18           # 158 años: esperar más es "siempre" (en C++, lo que cabe en 64 bits)
CLOCK_MEMORY_NS = 60 * SEC        # cuánto vale la última medida de un reloj que alcanzó para saber, si las de después no alcanzan
CLOCK_NOTICE_NS = 30 * SEC        # de los relojes, a lo más un aviso cada tanto por cada computadora (no en total)
SURE_NS = 500_000_000             # con cuánto margen se compara cuándo se midió un reloj con cuándo llegó una muestra
RATE_SAMPLES = 50                 # con cuántas de las últimas se calcula a qué ritmo llega
STOPPED_NS = 1 * SEC              # sin llegar más que esto (y que 5 periodos): se detuvo
SLOW_HZ = 5.0                     # a este ritmo o menos, el texto sugiere hold_ms

NO_TREE, UNKNOWN_FRAME, NO_PATH = "NO_TREE", "UNKNOWN_FRAME", "NO_PATH"
NO_DATA, OTHER_CLOCK, TOO_OLD, NOT_YET = "NO_DATA", "OTHER_CLOCK", "TOO_OLD", "NOT_YET"
WAITING = (NO_TREE, NO_DATA, NOT_YET)     # los motivos que se pueden arreglar esperando (menos un hueco: ver waits)
QUEUE_FULL = "QUEUE_FULL"         # un mensaje de @frames.on que se tiró porque su cola se llenó
# Por qué se descarta una muestra (además de OTHER_CLOCK): TopicStats.discarded
OUT_OF_ORDER, BAD_SAMPLE, WRONG_TYPE, OTHER_SOURCE = "OUT_OF_ORDER", "BAD_SAMPLE", "WRONG_TYPE", "OTHER_SOURCE"
TOO_MANY = "TOO_MANY"             # un marco de /tf que ya no cupo: LIST_MAX a la vez
COUNTED = " Los que sigan se cuentan sin repetirlo (frames.topics())"     # cómo termina el aviso de algo descartado

CLOCK_NAMES = {wire.CLOCK_REAL: "real", wire.CLOCK_SIM: "de simulación", wire.CLOCK_REPLAY: "de reproducción"}
# Cómo termina el texto cuando la salida es esperar. A quien ya está en @frames.on se le quita (without_wait).
WAIT, WAIT_NEW = ". Usa @frames.on, que espera lo justo", ". Pregunta otra vez en un momento, o usa @frames.on, que espera"
WAIT_SLOW = ". Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms en su [[frame]]"
PUBLISH_TREE = "arranca con agmen run, o corre agmen frame publish robot.toml"


class _Latest:
    """at=LATEST: lo último que haya. El resultado dice de cuándo es (r.age)."""

    def __repr__(self) -> str:
        return "LATEST"


LATEST = _Latest()
THIS_HOST = ("", "127.0.0.1")     # lo que llega de aquí mismo (o no se sabe de dónde)


def seconds(ns: int, digits: int = 3) -> str:
    """"12.345 s". Una hora de hoy sale de las cifras del entero: un double de 2026, en segundos, ya no distingue 100 ns, y
    dos horas distintas se escribirían iguales. Hasta 26 días el double alcanza."""
    if abs(ns) < 1 << 51:
        return f"{ns / SEC:.{digits}f} s"
    whole, rest = divmod(round(abs(ns), digits - 9), SEC)
    return f"{'-' if ns < 0 else ''}{whole}.{rest:09d}"[:digits - 9 or None] + " s"


def _digits(gap: int) -> int:
    """Con cuántos decimales escribir dos instantes que se distinguen en `gap` ns, para que se vean distintos."""
    return 3 if gap >= 1_000_000 else 6 if gap >= 1000 else 9


def without_wait(text: str) -> str:
    for hint in (WAIT, WAIT_NEW, WAIT_SLOW):
        text = text.removesuffix(hint)
    return text


class _Gap(FrameError):
    """NO_DATA por un hueco en los datos: no se arregla esperando."""

    def __init__(self, text: str) -> None:
        super().__init__(NO_DATA, text)


def waits(e: "FrameError | FrameResult") -> bool:
    """¿Se puede arreglar esperando?"""
    return e.reason in WAITING and not (isinstance(e, _Gap) or getattr(e, "_gap", False))


# --- El resultado -----------------------------------------------------------------------------------------------

class FrameResult:
    """Lo que contesta una consulta. Es verdadero si se pudo contestar:

        transform        lleva los puntos de source a target (agmen.msgs.Transform); None si no se pudo
        apply(p)         puntos: los gira y los mueve
        apply_vector(v)  velocidades, fuerzas, normales: solo los gira
        apply_pose(p)    una Pose medida en source, vista desde target
        age              segundos entre el instante pedido (con LATEST, ahora) y el dato más viejo que se usó. 0 si se
                         interpoló o todo el camino es fijo; nan si no se pudo contestar
        held             True si un marco con hold_ms usó una muestra anterior al instante, sin interpolar
        reason           "" o el motivo: NOT_YET, TOO_OLD, NO_DATA, NO_PATH, UNKNOWN_FRAME, NO_TREE, OTHER_CLOCK
        text             el motivo en palabras, y qué hacer
        clock_warning    "" o por qué la hora de un topic del camino no es de fiar: el reloj de la computadora de donde viene no
                         coincide con el de esta. No se corrige: la pose y la edad pueden ser de otro instante
    """

    __slots__ = ("transform", "age", "held", "reason", "text", "clock_warning", "_rigid", "_gap")

    def __init__(self, rigid: fm.Rigid | None = None, age: float = math.nan, held: bool = False, reason: str = "",
                 text: str = "", gap: bool = False) -> None:
        self._rigid, self.age, self.held, self.reason, self.text, self._gap = rigid, age, held, reason, text, gap
        self.clock_warning = ""
        self.transform = None if rigid is None else Transform(Vector3(*rigid.translation), Quaternion(*rigid.rotation))

    def __bool__(self) -> bool:
        return self._rigid is not None

    def __repr__(self) -> str:
        if self._rigid is None:
            return f"<FrameResult {self.reason}: {self.text}>"
        return f"<FrameResult {self.transform!r}, age={self.age:.3f}{', held' if self.held else ''}>"

    @classmethod
    def _failed(cls, e: FrameError) -> "FrameResult":
        return cls(reason=e.reason, text=str(e.text), gap=isinstance(e, _Gap))

    def apply(self, points):
        """PUNTOS de source, vistos desde target: los gira y los mueve. Para velocidades, fuerzas o normales usa
        apply_vector; para una pose, apply_pose.

        Recibe un punto (x, y, z) o un Vector3, una lista de puntos, o un arreglo de NumPy con x, y, z en su última
        dimensión (N×3). Devuelve lo mismo que recibe; el arreglo, en float64. FrameError si la consulta no se pudo
        contestar."""
        return self._each("apply", points, self._solved())

    def apply_vector(self, vectors):
        """VECTORES medidos en los ejes de source (velocidades, fuerzas, normales), en los de target: solo los gira. Recibe y
        devuelve lo mismo que apply. No suma el movimiento de un marco respecto al otro."""
        return self._each("apply_vector", vectors, fm.Rigid((0.0, 0.0, 0.0), self._solved().rotation))

    def apply_pose(self, pose) -> Pose:
        """Una POSE medida en source (Pose, Transform, o la de un Odometry), vista desde target."""
        try:
            t = fm.compose(self._solved(), fm.pose_of(pose))
        except AttributeError:
            raise TypeError(f"apply_pose: va una Pose, un Transform o un Odometry; llegó {pose!r}") from None
        return Pose(Vector3(*t.translation), Quaternion(*fm.unit(t.rotation)))

    def _solved(self) -> fm.Rigid:
        if self._rigid is None:
            raise FrameError(self.reason, self.text)
        return self._rigid

    @staticmethod
    def _each(who: str, points, rigid: fm.Rigid):
        if isinstance(points, Vector3):
            return Vector3(*fm.apply(rigid, (points.x, points.y, points.z)))
        np = sys.modules.get("numpy")                    # si no lo cargaste, no puede ser un arreglo suyo
        if np is not None and isinstance(points, np.ndarray):
            if points.ndim == 0 or points.shape[-1] != 3:
                flat = ". Agrega z = 0: np.column_stack((p, np.zeros(len(p))))" if points.ndim and points.shape[-1] == 2 else ""
                raise ValueError(f"{who}: el arreglo mide {points.shape} y su última dimensión debe ser 3 (x, y, z){flat}")
            columns = np.array([fm.rotate(rigid.rotation, axis) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))])
            return points.astype(np.float64) @ columns + np.array(rigid.translation)
        points = list(points)
        if not points:
            return []
        alone = not hasattr(points[0], "__len__")
        out = []
        for p in [points] if alone else points:
            if len(p) != 3:
                raise ValueError(f"{who}: va con 3 números (x, y, z); llegó {p!r}" + (
                    ". Agrega z = 0" if len(p) == 2 else ""))
            out.append(fm.apply(rigid, p))
        return out[0] if alone else out


# --- Un topic, un dueño -----------------------------------------------------------------------------------------

class Owner:
    """De quién es un topic: el primer source_id que llegó, mientras siga hablando. La usan Buffer y split_restarts.

    Un silencio se mide con dos relojes, y tiene que serlo en los dos: el de Agmen (en pausa, o en cámara lenta, nadie está
    callado aunque pase el tiempo) y el real. Hay una excepción: si lo del otro es de más de RESTART_NS antes (`back`), basta el
    real. Es lo que pasa cuando el simulador vuelve a empezar y el nodo sigue vivo: la hora de Agmen se queda detenida hasta
    que el simulador la alcanza. Pero entonces el otro tiene que llevar hablando más de 3 periodos del dueño (`talked`): si no,
    al salir de una pausa le robaría el lugar uno con el reloj atrasado que habló primero."""

    __slots__ = ("source", "heard", "rival", "quiet", "doubt", "later", "talked")

    def __init__(self) -> None:
        self.source: int | None = None
        self.heard: deque[tuple[int, int]] = deque(maxlen=PERIODS + 1)     # cuándo llegó lo último del dueño: (Agmen, real)
        self.rival = False                               # ¿llegó algo de otro desde entonces?
        self.quiet = 0                                   # cuánto llevaba callado, de más, cuando llegó lo de ese otro
        self.doubt = False                               # calla, y otro publica con una hora de antes: ¿volvió a empezar?
        self.later = self.talked = 0                     # de ese otro, en tiempo real: su último, y cuánto lleva hablando

    def period(self, which: int) -> int | None:
        """La mediana de sus últimos PERIODS periodos (0: con el reloj de Agmen; 1: con el real), o None. No el promedio: una
        pausa lo cambiaría."""
        times = [t[which] for t in self.heard]
        gaps = sorted([b - a for a, b in zip(times, times[1:])])
        return gaps[len(gaps) // 2] if gaps else None

    def silence(self, which: int = 1) -> int:
        """Cuánto puede callar: 3 veces su periodo, entre SILENCE_NS y SILENCE_MAX_NS. No depende de hold_ms: eso dice cuánto
        vale un dato, no cuánto se espera a un nodo que murió."""
        period = self.period(which)
        return SILENCE_MAX_NS if period is None else min(SILENCE_MAX_NS, max(SILENCE_NS, 3 * period))

    def patience(self) -> int:
        """Más que esto sin él (tiempo real) ya no es lo de siempre: 1.5 periodos, y al menos DOUBT_NS."""
        return max(DOUBT_NS, 3 * (self.period(1) or 0) // 2)

    def gaps(self, now: int, real: int) -> tuple[int, int]:
        """Cuánto hace de lo último del dueño, con cada reloj. Un salto hacia atrás también es un silencio (en una grabación, la
        simulación empezó otra vez)."""
        heard, seen = self.heard[-1]
        return abs(now - heard), abs(real - seen)

    def speaks(self, source: int, now: int, real: int, frozen: bool = False, silence: int | None = None) -> bool:
        """¿El dueño es otro, y sigue hablando? `frozen`: solo cuenta el tiempo real. `silence`: cuánto puede callar, si no se
        mide."""
        if self.source is None or source == self.source:
            return False
        gap, really = self.gaps(now, real)
        return really <= (silence or self.silence(1)) or not frozen and gap <= (silence or self.silence(0))

    def takes(self, source: int, now: int, real: int | None = None, back: bool = False, silence: int | None = None,
              gone: bool = False) -> bool | None:
        """¿Se usa lo que llegó de `source`? True, o False si el dueño es otro. None: se usa, y el dueño acaba de cambiar.
        `now` y `real`: cuándo llegó, con el reloj de Agmen y con el real (sin él, el mismo). `gone`: se sabe que el dueño ya no
        vuelve."""
        real = now if real is None else real
        if back and source != self.source:
            if self.later:                               # una pausa suma a lo más patience
                self.talked += min(real - self.later, self.patience())
            self.later = real
        frozen = self.talked > 0 and self.talked > 2 * self.patience()
        if not gone and self.speaks(source, now, real, frozen, silence):
            self.rival = True
            gap, really = self.gaps(now, real)
            if 2 * really > self.silence(1) and (back or 2 * gap > self.silence(0)):
                self.quiet = really                      # a la mitad del plazo ya no es normal
            self.doubt = self.doubt or back and really > self.patience()
            return False
        changed = self.source not in (None, source)
        if changed or self.heard and now < self.heard[-1][0]:
            self.heard.clear()
        self.source, self.quiet, self.doubt, self.later, self.talked = source, 0, False, 0, 0
        self.heard.append((now, real))
        if changed:
            self.rival = False
            return None
        return True

    def heir(self, source: int, row: int, t: int, now: int, ends: dict, silence: int | None = None, sure: bool = False) -> bool:
        """En una grabación se ve lo que sigue. ¿`source`, que trae una hora de antes, es la corrida que empieza? Sí, si el
        dueño no vuelve a salir y al otro le queda por hablar lo mismo que se le pide en vivo; un intruso que habla al último, no.
        `ends`: {source_id: (en qué fila, su t_data, cuándo llegó) lo último suyo}. `sure`: otro topic ya volvió a empezar."""
        if ends[self.source][0] > row:
            return False
        _, last, seen = ends[source]
        return sure or max(last - t, seen - now) > max(silence or self.silence(1), 2 * self.patience())


# --- El historial -----------------------------------------------------------------------------------------------

class _Block:
    __slots__ = ("times", "values", "orders", "start", "breaks", "lost")

    def __init__(self, times, values, orders, lost: int | None = None) -> None:
        self.times, self.values, self.orders, self.start = times, values, orders, 0
        self.lost = lost                                 # la hora de lo último que se tiró por no caber, y no por viejo
        self.breaks: list[int] = []                      # la hora de la primera muestra de cada dueño nuevo (grabaciones)


class History:
    """Las muestras de un marco, en orden de tiempo. `numbers`: son posiciones de una articulación (caben en 8 bytes).
    `keep`: cuántos ns se guardan (None = todo: una grabación)."""

    __slots__ = ("keep", "numbers", "block", "compact")

    def __init__(self, numbers: bool, keep: int | None, compact: int = COMPACT) -> None:
        self.numbers, self.keep, self.compact = numbers, keep, compact
        self.clear()

    def __len__(self) -> int:
        return len(self.block.values) - self.block.start

    def clear(self) -> None:
        self.block = _Block(array("q"), array("d") if self.numbers else [], array("q"))

    def new_owner(self) -> None:
        """Lo que siga es de otro: en vivo se vacía; en una grabación, queda una marca."""
        if self.keep is not None:
            self.clear()
        elif self.block.values:
            self.block.breaks.append(self.block.times[-1] + 1)

    def add(self, t: int, value, order: int) -> None:
        """`t` nunca es menor que el último (lo cuida Buffer.add). `order`: en qué lugar llegó, entre todos los topics."""
        b = self.block
        times, values, orders = b.times, b.values, b.orders
        if values and t == times[-1]:
            values[-1], orders[-1] = value, order
            return
        times.append(t)                                  # primero lo demás: quien lee cuenta los valores
        orders.append(order)
        values.append(value)
        if self.keep is None:
            return
        cut, n, start = t - self.keep, len(values), b.start
        while start + 1 < n:
            if times[start + 1] > cut:
                if n - start <= MAX_SAMPLES:
                    break
                b.lost = times[start]
            start += 1
        self._start(start)

    def shrink(self, most: int) -> None:
        """Se queda con las últimas `most`."""
        b = self.block
        start = len(b.values) - most
        if start > b.start:
            b.lost = b.times[start - 1]
            self._start(start)

    def _start(self, start: int) -> None:
        b = self.block
        if start > self.compact and 2 * start > len(b.values):
            self.block = _Block(b.times[start:], b.values[start:], b.orders[start:], b.lost)
        else:
            b.start = start

    def view(self) -> tuple:
        """(tiempos, valores, primera, cuántas, cambios de dueño, orden de llegada): lo que hay ahora. Lo que entre después no
        la cambia."""
        b = self.block
        return b.times, b.values, b.start, len(b.values), b.breaks, b.orders


@dataclass
class Track:
    """Un marco que se mueve: de qué topic sale, en qué lugar del mensaje va, y su historial."""
    frame: object                 # el Frame de /frames
    key: tuple                    # si no cambia, el historial sirve con un árbol nuevo
    index: int                    # JOINT: su lugar en el JointState
    feed: "Feed"
    history: History
    bad: str = ""                 # por qué no sirvió lo último que llegó ("" si sirvió)
    before: tuple = ("", 0)       # de /tf: de quién colgaba antes ("" = de nadie más), y desde qué hora cuelga del de ahora

    @property
    def hold(self) -> int:
        return self.frame.hold_ms * 1_000_000 if self.frame.kind == fm.TOPIC else 0


def _another(told: tuple[int, int], skew: int, err: int) -> bool:
    """¿Ya es otra diferencia, y no la que se dijo? Al revés, más del doble o menos de la mitad; y no por el ± de las medidas."""
    was, was_err = told
    return abs(skew - was) > err + was_err and (skew * was < 0 or abs(skew) > 2 * abs(was) or 2 * abs(skew) < abs(was))


class Early(NamedTuple):
    """Las muestras que llegan antes de su t_data: por cuánto y cuándo (tiempo real) la última; y de la racha, sin una sola
    que llegue bien, cuándo empezó, por cuánto la que más, y si los relojes se midieron en medio, y coincidían."""
    by: int = 0
    at: int = 0
    since: int = 0
    most: int = 0
    sure: bool = False


@dataclass
class Feed:
    """Un topic que se escucha, y sus cuentas. O un marco de los que llegan por /tf (`name`): cada uno va por su lado."""
    topic: str
    count: int                    # cuántas articulaciones trae su JointState (0: es una pose)
    tracks: list = field(default_factory=list)
    note: str = "new"             # sin datos: "new", "nobody", "silent" (hay quien publica), "missing" (grabación), "error"
    detail: str = ""              # con "error", qué pasó
    wrong: str = ""               # el tipo que trae, si no es el que va
    clock: int | None = None      # el reloj de lo último, si no es el de este nodo
    last: int | None = None       # el t_data de lo último que entró
    owner: Owner = field(default_factory=Owner)
    restarted: int = 0            # el orden de llegada de la muestra con la que volvió a empezar (0: nunca)
    began: int = 0                # el de la primera de todas
    host: str = ""                # de qué IP llega lo del dueño ("" = no se sabe)
    early: Early = Early()
    streak: bool = False          # ¿la última llegó antes de su t_data?
    skew: tuple = (0, "")         # cuánto difiere el reloj de donde viene, y el texto de clock_warning ("" = nada que decir)
    ahead: frozenset = frozenset()     # los demás (su `key`) que entonces ya iban por una hora de más de RESTART_NS después
    received: int = 0
    used: int = 0
    discarded: Counter = field(default_factory=Counter)
    name: str = ""                # el marco, si es uno de /tf ("" = un topic)
    seen: int = 0                 # de /tf: cuándo llegó lo último de su dueño (reloj de Agmen)…
    good: int = 0                 # …y lo último que entró
    turns: list = field(default_factory=list)     # de /tf: cuándo cambió de padre, las últimas veces

    @property
    def key(self):
        return (self.topic, self.name) if self.name else self.topic

    @property
    def what(self) -> str:
        """Cómo se dice en un texto."""
        return f"{fm._show(self.name)} en {self.topic}" if self.name else self.topic

    @property
    def moves(self) -> str:
        return ", ".join(t.frame.name for t in self.tracks[:4]) + ("…" if len(self.tracks) > 4 else "")

    @property
    def needs(self) -> str:
        return f"JointState[{self.count}]" if self.count else "FrameTransforms" if self.topic == TF_TOPIC else \
            "Odometry, Pose o Transform"


@dataclass(frozen=True)
class _Plan:
    """Un camino ya resuelto: sus marcos que se mueven, en el orden de path.moving."""
    path: fm.Path
    tracks: tuple
    feeds: tuple                  # sus topics, y sus marcos de /tf
    named: tuple = ()             # los de /tf que hay hasta llegar a uno de /frames
    version: int = 0              # _Tf.version con la que se armó


class _View(NamedTuple):
    """Lo que se ve de un marco en una consulta (History.view), aunque entre más mientras tanto."""
    track: Track
    times: array
    values: object
    start: int
    n: int
    breaks: list
    orders: array
    after: str = ""               # si se quitó lo del principio, por qué: "/odom volvió a empezar"


def _finite(t: fm.Rigid) -> fm.Rigid:
    """La misma, si la cuenta dio números. FrameError si se salió de lo que cabe en un float64."""
    if all(map(math.isfinite, t.translation + t.rotation)):
        return t
    raise _Gap("las posiciones del camino son tan grandes que la cuenta no da un número. Revisa que sus topics las manden en "
               "metros")


class _State:
    """Un árbol y lo que se escucha con él. Con un árbol nuevo se cambia entero: quien está consultando sigue con el
    suyo."""

    def __init__(self, tree: fm.Tree) -> None:
        self.tree = tree
        self.plans: dict[tuple[str, str], _Plan] = {}
        self.feeds: dict[str, Feed] = {}
        self.named: dict[tuple[str, str], _Plan] = {}    # los caminos con marcos de /tf
        self.where = {t.topic: t.frame for t in tree.message.topics}
        self.near: dict[str, tuple[int, str]] = {}       # nombre que no se conoce → (_Tf.version, el parecido en palabras)


class _Lost(Exception):
    """Un nombre que no se conoce, y lo que se sabía de él con el candado tomado. Las palabras se arman sin él: _unknown."""

    def __init__(self, name: str, below: str, gone: bool, feed: Feed) -> None:
        self.name, self.below, self.gone = name, below, gone         # below: el marco de /tf que se pidió y que cuelga de él
        self.note, self.detail, self.wrong, self.needs = feed.note, feed.detail, feed.wrong, feed.needs      # ("" = se pidió ese)


class _Tf:
    """Los marcos que llegan por /tf. No dependen del árbol: siguen con uno nuevo."""

    def __init__(self) -> None:
        self.feed: Feed | None = None                    # el topic; None mientras ninguna consulta lo necesite
        self.frames: dict[str, Feed] = {}
        self.gone: dict[str, bool] = {}                  # los que dejaron de llegar
        self.version = 0                                 # cambia si aparece o se va uno, o cambia de padre
        self.total = 0                                   # cuántas muestras guardan entre todos
        self.swept = 0                                   # cuándo se buscaron los que ya no llegan
        self.topics: set[str] = set()                    # los topics que piden los caminos con marcos de /tf
        self.told: dict[str, set[str]] = {}              # aviso → los marcos de los que ya se dijo


class Notices:
    """Avisos que esperan. Mientras se cambia algo, o con un candado tomado, solo se juntan (add); se dicen después (send):
    quien los recibe puede ser de otro (un sys.stderr propio, una consola gráfica), y consultar otra vez desde ahí, o esperar a
    otro hilo que consulta. Una consola lenta sí frena a quien los dice. Los que un Ctrl+C no dejó decir siguen aquí, y los dice
    el send() que sigue; si cae justo entre que uno sale y se anota, ese se repite (mejor que perderlo)."""

    def __init__(self, say) -> None:
        self._say = say                                  # (clave, texto)
        self._due: deque[tuple] = deque()

    def add(self, key, text: str) -> None:
        self._due.append((key, text))

    def send(self) -> None:
        while self._due:
            mine: list = []
            said: list = []
            # Un Ctrl+C cae entre dos pasos de Python, y nunca a la mitad de un extend: `mine` y `said` siempre dicen la verdad.
            try:
                mine.extend(islice(iter(self._due.popleft, None), 1))
                said.extend(starmap(self._say, mine))
            except BaseException as e:
                if not mine and isinstance(e, IndexError):
                    return                               # lo tomó otro hilo
                if mine and not said and not isinstance(e, Exception):
                    self._due.appendleft(mine[0])
                raise


class Buffer:
    """Ver el módulo. `keep`: cuánto historial (None = todo). `say(clave, texto)`: a dónde van los avisos; quien lo recibe
    los dice una vez por clave, y puede consultar desde ahí. `on_topics()`: se llama cuando una consulta pide topics nuevos.
    Ninguno de los dos se llama con un candado tomado. `tf`: ¿quien lo usa escucha /tf si topics() lo pide? Si no, un marco
    que no está en /frames es UNKNOWN_FRAME."""

    def __init__(self, keep: int | None = HISTORY_NS, say=None, on_topics=None, recorded: bool = False,
                 tf: bool = False) -> None:
        self.keep, self.recorded = keep, recorded
        self.clock = wire.CLOCK_REAL                     # el reloj de este nodo (el campo `clock` de los mensajes)
        self.tree_note = "new"                           # sin árbol: "new", "nobody", o el motivo en palabras
        self.notices = Notices(say or (lambda key, text: None))
        self._on_topics = on_topics or (lambda: None)
        self._lock = threading.Lock()                    # cambiar de árbol o pedir un camino nuevo; consultar, no
        self._pairs: set[tuple[str, str]] = set()        # los caminos que alguien consultó
        self._state: _State | None = None
        self._order = 0                                  # cuántas muestras han llegado, de todos los topics
        self._clocks: dict[str, Reloj] = {}              # IP → el reloj de esa computadora (set_clocks)
        self._skewed: set[str] = set()                   # las IP con el reloj mal, según esa medida
        self._known: dict[str, tuple[Reloj, int]] = {}   # IP → su última medida que alcanzó para saber, y hasta cuándo se repitió
        self._warned: dict[str, dict[str, tuple[int, int]]] = {}     # de las IP que siguen mal: causa → la diferencia que se dijo, y su ±
        self._said: dict[str, int] = {}                  # IP → cuándo se dijo algo de ella
        self._warnings = 0                               # cuántos de esos avisos van
        self._newest = -FOREVER_NS                       # ningún topic va por una hora de después de esta
        self._ahead: tuple = (0, 0, frozenset())         # lo último que contestó _who_is_ahead, y de qué
        self._tf = _Tf() if tf else None

    # --- el árbol ---
    def set_tree(self, message) -> None:
        """Aplica un /frames. El historial de lo que no cambió se conserva: un marco que sale del mismo topic y cuelga del
        mismo padre, o la misma articulación en el mismo lugar del mismo topic."""
        with self._lock:
            old, new = self._state, _State(fm.Tree(message))
            for pair in self._pairs:
                try:
                    self._plan_locked(new, old, *pair)
                except FrameError:
                    pass                                 # en este árbol no hay camino: la consulta dirá por qué
            if self._tf is not None:
                for topic in self._tf.topics:
                    self._listen(new, old, topic)
                for name in self._tf.frames.keys() & new.tree.frames.keys():
                    self._forget(name)                   # ahora lo dice /frames
                    self._tf.gone.pop(name)
            self._state = new
        self._on_topics()

    def keep_only(self, topics: set[str]) -> None:
        """Olvida los demás topics y los caminos que los usan: la consulta que los necesite los pide otra vez, desde cero."""
        if (state := self._state) is None:
            return
        # Sin el candado: en Python 3.12 y 3.13, un Ctrl+C dentro de un filtro (el `if` de estos dos) no pasa por el final
        # del `with`, y el candado se queda tomado para siempre. Aquí nadie más cambia el árbol: es de una grabación.
        feeds = {topic: f for topic, f in state.feeds.items() if topic in topics}
        plans = {pair: p for pair, p in state.plans.items() if all(f.topic in topics for f in p.feeds)}
        with self._lock:
            state.feeds, state.plans, state.named, state.near = feeds, plans, {}, {}
            self._pairs &= plans.keys()
            if self._tf is not None:
                self._tf.topics &= topics
                if TF_TOPIC not in topics:
                    self._tf = _Tf()

    @property
    def has_tree(self) -> bool:
        return self._state is not None

    def frame_of(self, topic: str) -> str | None:
        """En qué marco se mide lo que llega por `topic`, según /frames."""
        state = self._state
        return state.where.get(topic) if state is not None else None

    def path(self, source: str, target: str) -> fm.Path:
        """El camino entre dos marcos; desde ahora se piden sus topics. FrameError si no hay."""
        return self._plan(source, target).path

    def _plan(self, source: str, target: str, mono: int | None = None) -> _Plan:
        state = self._state
        if state is None:
            raise self.no_tree()
        plan = state.plans.get((source, target))
        if plan is not None:
            return plan
        if self._tf is not None and not (source in state.tree.frames and target in state.tree.frames):
            return self._plan_named(state, source, target, mono)
        with self._lock:
            state = self._state
            known = len(state.feeds)
            plan = self._plan_locked(state, None, source, target)
            self._pairs.add((source, target))
        if len(state.feeds) > known:
            self._on_topics()
        return plan

    def _plan_locked(self, state: _State, old: _State | None, source: str, target: str) -> _Plan:
        plan = state.plans[source, target] = self._make_plan(state, old, state.tree.path(source, target))
        return plan

    def _make_plan(self, state: _State, old: _State | None, path: fm.Path, named: tuple = ()) -> _Plan:
        by_name, feeds = {}, {}
        for f in path.frames:                            # lo fijo, revisado una vez: resolve ya no puede fallar
            try:
                if f.kind != fm.TOPIC:
                    fm.parent_from_frame(f, 0.0)
            except fm.BadSample as e:
                raise FrameError(NO_PATH, f"el árbol de /frames está mal armado: la parte fija de '{f.name}' no sirve "
                                          f"({e}). Revisa a quien lo publica") from None
        for name, topic in path.sources:
            if name not in state.tree.frames:            # de /tf
                feed = feeds[TF_TOPIC, name] = self._tf.frames[name]
                by_name[name] = feed.tracks[0]
            elif topic not in feeds:
                feeds[topic] = self._listen(state, old, topic)
                by_name.update({t.frame.name: t for t in feeds[topic].tracks})
        lost = next((f for f in path.moving if f.name not in by_name), None)
        if lost is not None:
            raise FrameError(NO_PATH, f"el árbol de /frames está mal armado: del mismo topic de donde sale '{lost.name}' "
                                      f"salen poses y articulaciones. Revisa a quien lo publica")
        return _Plan(path, tuple(by_name[f.name] for f in path.moving), tuple(feeds.values()), named,
                     self._tf.version if named else 0)

    def _listen(self, state: _State, old: _State | None, topic: str) -> Feed | None:
        """El Feed de un topic de /frames; si falta, se empieza a escuchar. None si en ese árbol no mueve nada."""
        if topic not in state.feeds:
            feed = self._feed(state.tree, topic, old.feeds.get(topic) if old is not None else None)
            if feed is None:
                return None
            state.feeds[topic] = feed
        return state.feeds[topic]

    # --- los caminos con marcos de /tf ---
    def _plan_named(self, state: _State, source: str, target: str, mono: int | None) -> _Plan:
        plan = state.named.get((source, target))
        if plan is not None and self._still(plan, mono):
            return plan
        if self._tf.feed is None and not self.recorded:  # (la primera vez: el aviso se arma antes de tomar el candado)
            name = source if source not in state.tree.frames else target
            text = (f"'{fm._show(name)}' no está en /frames{self._meant(state, name)[1]}Desde ahora escucho también /tf, por si "
                    f"llega por ahí")
        opened = False
        while True:                                      # otra vez si se empezó a escuchar /tf: una grabación ya lo leyó
            plan = error = None
            with self._lock:
                state = self._state
                known = len(state.feeds)
                opened = not opened and self._tf.feed is None
                if opened:
                    if not self.recorded:
                        self.notices.add(("tf", "escucho"), text)
                    self._tf.feed = Feed(TF_TOPIC, 0)
                try:
                    plan = self._draft(state, source, target, mono)
                except (FrameError, _Lost) as e:
                    error = e
            self.notices.send()
            if opened or len(state.feeds) > known:
                self._on_topics()
            if not opened:
                break
        if isinstance(error, _Lost):
            error = self._unknown(state, error)
        if error is not None:
            try:
                raise error
            finally:
                error = None                             # si no, el error y esta función se guardan uno al otro
        self._still(plan, mono)                          # (tira lo que ya no sirve)
        return plan

    def _draft(self, state: _State, source: str, target: str, mono: int | None) -> _Plan:
        tree = state.tree
        for f in [f for name in (source, target) if name in tree.frames for f in tree.ancestry(name) if f.kind != fm.FIXED]:
            try:                                         # lo que mueve al que sí está, aunque del otro no se sepa nada
                topic = tree.topic_of(f)
            except FrameError:
                continue
            self._listen(state, None, topic)
            self._tf.topics.add(topic)
        ups, downs = self._ancestry(state, source, mono), self._ancestry(state, target, mono)
        named = tuple(self._tf.frames[f.name] for f in ups + downs if f.name not in tree.frames)
        plan = self._make_plan(state, None, tree.between(source, target, ups, downs), named)
        self._tf.topics.update(f.topic for f in plan.feeds if not f.name)
        if len(state.named) >= TF_PLANS:
            state.named.clear()
        state.named[source, target] = plan
        return plan

    def _ancestry(self, state: _State, name: str, mono: int | None) -> list:
        """Tree.ancestry, si además se cuentan los marcos de /tf."""
        out, seen, tf = [], set(), self._tf
        while name not in state.tree.frames:
            if name in seen:
                raise FrameError(NO_PATH, f"'{fm._show(out[0].name)}', que llega por /tf, no cuelga de ningún marco de /frames: "
                                          f"'{fm._show(name)}' cuelga de sí mismo (un ciclo). Revisa a quien lo publica")
            feed = tf.frames.get(name)
            if feed is not None and self._late(feed.seen, mono):
                self._forget(name)
                feed = None
            if feed is None:
                raise _Lost(name, out[0].name if out else "", name in tf.gone, tf.feed)
            out.append(feed.tracks[0].frame)
            seen.add(name)
            name = out[-1].parent
        return out + state.tree.ancestry(name)

    def _still(self, plan: _Plan, mono: int | None) -> bool:
        """¿Sigue siendo ese el camino?"""
        if plan.version != self._tf.version or any(self._late(feed.seen, mono) for feed in plan.named):
            return False
        for feed in plan.named:
            if self._late(feed.good, mono) and len(feed.tracks[0].history):      # sigue llegando, pero nada que sirva
                with self._lock:
                    self._tf.total -= len(feed.tracks[0].history)
                    feed.tracks[0].history.clear()
        return True

    def _late(self, at: int, mono: int | None) -> bool:
        return self.keep is not None and mono is not None and abs(mono - at) >= HISTORY_NS

    def _forget(self, name: str) -> None:
        tf = self._tf
        tf.total -= len(tf.frames.pop(name).tracks[0].history)
        if len(tf.gone) >= LIST_MAX:
            tf.gone.clear()
        tf.gone[name] = True
        tf.version += 1

    def _meant(self, state: _State, name: str) -> tuple[str, str]:
        """El nombre parecido, para el final de una frase; y para el medio."""
        # Con 2000 marcos son unos 40 ms: se busca sin el candado, y una sola vez mientras los marcos sean los mismos.
        version = self._tf.version
        known = state.near.get(name)
        if known is None or known[0] != version:
            if len(state.near) >= TF_PLANS:
                state.near.clear()
            known = state.near[name] = version, state.tree.meant(name, [*self._tf.frames])
        near = known[1]
        return (f". {near}", f". {near} " if near.endswith("?") else f". {near}. ") if near else ("", ". ")

    def _unknown(self, state: _State, lost: _Lost) -> FrameError:
        """No se sabe qué es ese marco: por qué, en palabras. Va sin el candado."""
        name, below = lost.name, lost.below
        who = f"'{fm._show(below)}' llega por /tf y cuelga de '{fm._show(name)}', que" if below else f"'{fm._show(name)}'"
        if lost.gone and not below:
            return FrameError(UNKNOWN_FRAME, f"{who} no está en /frames, y hace más de 10 s que no llega por /tf: quien lo publica "
                                             f"dejó de verlo, o se detuvo")
        if not lost.gone and lost.note == "error":
            return FrameError(NO_DATA, f"{who} no está en /frames, y no puedo escuchar /tf, por donde podría llegar: "
                                       f"{lost.detail}")
        meant, then = self._meant(state, name)
        if lost.gone:
            who += " no está en /frames, y hace más de 10 s que no llega por /tf"
        elif lost.note == "new":
            return FrameError(NO_DATA, f"{who} no está en /frames{then}Acabo de empezar a escuchar /tf, por si llega por "
                                       f"ahí{WAIT_NEW}")
        elif lost.note == "missing":
            who += " no está en /frames, y la grabación no trae /tf"
        else:
            who += " no está en /frames ni llega por /tf" + (f", que trae {lost.wrong} y ahí va {lost.needs}" if lost.wrong else
                                                             "")
        if below:
            return FrameError(NO_PATH, f"{who}. Todo lo de /tf tiene que colgar, directo o por otros de /tf, de un marco de "
                                       f"/frames{meant}")
        return FrameError(UNKNOWN_FRAME, who + (meant or f". {state.tree.names()}"))

    def _feed(self, tree: fm.Tree, topic: str, old: Feed | None) -> Feed | None:
        """El topic con TODOS los marcos que mueve, no solo los del camino: el mensaje ya llega entero, y así otra
        consulta que use otra articulación encuentra su historial."""
        moved = []
        for f in tree.frames.values():
            if f.kind == fm.TOPIC and f.topic == topic:
                moved.append((f, (fm.TOPIC, f.name, f.parent), 0, 0))
            elif f.kind == fm.JOINT and f.joint in tree.joints:
                group, index = tree.joints[f.joint]
                if group.state == topic:
                    moved.append((f, (fm.JOINT, f.joint, index, len(group.names)), index, len(group.names)))
        if not moved:
            return None
        count = moved[0][3]
        feed = Feed(topic, count)
        if old is not None and old.count == count:       # sus cuentas siguen
            feed = Feed(topic, count, [], old.note, old.detail, old.wrong, old.clock, old.last, old.owner, old.restarted,
                        old.began, old.host, old.early, old.streak, old.skew, old.ahead, old.received, old.used, old.discarded)
        elif old is not None:                            # lo de los demás topics sigue siendo de antes de eso
            feed.restarted = old.restarted
        histories = {(t.frame.name, t.key): t for t in old.tracks} if old is not None and old.count == count else {}
        for f, key, index, n in moved:
            if n != count:                               # un topic con una pose y articulaciones a la vez: gana el primero
                continue
            was = histories.get((f.name, key))
            feed.tracks.append(Track(f, key, index, feed, was.history if was else History(count > 0, self.keep),
                                     was.bad if was else ""))
        return feed

    # --- lo que llega ---
    def topics(self) -> list[str]:
        """Los topics que hay que escuchar: los de los caminos que se han consultado."""
        return [f.topic for f in self.feeds()]

    def feeds(self) -> list[Feed]:
        """Los topics, con sus cuentas. Los marcos de /tf van aparte: moved_by."""
        state, tf = self._state, self._tf
        return ([*state.feeds.values()] if state is not None else []) + ([tf.feed] if tf is not None and tf.feed else [])

    def feed(self, topic: str) -> Feed | None:
        state = self._state
        if topic == TF_TOPIC:
            return self._tf.feed if self._tf is not None else None
        return state.feeds.get(topic) if state is not None else None

    def moved_by(self, feed: Feed) -> list[str]:
        """Los marcos que salen de un topic."""
        return [t.frame.name for t in feed.tracks] if feed.topic != TF_TOPIC else [*self._tf.frames]

    def _everyone(self) -> list[Feed]:
        """De quién es cada cosa: los topics de /frames, y cada marco de /tf."""
        state, tf = self._state, self._tf
        return ([*state.feeds.values()] if state is not None else []) + ([*tf.frames.values()] if tf is not None else [])

    def hosts(self) -> set[str]:
        """De qué computadoras llegan (su IP)."""
        return {f.host for f in self._everyone()}

    def add(self, topic: str, t: int, clock: int, source: int, message, now: int | None = None,
            real: int | None = None, host: str = "", wall: int | None = None) -> bool:
        """Una muestra de `topic`: un Odometry, Pose, Transform o JointState (Feed.needs). `t`: su t_data; `now`: la hora de
        aquí a la que llegó (si no se da, `t`); `real`: lo mismo en tiempo real, que no se detiene (si no se da, `now`). `host`:
        la IP de donde llegó; `wall`: la hora de esta computadora al llegar, para comparar con `t` (si no se da, no se compara).
        Por /tf van varios, un FrameTransforms, y cada uno trae su hora. True si entró (alguno)."""
        feed = self.feed(topic)
        if feed is None:
            return False
        self._order += 1
        now = t if now is None else now
        real = now if real is None else real
        try:
            if topic == TF_TOPIC:
                return self._add_named(feed, t, clock, source, message.transforms, now, real, host, wall)
            feed.received += 1
            return self._enter(feed, t, clock, source, now, real, host, wall, t) and self._put(feed, t, message)
        finally:
            self.notices.send()

    def _enter(self, feed: Feed, t: int, clock: int, source: int, now: int, real: int, host: str, wall: int | None,
               sent: int) -> bool:
        """¿Entra lo de esa hora? Es lo mismo para un topic y para un marco de /tf. `sent`: la hora del sobre."""
        if clock != self.clock:
            if feed.owner.speaks(source, now, real):     # lo de otro nodo no cambia lo que se sabe del dueño
                feed.discarded[OTHER_CLOCK] += 1
                self._notice(feed, "intruso", f"⚠ {self._other_clock_text(feed, clock, 'de otro nodo, ')}: no uso esos "
                                              f"datos, y lo del primero sigue valiendo.{COUNTED}")
                return False
            feed.clock, feed.seen = clock, now
            return self._discard(feed, OTHER_CLOCK, self._other_clock_text(feed, clock))
        if t > sent + RESTART_NS:                        # con esa hora no se sabría ni si volvió a empezar
            if feed.owner.speaks(source, now, real):
                feed.discarded[OTHER_SOURCE] += 1
                return False
            feed.seen = now
            for track in feed.tracks:
                track.bad = f"su timestamp es de {seconds(t - sent, 1)} después de la hora a la que se mandó"
            return self._discard(feed, BAD_SAMPLE, f"{feed.what} trae un timestamp de {seconds(t - sent, 1)} después de la "
                                                   f"hora a la que se mandó, y nada se mide antes de que pase")
        last = feed.last
        back = last is not None and t < last - RESTART_NS
        again = feed.owner.later                         # ¿el otro empezó con una hora de antes, aunque ya la alcanzó?
        if not self._mine(feed, source, now, real, back):
            return False
        back = back or bool(again and feed.last is None)
        feed.clock, feed.wrong = None, ""
        early = t - wall if wall is not None and clock == wire.CLOCK_REAL else 0
        if early > RELOJ_UMBRAL_NS or feed.streak or host != feed.host:
            moved = host != feed.host
            if moved:
                feed.host, feed.early = host, Early()
            was, again = feed.early, False
            if early > RELOJ_UMBRAL_NS:                  # otra racha, si de pronto llega todavía antes: algo cambió
                again = not feed.streak or early > was.most + RELOJ_UMBRAL_NS
                feed.early = Early(early, real, real, early) if again else \
                    Early(early, real, was.since, max(was.most, early), was.sure)
            feed.streak = early > RELOJ_UMBRAL_NS
            if moved or again or feed.streak and not feed.skew[1]:
                self._judge(feed, real)
        if self.keep is not None:                        # antes que la muestra: quien consulta ve las dos cosas, o solo esta
            if back:
                feed.restarted = self._order
            elif not feed.began:
                feed.began = self._order
                feed.ahead = self._who_is_ahead(t)
        if feed.last is not None and t < feed.last:
            back = feed.last - t
            if back <= RESTART_NS:
                return self._discard(feed, OUT_OF_ORDER, f"{feed.what} trae muestras en desorden (una de "
                                                         f"{seconds(back, _digits(back))} antes que la última)")
            for track in feed.tracks:
                track.history.clear()
            self._notice(feed, "reinicio", f"⚠ {feed.what} retrocedió {seconds(back)}: se reinició quien lo publica. Vacié el "
                                           f"historial de {feed.moves}, y con eso solo uso lo que los demás topics manden "
                                           f"desde ahora")
        feed.last, feed.seen = t, now
        self._newest = max(self._newest, t)
        return True

    def _who_is_ahead(self, t: int) -> frozenset:
        """Los que ya van por una hora de más de RESTART_NS después de `t`. No cuentan los que llegaron en el mismo mensaje."""
        if self._newest <= t + RESTART_NS:
            return frozenset()
        if self._ahead[:2] != (self._order, t):          # en un mensaje de /tf, casi todos traen la misma hora
            all_ = [f for f in self._everyone() if f.last is not None]
            self._newest = max([f.last for f in all_], default=-FOREVER_NS)
            self._ahead = self._order, t, frozenset([f.key for f in all_ if f.last > t + RESTART_NS and f.began != self._order])
        return self._ahead[2]

    # --- los marcos que llegan por /tf ---
    def _add_named(self, feed: Feed, sent: int, clock: int, source: int, transforms, now: int, real: int, host: str,
                   wall: int | None) -> bool:
        tf, used = self._tf, 0
        with self._lock:
            feed.wrong = ""
            if self.keep is not None and abs(now - tf.swept) >= SEC:
                self._sweep(now)
            last = {}                                    # si viene dos veces en el mismo mensaje, vale la última
            for x in transforms[:LIST_MAX]:
                name = x.child_frame_id
                if name in last and last[name].parent_frame_id != x.parent_frame_id:
                    self._tell("dos padres", name, f"⚠ /tf trae el marco '{fm._show(name)}' con dos padres en el mismo mensaje: "
                                                   f"vale el último, '{fm._show(x.parent_frame_id)}'.")
                last[name] = x
            for x in last.values():
                used += self._add_one(feed, x, sent, clock, source, now, real, host, wall)
            more = max(0, len(transforms) - LIST_MAX)
            if more:
                self._full(feed, more)
            feed.received += len(last) + more
            feed.used += used
            if self.keep is not None and tf.total > TF_SAMPLES:
                self._shrink()
        return used > 0

    def _add_one(self, topic: Feed, x, sent: int, clock: int, source: int, now: int, real: int, host: str,
                 wall: int | None) -> bool:
        from .frames_config import _check_name

        tf, name, parent = self._tf, x.child_frame_id, x.parent_frame_id

        def refuse(why: str, count: str, text: str) -> bool:
            topic.discarded[count] += 1
            self._tell(why, name, f"⚠ /tf trae {text}.{COUNTED}")
            return False

        if name in self._state.tree.frames:
            return refuse("declarado", OTHER_SOURCE, f"el marco '{fm._show(name)}', que ya está en /frames: vale el de "
                                                     f"/frames, y el de /tf no lo uso (un marco, un dueño). Ponle otro nombre, "
                                                     f"o quita su [[frame]] de robot.toml")
        feed = tf.frames.get(name)
        if feed is not None and self._late(feed.seen, now):
            self._forget(name)
            feed = None
        new = feed is None
        try:
            if new:
                what = "un marco que no uso"
                _check_name(name, "")
            if new or parent != feed.tracks[0].frame.parent:
                what = f"el marco '{fm._show(name)}', y no lo uso por su padre"
                _check_name(parent, "")
        except ConfigError as e:                         # su texto empieza con ": "
            return refuse("nombre", BAD_SAMPLE, f"{what}{_clip(e, 400)}")
        if new:
            if len(tf.frames) >= LIST_MAX:
                self._sweep(now)
            if len(tf.frames) >= LIST_MAX:
                return self._full(topic, 1)
            feed = Feed(TF_TOPIC, 0, discarded=topic.discarded, name=name, seen=now, good=now)
            feed.tracks = [self._named_track(feed, parent)]
        track, before = feed.tracks[0], len(feed.tracks[0].history)
        t = x.timestamp
        if t <= 0:
            self._tell("t-cero", name, f"⚠ /tf trae el marco '{fm._show(name)}' con timestamp = {t}, o sea sin hora: uso la de "
                                       f"su mensaje. Llénalo con la hora a la que se midió (node.now(), si es de ahora).")
            t = sent
        used = self._enter(feed, t, clock, source, now, real, host, wall, sent)
        if used:
            try:
                pose = fm.pose_of(x)
            except fm.BadSample as e:
                track.bad = str(e)
                used = self._discard(feed, BAD_SAMPLE, f"{feed.what} trae una pose que no sirve ({e})")
            else:
                if parent != track.frame.parent:         # otro Track: quien consulta con el camino de antes no los revuelve
                    track = self._new_parent(feed, parent, t, now)
                track.bad = ""
                track.history.add(t, pose, self._order)
                feed.good, feed.tracks = now, [track]
        tf.total += len(feed.tracks[0].history) - before
        if new:
            tf.frames[name] = feed
            tf.gone.pop(name, None)
            tf.version += 1
        return used

    def _named_track(self, feed: Feed, parent: str, before: tuple = ("", 0)) -> Track:
        frame = Frame(name=feed.name, parent=parent, kind=fm.TOPIC, topic=TF_TOPIC)
        return Track(frame, (), 0, feed, History(False, self.keep, TF_COMPACT), before=before)

    def _new_parent(self, feed: Feed, parent: str, t: int, now: int) -> Track:
        """Cambió de padre: su historial vuelve a empezar."""
        old = feed.tracks[0].frame.parent
        feed.turns = [x for x in feed.turns if abs(now - x) < HISTORY_NS][-2:] + [now]
        if self.recorded:
            self._tell("padre", feed.name, f"⚠ en la grabación, {feed.what} cambia de padre, de '{fm._show(old)}' a "
                                           f"'{fm._show(parent)}': vale el último, y lo de antes del cambio no se puede "
                                           f"consultar.")
        elif len(feed.turns) == 3:                       # va y viene: no es algo que el robot tomó y soltó
            self._tell("padre", feed.name, f"⚠ {feed.what} cambia de padre a cada rato, entre '{fm._show(old)}' y "
                                           f"'{fm._show(parent)}', y cada vez se vacía su historial. Un marco cuelga de uno "
                                           f"solo: publícalo siempre desde el mismo.")
        self._tf.version += 1
        return self._named_track(feed, parent, (old, t))

    def _sweep(self, now: int) -> None:
        """Olvida los que ya no llegan."""
        self._tf.swept = now
        for name in [f.name for f in self._tf.frames.values() if self._late(f.seen, now)]:
            self._forget(name)

    def _full(self, feed: Feed, n: int) -> bool:
        feed.discarded[TOO_MANY] += n
        self.notices.add(("tf", "lleno"), f"⚠ /tf trae más de {LIST_MAX} marcos a la vez: no uso los que pasan de ahí. ¿Un "
                                          f"nodo inventa un nombre nuevo en cada mensaje?{COUNTED}")
        return False

    def _shrink(self) -> None:
        """Ya no caben: recorta lo más viejo de los que más tienen, todos hasta el mismo largo. Deja un hueco, para no hacerlo en
        cada muestra."""
        histories = [f.tracks[0].history for f in self._tf.frames.values()]
        left = TF_SAMPLES - TF_SAMPLES // 16
        for i, n in enumerate(sizes := sorted(map(len, histories))):
            rest = len(sizes) - i
            if n * rest > left:
                for h in histories:
                    h.shrink(max(1, left // rest))
                break
            left -= n
        self._tf.total = sum(map(len, histories))

    def _notice(self, feed: Feed, why: str, text: str) -> None:
        if feed.name:
            self._tell(why, feed.name, text)
        else:
            self.notices.add((feed.topic, why), text)

    def _tell(self, why: str, name: str, text: str) -> None:
        """Los avisos de TF_NOTICES marcos de /tf por motivo: quien inventa nombres no se lleva los de los demás."""
        told = self._tf.told.setdefault(why, set())
        if name not in told and len(told) < TF_NOTICES:
            last = " Si hay más marcos así, ya no los digo." if len(told) == TF_NOTICES - 1 else ""
            self.notices.add(("tf", why, name), text + last)
            told.add(name)                               # después: si un Ctrl+C cae entre los dos, no se pierde

    def _put(self, feed: Feed, t: int, message) -> bool:
        if not feed.count:
            try:
                pose = fm.pose_of(message)
            except fm.BadSample as e:
                for track in feed.tracks:
                    track.bad = str(e)
                return self._discard(feed, BAD_SAMPLE, f"{feed.topic} trae una pose que no sirve ({e})")
            for track in feed.tracks:
                track.bad = ""
                track.history.add(t, pose, self._order)
            feed.used += 1
            return True
        bad = []
        for track in feed.tracks:
            value = float(message.position[track.index])
            if math.isfinite(value):
                track.bad = ""
                track.history.add(t, value, self._order)
            else:
                track.bad = f"la posición de '{track.frame.joint}' es {value}"
                bad.append(track.frame.joint)
        if bad:
            self._discard(feed, BAD_SAMPLE, f"{feed.topic} trae posiciones que no son un número ({fm._some(bad)})",
                          "sus marcos se quedan con lo anterior y los demás siguen")
        if len(bad) == len(feed.tracks):
            return False
        feed.used += 1
        return True

    def wrong_type(self, topic: str, name: str, source: int | None = None, now: int = 0, real: int | None = None) -> None:
        """Por `topic` llegó un mensaje de otro tipo, `name`. `source`, `now` y `real`: como en add, si se saben."""
        feed = self.feed(topic)
        if feed is not None:
            feed.received += 1
            if source is None or not feed.owner.speaks(source, now, now if real is None else real):
                feed.wrong = name
            self._discard(feed, WRONG_TYPE, f"{topic}{feed.moves and f', de donde sale {feed.moves},'} trae {name} y ahí va "
                                            f"{feed.needs}")
            self.notices.send()

    def unreadable(self, topic: str, problem: str) -> None:
        """Por `topic` llegó un mensaje que no se pudo leer."""
        feed = self.feed(topic)
        if feed is not None:
            feed.received += 1
            for track in feed.tracks:
                track.bad = problem
            self._discard(feed, BAD_SAMPLE, f"{topic} trae un mensaje que no se puede leer ({problem})")
            self.notices.send()

    def _discard(self, feed: Feed, why: str, text: str, then: str = "no uso esos datos") -> bool:
        feed.discarded[why] += 1
        self._notice(feed, why, f"⚠ {text}: {then}.{COUNTED}")
        return False

    def _mine(self, feed: Feed, source: int, now: int, real: int, back: bool) -> bool:
        """¿Es del dueño del topic? Que otro hable una vez puede ser un nodo que se reinició; que se alternen, no."""
        owner = feed.owner
        rival, silent = owner.rival, owner.gaps(now, real)[1] if owner.heard else 0
        mine = owner.takes(source, now, real, back)
        if mine is False:
            feed.discarded[OTHER_SOURCE] += 1
            if owner.quiet:
                self._notice(feed, "callado", f"⚠ {self._quiet_text(feed)}. Si no vuelve, en un momento uso al "
                                              f"otro y vacío el historial de {feed.moves}")
            return False
        if mine is None:
            for track in feed.tracks:
                track.history.new_owner()
            feed.last = None if self.keep is not None or feed.last is None else feed.last + 1    # (la misma hora, ya no)
            self._newest = max(self._newest, feed.last or -FOREVER_NS)
            self._notice(feed, "dueño", f"⚠ quien publicaba {feed.what} calló {seconds(silent, 1)} y ahora lo publica otro: " + (
                f"no uno lo de los dos en {feed.moves}" if self.keep is None else f"vacié el historial de {feed.moves}"))
        elif rival:
            owner.rival = False
            which = f"{feed.what}: uso" if feed.name else f"{feed.topic}, de donde sale {feed.moves}: uso"
            fix = "quita uno, o dales nombres distintos" if feed.name else "deja uno, o declara un [[mux]] en ese topic"
            self._notice(feed, "dos", f"⚠ dos nodos publican {which} el primero que llegó y tiro lo del otro. Un marco, un "
                                      f"dueño: {fix}.{COUNTED}")
        return True

    # --- los relojes de otras computadoras ---
    def set_clocks(self, clocks: dict[str, Reloj], real: int) -> None:
        """Lo que se sabe del reloj de cada computadora, por su IP. Se llama cada rato, aunque no haya nada nuevo: también
        caduca lo que se vio en las muestras. `real`: como en add."""
        self._clocks = clocks
        known = {}
        for host, r in clocks.items():
            if r.dif_ns is None:
                continue
            if r.err_ns <= RELOJ_UMBRAL_NS or abs(r.dif_ns) - r.err_ns > RELOJ_UMBRAL_NS:
                known[host] = r, real
            elif host in self._known and real - self._known[host][1] <= CLOCK_MEMORY_NS:
                known[host] = self._known[host][0]._replace(nombre=r.nombre), self._known[host][1]
        self._known = known
        feeds = sorted(self._everyone(), key=lambda f: (f.topic, f.name))      # el aviso nombra el primero de sus topics
        self._skewed = {host for host in {f.host for f in feeds} if self._is_skewed(host)}
        for feed in feeds:
            if feed.early.by and real - feed.early.at > HISTORY_NS:
                feed.early = Early()                     # ya no queda en el historial
            self._judge(feed, real)
        wrong = self._skewed | {f.host for f in feeds if f.early.by}
        self._warned = {host: told for host, told in self._warned.items() if host in wrong}      # si vuelve a pasar, se repite
        self._said = {host: at for host, at in self._said.items() if real - at < CLOCK_NOTICE_NS}
        self.notices.send()

    def _measured(self, host: str) -> Reloj | None:
        """La última medida de su reloj que alcanzó para saber si va mal, mientras se siga midiendo."""
        return self._known.get(host, (None,))[0]

    def _is_skewed(self, host: str) -> bool:
        """Con los dos umbrales de agmen run: mal al pasar de 10 ms, y bien otra vez por debajo de 8. Sin medida, como estaba."""
        r, was = self._measured(host), host in self._skewed
        return was if r is None else abs(r.dif_ns) > (RELOJ_BIEN_NS - 1 if was else RELOJ_UMBRAL_NS)

    def _judge(self, feed: Feed, real: int) -> None:
        """¿Es de fiar la hora de este topic? Deja en feed.skew lo que dirán las consultas, y avisa una vez por computadora y
        por causa; o más, si la diferencia ya es otra."""
        r, host, early = self._measured(feed.host), feed.host, feed.early.by
        wrong = f"las poses que salen de {feed.what} no son del instante que dicen"
        skew, text, cause = 0, "", ""                    # cause: "reloj", "nodo", o "" si no se sabe cuál de los dos
        if self.clock != wire.CLOCK_REAL:
            pass
        elif r is not None and host in self._skewed:
            skew, cause = r.dif_ns, "reloj"
            text = (f"{feed.what} viene de {r.nombre}, y su reloj va {fmt_ms(skew)} {_hacia(skew)} respecto al de esta "
                    f"computadora (±{fmt_ms(r.err_ns)}): {wrong}. No se sabe cuál de los dos relojes está mal: "
                    f"{que_hacer_corto()}")
        elif early > RELOJ_UMBRAL_NS + (max(r.dif_ns, 0) + r.err_ns if r else 0):
            skew = early
            if r is not None and r.cuando is not None and \
                    feed.early.since + SURE_NS <= r.cuando <= feed.early.at - SURE_NS:
                feed.early = feed.early._replace(sure=True)
            text = f"{feed.what} llega {fmt_ms(early)} antes de la hora que trae, y nada se mide antes de que pase: {wrong}. "
            if r is not None and feed.early.sure:
                cause = "nodo"
                text += (f"Lo publica un nodo de {r.nombre}, y su reloj sí coincide con el de aquí: revisa su t_data, que es la "
                         f"hora de Agmen a la que se midió")
            elif host in THIS_HOST:
                cause = "nodo"
                text += ("Lo publica un nodo de esta computadora: revisa su t_data, que es la hora de Agmen a la que se midió")
            else:
                name = self._clocks[host].nombre if host in self._clocks else host
                text += (f"Viene de {name}: su reloj va adelantado, el de aquí va atrasado, o su nodo pone mal el t_data. Primero "
                         f"{que_hacer_corto()}")
        feed.skew = skew, text
        if not text:
            return
        told, err = self._warned.setdefault(host, {}), r.err_ns if r is not None else 0
        if cause in told:
            news = cause == "reloj" and _another(told[cause], skew, err)
        else:
            news = cause != "" or not told               # que ya no se sepa la causa no es una noticia
        if news and real - self._said.get(host, real - CLOCK_NOTICE_NS) >= CLOCK_NOTICE_NS:      # (o se dirá en otro set_clocks)
            told[cause], self._said[host] = (skew, err), real
            self._warnings += 1
            self.notices.add(("relojes", host, self._warnings), f"⚠ {text}")

    @staticmethod
    def _with_clocks(r: FrameResult, *plans: _Plan) -> FrameResult:
        """La respuesta, con lo que haya que decir de los relojes: del topic que más difiere."""
        worst = 0
        for plan in plans:
            for feed in plan.feeds:
                skew, text = feed.skew
                if text and abs(skew) > worst:
                    worst, r.clock_warning = abs(skew), text
        return r

    # --- consultar ---
    def lookup(self, source: str, target: str, at, now: int | None = None, real: int | None = None,
               mono: int | None = None) -> FrameResult:
        """Los puntos de `source`, vistos desde `target`, en el instante `at` (ns, o LATEST). `now`: la hora de Agmen, para
        la edad y los textos; None si no se sabe. `real`: el tiempo real, como en add (si no se da, `now`). `mono`: la hora
        que va como `now` en add, para saber qué marcos de /tf ya no llegan (si no se da, `now`)."""
        plans: tuple = ()
        try:
            plans = plan, = (self._plan(source, target, now if mono is None else mono),)
            moved, age, held = self._moved(self._views(plan)[0], at, now, real)
            r = FrameResult(_finite(plan.path.resolve(moved)), age, held)
        except FrameError as e:
            r = FrameResult._failed(e)
        return self._with_clocks(r, *plans)

    def lookup_two(self, source: str, source_at, target: str, target_at, fixed: str, now: int | None = None,
                   real: int | None = None, mono: int | None = None) -> FrameResult:
        """`source` en `source_at`, visto desde `target` en `target_at`, suponiendo que `fixed` no se movió entre los dos."""
        plans: tuple = ()
        try:
            mono = now if mono is None else mono
            plans = first, second = self._plan(source, fixed, mono), self._plan(fixed, target, mono)
            a, b = self._views(first, second)
            a, age_a, held_a = self._moved(a, source_at, now, real)
            b, age_b, held_b = self._moved(b, target_at, now, real)
            t = _finite(fm.compose(second.path.resolve(b), first.path.resolve(a)))
            age = math.nan if age_a != age_a or age_b != age_b else max(age_a, age_b)
            r = FrameResult(fm.Rigid(t.translation, fm.unit(t.rotation)), age, held_a or held_b)
        except FrameError as e:
            r = FrameResult._failed(e)
        return self._with_clocks(r, *plans)

    def check(self, source: str, target: str, at, now: int | None = None, mono: int | None = None) -> None:
        """Como lookup, sin hacer la cuenta: FrameError si no se podría contestar."""
        self._moved(self._views(self._plan(source, target, now if mono is None else mono))[0], at, now, None)

    def _views(self, *plans: _Plan) -> list[list[_View]]:
        """Lo que hay de cada marco que se mueve, en cada camino. Si uno de sus topics volvió a empezar, de los demás solo lo
        que llegó después. FrameError si de alguno no hay nada."""
        out = [[_View(track, *track.history.view()) for track in plan.tracks] for plan in plans]
        feeds = plans[0].feeds if len(plans) == 1 else plans[0].feeds + plans[1].feeds
        restart, who = 0, ""                             # desde qué orden vale lo de los demás, y por qué
        for feed in feeds:                               # (después de tomar lo que hay: ver add)
            if feed.owner.doubt and self.keep is not None:
                raise self._doubt(feed)
            if feed.restarted > restart:
                restart, who = feed.restarted, f"{feed.what} volvió a empezar"
            if feed.ahead and feed.began > restart:
                other = next((f.what for f in feeds if f.key in feed.ahead), None)
                if other is not None:
                    restart = feed.began
                    who = f"{feed.what}, que se empezó a escuchar después, trae una hora de antes que la de {other}"
        for views in out:
            for i, v in enumerate(views):
                if v.n == v.start:
                    raise self._no_data(v.track)
                if v.orders[v.start] < restart:
                    first = bisect_left(v.orders, restart, v.start, v.n)
                    if first == v.n:
                        raise self._no_data(v.track, who)
                    views[i] = v._replace(start=first, after=who)
        return out

    def _moved(self, views: list[_View], at, now: int | None, real: int | None) -> tuple[dict, float, bool]:
        """(por cada marco que se mueve, lo que lo mueve en `at`; la edad; si algo se sostuvo con hold_ms)."""
        if not views:
            return {}, 0.0, False
        newest = [v.times[v.n - 1] for v in views]
        latest, slowest = at is LATEST, None
        if latest:                                       # el último instante que todos pueden contestar
            until, i = min((t + v.track.hold, i) for i, (t, v) in enumerate(zip(newest, views)))
            at, slowest = min(max(newest), until), (views[i].track.feed, newest[i])
            asked = max(newest) if self.recorded else now
        else:
            asked = at
        for v, last in zip(views, newest):
            if at < v.times[v.start] or (self.keep is not None and at < last - self.keep):
                raise self._too_old(v, at, last, now, slowest)
        late = max(range(len(views)), key=lambda i: at - newest[i] - views[i].track.hold)
        moved, oldest, held = {}, at, False
        for track, times, values, start, n, breaks, _, _ in views:
            i = bisect_right(times, at, start, n) - 1
            before, value = times[i], values[i]
            if i == n - 1:
                if before < at:
                    oldest, held = min(oldest, before), True
            elif before < at:
                after = times[i + 1]
                if after - before > GAP_NS and after - before > track.hold or \
                        breaks and bisect_right(breaks, before) < bisect_right(breaks, after):
                    if at - before > track.hold:
                        raise self._gap(track, at, before, after, breaks)
                    oldest, held = min(oldest, before), True
                else:
                    value = fm.interpolate(value, values[i + 1], (at - before) / (after - before))
            moved[track.frame.name] = value
        if at > newest[late] + views[late].track.hold:      # después de los huecos: esos no se arreglan esperando
            raise self._not_yet(views[late], at, now, now if real is None else real)
        return moved, math.nan if asked is None else (asked - oldest) / SEC, held

    # --- por qué no ---
    def no_tree(self) -> FrameError:
        if self.tree_note == "new":
            return FrameError(NO_TREE, f"todavía no llega /frames, que sale una vez por segundo. Si nadie lo publica: "
                                       f"{PUBLISH_TREE}")
        return FrameError(NO_TREE, f"nadie publica /frames: {PUBLISH_TREE}" if self.tree_note == "nobody"
                          else self.tree_note)

    def _other_clock_text(self, feed: Feed, clock: int, who: str = "") -> str:
        return (f"{feed.what} llega {who}con reloj {CLOCK_NAMES.get(clock, '?')} y "
                f"{'el /frames de esta grabación' if self.recorded else 'este nodo'} usa el "
                f"{CLOCK_NAMES.get(self.clock, '?')}")

    def _not_ours(self, feed: Feed) -> FrameError | None:
        """OTHER_CLOCK, si lo que llega ahora es de otro reloj."""
        if feed.clock is None:
            return None
        return FrameError(OTHER_CLOCK, self._other_clock_text(feed, feed.clock)
                          + ("" if self.recorded else ". Con agmen run, todos los nodos usan el mismo"))

    @staticmethod
    def _doubt(feed: Feed) -> FrameError:
        moves = "" if feed.name else f", de donde sale {feed.moves},"
        return FrameError(NO_DATA, f"quien publica {feed.what}{moves} calló, y otro nodo lo publica con una "
                                   f"hora de antes: parece que volvió a empezar. Espero a ver cuál de los dos sigue")

    @staticmethod
    def _quiet_text(feed: Feed) -> str:
        return f"quien publica {feed.what} lleva {seconds(feed.owner.quiet, 1)} callado y ya lo publica otro nodo"

    def _no_data(self, track: Track, restarted: str = "") -> FrameError:
        """`restarted`: qué topic del camino volvió a empezar después de lo último de este, en palabras."""
        feed, name = track.feed, track.frame.name
        other = self._not_ours(feed)
        if other is not None:
            return other
        if feed.wrong:
            return FrameError(NO_DATA, f"{feed.topic}, de donde sale {name}, trae {feed.wrong} y ahí va {feed.needs}")
        if track.bad:
            return FrameError(NO_DATA, f"lo que llega por {feed.topic}, de donde sale {name}, no sirve: {track.bad}")
        if restarted:
            return FrameError(NO_DATA, f"{restarted}, y de {feed.topic}, de donde sale {name}, no ha llegado nada "
                                       f"desde entonces: lo de antes no se junta con lo nuevo. Si {feed.topic} se publica una "
                                       f"sola vez, declara {name} como marco fijo, o repítelo, por ejemplo una vez por segundo")
        if feed.owner.quiet:
            return FrameError(NO_DATA, f"no hay nada de {feed.topic}, de donde sale {name}: {self._quiet_text(feed)}")
        return FrameError(NO_DATA, {
            "nobody": f"nadie publica {feed.topic}, de donde sale {name}: arranca el nodo que lo publica",
            "silent": f"hay quien publique {feed.topic}, de donde sale {name}, pero no ha llegado nada",
            "missing": f"la grabación no trae {feed.topic}, de donde sale {name}",
            "error": f"no puedo escuchar {feed.topic}, de donde sale {name}: {feed.detail}",
        }.get(feed.note, f"acabo de empezar a escuchar {feed.topic}, de donde sale {name}, y todavía no llega "
                         f"nada{WAIT_NEW}"))

    def _gap(self, track: Track, at: int, before: int, after: int, breaks) -> FrameError:
        name, topic, d = track.frame.name, track.feed.what, _digits(min(at - before, after - at))
        where = f"entre t = {seconds(before, d)} y t = {seconds(after, d)}"
        if breaks and bisect_right(breaks, before) < bisect_right(breaks, after):
            return _Gap(f"{where} cambió quien publica {topic}, y no se une lo de uno con lo del otro: no se sabe dónde estuvo "
                        f"{name} en t = {seconds(at, d)}")
        ended = f", y su hold_ms, {track.frame.hold_ms}, ya pasó" if track.hold else ""
        text = (f"{where} no llegó nada que sirva de {topic} ({seconds(after - before, 1)}){ended}: no se sabe dónde estuvo {name} "
                f"en t = {seconds(at, d)}")
        if track.frame.kind == fm.TOPIC and not track.feed.name and after - before <= HISTORY_NS:
            text += f". Si cambia despacio, ponle hold_ms = {-(-(after - before) // 1_000_000)} o más en su [[frame]]"
        return _Gap(text)

    def _too_old(self, view: _View, at: int, last: int, now: int | None, slowest) -> FrameError:
        """`slowest`: con LATEST, el topic que decidió el instante y su última muestra; si no, None."""
        feed, first, d = view.track.feed, view.times[view.start], _digits(view.times[view.start] - at)
        topic, what = feed.what, f"pediste t = {seconds(at, d)}" if slowest is None else \
            f"lo último que todos pueden contestar es t = {seconds(at, d)}, por {slowest[0].what},"
        kept = "" if self.keep is None else f"solo se guardan {self.keep / SEC:g} s"
        if view.after:                                   # nadie dejó de llegar
            return FrameError(TOO_OLD, f"{what} y de {topic} solo sirve lo que hay desde t = {seconds(first, d)}: lo de antes ya "
                                       f"no, porque {view.after}. Pregunta otra vez en un momento")
        parent, since = view.track.before
        if parent and first == since:
            return FrameError(TOO_OLD, f"{what} y {topic} cuelga de '{fm._show(view.track.frame.parent)}' desde t = "
                                       f"{seconds(first, d)}; antes, de '{fm._show(parent)}'. No se une lo de un padre con lo "
                                       f"del otro: solo sirve lo de después del cambio")
        lost = view.track.history.block.lost
        if feed.name and lost is not None and lost >= last - self.keep:
            return FrameError(TOO_OLD, f"{what} y de {topic} solo tengo {seconds(last - first, 1)}, desde t = "
                                       f"{seconds(first, d)}: llegan tantas muestras por /tf que no caben {self.keep / SEC:g} s. "
                                       f"Publica menos marcos, o a menos Hz")
        if slowest is not None:
            slow, end = slowest[0].what, slowest[1]
            if self.keep is not None and at >= last - self.keep:                      # quizá nadie dejó de llegar
                return FrameError(TOO_OLD, f"{what} y lo primero que tengo de {topic} es de {seconds(first, d)}. Al empezar es "
                                           f"normal: pregunta otra vez en un momento. Si sigue igual, {slow} dejó de llegar: "
                                           f"revisa a quien lo publica")
            return FrameError(TOO_OLD, f"lo último de {slow} es {seconds(last - end, 1)} más viejo que lo último de "
                                       f"{topic}, del que {kept or 'no hay nada tan viejo'}: {slow} dejó de llegar. Revisa "
                                       f"a quien lo publica")
        if self.keep is not None and at < last - self.keep:
            if now is not None and now - at > self.keep:
                return FrameError(TOO_OLD, f"pediste hace {seconds(now - at, 1)} y {kept} (de {topic})")
            return FrameError(TOO_OLD, f"pediste {seconds(last - at, 1)} antes de lo último de {topic} y {kept}")
        return FrameError(TOO_OLD, f"pediste t = {seconds(at, d)} y lo primero que "
                                   f"{'trae la grabación' if self.recorded else 'tengo'} de {topic} es de "
                                   f"{seconds(first, d)}" + ("" if self.recorded else ": empecé a escucharlo después"))

    def _not_yet(self, view: _View, at: int, now: int | None, real: int | None) -> FrameError:
        track, times, start, n = view.track, view.times, view.start, view.n
        other = self._not_ours(track.feed)
        if other is not None:
            return other
        frame, last = track.frame, times[n - 1]
        first = max(start, n - RATE_SAMPLES)
        hz = (n - 1 - first) * SEC / (last - times[first]) if n - 1 > first else 0.0
        d = _digits(at - last)
        notes = [f"llega a {hz:.3g} Hz"] if hz else []
        if frame.kind == fm.TOPIC and frame.hold_ms:
            notes.append(f"y su hold_ms, {frame.hold_ms}, ya pasó")
        text = (f"{frame.parent} → {frame.name}: pediste t = {seconds(at, d)} y lo último de {track.feed.what} es de "
                f"{seconds(last, d)}{' (' + ' '.join(notes) + ')' if notes else ''}")
        if self.recorded:
            return FrameError(NOT_YET, text + ". La grabación no trae más")
        if track.feed.wrong or track.bad:
            why = track.bad or f"es {track.feed.wrong}, y ahí va {track.feed.needs}"
            return FrameError(NOT_YET, text + f". Lo que llegó después no sirve: {why}")
        if track.feed.owner.quiet:
            return FrameError(NOT_YET, text + f"; {self._quiet_text(track.feed)}. Si el primero no vuelve, uso al otro")
        if now is not None and now - last > max(STOPPED_NS, 5 * SEC / hz if hz else 0, track.hold):
            silent, period = real - track.feed.owner.heard[-1][1], track.feed.owner.period(1) or 0
            if silent > max(STOPPED_NS, 5 * period):     # de verdad: la hora de Agmen puede ir por otro lado
                return FrameError(NOT_YET, text + f". Dejó de llegar hace {seconds(silent, 1)}: " + (
                    "quien lo publica dejó de verlo, o se detuvo" if track.feed.name else "revisa a quien lo publica"))
            return FrameError(NOT_YET, text + f". Sí llega, pero con una hora {seconds(now - last, 1)} atrás de la de este nodo: "
                                              f"quien lo publica volvió a empezar, o los relojes no coinciden")
        if now is not None and at - now > STOPPED_NS:
            return FrameError(NOT_YET, text + f". Ese instante es {seconds(at - now, 1)} después de ahora")
        if 0 < hz <= SLOW_HZ and frame.kind == fm.TOPIC and not frame.hold_ms and not track.feed.name:
            return FrameError(NOT_YET, text + WAIT_SLOW)
        return FrameError(NOT_YET, text + WAIT)


# --- Los mensajes de @frames.on que esperan ---------------------------------------------------------------------

class Held:
    """Un mensaje guardado hasta que se pueda transformar. `at`: su instante; `deadline`: hasta cuándo se espera."""

    __slots__ = ("item", "at", "deadline", "reason")

    def __init__(self, item, at: int, deadline: int) -> None:
        self.item, self.at, self.deadline, self.reason = item, at, deadline, NOT_YET


class Waiting:
    """La lista de un @frames.on. `answer(held)` hace su consulta: un FrameResult."""

    def __init__(self, max_wait: int, queue: int, answer) -> None:
        self.max_wait, self.queue, self.answer = min(max_wait, FOREVER_NS), queue, answer
        self.pending: deque[Held] = deque()

    def add(self, item, at: int, now: int) -> None:
        self.pending.append(Held(item, at, now + self.max_wait))

    def drain(self):
        """Los que quedaban, al cerrar."""
        while self.pending:
            yield self.pending.popleft()

    def pump(self, now):
        """(mensaje, resultado) de los que ya se deciden, en el orden en que llegaron: si el resultado es verdadero, se
        entrega; si no, se tira. `now()` da la hora. El primero que todavía puede esperar detiene a los demás: llegaron
        después, así que a ninguno se le acaba antes el tiempo. Si ya se puede contestar se entrega, aunque haya vencido."""
        pending = self.pending
        while pending:
            held = pending[0]
            r = self.answer(held)
            if not r and waits(r) and now() < held.deadline:
                held.reason = r.reason
                break
            pending.popleft()
            yield held, r
        while len(pending) > self.queue:
            held = pending.popleft()
            yield held, FrameResult(reason=QUEUE_FULL, text=f"se juntaron más de {self.queue} mensajes esperando (el más "
                                                            f"viejo, por {held.reason}): sube queue=")


# --- Los tramos de una grabación --------------------------------------------------------------------------------

@dataclass
class Segment:
    """Un tramo: entre que el tiempo empieza y vuelve a empezar. `ranges`: por topic, qué mensajes son suyos, contados en el
    orden en que se grabaron: [primero, después del último)."""
    ranges: dict[str, list[int]]
    first: int | None = None      # el t_data más viejo y el más nuevo
    last: int | None = None

    def saw(self, s: "_Seen") -> None:
        if s.first is not None:
            self.first = s.first if self.first is None else min(self.first, s.first)
            self.last = s.last if self.last is None else max(self.last, s.last)


class _Seen:
    """Un topic, mientras se buscan los tramos."""

    __slots__ = ("owner", "count", "first", "last", "before", "newest")

    def __init__(self) -> None:
        self.owner, self.count = Owner(), 0
        self.first = self.last = None                    # sus t_data en el tramo de ahora
        self.before: int | None = None                   # el último t_data del tramo anterior
        self.newest: int | None = None                   # el último del dueño


def split_restarts(entries, silence: dict[str, int] | None = None) -> list[Segment]:
    """Parte una grabación donde el tiempo vuelve a empezar: donde el t_data del dueño de un topic retrocede más que
    RESTART_NS. `entries`: (topic, t_data, source_id, cuándo llegó) en el orden en que se grabaron; t_data None = no cuenta (un
    anuncio, otro reloj). `silence`: de los topics donde no se mide (Owner), cuánto calla su dueño antes de perderlo.

    No todos los topics vuelven a empezar a la vez: uno de 1 Hz se entera hasta 1 s después. Lo que ese topic mandó en medio
    es del tramo anterior, y su retroceso, si llega antes de SETTLE_NS, no abre otro.

    Límite: un topic se nota que volvió a empezar solo si retrocede más de RESTART_NS. Si la corrida duró menos que eso más
    uno o dos de sus periodos (con 1 Hz, unos 3 s), puede no retroceder tanto, y lo suyo queda en el tramo de otra.

    La hora en que llegan también se detiene si el simulador vuelve a empezar mientras se graba: un dueño muerto parece seguir
    hablando. Aquí se puede ver lo que sigue: Owner.heir."""
    names, rows, final = [], array("q"), {}              # `entries` se recorre dos veces, y una grabación puede ser larga
    for i, (topic, t, source, now) in enumerate(entries):
        names.append(topic)
        rows.extend((0 if t is None else 1, t or 0, source - (1 << 63), now))
        if t is not None:
            final.setdefault(topic, {})[source] = i, t, now
    seen: dict[str, _Seen] = {}
    silence = silence or {}
    segments = [Segment({})]
    began = clock = 0                                    # del tramo de ahora: con qué hora empezó, y por cuál va
    ahead: set[str] = set()                              # los topics que ya volvieron a empezar en él
    for row, topic in enumerate(names):
        counts, t, source, now = rows[4 * row:4 * row + 4]
        source += 1 << 63
        s = seen.get(topic)
        if s is None:
            s = seen[topic] = _Seen()
        i, s.count = s.count, s.count + 1
        ranges = segments[-1].ranges
        ranges.setdefault(topic, [i, i])[1] = i + 1
        if not counts:
            continue
        back = s.newest is not None and t < s.newest - RESTART_NS
        late = len(segments) > 1 and topic not in ahead and clock - began <= SETTLE_NS       # le toca volver a empezar
        gone = back and s.owner.heir(source, row, t, now, final[topic], silence.get(topic), late)
        if s.owner.takes(source, now, back=back, silence=silence.get(topic), gone=gone) is False:
            continue
        s.newest = t
        if s.last is not None and t < s.last - RESTART_NS:
            start = ranges.pop(topic)[0]
            if late:
                old = segments[-2]                       # lo suyo de este tramo era todavía del anterior
                old.ranges.setdefault(topic, [start, i])[1] = i
                old.saw(s)
            else:
                if i > start:
                    ranges[topic] = [start, i]
                for other in seen.values():
                    segments[-1].saw(other)
                    other.before, other.first, other.last = other.last, None, None
                segments.append(Segment({}))
                began = clock = t
                ahead.clear()
            segments[-1].ranges[topic] = [i, i + 1]
            s.first = s.last = None
            ahead.add(topic)
        if s.first is None:
            s.first = s.last = t
            if s.before is None or t < s.before - RESTART_NS:
                ahead.add(topic)
        s.first, s.last = min(s.first, t), max(s.last, t)
        if topic in ahead:
            clock = max(clock, t)
    for s in seen.values():
        segments[-1].saw(s)
    return segments
