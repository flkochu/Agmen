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
- Con el mismo t que la última, la reemplaza. Un poco más vieja (hasta `RESTART_NS`): se descarta y se cuenta. Más vieja que
  eso: quien publica se reinició, se vacía el historial del topic y entra.
- Un número que no vale (NaN, un cuaternión que no mide 1) no entra; en un JointState, solo en el marco de esa articulación.

Un hilo mete muestras (add, set_tree) y cualquiera consulta. Consultar no toma ningún candado, salvo la primera vez que se
pide un camino: el historial solo crece por el final, y cuando se recorta o se vacía se cambia por otro entero.
"""

from __future__ import annotations

import math
import sys
import threading
from array import array
from bisect import bisect_right
from collections import Counter, deque
from dataclasses import dataclass, field

from . import frames_math as fm
from . import wire
from .frames_math import FrameError
from .msgs import Quaternion, Transform, Vector3

SEC = 1_000_000_000
HISTORY_NS = 10 * SEC             # cuánto se guarda de cada marco (como tf2)
RESTART_NS = 1 * SEC              # retroceder más que esto es un reinicio; menos, un paquete en desorden (§3.9)
MAX_SAMPLES = 20_000              # tope por marco, por si el tiempo casi no avanza: 10 s a 2 kHz
COMPACT = 1024                    # muestras ya vencidas que se juntan antes de recortar la lista
RATE_SAMPLES = 50                 # con cuántas de las últimas se calcula a qué ritmo llega
STOPPED_NS = 1 * SEC              # sin llegar más que esto (y que 5 periodos): se detuvo
SLOW_HZ = 5.0                     # a este ritmo o menos, el texto sugiere hold_ms
SOURCES = 8                       # cuántos source_id anteriores se recuerdan por topic

NO_TREE, UNKNOWN_FRAME, NO_PATH = "NO_TREE", "UNKNOWN_FRAME", "NO_PATH"
NO_DATA, OTHER_CLOCK, TOO_OLD, NOT_YET = "NO_DATA", "OTHER_CLOCK", "TOO_OLD", "NOT_YET"
# Por qué se descarta una muestra (además de OTHER_CLOCK): TopicStats.discarded
OUT_OF_ORDER, BAD_SAMPLE, WRONG_TYPE = "OUT_OF_ORDER", "BAD_SAMPLE", "WRONG_TYPE"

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


def seconds(ns: int, digits: int = 3) -> str:
    return f"{ns / SEC:.{digits}f} s"


def _digits(gap: int) -> int:
    """Con cuántos decimales escribir dos instantes que se distinguen en `gap` ns, para que se vean distintos."""
    return 3 if gap >= 1_000_000 else 6 if gap >= 1000 else 9


def without_wait(text: str) -> str:
    for hint in (WAIT, WAIT_NEW, WAIT_SLOW):
        text = text.removesuffix(hint)
    return text


# --- El resultado -----------------------------------------------------------------------------------------------

class FrameResult:
    """Lo que contesta una consulta. Es verdadero si se pudo contestar:

        transform   lleva los puntos de source a target (agmen.msgs.Transform); None si no se pudo
        apply(p)    los puntos, vistos desde target
        age         segundos entre el instante pedido (con LATEST, ahora) y el dato más viejo que se usó. 0 si se
                    interpoló o todo el camino es fijo; nan si no se pudo contestar
        held        True si un marco con hold_ms usó su última muestra, ya pasada
        reason      "" o el motivo: NOT_YET, TOO_OLD, NO_DATA, NO_PATH, UNKNOWN_FRAME, NO_TREE, OTHER_CLOCK
        text        el motivo en palabras, y qué hacer
    """

    __slots__ = ("transform", "age", "held", "reason", "text", "_rigid")

    def __init__(self, rigid: fm.Rigid | None = None, age: float = math.nan, held: bool = False, reason: str = "",
                 text: str = "") -> None:
        self._rigid, self.age, self.held, self.reason, self.text = rigid, age, held, reason, text
        self.transform = None if rigid is None else Transform(Vector3(*rigid.translation), Quaternion(*rigid.rotation))

    def __bool__(self) -> bool:
        return self._rigid is not None

    def __repr__(self) -> str:
        if self._rigid is None:
            return f"<FrameResult {self.reason}: {self.text}>"
        return f"<FrameResult {self.transform!r}, age={self.age:.3f}{', held' if self.held else ''}>"

    def apply(self, points):
        """Los puntos de source, vistos desde target: un punto (x, y, z), una lista de puntos, o un arreglo de NumPy con
        x, y, z en su última dimensión (N×3). Devuelve lo mismo que recibe; el arreglo, en float64. FrameError si la
        consulta no se pudo contestar."""
        if self._rigid is None:
            raise FrameError(self.reason, self.text)
        np = sys.modules.get("numpy")                    # si no lo cargaste, no puede ser un arreglo suyo
        if np is not None and isinstance(points, np.ndarray):
            if points.ndim == 0 or points.shape[-1] != 3:
                raise ValueError(f"apply: el arreglo mide {points.shape} y su última dimensión debe ser 3 (x, y, z)")
            q = self._rigid.rotation
            columns = np.array([fm.rotate(q, axis) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))])
            return points.astype(np.float64) @ columns + np.array(self._rigid.translation)
        points = list(points)
        if not points:
            return []
        alone = not hasattr(points[0], "__len__")
        out = []
        for p in [points] if alone else points:
            if len(p) != 3:
                raise ValueError(f"apply: un punto son 3 números (x, y, z); llegó {p!r}")
            out.append(fm.apply(self._rigid, p))
        return out[0] if alone else out


# --- El historial -----------------------------------------------------------------------------------------------

class _Block:
    __slots__ = ("times", "values", "start")

    def __init__(self, times, values) -> None:
        self.times, self.values, self.start = times, values, 0


class History:
    """Las muestras de un marco, en orden de tiempo. `numbers`: son posiciones de una articulación (caben en 8 bytes).
    `keep`: cuántos ns se guardan (None = todo: una grabación)."""

    __slots__ = ("keep", "numbers", "block")

    def __init__(self, numbers: bool, keep: int | None) -> None:
        self.numbers, self.keep = numbers, keep
        self.clear()

    def clear(self) -> None:
        self.block = _Block(array("q"), array("d") if self.numbers else [])

    def add(self, t: int, value) -> None:
        """`t` nunca es menor que el último (lo cuida Buffer.add)."""
        b = self.block
        times, values = b.times, b.values
        if values and t == times[-1]:
            values[-1] = value
            return
        times.append(t)                                  # primero el tiempo: quien lee cuenta los valores
        values.append(value)
        if self.keep is None:
            return
        cut, n, start = t - self.keep, len(values), b.start
        while start + 1 < n and (times[start + 1] <= cut or n - start > MAX_SAMPLES):
            start += 1
        if start > COMPACT and 2 * start > n:
            self.block = _Block(times[start:], values[start:])
        else:
            b.start = start

    def view(self) -> tuple:
        """(tiempos, valores, primera, cuántas): lo que hay ahora. Lo que entre después no la cambia."""
        b = self.block
        return b.times, b.values, b.start, len(b.values)


@dataclass
class Track:
    """Un marco que se mueve: de qué topic sale, en qué lugar del mensaje va, y su historial."""
    frame: object                 # el Frame de /frames
    key: tuple                    # si no cambia, el historial sirve con un árbol nuevo
    index: int                    # JOINT: su lugar en el JointState
    feed: "Feed"
    history: History
    bad: str = ""                 # por qué no sirvió lo último que llegó ("" si sirvió)

    @property
    def hold(self) -> int:
        return self.frame.hold_ms * 1_000_000 if self.frame.kind == fm.TOPIC else 0


@dataclass
class Feed:
    """Un topic que se escucha, y sus cuentas."""
    topic: str
    count: int                    # cuántas articulaciones trae su JointState (0: es una pose)
    tracks: list = field(default_factory=list)
    note: str = "new"             # sin datos: "new", "nobody", "silent" (hay quien publica), "missing" (grabación), "error"
    detail: str = ""              # con "error", qué pasó
    wrong: str = ""               # el tipo que trae, si no es el que va
    clock: int | None = None      # el reloj de lo último, si no es el de este nodo
    last: int | None = None       # el t_data de lo último que entró
    source: int | None = None
    before: deque = field(default_factory=lambda: deque(maxlen=SOURCES))
    received: int = 0
    used: int = 0
    discarded: Counter = field(default_factory=Counter)

    @property
    def moves(self) -> str:
        return ", ".join(t.frame.name for t in self.tracks[:4]) + ("…" if len(self.tracks) > 4 else "")

    @property
    def needs(self) -> str:
        return f"JointState[{self.count}]" if self.count else "Odometry, Pose o Transform"


@dataclass(frozen=True)
class _Plan:
    """Un camino ya resuelto: sus marcos que se mueven, en el orden de path.moving."""
    path: fm.Path
    tracks: tuple


class _State:
    """Un árbol y lo que se escucha con él. Con un árbol nuevo se cambia entero: quien está consultando sigue con el
    suyo."""

    def __init__(self, tree: fm.Tree) -> None:
        self.tree = tree
        self.plans: dict[tuple[str, str], _Plan] = {}
        self.feeds: dict[str, Feed] = {}
        self.where = {t.topic: t.frame for t in tree.message.topics}


class Buffer:
    """Ver el módulo. `keep`: cuánto historial (None = todo). `say(clave, texto)`: a dónde van los avisos; quien lo recibe
    los dice una vez por clave. `on_topics()`: se llama cuando una consulta pide topics nuevos."""

    def __init__(self, keep: int | None = HISTORY_NS, say=None, on_topics=None, recorded: bool = False) -> None:
        self.keep, self.recorded = keep, recorded
        self.clock = wire.CLOCK_REAL                     # el reloj de este nodo (el campo `clock` de los mensajes)
        self.tree_note = "new"                           # sin árbol: "new", "nobody", o el motivo en palabras
        self._say = say or (lambda key, text: None)
        self._on_topics = on_topics or (lambda: None)
        self._lock = threading.Lock()                    # cambiar de árbol o pedir un camino nuevo; consultar, no
        self._pairs: set[tuple[str, str]] = set()        # los caminos que alguien consultó
        self._state: _State | None = None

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
            self._state = new
        self._on_topics()

    @property
    def has_tree(self) -> bool:
        return self._state is not None

    def frame_of(self, topic: str) -> str | None:
        """En qué marco se mide lo que llega por `topic`, según /frames."""
        state = self._state
        return state.where.get(topic) if state is not None else None

    def _plan(self, source: str, target: str) -> _Plan:
        state = self._state
        if state is None:
            raise self.no_tree()
        plan = state.plans.get((source, target))
        if plan is not None:
            return plan
        with self._lock:
            state = self._state
            known = len(state.feeds)
            plan = self._plan_locked(state, None, source, target)
            self._pairs.add((source, target))
        if len(state.feeds) > known:
            self._on_topics()
        return plan

    def _plan_locked(self, state: _State, old: _State | None, source: str, target: str) -> _Plan:
        path = state.tree.path(source, target)
        for f in path.frames:                            # lo fijo, revisado una vez: resolve ya no puede fallar
            try:
                if f.kind != fm.TOPIC:
                    fm.parent_from_frame(f, 0.0)
            except fm.BadSample as e:
                raise FrameError(NO_PATH, f"el árbol de /frames está mal armado: la parte fija de '{f.name}' no sirve "
                                          f"({e}). Revisa a quien lo publica") from None
        for topic in path.topics:
            if topic not in state.feeds:
                state.feeds[topic] = self._feed(state.tree, topic, old.feeds.get(topic) if old is not None else None)
        by_name = {t.frame.name: t for topic in path.topics for t in state.feeds[topic].tracks}
        lost = next((f for f in path.moving if f.name not in by_name), None)
        if lost is not None:
            raise FrameError(NO_PATH, f"el árbol de /frames está mal armado: del mismo topic de donde sale '{lost.name}' "
                                      f"salen poses y articulaciones. Revisa a quien lo publica")
        plan = state.plans[source, target] = _Plan(path, tuple(by_name[f.name] for f in path.moving))
        return plan

    def _feed(self, tree: fm.Tree, topic: str, old: Feed | None) -> Feed:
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
        count = moved[0][3]
        feed = Feed(topic, count)
        if old is not None and old.count == count:       # sus cuentas siguen
            feed = Feed(topic, count, [], old.note, old.detail, old.wrong, old.clock, old.last, old.source, old.before,
                        old.received, old.used, old.discarded)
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
        state = self._state
        return list(state.feeds) if state is not None else []

    def feeds(self) -> list[Feed]:
        state = self._state
        return list(state.feeds.values()) if state is not None else []

    def feed(self, topic: str) -> Feed | None:
        state = self._state
        return state.feeds.get(topic) if state is not None else None

    def add(self, topic: str, t: int, clock: int, source: int, message) -> bool:
        """Una muestra de `topic`: un Odometry, Pose, Transform o JointState (Feed.needs). `t`: su t_data. True si entró."""
        feed = self.feed(topic)
        if feed is None:
            return False
        feed.received += 1
        if clock != self.clock:
            feed.clock = clock
            return self._discard(feed, OTHER_CLOCK, self._other_clock_text(feed))
        feed.clock, feed.wrong = None, ""
        self._check_source(feed, source)
        if feed.last is not None and t < feed.last:
            back = feed.last - t
            if back <= RESTART_NS:
                return self._discard(feed, OUT_OF_ORDER, f"{topic} trae muestras en desorden (una de "
                                                         f"{seconds(back, _digits(back))} antes que la última)")
            for track in feed.tracks:
                track.history.clear()
            self._say((topic, "reinicio"), f"⚠ {topic} retrocedió {seconds(back)}: se reinició quien lo publica. Vacié el "
                                           f"historial de {feed.moves}")
        feed.last = t
        return self._put(feed, t, message)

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
                track.history.add(t, pose)
            feed.used += 1
            return True
        bad = []
        for track in feed.tracks:
            value = float(message.position[track.index])
            if math.isfinite(value):
                track.bad = ""
                track.history.add(t, value)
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

    def wrong_type(self, topic: str, name: str) -> None:
        """Por `topic` llegó un mensaje de otro tipo, `name`."""
        feed = self.feed(topic)
        if feed is not None:
            feed.received += 1
            feed.wrong = name
            self._discard(feed, WRONG_TYPE, f"{topic}, de donde sale {feed.moves}, trae {name} y ahí va {feed.needs}")

    def unreadable(self, topic: str, problem: str) -> None:
        """Por `topic` llegó un mensaje que no se pudo leer."""
        feed = self.feed(topic)
        if feed is not None:
            feed.received += 1
            for track in feed.tracks:
                track.bad = problem
            self._discard(feed, BAD_SAMPLE, f"{topic} trae un mensaje que no se puede leer ({problem})")

    def _discard(self, feed: Feed, why: str, text: str, then: str = "no uso esos datos") -> bool:
        feed.discarded[why] += 1
        self._say((feed.topic, why), f"⚠ {text}: {then}. Los que sigan se cuentan sin repetirlo (frames.topics())")
        return False

    def _check_source(self, feed: Feed, source: int) -> None:
        """Dos publicadores que se alternan. Un solo cambio es un nodo que se reinició."""
        if source == feed.source:
            return
        if source in feed.before:
            self._say((feed.topic, "dos"), f"⚠ dos nodos publican {feed.topic}, de donde sale {feed.moves}, y sus datos se "
                                           f"mezclan. Un marco, un dueño: deja uno, o declara un [[mux]] en ese topic")
        if feed.source is not None:
            feed.before.append(feed.source)
        feed.source = source

    # --- consultar ---
    def lookup(self, source: str, target: str, at, now: int | None = None) -> FrameResult:
        """Los puntos de `source`, vistos desde `target`, en el instante `at` (ns, o LATEST). `now`: la hora de Agmen, para
        la edad y los textos; None si no se sabe."""
        try:
            plan = self._plan(source, target)
            moved, age, held = self._moved(plan, at, now)
            return FrameResult(plan.path.resolve(moved), age, held)
        except FrameError as e:
            return FrameResult(reason=e.reason, text=str(e.text))

    def lookup_two(self, source: str, source_at, target: str, target_at, fixed: str, now: int | None = None) -> FrameResult:
        """`source` en `source_at`, visto desde `target` en `target_at`, suponiendo que `fixed` no se movió entre los dos."""
        try:
            first, second = self._plan(source, fixed), self._plan(fixed, target)
            a, age_a, held_a = self._moved(first, source_at, now)
            b, age_b, held_b = self._moved(second, target_at, now)
            t = fm.compose(second.path.resolve(b), first.path.resolve(a))
            return FrameResult(fm.Rigid(t.translation, fm.unit(t.rotation)), max(age_a, age_b), held_a or held_b)
        except FrameError as e:
            return FrameResult(reason=e.reason, text=str(e.text))

    def check(self, source: str, target: str, at, now: int | None = None) -> None:
        """Como lookup, sin hacer la cuenta: FrameError si no se podría contestar."""
        self._moved(self._plan(source, target), at, now)

    def _moved(self, plan: _Plan, at, now: int | None) -> tuple[dict, float, bool]:
        """(por cada marco que se mueve, lo que lo mueve en `at`; la edad; si algo se sostuvo con hold_ms)."""
        if not plan.tracks:
            return {}, 0.0, False
        views = [(track, *track.history.view()) for track in plan.tracks]
        for track, _, _, start, n in views:
            if n == start:
                raise self._no_data(track)
        newest = [times[n - 1] for _, times, _, _, n in views]
        latest, slowest = at is LATEST, None
        if latest:                                       # el último instante que todos pueden contestar
            until, i = min((t + v[0].hold, i) for i, (t, v) in enumerate(zip(newest, views)))
            at, slowest = min(max(newest), until), (views[i][0].feed.topic, newest[i])
            asked = max(newest) if self.recorded else now
        else:
            asked = at
        for (track, times, _, start, n), last in zip(views, newest):
            if at < times[start] or (self.keep is not None and at < last - self.keep):
                raise self._too_old(track, at, times[start], last, now, slowest)
        late = max(range(len(views)), key=lambda i: at - newest[i] - views[i][0].hold)
        if at > newest[late] + views[late][0].hold:
            raise self._not_yet(views[late], at, now)
        moved, oldest, held = {}, at, False
        for track, times, values, start, n in views:
            i = bisect_right(times, at, start, n) - 1
            before, value = times[i], values[i]
            if i == n - 1:
                if before < at:
                    oldest, held = min(oldest, before), True
            elif before < at:
                value = fm.interpolate(value, values[i + 1], (at - before) / (times[i + 1] - before))
            moved[track.frame.name] = value
        return moved, math.nan if asked is None else (asked - oldest) / SEC, held

    # --- por qué no ---
    def no_tree(self) -> FrameError:
        if self.tree_note == "new":
            return FrameError(NO_TREE, f"todavía no llega /frames, que sale una vez por segundo. Si nadie lo publica: "
                                       f"{PUBLISH_TREE}")
        return FrameError(NO_TREE, f"nadie publica /frames: {PUBLISH_TREE}" if self.tree_note == "nobody"
                          else self.tree_note)

    def _other_clock_text(self, feed: Feed) -> str:
        return (f"{feed.topic} llega con reloj {CLOCK_NAMES.get(feed.clock, '?')} y "
                f"{'el /frames de esta grabación' if self.recorded else 'este nodo'} usa el "
                f"{CLOCK_NAMES.get(self.clock, '?')}")

    def _not_ours(self, feed: Feed) -> FrameError | None:
        """OTHER_CLOCK, si lo que llega ahora es de otro reloj."""
        if feed.clock is None:
            return None
        return FrameError(OTHER_CLOCK, self._other_clock_text(feed)
                          + ("" if self.recorded else ". Con agmen run, todos los nodos usan el mismo"))

    def _no_data(self, track: Track) -> FrameError:
        feed, name = track.feed, track.frame.name
        other = self._not_ours(feed)
        if other is not None:
            return other
        if feed.wrong:
            return FrameError(NO_DATA, f"{feed.topic}, de donde sale {name}, trae {feed.wrong} y ahí va {feed.needs}")
        if track.bad:
            return FrameError(NO_DATA, f"lo que llega por {feed.topic}, de donde sale {name}, no sirve: {track.bad}")
        return FrameError(NO_DATA, {
            "nobody": f"nadie publica {feed.topic}, de donde sale {name}: arranca el nodo que lo publica",
            "silent": f"hay quien publique {feed.topic}, de donde sale {name}, pero no ha llegado nada",
            "missing": f"la grabación no trae {feed.topic}, de donde sale {name}",
            "error": f"no puedo escuchar {feed.topic}, de donde sale {name}: {feed.detail}",
        }.get(feed.note, f"acabo de empezar a escuchar {feed.topic}, de donde sale {name}, y todavía no llega "
                         f"nada{WAIT_NEW}"))

    def _too_old(self, track, at: int, first: int, last: int, now: int | None, slowest) -> FrameError:
        """`slowest`: con LATEST, el topic que decidió el instante y su última muestra; si no, None."""
        topic = track.feed.topic
        kept = "" if self.keep is None else f"solo se guardan {self.keep / SEC:g} s"
        if slowest is not None:
            slow, end = slowest
            return FrameError(TOO_OLD, f"lo último de {slow} es {seconds(last - end, 1)} más viejo que lo último de "
                                       f"{topic}, del que {kept or 'no hay nada tan viejo'}: {slow} dejó de llegar. Revisa "
                                       f"a quien lo publica")
        if self.keep is not None and at < last - self.keep:
            if now is not None and now - at > self.keep:
                return FrameError(TOO_OLD, f"pediste hace {seconds(now - at, 1)} y {kept} (de {topic})")
            return FrameError(TOO_OLD, f"pediste {seconds(last - at, 1)} antes de lo último de {topic} y {kept}")
        d = _digits(first - at)
        return FrameError(TOO_OLD, f"pediste t = {seconds(at, d)} y lo primero que "
                                   f"{'trae la grabación' if self.recorded else 'tengo'} de {topic} es de "
                                   f"{seconds(first, d)}" + ("" if self.recorded else ": empecé a escucharlo después"))

    def _not_yet(self, view, at: int, now: int | None) -> FrameError:
        track, times, _, start, n = view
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
        text = (f"{frame.parent} → {frame.name}: pediste t = {seconds(at, d)} y lo último de {track.feed.topic} es de "
                f"{seconds(last, d)}{' (' + ' '.join(notes) + ')' if notes else ''}")
        if self.recorded:
            return FrameError(NOT_YET, text + ". La grabación no trae más")
        if track.feed.wrong or track.bad:
            why = track.bad or f"es {track.feed.wrong}, y ahí va {track.feed.needs}"
            return FrameError(NOT_YET, text + f". Lo que llegó después no sirve: {why}")
        if now is not None and now - last > max(STOPPED_NS, 5 * SEC / hz if hz else 0, track.hold):
            return FrameError(NOT_YET, text + f". Dejó de llegar hace {seconds(now - last, 1)}: revisa a quien lo publica")
        if now is not None and at - now > STOPPED_NS:
            return FrameError(NOT_YET, text + f". Ese instante es {seconds(at - now, 1)} después de ahora")
        if 0 < hz <= SLOW_HZ and frame.kind == fm.TOPIC and not frame.hold_ms:
            return FrameError(NOT_YET, text + WAIT_SLOW)
        return FrameError(NOT_YET, text + WAIT)
