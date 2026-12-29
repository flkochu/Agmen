"""agmen.frames — dónde está cada cosa, y cuándo (RFC 0013 §3.8). Aparte del núcleo: Node no cambia (D12).

    from agmen.frames import Frames, LATEST

    frames = Frames(node)                              # lee /frames; todavía no escucha ningún marco

    @frames.on(LaserScan, "/laser", target="odom")     # te lo entrega cuando ya se puede transformar
    def ver(s, r):
        puntos_en_odom = r.apply(puntos)               # r.transform es una Transform

    r = frames.lookup(source="laser", target="odom", at=t)       # contesta ya; nunca espera
    if not r:
        print(r.reason, r.text)                        # por qué no, y qué hacer

    frames.lookup(source="camara", source_time=t1, target="base_link", target_time=t2, fixed="odom")   # dos instantes
    Frames.from_recording(rec).lookup(source="laser", target="odom", at=t)                             # sin red

- Los tiempos van en ns del reloj de Agmen (s.envelope.t_data, node.now()), o LATEST: lo último que haya; r.age dice de
  cuándo es.
- Solo escucha los topics de los caminos que consultas, desde la primera vez: esa primera consulta contesta NO_DATA.
- Recibe en un hilo suyo. Tu función de @frames.on corre en el grupo de tu nodo, de una en una con las demás: sin candados.
- Lo que se tira se cuenta (frames.subscriptions(), frames.topics()) y se dice una vez por motivo.
- Se cierra con el nodo (node.close()), o con frames.close().

No pide NumPy: solo r.apply() lo usa, si le das un arreglo suyo.
"""

from __future__ import annotations

import atexit
import math
import operator
import os
import select
import socket
import sys
import threading
import time
import weakref
from collections import Counter, deque
from dataclasses import dataclass, field

from . import _tcp, clock, frames_tree, msgs, schema, wire
from . import hubproto as hp
from .frames_buffer import (LATEST, NO_DATA, NO_TREE, NOT_YET, OTHER_CLOCK, PUBLISH_TREE, SEC, TOO_OLD, UNKNOWN_FRAME,
                            Buffer, Feed, FrameResult, without_wait)
from .frames_math import FrameError
from .node import Group
from .pubsub import Publisher, RawSubscriber, Sample, _heredar

__all__ = ["LATEST", "FrameError", "FrameResult", "Frames", "OnStats", "TopicStats"]

TREE_TOPIC = "/frames"
SILENT_S = 1.5                    # sin nada de un topic (o de /frames) más que esto: se dice que nadie lo publica
IDLE_S = 0.1                      # cada cuánto se revisa todo aunque no llegue nada
PAUSED_S = 0.02                   # con mensajes guardados y el reloj en pausa, cada cuánto se vuelve a mirar
STEPPED_S = 0.002                 # lo mismo, con un simulador que avanza paso a paso
WAKE_AGAIN_S = 0.05               # si un aviso al grupo se perdió, se repite
BURST = 256                       # paquetes de un topic que se leen por vuelta
STAMP_NS = 1_000_000              # timestamp y t_data difieren más que esto: se avisa (§3.2)
WAITING = (NO_TREE, NO_DATA, NOT_YET)     # los motivos que se pueden arreglar esperando


@dataclass
class _Wake(wire.Message):
    """Lo que manda el hilo de Frames a un grupo del nodo: "ya se puede entregar algo". Sale por 127.0.0.1 a un socket de
    ese grupo, porque Node no tiene otra forma de correr algo en uno de sus grupos desde fuera (y no cambia, D12)."""

    SCHEMA = "FramesWake{u8 nada}"
    nada: int = 0


@dataclass
class OnStats:
    """Las cuentas de un @frames.on."""
    topic: str
    type: str
    target: str
    group: str
    received: int = 0
    delivered: int = 0
    waiting: int = 0                                           # guardados ahora
    dropped: dict[str, int] = field(default_factory=dict)      # motivo → cuántos se tiraron


@dataclass
class TopicStats:
    """Las cuentas de un topic que mueve marcos."""
    topic: str
    frames: list[str]
    received: int = 0
    used: int = 0
    discarded: dict[str, int] = field(default_factory=dict)    # OUT_OF_ORDER, BAD_SAMPLE, WRONG_TYPE, OTHER_CLOCK → cuántos


class _Held:
    """Un mensaje guardado hasta que se pueda transformar."""

    __slots__ = ("sample", "at", "deadline", "reason")

    def __init__(self, sample: Sample, at: int, deadline: int) -> None:
        self.sample, self.at, self.deadline, self.reason = sample, at, deadline, NOT_YET


class _On:
    """Un @frames.on. `pending` solo la cambia el grupo del usuario; el hilo de Frames la mira."""

    def __init__(self, msg_type, topic: str, target: str, group: str, max_wait_ns: int, queue: int, fn) -> None:
        self.type, self.topic, self.target, self.group = msg_type, topic, target, group
        self.max_wait, self.queue, self.fn = max_wait_ns, queue, fn
        self.pending: deque[_Held] = deque()
        self.received = self.delivered = 0
        self.dropped: Counter = Counter()
        self.stamped = any(f.name == "timestamp" and getattr(f.type, "name", "") == "time"
                           for f in msg_type.LAYOUT.root.fields)


class _Waker:
    """Cómo despertar a un grupo del nodo."""

    def __init__(self, publisher: Publisher) -> None:
        self.publisher = publisher
        self.sent = 0.0                    # cuándo se mandó el último aviso que el grupo todavía no atiende


def _instant(name: str, value):
    if value is LATEST:
        return value
    try:
        if isinstance(value, bool):
            raise TypeError
        return operator.index(value)
    except TypeError:
        raise TypeError(f"lookup: {name} es un instante en ns enteros (s.envelope.t_data, node.now()) o LATEST; llegó "
                        f"{value!r}") from None


def _pose_types() -> dict[int, type]:
    return {t.SCHEMA_ID: t for t in (msgs.Odometry, msgs.Pose, msgs.Transform)}


def _take(buffer: Buffer, feed: Feed, data, names: dict[int, str]) -> None:
    """Un paquete de un topic que mueve marcos → el historial. `names`: schema_id → el nombre del tipo, de los anuncios."""
    try:
        env, payload = wire.parse(data)
        if env.encoding == wire.ENC_SCHEMA:
            names[env.schema_id] = schema.Layout(wire.read_announcement(env, payload)[1]).name
            if feed.note in ("new", "nobody"):
                feed.note = "silent"
            return
        if feed.count:
            state = msgs.JointState[feed.count]
            kind = state if env.schema_id == state.SCHEMA_ID else None
        else:
            kind = _POSES.get(env.schema_id)
        if kind is None:
            from .frames_cmd import _shown

            name = _shown(names.get(env.schema_id, "")) or f"un tipo que no conozco ({env.schema_id:016x})"
            buffer.wrong_type(feed.topic, name + (" con otra forma" if name in feed.needs else ""))
            return
        size = kind.LAYOUT.size                    # un paquete con varias filas: vale la última (todas, el mismo t_data)
        message = kind.decode_payload(payload if len(payload) <= size or len(payload) % size else payload[-size:])
    except (wire.WireError, schema.SchemaError, UnicodeDecodeError) as e:
        buffer.unreadable(feed.topic, str(e).splitlines()[0])
        return
    buffer.add(feed.topic, env.t_data, env.clock, env.source_id, message)


def _set_tree(buffer: Buffer, received, say) -> bool:
    """El único lugar por donde entra un árbol, en vivo o de una grabación: `received` es un FrameTree que pudo mandar
    cualquiera. False si no sirve: sigue valiendo el anterior."""
    check = getattr(frames_tree, "checked_tree", None)
    if check is None:                                          # PENDIENTE: borrar esta rama al traer checked_tree. Mientras,
        buffer.set_tree(received)                              # Buffer contesta NO_PATH donde el árbol esté mal armado
        return True
    try:
        checked = check(received)
    except frames_tree.BadTree as e:
        say(("árbol", str(e)), f"⚠ no uso el {TREE_TOPIC} que llegó: {e}")
        return False
    for problem in checked.problems:
        say(("árbol", checked.tree.version, problem), f"⚠ {TREE_TOPIC}: {problem}")
    buffer.set_tree(checked.tree)
    return True


_POSES = _pose_types()
_alive: weakref.WeakSet = weakref.WeakSet()


class Frames:
    """Los marcos de un nodo (ver el módulo). Se crea antes de node.spin(), como sus suscripciones."""

    def __init__(self, node) -> None:
        from .frames_cmd import TreeFeed

        if not callable(getattr(node, "on", None)):
            raise TypeError(f"Frames(node): pásale tu agmen.Node; llegó {node!r}. Para una grabación: "
                            f"Frames.from_recording(rec)")
        self._setup(node.name)
        self._node = node
        self._buffer = Buffer(say=self._say_once, on_topics=self._poke)
        self._buffer.clock = clock.domain()
        self._ons: list[_On] = []
        self._wakers: dict[str, _Waker] = {}
        self._subs: dict[str, RawSubscriber | None] = {}       # topic → None si no se pudo
        self._since: dict[str, float] = {}                     # topic → desde cuándo se escucha (reloj de pared)
        self._names: dict[int, str] = {}
        self._stop = threading.Event()
        self._tree = TreeFeed(lambda text: self._say_once(text, text))
        self._bell_in, self._bell = (_tcp.propio(s) for s in socket.socketpair())
        self._bell_in.setblocking(False)
        self._bell.setblocking(False)
        self._thread = threading.Thread(target=self._run, name=f"agmen-{node.name}-frames", daemon=True)
        node._pubs.append(self)                                # así node.close() también lo cierra
        _alive.add(self)
        self._thread.start()

    def _setup(self, who: str) -> None:
        self._who = who
        self._closed = False
        self._told: set = set()
        self._told_lock = threading.Lock()

    @classmethod
    def from_recording(cls, rec) -> "Frames":
        """Las mismas consultas sobre un agmen.Recording, sin red ni nodo: con su /frames y con todo su historial (no solo
        10 s). Cada topic se lee entero la primera vez que se consulta. Sigue abierta: la cierras tú."""
        return _RecordedFrames(rec)

    def _say_once(self, key, text: str) -> None:
        with self._told_lock:
            if key in self._told:
                return
            if len(self._told) >= 256:                         # claves que cambian sin fin no llenan la memoria
                self._told.clear()
            self._told.add(key)
        print(f"[{self._who}] {text}", file=sys.stderr, flush=True)

    # --- consultar ---
    def lookup(self, *, source: str, target: str, at=None, source_time=None, target_time=None,
               fixed: str | None = None) -> FrameResult:
        """Lo que lleva los puntos de `source` a `target` en el instante `at` (ns, o LATEST). Contesta ya, con lo que hay;
        si no se puede, el resultado es falso y trae `reason` y `text`.

        Con dos instantes: `source` como estaba en `source_time`, visto desde `target` como está en `target_time`; `fixed`
        es un marco que no se movió entre los dos (casi siempre "odom")."""
        for name, value in (("source", source), ("target", target)):
            if not isinstance(value, str):
                raise TypeError(f"lookup: {name} es el nombre de un marco; llegó {value!r}")
        if source_time is None and target_time is None and fixed is None:
            if at is None:
                raise TypeError("lookup necesita at=: el instante en ns (ej. s.envelope.t_data), o at=LATEST para lo "
                                "último que haya")
            return self._answer(source, target, _instant("at", at))
        if at is not None or source_time is None or target_time is None or not isinstance(fixed, str):
            raise TypeError("lookup con dos instantes lleva source_time=, target_time= y fixed= (los tres, y sin at=)")
        return self._answer(source, target, _instant("source_time", source_time), _instant("target_time", target_time),
                            fixed)

    def _answer(self, source: str, target: str, at, target_at=None, fixed: str | None = None) -> FrameResult:
        if self._closed:
            raise RuntimeError("estos Frames ya se cerraron")
        if fixed is None:
            return self._buffer.lookup(source, target, at, self._now())
        return self._buffer.lookup_two(source, at, target, target_at, fixed, self._now())

    @staticmethod
    def _now() -> int | None:
        """La hora de Agmen, o None si todavía no se sabe (simulación sin ningún /clock)."""
        return clock.now_ns() or None

    # --- esperar ---
    def on(self, msg_type, topic: str, fn=None, *, target: str, group: Group | None = None, max_wait: float = 0.2,
           queue: int = 8):
        """Llama a `fn(sample, r)` con cada `msg_type` de `topic` cuando ya se puede llevar a `target`, en el orden en que
        llegaron. Sirve como decorador o directo, y antes de node.spin(), como node.on().

        El instante es el `timestamp` del mensaje si lo trae, o su t_data; el marco, su `frame_id`, o el `frame` de su
        [[topic]]. Guarda hasta `queue` mensajes, cada uno hasta `max_wait` segundos (del reloj de Agmen: en pausa no
        corren). Lo que no se pudo entregar se tira, se cuenta con su motivo y se dice una vez por motivo."""
        if self._closed:
            raise RuntimeError("estos Frames ya se cerraron")
        if not isinstance(target, str) or not target:
            raise TypeError(f"frames.on: target es el nombre de un marco; llegó {target!r}")
        if not (isinstance(max_wait, (int, float)) and 0 <= max_wait < math.inf):
            raise ValueError(f"frames.on: max_wait son segundos, 0 o más; llegó {max_wait!r}")
        if operator.index(queue) < 1:
            raise ValueError(f"frames.on: queue es cuántos mensajes se guardan, 1 o más; llegó {queue!r}")

        def add(f):
            o = _On(msg_type, topic, target, (group or Group()).name, round(max_wait * SEC), operator.index(queue), f)
            self._node.on(msg_type, topic, lambda s: self._receive(o, s), queue=o.queue, group=group)
            self._add_waker(group)
            self._ons.append(o)
            self._listen_early(o)
            return f

        return add if fn is None else add(fn)

    def _add_waker(self, group: Group | None) -> None:
        name = (group or Group()).name
        if name in self._wakers:
            return
        for _ in range(50):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:      # un puerto libre
                s.bind(("127.0.0.1", 0))
                where = f"127.0.0.1:{s.getsockname()[1]}"
            try:
                self._node.on(_Wake, where, lambda _: self._pump_group(name), group=group)
            except OSError as e:                                             # otro programa lo tomó en medio
                problem = e
                continue
            self._wakers[name] = _Waker(Publisher(_Wake, where))
            return
        raise OSError(f"frames.on: no encontré un puerto libre en 127.0.0.1 ({problem})")

    # Lo que sigue, hasta _drop, corre en el grupo del usuario.
    def _receive(self, o: _On, s: Sample) -> None:
        o.received += 1
        at = s.envelope.t_data
        stamp = s.message.timestamp if o.stamped else 0
        if stamp:
            if abs(stamp - at) > STAMP_NS:
                self._say_once((o.topic, "timestamp"), f"⚠ {o.topic}: su timestamp y su t_data difieren "
                                                       f"{abs(stamp - at) / 1e6:.1f} ms. Uso timestamp, que es el del dato. "
                                                       f"Al publicar, usa t_data = timestamp")
            at = stamp
        o.pending.append(_Held(s, at, clock.mono_ns() + o.max_wait))
        self._pump(o)
        if len(o.pending) > o.queue:
            held = o.pending.popleft()
            self._drop(o, held.reason, f"se juntaron más de {o.queue} mensajes esperando (queue)")

    def _pump_group(self, name: str) -> None:
        self._wakers[name].sent = 0.0
        for o in self._ons:
            if o.group == name:
                self._pump(o)

    def _pump(self, o: _On) -> None:
        """Entrega, en orden, lo que ya se puede; tira lo que ya no. El primero que todavía puede esperar detiene a los
        demás: llegaron después, así que a ninguno se le acaba antes el tiempo."""
        while o.pending:
            held = o.pending[0]
            try:
                r = self._answer(self._source(o, held), o.target, held.at)
            except FrameError as e:
                r = FrameResult(reason=e.reason, text=e.text)
            if not r and r.reason in WAITING and clock.mono_ns() < held.deadline:
                held.reason = r.reason
                self._poke()
                return
            o.pending.popleft()
            if r:
                o.delivered += 1
                o.fn(held.sample, r)
            else:
                text = without_wait(r.text)
                self._drop(o, r.reason, text + (f". Esperé {o.max_wait / SEC:g} s (max_wait)" if r.reason in WAITING else ""))

    def _source(self, o: _On, held: _Held) -> str:
        """En qué marco está medido el mensaje. FrameError si no se sabe, o si es de otro reloj."""
        env = held.sample.envelope
        if env.clock != clock.domain():
            from .frames_buffer import CLOCK_NAMES

            raise FrameError(OTHER_CLOCK, f"{o.topic} llega con reloj {CLOCK_NAMES.get(env.clock, '?')} y este nodo usa el "
                                          f"{CLOCK_NAMES[clock.domain()]}")
        if not self._buffer.has_tree:
            raise self._buffer.no_tree()
        declared, own = self._buffer.frame_of(o.topic), getattr(held.sample.message, "frame_id", None)
        if isinstance(own, str) and own:
            if declared and own != declared:
                self._say_once((o.topic, "frame_id"), f"⚠ {o.topic}: el mensaje dice frame_id = '{own}' y robot.toml dice "
                                                      f"frame = '{declared}'. Uso el del mensaje: corrige uno de los dos")
            return own
        if declared:
            return declared
        raise FrameError(UNKNOWN_FRAME, f"/frames no dice en qué marco están medidos los datos de {o.topic}: ponle frame = "
                                        f"\"…\" a su [[topic]] en robot.toml")

    def _drop(self, o: _On, reason: str, text: str) -> None:
        o.dropped[reason] += 1
        first = ". Al arrancar es normal perder los primeros" if reason == TOO_OLD and not o.delivered else ""
        self._say_once((o.topic, o.target, reason),
                       f"⚠ @frames.on('{o.topic}', target='{o.target}') tiró un mensaje. {reason}: {text.rstrip('. ')}{first}. "
                       f"Los que sigan se cuentan sin repetirlo (frames.subscriptions())")

    # --- cuentas ---
    def subscriptions(self) -> list[OnStats]:
        """Las cuentas de cada @frames.on."""
        return [OnStats(o.topic, o.type.NAME, o.target, o.group, o.received, o.delivered, len(o.pending), dict(o.dropped))
                for o in self._ons]

    def topics(self) -> list[TopicStats]:
        """Los topics que se escuchan por los marcos, con sus cuentas."""
        return [TopicStats(f.topic, [t.frame.name for t in f.tracks], f.received, f.used, dict(f.discarded))
                for f in self._buffer.feeds()]

    # --- cerrar ---
    def close(self) -> None:
        """Deja de escuchar y termina su hilo. Lo llama node.close()."""
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self._poke()
        if self._thread is not threading.current_thread():
            self._thread.join(3.0)
        for w in self._wakers.values():
            w.publisher.close()
        self._bell.close()
        self._bell_in.close()

    def __enter__(self) -> "Frames":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # --- el hilo que recibe ---
    def _poke(self) -> None:
        """Despierta al hilo de Frames. No espera nunca."""
        try:
            self._bell.send(b"\0")
        except OSError:                                        # ya hay avisos sin leer (basta con uno), o se está cerrando
            pass

    def _run(self) -> None:
        started = time.monotonic()
        housekeeping = 0.0
        ready: set = set()
        try:
            while not self._stop.is_set():
                try:
                    self._buffer.clock = clock.domain()
                    now = time.monotonic()
                    everything = now >= housekeeping           # por turnos: cada receptor también tiene que latir
                    if everything:
                        housekeeping = now + IDLE_S
                    if everything or not ready.isdisjoint(self._tree.rx.filenos()):
                        self._read_tree()
                    more = self._read_topics(ready, everything)
                    if everything or more is None:
                        self._notes(now - started)
                    self._serve()
                    ready = self._wait(0.0 if more else self._patience())
                except (wire.WireError, hp.ProtocolError, OSError, ValueError) as e:
                    if self._stop.is_set():
                        return
                    self._say_once(("hilo", str(e)), f"⚠ marcos: {e}. Lo sigo intentando")
                    self._stop.wait(IDLE_S)
                    ready = set()
        except BaseException as e:  # noqa: BLE001 — un hilo que muere callado deja al nodo sin marcos y sin aviso
            self._buffer.tree_note = f"el hilo que recibe los marcos terminó con un error: {e!r}"
            self._say_once("hilo", f"⚠ marcos: el hilo que los recibe terminó con un error: {e!r}")
            raise
        finally:
            self._tree.close()
            for sub in self._subs.values():
                if sub is not None:
                    sub.close()

    def _wait(self, timeout: float) -> set:
        fds = [self._bell_in, *self._tree.rx.filenos()]
        for sub in self._subs.values():
            if sub is not None:
                fds += sub.filenos()
        ready, _, _ = select.select(fds, [], [], timeout)
        if self._bell_in in ready:
            try:
                self._bell_in.recv(4096)
            except BlockingIOError:
                pass
        return set(ready)

    def _read_tree(self) -> None:
        if self._tree.poll():
            self._use_tree(self._tree.tree)

    def _use_tree(self, received) -> None:
        """Un /frames que llegó."""
        if not _set_tree(self._buffer, received, self._say_once):
            return
        for o in list(self._ons):
            self._listen_early(o)

    def _listen_early(self, o: _On) -> None:
        """Que el camino de un @frames.on se escuche desde que hay árbol, y no desde su primer mensaje."""
        source = self._buffer.frame_of(o.topic)
        if source:
            self._buffer.lookup(source, o.target, LATEST)

    # BLOQUE 5, /tf (FrameTransforms): los marcos con nombre en el mensaje se escuchan solo si una consulta nombra un marco
    # que no está en /frames (hoy, UNKNOWN_FRAME). Entran por Buffer: un marco TOPIC suelto por nombre, con su propio
    # historial, que cuelga de uno declarado y caduca a los 10 s. Nada de lo de abajo cambia.
    def _read_topics(self, ready: set, everything: bool) -> bool | None:
        """Lee lo que llegó. True si quedó más; None si cambió lo que se escucha."""
        wanted = self._buffer.topics()
        changed = set(wanted) != set(self._subs)
        if changed:
            for topic in [t for t in self._subs if t not in wanted]:
                sub = self._subs.pop(topic)
                if sub is not None:
                    sub.close()
            for topic in [t for t in wanted if t not in self._subs]:
                self._subs[topic] = self._listen(topic)
                self._since[topic] = time.monotonic()
        more = False
        for topic, sub in self._subs.items():
            feed = self._buffer.feed(topic)
            if sub is None or feed is None or not (everything or not ready.isdisjoint(sub.filenos())):
                continue
            for n in range(BURST + 1):
                if n == BURST:
                    more = True
                    break
                try:
                    got = sub.receive_raw(0)
                except wire.WireError as e:                    # el hub lo rechazó, o un paquete mal hecho
                    self._trouble(topic, str(e))
                    break
                if got is None:
                    break
                _take(self._buffer, feed, got[0], self._names)
        return None if changed else more

    def _listen(self, topic: str) -> RawSubscriber | None:
        """El topic lo dijo un /frames que pudo mandar cualquiera: solo un nombre de topic, nunca una dirección ni '*'."""
        try:
            hp.check_topic(topic)
            return RawSubscriber(topic)
        except (hp.ProtocolError, wire.WireError, ValueError, OSError) as e:
            self._trouble(topic, str(e))
            return None

    def _trouble(self, topic: str, problem: str) -> None:
        feed = self._buffer.feed(topic)
        if feed is not None:
            feed.note, feed.detail = "error", problem
        self._say_once((topic, problem), f"⚠ no puedo escuchar {topic}, de donde sale {feed.moves if feed else '?'}: "
                                         f"{problem}")

    def _notes(self, age: float) -> None:
        """Pasado un rato sin nada, "acabo de empezar" pasa a "nadie publica"."""
        now = time.monotonic()
        if age > SILENT_S and self._buffer.tree_note == "new":
            self._buffer.tree_note = "nobody"
        for feed in self._buffer.feeds():
            if feed.note == "new" and now - self._since.get(feed.topic, now) > SILENT_S:
                feed.note = "nobody"

    # --- los mensajes guardados, vistos desde el hilo que recibe ---
    def _patience(self) -> float:
        """Cuánto esperar: hasta que al más viejo de los guardados se le acabe el tiempo, o IDLE_S."""
        wait = IDLE_S
        for o in list(self._ons):
            try:
                left = clock.wall_until(o.pending[0].deadline)
            except IndexError:
                continue
            if left is None:
                left = PAUSED_S if clock.state().paused else STEPPED_S
            waker = self._wakers.get(o.group)
            if waker is not None and waker.sent:               # ya se le avisó y su grupo está ocupado
                left = max(left, WAKE_AGAIN_S)
            wait = min(wait, max(left, 0.001))
        return wait

    def _serve(self) -> None:
        """Despierta a los grupos que ya pueden entregar (o tirar) algo."""
        now = time.monotonic()
        for name in {o.group for o in list(self._ons) if self._due(o)}:
            waker = self._wakers.get(name)
            if waker is not None and now - waker.sent > WAKE_AGAIN_S:
                waker.sent = now
                waker.publisher.publish(_Wake())

    def _due(self, o: _On) -> bool:
        try:
            held = o.pending[0]
        except IndexError:
            return False
        if clock.mono_ns() >= held.deadline:
            return True
        try:
            self._buffer.check(self._source(o, held), o.target, held.at)
        except FrameError as e:
            return e.reason not in WAITING
        return True


# --- Con una grabación ------------------------------------------------------------------------------------------

class _RecordedFrames(Frames):
    """Frames.from_recording(rec). Todo pasa en quien consulta: no hay hilo."""

    def __init__(self, rec) -> None:
        self._setup("agmen")
        self._rec = rec
        self._names = {}
        self._ons = []
        self._reading = threading.RLock()                      # consultar desde varios hilos: uno lee y los demás esperan
        self._buffer = Buffer(keep=None, say=self._say_once, on_topics=self._load, recorded=True)
        self._loaded: set[str] = set()
        self._load_tree()

    def on(self, *_args, **_kwargs):
        raise RuntimeError("Frames.from_recording no espera mensajes: recorre rec.messages(topic) y usa lookup(at=...)")

    def close(self) -> None:
        self._closed = True

    @staticmethod
    def _now() -> int | None:
        return None

    def _answer(self, *args) -> FrameResult:
        with self._reading:
            return super()._answer(*args)

    def _load_tree(self) -> None:
        from .frames_cmd import SOURCE_GONE_S

        tree, version, versions, problem = None, None, set(), ""
        source, heard, last = None, 0, b""
        for m in self._messages(TREE_TOPIC):
            try:
                env, payload = wire.parse(m.data)
                if env.encoding == wire.ENC_SCHEMA:
                    continue
                if env.schema_id != msgs.FrameTree.SCHEMA_ID:
                    problem = "no es el FrameTree de esta versión de Agmen"
                    continue
                if source not in (None, env.source_id) and m.log_time - heard < SOURCE_GONE_S * SEC:
                    continue                                   # otro que publica a la vez: vale el primero (§5.2)
                source, heard = env.source_id, m.log_time
                payload = bytes(payload)
                if payload == last:
                    continue
                tree, last = msgs.FrameTree.decode_payload(payload), payload
            except (wire.WireError, schema.SchemaError, ValueError) as e:
                problem = f"no se puede leer ({e})"
                continue
            self._buffer.clock, version = env.clock, tree.version
            versions.add(version)
        if tree is None:
            self._buffer.tree_note = (f"el /frames de la grabación {problem}" if problem else
                                      f"la grabación no trae /frames. Grábalo también: {PUBLISH_TREE}, y no lo dejes fuera "
                                      f"al grabar")
            return
        if len(versions) > 1:
            self._say_once("árboles", f"⚠ la grabación trae {len(versions)} árboles distintos en /frames: uso el último para "
                                      f"todas las consultas")
        if not _set_tree(self._buffer, tree, self._say_once):
            self._buffer.tree_note = "el /frames de la grabación no sirve"

    def _messages(self, topic: str):
        return self._rec._r.messages([topic]) if topic in self._rec.topics else ()

    def _load(self) -> None:
        for feed in self._buffer.feeds():
            if feed.topic in self._loaded:
                continue
            self._loaded.add(feed.topic)
            feed.note = "silent" if feed.topic in self._rec.topics else "missing"
            self._names.update({c.SCHEMA_ID: c.NAME for c in self._rec.topics.values()})
            for m in self._messages(feed.topic):
                _take(self._buffer, feed, m.data, self._names)


# --- Al salir, y después de un fork -----------------------------------------------------------------------------

@atexit.register
def _close_all() -> None:
    for f in list(_alive):
        f.close()


def _after_fork() -> None:
    """En el hijo de un fork: su hilo y sus sockets son del padre. Usarlos da un error claro (como un Node heredado)."""
    for f in list(_alive):
        _heredar(f, "Frames")
    _alive.clear()


if hasattr(os, "register_at_fork"):
    os.register_at_fork(after_in_child=_after_fork)
