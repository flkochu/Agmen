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
- Un topic, un dueño: vale el primero que lo publica mientras siga hablando. Nunca se interpola entre dos publicadores, ni
  sobre un hueco de más de 1 s (o de hold_ms, si es mayor): eso contesta NO_DATA.
- Si la hora de un topic retrocede (su nodo, o la simulación, volvió a empezar), lo que los demás mandaron antes no se junta
  con lo nuevo: NO_DATA hasta que manden otra vez. Un marco que se publica una sola vez va fijo en robot.toml, o se repite.
- Un marco que no está en /frames se busca en /tf (FrameTransforms), que se escucha desde la primera vez que pides uno así y
  ya no se deja. Tiene que colgar, directo o por otros de /tf, de uno de /frames, y se olvida a los 10 s de no llegar. No le
  pongas el nombre de uno de /frames: ese es el que vale (RFC 0013 §5.5).
- r.apply() es para puntos; r.apply_vector() para velocidades y normales; r.apply_pose() para una Pose.
- Si un topic del camino viene de una computadora con otra hora (más de 10 ms), r.clock_warning lo dice, y sale un aviso. No se
  corrige: r puede ser la pose de otro instante.
- Lo que se tira se cuenta (frames.subscriptions(), frames.topics()) y se dice una vez por motivo.
- Se cierra con el nodo (node.close()), o con frames.close().

No pide NumPy: solo r.apply() lo usa, si le das un arreglo suyo.
"""

from __future__ import annotations

import atexit
import contextlib
import functools
import math
import operator
import os
import select
import socket
import sys
import threading
import time
import weakref
from collections import Counter
from dataclasses import dataclass, field

from . import _mcap, _tcp, clock, msgs, relojes, schema, wire
from . import hubproto as hp
from .frames_buffer import (FOREVER_NS, LATEST, OTHER_CLOCK, PUBLISH_TREE, RESTART_NS, SEC, SETTLE_NS, TOO_OLD, TREE_SILENCE_NS,
                            TF_TOPIC, THIS_HOST, UNKNOWN_FRAME, Buffer, Feed, FrameResult, Held, Notices, Owner, Segment,
                            Waiting, seconds, split_restarts, waits, without_wait)
from .frames_math import FrameError
from .frames_tree import TF_BYTES_MAX, BadTree, checked_tree, tree_diff, tree_version
from .node import Group
from .pubsub import Publisher, RawSubscriber, Sample, _addr, _heredar, _hub_from, hub_address

__all__ = ["LATEST", "FrameError", "FrameResult", "Frames", "OnStats", "TopicStats"]

TREE_TOPIC = "/frames"
SILENT_S = 1.5                    # sin nada de un topic (o de /frames) más que esto: se dice que nadie lo publica
IDLE_S = 0.1                      # cada cuánto se revisa todo aunque no llegue nada
PAUSED_S = 0.02                   # con mensajes guardados y el reloj en pausa, cada cuánto se vuelve a mirar
STEPPED_S = 0.002                 # lo mismo, con un simulador que avanza paso a paso
WAKE_AGAIN_S = 0.05               # si un aviso al grupo se perdió, se repite
FAR_NS = 3600 * SEC               # de aquí en adelante da lo mismo cuánto falte
BURST = 256                       # paquetes de un topic que se leen por vuelta
STAMP_NS = 1_000_000              # timestamp y t_data difieren más que esto: se avisa (§3.2)


@dataclass
class _Wake(wire.Message):
    """Lo que manda el hilo de Frames a un grupo del nodo: "ya se puede entregar algo". Sale por 127.0.0.1 a un socket de
    ese grupo, porque Node no tiene otra forma de correr algo en uno de sus grupos desde fuera (y no cambia, D12)."""

    SCHEMA = "AgmenInterno{u8 nada}"                           # así sale en las cuentas del nodo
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
    dropped: dict[str, int] = field(default_factory=dict)      # motivo (o QUEUE_FULL) → cuántos se tiraron
    warnings: dict[str, int] = field(default_factory=dict)     # FRAME_ID, TIMESTAMP → cuántos no coinciden con lo declarado


@dataclass
class TopicStats:
    """Las cuentas de un topic que mueve marcos."""
    topic: str
    frames: list[str]
    received: int = 0
    used: int = 0
    discarded: dict[str, int] = field(default_factory=dict)    # OTHER_SOURCE, OUT_OF_ORDER, BAD_SAMPLE… → cuántos


class _On:
    """Un @frames.on. `waiting` solo la cambia el grupo del usuario; el hilo de Frames la mira."""

    def __init__(self, msg_type, topic: str, target: str, group: str, waiting: Waiting, fn) -> None:
        self.type, self.topic, self.target, self.group = msg_type, topic, target, group
        self.waiting, self.fn = waiting, fn
        self.received = self.delivered = 0
        self.dropped: Counter = Counter()
        self.warnings: Counter = Counter()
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


def _take(buffer: Buffer, feed: Feed, data, names: dict[int, str], now: int, real: int | None = None, host: str = "",
          wall: int | None = None) -> None:
    """Un paquete de un topic que mueve marcos → el historial. `names`: schema_id → el nombre del tipo, de los
    anuncios. `now`, `real`, `host` y `wall`: cuándo y de dónde llegó, como en Buffer.add."""
    try:
        env, payload = wire.parse(data)
        if env.encoding == wire.ENC_SCHEMA:
            names[env.schema_id] = schema.Layout(wire.read_announcement(env, payload)[1]).name
            if feed.note in ("new", "nobody") and feed.topic != TF_TOPIC:      # (en /tf dice si ya se esperó lo suficiente)
                feed.note = "silent"
            return
        if feed.topic == TF_TOPIC:
            kind = msgs.FrameTransforms if env.schema_id == msgs.FrameTransforms.SCHEMA_ID else None
        elif feed.count:
            state = msgs.JointState[feed.count]
            kind = state if env.schema_id == state.SCHEMA_ID else None
        else:
            kind = _POSES.get(env.schema_id)
        if kind is None:
            from .frames_cmd import _shown

            name = _shown(names.get(env.schema_id, "")) or f"un tipo que no conozco ({env.schema_id:016x})"
            buffer.wrong_type(feed.topic, name + (" con otra forma" if name in feed.needs else ""), env.source_id, now,
                              real)
            return
        if kind is msgs.FrameTransforms:
            if len(payload) > TF_BYTES_MAX:
                raise wire.WireError(f"mide {len(payload)} bytes y el máximo es {TF_BYTES_MAX}")
            message = kind.decode_payload(payload)
        else:
            size = kind.LAYOUT.size                # un paquete con varias filas: vale la última (todas, el mismo t_data)
            message = kind.decode_payload(payload if len(payload) <= size or len(payload) % size else payload[-size:])
    except (wire.WireError, schema.SchemaError, UnicodeDecodeError) as e:
        buffer.unreadable(feed.topic, str(e).splitlines()[0])
        return
    buffer.add(feed.topic, env.t_data, env.clock, env.source_id, message, now, real, host, wall)


def _frame_id(s: Sample) -> str:
    own = getattr(s.message, "frame_id", "")
    return own if isinstance(own, str) else ""


def _set_tree(buffer: Buffer, received, say) -> bool:
    """El único lugar por donde entra un árbol, en vivo o de una grabación: `received` es un FrameTree que pudo mandar
    cualquiera. False si no sirve: sigue valiendo el anterior."""
    try:
        checked = checked_tree(received)
    except BadTree as e:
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
        self._buffer = Buffer(say=self._say_once, on_topics=self._poke, tf=True)
        self._buffer.clock = clock.domain()
        self._ons: list[_On] = []
        self._wakers: dict[str, _Waker] = {}
        self._subs: dict[str, RawSubscriber | None] = {}       # topic → None si no se pudo
        self._since: dict[str, float] = {}                     # topic → desde cuándo se escucha (reloj de pared)
        self._names: dict[int, str] = {}
        self._hub: relojes.DelHub | None = None                # solo si llega algo de otra computadora
        self._ask_at = 0.0                                     # cuándo se le vuelve a preguntar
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
        self._quiet = False                                    # close() ya empezó: no se dice ningún aviso más
        self._told: dict = {}

    @classmethod
    def from_recording(cls, rec, segment: int | None = None) -> "Frames":
        """Las mismas consultas sobre un agmen.Recording, sin red ni nodo: con su /frames y con todo su historial (no solo
        10 s). Cada topic se lee entero la primera vez que se consulta. Sigue abierta: la cierras tú.

        `segment`: si en la grabación el tiempo vuelve a empezar (la simulación se reinició), un mismo instante pasa en
        varios tramos, y hay que decir cuál: 1 es el primero. Sin él es un ValueError que dice cuáles hay.

        Nunca contesta con una lectura a medias. Si la interrumpes (Ctrl+C), la consulta siguiente lee otra vez; si una parte
        está dañada, es un ValueError que dice hasta dónde se lee bien. Si a la grabación le falta el final, se avisa hasta
        dónde llega y se usa lo que hay."""
        try:
            return _RecordedFrames(rec, segment)
        except BaseException as e:
            _mcap._clear_own_frames(e.__traceback__)           # como rec.messages(): guardar el error no retiene el archivo
            raise

    def _say_once(self, key, text: str) -> None:
        """Dice un aviso, una vez por clave; ninguno desde que empieza close(). Nunca con un candado tomado: sys.stderr puede
        ser de tu programa, y consultar."""
        told, line = self._told, f"[{self._who}] {text}\n"
        written: list = []                                     # también es la marca de quién lo dice
        try:
            if self._quiet or key in told:
                return
            if len(told) >= 256:                               # claves que cambian sin fin no llenan la memoria
                told.clear()
            if told.setdefault(key, written) is written:
                written.extend(map(functools.partial(print, end="", file=sys.stderr, flush=True), [line]))
        except Exception as e:  # noqa: BLE001 — una consola que falla no deja al robot sin marcos
            with contextlib.suppress(Exception):
                print(f"{line[:-1]} (sys.stderr falló: {e!r})", file=sys.__stderr__, flush=True)
        except BaseException:                                  # Ctrl+C: si no alcanzó a salir, se dirá después
            if not written and told.get(key) is written:
                del told[key]
            raise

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
            return self._buffer.lookup(source, target, at, self._now(), time.monotonic_ns(), self._mono())
        return self._buffer.lookup_two(source, at, target, target_at, fixed, self._now(), time.monotonic_ns(), self._mono())

    @staticmethod
    def _now() -> int | None:
        """La hora de Agmen, o None si todavía no se sabe (simulación sin ningún /clock)."""
        return clock.now_ns() or None

    @staticmethod
    def _mono() -> int | None:
        """La hora con la que se cuenta cuándo llegó cada cosa."""
        return clock.mono_ns()

    # --- esperar ---
    def on(self, msg_type, topic: str, fn=None, *, target: str, group: Group | None = None, max_wait: float = 0.2,
           queue: int = 8):
        """Llama a `fn(sample, r)` con cada `msg_type` de `topic` cuando ya se puede llevar a `target`, en el orden en que
        llegaron. Sirve como decorador o directo, y antes de node.spin(), como node.on().

        El instante es el `timestamp` del mensaje si lo trae, o su t_data; el marco, su `frame_id`, o el `frame` de su
        [[topic]]. Guarda hasta `queue` mensajes, cada uno hasta `max_wait` segundos (del reloj de Agmen: en pausa no
        corren). Lo que no se pudo entregar se tira, se cuenta con su motivo (QUEUE_FULL, si no cupo) y se dice una
        vez por motivo. Lo que tira antes la cola del nodo, porque tu función va lenta, no llega aquí: sale en
        node.subscriptions()."""
        if self._closed:
            raise RuntimeError("estos Frames ya se cerraron")
        if not isinstance(target, str) or not target:
            raise TypeError(f"frames.on: target es el nombre de un marco; llegó {target!r}")
        if not (isinstance(max_wait, (int, float)) and 0 <= max_wait < math.inf):
            raise ValueError(f"frames.on: max_wait son segundos, 0 o más; llegó {max_wait!r}")
        if operator.index(queue) < 1:
            raise ValueError(f"frames.on: queue es cuántos mensajes se guardan, 1 o más; llegó {queue!r}")

        def add(f):
            waiting = Waiting(round(min(max_wait * SEC, FOREVER_NS)), operator.index(queue), lambda held: self._result(o, held))
            o = _On(msg_type, topic, target, (group or Group()).name, waiting, f)
            self._node.on(msg_type, topic, lambda s: self._receive(o, s), queue=waiting.queue, group=group)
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
            with _tcp.bind_libre(_tcp.propio(wire.udp_socket()), "127.0.0.1") as s:      # un puerto libre, y no el del hub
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
                o.warnings["TIMESTAMP"] += 1
                self._say_once((o.topic, "timestamp"), f"⚠ {o.topic}: su timestamp y su t_data difieren "
                                                       f"{abs(stamp - at) / 1e6:.1f} ms. Uso timestamp, que es el del dato. "
                                                       f"Al publicar, usa t_data = timestamp")
            at = stamp
        o.waiting.add(s, at, clock.mono_ns())
        self._pump(o)

    def _pump_group(self, name: str) -> None:
        self._wakers[name].sent = 0.0
        for o in self._ons:
            if o.group == name:
                self._pump(o)

    def _pump(self, o: _On) -> None:
        """Entrega, en orden, lo que ya se puede; tira lo que ya no."""
        for held, r in o.waiting.pump(clock.mono_ns):
            self._check_frame_id(o, held.item)
            if r:
                o.delivered += 1
                o.fn(held.item, r)
            else:
                self._drop(o, r)
        if o.waiting.pending:
            self._poke()

    def _result(self, o: _On, held: Held) -> FrameResult:
        try:
            return self._answer(self._source(o, held), o.target, held.at)
        except FrameError as e:
            return FrameResult._failed(e)

    def _source(self, o: _On, held: Held) -> str:
        """En qué marco está medido el mensaje. FrameError si no se sabe, o si es de otro reloj."""
        env = held.item.envelope
        if env.clock != clock.domain():
            from .frames_buffer import CLOCK_NAMES

            raise FrameError(OTHER_CLOCK, f"{o.topic} llega con reloj {CLOCK_NAMES.get(env.clock, '?')} y este nodo usa el "
                                          f"{CLOCK_NAMES[clock.domain()]}")
        if not self._buffer.has_tree:
            raise self._buffer.no_tree()
        frame = _frame_id(held.item) or self._buffer.frame_of(o.topic)
        if not frame:
            raise FrameError(UNKNOWN_FRAME, f"/frames no dice en qué marco están medidos los datos de {o.topic}: ponle "
                                            f"frame = \"…\" a su [[topic]] en robot.toml")
        return frame

    def _check_frame_id(self, o: _On, s: Sample) -> None:
        """Gana el frame_id del mensaje; si robot.toml dice otro, se cuenta y se avisa una vez."""
        own, declared = _frame_id(s), self._buffer.frame_of(o.topic)
        if own and declared and own != declared:
            from .frames_cmd import _shown

            o.warnings["FRAME_ID"] += 1
            self._say_once((o.topic, "frame_id"), f"⚠ {o.topic}: el mensaje dice frame_id = '{_shown(own)}' y robot.toml "
                                                  f"dice frame = '{declared}'. Uso el del mensaje: corrige uno de los dos. "
                                                  f"Se cuentan en frames.subscriptions()")

    def _drop(self, o: _On, r: FrameResult) -> None:
        o.dropped[r.reason] += 1
        text = without_wait(r.text).rstrip(". ")
        if waits(r):
            text += f". Esperé {o.waiting.max_wait / SEC:g} s (max_wait)"
        if r.reason == TOO_OLD and not o.delivered:
            text += ". Al arrancar es normal perder los primeros"
        self._say_once((o.topic, o.target, r.reason),
                       f"⚠ @frames.on('{o.topic}', target='{o.target}') tiró un mensaje. {r.reason}: {text}. Los que sigan "
                       f"se cuentan sin repetirlo (frames.subscriptions())")

    # --- cuentas ---
    def subscriptions(self) -> list[OnStats]:
        """Las cuentas de cada @frames.on."""
        return [OnStats(o.topic, o.type.NAME, o.target, o.group, o.received, o.delivered,
                        len(o.waiting.pending), dict(o.dropped), dict(o.warnings)) for o in self._ons]

    def topics(self) -> list[TopicStats]:
        """Los topics que se escuchan por los marcos, con sus cuentas."""
        return [TopicStats(f.topic, self._buffer.moved_by(f), f.received, f.used, dict(f.discarded))
                for f in self._buffer.feeds()]

    # --- cerrar ---
    def close(self) -> None:
        """Deja de escuchar y termina su hilo. Lo llama node.close(). Los avisos que faltaban ya no se dicen, y si la consola
        está atorada con uno, no la espera más de 3 s."""
        if self._closed:
            return
        self._quiet = True
        for o in self._ons:                                    # los que esperaban ya no se entregan
            for held in o.waiting.drain():
                o.dropped[self._result(o, held).reason or held.reason] += 1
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
                    if everything or self._hub in ready:
                        self._look_at_clocks(now)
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
            if self._hub is not None:
                self._hub.cerrar()
            for sub in self._subs.values():
                if sub is not None:
                    sub.close()

    def _wait(self, timeout: float) -> set:
        fds = [self._bell_in, *self._tree.rx.filenos()]
        for sub in self._subs.values():
            if sub is not None:
                fds += sub.filenos()
        if self._hub is not None:
            fds.append(self._hub)                              # su lista puede venir en muchas partes: se lee como llega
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
                except wire.WireError as e:                    # el hub lo rechazó (un paquete mal hecho lo cuenta _take)
                    self._trouble(topic, str(e))
                    break
                if got is None:
                    break
                _take(self._buffer, feed, got[0], self._names, clock.mono_ns(), time.monotonic_ns(), got[1].rpartition(":")[0],
                      wire.wall_ns())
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
        moves = "" if topic == TF_TOPIC else f", de donde sale {feed.moves if feed else '?'}"
        self._say_once((topic, problem), f"⚠ no puedo escuchar {topic}{moves}: {problem}")

    def _notes(self, age: float) -> None:
        """Pasado un rato sin nada, "acabo de empezar" pasa a "nadie publica". En /tf, un nombre que no ha llegado ya no se
        espera, aunque lleguen otros."""
        now = time.monotonic()
        if age > SILENT_S and self._buffer.tree_note == "new":
            self._buffer.tree_note = "nobody"
        for feed in self._buffer.feeds():
            if feed.note == "new" and now - self._since.get(feed.topic, now) > SILENT_S:
                feed.note = "nobody"

    def _look_at_clocks(self, now: float) -> None:
        """La diferencia de reloj con las computadoras de donde llegan marcos: la mide agmen run y la sabe el hub (RFC 0011
        §3.6). Si todo es de aquí, o el reloj no es el real, no se le pregunta."""
        if clock.domain() == wire.CLOCK_REAL and not self._buffer.hosts() <= {*THIS_HOST}:
            if self._hub is None:
                self._hub = relojes.DelHub(_hub_from(_addr(hub_address())))
            if now >= self._ask_at:
                self._ask_at = now + relojes.RELOJ_PREGUNTA_S
                self._hub.preguntar()
        if self._hub is not None:
            self._hub.leer(now)
        self._buffer.set_clocks(self._hub.relojes(now) if self._hub is not None else {}, time.monotonic_ns())

    # --- los mensajes guardados, vistos desde el hilo que recibe ---
    def _patience(self) -> float:
        """Cuánto esperar: hasta que al más viejo de los guardados se le acabe el tiempo, o IDLE_S."""
        wait = IDLE_S
        for o in list(self._ons):
            try:
                left = clock.wall_until(min(o.waiting.pending[0].deadline, clock.mono_ns() + FAR_NS))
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
            held = o.waiting.pending[0]
        except IndexError:
            return False
        if clock.mono_ns() >= held.deadline:
            return True
        try:
            self._buffer.check(self._source(o, held), o.target, held.at, mono=clock.mono_ns())
        except FrameError as e:
            return not waits(e)
        return True


# --- Con una grabación ------------------------------------------------------------------------------------------

class _RecordedFrames(Frames):
    """Frames.from_recording(rec). Todo pasa en quien consulta: no hay hilo."""

    def __init__(self, rec, segment: int | None) -> None:
        self._setup("agmen")
        self._rec = rec
        self._names = {}
        self._ons = []
        self._reading = threading.RLock()                      # consultar desde varios hilos: uno lee y los demás esperan
        self._notices = Notices(self._say_once)                # lo que se junta al leer: se dice al soltar _reading
        self._buffer = Buffer(keep=None, say=self._notices.add, on_topics=self._load, recorded=True, tf=True)
        self._loaded: set[str] = set()                         # los topics que ya se leyeron enteros
        self._halfway = False                                  # ¿se quedó a medias una consulta?
        self._segment, self._segments = None, []
        self._say_if_cut()
        trees, problem = self._read_trees()
        self._segment, self._which = self._pick(trees, segment)
        if self._segment is not None:                          # en su tramo manda quien habla ahí, aunque sea corto
            trees, problem = self._read_trees()
        self._use_tree_of(trees, problem)
        self._notices.send()

    def on(self, *_args, **_kwargs):
        raise RuntimeError("Frames.from_recording no espera mensajes: recorre rec.messages(topic) y usa lookup(at=...)")

    def close(self) -> None:
        self._quiet = self._closed = True

    @staticmethod
    def _now() -> int | None:
        return None

    _mono = _now

    def _answer(self, *args) -> FrameResult:
        try:
            with self._reading:
                self._finish()
                self._halfway = True
                try:
                    out = super()._answer(*args)
                except BaseException as e:
                    _mcap._clear_own_frames(e.__traceback__)
                    raise
                self._halfway = False
                return out
        finally:
            self._notices.send()

    def _finish(self) -> None:
        """Si la consulta anterior no terminó (Ctrl+C, un error al leer), lo que alcanzó a leer no cuenta."""
        if self._halfway:
            self._buffer.keep_only(self._loaded)
            self._halfway = False

    def topics(self) -> list[TopicStats]:
        with self._reading:
            self._finish()
            return super().topics()

    def _say_if_cut(self) -> None:
        """A la grabación le falta el final: se dice hasta dónde se pudo leer."""
        r = self._rec._r
        r._check_open()
        if r.complete or not (r.truncated or r._data_end == len(r._b)):        # con su índice, o sin él y hasta su final
            return
        why, at = "se cortó al grabar, o se sigue grabando", r._record_at(r._data_end)
        if at is not None and at[0] == _mcap.OP_CHUNK:
            try:
                for _ in r._chunk_records(r._chunk_info(r._data_end, *at[1:])):
                    pass
            except _mcap.McapError as e:
                why = str(e)
        if r.damaged and why.startswith("se cortó"):
            why = "tiene una parte dañada"
        until = self._until(r.chunks)
        self._say_once("cortada", f"⚠ no se puede leer {os.path.basename(self._rec.path)} completa ({why}). " +
                       (f"{until}, y contesto solo con eso" if until else "Hasta ahí no trae ningún mensaje"))

    def _until(self, chunks) -> str:
        """La hora de lo último que se lee bien en esos bloques ("" si nada)."""
        r = self._rec._r

        def last(packets) -> str:
            t = None
            with contextlib.suppress(_mcap.McapError):
                for data in packets:
                    with contextlib.suppress(wire.WireError):
                        env = wire.parse(data)[0]
                        t = t if env.encoding == wire.ENC_SCHEMA else env.t_data
            return "" if t is None else f"Se lee bien hasta t = {seconds(t)}"

        if r._loose:                                           # de otro programa, sin bloques
            _, start, end = r._record_at(r._loose[-1])
            return last([r._b[start + 22:end]])
        for info in sorted(chunks, key=lambda c: c.start, reverse=True):
            if found := last(rec[5] for rec in r._chunk_records(info) if rec[0] == _mcap.OP_MESSAGE):
                return found
        return ""

    def _in_order(self, topics):
        """(topic, cuándo se grabó, paquete) en el orden en que llegaron. No por log_time, como rec.messages(): si la
        simulación se reinició, esa hora también volvió a empezar, y saldrían los dos tramos revueltos."""
        r = self._rec._r
        wanted = {c.id: c.topic for c in r.channels.values() if c.topic in topics}
        if not wanted:
            return
        if r._loose:                                           # lo escribió otro programa, sin bloques
            for m in r.messages(list(topics)):
                yield m.channel.topic, m.log_time, m.data
            return
        r._check_open()
        for info in sorted(r.chunks, key=lambda c: c.start):
            if info.channels and info.channels.isdisjoint(wanted):
                continue
            if info.compression:
                _mcap._need(info.compression)                  # sin su paquete no se puede leer, y no está dañada
            try:
                for rec in r._chunk_records(info):
                    if rec[0] == _mcap.OP_MESSAGE and rec[1] in wanted:
                        yield wanted[rec[1]], rec[3], rec[5]
            except _mcap.McapError as e:
                until = self._until([c for c in r.chunks if c.start < info.start])
                raise r._damaged_chunk(info, e, f"{until or 'No se lee nada'}, y no contesto con una parte. ") from None

    def _read_trees(self) -> tuple[list, str]:
        """[(qué mensaje de /frames es, su árbol, su reloj)] del tramo, uno por cada cambio; y por qué no se pudo leer alguno."""
        trees, problem, owner, last, newest = [], "", Owner(), b"", 0
        start, end = self._range(TREE_TOPIC)
        rows = [(i, now, data) for i, (_, now, data) in enumerate(self._in_order({TREE_TOPIC})) if start <= i < end]
        ends = {}                                              # lo último de cada quien (Owner.heir)
        for i, now, data in rows:
            try:
                env = wire.parse(data)[0]
                if env.encoding != wire.ENC_SCHEMA and env.schema_id == msgs.FrameTree.SCHEMA_ID:
                    ends[env.source_id] = i, env.t_data, now
            except wire.WireError:
                pass
        for i, now, data in rows:
            try:
                env, payload = wire.parse(data)
                if env.encoding == wire.ENC_SCHEMA:
                    continue
                if env.schema_id != msgs.FrameTree.SCHEMA_ID:
                    problem = "no es el FrameTree de esta versión de Agmen"
                    continue
                back = env.t_data < newest - RESTART_NS
                gone = back and owner.source is not None and \
                    owner.heir(env.source_id, i, env.t_data, now, ends, TREE_SILENCE_NS)
                if owner.takes(env.source_id, now, back=back, silence=TREE_SILENCE_NS, gone=gone) is False:
                    continue                                   # otro que publica a la vez: vale el primero (§5.2)
                newest = env.t_data
                payload = bytes(payload)
                if payload != last or env.clock != trees[-1][2]:
                    trees.append((i, msgs.FrameTree.decode_payload(payload), env.clock))
                    last = payload
            except (wire.WireError, schema.SchemaError, ValueError) as e:
                problem = f"no se puede leer ({e})"
        return trees, problem

    def _pick(self, trees: list, segment: int | None) -> tuple[Segment | None, int]:
        """El tramo que se pidió (None si solo hay uno) y su número. ValueError si hay varios y no se dijo cuál."""
        if segment is not None and (isinstance(segment, bool) or not isinstance(segment, int)):
            raise TypeError(f"from_recording: segment es el número de un tramo, desde 1; llegó {segment!r}")
        topics = {TREE_TOPIC}
        for _, tree, _ in trees:                               # todos los topics que mueven algo, en cualquiera de los árboles
            topics.update(f.topic for f in tree.frames if f.topic)
            topics.update(g.state for g in tree.joints if g.state)
        found = (split_restarts(self._stamps(topics, trees[-1][2]), {TREE_TOPIC: TREE_SILENCE_NS}) if trees else
                 [Segment({})])
        self._segments = found
        name = os.path.basename(self._rec.path)
        if segment is None and len(found) > 1:
            shown = [f"{i}, de t = {seconds(x.first)} a t = {seconds(x.last)}" for i, x in enumerate(found[:8], 1)]
            raise ValueError(f"en {name} el tiempo vuelve a empezar y trae {len(found)} tramos: {'; '.join(shown)}"
                             f"{'; …' if len(found) > 8 else ''}. Di cuál quieres: Frames.from_recording(rec, segment=1)")
        if segment is not None and not 1 <= segment <= len(found):
            raise ValueError(f"segment = {segment}, y {name} trae " + (
                f"{len(found)} tramos: van de 1 a {len(found)}" if len(found) > 1 else "un solo tramo: 1"))
        return (found[(segment or 1) - 1] if len(found) > 1 else None), segment or 1

    def _stamps(self, topics, domain: int):
        for topic, now, data in self._in_order(topics):
            try:
                env, _ = wire.parse(data)
            except wire.WireError:
                yield topic, None, 0, now
                continue
            use = env.encoding != wire.ENC_SCHEMA and env.clock == domain
            yield topic, env.t_data if use else None, env.source_id, now

    def _range(self, topic: str) -> tuple[int, float]:
        if self._segment is None:
            return 0, math.inf
        first, last = self._segment.ranges.get(topic, (0, 0))
        return first, last

    def _use_tree_of(self, trees: list, problem: str) -> None:
        first, last = self._range(TREE_TOPIC)
        mine = {}                                              # version → (árbol, su reloj); el último en llegar, al final
        for k, (i, tree, domain) in enumerate(trees):
            until = trees[k + 1][0] if k + 1 < len(trees) else math.inf
            if i < last and until > first and last > first:    # el que valía al empezar el tramo, y los que siguen
                version = tree_version(tree)
                mine.pop(version, None)
                mine[version] = tree, domain
        if len(mine) > 1:
            (old, _), (new, _) = list(mine.values())[-2:]
            changes = tree_diff(old, new, "el anterior", "el último")
            self._say_once("árboles", f"⚠ la grabación trae {len(mine)} árboles distintos en /frames: uso el último para "
                                      f"todas las consultas. Cambió: {'; '.join(changes[:4])}"
                                      f"{f'; y {len(changes) - 4} cosas más' if len(changes) > 4 else ''}")
        if mine and problem:
            self._say_once("/frames", f"⚠ un /frames de la grabación {problem}: uso los demás")
        for tree, self._buffer.clock in reversed(mine.values()):
            if _set_tree(self._buffer, tree, self._say_once):
                return
            problem = "no sirve"
        what = "la grabación" if self._segment is None else f"el tramo {self._which} de la grabación"
        self._buffer.tree_note = (f"el /frames de la grabación {problem}" if problem else
                                  f"{what} no trae /frames. Grábalo también: {PUBLISH_TREE}, y no lo dejes fuera al grabar")

    def _tf_of_segment(self):
        """(cuándo se grabó, paquete) de lo que /tf trae en el tramo. No abre tramos ni los cierra: los marcan los topics de
        /frames. Es del que se va grabando; y a menos de SETTLE_NS de un cambio, del que su hora quede más cerca, porque no
        todos los topics vuelven a empezar a la vez."""
        parts, counts, which, last = self._segments, {}, 0, None         # last: por qué hora va el tramo
        for topic, now, data in self._in_order({TF_TOPIC, *(topic for x in parts for topic in x.ranges)}):
            try:
                env = wire.parse(data)[0]
                t = env.t_data if env.encoding != wire.ENC_SCHEMA and env.clock == self._buffer.clock else None
            except wire.WireError:
                t = None
            if topic != TF_TOPIC:
                i = counts[topic] = counts.get(topic, -1) + 1
                k = next((k for k, x in enumerate(parts) if topic in x.ranges and i in range(*x.ranges[topic])), 0)
                if k > which:
                    which, last = k, None
                if k == which and t is not None:
                    last = t if last is None else max(last, t)
                continue
            k = which
            if t is not None:
                here = parts[k].first if last is None else last
                if k + 1 < len(parts) and parts[k].last - here <= SETTLE_NS and abs(t - parts[k + 1].first) < abs(t - here):
                    k += 1
                elif k and here - parts[k].first <= SETTLE_NS and abs(t - parts[k - 1].last) < abs(t - here):
                    k -= 1
            if k == self._which - 1:
                yield now, data

    def _load(self) -> None:
        for feed in self._buffer.feeds():
            if feed.topic in self._loaded:
                continue
            feed.note = "silent" if feed.topic in self._rec.topics else "missing"
            self._names.update({c.SCHEMA_ID: c.NAME for c in self._rec.topics.values()})
            first, last = self._range(feed.topic)
            if feed.topic == TF_TOPIC and self._segment is not None:
                rows = self._tf_of_segment()
            else:
                rows = ((now, data) for i, (_, now, data) in enumerate(self._in_order({feed.topic})) if first <= i < last)
            for now, data in rows:
                _take(self._buffer, feed, data, self._names, now)
            self._loaded.add(feed.topic)                       # hasta el final: a medias no cuenta (_finish)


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
