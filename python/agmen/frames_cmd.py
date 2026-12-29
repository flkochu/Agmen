"""agmen frame … — los marcos de referencia desde la terminal (RFC 0013 §3.7 y §3.8).

    agmen frame list                       el árbol que se está publicando en /frames
    agmen frame list robot.toml            el árbol de un archivo, sin correr nada, con todos sus avisos y tablas
    agmen frame echo camara odom           dónde está la cámara vista desde odom, en vivo
    agmen frame publish robot.toml         publica /frames sin agmen run, hasta Ctrl+C

`echo ORIGEN DESTINO` da la transformación que lleva los puntos de ORIGEN a DESTINO: es la pose de ORIGEN vista desde
DESTINO. Usa lo último que llegó de cada topic (dice de cuándo es) y solo escucha los topics del camino.
"""

from __future__ import annotations

import errno
import math
import os
import select
import socket
import sys
import threading
import time

from . import clock, schema, wire
from . import hubproto as hp

TREE_WAIT_S = 3.0          # cuánto se espera un /frames (sale cada segundo)
TREE_PERIOD_S = 0.5        # un /frames que cambia sin parar: se revisa 2 veces por segundo, como mucho
DRAIN_S = 0.1              # cuánto se lee de una vez lo que haya llegado por /frames
SOURCES_MAX = 16           # de cuántos publicadores de /frames se guarda algo por revisar
NOTICES_MAX = 40           # avisos distintos sobre /frames, como mucho
CHANGE_SAY_S, CHANGE_SAY_MAX_S = 5.0, 60.0         # si el árbol sigue cambiando, echo lo resume cada tanto
PATH_SAY_S = 1.0           # y si cambia el camino que muestra, lo dice como mucho una vez en este tiempo
HUB_WAIT_S = 3.0           # cuánto se insiste con un hub que no contesta
NO_DATA_S = 1.5            # cuánto se espera el primer dato de un topic antes de decir que no llega
REPEAT_S = 1.0             # si no llega nada nuevo, echo repite la línea cada tanto, para que se vea crecer la edad
COUNT_WAIT_S = 10.0        # con --count: cuánto se espera sin que salga ni una pose
INDENT_MAX = 40            # niveles que se dibujan con sangría; los más hondos quedan en esa
_CLOCK_NAMES = {wire.CLOCK_REAL: "real", wire.CLOCK_SIM: "de simulación", wire.CLOCK_REPLAY: "de reproducción"}
_MODES = {wire.CLOCK_REAL: clock.REAL, wire.CLOCK_SIM: clock.SIM, wire.CLOCK_REPLAY: clock.REPLAY}


def _node(name: str) -> None:
    os.environ.setdefault("AGMEN_NODE", name)


def _shown(text: str) -> str:
    from .hub import _clean, _cut

    return _cut(_clean(text), 96)             # los nombres los pudo mandar cualquiera


class _Closed(Exception):
    """Quien leía la salida ya se fue: agmen frame echo … | head -1."""


def _print(text: str, file=None) -> None:
    file = file or sys.stdout
    if file is None:                          # agmen frame … >&-: no hay salida
        return
    try:
        print(text, file=file, flush=True)
    except OSError as e:
        if e.errno not in (errno.EPIPE, errno.EINVAL):      # EINVAL: lo mismo, en Windows
            raise
        raise _Closed from None


def _warn(text: str) -> None:
    if sys.stderr is not None:
        _print(text, sys.stderr)


def _mute() -> None:
    """Si nadie lee ya la salida, lo que quedó pendiente se tira: Python no se queja al cerrar."""
    for stream in (sys.stdout, sys.stderr):
        try:
            if stream is not None:
                stream.flush()
        except OSError:
            try:
                null = os.open(os.devnull, os.O_WRONLY)
                os.dup2(null, stream.fileno())
                os.close(null)
            except OSError:                  # (no es un archivo de verdad)
                pass


def _error(text: str) -> int:
    _warn(text)
    return 1


NO_TREE = "NO_TREE: nadie publica /frames: arranca con agmen run, o corre agmen frame publish robot.toml"


def _no_hub() -> str | None:
    """Sin hub no hay /frames: se dice enseguida, sin esperar. None si el hub contesta. Que no conteste no es que no haya:
    solo se dice que no hay si la computadora rechaza el mensaje, porque nadie escucha en ese puerto."""
    from .pubsub import hub_address

    address = hub_address()
    host, port = address.rsplit(":", 1)
    ping, end = hp.encode("ping"), time.monotonic() + HUB_WAIT_S
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as asks, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect((host, int(port)))         # solo un socket conectado se entera del rechazo
            while (left := end - time.monotonic()) > 0:
                probe.send(b"")                      # (vacío: el hub no lo contesta)
                asks.sendto(ping, (host, int(port)))   # el que oye: un hub con varias IP puede contestar desde otra
                for s in select.select([asks, probe], [], [], min(1.5, left))[0]:
                    s.recv(65536)
                    return None
        except ConnectionError:
            return f"{NO_TREE} (no hay un agmen hub en {address})"
        except OSError as e:
            return f"NO_TREE: no puedo hablar con el agmen hub de {address}: {e}"
    return f"NO_TREE: {_silent(address)}"


def _silent(address: str) -> str:
    return (f"el agmen hub de {address} no contesta en {HUB_WAIT_S:g} s: no sé si alguien publica /frames. Mira si sigue "
            f"corriendo, o si esa computadora está muy cargada")


# --- /frames ----------------------------------------------------------------------------------------------------

def _sources() -> list[dict] | None:
    """Quién publica /frames. None si el hub no contesta: no es lo mismo que nadie. Con la computadora cargada, el hub y
    los latidos se retrasan: se insiste, y a uno que no ha latido se le espera hasta que late o el hub lo da por ido."""
    from .frames_pub import ALIVE_S, publishers

    end = time.monotonic() + HUB_WAIT_S
    while True:
        left = end - time.monotonic()
        last = left <= 0
        try:
            known = publishers(timeout=max(0.1, left), alive=math.inf)
        except (ConnectionError, OSError, hp.ProtocolError):
            if last:
                return None
            time.sleep(0.1)                   # el error puede ser inmediato (en Windows, si nadie escucha ahí)
            continue
        alive = [e for e in known if float(e.get("age", 0)) <= ALIVE_S]
        if last or len(alive) == len(known):
            return alive
        time.sleep(0.1)


class TreeFeed:
    """Lo que llega por /frames, ya revisado (frames_tree.checked_tree): self.tree solo trae lo que sirve, y lo que quedó
    fuera se dice, cada cosa una vez. Se queda con el primero que lo publica: si otro manda un árbol distinto, lo dice
    una vez y no lo usa mientras el primero siga vivo. Un árbol que no se puede usar no cambia nada: sigue el anterior.

    /frames puede llegar más rápido de lo que se revisa: de cada publicador solo se revisa lo más nuevo, y no más de
    una vez cada TREE_PERIOD_S. self.changes cuenta los que llegaron, también los que no se revisaron, y self.quiet es el
    mayor rato que pasó sin cambios antes de uno de ellos: solo cuenta el tiempo en que se miró y no había nada (si este
    proceso se quedó parado, no se sabe). Quien lee los dos los vuelve a poner en cero."""

    def __init__(self, say) -> None:
        from .msgs import FrameTree
        from .pubsub import RawSubscriber

        self.type, self.say = FrameTree, say
        self.rx = RawSubscriber("/frames")
        self.tree = None
        self.version = 0
        self.clock = wire.CLOCK_REAL
        self.unusable = False                # ¿llegó algo que no sirve? (ya se dijo por qué)
        self.changes = 0                     # cuántas veces cambió lo que manda quien se usa
        self.quiet = 0.0                     # y cuánto estuvo quieto antes, en segundos
        self._changed_at = self._looked_at = 0.0       # cuándo llegó el último cambio; cuándo se miró y no había nada
        self._source, self._heard, self._payload, self._told = None, 0.0, None, set()
        self._new: dict = {}                 # publicador → (sobre, payload, de dónde): lo más nuevo, sin revisar
        self._next: dict = {}                # publicador → cuándo se le puede revisar otro

    def close(self) -> None:
        self.rx.close()

    def _say_once(self, key, text: str) -> None:
        if key in self._told or len(self._told) >= NOTICES_MAX:
            return
        self._told.add(key)
        self.say(text)
        if len(self._told) == NOTICES_MAX:
            self.say(f"⚠ van {NOTICES_MAX} avisos distintos sobre /frames: ya no digo más. Mira quién lo publica con "
                     f"agmen topic info /frames")

    def _alive(self) -> bool:
        from .hub import SOURCE_GONE_S

        return self._source is not None and time.monotonic() - self._heard < SOURCE_GONE_S

    def _drain(self, timeout: float) -> None:
        """Guarda lo más nuevo de cada publicador. Con plazo: puede llegar más rápido de lo que se lee."""
        end = time.monotonic() + timeout + DRAIN_S
        while (got := self.rx.receive_raw(timeout)) is not None:
            timeout = 0
            try:
                env, payload = wire.parse(got[0])
            except wire.WireError as e:
                self.unusable = True
                self._say_once(("malo", got[1]), f"⚠ no uso un /frames que llegó: {e}")
            else:
                if env.encoding != wire.ENC_SCHEMA:
                    self._keep(env, payload, got[1])
            if time.monotonic() >= end:
                return
        self._looked_at = time.monotonic()

    def _keep(self, env, payload, origin: str) -> None:
        source = env.source_id
        if source == self._source:
            self._heard = time.monotonic()
            before = self._new[source][1] if source in self._new else self._payload
            if payload == before:                            # el de siempre, una vez por segundo
                return
            self.changes += 1
            self.quiet = max(self.quiet, self._looked_at - self._changed_at)
            self._changed_at = self._heard
        if source not in self._new and len(self._new) >= SOURCES_MAX:
            del self._new[next(s for s in self._new if s != self._source)]
        self._new[source] = env, payload, origin

    def flips(self) -> bool:
        """¿Cambió varias veces, aunque la revisión haya encontrado el mismo árbol? (p. ej., dos que se alternan)"""
        return self.changes > 1 and self._source not in self._new

    def _due(self):
        """De quién toca revisar algo: primero quien se usa. None si no toca."""
        now = time.monotonic()
        first = [self._source] if self._source in self._new else []
        return next((s for s in (*first, *self._new) if self._next.get(s, 0.0) <= now), None)

    def poll(self, timeout: float = 0) -> bool:
        """Lee lo que haya y revisa un árbol, como mucho. True si hay uno nuevo en self.tree."""
        self._drain(0 if self._due() is not None else timeout)
        source = self._due()
        if source is None:
            return False
        env, payload, origin = self._new.pop(source)
        try:
            return self._check(env, payload, origin)
        finally:
            now = time.monotonic()
            self._next = {s: t for s, t in self._next.items() if t > now}
            self._next[source] = now + TREE_PERIOD_S

    def _check(self, env, payload, origin: str) -> bool:
        from .frames_tree import BadTree, checked_tree

        source = env.source_id
        other = source != self._source and self._alive()     # se usa el de quien llegó primero
        if other and ("otro", source) in self._told:
            return False
        if source == self._source:
            if payload == self._payload:                     # cambió y volvió al de antes
                return False
            self._payload = bytes(payload)
        try:
            if env.schema_id != self.type.SCHEMA_ID:
                raise BadTree("no es el FrameTree de esta versión de Agmen. ¿Hay nodos con otra versión?")
            tree, problems = checked_tree(payload)
        except BadTree as e:
            self.unusable = True
            self._say_once(("malo", origin), f"⚠ no uso un /frames que llegó: {e}")
            return False
        if other:
            if tree.version != self.version:
                self._say_once(("otro", source), "⚠ hay dos publicadores de /frames con árboles distintos: uso el primero "
                                                 "que llegó. Mira quiénes son con agmen topic info /frames y deja uno solo")
            return False
        if source != self._source:
            self._source, self._heard, self._payload = source, time.monotonic(), bytes(payload)
            self._changed_at = self._heard
        if self.tree is not None and tree.version == self.version:
            return False
        self.tree, self.version, self.clock = tree, tree.version, env.clock
        for problem in problems:
            self._say_once(("problema", problem), f"⚠ /frames: {problem}")
        return True

    def wait(self, stop: threading.Event | None = None) -> str | None:
        """Espera el primer árbol. None si llegó, o el motivo (NO_TREE) con su texto."""
        from .frames_pub import who
        from .pubsub import hub_address

        end = time.monotonic() + TREE_WAIT_S
        while time.monotonic() < end and not (stop is not None and stop.is_set()):
            if self.poll(0.1):
                return None
        if stop is not None and stop.is_set():
            return NO_TREE
        if self.unusable:
            return "NO_TREE: lo que llega por /frames no sirve (arriba dice por qué). Revisa a quien lo publica"
        others = _sources()
        if others is None:
            return f"NO_TREE: en {TREE_WAIT_S:g} s no llegó nada por /frames, y {_silent(hub_address())}"
        if others:
            return (f"NO_TREE: {who(others[0])} publica /frames, pero en {TREE_WAIT_S:g} s no llegó nada. Si es una "
                    f"reproducción en pausa, reanúdala")
        return NO_TREE


# --- list -------------------------------------------------------------------------------------------------------

def _numbers(values, digits: int = 3) -> str:
    return "(" + ", ".join(f"{round(v, digits) + 0.0:g}" for v in values) + ")"


def _what(tree, frame) -> tuple[str, str]:
    """La clase de un marco y de dónde sale su pose."""
    from . import frames_math as fm

    if frame.kind == fm.TOPIC:
        return "topic", _shown(frame.topic) + (f" · hold_ms {frame.hold_ms}" if frame.hold_ms else "")
    fixed = fm.rigid(frame.translation, frame.rotation)
    parts = []
    if any(fixed.translation):
        parts.append(f"xyz {_numbers(fixed.translation)} m")
    turn = fm.rpy_deg(fixed.rotation)
    if any(round(a, 3) for a in turn):
        parts.append(f"giro {_numbers(turn)}°")
    if frame.kind != fm.JOINT:
        return ("fijo", " · ".join(parts) or "en el mismo lugar que su padre") if frame.parent else ("raíz", "")
    a = frame.axis
    how = "se desliza sobre" if frame.joint_type == fm.PRISMATIC else "gira sobre"
    group, i = tree.joints.get(frame.joint, (None, 0))
    where = f"{_shown(group.state)}[{i}]" if group is not None and group.state else "⚠ nadie dice dónde está"
    return "articulación", " · ".join([f"{_shown(frame.joint)}, {how} {_numbers((a.x, a.y, a.z))}", where, *parts])


def draw(message) -> list[str]:
    """El árbol de un FrameTree ya revisado (frames_tree.checked_tree), dibujado."""
    from . import frames_math as fm
    from .topic import _table

    tree = fm.Tree(message)
    children: dict[str, list] = {}
    for f in tree.frames.values():
        children.setdefault(f.parent, []).append(f)
    rows = []
    stack = [(f, "", "") for f in reversed(children.get("", []))]
    while stack:
        f, prefix, branch = stack.pop()
        rows.append([prefix + branch + _shown(f.name), *_what(tree, f)])
        below = prefix + {"": "", "├─ ": "│  ", "└─ ": "   "}[branch] if len(prefix) < 3 * INDENT_MAX else prefix
        kids = children.get(f.name, [])
        stack.extend((k, below, "└─ " if i == len(kids) - 1 else "├─ ") for i, k in reversed(list(enumerate(kids))))
    out = _table(rows, ["marco", "clase", "de dónde sale su pose"]) if rows else ["(sin marcos)"]
    if message.joints:
        out += ["", *_table([[_shown(g.name), str(len(g.names)), _shown(g.state) or "—", _shown(g.command) or "—",
                              _shown(fm._some(g.names, 4))] for g in message.joints],
                            ["articulaciones", "cuántas", "estado", "comando", "nombres, en orden"])]
    if message.topics:
        out += ["", *_table([[_shown(t.topic), _shown(t.frame)] for t in message.topics],
                            ["topic", "sus datos están medidos en"])]
    return out


def _head(message, version: int, origin: str) -> str:
    from .frames_pub import _count

    return (f"# robot '{_shown(message.robot)}' · perfil {_shown(message.profile)} · {_count(message)} · "
            f"versión {version} · {origin}")


def _load(args, full: bool = False):
    """(config, árbol) de un robot.toml, o (None, código de salida). `full`: con los avisos que agmen run recorta."""
    from .frames_tree import BadTree, checked_tree, frame_tree
    from .run import ConfigError, error_in, load_config

    try:
        config = load_config(args.archivo, args.profile, need_nodes=False)
    except ConfigError as e:
        _warn(error_in(args.archivo, e))
        return None, 2
    warnings, detail = config.warnings, config.frame_detail
    if full and detail is not None:
        warnings = [w for w in warnings if w not in detail.short] + detail.full
    for warning in warnings:
        _warn(f"⚠ {warning}")
    tree = frame_tree(config)
    if tree is None:
        return None, _error(f"error: {args.archivo} no declara marcos ([[frame]]) ni articulaciones ([[joints]]) en el "
                            f"perfil '{config.profile}': no hay ningún árbol")
    try:
        checked_tree(tree)
    except BadTree as e:
        return None, _error(f"error: el árbol de {args.archivo} {e}. Con más, /frames no se publica: "
                            f"nadie podría preguntar por un marco, ni verlos en Foxglove. Quita los que nadie usa, de "
                            f"robot.toml o del modelo")
    return config, tree


def cmd_list(args) -> int:
    if args.archivo:
        config, tree = _load(args, full=True)
        if config is None:
            return tree
        head = _head(tree, tree.version, f"de {args.archivo}, no de /frames")
    else:
        if args.profile:
            _warn("error: --profile va con un archivo: agmen frame list robot.toml --profile sim")
            return 2
        from .frames_pub import who

        _node("agmen frame list")
        problem = _no_hub()
        if problem:
            return _error(problem)
        feed = TreeFeed(_warn)
        try:
            problem = feed.wait()
            if problem:
                return _error(problem)
            sources = _sources()
            if sources is not None and len(sources) > 1:              # ¿mandan lo mismo? Cada uno sale una vez por segundo
                end = time.monotonic() + 1.3
                while time.monotonic() < end:
                    feed.poll(0.1)
        finally:
            feed.close()
        tree = feed.tree
        whose = "no sé quién (el hub no contesta)" if sources is None else " y ".join(map(who, sources))
        head = _head(tree, feed.version, "/frames de " + (whose or "alguien que ya se fue"))
    lines = [head, *draw(tree)]
    if args.archivo and config.frame_detail is not None and config.frame_detail.tables:
        lines += ["", "Los [[frame]] exactos para lo que no cabe en \"un eje por marco\". "
                      f"Cópialos a {args.archivo}, y pon sus articulaciones en [[joints]]:", "", config.frame_detail.tables]
    _print("\n".join(lines))
    return 0


# --- echo -------------------------------------------------------------------------------------------------------

class FrameEcho:
    def __init__(self, source: str, target: str, max_hz: float, out=None, say=None) -> None:
        self.source, self.target = source, target
        self.period = 1.0 / max_hz if max_hz > 0 else 0.0
        self.out = out or _print
        self.say = say or _warn
        self.feed = TreeFeed(self.say)
        self.rx: dict = {}                    # topic → RawSubscriber: solo los del camino
        self.last: dict[str, tuple] = {}      # topic → (t_data, {marco: lo que lo mueve})
        self.since: dict[str, float] = {}     # topic → desde cuándo se escucha
        self.names: dict[int, str] = {}       # schema_id → el nombre del tipo, de los anuncios
        self.told: set = set()
        self.tree = self.path = None
        self.lines = 0
        self._titled = None                   # el camino que ya se dijo
        self._changed = False                 # ¿cambió el árbol y falta decirlo?
        self._said, self._calm = float("-inf"), CHANGE_SAY_S       # cuándo se dijo, y cuánto se espera para el siguiente

    def close(self) -> None:
        self.feed.close()
        for rx in self.rx.values():
            rx.close()

    def _once(self, key, text: str) -> None:
        if key not in self.told:
            self.told.add(key)
            self.say(text)

    def _use_tree(self) -> None:
        """Calcula el camino con el árbol nuevo y escucha solo sus topics. FrameError si no hay camino."""
        from .frames_math import FrameError, Tree
        from .pubsub import RawSubscriber

        before = {t: self._moves(t) for t in self.last}
        self.tree = Tree(self.feed.tree)
        self.path = self.tree.path(self.source, self.target)
        for topic in [t for t in self.rx if t not in self.path.topics]:
            self.rx.pop(topic).close()
        for topic, moves in before.items():  # con otro árbol, un mismo topic puede mover otro marco
            if topic not in self.path.topics or self._moves(topic) != moves:
                del self.last[topic]
                self.since[topic] = time.monotonic()
        for topic in self.path.topics:
            if topic not in self.rx:
                try:
                    self.rx[topic] = RawSubscriber(topic)
                except OSError as e:         # p. ej. un camino con más topics que sockets
                    raise FrameError("NO_DATA", f"no puedo escuchar {topic} (topics del camino: "
                                                f"{len(self.path.topics)}): {e}") from None
                self.since[topic] = time.monotonic()

    def _moved_by(self, topic: str) -> list:
        return [self.tree.frames[name] for name, t in self.path.sources if t == topic]

    def _moves(self, topic: str) -> list:
        """Qué mueve un topic: cada marco, con la articulación que lo mueve y su lugar en el grupo."""
        return [(f.name, f.kind, f.joint, self.tree.joints.get(f.joint, (None, 0))[1]) for f in self._moved_by(topic)]

    def _take(self, topic: str, data) -> bool:
        """Un paquete de un topic del camino. True si sirve."""
        from . import msgs
        from .frames_math import TOPIC, BadSample, pose_of

        frames = self._moved_by(topic)
        who = ", ".join(_shown(f.name) for f in frames)
        try:
            env, payload = wire.parse(data)
            if env.encoding == wire.ENC_SCHEMA:
                self.names[env.schema_id] = schema.Layout(wire.read_announcement(env, payload)[1]).name
                return False
            if env.clock != clock.domain():
                self._once((topic, "reloj", env.clock),
                           f"OTHER_CLOCK: {topic} llega con reloj {_CLOCK_NAMES.get(env.clock, '?')} y este nodo usa el "
                           f"{_CLOCK_NAMES[clock.domain()]}")
                return False
            types = {t.SCHEMA_ID: t for t in (msgs.Odometry, msgs.Pose, msgs.Transform)}
            need = "Odometry, Pose o Transform"
            if frames[0].kind != TOPIC:
                group = self.tree.joints[frames[0].joint][0]
                state = msgs.JointState[len(group.names)]
                types, need = {state.SCHEMA_ID: state}, f"JointState[{len(group.names)}]"
            kind = types.get(env.schema_id)
            if kind is None:
                name = _shown(self.names.get(env.schema_id, "")) or f"schema_id {env.schema_id:016x}"
                same = " (con otra forma)" if name in need else ""
                self._once((topic, "tipo", name), f"NO_DATA: {topic}, de donde sale {who}, trae {name}{same} y ahí va "
                                                  f"{need}")
                return False
            message = kind.from_dict(kind.LAYOUT.unpack_rows(payload)[-1])
            if frames[0].kind == TOPIC:
                pose = pose_of(message)
                moved = {f.name: pose for f in frames}
            else:
                moved = {f.name: float(message.position[self.tree.joints[f.joint][1]]) for f in frames}
                bad = next((f for f in frames if not math.isfinite(moved[f.name])), None)
                if bad is not None:
                    raise BadSample(f"la posición de '{_shown(bad.joint)}' es {moved[bad.name]}")
        except (wire.WireError, schema.SchemaError, BadSample, IndexError) as e:
            self._once((topic, "malo"), f"⚠ {topic} trae un dato que no sirve ({e}): no lo uso, ni los que vengan así")
            return False
        self.last[topic] = (env.t_data, moved)
        return True

    def _missing(self) -> None:
        """Dice, una vez, qué topic del camino no llega."""
        now = time.monotonic()
        late = [t for t in self.path.topics if t not in self.last and now - self.since[t] > NO_DATA_S
                and not any(isinstance(k, tuple) and k[0] == t for k in self.told)]
        if not late:
            return
        from . import hub as hubmod
        from .pubsub import hub_address

        try:
            pubs = {f["topic"] for op, f in hubmod.query(hub_address(), timeout=0.5, say=None)
                    if op == "ep" and f.get("kind") == "pub"}
        except (ConnectionError, OSError, hp.ProtocolError):
            pubs = None                       # no contestó: no es lo mismo que nadie
        for topic in late:
            who = ", ".join(_shown(f.name) for f in self._moved_by(topic))
            self._once((topic, "nada"), f"NO_DATA: no ha llegado nada de {topic}, de donde sale {who}, y el agmen hub no "
                       f"contesta quién lo publica" if pubs is None else
                       f"NO_DATA: hay quien publique {topic}, de donde sale {who}, pero no ha llegado nada"
                       if topic in pubs else f"NO_DATA: nadie publica {topic}, de donde sale {who}")

    def _gave_up(self, missing: list[str], count: int) -> str:
        why = [f"de {t} no ha llegado nada que sirva, y de ahí sale {', '.join(_shown(f.name) for f in self._moved_by(t))}"
               for t in missing[:3]] + ([f"y faltan {len(missing) - 3} topics más"] if len(missing) > 3 else [])
        return (f"NO_DATA: en {COUNT_WAIT_S:g} s no salió ninguna pose (llevo {self.lines} de {count}): "
                f"{'; '.join(why) or 'el camino no deja de cambiar'}. Sin --count, espero hasta Ctrl+C")

    def _age(self) -> str:
        if not self.last:
            return "todo el camino es fijo: no cambia"
        topic, (t, _) = min(self.last.items(), key=lambda kv: kv[1][0])
        if clock.mode() != clock.REAL and not clock.state().received:
            return f"edad ? ({topic}; no llega /clock)"
        age = (clock.now_ns() - t) / 1e9
        note = " ⚠ del futuro: los relojes de las computadoras no coinciden" if age < -0.1 else ""
        return f"edad {age if note else max(age, 0.0):.3f} s ({topic}){note}"

    def show(self) -> None:
        from .frames_math import rpy_deg

        moved: dict = {}
        for _, values in self.last.values():
            moved.update(values)
        t = self.path.resolve(moved)
        x, y, z = (round(v, 4) + 0.0 for v in t.translation)
        roll, pitch, yaw = (round(v, 2) + 0.0 for v in rpy_deg(t.rotation))
        self.out(f"xyz ({x:9.4f}, {y:9.4f}, {z:9.4f}) m · giro ({roll:7.2f}, {pitch:7.2f}, {yaw:7.2f})° · {self._age()}")
        self.lines += 1

    def run(self, stop: threading.Event, count: int = 0) -> int:
        from .frames_math import FrameError

        problem = self.feed.wait(stop)
        if stop.is_set():
            return 0
        if problem:
            return _error(problem)
        if "AGMEN_CLOCK" not in os.environ:   # el mismo reloj que el robot, sin que haya que decirlo
            mode = _MODES.get(self.feed.clock, clock.REAL)
            clock.configure(mode, stepped=mode != clock.REAL)
        try:
            self._use_tree()
            self._title()
            if not self.path.topics:
                self.show()
                return 0
            return self._loop(stop, count)
        except FrameError as e:
            return _error(str(e))

    def _path_changed(self) -> bool:
        """¿El camino ya no es el del último título? Mientras no se diga, sus poses no se muestran."""
        return self._titled != (self.path.names, self.path.topics)

    def _tree_changed(self) -> None:
        """Dice que cambió el árbol: enseguida si estaba quieto; si no para de cambiar, un resumen de vez en cuando. Si
        cambió el camino que se muestra, sin esperar tanto, y con el título nuevo."""
        now, n, moved = time.monotonic(), self.feed.changes, self._path_changed()
        ago = now - self._said
        if not (self._changed or self.feed.flips()) or ago < (PATH_SAY_S if moved else self._calm):
            return
        if n <= 1 or ago == math.inf or self.feed.quiet > 2 * self._calm:      # el primero, o llevaba un rato quieto
            self._calm = CHANGE_SAY_S
            self.say("# cambió el árbol de /frames")
        else:
            if ago >= self._calm:
                self._calm = min(2 * self._calm, CHANGE_SAY_MAX_S)
            self.say(f"# el árbol de /frames cambió {n} veces en {ago:.0f} s. Mira quién lo publica con agmen topic info "
                     f"/frames")
        self._changed, self.feed.changes, self.feed.quiet, self._said = False, 0, 0.0, now
        if moved:
            self._title()

    def _title(self) -> None:
        self._titled = self.path.names, self.path.topics
        self.say(f"# {_shown(self.source)} visto desde {_shown(self.target)} · {' → '.join(map(_shown, self.path.names))}"
                 + (f" · escucho {', '.join(map(_shown, self.path.topics))} · Ctrl+C para salir" if self.path.topics
                    else "") + "\n# giro: alabeo, cabeceo y guiñada (como rpy_deg)")

    def _loop(self, stop: threading.Event, count: int) -> int:
        fresh, shown = False, float("-inf")
        quiet = time.monotonic()                         # desde cuándo no sale una pose
        clock_by = time.monotonic() + NO_DATA_S          # hasta cuándo se espera el primer /clock
        while not stop.is_set():
            if self.feed.poll():
                self._use_tree()
                self._changed = True
                fresh = not self.path.topics
            self._tree_changed()
            for topic, rx in self.rx.items():
                while True:
                    try:
                        got = rx.receive_raw(0)
                    except wire.WireError as e:
                        self._once((topic, "error"), f"⚠ {topic}: {e}")
                        break
                    if got is None:
                        break
                    fresh = self._take(topic, got[0]) or fresh
            now = time.monotonic()
            missing = [t for t in self.path.topics if t not in self.last]
            no_clock = clock.mode() != clock.REAL and not clock.state().received and now < clock_by
            hold = no_clock or self._path_changed()          # primero el título, y después sus poses
            due = shown + (self.period if fresh else REPEAT_S)
            if missing:
                self._missing()
            elif now >= due and not hold:
                self.show()
                fresh, shown, quiet = False, now, now
                due = now + self.period
                if count and self.lines >= count:
                    return 0
            if count and now - quiet > COUNT_WAIT_S:
                return _error(self._gave_up(missing, count))
            if missing or not fresh:         # hasta que llegue algo que sirva: lo demás, cada 0.1 s
                fds = [f for rx in (self.feed.rx, *(self.rx[t] for t in missing or self.rx)) for f in rx.filenos()]
                try:
                    select.select(fds, [], [], 0.1)
                    continue
                except (OSError, ValueError):
                    due = now + 0.1
            stop.wait(0.02 if hold else min(0.1, max(0.0, due - now)))
        return 0


def cmd_echo(args) -> int:
    from .cli import _wait_for_ctrl_c

    _node("agmen frame echo")
    problem = _no_hub()
    if problem:
        return _error(problem)
    echo = FrameEcho(args.origen, args.destino, args.max_hz)
    stop, code = threading.Event(), [1]

    def work() -> None:
        try:
            code[0] = echo.run(stop, args.count)
        except _Closed:
            code[0] = 0
        finally:
            stop.set()

    worker = threading.Thread(target=work, name="agmen-frame-echo", daemon=True)
    worker.start()
    try:
        _wait_for_ctrl_c(stop)
    finally:
        stop.set()
        worker.join(2)
        busy = worker.is_alive()              # Ctrl+C mientras revisaba un árbol enorme: no es un error
        echo.close()
    return 0 if busy else code[0]


# --- publish ----------------------------------------------------------------------------------------------------

def cmd_publish(args) -> int:
    from .cli import _wait_for_ctrl_c
    from .frames_pub import FramesPublisher, _count, publishers, who
    from .hub import Hub, ping
    from .pubsub import hub_address

    _node("agmen frame publish")
    config, tree = _load(args)
    if config is None:
        return tree
    if "AGMEN_CLOCK" not in os.environ:
        clock.configure(config.clock.mode, stepped=config.clock.mode != clock.REAL)
    stop, hub_stop = threading.Event(), threading.Event()

    def say(text: str) -> None:              # también desde el hilo del hub y el del publicador
        try:
            _print(text)
        except _Closed:
            stop.set()

    if ping(hub_address()) is None:
        try:
            own_hub = Hub(hub_address(), log=lambda t: say(f"hub: {t}"),
                          frames={f.topic: f.name for f in config.frames if f.topic})
        except OSError as e:
            return _error(f"error: no hay un agmen hub y no pude abrir uno: {e}")
        threading.Thread(target=own_hub.serve, args=(hub_stop,), daemon=True).start()
        say(f"# agmen hub en {hub_address()} (dentro de este proceso: se cierra con él)")
    else:
        others = publishers()
        if others:
            return _error(f"error: {who(others[0])} ya publica /frames: solo uno a la vez. Ciérralo, o usa el que ya hay "
                          f"(agmen frame list)")
    say(f"# publico /frames: robot '{config.name}' · perfil {config.profile} · {_count(tree)} · versión {tree.version} · "
        f"Ctrl+C para salir")
    publisher = FramesPublisher(tree, say).start()
    try:
        _wait_for_ctrl_c(stop)
    finally:
        publisher.close()
        hub_stop.set()
    return 0


def add_parser(sub) -> None:
    from .topic import _guard

    def quiet(fn):                            # Ctrl+C antes de _wait_for_ctrl_c, o … | head -1: sin traceback
        def run(args) -> int:
            try:
                return _guard(fn)(args)
            except KeyboardInterrupt:
                return 130
            except _Closed:
                return 0
            finally:
                _mute()
        return run

    p = sub.add_parser("frame", help="marcos de referencia: list, echo, publish")
    fsub = p.add_subparsers(dest="frame_cmd", required=True, metavar="acción")
    q = fsub.add_parser("list", help="el árbol de marcos: el de /frames, o el de un robot.toml")
    q.add_argument("archivo", nargs="?", help="un robot.toml (sin él, lo que se publica en /frames)")
    q.add_argument("--profile", metavar="PERFIL", help="con un archivo: el árbol de este perfil")
    q.set_defaults(func=quiet(cmd_list))
    q = fsub.add_parser("echo", help="la pose de un marco vista desde otro, en vivo")
    q.add_argument("origen", help="el marco del que se pregunta, ej. camara")
    q.add_argument("destino", help="desde cuál se ve, ej. odom")
    q.add_argument("--max-hz", type=float, default=5.0, help="máximo a mostrar por segundo (0 = todos; default 5)")
    q.add_argument("--count", type=int, default=0, help="salir después de N líneas (o con error, si en 10 s no sale ninguna)")
    q.set_defaults(func=quiet(cmd_echo))
    q = fsub.add_parser("publish", help="publica /frames sin agmen run, hasta Ctrl+C")
    q.add_argument("archivo", nargs="?", default="robot.toml", help="archivo del robot (default: robot.toml)")
    q.add_argument("--profile", metavar="PERFIL", help="el árbol de este perfil (default: el de robot.toml, o real)")
    q.set_defaults(func=quiet(cmd_publish))
