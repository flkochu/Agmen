"""agmen.panel.foxglove_live — lo que el puente le manda en vivo a Foxglove (RFC 0002 §4.3 y RFC 0013 §3.10).

Los canales de cada topic, con el árbol de /frames, y el canal /tf con los marcos. El puente (bridge.py) atiende el
WebSocket y pasa aquí cada mensaje; las conversiones están en foxglove.py y las cuentas en foxglove_frames.py.

- **Sin Foxglove conectado no se calcula nada**: de /frames solo se guardan los bytes del último, y el hilo que lee
  el árbol y mueve las articulaciones existe solo mientras hay un Foxglove. Las cuentas de /tf, solo si además
  alguien está suscrito a /tf.
- **El hilo que recibe no hace las cuentas de las articulaciones**: guarda el último estado (llegue a 500 Hz o a
  1 kHz) y el hilo de aquí las hace como mucho 30 veces por segundo.
- **Un mensaje grande se convierte en ese hilo, sin el candado del puente** y solo si alguien lo pidió: una nube, una
  imagen, un mapa. Cada canal guarda hasta WAITING_BYTES sin convertir; si llegan más rápido, quedan los más nuevos.
- **Un árbol nuevo se aplica sin reconectar**: si un topic cambia de tipo, se retira su canal y se anuncia otro (es
  lo que pide el protocolo de Foxglove, que se vuelve a suscribir solo); si solo cambió un nombre, el canal sigue.
"""

from __future__ import annotations

import json
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from .. import schema, wire
from ..ws import MAX_DATA, WebSocket
from . import foxglove as fox
from . import foxglove_big as big
from . import foxglove_frames as ff

FRAMES_ID = wire.topic_id(fox.FRAMES_TOPIC)
JOINT_PERIOD_S = fox.JOINT_PERIOD_NS / 1e9
FIXED_PERIOD_S = fox.FIXED_PERIOD_NS / 1e9
TREE_PERIOD_S = 0.5        # un árbol que cambia sin parar: se lee como mucho 2 veces por segundo
CHECK_PERIOD_S = 1.0       # lo que se sabe por lo que no llega (_check)
NO_TREE_S = 3.0            # cuánto se espera al primer /frames antes de decir que falta
SMALL_BYTES = 8 << 10      # lo que se convierte en el hilo que recibe, si es de tamaño fijo: unas decenas de µs
WAITING_BYTES = 1 << 20    # lo que guarda un canal sin convertir (siempre cabe el último mensaje, mida lo que mida)
RETRY_S = 1.0              # después de un error que no se esperaba, el hilo sigue
_FOX_DATA = struct.Struct("<BIQ")   # opcode 1 (messageData), subscription id, timestamp ns


@dataclass(eq=False)
class FoxgloveClient:
    ws: WebSocket
    peer: str
    subs: dict = field(default_factory=dict)          # subscription id → channel id
    by_channel: dict = field(default_factory=dict)    # al revés: una suscripción por canal, como pide el protocolo
    sent: int = 0

    def drop(self, sid: int) -> None:
        if (cid := self.subs.pop(sid, None)) is not None:
            del self.by_channel[cid]
            self.ws.forget(sid)

    def send(self, sid: int, t: int, data: bytes) -> None:
        # Nunca espera: si no lee, se pierde. `data` no se copia si es grande.
        if self.ws.send_binary(data, head=_FOX_DATA.pack(1, sid, max(0, t)), key=sid):
            self.sent += 1


@dataclass(eq=False)
class Channel:                      # un canal de Foxglove = un (topic, tipo)
    id: int
    topic: str
    view: fox.View
    layout: schema.Layout | None = None        # None: /tf, que lo arma el puente
    since: float = 0.0
    waiting: deque = field(default_factory=deque)       # mensajes sin convertir: (payload, t_data, source_id)
    waiting_bytes: int = 0

    def keep(self, payload, t: int, source: int) -> int:
        """Guarda un mensaje para el hilo. Devuelve cuántos viejos tiró para que cupiera."""
        lost = 0
        while self.waiting and self.waiting_bytes + len(payload) > WAITING_BYTES:
            self.take()
            lost += 1
        self.waiting.append((payload, t, source))
        self.waiting_bytes += len(payload)
        return lost

    def take(self) -> tuple:
        message = self.waiting.popleft()
        self.waiting_bytes -= len(message[0])
        return message

    def forget(self) -> None:
        self.waiting.clear()
        self.waiting_bytes = 0

    def advert(self) -> dict:
        return {"id": self.id, "topic": self.topic, "encoding": "json", "schemaName": self.view.name,
                "schema": json.dumps(self.view.schema), "schemaEncoding": "jsonschema"}


class FoxgloveFeed:
    """Todo lo de Foxglove que no es atender la conexión. `lock` es el del puente; `say(texto)` deja un aviso en
    los logs del panel. Los métodos que terminan en _locked, y los privados, piden el candado ya tomado.

    Ese candado también lo piden el hilo que recibe y el que vigila la teleoperación (el alto a los 300 ms): con él
    tomado no se hace nada que crezca con lo que mandó un cliente (RFC 0013, reto 11)."""

    def __init__(self, lock, say) -> None:
        self.lock = lock
        self._log = say
        self.clients: list[FoxgloveClient] = []
        self.channels: dict[tuple[int, int], Channel] = {}        # (topic_id, schema_id)
        self.tf: Channel | None = None                            # /tf, si el árbol tiene algo que mandar o está named
        self.named: Channel | None = None                         # el /tf de Agmen: va dentro de self.tf
        self.named_frames = big.NamedFrames()                     # (solo lo usa el hilo)
        self.stale = False                                        # nadie miró /tf un rato: lo que sabe no está al día
        self.held_t = 0                                           # t_data de lo que guarda named_frames.held
        self.busy: deque[Channel] = deque()                       # canales con mensajes sin convertir, por turnos
        self.skipped = 0        # mensajes que no se mandaron: llegaron otros más nuevos, o traen algo que no sirve
        self.next_channel = 1
        self.notices = fox.Notices(self._warn)
        self.say = self.notices.once
        # El árbol: los bytes del último /frames, y lo que se leyó de ellos.
        self.raw = b""
        self.raw_size = 0
        self.dirty = False                                        # llegó uno distinto y no se ha leído
        self.source = fox.OneSource()                             # de quién vale /frames
        self.tree_t = 0                                           # t_data del último /frames
        self.tree: ff.Tree | None = None
        self.tree_lock = threading.Lock()                         # leer el árbol, de uno en uno
        self.moved: dict[int, str] = {}                           # topic_id → topic que mueve un marco
        self.joints: dict[int, str] = {}                          # topic_id → estado que mueve marcos
        # Quién mira /tf, y los estados de articulaciones que esperan su turno.
        self.tf_subs: list[tuple[FoxgloveClient, int]] = []       # una por cliente, como mucho
        self.fixed: tuple = ()                                    # los fijos ya en JSON: (árbol, t, bytes)
        self.pending: dict[str, tuple] = {}
        self.wake = threading.Event()
        self.thread: threading.Thread | None = None
        self.next_tree = self.next_fixed = self.next_joints = self.next_check = 0.0    # cuándo le toca cada cosa al hilo

    # ------------------------------------------------------------------
    # Lo que llega de Agmen
    # ------------------------------------------------------------------
    def topic_locked(self, env: wire.Envelope, topic: str, layout: schema.Layout) -> None:
        """Se anunció un topic: si es nuevo, un canal más."""
        key = (env.topic_id, env.schema_id)
        if key in self.channels:
            return
        before = self._offers()
        ch = self.channels[key] = Channel(self._id(), topic, fox.view_of(topic, layout, self.tree), layout,
                                          time.monotonic())
        if topic == fox.FRAMES_TOPIC and env.schema_id != fox.FRAME_TREE:
            self.notices.other_type(layout)
        if topic == fox.TF_TOPIC and env.schema_id == fox.NAMED:
            self.named = ch
        self._offer(before)

    def data_locked(self, env: wire.Envelope, payload, layout: schema.Layout | None) -> None:
        """Un mensaje. Sin Foxglove conectado solo guarda /frames, sin leerlo."""
        if env.topic_id == FRAMES_ID and env.schema_id == fox.FRAME_TREE:
            self._keep_tree(env, payload)
        if not self.clients or layout is None:
            return
        ch = self.channels.get((env.topic_id, env.schema_id))
        if ch is None:
            return
        if self.tf_subs:
            self._moved(env, payload, layout)
        if self.tf_subs if ch is self.named else self._subs(ch):
            if ch is self.named or not layout.fixed or len(payload) > SMALL_BYTES:
                if not ch.waiting:
                    self.busy.append(ch)
                self.skipped += ch.keep(payload, env.t_data, env.source_id)
                self.wake.set()
            else:
                self._small(ch, payload, env.t_data)

    def _subs(self, ch: Channel) -> list[tuple[FoxgloveClient, int]]:
        return [(c, c.by_channel[ch.id]) for c in self.clients if ch.id in c.by_channel]

    def _small(self, ch: Channel, payload, t: int) -> None:
        self._why(ch)
        out, found, lost = self._convert(ch.topic, ch.layout, ch.view, payload, t)
        self.notices.message(ch.topic, found)
        self.skipped += lost
        for data in out:
            for c, sid in self._subs(ch):
                c.send(sid, t, data)

    def _why(self, ch: Channel) -> None:
        # Al arrancar, /frames puede tardar un segundo: que falta se dice después.
        if ch.view.why and (self.tree is not None or not ch.view.needs_tree or time.monotonic() - ch.since >= NO_TREE_S):
            self.notices.why(ch.topic, ch.view, self.tree)

    @staticmethod
    def _convert(topic: str, layout: schema.Layout, view: fox.View, payload, t: int) -> tuple[list[bytes], dict, int]:
        """Un payload → sus mensajes en JSON, una sola vez para todos los clientes; lo que hay que decir de él (para
        Notices.message) y cuántos no se mandan. No necesita el candado."""
        out: list[bytes] = []
        found: dict[str, str] = {}
        lost = 0
        if view.big and view.big.name == "PosesInFrame" and len(payload) > fox.MAX_POSES * fox.POSE_BYTES + 4096:
            return out, {"poses": fox.many_poses_notice(topic, len(payload))}, 1          # sin leerlo: ya sería lento
        try:
            for row in layout.unpack_rows(payload):
                data = view.json(row, t, found.__setitem__)
                if data is None:
                    lost += 1
                elif len(data) > MAX_DATA:
                    found["grande"] = fox.too_big_notice(topic, len(data), "a Foxglove")
                    lost += 1
                else:
                    out.append(data)
        except (schema.SchemaError, wire.WireError) as e:
            found["ilegible"] = fox.unreadable_notice(topic, e)
            lost += 1
        return out, found, lost

    def _moved(self, env: wire.Envelope, payload, layout: schema.Layout) -> None:
        """Si el mensaje mueve marcos del árbol, al canal /tf: los de una pose, ya; los de las articulaciones, en el hilo."""
        if env.topic_id in self.moved:
            try:                           # de otro tipo no se lee nada (podría ser una nube): topic_transforms lo dice
                rows = layout.unpack_rows(payload) if fox.kind_of(layout)[0] else []
            except (schema.SchemaError, wire.WireError):
                rows = []
            items = fox.topic_transforms(self.moved[env.topic_id], self.tree, layout, rows, env.t_data, self.say)
            if items:
                self._send_tf(ff.transforms_json(items), env.t_data)
            else:
                self.skipped += 1
        if env.topic_id in self.joints:
            first = not self.pending
            self.pending[self.joints[env.topic_id]] = (layout, payload, env.t_data)
            if first:
                self.wake.set()

    def _keep_tree(self, env: wire.Envelope, payload) -> None:
        if not self.source.accept(env.source_id, time.monotonic_ns()):
            return                         # usar los dos haría parpadear a Foxglove
        if self.source.alternate:
            self.say("arbol-dos", fox.TWO_SOURCES)
        self.tree_t = env.t_data
        if len(payload) == self.raw_size and payload == self.raw:
            return                         # el mismo de siempre, una vez por segundo
        self.raw_size = len(payload)
        self.raw = bytes(payload[:ff.MAX_TREE_BYTES])
        self.dirty = True
        self.wake.set()

    def slow(self, c: FoxgloveClient, sid: int, size: int, took: float, wait: float) -> None:
        """La red de este Foxglove no alcanza para una de sus suscripciones: se le dice a él."""
        with self.lock:
            cid = c.subs.get(sid)
            ch = next((ch for ch in (*self.channels.values(), self.tf) if ch is not None and ch.id == cid), None)
        if ch is not None:
            text = fox.slow_notice(ch.topic, ch.layout.schema_id if ch.layout else 0, size, took, wait)
            c.ws.send_text(json.dumps({"op": "status", "level": 1, "message": text}))

    def _warn(self, text: str) -> None:
        """Un aviso: en los logs del panel y en los Foxglove conectados (su lista de problemas)."""
        self._log(text)
        self._tell({"op": "status", "level": 1, "message": text})

    def _tell(self, msg: dict) -> None:
        if self.clients:
            text = json.dumps(msg)
            for c in self.clients:
                c.ws.send_text(text)

    def _id(self) -> int:
        self.next_channel += 1
        return self.next_channel - 1

    def _offers(self) -> dict[int, Channel]:
        """Los canales que se le ofrecen a Foxglove, que rechaza dos con el mismo topic: el /tf de Agmen va dentro del
        canal de los marcos (RFC 0013 §3.10), y un /tf de otro tipo no se ofrece mientras exista ese canal."""
        out = {ch.id: ch for ch in self.channels.values()
               if ch is not self.named and (self.tf is None or ch.topic != fox.TF_TOPIC)}
        if self.tf is not None:
            out[self.tf.id] = self.tf
        return out

    def _offer(self, before: dict[int, Channel]) -> None:
        """Pone o quita el canal /tf, según haga falta, y le dice a cada Foxglove qué cambió desde `before`."""
        needed = self.named is not None or (self.tree is not None and self.tree.has_transforms)
        if not needed:
            self.tf = None
        elif self.tf is None:
            name = "foxglove.FrameTransforms"
            self.tf = Channel(self._id(), fox.TF_TOPIC, fox.View(name, fox.SCHEMAS[name], lambda row, t: None))
        now = self._offers()
        gone, new = [i for i in before if i not in now], [ch for i, ch in now.items() if i not in before]
        for c in self.clients:
            for cid in gone:
                if cid in c.by_channel:
                    c.drop(c.by_channel[cid])
        if gone or new:
            self.subs_changed_locked()
        if gone:                           # primero se retira: Foxglove no acepta dos canales con el mismo topic
            self._tell({"op": "unadvertise", "channelIds": gone})
        if new:
            self._tell({"op": "advertise", "channels": [ch.advert() for ch in new]})
        if self.tf is not None:
            for ch in self.channels.values():
                if ch.topic == fox.TF_TOPIC and ch is not self.named:
                    self.say("tf-tipo-propio", fox.own_tf_type_notice(ch.layout))

    # ------------------------------------------------------------------
    # El árbol
    # ------------------------------------------------------------------
    def refresh_tree(self) -> None:
        """Lee el último /frames, si es distinto, y lo aplica. Se llama sin el candado del puente: leerlo no frena
        a nadie."""
        with self.tree_lock:
            with self.lock:
                if not self.dirty:
                    return
                raw, size, self.dirty = self.raw, self.raw_size, False
            from ..frames_tree import BadTree     # hasta que llega un /frames, el panel no carga los marcos

            try:
                if size > ff.MAX_TREE_BYTES:
                    raise BadTree(f"mide {size} bytes (el máximo es {ff.MAX_TREE_BYTES})")
                tree = ff.read_tree(raw)
                moved = {wire.topic_id(t): t for t in tree.moved}
                joints = {wire.topic_id(t): t for t in tree.joint_frames}
            except BadTree as e:
                with self.lock:
                    keeps = "sigo con el árbol anterior" if self.tree else "Foxglove no recibe los marcos"
                    self.notices.bad_tree(str(e), keeps)
                return
            with self.lock:
                self._apply(tree, moved, joints)

    def _apply(self, tree: ff.Tree, moved: dict[int, str], joints: dict[int, str]) -> None:
        before = self._offers()
        self.tree, self.moved, self.joints = tree, moved, joints
        self.pending.clear()
        for ch in self.channels.values():
            view = fox.view_of(ch.topic, ch.layout, tree)
            if view.name != ch.view.name:
                ch.id = self._id()
            ch.view = view
            if not view.why:
                self.say(("tipo", ch.topic), "")
        self._offer(before)
        self.notices.tree(tree)
        self._send_fixed(self.tf_subs)     # el árbol nuevo se ve ya, sin esperar al siguiente segundo

    # ------------------------------------------------------------------
    # Los clientes
    # ------------------------------------------------------------------
    def connect(self, c: FoxgloveClient) -> None:
        self.refresh_tree()                # antes de anunciar: así cada topic se anuncia una vez, con su tipo
        with self.lock:
            self.clients.append(c)
            chans = [ch.advert() for ch in self._offers().values()]
            if chans:
                c.ws.send_text(json.dumps({"op": "advertise", "channels": chans}))
            for text in self.notices.texts:              # los ya dichos (fox.MAX_NOTICES, como mucho)
                c.ws.send_text(json.dumps({"op": "status", "level": 1, "message": text}))
            if self.thread is None or not self.thread.is_alive():
                self.thread = threading.Thread(target=self._run, daemon=True, name="panel-foxglove")
                self.thread.start()

    def disconnect(self, c: FoxgloveClient) -> None:
        with self.lock:
            self.clients.remove(c)
            self.subs_changed_locked()
        self.wake.set()

    def subscribe(self, c: FoxgloveClient, subs: list[tuple[int, int]]) -> tuple[list[int], int]:
        """Suscribe a `c`: [(suscripción, canal)]. Devuelve los canales que no existen y cuántas suscripciones se
        ignoraron por repetidas: el protocolo de Foxglove acepta una por canal, y no repetir un id que está en uso."""
        wanted: dict[int, int] = {}        # canal → suscripción
        used: set[int] = set()
        repeated = 0
        for sid, cid in subs:              # sin el candado: esto sí crece con lo que mandó el cliente
            if cid in wanted or sid in used:
                repeated += wanted.get(cid) != sid
            else:
                wanted[cid] = sid
                used.add(sid)
        with self.lock:
            known = self._offers()
            newest = self.next_channel
            for cid in known:              # y esto, con los topics del robot
                sid = wanted.get(cid)
                if sid is None or c.by_channel.get(cid) == sid:
                    continue
                if cid in c.by_channel or sid in c.subs:
                    repeated += 1
                else:
                    c.subs[sid], c.by_channel[cid] = cid, sid
                    c.ws.retry(sid)
            self.subs_changed_locked()
        # Un canal que existió y se retiró no es un error de quien lo pide: el aviso ya va en camino.
        return [cid for cid in wanted if cid not in known and not 0 < cid < newest], repeated

    def unsubscribe(self, c: FoxgloveClient, sids: list[int]) -> None:
        gone = set(sids)
        with self.lock:
            for sid in [s for s in c.subs if s in gone]:
                c.drop(sid)
            self.subs_changed_locked()

    def subs_changed_locked(self) -> None:
        """Alguien se suscribió o dejó de estarlo. Quien acaba de pedir /tf recibe los fijos de una vez."""
        before = set(self.tf_subs)
        tf = self.tf.id if self.tf is not None else None
        self.tf_subs = [(c, c.by_channel[tf]) for c in self.clients if tf in c.by_channel]
        if not self.tf_subs:
            self.pending.clear()
            self.stale = True
        new = [s for s in self.tf_subs if s not in before]
        if new:
            self._send_fixed(new)
            self.wake.set()

    def _send_fixed(self, subs: list) -> None:
        if subs and self.tree is not None and self.tree.fixed:
            if self.fixed[:2] != (self.tree, self.tree_t):       # una vez por /frames, no por cada quien lo pide
                self.fixed = (self.tree, self.tree_t, self.tree.fixed_json(self.tree_t))
            self._send_tf(self.fixed[2], self.tree_t, subs)

    def _send_tf(self, data: bytes, t: int, subs: list | None = None) -> None:
        for c, sid in self.tf_subs if subs is None else subs:
            c.send(sid, t, data)

    # ------------------------------------------------------------------
    # El hilo: existe solo mientras hay un Foxglove conectado
    # ------------------------------------------------------------------
    def _run(self) -> None:
        self.next_tree = self.next_joints = 0.0
        self.next_fixed = time.monotonic() + FIXED_PERIOD_S       # al suscribirse ya se mandaron
        while True:
            self.wake.clear()
            try:
                wait = self._step(time.monotonic())
            except Exception as e:         # que un error no deje a Foxglove sin marcos hasta reiniciar, ni calle
                with self.lock:
                    self.pending.clear()
                    self.say(("hilo", type(e).__name__), f"error al preparar un mensaje o los marcos para Foxglove "
                                                         f"(sigo): {type(e).__name__}: {ff.show(str(e))}")
                time.sleep(RETRY_S)
                continue
            if wait is None:
                return
            self.wake.wait(wait)

    def _step(self, now: float) -> float | None:
        """Una vuelta del hilo: lo que ya toca. Devuelve cuánto esperar, o None si no queda ningún Foxglove."""
        waits = [60.0]
        if self.dirty:                     # (solo este hilo y connect() lo apagan)
            if now >= self.next_tree:
                self.next_tree = now + TREE_PERIOD_S
                self.refresh_tree()
            else:
                waits.append(self.next_tree - now)
        work, tree, large, check = {}, None, None, False
        with self.lock:
            if not self.clients:
                self.thread = None
                while self.busy:
                    self.busy.popleft().forget()
                return None
            if self.tf_subs:
                if now >= self.next_fixed:
                    self.next_fixed = now + FIXED_PERIOD_S
                    self._send_fixed(self.tf_subs)
                waits.append(self.next_fixed - now)
                if self.pending and now >= self.next_joints:
                    work, self.pending, tree = self.pending, {}, self.tree
                    self.next_joints = now + JOINT_PERIOD_S
                elif self.pending:
                    waits.append(self.next_joints - now)
            if self.stale:
                self.stale, self.held_t = False, 0
                self.named_frames.forget()
            if now >= self.next_check:
                check, self.next_check = True, now + CHECK_PERIOD_S
            waits.append(self.next_check - now)
            if self.busy:                  # uno por vuelta: ni los marcos ni los demás topics esperan a una cámara
                large = ch = self.busy.popleft()
                view, (payload, t, source) = ch.view, ch.take()
                subs, named, on = self._subs(ch), self.tf_subs if ch is self.named else [], self.tree
                if ch.waiting:
                    self.busy.append(ch)
        if work:
            self._joints(work, tree)
        if check:
            self._check()
        if large and named:
            self._named(large, payload, t, source, on)
        elif large and any(c.ws.takes(sid, len(payload)) for c, sid in subs):
            self._large(large, view, payload, t)
        elif large and subs:
            with self.lock:
                self.skipped += 1          # a nadie le cabe: ni se convierte
        if self.busy:
            return 0.0
        return max(0.0, min(waits) - (time.monotonic() - now))

    def _joints(self, work: dict, tree: ff.Tree) -> None:
        """Los marcos que mueven las articulaciones. Las cuentas van sin el candado del puente."""
        items: list[str] = []
        notices: list = []
        lost = 0
        last = 0
        for topic, (layout, payload, t) in work.items():
            try:
                got = fox.joint_transforms(topic, tree, layout, payload, t, self._later(notices))
            except (schema.SchemaError, wire.WireError):
                continue
            lost += not got
            if got:
                items += got
                last = max(last, t)
        data = ff.transforms_json(items) if items else None
        with self.lock:
            self._say_all(notices)
            self.skipped += lost
            if data is not None and tree is self.tree:
                self._send_tf(data, last)

    def _large(self, ch: Channel, view: fox.View, payload, t: int) -> None:
        """Un mensaje grande. La conversión y las copias, que crecen con lo que mide, van sin el candado del puente."""
        out, found, lost = self._convert(ch.topic, ch.layout, view, payload, t)
        with self.lock:
            self._why(ch)
            self.notices.message(ch.topic, found)
            self.skipped += lost
            subs = self._subs(ch) if ch.view.name == view.name else []      # si cambió de tipo, es otro canal
        for data in out:
            for c, sid in subs:
                c.send(sid, t, data)

    def _named(self, ch: Channel, payload, t: int, source: int, tree: ff.Tree | None) -> None:
        """Un mensaje del /tf de Agmen, al canal de los marcos."""
        rows: list[dict] = []
        found: dict[str, str] = {}
        if len(payload) > big.MAX_TF_BYTES:
            found["grande"] = fox.big_tf_notice(len(payload))
        else:
            try:
                rows = ch.layout.unpack_rows(payload)
            except (schema.SchemaError, wire.WireError) as e:
                found["ilegible"] = fox.unreadable_notice(ch.topic, e)
        with self.lock:
            self.notices.message(ch.topic, found)
            self.skipped += bool(found)
        transforms = [x for row in rows for x in row["transforms"]]
        if tree is None and time.monotonic() - ch.since < NO_TREE_S:
            # /frames tarda hasta un segundo: antes no se sabe qué marcos son del robot.
            self.named_frames.hold(transforms, source)
            self.held_t = max(self.held_t, t)
        else:
            self._send_named(ch, transforms, source, t, tree)

    def _send_named(self, ch: Channel, transforms: list[dict], source: int, t: int, tree: ff.Tree | None) -> None:
        notices: list = []
        named, before = self.named_frames, self.named_frames.left_out
        if named.held:                     # primero lo que esperaba
            transforms = [*named.held.values(), *transforms]
            named.held, t, self.held_t = {}, max(t, self.held_t), 0
        items = named.accept(transforms, tree, wire.now_ns(), self._later(notices), source, t)
        data = ff.transforms_json(items) if items else None
        with self.lock:
            if tree is None:
                self.say("tf-sin-arbol", fox.NO_TREE)
            self._say_all(notices)
            self.skipped += named.left_out - before
            subs = self.tf_subs
        if data is not None:
            self._send_tf(data, t, subs)

    def _check(self) -> None:
        """Una vez por segundo: lo que se sabe por lo que NO llega. Los marcos de /tf que caducaron, los que esperaban a
        /frames, y los mensajes medidos en un marco que no existe."""
        now = time.monotonic()
        notices: list = []
        say = self._later(notices)
        with self.lock:
            tree, named, on_tf = self.tree, self.named, bool(self.tf_subs)
            bigs = [(ch.topic, ch.view.big) for ch in self.channels.values() if ch.view.big and ch.view.big.frame is not None]
        if on_tf and named is not None:
            if self.named_frames.held and (tree is not None or now - named.since >= NO_TREE_S):
                self._send_named(named, [], 0, 0, tree)
            self.named_frames.expire(wire.now_ns(), say, tree)
        names = self.named_frames.names() | (tree.names if tree is not None else set())
        for topic, b in bigs:
            frame = b.frame
            if frame and named is not None and not on_tf:
                continue                   # nadie mira /tf: no se sabe qué marcos trae
            if not frame or not names or frame in names:
                b.lost_at = None
            elif b.lost_at is None:
                b.lost_at = now
            if b.lost_at is not None and now - b.lost_at < NO_TREE_S:
                continue                   # quizá su marco viene en camino
            b.frame = None                 # el siguiente mensaje lo vuelve a poner
            say(("marco", topic), fox.frame_problem(topic, frame, names, tree.declared if tree is not None else set()))
        with self.lock:
            self._say_all(notices)

    def _later(self, notices: list):
        """Un `say` para usar sin el candado: _say_all lo dice después. Que algo ya no pasa solo importa si se dijo."""
        return lambda key, text: notices.append((key, text)) if text or key in self.notices.keys else None

    def _say_all(self, notices: list) -> None:
        for key, text in notices:
            self.say(key, text)
