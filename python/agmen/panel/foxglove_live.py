"""agmen.panel.foxglove_live — lo que el puente le manda en vivo a Foxglove (RFC 0002 §4.3 y RFC 0013 §3.10).

Los canales de cada topic, con el árbol de /frames, y el canal /tf con los marcos. El puente (bridge.py) atiende el
WebSocket y pasa aquí cada mensaje; las conversiones están en foxglove.py y las cuentas en foxglove_frames.py.

- **Sin Foxglove conectado no se calcula nada**: de /frames solo se guardan los bytes del último, y el hilo que lee
  el árbol y mueve las articulaciones existe solo mientras hay un Foxglove. Las cuentas de /tf, solo si además
  alguien está suscrito a /tf.
- **El hilo que recibe no hace las cuentas de las articulaciones**: guarda el último estado (llegue a 500 Hz o a
  1 kHz) y el hilo de aquí las hace como mucho 30 veces por segundo.
- **Un árbol nuevo se aplica sin reconectar**: si un topic cambia de tipo, se retira su canal y se anuncia otro (es
  lo que pide el protocolo de Foxglove, que se vuelve a suscribir solo); si solo cambió un nombre, el canal sigue.
"""

from __future__ import annotations

import json
import struct
import threading
import time
from dataclasses import dataclass, field

from .. import schema, wire
from ..ws import WebSocket
from . import foxglove as fox
from . import foxglove_frames as ff

FRAMES_ID = wire.topic_id(fox.FRAMES_TOPIC)
JOINT_PERIOD_S = fox.JOINT_PERIOD_NS / 1e9
FIXED_PERIOD_S = fox.FIXED_PERIOD_NS / 1e9
TREE_PERIOD_S = 0.5        # un árbol que cambia sin parar: se lee como mucho 2 veces por segundo
SOURCE_TIMEOUT_S = 3.0     # /frames llega cada segundo: 3 s sin nada es que quien lo publicaba ya no está
NO_TREE_S = 3.0            # cuánto se espera al primer /frames antes de decir que falta
MAX_NOTICES = 100          # avisos por panel: un árbol hostil no llena los logs
_FOX_DATA = struct.Struct("<BIQ")   # opcode 1 (messageData), subscription id, timestamp ns


@dataclass(eq=False)
class FoxgloveClient:
    ws: WebSocket
    peer: str
    subs: dict = field(default_factory=dict)          # subscription id → channel id
    sent: int = 0

    def send(self, sid: int, t: int, data: bytes) -> None:
        if self.ws.send_binary(_FOX_DATA.pack(1, sid, max(0, t)) + data):      # nunca espera: si no lee, se pierde
            self.sent += 1


@dataclass(eq=False)
class Channel:                      # un canal de Foxglove = un (topic, tipo)
    id: int
    topic: str
    view: fox.View
    layout: schema.Layout | None = None        # None: /tf, que lo arma el puente
    since: float = 0.0

    def advert(self) -> dict:
        return {"id": self.id, "topic": self.topic, "encoding": "json", "schemaName": self.view.name,
                "schema": json.dumps(self.view.schema), "schemaEncoding": "jsonschema"}


class FoxgloveFeed:
    """Todo lo de Foxglove que no es atender la conexión. `lock` es el del puente; `say(texto)` deja un aviso en
    los logs del panel. Los métodos que terminan en _locked, y los privados, piden el candado ya tomado."""

    def __init__(self, lock, say) -> None:
        self.lock = lock
        self._say = say
        self.clients: list[FoxgloveClient] = []
        self.channels: dict[tuple[int, int], Channel] = {}        # (topic_id, schema_id)
        self.tf: Channel | None = None                            # /tf, si el árbol tiene algo que mandar
        self.next_channel = 1
        self.notices: set = set()
        # El árbol: los bytes del último /frames, y lo que se leyó de ellos.
        self.raw = b""
        self.raw_size = 0
        self.dirty = False                                        # llegó uno distinto y no se ha leído
        self.source: int | None = None
        self.source_at = 0.0
        self.tree_t = 0                                           # t_data del último /frames
        self.tree: ff.Tree | None = None
        self.tree_lock = threading.Lock()                         # leer el árbol, de uno en uno
        self.moved: dict[int, str] = {}                           # topic_id → topic que mueve un marco
        self.joints: dict[int, str] = {}                          # topic_id → estado que mueve marcos
        # Quién mira /tf, y los estados de articulaciones que esperan su turno.
        self.tf_subs: list[tuple[FoxgloveClient, int]] = []
        self.pending: dict[str, tuple] = {}
        self.wake = threading.Event()
        self.thread: threading.Thread | None = None

    # ------------------------------------------------------------------
    # Lo que llega de Agmen
    # ------------------------------------------------------------------
    def topic_locked(self, env: wire.Envelope, topic: str, layout: schema.Layout) -> None:
        """Se anunció un topic: si es nuevo, un canal más."""
        key = (env.topic_id, env.schema_id)
        if key in self.channels:
            return
        ch = self.channels[key] = Channel(self._id(), topic, fox.view_of(topic, layout, self.tree), layout,
                                          time.monotonic())
        if topic == fox.FRAMES_TOPIC and env.schema_id != fox.FRAME_TREE:
            self.say(("arbol", "tipo"), f"/frames llega con el tipo {ff.show(layout.name)}, que no es el FrameTree de "
                                        f"esta versión de Agmen: Foxglove no recibe los marcos")
        if self._offered(ch):
            self._tell({"op": "advertise", "channels": [ch.advert()]})
        else:
            self.say("tf-propio", fox.OWN_TF)

    def data_locked(self, env: wire.Envelope, payload, layout: schema.Layout | None) -> None:
        """Un mensaje. Sin Foxglove conectado solo guarda /frames, sin leerlo."""
        if env.topic_id == FRAMES_ID and env.schema_id == fox.FRAME_TREE:
            self._keep_tree(env, payload)
        if not self.clients or layout is None:
            return
        ch = self.channels.get((env.topic_id, env.schema_id))
        if ch is None:
            return
        rows = None
        try:
            if self.tf_subs:
                if env.topic_id in self.moved:
                    rows = layout.unpack_rows(payload)
                    items = fox.topic_transforms(self.moved[env.topic_id], self.tree, layout, rows, env.t_data, self.say)
                    if items:
                        self._send_tf(ff.transforms_json(items), env.t_data)
                if env.topic_id in self.joints:
                    first = not self.pending
                    self.pending[self.joints[env.topic_id]] = (layout, payload, env.t_data)
                    if first:
                        self.wake.set()
            subs = [(c, sid) for c in self.clients for sid, cid in c.subs.items() if cid == ch.id]
            if not subs:
                return
            if ch.view.why:
                self._say_why(ch)
            # Se convierte a JSON una sola vez para todos los clientes.
            for row in layout.unpack_rows(payload) if rows is None else rows:
                out = ch.view.convert(row, env.t_data)
                if out is None:
                    self.say(("nan", ch.topic), fox.nan_notice(ch.topic))
                    continue
                data = json.dumps(out, separators=(",", ":")).encode()
                for c, sid in subs:
                    c.send(sid, env.t_data, data)
        except (schema.SchemaError, wire.WireError):
            return

    def _keep_tree(self, env: wire.Envelope, payload) -> None:
        now = time.monotonic()
        if env.source_id != self.source:
            if self.source is not None and now - self.source_at < SOURCE_TIMEOUT_S:
                # Dos que publican /frames: alternar entre los dos haría parpadear a Foxglove.
                self.say(("arbol", "dos"), "dos publicadores mandan /frames a la vez (¿dos agmen run?): Foxglove usa el "
                                           "del que llegó primero, mientras siga publicando")
                return
            self.source = env.source_id
        self.source_at, self.tree_t = now, env.t_data
        if len(payload) == self.raw_size and payload == self.raw:
            return                         # el mismo de siempre, una vez por segundo
        self.raw_size = len(payload)
        self.raw = bytes(payload[:ff.MAX_TREE_BYTES])
        self.dirty = True
        self.wake.set()

    def _say_why(self, ch: Channel) -> None:
        if self.tree is not None:
            self.say(("tipo", ch.topic), ch.view.why)
        elif time.monotonic() - ch.since >= NO_TREE_S:            # al arrancar, /frames puede tardar un segundo
            self.say(("arbol", "falta"), ch.view.why)

    def say(self, key, text: str) -> None:
        """Un aviso, una sola vez: en los logs del panel y en los Foxglove conectados (su lista de problemas)."""
        if key in self.notices or len(self.notices) >= MAX_NOTICES:
            return
        self.notices.add(key)
        if len(self.notices) == MAX_NOTICES:
            text += f". Van {MAX_NOTICES} avisos distintos: ya no digo más"
        self._say(text)
        self._tell({"op": "status", "level": 1, "message": text})

    def _tell(self, msg: dict) -> None:
        if self.clients:
            text = json.dumps(msg)
            for c in self.clients:
                c.ws.send_text(text)

    def _id(self) -> int:
        self.next_channel += 1
        return self.next_channel - 1

    def _offered(self, ch: Channel) -> bool:
        """El /tf de Agmen no se ofrece aparte cuando ya está el canal /tf de los marcos (RFC 0013 §3.10): Foxglove
        rechaza dos canales con el mismo topic."""
        return self.tf is None or ch.topic != fox.TF_TOPIC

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
            try:
                if size > ff.MAX_TREE_BYTES:
                    raise ff.TreeError(f"mide {size} bytes (el máximo es {ff.MAX_TREE_BYTES})")
                tree = fox.decode_tree(raw)
            except ff.TreeError as e:
                with self.lock:
                    keeps = "sigo con el árbol anterior" if self.tree else "Foxglove no recibe los marcos"
                    self.say(("arbol", "malo"), f"/frames no sirve y no se usa ({keeps}): {e}")
                return
            with self.lock:
                self._apply(tree)

    def _apply(self, tree: ff.Tree) -> None:
        offered = {ch.id for ch in self.channels.values() if self._offered(ch)}
        self.tree = tree
        self.moved = {wire.topic_id(t): t for t in tree.moved}
        self.joints = {wire.topic_id(t): t for t in tree.joint_frames}
        self.pending.clear()
        gone: list[int] = []
        new: list[Channel] = []
        if self.tf is not None and not tree.has_transforms:
            gone.append(self.tf.id)
            self.tf = None
        elif self.tf is None and tree.has_transforms:
            name = "foxglove.FrameTransforms"
            self.tf = Channel(self._id(), fox.TF_TOPIC, fox.View(name, fox.SCHEMAS[name], lambda row, t: None))
            new.append(self.tf)
        for ch in self.channels.values():
            was, now, old = ch.id in offered, self._offered(ch), ch.id
            view = fox.view_of(ch.topic, ch.layout, tree)
            if view.name != ch.view.name:
                ch.id = self._id()
            ch.view = view
            if was and (not now or ch.id != old):
                gone.append(old)
            if now and (not was or ch.id != old):
                new.append(ch)
            if not now:
                self.say("tf-propio", fox.OWN_TF)
        for c in self.clients:
            c.subs = {sid: cid for sid, cid in c.subs.items() if cid not in gone}
        self.subs_changed_locked()
        if gone:                           # primero se retira: Foxglove no acepta dos canales con el mismo topic
            self._tell({"op": "unadvertise", "channelIds": gone})
        if new:
            self._tell({"op": "advertise", "channels": [ch.advert() for ch in new]})
        for key, text in tree.notices:
            self.say(("arbol", key), text)
        self._send_fixed(self.tf_subs)     # el árbol nuevo se ve ya, sin esperar al siguiente segundo

    # ------------------------------------------------------------------
    # Los clientes
    # ------------------------------------------------------------------
    def connect(self, c: FoxgloveClient) -> None:
        self.refresh_tree()                # antes de anunciar: así cada topic se anuncia una vez, con su tipo
        with self.lock:
            self.clients.append(c)
            chans = [ch.advert() for ch in self.channels.values() if self._offered(ch)]
            if self.tf is not None:
                chans.append(self.tf.advert())
            if chans:
                c.ws.send_text(json.dumps({"op": "advertise", "channels": chans}))
            if self.thread is None or not self.thread.is_alive():
                self.thread = threading.Thread(target=self._run, daemon=True, name="panel-foxglove")
                self.thread.start()

    def disconnect(self, c: FoxgloveClient) -> None:
        with self.lock:
            self.clients.remove(c)
            self.subs_changed_locked()
        self.wake.set()

    def known_locked(self) -> set[int]:
        """Los canales que un cliente puede pedir."""
        ids = {ch.id for ch in self.channels.values() if self._offered(ch)}
        return ids if self.tf is None else ids | {self.tf.id}

    def retired_locked(self, cid: int) -> bool:
        """¿Ese canal existió y se retiró? Quien lo pide todavía no lee el aviso, que ya va en camino."""
        return 0 < cid < self.next_channel

    def subs_changed_locked(self) -> None:
        """Alguien se suscribió o dejó de estarlo. Quien acaba de pedir /tf recibe los fijos de una vez."""
        before = self.tf_subs
        self.tf_subs = [(c, sid) for c in self.clients for sid, cid in c.subs.items()
                        if self.tf is not None and cid == self.tf.id]
        if not self.tf_subs:
            self.pending.clear()
        new = [s for s in self.tf_subs if s not in before]
        if new:
            self._send_fixed(new)
            self.wake.set()

    def _send_fixed(self, subs: list) -> None:
        if subs and self.tree is not None and self.tree.fixed:
            self._send_tf(self.tree.fixed_json(self.tree_t), self.tree_t, subs)

    def _send_tf(self, data: bytes, t: int, subs: list | None = None) -> None:
        for c, sid in self.tf_subs if subs is None else subs:
            c.send(sid, t, data)

    # ------------------------------------------------------------------
    # El hilo: existe solo mientras hay un Foxglove conectado
    # ------------------------------------------------------------------
    def _run(self) -> None:
        next_tree = next_joints = 0.0
        next_fixed = time.monotonic() + FIXED_PERIOD_S        # al suscribirse ya se mandaron
        while True:
            self.wake.clear()
            now = time.monotonic()
            waits = [60.0]
            if self.dirty:                 # (solo este hilo y connect() lo apagan)
                if now >= next_tree:
                    self.refresh_tree()
                    next_tree = now + TREE_PERIOD_S
                else:
                    waits.append(next_tree - now)
            work, tree = {}, None
            with self.lock:
                if not self.clients:
                    self.thread = None
                    return
                if self.tf_subs:
                    if now >= next_fixed:
                        self._send_fixed(self.tf_subs)
                        next_fixed = now + FIXED_PERIOD_S
                    waits.append(next_fixed - now)
                    if self.pending and now >= next_joints:
                        work, self.pending, tree = self.pending, {}, self.tree
                        next_joints = now + JOINT_PERIOD_S
                    elif self.pending:
                        waits.append(next_joints - now)
            if work:
                self._joints(work, tree)
            self.wake.wait(max(0.0, min(waits) - (time.monotonic() - now)))

    def _joints(self, work: dict, tree: ff.Tree) -> None:
        """Los marcos que mueven las articulaciones. Las cuentas van sin el candado del puente."""
        items: list[str] = []
        notices: list = []
        last = 0
        for topic, (layout, payload, t) in work.items():
            try:
                got = fox.joint_transforms(topic, tree, layout, payload, t, lambda *n: notices.append(n))
            except (schema.SchemaError, wire.WireError):
                continue
            if got:
                items += got
                last = max(last, t)
        data = ff.transforms_json(items) if items else None
        with self.lock:
            for key, text in notices:
                self.say(key, text)
            if data is not None and tree is self.tree:
                self._send_tf(data, last)
