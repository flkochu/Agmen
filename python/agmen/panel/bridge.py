"""agmen.panel.bridge — el puente entre Agmen y los navegadores (RFC 0002 §4).

Un solo WebSocket (`/ws` en el puerto del panel) habla dos idiomas, según el
subprotocolo que pida el cliente:

- **`agmen.ws.v1`** (el panel de Agmen). El puente reenvía los **bytes de Agmen
  sin tocarlos** (sobre + payload, el mismo datagrama que llegó por UDP) y el
  navegador los decodifica con `agmen.js`. El robot no convierte nada: solo
  copia bytes y descarta los que sobran (`max_hz`). La excepción, si el navegador
  la pide: de los mensajes grandes (una nube, un mapa) recibe un resumen, y no
  los megas (summaries.py).
- **`foxglove.websocket.v1`** (Foxglove, Lichtblick). Solo lectura. Foxglove no
  conoce el formato `compact`, así que para sus clientes (y solo para ellos)
  el puente convierte cada mensaje a JSON y anuncia el esquema como JSON
  Schema. Qué se le manda, y los marcos (`/tf`), en foxglove_live.py.

Reglas que se cuidan aquí:

- **Mandar nunca bloquea** (regla 12): cada conexión tiene su cola acotada
  (agmen.ws). Un navegador lento pierde *datos*, nunca frena al puente ni a
  los demás.
- **Lo que el navegador necesita no se descarta:** el anuncio de esquema va
  por la cola de control, antes que los datos de ese emisor.
- **Hombre muerto:** si el navegador se desconecta mientras manejaba, el
  puente manda "alto" de inmediato, sin esperar al freno del motor.
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from dataclasses import dataclass, field

from .. import hubproto, schema, wire
from .._version import __version__
from ..ws import BIG, MAX_DATA, Waiting, WebSocket
from .command import show_value
from .foxglove import Notices, foxglove_name, foxglove_row, foxglove_schema, slow_notice, too_big_notice  # noqa: F401
from .foxglove_live import FoxgloveClient, FoxgloveFeed
from .summaries import MAX_HZ as SUMMARY_HZ
from .summaries import Summaries, is_big

AGMEN_PROTOCOL = "agmen.ws.v1"
FOXGLOVE_PROTOCOL = "foxglove.websocket.v1"
PROTOCOLS = (FOXGLOVE_PROTOCOL, AGMEN_PROTOCOL)   # si un cliente ofrece los dos, gana Foxglove (es más estricto)

STATE_EVERY_S = 0.5
LOGS_EVERY_S = 0.1
INITIAL_LOGS = 300
MAX_HZ_LIMIT = 10_000.0
REJECT_LOG_S = 1.0       # un cliente que manda comandos de manejo malos: un aviso en los logs por segundo, como mucho
MAX_NAME = 200           # un topic, un nodo o una acción más largos que esto no existen: no se devuelven en el error
TELEOP_WATCHDOG_S = 0.3  # manejando (comando ≠ 0) y sin comandos nuevos en 300 ms → ALTO.
                         # El navegador manda 20 por segundo mientras presionas: 300 ms
                         # sin nada = se cortó la señal (un celular que sale del WiFi no
                         # cierra la conexión: TCP tardaría minutos en notarlo).


# ----------------------------------------------------------------------
# Lo que manda un cliente (navegador, script o visor): nada se cree a ciegas
# ----------------------------------------------------------------------
class ClientError(ValueError):
    """Lo que mandó un cliente del panel no sirve; el texto dice qué pasó y qué mandar."""


def _no_constant(name: str):
    raise ClientError(f"{name} no es JSON válido (JSON no tiene NaN ni Infinity): manda un número finito")


def _finite_float(text: str) -> float:
    v = float(text)
    if not math.isfinite(v):
        raise ClientError(f"el número {text[:40]} no es JSON válido aquí: es tan grande que se vuelve infinito; "
                          f"manda un número finito")
    return v


def client_json(data: str | bytes):
    """El ÚNICO lugar donde se lee el JSON de un cliente del panel (WebSocket del panel y de Foxglove, y los
    POST de /api). Python acepta NaN, Infinity y -Infinity aunque no son JSON (un navegador no puede mandarlos
    con JSON.stringify, un script sí), y lee 1e999 como infinito: aquí se rechazan, con ClientError. También
    cualquier JSON roto (o anidado sin fin): ClientError que dice por qué, nunca otra excepción."""
    try:
        return json.loads(data, parse_constant=_no_constant, parse_float=_finite_float)
    except ClientError:
        raise
    except json.JSONDecodeError as e:
        raise ClientError(f"JSON inválido cerca del carácter {e.pos}") from None
    except UnicodeDecodeError:
        raise ClientError("JSON inválido: no es texto UTF-8") from None
    except RecursionError:
        raise ClientError("JSON inválido: demasiados niveles de [ ] o { } anidados") from None
    except (ValueError, TypeError):    # p. ej. un entero de miles de dígitos (Python no lo convierte)
        raise ClientError("JSON inválido: tiene un valor que no se puede leer (¿un número con miles de dígitos?)") \
            from None


def client_number(v, what: str) -> float:
    """Un número que mandó un cliente, como float finito. Igual que check_value de los mandos (RFC 0012): ni
    texto ("0.5", "nan"), ni null, ni listas, ni true/false, ni NaN ni infinito. Si no, ClientError."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ClientError(f"{what} debe ser un número, no {show_value(v)}")
    try:
        f = float(v)
    except OverflowError:
        raise ClientError(f"{what} es demasiado grande para un número ({show_value(v)})") from None
    if not math.isfinite(f):
        raise ClientError(f"{what} no puede ser NaN ni infinito")
    return f


@dataclass
class _Announcement:
    raw: bytes
    topic: str
    schema_id: int


@dataclass
class RejectLog:
    """Cuenta los mensajes rechazados de un cliente y dice cuándo avisar en los logs del panel: el primero, y
    luego como mucho uno por segundo (con cuántos hubo). Así el operador se entera si un script ajeno manda
    basura al mando, sin que la basura llene los logs."""
    pending: int = 0
    last_at: float | None = None

    def note(self, now: float) -> int:
        """Anota un rechazo. Devuelve cuántos hay que contar en el aviso (0 = no avisar todavía)."""
        self.pending += 1
        if self.last_at is not None and now - self.last_at < REJECT_LOG_S:
            return 0
        n, self.pending, self.last_at = self.pending, 0, now
        return n


@dataclass
class AgmenClient:
    ws: WebSocket
    peer: str
    subs: dict = field(default_factory=dict)          # topic_id (o "*") → max_hz
    summary: set = field(default_factory=set)         # las suscripciones que prefieren un resumen de lo grande
    last_sent: dict = field(default_factory=dict)     # (topic_id, source_id) → time.monotonic()
    announced: set = field(default_factory=set)       # (topic_id, source_id, schema_id)
    teleop_at: float = 0.0                            # último comando distinto de alto
    sent: int = 0
    rejects: RejectLog = field(default_factory=RejectLog)   # comandos de manejo rechazados (para los logs)

    def wants(self, topic_id: int) -> float | None:
        if topic_id in self.subs:
            return self.subs[topic_id]
        return self.subs.get("*")

    def wants_summary(self, topic_id: int) -> bool:
        return (topic_id if topic_id in self.subs else "*") in self.summary


class Bridge:
    """Lo que el panel conoce del sistema y a quién reenviarlo."""

    def __init__(self, panel) -> None:
        self.panel = panel
        self.lock = threading.Lock()
        self.agmen: list[AgmenClient] = []
        self.announcements: dict[tuple[int, int], _Announcement] = {}    # (topic_id, source_id)
        self.foxglove = FoxgloveFeed(self.lock, lambda text: panel.logs.add("agmen", f"panel: {text}", "agmen"))
        self.summaries = Summaries(self.lock)
        self.fox = self.foxglove.clients     # los Foxglove conectados (la misma lista)
        self.notices = Notices(self.foxglove._warn)
        self.waiting = Waiting()             # lo que espera en todas las conexiones, con un tope
        self.session = uuid.uuid4().hex[:12]
        self.total_dropped = 0
        self.too_big: set[str] = set()       # topics de los que ya se dijo que no caben (100, como mucho)
        self.mute: set[str] = set()          # de quién ya se dijo que no contesta los pings (100, como mucho)
        self.clock = time.monotonic          # el tiempo de los avisos de rechazos (las pruebas lo reemplazan)

    # ------------------------------------------------------------------
    # Lo que llega de Agmen (lo llama el hilo receptor del panel)
    # ------------------------------------------------------------------
    def on_announcement(self, data: bytes, env: wire.Envelope, topic: str, layout: schema.Layout) -> None:
        key = (env.topic_id, env.source_id)
        with self.lock:
            prev = self.announcements.get(key)
            self.announcements[key] = _Announcement(bytes(data), topic, env.schema_id)
            if prev is None or prev.schema_id != env.schema_id:
                for c in self.agmen:
                    if c.wants(env.topic_id) is not None:
                        self._announce_to(c, key)
            self.foxglove.topic_locked(env, topic, layout)

    def _announce_to(self, c: AgmenClient, key: tuple[int, int]) -> None:
        ann = self.announcements.get(key)
        if ann is None:
            return
        mark = (key[0], key[1], ann.schema_id)
        if mark not in c.announced:
            c.announced.add(mark)
            c.ws.send_binary(ann.raw, keep=True)

    def on_data(self, data: bytes, env: wire.Envelope, payload: bytes, layout: schema.Layout | None) -> None:
        now = time.monotonic()
        big, short, notice = is_big(env.schema_id), [], ""
        with self.lock:
            for c in self.agmen:
                max_hz = c.wants(env.topic_id)
                if max_hz is None:
                    continue
                summary = big and c.wants_summary(env.topic_id)
                if summary:
                    max_hz = min(max_hz or SUMMARY_HZ, SUMMARY_HZ)
                key = (env.topic_id, env.source_id)
                if max_hz > 0:
                    # Con margen: una cámara a 30 fps y max_hz = 30 debe pasar entera aunque un
                    # cuadro llegue 2 ms antes que el anterior (si no, se perdería uno de cada dos).
                    last = c.last_sent.get(key)
                    if last is not None and now - last < 0.8 / max_hz:
                        continue
                c.last_sent[key] = now
                self._announce_to(c, key)
                if summary:
                    short.append(c.ws)
                elif c.ws.send_binary(data, key=key):
                    c.sent += 1
                elif len(data) > MAX_DATA and (ann := self.announcements.get(key)) and len(self.too_big) < 100 \
                        and ann.topic not in self.too_big:
                    self.too_big.add(ann.topic)
                    notice = too_big_notice(ann.topic, len(data), "al navegador")
                    c.ws.send_text(json.dumps({"op": "error", "msg": notice}))
            if short and layout is not None and (ann := self.announcements.get((env.topic_id, env.source_id))):
                self.summaries.put_locked(ann.topic, layout, env, payload, short)
            self.foxglove.data_locked(env, payload, layout)
        if notice:
            self.panel.logs.add("agmen", f"panel: {notice}", "agmen")

    # ------------------------------------------------------------------
    # Conexiones
    # ------------------------------------------------------------------
    def serve(self, ws: WebSocket, protocol: str | None, peer: str) -> None:
        """Atiende una conexión hasta que se cierra (corre en el hilo de esa petición HTTP)."""
        ws.waiting = self.waiting              # antes de mandar nada
        try:
            if protocol == FOXGLOVE_PROTOCOL:
                self._serve_foxglove(ws, peer)
            else:
                self._serve_agmen(ws, peer)
        finally:
            ws.wait_closed()               # al volver se cierra el socket: antes tiene que salir el motivo del cierre
            if ws.too_big:
                self.panel.logs.add("agmen", f"panel: cerré la conexión de {peer}: {ws.too_big} bytes (no se leyó)",
                                    "agmen")

    def _serve_agmen(self, ws: WebSocket, peer: str) -> None:
        c = AgmenClient(ws, peer)
        ws.on_slow = lambda *a: self._slow(c, *a)
        ws.on_mute = lambda: self._mute(c, lambda text: {"op": "error", "msg": text})
        ws.send_text(json.dumps({"op": "hello", "protocol": AGMEN_PROTOCOL, "version": __version__,
                                 "robot": self.panel.robot_name, "session": self.session}))
        ws.send_text(self._state(self._state_json(), ws), ping=True)
        lines, _ = self.panel.logs.since(0)
        if lines:
            ws.send_text(json.dumps({"op": "logs", "lines": lines[-INITIAL_LOGS:]}))
        with self.lock:
            self.agmen.append(c)
        try:
            while (msg := ws.recv()) is not None:
                if isinstance(msg, bytes):
                    err = ("el panel no acepta mensajes binarios: manda JSON como texto, ej. "
                           "{\"op\": \"teleop\", \"left\": 0.5, \"right\": 0.5} (no se hizo nada)")
                    self.log_rejected(c.rejects, c.peer, err)
                else:
                    err = self._agmen_op(c, msg)
                if err:
                    ws.send_text(json.dumps({"op": "error", "msg": err}))
        finally:
            with self.lock:
                self.agmen.remove(c)
                self.total_dropped += ws.dropped
            if c.teleop_at:
                self._stop_driving(c, "se cerró la conexión con el navegador")
            ws.close()

    def _slow(self, c: AgmenClient, key: tuple[int, int], size: int, took: float, wait: float) -> None:
        """La red de este navegador no alcanza para un topic: se le dice a él, que es quien no lo ve."""
        with self.lock:
            ann = self.announcements.get(key)
        if ann:
            c.ws.send_text(json.dumps({"op": "error", "topic": ann.topic,
                                       "msg": slow_notice(ann.topic, ann.schema_id, size, took, wait)}))

    def _mute(self, c: AgmenClient | FoxgloveClient, message) -> None:
        """Un cliente que no contesta los pings: casi siempre un script, porque los navegadores contestan solos."""
        text = ("no contestas los pings del WebSocket, y sin eso no se sabe si ya te llegó lo anterior: no te mando mensajes "
                f"de {BIG >> 10} KiB o más (imágenes, nubes) hasta que contestes. Lee la conexión sin parar y contesta cada "
                "ping con un pong que traiga los mismos bytes (RFC 6455 §5.5.3; las librerías de WebSocket lo hacen solas)")
        c.ws.send_text(json.dumps(message(text)))
        with self.lock:
            again = c.peer in self.mute or len(self.mute) >= 100
            self.mute.add(c.peer)
        if not again:
            self.panel.logs.add("agmen", f"panel: a {c.peer}: {text}", "agmen")

    def _stop_driving(self, c: AgmenClient, why: str) -> None:
        c.teleop_at = 0.0
        if self.panel.teleop:
            # Primero el aviso y luego el alto: quien ya recibió el alto también
            # ve por qué (antes, en una máquina lenta, el log llegaba después).
            self.panel.logs.add("agmen", f"panel: {why} ({c.peer}) mientras manejaba → ALTO", "agmen")
            self.panel.teleop.send(0.0, 0.0)

    def log_rejected(self, rejects: RejectLog, peer: str, err: str) -> None:
        """Deja en los logs del panel que se rechazó un comando de manejo (o un mensaje ilegible o binario, que
        un navegador nunca manda): el primero de cada cliente y luego como mucho uno por segundo. Para un
        RejectLog que solo usa un hilo (el de una conexión WebSocket)."""
        self.log_reject_line(peer, rejects.note(self.clock()), err)

    def log_reject_line(self, peer: str, n: int, err: str) -> None:
        """La línea del aviso, si RejectLog.note() dijo que toca (n > 0)."""
        if n:
            more = f" ({n} rechazados desde el aviso anterior)" if n > 1 else ""
            self.panel.logs.add("agmen", f"panel: rechacé lo que mandó {peer}{more}: {err}", "agmen")

    def _agmen_op(self, c: AgmenClient, text: str) -> str | None:
        try:
            m = client_json(text)
        except ClientError as e:
            err = f"mensaje rechazado entero (no se hizo nada ni se mandó nada al robot): {e}"
            self.log_rejected(c.rejects, c.peer, err)
            return err
        if not isinstance(m, dict) or "op" not in m:
            return "mensaje inválido: se espera JSON con 'op'"
        op = m["op"]
        if op in ("subscribe", "unsubscribe"):
            topic = m.get("topic")
            if isinstance(topic, str) and len(topic) > MAX_NAME:
                return f"nombre de topic inválido {show_value(topic)}: demasiado largo"
            try:
                hubproto.check_topic(topic if isinstance(topic, str) else "", allow_wildcard=True)
            except hubproto.ProtocolError as e:
                return str(e)
            key = "*" if topic == "*" else wire.topic_id(topic)
            with self.lock:
                if op == "unsubscribe":
                    c.subs.pop(key, None)
                    c.summary.discard(key)
                    return None
                try:
                    max_hz = client_number(m.get("max_hz", 0), "max_hz")
                except ClientError as e:
                    return f"{e} (0 = sin límite)"
                if not 0 <= max_hz <= MAX_HZ_LIMIT:
                    return f"max_hz fuera de rango (0 a {MAX_HZ_LIMIT:g})"
                new = key not in c.subs          # cambiar max_hz o summary no es pedirlo otra vez
                c.subs[key] = max_hz
                (c.summary.add if m.get("summary") is True else c.summary.discard)(key)
                for akey in list(self.announcements):
                    if key == "*" or akey[0] == key:
                        self._announce_to(c, akey)
                        if new:
                            c.ws.retry(akey)
            return None
        if op == "teleop":
            if self.panel.teleop is None:
                return "teleoperación no configurada ([web.teleop] en robot.toml, o agmen web --teleop)"
            try:
                left, right = self.panel.teleop.send_client(m)
            except ClientError as e:
                self.log_rejected(c.rejects, c.peer, str(e))
                return str(e)        # no se publicó nada y el hombre muerto sigue como estaba (teleop_at igual)
            c.teleop_at = time.monotonic() if (left, right) != (0.0, 0.0) else 0.0
            return None
        if op == "command":
            # Un mando del panel (RFC 0012): el navegador pide un botón o unos campos; el
            # panel arma el mensaje. Si el navegador se calla, no se manda nada más.
            return self.panel.command(m.get("id"), m.get("button"), m.get("fields"), m.get("base"))
        if op == "clock":
            return self.panel.clock_action(str(m.get("action", "")), m.get("value"))
        if op == "record":
            return self.panel.record_action(str(m.get("action", "")))
        if op == "node":
            if self.panel.launcher is None:
                return "este panel no administra nodos (usa 'agmen run')"
            name, action = m.get("name", ""), m.get("action", "")
            if not isinstance(name, str) or not isinstance(action, str) or max(len(name), len(action)) > MAX_NAME:
                return (f"node: name y action son textos cortos (llegó name={show_value(name)}, "
                        f"action={show_value(action)})")
            return self.panel.launcher.action(name, action)
        return f"operación desconocida {show_value(op)}"

    def _serve_foxglove(self, ws: WebSocket, peer: str) -> None:
        f = FoxgloveClient(ws, peer)
        ws.on_slow = lambda *a: self.foxglove.slow(f, *a)
        ws.on_mute = lambda: self._mute(f, lambda text: {"op": "status", "level": 1, "message": text})
        ws.send_text(json.dumps({"op": "serverInfo", "name": f"agmen {__version__}", "capabilities": [],
                                 "supportedEncodings": ["json"], "sessionId": self.session,
                                 "metadata": {"robot": self.panel.robot_name or "", "agmen": __version__}}),
                     ping=True)              # hasta que conteste uno, no se le manda nada grande
        self.foxglove.connect(f)
        self.panel.logs.add("agmen", f"panel: se conectó un visor Foxglove ({peer}), solo lectura", "agmen")
        try:
            while (msg := ws.recv()) is not None:
                if isinstance(msg, bytes):
                    continue        # no anunciamos clientPublish: ignoramos lo binario
                err = self._fox_op(f, msg)
                if err:
                    ws.send_text(json.dumps({"op": "status", "level": 1, "message": err}))
        finally:
            self.foxglove.disconnect(f)
            with self.lock:
                self.total_dropped += ws.dropped
            ws.close()

    def _fox_op(self, f: FoxgloveClient, text: str) -> str | None:
        try:
            m = client_json(text)
        except ClientError as e:
            return f"mensaje inválido: {e}"
        if not isinstance(m, dict) or "op" not in m:
            return "mensaje inválido: se espera JSON con 'op'"
        op = m["op"]
        is_id = lambda v: type(v) is int and 0 <= v < 1 << 32   # noqa: E731  (u32 en el protocolo de Foxglove)
        if op == "subscribe":
            subs = m.get("subscriptions", [])
            if not isinstance(subs, list) or not all(isinstance(s, dict) for s in subs):
                return "subscribe: 'subscriptions' debe ser una lista de {id, channelId}"
            if not all(is_id(s.get("id")) for s in subs):
                return "subscribe: cada 'id' debe ser un entero de 0 a 4294967295"
            bad = [s.get("channelId") for s in subs if not is_id(s.get("channelId"))]
            unknown, repeated = self.foxglove.subscribe(f, [(s["id"], s["channelId"]) for s in subs
                                                            if is_id(s.get("channelId"))])
            errs = [f"canales desconocidos: {show_value(bad + unknown, 80)}"] if bad or unknown else []
            if repeated:
                errs.append(f"ignoré {repeated} suscripciones repetidas: es una por canal, y cada una con su propio id "
                            f"(cancela la anterior con unsubscribe)")
            return "; ".join(errs) or None
        if op == "unsubscribe":
            sids = m.get("subscriptionIds", [])
            if not isinstance(sids, list) or not all(is_id(s) for s in sids):
                return "unsubscribe: 'subscriptionIds' debe ser una lista de enteros"
            self.foxglove.unsubscribe(f, sids)
            return None
        return f"Agmen todavía no soporta {show_value(op)} desde Foxglove (por ahora es solo lectura)"

    # ------------------------------------------------------------------
    # Estado y logs (un hilo para todos los clientes)
    # ------------------------------------------------------------------
    def info(self) -> dict:
        with self.lock:
            return {"clients": len(self.agmen), "foxglove": len(self.fox),
                    "dropped": self.total_dropped + self.foxglove.skipped + sum(c.ws.dropped for c in self.agmen + self.fox),
                    "foxglove_notices": self.foxglove.notices.total}      # cuántas veces, no cuántos avisos

    def _state_json(self) -> str:
        return json.dumps({"op": "state", **self.panel.state()})

    @staticmethod
    def _state(text: str, ws: WebSocket) -> str:
        """El estado, con cuánto tarda en llegarle lo que se le manda (`late_ms`), para que la página lo diga."""
        return f'{text[:-1]}, "late_ms": {ws.late_s() * 1000:.0f}}}'

    def _full(self) -> None:
        """¿No cupo algo grande por lo que esperan todas las conexiones juntas? Se dice, y otra vez si se arregló y volvió."""
        refused, self.waiting.refused = self.waiting.refused, 0
        with self.lock:
            self.notices.once("memoria", "" if not refused else
                f"hay {self.waiting.limit >> 20} MB esperando a navegadores o Foxglove que no leen (red lenta, o una pestaña "
                f"dormida): no guardo más mensajes grandes (imágenes, nubes) hasta que haya lugar; lo chico sigue "
                f"llegando. Cierra las páginas que no uses")

    def ticker(self, stop: threading.Event) -> None:
        _, log_idx = self.panel.logs.since(10**18)
        next_state = 0.0
        while not stop.wait(LOGS_EVERY_S):
            with self.lock:
                clients = list(self.agmen)
            self._full()
            lines, log_idx = self.panel.logs.since(log_idx)
            if lines and clients:
                msg = json.dumps({"op": "logs", "lines": lines})
                for c in clients:
                    c.ws.send_text(msg)
            now = time.monotonic()
            for c in clients:
                if c.teleop_at and now - c.teleop_at > TELEOP_WATCHDOG_S:
                    self._stop_driving(c, f"sin comandos del navegador en {TELEOP_WATCHDOG_S * 1000:.0f} ms")
            if now >= next_state:
                next_state = now + STATE_EVERY_S
                if clients:
                    msg = self._state_json()
                    for c in clients:
                        c.ws.send_text(self._state(msg, c.ws), ping=True)
