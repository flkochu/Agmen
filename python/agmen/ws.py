"""agmen.ws — WebSocket (RFC 6455) con solo la librería estándar.

Lo usa el panel (`agmen web`, `agmen run`) para hablar con el navegador en los
dos sentidos, y las pruebas como cliente. Solo lo necesario: mensajes de texto
y binarios, fragmentos, ping/pong y cierre. Sin extensiones (no comprime).

La regla 12 de Agmen (paralelo entre nodos) también aplica aquí: **mandar
nunca bloquea**. Cada conexión tiene su propio hilo de escritura y una cola
acotada. Si el navegador no da abasto (un celular con mala señal), se
descartan *datos* (se cuentan) en vez de frenar al puente o a los demás
navegadores. Los mensajes de control (JSON) van primero y no se descartan.

Lo grande (desde BIG: una imagen, una nube) sale al final y sin estorbar. Por un WebSocket no se puede colar un mensaje
en medio de otro, así que lo chico siempre espera a que termine el grande que va saliendo: con una imagen de 6 MB y una
red de 5 MB/s, más de un segundo. Por eso el servidor:

- manda un ping antes y otro después de cada grande. Entre un pong y el otro pasa lo que tardó en transmitirse, sin
  contar la latencia. Es la única medida que sirve en todas partes: el sistema puede aceptar megas que el otro no ha
  leído (en Windows, el mensaje entero);
- con eso calcula la velocidad, y deja en camino lo que se transmite en WINDOW_S;
- si uno tardó, descansa otro tanto: la red queda libre la mitad del tiempo para lo chico;
- si uno tarda más de SLOW_S, deja de mandar los de esa clave y lo dice (`on_slow`): esa red no alcanza. Solo cuenta lo
  que tardó uno de tamaño parecido: con un WiFi que varía 30 ms, un JPEG de 100 KB tarda como si la red fuera de 3 MB/s;
- guarda uno solo en espera por clave (por topic), el más nuevo, y salen por turnos;
- a quien no contesta los pings no le manda nada grande, y lo dice (`on_mute`).

Límites conocidos, sin arreglar: un cliente que contesta los pings en desorden (los navegadores no) recibe menos de lo
grande; y con ~80 conexiones que contestaron y luego se durmieron, lo que tienen a medio mandar puede pasar de MAX_WAITING.
"""

from __future__ import annotations

import base64
import hashlib
import os
import socket
import struct
import threading
import time
from collections import deque
from urllib.parse import urlsplit

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
OP_CONT, OP_TEXT, OP_BINARY, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA
MAX_MESSAGE = 1 << 20          # lo más grande que aceptamos recibir (1 MiB)
# Lo más grande que un servidor acepta de un cliente (128 KiB). Leer un JSON no deja correr a los demás hilos de
# Python, y con 20 clientes mandando basura de 1 MiB el alto de la teleoperación salía al doble o más de su tiempo.
# Lo más grande que se necesita: un Foxglove que pide 2000 topics de una vez, 82 KB con los números más largos.
MAX_CLIENT_MESSAGE = 128 << 10
MAX_QUEUE_BYTES = 4 << 20      # datos pendientes por conexión antes de descartar
MAX_DATA = (64 << 20) + 1024   # lo más grande que se manda: un mensaje de Agmen (64 MiB, RFC 0008) con su sobre
BIG = 64 << 10                 # desde aquí un mensaje es grande: espera aparte, y no se copia
# Lo grande que puede ir en camino, sin que el navegador haya dicho que llegó: lo que se transmite en WINDOW_S, porque eso
# es lo que espera lo chico. Siempre cabe uno. FIRST_FLIGHT: mientras no se sabe la velocidad.
WINDOW_S = 0.1
FIRST_FLIGHT, MAX_FLIGHT = 512 << 10, 8 << 20
# Los tiempos se miden con perf_counter: en Windows, hasta Python 3.12, monotonic avanza a saltos de 15.6 ms.
SLOW_S = 0.4                   # si uno grande tarda más en llegar, atrasa todo lo demás
REST_FROM_S = 0.05             # si tardó más que esto, el siguiente espera otro tanto
# Uno que tardó de más: la primera vez puede ser un tropiezo del WiFi, y se prueba otra vez en STUMBLE_S. Si se repite, o
# tardó más de HOPELESS_S, es la red: se dice, y se espera SLOW_REST veces lo que tardó (probar no atrasa más del 2 % del
# tiempo). Mientras, otra clave que por eso mismo tardaría más de HOPELESS_S ni se intenta. La pausa termina antes si lo
# demás, sumado, demuestra que ya cabe, o si alguien se vuelve a suscribir (`retry`).
HOPELESS_S = 1.0
PROOF = 8 << 20                # cuánto de lo último que llegó se suma para eso
STUMBLE_S, SLOW_REST, MAX_SLOW_WAIT_S = 1.0, 50, 600.0
STUCK_S = 1.0                  # sin respuesta en este tiempo, más la latencia: no se le guarda nada grande a quien no lee
MUTE_S = 5.0                   # sin contestar los pings en este tiempo, más 10 veces lo que tarde lo que va en camino: se dice
MUTE_PACE = 1e-6               # y si no se sabe cuánto tarda: 1 MB/s
MAX_WAITING = 128 << 20        # lo que esperan todas las conexiones juntas, antes de tirar lo grande
MAX_CONTROL = 1000             # mensajes de control pendientes: más = cliente atorado, se cierra


class WebSocketError(Exception):
    pass


class MessageTooBig(WebSocketError):
    """Llegó un mensaje más grande que el máximo: `unread` bytes siguen sin leer."""

    def __init__(self, text: str, unread: int) -> None:
        super().__init__(text)
        self.unread = unread


def accept_key(key: str) -> str:
    """Sec-WebSocket-Accept para un Sec-WebSocket-Key (RFC 6455 §4.2.2)."""
    return base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()


def frame_size(n: int, mask: bool = False) -> int:
    """Lo que mide el frame de un payload de n bytes, sin armarlo."""
    return n + (2 if n < 126 else 4 if n < 1 << 16 else 10) + (4 if mask else 0)


def _frame_head(opcode: int, n: int, mask: bool = False) -> bytes:
    head = bytearray([0x80 | opcode])
    mbit = 0x80 if mask else 0
    if n < 126:
        head.append(mbit | n)
    elif n < 1 << 16:
        head.append(mbit | 126)
        head += struct.pack("!H", n)
    else:
        head.append(mbit | 127)
        head += struct.pack("!Q", n)
    return bytes(head)


def encode_frame(opcode: int, payload: bytes, mask: bool = False) -> bytes:
    """Un frame completo (FIN=1). Los clientes enmascaran; los servidores no."""
    head = _frame_head(opcode, len(payload), mask)
    if not mask:
        return head + payload
    key = os.urandom(4)
    return head + key + _xor(payload, key)


def _xor(data: bytes, key: bytes) -> bytes:
    if not data:
        return b""
    k = (key * (len(data) // 4 + 1))[: len(data)]
    return (int.from_bytes(data, "little") ^ int.from_bytes(k, "little")).to_bytes(len(data), "little")


def _read_exact(rfile, n: int) -> bytes:
    data = rfile.read(n)
    if data is None or len(data) < n:
        raise ConnectionError("se cerró la conexión")
    return data


def read_frame(rfile, require_mask: bool, max_message: int = MAX_MESSAGE,
               before: int = 0) -> tuple[bool, int, bytes]:
    """Lee un frame: (fin, opcode, payload ya desenmascarado). `before`: lo que ya llegó de este mensaje en otros
    fragmentos. Si con este frame pasa de `max_message`: MessageTooBig, sin leerlo."""
    b0, b1 = _read_exact(rfile, 2)
    if b0 & 0x70:
        raise WebSocketError("bits reservados en uso (no negociamos extensiones)")
    fin, opcode, masked, n = bool(b0 & 0x80), b0 & 0x0F, bool(b1 & 0x80), b1 & 0x7F
    if masked != require_mask:
        raise WebSocketError("el cliente debe enmascarar sus frames" if require_mask
                             else "el servidor no debe enmascarar sus frames")
    if n == 126:
        n = struct.unpack("!H", _read_exact(rfile, 2))[0]
    elif n == 127:
        n = struct.unpack("!Q", _read_exact(rfile, 8))[0]
    if opcode >= 0x8 and (n > 125 or not fin):
        raise WebSocketError("frame de control inválido")
    if opcode < 0x8 and before + n > max_message:
        raise MessageTooBig(f"mensaje de {before + n} bytes: el máximo es {max_message}", n + (4 if masked else 0))
    key = _read_exact(rfile, 4) if masked else b""
    payload = _read_exact(rfile, n) if n else b""
    return fin, opcode, _xor(payload, key) if masked else payload


class Waiting:
    """Lo que esperan todas las conexiones de un panel. Si pasa de `limit`, lo grande no cabe, salvo uno por cada conexión que
    sí contesta: las que no leen no le quitan la cámara a nadie. Lo chico, siempre (cada conexión tiene su tope). Un
    mensaje que esperan varias se cuenta una vez: es la misma memoria."""

    def __init__(self, limit: int = MAX_WAITING) -> None:
        self.limit = limit
        self.bytes = 0
        self.refused = 0                         # cuántos grandes no cupieron
        self._lock = threading.Lock()
        self._big: dict[int, int] = {}           # id(datos) → en cuántas conexiones espera (y por eso sigue vivo)

    def small(self, n: int) -> None:
        with self._lock:
            self.bytes += n

    def take(self, data, first: bool) -> bool:
        """`first`: es el único de una conexión que contesta."""
        with self._lock:
            users = self._big.get(id(data), 0)
            if not users:
                if self.bytes + len(data) > self.limit and not first:
                    self.refused += 1
                    return False
                self.bytes += len(data)
            self._big[id(data)] = users + 1
            return True

    def give(self, data) -> None:
        with self._lock:
            self._big[id(data)] -= 1
            if not self._big[id(data)]:
                del self._big[id(data)]
                self.bytes -= len(data)


class WebSocket:
    """Una conexión ya establecida (después del handshake).

    - `recv()` lee el siguiente mensaje (texto → str, binario → bytes) y
      responde solo los ping. Devuelve None cuando la conexión se cierra.
      Uno más grande que `max_message` cierra la conexión (código 1009) sin
      leerlo, y `too_big` dice cuánto medía.
    - `send_text()` / `send_binary()` nunca bloquean: encolan y el hilo de
      escritura manda. `send_binary` devuelve False si el mensaje no se va a
      mandar: la cola estaba llena, mide más de MAX_DATA, o es grande y la red
      no alcanza. `dropped` cuenta los descartados, también los grandes que
      esperaban cuando llegó otro más nuevo de su clave.
    - Lo grande necesita que alguien lea la conexión (`recv`): ahí llega el pong
      que dice que ya se puede mandar otro."""

    def __init__(self, sock: socket.socket, rfile, client: bool = False,
                 max_queue_bytes: int = MAX_QUEUE_BYTES, max_message: int = MAX_MESSAGE) -> None:
        self.sock = sock
        self.rfile = rfile
        self.client = client
        self.max_queue_bytes = max_queue_bytes
        self.max_message = max_message
        self.too_big = ""
        self.dropped = 0
        self.closed = False
        self.protocol: str | None = None
        self._control: deque[bytes] = deque()
        self._data: deque[tuple] = deque()       # lo chico: (el frame, desde cuándo espera)
        self._queued = 0                         # lo que mide lo de _data
        self._bigs: dict = {}                    # lo grande: clave → (cabeza, datos); el más nuevo de cada una
        self._turn: dict = {}                    # clave → el ping de su último grande: le toca a la que más ha esperado
        self._pings: deque[tuple] = deque()      # los que no han contestado: (número, cuándo salió, clave, bytes del grande)
        self._last_ping = 0
        self._flying = 0                         # bytes de los grandes que van en camino
        self._answered = 0.0                     # cuándo llegó la última respuesta (0: nunca ha contestado)
        self._round_trip = 0.0                   # cuánto tardó
        self._pace = 0.0                         # segundos por byte (0: no se sabe). Con mensajes chicos, exagera
        self._proof = (0, 0.0)                   # desde la última pausa: (bytes que llegaron, segundos que tardaron)
        self._rest_until = 0.0
        self._slow: dict = {}                    # clave → (veces seguidas, hasta cuándo, bytes, segundos que tardó)
        # Los llama el hilo de escritura, sin candados: on_slow(clave, bytes, segundos que tarda, segundos hasta otra
        # prueba), y on_mute() una vez, si no contesta los pings.
        self.on_slow = lambda key, size, took, wait: None
        self.on_mute = lambda: None
        self._told_mute = False
        self._news: deque[tuple] = deque()       # lo que falta decir: (función, argumentos)
        self.waiting = Waiting()                 # el panel le pone a todas el mismo
        self._cv = threading.Condition()
        self._writer = threading.Thread(target=self._write_loop, daemon=True, name="ws-writer")
        self._writer.start()

    # --- mandar ---
    def _frame(self, opcode: int, payload: bytes) -> bytes:
        return encode_frame(opcode, payload, mask=self.client)

    def send_text(self, text: str, ping: bool = False) -> None:
        """ping=True: con un ping detrás, para saber cuánto tarda en llegar (late_s)."""
        self._push_control(self._frame(OP_TEXT, text.encode("utf-8")), ping)

    def _ping(self, key=None, n: int = 0) -> bytes:
        self._last_ping += 1
        self._pings.append((self._last_ping, time.perf_counter(), key, n))
        return self._frame(OP_PING, struct.pack("!Q", self._last_ping))

    def send_binary(self, data: bytes, keep: bool = False, head: bytes = b"", key=None) -> bool:
        """keep=True: va con los mensajes de control (nunca se descarta y sale
        antes que los datos). Para lo que el navegador NECESITA, como el
        anuncio de un esquema: sin él no podría decodificar nada de ese topic.

        `head`: lo que va antes de `data` en el mismo mensaje. Uno grande no se copia (con varios navegadores serían
        cientos de MB/s): quien lo manda ya no debe cambiarlo. `key`: de qué es (un topic): de lo grande espera solo el
        más nuevo de cada clave."""
        if keep:
            self._push_control(self._frame(OP_BINARY, head + data))
            return not self.closed
        n = len(head) + len(data)
        big = n >= BIG and not self.client
        size = frame_size(n, self.client)
        # Primero se ve si cabe: armar el frame copia el payload, y con un
        # navegador que no lee serían MB/s de copias a la basura.
        with self._cv:
            if not (self._takes(key, n) if big else self._queued + size <= self.max_queue_bytes) \
                    or n > MAX_DATA or self.closed:
                self.dropped += not self.closed
                return False
        frame = None if big else self._frame(OP_BINARY, head + data if head else data)
        with self._cv:
            if self.closed:
                return False
            if key in self._bigs and (big or key is not None):       # ya llegó uno más nuevo
                self._forget_big(key)
                self.dropped += 1
            if big:
                # Si no caben juntos, se queda el que lleva más sin mandar: dos cámaras a la vez van por turnos.
                turn = self._turn.get(key, 0)
                for k in [k for k in self._bigs if self._turn.get(k, 0) > turn]:
                    if self._waiting_bytes() + n > self.max_queue_bytes:
                        self._forget_big(k)
                        self.dropped += 1
                if self._bigs and self._waiting_bytes() + n > self.max_queue_bytes \
                        or not self.waiting.take(data, bool(self._answered) and not self._bigs and not self._flying):
                    self.dropped += 1
                    return False
                self._bigs[key] = (_frame_head(OP_BINARY, n) + head, data)
            else:
                self._queued += size
                self.waiting.small(size)
                self._data.append((frame, time.perf_counter()))
            self._cv.notify()
        return True

    def takes(self, key, n: int) -> bool:
        """¿Vale la pena preparar un mensaje de n bytes? No, si es grande y la red de este cliente no alcanza, o no lee."""
        with self._cv:
            return not self.closed and (n < BIG or self._takes(key, n))

    def _takes(self, key, n: int) -> bool:
        now = time.perf_counter()
        if not self._answered and not self._pings:      # antes de mandarle nada grande, que conteste un ping
            self._control.append(self._ping())
            self._cv.notify()
        quiet = now - max(self._pings[0][1], self._answered) if self._pings else 0.0
        if quiet > MUTE_S + 10 * self._flying * (self._pace or MUTE_PACE) and not self._told_mute:
            self._told_mute = True
            self._tell(self.on_mute)
        if quiet > STUCK_S + min(self._round_trip, MUTE_S):
            for k in list(self._bigs):           # ya son viejos
                self._forget_big(k)
                self.dropped += 1
            return False
        if key not in self._slow:
            for _, until, size, took in self._slow.values():
                if now < until and size * 2 >= n and n * took / size > HOPELESS_S:
                    self._too_slow(key, n, n * took / size, now)
                    return False
            return True
        _, until, size, took = self._slow[key]
        done, spent = self._proof
        return now >= until or n * took <= size * SLOW_S or done * 2 >= n and n * spent <= done * SLOW_S

    def retry(self, key) -> None:
        """Alguien pidió esto otra vez: se intenta, aunque la red no alcanzara hace poco."""
        with self._cv:
            if self._slow:
                self._slow[key] = (self._slow.get(key, (0,))[0], 0.0, 1, 0.0)

    def forget(self, key) -> None:
        """Esa clave ya no se usa."""
        with self._cv:
            self._slow.pop(key, None)
            self._turn.pop(key, None)

    def _too_slow(self, key, n: int, took: float, now: float) -> None:
        times = self._slow.get(key, (0,))[0] + 1
        stumble = times == 1 and (took <= HOPELESS_S or 0 < n * self._pace <= SLOW_S)
        wait = STUMBLE_S if stumble else min(SLOW_REST * took, MAX_SLOW_WAIT_S)
        self._slow[key] = (times, now + wait, n, took)
        self._proof = (0, 0.0)
        if key in self._bigs:
            self._forget_big(key)
            self.dropped += 1
        if not stumble:
            self._tell(self.on_slow, key, n, took, wait)

    def _tell(self, *news) -> None:
        self._news.append(news)
        self._cv.notify()

    def _waiting_bytes(self) -> int:
        return sum(len(d) for _, d in self._bigs.values())

    def _forget_big(self, key) -> None:
        self.waiting.give(self._bigs.pop(key)[1])

    def _forget_all(self) -> None:
        self._data.clear()
        self.waiting.small(-self._queued)
        self._queued = 0
        for key in list(self._bigs):
            self._forget_big(key)

    def _push_control(self, frame: bytes, ping: bool = False) -> None:
        with self._cv:
            if self.closed:
                return
            if len(self._control) >= MAX_CONTROL:
                # El navegador no lee ni los mensajes de control: está colgado.
                self.closed = True
                self._cv.notify()
                return
            if ping and len(self._pings) < 100:  # si no contesta ninguno, no se juntan más
                frame += self._ping()
            self._control.append(frame)
            self._cv.notify()

    def queued_bytes(self) -> int:
        with self._cv:
            return self._queued + self._waiting_bytes()

    def late_s(self) -> float:
        """Cuánto tarda en llegar lo chico: desde hace cuánto espera lo más viejo, o lo que tardó el último ping en
        volver. Un solo reloj, el de aquí."""
        with self._cv:
            old = [x[0][1] for x in (self._data, self._pings) if x]
            return max(self._round_trip, time.perf_counter() - min(old)) if old else self._round_trip

    def _big_wait(self) -> float | None:
        """Cuánto falta para mandar lo grande que sigue. None: hay que esperar una respuesta, o no hay nada."""
        if not self._bigs or not self._answered:
            return None
        window = min(WINDOW_S / self._pace, MAX_FLIGHT) if self._pace else FIRST_FLIGHT
        if self._flying and self._flying + len(self._bigs[self._next()][1]) > window:
            return None
        return max(0.0, self._rest_until - time.perf_counter())

    def _next(self):
        return min(self._bigs, key=lambda k: self._turn.get(k, 0))

    def _write_loop(self) -> None:
        while True:
            big = None
            while self._news:
                tell, *args = self._news.popleft()
                tell(*args)
            with self._cv:
                while not (self.closed or self._control or self._data or self._news) and (wait := self._big_wait()) != 0:
                    self._cv.wait(wait)
                if self._control:
                    parts = (self._control.popleft(),)
                elif self.closed:
                    break
                elif self._data:
                    parts = (self._data.popleft()[0],)
                    self._queued -= len(parts[0])
                    self.waiting.small(-len(parts[0]))
                elif self._news:
                    continue
                else:
                    key = self._next()
                    head, big = self._bigs.pop(key)
                    self._flying += len(big)
                    parts = (self._ping() + head, big, self._ping(key, len(big)))
                    self._turn[key] = self._last_ping
            try:
                for part in parts:
                    self.sock.sendall(part)
            except OSError:
                with self._cv:
                    self.closed = True
                break
            finally:
                if big is not None:
                    self.waiting.give(big)
            if parts[0][0] & 0x0F == OP_CLOSE:
                break
            del parts, big                       # que esperar lo siguiente no guarde el mensaje anterior
        with self._cv:
            self._forget_all()
        self._shutdown_socket()

    def _pong(self, payload: bytes) -> None:
        """El navegador recibió todo hasta ese ping."""
        number, now = int.from_bytes(payload, "big"), time.perf_counter()
        with self._cv:
            if len(payload) != 8 or number > self._last_ping:
                return                           # no es de un ping nuestro (RFC 6455 permite mandar pongs sueltos)
            before = self._answered              # un pong puede contestar varios pings (RFC 6455 §5.5.3)
            while self._pings and self._pings[0][0] <= number:
                _, sent, key, n = self._pings.popleft()
                self._round_trip = now - sent
                took = max(now - max(sent, before), 1e-6)              # desde el pong del ping que iba antes
                self._answered = now
                if not n:
                    continue
                self._flying -= n
                done, spent = self._proof if self._proof[0] < PROOF else (self._proof[0] // 2, self._proof[1] / 2)
                self._proof = (done + n, spent + took)
                if took > SLOW_S:
                    self._too_slow(key, n, took, now)
                else:
                    self._slow.pop(key, None)
                # Promediado: una respuesta que llegó junto con la anterior no quiere decir que la red es infinita.
                self._pace = 0.7 * self._pace + 0.3 * took / n if self._pace else took / n
                if took > REST_FROM_S:
                    self._rest_until = now + min(took, 1.0)
            self._cv.notify()

    def _shutdown_socket(self) -> None:
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        if self.client:   # del lado del servidor, el socket lo cierra http.server al terminar la petición
            for f in (self.rfile, self.sock):
                try:
                    f.close()
                except OSError:
                    pass

    # --- recibir ---
    def recv(self) -> str | bytes | None:
        parts: list[bytes] = []
        kind = None
        size = 0
        while True:
            try:
                fin, opcode, payload = read_frame(self.rfile, not self.client, self.max_message, size)
            except (OSError, ConnectionError, ValueError):
                self._mark_closed()
                return None
            except MessageTooBig as e:
                self.too_big = str(e)
                self._discard(e.unread)
                self.close(1009, self.too_big)
                return None
            except WebSocketError:
                self.close(1002, "error de protocolo")
                return None
            if opcode == OP_PING:
                self._push_control(self._frame(OP_PONG, payload))
                continue
            if opcode == OP_PONG:
                self._pong(payload)
                continue
            if opcode == OP_CLOSE:
                code = struct.pack("!H", 1000) if len(payload) < 2 else payload[:2]
                self._push_control(self._frame(OP_CLOSE, code))
                self._mark_closed(after_queue=True)
                return None
            if opcode in (OP_TEXT, OP_BINARY):
                if kind is not None:
                    self.close(1002, "mensaje nuevo antes de terminar el anterior")
                    return None
                kind = opcode
            elif opcode == OP_CONT:
                if kind is None:
                    self.close(1002, "continuación sin mensaje")
                    return None
            else:
                self.close(1002, "opcode desconocido")
                return None
            parts.append(payload)
            size += len(payload)
            if fin:
                data = b"".join(parts)
                if kind == OP_BINARY:
                    return data
                try:
                    return data.decode("utf-8")
                except UnicodeDecodeError:
                    self.close(1007, "texto que no es UTF-8")
                    return None

    def _discard(self, n: int) -> None:
        """Tira lo que falta del mensaje, sin guardarlo (hasta MAX_MESSAGE): cerrar con bytes sin leer manda un
        RST, que puede borrarle al cliente el código y el motivo del cierre."""
        n = min(n, MAX_MESSAGE)
        try:
            while n > 0 and (block := self.rfile.read(min(n, 1 << 16))):
                n -= len(block)
        except (OSError, ValueError):
            pass

    def _mark_closed(self, after_queue: bool = False) -> None:
        with self._cv:
            if after_queue:
                # El hilo de escritura manda lo de control pendiente (el close) y termina.
                self._forget_all()
            self.closed = True
            self._cv.notify()

    def close(self, code: int = 1000, reason: str = "") -> None:
        frame = self._frame(OP_CLOSE, struct.pack("!H", code) + reason.encode("utf-8")[:120])
        with self._cv:
            if self.closed:
                return
            self._forget_all()
            self._control.append(frame)
            self.closed = True
            self._cv.notify()

    def wait_closed(self, timeout: float = 2.0) -> None:
        self._writer.join(timeout)


# ---------------------------------------------------------------------------
# Servidor: el handshake dentro de un BaseHTTPRequestHandler
# ---------------------------------------------------------------------------

def is_upgrade(headers) -> bool:
    return (headers.get("Upgrade", "").lower() == "websocket"
            and "upgrade" in headers.get("Connection", "").lower())


def offered_protocols(headers) -> list[str]:
    """Los subprotocolos que pide el cliente (Sec-WebSocket-Protocol), en orden."""
    raw = ",".join(headers.get_all("Sec-WebSocket-Protocol") or [])
    return [p.strip() for p in raw.split(",") if p.strip()]


def server_handshake(handler, protocol: str | None = None) -> WebSocket | None:
    """Completa el handshake en un BaseHTTPRequestHandler. None si es inválido
    (ya respondió con el error). `protocol`: el subprotocolo elegido (debe ser
    uno de los que ofreció el cliente), o None si el cliente no pidió ninguno."""
    key = handler.headers.get("Sec-WebSocket-Key", "")
    try:
        key_ok = len(base64.b64decode(key, validate=True)) == 16
    except ValueError:
        key_ok = False
    if handler.headers.get("Sec-WebSocket-Version") != "13" or not key_ok:
        handler.send_response(400)
        handler.send_header("Sec-WebSocket-Version", "13")
        handler.send_header("Content-Length", "0")
        handler.end_headers()
        return None
    handler.send_response(101, "Switching Protocols")
    handler.send_header("Upgrade", "websocket")
    handler.send_header("Connection", "Upgrade")
    handler.send_header("Sec-WebSocket-Accept", accept_key(key))
    if protocol:
        handler.send_header("Sec-WebSocket-Protocol", protocol)
    handler.end_headers()
    handler.wfile.flush()
    handler.close_connection = True
    return WebSocket(handler.connection, handler.rfile, max_message=MAX_CLIENT_MESSAGE)


# ---------------------------------------------------------------------------
# Cliente (para pruebas y scripts): agmen.ws.connect("ws://127.0.0.1:8080/ws")
# ---------------------------------------------------------------------------

def connect(url: str, headers: dict[str, str] | None = None, timeout: float = 5.0,
            protocols: list[str] | None = None) -> WebSocket:
    parts = urlsplit(url)
    if parts.scheme != "ws":
        raise WebSocketError(f"solo ws:// (sin TLS): {url}")
    host, port = parts.hostname or "127.0.0.1", parts.port or 80
    sock = socket.create_connection((host, port), timeout=timeout)
    key = base64.b64encode(os.urandom(16)).decode()
    path = (parts.path or "/") + (f"?{parts.query}" if parts.query else "")
    lines = [f"GET {path} HTTP/1.1", f"Host: {host}:{port}", "Upgrade: websocket", "Connection: Upgrade",
             f"Sec-WebSocket-Key: {key}", "Sec-WebSocket-Version: 13"]
    if protocols:
        lines.append(f"Sec-WebSocket-Protocol: {', '.join(protocols)}")
    lines += [f"{k}: {v}" for k, v in (headers or {}).items()]
    sock.sendall(("\r\n".join(lines) + "\r\n\r\n").encode())
    rfile = sock.makefile("rb")
    status = rfile.readline().decode("latin-1").strip()
    resp: dict[str, str] = {}
    while (line := rfile.readline().decode("latin-1").strip()):
        k, _, v = line.partition(":")
        resp[k.strip().lower()] = v.strip()
    if not status.startswith("HTTP/1.1 101"):
        sock.close()
        raise WebSocketError(f"el servidor no aceptó el WebSocket: {status}")
    if resp.get("sec-websocket-accept") != accept_key(key):
        sock.close()
        raise WebSocketError("Sec-WebSocket-Accept incorrecto")
    chosen = resp.get("sec-websocket-protocol")
    if protocols and chosen not in protocols:
        sock.close()
        raise WebSocketError(f"el servidor no aceptó ningún subprotocolo de {protocols} (respondió {chosen!r})")
    sock.settimeout(None)
    ws = WebSocket(sock, rfile, client=True)
    ws.protocol = chosen
    return ws
