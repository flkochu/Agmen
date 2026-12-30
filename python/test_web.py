"""El panel por WebSocket (RFC 0002, Agmen 0.6.0).

- agmen.ws: el WebSocket de la librería estándar (vector del RFC 6455,
  fragmentos, ping, y "mandar nunca bloquea").
- El puente: reenvía los bytes de Agmen sin tocarlos, submuestrea (max_hz),
  manda ALTO si el navegador se desconecta mientras maneja.
- Seguridad: clave en modo red, Origin.
- Foxglove: serverInfo, advertise con JSON Schema, messageData en JSON.

    python -m unittest discover -s python
"""

import json
import subprocess
import shutil
import socket
import statistics
import struct
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

from agmen import wire, ws  # noqa: E402
from agmen.panel import MotorCommand, Panel, Teleop  # noqa: E402
from agmen.panel.bridge import client_json  # noqa: E402
from agmen.pubsub import Publisher  # noqa: E402
from puertos_prueba import puerto_libre  # noqa: E402


def red_lenta(prueba, puerto: int, bytes_por_s: float) -> int:
    """Un relevo hacia `puerto` que baja a esa velocidad, con búferes chicos: una red lenta, no un navegador lento."""
    oye = socket.create_server(("127.0.0.1", 0))
    prueba.addCleanup(oye.close)

    def pasar(de, a, ritmo):
        sale = time.monotonic()
        try:
            while (b := de.recv(16 << 10)):
                sale = max(sale, time.monotonic() - 0.02) + len(b) / ritmo
                time.sleep(max(0.0, sale - time.monotonic()))
                a.sendall(b)
        except OSError:
            pass
        for s in (de, a):
            s.close()

    def servir():
        cliente, _ = oye.accept()
        panel = socket.socket()
        panel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 << 10)
        panel.connect(("127.0.0.1", puerto))
        threading.Thread(target=pasar, args=(cliente, panel, 1e9), daemon=True).start()
        pasar(panel, cliente, bytes_por_s)
    threading.Thread(target=servir, daemon=True).start()
    return oye.getsockname()[1]


def recv_all(s: socket.socket) -> str:
    """Toda la respuesta HTTP hasta que el panel cierra (puede llegar en varios pedazos: encabezados y cuerpo)."""
    out = b""
    while chunk := s.recv(65536):
        out += chunk
    return out.decode()


class TestWebSocket(unittest.TestCase):
    def test_accept_key_rfc6455(self):
        # Ejemplo del RFC 6455 §1.3
        self.assertEqual(ws.accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")

    def _pair(self):
        a, b = socket.socketpair()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        server = ws.WebSocket(a, a.makefile("rb"))
        client = ws.WebSocket(b, b.makefile("rb"), client=True)
        return server, client

    def test_ida_y_vuelta_tamaños(self):
        server, client = self._pair()
        for n in (0, 1, 125, 126, 65535, 65536, 300_000):
            data = bytes(range(256)) * (n // 256) + bytes(n % 256)
            client.send_binary(data)
            self.assertEqual(server.recv(), data)
            server.send_text("ñ" * (n // 2))
            self.assertEqual(client.recv(), "ñ" * (n // 2))
        client.close(); server.close(); client.wait_closed(); server.wait_closed()

    def test_frame_size_sin_armar_el_frame(self):
        """send_binary ve si cabe en la cola antes de copiar el payload."""
        for n in (0, 1, 125, 126, 65535, 65536, 921_600):
            for mask in (False, True):
                self.assertEqual(ws.frame_size(n, mask), len(ws.encode_frame(ws.OP_BINARY, bytes(n), mask)))

    def test_fragmentos_y_ping(self):
        a, b = socket.socketpair()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        server = ws.WebSocket(a, a.makefile("rb"))
        rfile = b.makefile("rb")
        key = b"\x01\x02\x03\x04"
        frag = lambda fin, op, p: bytes([(0x80 if fin else 0) | op, 0x80 | len(p)]) + key + ws._xor(p, key)  # noqa: E731
        b.sendall(frag(False, ws.OP_TEXT, b"hola ") + frag(True, ws.OP_PING, b"?") + frag(True, ws.OP_CONT, b"mundo"))
        self.assertEqual(server.recv(), "hola mundo")
        fin, op, payload = ws.read_frame(rfile, require_mask=False)   # el ping se contestó solo
        self.assertEqual((fin, op, payload), (True, ws.OP_PONG, b"?"))
        server.close()

    def test_frame_sin_mascara_se_rechaza(self):
        a, b = socket.socketpair()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        server = ws.WebSocket(a, a.makefile("rb"))
        b.sendall(ws.encode_frame(ws.OP_TEXT, b"hola", mask=False))   # un cliente DEBE enmascarar
        self.assertIsNone(server.recv())

    def test_mandar_nunca_bloquea(self):
        """Regla 12: un navegador que no lee no frena al puente; se descartan datos (y se cuentan)."""
        a, b = socket.socketpair()
        server = ws.WebSocket(a, a.makefile("rb"), max_queue_bytes=64 << 10)
        t0 = time.monotonic()
        for _ in range(20_000):
            server.send_binary(b"x" * 100)
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertGreater(server.dropped, 0)
        server.send_text("control")          # lo de control no se descarta
        self.assertFalse(server.closed)
        server.close(); server.wait_closed(); a.close(); b.close()


class SocketFalso:
    """Lo que escribe el hilo de una conexión. `abierto` apagado: sendall se queda esperando, como con un búfer lleno. Así
    las pruebas no dependen de cuánto acepta el sistema sin que nadie lea (en Windows, 6 MB de una vez)."""

    def __init__(self):
        self.partes, self.abierto, self.roto = [], threading.Event(), False
        self.abierto.set()

    def sendall(self, parte):
        if not self.abierto.wait(10) or self.roto:
            raise OSError("nadie leyó")
        self.partes.append(parte)

    def shutdown(self, _):
        self.abierto.set()


class TestLoGrande(unittest.TestCase):
    """Una red lenta: lo grande no atrasa lo chico, ni junta memoria."""

    def setUp(self):
        self.ahora = 100.0
        reloj = mock.patch.object(ws, "time", mock.Mock(spec=["perf_counter"], perf_counter=lambda: self.ahora))
        reloj.start()
        self.addCleanup(reloj.stop)
        self.sock = SocketFalso()
        self.ws = self.conexion(self.sock)
        self.contesta_uno(self.ws)
        self.dicho = []
        self.ws.on_slow = lambda *a: self.dicho.append(a)

    def conexion(self, sock):
        c = ws.WebSocket(sock, None)
        self.addCleanup(c.wait_closed)
        self.addCleanup(c.close)
        self.addCleanup(sock.abierto.set)
        return c

    def esperar(self, cond):
        fin = time.monotonic() + 5
        while not cond():
            self.assertLess(time.monotonic(), fin, "no pasó a tiempo")
            time.sleep(0.001)

    def salidos(self, n):
        """Los datos que ya salieron, cuando son `n` (y que no salga ninguno más)."""
        datos = lambda: [p for p in self.sock.partes if len(p) >= ws.BIG or p[0] == 0x82 and len(p) > 10]      # noqa: E731
        self.esperar(lambda: len(datos()) >= n)
        time.sleep(0.02)
        self.assertEqual(len(datos()), n)
        return datos()

    def contestar(self, tras=0.0):
        """`tras` segundos después, el navegador contesta el último ping."""
        self.esperar(lambda: len(self.pings()) >= max(1, sum(len(p) >= ws.BIG for p in self.sock.partes)))
        self.ahora += tras
        self.ws._pong(self.pings()[-1])

    def pings(self, sock=None):
        """Lo que hay que contestar de cada ping que salió solo o detrás de un grande."""
        return [p[2:] for p in (sock or self.sock).partes if p[0] == 0x89 and len(p) == 10]

    def contesta_uno(self, c):
        """Antes de lo grande, el servidor pide una prueba de que hay alguien leyendo."""
        self.assertTrue(c.takes(None, ws.BIG))
        self.esperar(lambda: self.pings(c.sock))
        c._pong(self.pings(c.sock)[-1])
        c.dropped = 0
        c.sock.partes.clear()

    def test_el_siguiente_espera_a_que_el_otro_conteste(self):
        """Una imagen de 1080p mide 6 MB y la cola 4: siempre cabe una, y a quien no contesta se le guarda solo la más nueva."""
        g = [bytes([k]) * 6_220_800 for k in range(5)]
        self.assertTrue(self.ws.send_binary(g[0], key="cam"))
        self.assertIs(self.salidos(1)[0], g[0], "no se copió")
        self.assertEqual([self.ws.send_binary(x, key="cam") for x in g[1:4]], [True] * 3)
        self.assertEqual((self.ws.dropped, self.ws.queued_bytes()), (2, len(g[3])))
        self.salidos(1)
        self.contestar(0.01)
        self.assertIs(self.salidos(2)[1], g[3])
        with mock.patch.object(ws, "MAX_DATA", 1000):
            self.assertFalse(self.ws.send_binary(b"x" * 1001))

    def test_lo_chico_sale_antes_y_tiene_su_lugar(self):
        self.sock.abierto.clear()
        g = [bytes([k]) * 6_220_800 for k in range(3)]
        self.ws.send_binary(g[0], key="cam")
        self.esperar(lambda: not self.ws.queued_bytes())        # el hilo está atorado mandándola
        self.ws.send_binary(g[1], key="cam")
        while self.ws.send_binary(b"imu" * 100, key="imu"):
            pass
        self.assertEqual(self.ws.dropped, 1)
        self.assertLess(self.ws.queued_bytes(), len(g[1]) + ws.MAX_QUEUE_BYTES + 1)
        self.assertGreater(self.ws.queued_bytes(), len(g[1]) + ws.MAX_QUEUE_BYTES - 1000)
        self.ahora += 0.3
        self.assertAlmostEqual(self.ws.late_s(), 0.3)
        self.ws.send_text("estado")
        self.sock.abierto.set()
        self.esperar(lambda: self.ws.queued_bytes() == len(g[1]) and len(self.sock.partes) > 4)
        self.assertEqual(self.sock.partes[3][2:], b"estado", "tras la cabeza, los datos y el ping de la que ya iba")
        self.contestar()
        self.ahora += 1
        self.ws.send_text("despierta")
        self.esperar(lambda: any(p is g[1] for p in self.sock.partes))

    def test_dos_camaras_por_turnos(self):
        a, b = ([bytes([k]) * 5_000_000 for k in (n, n + 1)] for n in (0, 5))
        self.ws.send_binary(a[0], key="a")
        self.salidos(1)
        self.ws.send_binary(b[0], key="b")
        self.assertFalse(self.ws.send_binary(a[1], key="a"), "hay otra en espera, y juntas pasan del tope")
        self.contestar()
        self.assertIs(self.salidos(2)[1], b[0])
        for k in range(3):                     # sincronizadas: "a" siempre llega primero, y le quitaba su lugar a "b"
            self.ws.send_binary(a[1], key="a")
            self.ws.send_binary(b[1], key="b")
            self.contestar()
            self.assertIs(self.salidos(3 + k)[-1], (a[1], b[1])[k % 2], k)

    def test_dos_que_caben_juntas_tambien_van_por_turnos(self):
        a, b = bytes(600_000), bytes(600_001)
        for k in range(4):
            self.ws.send_binary(a, key="a")
            self.ws.send_binary(b, key="b")
            self.assertEqual(len(self.salidos(k + 1)[-1]), 600_000 + k % 2)
            self.contestar(0.1)                # a 6 MB/s, de uno en uno
            self.ahora += 0.2                  # el descanso
            self.ws.send_text("x")

    def test_varios_medianos_a_la_vez(self):
        """Una red lejana: esperar la respuesta de cada uno dejaría en 10 por segundo a un JPEG de 100 KB."""
        for k in range(9):
            self.ws.send_binary(bytes([k]) * 100_000, key=k)
        self.salidos(ws.FIRST_FLIGHT // 100_000)
        self.contestar()
        self.salidos(9)

    def transmitir(self, n, latencia, segundos):
        """Un mensaje de n bytes por una red con esa latencia, que tarda eso en transmitirlo."""
        antes = len(self.pings())
        self.ws.send_binary(bytes(n), key="cam")
        self.esperar(lambda: len(self.pings()) > antes)
        ultimo = int.from_bytes(self.pings()[-1], "big")
        for numero, t in ((ultimo - 1, latencia), (ultimo, segundos)):
            self.ahora += t
            self.ws._pong(struct.pack("!Q", numero))

    def test_la_latencia_no_cuenta(self):
        """Con 100 ms de ida y vuelta, una cámara JPEG bajaba de 30 a 10 por segundo: se descansaba por la latencia."""
        self.transmitir(180_000, 0.1, 0.002)
        self.assertEqual((self.ws._rest_until, self.ws._slow), (0, {}))
        self.assertAlmostEqual(self.ws._pace, 0.002 / 180_000)
        self.transmitir(1_000_000, 0.9, 0.3)
        self.assertAlmostEqual(self.ws._rest_until, self.ahora + 0.3)
        self.assertEqual(self.ws._slow, {})

    def test_en_camino_va_lo_que_se_transmite_en_un_momento(self):
        """A 50 MB/s, cinco megas; a 12, uno. Nunca más de MAX_FLIGHT."""
        for velocidad, cuantos in ((500e6, 8), (55e6, 5), (12e6, 1)):
            with self.subTest(velocidad):
                self.setUp()
                self.transmitir(100_000, 0.1, 100_000 / velocidad)
                antes = len(self.salidos(1))
                for k in range(10):
                    self.ws.send_binary(bytes(1_000_000), key=k)
                    time.sleep(0.01)
                self.salidos(antes + cuantos)

    def test_una_respuesta_pegada_a_la_anterior_no_es_una_red_infinita(self):
        self.transmitir(100_000, 0.1, 0.02)
        self.transmitir(100_000, 0.1, 0.0)
        self.assertGreater(self.ws._pace, 0.01 / 100_000)

    def test_uno_chico_mas_nuevo_quita_al_grande_que_esperaba(self):
        """Si no, el viejo llegaría después: un JPEG a veces mide 70 KB y a veces 60."""
        self.ws.send_binary(bytes(ws.FIRST_FLIGHT), key="otra")
        self.salidos(1)
        self.ws.send_binary(bytes(ws.BIG), key="cam")
        self.ws.send_binary(b"chico" * 10, key="cam")
        self.assertEqual((len(self.salidos(2)[1]), self.ws.dropped, self.ws.queued_bytes()), (52, 1, 0))

    def test_descansa_lo_que_tardo(self):
        self.ws.send_binary(bytes(1_000_000), key="cam")
        self.salidos(1)
        self.contestar(0.3)
        self.ws.send_binary(bytes(1_000_000), key="cam")
        self.ahora += 0.25
        self.ws.send_text("x")
        self.salidos(1)
        self.ahora += 0.06
        self.ws.send_text("x")
        self.salidos(2)

    def test_una_red_que_no_alcanza(self):
        """6 MB a 5 MB/s son 1.2 s sin nada más. Se dice, y se prueba otra vez después de 50 veces lo que tardó."""
        self.transmitir(6_000_000, 0.02, 1.2)
        self.esperar(lambda: self.dicho)
        self.assertEqual([(k, n, round(t, 3), round(e, 3)) for k, n, t, e in self.dicho], [("cam", 6_000_000, 1.2, 60)])
        self.assertEqual([self.ws.takes("cam", n) for n in (1_900_000, 2_100_000)], [True, False], "lo que sí llegaría en 0.4 s")
        self.ahora += 59
        self.assertFalse(self.ws.send_binary(bytes(6_000_000), key="cam"))
        self.ahora += 2
        self.assertTrue(self.ws.takes("cam", 6_000_000))
        self.transmitir(6_000_000, 0.02, 0.1)
        self.assertEqual(self.ws._slow, {}, "se arregló: vuelve a empezar")

    def test_un_tropiezo_del_wifi_no_apaga_la_camara(self):
        """La primera vez, si no tardó tanto o antes iba bien, se prueba de nuevo al segundo. Dos seguidas ya son la red."""
        self.transmitir(1_000_000, 0, 0.6)
        self.ahora += 1.1
        self.transmitir(1_000_000, 0, 0.1)
        self.ahora += 1
        self.transmitir(100_000, 0, 3)                       # iba bien, y se cortó 3 s
        self.assertFalse(self.ws.takes("cam", 100_000))
        self.ahora += 1.1
        self.assertTrue(self.ws.takes("cam", 100_000))
        time.sleep(0.02)
        self.assertEqual(self.dicho, [])
        self.transmitir(100_000, 0, 3)
        self.esperar(lambda: self.dicho)
        self.assertAlmostEqual(self.dicho[0][3], 150)
        self.ahora += 151
        self.transmitir(100_000, 0, 0.6)
        self.esperar(lambda: self.dicho[1:])
        self.assertAlmostEqual(self.dicho[1][3], 30, msg="aunque tarde menos de un segundo, ya van tres")

    def test_una_red_muy_lenta_espera_mas(self):
        self.transmitir(6_000_000, 0, 20)
        self.esperar(lambda: self.dicho)
        self.assertEqual(self.dicho[0][3], ws.MAX_SLOW_WAIT_S)

    def test_lo_que_tarda_uno_chico_no_dice_que_no_cabe_uno_grande(self):
        """Un JPEG de 100 KB por un WiFi rápido que varía 30 ms: parece de 3 MB/s, y la cámara cruda no salía nunca."""
        for _ in range(20):
            self.transmitir(100_000, 0.01, 0.03)
            self.ahora += 0.1
        self.assertTrue(self.ws.takes("cruda", 6_000_000))
        time.sleep(0.02)
        self.assertEqual(self.dicho, [])

    def test_la_otra_camara_igual_no_se_intenta(self):
        """A medio mega por segundo, cada intento congela todo 12 s: basta con uno."""
        self.transmitir(6_000_000, 0, 12)
        self.esperar(lambda: self.dicho)
        self.assertEqual([self.ws.takes(*x) for x in (("b", 6_000_000), ("c", 12_100_000), ("d", 400_000))],
                         [False, True, True])
        self.esperar(lambda: self.dicho[1:])
        self.assertEqual([(k, round(t, 3)) for k, _, t, _ in self.dicho], [("cam", 12), ("b", 12)])
        self.ahora += 601
        self.assertTrue(self.ws.takes("e", 6_000_000))

    def test_la_pausa_termina_si_lo_demas_demuestra_que_ya_cabe(self):
        self.transmitir(6_000_000, 0, 12)
        self.ahora += 1                                      # el descanso
        for n, segundos, cabe in ((5, 0.001, False), (30, 0.02, False), (29, 0.005, False), (120, 0.005, True)):
            for _ in range(n):                               # JPEG de 100 KB: a 5 MB/s no cabe, a 20 sí
                self.ws.send_binary(bytes(100_000), key="jpeg")
                self.esperar(lambda: self.ws._flying)
                self.esperar(lambda: len(self.pings()) == sum(len(p) >= ws.BIG for p in self.sock.partes))
                ultimo = self.ws._last_ping
                for numero, t in ((ultimo - 1, 0), (ultimo, segundos)):
                    self.ahora += t
                    self.ws._pong(struct.pack("!Q", numero))
                self.ahora += 0.1
            self.assertEqual(self.ws.takes("cam", 6_000_000), cabe, (n, segundos))
        self.assertLess(self.ws._proof[0], ws.PROOF + 100_000)

    def test_volver_a_pedirlo_quita_la_pausa(self):
        self.ws.retry("cam")
        self.assertEqual(self.ws._slow, {}, "sin pausas no hay nada que apuntar")
        self.transmitir(6_000_000, 0, 12)
        self.assertFalse(self.ws.takes("cam", 6_000_000))
        self.ahora += 1
        self.ws.retry("cam")
        self.ws.retry("nueva")
        self.assertEqual([self.ws.takes(k, 6_000_000) for k in ("cam", "nueva")], [True, True])
        self.transmitir(6_000_000, 0, 12)
        self.assertFalse(self.ws.takes("cam", 6_000_000))
        self.ws.forget("cam")
        self.assertTrue(self.ws.takes("cam", 6_000_000))

    def test_volver_a_pedirlo_no_borra_cuantas_veces_van(self):
        """0.6 s la primera vez es un tropiezo y no se dice; si ya había fallado, sí."""
        self.transmitir(6_000_000, 0, 12)
        self.ahora += 1
        self.ws.retry("cam")
        self.transmitir(6_000_000, 0, 0.6)
        self.esperar(lambda: self.dicho[1:])
        self.assertAlmostEqual(self.dicho[1][3], 30)

    def test_la_red_resulto_lenta_y_el_que_esperaba_se_tira(self):
        self.ws.send_binary(bytes(6_000_000), key="cam")
        self.salidos(1)
        self.ws.send_binary(bytes(6_000_000), key="cam")
        self.contestar(1.2)
        self.assertEqual((self.ws.queued_bytes(), self.ws.dropped), (0, 1))
        self.ahora += 5
        self.ws.send_text("x")
        self.salidos(1)

    def test_a_quien_no_lee_no_se_le_guarda_nada_grande(self):
        self.ws.send_binary(bytes(1_000_000), key="cam")
        self.salidos(1)
        self.assertTrue(self.ws.send_binary(bytes(1_000_000), key="cam"))
        self.ahora += ws.STUCK_S + 0.1
        self.assertFalse(self.ws.send_binary(bytes(1_000_000), key="cam"))
        self.assertEqual((self.ws.queued_bytes(), self.ws.dropped, self.ws.waiting.bytes), (0, 2, 0))
        self.assertTrue(self.ws.send_binary(b"chico"))
        self.contestar()
        self.assertTrue(self.ws.takes("cam", ws.BIG), "volvió a leer")

    def test_una_red_lejana_no_es_alguien_que_no_lee(self):
        """Por satélite la respuesta tarda 1.2 s, siempre."""
        self.transmitir(180_000, 1.2, 0.01)
        self.ws.send_binary(bytes(180_000), key="cam")
        self.salidos(2)
        self.ahora += 1.3
        self.assertTrue(self.ws.takes("cam", 180_000))
        self.ahora += 1
        self.assertFalse(self.ws.takes("cam", 180_000))

    def test_quien_se_calla_despues_de_contestar_tambien_se_entera(self):
        dicho = []
        self.ws.on_mute = lambda: dicho.append(1)
        self.transmitir(100_000, 0, 0.01)
        self.ws.send_binary(bytes(100_000), key="cam")
        self.salidos(2)
        self.ahora += 5
        self.ws.takes("cam", 100_000)
        time.sleep(0.02)
        self.assertEqual(dicho, [])
        self.ahora += 0.2                                    # 5 s y 10 veces lo que tarda
        self.ws.takes("cam", 100_000)
        self.esperar(lambda: dicho)

    def test_una_red_muy_lenta_no_es_alguien_que_se_callo(self):
        """6 MB a medio mega por segundo: 12 s sin contestar nada, y sí está leyendo."""
        dicho = []
        self.ws.on_mute = lambda: dicho.append(1)
        self.ws.send_binary(bytes(6_000_000), key="cam")
        self.salidos(1)
        self.ahora += 60
        self.assertFalse(self.ws.takes("cam", 6_000_000))
        time.sleep(0.02)
        self.assertEqual(dicho, [])

    def test_un_pong_que_no_es_nuestro_no_cuenta(self):
        """RFC 6455 permite pongs sueltos, con lo que sea. Uno con un número que no se ha mandado no libera nada."""
        self.ws.send_binary(bytes(1_000_000), key="cam")
        self.salidos(1)
        for mal in (b"", b"hola", b"\xff" * 8, bytes(8), b"x" * 125, struct.pack("!Q", self.ws._last_ping + 1),
                    struct.pack(">I", self.ws._last_ping)):
            self.ws._pong(mal)
            self.assertEqual((self.ws._flying, len(self.ws._pings)), (1_000_000, 2), mal)
        self.contestar(0.01)
        self.assertEqual((self.ws._flying, len(self.ws._pings)), (0, 0))

    def test_quien_nunca_contesta_los_pings_se_entera(self):
        mudo, dicho = self.conexion(SocketFalso()), []
        mudo.on_mute = lambda: dicho.append(1)
        for k in range(8):
            self.assertEqual(mudo.send_binary(bytes(1_000_000), key="cam"), k < 1, "espera un segundo a que conteste")
            mudo._pong(b"\xff" * 8)
            self.ahora += 1.1
        self.esperar(lambda: dicho)
        time.sleep(0.02)
        self.assertEqual((dicho, len(self.pings(mudo.sock)), mudo.waiting.bytes), ([1], 1, 0))
        self.assertTrue(mudo.send_binary(b"chico"))

    def test_lo_primero_grande_espera_a_que_conteste(self):
        """Un mapa se publica una sola vez, y puede llegar antes que la primera respuesta."""
        nuevo, mapa = self.conexion(SocketFalso()), bytes(1_000_000)
        self.assertTrue(nuevo.send_binary(mapa, key="mapa"))
        self.esperar(lambda: self.pings(nuevo.sock))
        time.sleep(0.02)
        self.assertEqual(len(nuevo.sock.partes), 1)
        nuevo._pong(self.pings(nuevo.sock)[0])
        self.esperar(lambda: any(p is mapa for p in nuevo.sock.partes))

    def test_un_solo_pong_por_varios_pings(self):
        """RFC 6455 lo permite. Entonces no se sabe cuánto fue latencia, y cuenta todo."""
        self.ws.send_binary(bytes(1_000_000), key="cam")
        self.salidos(1)
        self.contestar(0.3)
        self.assertAlmostEqual(self.ws._pace, 0.3 / 1_000_000)

    def test_cuanto_tarda_en_llegar(self):
        self.assertEqual(self.ws.late_s(), 0)
        self.ws.send_text("estado", ping=True)
        self.ahora += 2
        self.assertAlmostEqual(self.ws.late_s(), 2, msg="todavía no contesta")
        self.ws._pong(struct.pack("!Q", self.ws._last_ping))
        self.ahora += 5
        self.assertAlmostEqual(self.ws.late_s(), 2, msg="lo que tardó el último")
        for _ in range(200):
            self.ws.send_text("estado", ping=True)
        self.assertEqual(len(self.ws._pings), 100)

    def test_entre_todas_hay_un_tope(self):
        """Lo grande no cabe, lo chico siempre; lo que esperan varias se cuenta una vez, y al irse deja su lugar."""
        todas, m = ws.Waiting(10_000_000), [bytes(6_000_000) for _ in range(2)]
        cs = [self.conexion(SocketFalso()) for _ in range(3)]
        for c in cs:
            c.waiting = todas
            self.contesta_uno(c)
            c.sock.abierto.clear()
        self.assertEqual([c.send_binary(m[0], head=b"a", key=1) for c in cs], [True] * 3)
        self.assertEqual(todas.bytes, 6_000_000)
        self.esperar(lambda: not any(c.queued_bytes() for c in cs))
        self.assertEqual(todas.bytes, 6_000_000, "mientras sale, todavía ocupa")
        self.assertFalse(cs[0].send_binary(m[1], key=1))
        self.assertEqual((todas.refused, cs[0].dropped, cs[0].send_binary(b"chico")), (1, 1, True))
        sano = self.conexion(SocketFalso())
        sano.waiting = todas
        self.contesta_uno(sano)
        self.assertTrue(sano.send_binary(m[1], key=1), "uno por cada quien contesta, aunque las demás lo llenen")
        self.esperar(lambda: todas.bytes == 6_000_000 + 7)
        self.assertEqual(todas.bytes, 6_000_000 + 7)
        for c in cs:
            c.sock.abierto.set()
        self.esperar(lambda: not todas.bytes)
        cs[0]._pong(struct.pack("!Q", cs[0]._last_ping))
        self.assertTrue(cs[0].send_binary(m[1], key=1))
        cs[0].send_binary(m[0], key=2)
        for c in cs:
            c.close()
            c.wait_closed()
        self.assertEqual((todas.bytes, todas._big), (0, {}))

    def test_se_corta_la_red_y_suelta_lo_que_esperaba(self):
        self.sock.abierto.clear()
        self.ws.send_binary(bytes(1_000_000), key=1)
        self.esperar(lambda: not self.ws.queued_bytes())
        self.ws.send_binary(bytes(1_000_000), key=1)
        self.ws.send_binary(b"chico")
        self.assertGreater(self.ws.waiting.bytes, 2_000_000)
        self.sock.roto = True
        self.sock.abierto.set()
        self.ws.wait_closed()
        self.assertEqual((self.ws.waiting.bytes, self.ws.queued_bytes()), (0, 0))


@dataclass
class Articulaciones(wire.Message):
    SCHEMA = "Articulaciones{f32[3] q;u8 modo}"
    q: list
    modo: int


class PanelCase(unittest.TestCase):
    """Un panel en un puerto libre que recibe por dirección fija (sin hub)."""

    http = "127.0.0.1:0"
    teleop_target = None

    def setUp(self):
        self.listen = f"127.0.0.1:{puerto_libre()}"
        teleop = Teleop(self.teleop_target, 0.8) if self.teleop_target else None
        self.panel = Panel(self.http, self.listen, "prueba", None, teleop, topics=False)
        self.panel.start()
        self.base = f"127.0.0.1:{self.panel.port}"
        self.clients = []
        self.pubs = []

    def tearDown(self):
        for c in self.clients:
            c.close()
            c.wait_closed()
        for p in self.pubs:
            p.close()
        self.panel.shutdown()
        if self.panel.teleop:
            self.panel.teleop.pub.close()

    def pub(self, cls, topic):
        p = Publisher(cls, self.listen, topic=topic)
        self.pubs.append(p)
        return p

    def connect(self, protocol="agmen.ws.v1", query="", headers=None):
        c = ws.connect(f"ws://{self.base}/ws{query}", headers=headers, protocols=[protocol] if protocol else None)
        c.sock.settimeout(5)
        self.clients.append(c)
        return c

    def recv_until(self, c, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            m = c.recv()
            if m is None:
                break
            if pred(m):
                return m
        self.fail("no llegó el mensaje esperado")


class TestPuente(PanelCase):
    def test_hola_estado_y_bytes_sin_tocar(self):
        c = self.connect()
        hello = json.loads(c.recv())
        self.assertEqual((hello["op"], hello["protocol"], hello["robot"]), ("hello", "agmen.ws.v1", "prueba"))
        self.assertEqual(json.loads(c.recv())["op"], "state")
        c.send_text(json.dumps({"op": "subscribe", "topic": "/arca9/q", "max_hz": 0}))
        time.sleep(0.2)
        pub = self.pub(Articulaciones, "/arca9/q")
        sent = []
        for k in range(30):
            msg = Articulaciones([k, 2.5, -1], 3)
            pub.publish(msg)
            time.sleep(0.005)
        got = []
        while len(got) < 31:
            m = c.recv()
            self.assertIsNotNone(m, f"solo llegaron {len(got)}")
            if isinstance(m, bytes):
                got.append(m)
        env0, _ = wire.parse(got[0])
        self.assertEqual(env0.encoding, wire.ENC_SCHEMA, "lo primero debe ser el anuncio del esquema")
        seqs = []
        for raw in got[1:]:
            env, payload = wire.parse(raw)       # son paquetes Agmen válidos, tal cual
            self.assertEqual(env.schema_id, Articulaciones.SCHEMA_ID)
            seqs.append(env.seq)
            self.assertEqual(Articulaciones.LAYOUT.unpack(payload)["modo"], 3)
        self.assertEqual(seqs, list(range(30)))
        del sent

    def test_una_imagen_de_1080p_llega_aunque_otro_no_lea(self):
        from agmen.msgs import Imagen

        c, lento = self.connect(), self.connect()
        c.max_message = 1 << 24
        for x in (c, lento):
            x.send_text('{"op": "subscribe", "topic": "/camara", "max_hz": 0}')
        time.sleep(0.2)
        pub, datos = self.pub(Imagen, "/camara"), []
        es_imagen = lambda m: isinstance(m, bytes) and wire.parse(m)[0].encoding != wire.ENC_SCHEMA      # noqa: E731
        for k in range(5):
            datos.append(bytes([k]) * (1920 * 1080 * 3))
            pub.publish(Imagen(k, "camara", 1920, 1080, "bgr8", 1920 * 3, datos[-1]))
            llega = Imagen.decode_payload(wire.parse(self.recv_until(c, es_imagen))[1])
            self.assertEqual((llega.timestamp, bytes(llega.data) == datos[-1]), (k, True))
        self.assertGreater(self.panel.bridge.info()["dropped"], 0, "al que no lee se le guarda una")

    def test_con_la_camara_cruda_y_una_red_lenta_lo_demas_llega_a_tiempo(self):
        """5 MB/s y una imagen de 1080p (6 MB): antes /odom llegaba 2 s tarde."""
        from agmen.msgs import Imagen

        port = red_lenta(self, self.panel.port, 5e6)
        c = ws.connect(f"ws://127.0.0.1:{port}/ws", protocols=["agmen.ws.v1"])
        self.clients.append(c)
        c.max_message = 1 << 24
        for topic, hz in (("/camara", 5), ("/odom", 0)):
            c.send_text(json.dumps({"op": "subscribe", "topic": topic, "max_hz": hz}))
        time.sleep(0.2)
        camara, odom, parar = self.pub(Imagen, "/camara"), self.pub(Articulaciones, "/odom"), threading.Event()
        imagen = Imagen(1, "camara", 1920, 1080, "bgr8", 1920 * 3, bytes(1920 * 1080 * 3))

        def robot():
            for k in range(10**6):
                if parar.wait(0.02):
                    return
                odom.publish(Articulaciones([k, 0, 0], 0))
                if k % 10 == 0:
                    camara.publish(imagen)
        hilo = threading.Thread(target=robot, daemon=True)
        hilo.start()
        tarde, estados, error, fin = [], [], None, time.monotonic() + 7
        try:
            while time.monotonic() < fin:
                m = c.recv()
                if isinstance(m, str):
                    m = json.loads(m)
                    estados += [m] if m["op"] == "state" else []
                    error = m if m["op"] == "error" else error
                elif (env := wire.parse(m)[0]).topic_id == wire.topic_id("/odom") and env.encoding != wire.ENC_SCHEMA:
                    tarde.append((wire.now_ns() - env.t_pub) / 1e6)
        finally:
            parar.set()
            hilo.join()
        self.assertGreater(len(tarde), 100)
        self.assertLess(statistics.median(tarde), 300)
        self.assertEqual(error["topic"], "/camara")
        self.assertRegex(error["msg"], r"^tu red no alcanza para la imagen cruda de '/camara' \([345]\.\d MB/s, y un mensaje mide 6\.2 MB\).*"
                                       r"Usa JPEG \(ImagenComprimida\) o baja la resolución\. Pruebo otra vez en \d\d s; si tu")
        self.assertGreater(max(e["late_ms"] for e in estados), 500, "la página puede decir que algo tardó")
        self.assertLess(statistics.median(e["late_ms"] for e in estados), 300)

    def test_a_foxglove_se_le_dice_que_su_red_no_alcanza(self):
        from agmen.msgs import Imagen

        pub = self.pub(Imagen, "/camara")
        c = self.connect("foxglove.websocket.v1")
        canales = json.loads(self.recv_until(c, lambda m: '"advertise"' in m))["channels"]
        c.send_text(json.dumps({"op": "subscribe", "subscriptions": [{"id": 7, "channelId": canales[0]["id"]}]}))
        time.sleep(0.2)
        pub.publish(Imagen(1, "camara", 1, 1, "bgr8", 3, bytes(3)))
        self.recv_until(c, lambda m: isinstance(m, bytes))
        list(self.panel.bridge.fox)[0].ws.on_slow(7, 6_220_800, 1.2, 60.0)
        self.assertIn("tu red no alcanza para la imagen cruda de '/camara'",
                      self.recv_until(c, lambda m: isinstance(m, str) and '"status"' in m))

    def test_volver_a_suscribirse_quita_la_pausa(self):
        from agmen.msgs import Imagen

        pub = self.pub(Imagen, "/camara")
        for protocolo in ("agmen.ws.v1", "foxglove.websocket.v1"):
            c = self.connect(protocolo)
            if protocolo.startswith("agmen"):
                pedir = [{"op": "unsubscribe", "topic": "/camara"}, {"op": "subscribe", "topic": "/camara", "max_hz": 0}]
                cambios = [{**pedir[1], "max_hz": 10}, {**pedir[1], "summary": True}]
                clientes = self.panel.bridge.agmen
            else:
                canales = json.loads(self.recv_until(c, lambda m: '"advertise"' in m))["channels"]
                pedir = [{"op": "unsubscribe", "subscriptionIds": [7]},
                         {"op": "subscribe", "subscriptions": [{"id": 7, "channelId": canales[0]["id"]}]}]
                cambios = [pedir[1]]
                clientes = self.panel.bridge.fox
            c.send_text(json.dumps(pedir[-1]))
            fin = time.monotonic() + 5
            while not list(clientes) and time.monotonic() < fin:
                time.sleep(0.01)
            servidor = list(clientes)[0].ws
            pub.publish(Imagen(1, "camara", 1, 1, "bgr8", 3, bytes(3)))
            time.sleep(0.3)
            llave = 7 if protocolo.startswith("fox") else next(
                k for k in self.panel.bridge.announcements if k[0] == wire.topic_id("/camara"))
            with servidor._cv:
                servidor._slow[llave] = servidor._slow["otra"] = (1, time.perf_counter() + 600, 6_000_000, 12.0)
            for m in cambios:                                # la página pide 10 por segundo cuando ve que es una cámara
                c.send_text(json.dumps(m))
            time.sleep(0.3)
            self.assertFalse(servidor.takes(llave, 6_000_000), protocolo)
            for m in pedir:
                c.send_text(json.dumps(m))
            fin = time.monotonic() + 5
            while not servidor.takes(llave, 6_000_000) and time.monotonic() < fin:
                time.sleep(0.01)
            self.assertTrue(servidor.takes(llave, 6_000_000), protocolo)

    def test_a_quien_no_contesta_los_pings_se_le_dice(self):
        from agmen.msgs import Imagen

        pub = self.pub(Imagen, "/camara")
        with mock.patch.object(ws, "MUTE_S", 0.5):
            for protocolo in ("agmen.ws.v1", "agmen.ws.v1", "foxglove.websocket.v1"):
                c = self.connect(protocolo)
                de_verdad = c._push_control
                c._push_control = lambda f, *a, de_verdad=de_verdad: f[0] & 15 == ws.OP_PONG or de_verdad(f, *a)
                if protocolo.startswith("agmen"):
                    c.send_text('{"op": "subscribe", "topic": "/camara", "max_hz": 0}')
                else:
                    canales = json.loads(self.recv_until(c, lambda m: '"advertise"' in m))["channels"]
                    c.send_text(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": canales[0]["id"]}]}))
                time.sleep(0.2)
                parar = threading.Event()

                def camara():
                    while not parar.wait(0.05):                                          # noqa: B023
                        pub.publish(Imagen(1, "camara", 1, 1, "bgr8", 3, bytes(1 << 20)))
                hilo = threading.Thread(target=camara, daemon=True)
                hilo.start()
                try:
                    m = self.recv_until(c, lambda m: isinstance(m, str) and "no contestas los pings" in m and '"logs"' not in m)
                finally:
                    parar.set()
                    hilo.join()
                self.assertEqual(json.loads(m)["op"], "error" if protocolo.startswith("agmen") else "status")
                self.assertIn("contesta cada ping con un pong que traiga los mismos bytes", m)
        self.assertEqual(sum("no contestas los pings" in x["text"] for x in self.panel.logs.since(0)[0]), 1, "una por computadora")

    def test_lo_que_no_cabe_entre_todas_se_dice(self):
        self.connect(), self.connect("foxglove.websocket.v1")
        b = self.panel.bridge
        fin = time.monotonic() + 5
        while (len(b.agmen), len(b.fox)) != (1, 1) and time.monotonic() < fin:
            time.sleep(0.01)
        self.assertEqual([c.ws.waiting is b.waiting for c in (*b.agmen, *b.fox)], [True, True], "el mismo tope para todas")
        for _ in range(3):
            b.waiting.refused = 2
            time.sleep(0.15)
        self.assertEqual(sum("hay 128 MB esperando a navegadores o Foxglove que no leen" in x["text"]
                             for x in self.panel.logs.since(0)[0]), 1)

    def test_lo_que_no_cabe_se_dice_una_vez(self):
        from agmen.msgs import Imagen
        from agmen.panel import bridge

        c = self.connect()
        c.send_text('{"op": "subscribe", "topic": "/camara", "max_hz": 0}')
        time.sleep(0.2)
        pub = self.pub(Imagen, "/camara")
        with mock.patch.object(ws, "MAX_DATA", 1 << 20), mock.patch.object(bridge, "MAX_DATA", 1 << 20):
            for _ in range(3):
                pub.publish(Imagen(1, "camara", 1, 1, "bgr8", 3, bytes(3 << 20)))
                time.sleep(0.1)
            m = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and '"error"' in m))
        self.assertIn("un mensaje de '/camara' mide 3 MiB al mandarlo al navegador, y el máximo es", m["msg"])
        self.assertEqual(sum("mide 3 MiB" in x["text"] for x in self.panel.logs.since(0)[0]), 1)
        self.assertEqual(self.panel.bridge.info()["dropped"], 3)

    def test_max_hz_submuestrea(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "subscribe", "topic": "*", "max_hz": 10}))
        time.sleep(0.2)
        pub = self.pub(wire.ImuSample, "/imu")
        n_data = 0
        stop = time.monotonic() + 1.0
        reader_done = threading.Event()
        counts = []

        def reader():
            nonlocal n_data
            while not reader_done.is_set():
                m = c.recv()
                if m is None:
                    return
                if isinstance(m, bytes) and wire.parse(m)[0].encoding == wire.ENC_COMPACT:
                    n_data += 1

        th = threading.Thread(target=reader, daemon=True)
        th.start()
        while time.monotonic() < stop:
            pub.publish(wire.ImuSample((0, 0, 9.8), (0, 0, 0)))
            time.sleep(0.005)
        time.sleep(0.3)
        counts.append(n_data)
        reader_done.set()
        self.assertTrue(7 <= counts[0] <= 13, f"a 10 Hz en 1 s llegaron {counts[0]}")

    def test_topic_invalido_da_error(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "subscribe", "topic": "imu"}))
        err = self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error")
        self.assertIn("inválido", json.loads(err)["msg"])

    def test_api_state_sigue(self):
        st = json.loads(urllib.request.urlopen(f"http://{self.base}/api/state", timeout=5).read())
        self.assertIn("cpu_s", st)
        self.assertEqual(st["bridge"]["clients"], 0)
        js = urllib.request.urlopen(f"http://{self.base}/agmen.js", timeout=5).read()
        self.assertIn(b"Decoder", js)

    def test_navegador_que_corta_no_ensucia_la_terminal(self):
        """Recargar la página o cerrar la pestaña corta la conexión de golpe (en
        Windows: ConnectionAbortedError 10053). No es un error: no debe imprimir
        un traceback."""
        import contextlib
        import io
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            for _ in range(3):
                s = socket.create_connection(("127.0.0.1", self.panel.port))
                s.sendall(b"GET /api/state HTTP/1.1\r\nHost: x\r\n\r\n")     # keep-alive
                s.recv(65536)
                time.sleep(0.05)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))   # cierre con RST
                s.close()
            time.sleep(0.5)
        self.assertNotIn("Traceback", err.getvalue())

    def test_origin_ajeno_rechazado(self):
        with self.assertRaises(ws.WebSocketError):
            self.connect(headers={"Origin": "http://pagina-mala.com"})
        self.connect(headers={"Origin": f"http://{self.base}"})          # el mismo panel sí


class MotorCase(PanelCase):
    """Un panel con teleop que le manda a un "motor" (un socket UDP de la prueba)."""

    def setUp(self):
        self.motor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.motor.bind(("127.0.0.1", 0))
        self.motor.settimeout(3)
        self.teleop_target = f"127.0.0.1:{self.motor.getsockname()[1]}"
        super().setUp()

    def tearDown(self):
        super().tearDown()
        self.motor.close()

    def _cmd(self):
        while True:
            env, payload = wire.parse(self.motor.recv(2048))
            if env.encoding == wire.ENC_COMPACT:
                return MotorCommand.LAYOUT.unpack(payload)

    # --- esperas por señal (sin depender de sleeps cortos ni del orden en que llega lo viejo) ---
    _altos_usados = 0          # ALTOs del hombre muerto (avisados en los logs) cuyo (0, 0) ya se vio llegar

    def _altos(self) -> int:
        """Cuántos ALTO del hombre muerto avisó el panel (los avisa en sus logs ANTES de mandarlos)."""
        logs, _ = self.panel.logs.since(0)
        return sum("→ ALTO" in line["text"] for line in logs)

    def _leer(self, wait: float):
        """El siguiente MotorCommand (left, right) que llegue al motor en `wait` s, o None."""
        end = time.monotonic() + wait
        try:
            while (left := end - time.monotonic()) > 0:
                self.motor.settimeout(left)
                env, payload = wire.parse(self.motor.recv(2048))
                if env.encoding == wire.ENC_COMPACT:
                    m = MotorCommand.LAYOUT.unpack(payload)
                    return (m["left"], m["right"])
        except socket.timeout:
            pass
        finally:
            self.motor.settimeout(3)
        return None

    def _alto_avisado(self, cmd) -> bool:
        """¿Este (0, 0) es un ALTO del hombre muerto que el panel avisó en sus logs y nadie ha contado? Si sí,
        lo cuenta."""
        if cmd == (0.0, 0.0) and self._altos() > self._altos_usados:
            self._altos_usados += 1
            return True
        return False

    def _viejo(self, cmd) -> bool:
        """¿Es algo que ya pasó y puede llegar tarde? Solo un ALTO del hombre muerto avisado y sin contar (las
        copias de un comando reenviado las recoge _manejar antes de regresar)."""
        return self._alto_avisado(cmd)

    def _nada(self, wait=0.25):
        """Que en `wait` segundos no se publique ningún comando nuevo (lo viejo que llega tarde no cuenta)."""
        end = time.monotonic() + wait
        while (got := self._leer(max(0.0, end - time.monotonic()))) is not None:
            if not self._viejo(got):
                self.fail(f"se publicó un comando: {got}")

    def _manejar(self, send, left, right, timeout=5.0):
        """Manda (left, right) como el navegador y espera a que el motor reciba ESE comando (recortado a
        max_speed y en f32). `send`: el cliente WebSocket, o una función que lo manda (POST).

        Si no llega en 0.3 s, lo vuelve a mandar, como el navegador cada 50 ms: el tope de ~60 Hz del mando
        descarta sin error un comando que llega demasiado pronto, y en Windows con Python 3.12 time.monotonic
        avanza de a 15-16 ms (GetTickCount64), así que 20 ms entre dos comandos pueden medirse como 15 ms y
        la resta en float dar 0.01499… (< 0.015): se descarta, y 300 ms después llega el ALTO del hombre
        muerto (así falló el CI).

        "Es un alto" se decide como el panel: con el recorte en f64 (un alto no pasa por el tope, así que no
        se reenvía). (5e-324, 0) NO es un alto para el panel aunque llegue al motor como (0.0, 0.0) en f32:
        se reenvía como cualquier comando, y un (0, 0) que coincide con un ALTO avisado en los logs y sin
        contar se cuenta como ese ALTO, nunca como el comando esperado. Otra cosa que llegue y no sea vieja
        (_viejo) es un error."""
        ms = self.panel.teleop.max_speed
        clipped = tuple(max(-ms, min(ms, v)) for v in (left, right))
        is_stop = clipped == (0.0, 0.0)
        want = tuple(struct.unpack("<f", struct.pack("<f", v))[0] for v in clipped)
        msg = {"op": "teleop", "left": left, "right": right}
        mandar = send if callable(send) else (lambda: send.send_text(json.dumps(msg)))
        copias = 0                          # reenvíos: si el primero solo tardaba, llega más de un `want`
        end = time.monotonic() + timeout
        mandar()
        while time.monotonic() < end:
            got = self._leer(0.3)
            if got is None:
                if not is_stop:             # se descartó por el tope (o tarda): otra vez, como el navegador
                    copias += 1
                    mandar()
                continue
            if self._alto_avisado(got):     # el ALTO del hombre muerto: nunca es el comando esperado
                continue
            if got == want:
                # Las copias de los reenvíos llegan enseguida (es localhost): se recogen aquí, para que
                # después ningún (0, 0) ni otro valor se acepte "por si acaso" como viejo.
                while copias and (extra := self._leer(0.15)) is not None:
                    if extra == want:
                        copias -= 1
                    elif not self._alto_avisado(extra):
                        self.fail(f"llegó {extra} al motor después de {want}")
                return got
            self.fail(f"llegó {got} al motor esperando {want}")
        self.fail(f"no llegó {want} al motor en {timeout} s")


class TestHombreMuerto(MotorCase):
    def test_se_corta_la_conexion_y_manda_alto(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "teleop", "left": 0.5, "right": 2.0}))
        cmd = self._cmd()
        self.assertAlmostEqual(cmd["left"], 0.5)
        self.assertAlmostEqual(cmd["right"], 0.8, places=5)     # recortado a max_speed
        c.sock.shutdown(socket.SHUT_RDWR)                       # cierran la pestaña
        cmd = self._cmd()
        self.assertEqual((cmd["left"], cmd["right"]), (0.0, 0.0))

    def test_se_corta_la_senal_y_manda_alto(self):
        """El celular sale del WiFi: la conexión no se cierra, solo dejan de llegar comandos."""
        c = self.connect()
        c.send_text(json.dumps({"op": "teleop", "left": 0.3, "right": 0.3}))
        self.assertAlmostEqual(self._cmd()["left"], 0.3, places=5)
        t0 = time.monotonic()
        cmd = self._cmd()                                       # no mandamos nada más
        self.assertEqual((cmd["left"], cmd["right"]), (0.0, 0.0))
        self.assertLess(time.monotonic() - t0, 1.0)
        logs, _ = self.panel.logs.since(0)
        self.assertTrue(any("ALTO" in line["text"] for line in logs))

    def test_soltar_no_genera_aviso(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "teleop", "left": 0.3, "right": 0.3}))
        self._cmd()
        c.send_text(json.dumps({"op": "teleop", "left": 0, "right": 0}))   # el usuario suelta
        self.assertEqual(self._cmd()["left"], 0.0)
        time.sleep(0.6)
        logs, _ = self.panel.logs.since(0)
        self.assertFalse(any("ALTO" in line["text"] for line in logs))


# Lo que un script (no un navegador: JSON.stringify no puede) le manda al mando de manejo. Python lee NaN,
# Infinity y -Infinity aunque no son JSON, y antes el recorte a max_speed volvía un NaN la VELOCIDAD MÁXIMA.
MANEJO_MALO = [
    ("NaN", '{"op": "teleop", "left": NaN, "right": 0.2}', "NaN"),
    ("NaN a la derecha", '{"op": "teleop", "left": 0.2, "right": NaN}', "NaN"),
    ("Infinity", '{"op": "teleop", "left": Infinity, "right": 0.2}', "Infinity"),
    ("-Infinity", '{"op": "teleop", "left": 0.2, "right": -Infinity}', "-Infinity"),
    ("1e999 (infinito escrito como número)", '{"op": "teleop", "left": 1e999, "right": 0.2}', "infinito"),
    ("entero enorme", '{"op": "teleop", "left": 1' + "0" * 400 + ', "right": 0.2}', "demasiado grande"),
    ("texto", '{"op": "teleop", "left": "rápido", "right": 0.2}', "debe ser un número"),
    ("texto que parece NaN", '{"op": "teleop", "left": "nan", "right": 0.2}', "debe ser un número"),
    ("null", '{"op": "teleop", "left": null, "right": 0.2}', "debe ser un número"),
    ("booleano", '{"op": "teleop", "left": true, "right": 0.2}', "debe ser un número"),
    ("lista", '{"op": "teleop", "left": [0.5], "right": 0.2}', "debe ser un número"),
    ("falta right", '{"op": "teleop", "left": 0.2}', "falta 'right'"),
    ("faltan los dos", '{"op": "teleop"}', "falta 'left'"),
]


class TestManejoConValoresMalos(MotorCase):
    """Un comando de manejo con un valor que no es un número finito se rechaza ENTERO: no se publica nada
    (ni recortado, ni como cero), el que lo mandó recibe el error y el hombre muerto sigue como estaba."""

    def _error(self, c):
        return json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))["msg"]

    def _post(self, raw: str):
        req = urllib.request.Request(f"http://{self.base}/api/teleop", data=raw.encode(), method="POST",
                                     headers={"X-Agmen": "1"})
        try:
            return 200, json.load(urllib.request.urlopen(req, timeout=5))
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)

    def test_websocket_rechaza_y_lo_bueno_sigue(self):
        c = self.connect()
        for nombre, raw, msg in MANEJO_MALO:
            with self.subTest(nombre):
                c.send_text(raw)
                err = self._error(c)
                self.assertIn(msg, err)
                self.assertIn("se mandó nada al robot", err)
                self._nada()
                self._manejar(c, 0.4, -0.4)                             # lo bueno sigue
                self._manejar(c, 0, 0)
        # Teleop.send publica y luego anota last_cmd, con su candado tomado: el motor puede recibir el comando antes.
        with self.panel.teleop.lock:
            self.assertEqual(self.panel.teleop.last_cmd, (0.0, 0.0))

    def test_post_rechaza_y_lo_bueno_sigue(self):
        for nombre, raw, msg in MANEJO_MALO:
            with self.subTest(nombre):
                status, body = self._post(raw)
                self.assertEqual(status, 400, body)
                self.assertIn(msg, body["error"])
                self._nada()

                def bueno():
                    status, body = self._post(json.dumps({"left": 0.4, "right": 0.1}))
                    self.assertEqual((status, body["ok"]), (200, True))
                self._manejar(bueno, 0.4, 0.1)

    def _avisos(self) -> list[str]:
        logs, _ = self.panel.logs.since(0)
        return [line["text"] for line in logs if "rechacé lo que mandó" in line["text"]]

    @staticmethod
    def _contados(avisos) -> int:
        """Cuántos rechazos suman los avisos: cada uno cuenta 1, o los N de "(N rechazados desde el aviso…)"."""
        import re

        return sum(int(m.group(1)) if (m := re.search(r"\((\d+) rechazados desde", a)) else 1 for a in avisos)

    def test_los_rechazos_quedan_en_los_logs_sin_llenarlos(self):
        """Un script ajeno que manda basura al mando: el operador lo ve en los logs del panel (el primero de
        cada conexión y luego como mucho uno por segundo, con cuántos hubo). El tiempo de los avisos es uno
        falso (bridge.clock): no depende de lo rápida que sea la máquina."""
        ahora = [100.0]
        self.panel.bridge.clock = lambda: ahora[0]
        c = self.connect()
        for _ in range(30):
            c.send_text('{"op": "teleop", "left": NaN, "right": 0}')
            self._error(c)
        avisos = self._avisos()
        self.assertEqual(len(avisos), 1, avisos)                       # 30 rechazos en el mismo "instante"
        self.assertIn("NaN no es JSON válido", avisos[0])
        ahora[0] += 1.0                                                # pasa un segundo
        c.send_text('{"op": "teleop", "left": "rápido", "right": 0}')
        self._error(c)
        avisos = self._avisos()
        self.assertEqual(len(avisos), 2, avisos)
        self.assertIn("(30 rechazados desde el aviso anterior)", avisos[1])
        self.assertIn("rápido", avisos[1])
        c.send_binary(b"\x00\x01")                                    # un binario también cuenta (sin aviso aún)
        self._error(c)
        self.assertEqual(len(self._avisos()), 2)
        self._post('{"left": NaN, "right": 0}')          # por POST, también (por dirección)
        self.assertEqual(len(self._avisos()), 3)
        self._post('{"left": NaN, "right": 0}')
        self.assertEqual(len(self._avisos()), 3)                       # mismo segundo, misma dirección
        self._nada()

    def test_reject_log_uno_por_segundo(self):
        """La regla de los avisos, con tiempos exactos (sin reloj de verdad)."""
        from agmen.panel.bridge import RejectLog

        r = RejectLog()
        self.assertEqual(r.note(10.0), 1)                       # el primero se avisa
        self.assertEqual([r.note(10.0 + k / 100) for k in range(1, 30)], [0] * 29)
        self.assertEqual(r.note(11.0), 30)                      # al segundo: los 29 + este
        self.assertEqual(r.note(11.5), 0)
        self.assertEqual(r.note(12.5), 2)

    def test_post_que_no_es_un_objeto(self):
        for raw in ("[0.5, 0.5]", "0.5", '"left"', "null"):
            with self.subTest(raw):
                status, body = self._post(raw)
                self.assertEqual(status, 400, body)
                self.assertIn("objeto JSON", body["error"])
        self._nada()

    def test_un_comando_malo_no_reinicia_el_hombre_muerto(self):
        """Manejando, llegan solo comandos con NaN: el robot debe frenar a los 300 ms del último BUENO."""
        c = self.connect()
        self._manejar(c, 0.3, 0.3)
        t0 = time.monotonic()
        stop = threading.Event()

        def malos():
            while not stop.wait(0.05):
                c.send_text('{"op": "teleop", "left": NaN, "right": NaN}')

        th = threading.Thread(target=malos, daemon=True)
        th.start()
        try:
            cmd = self._cmd()
        finally:
            stop.set()
            th.join()
        self.assertEqual((cmd["left"], cmd["right"]), (0.0, 0.0))
        self.assertLess(time.monotonic() - t0, 0.9)

    def test_teleop_send_desde_python_tambien_rechaza(self):
        import math

        for malo in (math.nan, math.inf, -math.inf, "0.5", None, True):
            with self.subTest(malo=malo):
                with self.assertRaises(ValueError):
                    self.panel.teleop.send(malo, 0.0)
                with self.assertRaises(ValueError):
                    self.panel.teleop.send(0.0, malo)
        self._nada()
        self.assertEqual(self.panel.teleop.send(5, -5), (0.8, -0.8))   # un número finito grande sí se recorta


class TestJsonDelCliente(PanelCase):
    """El JSON que llega de un cliente no trae NaN ni Infinity como si fueran números (en ningún op)."""

    def test_constantes_rechazadas_en_cualquier_op(self):
        c = self.connect()
        for raw in ('{"op": "subscribe", "topic": "*", "max_hz": NaN}',
                    '{"op": "subscribe", "topic": "*", "max_hz": Infinity}',
                    '{"op": "clock", "action": "speed", "value": NaN}',
                    '{"op": "command", "id": 0, "fields": {"left": -Infinity}}'):
            with self.subTest(raw):
                c.send_text(raw)
                err = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))
                self.assertIn("no es JSON válido", err["msg"])

    def test_max_hz_tiene_que_ser_un_numero(self):
        c = self.connect()
        for raw in ('{"op": "subscribe", "topic": "*", "max_hz": "10"}',
                    '{"op": "subscribe", "topic": "*", "max_hz": true}',
                    '{"op": "subscribe", "topic": "*", "max_hz": -1}'):
            with self.subTest(raw):
                c.send_text(raw)
                err = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))
                self.assertIn("max_hz", err["msg"])
        with self.panel.bridge.lock:
            (cl,) = self.panel.bridge.agmen
            self.assertEqual(cl.subs, {}, "ninguna suscripción mala quedó puesta")

    def test_foxglove_con_basura_no_tumba_la_conexion(self):
        c = self.connect(protocol="foxglove.websocket.v1", headers={"Origin": "https://app.foxglove.dev"})
        self.assertEqual(json.loads(c.recv())["op"], "serverInfo")
        for raw in ('{"op": "subscribe", "subscriptions": [{"id": NaN, "channelId": 1}]}',
                    '{"op": "subscribe", "subscriptions": 5}',
                    '{"op": "subscribe", "subscriptions": ["x"]}',
                    '{"op": "subscribe", "subscriptions": [{"id": "x", "channelId": 1}]}',
                    '{"op": "unsubscribe", "subscriptionIds": 5}'):
            with self.subTest(raw):
                c.send_text(raw)
                st = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "status"))
                self.assertEqual(st["level"], 1)
        self.assertFalse(c.closed)

    def test_content_length_malo(self):
        for cl in ("abc", "-5", "+30", "3_0", "\u0663", " 1 2"):     # int() acepta "+30", "3_0" y "٣": aquí no
            with self.subTest(cl):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/teleop HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: {cl}\r\n\r\n"
                              .encode())
                    resp = recv_all(s)
                self.assertIn(" 400 ", resp.split("\r\n")[0])
                self.assertIn("Content-Length", resp)

    def test_chunked_y_content_length_repetido_no_cuelan_otra_peticion(self):
        """Transfer-Encoding o dos Content-Length: 400 y se cierra la conexión. Antes el cuerpo se tomaba como
        0 bytes y sus bytes se leían como una segunda petición (aquí, un POST /api/record de contrabando)."""
        oculta = "POST /api/record HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: 19\r\n\r\n{\"action\": \"start\"}"
        for extra in ("Transfer-Encoding: chunked\r\n", "Content-Length: 0\r\nContent-Length: 0\r\n"):
            with self.subTest(extra=extra.split(":")[0]):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/teleop HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\n{extra}\r\n{oculta}".encode())
                    resp = recv_all(s)
                self.assertEqual(resp.count("HTTP/1.1 "), 1, resp)          # una sola respuesta: la oculta no corrió
                self.assertIn(" 400 ", resp.split("\r\n")[0])
                self.assertIn("un solo Content-Length", json.loads(resp.partition("\r\n\r\n")[2])["error"])

    def test_post_sin_cuerpo_ni_content_length_sigue(self):
        """Un script que hace POST /api/node/<n>/<acción> sin cuerpo (ni Content-Length) sigue funcionando."""
        s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
        with s:
            s.sendall(b"POST /api/node/imu/start HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nConnection: close\r\n\r\n")
            resp = recv_all(s)
        self.assertIn("no administra nodos", resp)          # llegó a la ruta (este panel no tiene agmen run)

    def test_accion_de_nodo_larga_dice_lo_que_pasa(self):
        class Lanzador:
            def action(self, name, what):
                return None
        self.panel.launcher = Lanzador()
        req = urllib.request.Request(f"http://{self.base}/api/node/imu/{'x' * 300}", data=b"", method="POST",
                                     headers={"X-Agmen": "1"})
        with self.assertRaises(urllib.error.HTTPError) as cm:
            urllib.request.urlopen(req, timeout=5)
        err = json.load(cm.exception)["error"]
        self.assertIn("acción desconocida", err)
        self.assertIn("'imu'", err)
        self.assertLess(len(err), 200)

    def test_cuerpo_demasiado_grande(self):
        """Más de 128 KiB declarados: 413 sin leer nada (antes se intentaba reservar todo ese cuerpo)."""
        for cl in (ws.MAX_CLIENT_MESSAGE + 1, 1 << 20, 10**12, 2**63, 10**30, int("9" * 40)):
            with self.subTest(cl=cl):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/command HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: {cl}\r\n\r\n{{}}"
                              .encode())
                    resp = recv_all(s)                   # el panel cierra después de contestar
                head, _, body = resp.partition("\r\n\r\n")
                self.assertIn(" 413 ", head.split("\r\n")[0])
                self.assertIn("el máximo es 131072 bytes (128 KiB)", json.loads(body)["error"])

    def test_cuerpo_justo_del_maximo(self):
        """128 KiB sí se leen, y un cuerpo que no cabe se rechaza aunque venga completo, con un error que sí llega."""
        for sobra, status, dice in ((0, 400, "teleoperación no configurada"), (1, 413, "cuerpo demasiado grande")):
            with self.subTest(sobra=sobra), \
                    mock.patch("agmen.panel.server.client_json", wraps=client_json) as leer:
                req = urllib.request.Request(f"http://{self.base}/api/teleop", method="POST", headers={"X-Agmen": "1"},
                                             data=b'{"left": 0, "right": 0}'.ljust(ws.MAX_CLIENT_MESSAGE + sobra))
                with self.assertRaises(urllib.error.HTTPError) as cm:
                    urllib.request.urlopen(req, timeout=5)
                self.assertEqual(cm.exception.code, status)
                self.assertIn(dice, json.load(cm.exception)["error"])
                self.assertEqual(leer.call_count, 1 - sobra)

    def test_mensaje_de_json_invalido_en_espanol(self):
        c = self.connect()
        c.send_text('{"op": "teleop", "left": ,}')
        err = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))["msg"]
        self.assertIn("JSON inválido cerca del carácter 25", err)
        self.assertNotIn("Expecting", err)
        c.send_text('{"op": "teleop", "left": -NaN, "right": 0}')
        err = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))["msg"]
        self.assertIn("JSON inválido cerca del carácter", err)

    def test_lo_del_cliente_no_se_devuelve_entero(self):
        """Un op (o un mando, o un topic) de casi el máximo: el error lo cita acotado, no lo devuelve entero."""
        c = self.connect()
        grande = "x" * (ws.MAX_CLIENT_MESSAGE - 100)
        for m in ({"op": grande}, {"op": "command", "id": grande, "button": 0},
                  {"op": "subscribe", "topic": "/" + grande}, {"op": "clock", "action": grande},
                  {"op": "record", "action": grande}, {"op": ["y"] * 25_000}):
            with self.subTest(m=str(m)[:30]):
                c.send_text(json.dumps(m))
                msg = self.recv_until(c, lambda t: isinstance(t, str) and json.loads(t)["op"] == "error")
                self.assertLess(len(msg), 600, msg[:200])

    def _cierre(self, c) -> tuple[int, str]:
        """El código y el motivo con que el panel cierra la conexión."""
        while True:
            _, op, payload = ws.read_frame(c.rfile, require_mask=False)
            if op == ws.OP_CLOSE:
                return struct.unpack("!H", payload[:2])[0], payload[2:].decode()

    def test_mensaje_demasiado_grande_cierra_con_su_motivo(self):
        """Más de 128 KiB: la conexión se cierra con 1009 sin leer el JSON, el cliente sabe por qué y queda en los
        logs. Igual en fragmentos, y con un tamaño que solo se declara."""
        n = ws.MAX_CLIENT_MESSAGE
        texto = b'{"op": "teleop", "left": 0.5, "right": 0.5' + b" " * n + b"}"
        trozo = lambda fin, op, p: bytes([ws.encode_frame(op, p, mask=True)[0] & (0xFF if fin else 0x7F)]) \
            + ws.encode_frame(op, p, mask=True)[1:]                    # noqa: E731
        casos = [("entero", ws.encode_frame(ws.OP_TEXT, texto, mask=True), len(texto)),
                 ("1 MiB", ws.encode_frame(ws.OP_TEXT, b"[" * (1 << 20), mask=True), 1 << 20),
                 ("en dos", trozo(False, ws.OP_TEXT, texto[:n]) + trozo(True, ws.OP_CONT, texto[n:]), len(texto))]
        for protocolo in ("agmen.ws.v1", "foxglove.websocket.v1"):
            for nombre, crudo, mide in casos:
                with self.subTest(protocolo=protocolo, nombre=nombre), \
                        mock.patch("agmen.panel.bridge.client_json", side_effect=AssertionError("se leyó")):
                    c = self.connect(protocol=protocolo)
                    c.sock.sendall(crudo)
                    self.assertEqual(self._cierre(c), (1009, f"mensaje de {mide} bytes: el máximo es {n}"))
        c = self.connect()                                             # declara 2^62 y no manda nada más
        c.sock.sendall(b"\x81\xff" + struct.pack("!Q", 1 << 62) + b"\0\0\0\0")
        c.sock.shutdown(socket.SHUT_WR)
        self.assertEqual(self._cierre(c)[0], 1009)
        end = time.monotonic() + 5
        avisos = []
        while len(avisos) < 7 and time.monotonic() < end:
            time.sleep(0.02)
            avisos = [x["text"] for x in self.panel.logs.since(0)[0] if "cerré la conexión de" in x["text"]]
        self.assertEqual(len(avisos), 7)
        self.assertIn(f"mensaje de {len(texto)} bytes: el máximo es {n} bytes (no se leyó)", avisos[0])

    def test_caben_2000_suscripciones_de_foxglove(self):
        """El mensaje legítimo más grande: pedir 2000 topics de una vez, con los números más largos."""
        c = self.connect(protocol="foxglove.websocket.v1")
        c.send_text(json.dumps({"op": "subscribe", "subscriptions": [
            {"id": 4294960000 + i, "channelId": 4294960000 + i} for i in range(2000)]}))
        estado = lambda m: '"status"' in m                             # noqa: E731
        self.assertIn("canales desconocidos", json.loads(self.recv_until(c, estado))["message"])
        c.sock.sendall(ws.encode_frame(ws.OP_TEXT, b'{"op":"x"}'.ljust(ws.MAX_CLIENT_MESSAGE), mask=True))
        self.assertIn("todavía no soporta", json.loads(self.recv_until(c, estado))["message"], "justo el máximo cabe")

    def test_binario_contesta_error(self):
        c = self.connect()
        c.send_binary(b'{"op":"teleop","left":0.5,"right":0.5}')
        err = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))["msg"]
        self.assertIn("no acepta mensajes binarios", err)
        self.assertFalse(c.closed)


class TestManejoAtaques(MotorCase):
    """Lo que un cliente hostil o torpe puede mandarle al mando de manejo, de punta a punta (panel real, motor
    simulado con un socket). Nada de lo malo llega al motor y lo bueno de después sí."""

    # JSON que Python lee distinto de lo que parece: mayúsculas, signos, claves repetidas, profundidad, números
    # enormes. Ninguno debe producir un comando; todos deben dejar la conexión viva y contestar un error.
    ATAQUES = [
        ("-NaN", '{"op":"teleop","left":-NaN,"right":0}'),
        ("nan en minúsculas", '{"op":"teleop","left":nan,"right":0}'),
        ("INFINITY", '{"op":"teleop","left":INFINITY,"right":0}'),
        ("+Infinity", '{"op":"teleop","left":+Infinity,"right":0}'),
        ("1e400", '{"op":"teleop","left":1e400,"right":0}'),
        ("-1E999", '{"op":"teleop","left":0,"right":-1E999}'),
        ("clave repetida: bueno y luego NaN", '{"op":"teleop","left":0.1,"left":NaN,"right":0}'),
        ("clave repetida: NaN y luego bueno", '{"op":"teleop","left":NaN,"left":0.1,"right":0}'),
        ("NaN en un campo que sobra", '{"op":"teleop","left":0.1,"right":0.1,"extra":NaN}'),
        ("lista anidada sin fin", '{"op":"teleop","left":' + "[" * 60_000 + "]" * 60_000 + ',"right":0}'),
        ("objetos anidados sin fin", '{"op":"teleop","left":' + '{"a":' * 20_000 + "1" + "}" * 20_000 + ',"right":0}'),
        ("entero de 5000 dígitos", '{"op":"teleop","left":1' + "0" * 5000 + ',"right":0}'),
        ("la raíz es una lista", '[{"op":"teleop","left":0.1,"right":0.1}]'),
        ("vacío", ""),
        ("coma final", '{"op":"teleop","left":0.1,"right":0.1,}'),
        ("dict en vez de número", '{"op":"teleop","left":{"a":1},"right":0}'),
    ]

    def _sin_comandos(self, wait=0.2):
        self._nada(wait)

    def _error(self, c):
        return json.loads(self.recv_until(c, lambda m: isinstance(m, str) and json.loads(m)["op"] == "error"))["msg"]

    def test_ataques_por_websocket(self):
        c = self.connect()
        for nombre, raw in self.ATAQUES:
            with self.subTest(nombre):
                c.send_text(raw)
                self.assertTrue(self._error(c))                 # dice qué pasó
                self._sin_comandos()
                self._manejar(c, 0.2, 0.1)                       # lo bueno de después
                self._manejar(c, 0, 0)
        self.assertFalse(c.closed)

    def test_ataques_por_post(self):
        for nombre, raw in self.ATAQUES:
            with self.subTest(nombre):
                req = urllib.request.Request(f"http://{self.base}/api/teleop", data=raw.encode(), method="POST",
                                             headers={"X-Agmen": "1"})
                with self.assertRaises(urllib.error.HTTPError) as cm:
                    urllib.request.urlopen(req, timeout=5)
                self.assertEqual(cm.exception.code, 400)
                self.assertIn("error", json.load(cm.exception))
                self._sin_comandos(0.1)

    def test_binario_y_utf8_roto_no_manejan(self):
        """Un mensaje binario con JSON válido, o un texto que no es UTF-8, no mueve el robot."""
        c = self.connect()
        c.send_binary(b'{"op":"teleop","left":0.5,"right":0.5}')
        self._sin_comandos(0.3)
        self.assertIn("no acepta mensajes binarios", self._error(c))   # se contesta el error; la conexión sigue
        self.assertFalse(c.closed)
        bueno = self.connect()
        self._manejar(bueno, 0.2, 0.2)
        self._manejar(bueno, 0, 0)
        malo = self.connect()
        malo.sock.sendall(ws.encode_frame(ws.OP_TEXT, b'{"op":"teleop","left":0.5,"right":\xff\xfe}', True))
        self._sin_comandos(0.3)                                 # (RFC 6455: el servidor cierra con 1007)

    def test_lo_que_manda_el_joystick_del_navegador(self):
        """Exactamente lo que arma command() de index.html: JSON.stringify de números finitos, incluidos los que
        quedan con muchos decimales, el cero y los que pasan de max_speed (se recortan, no se rechazan)."""
        c = self.connect()
        for left, right in ((0.48, -0.48), (0.8, 0.8), (0.30000000000000004, 0.6000000000000001), (0, 0),
                            (1e-7, -1e-7), (5e-324, 0), (0.6, -0.6), (1.7976931348623157e308, -1e300)):
            with self.subTest(left=left, right=right):
                # Espera ESE comando (reintenta si el tope de ~60 Hz lo descartó y salta un ALTO viejo).
                cmd_left, cmd_right = self._manejar(c, left, right)
                self.assertAlmostEqual(cmd_left, max(-0.8, min(0.8, left)), places=5)
                self.assertAlmostEqual(cmd_right, max(-0.8, min(0.8, right)), places=5)
                self.assertLessEqual(abs(cmd_left), 0.8 + 1e-6)
                self.assertLessEqual(abs(cmd_right), 0.8 + 1e-6)
                self.assertFalse(cmd_left != cmd_left)          # no NaN
        self._manejar(c, 0, 0)

    def test_rafaga_de_malos_desde_dos_clientes_no_aguanta_al_robot(self):
        """Dos clientes mandan comandos malos sin parar: el robot frena a los ~300 ms del último comando BUENO,
        y un comando bueno de un tercero después de la ráfaga funciona."""
        a, b = self.connect(), self.connect()
        self._manejar(a, 0.3, 0.3)
        t0 = time.monotonic()
        stop = threading.Event()
        malos = ['{"op":"teleop","left":NaN,"right":NaN}', '{"op":"teleop","left":1e400,"right":0}',
                 '{"op":"teleop","left":0.3}', '{"op":"teleop","left":[0.3],"right":0.3}', "[]", "no es json"]

        def spam(c):
            i = 0
            while not stop.wait(0.005):
                try:
                    c.send_text(malos[i % len(malos)])
                except OSError:
                    return
                i += 1

        ths = [threading.Thread(target=spam, args=(c,), daemon=True) for c in (a, b)]
        for t in ths:
            t.start()
        try:
            cmd = self._cmd()
            self.assertEqual((cmd["left"], cmd["right"]), (0.0, 0.0))
            self.assertLess(time.monotonic() - t0, 0.9)
            self.assertGreaterEqual(self._altos(), 1)
            self._altos_usados = self._altos()                  # ese ALTO ya se contó
        finally:
            stop.set()
            for t in ths:
                t.join()
        d = self.connect()
        self._manejar(d, 0.25, 0.25)
        self._manejar(d, 0, 0)

    def test_content_length_mentiroso_o_enorme_no_tumba_el_hilo(self):
        """Un Content-Length absurdo contesta 400 y no deja una excepción sin atrapar en el servidor (antes:
        MemoryError / OverflowError al intentar reservar ese cuerpo, y la conexión moría sin respuesta)."""
        for cl in (10**12, 2**63, 10**30):
            with self.subTest(cl=cl):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/teleop HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: {cl}\r\n\r\n{{}}"
                              .encode())
                    resp = s.recv(65536).decode()
                self.assertIn(" 4", resp.split("\r\n")[0], f"sin respuesta HTTP de error: {resp!r}")
        self._sin_comandos(0.1)


class TestRelojDesdeElPanel(unittest.TestCase):
    """Pausa, paso y velocidad del tiempo simulado: un valor que no es un número finito no llega al reloj."""

    def setUp(self):
        from agmen import clock

        self.addCleanup(clock.configure, clock.REAL)
        self.clock = clock.ClockServer(speed=1.0, paused=False, publish=False)
        self.panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, clock=self.clock)
        self.addCleanup(self.panel.server.server_close)

    def test_velocidad_y_paso_malos(self):
        import math

        for action in ("speed", "step"):
            for malo in (math.nan, math.inf, -math.inf, "2", "nan", None, True, [2], 0, -1, 1e9):
                if action == "step" and malo is None:
                    continue                                   # step sin valor = 0.1 s (lo que manda el botón)
                with self.subTest(action=action, valor=malo):
                    err = self.panel.clock_action(action, malo)
                    self.assertIsNotNone(err)
                    self.assertEqual((self.clock.speed, self.clock.paused), (1.0, False))
        self.assertIsNone(self.panel.clock_action("speed", 4))
        self.assertEqual(self.clock.speed, 4.0)
        self.assertIsNone(self.panel.clock_action("step", None))
        self.assertTrue(self.clock.paused)


class TestGrabaciones(unittest.TestCase):
    """RFC 0010: agmen web vuelta1.mcap (el navegador la lee por partes) y el botón ⏺."""

    def setUp(self):
        import tempfile

        from agmen import _mcap

        self.dir = tempfile.mkdtemp()
        self.path = str(Path(self.dir) / "vuelta.mcap")
        w = _mcap.Writer(self.path, chunk_size=2000, compression=self.compression)
        cid = w.add_channel("/cmd", "agmen", w.add_schema("MotorCommand", "agmen", MotorCommand.SCHEMA_TEXT.encode()))
        for i in range(200):
            w.add_message(cid, 1000 + i, 1000 + i, i, wire.encode(MotorCommand(i, -i), i, 1000 + i, topic="/cmd"))
        w.close()
        self.data = Path(self.path).read_bytes()
        self.panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, recording_file=self.path)
        self.panel.start()
        self.base = f"http://127.0.0.1:{self.panel.port}"

    compression = None

    def tearDown(self):
        self.panel.shutdown()

    def get(self, path, headers=None):
        req = urllib.request.Request(self.base + path, headers=headers or {})
        try:
            r = urllib.request.urlopen(req, timeout=5)
            return r.status, r.read(), r.headers
        except urllib.error.HTTPError as e:
            return e.code, e.read(), e.headers

    def test_por_partes(self):
        st = json.loads(self.get("/api/state")[1])
        self.assertEqual(st["recording_file"], {"name": "vuelta.mcap", "size": len(self.data)})
        self.assertIsNone(st["recording"], "agmen web no graba")
        status, body, h = self.get("/api/recording")
        self.assertEqual((status, body), (200, self.data))
        self.assertEqual(h["Accept-Ranges"], "bytes")
        status, body, h = self.get("/api/recording", {"Range": "bytes=10-109"})
        self.assertEqual((status, body, h["Content-Range"]), (206, self.data[10:110], f"bytes 10-109/{len(self.data)}"))
        self.assertEqual(self.get("/api/recording", {"Range": "bytes=-37"})[1], self.data[-37:])
        self.assertEqual(self.get("/api/recording", {"Range": f"bytes={len(self.data) - 5}-"})[1], self.data[-5:])
        self.assertEqual(self.get("/api/recording", {"Range": f"bytes={len(self.data)}-"})[0], 416)
        js = self.get("/mcap.js")[1]
        self.assertIn(b"AgmenMcap", js)

    def test_un_chunk_ya_descomprimido(self):
        from agmen import _mcap

        with _mcap.Reader(self.path) as r:
            first = r.chunks[0]
            raw = bytes(r._chunk_data(first))
        status, body, _ = self.get(f"/api/recording/chunk?start={first.start}")
        self.assertEqual((status, body), (200, raw))
        self.assertEqual(self.get("/api/recording/chunk?start=3")[0], 404)
        self.assertEqual(self.get("/api/recording/chunk?start=x")[0], 400)

    def test_un_chunk_danado_dice_que_hacer(self):
        from agmen import _mcap

        with _mcap.Reader(self.path) as r:
            c = r.chunks[1]
        with open(self.path, "r+b") as f:
            f.seek(c.start + c.length - 20)
            f.write(bytes(8))
        status, body, _ = self.get(f"/api/recording/chunk?start={c.start}")
        self.assertEqual(status, 400)
        self.assertIs(json.loads(body)["damaged"], True)
        self.assertIn("el chunk ", json.loads(body)["error"])
        self.assertNotIn(self.path, body.decode(), "mcap.js ya dice qué archivo")
        if shutil.which("node") is None:
            return
        script = """
            const M = require(process.argv[1]), [, , base, size] = process.argv;
            const src = M.urlSource(base + "/api/recording", Number(size), "vuelta.mcap", base + "/api/recording/chunk");
            M.open(src).then((r) => r.allMessages()).then(() => console.log("la leyó"), (e) => console.log(e.message));"""
        js = Path(_mcap.__file__).parent / "panel" / "mcap.js"
        r = subprocess.run(["node", "-e", script, str(js), self.base, str(len(self.data))], capture_output=True, text=True,
                           encoding="utf-8", timeout=30)
        self.assertRegex(r.stdout.strip(), r"^vuelta\.mcap tiene una parte dañada desde 0\.0 s: (?!.*tiene una parte)[^/]*\. Para rescatar lo "
                         r"demás en otro archivo, sin tocar este: agmen info --reparar vuelta\.mcap$", r.stderr)

    def test_grabar_sin_agmen_run_lo_dice(self):
        req = urllib.request.Request(self.base + "/api/record", data=b'{"action": "start"}', method="POST",
                                     headers={"X-Agmen": "1", "Content-Type": "application/json"})
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(req, timeout=5)
        self.assertIn("agmen run", json.loads(ctx.exception.read())["error"])


class TestGrabacionesZstd(TestGrabaciones):
    compression = "zstd"

    def setUp(self):
        from agmen import _mcap

        try:
            _mcap._need("zstd")
        except _mcap.McapError:
            self.skipTest("sin zstandard")
        super().setUp()


class TestBotonGrabar(unittest.TestCase):
    """El botón ⏺ del panel con agmen run: graba con el RecordingControl del Launcher."""

    def test_empezar_y_detener(self):
        import os
        import tempfile

        from agmen import hub as hubmod
        from agmen.record import RecordingControl

        hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        old = os.environ.get("AGMEN_HUB")
        os.environ["AGMEN_HUB"] = f"127.0.0.1:{hub.sock.getsockname()[1]}"
        stop = threading.Event()
        threading.Thread(target=hub.serve, args=(stop,), daemon=True).start()

        class FakeLauncher:   # lo que el panel usa de un Launcher
            def __init__(self):
                from agmen.run import LogBook
                self.logs = LogBook()
                self.recording = RecordingControl(["/cmd"], directory=tempfile.mkdtemp(), out=io_null())

            def nodes_info(self):
                return []

        def io_null():
            import io
            return io.StringIO()

        launcher = FakeLauncher()
        panel = Panel("127.0.0.1:0", None, "prueba", launcher, None, topics=False)
        panel.start()
        pub = Publisher(MotorCommand, "/cmd")
        try:
            c = ws.connect(f"ws://127.0.0.1:{panel.port}/ws", protocols=["agmen.ws.v1"])
            c.sock.settimeout(5)
            c.send_text(json.dumps({"op": "record", "action": "start"}))
            end = time.monotonic() + 5
            while not (launcher.recording.info()["recording"] and pub.subscribers) and time.monotonic() < end:
                time.sleep(0.02)
            for i in range(10):
                pub.publish(MotorCommand(i, i))
                time.sleep(0.01)
            time.sleep(0.3)
            st = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{panel.port}/api/state", timeout=5).read())
            self.assertTrue(st["recording"]["recording"])
            c.send_text(json.dumps({"op": "record", "action": "stop"}))
            end = time.monotonic() + 5
            while launcher.recording.info()["recording"] and time.monotonic() < end:
                time.sleep(0.02)
            time.sleep(0.2)
            info = launcher.recording.info()
            self.assertFalse(info["recording"])
            self.assertEqual(info["messages"], 10)
            self.assertTrue(Path(info["file"]).is_file())
            c.close()
        finally:
            pub.close()
            if launcher.recording.rec is not None:
                launcher.recording.stop()
            panel.shutdown()
            stop.set()
            if old is None:
                os.environ.pop("AGMEN_HUB", None)
            else:
                os.environ["AGMEN_HUB"] = old


class TestPerfilEnElPanel(unittest.TestCase):
    """El perfil de agmen run (RFC 0011 §3.2): el panel lo trae en /api/state y lo dice en grande."""

    def estado(self, **kw):
        panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, **kw)
        panel.start()
        try:
            snap = panel.snapshot()
            http = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{panel.port}/api/state", timeout=5).read())
        finally:
            panel.shutdown()
        return snap, http

    def test_sin_perfil_es_real(self):
        snap, http = self.estado()
        self.assertEqual(snap["profile"], "real")
        self.assertEqual(http["profile"], "real")

    def test_el_perfil_activo_sale_en_snapshot_y_en_api_state(self):
        for perfil in ("sim", "replay", "mesa", "real"):
            snap, http = self.estado(profile=perfil)
            self.assertEqual(snap["profile"], perfil)
            self.assertEqual(http["profile"], perfil)
            self.assertEqual(http["robot"], "prueba", "lo demás del estado sigue igual")

    def test_el_perfil_se_ve_en_el_snapshot_por_websocket(self):
        panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, profile="sim")
        panel.start()
        try:
            c = ws.connect(f"ws://127.0.0.1:{panel.port}/ws", protocols=["agmen.ws.v1"])
            c.sock.settimeout(5)
            try:
                states = []
                end = time.monotonic() + 5
                while not states and time.monotonic() < end:
                    m = c.recv()
                    if m is None:
                        break
                    if isinstance(m, str) and m.startswith("{") and '"profile"' in m:
                        states.append(json.loads(m))
                self.assertTrue(states, "el estado que empuja el panel trae el perfil")
                self.assertEqual(states[0]["profile"], "sim")
            finally:
                c.close()
        finally:
            panel.shutdown()

    def test_index_html_tiene_el_letrero(self):
        # Sin navegador: se revisa el código de la página (el letrero real hay que verlo en un navegador).
        html = (Path(__file__).resolve().parent / "agmen" / "panel" / "index.html").read_text(encoding="utf-8")
        self.assertIn('id="profile"', html)
        self.assertIn("SIMULACIÓN", html)
        self.assertIn("REPRODUCCIÓN", html)
        self.assertIn('"PERFIL "', html, "los demás perfiles: PERFIL MESA")
        self.assertIn("m.profile", html, "lee el perfil del estado")
        self.assertRegex(html, r'\$\("profile"\)')
        self.assertIn("el.textContent = label", html, "el nombre del perfil es texto, nunca HTML")
        # Ninguna línea mete el perfil o el letrero con innerHTML / insertAdjacentHTML / document.write.
        for line in html.splitlines():
            if "innerHTML" in line or "insertAdjacentHTML" in line or "document.write" in line:
                self.assertNotRegex(line, r"state\.profile|m\.profile|profileLabel|\$\(\"profile\"\)", line.strip())
        # "real" no lleva letrero.
        self.assertRegex(html, r'p === "real"\) return ""')

    def test_sin_playing_es_false(self):
        snap, http = self.estado()
        self.assertIs(snap["playing"], False)
        self.assertIs(http["playing"], False)
        snap, http = self.estado(profile="sim")
        self.assertIs(http["playing"], False)

    def test_playing_sale_en_snapshot_y_en_api_state_con_cualquier_perfil(self):
        for perfil in ("replay", "real", "mesa"):
            snap, http = self.estado(profile=perfil, playing=True)
            self.assertIs(snap["playing"], True, perfil)
            self.assertIs(http["playing"], True, perfil)
            self.assertEqual(http["profile"], perfil)

    def test_playing_va_por_websocket(self):
        panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, profile="real", playing=True)
        panel.start()
        try:
            c = ws.connect(f"ws://127.0.0.1:{panel.port}/ws", protocols=["agmen.ws.v1"])
            c.sock.settimeout(5)
            try:
                states = []
                end = time.monotonic() + 5
                while not states and time.monotonic() < end:
                    m = c.recv()
                    if m is None:
                        break
                    if isinstance(m, str) and m.startswith("{") and '"playing"' in m:
                        states.append(json.loads(m))
                self.assertTrue(states, "el estado que empuja el panel trae playing")
                self.assertIs(states[0]["playing"], True)
            finally:
                c.close()
        finally:
            panel.shutdown()

    def test_index_html_letrero_con_playing(self):
        html = (Path(__file__).resolve().parent / "agmen" / "panel" / "index.html").read_text(encoding="utf-8")
        self.assertIn("m.playing", html, "lee playing del estado")
        self.assertIn("playing: !!m.playing", html)
        self.assertIn("function profileLabel(p, playing)", html)
        self.assertIn("profileLabel(state.profile, state.playing)", html)
        # con playing: REPRODUCCIÓN, y el perfil si no es replay (PERFIL REAL / PERFIL MESA)
        self.assertRegex(html, r'if \(playing\) return "REPRODUCCIÓN" \+ \(p && p !== "replay" \? " · PERFIL " \+ p\.toUpperCase\(\) : ""\)')
        # sin playing sigue como antes
        self.assertIn('p === "sim" ? "SIMULACIÓN"', html)

    def test_index_html_muestra_el_perfil_de_la_grabacion_al_abrirla(self):
        html = (Path(__file__).resolve().parent / "agmen" / "panel" / "index.html").read_text(encoding="utf-8")
        self.assertRegex(html, r'\(i\.perfil \? ` · perfil \$\{i\.perfil\}` : ""\)')


class TestNombreDelPanel(unittest.TestCase):
    def test_el_panel_no_cambia_el_nombre_del_proceso(self):
        # En agmen run, el grabador y el reproductor viven en el proceso del panel: lo que
        # creen después no debe anunciarse como 'panel' (antes el panel ponía AGMEN_NODE en
        # el entorno de todo el proceso, desde su hilo; pasó en scripts/grabar_smoke.py).
        import os

        from agmen import hub as hubmod
        from agmen import pubsub

        hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        old_hub, old_node = os.environ.get("AGMEN_HUB"), os.environ.get("AGMEN_NODE")
        os.environ["AGMEN_HUB"] = f"127.0.0.1:{hub.sock.getsockname()[1]}"
        os.environ.pop("AGMEN_NODE", None)
        stop = threading.Event()
        threading.Thread(target=hub.serve, args=(stop,), daemon=True).start()
        before = pubsub.node_name()
        panel = Panel("127.0.0.1:0", None, "prueba", None, Teleop("/cmd/teleop", 0.5), topics=True)
        panel.start()
        pub = None
        try:
            end = time.monotonic() + 5
            nodes = lambda kind, topic: {e.node for e in list(hub.endpoints.values())   # noqa: E731
                                         if e.kind == kind and e.topic == topic}
            while "panel" not in nodes("sub", "*") and time.monotonic() < end:
                time.sleep(0.02)
            self.assertIn("panel", nodes("sub", "*"), "el receptor del panel se llama panel")
            self.assertIn("panel", nodes("pub", "/cmd/teleop"), "y su teleop también")
            self.assertIsNone(os.environ.get("AGMEN_NODE"))
            self.assertEqual(pubsub.node_name(), before)
            pub = pubsub._PurePublisher(MotorCommand, "/despues")
            while not nodes("pub", "/despues") and time.monotonic() < end:
                time.sleep(0.02)
            self.assertEqual(nodes("pub", "/despues"), {before}, "lo que se crea después no es el panel")
        finally:
            if pub is not None:
                pub.close()
            panel.shutdown()
            panel.teleop.pub.close()
            stop.set()
            for k, v in (("AGMEN_HUB", old_hub), ("AGMEN_NODE", old_node)):
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v


class TestReglaDeLaClave(unittest.TestCase):
    def test_en_la_red_siempre_hay_clave(self):
        from agmen.panel.server import choose_token, is_loopback
        self.assertFalse(is_loopback("0.0.0.0"))
        self.assertFalse(is_loopback("192.168.1.20"))
        self.assertTrue(is_loopback("127.0.0.1") and is_loopback("localhost"))
        a, b = choose_token(True, None), choose_token(True, None)
        self.assertTrue(a and b and a != b and len(a) >= 12)       # una nueva cada vez
        self.assertEqual(choose_token(True, "mi-clave-fija"), "mi-clave-fija")
        self.assertIsNone(choose_token(False, None))                 # en tu computadora no se pide
        self.assertEqual(choose_token(False, "mi-clave-fija"), "mi-clave-fija")


class TestClave(PanelCase):
    """Un panel con clave. Escucha en 127.0.0.1 (abrir 0.0.0.0 en una prueba haría
    saltar el firewall de Windows); la regla de cuándo hay clave se prueba arriba."""

    def setUp(self):
        self.listen = f"127.0.0.1:{puerto_libre()}"
        self.panel = Panel("127.0.0.1:0", self.listen, "prueba", None, None, topics=False, token="clave-de-prueba-123")
        self.panel.start()
        self.base = f"127.0.0.1:{self.panel.port}"
        self.clients, self.pubs = [], []

    def test_sin_clave_no_entra(self):
        self.assertEqual(self.panel.token, "clave-de-prueba-123")
        with self.assertRaises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"http://{self.base}/", timeout=5)
        self.assertEqual(e.exception.code, 401)
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(f"http://{self.base}/api/state", timeout=5)
        with self.assertRaises(ws.WebSocketError):
            self.connect()
        with self.assertRaises(ws.WebSocketError):
            self.connect(query="?t=otra-clave")

    def test_con_clave_si(self):
        r = urllib.request.urlopen(f"http://{self.base}/?t={self.panel.token}", timeout=5)
        self.assertIn(f"agmen_t={self.panel.token}", r.headers["Set-Cookie"])
        self.assertIn("HttpOnly", r.headers["Set-Cookie"])
        c = self.connect(query=f"?t={self.panel.token}")
        self.assertEqual(json.loads(c.recv())["op"], "hello")
        c2 = self.connect(headers={"Cookie": f"agmen_t={self.panel.token}"})   # el navegador usa la cookie
        self.assertEqual(json.loads(c2.recv())["op"], "hello")
        self.assertTrue(self.panel.url.endswith("?t=clave-de-prueba-123"))

    def test_sin_clave_nada_llega_a_los_logs(self):
        """Sin la clave, un POST malo al mando (JSON con NaN, o un Content-Length inválido) no escribe en los
        logs del panel: solo quien pasó la clave y el origen deja avisos."""
        for raw, cl in (('{"left": NaN, "right": 0}', None), ("{}", "+2")):
            with self.subTest(cl=cl):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/teleop HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: "
                              f"{cl or len(raw)}\r\n\r\n{raw}".encode())
                    resp = recv_all(s)
                self.assertRegex(resp.split("\r\n")[0], " 40[01] ")
        logs, _ = self.panel.logs.since(0)
        self.assertFalse([line for line in logs if "rechacé" in line["text"]], logs)

    def test_sin_clave_no_se_lee_el_cuerpo(self):
        """Sin la clave, el panel contesta 401 sin esperar el cuerpo (aquí nunca llega) ni reservar memoria
        para él, aunque declare 1 TB, y sin llegar al mando."""
        for cl in (100, 10**12):
            with self.subTest(cl=cl):
                s = socket.create_connection(("127.0.0.1", self.panel.port), timeout=5)
                with s:
                    s.sendall(f"POST /api/teleop HTTP/1.1\r\nHost: x\r\nX-Agmen: 1\r\nContent-Length: {cl}\r\n\r\n"
                              .encode())
                    resp = recv_all(s)                   # el panel cierra después de contestar
                self.assertIn(" 401 ", resp.split("\r\n")[0])
                self.assertIn("falta la clave", resp)
        req = urllib.request.Request(f"http://{self.base}/api/teleop", data=b'{"left": 0.1, "right": 0.1}',
                                     method="POST", headers={"X-Agmen": "1"})
        with self.assertRaises(urllib.error.HTTPError) as e:     # un cliente normal recibe su 401 entero
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(e.exception.code, 401)


class TestPuertoOcupado(unittest.TestCase):
    """[web] listen ocupado por otro robot (0.12.1, PENDIENTES de Arca9 #7): antes el
    hilo del panel tronaba con 'OSError: Address already in use' y el panel se quedaba
    sin datos. Ahora lo dice con palabras y sigue."""

    def test_lo_dice_y_sigue(self):
        otro = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        otro.bind(("127.0.0.1", 0))
        listen = f"127.0.0.1:{otro.getsockname()[1]}"
        panel = Panel("127.0.0.1:0", listen, "prueba", None, None, topics=False)
        try:
            panel.start()
            self.assertIn(f"el panel no puede escuchar en {listen} ([web] listen)", panel.listen_error)
            self.assertIn("otro robot", panel.listen_error)
            state = json.load(urllib.request.urlopen(f"http://127.0.0.1:{panel.port}/api/state", timeout=5))
            self.assertIn("no puede escuchar", state["stats"]["last_error"])
            time.sleep(0.3)
            names = {t.name for t in threading.enumerate()}
            self.assertNotIn("panel-udp", names)            # sin topics ni dirección: no hay nada que escuchar
        finally:
            panel.shutdown()
            otro.close()


class TestMandos(unittest.TestCase):
    """Los mandos del panel para cualquier tipo (RFC 0012): el navegador pide un botón
    o unos campos; el panel revisa, arma el mensaje y lo publica. Si el navegador se
    calla, no se publica nada más (no hay un ALTO que inventar)."""

    def setUp(self):
        from agmen.panel.command import Command, parse_command

        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(2)
        cfg = parse_command({"name": "Brazo", "target": f"127.0.0.1:{self.rx.getsockname()[1]}", "type": "MotorCommand",
                             "button": [{"label": "abre", "value": {"left": 0.25, "right": -0.5}}],
                             "fields": {"left": {"min": -1, "max": 1}}}, 0, Path("."))
        self.panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, commands=[Command(cfg)])
        self.panel.start()
        self.base = f"127.0.0.1:{self.panel.port}"
        self.clients = []

    def tearDown(self):
        for c in self.clients:
            c.close()
            c.wait_closed()
        self.panel.shutdown()
        self.rx.close()

    def connect(self):
        c = ws.connect(f"ws://{self.base}/ws", protocols=["agmen.ws.v1"])
        c.sock.settimeout(5)
        self.clients.append(c)
        return c

    def recibido(self):
        while True:
            env, payload = wire.parse(self.rx.recv(65536))
            if env.encoding != wire.ENC_SCHEMA:
                return MotorCommand.decode_payload(payload)

    def post(self, body, headers=None):
        req = urllib.request.Request(f"http://{self.base}/api/command", data=json.dumps(body).encode(), method="POST",
                                     headers=headers if headers is not None else {"X-Agmen": "1"})
        try:
            return json.load(urllib.request.urlopen(req, timeout=5))
        except urllib.error.HTTPError as e:
            return {"status": e.code, **json.load(e)}

    def test_websocket_boton_y_campos(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "command", "id": 0, "button": 0}))
        m = self.recibido()
        self.assertEqual((m.left, m.right), (0.25, -0.5))
        time.sleep(0.06)        # más que el tope de ~60 Hz aun con el reloj de Windows (de a ~15 ms)
        c.send_text(json.dumps({"op": "command", "id": 0, "fields": {"left": -0.75}}))
        m = self.recibido()
        self.assertEqual((m.left, m.right), (-0.75, -0.5))          # right: del botón (el inicio)
        c.send_text(json.dumps({"op": "command", "id": 0, "fields": {"left": 3}}))
        err = json.loads(self.recv_text(c, lambda m: m.get("op") == "error"))
        self.assertIn("fuera de su rango", err["msg"])
        c.send_text(json.dumps({"op": "command", "id": 0, "fields": {"right": 0.1}}))
        err = json.loads(self.recv_text(c, lambda m: m.get("op") == "error"))
        self.assertIn("'right' no tiene control", err["msg"])

    def recv_text(self, c, pred):
        end = time.monotonic() + 5
        while time.monotonic() < end:
            m = c.recv()
            if isinstance(m, str) and pred(json.loads(m)):
                return m
        self.fail("no llegó la respuesta")

    def test_si_el_navegador_se_calla_no_se_manda_nada_mas(self):
        c = self.connect()
        c.send_text(json.dumps({"op": "command", "id": 0, "button": "abre"}))
        self.recibido()
        c.close()
        c.wait_closed()
        self.rx.settimeout(0.6)
        with self.assertRaises(socket.timeout):     # ni un ALTO inventado: el receptor aplica su watchdog
            self.recibido()

    def test_nan_e_infinito_no_llegan_al_mando(self):
        """[[web.command]] ya revisaba cada valor (check_value): aquí, por el camino completo del panel."""
        import math

        c = self.connect()
        for raw in ('{"op": "command", "id": 0, "fields": {"left": NaN}}',
                    '{"op": "command", "id": 0, "fields": {"left": Infinity}}',
                    '{"op": "command", "id": 0, "fields": {"left": 1e999}}',
                    '{"op": "command", "id": 0, "button": NaN}'):
            with self.subTest(raw):
                c.send_text(raw)
                err = json.loads(self.recv_text(c, lambda m: m.get("op") == "error"))
                self.assertIn("no es JSON válido", err["msg"])
        # Un entero enorme es JSON válido, pero no cabe en f32: antes float() lanzaba OverflowError y tumbaba la
        # conexión (por WebSocket) o la dejaba sin respuesta (POST).
        enorme = "1" + "0" * 400
        c.send_text('{"op": "command", "id": 0, "fields": {"left": ' + enorme + '}}')
        err = json.loads(self.recv_text(c, lambda m: m.get("op") == "error"))["msg"]
        self.assertIn("no cabe en f32", err)
        self.assertIn("unos 401 dígitos", err)
        req = urllib.request.Request(f"http://{self.base}/api/command", method="POST", headers={"X-Agmen": "1"},
                                     data=('{"command": 0, "fields": {"left": ' + enorme + '}}').encode())
        with self.assertRaises(urllib.error.HTTPError) as cm:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(cm.exception.code, 400)
        self.assertIn("no cabe en f32", json.load(cm.exception)["error"])
        # Sin pasar por JSON (un nodo de Python que llama al panel): lo para check_value.
        for kw, msg in (({"fields": {"left": math.nan}}, "NaN ni infinito"),
                        ({"fields": {"left": -math.inf}}, "NaN ni infinito"),
                        ({"fields": {"left": "0.5"}}, "debe ser un número"),
                        ({"fields": {"left": None}}, "debe ser un número"),
                        ({"button": math.nan}, "botón"),
                        ({"fields": {"left": 10**400}}, "no cabe en f32"),
                        ({"fields": {"left": 10**5000}}, "no cabe en f32"),
                        ({"button": 10**5000}, "no tiene el botón un entero de unos 5001 dígitos")):
            with self.subTest(kw=kw):
                self.assertIn(msg, self.panel.command(0, **kw) or "")
        self.rx.settimeout(0.3)
        with self.assertRaises(socket.timeout):     # nada de lo malo se publicó
            self.recibido()
        self.rx.settimeout(2)
        c.send_text(json.dumps({"op": "command", "id": 0, "fields": {"left": 0.5}}))   # lo bueno sigue
        self.assertEqual(self.recibido().left, 0.5)

    def test_post_para_scripts(self):
        self.assertEqual(self.post({"command": "Brazo", "button": "abre"}), {"ok": True})
        self.assertEqual((self.recibido().left), 0.25)
        r = self.post({"command": "Brazo", "button": "abre"}, headers={})
        self.assertEqual(r["status"], 403)                             # sin X-Agmen: CSRF
        self.assertIn("no hay un mando 'Pinza'", self.post({"command": "Pinza", "button": 0})["error"])
        self.assertIn("di qué mandar", self.post({"command": 0})["error"])
        state = json.load(urllib.request.urlopen(f"http://{self.base}/api/state", timeout=5))
        (cmd,) = state["commands"]
        self.assertEqual((cmd["name"], cmd["type"], [b["label"] for b in cmd["buttons"]]), ("Brazo", "MotorCommand", ["abre"]))
        self.assertEqual(cmd["controls"][0]["path"], "left")


class TestQuienMandaEnElPanel(PanelCase):
    def test_el_estado_del_mux_llega_al_panel(self):
        from agmen.msgs import MuxEstado

        pub = self.pub(MuxEstado, "/mux/mando")
        st = None
        for _ in range(50):
            pub.publish(MuxEstado(mux="mando", entrada="panel", topic="/arca9/comando/panel", prioridad=10,
                                  desde=wire.now_ns() - 2_000_000_000, antes="poses", callada=False, fuente=0xAB,
                                  cambios=4))
            time.sleep(0.05)
            st = json.load(urllib.request.urlopen(f"http://{self.base}/api/state", timeout=5))
            if st["muxes"]:
                break
        (m,) = st["muxes"]
        self.assertEqual((m["state_topic"], m["mux"], m["entrada"], m["prioridad"], m["antes"], m["fuente"], m["cambios"]),
                         ("/mux/mando", "mando", "panel", 10, "poses", "00000000000000ab", 4))
        self.assertGreaterEqual(m["hace_s"], 2.0)
        self.assertFalse(m["stale"])


class TestFoxglove(PanelCase):
    def test_protocolo_foxglove(self):
        pub = self.pub(Articulaciones, "/arca9/q")
        pub.publish(Articulaciones([1, 2, 3], 1))      # el panel aprende el esquema (anuncio)
        time.sleep(0.3)
        c = self.connect(protocol="foxglove.websocket.v1", headers={"Origin": "https://app.foxglove.dev"})
        self.assertEqual(c.protocol, "foxglove.websocket.v1")
        info = json.loads(c.recv())
        self.assertEqual(info["op"], "serverInfo")
        self.assertIn("json", info["supportedEncodings"])
        adv = json.loads(c.recv())
        self.assertEqual(adv["op"], "advertise")
        ch = next(x for x in adv["channels"] if x["topic"] == "/arca9/q")
        self.assertEqual((ch["encoding"], ch["schemaEncoding"], ch["schemaName"]), ("json", "jsonschema", "Articulaciones"))
        js = json.loads(ch["schema"])
        self.assertEqual(js["properties"]["q"], {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3})
        self.assertEqual(js["properties"]["modo"]["type"], "integer")
        c.send_text(json.dumps({"op": "subscribe", "subscriptions": [{"id": 7, "channelId": ch["id"]}]}))
        time.sleep(0.2)
        pub.publish(Articulaciones([0.5, -1, 4], 2))
        m = self.recv_until(c, lambda m: isinstance(m, bytes))
        op, sub, stamp = struct.unpack_from("<BIQ", m)
        self.assertEqual((op, sub), (1, 7))
        self.assertGreater(stamp, 1_600_000_000 * 10**9)
        self.assertEqual(json.loads(m[13:]), {"q": [0.5, -1.0, 4.0], "modo": 2})

    def test_marcos_con_el_arbol_que_llega_despues(self):
        """RFC 0013 §3.10, por la red de verdad: Foxglove ya está conectado cuando llega /frames; /odom pasa a
        foxglove.Odometry y aparece /tf, sin reconectar. Las cuentas, en test_foxglove_marcos.py."""
        from agmen import msgs

        odom, frames = self.pub(msgs.Odometry, "/odom"), self.pub(msgs.FrameTree, "/frames")
        c = self.connect(protocol="foxglove.websocket.v1")
        odom.publish(msgs.Odometry())
        tipos, retirados, datos = {}, [], []

        def leer(cond):
            def ver(m):
                if isinstance(m, bytes):
                    sid = struct.unpack_from("<BIQ", m)[1]
                    datos.append((sid, json.loads(m[13:])))
                else:
                    m = json.loads(m)
                    retirados.extend(m.get("channelIds", ()))
                    for ch in m.get("channels", ()):
                        tipos[ch["topic"], ch["schemaName"]] = ch["id"]
                        c.send_text(json.dumps({"op": "subscribe", "subscriptions": [
                            {"id": ch["id"] + 100, "channelId": ch["id"]}]}))
                return cond()
            self.recv_until(c, ver)

        leer(lambda: ("/odom", "Odometry") in tipos)
        frames.publish(msgs.FrameTree(frames=[
            msgs.Frame(name="odom"),
            msgs.Frame(name="base_link", parent="odom", kind=msgs.FrameKind.TOPIC, topic="/odom"),
            msgs.Frame(name="imu", parent="base_link", translation=msgs.Vector3(0.05, 0, 0.03))]))
        leer(lambda: len({k for k in tipos if k[1] in ("foxglove.Odometry", "foxglove.FrameTransforms")}) == 2)
        self.assertEqual(retirados, [tipos["/odom", "Odometry"]])
        leer(lambda: datos and datos[-1][0] == tipos["/tf", "foxglove.FrameTransforms"] + 100)
        self.assertEqual([x["child_frame_id"] for x in datos[-1][1]["transforms"]], ["imu"], "los fijos, al suscribirse")
        time.sleep(0.2)
        odom.publish(msgs.Odometry(msgs.Pose(msgs.Vector3(1, 2, 0))))
        leer(lambda: datos[-1][0] == tipos["/odom", "foxglove.Odometry"] + 100)
        self.assertEqual((datos[-1][1]["frame_id"], datos[-1][1]["body_frame_id"]), ("odom", "base_link"))
        self.assertIn("base_link", [x["child_frame_id"] for _, m in datos for x in m.get("transforms", ())])

    def test_un_foxglove_que_no_lee_no_frena_al_panel(self):
        from agmen import msgs
        from agmen.panel import foxglove_live

        frames = [msgs.Frame(name="r")] + [msgs.Frame(name=f"marco_{i}", parent="r") for i in range(400)]
        fp, qp = self.pub(msgs.FrameTree, "/frames"), self.pub(Articulaciones, "/arca9/q")
        with mock.patch.object(foxglove_live, "FIXED_PERIOD_S", 0.005):       # 400 marcos, 200 veces por segundo
            fp.publish(msgs.FrameTree(frames=frames))
            time.sleep(0.3)
            c = self.connect(protocol="foxglove.websocket.v1")
            adv = json.loads([c.recv(), c.recv()][1])
            c.send_text(json.dumps({"op": "subscribe", "subscriptions": [
                {"id": 1, "channelId": next(x["id"] for x in adv["channels"] if x["topic"] == "/tf")}]}))
            # …y no vuelve a leer.
            nav = self.connect()
            nav.send_text(json.dumps({"op": "subscribe", "topic": "/arca9/q", "max_hz": 0}))
            end = time.monotonic() + 15
            while not self.panel.bridge.info()["dropped"] and time.monotonic() < end:
                time.sleep(0.05)
            self.assertGreater(self.panel.bridge.info()["dropped"], 0, "la cola del que no lee se llenó")
            t0 = time.monotonic()
            for k in range(50):
                qp.publish(Articulaciones([k, 0, 0], 1))
                time.sleep(0.002)
            llegan = []
            self.recv_until(nav, lambda m: isinstance(m, bytes) and wire.parse(m)[0].encoding != wire.ENC_SCHEMA
                            and (llegan.append(m) or len(llegan) >= 50))
            self.assertLess(time.monotonic() - t0, 3.0)

    def test_el_vigilante_no_espera_a_un_foxglove_hostil(self):
        """RFC 0013, reto 11: con decenas de miles de suscripciones y canales inventados, sin parar, el alto por
        falta de señal (300 ms) sale a tiempo. Antes, 30 000 hacia /tf congelaban el puente 6 s."""
        from agmen import msgs

        # Un mundo aparte: con teleoperación, que PanelCase arma en setUp.
        self.panel.teleop = Teleop(f"127.0.0.1:{puerto_libre()}", 0.8)
        frames = [msgs.Frame(name="r")] + [msgs.Frame(name=f"m{i}", parent="r") for i in range(50)]
        self.pub(msgs.FrameTree, "/frames").publish(msgs.FrameTree(frames=frames))
        time.sleep(0.3)
        malos = [self.connect(protocol="foxglove.websocket.v1") for _ in range(2)]
        c = malos[0]
        c.recv()
        tf = next(x["id"] for x in json.loads(c.recv())["channels"] if x["topic"] == "/tf")
        # Cada mensaje, casi del máximo: 24 500 ids hacia /tf en 7 mensajes, uno de canales inventados y las bajas.
        subs = [json.dumps({"op": "subscribe", "subscriptions": [{"id": i, "channelId": canal(i)}
                                                                 for i in range(k * 3500, (k + 1) * 3500)]})
                for k, canal in [*((k, lambda i: tf) for k in range(7)), (7, lambda i: 10_000 + i)]]
        bajas = json.dumps({"op": "unsubscribe", "subscriptionIds": list(range(100_000, 115_000))})
        self.assertLess(max(map(len, (*subs, bajas))), ws.MAX_CLIENT_MESSAGE)
        parar = threading.Event()

        def atacar(c):
            while not parar.is_set():
                for m in (*subs, bajas):
                    c.send_text(m)
                time.sleep(0.05)

        nav = self.connect()
        peor = 0.0
        hilos = [threading.Thread(target=atacar, args=(c,), daemon=True) for c in malos]
        try:
            for h in hilos:
                h.start()
            time.sleep(0.3)
            for _ in range(3):
                # Como el navegador, cada 50 ms: el mando ignora lo que llega a menos de 15 ms del anterior.
                end = time.monotonic() + 10
                while self.panel.teleop.last_cmd == (0.0, 0.0) and time.monotonic() < end:
                    nav.send_text(json.dumps({"op": "teleop", "left": 0.5, "right": 0.5}))
                    time.sleep(0.05)
                self.assertEqual(self.panel.teleop.last_cmd, (0.5, 0.5), "el comando nunca salió")
                t0 = time.monotonic()
                while self.panel.teleop.last_cmd != (0.0, 0.0) and time.monotonic() < end:
                    time.sleep(0.002)
                self.assertEqual(self.panel.teleop.last_cmd, (0.0, 0.0), "el alto nunca salió")
                peor = max(peor, time.monotonic() - t0)
        finally:
            parar.set()
            for h in hilos:
                h.join(5)
        # 300 ms, más los 100 del reloj del vigilante, más lo que tarde una máquina ocupada.
        self.assertLess(peor, 2.0)

    def test_foxglove_desde_pagina_ajena_no(self):
        with self.assertRaises(ws.WebSocketError):
            self.connect(protocol="foxglove.websocket.v1", headers={"Origin": "https://pagina-mala.com"})

    def test_subprotocolo_desconocido(self):
        with self.assertRaises(ws.WebSocketError):
            self.connect(protocol="mqtt")


if __name__ == "__main__":
    unittest.main()
