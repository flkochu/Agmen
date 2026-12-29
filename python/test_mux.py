"""Pruebas de la prioridad de comandos (agmen mux). Con sockets locales reales.

    python -m unittest discover -s python
"""

import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path

import agmen
from agmen import wire
from agmen.mux import Mux, MuxInput, parse_input
from agmen.pubsub import RawSubscriber
from agmen.run import ConfigError, load_config


@dataclass
class Cmd(wire.Message):
    left: float
    right: float

    NAME = "MotorCommand"
    SCHEMA = "MotorCommand{f32 left;f32 right}"
    _FMT = struct.Struct("<2f")

    def encode_payload(self) -> bytes:
        return self._FMT.pack(self.left, self.right)

    @classmethod
    def decode_payload(cls, payload: bytes):
        cls.check_payload_size(payload, cls._FMT.size)
        return cls(*cls._FMT.unpack(payload))


class TestMux(unittest.TestCase):
    def setUp(self):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(0.5)
        out = f"127.0.0.1:{self.rx.getsockname()[1]}"
        self.logs = []
        self.mux = Mux([MuxInput("cerebro", "127.0.0.1:0", 1), MuxInput("teleop", "127.0.0.1:0", 10)],
                       out, hold_ms=300, log=self.logs.append)
        self.teleop = next(i for i in self.mux.inputs if i.name == "teleop")
        self.cerebro = next(i for i in self.mux.inputs if i.name == "cerebro")

    def tearDown(self):
        self.mux.close()
        self.rx.close()

    def recv(self):
        h, msg = wire.decode(Cmd, self.rx.recv(65536))
        return h.seq, (round(msg.left, 2), round(msg.right, 2))

    def send(self, inp, left, right, t, seq=7):
        return self.mux.handle(inp, wire.encode(Cmd(left, right), seq, 123), t)

    def test_una_sola_fuente_pasa_y_se_renumera(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.0, seq=500))
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.05, seq=501))
        self.assertEqual(self.recv(), (0, (0.6, 0.6)))
        self.assertEqual(self.recv(), (1, (0.6, 0.6)))

    def test_teleop_le_gana_al_cerebro_y_luego_lo_suelta(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.00))
        self.assertTrue(self.send(self.teleop, 0.8, 0.3, 0.05))        # entra el humano
        self.assertFalse(self.send(self.cerebro, 0.6, 0.6, 0.10))      # el cerebro se descarta
        self.assertTrue(self.send(self.teleop, 0.8, 0.3, 0.15))
        self.assertFalse(self.send(self.cerebro, 0.6, 0.6, 0.40))      # 250 ms sin teleop: aún manda
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.50))       # 350 ms: el mando regresa
        got = [self.recv() for _ in range(4)]
        self.assertEqual([v for _, v in got], [(0.6, 0.6), (0.8, 0.3), (0.8, 0.3), (0.6, 0.6)])
        self.assertEqual([s for s, _ in got], [0, 1, 2, 3])            # una sola secuencia continua
        self.assertEqual(self.mux.dropped["cerebro"], 2)
        self.assertIn("manda 'teleop' (prioridad 10)", self.logs)
        self.assertEqual(self.logs.count("manda 'cerebro' (prioridad 1)"), 2)

    def test_nadie_habla_no_inventa_nada(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.send(self.cerebro, 0.6, 0.6, 0.0)
        self.recv()
        self.mux._update_active(1.0)
        self.assertIsNone(self.mux.active)
        self.assertTrue(any("nadie manda" in line for line in self.logs))
        with self.assertRaises(socket.timeout):
            self.rx.recv(65536)

    def test_otro_tipo_de_mensaje_se_rechaza(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.send(self.cerebro, 0.6, 0.6, 0.0)
        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        self.assertFalse(self.mux.handle(self.teleop, imu, 0.01))
        self.assertEqual(self.mux.errors["teleop"], 1)
        self.assertEqual(self.mux.active, "cerebro")   # un paquete erróneo no roba el mando

    def test_un_dato_de_otro_tipo_antes_del_anuncio_no_fija_el_tipo(self):
        """Antes, el primer paquete fijaba el tipo aunque se descartara: un ImuSample que llegara primero dejaba
        al mux rechazando el anuncio bueno y al actuador sin mando hasta reiniciarlo."""
        import contextlib
        import io

        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.mux.handle(self.teleop, imu, 0.0))
        self.assertEqual(self.mux.untyped["teleop"], 1)          # se descarta como sin tipo
        self.assertIsNone(self.mux.type_id)                      # y no fija nada
        self.anuncia(self.cerebro, 0.05)
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.10))
        self.assertEqual(self.recv(), (0, (0.6, 0.6)))
        self.assertEqual(self.mux.errors, {"teleop": 0, "cerebro": 0})

    def test_anuncios_de_tipos_distintos_gana_el_primero_y_nombra_la_entrada(self):
        import contextlib
        import io

        self.anuncia(self.cerebro, 0.0)
        imu_ann = wire.encode_announcement(wire.ImuSample.SCHEMA_TEXT, "/cmd")
        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.mux.handle(self.teleop, imu_ann, 0.01))
            self.assertFalse(self.mux.handle(self.teleop, imu_ann, 0.02))
            self.assertFalse(self.mux.handle(self.teleop, imu, 0.03))
        self.assertEqual(self.mux.schema_text, Cmd.SCHEMA_TEXT)  # gana el primero
        self.assertEqual(self.mux.errors["teleop"], 3)
        avisos = err.getvalue().splitlines()
        self.assertEqual(len(avisos), 1, avisos)                 # una vez por entrada
        self.assertIn("la entrada 'teleop' manda otro tipo de mensaje", avisos[0])
        self.assertIn("que anunció primero 'cerebro'", avisos[0])
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.10))  # el bueno sigue pasando
        self.assertEqual(self.recv(), (0, (0.6, 0.6)))

    def test_otro_tipo_no_sostiene_el_mando_y_el_freno_actua(self):
        """La que manda deja de mandar comandos buenos y solo manda otro tipo (anuncio y datos) más tiempo que el
        hold: es como si se hubiera callado. Nadie manda, no sale nada y el receptor frena."""
        import contextlib
        import io

        self.anuncia(self.teleop, 0.0)
        self.assertTrue(self.send(self.teleop, 0.5, 0.5, 0.00))   # teleop toma el mando
        imu_ann = wire.encode_announcement(wire.ImuSample.SCHEMA_TEXT, "/cmd")
        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            for k in range(1, 9):                                 # de 0.05 a 0.40 s: más que los 300 ms del hold
                self.assertFalse(self.mux.handle(self.teleop, imu_ann if k % 2 else imu, k * 0.05))
        self.assertEqual(self.mux.errors["teleop"], 8)
        self.assertEqual(self.mux.last_rx["teleop"], 0.00)       # lo de otro tipo no cuenta como hablar
        self.mux._update_active(0.35)                            # 350 ms sin comandos buenos
        self.assertIsNone(self.mux.active)
        self.assertTrue(any("nadie manda" in line for line in self.logs))
        self.assertEqual(self.recv(), (0, (0.5, 0.5)))           # solo salió el bueno
        with self.assertRaises(socket.timeout):
            self.rx.recv(65536)
        self.assertTrue(self.send(self.cerebro, 0.2, 0.2, 0.41))  # el mando lo toma el de menos prioridad
        self.assertEqual(self.recv(), (1, (0.2, 0.2)))

    def test_otro_tipo_de_mayor_prioridad_no_le_quita_el_mando_a_la_que_lo_tiene(self):
        import contextlib
        import io

        self.anuncia(self.cerebro, 0.0)
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.00))  # cerebro (prioridad 1) manda
        self.assertEqual(self.recv(), (0, (0.6, 0.6)))
        imu_ann = wire.encode_announcement(wire.ImuSample.SCHEMA_TEXT, "/cmd")
        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):                     # teleop (prioridad 10) manda otro tipo
            self.assertFalse(self.mux.handle(self.teleop, imu_ann, 0.05))
            self.assertFalse(self.mux.handle(self.teleop, imu, 0.10))
        self.assertEqual(self.mux.active, "cerebro")
        self.assertNotIn("teleop", self.mux.last_rx)
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.15))  # el cerebro sigue mandando
        self.assertEqual(self.recv(), (1, (0.6, 0.6)))
        self.assertEqual((self.mux.dropped["cerebro"], self.mux.changes), (0, 1))
        self.assertNotIn("manda 'teleop' (prioridad 10)", self.logs)

    def _rechazado_no_fija_el_tipo(self, malo: bytes) -> None:
        """Un anuncio que el mux no acepta llega primero: el tipo sigue sin fijarse y el bueno, después, sí lo fija."""
        import contextlib
        import io

        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.mux.handle(self.teleop, malo, 0.0))
        self.assertEqual(self.mux.errors["teleop"], 1)
        self.assertIsNone(self.mux.type_id)
        self.assertIsNone(self.mux.schema_text)
        self.anuncia(self.cerebro, 0.05)                         # el bueno fija el tipo (y se reenvía)
        self.assertEqual(self.mux.schema_text, Cmd.SCHEMA_TEXT)
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.10))
        self.assertEqual(self.recv(), (0, (0.6, 0.6)))
        self.assertNotIn("otro tipo", err.getvalue())

    def test_un_anuncio_arrow_antes_del_bueno_no_fija_el_tipo(self):
        self._rechazado_no_fija_el_tipo(wire.encode_announcement("TextoMux{string s}", "/cmd"))
        self.assertTrue(any("campos de tamaño variable" in line for line in self.logs), self.logs)

    def test_un_anuncio_mal_formado_antes_del_bueno_no_fija_el_tipo(self):
        # El schema_id dice ImuSample pero el texto ya no coincide con él (un campo cambiado de nombre).
        malo = wire.encode_announcement(wire.ImuSample.SCHEMA_TEXT, "/cmd").replace(b"f32 gz", b"f32 gw")
        self._rechazado_no_fija_el_tipo(malo)
        self.assertTrue(any("no coincide con su schema_id" in line for line in self.logs), self.logs)

    def test_el_aviso_de_otro_tipo_sale_una_vez_por_entrada(self):
        import contextlib
        import io
        from unittest import mock

        self.anuncia(self.cerebro, 0.0)
        imu_ann = wire.encode_announcement(wire.ImuSample.SCHEMA_TEXT, "/cmd")
        imu = wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, 0)
        err = io.StringIO()
        # El reloj de los avisos quieto: todos los descartes caen en el mismo segundo.
        with contextlib.redirect_stderr(err), mock.patch("agmen.mux.time") as reloj:
            reloj.monotonic.return_value = 100.0
            for k, (inp, data) in enumerate([(self.teleop, imu_ann), (self.teleop, imu), (self.cerebro, imu),
                                             (self.teleop, imu), (self.cerebro, imu_ann), (self.cerebro, imu)]):
                self.assertFalse(self.mux.handle(inp, data, 0.01 * (k + 1)))
        self.assertEqual(self.mux.errors, {"teleop": 3, "cerebro": 3})
        avisos = err.getvalue().splitlines()
        self.assertEqual(len(avisos), 2, avisos)                 # uno por cada entrada
        self.assertIn("la entrada 'teleop' manda otro tipo de mensaje", avisos[0])
        self.assertIn("la entrada 'cerebro' manda otro tipo de mensaje", avisos[1])
        # Tras el aviso, los descartes de ese mismo segundo no escriben otra línea por el log.
        self.assertFalse([line for line in self.logs if "otro tipo" in line], self.logs)

    def test_basura_se_rechaza(self):
        self.assertFalse(self.mux.handle(self.teleop, b"hola", 0.0))
        self.assertFalse(self.mux.handle(self.teleop, b"XYZ" + bytes(29), 0.0))
        self.assertEqual(self.mux.errors["teleop"], 2)
        self.assertIsNone(self.mux.active)

    def test_un_anuncio_no_roba_el_mando(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.00))
        ann = wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd")
        self.assertFalse(self.mux.handle(self.teleop, ann, 0.05))   # el panel solo anunció
        self.assertTrue(self.send(self.cerebro, 0.6, 0.6, 0.10))    # el cerebro sigue mandando
        self.assertEqual(self.mux.active, "cerebro")
        self.assertEqual(self.mux.schema_text, Cmd.SCHEMA_TEXT)

    def test_la_salida_es_una_sola_fuente(self):
        self.anuncia(self.cerebro, 0.0)             # sin el anuncio del tipo el mux no reenvía comandos
        self.send(self.cerebro, 0.6, 0.6, 0.0)
        self.send(self.teleop, 0.8, 0.3, 0.05)
        e1, _ = wire.decode(Cmd, self.rx.recv(65536))
        e2, _ = wire.decode(Cmd, self.rx.recv(65536))
        self.assertEqual(e1.source_id, self.mux.source_id)
        self.assertEqual(e2.source_id, self.mux.source_id)

    def anuncia(self, inp, t):
        self.assertFalse(self.mux.handle(inp, wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd"), t))
        env, _ = wire.parse(self.rx.recv(65536))                 # el mux reenvía el anuncio a la salida
        self.assertEqual(env.encoding, wire.ENC_SCHEMA)

    def test_no_finito_se_descarta_avisa_una_vez_por_campo_y_el_freno_actua(self):
        import contextlib
        import io

        self.anuncia(self.teleop, 0.0)
        self.assertTrue(self.send(self.teleop, 0.5, 0.5, 0.00))
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.send(self.teleop, float("nan"), 0.5, 0.10))
            self.assertFalse(self.send(self.teleop, 0.5, float("inf"), 0.20))
            self.assertFalse(self.send(self.teleop, float("-inf"), 0.0, 0.30))
            self.assertFalse(self.send(self.cerebro, 0.1, float("nan"), 0.35))
        self.assertEqual(self.mux.nonfinite, {"teleop": 3, "cerebro": 1})
        avisos = err.getvalue().splitlines()
        self.assertEqual(avisos, [
            f"[agmen] ⚠ mux '{self.mux.output}': descarté un comando de 'teleop' con un valor no finito "
            "(left=nan). Revisa ese nodo.",
            f"[agmen] ⚠ mux '{self.mux.output}': descarté un comando de 'teleop' con un valor no finito "
            "(right=inf). Revisa ese nodo.",            # otro campo: otro aviso (el segundo de left, ya no)
            f"[agmen] ⚠ mux '{self.mux.output}': descarté un comando de 'cerebro' con un valor no finito "
            "(right=nan). Revisa ese nodo."])
        # Los descartados no sostienen el mando: a los 300 ms del último bueno, nadie manda y el receptor frena.
        self.mux._update_active(0.31)
        self.assertIsNone(self.mux.active)
        self.assertEqual(self.recv(), (0, (0.5, 0.5)))           # solo salió el bueno
        with self.assertRaises(socket.timeout):
            self.rx.recv(65536)
        self.assertIn("no_finitos=3", self.mux.summary())
        # Un comando bueno después sí pasa.
        self.assertTrue(self.send(self.cerebro, 0.2, 0.2, 0.40))
        self.assertEqual(self.recv(), (1, (0.2, 0.2)))

    def test_sin_tipo_no_reenvia_nada_y_avisa_una_vez(self):
        """Si el mux arranca (o se reinicia) después que el publicador, no sabe qué bytes son números hasta el
        siguiente anuncio: mientras tanto no reenvía ningún comando, ni bueno ni con NaN."""
        import contextlib
        import io

        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.send(self.teleop, float("nan"), 0.5, 0.00))
            self.assertFalse(self.send(self.teleop, 0.5, 0.5, 0.05))
            self.assertFalse(self.send(self.cerebro, 0.2, 0.2, 0.10))
        self.assertEqual(self.mux.untyped, {"teleop": 2, "cerebro": 1})
        self.assertEqual(self.mux.nonfinite, {"teleop": 0, "cerebro": 0})
        self.assertIsNone(self.mux.active)                       # no toman el mando
        self.assertNotIn("teleop", self.mux.last_rx)             # ni lo sostienen
        self.assertEqual(err.getvalue().splitlines(), [
            f"[agmen] ⚠ mux '{self.mux.output}': todavía no conozco el tipo de los mensajes; no reenvío comandos "
            "hasta que llegue su anuncio (a lo más ~1 s)."])
        self.assertIn("teleop: reenviados=0 descartados=0 errores=0 no_finitos=0 sin_tipo=2", self.mux.summary())
        # Llega el anuncio (se reenvía): pasan los buenos y se descartan los no finitos.
        self.anuncia(self.cerebro, 0.20)
        with contextlib.redirect_stderr(err):
            self.assertFalse(self.send(self.teleop, float("nan"), 0.5, 0.25))
            self.assertTrue(self.send(self.teleop, 0.5, 0.5, 0.30))
            self.assertTrue(self.send(self.teleop, 0.7, 0.7, 0.32, seq=8))
        self.assertEqual(self.recv(), (0, (0.5, 0.5)))
        self.assertEqual(self.recv(), (1, (0.7, 0.7)))
        with self.assertRaises(socket.timeout):
            self.rx.recv(65536)
        self.assertEqual(self.mux.untyped, {"teleop": 2, "cerebro": 1})
        self.assertEqual(self.mux.nonfinite["teleop"], 1)
        self.assertEqual(err.getvalue().count("todavía no conozco el tipo"), 1)

    def test_no_finito_en_cualquier_tipo_y_en_arreglos(self):
        import contextlib
        import io

        @dataclass
        class Pose(wire.Message):
            SCHEMA = "PoseMux{u32 n; f64[3] p; Q{f32 w} q}"
            n: int
            p: list
            q: dict

        self.assertFalse(self.mux.handle(self.cerebro, wire.encode_announcement(Pose.SCHEMA_TEXT, "/p"), 0.0))
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            ok = self.mux.handle(self.cerebro, wire.encode(Pose(1, [1.0, 2.0, 3.0], {"w": 1.0}), 0, 1), 0.01)
            nan_p = self.mux.handle(self.cerebro, wire.encode(Pose(1, [1.0, float("nan"), 3.0], {"w": 1.0}), 0, 1),
                                    0.02)
            inf_q = self.mux.handle(self.cerebro, wire.encode(Pose(1, [1.0, 2.0, 3.0], {"w": float("-inf")}), 0, 1),
                                    0.03)
        self.assertEqual((ok, nan_p, inf_q), (True, False, False))
        self.assertEqual(self.mux.nonfinite["cerebro"], 2)
        self.assertIn("(p[1]=nan)", err.getvalue())
        self.assertIn("(q.w=-inf)", err.getvalue())
        self.assertEqual(err.getvalue().count("\n"), 2)        # una vez por entrada y campo

    def test_prioridades_repetidas(self):
        with self.assertRaises(ValueError):
            Mux([MuxInput("a", "127.0.0.1:0", 1), MuxInput("b", "127.0.0.1:0", 1)], "127.0.0.1:9")

    def test_parse_input(self):
        self.assertEqual(parse_input("teleop=127.0.0.1:7510@10"), MuxInput("teleop", "127.0.0.1:7510", 10))
        with self.assertRaises(ValueError):
            parse_input("teleop=127.0.0.1:7510")


BASE = '[[node]]\nname = "motor"\ncmd = "./motor"\n'
MUX = '''
[[mux]]
name = "ruedas"
output = "127.0.0.1:7500"

[[mux.input]]
name = "teleop"
listen = "127.0.0.1:7510"
priority = 10

[[mux.input]]
name = "cerebro"
listen = "127.0.0.1:7511"
priority = 1
'''


class TestQuienManda(unittest.TestCase):
    """El mux dice quién manda (RFC 0012): agmen.msgs.MuxEstado en /mux/<nombre>."""

    def setUp(self):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.logs = []
        self.mux = Mux([MuxInput("cerebro", "127.0.0.1:0", 1), MuxInput("teleop", "127.0.0.1:0", 10)],
                       f"127.0.0.1:{self.rx.getsockname()[1]}", hold_ms=300, log=self.logs.append, name="ruedas")
        self.teleop = next(i for i in self.mux.inputs if i.name == "teleop")
        self.cerebro = next(i for i in self.mux.inputs if i.name == "cerebro")
        # Sin el anuncio del tipo el mux no reenvía comandos; el anuncio no cambia quién manda.
        self.mux.handle(self.cerebro, wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd"), 0.0)
        self.rx.settimeout(0.5)
        self.rx.recv(65536)                              # el anuncio reenviado a la salida

    def tearDown(self):
        self.mux.close()
        self.rx.close()

    def send(self, inp, t, source):
        return self.mux.handle(inp, wire.encode(Cmd(0.5, 0.5), 1, 123, source_id=source), t)

    def test_cambios_y_quien_se_callo(self):
        st = self.mux.state()
        self.assertEqual((st["mux"], st["entrada"], st["prioridad"], st["cambios"], st["fuente"]), ("ruedas", "", 0, 0, 0))
        self.send(self.cerebro, 0.0, 0xC0)
        st = self.mux.state()
        self.assertEqual((st["entrada"], st["topic"], st["prioridad"], st["antes"], st["callada"], st["fuente"],
                          st["cambios"]), ("cerebro", "127.0.0.1:0", 1, "", False, 0xC0, 1))
        self.send(self.teleop, 0.05, 0x7E)               # entra el de más prioridad: nadie se calló
        st = self.mux.state()
        self.assertEqual((st["entrada"], st["antes"], st["callada"], st["fuente"], st["cambios"]),
                         ("teleop", "cerebro", False, 0x7E, 2))
        desde = st["desde"]
        self.send(self.teleop, 0.10, 0x7E)               # sigue hablando: no es un cambio
        self.assertEqual((self.mux.state()["cambios"], self.mux.state()["desde"]), (2, desde))
        self.send(self.cerebro, 0.50, 0xC0)              # teleop lleva 400 ms callado: regresa al cerebro
        st = self.mux.state()
        self.assertEqual((st["entrada"], st["antes"], st["callada"], st["cambios"]), ("cerebro", "teleop", True, 3))
        self.mux._update_active(1.0)                     # y el cerebro también se calla
        st = self.mux.state()
        self.assertEqual((st["entrada"], st["topic"], st["prioridad"], st["antes"], st["callada"], st["fuente"]),
                         ("", "", 0, "cerebro", True, 0))
        # El log no cambia (Arca9 lo busca en sus pruebas).
        self.assertEqual(self.logs.count("manda 'cerebro' (prioridad 1)"), 2)
        self.assertIn("manda 'teleop' (prioridad 10)", self.logs)

    def test_lo_que_reenvia_no_cambia(self):
        """El estado es un topic aparte: la salida sigue siendo la misma, byte por byte, que en 0.12."""
        self.send(self.cerebro, 0.0, 0xC0)
        self.rx.settimeout(0.5)
        data = self.rx.recv(65536)
        env, payload = wire.parse(data)
        self.assertEqual((env.source_id, env.seq), (self.mux.source_id, 0))
        self.assertEqual(payload, Cmd(0.5, 0.5).encode_payload())

    def test_nombre_del_topic(self):
        from agmen.mux import state_topic

        self.assertEqual(state_topic("ruedas"), "/mux/ruedas")
        self.assertEqual(state_topic("Ruedas traseras"), "/mux/Ruedas_traseras")
        self.assertEqual(state_topic("ñandú-2"), "/mux/_and__2")


class TestQuienMandaPorTopic(unittest.TestCase):
    """Con hub: el estado llega a un Subscriber de verdad (arrow, por TCP)."""

    def test_llega_por_el_topic(self):
        import time

        from agmen import Subscriber
        from agmen.msgs import MuxEstado
        from test_hub import HubFixture

        h = HubFixture()
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        mux = Mux([MuxInput("panel", "127.0.0.1:0", 10), MuxInput("poses", "127.0.0.1:0", 1)],
                  f"127.0.0.1:{rx.getsockname()[1]}", log=lambda t: None, state="/mux/mando", name="mando")
        sub = Subscriber(MuxEstado, "/mux/mando")
        try:
            panel = next(i for i in mux.inputs if i.name == "panel")
            mux.handle(panel, wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd"), time.monotonic())   # el tipo primero
            mux.handle(panel, wire.encode(Cmd(1, 1), 1, 123, source_id=0xAB), time.monotonic())
            got, end = None, time.monotonic() + 5
            while got is None and time.monotonic() < end:
                mux.publish_state(time.monotonic())      # lo que hace run() una vez por segundo
                got = sub.receive(0.2)
            self.assertIsNotNone(got, "no llegó el estado del mux")
            m = got.message
            self.assertEqual((m.mux, m.entrada, m.topic, m.prioridad, m.fuente, m.cambios),
                             ("mando", "panel", "127.0.0.1:0", 10, 0xAB, 1))
            self.assertEqual(got.envelope.encoding, wire.ENC_ARROW)
        finally:
            sub.close()
            mux.close()
            rx.close()
            h.close()


class TestMuxPasaALaRed(unittest.TestCase):
    """El hub pasa a modo red (robot de dos computadoras) con el mux ya corriendo: cada entrada cambia sus sockets
    por otros (RFC 0011 §2). Antes el mux se quedaba esperando en los viejos: "nadie manda" para siempre."""

    def setUp(self):
        import os
        from unittest import mock

        from test_red import Hub

        self.h = Hub()
        self.addCleanup(self.h.close)
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": self.h.addr})
        p.start()
        self.addCleanup(p.stop)
        os.environ.pop("AGMEN_NET_IP", None)
        self.logs = []

    def corre(self, inputs, output="/motor"):
        """Un mux de verdad con run() en su hilo; se detiene y se cierra al terminar la prueba."""
        mux = Mux([parse_input(t) for t in inputs], output, hold_ms=300, log=self.logs.append)
        self.addCleanup(mux.close)
        stop = threading.Event()
        th = threading.Thread(target=mux.run, args=(stop,), daemon=True)
        th.start()

        def parar():
            stop.set()
            th.join(5)
            self.assertFalse(th.is_alive(), "run() no terminó")
        self.addCleanup(parar)
        return mux

    def abre(self, cls, *args):
        x = cls(*args)
        self.addCleanup(x.close)
        return x

    def en_la_red(self, mux):
        """¿Todas las entradas por topic ya escuchan en la red, y el hub ya manda a sus sockets nuevos?"""
        por_topic = [rx for rx in mux.rx.values() if rx.topic]
        return all(rx._net and (self.h.ep(rx._link.id) or (0, 0, False))[2] for rx in por_topic)

    def test_las_entradas_siguen_llegando_antes_y_despues_del_cambio(self):
        from test_red import until

        mux = self.corre(["ia=/cmd/ia@1", "teleop=/cmd/teleop@10"])
        motor = self.abre(agmen.Subscriber, Cmd, "/motor")
        ia = self.abre(agmen.Publisher, Cmd, "/cmd/ia")
        teleop = self.abre(agmen.Publisher, Cmd, "/cmd/teleop")
        k = 0                       # cada comando de la ia lleva su número: se sabe cuándo se mandó
        got: list[tuple[float, float]] = []

        def paso(con_teleop=False):
            nonlocal k
            k += 1
            ia.publish(Cmd(k, 1))
            if con_teleop:
                teleop.publish(Cmd(k, 2))
            r = motor.receive(0.02)
            while r is not None:
                got.append((r.message.left, r.message.right))
                r = motor.receive(0)

        self.assertTrue(until(lambda: len(got) >= 5, every=paso), f"antes del cambio no llega: {mux.summary()}")
        self.h.red("otra@192.0.2.10")
        self.assertTrue(until(lambda: self.en_la_red(mux), every=paso), "las entradas no pasaron a la red")
        # La ia, publicada DESPUÉS del cambio (aquí se quedaba sordo).
        desde = k + 10
        self.assertTrue(until(lambda: sum(n > desde for n, _ in got) >= 20, every=paso),
                        f"tras pasar a la red el mux ya no recibe: {mux.summary()} {self.logs}")
        # La de mayor prioridad, que no había hablado nunca, toma el mando; y al callarse regresa a la ia.
        self.assertTrue(until(lambda: got[-1][1] == 2, every=lambda: paso(True)),
                        f"teleop no toma el mando tras el cambio: {mux.summary()} {self.logs}")
        self.assertEqual(mux.active, "teleop")
        self.assertTrue(until(lambda: got[-1][1] == 1, every=paso), "el mando no regresó a la ia")
        # Los sockets de antes se cierran (~1 s después) y todo sigue igual.
        self.assertTrue(until(lambda: all(rx._old_udp is None for rx in mux.rx.values()), every=paso),
                        "los sockets de antes no se cerraron")
        desde = k + 10
        self.assertTrue(until(lambda: sum(n > desde for n, _ in got) >= 20, every=paso), mux.summary())
        self.assertEqual(mux.errors, {"ia": 0, "teleop": 0})

    def test_una_entrada_por_listen_convive_con_una_que_pasa_a_la_red(self):
        from test_red import until

        mux = self.corre(["ia=/cmd/ia@1", "panel=127.0.0.1:0@10"])
        motor = self.abre(agmen.Subscriber, Cmd, "/motor")
        ia = self.abre(agmen.Publisher, Cmd, "/cmd/ia")
        panel = self.abre(agmen.Publisher, Cmd, f"127.0.0.1:{mux.rx['panel'].port}")
        ultimo = [0.0]

        def paso(pub, valor):
            pub.publish(Cmd(0, valor))
            r = motor.receive(0.02)
            while r is not None:
                ultimo[0] = r.message.right
                r = motor.receive(0)

        for momento in ("antes", "después"):
            with self.subTest(momento):
                self.assertTrue(until(lambda: ultimo[0] == 1, every=lambda: paso(ia, 1)), mux.summary())
                self.assertTrue(until(lambda: ultimo[0] == 2, every=lambda: paso(panel, 2)), mux.summary())
            if momento == "antes":
                self.h.red("otra@192.0.2.10")
                self.assertTrue(until(lambda: self.en_la_red(mux) and mux.rx["ia"]._old_udp is None),
                                "la entrada por topic no terminó de pasar a la red: nadie la lee")

    def test_sin_mensajes_no_da_vueltas_de_mas(self):
        """En vacío, run() espera WAIT_S en cada vuelta, también tras pasar a la red (ningún socket que quede
        siempre listo): unas 20 vueltas por segundo."""
        import select
        from types import SimpleNamespace
        from unittest import mock

        from test_red import until

        vueltas = [0]

        def contado(*a):
            vueltas[0] += 1
            return select.select(*a)

        with mock.patch("agmen.mux.select", SimpleNamespace(select=contado)):
            mux = self.corre(["ia=/cmd/ia@1", "teleop=/cmd/teleop@10"])
            for red in (False, True):
                with self.subTest(red=red):
                    if red:
                        self.h.red("otra@192.0.2.10")
                        self.assertTrue(until(lambda: self.en_la_red(mux) and
                                              all(rx._old_udp is None for rx in mux.rx.values())))
                    antes = vueltas[0]
                    time.sleep(1.0)
                    # 20, más las respuestas del hub (una por entrada y por segundo); con un núcleo ocupado, menos.
                    self.assertLessEqual(vueltas[0] - antes, 40)
                    self.assertGreater(vueltas[0] - antes, 0)

    def test_el_hub_ya_estaba_en_modo_red_cuando_arranca_el_mux(self):
        """Un mux que se reinicia (o arranca tarde) en un robot de dos computadoras: pasa a la red en el primer
        `ok`."""
        from test_red import until

        self.h.red("otra@192.0.2.10")
        mux = self.corre(["ia=/cmd/ia@1", "teleop=/cmd/teleop@10"])
        motor = self.abre(agmen.Subscriber, Cmd, "/motor")
        ia = self.abre(agmen.Publisher, Cmd, "/cmd/ia")
        teleop = self.abre(agmen.Publisher, Cmd, "/cmd/teleop")
        self.assertTrue(until(lambda: self.en_la_red(mux)), "las entradas no pasaron a la red")
        got = [0.0]

        def paso(con_teleop=False):
            ia.publish(Cmd(0, 1))
            if con_teleop:
                teleop.publish(Cmd(0, 2))
            r = motor.receive(0.02)
            while r is not None:
                got.append(r.message.right)
                r = motor.receive(0)

        self.assertTrue(until(lambda: got.count(1) >= 20, every=paso), f"no llega la ia: {mux.summary()} {self.logs}")
        self.assertTrue(until(lambda: got[-1] == 2, every=lambda: paso(True)), f"teleop no manda: {mux.summary()}")
        self.assertEqual(mux.active, "teleop")
        n = len(got)
        self.assertTrue(until(lambda: got[n:].count(1) >= 20, every=paso), f"no regresó a la ia: {mux.summary()}")
        self.assertEqual(mux.active, "ia")

    def test_si_select_no_acepta_tantos_sockets_juntos_las_revisa_una_por_una(self):
        """Windows: select() acepta a lo más 512 sockets por llamada, pero los de una sola entrada sí. El mux lo dice
        una vez, lee todas y sigue arbitrando."""
        import select
        from types import SimpleNamespace
        from unittest import mock

        from test_red import until

        def pocos(r, w, x, t):
            if len(r) > 5:          # las cuatro juntas nunca caben (2 sockets cada una); una sola, siempre
                raise ValueError("too many file descriptors in select()")
            return select.select(r, w, x, t)

        with mock.patch("agmen.mux.select", SimpleNamespace(select=pocos)):
            mux = self.corre([f"e{i}=/cmd/e{i}@{i}" for i in range(4)])
            motor = self.abre(agmen.Subscriber, Cmd, "/motor")
            pubs = [self.abre(agmen.Publisher, Cmd, f"/cmd/e{i}") for i in range(4)]
            for i, pub in enumerate(pubs):          # todas se leen: cada una le gana a la anterior
                got = []

                def paso():
                    pub.publish(Cmd(i, 2))
                    r = motor.receive(0.02)
                    if r is not None and r.message.left == i:
                        got.append(1)
                self.assertTrue(until(lambda: len(got) >= 5, every=paso), f"no llega e{i}: {mux.forwarded}")
        avisos = [t for t in self.logs if t.startswith("⚠")]
        self.assertEqual(len(avisos), 1, self.logs)
        for texto in ("no pude esperar a las 4 entradas a la vez", "too many file descriptors", "Todas se leen",
                      "[[mux]]"):
            self.assertIn(texto, avisos[0])

    @unittest.skipIf(sys.platform == "win32", "en Windows select() limita cuántos sockets, no el número de cada uno")
    def test_una_entrada_con_un_descriptor_de_1024_o_mas_se_dice_y_las_demas_siguen(self):
        """Linux y macOS, de verdad: esa entrada no se puede leer (select() no la acepta ni sola). El mux la nombra,
        dice que sus comandos no llegan y qué hacer; no dice que la revisa."""
        import os
        import resource

        from test_red import until

        antes = resource.getrlimit(resource.RLIMIT_NOFILE)
        tope = antes[1] if antes[1] != resource.RLIM_INFINITY else 4096
        if tope < 1200:
            self.skipTest(f"este sistema no deja abrir más de {tope} archivos")
        if antes[0] < 1200:
            resource.setrlimit(resource.RLIMIT_NOFILE, (1200, antes[1]))
            self.addCleanup(resource.setrlimit, resource.RLIMIT_NOFILE, antes)
        motor = self.abre(agmen.Subscriber, Cmd, "/motor")
        ia = self.abre(agmen.Publisher, Cmd, "/cmd/ia")
        mux = Mux([parse_input("ia=/cmd/ia@1")], "/motor", hold_ms=300, log=self.logs.append)
        self.addCleanup(mux.close)
        relleno = [os.open(os.devnull, os.O_RDONLY)]
        try:
            while relleno[-1] < 1024:
                relleno.append(os.dup(relleno[0]))
            alta = RawSubscriber("/cmd/teleop")
        finally:
            for fd in relleno:
                os.close(fd)
        self.assertGreaterEqual(min(s.fileno() for s in alta.filenos()), 1024)
        teleop = parse_input("teleop=/cmd/teleop@10")
        mux.rx["teleop"] = alta
        mux.inputs.insert(0, teleop)
        for cuenta in (mux.forwarded, mux.dropped, mux.errors, mux.nonfinite, mux.untyped):
            cuenta["teleop"] = 0
        mux._nonfinite_warned["teleop"] = set()
        stop = threading.Event()
        th = threading.Thread(target=mux.run, args=(stop,), daemon=True)
        th.start()
        self.addCleanup(lambda: (stop.set(), th.join(5)))
        got = []

        def paso():
            ia.publish(Cmd(1, 1))
            if motor.receive(0.02) is not None:
                got.append(1)
        self.assertTrue(until(lambda: len(got) >= 10, every=paso), f"la otra entrada no sigue: {mux.summary()}")
        avisos = [t for t in self.logs if t.startswith("⚠")]
        self.assertEqual(len(avisos), 1, self.logs)
        for texto in ("no puedo leer 'teleop'", "NO llega a '/motor'", "Las demás entradas siguen", "varios [[mux]]"):
            self.assertIn(texto, avisos[0])
        self.assertNotIn("una por una", avisos[0])

    def test_muchas_entradas_a_la_vez(self):
        from test_red import until

        n = 60
        mux = self.corre([f"e{i}=/cmd/e{i}@{i}" for i in range(n)])
        pubs = [self.abre(agmen.Publisher, Cmd, f"/cmd/e{i}") for i in (0, n // 2, n - 1)]
        self.h.red("otra@192.0.2.10")
        self.assertTrue(until(lambda: self.en_la_red(mux), tope=20))
        for pub, i in zip(pubs, (0, n // 2, n - 1)):          # cada una le gana a la anterior
            self.assertTrue(until(lambda: mux.active == f"e{i}",
                                  every=lambda: (pub.publish(Cmd(i, 1)), time.sleep(0.01))),
                            f"no manda e{i}, sino {mux.active}; reenviados: {mux.forwarded}")
        self.assertFalse(any("no pude esperar" in t for t in self.logs), self.logs)


class TestMuxInundado(unittest.TestCase):
    """Una entrada que manda sin parar no retrasa a la de mayor prioridad (tope DRAIN_MAX por vuelta). Sin red ni
    reloj: las entradas dan mensajes ya encolados, y se mira en qué orden se atienden."""

    class Cola:
        """Una entrada falsa. Su socket está listo mientras tenga mensajes; con
        `listo_solo_al_principio`, solo hasta la primera lectura."""

        def __init__(self, listo_solo_al_principio=False):
            self.a, self.b = socket.socketpair()
            self.msgs = []
            self.una_vez = listo_solo_al_principio
            self.al_leer = None

        def pon(self, msgs):
            self.msgs.extend(msgs)
            self.b.send(b"x")                    # desde ya, select() la da por lista

        def filenos(self):
            return [self.a]

        def _apaga(self):
            self.a.setblocking(False)
            try:
                self.a.recv(4096)
            except BlockingIOError:
                pass

        def receive_raw(self, timeout=None):
            if self.al_leer is not None:
                self.al_leer()
            if self.una_vez or not self.msgs:
                self._apaga()
            return (self.msgs.pop(0), "127.0.0.1:1") if self.msgs else None

        def close(self):
            self.a.close()
            self.b.close()

    def setUp(self):
        import select
        from types import SimpleNamespace
        from unittest import mock

        self.mux = Mux([MuxInput("ia", "127.0.0.1:0", 1), MuxInput("teleop", "127.0.0.1:0", 10)], "127.0.0.1:9",
                       log=lambda t: None)
        self.addCleanup(self.mux.close)
        self.orden = []             # (entrada, número) en el orden en que se atienden
        self.mux.handle = lambda inp, data, now: self.orden.append((inp.name, data))
        self.esperas = []           # lo que pide esperar cada select()

        def anota(r, w, x, t):
            self.esperas.append((t, len(self.orden)))
            return select.select(r, w, x, t)
        p = mock.patch("agmen.mux.select", SimpleNamespace(select=anota))
        p.start()
        self.addCleanup(p.stop)

    def pon(self, nombre, **kw):
        self.mux.rx[nombre].close()
        self.mux.rx[nombre] = c = self.Cola(**kw)
        return c

    def corre_hasta(self, cond, tope=10.0, stop=None):
        stop = stop or threading.Event()
        th = threading.Thread(target=self.mux.run, args=(stop,), daemon=True)
        th.start()
        fin = time.monotonic() + tope
        while not cond() and time.monotonic() < fin:
            time.sleep(0.005)
        ok = cond()
        stop.set()
        th.join(5)
        self.assertFalse(th.is_alive(), "run() no terminó")
        self.assertTrue(ok, f"solo se atendieron {len(self.orden)}")

    def test_la_de_mayor_prioridad_no_espera_a_que_se_vacie_la_que_inunda(self):
        from agmen.mux import DRAIN_MAX

        n = DRAIN_MAX * 20 + 7
        ia, teleop = self.pon("ia"), self.pon("teleop")
        ia.pon(range(n))
        # Un comando de teleop llega justo cuando se lee el mensaje 0, 100, 200… de la ia.
        llego = {}

        def al_leer():
            k = n - len(ia.msgs)
            if k % 100 == 0 and k // 100 not in llego and k < n:
                llego[k // 100] = len(self.orden)
                teleop.pon([k // 100])
        ia.al_leer = al_leer
        self.corre_hasta(lambda: len(self.orden) >= n + n // 100 + 1)
        lugar = {k: i for i, (quien, k) in enumerate(self.orden) if quien == "teleop"}
        self.assertEqual(sorted(lugar), sorted(llego))
        for k, i in lugar.items():
            self.assertLessEqual(i - llego[k], DRAIN_MAX, f"el comando {k} de teleop esperó demasiado")
        # Ni un mensaje perdido, repetido o fuera de orden por el tope.
        self.assertEqual([k for quien, k in self.orden if quien == "ia"], list(range(n)))

    def test_al_llegar_al_tope_no_espera_y_en_vacio_si(self):
        """También si lo que falta ya no está en el socket (la conexión TCP lo leyó junto): select() no lo ve, y
        esperar dejaría esos comandos para después, o para nunca."""
        from agmen.mux import DRAIN_MAX, WAIT_S

        n = DRAIN_MAX * 5                       # justo un múltiplo: una vuelta más, y ya
        self.pon("teleop")
        self.pon("ia", listo_solo_al_principio=True).pon(range(n))
        self.corre_hasta(lambda: len(self.orden) == n and len(self.esperas) >= 9)
        self.assertEqual([k for _, k in self.orden], list(range(n)))
        self.assertEqual(self.esperas[1:6], [(0, DRAIN_MAX * k) for k in range(1, 6)])
        self.assertEqual({t for t, _ in [self.esperas[0], *self.esperas[6:]]}, {WAIT_S})

    def test_la_pendiente_no_se_olvida_aunque_otra_entrada_este_lista(self):
        """Lo que falta de la ia ya no está en el socket, y en cada vuelta hay algo de teleop."""
        from agmen.mux import DRAIN_MAX

        n = DRAIN_MAX * 5
        ia, teleop = self.pon("ia", listo_solo_al_principio=True), self.pon("teleop")
        ia.al_leer = lambda: teleop.pon([0]) if ia.msgs and not teleop.msgs else None
        ia.pon(range(n))
        self.corre_hasta(lambda: sum(quien == "ia" for quien, _ in self.orden) == n)
        self.assertEqual([k for quien, k in self.orden if quien == "ia"], list(range(n)))
        self.assertGreaterEqual(sum(quien == "teleop" for quien, _ in self.orden), 4)

    def test_en_el_respaldo_una_por_una_las_pendientes_no_se_olvidan_ni_se_hace_la_pausa(self):
        import select
        from types import SimpleNamespace
        from unittest import mock

        from agmen.mux import DRAIN_MAX, RETRY_S

        def de_una_en_una(r, w, x, t):
            if len(r) > 1:
                raise ValueError("too many file descriptors in select()")
            return select.select(r, w, x, t)

        orden = self.orden
        pausas = []

        class Parar(threading.Event):
            def wait(self, timeout=None):
                pausas.append((timeout, len(orden)))
                return super().wait(timeout)

        n = DRAIN_MAX * 5
        self.pon("teleop")
        self.pon("ia", listo_solo_al_principio=True).pon(range(n))
        with mock.patch("agmen.mux.select", SimpleNamespace(select=de_una_en_una)):
            self.corre_hasta(lambda: len(orden) == n and len(pausas) >= 4, stop=Parar())
        self.assertEqual([k for _, k in orden], list(range(n)))
        self.assertEqual({t for t, _ in pausas}, {RETRY_S})
        self.assertEqual({k for _, k in pausas}, {0, n}, "hizo la pausa con mensajes pendientes")

    def test_el_estado_se_publica_durante_la_inundacion(self):
        from types import SimpleNamespace
        from unittest import mock

        ia = self.pon("ia")
        self.pon("teleop")
        ia.pon([0])
        seguir = [True]
        ia.al_leer = lambda: ia.msgs.append(0) if seguir[0] else None       # nunca se vacía
        self.addCleanup(lambda: seguir.__setitem__(0, False))
        estados = []
        self.mux._state_cls = dict
        self.mux.state_pub = SimpleNamespace(topic="/mux/x", publish=lambda m: estados.append(len(self.orden)),
                                             close=lambda: None)
        with mock.patch("agmen.mux.STATE_EVERY_S", 0.01):
            self.corre_hasta(lambda: len(estados) >= 5)
        self.assertEqual({t for t, _ in self.esperas[1:]}, {0}, "la entrada se vació: no era una inundación")
        self.assertEqual(estados[0], 0)                     # el de arrancar
        self.assertGreater(estados[2], 0)

    def test_se_detiene_aunque_una_entrada_no_se_vacie_nunca(self):
        ia = self.pon("ia")
        self.pon("teleop")
        ia.pon([0])
        parar = [False]

        def al_leer():
            if not parar[0]:
                ia.msgs.append(0)
        ia.al_leer = al_leer
        self.addCleanup(lambda: parar.__setitem__(0, True))   # (si falla, que el hilo no siga para siempre)
        self.corre_hasta(lambda: len(self.orden) > 500)


class TestMuxErroresPorTcp(unittest.TestCase):
    """Por el puerto TCP de una entrada llegan juntos comandos buenos y basura. La entrada es una dirección: no hay
    hub cuyas respuestas despierten al mux, así que lo que se quede leído y sin atender no saldría nunca."""

    def setUp(self):
        import select
        from types import SimpleNamespace
        from unittest import mock

        self.vueltas = 0

        def cuenta(*a):
            self.vueltas += 1
            return select.select(*a)
        p = mock.patch("agmen.mux.select", SimpleNamespace(select=cuenta))
        p.start()
        self.addCleanup(p.stop)
        self.mux = Mux([MuxInput("ia", "127.0.0.1:0", 1)], "127.0.0.1:9", log=lambda t: None)
        self.addCleanup(self.mux.close)
        self.stop = threading.Event()
        th = threading.Thread(target=self.mux.run, args=(self.stop,), daemon=True)
        th.start()
        self.addCleanup(lambda: (self.stop.set(), th.join(5)))

    def manda(self, data):
        c = socket.create_connection(("127.0.0.1", self.mux.rx["ia"].tcp_port), 5)
        self.addCleanup(c.close)
        c.sendall(data)

    def sin_girar(self):
        antes = self.vueltas
        time.sleep(0.5)
        self.assertLessEqual(self.vueltas - antes, 15)      # 10 en medio segundo (WAIT_S)

    def test_los_comandos_buenos_que_llegaron_con_la_basura_salen_ya(self):
        from test_red import until

        buenos = b"".join(bytes(wire.encode(Cmd(k, 1), k, 1)) for k in range(21))
        self.manda(bytes(wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd")) + buenos + b"\xff" * 200)
        self.assertTrue(until(lambda: self.mux.forwarded["ia"] == 21 and self.mux.errors["ia"] == 1, tope=5),
                        self.mux.summary())
        self.sin_girar()

    def test_con_errores_seguidos_no_gira(self):
        from test_red import until

        for _ in range(30):
            self.manda(b"\xff" * 200)
        self.assertTrue(until(lambda: self.mux.errors["ia"] == 30, tope=5), self.mux.summary())
        self.sin_girar()
        self.assertEqual(self.mux.errors["ia"], 30)


class TestMuxAvisoNoPuedoLeer(unittest.TestCase):
    """El aviso de las entradas que select() no acepta ni solas (Linux y macOS: descriptor de 1024 o más)."""

    def avisos(self, total, malas):
        import select
        from types import SimpleNamespace
        from unittest import mock

        logs = []
        mux = Mux([MuxInput(f"e{i}", "127.0.0.1:0", i) for i in range(total)], "127.0.0.1:9", log=logs.append)
        self.addCleanup(mux.close)
        fuera = {s for i in range(malas) for s in mux.rx[f"e{i}"].filenos()}

        def falla(r, w, x, t):
            if fuera & set(r):
                raise ValueError("filedescriptor out of range in select()")
            return select.select(r, w, x, t)
        with mock.patch("agmen.mux.select", SimpleNamespace(select=falla)):
            for _ in range(3):
                mux._ready(threading.Event(), [])
        return logs

    def test_unas_cuantas_se_nombran_en_la_misma_linea(self):
        logs = self.avisos(5, 2)
        self.assertEqual(len(logs), 1, logs)
        self.assertIn("no puedo leer 'e1', 'e0':", logs[0])
        self.assertIn("Las demás entradas siguen", logs[0])

    def test_si_no_queda_ninguna_no_dice_que_las_demas_siguen(self):
        logs = self.avisos(3, 3)
        self.assertEqual(len(logs), 1, logs)
        self.assertNotIn("Las demás", logs[0])
        self.assertIn("No queda ninguna entrada que pueda leer: este mux no reenvía nada", logs[0])

    def test_si_son_muchas_se_nombran_todas(self):
        logs = self.avisos(25, 20)
        self.assertEqual(len(logs), 1 + 3, logs)            # el aviso y los nombres, de 8 en 8; una sola vez
        self.assertIn("no puedo leer 20 entradas (abajo, cuáles)", logs[0])
        nombradas = [n.strip(" '") for linea in logs[1:] for n in linea.split(":", 1)[1].split(",")]
        self.assertEqual(sorted(nombradas), sorted(f"e{i}" for i in range(20)))


class TestMuxConfig(unittest.TestCase):
    def load(self, text):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "robot.toml"
            path.write_text(text, encoding="utf-8")
            return load_config(path)

    def test_mux_es_un_nodo_que_arranca_primero(self):
        cfg = self.load(BASE + MUX)
        self.assertEqual([n.name for n in cfg.nodes], ["ruedas", "motor"])
        cmd = cfg.nodes[0].cmd
        self.assertEqual(cmd[1:4], ["-m", "agmen", "mux"])
        self.assertIn("teleop=127.0.0.1:7510@10", cmd)
        self.assertIn("cerebro=127.0.0.1:7511@1", cmd)
        self.assertEqual(cfg.nodes[0].restart, "always")
        self.assertEqual(cmd[cmd.index("--state") + 1], "/mux/ruedas")      # quién manda (RFC 0012)
        self.assertEqual(cmd[cmd.index("--name") + 1], "ruedas")
        sin_hub = self.load(BASE + MUX + "\n[hub]\nenabled = false\n")
        self.assertNotIn("--state", sin_hub.nodes[0].cmd)                    # sin hub no hay topics

    def test_errores(self):
        casos = [
            (MUX.replace("priority = 1\n", "priority = 10\n"), "así no se sabe quién manda"),
            (MUX.replace('listen = "127.0.0.1:7511"', 'listen = "127.0.0.1:7500"'), "se usa dos veces"),
            (MUX.replace('name = "ruedas"', 'name = "motor"'), "se llama igual que otro nodo"),
            (MUX.replace('output = "127.0.0.1:7500"\n', ""), "falta 'output'"),
            ('\n[[mux]]\nname = "x"\noutput = "127.0.0.1:1"\n', "no tiene entradas"),
            (MUX.replace("priority = 10", "prioridad = 10"), "clave desconocida 'prioridad'"),
        ]
        for text, msg in casos:
            with self.subTest(msg=msg):
                with self.assertRaises(ConfigError) as ctx:
                    self.load(BASE + text)
                self.assertIn(msg, str(ctx.exception))


class TestMuxConNames(unittest.TestCase):
    """El mux declara la lista de [[joints]] (RFC 0013 D6 = d) en su salida y en sus entradas que son topics."""

    NAMES = ("cadera", "rodilla", "tobillo")

    def setUp(self):
        import contextlib
        import io
        import os
        from unittest import mock

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)     # un "hub" que no contesta: nada de la red real
        s.bind(("127.0.0.1", 0))
        self.addCleanup(s.close)
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{s.getsockname()[1]}"})
        p.start()
        self.addCleanup(p.stop)
        self.err = io.StringIO()
        ctx = contextlib.redirect_stderr(self.err)
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)

    def test_la_lista_va_a_la_salida_y_a_las_entradas_topic(self):
        mux = Mux([MuxInput("ia", "/cmd/ia", 1), MuxInput("teleop", "127.0.0.1:0", 10)], "/patas/cmd",
                  log=lambda t: None, names=list(self.NAMES))
        self.addCleanup(mux.close)
        self.assertEqual(mux.names, self.NAMES)
        self.assertEqual(mux.pub.names, self.NAMES)
        self.assertEqual(mux.rx["ia"].names, self.NAMES)
        self.assertIsNone(mux.rx["teleop"].names)          # una dirección: sin hub, no se declara nada
        self.assertTrue(mux.rx["ia"]._link.beat_msg.endswith(b" names=cadera,rodilla,tobillo"))

    def test_sin_names_nada_cambia(self):
        mux = Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=lambda t: None)
        self.addCleanup(mux.close)
        self.assertIsNone(mux.names)
        self.assertIsNone(mux.pub.names)
        self.assertIsNone(mux.rx["ia"].names)
        self.assertNotIn(b"names", mux.rx["ia"]._link.beat_msg)

    def test_errores(self):
        with self.assertRaisesRegex(ValueError, "--names va con una salida que es un topic"):
            Mux([MuxInput("ia", "/cmd/ia", 1)], "127.0.0.1:7500", log=lambda t: None, names=["a"])
        with self.assertRaisesRegex(ValueError, "está dos veces en --names"):
            Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=lambda t: None, names=["a", "a"])

    def test_main_con_names_malo_sale_con_2_y_lo_dice(self):
        import argparse
        import contextlib
        import io

        from agmen.mux import main

        args = argparse.Namespace(inputs=["ia=/cmd/ia@1"], out="/patas/cmd", hold_ms=300.0, state=None, name="",
                                  names="a,,b")
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(args), 2)
        self.assertIn("[mux] error: --names a,,b: names[1] = '' no es un nombre de articulación válido", err.getvalue())

    def test_names_con_caracteres_de_control_no_se_repiten_en_el_error(self):
        """Confirmación bloque 2: --names con ESC, BEL, CR/LF o NUL en un nombre: sale con 2 y el texto del error no
        trae ningún carácter de control (no pinta ni falsifica líneas en la terminal)."""
        import argparse
        import contextlib
        import io

        from agmen.mux import main

        for malo in ("a\x1b[31m,b", "a\x07,b", "a\r\n[mux] FALSO,b", "a\x00,b", "a\x7f,b", "a\u202e,b", "a\u0085,b"):
            with self.subTest(names=repr(malo)):
                args = argparse.Namespace(inputs=["ia=/cmd/ia@1"], out="/patas/cmd", hold_ms=300.0, state=None,
                                          name="", names=malo)
                err, out = io.StringIO(), io.StringIO()
                with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out):
                    self.assertEqual(main(args), 2)
                texto = err.getvalue() + out.getvalue()
                self.assertTrue(texto.strip(), "salió con 2 sin decir nada")
                feos = [c for c in texto if (ord(c) < 32 and c not in "\n") or ord(c) == 127 or ord(c) in (0x85, 0x202E)]
                self.assertEqual(feos, [], repr(texto))
                self.assertEqual(len([l for l in texto.splitlines() if l.startswith("[mux]")]), 1, repr(texto))

    def test_registro_que_no_cabe_se_mide_una_vez_mientras_nada_cambie(self):
        """Confirmación bloque 2 (ítem 7): set_schema repetido con lo mismo no vuelve a medir; si cambia el esquema,
        el tipo o el nombre del nodo, sí."""
        from unittest import mock

        from agmen import pubsub

        pub = pubsub.RawPublisher("/patas/cmd", names=list(self.NAMES))
        self.addCleanup(pub.close)
        enorme = "Grande{" + ";".join(f"f32 campo_{i:05d}" for i in range(5000)) + "}"
        otro = "Grande{" + ";".join(f"f32 otro_{i:05d}" for i in range(5000)) + "}"
        real = pubsub.check_registration_fits
        with mock.patch.object(pubsub, "check_registration_fits", side_effect=real) as medir:
            for _ in range(20):
                pub.set_schema(enorme, "Grande", 0x1234)
            self.assertEqual(medir.call_count, 1)
            pub.set_schema(otro, "Grande", 0x1234)              # otro esquema: se mide otra vez
            self.assertEqual(medir.call_count, 2)
            with mock.patch.object(pubsub, "node_name", return_value="otro_nodo"):
                pub.set_schema(otro, "Grande", 0x1234)          # otro nombre de nodo: también
                self.assertEqual(medir.call_count, 3)
                for _ in range(5):
                    pub.set_schema(otro, "Grande", 0x1234)
                self.assertEqual(medir.call_count, 3)
        self.assertEqual(self.err.getvalue().count("el registro en el hub mide"), 1, self.err.getvalue())

    def test_registro_que_no_cabe_se_dice_una_vez_y_el_mux_sigue(self):
        from agmen.pubsub import RawPublisher

        pub = RawPublisher("/patas/cmd", names=list(self.NAMES))
        self.addCleanup(pub.close)
        enorme = "Grande{" + ";".join(f"f32 campo_{i:05d}" for i in range(5000)) + "}"
        for _ in range(3):
            pub.set_schema(enorme, "Grande", 0x1234)       # no lanza: el mux sigue arbitrando
        self.assertIsNone(pub._link)
        texto = self.err.getvalue()
        self.assertEqual(texto.count("el registro en el hub mide"), 1, texto)
        self.assertIn("RawPublisher en '/patas/cmd': el registro en el hub mide", texto)
        self.assertIn("y en un datagrama caben 65507", texto)
        self.assertIn("Lo más largo es el esquema de Grande: usa un tipo más chico que Grande", texto)
        self.assertIn("Mientras tanto no me registro en el hub", texto)
        self.assertFalse(pub.send(bytearray(wire.encode(Cmd(1, 1), 1, 1))))   # nadie a quién mandar, sin error


class TestMuxConNamesBordes(unittest.TestCase):
    """Formas feas de pasar --names al mux (RFC 0013 D6 = d)."""

    def setUp(self):
        import contextlib
        import io
        import os
        from unittest import mock

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)     # un "hub" que no contesta
        s.bind(("127.0.0.1", 0))
        self.addCleanup(s.close)
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{s.getsockname()[1]}"})
        p.start()
        self.addCleanup(p.stop)
        self.err = io.StringIO()
        ctx = contextlib.redirect_stderr(self.err)
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)

    @staticmethod
    def _siguiente_fd():
        import os

        fd = os.dup(0)
        os.close(fd)
        return fd

    def test_names_malos_no_dejan_sockets_abiertos(self):
        antes = self._siguiente_fd()
        for names in ("abc", ["a", "a"], [], [""], ["a b"], ["x" * 65], 7):
            with self.subTest(names=repr(names)[:20]):
                with self.assertRaises((ValueError, TypeError)) as ctx:
                    Mux([MuxInput("ia", "/cmd/ia", 1), MuxInput("t", "127.0.0.1:0", 2)], "/patas/cmd",
                        log=lambda t: None, names=names)
                self.assertIn("names", str(ctx.exception))
        self.assertEqual(self._siguiente_fd(), antes)            # sin fuga de sockets

    def test_names_sin_orden_no_vale_en_el_mux(self):
        """Mux(names=...) desde Python con un set, frozenset o dict: TypeError "no tiene orden fijo", como
        Publisher, RawPublisher y RawSubscriber (el orden es justo lo que el hub compara)."""
        for names in ({"a", "b"}, frozenset({"a", "b"}), {"a": 1, "b": 2}):
            with self.subTest(names=type(names).__name__):
                try:
                    mux = Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=lambda t: None, names=names)
                except TypeError as e:
                    self.assertIn("no tiene orden fijo", str(e))
                    self.assertIn("names debe ser una lista", str(e))
                    self.assertNotIn("--names", str(e))       # desde Python se llama names (--names es la consola)
                else:
                    mux.close()
                    self.fail(f"Mux aceptó names={type(names).__name__}: quedó con {mux.names} (orden arbitrario)")

    def test_el_aviso_de_arranque_cuenta_y_acorta_la_lista(self):
        import threading

        for lista, esperado in ((["a", "b"], "(2 articulaciones: a, b)"),
                                (["a", "b", "c", "d"], "(4 articulaciones: a, b, c, d)"),
                                ([f"j{i}" for i in range(12)], "(12 articulaciones: j0, j1 … j11)")):
            with self.subTest(n=len(lista)):
                logs: list[str] = []
                mux = Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=logs.append, names=lista)
                stop = threading.Event()
                stop.set()
                mux.run(stop)
                mux.close()
                self.assertTrue(any(esperado in ln for ln in logs), logs)

    def test_solo_direcciones_en_las_entradas_la_salida_igual_lleva_la_lista(self):
        mux = Mux([MuxInput("a", "127.0.0.1:0", 1), MuxInput("b", "127.0.0.1:0", 2)], "/patas/cmd",
                  log=lambda t: None, names=["x", "y"])
        self.addCleanup(mux.close)
        self.assertEqual(mux.pub.names, ("x", "y"))
        self.assertTrue(all(rx.names is None for rx in mux.rx.values()))

    def test_con_state_el_estado_no_lleva_la_lista(self):
        mux = Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=lambda t: None, names=["x"], state="/mux/ruedas")
        self.addCleanup(mux.close)
        self.assertFalse(getattr(mux.state_pub, "names", None))

    def test_close_dos_veces_y_despues_de_names(self):
        mux = Mux([MuxInput("ia", "/cmd/ia", 1)], "/patas/cmd", log=lambda t: None, names=["x"])
        mux.close()
        mux.close()


class TestMuxJointCommand(unittest.TestCase):
    """RFC 0013 §5.1, B1: en el JointCommand<N> estándar, NaN pasa en position, kp y kd (ahí quiere decir "sin
    objetivo de posición" y "las ganancias de [[joints]]"). Todo lo demás no finito se descarta como siempre."""

    NAN, INF = float("nan"), float("inf")
    CAMPOS = ("position", "velocity", "effort", "kp", "kd")

    def setUp(self):
        import contextlib
        import io

        self.err = io.StringIO()
        ctx = contextlib.redirect_stderr(self.err)
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)

    def arma(self, schema_text):
        """Un mux por dirección (como --in ia=ip:puerto@1) que ya conoce el tipo, y el socket de su salida."""
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(2)
        self.addCleanup(rx.close)
        mux = Mux([parse_input("ia=127.0.0.1:0@1"), parse_input("teleop=127.0.0.1:0@10")],
                  f"127.0.0.1:{rx.getsockname()[1]}", hold_ms=300, log=lambda t: None)
        self.addCleanup(mux.close)
        teleop, ia = mux.inputs
        self.assertFalse(mux.handle(ia, wire.encode_announcement(schema_text, "/cmd"), 0.0))
        self.assertEqual(wire.parse(rx.recv(65536))[0].encoding, wire.ENC_SCHEMA)
        return mux, ia, teleop, rx

    def nada_mas(self, rx):
        rx.setblocking(False)
        with self.assertRaises(BlockingIOError):
            rx.recv(65536)
        rx.settimeout(2)

    @staticmethod
    def lleno(n, **campos):
        """Un JointCommand[n] con todo finito, menos lo que se pida."""
        from agmen.msgs import JointCommand

        base = dict(position=[1.0] * n, velocity=[0.5] * n, effort=[0.0] * n, kp=[20.0] * n, kd=[0.5] * n)
        return JointCommand[n](**{**base, **campos})

    def con(self, n, campo, k, valor):
        v = [1.0] * n
        v[k] = valor
        return self.lleno(n, **{campo: v})

    def test_los_valores_por_defecto_pasan_con_los_mismos_bytes(self):
        from agmen.msgs import JointCommand

        for n in (1, 12):
            with self.subTest(n=n):
                T = JointCommand[n]
                mux, ia, _, rx = self.arma(T.SCHEMA_TEXT)
                casos = [T(), T(position=[0.25] * n)]                     # sin llenar; y solo la posición
                casos += [self.con(n, c, k, self.NAN) for c in ("position", "kp", "kd") for k in {0, n - 1}]
                for seq, m in enumerate(casos):
                    data = wire.encode(m, 100 + seq, 1)
                    self.assertTrue(mux.handle(ia, data, 0.01 * seq))
                    env, payload = wire.parse(rx.recv(65536))
                    self.assertEqual(bytes(payload), bytes(wire.parse(data)[1]))
                    self.assertEqual(env.seq, seq)
                self.assertEqual(mux.last_rx["ia"], 0.01 * (len(casos) - 1))   # cuenta como hablar
                self.assertEqual(mux.active, "ia")
                self.assertEqual((mux.nonfinite["ia"], mux.forwarded["ia"]), (0, len(casos)))
        self.assertEqual(self.err.getvalue(), "")

    def test_un_nan_raro_sale_igual_bit_por_bit(self):
        """Un NaN con signo y con datos dentro no se cambia por otro NaN al pasar por el mux."""
        from agmen.msgs import JointCommand

        T = JointCommand[1]
        mux, ia, _, rx = self.arma(T.SCHEMA_TEXT)
        payload = struct.pack("<I2f2I", 0xFFC12345, 0.0, 0.0, 0x7FA00001, 0x7FC00000)
        data = wire.encode(T(), 1, 1)
        data = data[:-len(payload)] + payload
        self.assertTrue(mux.handle(ia, data, 0.0))
        self.assertEqual(bytes(wire.parse(rx.recv(65536))[1]), payload)

    def test_nan_en_velocity_o_effort_se_descarta_y_el_aviso_dice_que_hacer(self):
        from agmen.msgs import JointCommand

        for n in (1, 12):
            for campo in ("velocity", "effort"):
                with self.subTest(n=n, campo=campo):
                    self.err.seek(0)
                    self.err.truncate()
                    mux, ia, _, rx = self.arma(JointCommand[n].SCHEMA_TEXT)
                    for k in range(n):
                        self.assertFalse(mux.handle(ia, wire.encode(self.con(n, campo, k, self.NAN), k, 1), 0.01))
                    # Con position, kp y kd en NaN (los valores por defecto) tampoco pasa, y el aviso no los culpa.
                    self.assertFalse(mux.handle(ia, wire.encode(JointCommand[n](**{campo: [self.NAN] * n}), 99, 1), 0.02))
                    self.assertEqual(mux.nonfinite["ia"], n + 1)
                    self.assertNotIn("ia", mux.last_rx)
                    self.assertIsNone(mux.active)
                    self.nada_mas(rx)
                    self.assertEqual(self.err.getvalue().splitlines(), [
                        f"[agmen] ⚠ mux '{mux.output}': descarté un comando de 'ia' con un valor no finito "
                        f"({campo}[0]=nan). En JointCommand, '{campo}' no acepta NaN: si no quieres nada ahí, manda 0 "
                        f"(NaN solo vale en position, kp y kd). Corrige ese nodo."])

    def test_el_aviso_culpa_al_campo_malo_aunque_antes_vengan_nan_permitidos(self):
        from agmen.msgs import JointCommand

        mux, ia, _, _ = self.arma(JointCommand[12].SCHEMA_TEXT)
        m = JointCommand[12]()                                            # position en NaN: ese vale
        m.effort[7] = self.NAN
        self.assertFalse(mux.handle(ia, wire.encode(m, 1, 1), 0.0))
        self.assertIn("(effort[7]=nan)", self.err.getvalue())

    def test_infinito_en_cualquier_campo_se_descarta(self):
        from agmen.msgs import JointCommand

        for n in (1, 12):
            mux, ia, _, rx = self.arma(JointCommand[n].SCHEMA_TEXT)
            malos = 0
            for campo in self.CAMPOS:
                for k in {0, n - 1}:
                    for valor in (self.INF, -self.INF):
                        with self.subTest(n=n, campo=campo, k=k, valor=valor):
                            malos += 1
                            self.assertFalse(mux.handle(ia, wire.encode(self.con(n, campo, k, valor), malos, 1), 0.01))
                            self.assertEqual(mux.nonfinite["ia"], malos)
            # También entre NaN permitidos del mismo campo.
            m = JointCommand[n]()
            m.kd[n - 1] = self.INF
            self.assertFalse(mux.handle(ia, wire.encode(m, 99, 1), 0.02))
            self.assertNotIn("ia", mux.last_rx)
            self.nada_mas(rx)
        self.assertEqual(self.err.getvalue().count("\n"), 10)       # una vez por campo en cada uno de los dos mux

    def test_el_aviso_de_un_infinito_dice_que_mandar(self):
        from agmen.msgs import JointCommand

        mux, ia, _, _ = self.arma(JointCommand[3].SCHEMA_TEXT)
        for campo, valor in (("position", self.INF), ("kp", -self.INF), ("kd", self.INF), ("effort", self.INF)):
            self.assertFalse(mux.handle(ia, wire.encode(self.con(3, campo, 1, valor), 1, 1), 0.0))
        inicio = f"[agmen] ⚠ mux '{mux.output}': descarté un comando de 'ia' con un valor no finito "
        self.assertEqual(self.err.getvalue().splitlines(), [
            inicio + "(position[1]=inf). En JointCommand, 'position' no acepta infinito: si no quieres nada ahí, manda "
                     "NaN (sin objetivo de posición). Corrige ese nodo.",
            inicio + "(kp[1]=-inf). En JointCommand, 'kp' no acepta infinito: si no quieres nada ahí, manda NaN (se "
                     "usa la ganancia de [[joints]]). Corrige ese nodo.",
            inicio + "(kd[1]=inf). En JointCommand, 'kd' no acepta infinito: si no quieres nada ahí, manda NaN (se "
                     "usa la ganancia de [[joints]]). Corrige ese nodo.",
            inicio + "(effort[1]=inf). En JointCommand, 'effort' no acepta infinito: si no quieres nada ahí, manda 0 (NaN "
            "solo vale en position, kp y kd). Corrige ese nodo."])

    def test_un_segundo_problema_en_otro_campo_tambien_se_dice(self):
        """Primero un infinito en position y luego un NaN en velocity: son dos cosas que arreglar, dos avisos. El
        mismo campo en otra articulación no repite el aviso, y otra entrada tiene los suyos."""
        from agmen.msgs import JointCommand

        mux, ia, teleop, _ = self.arma(JointCommand[12].SCHEMA_TEXT)
        for inp in (ia, teleop):
            for campo, k, valor in (("position", 0, self.INF), ("velocity", 0, self.NAN), ("velocity", 7, self.NAN),
                                    ("position", 3, -self.INF)):
                self.assertFalse(mux.handle(inp, wire.encode(self.con(12, campo, k, valor), 1, 1), 0.0))
        avisos = self.err.getvalue().splitlines()
        self.assertEqual(len(avisos), 4, avisos)
        for quien, dos in (("ia", avisos[:2]), ("teleop", avisos[2:])):
            self.assertIn(f"de '{quien}' con un valor no finito (position[0]=inf)", dos[0])
            self.assertIn(f"de '{quien}' con un valor no finito (velocity[0]=nan)", dos[1])
            self.assertIn("manda 0", dos[1])
        self.assertEqual(mux.nonfinite, {"ia": 4, "teleop": 4})              # la cuenta, de todos

    def test_un_tipo_con_muchos_campos_no_llena_la_pantalla(self):
        class Muchos(wire.Message):
            SCHEMA = "Muchos{" + ";".join(f"f32 c{k}" for k in range(20)) + "}"

        mux, ia, _, _ = self.arma(Muchos.SCHEMA_TEXT)
        for k in range(20):
            v = [0.0] * 20
            v[k] = self.NAN
            self.assertFalse(mux.handle(ia, self.paquete(Muchos, struct.pack("<20f", *v)), 0.0))
        avisos = self.err.getvalue().splitlines()
        self.assertEqual(len(avisos), 8, avisos)
        self.assertNotIn("no aviso de más", avisos[6])
        self.assertTrue(avisos[7].endswith("(c7=nan). Revisa ese nodo. (Ya van 8 campos de 'ia' con este problema: no "
                                           "aviso de más; la cuenta sigue en no_finitos.)"), avisos[7])
        self.assertEqual(mux.nonfinite["ia"], 20)

    @staticmethod
    def paquete(tipo, payload, seq=1, encoding=wire.ENC_COMPACT):
        """Un comando de `tipo` con esos bytes, midan lo que midan."""
        return wire.Envelope(encoding, 0, tipo.SCHEMA_ID, wire.topic_id("/cmd"), 1, seq, 1, 1, len(payload),
                             0).pack() + payload

    def test_un_comando_que_el_receptor_no_podria_leer_no_toma_ni_sostiene_el_mando(self):
        from agmen.msgs import JointCommand

        class Enteros(wire.Message):                                      # sin números de punto flotante
            SCHEMA = "Enteros{i32[10] pasos}"

        for T in (JointCommand[2], Enteros):                              # los dos miden 40 bytes
            casos = [(self.paquete(T, bytes(largo)),
                      f"mandó un comando de {largo} bytes y {T.NAME} mide 40: está incompleto o mal armado")
                     for largo in (0, 36, 39, 41, 80)]
            casos += [(self.paquete(T, bytes(40), encoding=enc),          # el tamaño correcto, pero no en compact
                       f"mandó un comando con encoding={nombre} y {T.NAME} va en compact: el receptor lo rechazaría")
                      for enc, nombre in ((wire.ENC_ARROW, "arrow"), (wire.ENC_NONE, "none"))]
            for malo, motivo in casos:
                with self.subTest(tipo=T.NAME, motivo=motivo):
                    self.err.seek(0)
                    self.err.truncate()
                    mux, ia, teleop, rx = self.arma(T.SCHEMA_TEXT)
                    logs = []
                    mux.log = logs.append
                    bueno = self.paquete(T, bytes(40))
                    self.assertFalse(mux.handle(teleop, malo, 0.0))
                    self.assertIsNone(mux.active)                                   # no lo toma sin nadie
                    self.assertNotIn("teleop", mux.last_rx)
                    self.assertTrue(mux.handle(ia, bueno, 0.1))
                    self.assertFalse(mux.handle(teleop, malo, 0.15))                # ni se lo quita a otra
                    self.assertEqual(mux.active, "ia")
                    self.assertTrue(mux.handle(teleop, bueno, 0.2))
                    self.assertFalse(mux.handle(teleop, malo, 0.45))                # ni lo sostiene
                    self.assertTrue(mux.handle(ia, bueno, 0.6))
                    self.assertEqual((mux.errors["teleop"], mux.nonfinite["teleop"]), (3, 0))
                    self.assertEqual([len(wire.parse(rx.recv(65536))[1]) for _ in range(3)], [40, 40, 40])
                    self.nada_mas(rx)
                    self.assertEqual(self.err.getvalue(), f"[agmen] ⚠ mux '{mux.output}': la entrada 'teleop' "
                                                          f"{motivo}. Revisa ese nodo. Lo descarto.\n")
                    self.assertFalse([line for line in logs if "teleop': mandó" in line], logs)   # el mismo segundo

    def test_dos_entradas_fallando_a_la_vez_las_dos_se_dicen(self):
        """_error deja un aviso por segundo para todo el mux: una entrada que falla a 100 Hz no debe tapar a otra."""
        from unittest import mock

        from agmen.msgs import JointCommand

        T = JointCommand[2]
        mux, ia, teleop, _ = self.arma(T.SCHEMA_TEXT)
        logs = []
        mux.log = logs.append
        corto = self.paquete(T, bytes(36))
        arrow = self.paquete(T, bytes(40), encoding=wire.ENC_ARROW)
        with mock.patch("agmen.mux.time") as reloj:
            for k in range(300):                              # 3 s: teleop a 100 Hz; ia, justo después y menos seguido
                reloj.monotonic.return_value = 100.0 + k * 0.01
                self.assertFalse(mux.handle(teleop, corto, k * 0.01))
                if k % 10 == 5:
                    self.assertFalse(mux.handle(ia, corto if k < 150 else arrow, k * 0.01))
        self.assertEqual(mux.errors, {"teleop": 300, "ia": 30})
        avisos = self.err.getvalue().splitlines()
        self.assertEqual(len(avisos), 3, avisos)              # el primero de cada entrada, y de cada motivo
        self.assertIn("la entrada 'teleop' mandó un comando de 36 bytes", avisos[0])
        self.assertIn("la entrada 'ia' mandó un comando de 36 bytes", avisos[1])
        self.assertIn("la entrada 'ia' mandó un comando con encoding=arrow", avisos[2])
        self.assertTrue(1 <= len(logs) <= 3, logs)            # los siguientes, máx. uno por segundo
        self.assertRegex(logs[0], r"^⚠ '\w+': mandó un comando de 36 bytes y JointCommand mide 40: está incompleto o "
                                  r"mal armado\. Revisa ese nodo \(descartado; \d+ en total\)$")

    def test_otro_tipo_con_nan_se_descarta_aunque_se_llame_joint_command(self):
        cinco = "f32[{n}] position;f32[{n}] velocity;f32[{n}] effort;f32[{n}] kp;f32[{n}] kd"
        for n in (1, 12):
            casos = {
                "otro nombre": "MiComando{" + cinco.format(n=n) + "}",
                "un campo de más": "JointCommand{" + cinco.format(n=n) + f";f32[{n}] ki" + "}",
                "un campo de menos": f"JointCommand{{f32[{n}] position;f32[{n}] kp;f32[{n}] kd}}",
                "otro orden": f"JointCommand{{f32[{n}] position;f32[{n}] effort;f32[{n}] velocity;f32[{n}] kp;"
                              f"f32[{n}] kd}}",
                "f64": "JointCommand{" + cinco.format(n=n).replace("f32", "f64") + "}",
                "otro N en un campo": "JointCommand{" + cinco.format(n=n).replace(f"f32[{n}] kd", f"f32[{n + 1}] kd")
                                      + "}",
                "sin arreglo": "JointCommand{f32 position;f32 velocity;f32 effort;f32 kp;f32 kd}",
                "JointState": f"JointState{{f32[{n}] position;f32[{n}] velocity;f32[{n}] effort}}",
                "el estándar, dentro de otro": "Sobre{JointCommand{" + cinco.format(n=n) + "} cmd}",
            }
            for nombre, esquema in casos.items():
                with self.subTest(n=n, caso=nombre):
                    self.err.seek(0)
                    self.err.truncate()
                    Tipo = type("Propio", (wire.Message,), {"SCHEMA": esquema})
                    mux, ia, _, rx = self.arma(Tipo.SCHEMA_TEXT)
                    fmt = struct.Struct(f"<{Tipo.LAYOUT.size // (8 if 'f64' in esquema else 4)}"
                                        f"{'d' if 'f64' in esquema else 'f'}")
                    cuantos = fmt.size // struct.calcsize(fmt.format[-1])

                    def paquete(valores, seq):
                        return self.paquete(Tipo, fmt.pack(*valores), seq)

                    self.assertTrue(mux.handle(ia, paquete([1.0] * cuantos, 0), 0.0))     # finito: pasa
                    rx.recv(65536)
                    self.assertFalse(mux.handle(ia, paquete([self.NAN] + [1.0] * (cuantos - 1), 1), 0.1))
                    self.assertFalse(mux.handle(ia, paquete([1.0] * (cuantos - 1) + [self.NAN], 2), 0.1))
                    self.assertEqual(mux.nonfinite["ia"], 2)
                    self.assertEqual(mux.last_rx["ia"], 0.0)
                    self.nada_mas(rx)
                    if esquema.startswith("JointCommand{"):
                        que_hacer = self.NO_ES_EL_ESTANDAR
                    else:
                        que_hacer = "Revisa ese nodo."
                    for aviso in self.err.getvalue().splitlines():
                        self.assertTrue(aviso.endswith("=nan). " + que_hacer), aviso)
                    self.assertEqual(self.err.getvalue().count("\n"), 2)     # el primer campo y el último
                    self.assertNotIn("NaN solo vale", self.err.getvalue())

    NO_ES_EL_ESTANDAR = ("Ese tipo se llama JointCommand, pero su esquema no es el estándar: por eso no se acepta NaN "
                         "en ningún campo (y un infinito no se acepta en ningún tipo). Usa JointCommand[N] de "
                         "agmen.msgs (en C++, agmen::msgs::JointCommand<N>), o manda números finitos.")

    def test_infinito_y_luego_nan_en_un_joint_command_propio_dice_que_no_es_el_estandar(self):
        class Propio(wire.Message):
            SCHEMA = "JointCommand{f32 position;f32 velocity}"

        mux, ia, _, _ = self.arma(Propio.SCHEMA_TEXT)
        for valor in (self.INF, self.NAN):
            self.assertFalse(mux.handle(ia, self.paquete(Propio, struct.pack("<2f", valor, 0.0)), 0.0))
        self.assertEqual(self.err.getvalue(), f"[agmen] ⚠ mux '{mux.output}': descarté un comando de 'ia' con un valor "
                                              f"no finito (position=inf). {self.NO_ES_EL_ESTANDAR}\n")
        self.assertEqual(mux.nonfinite["ia"], 2)

    def test_el_mismo_esquema_escrito_en_un_agmen_es_el_estandar(self):
        """El mismo texto canónico es el mismo tipo en la red (RFC 0013 §3.4), venga de donde venga."""
        class Propio(wire.Message):
            SCHEMA = "JointCommand{f32[2] position; f32[2] velocity; f32[2] effort; f32[2] kp; f32[2] kd}"

        from agmen.msgs import JointCommand

        self.assertEqual(Propio.SCHEMA_ID, JointCommand[2].SCHEMA_ID)
        mux, ia, _, _ = self.arma(Propio.SCHEMA_TEXT)
        self.assertTrue(mux.handle(ia, wire.encode(JointCommand[2](), 1, 1), 0.0))

    def test_la_de_prioridad_alta_conserva_el_mando_con_nan_permitido(self):
        from agmen.msgs import JointCommand

        for n in (1, 12):
            with self.subTest(n=n):
                T = JointCommand[n]
                mux, ia, teleop, _ = self.arma(T.SCHEMA_TEXT)
                self.assertTrue(mux.handle(teleop, wire.encode(self.lleno(n), 0, 1), 0.0))
                for k in range(1, 6):                                     # 1 s: más de tres veces el hold (300 ms)
                    self.assertTrue(mux.handle(teleop, wire.encode(T(), k, 1), 0.2 * k))
                    self.assertFalse(mux.handle(ia, wire.encode(self.lleno(n), k, 2), 0.2 * k + 0.1))
                self.assertEqual((mux.active, mux.changes, mux.dropped["ia"]), ("teleop", 1, 5))

    def test_la_de_prioridad_alta_no_toma_ni_sostiene_el_mando_con_infinito(self):
        from agmen.msgs import JointCommand

        for n in (1, 12):
            with self.subTest(n=n):
                T = JointCommand[n]
                mux, ia, teleop, _ = self.arma(T.SCHEMA_TEXT)
                malo = wire.encode(T(position=[self.INF] * n), 1, 1)
                self.assertTrue(mux.handle(ia, wire.encode(T(), 0, 2), 0.0))
                self.assertFalse(mux.handle(teleop, malo, 0.05))
                self.assertEqual((mux.active, mux.changes), ("ia", 1))              # no lo toma
                self.assertTrue(mux.handle(ia, wire.encode(T(), 1, 2), 0.1))
                self.assertTrue(mux.handle(teleop, wire.encode(T(), 2, 1), 0.2))    # con uno bueno, sí
                self.assertFalse(mux.handle(teleop, malo, 0.4))
                self.assertTrue(mux.handle(ia, wire.encode(T(), 2, 2), 0.6))        # y con malos lo pierde

    def test_por_topic_con_un_hub_de_verdad(self):
        """--in por topic: publicadores, hub y suscriptor de verdad. La de prioridad alta manda los valores por
        defecto (pasa y manda ella); luego solo infinitos (no sale ninguno y el mando regresa a la otra)."""
        import os
        from unittest import mock

        from agmen.msgs import JointCommand
        from test_hub import HubFixture

        for n in (1, 12):
            with self.subTest(n=n), mock.patch.dict(os.environ):
                T = JointCommand[n]
                cierres = []
                try:
                    cierres.append(HubFixture().close)
                    mux = Mux([parse_input("ia=/cmd/ia@1"), parse_input("teleop=/cmd/teleop@10")], "/patas/cmd",
                              hold_ms=300, log=lambda t: None)
                    cierres.append(mux.close)
                    sub = agmen.Subscriber(T, "/patas/cmd")
                    cierres.append(sub.close)
                    ia = agmen.Publisher(T, "/cmd/ia")
                    cierres.append(ia.close)
                    teleop = agmen.Publisher(T, "/cmd/teleop")
                    cierres.append(teleop.close)
                    stop = threading.Event()
                    th = threading.Thread(target=mux.run, args=(stop,), daemon=True)
                    th.start()
                    cierres.append(lambda: (stop.set(), th.join(5)))

                    def hasta(cond, de_teleop):
                        """Publican las dos hasta que llegue un comando que cumpla `cond`; lo devuelve."""
                        fin = time.monotonic() + 15
                        while time.monotonic() < fin:
                            ia.publish(self.lleno(n))                     # effort = 0
                            teleop.publish(de_teleop)
                            r = sub.receive(0.02)
                            while r is not None:
                                m = r.message
                                self.assertFalse(any(abs(x) == self.INF for c in self.CAMPOS for x in getattr(m, c)))
                                if cond(m):
                                    return m
                                r = sub.receive(0)
                        self.fail(f"no llegó lo esperado: {mux.summary()} {self.err.getvalue()}")

                    m = hasta(lambda m: m.effort[0] == 3.0, T(effort=[3.0] * n))
                    for campo in ("position", "kp", "kd"):
                        self.assertTrue(all(x != x for x in getattr(m, campo)), campo)     # los NaN, sin rellenar
                    self.assertEqual((mux.active, mux.nonfinite["teleop"]), ("teleop", 0))
                    hasta(lambda m: m.effort[0] == 0.0, T(effort=[3.0] * n, kp=[self.INF] * n))
                    self.assertGreater(mux.nonfinite["teleop"], 0)
                    self.assertEqual(mux.active, "ia")
                finally:
                    for cerrar in reversed(cierres):
                        cerrar()


def _motor_bin():
    base = Path(__file__).resolve().parent.parent / "build" / "bin"
    for nombre in ("tutorial_motor", "tutorial_motor.exe", "Release/tutorial_motor.exe"):
        if (base / nombre).is_file():
            return base / nombre
    return None


@unittest.skipIf(_motor_bin() is None, "sin build/bin/tutorial_motor (compila con cmake)")
class TestMotorDelTutorial(unittest.TestCase):
    """examples/tutorial/motor.cpp: un comando con NaN o infinito no se usa; el motor frena de inmediato y lo dice
    una vez por episodio (antes, std::clamp devolvía NaN y el freno de 0.5 s no actuaba mientras siguieran llegando).
    Un episodio termina cuando vuelve a llegar un comando bueno."""

    def arranca(self):
        import subprocess
        import time

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        p = subprocess.Popen([str(_motor_bin()), "--escuchar", f"127.0.0.1:{port}", "2.5"], stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, text=True, encoding="utf-8", errors="replace")
        self.addCleanup(lambda: p.poll() is None and p.kill())
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(tx.close)
        seq = 0

        def manda(left, right, durante):
            nonlocal seq
            fin = time.monotonic() + durante
            while time.monotonic() < fin:
                tx.sendto(wire.encode(Cmd(left, right), seq, 77), ("127.0.0.1", port))
                seq += 1
                time.sleep(0.02)

        time.sleep(0.3)                                   # que el motor ya escuche
        return p, manda

    def test_no_finito_frena_ya_y_lo_dice_una_vez(self):
        p, manda = self.arranca()
        manda(0.5, 0.5, 0.4)
        manda(float("nan"), 0.5, 0.4)                     # siguen llegando (más seguido que el freno de 0.5 s)
        manda(0.5, float("inf"), 0.3)
        out, err = p.communicate(timeout=15)
        self.assertNotIn("nan", out.lower(), out)          # nunca movió las ruedas con NaN
        self.assertNotIn("inf", out.lower(), out)
        self.assertEqual(err.count("valor no finito"), 1, err)
        self.assertIn("[motor] ⛔ ALTO: llegó un comando con un valor no finito", err)
        self.assertRegex(out, r"no_finitos=(\d{2,})")
        self.assertEqual(p.returncode, 0, out + err)

    def test_cada_episodio_avisa_otra_vez(self):
        # NaN -> bueno -> NaN: dos episodios, dos avisos (cada ráfaga, uno).
        p, manda = self.arranca()
        manda(float("nan"), 0.5, 0.3)
        manda(0.5, 0.5, 0.3)
        manda(float("nan"), 0.5, 0.3)
        out, err = p.communicate(timeout=15)
        self.assertNotIn("nan", out.lower(), out)
        self.assertEqual(err.count("valor no finito"), 2, err)
        self.assertEqual(p.returncode, 0, out + err)


class TestMuxContraUnHubReal(unittest.TestCase):
    """Confirmación RFC 0013 bloque 2: el mux contra un hub de verdad con [[joints]]. El tipo se fija con el
    anuncio (fusión de main) y la salida rechazada se dice, no se cuenta como reenviada, y el mux se recupera."""

    NAMES = ("cadera", "rodilla", "tobillo")
    TOPIC = "/patas/cmd"

    def arranca_hub(self, puerto, names, required=False):
        from agmen import hub as H
        logs = []
        joints = [H.JointNames(self.TOPIC, tuple(names), required)]
        hub = H.Hub(f"127.0.0.1:{puerto}", log=logs.append, grace_s=0.0, joints=joints)
        stop = threading.Event()
        th = threading.Thread(target=hub.serve, args=(stop,), daemon=True)
        th.start()

        def parar():
            stop.set()
            th.join(5)
        return hub, parar

    def setUp(self):
        import contextlib
        import io
        import os
        from unittest import mock

        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        self.puerto = s.getsockname()[1]
        s.close()
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{self.puerto}"})
        p.start()
        self.addCleanup(p.stop)
        self.err = io.StringIO()
        ctx = contextlib.redirect_stderr(self.err)
        ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)
        self.logs = []

    def mux(self, names, entrada="127.0.0.1:0"):
        m = Mux([MuxInput("ia", entrada, 1)], self.TOPIC, log=self.logs.append, names=names)
        self.addCleanup(m.close)
        return m

    def espera(self, cond, tope=10.0):
        fin = time.monotonic() + tope
        while time.monotonic() < fin:
            if cond():
                return True
            time.sleep(0.02)
        return cond()

    def anuncia_y_manda(self, m, n=3):
        from agmen.msgs import JointCommand
        T = JointCommand[n]
        ia = m.inputs[0]
        m.handle(ia, wire.encode_announcement(T.SCHEMA_TEXT, "/cmd"), 0.0)
        msg = T()
        msg.position, msg.kp, msg.kd = [1.0] * n, [1.0] * n, [0.1] * n
        return ia, lambda seq, t: m.handle(ia, wire.encode(msg, seq, 1), t)

    def test_lista_buena_llega_y_no_hay_rechazo(self):
        from agmen.msgs import JointCommand
        hub, parar = self.arranca_hub(self.puerto, self.NAMES)
        self.addCleanup(parar)
        sub = agmen.Subscriber(JointCommand[3], self.TOPIC, names=list(self.NAMES))
        self.addCleanup(sub.close)
        m = self.mux(self.NAMES)
        ia, manda = self.anuncia_y_manda(m)
        got = []
        t0 = time.monotonic()
        seq = 0
        while time.monotonic() - t0 < 10 and not got:
            seq += 1
            manda(seq, 0.0 + seq * 0.01)
            r = sub.receive(0.05)
            if r is not None:
                got.append(r)
        self.assertTrue(got, "la lista buena no llegó al suscriptor")
        self.assertEqual(m.errors["ia"], 0, self.logs)
        self.assertEqual(m.forwarded["ia"], seq)

    def test_lista_distinta_se_dice_y_no_cuenta_como_reenviada(self):
        hub, parar = self.arranca_hub(self.puerto, self.NAMES)
        self.addCleanup(parar)
        m = self.mux(("a", "b", "c"))
        ia, manda = self.anuncia_y_manda(m)
        self.assertTrue(self.espera(lambda: (m.pub._drain(), m.pub._link.error)[1]), "el hub no rechazó")
        self.assertFalse(manda(1, 0.1))
        self.assertEqual(m.forwarded["ia"], 0)
        self.assertEqual(m.errors["ia"], 1)
        texto = "\n".join(self.logs)
        self.assertIn("rechaz", texto)
        self.assertIn("--names", texto)             # dice qué hacer
        self.assertNotIn("Traceback", texto)

    def test_sin_lista_con_require_names_se_dice(self):
        hub, parar = self.arranca_hub(self.puerto, self.NAMES, required=True)
        self.addCleanup(parar)
        m = self.mux(None)
        ia, manda = self.anuncia_y_manda(m)
        self.assertTrue(self.espera(lambda: (m.pub._drain(), m.pub._link.error)[1]), "el hub no rechazó")
        self.assertFalse(manda(1, 0.1))
        self.assertEqual(m.forwarded["ia"], 0)
        self.assertIn("require", "\n".join(self.logs).lower() + self.err.getvalue().lower())

    def test_rechazo_tardio_aviso_con_tope_y_recuperacion(self):
        """El hub se reinicia con otra lista tras haber reenviado un rato; luego vuelve a aceptar."""
        hub, parar = self.arranca_hub(self.puerto, self.NAMES)
        m = self.mux(self.NAMES)
        ia, manda = self.anuncia_y_manda(m)
        for k in range(1, 4):   # con el hub aceptando, cada uno se reenvía (handle devuelve True)
            self.assertTrue(manda(k, 0.01 * k), f"el mensaje {k} no se reenvió: {self.logs}")
        buenos = m.forwarded["ia"]
        self.assertEqual(buenos, 3)
        parar()
        hub.sock.close()
        hub2, parar2 = self.arranca_hub(self.puerto, ("x", "y", "z"))      # otra lista
        self.addCleanup(parar2)

        def rechazado():
            m.pub._drain()
            return bool(m.pub._link.error)
        t0 = time.monotonic()
        while not rechazado() and time.monotonic() - t0 < 15:
            m.pub._link.maybe_beat()
            time.sleep(0.05)
        self.assertTrue(rechazado(), "el hub nuevo no rechazó al mux")
        antes = len(self.logs)
        res = [manda(100 + k, 1.0 + 0.001 * k) for k in range(200)]
        self.assertFalse(any(res), "algo se contó como reenviado con el hub rechazando")
        self.assertEqual(m.forwarded["ia"], buenos)
        avisos = [l for l in self.logs[antes:] if "rechaz" in l]
        self.assertLessEqual(len(avisos), 1, f"el aviso se repitió {len(avisos)} veces en una ráfaga")
        self.assertGreaterEqual(m.errors["ia"], 200)
        # El hub vuelve a aceptar: se reinicia con la lista buena.
        parar2()
        hub2.sock.close()
        hub3, parar3 = self.arranca_hub(self.puerto, self.NAMES)
        self.addCleanup(parar3)
        t0 = time.monotonic()
        seq = 1000
        ok = False
        while time.monotonic() - t0 < 20 and not ok:
            seq += 1
            ok = manda(seq, 2.0 + (time.monotonic() - t0))
            time.sleep(0.05)
        self.assertTrue(ok, "el mux no se recuperó cuando el hub volvió a aceptar")
        despues = m.forwarded["ia"]
        self.assertGreater(despues, buenos)
        self.assertEqual(despues - buenos, 1 + 0, "forwarded cuenta algo que no salió")
        self.assertEqual(m.summary().count(f"reenviados={despues}"), 1)


class TestMuxSalidaRechazadaSinRed(unittest.TestCase):
    """handle() con una salida falsa cuyo send() lanza wire.HubRejected (sin hub ni red): el reenvío no se cuenta,
    sube errors, y el aviso dice el texto del hub sin '..' y qué hacer en los dos casos (a mano y con agmen run)."""

    class _PubQueRechaza:
        def __init__(self, texto):
            self.texto = texto
            self.enviados = 0

        def set_schema(self, text, name, schema_id):
            pass

        def send(self, packet):
            self.enviados += 1
            raise wire.HubRejected(f"el hub rechazó publicar en '/patas/cmd': {self.texto}")

        def close(self):
            pass

    def test_no_cuenta_el_reenvio_y_sube_errors(self):
        for texto in ("la lista no coincide.", "la lista no coincide", "con\x1bcontrol."):
            with self.subTest(texto=texto):
                logs = []
                m = Mux([MuxInput("ia", "127.0.0.1:0", 1)], "127.0.0.1:9", log=logs.append)
                self.addCleanup(m.close)
                m.pub = self._PubQueRechaza(texto)
                m.output = "/patas/cmd"
                ia = m.inputs[0]
                m.handle(ia, wire.encode_announcement(Cmd.SCHEMA_TEXT, "/cmd"), 0.0)
                self.assertFalse(m.handle(ia, wire.encode(Cmd(1.0, 1.0), 1, 1), 0.01))
                self.assertEqual(m.pub.enviados, 1)
                self.assertEqual(m.forwarded["ia"], 0)
                self.assertEqual(m.errors["ia"], 1)
                self.assertEqual(m.out_seq, 0)
                aviso = next(l for l in logs if "rechaz" in l)
                self.assertIn("el hub rechazó publicar en '/patas/cmd'", aviso)
                self.assertNotIn("..", aviso)
                self.assertNotIn("\x1b", aviso)
                self.assertIn("Mientras el hub rechace la salida, nada llega a '/patas/cmd'. Si corres agmen mux a "
                              "mano, pasa --names con la lista de [[joints]] de robot.toml, en ese orden. Si lo lanzó "
                              "agmen run: si el hub ya corría, puede ser de otro robot.toml (reinicia el robot); si "
                              "otro nodo del topic declara otra lista o usa otro tipo, corrige ese nodo", aviso)


if __name__ == "__main__":
    unittest.main()
