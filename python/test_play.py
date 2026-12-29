"""agmen play (RFC 0010 D6): reproducir una grabación con su tiempo original.

Corre con los dos núcleos. Se arma una grabación con tiempos conocidos y se
revisa lo que reciben los suscriptores: los mismos bytes salvo `clock` =
replay (también una imagen que va por memoria compartida), a su tiempo, con
`/clock` en la hora de la grabación, y en bucle sin que el tiempo regrese.
"""

from __future__ import annotations

import contextlib
import io
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

import agmen
from agmen import _mcap, _shm, _tcp, clock, play, wire
from agmen import hub as hubmod
from agmen.cli import _profile_line
from agmen.run import load_config

ROOT = Path(__file__).resolve().parents[1]
T0 = 1_700_000_000_000_000_000          # la grabación es "de 2023"
STEP = 50_000_000                        # un mensaje cada 50 ms
BIG = bytes(range(256)) * 4000           # 1 MB: va por memoria compartida
SRC_IMU, SRC_CAM = 0x1111, 0x2222


@dataclass
class Img(wire.Message):
    SCHEMA = "Img{u32 w;u32 h;bytes data}"
    w: int
    h: int
    data: bytes


@dataclass
class OtroClock(wire.Message):
    """Un /clock de otro tipo (con el mismo nombre), como el de otro simulador."""

    SCHEMA = "Clock{time t;f64 factor}"
    t: int = 0
    factor: float = 1.0


def imu(i: int) -> wire.ImuSample:
    return wire.ImuSample(accel=(float(i), 0.0, 9.8), gyro=(0.0, 0.0, 0.0))


def mapped(path: str) -> bool | None:
    """¿El archivo sigue mapeado en este proceso? (Linux: /proc/self/maps; en otros, None: no se sabe)."""
    try:
        with open("/proc/self/maps", encoding="utf-8", errors="replace") as f:
            return os.path.realpath(path) in f.read()
    except OSError:
        return None


def damage_chunk(path: str, k: int) -> None:
    """Cambia un byte dentro de los datos del chunk k: al leerlo, McapError (CRC)."""
    with _mcap.Reader(path) as r:
        start = r.chunks[k].start
    with open(path, "r+b") as f:
        f.seek(start + 80)
        b = f.read(1)
        f.seek(start + 80)
        f.write(bytes([b[0] ^ 0xFF]))


def make_recording(path: str, n: int = 20, robot_toml: bool = False, chunk_size: int = 200_000) -> list[bytes]:
    """Una grabación como la que hace agmen record: /imu cada 50 ms, /camara cada 200 ms (y, como las de
    agmen run, con el robot.toml adjunto si `robot_toml`)."""
    w = _mcap.Writer(path, profile="agmen", chunk_size=chunk_size)
    s_imu = w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode())
    s_img = w.add_schema("Img", "agmen", Img.SCHEMA_TEXT.encode())
    c_imu = w.add_channel("/imu", "agmen", s_imu)
    c_img = w.add_channel("/camara", "agmen", s_img)
    c_clk = w.add_channel("/clock", "agmen", w.add_schema("Clock", "agmen", clock.Clock.SCHEMA_TEXT.encode()))
    packets = []
    for i in range(n):
        t = T0 + i * STEP
        env = wire.Envelope(wire.ENC_COMPACT, 0, wire.ImuSample.SCHEMA_ID, wire.topic_id("/imu"), SRC_IMU, i,
                            t - 2_000_000, t - 1_000_000, 24, wire.CLOCK_REAL)
        pkt = env.pack() + imu(i).encode_payload()
        w.add_message(c_imu, t, t - 1_000_000, i, pkt)
        packets.append(pkt)
        if i % 4 == 0:
            body = Img(i, 1, BIG).encode_payload()
            n_body = body.nbytes if isinstance(body, memoryview) else len(body)
            env = wire.Envelope(wire.ENC_ARROW, 0, Img.SCHEMA_ID, wire.topic_id("/camara"), SRC_CAM, i // 4,
                                t - 3_000_000, t - 1_000_000, n_body, wire.CLOCK_REAL)
            w.add_message(c_img, t + 1, t - 1_000_000, i // 4, env.pack(), body)
        if i % 5 == 0:   # un /clock grabado: no se reproduce
            w.add_message(c_clk, t, t, i, wire.encode(clock.Clock(t=0), i, t, topic="/clock"))
    if robot_toml:
        w.add_attachment("robot.toml", "text/plain", b'[robot]\nname = "prueba"\n', T0, T0)
    w.close()
    return packets


class PlayCase(unittest.TestCase):
    def setUp(self):
        self.hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        self.old = os.environ.get("AGMEN_HUB")
        os.environ["AGMEN_HUB"] = f"127.0.0.1:{self.hub.sock.getsockname()[1]}"
        self.stop_hub = threading.Event()
        threading.Thread(target=self.hub.serve, args=(self.stop_hub,), daemon=True).start()
        self.dir = tempfile.mkdtemp()
        # addCleanup corre después de tearDown: los suscriptores y reproductores ya cerraron sus archivos (en
        # Windows no se puede borrar un archivo abierto). ignore_errors: lo que quede no tumba la prueba.
        self.addCleanup(shutil.rmtree, self.dir, ignore_errors=True)
        self.path = os.path.join(self.dir, "vuelta.mcap")
        self.packets = make_recording(self.path)
        self.closers = []

    def tearDown(self):
        for c in reversed(self.closers):
            c()
        self.stop_hub.set()
        clock.configure(clock.REAL)
        if self.old is None:
            os.environ.pop("AGMEN_HUB", None)
        else:
            os.environ["AGMEN_HUB"] = self.old

    def sub(self, cls, topic):
        s = agmen.Subscriber(cls, topic)
        self.closers.append(s.close)
        return s

    def collect(self, sub, until: float, out: list) -> None:
        while time.monotonic() < until:
            s = sub.receive(0.05)
            if s is not None:
                out.append((time.monotonic(), s))


class TestReproducir(PlayCase):
    def test_los_mismos_bytes_a_su_tiempo_con_reloj_replay(self):
        imu_sub = self.sub(wire.ImuSample, "/imu")
        cam_sub = self.sub(Img, "/camara")
        clk_sub = self.sub(clock.Clock, "/clock")
        p = play.Player(self.path, quiet=True)
        self.assertEqual(p.topics, ["/camara", "/imu"], "el /clock grabado no se reproduce")
        imus, cams, clks = [], [], []
        until = time.monotonic() + 2.5
        threads = [threading.Thread(target=self.collect, args=(s, until, out))
                   for s, out in ((imu_sub, imus), (cam_sub, cams), (clk_sub, clks))]
        for t in threads:
            t.start()
        time.sleep(0.2)
        p.start()
        self.assertTrue(p.wait(5))
        for t in threads:
            t.join()
        cam_pub = p._pubs[("/camara", SRC_CAM)]
        if _shm.enabled():   # RFC 0009: los bloques son del source_id grabado, y el suscriptor nunca cae a TCP
            self.assertEqual(cam_pub._tcp.pool.owner, SRC_CAM)
            self.assertEqual(cam_pub.shm_subscribers, 1)
        stats = p.stop()
        self.assertEqual(stats.messages, 25)
        self.assertEqual([s.message.accel[0] for _, s in imus], [float(i) for i in range(20)])
        for i, (_, s) in enumerate(imus):
            e = s.envelope
            self.assertEqual(e.clock, wire.CLOCK_REPLAY)
            self.assertEqual((e.source_id, e.seq, e.t_data, e.t_pub),
                             (SRC_IMU, i, T0 + i * STEP - 2_000_000, T0 + i * STEP - 1_000_000))
        # A su tiempo: 19 intervalos de 50 ms ≈ 0.95 s (con margen para el CI).
        span = imus[-1][0] - imus[0][0]
        self.assertGreater(span, 0.8)
        self.assertLess(span, 1.6)
        self.assertEqual([s.message.w for _, s in cams], [0, 4, 8, 12, 16])
        self.assertTrue(all(bytes(s.message.data) == BIG for _, s in cams))
        self.assertEqual({s.envelope.source_id for _, s in cams}, {SRC_CAM})
        # /clock: la hora de la grabación, y siempre hacia adelante.
        ts = [s.message.t for _, s in clks]
        self.assertTrue(ts)
        self.assertGreaterEqual(min(ts), T0)
        self.assertLess(max(ts), T0 + 25 * STEP)
        self.assertEqual(ts, sorted(ts))

    def test_al_doble_y_en_bucle(self):
        imu_sub = self.sub(wire.ImuSample, "/imu")
        p = play.Player(self.path, ["/imu"], rate=4.0, loop=True, quiet=True)
        got = []
        until = time.monotonic() + 1.6
        th = threading.Thread(target=self.collect, args=(imu_sub, until, got))
        th.start()
        time.sleep(0.1)
        p.start()
        th.join()
        p.stop()
        self.assertGreaterEqual(p.stats.passes, 2, "a ×4 una vuelta dura ~0.25 s")
        t_data = [s.envelope.t_data for _, s in got]
        self.assertEqual(t_data, sorted(t_data), "el tiempo nunca regresa entre vueltas")
        self.assertGreater(len(got), 20)
        self.assertEqual(got[20][1].message.accel[0], 0.0, "la segunda vuelta empieza otra vez")

    def test_el_source_id_grabado_desde_el_principio(self):
        # Si se cambiara después de crear el publicador, un suscriptor que se conecte en
        # ese momento recibiría bloques de memoria compartida de otro dueño (pasó en Windows).
        seen = []
        orig = _tcp.Fanout.__init__

        def spy(fan, topic="", source_id=0, topic_id=0, **kw):   # **kw: lo que Fanout gane después (p. ej. net)
            seen.append(source_id)
            orig(fan, topic, source_id, topic_id, **kw)

        _tcp.Fanout.__init__ = spy
        try:
            pub = play._ReplayPublisher(play._RecordedType(Img.SCHEMA_TEXT), "/camara", SRC_CAM)
        finally:
            _tcp.Fanout.__init__ = orig
        self.closers.append(pub.close)
        self.assertEqual(seen, [SRC_CAM])
        self.assertEqual((pub.source_id, pub._tcp.source_id), (SRC_CAM, SRC_CAM))

    def test_un_nodo_en_reloj_real_lo_avisa(self):
        # Un nodo aparte (otro proceso), con reloj real: el de este proceso ya es el de la grabación.
        code = ("import agmen\nfrom agmen import wire\nsub = agmen.Subscriber(wire.ImuSample, '/imu')\n"
                "n = 0\nwhile n < 5:\n    n += sub.receive(10.0) is not None\nprint('recibidos', n)\n")
        env = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8"}
        env.pop("AGMEN_CLOCK", None)
        node = subprocess.Popen([sys.executable, "-c", code], env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, encoding="utf-8")
        end = time.monotonic() + 10
        while time.monotonic() < end and not any(op == "topic" and f.get("name") == "/imu" and int(f.get("subs", 0))
                                                 for op, f in hubmod.query(os.environ["AGMEN_HUB"], timeout=0.5)):
            time.sleep(0.05)
        p = play.Player(self.path, ["/imu"], rate=4.0, loop=True, quiet=True)
        p.start()
        try:
            out, err = node.communicate(timeout=20)
        finally:
            p.stop()
        self.assertIn("recibidos 5", out, "el dato llega igual")
        self.assertEqual(err.count("'/imu' llega con reloj reproducción"), 1, err)
        self.assertIn("AGMEN_CLOCK=replay", err)

    def test_al_terminar_suelta_el_archivo_aunque_falle(self):
        """stop() cierra la grabación de verdad (en Windows, si no, no se puede borrar): también si la
        reproducción falló, aunque el error guarde su traceback (y el traceback, el último mensaje leído)."""
        path = os.path.join(self.dir, "con-adjunto.mcap")
        make_recording(path, robot_toml=True)

        def falla(*_):
            raise RuntimeError("falla a propósito")

        for romper in (False, True):
            with self.subTest(falla=romper):
                p = play.Player(path, rate=50, quiet=True)
                if romper:
                    p._publisher = falla
                err = io.StringIO()
                with contextlib.redirect_stderr(err):
                    p.start()
                    self.assertTrue(p.wait(10))
                    if romper:
                        with self.assertRaisesRegex(RuntimeError, "a propósito"):
                            p.stop()
                    else:
                        p.stop()
                self.assertNotIn("sigue abierta", err.getvalue())
                self.assertFalse(p.reader._mapped)
                self.assertIn(mapped(path), (False, None), "/proc/self/maps ya no lo trae")
        os.remove(path)                      # en Windows falla si sigue mapeado

    def test_paquete_cortado_suelta_el_archivo(self):
        """Un paquete cortado en la grabación: Player no revisa los paquetes (los manda tal cual, como se
        grabaron), así que reproduce los 4 sin error; el Subscriber da WireError en el cortado y recibe los
        demás. Lo que se prueba aquí es que, al terminar, Player suelta el archivo (con robot.toml adjunto,
        como los de agmen run), sin aviso."""
        path = os.path.join(self.dir, "corta.mcap")
        w = _mcap.Writer(path)
        cid = w.add_channel("/imu", "agmen", w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode()))
        w.add_attachment("robot.toml", "text/plain", b'[robot]\nname = "prueba"\n', T0, T0)
        for i in range(4):
            env = wire.Envelope(wire.ENC_COMPACT, 0, wire.ImuSample.SCHEMA_ID, wire.topic_id("/imu"), SRC_IMU, i,
                                T0 + i * STEP, T0 + i * STEP, 24, wire.CLOCK_REAL)
            pkt = env.pack() + imu(i).encode_payload()
            w.add_message(cid, T0 + i * STEP, T0 + i * STEP, i, pkt[:-3] if i == 2 else pkt)
        w.close()
        imu_sub = self.sub(wire.ImuSample, "/imu")
        seqs, errors, err = [], [], io.StringIO()
        with contextlib.redirect_stderr(err):
            p = play.Player(path, rate=50, quiet=True)
            p.start()
            self.assertTrue(p.wait(10))
            stats = p.stop()                 # sin error: el cortado también sale
            end = time.monotonic() + 5
            while len(seqs) + len(errors) < 4 and time.monotonic() < end:
                try:
                    s = imu_sub.receive(0.05)
                except wire.WireError as e:
                    errors.append(str(e))
                    continue
                if s is not None:
                    seqs.append(s.envelope.seq)
        self.assertEqual(stats.messages, 4)
        self.assertEqual(seqs, [0, 1, 3])
        self.assertEqual(len(errors), 1, errors)
        self.assertIn("payload de 24 bytes pero llegaron 21", errors[0])
        self.assertNotIn("sigue abierta", err.getvalue())
        self.assertFalse(p.reader._mapped)
        self.assertIn(mapped(path), (False, None))
        os.remove(path)

    def test_chunk_danado_no_culpa_al_programa(self):
        """Un chunk dañado al abrir (Player lee toda la grabación para saber cuánto dura): el error sale tal
        cual, sin el aviso de "sigue abierta" (el traceback guardaba los mensajes; el lector los suelta)."""
        path = os.path.join(self.dir, "danada.mcap")
        make_recording(path, robot_toml=True, chunk_size=3000)
        damage_chunk(path, 2)
        err, error = io.StringIO(), None
        with contextlib.redirect_stderr(err):
            try:
                play.Player(path)
            except _mcap.McapError as e:
                error = e                    # con su traceback todavía vivo
        self.assertIn("CRC", str(error))
        self.assertEqual(err.getvalue(), "")
        self.assertIn(mapped(path), (False, None))
        os.remove(path)

    def test_errores_claros(self):
        with self.assertRaisesRegex(ValueError, "no tiene el topic /nada"):
            play.Player(self.path, ["/nada"])
        other = os.path.join(self.dir, "otro.mcap")
        w = _mcap.Writer(other, profile="x")
        cid = w.add_channel("/a", "json", w.add_schema("S", "jsonschema", b"{}"))
        w.add_message(cid, 1, 1, 0, b"{}")
        w.close()
        with self.assertRaisesRegex(ValueError, "no es una grabación de Agmen"):
            play.Player(other)


class TestComando(PlayCase):
    def env(self):
        return {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8"}

    def agmen(self, *args):
        return subprocess.run([sys.executable, "-m", "agmen", *args], env=self.env(), capture_output=True,
                              text=True, encoding="utf-8", timeout=60, check=False)

    def test_agmen_play(self):
        imu_sub = self.sub(wire.ImuSample, "/imu")
        p = subprocess.Popen([sys.executable, "-m", "agmen", "play", self.path, "/imu", "--rate", "2"],
                             env=self.env(), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                             encoding="utf-8")
        got = []
        until = time.monotonic() + 20
        while time.monotonic() < until and p.poll() is None:
            s = imu_sub.receive(0.05)
            if s is not None:
                got.append(s)
        _, err = p.communicate(timeout=30)
        self.assertEqual(p.returncode, 0, err)
        self.assertIn("▶ reproduciendo", err)
        self.assertIn("AGMEN_CLOCK=replay", err, "le dice a la gente cómo correr sus nodos")
        self.assertIn("⏹ 20 mensajes", err)
        self.assertGreater(len(got), 10)
        self.assertTrue(all(s.envelope.clock == wire.CLOCK_REPLAY for s in got))

    def test_agmen_play_con_un_chunk_danado(self):
        path = os.path.join(self.dir, "danada.mcap")
        make_recording(path, robot_toml=True, chunk_size=3000)
        damage_chunk(path, 2)
        r = self.agmen("play", path)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("CRC", r.stderr)
        self.assertNotIn("sigue abierta", r.stderr)

    def test_errores_del_comando(self):
        r = self.agmen("play", os.path.join(self.dir, "no-existe.mcap"))
        self.assertEqual(r.returncode, 1)
        self.assertIn("no existe", r.stderr)
        r = self.agmen("play", self.path, "/nada")
        self.assertEqual(r.returncode, 1)
        self.assertIn("no tiene el topic /nada (tiene: /camara, /imu)", r.stderr)
        os.environ["AGMEN_HUB"] = "127.0.0.1:9"        # nadie escucha ahí
        r = self.agmen("play", self.path)
        self.assertEqual(r.returncode, 1)
        self.assertIn("agmen run", r.stderr)

    def test_agmen_run_revisa_play_y_skip(self):
        toml = os.path.join(self.dir, "robot.toml")
        with open(toml, "w", encoding="utf-8") as f:
            f.write('[robot]\nname = "r"\n\n[[node]]\nname = "imu"\ncmd = "python -c pass"\n\n[hub]\nenabled = false\n'
                    '\n[web]\nenabled = false\n')
        r = self.agmen("run", toml, "--skip", "camara")
        self.assertEqual(r.returncode, 2)
        self.assertIn("--skip camara: no hay un nodo con ese nombre (hay: imu)", r.stderr)
        r = self.agmen("run", toml, "--play", os.path.join(self.dir, "no-existe.mcap"))
        self.assertEqual(r.returncode, 2)
        self.assertIn("error: --play: no existe", r.stderr)


class TestPlayConMachines(PlayCase):
    """agmen run --play con [[machine]] declaradas (RFC 0011 §3.4, parte 3a): los errores de la
    grabación salen ANTES de la consulta de red; si la red da error, el reproductor se cierra."""

    AJENA = "192.0.2.10"       # TEST-NET-1: nunca es esta computadora

    def setUp(self):
        super().setUp()
        # 3b: "otra computadora" = 127.0.0.1 con AGMEN_REMOTE_HOSTS y un puerto donde no escucha nadie
        # (agmen run intenta conectar y recibe "rechazada", sin esperar tiempos de red)
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.cerrado = s.getsockname()[1]
        self.AJENA = f"127.0.0.1:{self.cerrado}"
        self.toml = os.path.join(self.dir, "robot.toml")
        with open(self.toml, "w", encoding="utf-8") as f:
            f.write('[robot]\nname = "r"\n\n[[machine]]\nname = "robot"\nhost = "%s"\n\n'
                    '[[node]]\nname = "motor"\ncmd = "python -c pass"\nmachine = "robot"\n\n'
                    '[[node]]\nname = "ia"\ncmd = "python -c pass"\n\n[hub]\nenabled = false\n'
                    '\n[web]\nenabled = false\n' % self.AJENA)

    def run_cli(self, *args):
        from agmen import cli
        err, out = io.StringIO(), io.StringIO()
        env = {"AGMEN_REMOTE_HOSTS": "127.0.0.1", "AGMEN_CONFIG_DIR": os.path.join(self.dir, "cfg"),
               "AGMEN_AGENT_KEY": self.clave}
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(out), \
                mock.patch.dict(os.environ, env), mock.patch("sys.stdin", io.StringIO()):
            code = cli.main(["run", self.toml, "--no-browser", *args])
        return code, err.getvalue()

    clave = "kq3f-9xm2-7tdw"      # una clave cualquiera: nadie escucha, no llega a usarse

    def sin_red(self):
        return mock.patch("agmen.machines.place_machines", side_effect=AssertionError("consultó la red antes"))

    def test_play_que_no_existe(self):
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", os.path.join(self.dir, "noexiste.mcap"))
        self.assertEqual(code, 2)
        self.assertIn("error: --play: no existe", err)
        self.assertIn("noexiste.mcap", err)
        self.assertNotIn("corre en 'robot'", err)
        pm.assert_not_called()

    def test_topic_que_no_esta(self):
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", self.path, "--play-topic", "/nada")
        self.assertEqual(code, 2)
        self.assertIn("error: --play: la grabación no tiene el topic /nada (tiene: /camara, /imu)", err)
        pm.assert_not_called()

    def test_grabacion_que_no_es_de_agmen(self):
        otro = os.path.join(self.dir, "otro.mcap")
        w = _mcap.Writer(otro, profile="x")
        cid = w.add_channel("/a", "json", w.add_schema("S", "jsonschema", b"{}"))
        w.add_message(cid, 1, 1, 0, b"{}")
        w.close()
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", otro)
        self.assertEqual(code, 2)
        self.assertIn("error: --play: otro.mcap no es una grabación de Agmen", err)
        pm.assert_not_called()

    def test_archivo_sin_mensajes(self):
        vacio = os.path.join(self.dir, "vacio.mcap")
        w = _mcap.Writer(vacio, profile="agmen")
        w.add_channel("/imu", "agmen", w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode()))
        w.close()
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", vacio)
        self.assertEqual(code, 2)
        self.assertIn("error: --play: vacio.mcap no tiene mensajes que reproducir", err)
        pm.assert_not_called()

    def test_archivo_que_no_es_un_mcap(self):
        basura = os.path.join(self.dir, "basura.mcap")
        with open(basura, "wb") as f:
            f.write(b"esto no es un mcap" * 10)
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", basura)
        self.assertEqual(code, 2)
        self.assertIn("error: --play:", err)
        self.assertNotIn("Traceback", err)
        pm.assert_not_called()

    def test_play_bueno_y_nodo_remoto_cierra_el_reproductor(self):
        casos = []
        original = play.Player

        class Espia(original):
            def __init__(self, *a, **k):
                super().__init__(*a, **k)
                casos.append(self)

        hilos = {t.ident for t in threading.enumerate()}
        with mock.patch("agmen.play.Player", Espia):
            code, err = self.run_cli("--play", self.path)
        self.assertEqual(code, 2)
        self.assertIn(f"robot (127.0.0.1:{self.cerrado}) no contesta", err)     # llegó a intentar la conexión
        self.assertEqual(len(casos), 1, "el reproductor se crea una sola vez")
        r = casos[0].reader
        self.assertTrue(r._file is None or r._file.closed, "el archivo de la grabación quedó abierto")
        self.assertEqual({t.ident for t in threading.enumerate()} - hilos, set(), "quedaron hilos")
        self.assertFalse(casos[0]._thread and casos[0]._thread.is_alive())
        if os.path.isdir("/proc/self/fd"):
            abiertos = [os.readlink(f"/proc/self/fd/{fd}") for fd in os.listdir("/proc/self/fd")
                        if os.path.exists(f"/proc/self/fd/{fd}")]
            self.assertFalse([a for a in abiertos if a.endswith("vuelta.mcap")], abiertos)

    def test_play_bueno_llama_a_stop_una_vez_en_el_error_de_red(self):
        with mock.patch.object(play.Player, "stop", autospec=True, side_effect=play.Player.stop) as st:
            code, _ = self.run_cli("--play", self.path)
        self.assertEqual(code, 2)
        st.assert_called_once()

    def test_play_bueno_y_sin_clave_tambien_cierra_el_reproductor(self):
        # el error de "no tengo la clave" sale despues de abrir la grabacion y antes de conectar: se cierra
        casos = []
        original = play.Player

        class Espia(original):
            def __init__(self, *a, **k):
                super().__init__(*a, **k)
                casos.append(self)

        self.clave = ""
        hilos = {t.ident for t in threading.enumerate()}
        with mock.patch("agmen.play.Player", Espia):
            code, err = self.run_cli("--play", self.path)
        self.assertEqual(code, 2)
        self.assertIn("no tengo la clave de agmen agent en 'robot'", err)
        self.assertEqual(len(casos), 1)
        self.assertTrue(casos[0].reader._file is None or casos[0].reader._file.closed)
        self.assertEqual({t.ident for t in threading.enumerate()} - hilos, set())

    def test_el_orden_con_dns_colgado_no_espera_por_un_error_de_play(self):
        liberar = threading.Event()

        def colgado(*a, **k):
            liberar.wait(30)
            raise OSError

        text = Path(self.toml).read_text(encoding="utf-8").replace(self.AJENA, "robot.local")
        Path(self.toml).write_text(text, encoding="utf-8")
        try:
            with mock.patch("socket.getaddrinfo", colgado):
                t0 = time.monotonic()
                code, err = self.run_cli("--play", os.path.join(self.dir, "noexiste.mcap"))
                dt = time.monotonic() - t0
        finally:
            liberar.set()
        self.assertEqual(code, 2)
        self.assertIn("error: --play: no existe", err)
        self.assertLess(dt, 1.0)

    def test_sin_machine_play_se_comporta_como_antes(self):
        # sin [[machine]] el reproductor se crea una vez, con out=, y la red no se consulta
        with open(self.toml, "w", encoding="utf-8") as f:
            f.write('[robot]\nname = "r"\n\n[[node]]\nname = "ia"\ncmd = "python -c pass"\n\n'
                    '[hub]\nenabled = false\n\n[web]\nenabled = false\n')
        with self.sin_red() as pm:
            code, err = self.run_cli("--play", os.path.join(self.dir, "noexiste.mcap"))
        self.assertEqual(code, 2)
        self.assertIn("error: --play: no existe", err)
        pm.assert_not_called()
        casos = []
        original = play.Player

        class Espia(original):
            def __init__(self, *a, **k):
                super().__init__(*a, **k)
                casos.append(k)
                raise ValueError("para aquí")      # lo que importa es cómo se construye

        with mock.patch("agmen.play.Player", Espia):
            code, err = self.run_cli("--play", self.path)
        self.assertEqual(code, 2)
        self.assertEqual(len(casos), 1)
        self.assertIn("out", casos[0], "sin [[machine]] el reproductor se crea con out= como siempre")
        self.assertIn("error: --play: para aquí", err)


ECO = """\
import time

import agmen
from agmen import clock, wire

clock.mode()                      # en replay, empieza a escuchar /clock desde ya
sub = agmen.Subscriber(wire.ImuSample, "/imu")
visto = False
try:
    while True:
        s = sub.receive(1.0)
        if s is None:
            continue
        if not visto:
            fin = time.monotonic() + 5.0
            while not clock.state().received and time.monotonic() < fin:
                time.sleep(0.02)
            print(f"ECO modo={clock.mode()} sobre={s.envelope.clock} reloj_recibido={clock.state().received}",
                  flush=True)
            visto = True
except KeyboardInterrupt:
    pass
"""


class TestPlayConMachinesDePuntaAPunta(PlayCase):
    """agmen run --play con [[machine]] SIN error, como subproceso real: el reproductor arranca, se publica
    /clock, el nodo recibe la grabación y se detiene con código 0 (con y sin panel). Lo que no se probaba:
    el camino sin error (93eecbb dejó el reproductor sin arrancar y ninguna prueba lo vio)."""

    MALO = ("Traceback", "AttributeError", "UnboundLocalError", "NameError")

    def setUp(self):
        super().setUp()
        self.path = os.path.join(self.dir, "vuelta.mcap")
        make_recording(self.path, 100)          # 5 s: da tiempo a que el nodo arranque y se suscriba
        self.eco = os.path.join(self.dir, "eco.py")
        with open(self.eco, "w", encoding="utf-8") as f:
            f.write(ECO)
        self.toml = os.path.join(self.dir, "robot.toml")

    def robot(self, con_machine: bool) -> None:
        m = '[[machine]]\nname = "robot"\nhost = "127.0.0.1"\n\n' if con_machine else ""
        mach = 'machine = "robot"\n' if con_machine else ""
        with open(self.toml, "w", encoding="utf-8") as f:
            f.write('[robot]\nname = "r"\n\n' + m
                    + f"[[node]]\nname = 'eco'\ncmd = ['python', '{self.eco}']\n{mach}\n"
                    + "[hub]\nenabled = false\n")      # el hub es el de la prueba (AGMEN_HUB)

    def env(self):
        return {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1"}

    def corre(self, *args, esperar="ECO modo=", seg=45.0):
        kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        p = subprocess.Popen([sys.executable, "-m", "agmen", "run", self.toml, "--no-browser", *args],
                             env=self.env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", **kw)
        lines = []
        reader = threading.Thread(target=lambda: lines.extend(iter(p.stdout.readline, "")), daemon=True)
        reader.start()
        end = time.monotonic() + seg
        while time.monotonic() < end and p.poll() is None and esperar not in "".join(lines):
            time.sleep(0.1)
        time.sleep(0.7)
        if p.poll() is None:
            p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
        try:
            p.wait(30)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        reader.join(5)
        p.stdout.close()
        return p.returncode, "".join(lines)

    def revisa(self, code, out):
        self.assertEqual(code, 0, out)
        for malo in self.MALO:
            self.assertNotIn(malo, out)
        self.assertIn("reloj: reproducción de", out, "el reproductor no arrancó")
        self.assertIn("vuelta.mcap", out)
        if self.con_machine:
            self.assertIn("127.0.0.1): es esta computadora; sus nodos corren aquí (eco)", out)
        self.assertIn("ECO modo=replay sobre=%d reloj_recibido=True" % wire.CLOCK_REPLAY, out,
                      "el nodo no recibió la grabación con /clock")
        self.assertIn("todo arrancado", out)
        self.assertIn("listo", out)

    def test_play_con_machine_sin_panel(self):
        self.con_machine = True
        self.robot(True)
        code, out = self.corre("--no-web", "--play", self.path)
        self.revisa(code, out)

    def test_play_con_machine_con_panel(self):
        self.con_machine = True
        self.robot(True)
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            puerto = s.getsockname()[1]
        code, out = self.corre("--http", f"127.0.0.1:{puerto}", "--play", self.path)
        self.revisa(code, out)
        self.assertIn(f"panel web: http://127.0.0.1:{puerto}", out)

    def lineas(self, out):
        """Las líneas propias de agmen run, sin tiempos, PIDs ni conteos, sin las de [[machine]]."""
        res = set()
        for ln in out.splitlines():
            if not ln.startswith("agmen"):
                continue
            if "es esta computadora" in ln or "sin machine" in ln:
                continue
            ln = re.sub(r"[0-9a-f]{16,}", "T", ln)
            res.add(re.sub(r"\d+", "N", ln))
        return res

    def test_las_mismas_lineas_con_y_sin_machine(self):
        self.con_machine = True
        self.robot(True)
        c1, con = self.corre("--no-web", "--play", self.path)
        self.revisa(c1, con)
        self.con_machine = False
        self.robot(False)
        c2, sin = self.corre("--no-web", "--play", self.path)
        self.revisa(c2, sin)
        self.assertEqual(self.lineas(con), self.lineas(sin))
        self.assertIn("es esta computadora", con)
        self.assertNotIn("es esta computadora", sin)


NODO = """\
import os, sys, time
print(f"ARRANCO {sys.argv[1]} reloj={os.environ.get('AGMEN_CLOCK', '-')}", flush=True)
time.sleep(120)
"""


class TestPerfilesEnLaLineaDeComandos(PlayCase):
    """agmen run --profile / --sim / --play con perfiles (RFC 0011 §3.2): códigos de salida,
    avisos y qué nodos corren de verdad (subprocesos, sin hub ni panel)."""

    def setUp(self):
        super().setUp()
        self.toml = os.path.join(self.dir, "robot.toml")
        with open(os.path.join(self.dir, "nodo.py"), "w", encoding="utf-8") as f:
            f.write(NODO)
        self.write(self.robot())

    def robot(self, extra="", hub=False):
        nodo = os.path.join(self.dir, "nodo.py")

        def node(name, profile=None):
            prof = f"profile = \"{profile}\"\n" if profile else ""
            return f"[[node]]\nname = \"{name}\"\n{prof}cmd = ['python', '{nodo}', '{name}']\n\n"

        return ('[robot]\nname = "r"\n\n' + node("imu", "real") + node("motor", "real") + node("mundo", "sim")
                + node("cerebro") + f"[hub]\nenabled = {str(hub).lower()}\n\n[web]\nenabled = false\n" + extra)

    def write(self, text):
        with open(self.toml, "w", encoding="utf-8") as f:
            f.write(text)

    def env(self):
        return {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1"}

    def agmen(self, *args):
        return subprocess.run([sys.executable, "-m", "agmen", *args], env=self.env(), capture_output=True,
                              text=True, encoding="utf-8", timeout=60, check=False)

    def corre(self, *args, esperar=("ARRANCO cerebro",), seg=30.0):
        """agmen run en vivo hasta que aparezcan los textos de `esperar`; Ctrl+C. Devuelve (código, salida)."""
        kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        p = subprocess.Popen([sys.executable, "-m", "agmen", "run", self.toml, "--no-browser", *args],
                             env=self.env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", **kw)
        lines = []
        reader = threading.Thread(target=lambda: lines.extend(iter(p.stdout.readline, "")), daemon=True)
        reader.start()
        end = time.monotonic() + seg
        while time.monotonic() < end and p.poll() is None:
            text = "".join(lines)
            if all(w in text for w in esperar) and "todo arrancado" in text:
                break
            time.sleep(0.1)
        time.sleep(0.7)   # que se vea si arranca algo que no debía
        if p.poll() is None:
            p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
        try:
            p.wait(30)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        reader.join(5)
        p.stdout.close()
        return p.returncode, "".join(lines)

    # --- errores: código 2 y qué hacer
    def test_sim_con_otro_profile_es_error(self):
        r = self.agmen("run", self.toml, "--sim", "--profile", "real")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("--sim", r.stderr)
        self.assertIn("--profile real", r.stderr)
        self.assertNotIn("Traceback", r.stderr)

    def test_sim_con_profile_sim_es_lo_mismo_y_no_es_error(self):
        code, out = self.corre("--sim", "--profile", "sim")
        self.assertEqual(code, 0, out)
        self.assertIn("ARRANCO mundo", out)

    def test_play_con_sim_es_error(self):
        for flags in (["--sim"], ["--profile", "sim"]):
            r = self.agmen("run", self.toml, "--play", self.path, *flags)
            self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
            # F: nombra lo que el usuario escribió, no la otra forma
            escrito, otro = ("--sim", "--profile sim") if flags == ["--sim"] else ("--profile sim", "--sim")
            self.assertIn(f"y {escrito} corre el simulador", r.stderr)
            self.assertNotIn(f"y {otro} corre el simulador", r.stderr)
            self.assertIn("los dos quieren mandar el reloj", r.stderr)
            self.assertIn("Elige uno", r.stderr)

    def test_perfil_replay_sin_play_es_error(self):
        r = self.agmen("run", self.toml, "--profile", "replay")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("--play", r.stderr)
        self.assertNotIn("ARRANCO", r.stdout)
        # y también si lo dice el robot.toml
        self.write(self.robot().replace('name = "r"\n', 'name = "r"\nprofile = "replay"\n', 1))
        r = self.agmen("run", self.toml)
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("--play", r.stderr)

    def test_perfil_desconocido_sugiere(self):
        r = self.agmen("run", self.toml, "--profile", "siim")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("error en", r.stderr)
        self.assertIn("el perfil 'siim' no existe", r.stderr)
        self.assertIn("¿Quisiste decir 'sim'?", r.stderr)
        r = self.agmen("run", self.toml, "--profile", "")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertNotIn("Traceback", r.stderr)

    def test_perfil_desconocido_en_el_robot_toml(self):
        self.write(self.robot().replace('name = "r"\n', 'name = "r"\nprofile = "siim"\n', 1))
        r = self.agmen("run", self.toml)
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("[robot] profile = 'siim'", r.stderr)
        self.assertIn("¿Quisiste decir 'sim'?", r.stderr)

    def test_skip_de_un_nodo_que_no_existe_sigue_siendo_error(self):
        r = self.agmen("run", self.toml, "--sim", "--skip", "camara")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("--skip camara: no hay un nodo con ese nombre", r.stderr)

    def test_nodo_hub_en_otro_perfil_es_error(self):
        nodo = os.path.join(self.dir, "nodo.py")
        self.write(self.robot(hub=True) + f"\n[[node]]\nname = \"hub\"\nprofile = \"real\"\n"
                   f"cmd = ['python', '{nodo}', 'hub']\n")
        for flags in (("--sim",), ("--play", self.path)):   # el nodo 'hub' es del perfil real
            r = self.agmen("run", self.toml, *flags)
            self.assertEqual(r.returncode, 2, f"{flags}: {r.stdout}{r.stderr}")
            self.assertIn("'hub'", r.stderr)

    # --- avisos y qué corre
    def test_sin_banderas_corre_real_y_no_dice_nada_del_perfil_si_no_falta_nadie(self):
        code, out = self.corre(esperar=("ARRANCO imu", "ARRANCO motor", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO mundo", out)
        self.assertIn("perfil real", out, "hay un nodo de otro perfil: sí se dice")
        self.assertIn("no corren: mundo (perfil sim)", out)
        self.assertIn("reloj real", out)

    def test_sin_perfiles_la_salida_es_la_de_siempre(self):
        nodo = os.path.join(self.dir, "nodo.py")
        self.write(f'[robot]\nname = "r"\n\n[[node]]\nname = "cerebro"\ncmd = [\'python\', \'{nodo}\', \'cerebro\']\n\n'
                   f'[hub]\nenabled = false\n\n[web]\nenabled = false\n')
        code, out = self.corre()
        self.assertEqual(code, 0, out)
        self.assertNotIn("perfil", out, "sin perfiles y sin banderas no sale la línea del perfil")
        self.assertIn("ARRANCO cerebro reloj=real", out)

    def test_sim_corre_mundo_y_nunca_el_hardware(self):
        code, out = self.corre("--sim", esperar=("ARRANCO mundo", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO imu", out)
        self.assertNotIn("ARRANCO motor", out)
        self.assertRegex(out, r"agmen\s+│ perfil sim · reloj de simulación \(×1\) · no corren: imu, motor \(perfil real\)")
        self.assertIn("ARRANCO mundo reloj=sim", out, "el reloj de simulación sin escribir [clock]")
        self.assertIn("ARRANCO cerebro reloj=sim", out)

    def test_un_nombre_que_si_corre_no_sale_en_no_corren(self):
        """Dos nodos (o un nodo y un mux) con el mismo nombre en perfiles distintos: el que corre, corre."""
        def nodo(name, profile=None):
            return (f'[[node]]\nname = "{name}"\ncmd = "x"\n' + (f'profile = "{profile}"\n' if profile else "") + "\n")

        mux = ('[[mux]]\nname = "ruedas"\noutput = "127.0.0.1:7500"\nprofile = "sim"\n'
               '[[mux.input]]\nname = "a"\nlisten = "127.0.0.1:7510"\npriority = 1\n\n')
        puentes = nodo("puente", "real") + nodo("puente", "sim")
        sim, real = "perfil sim · reloj de simulación (×1)", "perfil real · reloj real"
        for texto, perfil, linea in (
                (puentes, "sim", sim),
                (puentes, "real", real),
                (puentes + nodo("motor", "real"), "sim", sim + " · no corren: motor (perfil real)"),
                (puentes, "replay", "perfil replay · reloj real · no corren: puente (perfil real), puente (perfil sim)"),
                (nodo("ruedas", "real") + mux, "sim", sim),
                (nodo("ruedas", "real") + mux, "real", real)):
            with self.subTest(texto=texto, perfil=perfil):
                self.write('[robot]\nname = "r"\n\n' + texto)
                config = load_config(self.toml, perfil)
                antes = list(config.skipped)
                self.assertEqual(_profile_line(config, False), linea)
                self.assertEqual(config.skipped, antes, "config.skipped lo usan otros: no cambia")

    def test_skip_de_un_nombre_que_tambien_es_de_otro_perfil(self):
        nodo = os.path.join(self.dir, "nodo.py")
        self.write(self.robot() + "".join(f"\n[[node]]\nname = \"puente\"\nprofile = \"{p}\"\n"
                                          f"cmd = ['python', '{nodo}', 'puente-{p}']\n" for p in ("real", "sim")))
        code, out = self.corre("--sim", "--skip", "puente", esperar=("ARRANCO mundo", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO puente", out)
        self.assertNotIn("no hace falta", out, "el puente de sim sí corre: --skip sí hizo falta")
        self.assertRegex(out, r"no corren: imu, motor \(perfil real\)\n")

    def test_profile_sim_es_igual_que_sim(self):
        code, out = self.corre("--profile", "sim", esperar=("ARRANCO mundo",))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO imu", out)
        self.assertIn("perfil sim · reloj de simulación", out)

    def test_skip_de_otro_perfil_no_es_error_y_avisa(self):
        code, out = self.corre("--sim", "--skip", "imu", esperar=("ARRANCO mundo",))
        self.assertEqual(code, 0, out)
        self.assertIn("--skip imu: no hace falta, 'imu' es del perfil real y no corre en el perfil 'sim'", out)
        self.assertNotIn("ARRANCO imu", out)

    def test_skip_de_un_nodo_que_corre_sigue_como_siempre(self):
        code, out = self.corre("--sim", "--skip", "mundo", esperar=("ARRANCO cerebro",))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO mundo", out)
        self.assertNotIn("no hace falta", out)

    def test_play_sin_profile_usa_replay(self):
        code, out = self.corre("--play", self.path, esperar=("ARRANCO cerebro",))
        self.assertEqual(code, 0, out)
        self.assertIn("perfil replay · reloj de la grabación", out)
        self.assertIn("no corren: imu, motor (perfil real), mundo (perfil sim)", out)
        self.assertNotIn("ARRANCO imu", out)
        self.assertNotIn("ARRANCO motor", out)
        self.assertNotIn("ARRANCO mundo", out)
        self.assertIn("ARRANCO cerebro reloj=replay", out)

    def test_play_con_profile_real_corre_los_real_con_el_reloj_de_la_grabacion(self):
        code, out = self.corre("--play", self.path, "--profile", "real",
                               esperar=("ARRANCO imu", "ARRANCO motor", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertNotIn("ARRANCO mundo", out)
        self.assertIn("ARRANCO imu reloj=replay", out)
        self.assertIn("ARRANCO motor reloj=replay", out)
        self.assertIn("perfil real · reloj de la grabación", out)

    # --- tercera ronda: A (aviso de nodos real con --play), C (perfil mal escrito), E (gramática)
    AVISO_REAL = "⚠ corren nodos del perfil real con el reloj de la grabación"

    def robot_mesa(self):
        nodo = os.path.join(self.dir, "nodo.py")
        return ('[robot]\nname = "r"\n\n'
                + "".join(f"[[node]]\nname = \"{n}\"\nprofile = {p}\ncmd = ['python', '{nodo}', '{n}']\n\n"
                          for n, p in (("imu", '"real"'), ("motor", '["real", "mesa"]'), ("cerebro", '"mesa"')))
                + '[hub]\nenabled = false\n\n[web]\nenabled = false\n')

    def test_play_siempre_dice_la_linea_del_perfil_y_con_real_avisa(self):
        code, out = self.corre("--play", self.path, "--profile", "real",
                               esperar=("ARRANCO imu", "ARRANCO motor", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertRegex(out, r"perfil real · reloj de la grabación")
        self.assertIn(self.AVISO_REAL + ": imu, motor.", out)

    def test_play_sin_nodos_fuera_igual_dice_la_linea(self):
        # robot sin perfiles: --play --profile real no deja nodos fuera, y la línea sale igual (A.1)
        nodo = os.path.join(self.dir, "nodo.py")
        self.write(f'[robot]\nname = "r"\n\n[[node]]\nname = "cerebro"\ncmd = [\'python\', \'{nodo}\', \'cerebro\']\n\n'
                   f'[hub]\nenabled = false\n\n[web]\nenabled = false\n')
        code, out = self.corre("--play", self.path, "--profile", "real")
        self.assertEqual(code, 0, out)
        self.assertRegex(out, r"perfil real · reloj de la grabación")
        self.assertNotIn(self.AVISO_REAL, out, "ningún nodo declara profile real")

    def test_play_solo_no_avisa_de_nodos_real(self):
        code, out = self.corre("--play", self.path)
        self.assertEqual(code, 0, out)
        self.assertIn("perfil replay · reloj de la grabación", out)
        self.assertNotIn("⚠ corren nodos", out)

    def test_play_con_skip_no_lista_los_quitados(self):
        code, out = self.corre("--play", self.path, "--profile", "real", "--skip", "imu",
                               esperar=("ARRANCO motor", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertIn(self.AVISO_REAL + ": motor.", out)
        self.assertNotIn("ARRANCO imu", out)

    def test_play_con_skip_de_todos_los_real_no_avisa(self):
        code, out = self.corre("--play", self.path, "--profile", "real", "--skip", "imu", "--skip", "motor",
                               esperar=("ARRANCO cerebro",))
        self.assertEqual(code, 0, out)
        self.assertNotIn("⚠ corren nodos", out)

    def test_play_con_perfil_mesa_avisa_si_un_nodo_incluye_real(self):
        self.write(self.robot_mesa())
        code, out = self.corre("--play", self.path, "--profile", "mesa",
                               esperar=("ARRANCO motor", "ARRANCO cerebro"))
        self.assertEqual(code, 0, out)
        self.assertIn(self.AVISO_REAL + ": motor.", out)
        self.assertNotIn("ARRANCO imu", out)

    def test_play_con_perfil_mesa_sin_nodos_real_no_avisa(self):
        self.write(self.robot_mesa().replace('profile = ["real", "mesa"]', 'profile = "mesa"'))
        code, out = self.corre("--play", self.path, "--profile", "mesa", esperar=("ARRANCO motor",))
        self.assertEqual(code, 0, out)
        self.assertNotIn("⚠ corren nodos", out)

    def test_perfil_mal_escrito_avisa_en_la_terminal_sin_ser_error(self):
        self.write(self.robot() + "\n[[node]]\nname = \"extra\"\nprofile = \"rael\"\n"
                   f"cmd = ['python', '{os.path.join(self.dir, 'nodo.py')}', 'extra']\n")
        for flags in ((), ("--sim",)):   # sale sea cual sea el perfil activo
            code, out = self.corre(*flags)
            self.assertEqual(code, 0, out)
            self.assertRegex(out, r"⚠ \[\[node\]\] 'extra'.*rael.*¿Quisiste decir 'real'\?")
            self.assertNotIn("ARRANCO extra", out)

    def test_perfil_inventado_normal_no_avisa(self):
        self.write(self.robot_mesa())
        code, out = self.corre("--profile", "mesa", esperar=("ARRANCO cerebro",))
        self.assertEqual(code, 0, out)
        self.assertNotIn("Quisiste decir", out)

    def test_skip_gramatica_singular_y_plural(self):
        self.write(self.robot_mesa() + "\n[[node]]\nname = \"mundo\"\nprofile = \"sim\"\n"
                   f"cmd = ['python', '{os.path.join(self.dir, 'nodo.py')}', 'mundo']\n")
        code, out = self.corre("--sim", "--skip", "motor", esperar=("ARRANCO mundo",))
        self.assertEqual(code, 0, out)
        self.assertIn("--skip motor: no hace falta, 'motor' es de los perfiles real, mesa y no corre en el perfil 'sim'", out)
        code, out = self.corre("--sim", "--skip", "imu", esperar=("ARRANCO mundo",))
        self.assertIn("--skip imu: no hace falta, 'imu' es del perfil real y no corre en el perfil 'sim'", out)
        self.assertNotIn("de los perfil real", out)


class TestRelojReplay(unittest.TestCase):
    def tearDown(self):
        clock.configure(clock.REAL)

    def test_modo_replay(self):
        clock.configure(clock.REPLAY, stepped=False, listen=False)
        self.assertEqual(clock.mode(), "replay")
        self.assertEqual(clock.domain(), wire.CLOCK_REPLAY)
        self.assertEqual(clock.mode_name(), "reproducción")
        clock.update(clock.Clock(t=T0, speed=2.0))
        time.sleep(0.05)
        t = clock.now_ns()
        self.assertGreater(t, T0 + 60_000_000)
        self.assertLess(t, T0 + 1_000_000_000)
        clock.update(clock.Clock(t=T0, speed=1.0, paused=True))
        self.assertGreaterEqual(clock.now_ns(), t, "nunca hacia atrás")

    def test_el_servidor_de_reloj_solo_salta_hacia_adelante(self):
        srv = clock.ClockServer(mode=clock.REPLAY, t=T0, publish=False)
        try:
            srv.seek(T0 + 5_000_000_000)
            self.assertGreaterEqual(srv.now(), T0 + 5_000_000_000)
            srv.seek(T0)
            self.assertGreaterEqual(srv.now(), T0 + 5_000_000_000)
            self.assertEqual(srv.info()["mode"], "replay")
        finally:
            srv.close()


class TestRelojDetenido(unittest.TestCase):
    """ClockServer.held(): no poder publicar /clock no es un error suyo, y nunca se queda detenido."""

    def setUp(self):
        self.addCleanup(clock.configure, clock.REAL)
        self.srv = clock.ClockServer(mode=clock.REPLAY, t=T0, publish=False)
        self.addCleanup(self.srv.close)

    def test_no_poder_publicar_no_lanza(self):
        for error in (wire.HubRejected("el hub rechazó publicar en '/clock'"), OSError("sin red")):
            with self.subTest(error=error):
                self.srv._pub = mock.Mock(**{"publish.side_effect": error})
                with self.srv.held():
                    self.assertTrue(self.srv._held)
                self.assertFalse(self.srv._held)
                self.assertEqual(self.srv._pub.publish.call_count, 2)
                with self.assertRaises(type(error)):      # lo que pide el usuario sí lo sigue diciendo
                    self.srv.pause()
                self.srv._pub = None

    def test_un_error_que_no_es_de_publicar_si_sale_y_no_queda_detenido(self):
        with mock.patch.object(clock, "update", side_effect=ValueError("otra cosa")):
            with self.assertRaisesRegex(ValueError, "otra cosa"):
                with self.srv.held():
                    self.fail("no debió entrar")
        self.assertFalse(self.srv._held)

    def test_un_fallo_al_soltar_no_tapa_el_error_del_with(self):
        with self.assertRaisesRegex(KeyError, "el de adentro"):
            with self.srv.held():
                parche = mock.patch.object(clock, "update", side_effect=ValueError("al soltar"))
                parche.start()
                self.addCleanup(parche.stop)
                raise KeyError("el de adentro")
        self.assertFalse(self.srv._held)


# --- --play sobre un topic de [[joints]] (RFC 0013 D6 = d): la reproducción declara la lista -------------------------

NOMBRES3 = ("cadera", "rodilla", "tobillo")


def grabacion_de_patas(path: str, n: int = 40, topic: str = "/patas/cmd") -> None:
    """Una grabación con JointCommand[3] en `topic`, uno cada 50 ms (como la de una política)."""
    from agmen.msgs import JointCommand

    T = JointCommand[3]
    w = _mcap.Writer(path, profile="agmen")
    ch = w.add_channel(topic, "agmen", w.add_schema("JointCommand", "agmen", T.SCHEMA_TEXT.encode()))
    for i in range(n):
        t = T0 + i * STEP
        m = T()
        m.position, m.kp, m.kd = [float(i)] * 3, [1.0] * 3, [0.1] * 3
        w.add_message(ch, t, t, i, wire.encode(m, i, t, t, topic=topic, source_id=0x3333, clock=wire.CLOCK_REAL))
    w.close()


class TestPlayConNombres(unittest.TestCase):
    """Player(names=...) con un hub que exige la lista (require_names): llega y el hub no se queja."""

    def setUp(self):
        from agmen.msgs import JointCommand

        self.T = JointCommand[3]
        self.dir = tempfile.mkdtemp()
        self.addCleanup(lambda: __import__("shutil").rmtree(self.dir, ignore_errors=True))
        self.path = os.path.join(self.dir, "patas.mcap")
        grabacion_de_patas(self.path)
        self.log: list[str] = []
        self.hub = hubmod.Hub("127.0.0.1:0", log=self.log.append,
                              joints=[hubmod.JointNames("/patas/cmd", NOMBRES3, True)])
        parar = threading.Event()
        threading.Thread(target=self.hub.serve, args=(parar,), daemon=True).start()
        self.addCleanup(parar.set)
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{self.hub.sock.getsockname()[1]}"})
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(clock.configure, clock.REAL)

    def reproducir(self, names) -> int:
        sub = agmen.Subscriber(self.T, "/patas/cmd")
        self.addCleanup(sub.close)
        p = play.Player(self.path, quiet=True, names=names)
        p.start()
        got = []
        until = time.monotonic() + 4
        while time.monotonic() < until and not p.wait(0):
            s = sub.receive(0.05)
            if s is not None:
                got.append(s)
        p.stop()
        return len(got)

    def test_con_la_lista_llega_y_el_hub_no_rechaza_ni_avisa(self):
        self.assertGreater(self.reproducir({"/patas/cmd": NOMBRES3}), 10, self.log)
        texto = "\n".join(self.log)
        self.assertNotIn("rechaz", texto)
        self.assertNotIn("sin declarar su lista de nombres", texto)

    def test_sin_la_lista_el_hub_la_exige_y_no_llega(self):
        """(El contraste: sin names, como antes, require_names deja fuera a la reproducción.)"""
        self.assertEqual(self.reproducir(None), 0, self.log)

    def test_dice_una_vez_que_declara_la_lista_de_hoy(self):
        """La grabación no guarda la lista con que se grabó: al empezar, se dice una vez por topic con lista que se
        declara la de robot.toml y que no se revisa contra la de cuando se grabó. Sin lista (o con otro número de
        articulaciones), no se dice nada."""
        aviso = ("[agmen] ⚠ declaro en '/patas/cmd' la lista de robot.toml; la grabación no guarda la suya, así que no "
                 "se revisa que coincida con la de cuando se grabó")
        for names, veces in (({"/patas/cmd": NOMBRES3}, 1), (None, 0), ({"/patas/cmd": ("a", "b")}, 0)):
            with self.subTest(names=names):
                out = io.StringIO()
                p = play.Player(self.path, quiet=True, names=names, out=out)
                p.start()
                self.assertTrue(p.wait(10))
                p.stop()
                self.assertEqual(out.getvalue().count(aviso), veces, out.getvalue())

    def test_otro_numero_de_articulaciones_va_sin_lista(self):
        p = play.Player(self.path, quiet=True, names={"/patas/cmd": ("a", "b")})
        self.addCleanup(p.stop)
        p.start()
        self.assertTrue(until_true(lambda: p._pubs, 3))
        self.assertIsNone(next(iter(p._pubs.values())).names)


def until_true(cond, seg):
    end = time.monotonic() + seg
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return bool(cond())


LECTOR_PATAS = """
import time, agmen
from agmen.msgs import JointCommand
sub = agmen.Subscriber(JointCommand[3], "/patas/cmd")
end = time.monotonic() + 60
try:
    while time.monotonic() < end:
        if sub.receive(0.2) is not None:
            print("VISTO", flush=True)
            time.sleep(0.5)
except KeyboardInterrupt:
    pass
"""


class TestAgmenRunPlayConNombres(unittest.TestCase):
    """agmen run --play sobre el command de un [[joints]] con require_names: agmen run le pasa la lista al
    reproductor, la reproducción llega al nodo y el hub no rechaza ni avisa."""

    def test_llega_y_sin_aviso(self):
        d = tempfile.mkdtemp()
        self.addCleanup(lambda: __import__("shutil").rmtree(d, ignore_errors=True))
        grabacion_de_patas(os.path.join(d, "patas.mcap"), n=200)
        with open(os.path.join(d, "lector.py"), "w", encoding="utf-8") as f:
            f.write(LECTOR_PATAS)
        toml = os.path.join(d, "robot.toml")
        with open(toml, "w", encoding="utf-8") as f:
            f.write('[robot]\nname = "r"\n\n[[node]]\nname = "lector"\ncmd = ["python", "lector.py"]\n\n'
                    '[[joints]]\nname = "patas"\ncommand = "/patas/cmd"\nnames = ["cadera", "rodilla", "tobillo"]\n'
                    'require_names = true\n\n[web]\nenabled = false\n')
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        hub = f"127.0.0.1:{s.getsockname()[1]}"
        s.close()
        env = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
               "AGMEN_HUB": hub}
        kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        p = subprocess.Popen([sys.executable, "-m", "agmen", "run", toml, "--no-browser", "--play",
                              os.path.join(d, "patas.mcap")], env=env, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", cwd=d, **kw)
        lines: list[str] = []
        reader = threading.Thread(target=lambda: lines.extend(iter(p.stdout.readline, "")), daemon=True)
        reader.start()
        end = time.monotonic() + 40
        while time.monotonic() < end and p.poll() is None and "VISTO" not in "".join(lines):
            time.sleep(0.1)
        time.sleep(0.5)
        if p.poll() is None:
            p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
        try:
            p.wait(30)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        reader.join(5)
        p.stdout.close()
        out = "".join(lines)
        self.assertIn("VISTO", out)
        self.assertEqual(out.count("declaro en '/patas/cmd' la lista de robot.toml; la grabación no guarda la suya"),
                         1, out)
        self.assertNotIn("rechaz", out)
        self.assertNotIn("sin declarar su lista de nombres", out)
        self.assertNotIn("Traceback", out)


class TestPlaySueltoContraRequireNames(unittest.TestCase):
    """`agmen play` suelto (sin agmen run, sin lista) contra un hub con require_names: nunca fallar en silencio."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(lambda: __import__("shutil").rmtree(self.dir, ignore_errors=True))
        self.path = os.path.join(self.dir, "patas.mcap")
        grabacion_de_patas(self.path)
        self.log: list[str] = []
        self.hub = hubmod.Hub("127.0.0.1:0", log=self.log.append,
                              joints=[hubmod.JointNames("/patas/cmd", NOMBRES3, True)])
        parar = threading.Event()
        threading.Thread(target=self.hub.serve, args=(parar,), daemon=True).start()
        self.addCleanup(parar.set)
        self.addr = f"127.0.0.1:{self.hub.sock.getsockname()[1]}"

    def test_play_suelto_dice_el_rechazo_del_hub(self):
        """`agmen play` suelto contra un hub con require_names: dice (una vez, sin traceback) que el hub rechazó
        publicar en el topic y qué hacer (agmen run --play), no cuenta como reproducido lo rechazado y sale con 1."""
        env = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
               "AGMEN_HUB": self.addr}
        p = subprocess.run([sys.executable, "-m", "agmen", "play", self.path], env=env, capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=60, cwd=self.dir)
        salida = (p.stdout + p.stderr)
        # (que el hub rechaza lo prueba TestPlayConNombres.test_sin_la_lista_el_hub_la_exige_y_no_llega)
        dijo = ("rechaz" in salida.lower()) or ("require" in salida.lower())
        self.assertTrue(dijo, f"agmen play calló el rechazo del hub (rc={p.returncode}):\n{salida}")
        self.assertEqual(p.returncode, 1, salida)
        self.assertEqual(salida.count("el hub rechazó publicar en '/patas/cmd'"), 1, salida)
        self.assertIn("reproduce con agmen run robot.toml --play patas.mcap", salida)
        self.assertIn("⏹ 0 mensajes en", salida)
        self.assertIn("(40 rechazados por el hub en /patas/cmd)", salida)
        self.assertIn("no se reprodujo nada de /patas/cmd", salida)
        self.assertNotIn("Traceback", salida)

    def test_sin_names_la_linea_pub_es_la_de_siempre_byte_a_byte(self):
        """Sin [[joints]] (names=None o {}): el registro del reproductor no lleva `names`, ni con una tabla que no
        nombra ese topic, ni con otro número de articulaciones."""
        os.environ["AGMEN_HUB"] = self.addr
        self.addCleanup(os.environ.pop, "AGMEN_HUB", None)
        self.addCleanup(clock.configure, clock.REAL)
        for names in (None, {}, {"/otro/topic": NOMBRES3}, {"/patas/cmd": ("a", "b")}):
            with self.subTest(names=names):
                p = play.Player(self.path, quiet=True, names=names)
                p.start()
                self.assertTrue(until_true(lambda: any(x._link is not None for x in list(p._pubs.values())), 5))
                pub = next(x for x in list(p._pubs.values()) if x.topic == "/patas/cmd")
                self.assertIsNone(pub.names)
                self.assertNotIn(b"names", pub._link.beat_msg)
                p.stop()

    def test_player_suelto_tampoco_calla(self):
        """El Player desde Python (sin lista) contra require_names: dice el rechazo del hub una vez, sin error en
        stop(), y el resumen final no cuenta lo rechazado como reproducido."""
        os.environ["AGMEN_HUB"] = self.addr
        self.addCleanup(os.environ.pop, "AGMEN_HUB", None)
        self.addCleanup(clock.configure, clock.REAL)
        import contextlib
        import io
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            p = play.Player(self.path, quiet=False)
            p.start()
            p.wait(10)
            try:
                p.stop()
            except Exception as e:  # noqa: BLE001
                err.write(f"{type(e).__name__}: {e}")
        texto = out.getvalue() + err.getvalue()
        self.assertIsNone(p.error, texto)
        self.assertTrue("rechaz" in texto.lower() or "require" in texto.lower(),
                        f"Player calló el rechazo del hub:\n{texto}")
        self.assertEqual(texto.count("el hub rechazó publicar en '/patas/cmd'"), 1, texto)
        self.assertEqual(p.stats.messages, 0, texto)
        self.assertEqual(p.stats.rejected, {"/patas/cmd": 40}, texto)
        self.assertIn("⏹ terminó patas.mcap: 0 mensajes (40 rechazados por el hub en /patas/cmd)", texto)
        self.assertNotIn("Traceback", texto)


def grabacion_de_tres(path: str, n: int = 5) -> None:
    """Tres topics de ImuSample (/a, /b, /c), cada uno con su source_id: tres publicadores al reproducir."""
    w = _mcap.Writer(path, profile="agmen")
    sc = w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode())
    chs = [(w.add_channel(t, "agmen", sc), t, 0x4400 + k) for k, t in enumerate(("/a", "/b", "/c"))]
    for i in range(n):
        for k, (ch, topic, src) in enumerate(chs):
            t = T0 + i * STEP + k
            w.add_message(ch, t, t, i, wire.encode(imu(i), i, t, t, topic=topic, source_id=src, clock=wire.CLOCK_REAL))
    w.close()


def puerto_sin_hub() -> str:
    """Un puerto UDP de 127.0.0.1 donde no escucha nadie (para correr sin hub)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    addr = f"127.0.0.1:{s.getsockname()[1]}"
    s.close()
    return addr


class TestPlaySinRespuestaDelHub(unittest.TestCase):
    """La espera a la primera respuesta del hub es un solo presupuesto (~1 s) para toda la reproducción: sin hub no
    se espera por cada publicador, y lo mandado sin respuesta cuenta como reproducido; con un hub que acepta tarde,
    llega todo; con uno que rechaza tarde, lo mandado antes de su respuesta cuenta como rechazado."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(lambda: shutil.rmtree(self.dir, ignore_errors=True))
        self.addCleanup(clock.configure, clock.REAL)

    def _env(self, addr):
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": addr})
        p.start()
        self.addCleanup(p.stop)

    def test_sin_hub_tres_publicadores_no_suman_la_espera(self):
        path = os.path.join(self.dir, "tres.mcap")
        grabacion_de_tres(path)
        self._env(puerto_sin_hub())
        out = io.StringIO()
        with contextlib.redirect_stderr(io.StringIO()):     # (el aviso de "no hay un agmen hub", si alcanza a salir)
            t0 = time.monotonic()
            p = play.Player(path, out=out)
            p.start()
            self.assertTrue(p.wait(20), out.getvalue())
            publicadores = len(p._pubs)
            s = p.stop()
            dura = time.monotonic() - t0
        self.assertEqual(publicadores, 3)
        # Antes: 1 s más por cada publicador nuevo (3 × 1.1 s). Ahora: 0.1 s por publicador y un solo presupuesto de
        # ~1 s entre la espera del principio y la del final.
        self.assertLess(dura, 2.5, out.getvalue())
        self.assertEqual(s.messages, 15, out.getvalue())   # sin hub, cuentan como reproducidos (como siempre)
        self.assertEqual(s.topics, {"/a": 5, "/b": 5, "/c": 5})
        self.assertEqual(s.rejected, {})
        self.assertIn("⏹ terminó tres.mcap: 15 mensajes; el tiempo quedó en pausa al final de la grabación",
                      out.getvalue())
        self.assertNotIn("rechaz", out.getvalue())

    def _hub_tarde(self, espera: float | None = None, senal: threading.Event | None = None, joints=True):
        """Un hub (con require_names en /patas/cmd si `joints`) que empieza a contestar `espera` s después, o cuando
        se ponga `senal` (los registros esperan en su socket). Al terminar la prueba se cancela y se cierra."""
        req = [hubmod.JointNames("/patas/cmd", NOMBRES3, True)] if joints else None
        hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None, joints=req)
        parar = threading.Event()

        def servir():
            if senal is not None and not senal.wait(20):
                return
            threading.Thread(target=hub.serve, args=(parar,), daemon=True).start()

        if senal is not None:
            arranque = threading.Thread(target=servir, daemon=True)
            self.addCleanup(senal.set)           # (que el hilo que espera la señal no se quede colgado)
        else:
            arranque = threading.Timer(espera, servir)
            self.addCleanup(arranque.cancel)
        # addCleanup corre al revés: primero se cancela el arranque, luego se para y se cierra el hub (su socket).
        self.addCleanup(hub.close)
        self.addCleanup(parar.set)
        arranque.start()
        self._env(f"127.0.0.1:{hub.sock.getsockname()[1]}")
        return hub

    def _senal_al_mandar(self, n: int) -> threading.Event:
        """Un Event que se pone cuando el reproductor ya mandó (send_packet) `n` paquetes."""
        senal = threading.Event()
        original = play._ReplayPublisher.send_packet
        mandados = [0]

        def contar(pub, data):
            try:
                return original(pub, data)
            finally:
                mandados[0] += 1
                if mandados[0] >= n:
                    senal.set()

        parche = mock.patch.object(play._ReplayPublisher, "send_packet", contar)
        parche.start()
        self.addCleanup(parche.stop)
        return senal

    def test_hub_que_rechaza_tarde_los_conteos_no_cambian(self):
        """El hub contesta (rechaza) pronto (dentro de la espera común del principio), a media reproducción (vencida
        esa espera), o cuando la reproducción ya mandó todo (en la espera del final): lo mandado antes de su
        respuesta cuenta como rechazado, no como reproducido."""
        for n, espera in ((40, 0.5), (40, 1.2), (4, None)):
            with self.subTest(n=n, espera=espera):
                path = os.path.join(self.dir, f"patas{n}.mcap")
                grabacion_de_patas(path, n=n)
                senal = self._senal_al_mandar(n) if espera is None else None
                if senal is not None:
                    # El hub arranca cuando ya se mandó todo y contesta en la espera del final: se le da más
                    # margen que los 0.2-0.3 s de verdad (la del principio queda igual, 0.7 s), para que una
                    # máquina lenta no cambie el caso. La espera del final termina en cuanto el hub contesta.
                    for nombre, valor in (("_ESPERA_HUB", 3.7), ("_ESPERA_FINAL", 3.0)):
                        parche = mock.patch.object(play, nombre, valor)
                        parche.start()
                        self.addCleanup(parche.stop)
                self._hub_tarde(espera, senal)
                out = io.StringIO()
                p = play.Player(path, out=out)
                p.start()
                self.assertTrue(p.wait(20), out.getvalue())
                s = p.stop()
                if senal is not None:
                    self.assertTrue(senal.is_set(), out.getvalue())   # sí se mandó todo antes de que contestara
                self.assertEqual(s.messages, 0, out.getvalue())
                self.assertEqual(s.rejected, {"/patas/cmd": n}, out.getvalue())
                self.assertEqual(out.getvalue().count("el hub rechazó publicar en '/patas/cmd'"), 1, out.getvalue())
                self.assertIn(f"⏹ terminó patas{n}.mcap: 0 mensajes ({n} rechazados por el hub en /patas/cmd)",
                              out.getvalue())

    def test_hub_que_acepta_tarde_llega_todo(self):
        """El hub empieza a contestar (y acepta) a los 0.3–0.6 s, con un suscriptor: lo que se mandó llega, y lo
        reproducido es lo que llegó (antes, lo mandado antes de la respuesta del hub salía sin destino)."""
        from agmen.msgs import JointCommand

        for espera in (0.3, 0.6):
            with self.subTest(espera=espera):
                path = os.path.join(self.dir, f"acepta{espera}.mcap")
                grabacion_de_patas(path, n=40)
                self._hub_tarde(espera, joints=False)
                sub = agmen.Subscriber(JointCommand[3], "/patas/cmd")   # antes que el reproductor
                self.addCleanup(sub.close)
                out = io.StringIO()
                p = play.Player(path, out=out)
                p.start()
                got = []
                until = time.monotonic() + 20
                while time.monotonic() < until and len(got) < 40:
                    s = sub.receive(0.05)
                    if s is not None:
                        got.append(s)
                    elif p.wait(0):      # terminó: un segundo más para lo que venga en camino, y ya
                        until = min(until, time.monotonic() + 1.0)
                self.assertTrue(p.wait(20), out.getvalue())
                s = p.stop()
                self.assertEqual(s.rejected, {}, out.getvalue())
                self.assertEqual(s.messages, 40, out.getvalue())
                self.assertEqual(len(got), 40, out.getvalue())
                self.assertEqual([x.message.position[0] for x in got], [float(i) for i in range(40)])

    # --- mientras se espera al hub, el tiempo de la grabación se detiene (RFC 0013 §5.1, B7) ---

    def _patas(self, n: int) -> str:
        path = os.path.join(self.dir, f"patas{n}.mcap")
        grabacion_de_patas(path, n=n)
        return path

    def _presupuesto(self, total: float, final: float) -> None:
        for nombre, valor in (("_ESPERA_HUB", total), ("_ESPERA_FINAL", final)):
            parche = mock.patch.object(play, nombre, valor)
            parche.start()
            self.addCleanup(parche.stop)

    def _esperando(self, n: int = 20, **kw):
        """Un reproductor que está esperando la primera respuesta del hub: (reproductor, contesta, out). El hub no
        contesta hasta `contesta()`, que regresa cuando la espera ya terminó. Con un plazo de 15 s en vez de 0.8 s,
        para que una máquina lenta no cambie el caso."""
        self._presupuesto(15.2, 0.2)
        senal = threading.Event()
        self._hub_tarde(senal=senal, joints=False)
        out = io.StringIO()
        p = play.Player(self._patas(n), out=out, quiet=True, **kw)
        p.start()
        self.addCleanup(p.stop)
        self.assertTrue(until_true(lambda: p._pubs and p.clock._held, 10), "nunca esperó al hub")

        def contesta():
            senal.set()
            self.assertTrue(until_true(lambda: not p.clock._held, 10), "la espera no terminó")

        return p, contesta, out

    def test_hub_que_contesta_tarde_no_hay_rafaga(self):
        """El hub contesta a los ~0.6 s: llegan todos, y los primeros con los intervalos de la grabación."""
        from agmen.msgs import JointCommand

        self._presupuesto(5.2, 0.2)       # (que una máquina lenta no lo saque del plazo)
        path = self._patas(20)
        self._hub_tarde(0.6, joints=False)
        sub = agmen.Subscriber(JointCommand[3], "/patas/cmd")
        self.addCleanup(sub.close)
        out = io.StringIO()
        p = play.Player(path, out=out)
        self.addCleanup(p.stop)
        p.start()
        got = []
        until = time.monotonic() + 20
        while time.monotonic() < until and len(got) < 20:
            s = sub.receive(0.05)
            if s is not None:
                got.append((time.monotonic(), s.message.position[0]))
        self.assertEqual([x for _, x in got], [float(i) for i in range(20)], out.getvalue())
        # Grabados: 9 intervalos de 50 ms = 0.45 s. Con el tiempo corriendo durante la espera, los primeros 10 u 11
        # salían juntos (~0 s).
        self.assertGreater(got[9][0] - got[0][0], 0.25, [round(t - got[0][0], 3) for t, _ in got])
        self.assertTrue(p.wait(20))
        self.assertEqual(p.stats.unanswered, {}, out.getvalue())     # contestó a tiempo: sin aviso
        self.assertNotIn("⚠", out.getvalue())

    def test_el_reloj_se_detiene_en_la_espera_y_nunca_regresa(self):
        """/clock y la posición no avanzan durante la espera (y /clock lo dice, para que los nodos no sigan solos);
        después siguen donde quedaron, y /clock nunca va hacia atrás."""
        relojes = []
        original = clock.update

        def anota(m):
            relojes.append((m.t, m.paused))
            original(m)

        with mock.patch.object(clock, "update", anota):
            p, contesta, out = self._esperando()
            antes, desde = p.info(), len(relojes)
            time.sleep(0.4)
            despues, hasta = p.info(), len(relojes)
            self.assertEqual(despues["position"], antes["position"])
            # (los 0.1 s que espera el publicador de /clock al arrancar tampoco cuentan)
            self.assertLess(despues["position"], 0.09, "tampoco corrió antes de la espera")
            self.assertFalse(despues["paused"], "el panel enseña la pausa del usuario, y no la pidió")
            self.assertGreater(hasta, desde, "/clock sigue saliendo durante la espera")
            self.assertEqual(set(relojes[desde:hasta]), {(relojes[desde][0], True)})
            contesta()
            self.assertTrue(p.wait(20), out.getvalue())
        self.assertEqual(p.stats.messages, 20)
        self.assertGreaterEqual(p.info()["position"], 19 * 0.05)
        ts = [t for t, _ in relojes]
        self.assertEqual(ts, sorted(ts))

    def test_pausa_pedida_en_la_espera(self):
        p, contesta, out = self._esperando()
        p.pause()
        contesta()
        a = p.info()
        time.sleep(0.4)
        b = p.info()
        self.assertTrue(b["paused"])
        self.assertEqual(a["position"], b["position"])
        self.assertFalse(p.wait(0))
        p.resume()
        self.assertTrue(p.wait(20), out.getvalue())
        self.assertEqual(p.stats.messages, 20)

    def test_en_pausa_desde_antes_no_arranca_sola(self):
        p, contesta, out = self._esperando(paused=True)   # como agmen run --play: el primer mensaje sale en pausa
        contesta()
        time.sleep(0.4)
        self.assertTrue(p.info()["paused"])
        self.assertEqual(p.info()["position"], 0.0)
        self.assertFalse(p.wait(0))

    def test_reanudar_pedido_en_la_espera(self):
        p, contesta, out = self._esperando(paused=True)
        p.resume()
        time.sleep(0.2)
        self.assertEqual(p.info()["position"], 0.0, "reanudar no adelanta el tiempo: sigue esperando al hub")
        contesta()
        self.assertFalse(p.info()["paused"])
        self.assertTrue(p.wait(20), out.getvalue())
        self.assertEqual(p.stats.messages, 20)

    def test_velocidad_y_paso_pedidos_en_la_espera(self):
        p, contesta, out = self._esperando()
        antes = p.info()["position"]
        p.set_speed(4.0)
        p.step(0.2)                       # un paso: avanza 0.2 s y se queda en pausa, como siempre
        contesta()
        time.sleep(0.2)
        info = p.info()
        self.assertTrue(info["paused"])
        self.assertEqual(info["speed"], 4.0)
        self.assertAlmostEqual(info["position"], antes + 0.2, places=6)
        p.resume()
        self.assertTrue(p.wait(20), out.getvalue())
        self.assertEqual(p.stats.messages, 20)

    def test_stop_en_la_espera_sale_enseguida(self):
        p, _, out = self._esperando()
        t = time.monotonic()
        s = p.stop()
        self.assertLess(time.monotonic() - t, 5.0, "el plazo de esta prueba es de 15 s")
        self.assertEqual((s.messages, s.unanswered), (0, {}))
        self.assertEqual(out.getvalue(), "")

    # --- lo que salió antes de que el hub contestara, se dice (RFC 0013 §5.1, B6) ---

    AVISO = ("[agmen] ⚠ '{}': {} no haber llegado a nadie. Revisa que el hub (agmen run o agmen hub) esté corriendo "
             "y no esté saturado, y reproduce otra vez")

    def _avisos(self, out) -> list[str]:
        return [x for x in out.getvalue().splitlines() if "⚠" in x]

    def test_hub_que_contesta_despues_del_plazo_lo_dice(self):
        """El aviso lleva los que de verdad no llegaron: los que el suscriptor no recibió."""
        from agmen.msgs import JointCommand

        self._presupuesto(0.4, 0.2)
        path = self._patas(40)
        self._hub_tarde(senal=self._senal_al_mandar(5), joints=False)
        sub = agmen.Subscriber(JointCommand[3], "/patas/cmd")
        self.addCleanup(sub.close)
        out = io.StringIO()
        p = play.Player(path, out=out, quiet=True)
        self.addCleanup(p.stop)
        p.start()
        got = []
        until = time.monotonic() + 20
        while time.monotonic() < until:
            s = sub.receive(0.05)
            if s is not None:
                got.append(s.message.position[0])
            elif p.wait(0):
                until = min(until, time.monotonic() + 0.5)
        self.assertTrue(p.wait(0), out.getvalue())
        n = 40 - len(got)
        self.assertGreaterEqual(n, 5)
        self.assertLess(n, 40, "el hub sí contestó a media reproducción")
        self.assertEqual(got, [float(i) for i in range(n, 40)])
        self.assertEqual(p.stats.messages, 40)      # se siguen contando como reproducidos
        self.assertEqual(p.stats.unanswered, {"/patas/cmd": n})
        self.assertEqual(self._avisos(out), [self.AVISO.format(
            "/patas/cmd", f"{n} mensajes salieron antes de que el hub contestara y pueden")])

    def test_sin_hub_lo_dice_una_vez_por_topic_con_la_suma(self):
        path = os.path.join(self.dir, "fuentes.mcap")
        w = _mcap.Writer(path, profile="agmen")
        sc = w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode())
        chs = {t: w.add_channel(t, "agmen", sc) for t in ("/a", "/b")}
        # /a con dos fuentes (3 + 2 mensajes) y /b con un solo mensaje.
        for i, (topic, src) in enumerate((("/a", 1), ("/a", 1), ("/b", 3), ("/a", 1), ("/a", 2), ("/a", 2))):
            t = T0 + i * STEP
            w.add_message(chs[topic], t, t, i, wire.encode(imu(i), i, t, t, topic=topic, source_id=src,
                                                           clock=wire.CLOCK_REAL))
        w.close()
        self._env(puerto_sin_hub())
        out = io.StringIO()
        with contextlib.redirect_stderr(io.StringIO()):
            p = play.Player(path, out=out, quiet=True)
            p.start()
            self.assertTrue(p.wait(20), out.getvalue())
            s = p.stop()
        self.assertEqual(s.topics, {"/a": 5, "/b": 1})
        self.assertEqual(s.unanswered, {"/a": 5, "/b": 1})
        self.assertEqual(self._avisos(out), [
            self.AVISO.format("/a", "5 mensajes salieron antes de que el hub contestara y pueden"),
            self.AVISO.format("/b", "1 mensaje salió antes de que el hub contestara y puede")])

    def test_en_bucle_lo_dice_sin_esperar_a_que_lo_detengan(self):
        self._presupuesto(0.4, 0.2)
        path = self._patas(20)            # el hub contesta a media primera vuelta (le quedan ~0.8 s)
        self._hub_tarde(senal=self._senal_al_mandar(3), joints=False)
        out = io.StringIO()
        p = play.Player(path, out=out, quiet=True, loop=True)
        self.addCleanup(p.stop)
        p.start()
        self.assertTrue(until_true(lambda: self._avisos(out), 20), "no lo dijo mientras corría")
        vueltas = p.stats.passes
        self.assertTrue(until_true(lambda: p.stats.passes >= vueltas + 2, 20))
        s = p.stop()
        self.assertEqual(len(self._avisos(out)), 1, out.getvalue())
        self.assertIn(f"'/patas/cmd': {s.unanswered['/patas/cmd']} mensajes salieron antes de que", out.getvalue())

    def test_en_bucle_sin_hub_lo_dice_en_la_primera_vuelta(self):
        """El hub nunca contesta: se dice al acabar la primera vuelta, una sola vez, y como el número sigue creciendo
        no se afirma un total."""
        self._presupuesto(0.4, 0.2)
        self._env(puerto_sin_hub())
        out = io.StringIO()
        with contextlib.redirect_stderr(io.StringIO()):
            p = play.Player(self._patas(5), out=out, quiet=True, loop=True)
            self.addCleanup(p.stop)
            p.start()
            self.assertTrue(until_true(lambda: p.stats.passes >= 3, 20))
            self.assertEqual(self._avisos(out), [self.AVISO.format(
                "/patas/cmd", "5 mensajes salieron hasta ahora sin que el hub conteste y pueden")])
            s = p.stop()
        self.assertEqual(len(self._avisos(out)), 1, out.getvalue())
        self.assertGreaterEqual(s.unanswered["/patas/cmd"], 15)      # la cuenta sí queda completa
        self.assertEqual(s.unanswered["/patas/cmd"], s.messages)

    def test_si_falla_a_la_mitad_tambien_dice_lo_pendiente(self):
        """Lo pendiente al fallar se cuenta y se dice, sin el mensaje que no salió; el error sale en stop()."""
        mandados = [0]

        def falla(pub, data, dest):       # con el hub callado no hay destinos: se le pone uno (ver abajo)
            mandados[0] += 1
            if mandados[0] > 3:
                raise OSError("se rompió al mandar")
            return True

        self._env(puerto_sin_hub())
        out = io.StringIO()
        crear = play._ReplayPublisher.__init__

        def con_destino(pub, *a, **k):
            crear(pub, *a, **k)
            pub.dests = [("127.0.0.1", 9)]
            pub._announced_at = time.monotonic() + 1000     # sin anuncios: _send_any solo ve los mensajes

        with contextlib.redirect_stderr(io.StringIO()), mock.patch.object(play._ReplayPublisher, "_send_any", falla), \
                mock.patch.object(play._ReplayPublisher, "__init__", con_destino):
            p = play.Player(self._patas(10), out=out, quiet=True)
            p.start()
            self.assertTrue(p.wait(20), out.getvalue())
            with self.assertRaisesRegex(OSError, "se rompió al mandar"):
                p.stop()
        self.assertEqual((p.stats.messages, p.stats.unanswered), (3, {"/patas/cmd": 3}))   # el 4.º no salió
        self.assertEqual(self._avisos(out), [self.AVISO.format(
            "/patas/cmd", "3 mensajes salieron antes de que el hub contestara y pueden")])

    # --- /clock rechazado por el hub: los datos se reproducen igual ---

    def test_clock_rechazado_no_impide_reproducir(self):
        """Otro nodo ya publica /clock con otro tipo: el hilo del reloj lo dice, y los datos llegan todos."""
        from agmen.msgs import JointCommand

        self._hub_tarde(0.0, joints=False)
        otro = agmen.Publisher(OtroClock, "/clock")
        self.addCleanup(otro.close)
        sub = agmen.Subscriber(JointCommand[3], "/patas/cmd")
        self.addCleanup(sub.close)
        # Que el hub ya conozca el otro /clock: si no, ganaría el del reproductor.
        def lo_conoce():
            try:
                return any(f.get("topic") == "/clock" for _, f in hubmod.query(os.environ["AGMEN_HUB"], timeout=0.5))
            except ConnectionError:       # el hub todavía arranca
                return False

        self.assertTrue(until_true(lo_conoce, 10))
        antes = set(threading.enumerate())
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            p = play.Player(self._patas(10), out=io.StringIO(), quiet=True)
            p.start()                     # antes lanzaba HubRejected
            got = []
            until = time.monotonic() + 20
            while time.monotonic() < until and len(got) < 10:
                s = sub.receive(0.05)
                if s is not None:
                    got.append(s.message.position[0])
            self.assertTrue(p.wait(20))
            with contextlib.suppress(wire.HubRejected):   # la pausa del final sí lo reporta (como antes de B7)
                p.stop()
        self.assertEqual(got, [float(i) for i in range(10)])
        self.assertEqual(p.stats.messages, 10)
        self.assertIn("⚠ /clock: el hub rechazó publicar en '/clock'", err.getvalue())
        self.assertTrue(until_true(lambda: not set(threading.enumerate()) - antes, 10),
                        [t.name for t in set(threading.enumerate()) - antes])

    def test_hub_normal_no_avisa(self):
        self._hub_tarde(0.0, joints=False)
        time.sleep(0.2)                   # el hub ya contesta
        out = io.StringIO()
        p = play.Player(self._patas(5), out=out)
        self.addCleanup(p.stop)
        p.start()
        self.assertTrue(p.wait(20), out.getvalue())
        self.assertEqual((p.stats.messages, p.stats.unanswered), (5, {}))
        self.assertEqual(self._avisos(out), [])


class TestPlayRechazoPorTipo(unittest.TestCase):
    """El hub rechaza por el tipo (otro nodo ya usa el topic con otro tipo): el qué hacer de agmen play no afirma que
    sea por la lista de nombres, y con la marca de agmen run no sugiere agmen run --play."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(lambda: shutil.rmtree(self.dir, ignore_errors=True))
        self.path = os.path.join(self.dir, "patas.mcap")
        grabacion_de_patas(self.path)
        self.hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        parar = threading.Event()
        threading.Thread(target=self.hub.serve, args=(parar,), daemon=True).start()
        self.addCleanup(parar.set)
        p = mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{self.hub.sock.getsockname()[1]}"})
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(clock.configure, clock.REAL)
        otro = agmen.Publisher(wire.ImuSample, "/patas/cmd")   # el topic ya es de tipo ImuSample
        self.addCleanup(otro.close)

    def reproducir(self, **kw) -> tuple[str, play.PlayStats]:
        out = io.StringIO()
        p = play.Player(self.path, out=out, **kw)
        p.start()
        self.assertTrue(p.wait(20), out.getvalue())
        s = p.stop()
        return out.getvalue(), s

    def linea(self, texto: str) -> str:
        lineas = [x for x in texto.splitlines() if "el hub rechazó publicar en '/patas/cmd'" in x]
        self.assertEqual(len(lineas), 1, texto)
        return lineas[0]

    def test_suelto(self):
        texto, s = self.reproducir()
        linea = self.linea(texto)
        self.assertIn("'/patas/cmd' ya es de tipo ImuSample", linea)
        self.assertIn("Un topic, un tipo", linea)                # el qué hacer del hub, entero
        self.assertIn("No reproduzco '/patas/cmd' mientras el hub lo rechace. Si el rechazo es por la lista de "
                      "nombres de un [[joints]], reproduce con agmen run robot.toml --play patas.mcap: declara la "
                      "lista de robot.toml", linea)
        self.assertNotIn("Si es el topic de un [[joints]]", linea)
        self.assertNotIn("Declaré", linea)
        self.assertEqual((s.messages, s.rejected), (0, {"/patas/cmd": 40}))

    def test_desde_agmen_run_sin_lista(self):
        texto, s = self.reproducir(from_run=True)
        linea = self.linea(texto)
        self.assertIn("'/patas/cmd' ya es de tipo ImuSample", linea)
        self.assertTrue(linea.endswith("No reproduzco '/patas/cmd' mientras el hub lo rechace."), linea)
        self.assertNotIn("agmen run robot.toml --play", texto)
        self.assertNotIn("[[joints]]", linea)
        self.assertEqual((s.messages, s.rejected), (0, {"/patas/cmd": 40}))

    def test_desde_agmen_run_con_lista(self):
        texto, s = self.reproducir(from_run=True, names={"/patas/cmd": NOMBRES3})
        linea = self.linea(texto)
        self.assertIn("'/patas/cmd' ya es de tipo ImuSample", linea)
        self.assertIn("No reproduzco '/patas/cmd' mientras el hub lo rechace. Si el rechazo es por la lista de "
                      "nombres de un [[joints]]: declaré la de robot.toml; corrígela ahí o, si el hub ya corría, "
                      "reinicia el robot (ese hub puede ser de otro robot.toml)", linea)
        self.assertNotIn("agmen run robot.toml --play", texto)
        self.assertNotIn("Declaré", linea)

    def test_desde_agmen_run_con_otro_numero(self):
        texto, s = self.reproducir(from_run=True, names={"/patas/cmd": ("a", "b")})
        linea = self.linea(texto)
        self.assertIn("No reproduzco '/patas/cmd' mientras el hub lo rechace. Si el rechazo es por la lista de "
                      "nombres de un [[joints]]: la grabación trae JointCommand de 3 articulaciones y [[joints]] "
                      "nombra 2, así que no declaré la lista; corrige [[joints]] en robot.toml o usa una grabación "
                      "con ese número de articulaciones", linea)
        self.assertNotIn("agmen run robot.toml --play", texto)


if __name__ == "__main__":
    unittest.main()
