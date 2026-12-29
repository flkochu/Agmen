"""Ningún socket de Agmen se queda con el puerto del hub.

Un socket que no pide puerto recibe uno de los que reparte el sistema. Si el del hub (AGMEN_HUB) es de esos y el hub
todavía no abre, un nodo que arranca antes se lo quitaba: el hub ya no abría y el robot se quedaba sin topics (pasó en el
CI con test_play: lo tomó el Subscriber del lector). El de fábrica, 7390, no es de esos en Linux, Windows ni macOS.
"""

import contextlib
import io
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from agmen import _backend, _tcp, hub, pubsub, wire
from agmen import hubproto as hp
from agmen.msgs import Imagen
from agmen.mux import Mux, MuxInput
from puertos_prueba import puerto_libre

HERE = Path(__file__).resolve().parent


class _Cae(socket.socket):
    """Un socket al que el sistema le da el puerto del hub, si se puede, cuando no pide ninguno."""

    def bind(self, addr):
        if addr[1] == 0:
            try:
                super().bind((addr[0], _tcp.hub_port()))
                return
            except OSError:
                pass                      # otro ya lo tiene: el sistema da otro
        super().bind(addr)


class TestPuro(unittest.TestCase):
    def setUp(self):
        self.puerto = puerto_libre()
        for p in (mock.patch.dict(os.environ, {"AGMEN_HUB": f"127.0.0.1:{self.puerto}"}),
                  mock.patch.object(wire, "udp_socket", lambda: _Cae(socket.AF_INET, socket.SOCK_DGRAM))):
            p.start()
            self.addCleanup(p.stop)

    def libre(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1", self.puerto))

    def test_ninguno_lo_toma(self):
        Imu = wire.ImuSample
        casos = {
            "Subscriber": lambda: pubsub._PureSubscriber(Imu, "/a"),
            "Subscriber de un tipo grande": lambda: pubsub._PureSubscriber(Imagen, "/a"),
            "Subscriber en una dirección :0": lambda: pubsub._PureSubscriber(Imu, "127.0.0.1:0"),
            "Subscriber grande en una dirección :0": lambda: pubsub._PureSubscriber(Imagen, "127.0.0.1:0"),
            "Publisher": lambda: pubsub._PurePublisher(Imu, "/a"),
            "Publisher a una dirección": lambda: pubsub._PurePublisher(Imu, "127.0.0.1:9"),
            "RawPublisher": lambda: pubsub.RawPublisher("/a"),
            "RawSubscriber": lambda: pubsub.RawSubscriber("/a"),
            "Mux a una dirección": lambda: Mux([MuxInput("x", "127.0.0.1:0", 1)], "127.0.0.1:9", hold_ms=300,
                                               log=lambda _t: None),
        }
        for nombre, abre in casos.items():
            with self.subTest(nombre), contextlib.redirect_stderr(io.StringIO()):
                o = abre()
                try:
                    if nombre == "Publisher a una dirección":
                        o.publish(Imu([0, 0, 0], [0, 0, 0]))
                    self.libre()
                finally:
                    o.close()

    def test_sin_puertos_no_queda_nada_abierto(self):
        """Si el sistema no tiene otro puerto que dar: el error, y ningún socket ni hilo de sobra."""
        class Agotado(_Cae):
            def bind(self, addr):
                if addr[1] == 0:
                    raise OSError(98, "sin puertos")
                super().bind(addr)

        casos = {
            "Publisher grande": lambda: pubsub._PurePublisher(Imagen, "/a"),
            "Publisher grande a una dirección": lambda: pubsub._PurePublisher(Imagen, "127.0.0.1:9"),
            "Mux a una dirección": lambda: Mux([MuxInput("x", f"127.0.0.1:{entrada}", 1)], "127.0.0.1:9", hold_ms=300,
                                               log=lambda _t: None),
        }
        entrada = puerto_libre()
        for nombre, abre in casos.items():
            with self.subTest(nombre), mock.patch.object(
                    wire, "udp_socket", lambda: Agotado(socket.AF_INET, socket.SOCK_DGRAM)):
                hilos = set(threading.enumerate())
                try:
                    abre()
                    self.fail("abrió sin puertos")
                except OSError as e:
                    # Aquí dentro, con la excepción viva: al soltarla (assertRaises la suelta), Python borra el objeto a
                    # medias y cierra sus sockets, y no se vería que nadie los cerró.
                    self.assertIn("sin puertos", str(e))
                    self.assertEqual(set(threading.enumerate()) - hilos, set())
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:      # la entrada del mux se cerró
                        s.bind(("127.0.0.1", entrada))

    def test_el_puerto_de_fabrica_no_se_reparte(self):
        """Linux reparte de fábrica desde el 32768; Windows y macOS, desde el 49152."""
        self.assertLess(int(hp.DEFAULT_HUB.rsplit(":", 1)[1]), 32768)

    def test_direccion_que_no_se_entiende(self):
        for v in ("127.0.0.1", "", "127.0.0.1:x"):
            with self.subTest(v), mock.patch.dict(os.environ, {"AGMEN_HUB": v}):
                self.assertEqual(_tcp.hub_port(), 0)


class TestErrorDelHub(unittest.TestCase):
    """El error de un hub que no abre dice quién tiene el puerto y qué hacer."""

    def falla(self, addr: str) -> str:
        with self.assertRaises(OSError) as e:
            hub.Hub(addr, [], log=lambda _t: None)
        return str(e.exception)

    def test_lo_tiene_otro_programa(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1", 0))      # uno de los que reparte el sistema
            texto = self.falla(f"127.0.0.1:{s.getsockname()[1]}")
        self.assertIn("No contesta como un agmen hub", texto)
        self.assertIn("los que el sistema reparte a cualquier programa", texto)
        self.assertIn(hp.DEFAULT_HUB, texto)
        if sys.platform == "linux":
            self.assertIn(f"lo tiene el proceso {os.getpid()} (", texto)

    @unittest.skipUnless(sys.platform == "linux", "solo Linux dice de quién es un puerto")
    def test_no_culpa_a_quien_tiene_el_numero_en_otra_ip(self):
        p = puerto_libre()
        codigo = ("import socket, sys; s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); "
                  "s.bind((sys.argv[1], int(sys.argv[2]))); print(flush=True); sys.stdin.read()")
        procs = {}
        for ip in ("127.0.0.2", "127.0.0.1"):
            q = procs[ip] = subprocess.Popen([sys.executable, "-c", codigo, ip, str(p)], stdin=subprocess.PIPE,
                                             stdout=subprocess.PIPE)
            self.addCleanup(lambda q=q: (q.stdin.close(), q.stdout.close(), q.wait()))
            q.stdout.readline()
        for ip, q in procs.items():
            self.assertIn(f"lo tiene el proceso {q.pid} (", self.falla(f"{ip}:{p}"))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:      # en todas las IP: choca con cualquiera
            s.bind(("0.0.0.0", 0))
            self.assertIn(f"lo tiene el proceso {os.getpid()} (", self.falla(f"127.0.0.1:{s.getsockname()[1]}"))
        if os.path.exists("/proc/net/udp6"):                               # una IPv4 en un socket IPv6
            with socket.socket(socket.AF_INET6, socket.SOCK_DGRAM) as s:
                s.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
                s.bind(("::ffff:127.0.0.1", 0))
                self.assertIn(f"lo tiene el proceso {os.getpid()} (", self.falla(f"127.0.0.1:{s.getsockname()[1]}"))

    @unittest.skipUnless(sys.platform == "linux", "solo Linux dice de quién es un puerto")
    def test_no_copia_los_argumentos_de_otro_programa(self):
        """Ahí puede ir una clave, y el error acaba en el log."""
        p = puerto_libre()
        with tempfile.TemporaryDirectory() as d:
            Path(d, "servidor.py").write_text(
                "import socket, sys\ns = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)\n"
                "s.bind(('127.0.0.1', int(sys.argv[1])))\nprint(flush=True)\nsys.stdin.read()\n", encoding="utf-8")
            for como, nombre in (([os.path.join(d, "servidor.py")], "servidor.py"), (["-m", "servidor"], "-m servidor"),
                                 (["-c", f"CLAVE = 'SECRETO'; exec(open({os.path.join(d, 'servidor.py')!r}).read())"], "-c")):
                with self.subTest(nombre):
                    q = subprocess.Popen([sys.executable, *como, str(p), "--token=SECRETO", "SECRETO"], cwd=d,
                                         stdin=subprocess.PIPE, stdout=subprocess.PIPE)
                    try:
                        q.stdout.readline()
                        texto = self.falla(f"127.0.0.1:{p}")
                    finally:
                        q.stdin.close()
                        q.stdout.close()
                        q.wait()
                    self.assertRegex(texto, rf"lo tiene el proceso {q.pid} \(python[\d.]* {nombre}\)\. ")
                    self.assertNotIn("SECRETO", texto)
                    self.assertNotIn(d, texto)

    @unittest.skipUnless(sys.platform == "linux", "solo Linux dice de quién es un puerto")
    def test_un_agmen_hub_detenido(self):
        """No contesta, pero se sabe que es un agmen hub."""
        addr = f"127.0.0.1:{puerto_libre()}"
        q = subprocess.Popen([sys.executable, "-m", "agmen", "hub", "--listen", addr], stdout=subprocess.DEVNULL,
                             env={**os.environ, "PYTHONPATH": str(HERE)})
        try:
            fin = time.monotonic() + 20
            while hub.ping(addr) is None:
                self.assertLess(time.monotonic(), fin, "el hub no arrancó")
                time.sleep(0.05)
            q.send_signal(signal.SIGSTOP)
            os.waitpid(q.pid, os.WUNTRACED)      # hasta que de verdad se detenga: con carga tarda, y alcanza a contestar
            texto = self.falla(addr)
        finally:
            q.kill()
            q.wait()
        self.assertRegex(texto, rf"lo tiene el proceso {q.pid} \(python[\d.]* -m agmen hub\)\. Ciérralo")

    def test_el_nombre_de_un_programa(self):
        for linea, nombre in ((["/usr/bin/python3", "/home/ana/.local/bin/agmen", "hub", "--listen", "x"], "python3 agmen hub"),
                              (["python3.12", "-um", "agmen", "run", "robot.toml"], "python3.12 -m agmen run"),
                              (["python3", "-X", "dev", "-W", "ignore", "-Werror", "-magmen", "hub"], "python3 -m agmen hub"),
                              (["python3", "--check-hash-based-pycs", "always", "a/b.py", "hub"], "python3 b.py"),
                              (["python3", "-m", "agmen", "CLAVE"], "python3 -m agmen"),
                              (["python3", "-m", "no es un módulo", "CLAVE"], "python3"),
                              (["python3", "-c", "clave = 'CLAVE'"], "python3 -c"), (["python3", "-", "CLAVE"], "python3"),
                              (["python3"], "python3"), (["python3", "-m"], "python3"),
                              (["/opt/bin/agmen", "hub", "--token", "CLAVE"], "agmen hub"),
                              (["/opt/bin/otro", "hub", "CLAVE"], "otro"),
                              (["postgres: ana CLAVE http://ana:CLAVE@h/x"], "comm"), ([""], "comm"), ([], "comm")):
            with self.subTest(linea):
                self.assertEqual(hub._program([*linea, ""] if linea else [], "comm"), nombre)
        self.assertEqual(hub._program([], ""), "sin nombre")

    def test_fuera_de_los_que_se_reparten(self):
        p = puerto_libre()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1", p))
            texto = self.falla(f"127.0.0.1:{p}")
        self.assertIn("No contesta como un agmen hub", texto)
        self.assertNotIn("reparte", texto)

    def test_ya_hay_un_hub(self):
        h = hub.Hub(f"127.0.0.1:{puerto_libre()}", [], log=lambda _t: None)
        stop = threading.Event()
        t = threading.Thread(target=h.serve, args=(stop,), daemon=True)
        t.start()
        try:
            self.assertIn("Ahí ya corre un agmen hub", self.falla(h.listen))
        finally:
            stop.set()
            t.join(3)


GUION = r"""
import contextlib, io, os, socket, sys
import agmen
from agmen.msgs import Imagen
from agmen.wire import ImuSample
tomados = 0
for i in range(30):
    p = 40000 + i * 7 % 24
    os.environ["AGMEN_HUB"] = f"127.0.0.1:{p}"
    with contextlib.redirect_stderr(io.StringIO()):
        abiertos = [agmen.Subscriber(ImuSample, "/a"), agmen.Publisher(ImuSample, "/a"), agmen.Subscriber(Imagen, "/b"),
                    agmen.Publisher(Imagen, "/b"), agmen.Publisher(ImuSample, "127.0.0.1:9")]
        abiertos[-1].publish(ImuSample([0, 0, 0], [0, 0, 0]))
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("127.0.0.1", p))
        except OSError:
            tomados += 1
        s.close()
        for o in abiertos:
            o.close()
print("TOMADOS", tomados, flush=True)
"""


def _red_aparte():
    """Lo que hay que poner delante de un comando para que corra en una red propia, o None."""
    if sys.platform != "linux" or shutil.which("unshare") is None:
        return None
    formas = [["unshare", "-rn"], ["unshare", "-n"]]
    if os.environ.get("CI") and shutil.which("sudo"):      # en el CI, como scripts/maquinas_smoke.py
        formas.append(["sudo", "-n", "unshare", "-n"])
    for f in formas:
        r = subprocess.run([*f, "sh", "-c", "echo '40000 40023' > /proc/sys/net/ipv4/ip_local_port_range"],
                           capture_output=True)
        if r.returncode == 0:
            return f
    return None


class TestConElSistemaDeVerdad(unittest.TestCase):
    """Una red aparte en la que el sistema solo reparte 24 puertos, y el del hub es uno de ellos."""

    def corre(self, backend: str) -> None:
        antes = _red_aparte()
        if antes is None:
            self.skipTest("hace falta una red aparte (Linux con permiso para `unshare -n`)")
        r = subprocess.run(
            [*antes, "env", f"AGMEN_BACKEND={backend}", f"PYTHONPATH={HERE}", "PYTHONDONTWRITEBYTECODE=1", "sh", "-c",
             'python="$1"; echo "40000 40023" > /proc/sys/net/ipv4/ip_local_port_range && '
             '"$python" -c "import socket, fcntl, struct\n'
             's = socket.socket(); r = struct.pack(\'16sh\', b\'lo\', 0x49)\n'
             'fcntl.ioctl(s, 0x8914, r)" && exec "$python" -c "$2"', "sh", sys.executable, GUION],
            capture_output=True, text=True, timeout=120)
        self.assertEqual(r.stdout.strip(), "TOMADOS 0", r.stderr[-2000:])

    def test_puro(self):
        self.corre("pure")

    @unittest.skipUnless(_backend.NATIVE, "sin núcleo de C++ (AGMEN_BACKEND=pure o sin compilar)")
    def test_nativo(self):
        self.corre("native")


if __name__ == "__main__":
    unittest.main()
