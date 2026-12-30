"""Ctrl+C y SIGTERM: que nadie se quede colgado ni deje procesos vivos.

Un manejador de señal que toma un candado (threading.Event.set) cuelga el programa si el hilo principal ya lo tenía. Con
una señal suelta pasa muy pocas veces; con dos casi juntas (`timeout -s INT`, dos Ctrl+C), una de cada quince. Aquí no se
deja a la suerte: la señal se manda justo cuando el candado está tomado. Cada caso corre en otro proceso, con límite de
tiempo: si se cuelga, la prueba lo dice.

    python -m unittest test_signals
"""

import importlib.util
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from agmen import cli
from agmen._signals import StopEvent
from agmen.run import Launcher, NodeConfig, RobotConfig, WebConfig

AQUI = Path(__file__).resolve().parent

# Manda `senales` una tras otra, cada una en una línea de threading.py que corre el hilo principal, desde la número k (se
# cuentan mientras la que toca tiene manejador): con todas las k pasa por cada línea de wait() y set(), también las que
# corren con el candado tomado. Devuelve si alcanzó a mandar alguna.
EN_CADA_LINEA = """
import faulthandler, signal, sys, threading, time
faulthandler.dump_traceback_later(50, exit=True)
import agmen
from agmen import _signals, cli
from agmen._signals import StopEvent
_signals.SLICE_S = cli.SLICE_S = 0.005    # que las vueltas sean cortas

def con_senales(k, senales, fn):
    n, faltan = [0], list(senales)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    def linea(frame, event, arg):
        if event == "line" and faltan and signal.getsignal(faltan[0]) not in (signal.default_int_handler, signal.SIG_DFL):
            n[0] += 1
            if n[0] >= k:
                signal.raise_signal(faltan.pop(0))
        return linea
    def llamada(frame, event, arg):
        return linea if frame.f_code.co_filename == threading.__file__ else None
    sys.settrace(llamada)
    try:
        fn()
    finally:
        sys.settrace(None)
    return len(faltan) < len(senales)
"""

# Dentro del Event.set() del hilo principal (o sea con su candado tomado) llega otra señal.
DENTRO_DE_SET = """
import faulthandler, os, signal, sys, threading
faulthandler.dump_traceback_later(50, exit=True)
from agmen import cli
original, armado = threading.Condition.notify_all, []
def notify_all(self):
    if armado and threading.get_ident() == threading.main_thread().ident:
        signal.raise_signal(armado.pop())
    original(self)
threading.Condition.notify_all = notify_all
def de_fuera(s):       # desde otro hilo, como si la mandara otro proceso (en Windows, os.kill mataría)
    signal.raise_signal(s) if os.name == "nt" else os.kill(os.getpid(), s)
"""


def entorno(**mas) -> dict:
    return {**os.environ, "PYTHONPATH": str(AQUI), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1", **mas}


def _enviar(p: subprocess.Popen, senal) -> None:      # la prueba del ayudante la sustituye
    p.send_signal(senal)


class Hijos:
    """TODA señal que estas pruebas le mandan a otro proceso sale por aquí, y solo si es un hijo directo, creado por la
    prueba, que aún no se ha recogido; si no, la prueba falla diciendo por qué. Un pid equivocado no es una falla
    cualquiera: kill(-1) le llega a todos los procesos de la máquina, y kill(0) a los de quien corre la prueba. Nunca se
    manda a un grupo que no sea el del propio hijo (Ctrl+Break, en Windows)."""

    MATAR = getattr(signal, "SIGKILL", signal.SIGTERM)      # en Windows, SIGTERM es TerminateProcess

    def __init__(self) -> None:
        self._mios: list[subprocess.Popen] = []
        self.diario: list[str] = []     # a qué hora salió cada señal, para cuando una prueba falla

    def agrega(self, p: subprocess.Popen) -> subprocess.Popen:
        self._mios.append(p)
        return p

    def por_que_no(self, p) -> str:
        if not any(p is mio for mio in self._mios):
            return "no lo creó esta prueba"
        if not isinstance(p.pid, int) or p.pid <= 1:
            return "no es el pid de un hijo"
        if p.returncode is not None:
            return "ya terminó y se recogió: ese pid puede ser de otro"
        if hasattr(os, "waitid"):
            try:
                os.waitid(os.P_PID, p.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)    # solo pregunta: no lo recoge
            except ChildProcessError:
                return "no es hijo de este proceso, o ya se recogió"
        return ""

    def manda(self, p, senal) -> None:
        por_que = self.por_que_no(p)
        if por_que:
            raise AssertionError(f"no mandé {senal!r} al pid {p.pid}: {por_que}")
        self.diario.append(f"[diario] {time.monotonic():.3f} la prueba manda {senal!r} al pid {p.pid}")
        _enviar(p, senal)

    def mata(self, p) -> None:
        """Para limpiar: si sigue vivo, lo mata; y lo recoge."""
        if p.poll() is None:
            self.manda(p, self.MATAR)
        p.wait()


class TestHijos(unittest.TestCase):
    """El ayudante, sin mandar ninguna señal de verdad."""

    def test_solo_a_un_hijo_propio_y_sin_recoger(self):
        hijos, mandadas = Hijos(), []
        vivo = subprocess.Popen([sys.executable, "-c", "input()"], stdin=subprocess.PIPE)   # termina solo
        with mock.patch.object(sys.modules[__name__], "_enviar", lambda p, s: mandadas.append((p.pid, s))):
            falsos = [SimpleNamespace(pid=pid, returncode=None) for pid in (-1, 0, 1, None, -vivo.pid)]
            if hasattr(os, "waitid"):
                falsos += [SimpleNamespace(pid=pid, returncode=None) for pid in (os.getpid(), os.getppid())]
            for falso in falsos:
                with self.subTest(pid=falso.pid):
                    for _ in range(2):          # sin agregar, y agregado
                        with self.assertRaisesRegex(AssertionError, "no mandé"):
                            hijos.manda(falso, signal.SIGTERM)
                        hijos.agrega(falso)
            with self.assertRaisesRegex(AssertionError, "no lo creó esta prueba"):
                hijos.manda(vivo, signal.SIGTERM)
            self.assertEqual(mandadas, [])
            hijos.agrega(vivo)
            hijos.manda(vivo, signal.SIGTERM)
            self.assertEqual(mandadas, [(vivo.pid, signal.SIGTERM)])
            vivo.communicate(b"\n")
            with self.assertRaisesRegex(AssertionError, "ya terminó"):
                hijos.manda(vivo, signal.SIGTERM)
            hijos.mata(vivo)                    # limpiar uno que ya terminó no manda nada
            self.assertEqual(len(mandadas), 1)


class Base(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(d.cleanup)
        self.dir = Path(d.name)
        self.hijos = Hijos()

    def corre(self, codigo: str, *args, limite: float = 60, **mas) -> subprocess.CompletedProcess:
        script = self.dir / "caso.py"
        script.write_text(codigo, encoding="utf-8")
        try:
            return subprocess.run([sys.executable, str(script), *args], env=entorno(**mas), cwd=self.dir,
                                  capture_output=True, text=True, encoding="utf-8", timeout=limite)
        except subprocess.TimeoutExpired as e:
            self.fail(f"se quedó colgado:\n{e.stdout}\n{e.stderr}")

    def bien(self, r, codigo: int = 0) -> str:
        texto = r.stdout + r.stderr
        self.assertEqual(r.returncode, codigo, texto)
        self.assertNotIn("Traceback", texto)
        return texto


class TestSinCandados(Base):
    def test_la_senal_llega_en_cualquier_punto_de_la_espera(self):
        self.bien(self.corre(EN_CADA_LINEA + textwrap.dedent("""
            def espera(evento, senales):
                for k in range(1, 60):      # wait() corre unas 30 líneas por vuelta, y set() otras 20
                    e = evento()
                    assert con_senales(k, senales, lambda: cli._wait_for_ctrl_c(e))
            for evento in (threading.Event, StopEvent):
                espera(evento, [signal.SIGINT] * 3)
        """)))

    def test_la_senal_llega_en_cualquier_punto_de_un_nodo(self):
        self.bien(self.corre(EN_CADA_LINEA + textwrap.dedent("""
            for k in range(1, 60):
                nodo = agmen.Node("prueba")
                assert con_senales(k, [signal.SIGINT, signal.SIGTERM], nodo.spin)
                nodo.close()
        """), AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND="pure"))

    def test_segunda_senal_dentro_de_la_primera(self):
        self.bien(self.corre(DENTRO_DE_SET + textwrap.dedent("""
            for _ in range(5):
                armado.append(signal.SIGINT)
                threading.Timer(0.05, de_fuera, [signal.SIGINT]).start()
                got = []
                cli._wait_for_ctrl_c(threading.Event(), got)
                assert got == [signal.SIGINT], got
                assert not armado               # la segunda sí salió
        """)))

    def test_segunda_senal_dentro_de_la_primera_mientras_arranca(self):
        """El manejador de agmen run mientras arranca (_CtrlC): ni él toma el candado, ni lo necesita si ya está tomado."""
        self.bien(self.corre(DENTRO_DE_SET + textwrap.dedent("""
            from agmen._signals import StopEvent
            for primera in (lambda c: signal.raise_signal(signal.SIGINT),     # la segunda llegaría dentro del set() del manejador
                            lambda c: c.stop.set()):                          # o dentro de un set() de agmen run
                c = cli._CtrlC(StopEvent())
                c.catch()
                armado[:] = [signal.SIGINT]
                primera(c)
                assert c.pressed and c.stop.is_set()
            assert not armado                                                 # en el set() de agmen run sí salió
        """)))

    def test_cuenta_la_primera_senal(self):
        """El código de salida y el mensaje son los de la primera: 143 si fue SIGTERM, aunque después haya un Ctrl+C."""
        for s in cli._RUN_SIGNALS:
            self.addCleanup(signal.signal, s, signal.getsignal(s))
        INT, TERM = signal.SIGINT, signal.SIGTERM
        for una, otra in ((TERM, INT), (INT, TERM)):
            with self.subTest(primera=una.name):
                class Dos(threading.Event):                       # las dos llegan en la misma vuelta de la espera
                    def wait(self, timeout=None, una=una, otra=otra):
                        signal.raise_signal(una)
                        signal.raise_signal(otra)
                        return super().wait(timeout)

                got = []
                cli._wait_for_ctrl_c(Dos(), got)
                self.assertEqual(got, [una])

                c = cli._CtrlC(StopEvent())                       # las dos anotadas
                c.catch()
                self.assertFalse(c.term)
                signal.raise_signal(una)
                signal.raise_signal(otra)
                self.assertEqual(c.term, una == TERM)

                c = cli._CtrlC(StopEvent())                       # la primera corta una fase; la otra, ya fuera de ella
                with self.assertRaises(KeyboardInterrupt), c.interruptible():
                    signal.raise_signal(una)
                signal.raise_signal(otra)
                self.assertEqual(c.term, una == TERM)

                c = cli._CtrlC(StopEvent())                       # la primera anotada; la otra, al entrar a una fase
                c.catch()
                signal.raise_signal(una)
                with self.assertRaises(KeyboardInterrupt):
                    c._interrupt(otra, None)
                self.assertEqual(c.term, una == TERM)

    def test_responde_pronto(self):
        """Quien espera mira cada SLICE_S: una señal no debe tardar en notarse. (La mejor de 3: el CI puede estar cargado.)"""
        self.bien(self.corre(DENTRO_DE_SET + textwrap.dedent("""
            import time
            from agmen._signals import StopEvent
            def tarda(espera):
                t0 = time.monotonic()
                espera()
                return time.monotonic() - t0
            def con_senal():
                threading.Timer(0.05, de_fuera, [signal.SIGINT]).start()
                cli._wait_for_ctrl_c(threading.Event())
            def con_ask():
                e = StopEvent()
                threading.Timer(0.05, e.ask).start()
                assert e.wait(30)
            for espera in (con_senal, con_ask):
                mejor = min(tarda(espera) for _ in range(3))
                assert mejor < 1, f"{espera.__name__}: tardó {mejor:.2f} s"
        """)))

    def test_count_y_ctrl_c(self):
        """echo y hz con --count, sin datos: Ctrl+C los termina en orden, no con un traceback."""
        for args in (["topic", "hz", "/nada"], ["topic", "echo", "/nada"], ["echo", "127.0.0.1:0"]):
            with self.subTest(args=args):
                self.bien(self.corre(DENTRO_DE_SET + textwrap.dedent("""
                    import time
                    def senal():
                        end = time.monotonic() + 10
                        while signal.getsignal(signal.SIGINT) is signal.default_int_handler and time.monotonic() < end:
                            time.sleep(0.02)
                        time.sleep(0.2)
                        de_fuera(signal.SIGINT)
                    threading.Thread(target=senal, daemon=True).start()
                    sys.exit(cli.main([*sys.argv[1:], "--count", "3"]))
                """), *args, AGMEN_HUB="127.0.0.1:9"))

    def test_stop_event(self):
        e = StopEvent()
        t = time.monotonic()
        self.assertFalse(e.wait(0.25))
        self.assertGreaterEqual(time.monotonic() - t, 0.24)
        self.assertFalse(e.wait(0))
        for prende in (e.ask, e.set):
            threading.Timer(0.05, prende).start()
            t = time.monotonic()
            self.assertTrue(e.wait(30))
            self.assertLess(time.monotonic() - t, 5)
            self.assertTrue(e.is_set())
            self.assertTrue(e.wait(0))
            e.clear()
            self.assertFalse(e.is_set())
            self.assertFalse(e.wait(0.01))

    def test_un_corte_que_alguien_se_traga(self):
        """MuJoCo a medio cargar cambia el KeyboardInterrupt por un ImportError: sigue siendo un Ctrl+C."""
        for s in cli._RUN_SIGNALS:
            self.addCleanup(signal.signal, s, signal.getsignal(s))
        c = cli._CtrlC(StopEvent())
        for falla in (ImportError("MuJoCo"), None):
            with self.assertRaises(KeyboardInterrupt), c.interruptible():
                try:
                    signal.raise_signal(signal.SIGINT)
                except KeyboardInterrupt:
                    if falla:
                        raise falla from None
        with c.interruptible():       # y la fase siguiente no hereda el corte
            pass


# Un nodo que cierra de varias formas (sys.argv[1]). Dice "listo" ya girando, "orden" al empezar a detener y "detenido"
# al terminar.
SEGUNDA = """
import _thread, ctypes, faulthandler, os, signal, subprocess, sys, threading, time
faulthandler.dump_traceback_later(50, exit=True)
import agmen
from agmen import clock
caso = sys.argv[1]
SENAL = signal.SIGBREAK if os.name == "nt" else signal.SIGINT

def di(que):
    print(que, flush=True)

# El diario: qué acción tiene el sistema para la señal y cuándo la atiende Python. Solo se ve si la prueba falla.
def anota(que):
    os.write(2, f"[diario] {time.monotonic():.3f} {que}\\n".encode())

def accion():
    if os.name == "nt":
        antes = _crt.signal(int(SENAL), 2)          # SIG_GET: solo pregunta
        return {None: "la de siempre", 1: "ignorar"}.get(antes, "un manejador")
    try:
        with open("/proc/self/status") as f:
            de = {k: int(v, 16) >> (SENAL - 1) & 1 for k, v in (l.split(":") for l in f if l.startswith("SigI")
                                                               or l.startswith("SigC"))}
    except OSError:
        return "no se puede saber"
    return "ignorar" if de["SigIgn"] else "un manejador" if de["SigCgt"] else "la de siempre"

def vigila():
    antes = None
    while True:
        ahora = accion()
        if ahora != antes:
            anota(f"en el sistema, la acción de {SENAL!r} es: {ahora}")
            antes = ahora
        time.sleep(0.02)

if os.name == "nt":
    _crt = ctypes.CDLL("ucrtbase")
    _crt.signal.argtypes, _crt.signal.restype = [ctypes.c_int, ctypes.c_void_p], ctypes.c_void_p
_thread.start_new_thread(vigila, ())
from agmen import _signals
_atiende = _signals.SpinSignals._on_signal
def _on_signal(self, s, f):
    anota(f"Python atiende {s}: girando={self._spinning} cumplido={self._expired} getsignal={signal.getsignal(s)!r}")
    _atiende(self, s, f)
_signals.SpinSignals._on_signal = _on_signal

def descansa(s):                   # en pausas cortas: en Windows, time.sleep() no despierta con Ctrl+Break
    fin = time.monotonic() + s
    while time.monotonic() < fin:
        time.sleep(0.01)

def en_c(biblioteca):              # una llamada de C que no vuelve, aunque lleguen señales
    if os.name == "nt":
        biblioteca("kernel32").Sleep(0xFFFFFFFF)
    else:
        candado = ctypes.create_string_buffer(256)
        c = biblioteca(None)
        c.pthread_mutex_lock(candado)
        c.pthread_mutex_lock(candado)

def trabado():
    if caso.endswith("_c"):
        en_c(ctypes.WinDLL if os.name == "nt" else ctypes.CDLL)
    elif caso.endswith("_c_gil"):  # sin soltar el GIL
        en_c(ctypes.PyDLL)
    while True:
        pass

def gira(nodo, fn=lambda: None):
    dicho = []
    @nodo.every(0.005)
    def paso():
        if not dicho:
            dicho.append(1)
            di("listo")
        fn()
    nodo.spin()

nodo = agmen.Node("prueba")
"""

CASOS_SEGUNDA = {
    "rapido": """
        gira(nodo)
        nodo.close()
        di("orden")
        time.sleep(1.5)
        di("detenido")
        """,
    "finally": """
        try:
            with nodo:
                gira(nodo)
        finally:
            time.sleep(1.5)
            di("detenido")
        """,
    "dentro": """
        gira(nodo, lambda: time.sleep(1.5))
        di("detenido")
        """,
    "trabado": """
        gira(nodo, trabado)
        """,
    # Retiene el GIL cuando ya pasó 1 s de la primera señal: para entonces el sistema ya tiene la acción por defecto.
    "tarde": """
        gira(nodo, lambda: (descansa(3), trabado()))
        """,
    # Se traba en C después de atender la primera señal.
    "pronto": """
        gira(nodo, lambda: (descansa(0.5), trabado()))
        """,
    # Una función del nodo usa asyncio con señales: cambia set_wakeup_fd y lo deja en -1.
    "asyncio": """
        import asyncio
        async def algo():
            if hasattr(signal, "SIGUSR1"):
                asyncio.get_running_loop().add_signal_handler(signal.SIGUSR1, lambda: None)
        nodo.every(0.005, lambda: (asyncio.run(algo()), di("listo"), descansa(0.5), trabado()))
        nodo.spin()
        """,
    # Lo usa una vez y sigue girando: Ctrl+C lo cierra como siempre, y la orden de detener, que también usa asyncio, sale.
    "aio_una_vez": """
        import asyncio
        async def orden(s):
            await asyncio.sleep(s)
        veces = []
        def paso():
            veces.append(1)
            if len(veces) == 1:
                asyncio.run(orden(0))
            if len(veces) == 5:
                di("listo")
        nodo.every(0.005, paso)
        nodo.spin()
        di("orden")
        asyncio.run(orden(1.3))
        di("detenido")
        """,
    # Algo deja el manejador normal de Python con el nodo girando, y el Ctrl+C se pierde en un __del__.
    "perdido": """
        class Del:
            def __del__(self):
                signal.raise_signal(signal.SIGINT)
        def pierde():
            signal.signal(signal.SIGINT, signal.default_int_handler)
            Del()
            if caso == "perdido_c":
                trabado()
            if caso == "perdido_dos":       # pasado 1 s se pierde otro: es el segundo, y mata
                descansa(1.3)
                signal.signal(signal.SIGINT, signal.default_int_handler)
                Del()
                time.sleep(30)
        gira(nodo, pierde)
        di("orden")
        descansa(1.5)
        assert signal.getsignal(signal.SIGINT) is signal.default_int_handler
        assert signal.getsignal(signal.SIGTERM) == signal.SIG_DFL
        di("detenido")
        """,
    # Pasado el segundo, la tabla de Python dice lo mismo que antes de spin(), y asyncio.run() atiende Ctrl+C.
    "tabla": """
        import asyncio
        gira(nodo)
        time.sleep(1.1)
        fin = time.monotonic() + 20
        while signal.getsignal(signal.SIGINT) is not signal.default_int_handler and time.monotonic() < fin:
            time.sleep(0.01)
        assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, signal.getsignal(signal.SIGINT)
        assert signal.getsignal(signal.SIGTERM) == signal.SIG_DFL
        assert threading.active_count() == 1, threading.enumerate()
        cancelada = []
        async def espera():
            try:
                di("orden")
                await asyncio.sleep(30)
            except asyncio.CancelledError:
                cancelada.append(1)
                raise
        try:
            asyncio.run(espera())
        except KeyboardInterrupt:
            pass
        assert cancelada
        di("detenido")
        """,
    # Otro spin() antes de que se cumpla el segundo del primero: tiene su propio segundo.
    "dos_pegados": """
        gira(nodo)
        time.sleep(0.7)
        gira(agmen.Node("otra"))
        di("orden")
        time.sleep(1.5)
        di("detenido")
        """,
    # La orden de detener pasa 1.5 s en una llamada de C que no despierta con señales (en Windows, cualquier pausa con
    # Ctrl+Break): Python atiende la segunda ya cumplido el segundo, pero llegó antes.
    "orden_en_c": """
        gira(nodo)
        di("orden")
        if os.name == "nt":
            ctypes.WinDLL("kernel32").Sleep(1500)
        else:
            c, candado = ctypes.CDLL(None), ctypes.create_string_buffer(256)
            c.pthread_mutex_lock(candado)
            t = time.time() + 1.5
            c.pthread_mutex_timedlock(candado, (ctypes.c_long * 2)(int(t), int(t % 1 * 1e9)))
        di("detenido")
        """,
    # Un spin() dentro de otro. En Python puro cada señal cierra uno: la segunda es para el de afuera.
    "anidado": """
        otro, veces = agmen.Node("adentro"), []
        otro.every(0.005, lambda: veces or (veces.append(1), di("listo")))
        def paso():
            if not veces:
                otro.spin()
                di("orden")
        nodo.every(0.005, paso)
        nodo.spin()
        time.sleep(1.5)
        di("detenido")
        """,
    "despues": """
        gira(nodo)
        di("orden")
        if caso == "despues_lee":     # una lectura que no llega nunca
            os.read(os.pipe()[0], 1)
        trabado()
        """,
    "pausa": """
        clock.configure("sim", listen=False)
        clock.update(clock.Clock(t=1_000_000_000, speed=1.0, paused=True))
        nodo.every(0.005, lambda: di("NO: el reloj está en pausa"))
        threading.Timer(0.3, di, ["listo"]).start()
        nodo.spin()
        di("orden")
        if caso == "pausa_despues":
            trabado()
        time.sleep(1.5)
        di("detenido")
        """,
    # En lo que sigue el manejador de antes de spin() es del programa, para ver a quién le llega cada señal.
    "dos_spin": """
        mias = []
        def cuenta(s, f):
            mias.append(s)
        signal.signal(SENAL, cuenta)
        for _ in range(2):
            if _:
                time.sleep(1.1)
            gira(nodo if not _ else agmen.Node("otra"))
            t = time.monotonic()
            di("orden")
        while not mias:
            time.sleep(0.005)
        assert time.monotonic() - t > 0.9, "le llegó una que debía ignorarse"
        assert signal.getsignal(SENAL) is cuenta and mias == [SENAL]
        di("detenido")
        """,
    "manejador_propio": """
        mias = []
        def cuenta(s, f):
            mias.append(s)
        gira(nodo)
        signal.signal(SENAL, cuenta)
        di("orden")
        while len(mias) < 2:
            time.sleep(0.005)
        agmen.Node("otra").spin_for(0.02)
        assert signal.getsignal(SENAL) is cuenta
        di("detenido")
        """,
    "hijos": """
        gira(nodo)
        a = os.fork()
        if a == 0:
            try:
                signal.raise_signal(signal.SIGINT)
            except KeyboardInterrupt:
                os._exit(7)
            os._exit(0)
        b = subprocess.run(["sh", "-c", "kill -INT $$; exit 0"]).returncode
        assert (os.waitstatus_to_exitcode(os.waitpid(a, 0)[1]), b) == (7, -signal.SIGINT)
        di("detenido")
        """,
    # Un hijo de fork creado MIENTRAS gira: su Ctrl+C es suyo, el nodo del padre no se entera.
    "hijo_girando": """
        vueltas = []
        def paso():
            vueltas.append(1)
            if len(vueltas) == 1:
                pid = os.fork()
                if pid == 0:
                    signal.raise_signal(signal.SIGINT)
                    signal.raise_signal(signal.SIGINT)
                    os._exit(0)
                assert os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1]) == -signal.SIGINT
            if len(vueltas) == 20:
                di("detenido")
                nodo.stop()
        gira(nodo, paso)
        assert len(vueltas) == 20, vueltas
        """,
}


class SegundaSenal:
    """Un segundo Ctrl+C solo mata al nodo si llega al menos 1 s después del primero, y la orden de detener los motores
    siempre alcanza a salir. Con procesos de verdad, en los dos núcleos (el de C++ solo: tests/test_senales.cpp)."""

    SENAL = signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT
    MUERTO = 0xC000013A if os.name == "nt" else -signal.SIGINT

    NUCLEO = ""

    def lanza(self, caso: str, antes=()) -> subprocess.Popen:
        script = self.dir / "segunda.py"
        script.write_text(SEGUNDA + textwrap.dedent(CASOS_SEGUNDA[caso if caso in CASOS_SEGUNDA else caso.split("_")[0]]), encoding="utf-8")
        como = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
                else {"start_new_session": True})
        # En su propio grupo: `timeout` y Ctrl+Break le mandan la señal al grupo, que nunca debe ser el nuestro.
        p = self.hijos.agrega(subprocess.Popen(
            [*antes, sys.executable, str(script), caso], cwd=self.dir, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", **como, env=entorno(AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND=self.NUCLEO)))
        self.addCleanup(p.stderr.close)
        self.addCleanup(p.stdout.close)
        self.addCleanup(self.hijos.mata, p)
        return p

    def dice(self, p, que: str) -> None:
        limite = threading.Timer(60, self.hijos.mata, [p])  # si llena stderr, ni su faulthandler lo puede terminar
        limite.start()
        linea = p.stdout.readline().strip()
        limite.cancel()
        if linea != que:
            self.hijos.mata(p)
            self.fail(f"esperaba '{que}' y dijo '{linea}':\n{p.stderr.read()}")

    def termina(self, p, codigo: int, detenido: bool) -> str:
        try:
            salida, error = p.communicate(timeout=40)
        except subprocess.TimeoutExpired:
            self.hijos.manda(p, Hijos.MATAR)
            salida, error = p.communicate()
            self.fail(f"no terminó:\n{self.diario(salida, error)}")
        self.assertEqual((p.returncode, "detenido" in salida, "NO:" in salida), (codigo, detenido, False),
                         f"con código {p.returncode} a las {time.monotonic():.3f}\n{self.diario(salida, error)}")
        return error

    def diario(self, salida: str, error: str) -> str:
        """Lo que mandó la prueba y lo que vio el nodo, en orden (el reloj monotónico es el mismo en los dos)."""
        lineas = error.splitlines()
        return "\n".join([salida, *(li for li in lineas if not li.startswith("[diario]")),
                          *sorted(self.hijos.diario + [li for li in lineas if li.startswith("[diario]")])])

    def dos_seguidas(self, caso: str, espera: float) -> str:
        for _ in range(20):
            p = self.lanza(caso)
            self.dice(p, "listo")
            time.sleep(0.05)
            t0 = time.monotonic()
            self.hijos.manda(p, self.SENAL)
            time.sleep(max(0.0, t0 + espera - time.monotonic()))
            self.hijos.manda(p, self.SENAL)
            if time.monotonic() - t0 <= espera + 0.05:    # si salió más tarde, no prueba lo que dice: otra vez
                error = self.termina(p, 0, True)
                self.assertNotIn("Traceback", error)
                return error
            self.hijos.mata(p)
        self.fail("la máquina está demasiado cargada para mandar las señales a tiempo")

    def trabado(self, caso: str, senal=None) -> str:
        """No muere antes de 1 s; después, con UNA señal."""
        senal = senal or self.SENAL
        p = self.lanza(caso)
        self.dice(p, "listo")
        time.sleep(0.05)
        self.hijos.manda(p, senal)
        if "despues" in caso:
            self.dice(p, "orden")
        else:
            time.sleep(0.05)
            self.hijos.manda(p, senal)
        time.sleep(1.1)
        self.assertIsNone(p.poll(), "murió antes de tiempo")
        self.hijos.manda(p, senal)
        return self.termina(p, self.MUERTO if senal == self.SENAL else -senal, False)

    def test_dos_antes_de_un_segundo_cierran_en_orden(self):
        for caso in ("rapido", "finally", "dentro"):
            for espera in (0, 0.05, 0.9):
                with self.subTest(caso=caso, espera=espera):
                    self.dos_seguidas(caso, espera)

    def test_tres_antes_de_un_segundo(self):
        for caso in ("rapido", "dentro"):
            with self.subTest(caso=caso):
                p = self.lanza(caso)
                self.dice(p, "listo")
                for _ in range(3):
                    self.hijos.manda(p, self.SENAL)
                    time.sleep(0.1)
                self.termina(p, 0, True)

    def test_la_segunda_se_cuenta_cuando_llega_y_no_cuando_se_atiende(self):
        # Con SIGINT, en Python puro, KeyboardInterrupt sí corta la orden (ver los límites en SpinSignals).
        una = signal.SIGTERM if os.name == "posix" else self.SENAL
        p = self.lanza("orden_en_c")
        self.dice(p, "listo")
        self.hijos.manda(p, una)
        self.dice(p, "orden")
        time.sleep(0.5)
        self.hijos.manda(p, una)
        self.termina(p, 0, True)

    def test_reloj_de_simulacion_en_pausa(self):
        """El segundo se mide con el reloj monotónico, no con el de Agmen."""
        self.dos_seguidas("pausa", 0.05)
        self.trabado("pausa_despues")

    def test_trabado_muere_con_una_sola(self):
        for caso in ("trabado", "pronto_c"):
            with self.subTest(caso=caso):
                self.trabado(caso)

    def test_trabado_en_c_desde_antes_de_la_primera(self):
        if self.NUCLEO == "pure":
            self.skipTest("en Python puro el manejador no corre si el nodo ya estaba trabado en C (ver SpinSignals)")
        self.trabado("trabado_c")

    def test_trabado_tras_usar_asyncio(self):
        self.trabado("asyncio_c")

    def test_cierra_tras_usar_asyncio(self):
        """La segunda, antes de 1 s, tampoco cancela una orden de detener que usa asyncio.run()."""
        self.assertNotIn("KeyboardInterrupt", self.dos_seguidas("aio_una_vez", 0.5))

    @unittest.skipUnless(os.name == "posix", "SIGINT a otro proceso: solo POSIX")
    def test_perdido_mientras_gira_cierra_como_uno_normal(self):
        p = self.lanza("perdido")
        self.dice(p, "listo")
        self.dice(p, "orden")
        time.sleep(0.5)
        self.hijos.manda(p, signal.SIGINT)
        self.assertNotIn("KeyboardInterrupt", self.termina(p, 0, True))
        p = self.lanza("perdido_dos")
        self.dice(p, "listo")
        self.termina(p, -signal.SIGINT, False)
        p = self.lanza("perdido_c")             # y si se traba, una pasado 1 s lo mata
        self.dice(p, "listo")
        time.sleep(1.3)
        self.assertIsNone(p.poll())
        self.hijos.manda(p, signal.SIGINT)
        self.termina(p, -signal.SIGINT, False)

    def test_trabado_en_c_sin_soltar_el_gil(self):
        if self.NUCLEO == "pure":
            self.skipTest("en Python puro nada corre mientras una extensión de C retiene el GIL (ver SpinSignals)")
        self.trabado("trabado_c_gil")

    def test_trabado_sin_soltar_el_gil_despues_del_plazo(self):
        p = self.lanza("tarde_c_gil")
        self.dice(p, "listo")
        self.hijos.manda(p, self.SENAL)
        time.sleep(3.5)
        self.assertIsNone(p.poll())
        self.hijos.manda(p, self.SENAL)
        self.termina(p, self.MUERTO, False)

    def test_trabado_en_la_orden_de_detener(self):
        for caso in ("despues",) if os.name == "nt" else ("despues", "despues_lee"):
            with self.subTest(caso=caso):
                error = self.trabado(caso)
                if os.name != "nt":      # Ctrl+Break no lanza KeyboardInterrupt
                    self.assertIn("KeyboardInterrupt", error)

    def test_dos_spin_pegados(self):
        p = self.lanza("dos_pegados")
        for que in ("listo", "listo", "orden"):
            self.dice(p, que)
            if que == "orden":
                time.sleep(0.5)     # ya pasó 1 s de la primera, pero no de la que cerró este spin()
            self.hijos.manda(p, self.SENAL)
        self.termina(p, 0, True)

    @unittest.skipUnless(os.name == "posix", "SIGINT a otro proceso: solo POSIX")
    def test_un_spin_dentro_de_otro(self):
        p = self.lanza("anidado")
        self.dice(p, "listo")
        self.hijos.manda(p, signal.SIGINT)
        self.dice(p, "orden")
        self.hijos.manda(p, signal.SIGINT)
        self.termina(p, 0, True)

    def test_trabado_en_c_en_la_orden_de_detener(self):
        """Tras cerrar por SIGTERM (Ctrl+Break en Windows), que no lanza nada en Python: mata el sistema."""
        self.trabado("despues_c", None if os.name == "nt" else signal.SIGTERM)

    @unittest.skipUnless(os.name == "posix", "SIGTERM a otro proceso: solo POSIX (en Windows lo mata sin avisar)")
    def test_dos_senales_distintas(self):
        INT, TERM = signal.SIGINT, signal.SIGTERM
        for una, otra in ((INT, TERM), (TERM, INT)):
            with self.subTest("antes de 1 s, a media orden de detener: no la cortan", una=una.name):
                p = self.lanza("rapido")
                self.dice(p, "listo")
                self.hijos.manda(p, una)
                self.dice(p, "orden")
                time.sleep(0.2)
                self.hijos.manda(p, otra)
                self.termina(p, 0, True)
        with self.subTest("después de 1 s, a media orden: mata"):
            p = self.lanza("despues")
            self.dice(p, "listo")
            self.hijos.manda(p, INT)
            self.dice(p, "orden")
            time.sleep(1.2)
            self.hijos.manda(p, TERM)
            self.termina(p, -TERM, False)
        with self.subTest("después de 1 s, trabado en spin(): la primera pide cerrar y la segunda mata"):
            p = self.lanza("trabado")
            self.dice(p, "listo")
            time.sleep(0.05)
            self.hijos.manda(p, INT)
            time.sleep(1.2)
            self.hijos.manda(p, TERM)
            time.sleep(0.3)
            self.assertIsNone(p.poll())
            self.hijos.manda(p, TERM)
            self.termina(p, -TERM, False)

    @unittest.skipUnless(os.name == "posix", "SIGINT a otro proceso: solo POSIX")
    def test_la_tabla_de_python_queda_como_estaba(self):
        p = self.lanza("tabla")
        self.dice(p, "listo")
        self.hijos.manda(p, signal.SIGINT)
        self.dice(p, "orden")
        time.sleep(0.3)
        self.hijos.manda(p, signal.SIGINT)
        self.termina(p, 0, True)

    def agmen_run(self, nodo: str, senal) -> str:
        """Corre `nodo` con agmen run, le manda `senal` a agmen run cuando el nodo dice "listo", y regresa la salida."""
        (self.dir / "nodo.py").write_text(textwrap.dedent(nodo), encoding="utf-8")
        (self.dir / "robot.toml").write_text(
            '[robot]\nname = "r"\n\n[[node]]\nname = "a"\ncmd = "python nodo.py"\n\n'
            '[hub]\nenabled = false\n\n[web]\nenabled = false\n', encoding="utf-8")
        como = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
                else {"start_new_session": True})
        p = self.hijos.agrega(subprocess.Popen(
            [sys.executable, "-m", "agmen", "run", "robot.toml"], cwd=self.dir, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, encoding="utf-8", **como,
            env=entorno(AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND=self.NUCLEO)))
        self.addCleanup(p.stdout.close)
        self.addCleanup(self.hijos.mata, p)
        salida = ""
        while "listo\n" not in salida:
            linea = p.stdout.readline()
            self.assertTrue(linea, salida)
            salida += linea
        self.hijos.manda(p, senal)
        salida += p.communicate(timeout=40)[0]
        self.assertEqual(p.returncode, 0, salida)
        return salida

    def test_agmen_run_espera_a_un_nodo_lento(self):
        """agmen run manda SIGINT, a los 3 s SIGTERM y a los 5 s SIGKILL: un nodo que tarda 4.3 s alcanza a cerrar."""
        if os.name == "nt":
            self.skipTest("en Windows, a los 3 s agmen run termina el proceso: no hay SIGTERM")
        salida = self.agmen_run("""
            import time, agmen
            nodo = agmen.Node("lento")
            nodo.every(0.01, lambda: (print("listo", flush=True), time.sleep(4.3)))
            nodo.spin()
            print("motores en cero", flush=True)
        """, signal.SIGINT)
        self.assertIn("motores en cero", salida)

    @unittest.skipUnless(os.name == "posix", "SIGINT a agmen run: solo POSIX")
    def test_agmen_run_cierra_un_nodo_que_uso_asyncio(self):
        """En el nativo el Ctrl+C se perdía sin fin, y a los 3 s, con el SIGTERM, cortaba la orden de detener."""
        salida = self.agmen_run("""
            import asyncio, time, agmen
            async def nada():
                pass
            veces = []
            def paso():
                veces.append(1)
                if len(veces) == 1:
                    asyncio.run(nada())
                if len(veces) == 20:
                    print("listo", flush=True)
            nodo = agmen.Node("aio")
            nodo.every(0.01, paso)
            nodo.spin()
            for _ in range(30):
                time.sleep(0.01)
            print("motores en cero", flush=True)
        """, signal.SIGINT)
        self.assertIn("motores en cero", salida)
        self.assertNotIn("KeyboardInterrupt", salida)

    @unittest.skipUnless(os.name == "posix", "systemd: solo Linux")
    def test_systemd_manda_sigterm_a_todos(self):
        """KillMode normal: SIGTERM a agmen run y también al nodo, que además recibe el SIGINT de agmen run. (El nodo se
        manda el suyo: estas pruebas no le mandan señales a un nieto.)"""
        salida = self.agmen_run("""
            import signal, time, agmen
            nodo = agmen.Node("servicio")
            nodo.every(0.3, lambda: signal.raise_signal(signal.SIGTERM))
            nodo.spin()
            print("listo", flush=True)
            time.sleep(1.5)
            print("motores en cero", flush=True)
        """, signal.SIGTERM)
        self.assertIn("motores en cero", salida)

    @unittest.skipUnless(shutil.which("timeout") and os.name == "posix", "no hay `timeout`")
    def test_timeout_s_int(self):
        """Manda un SIGINT al proceso y otro a su grupo. Sale con 124: se cumplió el tiempo."""
        p = self.lanza("rapido", antes=("timeout", "-s", "INT", "3"))
        self.termina(p, 124, True)

    def test_dos_spin(self):
        """Cada uno se detiene con la suya, y al final la señal le llega al manejador de antes del primero."""
        p = self.lanza("dos_spin")
        for _ in range(2):
            self.dice(p, "listo")
            time.sleep(0.05)
            self.hijos.manda(p, self.SENAL)
            self.dice(p, "orden")
        self.hijos.manda(p, self.SENAL)     # el plazo es el del segundo spin(): el del primero ya se cumplió
        time.sleep(1.1)
        self.hijos.manda(p, self.SENAL)
        self.termina(p, 0, True)

    def test_el_manejador_del_programa_no_se_pisa(self):
        p = self.lanza("manejador_propio")
        self.dice(p, "listo")
        self.hijos.manda(p, self.SENAL)
        self.dice(p, "orden")
        self.hijos.manda(p, self.SENAL)
        time.sleep(1.1)
        self.hijos.manda(p, self.SENAL)
        self.termina(p, 0, True)

    @unittest.skipUnless(hasattr(os, "fork"), "sin fork")
    def test_los_hijos_no_ignoran_ctrl_c(self):
        p = self.lanza("hijos")
        self.dice(p, "listo")
        self.hijos.manda(p, self.SENAL)
        self.termina(p, 0, True)
        p = self.lanza("hijo_girando")
        self.termina(p, 0, True)

    def test_el_plazo_se_cumple_justo_al_terminar_spin(self):
        """spin() y el hilo del plazo tocan los mismos manejadores: caiga como caiga, al final está todo como antes, en
        la tabla de Python y en el sistema."""
        if self.NUCLEO == "native":
            self.skipTest("el nativo no usa un hilo para el plazo")
        self.bien(self.corre(textwrap.dedent("""
            import random, signal, time, agmen
            from agmen import _signals
            _signals.GRACE_S = 0.03
            mias = []
            signal.signal(signal.SIGTERM, lambda s, f: mias.append(s))
            nodo, fin = agmen.Node("prueba"), [0.0]
            def paso():
                signal.raise_signal(signal.SIGINT)
                time.sleep(fin[0])
            nodo.every(0.001, paso)
            for i in range(150):
                fin[0] = random.uniform(0.027, 0.033)
                nodo.spin()
                limite = time.monotonic() + 10      # si spin() terminó antes que el plazo, falta que se cumpla
                while signal.getsignal(signal.SIGINT) is not signal.default_int_handler and time.monotonic() < limite:
                    time.sleep(0.001)
                assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, i
                signal.raise_signal(signal.SIGTERM)
                assert len(mias) == i + 1, i
                try:
                    signal.raise_signal(signal.SIGINT)
                    raise SystemExit("no llegó KeyboardInterrupt")
                except KeyboardInterrupt:
                    pass
        """), AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND="pure"))

    def test_un_manejador_puesto_justo_al_cumplirse_el_plazo_no_se_pisa(self):
        if self.NUCLEO == "native":
            self.skipTest("el nativo no usa un hilo para el plazo")
        self.bien(self.corre(textwrap.dedent("""
            import signal
            from types import SimpleNamespace
            from agmen import _signals
            mias, s = [], _signals.SpinSignals(_signals.StopEvent())
            s.install()
            real = _signals._c.signal
            def signal_c(sig, accion):              # entre mirar cuál está y cambiarlo, el programa pone el suyo
                if not mias:
                    mias.append(0)
                    signal.signal(sig, lambda n, f: mias.append(n))
                return real(sig, accion)
            _signals._c = SimpleNamespace(signal=signal_c)
            s._default(signal.SIGTERM)
            signal.raise_signal(signal.SIGTERM)
            assert mias == [0, signal.SIGTERM], mias
        """), AGMEN_BACKEND="pure"))

    def test_sin_senales_todo_queda_repuesto(self):
        """Ni manejadores, ni hilos, ni set_wakeup_fd: después de cada spin_for(), y desde otro hilo."""
        self.bien(self.corre(textwrap.dedent("""
            import signal, socket, threading, agmen
            mio = lambda s, f: None
            signal.signal(signal.SIGTERM, mio)
            r, w = socket.socketpair()
            w.setblocking(False)
            signal.set_wakeup_fd(w.fileno())
            def igual():
                assert signal.getsignal(signal.SIGINT) is signal.default_int_handler
                assert signal.getsignal(signal.SIGTERM) is mio
                assert threading.enumerate() == [threading.main_thread()], threading.enumerate()
                assert signal.set_wakeup_fd(w.fileno()) == w.fileno()
            nodo = agmen.Node("prueba")
            for _ in range(3):
                nodo.spin_for(0.02)
                igual()
            t = threading.Thread(target=nodo.spin_for, args=(0.05,))
            t.start()
            t.join()
            igual()
            # el set_wakeup_fd del programa (asyncio) sigue recibiendo las suyas mientras el nodo gira
            if hasattr(signal, "SIGUSR1"):
                signal.signal(signal.SIGUSR1, mio)
                nodo.every(0.01, lambda: (signal.raise_signal(signal.SIGUSR1), nodo.stop()))
                nodo.spin()
                r.settimeout(10)
                assert r.recv(1)[0] == signal.SIGUSR1
            # el manejador que el programa pone mientras gira tampoco se pisa
            otro = agmen.Node("otro")
            suyo = lambda s, f: None
            otro.every(0.01, lambda: (signal.signal(signal.SIGTERM, suyo), otro.stop()))
            otro.spin()
            assert signal.getsignal(signal.SIGTERM) is suyo
            # y SIGINT hace lo de siempre
            try:
                signal.raise_signal(signal.SIGINT)
                raise SystemExit("no llegó KeyboardInterrupt")
            except KeyboardInterrupt:
                pass
        """), AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND=self.NUCLEO))


class CtrlCTragado:
    """Python se traga un KeyboardInterrupt que cae en un __del__ o en la función de un weakref: Agmen lo vuelve a
    entregar, una sola vez."""

    NUCLEO = ""

    def corre_tragado(self, cuerpo: str, antes: str = "") -> subprocess.CompletedProcess:
        return self.corre(textwrap.dedent(antes) + textwrap.dedent("""
            import faulthandler, os, signal, sys, threading, time, weakref
            faulthandler.dump_traceback_later(20, exit=True)
            import agmen
            from agmen import _signals
            class Del:
                def __del__(self):
                    signal.raise_signal(signal.SIGINT)
            class Vacio:
                pass
            def con_del():
                Del()
            def con_weakref():
                x = Vacio()
                w = weakref.ref(x, lambda _: signal.raise_signal(signal.SIGINT))
                del x
            def limpio(espera=0.2):
                time.sleep(espera)      # no llega otra más
                assert signal.getsignal(signal.SIGINT) is signal.default_int_handler
        """) + textwrap.dedent(cuerpo), AGMEN_HUB="127.0.0.1:9", AGMEN_BACKEND=self.NUCLEO)

    def sin_ruido(self, r) -> None:
        self.bien(r)
        self.assertNotIn("Exception ignored", r.stderr)

    def test_antes_de_spin(self):
        """Lo que pasó en el CI de ARM64: cae al cargar, y el nodo se quedaba girando. Llega como si hubiera caído en la
        línea de spin(), y no otra vez en la orden de detener."""
        for como in ("con_del", "con_weakref"):
            for antes in (0, 0.0101, 0.05):     # antes, junto con, y después de que el hilo la mande
                with self.subTest(como=como, antes=antes):
                    self.sin_ruido(self.corre_tragado(f"""
                        nodo = agmen.Node("prueba")
                        nodo.every(0.001, nodo.stop)
                        try:
                            {como}()
                            time.sleep({antes})     # no un while: en 3.13 su KeyboardInterrupt se escapa del try
                            nodo.spin()
                            raise SystemExit("no llegó")
                        except KeyboardInterrupt:
                            limpio()
                    """))

    def test_el_reenvio_tambien_se_pierde(self):
        """Uno por cada Ctrl+C, y si se pierde se avisa: nunca sin fin, ni en silencio."""
        r = self.corre_tragado("""
            class Lento:
                def __del__(self):
                    fin = time.monotonic() + 0.3
                    while time.monotonic() < fin:
                        pass
            mandados = []
            real = getattr(signal, "pthread_kill", None)
            if real:
                signal.pthread_kill = lambda *a: (mandados.append(1), real(*a))
            con_del()
            Lento()             # aquí cae el reenvío
            time.sleep(0.3)     # y ya no llega ninguno
            assert len(mandados) == (1 if real else 0), mandados
            limpio()
            try:                # el siguiente Ctrl+C de verdad es otro: tiene su reenvío
                con_del()
                time.sleep(60)
            except KeyboardInterrupt:
                print("llegó")
        """)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("llegó", r.stdout)
        self.assertEqual(r.stderr.count("Ctrl+C se perdió dos veces"), 1, r.stderr)
        self.assertIn("__del__", r.stderr)      # dice dónde

    def test_el_manejador_de_ctrl_c_del_programa_no_se_pisa(self):
        """Ni el que tenía antes de spin(), ni el que pone mientras gira."""
        self.sin_ruido(self.corre_tragado("""
            mio, suyo = (lambda s, f: None), (lambda s, f: None)
            uno, otro = agmen.Node("uno"), agmen.Node("otro")
            uno.spin_for(0.02)
            limpio(0)
            otro.every(0.01, lambda: (signal.signal(signal.SIGINT, suyo), otro.stop()))
            otro.spin()
            assert signal.getsignal(signal.SIGINT) is suyo
            signal.signal(signal.SIGINT, mio)
            uno.spin_for(0.02)
            assert signal.getsignal(signal.SIGINT) is mio
        """))

    def test_otro_spin_pegado_a_uno_que_cerro_ctrl_c(self):
        """Lo mismo, con uno que cerró por un Ctrl+C normal: el siguiente cierra en orden, sin KeyboardInterrupt."""
        self.sin_ruido(self.corre_tragado("""
            uno, otro = agmen.Node("uno"), agmen.Node("otro")
            uno.every(0.01, lambda: signal.raise_signal(signal.SIGINT))
            uno.spin()
            t = time.monotonic()
            otro.every(0.01, lambda: time.monotonic() - t > 1.3 and signal.raise_signal(signal.SIGINT))
            otro.spin()
        """))

    def test_spin_espera_al_que_ya_se_mando(self):
        self.sin_ruido(self.corre_tragado("""
            signal.signal(signal.SIGINT, _signals._relay)
            _signals._lost = _signals._SENT             # el hilo acaba de mandarlo, y aún no llega
            threading.Timer(0.1, signal.raise_signal, [signal.SIGINT]).start()
            nodo = agmen.Node("prueba")
            try:
                nodo.spin_for(0.01)
                raise SystemExit("empezó sin esperarlo")
            except KeyboardInterrupt:
                limpio()
        """))

    @unittest.skipUnless(os.name == "posix", "pthread_kill")
    def test_otro_spin_pegado_a_uno_que_cerro_un_perdido(self):
        """Al cumplirse el segundo del primero no se quitan los manejadores del que ya gira."""
        self.sin_ruido(self.corre_tragado("""
            uno, otro = agmen.Node("uno"), agmen.Node("otro")
            uno.every(0.01, lambda: (signal.signal(signal.SIGINT, signal.default_int_handler), con_del()))
            uno.spin()
            t = time.monotonic()
            def paso():
                if time.monotonic() - t > 1.3:
                    signal.pthread_kill(threading.main_thread().ident, signal.SIGTERM)
            otro.every(0.01, paso)
            otro.spin()
            print("detenido")
        """))

    def test_durante_spin(self):
        for como in ("con_del", "con_weakref"):
            with self.subTest(como=como):
                self.sin_ruido(self.corre_tragado(f"""
                    nodo = agmen.Node("prueba")
                    nodo.every(0.01, {como})
                    nodo.spin()
                    time.sleep(0.3)
                """))

    def test_despierta_al_hilo_principal(self):
        """Aunque esté dormido, o en una lectura que no llega."""
        lectura = "os.read(os.pipe()[0], 1)" if os.name == "posix" else "time.sleep(60)"
        for espera in ("time.sleep(60)", "threading.Event().wait()", lectura):
            with self.subTest(espera=espera):
                self.sin_ruido(self.corre_tragado(f"""
                    t = time.monotonic()
                    try:
                        con_del()
                        {espera}
                        raise SystemExit("no llegó")
                    except KeyboardInterrupt:
                        pass
                    assert time.monotonic() - t < 5
                    limpio()
                """))

    def test_varias_cuentan_como_una(self):
        """Se pierden varias seguidas (hasta en la entrega): llega un solo KeyboardInterrupt, y la limpieza no se
        corta. Y si llega una de verdad antes de volver a mandarla, tampoco hay dos."""
        self.sin_ruido(self.corre_tragado("""
            for i in range(50):
                try:
                    for _ in range(i % 4 + 1):
                        con_del()
                    if i % 5 == 0:
                        signal.raise_signal(signal.SIGINT)
                    time.sleep(60)
                    raise SystemExit("no llegó")
                except KeyboardInterrupt:
                    limpio(0.03)
        """))

    def test_lo_demas_va_al_gancho_de_antes(self):
        r = self.corre_tragado("""
            class Falla:
                def __del__(self):
                    raise ValueError("de siempre")
            Falla()
            # en otro hilo no es un Ctrl+C
            class Lanza:
                def __del__(self):
                    raise KeyboardInterrupt("de otro hilo")
            t = threading.Thread(target=Lanza)
            t.start()
            t.join()
            # con un manejador del programa, su KeyboardInterrupt es suyo
            veces = []
            def mio(s, f):
                veces.append(1)
                raise KeyboardInterrupt("del programa")
            signal.signal(signal.SIGINT, mio)
            con_del()
            time.sleep(0.2)
            assert veces == [1] and signal.getsignal(signal.SIGINT) is mio
            # y si el programa cambia el gancho después, se respeta
            vistos = []
            sys.unraisablehook = lambda u: vistos.append(u.exc_type)
            Falla()
            assert vistos == [ValueError]
        """, antes="""
            import sys
            anterior = sys.unraisablehook
            def de_antes(u):
                print("antes:", u.exc_value)
                anterior(u)
            sys.unraisablehook = de_antes
        """)
        self.assertEqual(r.returncode, 0, r.stderr)
        for que in ("de siempre", "de otro hilo", "del programa"):
            self.assertIn(f"antes: {que}", r.stdout)
            self.assertIn(que, r.stderr)

    def test_al_salir_no_estorba(self):
        r = self.corre_tragado("""
            import atexit
            atexit.register(con_del)
            sys.modules["queda"] = Del()        # este corre con el intérprete ya terminando
        """)
        self.assertIn(r.returncode, (0, 130, -signal.SIGINT), r.stderr)


@unittest.skipUnless(importlib.util.find_spec("agmen._core"), "no está compilado agmen._core")
class TestSegundaSenalNativo(SegundaSenal, Base):
    NUCLEO = "native"


class TestSegundaSenalPuro(SegundaSenal, Base):
    NUCLEO = "pure"


NODO = """
import os, signal, sys, time
nombre, tarda = sys.argv[1], float(sys.argv[2])
def cerrar(*_):
    time.sleep(tarda)
    os._exit(0)
for s in ("SIGINT", "SIGTERM", "SIGBREAK"):
    if hasattr(signal, s):
        signal.signal(getattr(signal, s), cerrar)
with open(nombre + ".pid", "w") as f:
    f.write(str(os.getpid()))
fin = time.monotonic() + 120      # si la prueba falla y quedan vivos, terminan solos: no se mata por pid a un nieto
while time.monotonic() < fin:
    time.sleep(0.05)
"""


def vivo(pid: int) -> bool:
    if os.name == "nt":
        out = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/NH"], capture_output=True, text=True).stdout
        return str(pid) in out
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    try:      # muerto, pero nadie lo ha recogido
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return True


class TestAgmenRun(Base):
    def setUp(self):
        super().setUp()
        (self.dir / "nodo.py").write_text(NODO, encoding="utf-8")
        (self.dir / "robot.toml").write_text(
            '[robot]\nname = "r"\n\n[[node]]\nname = "lento"\ncmd = "python nodo.py lento 1.0"\n\n'
            '[[node]]\nname = "rapido"\ncmd = "python nodo.py rapido 0"\n\n'
            '[hub]\nenabled = false\n\n[web]\nenabled = false\n', encoding="utf-8")

    def pids(self) -> dict[str, int]:
        return {p.stem: int(p.read_text() or 0) for p in self.dir.glob("*.pid")}

    def nadie_vivo(self, *esperados):
        self.assertEqual(sorted(self.pids()), sorted(esperados), "no arrancaron los que tenían que arrancar")
        end = time.monotonic() + 5
        while (quedan := [n for n, p in self.pids().items() if vivo(p)]) and time.monotonic() < end:
            time.sleep(0.05)
        self.assertEqual(quedan, [], "quedaron procesos vivos")

    ESPERA_NODOS = textwrap.dedent("""
        import time
        def nodos(*nombres):
            end = time.monotonic() + 30
            while not all(os.path.exists(n + ".pid") and os.path.getsize(n + ".pid") for n in nombres):
                assert time.monotonic() < end, "los nodos no arrancaron"
                time.sleep(0.02)
        espera = cli._wait_for_ctrl_c
        """)

    def test_dos_senales_juntas(self):
        """El caso del capítulo 20: timeout -s INT manda dos SIGINT y agmen run --play se quedaba colgado."""
        import test_play

        test_play.grabacion_de_patas(str(self.dir / "g.mcap"), 40)
        for play in ([], ["--play", "g.mcap"]):
            with self.subTest(play=play):
                for p in self.dir.glob("*.pid"):
                    p.unlink()
                texto = self.bien(self.corre(DENTRO_DE_SET + self.ESPERA_NODOS + textwrap.dedent("""
                    def con_dos(stop, *a):
                        nodos("lento", "rapido")
                        armado.append(signal.SIGINT)
                        threading.Timer(0.2, de_fuera, [signal.SIGINT]).start()
                        espera(stop, *a)
                        assert not armado
                    cli._wait_for_ctrl_c = con_dos
                    sys.exit(cli.main(["run", "robot.toml", *sys.argv[1:]]))
                """), *play))
                self.assertIn("listo. ¡Hasta luego!", texto)
                self.nadie_vivo("lento", "rapido")

    def test_ctrl_c_antes_de_que_empiece_la_reproduccion(self):
        """agmen run --play empieza a reproducir a los 2 s: si se cierra antes, no se queda esperando a que se cumplan."""
        import test_play

        test_play.grabacion_de_patas(str(self.dir / "g.mcap"), 40)
        self.bien(self.corre(DENTRO_DE_SET + self.ESPERA_NODOS + textwrap.dedent("""
            relojes = []
            class Reloj(threading.Timer):
                def __init__(self, *a, **k):
                    super().__init__(3600, *a[1:], **k)      # sin cancelarlo, no terminaría nunca
                    relojes.append((a[0], self))
            threading.Timer = Reloj
            def pronto(stop, *a):
                nodos("lento", "rapido")
                threading.Thread(target=lambda: (time.sleep(0.2), de_fuera(signal.SIGINT))).start()
                espera(stop, *a)
            cli._wait_for_ctrl_c = pronto
            codigo = cli.main(["run", "robot.toml", "--play", "g.mcap"])
            de_play = [r for s, r in relojes if s == 2.0]
            assert de_play, relojes
            assert all(r.finished.is_set() for r in de_play), "quedó pendiente empezar a reproducir"
            sys.exit(codigo)
        """)))
        self.nadie_vivo("lento", "rapido")

    def test_senal_mientras_lee_robot_toml(self):
        """Leerlo puede tardar (carga el modelo de MuJoCo): la señal lo corta, no espera a que termine."""
        for senal, codigo, nombre in ((signal.SIGINT, 130, "Ctrl+C"), (signal.SIGTERM, 143, "SIGTERM")):
            with self.subTest(senal=nombre):
                texto = self.bien(self.corre(DENTRO_DE_SET + textwrap.dedent(f"""
                    from agmen import run
                    lee = run.load_config
                    def load_config(*a, **k):
                        signal.raise_signal({int(senal)})
                        print("siguió leyendo")
                        return lee(*a, **k)
                    run.load_config = load_config
                    sys.exit(cli.main(["run", "robot.toml"]))
                """)), codigo)
                self.assertIn(f"cancelado ({nombre}) mientras leía robot.toml: no arrancó nada", texto)
                self.assertNotIn("siguió leyendo", texto)
                self.nadie_vivo()

    def test_mas_senales_mientras_cierra(self):
        texto = self.bien(self.corre(DENTRO_DE_SET + self.ESPERA_NODOS + textwrap.dedent("""
            def insiste():
                time.sleep(0.3)                      # que ya esté esperando
                for s in (signal.SIGINT, signal.SIGINT, signal.SIGTERM, signal.SIGINT, signal.SIGTERM):
                    de_fuera(s)
                    time.sleep(0.15)                 # el nodo "lento" tarda 1 s en cerrar
            def con_muchas(stop, *a):
                nodos("lento", "rapido")
                threading.Thread(target=insiste).start()
                espera(stop, *a)
            cli._wait_for_ctrl_c = con_muchas
            sys.exit(cli.main(["run", "robot.toml"]))
        """)))
        self.assertEqual(texto.count("■ detenido"), 2, texto)
        self.assertIn("listo. ¡Hasta luego!", texto)
        self.nadie_vivo("lento", "rapido")

    def test_sigterm_mientras_arranca(self):
        """Antes mataba a agmen run en el acto y dejaba vivos los nodos que ya había arrancado."""
        texto = self.bien(self.corre(DENTRO_DE_SET + self.ESPERA_NODOS + textwrap.dedent("""
            from agmen.run import Launcher
            arranca = Launcher.start_all
            def start_all(self):
                arranca(self)
                nodos("lento", "rapido")
                signal.raise_signal(signal.SIGTERM)
            Launcher.start_all = start_all
            sys.exit(cli.main(["run", "robot.toml"]))
        """)), 143)
        self.assertIn("cancelado (SIGTERM) mientras arrancaba: detuve todo lo que alcanzó a arrancar", texto)
        self.nadie_vivo("lento", "rapido")

    @unittest.skipIf(os.name == "nt", "en Windows nada interrumpe la espera a un proceso: el Ctrl+C le llega a él")
    def test_dos_senales_en_before(self):
        """La segunda llega justo cuando se va a matar el comando de before: no debe dejarlo vivo."""
        toml = self.dir / "robot.toml"
        toml.write_text(toml.read_text(encoding="utf-8").replace(
            'name = "r"\n', 'name = "r"\nbefore = ["python nodo.py antes 9"]\n', 1), encoding="utf-8")
        for senal, codigo, nombre in ((signal.SIGINT, 130, "Ctrl+C"), (signal.SIGTERM, 143, "SIGTERM")):
            with self.subTest(senal=nombre):
                for p in self.dir.glob("*.pid"):
                    p.unlink()
                texto = self.bien(self.corre(DENTRO_DE_SET + self.ESPERA_NODOS + textwrap.dedent(f"""
                    import subprocess
                    mata = subprocess.Popen.kill
                    def kill(self):
                        signal.raise_signal(signal.SIGINT)
                        mata(self)
                    subprocess.Popen.kill = kill
                    def senal():
                        nodos("antes")
                        de_fuera({int(senal)})
                    threading.Thread(target=senal).start()
                    sys.exit(cli.main(["run", "robot.toml"]))
                """)), codigo)
                self.assertIn(f"cancelado ({nombre}) mientras corría [robot] before: no arrancó ningún nodo", texto)
                self.nadie_vivo("antes")

    def test_reiniciar_desde_el_panel_mientras_cierra(self):
        """`restart` detiene y arranca: si agmen run se cierra en medio, el nodo no debe volver a arrancar."""
        config = RobotConfig(name="r", base_dir=self.dir, web=WebConfig(enabled=False), nodes=[
            NodeConfig(name="lento", cmd=[sys.executable, "nodo.py", "lento", "0"])])
        with open(os.devnull, "w") as nada:
            launcher = Launcher(config, stream=nada)
            nodo = launcher.nodes["lento"]
            detiene, a_medias, sigue = nodo.stop, threading.Event(), threading.Event()

            def stop(*a):
                detiene(*a)
                if threading.current_thread() is reinicia:
                    a_medias.set()
                    sigue.wait(20)

            reinicia = threading.Thread(target=nodo.restart)
            launcher.start_all()
            with mock.patch.object(nodo, "stop", stop):
                reinicia.start()
                self.assertTrue(a_medias.wait(20))
                launcher.stop_all()
                sigue.set()
                reinicia.join(20)
            self.addCleanup(nodo.proc.stdout.close)
            self.addCleanup(lambda: self.hijos.mata(self.hijos.agrega(nodo.proc)))
            self.assertIsNotNone(nodo.proc.poll(), "el nodo quedó vivo después de cerrar")


@unittest.skipUnless(importlib.util.find_spec("agmen._core"), "no está compilado agmen._core")
class TestCtrlCTragadoNativo(CtrlCTragado, Base):
    NUCLEO = "native"


class TestCtrlCTragadoPuro(CtrlCTragado, Base):
    NUCLEO = "pure"


if __name__ == "__main__":
    unittest.main()
