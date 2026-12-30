"""Parar por una señal (Ctrl+C, SIGTERM) sin atorarse.

Un manejador de señal de Python corre en el hilo principal, entre dos instrucciones cualesquiera: también cuando ese
hilo ya tiene el candado de un threading.Event (en wait() o en set()). Si el manejador llama a set(), espera un
candado que él mismo tiene, y el programa se queda colgado para siempre. Pasa sobre todo con dos señales casi juntas:
dos Ctrl+C, o `timeout -s INT`, que manda una al proceso y otra a su grupo.

Por eso un manejador de Agmen no toma ningún candado: solo deja dicho que hay que parar."""

from __future__ import annotations

import _thread
import os
import signal
import sys
import threading
import time
from types import SimpleNamespace

SLICE_S = 0.1   # cada cuánto mira quien espera si llegó una señal
GRACE_S = 1.0   # otra señal antes de esto, desde la primera, no mata al nodo


class StopEvent(threading.Event):
    """Un threading.Event que además se puede prender desde un manejador de señal, con ask()."""

    def __init__(self) -> None:
        super().__init__()
        self._asked = False

    def ask(self) -> None:
        """Lo único que un manejador de señal puede llamar: no toma candados. Quien espera en wait() lo ve en
        SLICE_S como mucho."""
        self._asked = True

    def is_set(self) -> bool:
        return self._asked or super().is_set()

    def clear(self) -> None:
        super().clear()
        self._asked = False

    def wait(self, timeout: float | None = None) -> bool:
        end = None if timeout is None else time.monotonic() + timeout
        left = timeout
        while not self._asked:
            if super().wait(SLICE_S if left is None else min(SLICE_S, left)):
                return True
            if end is not None:
                left = end - time.monotonic()
                if left <= 0:
                    break
        return self._asked


class SpinSignals:
    """Las señales mientras corre el spin() de un nodo en Python puro. Espejo de SignalScope (src/node.cpp).

    La primera pide cerrar. Cualquier otra antes de GRACE_S desde la primera, la misma o distinta, se ignora: dos Ctrl+C
    casi juntos (o systemd, que manda SIGTERM a todos mientras agmen run manda SIGINT) no deben saltarse la orden de
    detener los motores. Desde GRACE_S después, la misma mata al proceso con una sola. La primera de otra distinta, con
    spin() girando, solo pide cerrar: agmen run manda SIGTERM a los 3 s de SIGINT, y un nodo lento todavía puede cerrar.

    Quien mata no puede ser el manejador: el de Python corre en el hilo principal entre dos instrucciones, y si ese hilo
    está trabado en una llamada de C no corre. Por eso la primera señal arranca un hilo que duerme hasta cumplir el plazo
    y se acaba. Al cumplirse, repone la acción por defecto con la signal() de C (la de Python solo se puede llamar desde
    el hilo principal), y desde ahí mata el sistema.

    La orden de detener suele ir después de spin(). Por eso, si a spin() lo terminó una señal hace menos de GRACE_S, los
    manejadores se quedan puestos hasta que se cumple. Entonces el hilo repone los que eran la acción por defecto, y le
    pide al hilo principal que reponga todos en la tabla de `signal` en cuanto pueda (Py_AddPendingCall). Si antes de eso
    llega otra señal, el manejador se la entrega al que había.

    Límites (los mismos de antes de esta regla; el núcleo de C++ no los tiene: su manejador no espera a Python):
    - Si el nodo YA estaba trabado en C cuando llegó la primera señal, el manejador no corre y nada la atiende.
    - Una extensión que no suelta el GIL detiene también al hilo del plazo.
    - Python no dice a qué hora llegó una señal, solo cuándo la atiende. Si la segunda llega antes del plazo a mitad de
      una llamada de C que no despierta con señales, y esa llamada acaba después, no se distingue de una que llegó
      después: con SIGINT se entrega (KeyboardInterrupt); con las demás se ignora, porque de las que llegan después ya
      se encarga el sistema. En Windows, time.sleep() es una de esas llamadas con Ctrl+Break, aunque no con Ctrl+C."""

    def __init__(self, stop: StopEvent) -> None:
        self._stop = stop
        self._old: dict = {}                # señal → el manejador de antes de spin()
        self._first: float | None = None    # cuándo llegó la primera (reloj monotónico)
        self._seen: set[int] = set()        # las que ya llegaron con spin() girando
        self._spinning = False
        self._expired = False               # se cumplió el plazo
        self._settled = False               # y el hilo principal ya repuso todo
        # Sin plazo: la primera señal repone la acción por defecto y la segunda mata, como antes de esta regla. Para un
        # hijo de fork() (no es el nodo, y el hilo del plazo no existe en él), o si el plazo no se puede medir.
        self._at_once = False

    def install(self) -> None:
        """Al empezar spin(). Fuera del hilo principal no hace nada: ahí Python no deja poner manejadores."""
        if threading.current_thread() is not threading.main_thread():
            return
        if not _load_c():
            self._at_once = True
            _warn_no_grace("este Python no trae ctypes")
        self._spinning = True
        _active.append(self)
        for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
            sig = getattr(signal, name, None)
            if sig is None:
                continue
            try:
                old = signal.signal(sig, self._on_signal)
            except (ValueError, OSError):
                continue
            if old is _relay:
                old = signal.default_int_handler
            left = getattr(old, "__self__", None)
            if isinstance(left, SpinSignals) and not left._spinning:
                old = left._old[sig]        # se quedó de un spin() anterior: el de verdad es el que guardó
            self._old[sig] = old

    def restore(self) -> None:
        """Al terminar spin()."""
        if not self._spinning:
            return
        self._spinning = False              # antes de mirar _expired: el hilo del plazo los toca al revés
        grace = (self._first is not None and not self._expired and not self._at_once
                 and time.monotonic() - self._first < GRACE_S)
        inner = any(isinstance(getattr(old, "__self__", None), SpinSignals) for old in self._old.values())
        if not grace or inner:              # inner: hay otro spin() por fuera, y las que sigan son para él
            self._put_back()

    def _put_back(self) -> None:
        """Repone los manejadores de antes, en el hilo principal. Los que el programa cambió se respetan."""
        failed: BaseException | None = None
        for sig, old in reversed(self._old.items()):
            for _ in range(2):              # signal.signal() atiende antes las pendientes, y eso puede lanzar
                current = signal.getsignal(sig)
                if current != self._on_signal and not (self._at_once and current == signal.SIG_DFL):
                    break
                try:
                    signal.signal(sig, old)
                    break
                except BaseException as e:  # noqa: BLE001 — KeyboardInterrupt, p. ej.: se lanza con todo repuesto
                    failed = failed or e
        self._settled = True
        if self in _active:
            _active.remove(self)
        if failed is not None:
            raise failed

    def _on_signal(self, signum, frame) -> None:
        now = time.monotonic()
        if self._spinning:
            self._stop.ask()                # nunca set(): aquí podría colgar el nodo (ver arriba)
            again = signum in self._seen
            self._seen.add(signum)          # antes de mirar _expired: el hilo del plazo los toca al revés
            if self._first is None:
                self._first = now
                if not self._at_once:
                    self._start_grace()
            if self._at_once:
                signal.signal(signum, signal.SIG_DFL)
            elif self._expired and not again:
                self._default(signum)       # otra distinta, ya cumplido el plazo: su repetición mata
            # Repetida: si llegó aquí es que llegó antes del plazo (después la atiende el sistema).
        elif self._first is not None and now - self._first >= GRACE_S:
            old, ours = self._old[signum], signal.getsignal(signum) == self._on_signal
            if callable(old):
                # Si ya no está el nuestro, no se toca: lo repuso _put_back() antes de que esto corriera, o nos llamó un
                # manejador que puso el programa. Pero la señal se entrega igual.
                if ours:
                    signal.signal(signum, old)
                old(signum, frame)
            elif ours and old == signal.SIG_DFL and self._settled:      # el programa volvió a poner el nuestro
                _die(signum)
            # Si no, llegó antes del plazo y el hilo principal apenas pudo atenderla: se ignora. Aquí `now` no es la hora
            # en que llegó.

    # --- el plazo ---
    def _start_grace(self) -> None:
        # _thread y no threading.Thread: su start() toma candados y espera a otro hilo, y un manejador no puede.
        try:
            _thread.start_new_thread(self._after_grace, ())
        except (RuntimeError, MemoryError) as e:
            self._at_once = True
            _warn_no_grace(str(e))

    def _after_grace(self) -> None:
        while (left := self._first + GRACE_S - time.monotonic()) > 0:
            time.sleep(left)
        self._expired = True                # antes de mirar _spinning y _seen
        for sig, old in list(self._old.items()):
            if sig in self._seen if self._spinning else not callable(old):
                self._default(sig)
        _put_back_soon(self)

    def _default(self, sig: int) -> None:
        """Pone en el sistema, desde cualquier hilo, la acción por defecto (o SIG_IGN, si era lo de antes de spin()).
        La tabla de `signal` sigue diciendo que está el nuestro: la corrige después el hilo principal."""
        spinning, old = self._spinning, self._old.get(sig)
        if signal.getsignal(sig) != self._on_signal:
            return
        before = _c.signal(sig, 1 if old == signal.SIG_IGN and not spinning else None)     # None = SIG_DFL
        # ¿El programa puso el suyo, o terminó spin(), justo en medio? Se deja lo que había.
        if signal.getsignal(sig) != self._on_signal or (spinning and not self._spinning and old != signal.SIG_DFL):
            _c.signal(sig, before)
            if hasattr(signal, "siginterrupt"):
                signal.siginterrupt(sig, True)      # la signal() de C reinicia las lecturas; la de Python, no

    def _in_child(self) -> None:
        self._at_once = True
        if not self._spinning:
            self._put_back()
        else:
            for sig in self._seen:
                if signal.getsignal(sig) == self._on_signal:
                    signal.signal(sig, signal.SIG_DFL)


_active: list[SpinSignals] = []         # los que tienen algún manejador puesto
_to_put_back: list = []                 # los que esperan al hilo principal
_c = None                               # la biblioteca de C que usa Python (con su signal()), con ctypes
_pending = None                         # la función para Py_AddPendingCall: vive siempre, C guarda su dirección
_warned = False


def _load_c() -> bool:
    """Carga lo de ctypes, en el hilo principal: un manejador no puede importar."""
    global _c, _pending
    if _c is not None:
        return True
    try:
        import ctypes

        # PyDLL: sin soltar el GIL, para que nada cambie entre mirar el manejador y cambiarlo.
        c = ctypes.PyDLL("ucrtbase") if os.name == "nt" else ctypes.PyDLL(None)
        c.signal.argtypes, c.signal.restype = [ctypes.c_int, ctypes.c_void_p], ctypes.c_void_p
        kind = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p)
        api = ctypes.pythonapi
        api.Py_AddPendingCall.argtypes = [kind, ctypes.c_void_p]
        api.PyThreadState_SetAsyncExc.argtypes = [ctypes.c_ulong, ctypes.py_object]
    except (ImportError, OSError, AttributeError):
        return False
    _pending, _c = kind(_put_back_now), c
    return True


def _put_back_soon(s) -> None:
    """Le pide al hilo principal que reponga la tabla de `signal`: lo hace entre dos instrucciones, en cuanto pueda."""
    import ctypes

    _to_put_back.append(s)
    for _ in range(100):
        if ctypes.pythonapi.Py_AddPendingCall(_pending, None) == 0:
            return
        time.sleep(0.01)    # la cola de Python está llena


def _put_back_now(_arg) -> int:
    while _to_put_back:
        s = _to_put_back.pop()
        try:
            if not s._spinning:     # si sigue girando, lo hace restore()
                s._put_back()
        except BaseException as e:  # noqa: BLE001 — aquí ctypes se la tragaría: se lanza al volver
            import ctypes

            ctypes.pythonapi.PyThreadState_SetAsyncExc(threading.get_ident(), type(e))
    return 0


def _after_fork() -> None:
    _to_put_back.clear()
    _native.clear()
    for s in reversed(_active[:]):
        s._in_child()


if hasattr(os, "register_at_fork"):
    os.register_at_fork(after_in_child=_after_fork)


def _warn_no_grace(why: str) -> None:
    global _warned
    if not _warned:
        _warned = True      # con os.write: también se llama desde el manejador, y print() no se puede volver a entrar
        os.write(2, f"[agmen] ⚠ no puedo medir el segundo entre dos Ctrl+C ({why}): el segundo mata al nodo aunque "
                    "llegue en seguida, y puede cortar tu orden de detener los motores\n".encode())


def _die(signum: int) -> None:
    """La acción por defecto de la señal, con el mismo código de salida que da el sistema."""
    if os.name == "nt" and signum != signal.SIGTERM:
        import ctypes

        ctypes.WinDLL("kernel32").ExitProcess(ctypes.c_uint(0xC000013A))   # Ctrl+C, Ctrl+Break (raise() daría 3)
    signal.signal(signum, signal.SIG_DFL)
    signal.raise_signal(signum)


def _os_handler(sig: int):
    """La función que tiene puesta el sistema (la tabla de `signal` no lo sabe). Solo pregunta."""
    if os.name == "nt":
        return _c.signal(sig, 2)            # SIG_GET
    import ctypes

    now = ctypes.create_string_buffer(1024)     # de sobra para struct sigaction, que empieza con la función
    _c.sigaction(sig, None, now)
    return ctypes.c_void_p.from_buffer(now).value


# --- el núcleo nativo ---
class NativeSpin:
    """Lo que le toca a Python mientras gira un nodo del núcleo de C++, que pone sus manejadores (SignalScope,
    src/node.cpp) debajo de la tabla de `signal`: ahí seguiría default_int_handler, y asyncio.run() entiende que nadie
    atiende Ctrl+C, pone el suyo y al terminar deja el normal de Python en lugar del de Agmen. Por eso mientras tanto la
    tabla dice _relay, que hace lo mismo que el normal. Si el programa puso su manejador, no se toca nada."""

    def __init__(self, stop) -> None:
        self._stop = stop
        self._main = False
        self._closing: SpinSignals | None = None    # si Python se tragó un Ctrl+C: de ahí en adelante, estas reglas
        self._spinning = False                      # para _put_back_now

    def install(self) -> None:
        global _python_handler
        self._main = threading.current_thread() is threading.main_thread()
        _native.append(self)
        if self._main:
            for s in [s for s in _active if not s._spinning]:   # de un spin() que cerró closing(): si repusiera los
                s._put_back()                                   # suyos con este girando, quitaría los de C++
        # Con otro spin() girando no: signal.signal() quitaría el manejador de C++.
        if self._main and len(_native) == 1 and _load_c():
            current = signal.getsignal(signal.SIGINT)
            if current is signal.default_int_handler:
                signal.signal(signal.SIGINT, _relay)
            if _python_handler is None and current in (signal.default_int_handler, _relay):
                _python_handler = _os_handler(signal.SIGINT)

    def restore(self) -> None:
        global _last
        if self not in _native:
            return
        _native.remove(self)
        if self._closing is not None:
            self._closing.restore()
        if _native or _c is None or signal.getsignal(signal.SIGINT) is not _relay:
            return
        _last = self
        grace = _os_handler(signal.SIGINT) != _python_handler   # sigue el de C++: signal.signal() lo quitaría
        if self._main and not grace:
            self._put_back()
        else:
            try:
                _thread.start_new_thread(self._put_back_later, (GRACE_S if grace else 0,))
            except (RuntimeError, MemoryError):
                pass                        # se queda _relay, que hace lo mismo que el normal

    def _put_back_later(self, wait: float) -> None:
        time.sleep(wait)
        _put_back_soon(self)

    def _put_back(self) -> None:
        if _last is self and not _native and _lost is None and signal.getsignal(signal.SIGINT) is _relay:
            signal.signal(signal.SIGINT, signal.default_int_handler)

    def closing(self) -> SpinSignals:
        """Python se tragó un Ctrl+C con este nodo girando: C++ no lo vio, así que lo cierran las reglas de Python."""
        if self._closing is None:
            self._closing = SpinSignals(SimpleNamespace(ask=lambda: [n._stop() for n in _native[:]]))
            self._closing.install()
        return self._closing


_native: list[NativeSpin] = []      # los que giran ahora, en cualquier hilo
_last: NativeSpin | None = None     # el último que terminó
_python_handler = None              # el manejador de C de Python


# --- un Ctrl+C que Python se traga ---
# Si KeyboardInterrupt sale de un __del__ o de la función de un weakref (los de importlib, al cargar un módulo, p. ej.),
# Python imprime "Exception ignored in..." y sigue, y el nodo se quedaría girando.
#
# Con spin() girando, se cierra el nodo como con cualquier Ctrl+C, y no se manda nada. Si no, un hilo lo vuelve a mandar
# UNA vez, en cuanto el hilo principal sale de ahí; si también se pierde, se avisa. Cuenta como la misma señal: si llega
# otra de verdad, o empieza un spin(), se entrega en ese momento y el hilo ya no manda nada. Así no puede caer en la
# orden de detener.
_WAITING, _SENT = "el hilo aún no lo manda", "mandado, y el hilo principal aún no lo atiende"
_lost: str | None = None


def _relay(signum, frame) -> None:
    """default_int_handler, pero sabe si hay uno perdido por entregar."""
    global _lost
    if _in_hook(frame):
        if _lost is _SENT:
            _send_later()   # no se entregó: KeyboardInterrupt se perdería aquí
        return
    again, _lost = _lost is _SENT, None
    if signal.getsignal(signum) is _relay:
        signal.signal(signum, signal.default_int_handler)
    e = KeyboardInterrupt()
    e._agmen_again = again
    raise e


def _in_hook(frame) -> bool:
    while frame is not None:
        if frame.f_code is _on_unraisable.__code__:
            return True
        frame = frame.f_back
    return False


def _send_later() -> None:
    global _lost
    if _lost is not _WAITING:
        _lost = _WAITING
        try:
            _thread.start_new_thread(_send, (threading.main_thread().ident,))
        except (RuntimeError, MemoryError):
            _lost = None
            raise


def _send(main: int) -> None:
    global _lost
    time.sleep(0.01)
    while _in_hook(sys._current_frames().get(main)):
        time.sleep(0.01)
    # Al hilo principal, para que despierte su sleep() o su lectura. En Windows lo despierta un evento de Python.
    send, args = ((signal.pthread_kill, (main, signal.SIGINT)) if hasattr(signal, "pthread_kill")
                  else (signal.raise_signal, (signal.SIGINT,)))
    sent = _SENT if signal.getsignal(signal.SIGINT) is _relay else None     # None: el programa ya puso el suyo
    if _lost is _WAITING:       # desde aquí hasta mandarla no hay dónde soltar el GIL: nadie más la entrega en medio
        _lost = sent
        send(*args)


def deliver_lost() -> None:
    """Al empezar spin(): si hay un Ctrl+C perdido, se entrega ahora, como si hubiera llegado en esa línea."""
    global _lost
    if _lost is None or threading.current_thread() is not threading.main_thread():
        return
    if _lost is _WAITING:
        _lost = None
        signal.raise_signal(signal.SIGINT)
    end = time.monotonic() + 1
    while _lost is _SENT and time.monotonic() < end:
        time.sleep(0.001)       # está por llegar: lanza aquí


def _close_spin() -> bool:
    """Cierra el nodo que gira en el hilo principal, como si su manejador hubiera recibido el Ctrl+C."""
    s = next((s for s in reversed(_active) if s._spinning), None)
    if s is None:
        n = next((n for n in reversed(_native) if n._main), None)
        if n is None:
            return False
        s = n.closing()
    if s._expired and signal.SIGINT in s._seen:
        _die(signal.SIGINT)     # el segundo, ya cumplido el plazo
    signal.signal(signal.SIGINT, s._on_signal)
    s._on_signal(signal.SIGINT, None)
    return True


def _on_unraisable(u, /, _previous=sys.unraisablehook, _finalizing=sys.is_finalizing) -> None:
    ours = u.exc_type is KeyboardInterrupt
    again = ours and getattr(u.exc_value, "_agmen_again", False)
    while True:
        try:
            # Si el programa (o agmen run) tiene su propio manejador, el KeyboardInterrupt es suyo: no se toca.
            if (not ours or _finalizing() or _thread.get_ident() != threading.main_thread().ident
                    or signal.getsignal(signal.SIGINT) not in (signal.default_int_handler, _relay)):
                return _previous(u)
            if _close_spin():
                return None
            if again:
                _previous(u)
                os.write(2, "[agmen] ⚠ Ctrl+C se perdió dos veces: cayó donde Python no deja salir a KeyboardInterrupt "
                            "(arriba dice dónde). El programa sigue corriendo: vuelve a pulsar Ctrl+C, o usa "
                            f"kill {os.getpid()}\n".encode())
                return None
            signal.signal(signal.SIGINT, _relay)
            _send_later()
            return None
        except KeyboardInterrupt:       # llegó otro aquí dentro, y también se perdería
            if signal.getsignal(signal.SIGINT) not in (signal.default_int_handler, _relay):
                raise
            ours, again = True, False
        except (ValueError, RuntimeError):      # un subintérprete, o ya no se pueden crear hilos: que se vea
            return _previous(u)


sys.unraisablehook = _on_unraisable
