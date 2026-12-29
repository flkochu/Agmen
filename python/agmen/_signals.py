"""Parar por una señal (Ctrl+C, SIGTERM) sin atorarse.

Un manejador de señal de Python corre en el hilo principal, entre dos instrucciones cualesquiera: también cuando ese
hilo ya tiene el candado de un threading.Event (en wait() o en set()). Si el manejador llama a set(), espera un
candado que él mismo tiene, y el programa se queda colgado para siempre. Pasa sobre todo con dos señales casi juntas:
dos Ctrl+C, o `timeout -s INT`, que manda una al proceso y otra a su grupo.

Por eso un manejador de Agmen no toma ningún candado: solo deja dicho que hay que parar."""

from __future__ import annotations

import os
import signal
import socket
import sys
import threading
import time

SLICE_S = 0.1   # cada cuánto mira quien espera si llegó una señal
GRACE_S = 1.0   # la misma señal otra vez, antes de esto desde la primera, no mata al nodo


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


_vigilados: list[SpinSignals] = []   # los que tienen hilo de vigía ahora (varios, si hay un spin() dentro de otro)


class SpinSignals:
    """Las señales mientras corre el spin() de un nodo en Python puro. Espejo de SignalScope (src/node.cpp).

    La primera pide cerrar. La misma otra vez, antes de GRACE_S desde la primera, se ignora: dos Ctrl+C casi juntos
    no deben saltarse la orden de detener los motores. Desde GRACE_S después, una sola mata al proceso, aunque el nodo
    esté trabado.

    Eso último no lo puede hacer el manejador: el de Python corre en el hilo principal entre dos instrucciones, y con
    ese hilo trabado en una llamada de C no corre nunca. Lo hace un hilo, el vigía: el manejador de C de Python
    escribe cada señal en un socket (signal.set_wakeup_fd), el vigía lo lee, y al cumplirse el plazo repone la acción
    por defecto con la función signal() de C (la de Python solo se puede llamar desde el hilo principal). Desde ahí
    quien mata es el sistema. Límite: una extensión de C que no vuelve Y no suelta el GIL detiene también al vigía;
    con el núcleo de C++ no pasa, porque su manejador no necesita el GIL.

    La orden de detener suele ir después de spin(). Por eso, si lo terminó una señal hace menos de GRACE_S, su
    manejador se queda puesto (ya sin vigía): ignora las repetidas, y la primera de después del plazo repone el
    manejador anterior y se la entrega. Lo demás queda repuesto al volver."""

    def __init__(self, stop: StopEvent) -> None:
        self._stop = stop
        self._old: dict = {}                # señal → el manejador de antes de spin()
        self._first: float | None = None    # cuándo llegó la primera (reloj monotónico)
        self._seen: set[int] = set()        # las que ya atendió el manejador
        self._spinning = False
        self._pid = os.getpid()             # un hijo de fork() no es el nodo: para él no hay plazo
        self._watcher: threading.Thread | None = None
        self._ends: tuple[socket.socket, socket.socket] | None = None
        self._user_fd = -1                  # el set_wakeup_fd del programa (asyncio, p. ej.)
        self._prev_fd = -1

    def install(self) -> None:
        """Al empezar spin(). Fuera del hilo principal no hace nada: ahí Python no deja poner manejadores."""
        if threading.current_thread() is not threading.main_thread():
            return
        self._spinning = True
        self._start_watcher()
        for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
            sig = getattr(signal, name, None)
            if sig is None:
                continue
            try:
                old = signal.signal(sig, self._on_signal)
            except (ValueError, OSError):
                continue
            left = getattr(old, "__self__", None)
            if isinstance(left, SpinSignals) and not left._spinning:
                old = left._old[sig]        # se quedó de un spin() anterior: el de verdad es el que guardó
            self._old[sig] = old

    def restore(self) -> None:
        """Al terminar spin()."""
        if not self._spinning:
            return
        self._stop_watcher()
        grace = (self._first is not None and time.monotonic() - self._first < GRACE_S and self._pid == os.getpid())
        for sig, old in reversed(self._old.items()):    # SIGINT al final: el suyo puede lanzar KeyboardInterrupt
            if signal.getsignal(sig) != self._on_signal:
                continue                    # el programa puso otro: se respeta
            inner = isinstance(getattr(old, "__self__", None), SpinSignals)     # hay otro spin() por fuera
            # Solo se queda el de la señal que ya llegó: otra distinta (SIGTERM tras Ctrl+C) hace lo de siempre.
            if not (grace and sig in self._seen and not inner):
                signal.signal(sig, old)
        self._spinning = False

    def _on_signal(self, signum, frame) -> None:
        now = time.monotonic()
        if self._spinning:
            again = signum in self._seen
            if self._first is None:
                self._first = now
            self._seen.add(signum)
            self._stop.ask()   # nunca set(): aquí podría colgar el nodo (ver arriba)
            if self._pid != os.getpid():
                signal.signal(signum, signal.SIG_DFL)
            elif again and self._watcher is None and now - self._first >= GRACE_S:
                _die(signum)
        elif self._first is not None and (self._pid != os.getpid() or now - self._first >= GRACE_S):
            if signal.getsignal(signum) != self._on_signal:
                return                      # nos llamó un manejador del programa: no se le quita el suyo
            old = self._old[signum]
            signal.signal(signum, old)
            if callable(old):
                old(signum, frame)
            elif old == signal.SIG_DFL:
                _die(signum)

    # --- el vigía ---
    def _start_watcher(self) -> None:
        ends: tuple = ()
        try:
            if _c_signal() is None:
                raise OSError("este Python no trae ctypes")
            ends = mine, wake = socket.socketpair()
            wake.setblocking(False)
            t = threading.Thread(target=self._watch, args=(mine,), name="agmen-señales", daemon=True)
            t.start()
        except (OSError, RuntimeError) as e:    # sin descriptores o sin hilos
            for end in ends:
                end.close()
            print(f"[agmen] ⚠ no pude vigilar las señales de este nodo ({e}). Ctrl+C lo detiene igual, pero si se "
                  "traba en una llamada de C, un segundo Ctrl+C no lo va a matar: usa kill -9", file=sys.stderr,
                  flush=True)
            return
        self._watcher, self._ends = t, ends
        try:
            self._prev_fd = signal.set_wakeup_fd(wake.fileno(), warn_on_full_buffer=False)
        except ValueError:      # un subintérprete: tampoco deja poner manejadores (ver install)
            self._end_watcher()
            return
        self._user_fd = _vigilados[-1]._user_fd if _vigilados else self._prev_fd
        _vigilados.append(self)

    def _stop_watcher(self) -> None:
        if self._watcher is None:
            return
        _vigilados.remove(self)
        now = signal.set_wakeup_fd(self._prev_fd)
        if now != self._ends[1].fileno():
            signal.set_wakeup_fd(now)       # el programa puso otro mientras giraba: se respeta
        self._end_watcher()

    def _end_watcher(self) -> None:
        mine, wake = self._ends
        wake.setblocking(True)
        wake.sendall(b"\0")
        self._watcher.join()
        self._watcher = self._ends = None
        mine.close()
        wake.close()

    def _watch(self, mine: socket.socket) -> None:
        seen: set[int] = set()
        expired = False                     # ya pasó el plazo: las de `seen` tienen la acción por defecto
        while True:
            left = None if expired or self._first is None else max(0.0, self._first + GRACE_S - time.monotonic())
            mine.settimeout(left)
            try:
                data = mine.recv(256)
            except (TimeoutError, BlockingIOError):
                # No queda ninguna por leer y ya pasó el plazo: lo que llegue desde ahora es posterior. (Si este hilo
                # se atrasa y al cumplirse el plazo hay alguna sin leer, no se sabe si llegó antes: no mata.)
                if time.monotonic() - self._first >= GRACE_S:
                    expired = True
                    for s in seen:
                        self._default(s)
                continue
            of_user = data.replace(b"\0", b"")  # sin el aviso de _end_watcher
            if of_user and self._user_fd != -1:
                try:
                    os.write(self._user_fd, of_user)
                except OSError:
                    pass                    # lleno, o cerrado: lo mismo que haría Python
            for s in data:
                if s == 0:
                    return
                if signal.getsignal(s) != self._on_signal:
                    continue
                if self._first is None:
                    self._first = time.monotonic()
                self._stop.ask()
                if expired and s in seen:
                    _die(s)                 # llegó entre cumplirse el plazo y reponer la acción por defecto
                elif expired:
                    self._default(s)        # otra señal distinta, ya tarde: como siempre, la siguiente mata
                seen.add(s)

    def _default(self, s: int) -> None:
        if signal.getsignal(s) == self._on_signal:
            _c_signal()(s, None)            # None = SIG_DFL (0)

    def _in_child(self) -> None:
        """En el hijo de un fork: el vigía no existe, y el socket es el mismo del padre (le llegarían las del hijo)."""
        signal.set_wakeup_fd(self._user_fd)
        for end in self._ends:
            end.close()
        self._watcher = self._ends = None


def _after_fork() -> None:
    while _vigilados:
        _vigilados.pop()._in_child()


if hasattr(os, "register_at_fork"):
    os.register_at_fork(after_in_child=_after_fork)


_signal_c = None


def _c_signal():
    """La función signal() de C, la de la misma biblioteca que usa Python (None si no hay ctypes)."""
    global _signal_c
    if _signal_c is None:
        try:
            import ctypes

            f = (ctypes.CDLL("ucrtbase") if os.name == "nt" else ctypes.CDLL(None)).signal
        except (ImportError, OSError, AttributeError):
            return None
        f.argtypes, f.restype = [ctypes.c_int, ctypes.c_void_p], ctypes.c_void_p
        _signal_c = f
    return _signal_c


def _die(signum: int) -> None:
    """La acción por defecto de la señal, con el mismo código de salida que da el sistema."""
    if os.name == "nt" and signum != signal.SIGTERM:
        import ctypes

        ctypes.WinDLL("kernel32").ExitProcess(ctypes.c_uint(0xC000013A))   # Ctrl+C, Ctrl+Break (raise() daría 3)
    c = _c_signal()
    if c is not None:
        c(signum, None)
    else:
        signal.signal(signum, signal.SIG_DFL)
    signal.raise_signal(signum)
