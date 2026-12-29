"""Parar por una señal (Ctrl+C, SIGTERM) sin atorarse.

Un manejador de señal de Python corre en el hilo principal, entre dos instrucciones cualesquiera: también cuando ese
hilo ya tiene el candado de un threading.Event (en wait() o en set()). Si el manejador llama a set(), espera un
candado que él mismo tiene, y el programa se queda colgado para siempre. Pasa sobre todo con dos señales casi juntas:
dos Ctrl+C, o `timeout -s INT`, que manda una al proceso y otra a su grupo.

Por eso un manejador de Agmen no toma ningún candado: solo deja dicho que hay que parar."""

from __future__ import annotations

import threading
import time

SLICE_S = 0.1   # cada cuánto mira quien espera si llegó una señal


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
