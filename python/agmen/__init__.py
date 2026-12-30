"""Agmen para Python.

    import agmen
    from agmen import wire

    @dataclass
    class MotorCommand(wire.Message):
        SCHEMA = "MotorCommand{f32 left;f32 right}"
        left: float
        right: float

    pub = agmen.Publisher(MotorCommand, "127.0.0.1:7500", topic="/cmd")
    pub.publish(MotorCommand(0.5, 0.5))

Desde 0.9.0 el paquete usa el núcleo de C++ (`agmen._core`, RFC 0007) si
está compilado para tu computadora; si no, la implementación de referencia
en Python puro (`agmen.wire`, `agmen.schema`, `agmen.arrow`).

Los mensajes grandes (imágenes, tensores, texto; RFC 0008) usan la
codificación arrow y viajan por TCP: `agmen.msgs.Imagen`,
`agmen.msgs.ImagenComprimida`, `agmen.Tensor` y `agmen.load(..., numpy=True)`.

Una grabación (`agmen record`, RFC 0010) se lee con `agmen.Recording`: sus
mensajes, o una tabla de pyarrow por topic.
"""

import io
import os
import sys

from . import clock, schema, wire
from ._version import __version__
from .arrow import Tensor
from .node import Group, Node
from .pubsub import Publisher, Sample, Subscriber
from .recording import Recording

__all__ = ["wire", "schema", "clock", "Publisher", "Subscriber", "Sample", "Node", "Group", "Tensor", "Recording",
           "__version__", "ensure_utf8_output", "load", "msgs"]


def __getattr__(name: str):
    if name == "msgs":                      # los mensajes estándar (Imagen...), cargados al primer uso
        import importlib

        return importlib.import_module("agmen.msgs")
    raise AttributeError(f"module 'agmen' has no attribute '{name}'")


def load(path, numpy: bool = False):
    """Carga tus mensajes de un archivo .agmen, sin compilar nada (RFC 0005):

        msgs = agmen.load("arca9.agmen")
        pub = agmen.Publisher(msgs.Articulaciones, "/arca9/q")
        pub.publish(msgs.Articulaciones(modo=msgs.Modo.TROTAR))

    numpy=True: los arreglos de números llegan como numpy.ndarray de solo
    lectura, sin copiar (RFC 0007).
    """
    from .gen import load as _load

    return _load(path, numpy=numpy)


def _write_whole_lines() -> None:
    """En un nodo de agmen run, cada línea sale en una sola escritura.

    El lanzador junta stdout y stderr en un mismo tubo, y pone PYTHONUNBUFFERED para ver cada línea en cuanto sale. Pero
    así print() escribe el texto y su salto por separado: si dos hilos avisan a la vez, sus líneas salen pegadas. Con
    line_buffering la línea sale entera, igual de pronto.

    Solo lo que escribe en ese tubo, sea el nodo o un proceso suyo: AGMEN_RUN_OUTPUT dice cuál es. A un programa con su
    propio tubo no lo cambia: un print("> ", end="") suyo se quedaría guardado, y quien lo espera, esperando para siempre.
    En Windows un tubo no se puede distinguir de otro: ahí vale para este proceso, y se quita para que nadie la herede."""
    pipe = os.environ.pop("AGMEN_RUN_OUTPUT", None) if os.name == "nt" else os.environ.get("AGMEN_RUN_OUTPUT")
    if not pipe:
        return
    for stream in (sys.stdout, sys.stderr):
        try:                                           # tu programa pudo cambiarlos, cerrarlos o quitarlos (None)
            if isinstance(stream, io.TextIOWrapper) and stream.fileno() in (1, 2):
                st = os.fstat(stream.fileno())
                if os.name == "nt" or f"{st.st_dev}:{st.st_ino}" == pipe:
                    stream.reconfigure(line_buffering=True, write_through=False)
        except Exception:                              # nunca impide importar agmen
            pass


_write_whole_lines()


def ensure_utf8_output() -> None:
    """Hace que print() nunca truene por acentos, "→" o "µs".

    En Windows, cuando la salida va a un archivo o a otro programa (no a la
    consola), Python usa la codificación vieja cp1252 y falla con
    UnicodeEncodeError. Llama a esto al inicio de tu nodo.
    """
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(encoding="utf-8", errors="replace")
            except (ValueError, OSError):
                pass

