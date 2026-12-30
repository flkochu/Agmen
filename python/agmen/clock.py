"""agmen.clock — el reloj de Agmen (RFC 0006, nivel 5). Espejo de agmen/clock.hpp.

Regla 5: los nodos usan el reloj de Agmen, nunca el del sistema operativo. Así
el mismo código corre en el robot real y en una simulación que va más rápido,
más lento o en pausa.

    agmen.clock.now_ns()   la hora de Agmen (la que va en t_data)
    agmen.clock.mode()     "real", "sim" o "replay"

El modo lo decide `agmen run` para TODO el robot ([clock] en robot.toml) y se
lo pasa a cada nodo en AGMEN_CLOCK=real|sim|replay (y AGMEN_CLOCK_SOURCE). En
simulación, el tiempo llega por el topic /clock (Clock):

- source = "agmen": lo publica agmen run unas 50 veces por segundo; entre un
  mensaje y otro el reloj avanza solo, a la velocidad indicada.
- source = "<tu simulador>": solo avanza cuando llega un /clock (paso a paso).

En reproducción (`replay`, RFC 0010) es igual que en simulación, pero el
tiempo es el de una grabación (lo publica `agmen play`) y los mensajes dicen
clock = replay.

El reloj nunca va hacia atrás.
"""

from __future__ import annotations

import contextlib
import functools
import os
import sys
import threading
import time
from dataclasses import dataclass

from . import _backend, wire

REAL, SIM, REPLAY = "real", "sim", "replay"
_DOMAINS = {REAL: wire.CLOCK_REAL, SIM: wire.CLOCK_SIM, REPLAY: wire.CLOCK_REPLAY}
_NAMES = {REAL: "real", SIM: "simulación", REPLAY: "reproducción"}


@dataclass
class Clock(wire.Message):
    """El tiempo de la simulación, por el topic /clock."""

    SCHEMA = "Clock{time t;f64 speed;bool paused}"
    t: int = 0             # tiempo de la simulación, en ns
    speed: float = 1.0     # 2.0 = el doble de rápido que el tiempo real
    paused: bool = False


@dataclass
class State:
    t: int = 0
    speed: float = 1.0
    paused: bool = True
    received: bool = False   # ¿ya llegó algún /clock?


class _Global:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.configured = False
        self.due = ""            # el aviso de que AGMEN_CLOCK está mal, mientras no se diga
        self.telling: dict = {}  # ese aviso → quién lo está diciendo
        self.mode = REAL
        self.stepped = False     # el tiempo lo manda un simulador: no se interpola
        self.listen = True
        self.listener: threading.Thread | None = None
        self.st = State()
        self.at_wall = 0         # time.monotonic_ns() del último /clock
        self.last_returned = 0
        self.jumped = 0          # tiempo que llegó de golpe (mono_jumps); nunca baja
        self.jump_from = 0       # el último salto: (jump_from, jump_to]
        self.jump_to = 0
        self.changed = threading.Condition(self.lock)


_g = _Global()


def _ensure_configured_locked() -> None:
    if _g.configured:
        return
    m = os.environ.get("AGMEN_CLOCK", "")
    if m in (SIM, REPLAY):
        _g.mode = m
        src = os.environ.get("AGMEN_CLOCK_SOURCE", "")
        _g.stepped = bool(src) and src != "agmen"
    elif m and m != REAL:
        _g.due = f"[agmen] ⚠ AGMEN_CLOCK='{m}' no existe (usa real, sim o replay): uso el reloj real\n"
    _g.configured = True


def _tell() -> None:
    """Dice, una vez y ya sin el candado, que AGMEN_CLOCK está mal: sys.stderr puede ser del programa, y preguntar la hora.
    Si un Ctrl+C no lo deja salir, lo dice quien pregunte después."""
    line, written = _g.due, []
    if not line:
        return
    try:
        if _g.telling.setdefault(line, written) is not written:
            return                                   # lo está diciendo otro, o quien lo recibe preguntó la hora
        written.extend(map(functools.partial(print, end="", file=sys.stderr, flush=True), [line]))
        _g.due = ""
    except Exception as e:  # noqa: BLE001 — una consola que falla no deja al nodo sin hora
        _g.due = ""
        with contextlib.suppress(Exception):
            print(f"{line[:-1]} (sys.stderr falló: {e!r})", file=sys.__stderr__, flush=True)
    except BaseException:
        if written:
            _g.due = ""
        elif _g.telling.get(line) is written:
            del _g.telling[line]
        raise


def _listen_forever() -> None:
    from .pubsub import Subscriber  # aquí: pubsub importa wire, que importa este módulo

    while True:
        try:
            sub = Subscriber(Clock, "/clock")
            while True:
                s = sub.receive(0.2)
                if s is not None:
                    update(s.message)
        except Exception as e:
            print(f"[agmen] ⚠ reloj (/clock): {e} (reintento en 1 s)", file=sys.stderr, flush=True)
            time.sleep(1.0)


def _start_listener_locked() -> None:
    if _g.mode == REAL or not _g.listen or _g.listener is not None:
        return
    _g.listener = threading.Thread(target=_listen_forever, name="agmen-clock", daemon=True)
    _g.listener.start()


def _sim_now_locked() -> int:
    t = _g.st.t
    if _g.st.received and not _g.st.paused and not _g.stepped:
        t += int((time.monotonic_ns() - _g.at_wall) * _g.st.speed)
    t = max(t, _g.last_returned)   # nunca hacia atrás
    _g.last_returned = t
    return t


def mode() -> str:
    """El modo de este proceso: "real" (por defecto), "sim" o "replay"."""
    if _g.configured and not _g.due and (_g.mode == REAL or _g.listener is not None or not _g.listen):
        return _g.mode
    with _g.lock:
        _ensure_configured_locked()
        _start_listener_locked()
        m = _g.mode
    _tell()
    return m


def domain() -> int:
    """El valor del campo `clock` de los mensajes (wire.CLOCK_REAL / SIM / REPLAY)."""
    return _DOMAINS[mode()]


def mode_name() -> str:
    return _NAMES[mode()]


def now_ns() -> int:
    """La hora de Agmen, en ns. Real: desde la época Unix. Sim: el tiempo de la simulación."""
    if mode() == REAL:
        return wire.wall_ns()   # la hora del sistema (en Windows, leída con resolución fina)
    with _g.lock:
        return _sim_now_locked()


def mono_ns() -> int:
    """Un reloj que nunca salta, para medir y programar: en real, el monótono
    de la computadora; en sim, el tiempo de la simulación."""
    if mode() == REAL:
        return time.monotonic_ns()
    with _g.lock:
        return _sim_now_locked()


def mono_jumps() -> tuple[int, int, int, int]:
    """Para el executor (Node) y el vigilante de max_gap_ms: (mono_ns(), jumped,
    jump_from, jump_to), leídos a la vez. Un salto es lo que avanza un /clock
    cuando el reloj YA estaba en pausa (el botón *paso* del panel): ese tiempo
    no corrió. `jumped` es el total de este proceso (ns, nunca baja) y el último
    salto es (jump_from, jump_to], en tiempo de Agmen; saltos seguidos en la
    misma pausa se unen. En real, con un simulador paso a paso y con el primer
    /clock no hay saltos. Espejo de clock::mono_reading()."""
    if mode() == REAL:
        return time.monotonic_ns(), 0, 0, 0
    with _g.lock:
        return _sim_now_locked(), _g.jumped, _g.jump_from, _g.jump_to


def wall_until(t: int) -> float | None:
    """Cuántos segundos REALES faltan para que mono_ns() llegue a `t`. None si el
    tiempo está en pausa o avanza paso a paso (hay que volver a preguntar)."""
    if mode() == REAL:
        return (t - time.monotonic_ns()) / 1e9
    with _g.lock:
        now = _sim_now_locked()
        if t <= now:
            return 0.0
        if not _g.st.received or _g.st.paused or _g.stepped or _g.st.speed <= 0:
            return None
        return (t - now) / _g.st.speed / 1e9


def state() -> State:
    """Estado de la simulación (lo que trae /clock), con t = ahora."""
    with _g.lock:
        _ensure_configured_locked()
        out = State(_g.st.t, _g.st.speed, _g.st.paused, _g.st.received)
        if _g.mode != REAL:
            out.t = _sim_now_locked()
    _tell()
    return out


def wait_change(timeout: float) -> None:
    """Espera hasta `timeout` s a que llegue un /clock (útil en pausa)."""
    with _g.changed:
        _g.changed.wait(timeout)


def configure(m: str, stepped: bool = False, listen: bool = True) -> None:
    """Para pruebas y para quien publica /clock en el mismo proceso: cambia el
    modo sin leer el entorno, y si `listen` es False no escucha /clock."""
    if m not in (REAL, SIM, REPLAY):
        raise ValueError(f"modo de reloj '{m}': usa 'real', 'sim' o 'replay'")
    with _g.lock:
        _g.configured = True
        _g.mode = m
        _g.stepped = stepped
        _g.listen = listen
        _g.st = State()
        _g.at_wall = time.monotonic_ns()
        _g.last_returned = 0
        _g.jump_from = _g.jump_to = 0   # el tiempo vuelve a empezar; `jumped` no baja
        _start_listener_locked()


def update(m: Clock) -> None:
    """Alimenta el reloj con un /clock."""
    with _g.changed:
        _ensure_configured_locked()
        # Si el reloj YA estaba en pausa, no corría: lo que avanza este /clock llegó
        # de golpe (el botón *paso*). Corriendo (también al pausar), la diferencia es
        # solo la corrección de la interpolación. No cuentan el primer /clock ni un
        # simulador paso a paso (no interpola nunca). Igual que clock.cpp.
        if not _g.stepped and _g.st.received and _g.st.paused:
            before = _sim_now_locked()
            if int(m.t) > before:
                _g.jumped += int(m.t) - before
                if before != _g.jump_to:     # seguido del anterior: se unen
                    _g.jump_from = before
                _g.jump_to = int(m.t)
        _g.st = State(int(m.t), float(m.speed), bool(m.paused), True)
        _g.at_wall = time.monotonic_ns()
        _g.changed.notify_all()
    _tell()


# ---------------------------------------------------------------------------
# Con el núcleo de C++, el reloj es UNO por proceso y lo comparten C++ y
# Python (RFC 0007): las mismas funciones, por dentro en agmen/clock.hpp.
# ---------------------------------------------------------------------------

if _backend.NATIVE:
    _c = _backend.core

    def mode() -> str:  # noqa: F811
        """El modo de este proceso: "real" (por defecto), "sim" o "replay"."""
        return _c.clock_mode()

    def domain() -> int:  # noqa: F811
        """El valor del campo `clock` de los mensajes (wire.CLOCK_REAL / SIM / REPLAY)."""
        return _c.clock_domain()

    def now_ns() -> int:  # noqa: F811
        """La hora de Agmen, en ns. Real: desde la época Unix. Sim: el tiempo de la simulación."""
        return _c.clock_now_ns()

    def mono_ns() -> int:  # noqa: F811
        return _c.clock_mono_ns()

    def mono_jumps() -> tuple[int, int, int, int]:  # noqa: F811
        return _c.clock_mono_jumps()

    def wall_until(t: int) -> float | None:  # noqa: F811
        return _c.clock_wall_until(int(t))

    def state() -> State:  # noqa: F811
        t, speed, paused, received = _c.clock_state()
        return State(t, speed, paused, received)

    def wait_change(timeout: float) -> None:  # noqa: F811
        time.sleep(min(timeout, 0.005))

    def configure(m: str, stepped: bool = False, listen: bool = True) -> None:  # noqa: F811
        if m not in (REAL, SIM, REPLAY):
            raise ValueError(f"modo de reloj '{m}': usa 'real', 'sim' o 'replay'")
        _c.clock_configure(m, bool(stepped), bool(listen))

    def update(m: Clock) -> None:  # noqa: F811
        _c.clock_update(int(m.t), float(m.speed), bool(m.paused))


def mode_name() -> str:  # noqa: F811
    return _NAMES[mode()]


class ClockServer:
    """El tiempo de la simulación cuando source = "agmen" (lo usa `agmen run`),
    o el de una grabación (`mode="replay"`, lo usa `agmen play`; RFC 0010).

    Publica /clock unas 50 veces por segundo. Entre mensajes, cada nodo
    interpola solo. Desde el panel: pausa, paso, velocidad.
    """

    RATE_HZ = 50.0

    def __init__(self, speed: float = 1.0, paused: bool = False, publish: bool = True, mode: str = SIM,
                 t: int = 0) -> None:
        if speed <= 0:
            raise ValueError("la velocidad de la simulación debe ser mayor que 0")
        if mode not in (SIM, REPLAY):
            raise ValueError(f"ClockServer: modo '{mode}' (usa sim o replay)")
        self.mode = mode
        self._lock = threading.Lock()
        # Armar, aplicar y publicar cada /clock en orden: sin esto, el hilo de
        # 50 Hz podía mandar un "corriendo" viejo DESPUÉS de una pausa o un paso.
        self._send_lock = threading.Lock()
        self.t = int(t)                  # ns simulados (o de la grabación)
        self.speed = float(speed)
        self.paused = bool(paused)       # la pausa del usuario (el panel); ver también held()
        self._held = False
        self._at = time.monotonic_ns()
        self._stop = threading.Event()
        self._pub = None
        self._thread: threading.Thread | None = None
        self._publish = publish
        configure(mode, stepped=False, listen=False)   # este proceso es la fuente
        self._feed()

    # --- el tiempo ---
    def _advance_locked(self) -> None:
        now = time.monotonic_ns()
        if not self.paused and not self._held:
            self.t += int((now - self._at) * self.speed)
        self._at = now

    def _msg_locked(self) -> Clock:
        # Detenido (held), el /clock dice "en pausa": si no, los nodos seguirían avanzando solos entre mensajes.
        return Clock(t=self.t, speed=self.speed, paused=self.paused or self._held)

    def _feed(self) -> Clock:
        with self._send_lock:
            return self._feed_ordered()

    def _feed_ordered(self) -> Clock:
        with self._lock:
            self._advance_locked()
            m = self._msg_locked()
        update(m)
        return m

    def _send(self, must_publish: bool = True) -> None:
        """Aplica el tiempo de ahora aquí y publica /clock. Sin `must_publish`, no poder publicarlo (ej. el hub
        rechazó /clock) no es un error de quien llama: el hilo de 50 Hz publica lo mismo enseguida, y lo dice."""
        with self._send_lock:
            m = self._feed_ordered()
            if self._pub is not None:
                try:
                    self._pub.publish(m, t_data=m.t)
                except RuntimeError as e:   # "ya se cerró": el reloj se está apagando; no se mandó
                    from .pubsub import is_closed_error  # aquí: pubsub importa wire, que importa este módulo

                    if must_publish and not is_closed_error(e):
                        raise
                except (wire.WireError, OSError):   # (HubRejected es una WireError)
                    if must_publish:
                        raise

    # --- controles (panel) ---
    def pause(self) -> None:
        with self._lock:
            self._advance_locked()
            self.paused = True
        self._send()

    def resume(self) -> None:
        with self._lock:
            self._advance_locked()
            self.paused = False
        self._send()

    def set_speed(self, speed: float) -> None:
        if not (0 < speed <= 1000):
            raise ValueError("la velocidad debe estar entre 0 y 1000")
        with self._lock:
            self._advance_locked()
            self.speed = float(speed)
        self._send()

    def step(self, seconds: float = 0.1) -> None:
        """Avanza `seconds` de tiempo simulado y se queda en pausa. Si el reloj
        corría, primero publica la pausa y luego el paso (dos /clock): así los
        nodos ven el paso con el reloj ya en pausa, como un salto, y no como
        atraso suyo."""
        if not (0 < seconds <= 60):
            raise ValueError("el paso debe estar entre 0 y 60 s")
        with self._lock:
            self._advance_locked()
            was_running = not self.paused
            self.paused = True
        if was_running:
            self._send()
        with self._lock:
            self._advance_locked()
            self.t += int(seconds * 1e9)
        self._send()

    @contextlib.contextmanager
    def held(self):
        """Detiene el tiempo mientras dura el `with`, aparte de la pausa del usuario (agmen play lo usa mientras
        espera al hub; RFC 0013 §5.1, B7). El tiempo sigue donde quedó, y lo que el usuario pida mientras tanto
        (pause, resume, set_speed, step) vale: al salir, el reloj corre solo si él no lo tiene en pausa. Un paso
        (step) sí avanza el tiempo aquí. info()["paused"] sigue diciendo la pausa del usuario. No se anida.
        No poder publicar /clock no es un error aquí (ver _send): el tiempo se detiene y sigue igual."""
        try:
            self._hold(True)
            yield
        except BaseException:
            with contextlib.suppress(Exception):   # el error que importa es el que ya venía; `_held` ya quedó en False
                self._hold(False)
            raise
        self._hold(False)

    def _hold(self, on: bool) -> None:
        with self._lock:
            self._advance_locked()
            self._held = on
        self._send(must_publish=False)

    def seek(self, t: int) -> None:
        """Salta a `t` (solo hacia adelante: el reloj de los nodos nunca regresa)."""
        with self._lock:
            self._advance_locked()
            self.t = max(self.t, int(t))
        self._send()

    def now(self) -> int:
        """El tiempo de ahora (ns), sin publicar."""
        with self._lock:
            self._advance_locked()
            return self.t

    def info(self) -> dict:
        with self._lock:
            self._advance_locked()
            return {"mode": self.mode, "source": "agmen", "t": self.t / 1e9, "speed": self.speed,
                    "paused": self.paused}

    # --- hilo ---
    def start(self) -> None:
        if self._publish:
            from .pubsub import Publisher

            self._pub = Publisher(Clock, "/clock")
        self._thread = threading.Thread(target=self._loop, name="agmen-clock-server", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        period = 1.0 / self.RATE_HZ
        nxt = time.monotonic()
        while not self._stop.is_set():
            try:
                self._send()
            except Exception as e:
                print(f"[agmen] ⚠ /clock: {e}", file=sys.stderr, flush=True)
            nxt += period
            self._stop.wait(max(0.0, nxt - time.monotonic()))

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._pub is not None:
            self._pub.close()


def external_info() -> dict:
    """Lo que el panel muestra cuando el tiempo lo manda un simulador."""
    st = state()
    return {"mode": mode(), "source": os.environ.get("AGMEN_CLOCK_SOURCE", ""), "t": st.t / 1e9,
            "speed": st.speed, "paused": st.paused, "received": st.received}
