"""agmen.mux — ¿quién manda? Prioridad de comandos entre varias fuentes.

Problema: el panel (teleop) y el cerebro autónomo le mandan órdenes al MISMO
motor. Si los dos hablan a la vez, el motor obedece a uno y luego al otro y
el robot se mueve a tirones.

Solución (como twist_mux en ROS): un nodo intermedio con una entrada por
fuente. Cada entrada tiene una prioridad; manda la de prioridad más alta que
haya hablado en los últimos `hold_ms`. Las demás se descartan. Cuando la de
arriba se calla, el mando regresa sola a la siguiente.

    cerebro  ──► 127.0.0.1:7511 (prioridad 1)  ┐
                                                ├─► mux ──► motor 127.0.0.1:7500
    teleop   ──► 127.0.0.1:7510 (prioridad 10) ┘

Reglas de seguridad:
  - El mux NUNCA inventa comandos: si nadie habla, no manda nada y el freno de
    seguridad del motor actúa igual que sin mux.
  - Todas las entradas deben mandar el MISMO tipo de mensaje (schema_id); si
    una manda otro, se descarta y se avisa.
  - A la salida, el mux es UNA sola fuente: pone su propio source_id y
    renumera seq, así el receptor sigue pudiendo medir pérdidas.
  - Los anuncios de esquema no cuentan como "hablar" (no roban el mando); el
    mux reenvía uno por segundo para que el receptor siga sabiendo el tipo.
  - Un comando con un número no finito (NaN, +inf, −inf) se descarta y no
    cuenta como hablar: si era del que manda, el freno por silencio del
    receptor actúa como siempre. Se cuenta en no_finitos y se avisa una vez
    por entrada y campo (sin el índice), con un tope de 8 campos por entrada.
  - La excepción (RFC 0013 §5.1, B1): en el JointCommand<N> estándar, NaN pasa
    en position, kp y kd, donde quiere decir "sin objetivo de posición" y "las
    ganancias de [[joints]]". Ese comando cuenta como hablar y sale con los
    mismos bytes: rellenar los NaN es del driver. Un NaN en velocity o effort
    (ahí "nada" es 0), un infinito en cualquier campo o un NaN en otro tipo,
    aunque se llame JointCommand, se descartan.
  - Un comando que no mide lo que mide su tipo, o que no viene en compact, se
    descarta como un error y tampoco cuenta como hablar: el actuador no lo
    podría leer. El primero de cada entrada se avisa siempre.
  - Mientras no llega el anuncio del tipo (el mux arrancó o se reinició
    después que el publicador), no se sabe qué bytes son números: no se
    reenvía ningún comando (tampoco cuenta como hablar). Se avisa una vez y se
    cuenta en sin_tipo; con el anuncio (a lo más ~1 s), todo sigue igual.

Quién manda (RFC 0012): con `--state /mux/<nombre>` (agmen run lo pone solo),
el mux publica un agmen.msgs.MuxEstado cada vez que cambia el mando y una vez
por segundo: la entrada que manda, su prioridad, desde cuándo y si la anterior
se calló. Lo que reenvía no cambia.

Nombres de articulaciones (RFC 0013 D6 = d): si la salida es un topic de
[[joints]], agmen run pone `--names a,b,c` (la lista de robot.toml) y el mux
la declara al hub en su salida y en cada entrada que es un topic. Así el hub
compara contra robot.toml a quien publica en una entrada, igual que a quien
publica en el comando, y require_names no deja al actuador sin dueño.

Uso directo (agmen run lo arma solo desde [[mux]] en robot.toml):

    agmen mux --out 127.0.0.1:7500 --hold-ms 300 \\
              --in teleop=127.0.0.1:7510@10 --in cerebro=127.0.0.1:7511@1
"""

from __future__ import annotations

import collections.abc
import math
import os
import re
import select
import struct
import sys
import threading
import time
from dataclasses import dataclass

from . import hubproto as hp
from . import joints, schema, wire
from .pubsub import RawPublisher, RawSubscriber, _bind_sender, joint_names_for


@dataclass
class MuxInput:
    name: str
    listen: str
    priority: int


def parse_input(text: str) -> MuxInput:
    """'teleop=/cmd/teleop@10' o 'teleop=127.0.0.1:7510@10' → MuxInput."""
    try:
        name, rest = text.split("=", 1)
        listen, prio = rest.rsplit("@", 1)
        listen = listen.strip()
        if hp.is_topic(listen):
            hp.check_topic(listen)
        else:
            host, port = listen.rsplit(":", 1)
            int(port)
        return MuxInput(name.strip(), listen, int(prio))
    except ValueError:
        raise ValueError(f"entrada inválida '{text}': usa nombre=topic@prioridad o nombre=ip:puerto@prioridad, "
                         f"ej. teleop=/cmd/teleop@10") from None


def _addr(text: str) -> tuple[str, int]:
    host, port = text.rsplit(":", 1)
    return host, int(port)


# Los campos del JointCommand<N> estándar donde NaN quiere decir algo (RFC 0013 §3.4 y §5.1, B1).
JOINT_COMMAND_NAN_OK = ("position", "kp", "kd")


def is_joint_command(root: schema.Struct) -> bool:
    """¿Es el JointCommand<N> estándar, para algún N? Compara el esquema completo con el que arma agmen.joints: un
    tipo propio que solo se llama igual, no lo es."""
    first = root.fields[0].type if root.fields else None
    return isinstance(first, schema.Array) and root.canonical() == joints.schema_body("JointCommand", first.n)


NONFINITE_MAX_WARNINGS = 8     # avisos de valor no finito por entrada, uno por campo (un tipo puede tener cientos)

WAIT_S = 0.05            # lo más que espera cada vuelta de run(): así ve a tiempo que la activa se calló
RETRY_S = 0.02           # si no se pudo esperar a todas juntas, cada cuánto se revisan una por una
DRAIN_MAX = 64           # mensajes que se leen de una entrada por vuelta: la que inunda no retrasa a las demás
STATE_EVERY_S = 1.0      # el estado se repite cada segundo: quien llega tarde lo sabe en ~1 s


def state_topic(name: str) -> str:
    """El topic del estado de un [[mux]]: /mux/<nombre>, con las letras que no
    valen en un topic cambiadas por '_' (ej. "ruedas traseras" → /mux/ruedas_traseras)."""
    seg = "".join(c if (c.isascii() and c.isalnum()) or c == "_" else "_" for c in name) or "mux"
    return f"/mux/{seg}"


class Mux:
    def __init__(self, inputs: list[MuxInput], output: str, hold_ms: float = 300.0, log=print,
                 state: str | None = None, name: str = "", names=None) -> None:
        """`names`: la lista de [[joints]] que lleva la salida (RFC 0013 D6 = d; agmen run la pasa con --names
        cuando la salida es el topic de un [[joints]]). El mux la declara al hub en su salida y en cada entrada
        que es un topic: así el hub compara contra robot.toml a quien publica en una entrada."""
        if not inputs:
            raise ValueError("el mux necesita al menos una entrada")
        if names is not None:
            if not hp.is_topic(output):
                raise ValueError(f"--names va con una salida que es un topic (la lista se le declara al hub), y "
                                 f"'{output}' es una dirección. Usa un topic en --out, o no pases --names")
            # La misma revisión que un Publisher (también rechaza set y dict: no tienen orden fijo). Un set o un dict
            # solo llega desde Python (por la consola --names es un texto): ese error habla de `names`.
            unordered = isinstance(names, (collections.abc.Set, collections.abc.Mapping))
            names = joint_names_for(None, output, names, "Mux", "names" if unordered else "--names")
        self.names: tuple[str, ...] | None = names
        labels = [i.name for i in inputs]
        if len(set(labels)) != len(labels):
            raise ValueError("dos entradas del mux tienen el mismo nombre")
        prios = [i.priority for i in inputs]
        if len(set(prios)) != len(prios):
            raise ValueError("dos entradas del mux tienen la misma prioridad: así no se sabe quién manda")
        self.inputs = sorted(inputs, key=lambda i: -i.priority)   # la más importante primero
        self.output = output
        self.hold = hold_ms / 1000.0
        self.log = log
        self._wait_warned = False
        self._unreadable_inputs: set[str] = set()   # entradas que el sistema no deja leer, ya avisadas
        self.rx: dict[str, RawSubscriber] = {}
        for inp in self.inputs:
            try:
                # Un topic ("/cmd/teleop") o una dirección. En un topic, con la lista heredada (si hay).
                rx = RawSubscriber(inp.listen, names=names if hp.is_topic(inp.listen) else None)
            except OSError as e:
                self.close()
                raise OSError(f"no se pudo escuchar la entrada '{inp.name}' en {inp.listen}: {e}") from None
            except ValueError as e:   # (el registro con la lista no cabe en un datagrama: lo dice el texto)
                self.close()
                raise ValueError(f"la entrada '{inp.name}': {e}") from None
            self.rx[inp.name] = rx
        # Salida: a un topic (se registra en el hub al conocer el tipo) o a una dirección.
        try:
            self.pub = RawPublisher(output, names=names) if hp.is_topic(output) else None
        except (OSError, ValueError):
            self.close()
            raise
        try:
            self.dest = None if self.pub else _addr(output)
            self.out = wire.udp_socket()
            if self.dest is not None:
                self.out = _bind_sender(self.out, self.dest)
        except (OSError, ValueError):   # (sin puertos, por ejemplo): las entradas no se quedan abiertas
            self.close()
            raise
        self.source_id = wire.new_source_id()
        self.last_rx: dict[str, float] = {}
        self.type_id: int | None = None         # schema_id del primer anuncio aceptado (los datos no lo fijan)
        self._type_from: str | None = None      # la entrada que trajo ese primer anuncio
        self._other_type_warned: set[str] = set()
        self._unreadable_warned: set[tuple[str, str]] = set()   # (entrada, motivo) ya avisados
        self.schema_text: str | None = None
        self._announced_at: float | None = None
        self.out_seq = 0
        self.active: str | None = None
        self.forwarded = {i.name: 0 for i in self.inputs}
        self.dropped = {i.name: 0 for i in self.inputs}
        self.errors = {i.name: 0 for i in self.inputs}
        self.nonfinite = {i.name: 0 for i in self.inputs}   # comandos con NaN o infinito, descartados
        self._nonfinite_warned: dict[str, set[str]] = {i.name: set() for i in self.inputs}   # campos ya avisados
        self.untyped = {i.name: 0 for i in self.inputs}     # comandos antes del anuncio del tipo, descartados
        self._untyped_warned = False
        # (formato, los [(índice, campo)] que deben ser finitos, y los que aceptan NaN pero no infinito)
        self._floats: tuple[struct.Struct, list[tuple[int, str]], list[tuple[int, str]]] | None = None
        self._joint_command = False             # el tipo es el JointCommand<N> estándar
        self._type_name = ""
        self._size = 0                          # bytes del payload del tipo (lo fija _set_type)
        self._last_error_log = 0.0
        # Quién manda (RFC 0012): agmen.msgs.MuxEstado en `state` (ej. /mux/ruedas).
        self.name = name or "mux"
        self.since_ns = wire.now_ns()           # desde cuándo manda la activa (o nadie)
        self.previous: MuxInput | None = None   # la que mandaba antes
        self.quiet = False                      # el último cambio fue porque 'previous' se calló
        self.changes = 0
        self.last_source: dict[str, int] = {}   # entrada → source_id de su último mensaje
        self._state_at: float | None = None
        self.state_pub = None
        if state:
            from .msgs import MuxEstado
            from .pubsub import Publisher

            hp.check_topic(state)
            self._state_cls = MuxEstado
            self.state_pub = Publisher(MuxEstado, state)

    # --- decisión ---
    def _who_commands(self, now: float) -> MuxInput | None:
        for inp in self.inputs:                     # ya ordenadas por prioridad
            t = self.last_rx.get(inp.name)
            if t is not None and now - t <= self.hold:
                return inp
        return None

    def _update_active(self, now: float) -> MuxInput | None:
        who = self._who_commands(now)
        name = who.name if who else None
        if name != self.active:
            before = next((i for i in self.inputs if i.name == self.active), None)
            if who is None:
                self.log(f"nadie manda (sin mensajes en {self.hold * 1000:.0f} ms): "
                         f"no se reenvía nada y el receptor aplica su freno de seguridad")
            else:
                self.log(f"manda '{who.name}' (prioridad {who.priority})")
            self.active = name
            # La anterior "se calló" si el mando pasó a una de menos prioridad (o a nadie):
            # si hubiera seguido hablando, seguiría mandando ella.
            self.previous = before
            self.quiet = before is not None and (who is None or who.priority < before.priority)
            self.since_ns = wire.now_ns()
            self.changes += 1
            self.publish_state(now)
        return who

    def state(self) -> dict:
        """El estado de ahora, con los campos de agmen.msgs.MuxEstado."""
        who = next((i for i in self.inputs if i.name == self.active), None)
        return {"mux": self.name, "entrada": who.name if who else "", "topic": who.listen if who else "",
                "prioridad": who.priority if who else 0, "desde": self.since_ns,
                "antes": self.previous.name if self.previous else "", "callada": self.quiet,
                "fuente": self.last_source.get(who.name, 0) if who else 0, "cambios": self.changes}

    def publish_state(self, now: float) -> None:
        if self.state_pub is None:
            return
        self._state_at = now
        try:
            self.state_pub.publish(self._state_cls(**self.state()))
        except (OSError, wire.WireError) as e:      # sin hub o sin red: el mux sigue arbitrando igual
            self._error_state(e)

    def _error_state(self, e: Exception) -> None:
        now = time.monotonic()
        if now - self._last_error_log > 5.0:
            self.log(f"⚠ no pude publicar quién manda: {e}")
            self._last_error_log = now

    def _error(self, inp: MuxInput, text: str) -> None:
        self.errors[inp.name] += 1
        now = time.monotonic()
        if now - self._last_error_log > 1.0:        # máx. un aviso por segundo
            self.log(f"⚠ '{inp.name}': {text} (descartado; {self.errors[inp.name]} en total)")
            self._last_error_log = now

    def _set_type(self, text: str) -> None:
        """Con el esquema ya conocido: su nombre, cuánto mide y dónde están sus números de punto flotante (los únicos
        que pueden ser NaN o infinito), en el orden en que los da el struct.Struct del tipo, y en cuáles vale NaN
        (solo en position, kp y kd del JointCommand<N> estándar)."""
        layout = schema.Layout(text)
        self._type_name = layout.name
        self._size = layout.size
        paths: list[str | None] = []

        def walk(t, where: str) -> None:
            if isinstance(t, schema.Prim):
                paths.append(where if t.name in ("f32", "f64") else None)
            elif isinstance(t, schema.Array):
                for k in range(t.n):
                    walk(t.elem, f"{where}[{k}]")
            else:
                for f in t.fields:
                    walk(f.type, f"{where}.{f.name}" if where else f.name)

        walk(layout.root, "")
        floats = [(k, p) for k, p in enumerate(paths) if p is not None]
        self._joint_command = is_joint_command(layout.root)
        nan_ok = JOINT_COMMAND_NAN_OK if self._joint_command else ()
        strict = [(k, p) for k, p in floats if p.split("[", 1)[0] not in nan_ok]
        lax = [(k, p) for k, p in floats if p.split("[", 1)[0] in nan_ok]
        self._floats = (layout._struct, strict, lax) if floats else None

    def _non_finite(self, payload) -> tuple[str, float] | None:
        """Un campo del comando con un valor no finito que ahí no vale (campo, valor), o None. Primero los que deben
        ser finitos y luego los que aceptan NaN. `payload` ya mide lo que mide el tipo."""
        if self._floats is None:
            return None
        fmt, strict, lax = self._floats
        vals = fmt.unpack(payload)
        for k, name in strict:
            if not math.isfinite(vals[k]):
                return name, vals[k]
        for k, name in lax:
            if math.isinf(vals[k]):
                return name, vals[k]
        return None

    def _drop_non_finite(self, inp: MuxInput, field: str, value: float) -> None:
        self.nonfinite[inp.name] += 1
        warned = self._nonfinite_warned[inp.name]
        if len(warned) >= NONFINITE_MAX_WARNINGS:
            return
        base = re.sub(r"\[\d+\]", "", field)        # una vez por campo, no por articulación
        if base in warned:
            return
        warned.add(base)
        what_to_do = "Revisa ese nodo."
        if self._joint_command and base not in JOINT_COMMAND_NAN_OK:      # velocity o effort
            bad = "NaN" if math.isnan(value) else "infinito"
            what_to_do = (f"En JointCommand, '{base}' no acepta {bad}: si no quieres nada ahí, manda 0 (NaN solo vale "
                          f"en position, kp y kd). Corrige ese nodo.")
        elif self._joint_command:       # position, kp o kd: aquí solo llega un infinito
            meaning = "sin objetivo de posición" if base == "position" else "se usa la ganancia de [[joints]]"
            what_to_do = (f"En JointCommand, '{base}' no acepta infinito: si no quieres nada ahí, manda NaN "
                          f"({meaning}). Corrige ese nodo.")
        elif self._type_name == "JointCommand":
            what_to_do = ("Ese tipo se llama JointCommand, pero su esquema no es el estándar: por eso no se acepta NaN "
                          "en ningún campo (y un infinito no se acepta en ningún tipo). Usa JointCommand[N] de "
                          "agmen.msgs (en C++, agmen::msgs::JointCommand<N>), o manda números finitos.")
        if len(warned) == NONFINITE_MAX_WARNINGS:
            what_to_do += (f" (Ya van {NONFINITE_MAX_WARNINGS} campos de '{inp.name}' con este problema: no aviso de "
                           f"más; la cuenta sigue en no_finitos.)")
        print(f"[agmen] ⚠ mux '{self.output}': descarté un comando de '{inp.name}' con un valor no finito "
              f"({field}={value}). {what_to_do}", file=sys.stderr, flush=True)

    def _drop_untyped(self, inp: MuxInput) -> None:
        self.untyped[inp.name] += 1
        if not self._untyped_warned:
            self._untyped_warned = True
            print(f"[agmen] ⚠ mux '{self.output}': todavía no conozco el tipo de los mensajes; no reenvío comandos "
                  f"hasta que llegue su anuncio (a lo más ~1 s).", file=sys.stderr, flush=True)

    def _drop_other_type(self, inp: MuxInput, schema_id: int, text: str | None) -> None:
        what = f" ({text})" if text else ""
        expected = self.schema_text or f"{self.type_id:#018x}"
        if inp.name in self._other_type_warned:
            self._error(inp, f"manda otro tipo de mensaje (schema_id {schema_id:#018x}{what}; se esperaba {expected})")
            return
        self._other_type_warned.add(inp.name)       # una vez por entrada, aunque haya otros avisos ese segundo
        self.errors[inp.name] += 1
        print(f"[agmen] ⚠ mux '{self.output}': la entrada '{inp.name}' manda otro tipo de mensaje (schema_id "
              f"{schema_id:#018x}{what}); el mux ya usa {expected}, que anunció primero '{self._type_from}'. "
              f"Descarto lo de '{inp.name}': revisa ese nodo.", file=sys.stderr, flush=True)
        self._last_error_log = time.monotonic()     # el siguiente descarte no repite el aviso enseguida por _error

    def _drop_unreadable(self, inp: MuxInput, problem: str, text: str) -> None:
        """Un comando del tipo bueno que el receptor no podría leer. `problem`: cuál de los motivos ("tamaño",
        "encoding"); el primero de cada entrada se dice siempre, aunque otra entrada llene el tope de _error."""
        if (inp.name, problem) in self._unreadable_warned:
            self._error(inp, text)
            return
        self._unreadable_warned.add((inp.name, problem))
        self.errors[inp.name] += 1
        print(f"[agmen] ⚠ mux '{self.output}': la entrada '{inp.name}' {text}. Lo descarto.",
              file=sys.stderr, flush=True)
        self._last_error_log = time.monotonic()     # como en _drop_other_type

    def _forward(self, data: bytes, seq: int | None) -> None:
        out = bytearray(data)
        struct.pack_into("<Q", out, wire.SOURCE_OFFSET, self.source_id)
        if seq is not None:
            struct.pack_into("<Q", out, wire.SEQ_OFFSET, seq)
        if self.pub is not None:
            self.pub.send(out)            # pone el topic de salida y su source_id
            return
        try:
            self.out.sendto(out, self.dest)
        except ConnectionResetError:   # Windows: nadie escuchaba el envío anterior
            pass

    def handle(self, inp: MuxInput, data: bytes, now: float) -> bool:
        """Procesa un paquete de la entrada `inp`. Devuelve True si se reenvió."""
        text = None
        try:
            env, payload = wire.parse(data)
            if env.encoding == wire.ENC_SCHEMA:
                _, text = wire.read_announcement(env, payload)
        except wire.WireError as e:
            self._error(inp, str(e))
            return False
        if self.type_id is None and text is None:
            # Un dato antes del primer anuncio no fija el tipo (podría ser de otro tipo y dejar al actuador sin
            # mando hasta reiniciar el mux): se descarta y se cuenta en sin_tipo.
            self._drop_untyped(inp)
            return False
        if self.type_id is not None and env.schema_id != self.type_id:
            self._drop_other_type(inp, env.schema_id, text)
            return False

        if text is not None:
            # No cuenta como hablar: un anuncio no le quita el mando a nadie.
            if not schema.parse(text).size and self.schema_text != text:
                self._error(inp, f"manda un tipo con campos de tamaño variable ({schema.parse(text).name}): el "
                                 f"mux arbitra comandos de actuadores (tipos compact); los mensajes arrow "
                                 f"(RFC 0008) no pasan por él")
                return False
            if self.type_id is None:      # el primer anuncio aceptado fija el tipo
                self.type_id = env.schema_id
                self._type_from = inp.name
            if self.schema_text != text:
                self._set_type(text)
            self.schema_text = text
            if self.pub is not None:      # con topic, el RawPublisher anuncia por su cuenta
                self.pub.set_schema(text, schema.parse(text).name, env.schema_id)
            elif self._announced_at is None or now - self._announced_at >= 1.0:
                self._forward(data, None)
                self._announced_at = now
            return False

        if self.schema_text is None:  # sin el tipo no se ve si trae NaN: no toma ni sostiene el mando, no sale
            self._drop_untyped(inp)
            return False
        # Lo que el receptor no podría leer no toma ni sostiene el mando.
        if env.encoding != wire.ENC_COMPACT:
            self._drop_unreadable(inp, "encoding",
                                  f"mandó un comando con encoding={wire.ENCODINGS[env.encoding]} y {self._type_name} "
                                  f"va en compact: el receptor lo rechazaría. Revisa ese nodo")
            return False
        if len(payload) != self._size:
            self._drop_unreadable(inp, "tamaño",
                                  f"mandó un comando de {len(payload)} bytes y {self._type_name} mide {self._size}: "
                                  f"está incompleto o mal armado. Revisa ese nodo")
            return False
        bad = self._non_finite(payload)
        if bad is not None:          # como si esa entrada no hubiera hablado: no toma ni sostiene el mando
            self._drop_non_finite(inp, *bad)
            return False
        self.last_rx[inp.name] = now
        self.last_source[inp.name] = env.source_id
        who = self._update_active(now)
        if who is None or who.name != inp.name:
            self.dropped[inp.name] += 1
            return False
        try:
            self._forward(data, self.out_seq)
        except wire.HubRejected as e:   # el hub no dejó registrar la salida: se dice igual que en una entrada
            # El texto del hub, sin caracteres de control y sin su punto final (el de aquí no se duplica).
            said = "".join(c if c.isprintable() else "?" for c in str(e)).rstrip(" .")
            # El qué hacer, como posibilidades: el hub también rechaza si otro nodo del topic declaró otra lista o
            # usa otro tipo, y ahí reiniciar no arregla nada.
            self._error(inp, f"{said}. Mientras el hub rechace la salida, nada llega a '{self.output}'. Si corres "
                             f"agmen mux a mano, pasa --names con la lista de [[joints]] de robot.toml, en ese orden. "
                             f"Si lo lanzó agmen run: si el hub ya corría, puede ser de otro robot.toml (reinicia el "
                             f"robot); si otro nodo del topic declara otra lista o usa otro tipo, corrige ese nodo")
            return False
        self.out_seq += 1
        self.forwarded[inp.name] += 1
        return True

    def _ready(self, stop: threading.Event, pending: list[MuxInput]) -> list[MuxInput]:
        """Espera hasta WAIT_S y devuelve las entradas que tienen algo que leer, la más importante primero. Con
        `pending` (las que se quedaron a medias) no espera, y las incluye.

        Los sockets se piden en cada vuelta y nunca se guardan: cambian mientras el mux corre (cuando el hub pasa a
        modo red, cada entrada abre otros y cierra los de antes; RFC 0011 §2), y las conexiones TCP van y vienen."""
        socks = [s for rx in self.rx.values() for s in rx.filenos()]
        try:
            ready, _, _ = select.select(socks, [], [], 0 if pending else WAIT_S)
        except (OSError, ValueError) as e:
            return self._ready_one_by_one(stop, pending, len(socks), e)
        if not ready:
            return pending
        return [inp for inp in self.inputs
                if inp in pending or any(s in ready for s in self.rx[inp.name].filenos())]

    def _ready_one_by_one(self, stop: threading.Event, pending: list[MuxInput], n: int,
                          why: Exception) -> list[MuxInput]:
        """select() no pudo con todos los sockets juntos: se pregunta por cada entrada, con una pausa. Hay dos casos:
        - Windows: select() acepta a lo más 512 sockets por llamada. Una por una sí se puede: todas se leen.
        - Linux y macOS: select() no acepta un descriptor de 1024 o más. La entrada que tiene uno así tampoco se
          puede leer sola (RawSubscriber también usa select()): queda sorda y se dice. Las demás siguen.
        (Al cerrar también se llega aquí, con los sockets ya cerrados: no se dice nada.)"""
        if stop.is_set() or (not pending and stop.wait(RETRY_S)):
            return []
        found: list[MuxInput] = []
        unreadable: list[tuple[str, Exception]] = []
        for inp in self.inputs:
            try:
                if select.select(self.rx[inp.name].filenos(), [], [], 0)[0] or inp in pending:
                    found.append(inp)
            except (OSError, ValueError) as e:
                unreadable.append((inp.name, e))
        if stop.is_set():
            return []
        new = [(name, e) for name, e in unreadable if name not in self._unreadable_inputs]
        if new:
            self._unreadable_inputs.update(name for name, _ in new)
            names = [f"'{name}'" for name, _ in new]
            shown = ", ".join(names) if len(names) <= 4 else f"{len(names)} entradas (abajo, cuáles)"
            rest = ("Las demás entradas siguen" if len(unreadable) < len(self.inputs)
                    else "No queda ninguna entrada que pueda leer: este mux no reenvía nada")
            self.log(f"⚠ no puedo leer {shown}: lo que manden NO llega a '{self.output}' ({new[0][1]}). Este mux "
                     f"tiene demasiadas conexiones abiertas para este sistema ({n} sockets en {len(self.inputs)} "
                     f"entradas; en Linux y macOS no se puede leer un descriptor de 1024 o más). {rest}. Reparte las "
                     f"entradas en varios [[mux]] y reinicia el robot")
            if len(names) > 4:                      # todas, con su nombre, de 8 en 8
                for k in range(0, len(names), 8):
                    self.log(f"⚠ no puedo leer: {', '.join(names[k:k + 8])}")
        elif not unreadable and not self._wait_warned:
            self._wait_warned = True
            self.log(f"⚠ no pude esperar a las {len(self.inputs)} entradas a la vez ({n} sockets: {why}): las reviso "
                     f"una por una cada {RETRY_S * 1000:.0f} ms. Todas se leen, pero con más retraso y más CPU. Si te "
                     f"estorba, repártelas en varios [[mux]]")
        return found

    def _drain(self, inp: MuxInput) -> bool:
        """Lee lo que ya llegó a `inp`, hasta DRAIN_MAX mensajes. True si puede quedar más, que se lee en la vuelta
        siguiente, en orden: llegó al tope, o hubo un error (pudo llegar por TCP junto con comandos buenos, que ya
        no están en el socket: select() no avisaría de ellos). Cada error gasta lo que lo causó (el datagrama, o la
        conexión, que se cierra): no se repite solo."""
        rx = self.rx[inp.name]
        for _ in range(DRAIN_MAX):
            try:
                got = rx.receive_raw(0)     # (el control del hub lo procesa rx)
            except wire.WireError as e:
                self._error(inp, str(e))
                return True
            if got is None:
                return False
            self.handle(inp, got[0], time.monotonic())
        return True

    def run(self, stop: threading.Event) -> None:
        names = ", ".join(f"{i.name}={i.listen} (prioridad {i.priority})" for i in self.inputs)
        self.log(f"entradas: {names} → salida {self.output} · soltar el mando tras {self.hold * 1000:.0f} ms")
        if self.names is not None:
            n = len(self.names)
            shown = ", ".join(self.names) if n <= 4 else f"{', '.join(self.names[:2])} … {self.names[-1]}"
            self.log(f"declaro al hub la lista de robot.toml ({n} articulaciones: {shown}) en la salida y en las "
                     f"entradas que son topics")
        if self.state_pub is not None:
            self.log(f"quién manda: en {self.state_pub.topic} (agmen.msgs.MuxEstado)")
            self.publish_state(time.monotonic())
        pending: list[MuxInput] = []          # las que se quedaron a medias: se sigue sin esperar
        while not stop.is_set():
            pending = [inp for inp in self._ready(stop, pending) if self._drain(inp)]
            if self.pub is not None:
                self.pub._drain_locked()              # receptores nuevos de la salida (con el candado, como el latido)
            now = time.monotonic()
            self._update_active(now)                  # detecta cuando la fuente activa se calla
            if self.state_pub is not None and (self._state_at is None or now - self._state_at >= STATE_EVERY_S):
                self.publish_state(now)               # y una vez por segundo, para quien llega tarde

    def summary(self) -> str:
        parts = [f"{i.name}: reenviados={self.forwarded[i.name]} descartados={self.dropped[i.name]} "
                 f"errores={self.errors[i.name]} no_finitos={self.nonfinite[i.name]} "
                 f"sin_tipo={self.untyped[i.name]}" for i in self.inputs]
        return "resumen · " + " · ".join(parts)

    def close(self) -> None:
        for rx in getattr(self, "rx", {}).values():
            rx.close()
        if getattr(self, "pub", None) is not None:
            self.pub.close()
        if getattr(self, "state_pub", None) is not None:
            self.state_pub.close()
        if hasattr(self, "out"):
            self.out.close()


def main(args) -> int:
    from . import ensure_utf8_output
    from .cli import _wait_for_ctrl_c

    ensure_utf8_output()

    def log(text: str) -> None:
        print(f"[mux] {text}", flush=True)

    try:
        inputs = [parse_input(t) for t in args.inputs]
        names_arg = getattr(args, "names", None)
        names = None
        if names_arg is not None:
            try:
                names = hp.parse_joint_names(names_arg)
            except hp.ProtocolError as e:
                # El argumento, acotado y sin caracteres de control (como los demás textos de nombres: '?').
                shown = "".join(c if c.isprintable() else "?" for c in names_arg[:80])
                raise ValueError(f"--names {shown}{'…' if len(names_arg) > 80 else ''}: {e}") from None
        mux = Mux(inputs, args.out, args.hold_ms, log, state=getattr(args, "state", None),
                  name=getattr(args, "name", "") or os.environ.get("AGMEN_NODE", ""), names=names)
    except (ValueError, OSError) as e:
        print(f"[mux] error: {e}", file=sys.stderr)
        return 2
    stop = threading.Event()
    worker = threading.Thread(target=mux.run, args=(stop,), daemon=True)
    worker.start()
    try:
        _wait_for_ctrl_c(stop)
    finally:
        stop.set()
        worker.join(2)
        log(mux.summary())
        mux.close()
    return 0
