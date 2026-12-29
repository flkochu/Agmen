"""agmen hub — el directorio de topics de una máquina (RFC 0004).

    agmen hub                       # a mano (agmen run lo arranca solo)
    agmen hub --expect /imu=ImuSample --require /imu

Sabe qué topics hay, de qué tipo y quién publica y escucha cada uno. **No
toca los datos**: los nodos se mandan los mensajes directo. Si el hub se cae,
los datos siguen fluyendo; al volver, los latidos de los nodos le reconstruyen
la tabla en ~1 s.

Topics esperados (de robot.toml, [[topic]]): el hub avisa si alguien usa un
topic que no está declarado ("¿Quisiste decir /imu?"), si llega con otro tipo,
y si un topic obligatorio se queda sin nadie que lo publique.

Los nombres de las articulaciones (de robot.toml, [[joints]]; RFC 0013 §3.4, D6 = d):

    agmen hub --names /patas/cmd=FR_hip,FR_thigh,FR_calf --require-names /patas/cmd

Quien trae su propia lista la declara al registrarse (`names=`); el hub la compara
con la de robot.toml y con la de los demás endpoints del topic, y rechaza la que
no coincide. Ver Hub._check_names.

Los topics que mueven un marco (de robot.toml, [[frame]] topic; RFC 0013 §3.6):

    agmen hub --frame-topic /odom=base_link

Cuando alguien los anuncia, el hub avisa si su tipo no trae una pose. Ver Hub._check_frame_topic.
"""

from __future__ import annotations

import difflib
import errno
import os
import re
import socket
import sys
import threading
import time
import traceback
from collections import deque
from dataclasses import dataclass, field

from . import hubproto as hp
from . import relojes
from ._version import __version__


# Topics que pone Agmen mismo: no hace falta declararlos en robot.toml.
QUERY_MAX = 65507                       # lo que cabe en UN datagrama UDP (IPv4): así va `state` si cabe
PART_BYTES = 32 * 1024                  # si no cabe: partes de como mucho esto (RFC 0011 §9.1)
QUERY_RCVBUF = 4 * 1024 * 1024          # el búfer que pide quien pregunta (para que no se pierdan partes)
BURST_BYTES = 96 * 1024                 # de las partes, lo que sale de golpe; lo demás, tras BURST_S (sin bloquear
BURST_S = 0.002                         # al hub: entre tanda y tanda atiende lo que llegue)
OUTBOX_MAX = 16 * 1024 * 1024           # partes pendientes de salir, como mucho (lo demás no sale y se dice)
OUTBOX_ADDR_MAX = 4 * 1024 * 1024       # y por dirección (§10.3: un cliente que no lee no deja sin lista a otros)
# El tiempo de la simulación (RFC 0006); el árbol de marcos y los marcos que no se conocen de antemano (RFC 0013 §3.7).
BUILTIN_TOPICS = {"/clock": "Clock", "/frames": "FrameTree", "/tf": "FrameTransforms"}
BUILTIN_PREFIXES = {"/mux/": "MuxEstado"}   # quién manda en cada [[mux]] (RFC 0012)


def builtin_type(topic: str) -> str | None:
    """El tipo de un topic de Agmen (/clock, /frames, /mux/<nombre>), o None si es de tu robot."""
    if topic in BUILTIN_TOPICS:
        return BUILTIN_TOPICS[topic]
    return next((t for p, t in BUILTIN_PREFIXES.items() if topic.startswith(p)), None)


# schema_id de los tipos de agmen.msgs que el hub reconoce (los revisa test_frames_publicar.py). Van aquí escritos para
# que el hub no tenga que cargar los mensajes.
FRAME_TREE_SCHEMA = "d97346b4541ac88e"
POSE_SCHEMAS = {"Odometry": "284dc2a8b388e10f", "Pose": "0ddd001323c61ac4", "Transform": "6d70abe3cd89424f"}
# /frames sale cada segundo. Si lo publican dos, vale el primero mientras siga hablando: tras 3 s sin nada suyo, vale el
# otro (RFC 0013 §5.2). Lo usan agmen frame y el panel; está aquí porque el panel no carga los marcos si no hay.
SOURCE_GONE_S = 3.0

SHAPE_MAX = 80   # caracteres por lado en el aviso de dos esquemas distintos (que no salga una línea enorme)


def _schema_parts(text: str) -> tuple[str, list[str]] | None:
    """ "agmen/1 JointState{f32[2] position;f32[2] velocity}" → ("JointState", ["f32[2] position", …]).
    Los tipos anidados ("Vector3f{f32 x;…} v") quedan enteros en su campo. None si no tiene esa forma."""
    body = text.split(" ", 1)[1] if " " in text.split("{", 1)[0] else text   # sin "agmen/1 "
    name, brace, rest = body.partition("{")
    if not brace or not rest.endswith("}"):
        return None
    fields, depth, start = [], 0, 0
    inner = rest[:-1]
    for k, c in enumerate(inner):
        depth += (c == "{") - (c == "}")
        if c == ";" and depth == 0:
            fields.append(inner[start:k])
            start = k + 1
    if inner:
        fields.append(inner[start:])
    return name, fields


# Lo que no se imprime tal cual en la terminal de OTRO nodo: controles C0 y C1 (ESC de las secuencias ANSI,
# saltos de línea, CSI = U+009B) y los que cambian la dirección del texto (U+202E y compañía).
_UNSAFE = re.compile(r"[\x00-\x1f\x7f-\x9f\u061c\u200e\u200f\u202a-\u202e\u2066-\u2069]")


def _clean(text: str) -> str:
    """El texto de un esquema lo manda un nodo: antes de ponerlo en un aviso, lo que no se ve se cambia por '?'."""
    return _UNSAFE.sub("?", text)


def _cut(text: str, limit: int) -> str:
    return text if len(text) <= limit else text[:limit - 1] + "…"


def schema_difference(a: str, b: str, limit: int = SHAPE_MAX) -> tuple[str, str]:
    """Cada esquema acotado alrededor del primer campo en que cambian, para un aviso:
    ("JointState{f32[12] position;…}", "JointState{f32[2] position;…}"). Un texto vacío (no se
    conoce) queda vacío; si no se conoce el otro, se muestra el primer campo. Los caracteres de control
    y de dirección del texto salen como '?'."""
    a, b = _clean(a), _clean(b)
    pa, pb = (_schema_parts(a) if a else None), (_schema_parts(b) if b else None)
    fa, fb = (pa[1] if pa else []), (pb[1] if pb else [])
    k = 0
    if pa and pb:
        while k < len(fa) and k < len(fb) and fa[k] == fb[k]:
            k += 1
        if k == len(fa) == len(fb):   # los mismos campos (cambia otra cosa): el texto entero, acotado
            return _cut(a, limit), _cut(b, limit)

    def show(text: str, parts, fields: list[str]) -> str:
        if not text:
            return ""
        if parts is None:
            return _cut(text, limit)
        name = parts[0]
        count = (f" ({len(fields)} campo{'' if len(fields) == 1 else 's'})" if pa and pb and len(fa) != len(fb)
                 else "")
        if k >= len(fields):
            return _cut(f"{name}{{{'…' if fields else ''}}}{count}", limit)
        before = "…;" if k > 0 else ""
        after = ";…" if k + 1 < len(fields) else ""
        room = max(8, limit - len(name) - len(before) - len(after) - len(count) - 2)
        return _cut(f"{name}{{{before}{_cut(fields[k], room)}{after}}}{count}", limit)

    return show(a, pa, fa), show(b, pb, fb)


@dataclass
class Endpoint:
    id: str
    kind: str                 # "pub" | "sub"
    node: str
    pid: str
    topic: str                # "*" = todos (solo sub)
    schema: str               # hex de 16 dígitos, o "*" (solo sub)
    addr: tuple[str, int]     # pub: de dónde late (ahí recibe "subs"); sub: dónde recibe datos (UDP)
    type: str = ""
    tcp: int = 0              # sub: puerto TCP donde recibe mensajes arrow (0 = no recibe)
    text: str = ""
    last_seen: float = field(default_factory=time.monotonic)
    machine: str = ""         # "" = de esta computadora; si no, la [[machine]] donde vive (modo red)
    net: bool = False         # sub local: su puerto escucha en la red (net=1)
    src: tuple[str, int] = ("", 0)   # de dónde late (para un sub de fuera: el proceso que lo registra)
    local_since: float | None = None  # sub local sin net=1 en modo red: desde cuándo
    solo: frozenset[str] | None = None  # sub de fuera: solo se le da a estos Publisher locales (None: a todos; §9.2)
    names: tuple[str, ...] | None = None  # la lista de articulaciones que declaró (RFC 0013 D6); None = ninguna


def net_ip_from_env() -> str | None:
    """AGMEN_NET_IP (variable para pruebas, RFC 0011 §2 y §7): la IP de "esta computadora" para tener dos
    en una (127.0.0.1 y 127.0.0.2). None si no está. Inválida o que no es de esta computadora: error claro."""
    text = os.environ.get("AGMEN_NET_IP", "").strip()
    if not text:
        return None
    try:
        hp.parse_ipv4(text)
    except hp.ProtocolError as e:
        raise hp.ProtocolError(f"AGMEN_NET_IP={text}: {e}. Es una variable para pruebas: quítala si no la "
                               f"pusiste tú") from None
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind((text, 0))
    except OSError as e:
        raise OSError(f"AGMEN_NET_IP={text} no es una IP de esta computadora ({e}): pon una que tenga (para "
                      f"pruebas, una de 127.0.0.x) o quita la variable") from None
    finally:
        s.close()
    return text


@dataclass
class Expected:
    topic: str
    type: str = ""            # "" = cualquier tipo
    required: bool = False


@dataclass
class JointNames:
    """La lista de [[joints]] de robot.toml para un topic (RFC 0013 §3.4, D6 = d): --names y --require-names."""
    topic: str
    names: tuple[str, ...]
    required: bool = False    # require_names: quien publique aquí debe declarar su lista


UNEXPECTED_MAX = 20   # errores inesperados distintos (tipo + archivo:línea) que se dicen uno por uno; los demás, juntos
UNEXPECTED_SHOWN = 200   # caracteres del error inesperado en esa línea
UNEXPECTED_REPEAT_S = 60.0   # un error inesperado que se repite: "pasó K veces más", como mucho una vez cada esto
BAD_LINE_SHOWN = 400   # caracteres, como mucho, del `error` que contesta a una línea que no se pudo leer
BAD_LINES_ANSWERED = 16   # líneas que no se pudieron leer que se contestan por datagrama (las demás, al log)
# El id de una línea que no se pudo leer, sacado en crudo (sin '%XX'): como el id de un endpoint (tables._ID_RE) o,
# si lo registró el puente, "<computadora>.<id>". Si no tiene esa forma no se usa (no se contesta).
_RAW_ID_RE = re.compile(r"^(?:[A-Za-z0-9_-]{1,64}\.)?[A-Za-z0-9_-]{1,64}$")
_OTHERS = ("", "")     # la clave de _unexpected para los errores inesperados pasado el tope (todos juntos)
NAMES_SHOWN = 2       # nombres que se muestran de cada lista en un rechazo, desde la primera diferencia
NODE_SHOWN = 64       # caracteres del nombre de un nodo (y de su computadora) en los textos del hub (Hub._who)


def _raw_id(line: str) -> str | None:
    """El id de una línea que no se pudo leer, tal como vino (sin '%XX': un id normal es ASCII), o None si no trae
    uno con la forma de un id (_RAW_ID_RE). Con id= repetido, el último (como hp.parse_line). No se fía de él: solo
    va en el `error` que se le contesta a quien mandó el datagrama."""
    parts = line.strip().split(" ")
    if len(parts) < 2 or parts[0] != hp.PREFIX:
        return None
    ids = [p[3:] for p in parts[2:] if p.startswith("id=")]
    return ids[-1] if ids and _RAW_ID_RE.fullmatch(ids[-1]) else None


def _unexpected_key(e: BaseException) -> tuple[str, str]:
    """(tipo, 'archivo.py:línea') de un error inesperado: solo el nombre del archivo, sin la ruta. El frame es el
    último que está dentro del paquete agmen (el último del traceback puede caer en la biblioteca estándar, como
    re/__init__.py o socket.py, y no diría dónde está el error de Agmen); si ninguno es de agmen, el último."""
    kind = _cut(_clean(type(e).__name__), 80)
    tb = traceback.extract_tb(e.__traceback__)
    if not tb:
        return kind, "?"
    ours = [fr for fr in tb if _in_agmen(fr.filename)]
    fr = ours[-1] if ours else tb[-1]
    return kind, _cut(_clean(f"{os.path.basename(fr.filename)}:{fr.lineno}"), 80)


_AGMEN_DIR = os.path.normcase(os.path.dirname(os.path.abspath(__file__)))


def _in_agmen(filename: str) -> bool:
    """¿El archivo es del paquete agmen (este directorio o uno de adentro)?"""
    try:
        path = os.path.normcase(os.path.abspath(filename))
    except (TypeError, ValueError):
        return False
    return path == _AGMEN_DIR or path.startswith(_AGMEN_DIR + os.sep)


def names_difference(a: tuple[str, ...], b: tuple[str, ...]) -> tuple[int, str, str]:
    """Dos listas distintas → (k, lo de a, lo de b): k es la primera posición en que cambian (desde 0) y cada lado
    muestra NAMES_SHOWN nombres desde ahí: ("FR_hip, FR_thigh…", "FL_hip, FL_thigh…"). Los nombres ya están
    revisados (hp.check_joint_names): no traen controles y miden como mucho hp.JOINT_NAME_MAX."""
    k = 0
    while k < len(a) and k < len(b) and a[k] == b[k]:
        k += 1

    def show(x: tuple[str, ...]) -> str:
        before = "…, " if k > 0 else ""
        part = x[k:k + NAMES_SHOWN]
        if not part:
            return f"{before.rstrip(', ')} (ahí termina)" if before else "(nada)"
        return before + ", ".join(part) + ("…" if k + NAMES_SHOWN < len(x) else "")

    return k, show(a), show(b)


def _where_differ(k: int, a: tuple[str, ...], b: tuple[str, ...]) -> str:
    """'cambian desde la articulación 3 de 12', o con largos distintos, cuántos trae cada lista en el orden de la
    frase (primero la del que llega): 'cambian desde la articulación 12; 11 nombres contra 12'. Sin repetir quién es
    cada uno (ya lo dice la frase): así el texto cabe entero en el error que pasa el puente entre computadoras."""
    if len(a) == len(b):
        return f"cambian desde la articulación {k + 1} de {len(a)}"
    return f"cambian desde la articulación {k + 1}; {len(a)} nombres contra {len(b)}"


def _names_hint(names: tuple[str, ...]) -> str:
    """'FR_hip, FR_thigh… (12 nombres)': para decir cuál es la lista de robot.toml en un aviso."""
    more = "…" if len(names) > NAMES_SHOWN else ""
    return f"{', '.join(names[:NAMES_SHOWN])}{more} ({len(names)} nombre{'' if len(names) == 1 else 's'})"


def ephemeral_range() -> tuple[int, int]:
    """Los puertos que el sistema reparte a quien no pide uno: en Linux los dice /proc (de fábrica, 32768 a 60999); en
    Windows y macOS, los de fábrica."""
    try:
        with open("/proc/sys/net/ipv4/ip_local_port_range", encoding="ascii") as f:
            low, high = f.read().split()
            return int(low), int(high)
    except (OSError, ValueError):
        return 49152, 65535


# Lo que puede seguir a `agmen` en una línea de comando: se copia solo si es una de estas palabras.
_AGMEN_COMMANDS = ("hub", "run", "agent", "mux", "web", "frame", "topic", "node", "echo", "play", "record")


def _program(args: list[str], comm: str) -> str:
    """El nombre del programa, sin sus argumentos: ahí puede ir una clave, y esto acaba en el log. Con un intérprete de
    Python, también el módulo (-m) o el guion; de agmen, además, cuál de sus comandos (así se sabe si es un agmen hub).
    `args`: su línea de comando. `comm`: como lo llama el sistema, para el que reescribió la suya."""
    first = args[0] if args else ""
    if not first or any(c.isspace() for c in first):         # sin línea, o reescrita: "postgres: ana 10.0.0.2 …"
        return comm or "sin nombre"
    name, rest = os.path.basename(first), args[1:]
    if re.fullmatch(r"(python|pypy)[\d.]*", name):
        what, rest = _python_target(rest)
        if what in ("-c", ""):
            return f"{name} {what}".strip()
        name, last = f"{name} {what}", what.removeprefix("-m ")
    else:
        last = name
    return f"{name} {rest[0]}" if last == "agmen" and rest and rest[0] in _AGMEN_COMMANDS else name


def _python_target(args: list[str]) -> tuple[str, list[str]]:
    """De los argumentos de python: ("-m módulo", "-c", "guion.py" o "", lo que le sigue)."""
    i = 0
    while i < len(args):
        arg = args[i]
        i += 1
        if not arg.startswith("-") or arg == "-":
            return ("" if arg == "-" else os.path.basename(arg)), args[i:]
        if arg.startswith("--"):
            i += arg == "--check-hash-based-pycs"             # la única larga que lleva su valor aparte
            continue
        for k, letter in enumerate(arg[1:], 2):               # juntas: -um agmen, -Werror
            if letter == "c":
                return "-c", []
            if letter in "mWX":
                value = arg[k:]
                if not value:
                    value, i = (args[i] if i < len(args) else ""), i + 1
                if letter == "m":
                    return (f"-m {value}" if re.fullmatch(r"[\w.]+", value) else ""), args[i:]
                break
    return "", []


def _udp_owner(host: str, port: int) -> str:
    """Quién tiene abierto host:port en UDP, si el sistema lo dice (Linux, y solo de tus propios procesos). El mismo
    número en otra IP no estorba y no cuenta; 0.0.0.0 (o ::) choca con todas."""
    try:
        # /proc escribe la IP como un entero del procesador; en udp6, una IPv4 son los últimos 8 dígitos.
        mine = f"{int.from_bytes(socket.inet_aton(socket.gethostbyname(host)), sys.byteorder):08X}"
        any4, mapped = "0" * 8, f"{'0' * 16}{int.from_bytes(bytes([0, 0, 255, 255]), sys.byteorder):08X}"

        def clashes(local: str) -> bool:
            ip, p = local.rsplit(":", 1)
            if int(p, 16) != port:
                return False
            if len(ip) == 32:
                if ip == "0" * 32:
                    return True
                if not ip.startswith(mapped):
                    return False
                ip = ip[24:]
            return ip == mine or any4 in (ip, mine)

        inodes = set()
        for table in ("/proc/net/udp", "/proc/net/udp6"):
            if os.path.exists(table):
                with open(table, encoding="ascii") as f:
                    inodes |= {x[9] for x in map(str.split, f.readlines()[1:]) if clashes(x[1])}
        links = {f"socket:[{i}]" for i in inodes}
        for pid in filter(str.isdigit, os.listdir("/proc") if links else []):
            try:
                if any(os.readlink(f"/proc/{pid}/fd/{fd}") in links for fd in os.listdir(f"/proc/{pid}/fd")):
                    with open(f"/proc/{pid}/cmdline", "rb") as f:
                        args = f.read().decode(errors="replace").split("\0")
                    with open(f"/proc/{pid}/comm", encoding="utf-8", errors="replace") as f:
                        comm = f.read().strip()
                    return f"el proceso {pid} ({_cut(_clean(_program(args, comm)), 120)})"
            except OSError:
                continue                       # terminó, o es de otro usuario
    except (OSError, ValueError, IndexError):
        pass
    return "otro programa"


class Hub:
    def __init__(self, listen: str = hp.DEFAULT_HUB, expected: list[Expected] | None = None,
                 log=print, grace_s: float = 5.0, robot: str = "", joints: list[JointNames] | None = None,
                 frames: dict[str, str] | None = None) -> None:
        host, port = listen.rsplit(":", 1)
        # Con AGMEN_NET_IP (solo pruebas), esa IP también es "esta computadora" (§7). Antes del socket.
        self.net_ip = net_ip_from_env()
        self.listen = listen
        self.robot = robot        # el robot que lo arrancó (agmen run): así otro agmen run sabe de quién es
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((host, int(port)))
        except OSError as e:
            raise OSError(f"no se pudo abrir el hub en {listen}: {e}. {self._why_not(listen, host, int(port), e)}") from None
        try:   # con cientos de endpoints de otra computadora, el puente le late muchas líneas de golpe (§9.1)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, QUERY_RCVBUF)
        except OSError:
            pass   # (lo que el sistema dé)
        self.sock.settimeout(0.25)
        # El socket lo cierra el hilo que lee (serve): quien pide cerrar marca el cierre y lo despierta (close).
        # Cerrarlo desde otro hilo mientras está en recvfrom da `OSError: [WinError 10038]` en Windows.
        self._close_lock = threading.Lock()
        self._closing = False     # alguien pidió cerrar
        self._serving = False     # serve está corriendo (es quien cierra el socket)
        self._closed = threading.Event()
        self.log = log
        self.endpoints: dict[str, Endpoint] = {}
        self.stats: dict[tuple[str, str, str, str], tuple[dict[str, str], float]] = {}
        self.expected = {e.topic: e for e in (expected or [])}
        # RFC 0013 D6 = d: topic → la lista de [[joints]]. Aparte de `expected`: no enciende el aviso de "no
        # declarado" de los demás topics.
        self.joints = {j.topic: j for j in (joints or [])}
        self.frames = dict(frames or {})   # topic → el [[frame]] que mueve (RFC 0013 §3.6). Tampoco enciende ese aviso
        self.grace_s = grace_s
        self.started = time.monotonic()
        self._warned: set = set()
        # Errores inesperados ya dichos (ver _unexpected_error): (tipo, archivo:línea) → [veces sin decir, dicho en].
        self._unexpected: dict[tuple[str, str], list] = {}
        self._missing: set[str] = set()
        self.lock = threading.Lock()
        # Modo red (RFC 0011 §3.5): vacío = modo local (como siempre).
        self.peers: list[tuple[str, str]] = []
        self._peer_ips: dict[str, str] = {}   # nombre → IP (los mismos peers, para buscar rápido)
        self._ok_peers = b""                   # b" peers=ip,ip": lo que se añade a cada `ok` en modo red
        self.net_seen = 0.0       # cuándo llegó el último `red`
        # Bloque 5 (RFC 0011 §3.6): la diferencia de reloj de cada computadora de peers, como la pasó el puente en
        # `relojes` del último `red`: nombre → (relojes.Estado, cuándo llegó). Caduca a los RELOJ_VIGENTE_S.
        self.relojes: dict[str, tuple[relojes.Estado, float]] = {}
        # Bloque 5 (§6.1): el modo del reloj de la sesión (real, sim o replay) como lo dijo el puente en `modo` del
        # último `red`; "" = no lo dijo. Va en la línea `state` solo en modo red y caduca con él (como peers).
        self.modo = ""
        self._query_n = 0         # cuántas respuestas a `query` salieron en partes (`n` de cada una)
        self._outbox: deque[tuple[bytes, tuple[str, int]]] = deque()   # partes por salir (en tandas, ver flush)
        self._outbox_bytes = 0
        self._outbox_addr: dict[tuple[str, int], int] = {}   # bytes pendientes por dirección
        self._state_size = 0      # lo que midió en partes la última lista (para el tope, antes de armar otra)

    # --- modo red ---
    def _why_not(self, listen: str, host: str, port: int, e: OSError) -> str:
        """Quién tiene el puerto y qué hacer."""
        self.sock.close()
        if e.errno == errno.EACCES:
            return ("El sistema no deja usar ese puerto (en Windows puede estar apartado: revísalo con 'netsh int ipv4 "
                    "show excludedportrange protocol=udp'). Usa otro con AGMEN_HUB=127.0.0.1:<puerto>")
        if e.errno != errno.EADDRINUSE:
            return "¿La dirección es de esta computadora?"
        version = ping(listen)
        if version is not None:
            return f"Ahí ya corre un agmen hub (Agmen {_cut(_clean(version), 32)}): usa ese, o ciérralo"
        # (Puede ser un agmen hub detenido u ocupado: entonces el nombre del proceso lo dice.)
        text = f"No contesta como un agmen hub: lo tiene {_udp_owner(host, port)}"
        low, high = ephemeral_range()
        if low <= port <= high:
            return (f"{text}. El {port} está entre los que el sistema reparte a cualquier programa ({low} a {high}), así "
                    f"que puede pasar otra vez: pon en AGMEN_HUB uno fuera de ahí (el de siempre es {hp.DEFAULT_HUB})")
        return f"{text}. Ciérralo, o usa otro puerto con AGMEN_HUB=127.0.0.1:<puerto>"

    @property
    def net_mode(self) -> bool:
        return bool(self.peers)

    def _peer_ip(self, machine: str) -> str | None:
        return self._peer_ips.get(machine)

    @staticmethod
    def _who(node: str, machine: str = "") -> str:
        """'nodo' (de esta computadora: el texto de siempre) o 'nodo' (de la computadora 'robot'). Los nombres los
        manda el nodo (o el puente): cada uno acotado a NODE_SHOWN y sin lo que no se ve."""
        name = _cut(_clean(node), NODE_SHOWN)
        return f"'{name}' (de la computadora '{_cut(_clean(machine), NODE_SHOWN)}')" if machine else f"'{name}'"

    # "Desde esta computadora" es exactamente 127.0.0.1 (no todo 127.0.0.0/8) y, solo con la variable de
    # pruebas AGMEN_NET_IP, también esa IP: un Subscriber en modo red late desde su socket atado a ella (§7).
    def _check_local_origin(self, what: str, addr: tuple[str, int]) -> None:
        if addr[0] != hp.LOCALHOST and addr[0] != self.net_ip:
            here = f"{hp.LOCALHOST} o {self.net_ip}" if self.net_ip else hp.LOCALHOST
            raise hp.ProtocolError(f"{what} solo se acepta desde esta computadora ({here}) y llegó de "
                                   f"{addr[0]}: otra computadora no puede abrir este hub a la red. Las tablas "
                                   f"de las otras computadoras llegan por 'agmen agent'")

    def _set_red(self, peers: list[tuple[str, str]], now: float) -> None:
        was = self.peers
        self.peers = peers
        self._peer_ips = dict(peers)
        self._ok_peers = f" peers={hp.quote(','.join(ip for _, ip in peers))}".encode() if peers else b""
        self.net_seen = now
        if not peers:
            if was:
                self._leave_net("me pidieron volver a modo local")
            return
        if peers != was:
            lista = ", ".join(f"{n} ({ip})" for n, ip in peers)
            self.log(f"▶ modo red: acepto datos de {lista}")
            if not was:
                for e in self.endpoints.values():
                    if e.kind == "sub" and not e.machine and not e.net:
                        e.local_since = now
            # Las entradas de una computadora que ya no está (o cambió de IP) se van.
            gone = [e for e in self.endpoints.values()
                    if e.machine and (self._peer_ip(e.machine) is None
                                      or (e.kind == "sub" and e.addr[0] != self._peer_ip(e.machine)))]
            self._drop(gone, "ya no está en peers")

    def _set_relojes(self, texto: str | None, now: float) -> None:
        """El campo `relojes` de `red` (bloque 5): lo que trae reemplaza lo anterior (un `red` sin él: el puente no
        lo sabe, "sin dato"). Uno mal escrito no tumba el `red` (los peers ya se aceptaron): se ignora y se dice."""
        if not self.peers or texto is None:
            self.relojes = {}
            return
        try:
            leidos = relojes.leer_red(texto)
        except ValueError as e:
            self.relojes = {}
            self._warn_once(("relojes", str(e)[:80]), f"el puente mandó la diferencia de relojes mal escrita ({e}): "
                                                       f"la ignoro (queda «sin medir»). ¿Otra versión de Agmen?")
            return
        # 8.6: una computadora que no está en `peers` (el puente perdió la conexión con ella) solo vale «sin medir».
        self.relojes = {n: (e, now) for n, e in leidos.items() if n in self._peer_ips or not e.medido}

    def _set_modo(self, modo: str | None) -> None:
        """El campo `modo` de `red` (§6.1): lo que trae reemplaza lo anterior (un `red` sin él, de un puente anterior:
        "no se sabe"). Uno desconocido no tumba el `red`: se ignora y se dice (una vez)."""
        if not self.peers or modo is None:
            self.modo = ""
        elif modo in hp.MODOS_RELOJ:
            self.modo = modo
        else:
            self.modo = ""
            self._warn_once(("modo", modo[:40]), f"el puente mandó un modo de reloj desconocido ({modo[:40]!r}; "
                                                 f"conozco real, sim y replay): lo ignoro (las herramientas no "
                                                 f"sabrán si la sesión usa el reloj real). ¿Otra versión de Agmen?")

    def _reloj_de(self, name: str, now: float) -> relojes.Estado:
        """La diferencia de `name` ahora: la que pasó el puente, con su edad al día; vieja (C6) si ya caducó."""
        got = self.relojes.get(name)
        if got is None:
            return relojes.Estado(False, motivo="sin_dato")
        e, at = got
        edad = None if e.edad_s is None else e.edad_s + max(0.0, now - at)
        if e.medido and edad is not None and edad > relojes.RELOJ_VIGENTE_S:
            return relojes.Estado(False, edad_s=edad, motivo="vieja")
        return relojes.Estado(e.medido, e.dif_ns, e.err_ns, edad, e.motivo)

    def _leave_net(self, why: str) -> None:
        self.peers, self._peer_ips, self._ok_peers = [], {}, b""
        self.relojes, self.modo = {}, ""
        self.log(f"■ modo red apagado ({why}): vuelvo a modo local; nada de otra computadora entra ni sale")
        for e in self.endpoints.values():
            e.local_since = None
        self._drop([e for e in self.endpoints.values() if e.machine], "el hub volvió a modo local")

    def _forget(self, e: Endpoint) -> None:
        """Un endpoint que se va (bye, caducó o se quitó): se olvidan sus avisos de D6, que van por id. Así un nodo
        que se cae y vuelve en bucle, con ids nuevos, no hace crecer _warned para siempre."""
        self._warned.discard(("sin-names", e.id))
        self._warned.discard(("n-joints", e.id))
        self._warned.discard(("solo-local", e.id))

    def _drop(self, eps: list[Endpoint], why: str) -> None:
        for e in eps:
            del self.endpoints[e.id]
            self._forget(e)
            self.log(f"✖ {self._who(e.node, e.machine)} se quita de {e.topic}: {why}")
        for t in {e.topic for e in eps if e.kind == "sub"}:
            self._push_topic(t)

    # --- envío ---
    def _send(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            self.sock.sendto(data, addr)
        except OSError:
            pass   # el nodo ya no está; su latido expirará

    def _warn_once(self, key, text: str) -> None:
        if key not in self._warned:
            self._warned.add(key)
            self.log(f"⚠ {text}")

    def flush(self) -> None:
        """Manda una tanda (BURST_BYTES) de las partes pendientes de `query`. Si una no sale, las demás para esa misma
        dirección tampoco (quien preguntó ya no está; dirá que su lista llegó incompleta)."""
        sent = 0
        while self._outbox and sent < BURST_BYTES:
            data, addr = self._outbox.popleft()
            self._outbox_bytes -= len(data)
            self._outbox_less(addr, len(data))
            try:
                self.sock.sendto(data, addr)
                sent += len(data)
            except OSError:
                dead = [x for x in self._outbox if x[1] == addr]
                self._outbox = deque(x for x in self._outbox if x[1] != addr)
                self._outbox_bytes -= sum(len(d) for d, _ in dead)
                self._outbox_addr.pop(addr, None)

    def _outbox_less(self, addr: tuple[str, int], size: int) -> None:
        left = self._outbox_addr.get(addr, 0) - size
        if left > 0:
            self._outbox_addr[addr] = left
        else:
            self._outbox_addr.pop(addr, None)

    # --- consultas ---
    def topic_schema(self, topic: str, exclude: str = "") -> tuple[str, str] | None:
        """(schema, type) que ya tiene el topic, según sus endpoints con tipo."""
        e = self._typed_endpoint(topic, exclude)
        return (e.schema, e.type) if e is not None else None

    def _shapes(self, topic: str, have: Endpoint, theirs: str, text: str) -> str:
        """Cuando los dos tipos se llaman igual (JointState con 12 y con 2 articulaciones), los dos números
        no dicen nada: se muestra en qué cambia el texto del esquema que ya mandan los Publisher (RFC 0013
        §3.4). Solo es el texto del aviso: no cambia el protocolo. "" si no hay nada útil que decir.
        `theirs` es el `type` que mandó el que llega ("" si no lo mandó: entonces vale el nombre que trae
        el texto de su esquema, si lo trae)."""
        mine = have.text or next((e.text for e in self.endpoints.values()
                                  if e.topic == topic and e.schema == have.schema and e.text), "")

        def named(type_name: str, schema_text: str) -> str:
            parts = _schema_parts(schema_text) if schema_text else None
            return type_name or (parts[0] if parts else "")

        if named(have.type, mine) and named(theirs, text) and named(have.type, mine) != named(theirs, text):
            return ""        # los nombres ya dicen la diferencia
        a, b = schema_difference(mine, text)
        if a and b:
            return f": se llaman igual pero no tienen la misma forma, {a} contra {b}"
        if a or b:   # un Subscriber no manda el texto de su esquema: solo se conoce el del otro lado
            known = f"el que ya está es {a}" if a else f"el que llega es {b}"
            return f": se llaman igual pero no tienen la misma forma ({known})"
        return ""

    def _typed_endpoint(self, topic: str, exclude: str = "") -> Endpoint | None:
        for e in self.endpoints.values():
            if e.id != exclude and e.topic == topic and e.schema != "*":
                return e
        return None

    def subscribers_of(self, topic: str) -> list[Endpoint]:
        return [e for e in self.endpoints.values() if e.kind == "sub" and e.topic in (topic, "*")]

    def _push_subs(self, pub: Endpoint) -> None:
        # RFC 0011 §9.2: un Subscriber de otra computadora con `solo` es destino solo de los Publisher de su lista.
        subs = [s for s in self.subscribers_of(pub.topic) if s.solo is None or pub.id in s.solo]
        # Cada dirección una vez: con dos iguales (una es de alguien que murió), cada mensaje llegaba dos veces.
        to = ",".join(dict.fromkeys(f"{s.addr[0]}:{s.addr[1]}" for s in subs))
        tcp = ",".join(dict.fromkeys(f"{s.addr[0]}:{s.tcp}" for s in subs if s.tcp))
        self._send(hp.encode("subs", id=pub.id, topic=pub.topic, to=to, tcp=tcp), pub.addr)

    def _push_topic(self, topic: str) -> None:
        for e in list(self.endpoints.values()):
            # Un Publisher de otra computadora no recibe `subs`: eso lo hace el hub de la suya.
            if e.kind == "pub" and not e.machine and (topic == "*" or e.topic == topic):
                self._push_subs(e)

    # --- topics esperados (D3) ---
    def _check_expected(self, e: Endpoint) -> None:
        if not self.expected or e.topic == "*":
            return
        builtin = builtin_type(e.topic)
        who = self._who(e.node, e.machine)
        if builtin is not None:
            if e.type and e.type != builtin:
                self._warn_once(("tipo", e.topic, e.type),
                                f"'{e.topic}' es de Agmen y es de tipo {builtin}; {who} usa {e.type}")
            return
        exp = self.expected.get(e.topic)
        if exp is None:
            close = difflib.get_close_matches(e.topic, list(self.expected), n=1, cutoff=0.6)
            hint = f" ¿Quisiste decir '{close[0]}'?" if close else ""
            verb = "publica" if e.kind == "pub" else "escucha"
            self._warn_once(("inesperado", e.topic, e.node),
                            f"{who} {verb} '{e.topic}', que no está declarado en robot.toml.{hint}")
        elif exp.type and e.type and e.type != exp.type:
            self._warn_once(("tipo", e.topic, e.type),
                            f"'{e.topic}' debería ser {exp.type} (robot.toml) y {who} usa {e.type}")

    def _check_frame_topic(self, e: Endpoint) -> None:
        """El tipo de un topic que mueve un marco (RFC 0013 §3.6): Odometry, Pose o Transform de agmen.msgs. Es un aviso,
        como el del tipo de un [[topic]]."""
        frame = self.frames.get(e.topic)
        exp = self.expected.get(e.topic)
        if frame is None or e.schema == "*" or e.schema in POSE_SCHEMAS.values():
            return
        if exp is not None and exp.type and e.type != exp.type:
            return                       # ya lo dijo _check_expected, con el tipo de su [[topic]]
        *rest, last = POSE_SCHEMAS
        kind = _cut(_clean(e.type), NODE_SHOWN) or e.schema
        what = f"un {kind} con otra forma" if e.type in POSE_SCHEMAS else kind
        self._warn_once(("marco", e.topic, e.type, e.schema),
                        f"'{e.topic}' mueve al marco '{_cut(_clean(frame), NODE_SHOWN)}' ([[frame]] de robot.toml), y ahí "
                        f"va {', '.join(rest)} o {last} de agmen.msgs; {self._who(e.node, e.machine)} usa {what}: así no se "
                        f"sabe dónde está ese marco. Usa uno de esos tipos, u otro topic en uno de los dos")

    def check_required(self, now: float) -> None:
        if now - self.started < self.grace_s:
            return
        for exp in self.expected.values():
            if not exp.required:
                continue
            has_pub = any(e.kind == "pub" and e.topic == exp.topic for e in self.endpoints.values())
            if not has_pub and exp.topic not in self._missing:
                self._missing.add(exp.topic)
                self.log(f"⚠ nadie publica '{exp.topic}' y robot.toml dice que es obligatorio (required = true)")
            elif has_pub and exp.topic in self._missing:
                self._missing.discard(exp.topic)
                self.log(f"✔ ya hay quien publique '{exp.topic}'")

    # --- mensajes ---
    def handle(self, data: bytes, addr: tuple[str, int], now: float) -> None:
        """Un datagrama, línea por línea: una que no se puede leer o que hace fallar al hub no tira las demás (el
        puente manda muchas por datagrama). A la que no se puede leer (o que se rechaza) se le contesta `error` con
        su id; un fallo interno del hub (un error de Agmen) no se le contesta al nodo: queda en el log del hub."""
        try:
            lines = hp.split_lines(data)
        except hp.ProtocolError as e:
            self._warn_once(("proto", addr), f"mensaje inválido desde {addr[0]}:{addr[1]}: {e}")
            return
        queried = False
        bad = 0
        for ln in lines:
            rep: set[str] = set()    # las claves que vinieron repetidas en la línea (names: se rechaza)
            try:
                op, f = hp.parse_line(ln, rep)
            except hp.ProtocolError as e:
                bad += 1
                self._bad_line(ln, e, addr, bad)
                continue
            if op == "query":   # §10.3: una por datagrama (quien pregunta ya recibe una respuesta)
                if queried:
                    continue
                queried = True
            try:
                self._handle_one(op, f, addr, now, frozenset(rep))
            except (KeyError, ValueError) as e:   # hp.ProtocolError es un ValueError
                what = f"falta el campo {e}" if isinstance(e, KeyError) else str(e)
                self._reply_error(op, f, what, addr)
            except Exception as e:   # un error de Agmen dentro del hub: se dice en el log y se sigue con las demás
                # Al nodo NO se le contesta: `error` quiere decir "tu registro se rechaza" y el nodo se detiene con
                # HubRejected; un error de Agmen no debe tumbar a un nodo que está bien (su latido vuelve en ~1 s).
                self._unexpected_error(e, addr, now)

    def _reply_error(self, op: str, f: dict[str, str], what: str, addr: tuple[str, int]) -> None:
        if op == "red":    # `red` no lleva id: "error msg=…" (como lo escribe la especificación)
            self._send(hp.encode("error", msg=what), addr)
        else:
            self._send(hp.encode("error", id=f.get("id", ""), msg=what), addr)

    def _bad_line(self, ln: str, e: hp.ProtocolError, addr: tuple[str, int], bad: int) -> None:
        """Una línea que no se pudo leer (hp.parse_line): si trae un id que se lee sin '%XX', se contesta `error` con
        él a quien mandó el datagrama (como cualquier otro `error`: uno chico por línea, BAD_LINE_SHOWN caracteres
        como mucho y BAD_LINES_ANSWERED líneas por datagrama). Si no, el aviso queda en el log (como siempre)."""
        eid = _raw_id(ln)
        if eid is None or bad > BAD_LINES_ANSWERED:
            self._warn_once(("proto", addr), f"mensaje inválido desde {addr[0]}:{addr[1]}: {e}")
            return
        msg = _cut(_clean(f"no atendí esta línea: {e}"), BAD_LINE_SHOWN)
        self._send(hp.encode("error", id=eid, msg=msg), addr)

    def _query_busy(self, addr: tuple[str, int], parts: int, size: int) -> None:
        """Una consulta que no sale (muchas a la vez, o de un cliente que no lee): quien preguntó lo dice."""
        what = f" ({parts} partes, {size} bytes)" if parts else ""
        self._warn_once("query-cola", f"me piden la lista más rápido de lo que puedo mandarla{what}: ya hay "
                                      f"{self._outbox_bytes} bytes por salir ({self._outbox_addr.get(addr, 0)} para "
                                      f"{addr[0]}:{addr[1]}), así que no contesto esta consulta. Pregunta menos "
                                      f"seguido")

    def _handle_one(self, op: str, f: dict[str, str], addr: tuple[str, int], now: float,
                    repeated: frozenset[str] = frozenset()) -> None:
        if op == "ping":
            if self.net_mode:
                self._send(hp.encode("pong", version=__version__, red=1), addr)
            else:
                self._send(hp.encode("pong", version=__version__), addr)
        elif op == "red":
            self._check_local_origin("'red'", addr)
            if "peers" not in f:
                raise hp.ProtocolError("'red' sin peers: manda peers=nombre@ip,... (o peers= vacío para volver "
                                       "a modo local)")
            # Una 127.x como otra computadora solo en pruebas, con AGMEN_NET_IP (RFC 0011 §9.6).
            peers = hp.parse_peers(f["peers"], loopback=self.net_ip is not None)
            self._set_red(peers, now)
            self._set_relojes(f.get("relojes"), now)
            self._set_modo(f.get("modo"))
            self._send(hp.encode("red_ok", peers=len(peers)), addr)
        elif op == "query":
            # §10.3: los topes se miran ANTES de armar la lista (armarla cuesta), con lo que midió la anterior, y
            # otra vez con su tamaño de verdad.
            mine = self._outbox_addr.get(addr, 0)
            if self._outbox_bytes + self._state_size > OUTBOX_MAX or mine + self._state_size > OUTBOX_ADDR_MAX:
                self._query_busy(addr, 0, 0)
                return
            data = self.state_text().encode()
            if len(data) <= QUERY_MAX:     # cabe en un datagrama: los bytes de siempre
                self._state_size = 0       # (no pasa por la cola)
                self._send(data, addr)
                return
            self._query_n += 1
            parts = split_state(data.decode(), self._query_n)
            size = self._state_size = sum(len(p) for p in parts)
            if self._outbox_bytes + size > OUTBOX_MAX or mine + size > OUTBOX_ADDR_MAX:
                self._query_busy(addr, len(parts), size)
                return
            self._outbox.extend((p, addr) for p in parts)
            self._outbox_bytes += size
            self._outbox_addr[addr] = mine + size
            self.flush()
        elif op == "bye":
            e = self.endpoints.pop(f["id"], None)
            if e is not None:
                self._forget(e)
                self.log(f"■ {self._who(e.node, e.machine)} dejó {e.topic}")
                if e.kind == "sub":
                    self._push_topic(e.topic)
        elif op in ("pub", "sub"):
            retired = self._retire_previous(f, addr) if op == "sub" else set()
            try:
                self._register(op, f, addr, now, repeated)
            finally:                        # después: el publicador del mismo topic no se queda un momento sin nadie
                for t in retired:
                    self._push_topic(t)
        elif op == "stat":
            # Cuentas de un agmen.Node (RFC 0006): temporizadores y colas.
            key = (f["node"], f.get("pid", ""), f["kind"], f["name"])
            self.stats[key] = (dict(f), now)
        else:
            raise hp.ProtocolError(f"operación desconocida '{op}'")

    def _retire_previous(self, f: dict[str, str], src: tuple[str, int]) -> set[str]:
        """Quita a los Subscriber que estaban en el puerto de quien manda este `sub`, y devuelve sus topics.

        Un nodo que muere sin despedirse se queda aquí EXPIRE_S; si el sistema le da su puerto a otro, los publicadores
        del muerto le mandaban a él. Que el puerto ya es del nuevo no se le cree por decirlo (`port` puede ser
        cualquiera): lo prueba que el `sub` salió de ese mismo puerto, que solo puede tener abierto un proceso. Por
        eso solo vale entre los de esta computadora: a los de otra los registra el puente, desde el suyo. También se
        le pide al viejo: quien se registró desde otro socket (un cliente escrito a mano) puede seguir vivo. A los
        del mismo proceso no los quita: un socket puede escuchar dos topics, y dos registros iguales se quitarían uno
        al otro en cada latido."""
        if f.get("machine") or f.get("port") != str(src[1]) or src[0] not in (hp.LOCALHOST, self.net_ip):
            return set()
        old = [e for e in self.endpoints.values()
               if e.kind == "sub" and not e.machine and e.addr == src and e.src == src and e.pid != f.get("pid", "")]
        for e in old:
            del self.endpoints[e.id]
            self._forget(e)
            self.log(f"✖ {self._who(e.node)} se quita de {e.topic}: murió sin despedirse, y su puerto "
                     f"({src[1]}) ya es de {self._who(f.get('node', '?'))}")
        return {e.topic for e in old}

    def _register(self, kind: str, f: dict[str, str], addr: tuple[str, int], now: float,
                  repeated: frozenset[str] = frozenset()) -> None:
        topic, schema, eid = f["topic"], f["schema"], f["id"]
        hp.check_topic(topic, allow_wildcard=(kind == "sub"))
        if kind == "pub" and schema == "*":
            raise hp.ProtocolError("un Publisher debe decir su schema_id")
        machine = self._check_machine_fields(kind, f, addr)
        solo = self._solo(f)
        node = f.get("node", "?")
        if topic == "/frames" and schema not in ("*", FRAME_TREE_SCHEMA):
            # Con otro tipo, agmen run ya no podría publicar el árbol (un topic, un tipo): se rechaza al que llega.
            theirs = _cut(_clean(f.get("type", "")), NODE_SHOWN) or schema
            shape = " con otra forma (¿de otra versión de Agmen?)" if theirs == "FrameTree" else ""
            raise hp.ProtocolError(f"'/frames' es de Agmen y es de tipo FrameTree (el árbol de marcos del robot); "
                                   f"{self._who(node, machine)} quiere usarlo con {theirs}{shape}. Usa otro nombre de "
                                   f"topic, o agmen.msgs.FrameTree")
        if schema != "*" and topic != "*":
            have = self._typed_endpoint(topic, exclude=eid)
            if have is not None and have.schema != schema:
                theirs = f.get("type") or schema
                shapes = self._shapes(topic, have, f.get("type", ""), f.get("text", ""))
                who, them = self._who(node), self._who(have.node)   # (los nombres los manda el nodo: acotados)
                if not machine and not have.machine:     # todo en esta computadora: el texto de siempre
                    raise hp.ProtocolError(f"'{topic}' ya es de tipo {have.type or have.schema} (schema_id "
                                           f"{have.schema}) y {who} quiere usarlo con {theirs} (schema_id "
                                           f"{schema}){shapes}. Un topic, un tipo: usa otro nombre de topic o el "
                                           f"mismo esquema")
                # (los nombres de computadora también los manda el nodo: limpios y acotados, como en
                # _check_machine_fields)
                donde_have = (f"la computadora '{_cut(_clean(have.machine), NODE_SHOWN)}'" if have.machine
                              else "esta computadora")
                donde = f"la computadora '{_cut(_clean(machine), NODE_SHOWN)}'" if machine else "esta computadora"
                raise hp.ProtocolError(f"'{topic}' ya es de tipo {have.type or have.schema} (schema_id "
                                       f"{have.schema}, de {them} en {donde_have}) y {who} (en "
                                       f"{donde}) quiere usarlo con {theirs} (schema_id {schema}){shapes}. Un topic, "
                                       f"un tipo, también entre computadoras: usa otro nombre de topic o el "
                                       f"mismo esquema")
        names = self._check_names(kind, f, topic, eid, node, machine, repeated)
        src = addr
        tcp = 0
        if kind == "sub":
            if machine:
                addr = hp.parse_hostport(f["addr"])
            else:
                addr = (addr[0], hp.parse_port(f["port"]))
            tcp_text = f.get("tcp") or "0"
            tcp = 0 if tcp_text == "0" else hp.parse_port(tcp_text, "el puerto tcp")
        net = self._flag(f, "net")
        e = self.endpoints.get(eid)
        is_new = e is None or e.addr != addr or e.topic != topic or e.tcp != tcp or e.machine != machine \
            or e.solo != solo
        if e is None:
            e = Endpoint(eid, kind, node, f.get("pid", ""), topic, schema, addr,
                         f.get("type", ""), tcp, f.get("text", ""))
            e.machine = machine
            e.names = names
            self.endpoints[eid] = e
            what = "todos los topics" if topic == "*" else topic
            tipo = f" ({e.type})" if e.type else ""
            self.log(f"▶ {self._who(e.node, e.machine)} {'publica' if kind == 'pub' else 'escucha'} {what}{tipo}")
            self._check_expected(e)
            self._check_frame_topic(e)
        else:
            e.addr, e.topic, e.schema, e.tcp = addr, topic, schema, tcp
            e.type, e.text = f.get("type", e.type), f.get("text", e.text)
            e.machine = machine
            e.names = names
        self._names_warnings(e)
        e.last_seen = now
        e.src = src
        e.net = net
        e.solo = solo
        if kind == "sub" and not machine and self.net_mode and not net:
            if e.local_since is None:
                e.local_since = now
        else:
            e.local_since = None
        if kind == "pub" and not machine:
            self._push_subs(e)
        else:
            # (Decidido: queda así.) Un pub de otra computadora no recibe `subs` (§1.2); para que quien lo
            # registra sepa que se aceptó, se le contesta `ok` (como a un sub). La especificación no lo dice.
            # En modo red: "ok id=… peers=ip,ip" (ya escrito una vez por `red`); sin él, los bytes de siempre.
            ok = hp.encode("ok", id=eid) + self._ok_peers
            # Un sub local recibe el ok donde recibe datos (como siempre); una entrada de otra
            # computadora, en el proceso que la registró (en la 4b, el puente).
            self._send(ok, src if machine else addr)
            if kind == "sub" and is_new:
                self._push_topic(topic)

    # --- los nombres de las articulaciones (RFC 0013 §3.4, D6 = d) ---
    def _check_names(self, kind: str, f: dict[str, str], topic: str, eid: str, node: str,
                     machine: str, repeated: frozenset[str] = frozenset()) -> tuple[str, ...] | None:
        """El campo `names` de un pub/sub: la lista revisada, o None si no la trae. Rechaza (ProtocolError, que
        llega al nodo como `error`) una lista mal escrita o repetida en la línea, una distinta de la de robot.toml o
        de la de otro endpoint del mismo topic, y un Publisher sin lista en un topic con require_names. Lo demás son
        avisos (más abajo)."""
        who = self._who(node, machine)
        exp = self.joints.get(topic)
        if "names" not in f:
            if kind == "pub" and exp is not None and exp.required:
                raise hp.ProtocolError(f"'{topic}': {who} publica sin declarar su lista de nombres y robot.toml la "
                                       f"exige (require_names = true en [[joints]]). Pasa names=[...] al crear el "
                                       f"Publisher, en el orden de [[joints]]: {_names_hint(exp.names)}")
            return None
        if "names" in repeated:
            # Gana la última sería callar un error (y otro lector podría quedarse con la primera): no se adivina.
            raise hp.ProtocolError(f"'{topic}': {who} manda el campo names más de una vez en la misma línea y no sé "
                                   f"cuál de las listas vale. Manda names= una sola vez, con la lista en orden")
        try:
            names = hp.parse_joint_names(f["names"])
        except hp.ProtocolError as e:
            raise hp.ProtocolError(f"'{topic}': la lista de nombres de {who} no vale: {e}") from None
        if topic == "*":
            raise hp.ProtocolError(f"{who} escucha todos los topics ('*') y declara una lista de nombres: la lista "
                                   f"es de un topic. Quita names= o escucha un topic")
        steps = "Las listas deben ser iguales y en el mismo orden"
        if exp is not None and names != exp.names:
            k, mine, theirs = names_difference(names, exp.names)
            raise hp.ProtocolError(f"'{topic}': {who} declara {mine} y robot.toml dice {theirs} "
                                   f"({_where_differ(k, names, exp.names)}). {steps}: pasa names= "
                                   f"en el orden de [[joints]] de robot.toml, o corrige robot.toml si el que está mal "
                                   f"es él")
        other = next((e for e in self.endpoints.values()
                      if e.id != eid and e.topic == topic and e.names is not None and e.names != names), None)
        if other is not None:
            k, mine, theirs = names_difference(names, other.names)
            them = self._who(other.node, other.machine)
            raise hp.ProtocolError(f"'{topic}': {who} declara {mine} y {them}, que ya está en el topic, declara "
                                   f"{theirs} ({_where_differ(k, names, other.names)}). {steps}: un "
                                   f"topic, una lista. Corrige la de uno de los dos (o declara el orden en [[joints]] "
                                   f"de robot.toml)")
        return names

    def _names_warnings(self, e: Endpoint) -> None:
        """Los avisos de D6 (una vez por endpoint): un Publisher sin lista en un topic de [[joints]], y un esquema
        cuyo número de articulaciones no es el de robot.toml. Los Subscriber sin lista (echo, la grabadora), nunca."""
        exp = self.joints.get(e.topic)
        if exp is None or e.kind != "pub":
            return
        who = self._who(e.node, e.machine)
        if e.names is None:
            self._warn_once(("sin-names", e.id),
                            f"{who} publica en '{e.topic}', un topic de [[joints]], sin declarar su lista de "
                            f"nombres: no puedo revisar que use el orden de robot.toml ({_names_hint(exp.names)}). "
                            f"Pasa names=[...] al crear el Publisher, en ese orden")
        n = hp.schema_joint_count(e.text) if e.text else None
        if n is not None and n != len(exp.names):
            self._warn_once(("n-joints", e.id),
                            f"'{e.topic}' trae {n} articulaciones y robot.toml nombra {len(exp.names)} ({who} "
                            f"publica f32[{n}] en position): corrige names en [[joints]] de robot.toml o el número "
                            f"del tipo que usa {who}")

    @staticmethod
    def _flag(f: dict[str, str], key: str) -> bool:
        value = f.get(key, "")
        if value not in ("", "0", "1"):
            raise hp.ProtocolError(f"{key}={value} no vale: usa {key}=1 (o no lo pongas)")
        return value == "1"

    @staticmethod
    def _solo(f: dict[str, str]) -> frozenset[str] | None:
        """`solo=<id>,<id>…` (RFC 0011 §9.2): los Publisher de esta computadora a los que se da como destino una
        entrada de otra computadora; `solo=-`: a ninguno. Sin el campo: None (a todos, como siempre)."""
        if "solo" not in f:
            return None
        if f["solo"] == "-":
            return frozenset()
        ids = hp.split_list(f["solo"])
        if not ids:
            raise hp.ProtocolError("solo= vacío no vale: pon los ids de los Publisher (solo=a,b) o solo=- si ninguno")
        return frozenset(ids)

    def _check_machine_fields(self, kind: str, f: dict[str, str], addr: tuple[str, int]) -> str:
        """Los campos nuevos (machine, addr, net, solo) de un pub/sub; devuelve la computadora ("" = esta)."""
        machine = f.get("machine", "")
        new = [k for k in ("machine", "addr", "net", "solo") if f.get(k)]
        if new:
            self._check_local_origin(f"el campo {new[0]}", addr)
        if not machine:
            if f.get("addr"):
                raise hp.ProtocolError("addr va solo con machine=<computadora>: un Subscriber de esta computadora "
                                       "dice su puerto con port")
            if "solo" in f:
                raise hp.ProtocolError("solo va solo con machine=<computadora> (una entrada de otra computadora, la "
                                       "registra el puente): un endpoint de esta computadora no lo lleva")
            return ""
        # Los nombres los manda el nodo (o el puente): en los textos van acotados y sin lo que no se ve (Hub._who).
        who = self._who(f.get("node", "?"), machine)
        m = _cut(_clean(machine), NODE_SHOWN)
        if f.get("net"):
            raise hp.ProtocolError("net=1 es de un Subscriber de esta computadora; uno de otra computadora no lo lleva")
        if kind == "pub" and f.get("addr"):
            raise hp.ProtocolError(f"un Publisher de otra computadora ({who}) no lleva addr: "
                                   f"a él le dice a quién mandar el hub de su computadora")
        if not self.net_mode:
            raise hp.ProtocolError(f"{who} es de otra computadora pero este hub está en modo local "
                                   f"(nadie mandó 'red'): primero enciende el modo red con peers")
        ip = self._peer_ip(machine)
        if ip is None:
            names = ", ".join(n for n, _ in self.peers)
            raise hp.ProtocolError(f"{who}: '{m}' no está en peers ({names}): "
                                   f"revisa [[machine]] en robot.toml")
        if kind == "sub":
            if "addr" not in f:
                raise hp.ProtocolError(f"falta addr=ip:puerto: dónde recibe {who}")
            got = hp.parse_hostport(f["addr"])[0]
            if got != ip:
                raise hp.ProtocolError(f"{who} dice recibir en {got}, pero '{m}' es {ip} en peers: "
                                       f"los datos solo van a la IP de cada computadora")
        return machine

    def expire(self, now: float) -> None:
        for k in [k for k, (_, seen) in self.stats.items() if now - seen > hp.EXPIRE_S]:
            del self.stats[k]
        dead = [e for e in self.endpoints.values() if now - e.last_seen > hp.EXPIRE_S]
        for e in dead:
            del self.endpoints[e.id]
            self._forget(e)
            self.log(f"✖ {self._who(e.node, e.machine)} no latió en {hp.EXPIRE_S:.0f} s: se quita de {e.topic}")
        for t in {e.topic for e in dead if e.kind == "sub"}:
            self._push_topic(t)
        self._check_net(now)

    def _check_net(self, now: float) -> None:
        """Caducidad del modo red y aviso de los Subscriber que no pasan a la red (RFC 0011 §3.5)."""
        if not self.net_mode:
            return
        if now - self.net_seen > hp.NET_EXPIRE_S:
            self._leave_net(f"nadie repitió 'red' en {hp.NET_EXPIRE_S:.0f} s")
            return
        names = ", ".join(n for n, _ in self.peers)
        for e in self.endpoints.values():
            if e.local_since is not None and now - e.local_since >= hp.NET_LOCAL_WARN_S:
                what = "todos los topics" if e.topic == "*" else e.topic
                self._warn_once(("solo-local", e.id),
                                f"{self._who(e.node)} escucha {what} solo en esta computadora: no recibirá de {names}. "
                                f"¿Corre con un Agmen anterior? Actualízalo")

    # --- estado (para agmen topic list / info, node list) ---
    @staticmethod
    def _ep_extra(e: Endpoint) -> dict[str, str]:
        """Campos de modo red de una línea `ep` (sin modo red no hay ninguno: los bytes de siempre) y, al final, la
        lista de nombres que declaró (RFC 0013 D6; sin lista, nada: los bytes de siempre)."""
        names = {"names": hp.format_joint_names(e.names)} if e.names is not None else {}
        if e.machine:
            if e.solo is not None:   # (§9.2, para depurar: a qué Publisher de aquí se da)
                return {"machine": e.machine, "solo": ",".join(sorted(e.solo)) or "-", **names}
            return {"machine": e.machine, **names}
        return {"net": "1", **names} if e.net else names

    def state_text(self) -> str:
        # Bloque 5 (§6.1): `modo` solo en modo red y si el puente lo dijo; sin modo red, la línea de siempre.
        modo = {"modo": self.modo} if self.peers and self.modo else {}
        lines = [hp.line("state", version=__version__, hub=self.listen, robot=self.robot, **modo)]
        topics = sorted({e.topic for e in self.endpoints.values() if e.topic != "*"} | set(self.expected))
        by_topic: dict[str, list[Endpoint]] = {}   # (una pasada: con 1000 endpoints no se recorren 1000 veces)
        for e in self.endpoints.values():
            by_topic.setdefault(e.topic, []).append(e)
        wildcard = sum(1 for e in by_topic.get("*", ()) if e.kind == "sub")
        for t in topics:
            eps = by_topic.get(t, [])
            typed = next((e for e in eps if e.schema != "*" and e.text), None) or \
                next((e for e in eps if e.schema != "*"), None)
            exp = self.expected.get(t)
            lines.append(hp.line("topic", name=t,
                                 type=typed.type if typed else (exp.type if exp else ""),
                                 schema=typed.schema if typed else "",
                                 text=typed.text if typed else "",
                                 pubs=sum(1 for e in eps if e.kind == "pub"),
                                 subs=sum(1 for e in eps if e.kind == "sub") + wildcard,
                                 expected=("required" if exp.required else "yes") if exp else "no"))
        now = time.monotonic()
        for e in self.endpoints.values():
            lines.append(hp.line("ep", id=e.id, kind=e.kind, node=e.node, pid=e.pid, topic=e.topic,
                                 type=e.type, addr=f"{e.addr[0]}:{e.addr[1]}", tcp=e.tcp or "",
                                 age=f"{now - e.last_seen:.1f}", **self._ep_extra(e)))
        for _key, (f, _seen) in sorted(self.stats.items()):
            lines.append(hp.line("stat", **f))
        # Bloque 5: sin modo red no hay ninguna (los bytes de siempre). 8.6: tras las de `peers`, las que el puente
        # nombró sin conexión (sin `ip`: no está en peers).
        fuera = sorted(n for n in self.relojes if n not in self._peer_ips) if self.peers else []
        for name, ip in [*self.peers, *((n, None) for n in fuera)]:
            r = self._reloj_de(name, now)
            extra = {"reloj": r.dif_ns, "err": r.err_ns} if r.medido else {"sin": r.motivo}
            if r.edad_s is not None:
                extra["edad"] = f"{r.edad_s:.1f}"
            if ip is not None:
                extra = {"ip": ip, **extra}
            lines.append(hp.line("maq", name=name, **extra))
        return "\n".join(lines)

    # --- ciclo ---
    def _unexpected_error(self, e: Exception, addr: tuple[str, int], now: float) -> None:
        """Algo que handle no esperaba (un error de Agmen, no del que lo mandó). Cada error distinto (tipo +
        archivo:línea) se dice la primera vez, acotado y sin controles; si se repite, _unexpected_flush dice cuántas
        veces más, como mucho una vez cada UNEXPECTED_REPEAT_S. Pasados UNEXPECTED_MAX distintos, los nuevos se
        cuentan juntos. `now` es el reloj del hub (el de expire)."""
        kind, where = _unexpected_key(e)
        key = (kind, where)
        if key not in self._unexpected and len(self._unexpected) >= UNEXPECTED_MAX:
            key = _OTHERS
        got = self._unexpected.get(key)
        if got is not None:
            got[0] += 1
            self._unexpected_flush(now)
            return
        self._unexpected[key] = [0, now]
        if key == _OTHERS:
            self.log(f"⚠ ya dije {UNEXPECTED_MAX} errores inesperados distintos: los nuevos ya no los digo uno por "
                     f"uno; cada {UNEXPECTED_REPEAT_S:.0f} s, como mucho, digo cuántos hubo (el hub sigue atendiendo)")
            return
        what = _cut(_clean(f"{kind}: {e}"), UNEXPECTED_SHOWN)
        self.log(f"⚠ un mensaje desde {addr[0]}:{addr[1]} me hizo fallar ({what}) en {where}: lo ignoro y sigo "
                 f"atendiendo. Es un error de Agmen: avísale a quien lo mantiene con esta línea (si se repite, cada "
                 f"{UNEXPECTED_REPEAT_S:.0f} s digo cuántas veces más)")

    def _unexpected_flush(self, now: float) -> None:
        """Los errores inesperados que se repitieron desde la última vez que se dijeron: "pasó K veces más", como
        mucho uno por error cada UNEXPECTED_REPEAT_S. Lo llama serve cada medio segundo (nada queda callado)."""
        for key, got in self._unexpected.items():
            if not got[0] or now - got[1] < UNEXPECTED_REPEAT_S:
                continue
            k, since = got[0], now - got[1]
            veces = "vez" if k == 1 else "veces"
            if key == _OTHERS:
                self.log(f"⚠ los errores inesperados de otros tipos (pasado el tope de {UNEXPECTED_MAX} distintos) "
                         f"pasaron {k} {veces} más en los últimos {since:.0f} s (el hub sigue atendiendo)")
            else:
                self.log(f"⚠ el error inesperado {key[0]} en {key[1]} pasó {k} {veces} más en los últimos "
                         f"{since:.0f} s (el hub sigue atendiendo; el detalle, en la primera línea de este error)")
            got[0], got[1] = 0, now

    def serve(self, stop: threading.Event) -> None:
        """Atiende hasta `stop` o close(). Este hilo es el único que cierra el socket mientras sirve."""
        with self._close_lock:
            if self._closing:
                return
            self._serving = True
        try:
            self._serve(stop)
        finally:
            with self._close_lock:
                self._serving = False
                self.sock.close()
            self._closed.set()

    def _serve(self, stop: threading.Event) -> None:
        last_check = 0.0
        while not stop.is_set() and not self._closing:
            self.sock.settimeout(BURST_S if self._outbox else 0.25)
            try:
                data, addr = self.sock.recvfrom(65536)
            except (socket.timeout, ConnectionResetError):
                data = None
            if self._closing or stop.is_set():
                break             # (lo despertó close o se acabó: lo que llegó ya no se atiende)
            now = time.monotonic()
            if data is not None:
                with self.lock:
                    try:
                        self.handle(data, addr, now)
                    except Exception as e:   # un datagrama no tumba al hub: se dice y se sigue atendiendo
                        self._unexpected_error(e, addr, now)
            if self._outbox:
                with self.lock:
                    self.flush()
            if now - last_check >= 0.5:
                with self.lock:
                    self.expire(now)
                    self.check_required(now)
                    self._unexpected_flush(now)
                last_check = now

    def close(self, wait_s: float = 2.0) -> None:
        """Cierra el hub. Si serve está corriendo, marca el cierre y lo despierta con un datagrama vacío a su propio
        puerto: el que cierra el socket es su hilo (y aquí se espera hasta `wait_s` a que lo haga). Sin serve, lo
        cierra aquí. Se puede llamar más de una vez."""
        with self._close_lock:
            self._closing = True
            if not self._serving:
                self.sock.close()
                return
            try:
                host, port = self.sock.getsockname()[:2]
                if host in ("0.0.0.0", ""):
                    host = "127.0.0.1"
                self.sock.sendto(b"", (host, port))
            except OSError:
                pass   # (si no se pudo despertar, serve sale solo a su siguiente vuelta: 0.25 s como mucho)
        self._closed.wait(wait_s)


def ping(hub: str = hp.DEFAULT_HUB, timeout: float = 0.3) -> str | None:
    """Versión del hub que contesta en `hub`, o None si no hay."""
    host, port = hub.rsplit(":", 1)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(timeout)
    try:
        s.sendto(hp.encode("ping"), (host, int(port)))
        data, _ = s.recvfrom(65536)
        for op, f in hp.parse(data):
            if op == "pong":
                return f.get("version", "?")
    except (OSError, hp.ProtocolError):
        return None
    finally:
        s.close()
    return None


def _cut_line(text: str, limit: int) -> str:
    """Una línea de `state` que no cabe en `limit` bytes: se recorta su texto de esquema (`text`; si no lo trae o no
    basta, el valor más largo) y se marca `cortado=1`. Nunca se omite (RFC 0011 §9.1)."""
    op, fields = hp.parse_line(text)
    fields["cortado"] = "1"
    while len(hp.line(op, **fields).encode()) > limit:
        key = "text" if fields.get("text") else max((k for k in fields if k != "cortado"),
                                                    key=lambda k: len(hp.quote(fields[k])), default=None)
        if key is None or not fields[key]:
            break   # (no pasa: sin valores, una línea mide unos pocos bytes)
        value = fields[key]
        low, high = 0, len(value)            # cuántos caracteres de `value` caben (búsqueda binaria)
        while low < high:
            mid = (low + high + 1) // 2
            fields[key] = value[:mid]
            if len(hp.line(op, **fields).encode()) <= limit:
                low = mid
            else:
                high = mid - 1
        fields[key] = value[:low]
    return hp.line(op, **fields)


def split_state(text: str, n: int, part_bytes: int = PART_BYTES) -> list[bytes]:
    """La respuesta a `query` que no cabe en un datagrama, en partes de como mucho `part_bytes` sin partir ninguna
    línea (RFC 0011 §9.1). Cada parte empieza con `agmen-hub/1 parte i=<k> de=<m> n=<n>`."""
    head_max = len(hp.line("parte", i=10 ** 6, de=10 ** 6, n=n)) + 1   # la primera línea, con números de sobra
    room = part_bytes - head_max
    chunks: list[list[str]] = [[]]
    size = 0
    for ln in text.split("\n"):
        if len(ln.encode()) + 1 > room:
            ln = _cut_line(ln, room - 1)
        cost = len(ln.encode()) + 1
        if chunks[-1] and size + cost > room:
            chunks.append([])
            size = 0
        chunks[-1].append(ln)
        size += cost
    m = len(chunks)
    return ["\n".join([hp.line("parte", i=k, de=m, n=n)] + lines).encode() for k, lines in enumerate(chunks, 1)]


class Respuesta(list):
    """La lista del hub (como siempre: [(op, campos), …]). `incompleta`: None, o (k, m) si de una respuesta en
    partes solo llegaron k de m. `repetidas`: por cada línea, en el mismo orden, las claves que vinieron más de una
    vez en ella (hp.parse); None si no se sabe."""
    incompleta: tuple[int, int] | None = None
    repetidas: list[frozenset[str]] | None = None


_PART_B = (hp.PREFIX + " parte ").encode()


def _join(group: dict[int, bytes], m: int) -> Respuesta:
    """Las partes que llegaron, en orden, ya leídas (una inválida no tumba a las demás). §10.6: si faltan partes o
    alguna no se puede leer, la respuesta queda `incompleta` = (las que sí se leyeron, m)."""
    out = Respuesta()
    out.repetidas = []
    ok = 0
    for k in sorted(group):
        try:
            rep: list[frozenset[str]] = []
            lines = hp.parse(group[k], rep)
        except hp.ProtocolError:
            continue   # (no pasa con un hub de Agmen; si pasa, la lista se ve con menos líneas y se dice incompleta)
        out.extend(lines)
        out.repetidas.extend(rep)
        ok += 1
    if ok < m:
        out.incompleta = (ok, m)
    return out


_told_incomplete: set[str] = set()   # hubs de los que ya se dijo que su lista llegó incompleta (hasta que llegue entera)


def _say_incomplete(hub: str, text: str) -> None:
    if hub not in _told_incomplete:
        _told_incomplete.add(hub)
        print(f"⚠ {text}", file=sys.stderr, flush=True)


def query(hub: str = hp.DEFAULT_HUB, timeout: float = 1.0, say=_say_incomplete) -> Respuesta:
    """La lista del hub en `hub`. Si viene en partes (RFC 0011 §9.1) las junta, con `timeout` como tope total; si al
    vencer faltan partes, devuelve lo que llegó (`incompleta` = (k, m)) y lo dice con `say(hub, texto)` (por omisión,
    una vez por hub en stderr; `say=None`: no lo dice, lo trata quien llama). ConnectionError si no contesta."""
    host, port = hub.rsplit(":", 1)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, QUERY_RCVBUF)
    except OSError:
        pass   # (lo que el sistema dé: con uno chico se pueden perder partes, y se dice)
    end = time.monotonic() + timeout
    got: dict[tuple[int, int], dict[int, bytes]] = {}   # (n, m) → {k: las líneas de la parte k, sin leer}
    try:
        s.settimeout(timeout)
        s.sendto(hp.encode("query"), (host, int(port)))
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            s.settimeout(left)
            try:
                data, _ = s.recvfrom(65536)
            except (socket.timeout, ConnectionResetError):
                break
            if not data.startswith(_PART_B):
                # Cabe en un datagrama: como siempre (inválido: ProtocolError). §10.6: aunque antes hayan llegado
                # partes (de otra consulta, viejas), gana esta: es la respuesta a la consulta actual.
                _told_incomplete.discard(hub)
                rep: list[frozenset[str]] = []
                out = Respuesta(hp.parse(data, rep))
                out.repetidas = rep
                return out
            # Solo la primera línea ahora (para leer rápido y que no se llene el búfer); el resto, al final.
            head, _, body = data.partition(b"\n")
            try:
                f = hp.parse(head)[0][1]
                k, m, n = int(f["i"]), int(f["de"]), int(f["n"])
            except (hp.ProtocolError, IndexError, KeyError, ValueError):
                continue
            if not 1 <= k <= m:
                continue
            group = got.setdefault((n, m), {})
            group.setdefault(k, body)   # una parte repetida no cuenta dos veces
            if len(group) == m:
                out = _join(group, m)
                if out.incompleta is None:
                    _told_incomplete.discard(hub)
                    return out
                break   # una parte ilegible: no va a llegar mejor (se dice abajo)
    finally:
        s.close()
    if not got:
        raise ConnectionError(f"no hay un agmen hub en {hub}: corre tu robot con 'agmen run' o abre "
                              f"'agmen hub' en otra terminal")
    (_n, m), group = max(got.items(), key=lambda kv: len(kv[1]))
    out = _join(group, m)
    if say is not None:
        say(hub, f"la lista del hub llegó incompleta ({out.incompleta[0]} de {m} partes): muestro lo que llegó. Vuelve a "
                 f"intentarlo; si se repite, se están perdiendo datagramas en esta computadora")
    return out


def parse_expected(expect: list[str], require: list[str]) -> list[Expected]:
    out: dict[str, Expected] = {}
    for item in expect:
        topic, _, typ = item.partition("=")
        hp.check_topic(topic)
        out[topic] = Expected(topic, typ)
    for topic in require:
        hp.check_topic(topic)
        out.setdefault(topic, Expected(topic)).required = True
    return list(out.values())


def parse_names_args(names: list[str], require: list[str]) -> list[JointNames]:
    """--names TOPIC=a,b,c (una vez por topic) y --require-names TOPIC → la lista para Hub(joints=...)."""
    out: dict[str, JointNames] = {}
    for item in names:
        topic, sep, text = item.partition("=")
        if not sep:
            raise hp.ProtocolError(f"--names {item}: escríbelo como TOPIC=nombre,nombre,..., ej. "
                                   f"--names /patas/cmd=FR_hip,FR_thigh")
        hp.check_topic(topic)
        if topic in out:
            raise hp.ProtocolError(f"--names {topic} está dos veces: cada topic lleva una sola lista")
        try:
            out[topic] = JointNames(topic, hp.parse_joint_names(text))
        except hp.ProtocolError as e:
            raise hp.ProtocolError(f"--names {topic}: {e}") from None
    for topic in require:
        hp.check_topic(topic)
        if topic not in out:
            raise hp.ProtocolError(f"--require-names {topic}: ese topic no tiene lista (falta --names {topic}=...)")
        out[topic].required = True
    return list(out.values())


def parse_frame_topics(items: list[str]) -> dict[str, str]:
    """--frame-topic TOPIC=MARCO (una vez por topic) → {topic: marco}, para Hub(frames=...)."""
    out = {}
    for item in items:
        topic, sep, frame = item.partition("=")
        if not sep or not frame:
            raise hp.ProtocolError(f"--frame-topic {item}: escríbelo como TOPIC=MARCO, ej. --frame-topic /odom=base_link")
        hp.check_topic(topic)
        out[topic] = frame
    return out


def main(args) -> int:
    from . import ensure_utf8_output
    from .cli import _wait_for_ctrl_c

    ensure_utf8_output()

    def log(text: str) -> None:
        print(f"[hub] {text}", flush=True)

    try:
        hub = Hub(args.listen, parse_expected(args.expect or [], args.require or []), log,
                  robot=getattr(args, "robot", "") or "",
                  joints=parse_names_args(getattr(args, "names", None) or [], getattr(args, "require_names", None)
                                          or []),
                  frames=parse_frame_topics(getattr(args, "frame_topic", None) or []))
    except (OSError, hp.ProtocolError) as e:
        print(f"[hub] error: {e}", file=sys.stderr)
        return 2
    exp = f" · {len(hub.expected)} topics esperados" if hub.expected else ""
    if hub.joints:
        exp += f" · {len(hub.joints)} topics con lista de articulaciones"
    log(f"Agmen {__version__} · directorio de topics en {args.listen}{exp} · los datos van directo entre nodos")
    stop = threading.Event()
    worker = threading.Thread(target=hub.serve, args=(stop,), daemon=True)
    worker.start()
    try:
        _wait_for_ctrl_c(stop)
    finally:
        stop.set()
        hub.close(1)
        worker.join(1)
    return 0
