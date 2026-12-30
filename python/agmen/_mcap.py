"""agmen._mcap — leer y escribir archivos MCAP (RFC 0010), sin dependencias.

MCAP (https://mcap.dev/spec) es el formato de grabación de ROS 2 y de Foxglove:
registros `Schema`, `Channel` (un topic) y `Message` (con `log_time` y
`publish_time`), agrupados en *chunks* con índices, y un resumen al final.
Agmen lo usa con su propio perfil y su propia codificación ("agmen"): cada
mensaje es el paquete de Agmen completo (sobre + payload), sin cambiar un byte.

    w = Writer("vuelta1.mcap", profile="agmen")
    sid = w.add_schema("Imagen", "agmen", b"agmen/1 Imagen{...}")
    cid = w.add_channel("/camara", "agmen", sid, {"schema_id": "..."})
    w.add_message(cid, log_time, publish_time, seq, paquete)
    w.close()

    r = Reader("vuelta1.mcap")
    for m in r.messages(["/camara"]):
        m.channel.topic, m.log_time, m.data      # data: memoryview (sin copiar)

Lo escrito aquí lo lee la biblioteca oficial (`pip install mcap`) y al revés:
las pruebas lo revisan (python/test_mcap.py). Con compresión (zstd o lz4) se
necesitan los paquetes `zstandard` o `lz4`; sin compresión, nada.

Si el archivo quedó cortado (el grabador se cayó), se lee de principio a fin
hasta el último registro completo, y `repair()` saca una copia con su índice (y,
si hay una parte dañada, con lo que va antes y después). Lo mismo si el resumen
del final está dañado (su CRC no coincide): no se usa, y se avisa.
"""

from __future__ import annotations

import bisect
import contextlib
import datetime
import gc
import heapq
import inspect
import itertools
import mmap
import os
import re
import stat
import struct
import sys
import time
import weakref
import zlib
from dataclasses import dataclass, field

from ._shell import shell_command

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER, OP_FOOTER, OP_SCHEMA, OP_CHANNEL, OP_MESSAGE = 0x01, 0x02, 0x03, 0x04, 0x05
OP_CHUNK, OP_MESSAGE_INDEX, OP_CHUNK_INDEX, OP_ATTACHMENT, OP_ATTACHMENT_INDEX = 0x06, 0x07, 0x08, 0x09, 0x0A
OP_STATISTICS, OP_METADATA, OP_METADATA_INDEX, OP_SUMMARY_OFFSET, OP_DATA_END = 0x0B, 0x0C, 0x0D, 0x0E, 0x0F

_REC = struct.Struct("<BQ")             # opcode, largo del contenido
_MSG = struct.Struct("<BQHIQQ")         # registro Message hasta antes de los datos
_U16, _U32, _U64 = struct.Struct("<H"), struct.Struct("<I"), struct.Struct("<Q")
_FOOTER_LEN = 9 + 8 + 8 + 4             # registro Footer completo
# El principio de un registro Chunk: opcode, largo, horas, tamaño, CRC y una compresión que existe
_CHUNK_HEAD = re.compile(rb"\x06(?=.{36}(?:\0{4}|\x04\0{3}zstd|\x03\0{3}lz4))", re.DOTALL)


class McapError(ValueError):
    """El archivo no es MCAP, está dañado o usa algo que no se puede leer."""


class MissingPackage(McapError):
    """Al archivo no le pasa nada: falta instalar el paquete que lo descomprime. No es un final cortado."""


# Al salir por un error se limpian SOLO los marcos de Agmen del traceback (por módulo: agmen y agmen.*). Guardan
# mensajes y chunks, vistas del archivo (también wire.parse o decode_payload, que reciben esas vistas); los del
# programa nunca (sus variables le sirven a quien depura: pdb.post_mortem, %debug), ni un generador suyo.
# De Agmen, los generadores solo se limpian en los módulos de grabaciones: los suyos (messages, los chunks) ya
# terminaron cuando aparecen en un traceback. Un generador de otro módulo de Agmen podría estar suspendido y
# seguir en uso, y en Python 3.11/3.12 frame.clear() lo daría por terminado: esos no se tocan.
# (Los de agmen.frames son los que recorren la grabación de Frames.from_recording.)
_RECORDING_MODULES = frozenset({"agmen._mcap", "agmen.recording", "agmen.play", "agmen.frames"})
_GENERATOR_FLAGS = inspect.CO_GENERATOR | inspect.CO_COROUTINE | inspect.CO_ASYNC_GENERATOR


def _clear_own_frames(tb) -> None:
    """Suelta las variables de los marcos del traceback que son de Agmen (y ya terminaron)."""
    while tb is not None:
        frame = tb.tb_frame
        module = frame.f_globals.get("__name__") or ""
        ours = module == "agmen" or module.startswith("agmen.")
        if ours and (module in _RECORDING_MODULES or not frame.f_code.co_flags & _GENERATOR_FLAGS):
            try:
                frame.clear()
            except RuntimeError:
                pass                       # se está ejecutando: sus variables se sueltan al terminar
        tb = tb.tb_next


# ---------------------------------------------------------------------------
# Registros
# ---------------------------------------------------------------------------

@dataclass
class Schema:
    id: int
    name: str
    encoding: str
    data: bytes


@dataclass
class Channel:
    id: int
    schema_id: int
    topic: str
    message_encoding: str
    metadata: dict[str, str] = field(default_factory=dict)


@dataclass
class Message:
    channel: Channel
    sequence: int
    log_time: int
    publish_time: int
    data: memoryview


@dataclass
class Attachment:
    name: str
    media_type: str
    log_time: int
    create_time: int
    data: memoryview


@dataclass
class ChunkInfo:
    """Lo que dice un ChunkIndex (o lo que se vio al leer el chunk)."""
    start: int                 # dónde empieza el registro Chunk
    length: int                # cuánto mide el registro Chunk
    message_start_time: int
    message_end_time: int
    channels: set[int] = field(default_factory=set)
    compression: str = ""
    index: dict[int, int] = field(default_factory=dict)   # canal → dónde está su MessageIndex (vacío = no se sabe)


def when(t: int, start: int) -> str:
    """12.3 s (14:05:09): del principio de la grabación, y la hora si se grabó con el reloj real."""
    text = f"{(t - start) / 1e9:.1f} s"
    if t > 10**18:                             # más de 31 años desde 1970: no es un reloj simulado
        with contextlib.suppress(ValueError, OverflowError, OSError):      # una hora imposible (el archivo está dañado)
            text += datetime.datetime.fromtimestamp(t / 1e9).strftime(" (%H:%M:%S)")
    return text


def _str(value: str) -> bytes:
    b = value.encode()
    return _U32.pack(len(b)) + b


def _map(values: dict[str, str]) -> bytes:
    body = b"".join(_str(k) + _str(v) for k, v in values.items())
    return _U32.pack(len(body)) + body


def _record(op: int, body: bytes) -> bytes:
    return _REC.pack(op, len(body)) + body


def _schema_record(s: Schema) -> bytes:
    return _record(OP_SCHEMA, _U16.pack(s.id) + _str(s.name) + _str(s.encoding) + _U32.pack(len(s.data)) + s.data)


def _channel_record(c: Channel) -> bytes:
    return _record(OP_CHANNEL, _U16.pack(c.id) + _U16.pack(c.schema_id) + _str(c.topic)
                   + _str(c.message_encoding) + _map(c.metadata))


def _compressors():
    out = {}
    try:
        import zstandard

        out["zstd"] = (lambda b: zstandard.ZstdCompressor(level=3).compress(b),
                       lambda b, n: zstandard.ZstdDecompressor().decompress(b, max_output_size=n))
    except ImportError:
        pass
    try:
        import lz4.frame

        out["lz4"] = (lambda b: lz4.frame.compress(b), lambda b, n: lz4.frame.decompress(b))
    except ImportError:
        pass
    return out


def _need(kind: str):
    found = _compressors()
    if kind not in found:
        pkg = {"zstd": "zstandard", "lz4": "lz4"}.get(kind)
        if pkg is None:                    # p. ej. ceros: se fue la luz y el sistema no alcanzó a escribir esa parte
            raise McapError(f"el archivo está dañado: un bloque dice usar la compresión {kind[:20]!a}, y solo hay zstd y lz4")
        raise MissingPackage(f"el archivo usa compresión '{kind}' y falta el paquete {pkg}: "
                             f"pip install agmen[grabar]")
    return found[kind]


# ---------------------------------------------------------------------------
# Escribir
# ---------------------------------------------------------------------------

class Writer:
    """Escribe un MCAP en *chunks* de `chunk_size` bytes o `chunk_seconds`
    segundos (lo que llegue primero; RFC 0010 D9): cada chunk queda completo en
    el archivo antes del siguiente, con el índice de sus mensajes. Al cerrar
    escribe el resumen (esquemas, canales, estadísticas e índices).

    No es seguro entre hilos: un hilo escribe (el grabador tiene el suyo)."""

    def __init__(self, output, profile: str = "agmen", library: str = "agmen",
                 chunk_size: int = 4 << 20, chunk_seconds: float = 1.0, compression: str | None = None) -> None:
        if compression not in (None, "", "zstd", "lz4"):
            raise ValueError(f"compresión '{compression}': usa zstd, lz4 o ninguna")
        self._compress = _need(compression)[0] if compression else None
        self.compression = compression or ""
        self._own = isinstance(output, (str, os.PathLike))
        self._f = open(output, "wb") if self._own else output
        self.chunk_size = int(chunk_size)
        self.chunk_seconds = float(chunk_seconds)
        self._pos = 0
        self._schemas: dict[int, Schema] = {}
        self._channels: dict[int, Channel] = {}
        self._chunk_indexes: list[bytes] = []
        self._attachment_indexes: list[bytes] = []
        self._metadata_indexes: list[bytes] = []
        self._counts: dict[int, int] = {}
        self.message_count = 0
        self.start_time = 0
        self.end_time = 0
        self._chunk_count = 0
        self._attachment_count = 0
        self._metadata_count = 0
        self._buf = bytearray()                 # registros del chunk en curso (sin comprimir)
        self._index: dict[int, list[tuple[int, int]]] = {}
        self._chunk_msgs = 0
        self._chunk_t0 = self._chunk_t1 = 0
        self._chunk_opened = 0.0                # time.monotonic() del primer mensaje del chunk
        self._closed = False
        try:
            self._write(MAGIC)
            self._write(_record(OP_HEADER, _str(profile) + _str(library)))
        except BaseException:
            if self._own:                       # disco lleno: en Windows, abierto no se podría borrar
                with contextlib.suppress(OSError):
                    self._f.close()
            raise

    # --- bytes al archivo ---
    def _write(self, data) -> None:
        self._f.write(data)
        self._pos += len(data)

    @property
    def bytes_written(self) -> int:
        """Bytes ya escritos en el archivo (sin contar el chunk en curso)."""
        return self._pos

    @property
    def pending_bytes(self) -> int:
        return len(self._buf)

    # --- registros ---
    def add_schema(self, name: str, encoding: str, data: bytes) -> int:
        sid = len(self._schemas) + 1
        s = Schema(sid, name, encoding, bytes(data))
        self._schemas[sid] = s
        self._buf += _schema_record(s)          # va en el chunk: quien lea de corrido lo ve antes que sus mensajes
        return sid

    def add_channel(self, topic: str, message_encoding: str, schema_id: int,
                    metadata: dict[str, str] | None = None) -> int:
        cid = len(self._channels) + 1
        if cid > 0xFFFF:
            raise McapError("un MCAP tiene como mucho 65 535 canales")
        c = Channel(cid, schema_id, topic, message_encoding, dict(metadata or {}))
        self._channels[cid] = c
        self._counts[cid] = 0
        self._buf += _channel_record(c)
        return cid

    def add_message(self, channel_id: int, log_time: int, publish_time: int, sequence: int, *parts) -> None:
        """Un mensaje. `parts`: los bytes, en uno o varios pedazos (así el sobre
        y una imagen de la memoria compartida se pegan sin armar otro buffer)."""
        n = sum(len(p) if not isinstance(p, memoryview) else p.nbytes for p in parts)
        if self._chunk_msgs == 0:
            self._chunk_t0 = self._chunk_t1 = log_time
            self._chunk_opened = time.monotonic()
        else:
            self._chunk_t0 = min(self._chunk_t0, log_time)
            self._chunk_t1 = max(self._chunk_t1, log_time)
        self._index.setdefault(channel_id, []).append((log_time, len(self._buf)))
        self._buf += _MSG.pack(OP_MESSAGE, 2 + 4 + 8 + 8 + n, channel_id, sequence & 0xFFFFFFFF,
                               log_time, publish_time)
        for p in parts:
            self._buf += p
        self._chunk_msgs += 1
        self._counts[channel_id] = self._counts.get(channel_id, 0) + 1
        if self.message_count == 0:
            self.start_time = self.end_time = log_time
        else:
            self.start_time = min(self.start_time, log_time)
            self.end_time = max(self.end_time, log_time)
        self.message_count += 1
        if len(self._buf) >= self.chunk_size:
            self.flush_chunk()

    def tick(self, now: float | None = None) -> None:
        """Cierra el chunk en curso si ya tiene `chunk_seconds`: lo grabado nunca
        espera más de eso en la memoria (llámalo aunque no lleguen mensajes)."""
        if self._chunk_msgs and (now if now is not None else time.monotonic()) - self._chunk_opened >= self.chunk_seconds:
            self.flush_chunk()

    def flush_chunk(self) -> None:
        """Escribe el chunk en curso (y el índice de sus mensajes)."""
        if self._chunk_msgs == 0:
            return
        raw = memoryview(self._buf)                 # sin copiar el chunk (una imagen 4K son 25 MB)
        crc = zlib.crc32(raw)
        data = self._compress(raw) if self._compress else raw
        body = (struct.pack("<QQQI", self._chunk_t0, self._chunk_t1, len(raw), crc) + _str(self.compression)
                + _U64.pack(len(data)))
        start = self._pos
        self._write(_REC.pack(OP_CHUNK, len(body) + len(data)) + body)
        self._write(data)
        length = self._pos - start
        index_start = self._pos
        offsets = {}
        for cid, entries in self._index.items():
            offsets[cid] = self._pos
            payload = b"".join(struct.pack("<QQ", t, o) for t, o in entries)
            self._write(_record(OP_MESSAGE_INDEX, _U16.pack(cid) + _U32.pack(len(payload)) + payload))
        offsets_body = b"".join(_U16.pack(cid) + _U64.pack(off) for cid, off in offsets.items())
        self._chunk_indexes.append(_record(OP_CHUNK_INDEX,
            struct.pack("<QQQQ", self._chunk_t0, self._chunk_t1, start, length)
            + _U32.pack(len(offsets_body)) + offsets_body + _U64.pack(self._pos - index_start)
            + _str(self.compression) + struct.pack("<QQ", len(data), len(raw))))
        self._chunk_count += 1
        data = None
        raw.release()
        self._buf = bytearray()
        self._index = {}
        self._chunk_msgs = 0
        self._f.flush()

    def add_metadata(self, name: str, values: dict[str, str]) -> None:
        self.flush_chunk()
        start = self._pos
        self._write(_record(OP_METADATA, _str(name) + _map({str(k): str(v) for k, v in values.items()})))
        self._metadata_indexes.append(_record(OP_METADATA_INDEX, struct.pack("<QQ", start, self._pos - start)
                                              + _str(name)))
        self._metadata_count += 1
        self._f.flush()

    def add_attachment(self, name: str, media_type: str, data: bytes, log_time: int = 0, create_time: int = 0) -> None:
        self.flush_chunk()
        data = bytes(data)
        body = struct.pack("<QQ", log_time, create_time) + _str(name) + _str(media_type) + _U64.pack(len(data)) + data
        start = self._pos
        self._write(_record(OP_ATTACHMENT, body + _U32.pack(zlib.crc32(body))))
        self._attachment_indexes.append(_record(OP_ATTACHMENT_INDEX,
            struct.pack("<QQQQQ", start, self._pos - start, log_time, create_time, len(data))
            + _str(name) + _str(media_type)))
        self._attachment_count += 1
        self._f.flush()

    # --- cerrar ---
    def close(self) -> None:
        """Termina el archivo: el último chunk, el resumen y el pie."""
        if self._closed:
            return
        self._closed = True
        self.flush_chunk()
        self._write(_record(OP_DATA_END, _U32.pack(0)))   # 0 = CRC de la sección de datos no calculado
        summary_start = self._pos
        groups: list[tuple[int, bytes]] = [
            (OP_SCHEMA, b"".join(_schema_record(s) for s in self._schemas.values())),
            (OP_CHANNEL, b"".join(_channel_record(c) for c in self._channels.values())),
            (OP_STATISTICS, _record(OP_STATISTICS, self._statistics())),
            (OP_CHUNK_INDEX, b"".join(self._chunk_indexes)),
            (OP_ATTACHMENT_INDEX, b"".join(self._attachment_indexes)),
            (OP_METADATA_INDEX, b"".join(self._metadata_indexes)),
        ]
        summary = bytearray()
        offsets = bytearray()
        for op, data in groups:
            if data:
                offsets += _record(OP_SUMMARY_OFFSET, struct.pack("<BQQ", op, summary_start + len(summary), len(data)))
                summary += data
        summary_offset_start = summary_start + len(summary)
        summary += offsets
        footer_head = _REC.pack(OP_FOOTER, 20) + struct.pack("<QQ", summary_start, summary_offset_start)
        crc = zlib.crc32(footer_head, zlib.crc32(bytes(summary)))
        self._write(summary)
        self._write(footer_head + _U32.pack(crc))
        self._write(MAGIC)
        self._f.flush()
        if self._own:
            self._f.close()

    def _statistics(self) -> bytes:
        counts = b"".join(_U16.pack(cid) + _U64.pack(n) for cid, n in self._counts.items())
        return (_U64.pack(self.message_count) + _U16.pack(len(self._schemas)) + _U32.pack(len(self._channels))
                + _U32.pack(self._attachment_count) + _U32.pack(self._metadata_count) + _U32.pack(self._chunk_count)
                + _U64.pack(self.start_time) + _U64.pack(self.end_time) + _U32.pack(len(counts)) + counts)

    def __enter__(self):
        return self

    def __exit__(self, *exc) -> None:
        self.close()


# ---------------------------------------------------------------------------
# Leer
# ---------------------------------------------------------------------------

_told_damaged: set[tuple[str, int, int, str]] = set()   # de qué archivos ya se dijo que su resumen está dañado


class _Cursor:
    """Lee campos de un buffer, revisando que no se salga (archivo dañado → McapError)."""

    __slots__ = ("b", "p", "end")

    def __init__(self, b: memoryview, start: int = 0, end: int | None = None) -> None:
        self.b, self.p, self.end = b, start, len(b) if end is None else end

    def take(self, n: int) -> memoryview:
        if n < 0 or self.p + n > self.end:
            raise McapError("registro cortado o dañado")
        v = self.b[self.p:self.p + n]
        self.p += n
        return v

    def u16(self) -> int:
        return _U16.unpack(self.take(2))[0]

    def u32(self) -> int:
        return _U32.unpack(self.take(4))[0]

    def u64(self) -> int:
        return _U64.unpack(self.take(8))[0]

    def string(self) -> str:
        try:
            return str(self.take(self.u32()), "utf-8")
        except UnicodeDecodeError:
            raise McapError("texto que no es UTF-8") from None

    def strmap(self) -> dict[str, str]:
        end = self.p + self.u32()
        if end > self.end:
            raise McapError("mapa cortado o dañado")
        out = {}
        while self.p < end:
            k = self.string()
            out[k] = self.string()
        return out


class Reader:
    """Lee un MCAP. Con el resumen del final usa sus índices; si el archivo quedó
    cortado (sin resumen), lo recorre de principio a fin hasta el último
    registro completo (`complete` = False, `truncated` = True si el último
    registro quedó a medias o está dañado; `damaged` = True si no es solo un final
    sin terminar: hay una parte dañada). Igual si el resumen está dañado (`summary_damaged`):
    un índice con un número cambiado haría saltarse bloques enteros sin decir nada.

    `salvage` (lo usa repair): lo recorre siempre entero y sigue después de lo
    dañado; lo que no se leyó queda en `gaps`, [(desde qué byte, hasta cuál)].

    `source`: una ruta (se mapea a memoria: los mensajes son vistas, sin copiar)
    o bytes.

    close() suelta el mapa. Si el programa todavía usa algo leído (un mensaje,
    un arreglo de as_array(), los bytes de una imagen), el archivo no se puede
    soltar: close() lo avisa una vez y el archivo se suelta solo cuando eso se
    libera (o con otro close()). Lo leído sigue sirviendo; el lector, no."""

    def __init__(self, source, salvage: bool = False) -> None:
        self._file = None
        self._mm = None
        self._mm_left = None               # el mapa que close() no pudo cerrar (weakref): se cierra en otro close()
        self._collected = False            # ¿ya se le pidió al recolector que soltara lo que nadie usa?
        self._closed = False
        self._warned = False
        self._on_error = False             # close() por un error: el aviso lo dice así
        self.attachments: list[Attachment] = []
        self.path = os.fspath(source) if isinstance(source, (str, os.PathLike)) else None
        if isinstance(source, (str, os.PathLike)):
            self._file = open(source, "rb")
            size = os.fstat(self._file.fileno()).st_size
            if size == 0:
                self._file.close()
                raise McapError("el archivo está vacío")
            try:
                self._mm = mmap.mmap(self._file.fileno(), 0, access=mmap.ACCESS_READ)
            except BaseException:
                self._file.close()
                raise
            self._b = memoryview(self._mm)
        else:
            self._b = memoryview(bytes(source) if not isinstance(source, (bytes, bytearray, memoryview)) else source)
        if len(self._b) < len(MAGIC) or self._b[:len(MAGIC)] != MAGIC:
            self.close()
            raise McapError("no es un archivo MCAP (falta la marca \\x89MCAP0 al principio)")
        self.profile = self.library = ""
        self.schemas: dict[int, Schema] = {}
        self.channels: dict[int, Channel] = {}
        self.metadata: list[tuple[str, dict[str, str]]] = []
        self.attachments: list[Attachment] = []
        self.statistics: dict | None = None
        self.chunks: list[ChunkInfo] = []
        self._loose: list[int] = []        # mensajes fuera de chunks (offsets)
        self.complete = False
        self.truncated = False
        self.damaged = False
        self._salvage = salvage
        self.summary_damaged = False
        self.gaps: list[tuple[int, int]] = []
        self.others = 0                    # con salvage: registros de otra herramienta, o con datos de más
        self.wrong_times = False           # con salvage: un bloque cuyo encabezado no dice las horas de sus mensajes
        self.scanned: dict[int, int] = {}  # canal → cuántos mensajes se vieron al recorrerlo
        self.indexed: list[ChunkInfo] | None = None        # con salvage: los bloques que decía el índice
        self._data_end = len(self._b)
        try:
            self._read_header()
            if self._read_summary():
                if salvage:
                    self.indexed = self.chunks
                    self._scan(salvage)
            else:
                self._scan(salvage)
                if self.damaged and not salvage:
                    self._warn_damaged(self._damaged_text())
        except BaseException as e:
            self._close_on_error(e)
            raise

    # --- cerrar ---
    def close(self) -> None:
        """Suelta el archivo. Primero suelta las vistas del mapa que guarda el
        propio lector (los adjuntos y la vista de todo el archivo): sin eso, una
        grabación con adjuntos (todas las de agmen run) nunca se soltaba.

        Si aun así queda una vista viva (algo que el programa leyó y conserva),
        el mapa no se puede cerrar: se avisa una vez y se guarda una referencia
        débil al mapa. Se cierra solo cuando la última vista se libera, o con
        otro close(). Desde el primer close() el lector se porta como cerrado."""
        self._closed = True
        # Los adjuntos: el lector suelta su referencia, sin soltar la vista (quien la guardó la sigue usando, y
        # entonces el mapa no cierra y se avisa abajo).
        self.attachments = []
        try:
            self._b.release()
        except BufferError:
            pass                      # ídem
        if self._mm is not None:
            mm, self._mm = self._mm, None
            if not self._close_map(mm):
                self._mm_left = weakref.ref(mm)
                self._warn_open()
        elif self._mm_left is not None:
            mm = self._mm_left()
            if mm is None or mm.closed:
                self._mm_left = None          # ya se soltó solo (la última vista se liberó)
            elif self._close_map(mm):
                self._mm_left = None
            else:
                self._warn_open()             # solo avisa si no había avisado
        if self._file is not None:
            self._file.close()        # el mapa tiene su propia copia del descriptor
            self._file = None

    def _close_map(self, mm) -> bool:
        """Cierra el mapa. False = algo lo sigue usando de verdad.

        Una vista puede quedar en objetos que ya nadie usa y que el recolector de Python aún no soltó. Por ejemplo, en
        3.12.16: si suelta un generador abandonado mientras corre una función de aquí, ese generador se queda con las
        variables de esa función hasta la siguiente vuelta. Eso no lo guarda tu programa: se recoge, y se prueba otra vez.
        Una sola vez por lector, y no en cada close(): con millones de objetos, recoger detiene al programa un rato."""
        while True:
            try:
                mm.close()
                return True
            except BufferError:
                if self._collected:
                    return False
                self._collected = True
                gc.collect()

    @property
    def _mapped(self) -> bool:
        """True mientras el archivo siga mapeado (abierto, o cerrado con una vista viva)."""
        if self._mm is not None:
            return not self._mm.closed
        mm = self._mm_left() if self._mm_left is not None else None
        return mm is not None and not mm.closed

    def _close_on_error(self, exc: BaseException | None) -> None:
        """close() al salir por un error (with, o el error al abrir o al reparar). El traceback del error guarda
        las variables de cada función por la que pasó (mensajes, vistas del archivo): se limpian las de este
        lector, para que no impidan soltar el archivo. Las del programa no se tocan: si una retiene el archivo,
        se avisa (el aviso del camino de error)."""
        if exc is None:
            self.close()
            return
        _clear_own_frames(exc.__traceback__)
        self._on_error = True
        try:
            self.close()
        finally:
            self._on_error = False

    def _warn_open(self) -> None:
        if self._warned:
            return
        self._warned = True
        if self._on_error:
            text = ("la grabación sigue abierta: se cerró por un error y algo leído de ella sigue en uso. Lo guarda "
                    "el error (las variables de las funciones por las que pasó, como la de un for) o el programa "
                    "(un mensaje en una lista, un arreglo de as_array()). En Windows no se podrá borrar ni "
                    "reemplazar el archivo hasta que se suelte; se suelta solo en cuanto nada lo use. Qué hacer: "
                    "copia lo que quieras conservar (copy.deepcopy(msg), arr.copy()) y suelta el error (del e, o "
                    "sal del except) o la variable que lo guarda (del m).")
        else:
            text = ("la grabación sigue abierta porque algún mensaje (o adjunto) que leíste de ella, o un recorrido "
                    "de messages() a medias, sigue en uso (son vistas del archivo, sin copiar). En Windows no se "
                    "podrá borrar ni reemplazar el archivo hasta que lo sueltes. Lo típico: la variable del for "
                    "sigue apuntando al último mensaje al salir del bucle (for m in rec.messages(...)), o guardaste "
                    "un arreglo de as_array(), los bytes de una imagen o una tabla de table(). Qué hacer: suelta "
                    "esa variable (por ejemplo del m, o sal de la función); el archivo se suelta solo en cuanto nada "
                    "lo use, o con otro close(). Para conservar algo después de cerrar, cópialo antes: "
                    "copy.deepcopy(msg), arr.copy() o, una tabla, tabla.take(numpy.arange(tabla.num_rows)).")
        print(f"[agmen] ⚠ {self.path}: {text}", file=sys.stderr, flush=True)

    def _warn_damaged(self, text: str) -> None:
        """Se dice una vez por archivo: agmen run --play, por ejemplo, abre varias veces el mismo."""
        name = self.path or "la grabación"
        if self._file is not None:
            st = os.fstat(self._file.fileno())
            key = (os.path.abspath(name), st.st_size, st.st_mtime_ns, text)      # si se copia otra vez, es otro
            if key in _told_damaged:
                return
            if len(_told_damaged) >= 256:
                _told_damaged.clear()
            _told_damaged.add(key)
        print(f"[agmen] ⚠ {name}: {text}", file=sys.stderr, flush=True)

    def _rescue(self) -> str:
        """Qué hacer con una grabación dañada."""
        command = shell_command("agmen", "info", "--reparar", self.path) if self.path else "agmen info --reparar"
        return f"Para rescatar lo demás en otro archivo, sin tocar este: {command}"

    def _damaged_text(self) -> str:
        """Una parte dañada, y sin índice para saltársela: hasta dónde se lee, y qué hacer."""
        marks = self._marks()
        until = f"se lee hasta {when(max(m[2] for m in marks), min(m[1] for m in marks))}, y lo que sigue no" if marks \
            else "no se lee ningún mensaje"
        return f"tiene una parte dañada: {until}. {self._rescue()}"

    def _damaged_chunk(self, info: ChunkInfo, why: McapError, more: str = "") -> McapError:
        """El error al leer un bloque dañado: qué archivo, desde qué hora y qué hacer. (Si falta un paquete, ese mismo error.)"""
        if isinstance(why, MissingPackage):
            return why
        _clear_own_frames(why.__traceback__)       # queda dentro del error nuevo, y guarda vistas del archivo
        start = min(c.message_start_time for c in self.chunks)
        return McapError(f"{self.path or 'la grabación'} tiene una parte dañada desde {when(info.message_start_time, start)}: "
                         f"{why}. {more}{self._rescue()}")

    def bad_header(self, seconds: float = 0.5) -> ChunkInfo | None:
        """El primer bloque cuyo encabezado no dice lo mismo que el índice. No lee los datos, y en un disco lento lo deja a
        los `seconds`: None no dice que la grabación esté sana (eso lo dice repair)."""
        limit = time.monotonic() + seconds
        for info in self.chunks:
            if time.monotonic() > limit:
                break
            rec = self._record_at(info.start)
            if rec is None or rec[0] != OP_CHUNK or rec[2] - info.start != info.length or \
                    (self._chunk_end(info.start) or rec[2] + 1) > rec[2] or \
                    struct.unpack_from("<QQ", self._b, rec[1]) != (info.message_start_time, info.message_end_time):
                return info
        return None

    def _marks(self) -> list[tuple[int, int, int]]:
        """(dónde está, primera hora, última hora) de cada bloque o mensaje suelto, en el orden del archivo."""
        return sorted([(c.start, c.message_start_time, c.message_end_time) for c in self.chunks]
                      + [(pos, *_U64.unpack_from(self._b, pos + 15) * 2) for pos in self._loose])

    def _check_open(self) -> None:
        if self._closed:
            raise ValueError(f"{self.path or 'la grabación'}: el lector ya está cerrado (se llamó a close()); "
                             f"ábrela de nuevo para leerla")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self._close_on_error(exc)

    # --- encabezado y resumen ---
    def _record_at(self, pos: int) -> tuple[int, int, int] | None:
        """(opcode, inicio del contenido, fin) del registro en `pos`, o None si no cabe."""
        if self._closed:
            self._check_open()
        if pos + 9 > len(self._b):
            return None
        op, n = _REC.unpack_from(self._b, pos)
        if pos + 9 + n > len(self._b):
            return None
        return op, pos + 9, pos + 9 + n

    def _read_header(self) -> None:
        rec = self._record_at(len(MAGIC))
        try:
            if rec is None or rec[0] != OP_HEADER:
                raise McapError("MCAP sin registro Header")
            c = _Cursor(self._b, rec[1], rec[2])
            self.profile, self.library, self._first = c.string(), c.string(), rec[2]
        except McapError as e:
            if not self._salvage:
                raise McapError(f"el principio está dañado ({e}). {self._rescue()}") from None
            self._first = rec[2] if rec is not None and self._starts_record(rec[2]) else self._next_chunk(0) or len(self._b)
            self.gaps.append((len(MAGIC), self._first))

    def _read_summary(self) -> bool:
        b = self._b
        if len(b) < len(MAGIC) * 2 + _FOOTER_LEN or b[-len(MAGIC):] != MAGIC:
            return False
        foot = len(b) - len(MAGIC) - _FOOTER_LEN
        op, n = _REC.unpack_from(b, foot)
        if op != OP_FOOTER or n != 20:
            return False
        summary_start, offset_start, crc = struct.unpack_from("<QQI", b, foot + 9)
        if summary_start == 0:
            return False                       # sin resumen: se recorre todo
        inside = len(MAGIC) < summary_start <= foot
        # El CRC cubre el resumen y el pie, hasta antes de él mismo. 0 = quien lo escribió no lo calculó.
        if crc and not (inside and zlib.crc32(b[summary_start:foot + 25]) == crc):
            self.summary_damaged = True
            if self._salvage:
                return False                   # se está reparando: ya se sabe
            self._warn_damaged("el índice del final está dañado (su CRC no coincide) y no lo uso: leo el archivo de principio "
                               "a fin, que tarda más. Qué hacer: cópialo otra vez de donde lo grabaste, o saca una copia "
                               "con su índice con agmen info --reparar (no toca este archivo)")
            return False
        if not inside:
            raise McapError("el pie del MCAP apunta fuera del archivo")
        end = offset_start if offset_start else foot
        pos = summary_start
        try:
            while pos < end:
                rec = self._record_at(pos)
                if rec is None or rec[2] > end:
                    raise McapError("resumen del MCAP cortado")
                op, s, e = rec
                self._summary_record(op, _Cursor(b, s, e))
                pos = e
        except McapError:
            self.schemas, self.channels, self.chunks = {}, {}, []
            self.metadata, self.attachments, self.statistics = [], [], None
            return False
        if not self.chunks and self.statistics and self.statistics["message_count"]:
            return False                       # mensajes sin índice de chunks: se recorre todo
        self.complete = True
        self._data_end = summary_start
        return True

    def _summary_record(self, op: int, c: _Cursor) -> None:
        if op == OP_SCHEMA:
            s = self._schema(c)
            self.schemas[s.id] = s
        elif op == OP_CHANNEL:
            ch = self._channel(c)
            self.channels[ch.id] = ch
        elif op == OP_CHUNK_INDEX:
            t0, t1, start, length = c.u64(), c.u64(), c.u64(), c.u64()
            offsets_end = c.p + c.u32()
            index = {}
            while c.p < offsets_end:
                cid = c.u16()
                index[cid] = c.u64()
            c.u64()                            # largo de los índices de mensajes
            comp = c.string()
            self.chunks.append(ChunkInfo(start, length, t0, t1, set(index), comp, index))
        elif op == OP_STATISTICS:
            st = {"message_count": c.u64(), "schema_count": c.u16(), "channel_count": c.u32(),
                  "attachment_count": c.u32(), "metadata_count": c.u32(), "chunk_count": c.u32(),
                  "message_start_time": c.u64(), "message_end_time": c.u64()}
            counts = {}
            end = c.p + c.u32()
            while c.p < end:
                cid = c.u16()
                counts[cid] = c.u64()
            st["channel_message_counts"] = counts
            self.statistics = st
        elif op == OP_METADATA_INDEX:
            start, length = c.u64(), c.u64()
            rec = self._record_at(start)
            if rec and rec[0] == OP_METADATA:
                mc = _Cursor(self._b, rec[1], rec[2])
                self.metadata.append((mc.string(), mc.strmap()))
        elif op == OP_ATTACHMENT_INDEX:
            start = c.u64()
            rec = self._record_at(start)
            if rec and rec[0] == OP_ATTACHMENT:
                self.attachments.append(self._attachment(_Cursor(self._b, rec[1], rec[2])))

    @staticmethod
    def _schema(c: _Cursor) -> Schema:
        sid = c.u16()
        name = c.string()
        enc = c.string()
        return Schema(sid, name, enc, bytes(c.take(c.u32())))

    @staticmethod
    def _channel(c: _Cursor) -> Channel:
        cid, sid = c.u16(), c.u16()
        topic = c.string()
        enc = c.string()
        return Channel(cid, sid, topic, enc, c.strmap())

    @staticmethod
    def _attachment(c: _Cursor) -> Attachment:
        log_time, create_time = c.u64(), c.u64()
        name = c.string()
        media = c.string()
        data = c.take(c.u64())
        return Attachment(name, media, log_time, create_time, data)

    # --- sin resumen: de principio a fin ---
    def _scan(self, salvage: bool = False) -> None:
        """Recorre la sección de datos: esquemas, canales, chunks, metadatos y
        adjuntos. Se detiene en el último registro completo. Con `salvage` se
        salta lo dañado y sigue; lo que no pudo leer queda en `gaps`."""
        # Los esquemas y canales del índice, si se leyó, se quedan: pueden faltar en lo dañado
        self.chunks, self.metadata, self.attachments = [], [], []
        pos = self._first
        b = self._b
        while True:
            rec = self._record_at(pos)
            if rec is None and (pos == len(b) or b[pos:] == MAGIC):
                break
            if rec is not None and (rec[0], rec[2] - rec[1]) in ((OP_DATA_END, 4), (OP_FOOTER, 20)):
                break
            try:
                if rec is None:
                    raise McapError("registro cortado o dañado")
                self._scan_record(pos, *rec, salvage)
                pos = self._after_chunk(pos, rec[2]) if salvage and rec[0] == OP_CHUNK else rec[2]
                continue
            except MissingPackage:
                raise                      # no está dañado: con el paquete se lee entero
            except McapError:
                self.truncated = True
            if not salvage:
                self.damaged = not self._is_unfinished(pos, rec)
                break
            ends = [rec[2]] if rec is not None and rec[0] else []
            if len(b) - pos >= 9 and b[pos] == OP_CHUNK:
                ends.append(self._chunk_end(pos))      # el largo de sus datos también dice dónde termina
            for skip in ends:
                if skip is not None and self._starts_record(skip):     # es creíble, si no se salta un bloque bueno
                    if rec is None or rec[0] != OP_ATTACHMENT:         # un adjunto puede ser otra grabación
                        skip = self._next_chunk(pos + 1, skip) or skip
                    break
            else:
                skip = self._next_chunk(pos + 1)
            self.gaps.append((pos, len(b) if skip is None else skip))
            if skip is None:
                break
            pos = skip
        self._data_end = pos

    def _after_chunk(self, pos: int, end: int) -> int:
        """Dónde sigue un bloque que se leyó bien. Si a su registro le sobran bytes, son campos nuevos (MCAP deja
        agregarlos) o su largo está dañado y alcanza a los registros de después."""
        inner = self._chunk_end(pos)
        if inner == end:
            return end
        after = self._record_at(inner)
        if not self._starts_record(end) or after is not None and OP_HEADER <= after[0] <= OP_DATA_END and after[2] <= end:
            return inner
        self.others += 1
        return end

    def _scan_record(self, pos: int, op: int, s: int, e: int, salvage: bool) -> None:
        b = self._b
        c = _Cursor(b, s, e)
        if op in (0, OP_DATA_END, OP_FOOTER):      # 0 no existe (ceros: se fue la luz); los otros, con otro tamaño
            raise McapError("registro dañado")
        if op == OP_CHUNK:
            info = self._chunk_info(pos, s, e)
            schemas, channels, seen, times = {}, {}, {}, []
            for r in self._chunk_records(info):
                if r[0] == OP_SCHEMA:
                    schemas[r[1].id] = r[1]
                elif r[0] == OP_CHANNEL:
                    channels[r[1].id] = r[1]
                elif r[0] != OP_MESSAGE:
                    self.others += 1
                else:
                    seen[r[1]] = seen.get(r[1], 0) + 1
                    times.append(r[3])
            self.schemas.update(schemas)           # hasta aquí, por si el bloque está dañado
            self.channels.update(channels)
            info.channels.update(seen)
            if salvage and times and (info.message_start_time, info.message_end_time) != (min(times), max(times)):
                info.message_start_time, info.message_end_time = min(times), max(times)    # no llevan CRC: valen las de adentro
                self.wrong_times = True
            for cid, n in seen.items():
                self.scanned[cid] = self.scanned.get(cid, 0) + n
            self.chunks.append(info)
            return
        if op == OP_MESSAGE:
            if e - s < 22:
                raise McapError("mensaje demasiado corto")
            # Nadie los mezcla con bloques, y después no puede empezar un opcode que no existe
            if salvage and (self.chunks or e < len(b) and (b[e] == 0 or OP_DATA_END < b[e] < 0x80)):
                raise McapError("un mensaje fuera de los bloques, o con el largo dañado")
            cid = c.u16()
            self.scanned[cid] = self.scanned.get(cid, 0) + 1
            self._loose.append(pos)
            return
        keep = None
        if op == OP_SCHEMA:
            sc = self._schema(c)
            keep = (self.schemas.__setitem__, sc.id, sc)
        elif op == OP_CHANNEL:
            ch = self._channel(c)
            keep = (self.channels.__setitem__, ch.id, ch)
        elif op == OP_METADATA:
            keep = (self.metadata.append, (c.string(), c.strmap()))
        elif op == OP_ATTACHMENT:
            keep = (self.attachments.append, self._attachment(c))
            if salvage:
                body, crc = c.p, c.u32()
                if crc and zlib.crc32(b[s:body]) != crc:
                    raise McapError("el adjunto está dañado (CRC)")
        elif salvage and op <= OP_DATA_END:
            c.u16()
            if op != OP_MESSAGE_INDEX or c.u32() != e - s - 6 or (e - s - 6) % 16:
                raise McapError("un registro dañado, o que no va aquí")
            return
        if salvage and c.p != e:                   # de otra herramienta, o con campos nuevos: no es un daño, y no se copia
            if self._disguised(pos, op, s, e):
                raise McapError("un bloque o un mensaje con el opcode dañado")
            self.others += 1
        if keep is not None:
            keep[0](*keep[1:])

    def _disguised(self, pos: int, op: int, s: int, e: int) -> bool:
        """¿Ese registro raro es un bloque (lo siguen sus índices), o un mensaje suelto, con el opcode dañado?"""
        after = self._record_at(e)
        if after is not None and after[0] == OP_MESSAGE_INDEX or self._chunk_end(pos) == e or self._next_chunk(pos + 1, e):
            return True                            # (o trae bloques adentro: el dañado es su largo)
        return bool(self._loose) and op > OP_DATA_END and e - s >= 22 and _U16.unpack_from(self._b, s)[0] in self.channels

    def _is_unfinished(self, pos: int, rec) -> bool:
        """¿Lo que hay desde `pos` es solo un final sin terminar (se cayó el
        grabador, o se fue la luz y quedaron ceros)? False = hay algo dañado."""
        b = self._b
        if b[-len(MAGIC):] == MAGIC or self._next_chunk(pos + 1) is not None:
            return False                           # el grabador sí lo cerró, o después hay bloques buenos
        if rec is not None:                        # cabe entero, y no se puede leer
            return rec[0] == 0 and not any(bytes(b[k:k + (1 << 20)]).strip(b"\0") for k in range(pos, len(b), 1 << 20))
        if len(b) - pos < 9:
            return True
        op, n = _REC.unpack_from(b, pos)
        if op != OP_CHUNK or len(b) - pos < 9 + 28 + 4 + 4 + 8:
            return OP_HEADER <= op <= OP_DATA_END and not self._loose      # sin bloques no se sabe: se avisa
        end = self._chunk_end(pos)                 # dice dos veces cuánto mide: si no coinciden, está dañado
        return end is not None and len(b) < end <= pos + 9 + n

    def _starts_record(self, pos: int) -> bool:
        """¿En `pos` puede empezar un registro, o termina bien el archivo?"""
        rec = self._record_at(pos)
        return pos == len(self._b) or rec is not None and OP_HEADER <= rec[0] <= OP_DATA_END

    def _chunk_end(self, pos: int) -> int | None:
        """Dónde termina el bloque que empieza en `pos`, según el largo de sus datos."""
        c = _Cursor(self._b, pos + 9 + 28)
        try:
            c.string()
            n = c.u64()
        except McapError:
            return None
        return c.p + n

    def _next_chunk(self, pos: int, end: int | None = None) -> int | None:
        """Dónde empieza el siguiente bloque que se puede leer (antes de `end`), buscándolo byte por byte."""
        for m in _CHUNK_HEAD.finditer(self._b, pos, len(self._b) if end is None else end):
            start = m.start()
            rec = self._record_at(start)
            if rec is None or (self._chunk_end(start) or rec[2] + 1) > rec[2]:
                continue
            try:
                for _ in self._chunk_records(self._chunk_info(start, *rec[1:])):
                    pass
                return start
            except MissingPackage:
                raise
            except McapError:
                continue
        return None

    def _chunk_info(self, pos: int, s: int, e: int) -> ChunkInfo:
        c = _Cursor(self._b, s, e)
        t0, t1 = c.u64(), c.u64()
        c.take(12)
        comp = c.string()
        return ChunkInfo(pos, e - pos, t0, t1, set(), comp)

    def _chunk_data(self, info: ChunkInfo) -> memoryview:
        rec = self._record_at(info.start)
        if rec is None or rec[0] != OP_CHUNK:
            raise McapError("el índice apunta a algo que no es un chunk")
        c = _Cursor(self._b, rec[1], rec[2])
        c.u64()
        c.u64()
        size, crc = c.u64(), c.u32()
        comp = c.string()
        data = c.take(c.u64())
        decompress = _need(comp)[1] if comp else None
        # Un hueco de ceros desde medio encabezado parecería un bloque vacío y sano. Que solo sobren bytes está bien: MCAP
        # deja agregarle campos al final de un registro.
        if not data and c.p != c.end:
            raise McapError("el chunk está dañado: sus datos no miden lo que mide el registro")
        if comp:
            if size > 1 << 34:
                raise McapError("el chunk dice medir más de 16 GiB")
            try:
                raw = memoryview(decompress(bytes(data), size))
            except Exception as e:      # el error de zstandard o lz4: el chunk está dañado
                raise McapError(f"el chunk no se pudo descomprimir ({comp}): {e}") from None
        else:
            raw = data
        if len(raw) != size:
            raise McapError("el chunk no mide lo que dice")
        if crc and zlib.crc32(raw) != crc:
            raise McapError("el chunk está dañado (CRC)")
        return raw

    def _chunk_records(self, info: ChunkInfo):
        """(OP_SCHEMA, Schema) | (OP_CHANNEL, Channel) | (OP_MESSAGE, channel_id, seq, log, pub, datos) | (otro opcode,)."""
        raw = self._chunk_data(info)
        pos = 0
        while pos < len(raw):
            if pos + 9 > len(raw):
                raise McapError("registro cortado dentro de un chunk")
            op, n = _REC.unpack_from(raw, pos)
            s, e = pos + 9, pos + 9 + n
            if e > len(raw):
                raise McapError("registro cortado dentro de un chunk")
            if op == OP_MESSAGE:
                if n < 22:
                    raise McapError("mensaje demasiado corto")
                cid, seq, lt, pt = struct.unpack_from("<HIQQ", raw, s)
                yield OP_MESSAGE, cid, seq, lt, pt, raw[s + 22:e]
            elif op == OP_SCHEMA:
                yield OP_SCHEMA, self._schema(_Cursor(raw, s, e))
            elif op == OP_CHANNEL:
                yield OP_CHANNEL, self._channel(_Cursor(raw, s, e))
            else:
                yield (op,)                # de otra herramienta
            pos = e

    # --- los mensajes ---
    @property
    def message_count(self) -> int | None:
        return self.statistics["message_count"] if self.statistics else None

    def topics(self) -> dict[str, Channel]:
        return {c.topic: c for c in self.channels.values()}

    def messages(self, topics=None, start: int | None = None, end: int | None = None):
        """Los mensajes en orden de `log_time` (de los `topics` dados, o todos),
        con start <= log_time < end. `data` es una vista (sin copiar).

        Después de close() da ValueError (también si el recorrido ya iba a medias)."""
        self._check_open()
        if isinstance(topics, str):
            topics = [topics]
        wanted = None if topics is None else {c.id for c in self.channels.values() if c.topic in set(topics)}
        if wanted is not None and not wanted:
            return

        def keep(cid: int, lt: int) -> bool:
            return ((wanted is None or cid in wanted) and (start is None or lt >= start)
                    and (end is None or lt < end))

        def from_chunk(info: ChunkInfo):
            msgs = []
            try:
                for r in self._chunk_records(info):
                    if r[0] == OP_MESSAGE and keep(r[1], r[3]):
                        msgs.append(r)
            except McapError as e:
                raise self._damaged_chunk(info, e) from None
            msgs.sort(key=lambda r: r[3])       # dentro de un chunk, MCAP no exige orden
            for _, cid, seq, lt, pt, data in msgs:
                ch = self.channels.get(cid)
                if ch is not None:
                    yield Message(ch, seq, lt, pt, data)

        chunks = [c for c in self.chunks
                  if (wanted is None or not c.channels or c.channels & wanted)
                  and (start is None or c.message_end_time >= start) and (end is None or c.message_start_time < end)]
        chunks.sort(key=lambda c: c.message_start_time)
        loose = []
        for pos in self._loose:
            rec = self._record_at(pos)
            cid, seq, lt, pt = struct.unpack_from("<HIQQ", self._b, rec[1])
            if keep(cid, lt) and cid in self.channels:
                loose.append(Message(self.channels[cid], seq, lt, pt, self._b[rec[1] + 22:rec[2]]))
        loose.sort(key=lambda m: m.log_time)
        # Los chunks pueden encimarse en el tiempo (otros escritores): se mezclan con un heap.
        heap: list = []
        counter = 0

        def push(it) -> None:
            nonlocal counter
            m = next(it, None)
            if m is not None:
                heapq.heappush(heap, (m.log_time, counter, m, it))
                counter += 1

        m = it = None
        try:
            if loose:
                push(iter(loose))
            i = 0
            while i < len(chunks) or heap:
                while i < len(chunks) and (not heap or chunks[i].message_start_time <= heap[0][0]):
                    push(from_chunk(chunks[i]))
                    i += 1
                if not heap:
                    continue
                _, _, m, it = heapq.heappop(heap)
                if self._closed:
                    self._check_open()
                yield m
                push(it)
        except BaseException as e:
            # Un error a medio recorrido (un chunk dañado, Ctrl+C): el traceback guarda este marco y los de
            # adentro, con mensajes y chunks (vistas del archivo). Se sueltan antes de relanzar (solo los marcos
            # de este lector: un error que el programa metió con throw() conserva los suyos).
            _clear_own_frames(e.__traceback__)
            heap.clear()
            loose.clear()
            m = it = None
            raise


def indexed_messages(r: Reader, topic: str):
    """Los mensajes de un topic poco frecuente, por el índice de cada chunk: no recorre los demás mensajes (en 1 GB de
    mensajes chicos, milisegundos en vez de segundos). Van en el orden del archivo, no revisa el CRC de los chunks sin
    comprimir y `data` es una vista, como en Reader.messages. Sin índice (un archivo cortado), los recorre todos."""
    wanted = {c.id for c in r.channels.values() if c.topic == topic}
    chunks = [c for c in r.chunks if not c.channels or c.channels & wanted]
    if r._loose or not all(c.index for c in chunks):
        yield from r.messages([topic])
        return
    for info in chunks:
        try:
            yield from _indexed_in(r, info, wanted)
        except McapError as e:
            raise r._damaged_chunk(info, e) from None


def _indexed_in(r: Reader, info: ChunkInfo, wanted: set[int]):
    raw = r._chunk_data(info) if info.compression else None      # comprimido: hay que descomprimirlo entero
    if raw is None:
        rec = r._record_at(info.start)
        if rec is None or rec[0] != OP_CHUNK:
            raise McapError("el índice apunta a algo que no es un chunk")
        c = _Cursor(r._b, rec[1] + 28, rec[2])                   # tras las dos horas, el tamaño y el CRC
        c.string()
        raw = c.take(c.u64())
    for cid in sorted(info.channels & wanted):
        rec = r._record_at(info.index[cid])
        if rec is None or rec[0] != OP_MESSAGE_INDEX:
            raise McapError("el índice de un chunk apunta a otra cosa")
        c = _Cursor(r._b, rec[1], rec[2])
        c.u16()
        end = c.p + c.u32()
        while c.p < end:
            c.u64()
            pos = c.u64()
            op, n = _REC.unpack_from(raw, pos) if pos + 9 <= len(raw) else (0, 0)
            if op != OP_MESSAGE or n < 22 or pos + 9 + n > len(raw):
                raise McapError("el índice de un chunk no lleva a un mensaje")
            got, seq, lt, pt = struct.unpack_from("<HIQQ", raw, pos + 9)
            if got != cid:
                raise McapError("el índice de un chunk lleva a otro topic")
            yield Message(r.channels[cid], seq, lt, pt, raw[pos + 31:pos + 9 + n])


def repair(path) -> dict:
    """`agmen info --reparar`: copia todo lo que se puede leer de una grabación a
    otro archivo al lado, con su índice. **Nunca toca la original.**

    vuelta1-reparada.mcap si se leyó todo lo que había; vuelta1-rescatada.mcap si
    algo no se pudo leer (sigue después de lo dañado). No pisa un archivo que ya
    exista (…-2, …). Escribe en uno temporal (…-a-medias) y le pone su nombre
    después de releerlo entero: con un error o un Ctrl+C no queda nada.

    Devuelve {"output": el archivo (None = está sana y con su índice: no hace falta),
    "messages": cuántos mensajes, "whole": si se leyó todo, "unread": bytes sin leer,
    "missing": [(log_time antes, log_time después)] de cada hueco (None = no hay),
    "orphans": mensajes que no se sabe de qué topic son, "expected": cuántos dice el
    índice que había (None = no trae), "others": registros con datos que no se copian,
    porque son de otra herramienta, "loose": si no usa bloques (entonces no se busca
    después de una parte dañada), "start": log_time del primero, "size": cuánto medía}."""
    path = os.fspath(path)
    r = Reader(path, salvage=True)
    made = []
    try:
        orphans = sum(n for cid, n in r.scanned.items() if cid not in r.channels)
        total = sum(r.scanned.values()) - orphans
        expected = r.message_count
        marks = r._marks()
        missing = []
        for a, b in r.gaps:
            i, j = bisect.bisect_left(marks, (a,)), bisect.bisect_left(marks, (b,))
            hole = marks[i - 1][2] if i else None, marks[j][1] if j < len(marks) else None
            if hole not in missing[-1:]:
                missing.append(hole)
        whole = not r.gaps and not orphans and total >= (expected or 0)
        out = {"output": None, "messages": total, "whole": whole, "unread": sum(b - a for a, b in r.gaps), "missing": missing,
               "orphans": orphans, "expected": expected, "others": r.others, "start": min((m[1] for m in marks), default=0),
               "size": len(r._b), "loose": bool(r._loose)}

        def seen(chunks):
            return sorted((c.start, c.length, c.message_start_time, c.message_end_time) for c in chunks)

        if not (whole and r.complete and expected in (None, total) and not r.wrong_times and seen(r.chunks) == seen(r.indexed)):
            if not total:
                raise McapError(f"hay {orphans} mensajes completos, pero lo que dice de qué topic son está en la parte dañada"
                                if orphans else "no encontré ningún bloque de mensajes que se pueda leer (si es de otra herramienta "
                                "y no usa bloques, no busqué después de la parte dañada)" if r.gaps else "no trae ningún mensaje")
            with _create_new(path, "a-medias") as f:
                made.append(f.name)
                with contextlib.suppress(OSError):         # la verá quien ya veía la original; y se puede borrar
                    os.chmod(f.name, stat.S_IMODE(os.stat(path).st_mode) | stat.S_IRUSR | stat.S_IWUSR)
                _rewrite(r, f)
                f.flush()
                os.fsync(f.fileno())
            _check_copy(made[0], total, len(r.metadata), len(r.attachments))
            with _create_new(path, "reparada" if whole else "rescatada") as f:
                made.append(f.name)
            os.replace(*made)
            out["output"] = made[1]
        r.close()
        return out
    except BaseException as e:
        r._close_on_error(e)
        for name in made:
            try:
                os.remove(name)
            except FileNotFoundError:
                pass
            except OSError as why:
                e.add_note(f"{name} quedó a medias (no lo pude borrar: {why.strerror or why}); bórralo, no sirve")
        raise


def _create_new(path: str, word: str):
    """vuelta1.mcap → vuelta1-reparada.mcap (o -2, -3…), recién creado: nunca abre uno que ya existía."""
    base, ext = os.path.splitext(path)
    for k in itertools.count(1):
        with contextlib.suppress(FileExistsError):
            return open(f"{base}-{word}{'' if k == 1 else f'-{k}'}{ext}", "xb")


def _check_copy(path: str, messages: int, metadata: int, attachments: int) -> None:
    """Relee entero lo que se escribió (con el CRC de cada bloque)."""
    with Reader(path) as r:
        got = (sum(1 for _ in r.messages()), len(r.metadata), len(r.attachments))
        if not r.complete or got != (messages, metadata, attachments):
            raise McapError(f"la copia no salió igual ({got[0]} mensajes de {messages}), y la borré. ¿El disco falla?")


def _in_file_order(r: Reader):
    """(bloque o None, Message) en el orden del archivo, no por log_time: si la simulación se reinició, esa hora
    volvió a empezar, y al reescribir se revolverían los dos tramos."""
    for start, info in sorted([(c.start, c) for c in r.chunks] + [(pos, None) for pos in r._loose], key=lambda x: x[0]):
        if info is None:
            rec = r._record_at(start)
            cid, seq, lt, pt = struct.unpack_from("<HIQQ", r._b, rec[1])
            found = [(OP_MESSAGE, cid, seq, lt, pt, r._b[rec[1] + 22:rec[2]])]
        else:
            found = r._chunk_records(info)
        for m in found:
            if m[0] == OP_MESSAGE and m[1] in r.channels:
                yield info, Message(r.channels[m[1]], *m[2:])


def _rewrite(r: Reader, output) -> None:
    w = Writer(output, profile=r.profile, library=r.library or "agmen")
    new_schema: dict[int, int] = {}
    new_channel: dict[int, int] = {}
    for s in r.schemas.values():
        new_schema[s.id] = w.add_schema(s.name, s.encoding, s.data)
    for c in r.channels.values():
        new_channel[c.id] = w.add_channel(c.topic, c.message_encoding, new_schema.get(c.schema_id, 0),
                                          c.metadata)
    chunk = None
    for info, m in _in_file_order(r):
        if info is not chunk:             # los mismos bloques, cada uno con la compresión que traía
            w.flush_chunk()
            chunk, w.compression = info, info.compression if info else ""
            w._compress = _need(w.compression)[0] if w.compression else None
        w.add_message(new_channel[m.channel.id], m.log_time, m.publish_time, m.sequence, m.data)
    for name, values in r.metadata:
        w.add_metadata(name, values)
    for a in r.attachments:
        w.add_attachment(a.name, a.media_type, a.data, a.log_time, a.create_time)
    w.close()
