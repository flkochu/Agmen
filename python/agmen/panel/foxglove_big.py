"""agmen.panel.foxglove_big — los mensajes grandes y el /tf de Agmen, para Foxglove (RFC 0013 §3.5, §3.7 y §3.10).

Funciones puras: ni red, ni hilos, ni reloj.

- `to_json` escribe el JSON por pedazos: el candado global de Python (GIL) se suelta entre uno y otro, y así una nube de
  varios MB no detiene a los demás hilos del panel, entre ellos el que vigila la teleoperación.
- `NamedFrames` decide qué marcos de los que llegan por /tf van al canal /tf de Foxglove.
"""

from __future__ import annotations

import json
import math
from base64 import b64encode
from dataclasses import dataclass, field
from itertools import islice

from .. import schema
from ..run import ConfigError
from . import foxglove_frames as ff

_CHUNK = 4096                              # números (o structs) de una lista por pedazo
_CHUNK_BYTES = 3 << 17                     # múltiplo de 3: cada pedazo de base64 queda completo
NAMED_LIFE_NS = 10_000_000_000             # un marco de /tf vive mientras llega: 10 s sin él y ya no cuenta (§3.7)
OWNER_NS = 3_000_000_000                   # si dos nodos publican el mismo marco, vale el primero; tras 3 s callado, el otro
NOTICES = 5                                # avisos por cada motivo
MAX_TF_BYTES = ff.MAX_TREE_BYTES           # el mismo límite que /frames


# ----------------------------------------------------------------------
# JSON
# ----------------------------------------------------------------------
def to_json(value, no_number: str = "null") -> bytes:
    """Un mensaje decodificado → su JSON, con los bytes en base64 y los tensores como {"shape", "data"}. `no_number`: lo que se
    escribe en las listas de decimales donde hay un NaN o un infinito, que JSON no tiene (los infinitos negativos, con su
    signo si es un número)."""
    out: list[bytes] = []
    _write(value, out, no_number)
    return b"".join(out)


def jsonable(value):
    """schema.jsonable, con los tensores siempre como los anuncia Layout.json_schema: {"shape", "data"}. En lo que da
    Layout.unpack_rows, un arreglo de NumPy es un tensor (un T[] es una lista)."""
    if isinstance(value, dict):
        return {k: jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if schema._is_ndarray(value):
        return {"shape": list(value.shape), "data": schema.jsonable(value.reshape(-1))}
    return schema.jsonable(value)


def _dumps(value) -> str:
    try:
        return json.dumps(value, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    except (TypeError, ValueError):        # trae bytes, tensores, NaN...
        return json.dumps(jsonable(value), separators=(",", ":"), ensure_ascii=False)


def _write(v, out: list[bytes], no_number: str) -> None:
    if isinstance(v, dict):
        sep = b"{"
        for k, x in v.items():
            out.append(sep + json.dumps(k, ensure_ascii=False).encode() + b":")
            _write(x, out, no_number)
            sep = b","
        out.append(b"}" if v else b"{}")
    elif isinstance(v, (bytes, bytearray, memoryview)):
        data = memoryview(v).cast("B")
        out.append(b'"')
        out += (b64encode(data[k:k + _CHUNK_BYTES]) for k in range(0, len(data), _CHUNK_BYTES))
        out.append(b'"')
    elif hasattr(v, "shape") and hasattr(v, "data"):       # un tensor: numpy.ndarray, o agmen.Tensor sin NumPy
        data = v.reshape(-1) if schema._is_ndarray(v) else v.data
        out.append(b'{"shape":' + _dumps(list(v.shape)).encode() + b',"data":')
        _list(data, out, no_number)
        out.append(b"}")
    elif isinstance(v, (list, tuple)):
        _list(v, out, no_number)
    else:
        out.append(_dumps(v).encode())


def _list(v, out: list[bytes], no_number: str) -> None:
    if len(v):
        sep = b"["
        for k in range(0, len(v), _CHUNK):
            part = v[k:k + _CHUNK]
            part = part.tolist() if hasattr(part, "tolist") else list(part)
            if isinstance(part[0], float) and not all(map(math.isfinite, part)):
                text = json.dumps(part, separators=(",", ":")).replace("NaN", "Infinity")
                if no_number == "null":
                    text = text.replace("-Infinity", "null")
                text = text.replace("Infinity", no_number)
            else:
                text = _dumps(part)
            out.append(sep + text[1:-1].encode())
            sep = b","
        out.append(b"]")
    else:
        out.append(b"[]")


# ----------------------------------------------------------------------
# El topic /tf de Agmen
# ----------------------------------------------------------------------
@dataclass
class _Known:
    """Un marco de /tf que se mandó."""
    parent: str
    at: int                                # cuándo llegó por última vez
    source: int                            # de quién es: uno solo a la vez
    before: int | None = None              # de quién era antes
    rival: bool = False                    # otro lo publicó después de su dueño
    turns: list[int] = field(default_factory=list)       # cuándo cambió de padre


class NamedFrames:
    """Los marcos que no se conocen de antemano: llegan por /tf con su nombre (RFC 0013 §3.7). `accept` deja pasar los que
    sirven, ya como foxglove.FrameTransform; lo demás queda fuera y se dice:

    - uno que se llama como un marco de robot.toml: gana robot.toml (un marco, un dueño);
    - uno que ya publica otro nodo: vale el primero, mientras no se calle OWNER_NS;
    - un nombre que no valdría en robot.toml, un NaN o un cuaternión que no mide 1;
    - uno que no cuelga, directo o por otros de /tf, de un marco de robot.toml, o que cuelga de sí mismo;
    - más de LIST_MAX marcos a la vez, como en /frames.

    `say(clave, texto)` es Notices.say: con texto, pasó; con "", ya no pasa."""

    def __init__(self) -> None:
        self.known: dict[str, _Known] = {}
        self.gone: dict[str, int] = {}                   # los que caducaron, y cuándo
        self.held: dict[str, dict] = {}                  # los que esperan a /frames: el último de cada uno
        self.left_out = 0                                # mensajes de los que algo quedó fuera
        self._swept = 0
        self._told: dict[str, set[str]] = {}             # motivo → los marcos de los que ya se dijo

    def names(self) -> set[str]:
        """Los marcos que se conocen por /tf, con los padres de los que cuelgan."""
        return {*self.known, *(k.parent for k in self.known.values())}

    def _tell(self, say, why: str, child: str, text: str) -> None:
        """Los avisos de NOTICES marcos por motivo: un nodo que inventa nombres no se lleva los avisos de los demás."""
        told = self._told.setdefault(why, set())
        if child not in told:
            if len(told) >= NOTICES:
                return
            told.add(child)
            if len(told) == NOTICES:
                text += ". Si hay más marcos así, ya no los digo"
        say(("tf", why, child), text)

    def hold(self, transforms: list[dict], source: int) -> None:
        """Mientras no se sabe si hay /frames: guarda el último de cada marco, con el mismo tope que un mensaje. Después
        van a `accept` juntos, en un solo mensaje; cada uno recuerda de quién es."""
        from ..frames_tree import LIST_MAX

        for x in islice(transforms, LIST_MAX):
            self.held.pop(x["child_frame_id"], None)
            self.held[x["child_frame_id"]] = {**x, "source": source}
        size = 0
        for k, x in enumerate(reversed(self.held.values())):
            size += len(x["child_frame_id"]) + len(x["parent_frame_id"])
            if k >= LIST_MAX or size > MAX_TF_BYTES:
                self.held = dict(list(self.held.items())[-k:]) if k else {}
                self.left_out += 1
                break

    def forget(self) -> None:
        """Nadie mira /tf: lo que se sabía deja de estar al día."""
        self.known, self.gone, self.held = {}, {}, {}

    def expire(self, now_ns: int, say, tree: ff.Tree | None) -> None:
        """Los que ya no llegan. Uno que ahora está en /frames no caducó: se olvida, y `accept` dirá que está en robot.toml si
        /tf lo sigue mandando. Si el reloj regresó (una simulación que empieza otra vez), se olvidan sin decirlo."""
        from ..frames_tree import LIST_MAX

        self._swept = now_ns
        old, self.known = self.known, {}
        for child, k in old.items():
            if tree is not None and child in tree.declared:
                say(("tf", "caducó", child), "")
            elif 0 <= now_ns - k.at < NAMED_LIFE_NS:
                self.known[child] = k
            elif now_ns >= k.at:
                self.gone[child] = now_ns
                self._tell(say, "caducó", child, f"el marco {ff.show(child)} de /tf lleva más de "
                                                 f"{NAMED_LIFE_NS // 10**9} s sin repetirse, y Foxglove lo sigue dibujando "
                                                 f"donde estaba. Repítelo, o decláralo como [[frame]] en robot.toml")
        for child in list(self.gone)[:max(0, len(self.gone) - LIST_MAX)]:
            del self.gone[child]

    def accept(self, transforms: list[dict], tree: ff.Tree | None, now_ns: int, say, source: int = 0,
               t_data: int = 0) -> list[str]:
        """`tree`: el de /frames, o None si nadie lo publica (entonces no se sabe de qué debe colgar cada uno).
        `source`: quién lo publicó; `t_data`: el tiempo del sobre."""
        from ..frames_config import _check_name       # aquí, y no arriba: sin marcos, el panel arranca sin ellos
        from ..frames_math import BadSample
        from ..frames_tree import LIST_MAX

        if now_ns - self._swept >= NAMED_LIFE_NS // 10 or now_ns < self._swept or len(self.known) >= LIST_MAX:
            self.expire(now_ns, say, tree)
        new: dict[str, tuple] = {}         # los de este mensaje que se pueden leer: hijo → (padre, pose, tiempo, de quién)
        bad: set[tuple[str, str]] = set()  # (motivo, marco) de este mensaje

        def tell(why: str, child: str, text: str) -> None:
            bad.add((why, child))
            self._tell(say, why, child, text)

        for x in islice(transforms, LIST_MAX):
            child, parent = x["child_frame_id"], x["parent_frame_id"]
            if tree is not None and child in tree.declared:
                self.known.pop(child, None)
                tell("declarado", child, f"/tf trae el marco {ff.show(child)}, que ya está en robot.toml: vale el de "
                                         f"robot.toml, y el de /tf no se manda a Foxglove (un marco, un dueño). Ponle otro "
                                         f"nombre, o quita su [[frame]]")
                continue
            old, who = self.known.get(child), x.get("source", source)
            if old is not None and old.source != who and now_ns - old.at < OWNER_NS:
                old.rival = True           # si el dueño vuelve a hablar, son dos; si no, es un nodo que se reinició
                continue
            try:
                if old is None:
                    _check_name(child, "")
                if old is None or old.parent != parent:
                    _check_name(parent, "")
                pose = ff.pose_of("Transform", x)
            except ConfigError as e:       # su texto empieza con ": "
                tell("nombre", child, f"/tf trae un marco que no se manda a Foxglove{ff.clip(str(e), 400)}")
                continue
            except BadSample as e:
                tell("números", child, f"/tf: el marco {ff.show(child)} no se manda a Foxglove mientras siga así: "
                                       f"{ff.clip(str(e), 400)}")
                continue
            if x["timestamp"] <= 0 < t_data:
                tell("t-cero", child, f"/tf: el marco {ff.show(child)} trae timestamp = {x['timestamp']}, o sea 1970, y así "
                                      f"lo recibe Foxglove: puede no dibujar lo que cuelga de él. Llénalo con node.now()")
            if child in new and new[child][0] != parent:
                tell("dos padres", child, f"/tf trae el marco {ff.show(child)} con dos padres en el mismo mensaje: vale el "
                                          f"último, {ff.show(parent)}")
            new[child] = (parent, pose, x["timestamp"], who)
        out, hung, full = [], set(), len(transforms) > LIST_MAX
        for child, (parent, pose, t, who) in new.items():
            problem = self._loose(child, new, tree, hung)
            if problem:
                tell("suelto", child, problem)
            elif child not in self.known and len(self.known) >= LIST_MAX:
                full = True
            else:
                self._keep(child, parent, now_ns, who, tell)
                out.append(ff.transform_json(ff.head(parent, child), pose, t))
        say("tf-lleno", f"/tf trae más de {LIST_MAX} marcos a la vez: los que pasan de ahí no se mandan a Foxglove. "
                        f"¿Un nodo inventa un nombre nuevo en cada mensaje?" if full else "")
        for why, told in self._told.items():             # NOTICES por motivo, como mucho
            for child in told:
                if child in new and child in self.known and (why, child) not in bad:
                    say(("tf", why, child), "")
        self.left_out += len(out) < len(transforms)
        return out

    def _keep(self, child: str, parent: str, now_ns: int, source: int, tell) -> None:
        """Lo que se sabe de un marco que sí se manda, y si dos se lo disputan (§3.7: un marco, un dueño)."""
        self.gone.pop(child, None)
        k = self.known.get(child)
        if k is None:
            self.known[child] = _Known(parent, now_ns, source)
            return
        if k.rival and k.source == source or k.source != source and k.before == source:
            tell("dueños", child, f"dos nodos publican el marco {ff.show(child)} en /tf: Foxglove usa el del que llegó "
                                  f"primero, mientras siga publicándolo (un marco, un dueño). Quita uno, o dales nombres "
                                  f"distintos")
        if k.source != source:
            k.source, k.before = source, k.source
        k.rival = False
        if k.parent != parent:
            k.turns = [t for t in k.turns if now_ns - t < NAMED_LIFE_NS][-2:] + [now_ns]
            if len(k.turns) == 3:          # de uno a otro y de regreso, y otra vez: no es algo que el robot tomó y soltó
                tell("padre", child, f"el marco {ff.show(child)} cambia de padre a cada rato en /tf, entre "
                                     f"{ff.show(k.parent)} y {ff.show(parent)}: en Foxglove va a saltar. Un marco cuelga de "
                                     f"uno solo; publícalo siempre desde el mismo")
        k.parent, k.at = parent, now_ns

    def _loose(self, child: str, new: dict[str, tuple], tree: ff.Tree | None, hung: set[str]) -> str:
        """Por qué `child` no se puede poner en el árbol, o "" si cuelga bien, contando lo que trae este mensaje.
        `hung`: los que ya se sabe que cuelgan bien."""
        path, name = {child}, new[child][0]
        while name not in hung and not (tree is not None and name in tree.names):
            if name in path:
                return (f"/tf: el marco {ff.show(child)} cuelga de {ff.show(new[child][0])}, y de ahí se vuelve a "
                        f"{ff.show(name)}: un ciclo, sin raíz. No se manda a Foxglove")
            if name in new or name in self.known:
                path.add(name)
                name = new[name][0] if name in new else self.known[name].parent
                continue
            if tree is None:
                break                      # sin /frames, cualquiera puede ser raíz
            why = (f"lleva más de {NAMED_LIFE_NS // 10**9} s sin repetirse en /tf. Repítelo, o decláralo como [[frame]]"
                   if name in self.gone else "no está en /frames ni en /tf")
            return (f"/tf: el marco {ff.show(child)} no se manda a Foxglove mientras no cuelgue de uno de robot.toml: "
                    f"llega hasta {ff.show(name)}, que {why}")
        hung |= path
        return ""
