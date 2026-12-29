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
from itertools import islice

from .. import schema
from ..run import ConfigError
from . import foxglove_frames as ff

_CHUNK = 4096                              # números (o structs) de una lista por pedazo
_CHUNK_BYTES = 3 << 17                     # múltiplo de 3: cada pedazo de base64 queda completo
NAMED_LIFE_NS = 10_000_000_000             # un marco de /tf vive mientras llega: 10 s sin él y ya no cuenta (§3.7)
NOTICES = 5                                # avisos por cada motivo
MAX_TF_BYTES = ff.MAX_TREE_BYTES           # el mismo límite que /frames


# ----------------------------------------------------------------------
# JSON
# ----------------------------------------------------------------------
def to_json(value, no_number: str = "null") -> bytes:
    """Un mensaje decodificado → su JSON, con los bytes en base64 y los tensores como {"shape", "data"}. `no_number`: lo que se escribe en las listas de
    decimales donde hay un NaN o un infinito, que JSON no tiene (los infinitos negativos, con su signo si es un número)."""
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
class NamedFrames:
    """Los marcos que no se conocen de antemano: llegan por /tf con su nombre (RFC 0013 §3.7). `accept` deja pasar los que
    sirven, ya como foxglove.FrameTransform; lo demás queda fuera y se dice una vez:

    - uno que se llama como un marco de robot.toml: gana robot.toml (un marco, un dueño);
    - un nombre que no valdría en robot.toml, un NaN o un cuaternión que no mide 1;
    - uno que no cuelga, directo o por otros de /tf, de un marco de robot.toml, o que cuelga de sí mismo;
    - más de LIST_MAX marcos a la vez, como en /frames."""

    def __init__(self) -> None:
        self.known: dict[str, tuple[str, int]] = {}      # los que se mandaron: hijo → (padre, cuándo llegó)
        self._swept = 0
        self._told: dict[str, set[str]] = {}             # motivo → los marcos de los que ya se dijo

    def _tell(self, say, why: str, child: str, text: str) -> None:
        """Un aviso por marco, y NOTICES por motivo: un nodo que inventa nombres no se lleva los avisos de los demás."""
        told = self._told.setdefault(why, set())
        if child in told or len(told) >= NOTICES:
            return
        told.add(child)
        say(("tf", why, child), text + (". Si hay más marcos así, ya no los digo" if len(told) == NOTICES else ""))

    def accept(self, transforms: list[dict], tree: ff.Tree | None, now_ns: int, say) -> list[str]:
        """`tree`: el de /frames, o None si nadie lo publica (entonces no se sabe de qué debe colgar cada uno).
        `say(clave, texto)` avisa una vez."""
        from ..frames_config import _check_name       # aquí, y no arriba: sin marcos, el panel arranca sin ellos
        from ..frames_math import BadSample
        from ..frames_tree import LIST_MAX

        if now_ns - self._swept >= NAMED_LIFE_NS // 10 or now_ns < self._swept or len(self.known) >= LIST_MAX:
            self._swept = now_ns
            self.known = {c: v for c, v in self.known.items() if 0 <= now_ns - v[1] < NAMED_LIFE_NS}
        new: dict[str, tuple] = {}         # los de este mensaje que se pueden leer: hijo → (padre, pose, tiempo)
        for x in islice(transforms, LIST_MAX):
            child, parent = x["child_frame_id"], x["parent_frame_id"]
            if tree is not None and child in tree.declared:
                self._tell(say, "declarado", child, f"/tf trae el marco {ff.show(child)}, que ya está en robot.toml: vale "
                                                    f"el de robot.toml, y el de /tf no se manda a Foxglove (un marco, un "
                                                    f"dueño). Ponle otro nombre, o quita su [[frame]]")
                continue
            old = self.known.get(child)
            try:
                if old is None:
                    _check_name(child, "")
                if old is None or old[0] != parent:
                    _check_name(parent, "")
                pose = ff.pose_of("Transform", x)
            except ConfigError as e:       # su texto empieza con ": "
                self._tell(say, "nombre", child, f"/tf trae un marco que no se manda a Foxglove{ff.clip(str(e), 400)}")
                continue
            except BadSample as e:
                self._tell(say, "números", child, f"/tf: el marco {ff.show(child)} no se manda a Foxglove mientras siga "
                                                  f"así: {ff.clip(str(e), 400)}")
                continue
            if child in new and new[child][0] != parent:
                self._tell(say, "dos padres", child, f"/tf trae el marco {ff.show(child)} con dos padres en el mismo "
                                                     f"mensaje: vale el último, {ff.show(parent)}")
            new[child] = (parent, pose, x["timestamp"])
        out, hung, full = [], set(), len(transforms) > LIST_MAX
        for child, (parent, pose, t) in new.items():
            problem = self._loose(child, new, tree, hung)
            if problem:
                self._tell(say, "suelto", child, problem)
            elif child not in self.known and len(self.known) >= LIST_MAX:
                full = True
            else:
                self.known[child] = (parent, now_ns)
                out.append(ff.transform_json(ff.head(parent, child), pose, t))
        if full:
            say("tf-lleno", f"/tf trae más de {LIST_MAX} marcos a la vez: los que pasan de ahí no se mandan a Foxglove. "
                            f"¿Un nodo inventa un nombre nuevo en cada mensaje?")
        return out

    def _loose(self, child: str, new: dict[str, tuple], tree: ff.Tree | None, hung: set[str]) -> str:
        """Por qué `child` no se puede poner en el árbol, o "" si cuelga bien, contando lo que trae este mensaje.
        `hung`: los que ya se sabe que cuelgan bien."""
        path, name = {child}, new[child][0]
        while name not in hung and not (tree is not None and name in tree.names):
            if name in path:
                return (f"/tf: el marco {ff.show(child)} cuelga de {ff.show(new[child][0])}, y de ahí se vuelve a "
                        f"{ff.show(name)}: un ciclo, sin raíz. No se manda a Foxglove")
            link = new.get(name) or self.known.get(name)
            if link is None:
                if tree is None:
                    break                  # sin /frames, cualquiera puede ser raíz
                return (f"/tf: el marco {ff.show(child)} no se manda a Foxglove mientras no cuelgue de uno de robot.toml: "
                        f"llega hasta {ff.show(name)}, que no está en /frames ni en /tf")
            path.add(name)
            name = link[0]
        hung |= path
        return ""
