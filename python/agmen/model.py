"""agmen.model — los marcos que ya están escritos en el modelo del robot (RFC 0013 §3.6, D18).

    from agmen.model import load_model

    modelo = load_model("robot.urdf")            # o el XML de MuJoCo (MJCF)
    for m in modelo.frames:                      # el padre siempre va antes que el hijo
        print(m.name, m.parent, m.kind, m.translation, m.rotation)
    modelo.check(replaced={"dedo_der"})          # ModelError si a un marco le falta un [[frame]] explícito

Solo lee la cinemática: dónde está cada pieza, dónde está cada articulación, su
eje y su tipo. Las mallas, los colores y las masas no importan, y no hace falta
tenerlas (salvo con align o alignfree en MuJoCo, que mueven el marco de un cuerpo
libre a su centro de masa). Es una función pura: no publica nada ni cambia nada.

Dónde está un marco, visto desde su padre (lo mismo que dice §3.6):

    primero la parte fija:   translation y rotation
    después, si kind es "joint", con q = la posición de su articulación:
        "revolute"    un giro de q radianes sobre axis
        "prismatic"   un desplazamiento de q metros sobre axis

Las clases de marco (kind):

    "fixed"         no se mueve (la raíz también, con parent = "")
    "joint"         lo mueve UNA articulación: joint, joint_type y axis
    "free"          se mueve libre (freejoint o mocap en MuJoCo, floating en URDF): quien
                    llama tiene que decir qué topic lo mueve. translation y rotation son
                    solo dónde empieza según el modelo
    "unsupported"   no cabe en "una parte fija y un eje". problem dice por qué y qué hacer, y
                    translation y rotation valen NaN para que nadie los use sin querer. rest es
                    dónde está con sus articulaciones en cero, si el modelo lo dice; y tables,
                    los [[frame]] exactos para declararlo, si se pueden escribir

Un marco "unsupported" no impide leer los demás: si robot.toml lo declara con un
[[frame]] explícito, ese lo reemplaza y todo sirve. `agmen run` lo hace así con
[robot] model (agmen.frames_config); quien lea un modelo por su cuenta puede
comprobarlo con Model.check(replaced=los nombres que ya tiene).

Reglas de los nombres (nada se descarta callado: lo que no salió tal cual está en Model.notes):

  - En MuJoCo cada cuerpo es un marco ("world" incluido: es la raíz), cada <site> es un
    marco fijo a su cuerpo, y cada cámara da dos: <nombre>, con x al frente, y a la izquierda
    y z hacia arriba, como los de robot.toml; y <nombre>_optical, el de la imagen (z al
    frente, x a la derecha, y hacia abajo), girado como optical = true. En MuJoCo una cámara
    mira hacia −z, con y hacia arriba: <nombre>_optical = cam_xmat · diag(1, −1, −1), y
    <nombre> no lleva los ejes de cam_xmat (§5.2).
    Los sensores apuntan a un site o a un cuerpo que ya es un marco: no dan otro.
  - En URDF cada <link> es un marco; el de la articulación es el de su link hijo.
  - Sin nombre: una cámara o un site no da marco. Un cuerpo que no se mueve tampoco: lo que
    cuelga de él se cuelga del siguiente cuerpo con nombre, con la cuenta ya hecha. Lo que
    cuelga de un cuerpo sin nombre que SÍ se mueve sale "unsupported".
  - El mismo nombre en dos clases (MuJoCo lo permite): se lo queda el cuerpo; después, la
    cámara; después, su _optical; al final, el site. Al que ya no le toca se le agrega su
    clase: <nombre>_camera o <nombre>_site.
  - Es un ModelError un nombre que robot.toml tampoco acepta: con '/' (está reservado), en blanco, con
    un espacio al principio o al final, o con un carácter que no se ve.

La rotación sale con el signo fijo (q y −q son el mismo giro): w > 0; si w es 0, el primero de x, y, z
que no sea 0 es positivo. Así, un giro de media vuelta sale igual aunque el último bit cambie entre dos
computadoras.

Un URDF se lee con la biblioteca estándar. Un MJCF pide el paquete mujoco
(pip install "agmen[sim]"), que se importa solo al leer uno.
"""

from __future__ import annotations

import contextlib
import difflib
import functools
import json
import math
import os
import re
import stat
import warnings
from dataclasses import dataclass, field
from xml.parsers import expat

from . import frames_config
from ._shell import shell_command
from .frames_config import Move
from .run import ConfigError

FIXED, JOINT, FREE, UNSUPPORTED = "fixed", "joint", "free", "unsupported"
REVOLUTE, PRISMATIC = "revolute", "prismatic"

_CERO = (0.0, 0.0, 0.0)
_SIN_GIRO = (0.0, 0.0, 0.0, 1.0)              # x, y, z, w
_OPTICO = frames_config.OPTICAL                # de "x al frente, z arriba" a "z al frente, y abajo": optical = true
_CAMARA = (-0.5, 0.5, 0.5, 0.5)               # de "mira a −z, y arriba" (MuJoCo) a "x al frente, z arriba"
_FUERA_DEL_EJE = 1e-10                        # m: más cerca que esto, el pos de una articulación está sobre su eje
_ES_CERO = 1e-9                               # un número de un cuaternión más chico que esto no decide su signo
_MAX_BYTES = 32 << 20                         # un modelo de verdad mide KB; las mallas van en otros archivos


class ModelError(ValueError):
    """Un modelo que no se puede usar: dónde (file y line; 0 = no se sabe), qué pasó y qué hacer."""

    def __init__(self, file, line: int, what: str, fix: str):
        self.file, self.line, self.what, self.fix = str(file), line, what, fix
        super().__init__(f"{_donde(self.file, line)}: {what}. {fix}")


@dataclass(frozen=True)
class Frame:
    """Un marco del modelo. Cómo se compone y qué quiere decir cada kind: arriba, en la descripción del módulo."""

    name: str
    parent: str                                       # "" en la raíz
    kind: str                                         # "fixed", "joint", "free" o "unsupported"
    translation: tuple[float, float, float]           # la parte fija, vista desde el padre (m)
    rotation: tuple[float, float, float, float]       # x, y, z, w; mide 1
    joint: str = ""                                   # "joint": la articulación que lo mueve, una de Model.joints
    joint_type: str = ""                              # "joint": "revolute" o "prismatic"
    axis: tuple[float, float, float] | None = None    # "joint": mide 1; después de la parte fija
    problem: str = ""                                 # "unsupported": por qué, y qué hacer
    file: str = ""                                    # de dónde salió...
    line: int = 0                                     # ...y en qué línea (0 = no se sabe)
    # "unsupported", o un <mimic>: (translation, rotation) con sus propias articulaciones en cero (None = no se sabe)
    rest: tuple | None = None
    # "unsupported" y "free": cómo llega del padre a él, en orden: poses (translation, rotation) y lo que lo mueve (Move)
    steps: tuple = ()
    tables: str = ""                                  # "unsupported": los [[frame]] exactos ("" si no se pueden escribir)

    @property
    def where(self) -> str:
        """De dónde salió, para un error: "robot.urdf:12"."""
        return _donde(self.file, self.line)


@dataclass(frozen=True)
class Joint:
    """Una articulación como la dice el modelo (de una con <mimic>, lo suyo y no lo de su líder)."""

    name: str
    joint_type: str                                   # "revolute" o "prismatic" (en other_joints, otra)
    axis: tuple[float, float, float] | None           # mide 1; en los ejes del marco, en cero (None en other_joints)
    frame: str                                        # el marco que mueve ("" si su cuerpo no tiene nombre)
    file: str = ""
    line: int = 0


@dataclass(frozen=True)
class Model:
    path: str
    format: str                    # "urdf" o "mjcf"
    frames: tuple[Frame, ...]      # el padre siempre antes que el hijo
    joints: tuple[str, ...]        # las articulaciones de un solo número (las que caben en [[joints]]), en su orden
    notes: tuple[str, ...] = ()    # lo que no salió tal cual está escrito: hay que decírselo al usuario
    joint_info: tuple[Joint, ...] = ()    # las de joints, con su tipo y su eje
    other_joints: tuple[Joint, ...] = ()  # las que se mueven sobre más de un eje: joint_type "ball", "free" o "planar"
    mimics: dict = field(default_factory=dict)      # <mimic>: articulación → (a cuál imita, multiplier, offset)

    def check(self, replaced=()) -> None:
        """ModelError si algún marco "unsupported" no está en `replaced` (los nombres que robot.toml ya declara)."""
        bad = [f for f in self.frames if f.kind == UNSUPPORTED and f.name not in replaced]
        if bad:
            def text(f: Frame) -> str:
                if not f.tables:
                    return f.problem
                return f"{f.problem}. Los [[frame]], con sus articulaciones en [[joints]]:\n\n{f.tables}"

            rest = "".join(f"\n  {f.where}: marco {_q(f.name)}: {text(f)}" for f in bad[1:9])
            more = f"\n  ... y {len(bad) - 9} más" if len(bad) > 9 else ""
            raise ModelError(bad[0].file, bad[0].line, f"el marco {_q(bad[0].name)} no se puede sacar del modelo",
                             text(bad[0])[0].upper() + text(bad[0])[1:] + (f"\nTampoco:{rest}{more}" if rest else ""))


def load_model(path) -> Model:
    """Lee la cinemática de un URDF o de un MJCF; cuál es, lo dice su primer elemento y no la extensión."""
    frames_config.new_reading()
    data = _read(path)
    if str(path).lower().endswith(".xacro"):
        raise _es_xacro(path, 0)
    root = _root_tag(data)
    if root in ("robot", "mujoco"):
        model = _load_urdf(str(path), data) if root == "robot" else _load_mjcf(str(path), data)
        for f in model.frames:                          # números enormes que se desbordan al juntarlos
            if f.kind != UNSUPPORTED:
                _check_finite(f.translation + f.rotation + (f.axis or ()), f.file, f.line, f"el marco {_q(f.name)}")
        return model
    if root == "mujocoinclude":
        raise ModelError(path, 0, "es un pedazo de modelo (<mujocoinclude>), no un modelo completo",
                         "Da el XML principal, el que lo incluye con <include file=...>")
    raise ModelError(path, 0, f"no es un URDF ni un MJCF: empieza con <{_clean(root)}>" if root else
                     "no es un XML: no tiene ningún elemento",
                     "El primer elemento debe ser <robot> (URDF) o <mujoco> (MJCF)")


def _read(path) -> bytes:
    """El archivo completo. Solo archivos normales y con un tope: una tubería se queda esperando, y /dev/zero no acaba."""
    try:
        if not stat.S_ISREG(os.stat(path).st_mode):
            raise ModelError(path, 0, "no es un archivo normal" + (" (es una carpeta)" if os.path.isdir(path) else ""),
                             "Da la ruta del .urdf o del .xml")
        with open(path, "rb") as f:
            data = f.read(_MAX_BYTES + 1)
    except FileNotFoundError:
        raise ModelError(path, 0, "el archivo del modelo no existe", "Revisa la ruta") from None
    except ModelError:
        raise
    except (OSError, ValueError) as e:                  # ValueError: una ruta con un carácter nulo
        raise ModelError(path, 0, f"no se puede leer el modelo ({getattr(e, 'strerror', None) or e})",
                         "Revisa la ruta y sus permisos") from None
    if len(data) > _MAX_BYTES:
        raise ModelError(path, 0, f"mide más de {_MAX_BYTES >> 20} MB, el máximo para un modelo",
                         "Revisa que sea el modelo; las mallas van en archivos aparte (<mesh file=...>)")
    return data


# ---------------------------------------------------------------------------
# Textos

def _donde(file: str, line: int) -> str:
    file = "".join(c if c.isprintable() else "?" for c in frames_config.short_path(file))
    return f"{file}:{line}" if line else file


def _clean(text: str) -> str:
    text = "".join(c if c.isprintable() else "?" for c in text[:80])
    return text + ("…" if len(text) == 80 else "")


def _q(name: str) -> str:
    return f"'{_clean(name)}'"


def _nums(values) -> str:
    return "[" + ", ".join(f"{v:.12g}" for v in values) + "]"


def _suggest(name: str, valid) -> str:
    close = difflib.get_close_matches(name, list(valid), n=1)
    return f"¿Quisiste decir {_q(close[0])}?" if close else "Revisa el nombre"


def _write_frame(name: str, parent: str) -> str:
    return (f"Escribe en robot.toml un [[frame]] con name = \"{_clean(name)}\", parent = \"{_clean(parent)}\" y lo que lo "
            f"mueve: topic, o joint, joint_type y axis (o, si no se mueve, xyz, rpy_deg y override = true)")


def _frame_table(name: str, parent: str, fixed, joint=None, whole: bool = True) -> str:
    """Un [[frame]] listo para copiar a robot.toml. `joint`: (nombre, tipo, eje); sin él, uno fijo, con override. `whole`:
    escribe también lo que sea cero, porque en un marco del modelo lo que falta se toma de él, o es un error (§5.2)."""
    rows = [f"name = {json.dumps(name, ensure_ascii=False)}", f"parent = {json.dumps(parent, ensure_ascii=False)}"]
    if any(fixed[0]) or whole:
        rows.append(f"xyz = {_nums(fixed[0])}")
    if fixed[1] != _SIN_GIRO or whole:
        rows.append(f"quat = {_nums(fixed[1])}")
    if joint:
        rows += [f"joint = {json.dumps(joint[0], ensure_ascii=False)}", f"joint_type = \"{joint[1]}\"",
                 f"axis = {_nums(joint[2])}"]
    else:
        rows.append("override = true")
    return "\n".join(f"  {row}" for row in ("[[frame]]", *rows))


def _es_xacro(path, line: int) -> ModelError:
    file = frames_config.short_path(str(path))
    urdf = os.path.join(os.path.dirname(file), (os.path.basename(file).split(".")[0] or "robot") + ".urdf")
    return ModelError(path, line, "es un xacro, y hay que convertirlo antes a URDF",
                      f"Conviértelo con: {shell_command('xacro', file, '-o', urdf)}   (viene con ROS; "
                      f"sin ROS: pip install xacro). "
                      f"Luego da ese .urdf como modelo")


def _check_name(name: str, file: str, line: int, what: str) -> None:
    """La misma regla que el name de un [[frame]] en robot.toml."""
    try:
        frames_config._check_name(name, what)
    except ConfigError as e:
        problem, _, fix = str(e).partition(". ")
        raise ModelError(file, line, problem, fix) from None


def _check_finite(values, file: str, line: int, what: str) -> None:
    if not all(map(math.isfinite, values)):
        raise ModelError(file, line, f"{what} tiene un número que no es finito (nan, inf o uno demasiado grande)",
                         "Revisa sus números en el modelo: posición, giro, eje y ref u offset")


def _rest(steps):
    """Dónde queda con todo lo que lo mueve en cero (con ref en MuJoCo, no es donde dice su pos)."""
    out = (_CERO, _SIN_GIRO)
    for step in steps:
        out = out if isinstance(step, Move) else _compose(out, step)
    return out


def _unsupported(name: str, parent: str, problem: str, file: str, line: int, steps, known: bool = True,
                 tables: str = "") -> Frame:
    """`known`: el modelo dice dónde está desde su padre, si no se mueve nada de lo suyo."""
    rest = _rest(steps) if known else None
    if rest is not None and not all(map(math.isfinite, (*rest[0], *rest[1]))):
        rest = None
    return Frame(name, parent, UNSUPPORTED, (math.nan,) * 3, (math.nan,) * 4, problem=problem, file=file, line=line,
                 rest=rest, steps=tuple(steps), tables=tables)


# ---------------------------------------------------------------------------
# Las cuentas (cuaterniones x, y, z, w)

def _mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotate(q, v):
    x, y, z, _ = _mul(_mul(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def _turn(axis, angle: float):
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


def _unit(q):
    """El cuaternión con longitud 1 y sin ceros negativos. El signo (q y −q son el mismo giro) lo decide w o, si es 0, el
    primero de x, y, z que no lo sea. Con un margen: en media vuelta, w sale 6e-17 o −6e-17 según la computadora."""
    n = math.hypot(*q)
    n = -n if next((c for c in (q[3], *q[:3]) if abs(c) > _ES_CERO), 1) < 0 else n
    return tuple(c / n + 0.0 for c in q)


def _compose(a, b):
    """La transformación a y después b: (translation, rotation)."""
    t = _rotate(a[1], b[0])
    return tuple(p + d + 0.0 for p, d in zip(a[0], t)), _unit(_mul(a[1], b[1]))


def _shift(joint_type: str, axis, q: float):
    """Lo que mueve una articulación cuando su posición es q."""
    if joint_type == REVOLUTE:
        return _CERO, _turn(axis, q)
    return tuple(a * q for a in axis), _SIN_GIRO


# ---------------------------------------------------------------------------
# El XML

_PROLOG_RE = re.compile(r"\s*(?:<\?.*?\?>|<!--.*?-->|<!DOCTYPE[^>\[]*(?:\[.*?\]\s*)?>)", re.S)
_TAG_RE = re.compile(r"\s*<([^\s/>!?]+)")


def _root_tag(data: bytes) -> str:
    """El nombre del primer elemento ("" si no hay). A mano: MuJoCo acepta archivos que expat no (ej. "--" en un
    comentario), así que un error de XML aquí no quiere decir que el modelo esté mal."""
    text = data.decode("utf-16" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig", errors="replace")
    pos = 0
    while m := _PROLOG_RE.match(text, pos):
        pos = m.end()
    m = _TAG_RE.match(text, pos)
    return m[1] if m else ""


class _Node:
    __slots__ = ("tag", "attrs", "line", "children")

    def __init__(self, tag: str, attrs: dict, line: int):
        self.tag, self.attrs, self.line, self.children = tag, attrs, line, []

    def all(self, tag: str) -> list:
        return [c for c in self.children if c.tag == tag]


def _parse_xml(file: str, data: bytes, on_start=None) -> _Node:
    """El árbol del XML, cada elemento con su línea. No acepta entidades propias (una "bomba" ocupa toda la memoria)."""
    top = _Node("", {}, 0)
    stack = [top]
    p = expat.ParserCreate()

    def doctype(name, system_id, public_id, internal):
        if system_id or public_id or internal:
            raise ModelError(file, p.CurrentLineNumber, "el <!DOCTYPE ...> declara entidades o carga otro archivo, y "
                             "eso no se acepta en un modelo", "Borra esa declaración y escribe los valores directamente")

    def start(tag, attrs):
        node = _Node(tag, attrs, p.CurrentLineNumber)
        if on_start:
            on_start(node)
        stack[-1].children.append(node)
        stack.append(node)

    p.StartDoctypeDeclHandler = doctype
    p.StartElementHandler = start
    p.EndElementHandler = lambda tag: stack.pop()
    try:
        p.Parse(data, True)
    except expat.ExpatError as e:
        raise ModelError(file, e.lineno, f"el XML está mal escrito ({expat.ErrorString(e.code)})",
                         "Corrige esa línea (o la anterior: suele faltar cerrar un elemento o unas comillas)") from None
    except (LookupError, ValueError) as e:
        if isinstance(e, ModelError):
            raise
        raise ModelError(file, 1, f"no se puede leer el texto del XML ({e})", "Guárdalo en UTF-8") from None
    return top.children[0]


# ---------------------------------------------------------------------------
# URDF

_URDF_1DOF = {"revolute": REVOLUTE, "continuous": REVOLUTE, "prismatic": PRISMATIC}
_URDF_NO_CABE = ("planar", "ball", "spherical")
_URDF_TYPES = (*_URDF_1DOF, "fixed", "floating", "planar")
_URDF_MAS_EJES = {"planar": "planar", "ball": "ball", "spherical": "ball", "floating": "free"}


def _load_urdf(path: str, data: bytes) -> Model:
    def reject_xacro(node):
        if node.tag.startswith("xacro:") or any("${" in v or "$(" in v for v in node.attrs.values()):
            raise _es_xacro(path, node.line)

    robot = _parse_xml(path, data, reject_xacro)

    def err(node, what: str, fix: str) -> ModelError:
        return ModelError(path, node.line, what, fix)

    def attr(node, key: str, what: str) -> str:
        value = node.attrs.get(key, "")
        if not value:
            raise err(node, f"{what} no tiene {key}", f"Agrégale {key}=\"...\"")
        return value

    def child(node, tag: str, what: str):
        found = node.all(tag)
        if len(found) > 1:
            raise err(found[1], f"{what} tiene dos <{tag}>", "Deja solo uno")
        return found[0] if found else None

    def by_name(tag: str, what: str) -> dict:
        out = {}
        for node in robot.all(tag):
            name = attr(node, "name", f"un <{tag}>")
            if name in out:
                raise err(node, f"{what} {_q(name)} está dos veces (la otra, en la línea {out[name].line})",
                          "Cámbiale el nombre a una")
            out[name] = node
        return out

    links, joints = by_name("link", "la pieza (<link>)"), by_name("joint", "la articulación")
    if not links:
        raise err(robot, "el URDF no tiene ningún <link>", "Agrega al menos uno")
    for name, node in links.items():
        _check_name(name, path, node.line, "la pieza (<link>)")

    moved_by: dict[str, str] = {}                       # link hijo → su articulación
    children: dict[str, list[str]] = {n: [] for n in links}
    for name, node in joints.items():
        what = f"la articulación {_q(name)}"
        ends = []
        for tag in ("parent", "child"):
            end = child(node, tag, what)
            if end is None:
                raise err(node, f"{what} no tiene <{tag} link=\"...\"/>", "Agrégalo")
            link = attr(end, "link", f"el <{tag}> de {what}")
            if link not in links:
                raise err(end, f"{what} dice {tag} = {_q(link)}, que no es ningún <link>", _suggest(link, links))
            ends.append(link)
        if ends[1] in moved_by:
            other = moved_by[ends[1]]
            raise err(node, f"la pieza {_q(ends[1])} cuelga de dos articulaciones: {_q(other)} (línea "
                      f"{joints[other].line}) y {_q(name)}", "Una pieza tiene un solo padre: quita una")
        moved_by[ends[1]] = name
        children[ends[0]].append(ends[1])

    roots = [n for n in links if n not in moved_by]
    if len(roots) > 1:
        raise err(links[roots[1]], f"hay {len(roots)} piezas que no cuelgan de ninguna: "
                  f"{', '.join(map(_q, roots[:6]))}{'…' if len(roots) > 6 else ''}",
                  "Un URDF tiene una sola raíz: une las demás con un <joint> (type=\"fixed\" si no se mueven)")
    order, stack = [], roots[:]
    while stack:
        order.append(stack.pop())
        stack.extend(reversed(children[order[-1]]))
    if len(order) < len(links):
        lost = [n for n in links if n not in set(order)]
        raise err(joints[moved_by[lost[0]]], f"las piezas {', '.join(map(_q, lost[:6]))}{'…' if len(lost) > 6 else ''} "
                  f"forman un ciclo (o cuelgan de uno)", "Un URDF es un árbol: quita la articulación que lo cierra")

    parent_of = {c: p for p, cs in children.items() for c in cs}
    frames, info, mimics = [], {}, {}
    for link in order:
        if link not in moved_by:
            frames.append(Frame(link, "", FIXED, _CERO, _SIN_GIRO, file=path, line=links[link].line))
            continue
        frames.append(_urdf_frame(path, link, parent_of[link], moved_by[link], joints, info, mimics, err, child, attr))
    notes = []
    if sensors := robot.all("sensor"):
        notes.append(f"{_donde(path, sensors[0].line)}: los <sensor> de un URDF no dan marcos ({len(sensors)} aquí): "
                     f"si necesitas el marco de uno, ponlo como un <link> con un <joint type=\"fixed\">")
    names = tuple(moved_by[n] for n in order if n in moved_by and joints[moved_by[n]].attrs.get("type") in _URDF_1DOF)
    others = tuple(Joint(moved_by[n], _URDF_MAS_EJES[kind], None, n, path, joints[moved_by[n]].line)
                   for n in order if n in moved_by and (kind := joints[moved_by[n]].attrs.get("type")) in _URDF_MAS_EJES)
    return Model(path, "urdf", tuple(frames), names, tuple(notes), tuple(info[n] for n in names), others, mimics)


def _urdf_frame(path: str, link: str, parent: str, name: str, joints: dict, info: dict, mimics: dict, err, child,
                attr) -> Frame:
    """El marco de un <link>: el de la articulación que lo une a su padre. Si es de un solo número, la apunta en `info`; y a
    cuál imita, en `mimics`."""
    node = joints[name]
    what = f"la articulación {_q(name)}"
    kind = attr(node, "type", what)
    if kind not in _URDF_TYPES and kind not in _URDF_NO_CABE:
        raise err(node, f"{what} dice type = {_q(kind)}, que no existe",
                  f"{_suggest(kind, _URDF_TYPES)} Los tipos son: {', '.join(_URDF_TYPES)}")

    def numbers(n, key: str, count: int):
        parts = n.attrs[key].split()
        try:
            if any(set(p) - set("0123456789+-.eE") for p in parts):
                raise ValueError
            values = tuple(float(p) for p in parts)
        except ValueError:
            values = ()
        if len(values) != count or not all(map(math.isfinite, values)):
            raise err(n, f"{what}: {key} = {_q(n.attrs[key])} no son {count} números" if count > 1 else
                      f"{what}: {key} = {_q(n.attrs[key])} no es un número",
                      "Escríbelos separados por espacios, ej. \"0 0 0.1\"" if count > 1 else "Ej. \"1.0\"")
        return values

    fixed = (_CERO, _SIN_GIRO)
    if (origin := child(node, "origin", what)) is not None:
        extra = [k for k in origin.attrs if k not in ("xyz", "rpy", "quat_xyzw")]
        if extra:                                       # ignorarlo dejaría el marco mal puesto sin decirlo
            raise err(origin, f"el <origin> de {what} trae {_q(extra[0])}, que no es de URDF",
                      "Usa xyz (metros) y rpy (radianes)")
        if "rpy" in origin.attrs and "quat_xyzw" in origin.attrs:
            raise err(origin, f"el <origin> de {what} trae rpy y quat_xyzw", "Deja solo uno de los dos")
        xyz = numbers(origin, "xyz", 3) if "xyz" in origin.attrs else _CERO
        q = _SIN_GIRO
        if "rpy" in origin.attrs:                       # sobre los ejes fijos del padre: primero x, luego y, luego z
            r, p, y = numbers(origin, "rpy", 3)
            q = _mul(_turn((0, 0, 1), y), _mul(_turn((0, 1, 0), p), _turn((1, 0, 0), r)))
        elif "quat_xyzw" in origin.attrs:
            q = numbers(origin, "quat_xyzw", 4)
            if abs(math.hypot(*q) - 1) > 1e-3:
                raise err(origin, f"el quat_xyzw de {what} mide {math.hypot(*q):.6g} y debe medir 1", "Normalízalo")
        fixed = (xyz, _unit(q))
    if kind == "fixed":
        return Frame(link, parent, FIXED, *fixed, file=path, line=node.line)
    if kind in _URDF_MAS_EJES:
        steps = (fixed, Move(name, _URDF_MAS_EJES[kind]))
    if kind == "floating":
        return Frame(link, parent, FREE, *fixed, file=path, line=node.line, steps=steps)
    if kind in _URDF_NO_CABE:
        return _unsupported(link, parent, f"{what} es {kind}, y un marco se mueve sobre un solo eje. "
                            f"{_write_frame(link, parent)}", path, node.line, steps)

    axis = (1.0, 0.0, 0.0)                              # lo que dice URDF si no hay <axis>
    if (axis_node := child(node, "axis", what)) is not None:
        attr(axis_node, "xyz", f"el <axis> de {what}")
        axis = numbers(axis_node, "xyz", 3)
        if (big := max(map(abs, axis))) < 1e-9:
            raise err(axis_node, f"el <axis> de {what} mide 0", "Di sobre qué eje se mueve, ej. xyz=\"0 0 1\"")
        axis = tuple(a / big for a in axis)             # así no se desborda con números enormes
        axis = tuple(a / math.hypot(*axis) + 0.0 for a in axis)
    joint_type, joint = _URDF_1DOF[kind], name
    info[name] = Joint(name, joint_type, axis, link, path, node.line)

    if (mimic := child(node, "mimic", what)) is not None:
        joint = attr(mimic, "joint", f"el <mimic> de {what}")
        if joint not in joints:
            raise err(mimic, f"{what} imita a {_q(joint)}, que no es ninguna articulación", _suggest(joint, joints))
        multiplier = numbers(mimic, "multiplier", 1)[0] if "multiplier" in mimic.attrs else 1.0
        offset = numbers(mimic, "offset", 1)[0] if "offset" in mimic.attrs else 0.0
        mimics[name] = (joint, multiplier, offset)
        leader = joints[joint]
        if abs(multiplier) != 1 or leader.attrs.get("type") not in _URDF_1DOF or leader.all("mimic"):
            why = (f"con multiplier = {multiplier:g}, y un marco solo puede moverse igual (1) o al revés (-1)"
                   if abs(multiplier) != 1 else
                   "que a su vez imita a otra" if leader.all("mimic") else "que no se mueve sobre un solo eje")
            return _unsupported(link, parent, f"{what} imita (mimic) a {_q(joint)}, {why}. {_write_frame(link, parent)}",
                                path, node.line, (fixed, Move(name, joint_type, axis)))
        # q = ±líder + offset: el offset pasa a la parte fija, y el signo, al eje
        own, fixed = fixed, _compose(fixed, _shift(joint_type, axis, offset))
        axis = tuple(a * multiplier + 0.0 for a in axis)
        return Frame(link, parent, JOINT, *fixed, joint, joint_type, axis, file=path, line=node.line, rest=own)
    return Frame(link, parent, JOINT, *fixed, joint, joint_type, axis, file=path, line=node.line)


# ---------------------------------------------------------------------------
# MJCF

def _load_mjcf(path: str, data: bytes) -> Model:
    try:
        import mujoco
    except Exception as e:
        if isinstance(e, ModuleNotFoundError) and e.name == "mujoco":
            raise ModelError(path, 0, "es un modelo de MuJoCo, y para leerlo hace falta el paquete mujoco",
                             "Instálalo aquí: pip install \"agmen[sim]\" (o usa un URDF, que no pide nada)") from None
        # un MUJOCO_GL que no existe, una DLL que falta...
        raise ModelError(path, 0, f"el paquete mujoco está instalado, pero no carga ({type(e).__name__}: {e})",
                         "Prueba: python -c \"import mujoco\". Si tienes la variable MUJOCO_GL, quítala") from e
    if not hasattr(getattr(mujoco, "MjSpec", None), "from_file"):
        raise ModelError(path, 0, f"mujoco {mujoco.__version__} es muy viejo para leer el modelo",
                         "Actualízalo: pip install --upgrade \"agmen[sim]\"")
    if data[:2] in (b"\xff\xfe", b"\xfe\xff"):
        raise ModelError(path, 0, "está en UTF-16, y MuJoCo solo lee UTF-8", "Guárdalo en UTF-8")
    lines, alignfree, alone = _named_lines(path)
    try:
        with _quiet(mujoco):
            m, spec = _compile(mujoco, path, lines, alignfree)
            return _MjcfReader(mujoco, path, m, spec, lines, alone).read()
    except UnicodeDecodeError:                          # MuJoCo no convierte el texto, aunque el XML diga su encoding
        try:
            data.decode("utf-8")
            line, where = 0, " (está en uno de los archivos que incluye)"
        except UnicodeDecodeError as e:
            line, where = data.count(b"\n", 0, e.start) + 1, ""
        raise ModelError(path, line, f"hay un nombre con letras que no están en UTF-8, y MuJoCo solo lee UTF-8{where}",
                         "Guarda el archivo en UTF-8 (y si empieza con <?xml ... encoding=...?>, que diga utf-8)") from None


@contextlib.contextmanager
def _quiet(mujoco):
    """Sin los avisos de MuJoCo: son sobre simular (aquí no se simula) y los escribe en un MUJOCO_LOG.TXT en la
    carpeta actual. Los errores sí salen: son excepciones."""
    before = mujoco.get_mju_user_warning()
    mujoco.set_mju_user_warning(lambda text: None)
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            yield
    finally:
        mujoco.set_mju_user_warning(before)


def _compile(mujoco, path: str, lines, alignfree: bool):
    """(modelo compilado, su MjSpec). Primero sin abrir las mallas, que casi nunca hacen falta: solo importan si MuJoCo
    mueve un cuerpo libre a su centro de masa (align o alignfree), y entonces se compila todo de verdad. Si lo mueve o
    no se ve en lo compilado, no en el XML: con <attach> manda el <compiler> del submodelo."""
    fix = f"Corrígelo hasta que abra con: {shell_command('python', '-m', 'mujoco.viewer', f'--mjcf={path}')}"
    try:
        spec = mujoco.MjSpec.from_file(path)
        _check_numbers(path, spec, lines)
        _check_fused(mujoco, path, spec, alignfree)
        _without_files(mujoco, spec)
        m = spec.compile()
        moved = _moved_to_center(mujoco, m)
        if moved:
            fix = (f"El cuerpo {_q(moved)} usa align o alignfree, que mueve su marco a su centro de masa: por eso aquí "
                   f"hacen falta también las mallas. Ponle align=\"false\" a su <freejoint>, o copia las mallas")
            spec = mujoco.MjSpec.from_file(path)
            _easy_to_compile(mujoco, spec)
            m = spec.compile()
        return m, spec
    except (ModelError, UnicodeDecodeError):
        raise
    except Exception as e:                              # según la versión: ValueError, FatalError, UnicodeEncodeError...
        raise ModelError(path, 0, f"MuJoCo no puede leer el modelo: {' '.join(str(e).split())}", fix) from e


def _moved_to_center(mujoco, m) -> str:
    """El primer cuerpo libre que quedó en su centro de masa; "" si ninguno. _without_files puso ese centro en otro lado."""
    for j in range(m.njnt):
        body = int(m.jnt_bodyid[j])
        if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE and max(abs(m.body_ipos[body])) < 1e-9:
            return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body) or "(sin nombre)"
    return ""


def _check_numbers(path: str, spec, lines) -> None:
    """Antes de compilar: con un nan, MuJoCo unas veces no dice nada y otras dice que la simulación es inestable."""
    for body in spec.bodies:
        file, line = lines.get(("body", body.name), (path, 0))
        _check_finite((*body.pos, *body.quat), file, line, f"el cuerpo {_q(body.name)}")
        for j in body.joints:
            _check_finite((*j.pos, *j.axis, j.ref), file, line, f"la articulación {_q(j.name)}")


def _check_fused(mujoco, path: str, spec, alignfree: bool) -> None:
    """Con fusestatic, MuJoCo 4 mueve a su centro de masa también al cuerpo libre que se queda sin hijos al fundirlos; las
    versiones de antes no. Aquí no se funde nada, así que no se vería."""
    for body in spec.bodies if spec.compiler.fusestatic else ():
        if hasattr(body, "compiler"):                   # MuJoCo 3.8: el suyo, aunque venga de un submodelo
            alignfree = bool(body.compiler.alignfree)
        if not any(j.type == mujoco.mjtJoint.mjJNT_FREE and (int(j.align) == 1 or (int(j.align) == 2 and alignfree))
                   for j in body.joints):
            continue
        below = some = list(body.bodies)
        while below and not below[-1].joints:
            below = below[:-1] + list(below[-1].bodies)
        if some and not below:
            raise ModelError(path, 0, f"el cuerpo {_q(body.name)} usa alignfree junto con fusestatic, y según la "
                             f"versión de MuJoCo su marco queda en otro lugar", "Quita uno de los dos en <compiler>, "
                             "o ponle align=\"false\" a su <freejoint>")


def _easy_to_compile(mujoco, spec) -> None:
    """Lo que no cambia dónde está cada marco y puede impedir compilar (aquí no se simula nada)."""
    spec.compiler.fusestatic = False                    # con true, los cuerpos que no se mueven desaparecen
    spec.memory = mujoco.MjSpec().memory                # la que haga falta
    for actuator in spec.actuators:
        actuator.lengthrange = [0, 1]                   # sin él, MuJoCo simula para saber cuánto se estira cada músculo
    for body in spec.bodies:
        for joint in body.joints:                         # dos articulaciones sobre el mismo eje, sin esto, no compilan
            joint.armature = 1.0


def _without_files(mujoco, spec) -> None:
    """Deja el modelo sin nada que abrir (mallas, texturas...) y sin que las masas importen. No borra elementos, los
    cambia por algo trivial: borrar uno recorre todo el modelo, y con miles tarda minutos."""
    def named(item, file: str) -> None:                 # sin name, se llama como su archivo
        item.name = item.name or re.sub(r".*[/\\]|\.[^.]*$", "", file)

    _easy_to_compile(mujoco, spec)
    spec.compiler.inertiafromgeom = 0
    for mesh in spec.meshes:
        if mesh.file:
            named(mesh, mesh.file)
            mesh.file, mesh.content_type, mesh.scale = "", "", [1, 1, 1]
            mesh.uservert, mesh.userface = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]
    for hfield in spec.hfields:
        if hfield.file:
            named(hfield, hfield.file)
            hfield.file, hfield.content_type, hfield.nrow, hfield.ncol, hfield.userdata = "", "", 2, 2, [0, 0, 0, 1]
    for texture in spec.textures:
        sides = range(len(texture.cubefiles))
        if texture.file or any(texture.cubefiles[i] for i in sides):
            named(texture, texture.file)
            texture.file, texture.content_type, texture.gridsize = "", "", [1, 1]
            for i in sides:
                texture.cubefiles[i] = ""
            texture.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
            texture.width, texture.height = 1, 1 if texture.type == mujoco.mjtTexture.mjTEXTURE_2D else 6
    for skin in spec.skins:
        if skin.file:
            skin.file, skin.vert, skin.face = "", [0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 1, 2]
            skin.bodyname, skin.bindpos, skin.bindquat = ["world"], [0, 0, 0], [1, 0, 0, 0]
            skin.vertid, skin.vertweight = [[0, 1, 2]], [[1, 1, 1]]
    for body in spec.bodies:
        if body.name != "world":
            # con ipos escrito, MuJoCo no saca la masa de los geoms
            free = any(j.type == mujoco.mjtJoint.mjJNT_FREE for j in body.joints)
            body.explicitinertial, body.mass, body.inertia = True, 1.0, [1.0, 1.0, 1.0]
            body.ipos, body.iquat, body.fullinertia = [2, 3, 4] if free else [0, 0, 0], [1, 0, 0, 0], [math.nan] * 6
            for geom in body.geoms if free else ():     # y si un submodelo dice que sí la saque, tampoco queda en 0
                if math.isnan(geom.fromto[0]):
                    geom.pos = [2, 3, 4]
                else:
                    geom.fromto = [2, 3, 4, 3, 4, 5]


class _MjcfReader:
    def __init__(self, mujoco, path: str, m, spec, lines, alone: bool):
        self.mj, self.path, self.m = mujoco, path, m
        self.frames: list[Frame] = []
        self.notes: list[str] = []
        self.taken: dict[str, str] = {}                 # nombre del marco → de qué clase es
        # por cuerpo: el marco del que cuelga lo suyo, cómo se llega a él desde ese marco (Frame.steps), y por qué no se
        # sabe dónde está
        self.anchor: list[tuple[str, tuple, str]] = []
        self.lines = lines
        self.names = {self.name(tag, i) for tag, n in (("body", m.nbody), ("camera", m.ncam), ("site", m.nsite))
                      for i in range(n)}
        self.spec, self.alone = spec, alone

    @functools.cached_property
    def spec_lines(self) -> dict[tuple[str, int], int]:
        """La línea de los que no tienen nombre, si esta versión de MuJoCo la dice. No dice de qué archivo: si hay más de
        uno, no se sabe."""
        if not self.alone:
            return {}
        return {(tag, item.id): int(found[1])
                for tag, items in (("body", self.spec.bodies), ("camera", self.spec.cameras), ("site", self.spec.sites))
                for item in items if hasattr(item, "id") and (found := re.search(r"line (\d+)", item.info or ""))}

    def name(self, tag: str, i: int) -> str:
        obj = {"body": "mjOBJ_BODY", "camera": "mjOBJ_CAMERA", "site": "mjOBJ_SITE", "joint": "mjOBJ_JOINT"}[tag]
        return self.mj.mj_id2name(self.m, getattr(self.mj.mjtObj, obj), i) or ""

    def where(self, tag: str, i: int) -> tuple[str, int]:
        name = self.name(tag, i)
        found = self.lines.get((tag, name))             # la de spec_lines cuesta: solo si hace falta
        return found or (self.path, self.spec_lines.get((tag, i), 0))

    def claim(self, name: str, tag: str, i: int, what: str) -> str:
        """El nombre del marco: el suyo, o con su clase al final si otro ya lo tiene."""
        file, line = self.where(tag, i)
        _check_name(name, file, line, what)
        if name in self.taken:
            new = f"{name}_{tag}"
            if new in self.taken:
                raise ModelError(file, line, f"{what} {_q(name)} se llama igual que {self.taken[name]}, y {_q(new)} "
                                 f"también está ocupado por {self.taken[new]}", "Cámbiale el nombre en el modelo")
            self.notes.append(f"{_donde(file, line)}: {what} {_q(name)} se llama igual que {self.taken[name]}: su marco "
                              f"es {_q(new)}")
            name = new
        self.taken[name] = f"{what}" + (f" de {_donde(file, line)}" if line else "")
        return name

    def pose(self, kind: str, i: int, file: str, line: int, what: str):
        x, y, z = (float(v) for v in getattr(self.m, f"{kind}_pos")[i])
        w, qx, qy, qz = (float(v) for v in getattr(self.m, f"{kind}_quat")[i])       # MuJoCo pone w primero
        _check_finite((x, y, z, w, qx, qy, qz), file, line, what)
        return (x, y, z), _unit((qx, qy, qz, w))

    def read(self) -> Model:
        m = self.m
        for i in range(m.nbody):
            self.body(i)
        one_number = (self.mj.mjtJoint.mjJNT_HINGE, self.mj.mjtJoint.mjJNT_SLIDE)
        joints = []
        for j in range(m.njnt):
            if int(m.jnt_type[j]) in one_number and self.name("joint", j):
                body = int(m.jnt_bodyid[j])
                where = self.where("body", body)
                joints.append(Joint(self.name("joint", j), self.joint_type(j), self.body_axis(j, *where),
                                    self.name("body", body), *where))
        kinds = {int(self.mj.mjtJoint.mjJNT_BALL): "ball", int(self.mj.mjtJoint.mjJNT_FREE): "free"}
        others = [Joint(self.name("joint", j), kinds[int(m.jnt_type[j])], None, self.name("body", int(m.jnt_bodyid[j])),
                        *self.where("body", int(m.jnt_bodyid[j])))
                  for j in range(m.njnt) if int(m.jnt_type[j]) in kinds and self.name("joint", j)]
        cameras = []
        for i in range(m.ncam):
            if self.name("camera", i):
                cameras.append((i, self.claim(self.name("camera", i), "camera", i, "la cámara")))
        for i, name in cameras:
            moving = int(m.cam_mode[i]) != self.mj.mjtCamLight.mjCAMLIGHT_FIXED
            self.attached("camera", "cam", i, name, _CAMARA, Move("", "camera") if moving else None,
                          f"la cámara se mueve sola (mode = {self.camera_mode(i)}). Ponle mode=\"fixed\" en el "
                          f"modelo, o un [[frame]] con topic en robot.toml" if moving else "")
            file, line = self.where("camera", i)
            optical = self.claim(self.name("camera", i) + "_optical", "camera", i, "el marco óptico")
            self.frames.append(Frame(optical, name, FIXED, _CERO, _OPTICO, file=file, line=line))
        for i in range(m.nsite):
            if self.name("site", i):
                self.attached("site", "site", i, self.claim(self.name("site", i), "site", i, "el site"), _SIN_GIRO)
        self.note_unnamed()
        return Model(self.path, "mjcf", tuple(self.frames), tuple(j.name for j in joints), tuple(self.notes), tuple(joints),
                     tuple(others))

    def joint_type(self, j: int) -> str:
        return REVOLUTE if int(self.m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_HINGE else PRISMATIC

    def axis(self, j: int) -> tuple[float, float, float]:
        return tuple(float(v) + 0.0 for v in self.m.jnt_axis[j])

    def body_axis(self, j: int, file: str, line: int) -> tuple[float, float, float]:
        """El eje, en los ejes del cuerpo con sus articulaciones en cero. En MuJoCo se aplican en orden: lo que siga en el
        mismo cuerpo, si lleva ref, gira al cuerpo respecto a este eje."""
        m, body = self.m, int(self.m.jnt_bodyid[j])
        after = range(j + 1, int(m.body_jntadr[body]) + int(m.body_jntnum[body]))
        x, y, z, w = _rest(self.moves(after, file, line))[1]
        return tuple(v + 0.0 for v in _rotate((-x, -y, -z, w), self.axis(j)))

    def camera_mode(self, i: int) -> str:
        return self.mj.mjtCamLight(int(self.m.cam_mode[i])).name.removeprefix("mjCAMLIGHT_").lower()

    def note_unnamed(self) -> None:
        for tag, count, what in (("body", self.m.nbody, "cuerpos"), ("camera", self.m.ncam, "cámaras"),
                                 ("site", self.m.nsite, "sites")):
            unnamed = [i for i in range(count) if not self.name(tag, i)]
            if unnamed:
                lines = [str(line) for _, line in (self.where(tag, i) for i in unnamed) if line][:5]
                more = "…" if len(unnamed) > len(lines) else ""
                at = f" (línea{'s' * (len(lines) > 1)} {', '.join(lines)}{more})" if lines else ""
                self.notes.append(f"{self.path}: {what} sin nombre: {len(unnamed)}{at}. No dan marco: ponles name si los "
                                  f"necesitas")

    def attached(self, tag: str, kind: str, i: int, name: str, turn, move=None, problem: str = "") -> None:
        """El marco de algo que va fijo a un cuerpo (una cámara o un site), salvo que `move` lo mueva. `turn`: de sus ejes en
        MuJoCo a los del marco."""
        parent, at, lost = self.anchor[int(getattr(self.m, f"{kind}_bodyid")[i])]
        file, line = self.where(tag, i)
        if lost:
            problem = f"{lost}. {_write_frame(name, parent)}; o ponle name a ese cuerpo"
        pose = _compose(self.pose(kind, i, file, line, f"el marco {_q(name)}"), (_CERO, turn))
        if problem:
            steps = (*at, pose, *([move] if move is not None else []))
            self.frames.append(_unsupported(name, parent, problem, file, line, steps, known=False))
        else:
            self.frames.append(Frame(name, parent, FIXED, *_rest((*at, pose)), file=file, line=line))

    def body(self, i: int) -> None:
        m, name = self.m, self.name("body", i)
        if i == 0:
            self.taken[name] = "el mundo"
            self.frames.append(Frame(name, "", FIXED, _CERO, _SIN_GIRO, file=self.path))
            self.anchor.append((name, (), ""))
            return
        file, line = self.where("body", i)
        parent, at, lost = self.anchor[int(m.body_parentid[i])]
        at = (*at, self.pose("body", i, file, line, f"el cuerpo {_q(name)}"))
        first = int(m.body_jntadr[i])
        joints = range(first, first + int(m.body_jntnum[i]))
        mocap = int(m.body_mocapid[i]) >= 0
        fixed = _rest(at)                               # (no sirve si `lost`)
        free = mocap or (len(joints) == 1 and int(m.jnt_type[first]) == self.mj.mjtJoint.mjJNT_FREE)
        steps = (*at, Move(self.name("joint", first) if joints else "", "free")) if free else \
            (*at, *self.moves(joints, file, line))
        if not name:
            if joints or mocap:
                lost = lost or f"cuelga de un cuerpo sin nombre que se mueve ({_donde(file, line)})"
            self.anchor.append((parent, steps, lost))
            return
        self.claim(name, "body", i, "el cuerpo")
        self.anchor.append((name, (), ""))
        if lost:
            frame = _unsupported(name, parent, f"{lost}. {_write_frame(name, parent)}; o ponle name a ese cuerpo",
                                 file, line, steps, False)
        elif free:
            frame = Frame(name, parent, FREE, *fixed, file=file, line=line, steps=steps)
        elif not joints:
            frame = Frame(name, parent, FIXED, *fixed, file=file, line=line)
        elif len(joints) > 1:
            which = ", ".join(_q(self.name("joint", j) or "sin nombre") for j in joints)
            tables = self.chain(name, parent, fixed, joints, file, line)
            ball = any(int(m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_BALL for j in joints)
            fix = ("o decláralo en robot.toml con un [[frame]] por articulación" if tables else
                   "o muévelo con un [[frame]] con topic en robot.toml: con sus articulaciones no se puede, porque una es "
                   "de bola" if ball else
                   "o ponle name a cada <joint> y agrégalos a [[joints]] de robot.toml")
            frame = _unsupported(name, parent, f"el cuerpo tiene {len(joints)} articulaciones ({which}), y un marco se "
                                 f"mueve con una sola. Usa un cuerpo por articulación en el modelo, {fix}", file, line,
                                 steps, tables=tables)
        else:
            frame = self.jointed(name, parent, fixed, steps, first, file, line)
        self.frames.append(frame)

    def jointed(self, name: str, parent: str, fixed, steps, j: int, file: str, line: int) -> Frame:
        """El marco de un cuerpo con una sola articulación, que no es libre."""
        m, joint = self.m, self.name("joint", j)
        if int(m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_BALL:
            return _unsupported(name, parent, f"la articulación {_q(joint)} es de bola, y un marco se mueve sobre un solo "
                                f"eje. {_write_frame(name, parent)}", file, line, steps)
        if not joint:
            return _unsupported(name, parent, "su articulación no tiene nombre, y el estado de las articulaciones se busca "
                                "por nombre. En el modelo, ponle name a ese <joint>, y agrégalo a [[joints]] de robot.toml",
                                file, line, steps)
        joint_type, axis, pos, back = self.motion(j, file, line)
        if any(pos):
            return _unsupported(
                name, parent, f"la articulación {_q(joint)} no gira en el origen del cuerpo (su pos es {_nums(pos)}), y un "
                f"marco gira en su origen. En el modelo, pon el origen del cuerpo en la articulación; o "
                f"decláralo en robot.toml con dos [[frame]]: uno en la articulación, y el suyo", file, line, steps,
                tables=self.chain(name, parent, fixed, [j], file, line))
        return Frame(name, parent, JOINT, *_compose(fixed, back), joint, joint_type, axis, file=file, line=line)

    def motion(self, j: int, file: str, line: int):
        """Una articulación de un número: su tipo, su eje, por dónde pasa (0 si es por el origen del cuerpo, o si se
        desliza) y el desfase de ref: en MuJoCo, con q = ref el cuerpo está donde dice su pos. Va en la parte fija."""
        m, joint_type, axis = self.m, self.joint_type(j), self.axis(j)
        ref, pos = float(m.qpos0[m.jnt_qposadr[j]]), tuple(float(v) for v in m.jnt_pos[j])
        _check_finite((*axis, *pos, ref), file, line, f"la articulación {_q(self.name('joint', j))}")
        along = sum(p * a for p, a in zip(pos, axis))
        if joint_type == PRISMATIC or math.dist(pos, [along * a for a in axis]) <= _FUERA_DEL_EJE:
            pos = _CERO
        return joint_type, axis, pos, _shift(joint_type, axis, -ref)

    def moves(self, joints, file: str, line: int) -> tuple:
        """Las articulaciones de un cuerpo, en su orden, como Frame.steps."""
        out: list = []
        for j in joints:
            name = self.name("joint", j)
            if int(self.m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_BALL:
                pos, back = tuple(float(v) for v in self.m.jnt_pos[j]), (_CERO, _SIN_GIRO)
                move = Move(name, "ball")
            else:
                joint_type, axis, pos, back = self.motion(j, file, line)
                move = Move(name, joint_type, axis)
            out += [_compose((pos, _SIN_GIRO), back), move, (tuple(-v for v in pos), _SIN_GIRO)]
        return tuple(out)

    def chain(self, name: str, parent: str, fixed, joints, file: str, line: int) -> str:
        """Los [[frame]] exactos para un cuerpo que un solo marco no puede seguir: uno por articulación, y el cuerpo fijo al
        último si ese no gira en su origen. "" si alguna no tiene nombre o es de bola."""
        if any(not self.name("joint", j) or int(self.m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_BALL for j in joints):
            return ""
        tables = []
        numbers = (f"{name}_eje{n if n > 1 else ''}" for n in range(1, len(self.names) + len(joints) + 2))
        for j in joints:
            joint_type, axis, pos, back = self.motion(j, file, line)
            last = j == joints[-1] and not any(pos)
            new = name if last else next(e for e in numbers if e not in self.names)
            fixed = _compose(_compose(fixed, (pos, _SIN_GIRO)), back)
            tables.append(_frame_table(new, parent, fixed, (self.name("joint", j), joint_type, axis), whole=last))
            parent, fixed = new, (tuple(-v + 0.0 for v in pos), _SIN_GIRO)
        if parent != name:
            tables.append(_frame_table(name, parent, fixed))
        return "\n\n".join(tables) + "\n"


def _named_lines(path: str) -> tuple[dict[tuple[str, str], tuple[str, int]], bool, bool]:
    """Lo que se necesita del modelo y de lo que incluye, y MuJoCo no dice:

    - {(elemento, nombre): (archivo, línea)}, solo para los errores. Lo que no se pueda leer se queda sin línea: si está
      mal, lo dirá MuJoCo.
    - si algún <compiler>, también el de un submodelo, puede tener alignfree
    - si el modelo es un solo archivo

    El único error de aquí es que el modelo pida algo que no es un archivo (una tubería, un dispositivo), porque MuJoCo
    se quedaría esperándolo para siempre."""
    out: dict = {}
    alignfree, alone = False, True
    pending, seen = [(path, os.path.dirname(path), False)], set()
    assets: dict[str, tuple[str, int]] = {}             # mallas, texturas... → quién las pide
    folders, subfolders = {}, {"": None}                # dict y no set: siempre en el mismo orden

    def opened(options, file: str, line: int) -> str:
        """El que MuJoCo abre: el primero que exista ("" = ninguno). os.path no falla con una ruta que no sirve."""
        found = next(filter(os.path.exists, options), "")
        if found and not os.path.isfile(found) and not os.path.isdir(found):
            raise ModelError(file, line, f"pide el archivo {_q(found)}, que no es un archivo normal", "Corrige esa ruta")
        return found

    while pending:
        file, folder, attached = pending.pop()          # folder: la del modelo principal, o la del submodelo
        if os.path.realpath(file) in seen:
            continue
        seen.add(os.path.realpath(file))
        others = []

        def start(node, file=file, attached=attached, others=others):
            nonlocal alignfree
            alignfree |= node.tag == "compiler" and node.attrs.get("alignfree") == "true"
            if node.tag in ("body", "camera", "site") and node.attrs.get("name") and not attached:
                out.setdefault((node.tag, node.attrs["name"]), (file, node.line))
            for key, value in node.attrs.items():
                if node.tag == "compiler" and key in ("meshdir", "texturedir", "assetdir"):
                    subfolders[value] = None
                elif key == "file" and node.tag in ("include", "model"):
                    others.append((value, node.line, node.tag == "model"))
                elif key.startswith("file"):            # file, y en las texturas también fileright, fileleft...
                    assets.setdefault(value, (file, node.line))

        try:
            # sin comentarios: MuJoCo acepta "--" en ellos, y expat no
            data = re.sub(rb"<!--.*?(?:-->|\Z)", lambda c: b"\n" * c[0].count(b"\n"), _read(file), flags=re.S)
            _parse_xml(file, data, start)
        except ModelError:
            alignfree, alone = True, False              # no se sabe (tampoco si no existe)
        folders[folder] = None
        alone = alone and not others
        for value, line, sub in others:
            found = opened([os.path.join(folder, value), os.path.join(os.path.dirname(file), value)], file, line)
            pending.append((found, os.path.dirname(found) if sub else folder, attached or sub))
    for value, where in assets.items():
        for name in {value: None, re.split(r"[/\\]", value)[-1]: None}:       # sin carpeta: strippath
            for folder in folders:
                for sub in subfolders:
                    opened([os.path.join(folder, sub, name)], *where)
    return out, alignfree, alone
