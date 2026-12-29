"""agmen.model — los marcos que ya están escritos en el modelo del robot (RFC 0013 §3.6, D18).

    from agmen.model import load_model

    modelo = load_model("robot.urdf")            # o el XML de MuJoCo (MJCF)
    for m in modelo.frames:                      # el padre siempre va antes que el hijo
        print(m.name, m.parent, m.kind, m.translation, m.rotation)
    modelo.check(replaced={"dedo_der"})          # ModelError si a un marco le falta un [[frame]] explícito

Solo lee la cinemática: dónde está cada pieza, dónde está cada articulación, su
eje y su tipo. Las mallas, los colores y las masas no importan, y no hace falta
tenerlas. Es una función pura: no publica nada ni cambia nada.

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
                    translation y rotation valen NaN para que nadie los use sin querer

Un marco "unsupported" no impide leer los demás: si robot.toml lo declara con un
[[frame]] explícito, ese lo reemplaza y todo sirve. Quien llama lo comprueba con
Model.check(replaced=los nombres que robot.toml declara).

Reglas de los nombres (nada se descarta callado: lo que no salió tal cual está en Model.notes):

  - En MuJoCo cada cuerpo es un marco ("world" incluido: es la raíz), cada <site> es un
    marco fijo a su cuerpo, y cada cámara da dos: el suyo tal cual (mira hacia −z, con y
    hacia arriba) y <nombre>_optical (z al frente, x a la derecha, y hacia abajo).
    Los sensores apuntan a un site o a un cuerpo que ya es un marco: no dan otro.
  - En URDF cada <link> es un marco; el de la articulación es el de su link hijo.
  - Sin nombre: una cámara o un site no da marco. Un cuerpo que no se mueve tampoco: lo que
    cuelga de él se cuelga del siguiente cuerpo con nombre, con la cuenta ya hecha. Lo que
    cuelga de un cuerpo sin nombre que SÍ se mueve sale "unsupported".
  - El mismo nombre en dos clases (MuJoCo lo permite): se lo queda el cuerpo; después, la
    cámara; después, su _optical; al final, el site. Al que ya no le toca se le agrega su
    clase: <nombre>_camera o <nombre>_site.
  - '/' está reservado en los nombres de marcos: es un ModelError.

Un URDF se lee con la biblioteca estándar. Un MJCF pide el paquete mujoco
(pip install "agmen[sim]"), que se importa solo al leer uno.
"""

from __future__ import annotations

import difflib
import math
import re
from dataclasses import dataclass
from pathlib import Path
from xml.parsers import expat

FIXED, JOINT, FREE, UNSUPPORTED = "fixed", "joint", "free", "unsupported"
REVOLUTE, PRISMATIC = "revolute", "prismatic"

_CERO = (0.0, 0.0, 0.0)
_SIN_GIRO = (0.0, 0.0, 0.0, 1.0)              # x, y, z, w
_MEDIA_VUELTA_X = (1.0, 0.0, 0.0, 0.0)        # de "mira a −z, y arriba" a "mira a +z, y abajo"
_FUERA_DEL_EJE = 1e-10                        # m: más cerca que esto, el pos de una articulación está sobre su eje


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

    @property
    def where(self) -> str:
        """De dónde salió, para un error: "robot.urdf:12"."""
        return _donde(self.file, self.line)


@dataclass(frozen=True)
class Model:
    path: str
    format: str                    # "urdf" o "mjcf"
    frames: tuple[Frame, ...]      # el padre siempre antes que el hijo
    joints: tuple[str, ...]        # las articulaciones de un solo número (las que caben en [[joints]]), en su orden
    notes: tuple[str, ...] = ()    # lo que no salió tal cual está escrito: hay que decírselo al usuario

    def check(self, replaced=()) -> None:
        """ModelError si algún marco "unsupported" no está en `replaced` (los nombres que robot.toml ya declara)."""
        bad = [f for f in self.frames if f.kind == UNSUPPORTED and f.name not in replaced]
        if bad:
            rest = "".join(f"\n  {f.where}: marco {_q(f.name)}: {f.problem}" for f in bad[1:9])
            more = f"\n  ... y {len(bad) - 9} más" if len(bad) > 9 else ""
            raise ModelError(bad[0].file, bad[0].line, f"el marco {_q(bad[0].name)} no se puede sacar del modelo",
                             bad[0].problem[0].upper() + bad[0].problem[1:] + (f"\nTampoco:{rest}{more}" if rest else ""))


def load_model(path) -> Model:
    """Lee la cinemática de un URDF o de un MJCF; cuál es, lo dice su primer elemento y no la extensión."""
    try:
        data = Path(path).read_bytes()
    except FileNotFoundError:
        raise ModelError(path, 0, "el archivo del modelo no existe", "Revisa la ruta") from None
    except OSError as e:
        raise ModelError(path, 0, f"no se puede leer el modelo ({e.strerror or e})",
                         "Revisa que sea un archivo y sus permisos") from None
    if str(path).lower().endswith(".xacro"):
        raise _es_xacro(path, 0)
    root = _root_tag(data)
    if root == "robot":
        return _load_urdf(str(path), data)
    if root == "mujoco":
        return _load_mjcf(str(path))
    if root == "mujocoinclude":
        raise ModelError(path, 0, "es un pedazo de modelo (<mujocoinclude>), no un modelo completo",
                         "Da el XML principal, el que lo incluye con <include file=...>")
    raise ModelError(path, 0, f"no es un URDF ni un MJCF: empieza con <{_clean(root)}>" if root else
                     "no es un XML: no tiene ningún elemento",
                     "El primer elemento debe ser <robot> (URDF) o <mujoco> (MJCF)")


# ---------------------------------------------------------------------------
# Textos

def _donde(file: str, line: int) -> str:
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


def _write_frame(name: str) -> str:
    return f"Escribe en robot.toml un [[frame]] explícito con name = \"{_clean(name)}\""


def _es_xacro(path, line: int) -> ModelError:
    name = Path(path).name
    base = name.split(".")[0] or "robot"
    return ModelError(path, line, "es un xacro, y hay que convertirlo antes a URDF",
                      f"Conviértelo con: xacro {name} -o {base}.urdf   (viene con ROS; sin ROS: pip install xacro). "
                      f"Luego da ese .urdf como modelo")


def _check_slash(name: str, file: str, line: int, what: str) -> None:
    if "/" in name:
        raise ModelError(file, line, f"{what} {_q(name)} tiene '/', que está reservado en los nombres de marcos",
                         f"Cámbiale el nombre en el modelo, ej. {_q(name.replace('/', '_'))}")


def _unsupported(name: str, parent: str, problem: str, file: str, line: int) -> Frame:
    return Frame(name, parent, UNSUPPORTED, (math.nan,) * 3, (math.nan,) * 4, problem=problem, file=file, line=line)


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
    """El cuaternión con longitud 1 y w ≥ 0 (q y −q son el mismo giro), sin ceros negativos."""
    n = math.hypot(*q)
    n = -n if q[3] < 0 else n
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
        _check_slash(name, path, node.line, "la pieza (<link>)")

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
    frames = []
    for link in order:
        if link not in moved_by:
            frames.append(Frame(link, "", FIXED, _CERO, _SIN_GIRO, file=path, line=links[link].line))
            continue
        frames.append(_urdf_frame(path, link, parent_of[link], moved_by[link], joints, err, child, attr))
    notes = []
    if sensors := robot.all("sensor"):
        notes.append(f"{_donde(path, sensors[0].line)}: los <sensor> de un URDF no dan marcos ({len(sensors)} aquí): "
                     f"si necesitas el marco de uno, ponlo como un <link> con un <joint type=\"fixed\">")
    names = tuple(moved_by[n] for n in order if n in moved_by and joints[moved_by[n]].attrs.get("type") in _URDF_1DOF)
    return Model(path, "urdf", tuple(frames), names, tuple(notes))


def _urdf_frame(path: str, link: str, parent: str, name: str, joints: dict, err, child, attr) -> Frame:
    """El marco de un <link>: el de la articulación que lo une a su padre."""
    node = joints[name]
    what = f"la articulación {_q(name)}"
    kind = attr(node, "type", what)
    if kind in _URDF_NO_CABE:
        return _unsupported(link, parent, f"{what} es {kind}, y un marco se mueve sobre un solo eje. "
                            f"{_write_frame(link)}", path, node.line)
    if kind not in _URDF_TYPES:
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
    if kind == "fixed" or kind == "floating":
        return Frame(link, parent, FIXED if kind == "fixed" else FREE, *fixed, file=path, line=node.line)

    axis = (1.0, 0.0, 0.0)                              # lo que dice URDF si no hay <axis>
    if (axis_node := child(node, "axis", what)) is not None:
        attr(axis_node, "xyz", f"el <axis> de {what}")
        axis = numbers(axis_node, "xyz", 3)
        if (n := math.hypot(*axis)) < 1e-9:
            raise err(axis_node, f"el <axis> de {what} mide 0", "Di sobre qué eje se mueve, ej. xyz=\"0 0 1\"")
        axis = tuple(a / n + 0.0 for a in axis)
    joint_type, joint = _URDF_1DOF[kind], name

    if (mimic := child(node, "mimic", what)) is not None:
        joint = attr(mimic, "joint", f"el <mimic> de {what}")
        if joint not in joints:
            raise err(mimic, f"{what} imita a {_q(joint)}, que no es ninguna articulación", _suggest(joint, joints))
        multiplier = numbers(mimic, "multiplier", 1)[0] if "multiplier" in mimic.attrs else 1.0
        offset = numbers(mimic, "offset", 1)[0] if "offset" in mimic.attrs else 0.0
        leader = joints[joint]
        if abs(multiplier) != 1 or leader.attrs.get("type") not in _URDF_1DOF or leader.all("mimic"):
            why = (f"con multiplier = {multiplier:g}, y un marco solo puede moverse igual (1) o al revés (-1)"
                   if abs(multiplier) != 1 else
                   "que a su vez imita a otra" if leader.all("mimic") else "que no se mueve sobre un solo eje")
            return _unsupported(link, parent, f"{what} imita (mimic) a {_q(joint)}, {why}. {_write_frame(link)}",
                                path, node.line)
        # q = ±líder + offset: el offset pasa a la parte fija, y el signo, al eje
        fixed = _compose(fixed, _shift(joint_type, axis, offset))
        axis = tuple(a * multiplier + 0.0 for a in axis)
    return Frame(link, parent, JOINT, *fixed, joint, joint_type, axis, file=path, line=node.line)


# ---------------------------------------------------------------------------
# MJCF

def _load_mjcf(path: str) -> Model:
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
    m, spec = _compile(mujoco, path)
    return _MjcfReader(mujoco, path, m, spec).read()


def _compile(mujoco, path: str):
    """(modelo compilado, su MjSpec). Se compila solo la cinemática, para no necesitar las mallas; si así no se
    puede, se compila todo, y entonces el error es el mismo que daría el simulador."""
    aligned = ""
    try:
        spec = mujoco.MjSpec.from_file(path)
        aligned = _aligned_body(mujoco, path, spec)
        if not aligned:
            try:
                _only_kinematics(mujoco, spec)
                return spec.compile(), spec
            except Exception:
                spec = mujoco.MjSpec.from_file(path)
        spec.compiler.fusestatic = False                # con true, los cuerpos que no se mueven desaparecen
        return spec.compile(), spec
    except ModelError:
        raise
    except Exception as e:                              # según la versión: ValueError, FatalError, UnicodeEncodeError...
        fix = f"Corrígelo hasta que abra con: python -m mujoco.viewer --mjcf={path}"
        if aligned:
            fix = (f"El cuerpo {_q(aligned)} usa align o alignfree, que mueve su marco a su centro de masa: por eso aquí "
                   f"hacen falta también las mallas. Ponle align=\"false\" a su <freejoint>, o copia las mallas")
        raise ModelError(path, 0, f"MuJoCo no puede leer el modelo: {' '.join(str(e).split())}", fix) from e


def _aligned_body(mujoco, path: str, spec) -> str:
    """El primer cuerpo libre que MuJoCo va a mover a su centro de masa (align o alignfree); "" si no hay. Ahí las
    masas sí cambian el marco del cuerpo, así que hay que compilar todo."""
    for body in spec.bodies:
        for j in body.joints:
            if j.type != mujoco.mjtJoint.mjJNT_FREE or not (int(j.align) == 1 or
                                                            (int(j.align) == 2 and spec.compiler.alignfree)):
                continue
            if spec.compiler.fusestatic and body.bodies:
                raise ModelError(path, 0, f"el cuerpo {_q(body.name)} usa alignfree junto con fusestatic, y según la "
                                 f"versión de MuJoCo su marco queda en otro lugar", "Quita uno de los dos en <compiler>, "
                                 "o ponle align=\"false\" a su <freejoint>")
            if not body.bodies:                         # con cuerpos hijos no lo mueve
                return body.name or "(sin nombre)"
    return ""


def _only_kinematics(mujoco, spec) -> None:
    """Quita del modelo todo lo que no dice dónde está un marco: así no hacen falta las mallas ni las texturas."""
    spec.compiler.fusestatic = False
    spec.compiler.inertiafromgeom = 0
    spec.memory = mujoco.MjSpec().memory                # la que haga falta: aquí no se simula nada
    for kind in ("sensors", "actuators", "tendons", "equalities", "pairs", "excludes", "keys", "tuples", "skins",
                 "geoms", "meshes", "hfields", "textures"):
        for item in list(getattr(spec, kind, ())):
            spec.delete(item) if hasattr(spec, "delete") else item.delete()
    for material in spec.materials:
        material.textures = [""] * len(material.textures)
    for site in spec.sites:
        if getattr(site, "meshname", ""):               # MuJoCo 4: un site con forma de malla
            site.meshname, site.type = "", mujoco.mjtGeom.mjGEOM_SPHERE
    for body in spec.bodies:
        if body.name != "world":                        # sin geoms no hay masa, y un cuerpo que se mueve la pide
            body.explicitinertial, body.mass, body.inertia = True, 1.0, [1.0, 1.0, 1.0]
            body.fullinertia = [math.nan] * 6


class _MjcfReader:
    def __init__(self, mujoco, path: str, m, spec):
        self.mj, self.path, self.m = mujoco, path, m
        self.frames: list[Frame] = []
        self.notes: list[str] = []
        self.taken: dict[str, str] = {}                 # nombre del marco → de qué clase es
        # por cuerpo: el marco del que cuelga lo suyo, dónde está visto desde ese marco, y por qué no se sabe
        self.anchor: list[tuple[str, tuple, str]] = []
        self.lines = _named_lines(path)
        # la línea de los que no tienen nombre (o vienen de un attach), si esta versión de MuJoCo la dice
        self.spec_lines = {(tag, item.id): int(found[1])
                           for tag, items in (("body", spec.bodies), ("camera", spec.cameras), ("site", spec.sites))
                           for item in items
                           if hasattr(item, "id") and (found := re.search(r"line (\d+)", item.info or ""))}

    def name(self, tag: str, i: int) -> str:
        obj = {"body": "mjOBJ_BODY", "camera": "mjOBJ_CAMERA", "site": "mjOBJ_SITE", "joint": "mjOBJ_JOINT"}[tag]
        return self.mj.mj_id2name(self.m, getattr(self.mj.mjtObj, obj), i) or ""

    def where(self, tag: str, i: int) -> tuple[str, int]:
        name = self.name(tag, i)
        return self.lines.get((tag, name)) or (self.path, self.spec_lines.get((tag, i), 0))

    def claim(self, name: str, tag: str, i: int, what: str) -> str:
        """El nombre del marco: el suyo, o con su clase al final si otro ya lo tiene."""
        file, line = self.where(tag, i)
        _check_slash(name, file, line, what)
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

    def pose(self, kind: str, i: int):
        x, y, z = (float(v) for v in getattr(self.m, f"{kind}_pos")[i])
        w, qx, qy, qz = (float(v) for v in getattr(self.m, f"{kind}_quat")[i])       # MuJoCo pone w primero
        return (x, y, z), _unit((qx, qy, qz, w))

    def read(self) -> Model:
        m = self.m
        for i in range(m.nbody):
            self.body(i)
        one_number = (self.mj.mjtJoint.mjJNT_HINGE, self.mj.mjtJoint.mjJNT_SLIDE)
        joints = [self.name("joint", j) for j in range(m.njnt) if int(m.jnt_type[j]) in one_number]
        cameras = []
        for i in range(m.ncam):
            if self.name("camera", i):
                cameras.append((i, self.claim(self.name("camera", i), "camera", i, "la cámara")))
        for i, name in cameras:
            moving = int(m.cam_mode[i]) != self.mj.mjtCamLight.mjCAMLIGHT_FIXED
            self.attached("camera", "cam", i, name, f"la cámara se mueve sola (mode = {self.camera_mode(i)}). "
                          f"{_write_frame(name)}, o ponle mode=\"fixed\"" if moving else "")
            file, line = self.where("camera", i)
            optical = self.claim(self.name("camera", i) + "_optical", "camera", i, "el marco óptico")
            self.frames.append(Frame(optical, name, FIXED, _CERO, _MEDIA_VUELTA_X, file=file, line=line))
        for i in range(m.nsite):
            if self.name("site", i):
                self.attached("site", "site", i, self.claim(self.name("site", i), "site", i, "el site"))
        self.note_unnamed()
        return Model(self.path, "mjcf", tuple(self.frames), tuple(filter(None, joints)), tuple(self.notes))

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

    def attached(self, tag: str, kind: str, i: int, name: str, problem: str = "") -> None:
        """El marco de algo que va fijo a un cuerpo (una cámara o un site)."""
        parent, at, lost = self.anchor[int(getattr(self.m, f"{kind}_bodyid")[i])]
        file, line = self.where(tag, i)
        if problem := (lost and f"{lost}. Ponle name a ese cuerpo") or problem:
            self.frames.append(_unsupported(name, parent, problem, file, line))
        else:
            self.frames.append(Frame(name, parent, FIXED, *_compose(at, self.pose(kind, i)), file=file, line=line))

    def body(self, i: int) -> None:
        m, name = self.m, self.name("body", i)
        file, line = self.where("body", i)
        if i == 0:
            self.taken[name] = "el mundo"
            self.frames.append(Frame(name, "", FIXED, _CERO, _SIN_GIRO, file=self.path))
            self.anchor.append((name, (_CERO, _SIN_GIRO), ""))
            return
        parent, at, lost = self.anchor[int(m.body_parentid[i])]
        fixed = _compose(at, self.pose("body", i))
        first = int(m.body_jntadr[i])
        joints = range(first, first + int(m.body_jntnum[i]))
        mocap = int(m.body_mocapid[i]) >= 0
        if not name:
            if joints or mocap:
                lost = lost or f"cuelga de un cuerpo sin nombre que se mueve ({_donde(file, line)})"
            self.anchor.append((parent, fixed, lost))
            return
        self.claim(name, "body", i, "el cuerpo")
        self.anchor.append((name, (_CERO, _SIN_GIRO), ""))
        if lost:
            frame = _unsupported(name, parent, f"{lost}. Ponle name a ese cuerpo", file, line)
        elif mocap or (len(joints) == 1 and int(m.jnt_type[first]) == self.mj.mjtJoint.mjJNT_FREE):
            frame = Frame(name, parent, FREE, *fixed, file=file, line=line)
        elif not joints:
            frame = Frame(name, parent, FIXED, *fixed, file=file, line=line)
        elif len(joints) > 1:
            which = ", ".join(_q(self.name("joint", j)) for j in joints)
            frame = _unsupported(name, parent, f"el cuerpo tiene {len(joints)} articulaciones ({which}), y un marco se "
                                 f"mueve con una sola. "
                                 f"{_write_frame(name)} (y otro por cada articulación de más), o usa un cuerpo por "
                                 f"articulación en el modelo", file, line)
        else:
            frame = self.jointed(name, parent, fixed, first, file, line)
        self.frames.append(frame)

    def jointed(self, name: str, parent: str, fixed, j: int, file: str, line: int) -> Frame:
        """El marco de un cuerpo con una sola articulación, que no es libre."""
        m, joint = self.m, self.name("joint", j)
        if int(m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_BALL:
            return _unsupported(name, parent, f"la articulación {_q(joint)} es de bola, y un marco se mueve sobre un solo "
                                f"eje. {_write_frame(name)}", file, line)
        if not joint:
            return _unsupported(name, parent, "su articulación no tiene nombre, y el estado de las articulaciones se busca "
                                "por nombre. Ponle name a ese <joint> en el modelo", file, line)
        joint_type = REVOLUTE if int(m.jnt_type[j]) == self.mj.mjtJoint.mjJNT_HINGE else PRISMATIC
        axis = tuple(float(v) + 0.0 for v in m.jnt_axis[j])
        # en MuJoCo, con q = ref el cuerpo está donde dice su pos: ese desfase va en la parte fija
        back = _shift(joint_type, axis, -float(m.qpos0[m.jnt_qposadr[j]]))
        pos = tuple(float(v) for v in m.jnt_pos[j])
        along = sum(p * a for p, a in zip(pos, axis))
        if joint_type == REVOLUTE and math.dist(pos, [along * a for a in axis]) > _FUERA_DEL_EJE:
            # exacto, pero con dos marcos: uno que gira en la articulación y el cuerpo, fijo a él
            hinge = _compose(_compose(fixed, (pos, _SIN_GIRO)), back)
            return _unsupported(
                name, parent, f"la articulación {_q(joint)} no gira en el origen del cuerpo (su pos es {_nums(pos)}), y un "
                f"marco gira en su origen. En el modelo, pon el origen del cuerpo en la articulación; o escribe en "
                f"robot.toml dos [[frame]]: \"{_clean(name)}_eje\" (parent = \"{parent}\", xyz = {_nums(hinge[0])}, "
                f"quat = {_nums(hinge[1])}, joint = \"{_clean(joint)}\", axis = {_nums(axis)}) y \"{_clean(name)}\" "
                f"(parent = \"{_clean(name)}_eje\", xyz = {_nums(-v + 0.0 for v in pos)})", file, line)
        return Frame(name, parent, JOINT, *_compose(fixed, back), joint, joint_type, axis, file=file, line=line)


def _named_lines(path: str) -> dict[tuple[str, str], tuple[str, int]]:
    """{(elemento, nombre): (archivo, línea)} del modelo y de lo que incluye, solo para los errores. Lo que no se
    pueda leer así se queda sin línea: el modelo ya lo leyó MuJoCo."""
    out: dict = {}
    folder = Path(path).parent
    pending, seen = [Path(path)], set()
    while pending:
        file = pending.pop()
        if file in seen:
            continue
        seen.add(file)

        def start(node, file=file):
            if node.tag in ("body", "camera", "site") and node.attrs.get("name"):
                out.setdefault((node.tag, node.attrs["name"]), (str(file), node.line))
            elif node.tag == "include" and node.attrs.get("file"):
                pending.extend(p for p in (folder / node.attrs["file"], file.parent / node.attrs["file"]) if p.is_file())

        try:
            _parse_xml(str(file), file.read_bytes(), start)
        except (ModelError, OSError):
            pass
    return out
