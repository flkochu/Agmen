"""agmen.panel.foxglove_frames — el árbol de marcos, listo para Foxglove (RFC 0013 §3.7 y §3.10).

Funciones puras: ni red, ni hilos, ni reloj. De un /frames que llegó, lo que necesita el canal /tf de Foxglove
(foxglove.FrameTransforms):

    tree = read_tree(payload)              BadTree si no sirve nada; lo que quedó fuera se dice en tree.problems
    tree.fixed_json(t)                     los marcos fijos
    tree.joints_json(topic, position, t)   los que mueve una articulación
    pose_of(kind, row)                     la transformación que trae una Odometry, Pose o Transform

Qué marcos sirven lo decide agmen.frames_tree.checked_tree, y las cuentas son las de agmen.frames_math: lo mismo que
usan agmen frame y agmen run.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import TYPE_CHECKING

from ..run import _clip

if TYPE_CHECKING:            # (al correr se cargan al usarlos: sin marcos, el panel arranca sin ellos)
    from .. import frames_math as fm
    from ..msgs import Frame

# Lo más grande que lee el panel, que además de Foxglove vigila la teleoperación. Un robot de 20 marcos son unos pocos KB.
MAX_TREE_BYTES = 1 << 20
_SHOWN = 5                                 # cuántos nombres lleva un aviso, como mucho


def show(name) -> str:
    """Un nombre que llegó por la red, para un aviso: corto y sin caracteres invisibles."""
    return f"'{_clip(name, 60)}'"


def clip(text, n: int) -> str:
    return _clip(text, n)


def show_some(names: list) -> str:
    more = f" y {len(names) - _SHOWN} más" if len(names) > _SHOWN else ""
    return ", ".join(map(show, names[:_SHOWN])) + more


POSE_KINDS = ("Odometry", "Pose", "Transform")      # los tipos que pueden mover un marco (§3.6)


def pose_of(kind: str, row: dict) -> fm.Rigid:
    """La transformación que trae una fila de Odometry, Pose o Transform. fm.BadSample si no se puede usar: trae NaN o
    infinito, o su cuaternión no mide 1 (§3.7: lo que llega mal no entra)."""
    from .. import frames_math as fm

    if kind == "Transform":
        t, q = row["translation"], row["rotation"]
    else:
        pose = row["pose"] if kind == "Odometry" else row
        t, q = pose["position"], pose["orientation"]
    return fm.rigid(SimpleNamespace(**t), SimpleNamespace(**q))


# ----------------------------------------------------------------------
# JSON de foxglove.FrameTransforms, armado a mano: los nombres ya vienen escritos (head)
# ----------------------------------------------------------------------
def head(parent: str, child: str) -> str:
    return f'"parent_frame_id":{json.dumps(parent)},"child_frame_id":{json.dumps(child)}'


def _place(pose: fm.Rigid) -> str:
    t, q = pose
    return (f'"translation":{{"x":{t[0]!r},"y":{t[1]!r},"z":{t[2]!r}}},'
            f'"rotation":{{"x":{q[0]!r},"y":{q[1]!r},"z":{q[2]!r},"w":{q[3]!r}}}}}')


def _when(t_ns: int) -> str:
    t_ns = max(0, t_ns)
    return f'{{"timestamp":{{"sec":{t_ns // 1_000_000_000},"nsec":{t_ns % 1_000_000_000}}},'


def transform_json(names: str, pose: fm.Rigid, t_ns: int) -> str:
    """Un foxglove.FrameTransform; `names` es head(padre, hijo)."""
    return f"{_when(t_ns)}{names},{_place(pose)}"


def transforms_json(items: list[str]) -> bytes:
    return ('{"transforms":[' + ",".join(items) + "]}").encode()


# ----------------------------------------------------------------------
# El árbol
# ----------------------------------------------------------------------
@dataclass(eq=False)
class Tree:
    """Un FrameTree ya revisado, con lo que hace falta a la mano por topic."""
    frame_of: dict[str, str] = field(default_factory=dict)              # topic → el marco en que se mide
    moved: dict[str, list[tuple[str, str]]] = field(default_factory=dict)     # topic → [(padre, hijo)] de lo que mueve
    joints: dict[str, list[str]] = field(default_factory=dict)          # topic del estado → nombres, en orden
    # topic del estado → lo que mueve: (el marco, cuál articulación del grupo, head)
    joint_frames: dict[str, list[tuple[Frame, int, str]]] = field(default_factory=dict)
    left_out: dict[str, str] = field(default_factory=dict)              # topic → su marco o su [[joints]], si no sirvió
    names: set[str] = field(default_factory=set)                        # los marcos que sirven, con las raíces
    declared: set[str] = field(default_factory=set)                     # todos los que llegaron, también los que no sirven
    fixed: int = 0                                                      # cuántos marcos fijos (sin las raíces)
    problems: list[str] = field(default_factory=list)                   # qué quedó fuera y por qué, una frase cada uno
    _fixed_parts: list[str] = field(default_factory=list)

    @property
    def movers(self) -> set[str]:
        """Los topics que mueven algún marco."""
        return {*self.moved, *self.joint_frames}

    @property
    def has_transforms(self) -> bool:
        """¿Hay algo que mandar por /tf? (un árbol con puras raíces, no)."""
        return bool(self.fixed or self.moved or self.joint_frames)

    def fixed_json(self, t_ns: int) -> bytes:
        """Los marcos fijos, como foxglove.FrameTransforms."""
        when = _when(t_ns)
        return transforms_json([when + p for p in self._fixed_parts])

    def joints_json(self, topic: str, position: list, t_ns: int) -> tuple[list[str], list[str]]:
        """Los marcos que mueve el estado de `topic`, con sus N posiciones. Devuelve sus transformaciones en JSON
        y las articulaciones sin posición (NaN o infinito): sus marcos no se mandan."""
        from .. import frames_math as fm

        out, missing = [], []
        for f, index, names in self.joint_frames.get(topic, ()):
            try:
                out.append(transform_json(names, fm.parent_from_frame(f, position[index]), t_ns))
            except fm.BadSample:
                missing.append(f.joint)
        return out, missing


def read_tree(payload: bytes) -> Tree:
    """El payload de un /frames → Tree. BadTree si no sirve nada; lo que no sirve queda fuera y se dice en `problems`."""
    from .. import frames_math as fm
    from ..frames_tree import BadTree, checked_tree
    from ..msgs import FrameTree

    if len(payload) > MAX_TREE_BYTES:
        raise BadTree(f"mide {len(payload)} bytes (el máximo es {MAX_TREE_BYTES})")
    checked, problems = checked_tree(payload)
    math = fm.Tree(checked)
    tree = Tree(frame_of={t.topic: t.frame for t in checked.topics},
                joints={g.state: g.names for g in checked.joints if g.state}, problems=problems)
    tree.names = {f.name for f in checked.frames}
    tree.declared = tree.names
    lost = []
    for f in checked.frames:
        if not f.parent:
            continue                       # una raíz: no hay respecto a qué ponerla
        names = head(f.parent, f.name)
        if f.kind == fm.FIXED:
            tree.fixed += 1
            tree._fixed_parts.append(f"{names},{_place(fm.parent_from_frame(f))}")
        elif f.kind == fm.TOPIC:
            tree.moved.setdefault(f.topic, []).append((f.parent, f.name))
        else:
            try:
                state = math.topic_of(f)
            except fm.FrameError:
                lost.append(f.name)
            else:
                tree.joint_frames.setdefault(state, []).append((f, math.joints[f.joint][1], names))
    if lost:
        problems.append(f"no mando a Foxglove los marcos {show_some(lost)}: nadie dice dónde están sus articulaciones "
                        f"(no están en ningún [[joints]] con state)")
    if problems:                           # los topics que nombraban algo de lo que quedó fuera
        sent = FrameTree.decode_payload(payload)
        tree.declared = {f.name for f in sent.frames}
        pairs = [(f.topic, f.name) for f in sent.frames if f.kind == fm.TOPIC and f.topic not in tree.moved]
        pairs += [(t.topic, t.frame) for t in sent.topics if t.topic not in tree.frame_of]
        pairs += [(g.state, g.name) for g in sent.joints if g.state not in tree.joints]
        for topic, name in pairs:
            tree.left_out.setdefault(topic, name)
    return tree
