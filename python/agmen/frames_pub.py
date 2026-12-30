"""agmen.frames_pub — publicar el árbol de marcos en /frames (RFC 0013 §3.7).

Lo usan `agmen run` y `agmen frame publish`. El árbol sale al empezar, una vez por segundo y en cuanto aparece un
suscriptor nuevo: quien llega tarde lo tiene enseguida.

El ritmo es de pared, no del reloj de Agmen: el árbol no es un dato que ocurra en un instante, y con la simulación en
pausa también hay quien llega y lo necesita. La hora que lleva cada mensaje sí es la del reloj de Agmen (regla 5).

`plan` decide qué hace agmen run: con --play, si la grabación trae /frames, manda ese y no se publica otro.
"""

from __future__ import annotations

import threading
import time

from . import hub as hubmod
from . import hubproto as hp
from . import _mcap, schema, wire
from .frames_tree import BadTree, checked_tree, frame_tree, tree_diff
from .msgs import FrameTree
from .pubsub import Publisher, hub_address

TOPIC = "/frames"
EVERY_S = 1.0          # cada cuánto sale el árbol, aunque nada cambie
POLL_S = 0.1           # cada cuánto se mira si hay un suscriptor nuevo
CHECK_S = 5.0          # cada cuánto se mira si alguien más publica /frames (y se reintenta tras un error)
ALIVE_S = 1.6          # un endpoint que latió hace más que esto ya se fue, aunque el hub todavía lo tenga (late cada 1 s)
DIFFERENCES = 6        # cuántas diferencias se dicen, como mucho


def publishers(timeout: float = 0.5, but: str = "", alive: float = ALIVE_S) -> list[dict]:
    """Quién publica /frames ahora, según el hub (sus líneas `ep`), menos el endpoint `but`. `alive`: cuántos segundos
    puede tener su último latido. ConnectionError sin hub."""
    return [f for op, f in hubmod.query(hub_address(), timeout=timeout, say=None)
            if op == "ep" and f.get("kind") == "pub" and f.get("topic") == TOPIC and f.get("id") != but
            and float(f.get("age", 0)) <= alive]


def who(e: dict) -> str:
    """'agmen run' (pid 123, de la computadora 'robot')"""
    name, machine = (hubmod._cut(hubmod._clean(e.get(k, "")), hubmod.NODE_SHOWN) for k in ("node", "machine"))
    return f"'{name or '?'}' (pid {e.get('pid', '?')}" + (f", de la computadora '{machine}')" if machine else ")")


class FramesPublisher:
    """Publica un FrameTree en /frames desde un hilo propio, hasta close(). `say`: a dónde van los avisos."""

    def __init__(self, tree: FrameTree, say=print) -> None:
        self.tree, self.say = tree, say
        self._stop = threading.Event()
        self._told: set = set()
        self._thread = threading.Thread(target=self._run, name="agmen-frames", daemon=True)

    def start(self) -> "FramesPublisher":
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(3.0)

    def _say_once(self, key, text: str) -> None:
        if key not in self._told:
            self._told.add(key)
            self.say(text)

    def _run(self) -> None:
        pub = None
        try:
            while not self._stop.is_set():
                try:
                    if pub is None:
                        pub = Publisher(FrameTree, TOPIC)
                    self._publish(pub)
                    return
                except (wire.WireError, hp.ProtocolError, OSError) as e:
                    self._say_once(str(e), f"⚠ no puedo publicar los marcos en {TOPIC}: {e}. Lo sigo intentando")
                if pub is not None:
                    pub.close()
                    pub = None
                self._stop.wait(CHECK_S)
        finally:
            if pub is not None:
                pub.close()

    def _publish(self, pub) -> None:
        refresh = getattr(pub, "_beat", None) or pub._drain_locked   # lee lo que mandó el hub: quién escucha
        own = f"{pub.source_id:016x}"
        subscribers, sent, checked = 0, None, time.monotonic() - CHECK_S + 1.0
        while not self._stop.is_set():
            refresh()
            now, before, subscribers = time.monotonic(), subscribers, pub.subscribers
            if sent is None or now - sent >= EVERY_S or subscribers > before:
                pub.publish(self.tree)
                sent = now
            if now - checked >= CHECK_S:
                checked = now
                self._check_others(own)
            self._stop.wait(POLL_S)

    def _check_others(self, own: str) -> None:
        try:
            others = publishers(but=own)
        except (ConnectionError, OSError, hp.ProtocolError):
            return                           # el hub no contesta: ya lo dice quien lo cuida
        for e in others:
            self._say_once(("otro", e["id"]), f"⚠ {who(e)} también publica {TOPIC}: quien pregunte por los marcos puede "
                                              f"recibir su árbol o el de aquí. Deja uno solo: cierra el otro agmen run o "
                                              f"agmen frame publish")


# --- agmen run --play -------------------------------------------------------------------------------------------

def recorded_trees(player) -> tuple[list[FrameTree], str]:
    """Los árboles distintos que trae la grabación en /frames, revisados (frames_tree.checked_tree), y qué no sirve ("" si
    todo está bien)."""
    ids, problem = set(), ""
    for c in player.reader.channels.values():
        if c.topic != TOPIC:
            continue
        s = player.reader.schemas.get(c.schema_id)
        try:
            if s is not None and c.message_encoding == "agmen" and \
                    schema.Layout(s.data.decode()).schema_id == FrameTree.SCHEMA_ID:
                ids.add(c.id)
                continue
        except (schema.SchemaError, UnicodeDecodeError):
            pass
        problem = "no es el FrameTree de esta versión de Agmen"
    read: set[bytes] = set()
    trees: dict[int, FrameTree] = {}         # por version
    try:
        for m in _mcap.indexed_messages(player.reader, TOPIC) if ids else ():
            if m.channel.id not in ids:
                continue
            data = bytes(m.data)
            try:
                payload = bytes(wire.parse(data)[1])
                if payload in read:
                    continue
                read.add(payload)
                tree, bad = checked_tree(payload)
                trees.setdefault(tree.version, tree)
                if bad:
                    problem = f"trae cosas que no sirven ({'; '.join(bad[:3])}{'; …' if len(bad) > 3 else ''})"
            except (wire.WireError, BadTree) as e:
                problem = f"trae un mensaje que no sirve ({e})"
    except (_mcap.McapError, OSError) as e:
        problem = f"no se puede leer completo ({e})"
    return list(trees.values()), problem or ("" if trees else "no trae ningún mensaje")


def _list(differences: list[str]) -> str:
    more = len(differences) - DIFFERENCES
    return "; ".join(differences[:DIFFERENCES]) + (f"; y {more} más" if more > 0 else "")


def plan(config, player=None, trees=None) -> tuple[FrameTree | None, list[str]]:
    """El árbol que publica agmen run (o None) y lo que hay que decir. `player`: el de --play. `trees`: lo que dio
    recorded_trees(player), si ya se leyó. Si ningún /frames de la grabación sirve, player deja de reproducirlo: nunca
    hay dos que publiquen /frames."""
    tree, lines = _plan(config, frame_tree(config), player, trees)
    if tree is not None:
        try:
            checked_tree(tree)
        except BadTree as e:
            return None, [*lines, f"⚠ no publico los marcos en /frames: el árbol de robot.toml {e}"]
    return tree, lines


def _plan(config, tree, player, trees) -> tuple[FrameTree | None, list[str]]:
    if not config.hub:
        return None, (["⚠ sin hub ([hub] enabled = false) no hay topics: los marcos de robot.toml no se publican en "
                       "/frames y nadie los puede consultar. Quita esa línea para tenerlos"] if config.frames else [])
    if player is None:
        return tree, []
    if not player.has_topic(TOPIC):
        return tree, ["la grabación no trae /frames: publico el árbol de robot.toml"] if tree is not None else []
    replayed = TOPIC in player.topics
    recorded, problem = trees if trees is not None else recorded_trees(player)
    if not recorded:
        player.skip(TOPIC)
        what = "publico el árbol de robot.toml" if tree is not None else "robot.toml no declara marcos ni articulaciones"
        return tree, [f"⚠ el /frames de la grabación no sirve: {problem}. {what[0].upper()}{what[1:]}"] \
            if replayed or tree is not None else []
    lines = [f"⚠ el /frames de la grabación {problem}: uso lo demás"] if problem else []
    if tree is None:
        if replayed:
            lines.append(f"marcos: los de la grabación ({_count(recorded[-1])}); robot.toml no declara ninguno")
        return None, lines
    differences = next((d for d in (tree_diff(r, tree, elsewhere=config.elsewhere, profile=config.profile)
                                 for r in recorded) if d), [])
    several = f" (trae {len(recorded)} árboles distintos: digo el primero que cambia)" if len(recorded) > 1 else ""
    if replayed:
        lines.append(f"⚠ manda el /frames de la grabación{several}, y es distinto del robot.toml de hoy: "
                     f"{_list(differences)}" if differences else
                     "marcos: manda el /frames de la grabación, igual al de robot.toml")
        return None, lines
    if differences:
        # Si cambiaron las articulaciones, sus topics no se reproducen (play_names.check): con el árbol grabado, los de
        # hoy se leerían en el orden de ese día. Entonces no se sugiere.
        same = all({tuple(g.names) for g in r.joints} == {tuple(g.names) for g in tree.joints} for r in recorded)
        lines.append(f"⚠ publico el árbol de robot.toml, porque --play-topic no incluye /frames, y es distinto del de la "
                     f"grabación{several}: {_list(differences)}"
                     + (". Para usar el de la grabación agrega --play-topic /frames" if same else ""))
    return tree, lines


def _count(tree: FrameTree) -> str:
    n, j = len(tree.frames), sum(len(g.names) for g in tree.joints)
    parts = [f"{n} marco{'' if n == 1 else 's'}"] if n else []
    if j:
        parts.append(f"{j} articulaci{'ón' if j == 1 else 'ones'}")
    return ", ".join(parts) or "vacío"
