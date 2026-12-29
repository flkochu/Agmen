"""agmen.play_names — agmen run --play: ¿la grabación trae las articulaciones en el orden de robot.toml? (RFC 0013 §5.2)

Los mensajes grabados son números en el orden de ese día. Si hoy robot.toml dice otra lista, declararla sería falso y
cada nodo leería los números en otra articulación, sin que nadie lo note. Por eso agmen run no arranca y dice cómo seguir.

Se compara por topic, en los que se van a reproducir, con la lista que trae cada /frames de la grabación. Si /frames
también se va a reproducir, en todos los que nombra: quien lo escucha usaría la lista de ese día con los números de hoy.
El número de articulaciones se compara siempre: lo dice el tipo grabado. Un grupo de más o de menos no impide arrancar.
"""

from __future__ import annotations

from collections.abc import Sequence

from . import hubproto as hp
from ._shell import option, shell_command

NAMES_MAX = 64          # nombres de cada lista que se muestran, como mucho
TOPICS_MAX = 12         # --play-topic que se escriben en el comando sugerido, como mucho


def recorded_names(trees) -> dict[str, list[tuple[str, ...]]]:
    """{topic: las listas distintas que tuvo}, en orden, de todos los /frames de la grabación. Las que no son una lista
    de nombres válida no cuentan."""
    out: dict[str, list[tuple[str, ...]]] = {}
    for tree in trees:
        for group in tree.joints:
            try:
                names = hp.check_joint_names(group.names)
            except hp.ProtocolError:
                continue
            for topic in (group.state, group.command):
                if topic and names not in out.setdefault(topic, []):
                    out[topic].append(names)
    return out


def check(config, player, trees, archivo: str, options: Sequence[str] = ()) -> list[str]:
    """Compara las listas de los topics que `player` va a reproducir (y las de /frames, si es uno de ellos). ValueError, con las dos listas y qué hacer, si
    alguna es distinta. Si no, deja en player.names la lista que declara cada topic y devuelve lo que hay que decir.
    `trees`: los FrameTree de la grabación (frames_pub.recorded_trees). `options`: las demás opciones que escribió quien
    corre agmen run (--skip, --profile...), para que el comando que se sugiere las conserve."""
    from .run import joint_names_table

    today, recorded = joint_names_table(config), recorded_names(trees)
    commands = {j.name: j.command or j.state for j in config.joints}
    inputs = {e.topic: commands.get(e.group, "") for e in config.inherited}      # entrada de [[mux]] → el command de su lista
    counts: dict[str, set[int]] = {}
    for cid, text in player.schema_texts.items():
        n = hp.schema_joint_count(text)
        if n is not None:
            counts.setdefault(player.reader.channels[cid].topic, set()).add(n)

    problems: dict[tuple, list[str]] = {}    # (la lista grabada o el número, la de hoy, ¿cambia a media?) → topics
    lines = []
    for topic in player.topics:
        lists = recorded.get(topic) or recorded.get(inputs.get(topic, "")) or []
        if topic not in today:
            if not lists:
                continue
            if len(lists) > 1:
                lines.append(f"⚠ '{topic}' no está en [[joints]] de robot.toml, y en la grabación su lista de "
                             f"articulaciones cambia a la mitad: lo reproduzco sin declarar ninguna")
            elif counts.get(topic) == {len(lists[0])}:
                player.names[topic] = lists[0]
                player.checked_names.add(topic)
                lines.append(f"'{topic}' ya no está en [[joints]] de robot.toml: lo reproduzco declarando la lista de la "
                             f"grabación ({_short(lists[0])})")
            continue
        names = tuple(today[topic])
        other = next((x for x in lists if x != names), None)
        wrong = next((n for n in sorted(counts.get(topic, ())) if n != len(names)), None)
        if other is not None:
            problems.setdefault((other, names, len(lists) > 1), []).append(topic)
        elif wrong is not None:
            problems.setdefault((wrong, names, False), []).append(topic)
        elif lists:
            player.checked_names.add(topic)
    only_tree = set()                        # lo que solo está en /frames: esos topics no se reproducen
    if "/frames" in player.topics:           # el árbol grabado manda en todos los nodos, también para lo que no se reproduce
        for topic, lists in recorded.items():
            other = next((x for x in lists if topic in today and x != tuple(today[topic])), None)
            if topic not in player.topics and other is not None:
                key = other, tuple(today[topic]), len(lists) > 1
                if key not in problems or key in only_tree:      # (la misma lista en un topic que sí va: ya se dice)
                    problems.setdefault(key, []).append(topic)
                    only_tree.add(key)
    if problems:
        raise ValueError(_error(problems, only_tree, player, archivo, options))
    return lines


def _short(names) -> str:
    from .hub import _names_hint

    return _names_hint(names)


def _all(names) -> str:
    more = len(names) - NAMES_MAX
    return ", ".join(names[:NAMES_MAX]) + (f" y {more} más" if more > 0 else "")


def _difference(a: tuple[str, ...], b: tuple[str, ...]) -> str:
    k = next((i for i, (x, y) in enumerate(zip(a, b, strict=False)) if x != y), min(len(a), len(b)))
    here, there = (f"'{x[k]}'" if k < len(x) else "ninguna" for x in (a, b))
    return f"la primera diferencia es la articulación {k + 1}: {here} en la grabación, {there} en robot.toml"


def _error(problems, only_tree, player, archivo: str, options: Sequence[str]) -> str:
    out, bad = [], set()
    for (old, names, changes), topics in problems.items():
        bad.update(topics)
        shown = ", ".join(f"'{t}'" for t in topics)
        if isinstance(old, int):
            out += [f"{shown}: se grabó con {old} articulaci{'ón' if old == 1 else 'ones'} y robot.toml dice {len(names)}",
                    f"    en robot.toml:   {_all(names)}"]
            continue
        out += [(f"{shown}: el /frames de la grabación trae otra lista de articulaciones que robot.toml, y quien lo "
                 f"escuche usaría esa" if (old, names, changes) in only_tree else
                 f"{shown}: se grabó con otra lista de articulaciones que la de robot.toml")
                + (" (y la lista cambia a media grabación)" if changes else ""),
                f"    en la grabación: {_all(old)}", f"    en robot.toml:   {_all(names)}",
                f"    {_difference(old, names)}"]
    attached = next((a.name for a in player.reader.attachments if a.name.endswith(".toml")), None)
    how = (f" (viene adjunto en la grabación: agmen.Recording({player.path!r}).attachments[{attached!r}], en Python)"
           if attached else "")
    # Sin /frames: el árbol grabado trae la lista de ese día, y con los nodos de hoy manda el de robot.toml.
    rest = [t for t in player.topics if t not in bad and t != "/frames"]
    todo = [f"  - corrige robot.toml, o usa el del día en que se grabó{how}"]
    if rest and len(rest) <= TOPICS_MAX:
        todo.append("  - o reproduce solo lo demás, con los marcos de robot.toml: "
                    + shell_command("agmen", "run", archivo, *options, *option("--play", player.path),
                                    *(x for t in rest for x in ("--play-topic", t))))
    elif rest:
        todo.append(f"  - o reproduce solo lo demás: un --play-topic por cada topic que quieras, sin {', '.join(sorted(bad))} "
                    f"ni /frames (así valen los marcos de robot.toml)")
    return "\n".join(["la grabación y robot.toml no tienen las mismas articulaciones, y cada número le llegaría a otra. No "
                      "arranco nada.", *(f"  {x}" for x in out), "  Qué hacer:", *(f"  {x}" for x in todo)])
