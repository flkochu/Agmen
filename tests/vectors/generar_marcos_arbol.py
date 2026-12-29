"""Genera tests/vectors/marcos_arbol.json: árboles de marcos que llegaron por /frames, buenos y malos, y qué se usa de cada uno.

    python tests/vectors/generar_marcos_arbol.py            # escribe el archivo de al lado
    python tests/vectors/generar_marcos_arbol.py --check    # solo dice si está al día

Un /frames lo pudo publicar cualquiera, así que las tres bibliotecas de marcos (Python, C++ y JavaScript) lo revisan antes de
usarlo, con las mismas reglas (RFC 0013 §5.2) y los mismos textos. Los árboles están escritos aquí a mano; las respuestas salen
de `agmen.frames_tree.checked_tree`, que tiene sus propias pruebas (python/test_frames_publicar.py), con los bytes del mensaje,
como llega de la red. Un `kind` o un `joint_type` que no existe tira el árbol entero (§5.4), también donde quien lee los bytes
no lo revisa.

El formato: {"casos": [caso, ...]}, y cada caso lleva:

    "nombre"
    "tree"      los campos de FrameTree, como en marcos_consulta.json: un campo que falta vale 0, "" o [] (y rotation,
                [0, 0, 0, 1]); un número puede ser null (NaN), "inf" o "-inf"
    "veces"     a veces: {"frames": 2001} = esa lista es su único elemento, repetido 2001 veces

y lo que debe salir. Si no se usa nada (sigue valiendo el árbol anterior), solo:

    "error"     el texto del error

Y si no:

    "frames"    los nombres de los marcos que quedan, en orden. Un marco que queda no cambia
    "joints"    los grupos que quedan: [nombre, cuántos kp, cuántos kd]
    "topics"    los topics que quedan
    "problems"  qué quedó fuera y por qué: los textos, en orden
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python"))

from agmen import msgs
from agmen.frames_tree import LIST_MAX, BadTree, checked_tree

OUT = Path(__file__).with_name("marcos_arbol.json")
FIXED, TOPIC, JOINT = 0, 1, 2
NAN, INF = math.nan, math.inf


# --- Los árboles ------------------------------------------------------------------------------------------------

def fijo(name: str, parent: str = "r", x: float = 0.0, **mas) -> dict:
    return {"name": name, "parent": parent, "kind": FIXED, **({"translation": [x, 0.0, 0.0]} if x else {}), **mas}


def por_topic(name: str, topic: str, parent: str = "r", **mas) -> dict:
    return {"name": name, "parent": parent, "kind": TOPIC, "topic": topic, **mas}


def por_joint(name: str, joint: str, parent: str = "r", **mas) -> dict:
    return {"name": name, "parent": parent, "kind": JOINT, "joint": joint, "axis": [0.0, 0.0, 1.0], **mas}


def grupo(name: str = "g", state: str = "/s", names=("j",), command: str = "", **mas) -> dict:
    return {"name": name, "state": state, "command": command, "names": list(names), **mas}


RAIZ = {"name": "r", "parent": "", "kind": FIXED}
ROBOT = {"frames": [RAIZ, por_topic("odom", "/localizacion", hold_ms=1500), por_topic("base_link", "/odom", "odom"),
                    fijo("laser", "base_link", 0.1, rotation=[0.0, 0.0, 0.6, 0.8]), por_joint("cadera", "FR_hip", "base_link"),
                    por_joint("dedo", "pinza/dedo.1", "cadera", joint_type=1, translation=[0.0, 0.0, -0.2]),
                    {"name": "mesa", "parent": "", "kind": FIXED}, fijo("cámara", "base_link"), fijo("la taza", "mesa")],
         "joints": [grupo("patas", "/patas/estado", ["FR_hip", "FR_calf"], "/patas/comando", kp=[20.0, 20.0], kd=[0.5, 0.5]),
                    grupo("pinza", "", ["pinza/dedo.1"], "/pinza")],
         "topics": [{"topic": "/laser", "frame": "laser"}, {"topic": "/imu", "frame": "base_link"}]}


def casos():
    """(nombre, árbol) o (nombre, árbol, veces)."""
    def con(nombre, *frames, joints=(), topics=()):
        return nombre, {"frames": [RAIZ, *frames], **({"joints": list(joints)} if joints else {}),
                        **({"topics": [{"topic": t, "frame": f} for t, f in topics]} if topics else {})}

    yield "un robot completo: todo sirve", ROBOT
    yield "vacío", {"frames": []}
    yield con("un marco repetido: ninguno de los dos, ni lo que cuelga de él", fijo("a", x=1.0), fijo("a", x=9.0), fijo("b", "a"),
              fijo("c", "b"), fijo("d"))
    yield "la raíz repetida", {"frames": [RAIZ, RAIZ, fijo("a")]}
    yield "una raíz que dice dónde está", {"frames": [fijo("r", "", 5.0), fijo("a"), {"name": "s", "parent": "", "kind": FIXED}]}
    yield "una raíz girada", {"frames": [fijo("r", "", rotation=[0.0, 0.0, 1.0, 0.0]), fijo("a")]}
    yield con("una raíz que se mueve", por_topic("a", "/x", ""), por_joint("b", "j", ""), joints=[grupo()])
    yield con("un topic y además una parte fija", por_topic("a", "/x", translation=[5.0, 0.0, 0.0]),
              por_topic("b", "/y", rotation=[1.0, 0.0, 0.0, 0.0]), fijo("c", "a"))
    yield con("un topic que es una dirección, o que no se puede escribir así",
              *(por_topic(f"a{i}", t) for i, t in enumerate(("0.0.0.0:7999", "tcp://10.0.0.9:5000", "", "odom", "*", "/a b", "/", "/a/",
                                                             "/a\n", "//a", "/á"))))
    yield con("un topic muy largo que no se puede escribir así", por_topic("a", "x" * 400))
    yield con("un topic de Agmen", *(por_topic(f"a{i}", t) for i, t in enumerate(("/frames", "/clock", "/tf", "/mux/m"))),
              por_topic("b", "/muxes"), por_topic("c", "/tf_mia"))
    yield con("un topic que trae articulaciones, aunque su grupo no sirva", por_topic("a", "/s"), por_topic("b", "/c"),
              por_topic("c", "/z"), joints=[grupo(command="/c"), grupo("malo", "/z", [])])
    yield con("dos marcos del mismo topic sí se puede", por_topic("a", "/x"), por_topic("b", "/x"))

    # quién cuelga de quién
    yield con("su padre no está", fijo("a", "zz"), fijo("b", "a"), fijo("c", "b"), fijo("d"))
    yield con("un ciclo de tres, uno que cuelga de él, y uno que cuelga de sí mismo", fijo("a", "c"), fijo("b", "a"), fijo("c", "b"),
              fijo("d", "a"), fijo("e", "e"))
    yield con("un marco malo dentro del ciclo", fijo("a", "b", rotation=[0.0, 0.0, 0.0, 0.0]), fijo("b", "a"), fijo("c", "b"))
    yield "sin raíz", {"frames": [fijo("a", "b"), fijo("b", "a")]}
    yield con("caen muchos hijos: se nombran seis", fijo("a", "zz"), *(fijo(f"h{i}", "a") for i in range(4)),
              *(fijo(f"n{i}", "h1") for i in range(5)), fijo("bien"))
    yield con("un malo que cuelga de otro malo se dice aparte, con lo suyo", fijo("a", "zz"), fijo("b", "a"),
              fijo("c", "b", rotation=[0.0, 0.0, 0.0, 0.0]), fijo("d", "c"), fijo("e", "a"))
    yield con("un hermano malo no se lleva a los demás", fijo("a", x=1.0), fijo("b", "b", 9.0))
    yield con("muchos en un ciclo", *(fijo(f"m{i}", f"m{(i + 1) % 9}") for i in range(9)))
    yield con("más de doce problemas: los demás se cuentan", *(fijo(f"m{i}", f"no{i}") for i in range(20)))
    yield con("trece problemas", *(fijo(f"m{i}", f"no{i}") for i in range(13)))
    yield con("doce problemas", *(fijo(f"m{i}", f"no{i}") for i in range(12)))

    # los números
    yield con("NaN o infinito", fijo("a", translation=[NAN, 0.0, 0.0]), fijo("b", translation=[0.0, INF, 0.0]),
              fijo("c", rotation=[0.0, 0.0, NAN, 1.0]), fijo("d", rotation=[0.0, 0.0, 0.0, -INF]), por_joint("e", "j", translation=[0.0, 0.0, NAN]),
              joints=[grupo()])
    yield con("un cuaternión que no mide 1", *(fijo(f"a{i}", rotation=q) for i, q in enumerate((
        [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 2.0], [0.0, 0.0, 0.0, 1.0011], [0.0, 0.0, 0.0, 0.9989], [1.0, 1.0, 1.0, 1.0],
        [0.1, 0.2, 0.3, 0.4], [1e-9, 0.0, 0.0, 0.0], [1e200, 1e200, 0.0, 0.0], [0.0, 0.0, 1234567.0, 0.0]))))
    yield con("un cuaternión que mide casi 1 sí se puede", fijo("a", rotation=[0.0, 0.0, 0.0, 1.0009]),
              fijo("b", rotation=[0.0, 0.0, 0.0, -1.0]), por_topic("c", "/x", rotation=[0.0, 0.0, 0.0, 1.0009]))
    yield con("en un topic, el giro contrario no es «sin girar»", por_topic("a", "/x", rotation=[0.0, 0.0, 0.0, -1.0]))
    yield con("un cero con signo es un cero", por_topic("a", "/x", translation=[-0.0, 0.0, 0.0], rotation=[-0.0, 0.0, 0.0, 1.0]))
    yield con("un eje que no sirve", *(por_joint(f"a{i}", "j", axis=e) for i, e in enumerate((
        [0.0, 0.0, 0.0], [NAN, 0.0, 1.0], [0.0, -INF, 0.5], [-0.0, 0.0, 0.0], [1e-300, 0.0, INF]))), por_joint("b", "j", axis=[0.0, 3.0, 4.0]),
              por_joint("c", "j", axis=[1e-300, 0.0, 0.0]), joints=[grupo()])
    # De otra versión de Agmen: no se usa nada, ni los marcos que sí se entienden
    yield con("un kind que no existe", fijo("a"), fijo("b", kind=3), fijo("c"))
    yield con("un joint_type que no existe", fijo("a"), por_joint("b", "j", joint_type=2), joints=[grupo()])
    yield con("un joint_type que no existe, en un marco fijo", fijo("a", joint_type=255))
    yield con("los dos, en marcos distintos: se dice el primero", fijo("a", joint_type=7), fijo("b", kind=9))
    yield con("los dos en el mismo marco: se dice kind", fijo("a", kind=255, joint_type=7), fijo("b", kind=9))
    yield con("lo que no le toca a ese kind no se revisa", fijo("a", topic="0.0.0.0:1", joint="a b"),
              fijo("b", axis=[NAN, 0.0, 0.0]), por_topic("c", "/x", axis=[INF, 0.0, 0.0], joint=""), por_joint("d", "j", topic="odom"),
              joints=[grupo()])

    # los nombres
    yield "un marco sin nombre", {"frames": [RAIZ, fijo("", x=3.0), {"name": "", "parent": "", "kind": FIXED}]}
    yield con("nombres de espacios", *(fijo(n) for n in (" ", "   ", "\t\n", "\x1f", "\x85", "\u3000", "\xa0", "\u2028")))
    yield con("nombres con algo que no se ve", *(fijo(n) for n in ("a\x1b[2J\n", "a\x00b", "a\tb", "a\u200bb", "\ufeffa", "a\xa0b", "a\xadb",
                                                                   "\ufeff", "a\u202eb", "\U000e0001x", "a\\\n")))
    yield con("y con comillas adentro", *(fijo(n) for n in ("it's\n", 'di "sí"\n', "it's \"así\"\n", "l'/\"x")))
    yield con("un espacio al principio o al final", fijo(" a"), fijo("a "), fijo("it's "), fijo("a b"), fijo('"a" '))
    yield con("nombres con /", fijo("robot1/base"), fijo("/base"), fijo("/"), fijo("//"), fijo("/a/b/"), fijo("a" * 100 + "/" + "b" * 100),
              fijo("/ /"))
    yield con("un nombre de 200 letras sí se puede, y uno de 201 no", fijo("a" * 200), fijo("b", "a" * 200), fijo("ñ" * 200), fijo("🤖" * 200),
              fijo("c" * 201), fijo("d", "c" * 201), fijo("ñ" * 201), fijo("🤖" * 201), fijo(" " * 201), fijo("e/" * 101), fijo("\n" * 201 + "a"))
    yield con("lo que sobra se acorta en el texto", fijo("a" * 200, "zz"), fijo("b" * 200, "a" * 200), fijo("c", "d" * 201),
              fijo("🤖" * 41, "zz"), fijo("🦾" * 40, "zz"))
    yield con("la tilde en un carácter aparte", fijo("cámara"), fijo("ca\u0301mara"), fijo("brazo", "ca\u0301mara"), fijo("n\u0303" * 60),
              fijo("\u212b"), fijo("\u1100\u1161"), fijo("🤖e\u0301"))
    yield con("nombres que JavaScript usa por dentro", fijo("__proto__"), fijo("constructor", "__proto__"), fijo("toString", "constructor"),
              fijo("hasOwnProperty", "valueOf"), por_joint("x", "__proto__"), por_joint("y", "constructor"),
              joints=[grupo("__proto__", "/s", ["__proto__", "constructor"]), grupo("toString", "/t", ["valueOf"])],
              topics=[("/__proto__", "__proto__"), ("/constructor", "hasOwnProperty")])
    yield con("nombres de otros alfabetos", fijo("рука"), fijo("手"), fijo("🤖"), fijo("ﬁn"), fijo("Ａ"), fijo("naïve"))

    # las articulaciones
    yield con("el nombre de su articulación", *(por_joint(f"a{i}", n) for i, n in enumerate((
        "", "a b", "a,b", "a=b", "a\nb", "a\x7f", "a\u200bb", "á", "-a", ".a", "/a", ":a"))), por_joint("b", "x" * 64), por_joint("c", "3/_.-:A"))
    yield con("más nombres de articulación", *(por_joint(f"a{i}", n) for i, n in enumerate((
        "x" * 65, "it's", "\u0301", "🤖", "\U000e0001", "a\xa0", "😀😀", "__proto__ ", "a\u0600", "\ufdd0", "\ue0ff", "a\U000e0100"))))
    yield con("un topic con un cero adentro: el aviso sale entero", por_topic("a", "/a\x00b"), topics=[("/c\x00", "a")])
    yield con("en ningún grupo: se queda, y la consulta dirá que no hay datos", por_joint("a", "k"), joints=[grupo()])
    yield con("en dos grupos: no se sabe cuál lo mueve", por_joint("a", "j"), por_joint("b", "k"), fijo("c", "a"),
              joints=[grupo("g1", "/1", ["j", "k"]), grupo("g2", "/2", ["j"])])
    yield con("en dos grupos, y uno no sirve: sí se sabe", por_joint("a", "j"), joints=[grupo("g1", "/1"), grupo("g2", "odom")])
    yield con("grupos con un nombre que no vale", joints=[grupo(n, f"/s{i}") for i, n in enumerate(
        ("", "a b", "á", "a\n", "\x1b[2J", "g/1", "x" * 60 + "!"))])
    yield con("un grupo repetido", joints=[grupo("a", "/a"), grupo("a", "/b"), grupo("b", "/c")])
    yield con("los nombres de un grupo", joints=[grupo(f"g{i}", f"/s{i}", n) for i, n in enumerate((
        [], ["j", "j"], ["a", "b", "a"], ["a b"], ["a", ""], ["it's"], ["x" * 70], ["a\nb"], ["🤖" * 70], ["-"], ["a'\"b"], ["\\ñ"]))])
    yield con("un grupo con demasiados nombres", joints=[grupo("a", "/a", [f"articulacion_{i:04d}" for i in range(500)]),
                                                        grupo("b", "/b", [f"articulacion_{i:04d}" for i in range(400)])])
    yield con("el nombre más largo que cabe en un grupo: 8192", joints=[
        grupo("a", "/a", [f"{i:063d}" for i in range(128)]), grupo("b", "/b", [*(f"{i:063d}" for i in range(127)), "x" * 64])])
    yield con("los topics de un grupo", joints=[grupo("a", ""), grupo("b", "/x", command="/x"), grupo("c", "0.0.0.0:7999"),
                                               grupo("d", "/d", command="odom"), grupo("e", "/frames"), grupo("f", "/f", command="/mux/f"),
                                               grupo("h", "*"), grupo("i", "", ["j"], "/i")])
    yield con("dos grupos con el mismo topic: ninguno", joints=[grupo("a", "/a"), grupo("b", "/b", ["k"], "/a"), grupo("c", "/c", ["l"])])
    yield con("ganancias que no sirven: se quitan y el grupo sigue", joints=[
        grupo("a", "/a", ["j", "k"], kp=[NAN, 1.0], kd=[2.0, 3.0]), grupo("b", "/b", ["j", "k"], kp=[1.0], kd=[1.0, 2.0, 3.0]),
        grupo("c", "/c", ["l"], kp=[INF], kd=[0.0]), grupo("d", "/d", ["m"], kp=[1.0])])

    # el marco de cada topic
    yield con("el marco de un topic", por_topic("a", "/a"), fijo("malo", "zz"), joints=[grupo()], topics=[
        ("/bien", "a"), ("*", "a"), ("/clock", "a"), ("/x", "no"), ("/y", "malo"), ("/a", "r"), ("/dos", "r"), ("/dos", "a"), ("/s", "a"),
        ("0.0.0.0:7999", "a"), ("", "a"), ("/z", ""), ("/w", "x" * 60), ("/" + "t" * 60, "no")])

    # el tamaño
    yield "2000 marcos: se revisan", {"frames": [fijo("a")]}, {"frames": LIST_MAX}
    yield "2001 marcos", {"frames": [fijo("a")]}, {"frames": LIST_MAX + 1}
    yield "2001 marcos de otra versión: se dice eso", {"frames": [fijo("a", kind=9)]}, {"frames": LIST_MAX + 1}
    yield "2001 grupos", {"frames": [RAIZ], "joints": [grupo()]}, {"joints": LIST_MAX + 1}
    yield "2000 grupos y 2001 topics", {"frames": [RAIZ], "joints": [grupo()], "topics": [{"topic": "/a", "frame": "r"}]}, {
        "joints": LIST_MAX, "topics": LIST_MAX + 1}


# --- Lo que debe salir ------------------------------------------------------------------------------------------

def mensaje(tree: dict, veces: dict | None = None) -> msgs.FrameTree:
    """El FrameTree de un caso."""
    def lista(clave: str) -> list:
        return tree.get(clave, []) * (veces or {}).get(clave, 1)
    frames = [msgs.Frame(name=f["name"], parent=f.get("parent", ""), kind=f["kind"], topic=f.get("topic", ""),
                         hold_ms=f.get("hold_ms", 0), joint=f.get("joint", ""), joint_type=f.get("joint_type", 0),
                         translation=msgs.Vector3(*numeros(f.get("translation", (0.0, 0.0, 0.0)))),
                         rotation=msgs.Quaternion(*numeros(f.get("rotation", (0.0, 0.0, 0.0, 1.0)))),
                         axis=msgs.Vector3(*numeros(f.get("axis", (0.0, 0.0, 0.0))))) for f in lista("frames")]
    joints = [msgs.JointGroup(name=g["name"], state=g["state"], command=g.get("command", ""), names=list(g["names"]),
                              kp=numeros(g.get("kp", ())), kd=numeros(g.get("kd", ()))) for g in lista("joints")]
    return msgs.FrameTree(robot="r", profile="real", frames=frames, joints=joints, topics=[msgs.TopicFrame(**t) for t in lista("topics")])


def numeros(valores) -> list[float]:
    return [NAN if x is None else float(x) for x in valores]


def respuesta(tree: dict, veces: dict | None = None) -> dict:
    try:
        bueno, problemas = checked_tree(bytes(mensaje(tree, veces).encode_payload()))
    except BadTree as e:
        return {"error": str(e)}
    return {"frames": [f.name for f in bueno.frames], "joints": [[g.name, len(g.kp), len(g.kd)] for g in bueno.joints],
            "topics": [t.topic for t in bueno.topics], "problems": problemas}


def en_json(x) -> str:
    """JSON, con \\uXXXX en lo que no se ve o se confunde (un editor podría cambiarlo). Nunca con dos \\u para una letra (🤖 va tal
    cual): así lo lee cualquier lector sencillo."""
    def valor(v):
        if isinstance(v, dict):
            return {k: valor(w) for k, w in v.items()}
        if isinstance(v, (list, tuple)):
            return [valor(w) for w in v]
        if isinstance(v, float) and not math.isfinite(v):
            return None if v != v else "inf" if v > 0 else "-inf"
        return v

    def letra(c: str) -> str:
        return c if ord(c) > 0xffff or c.isprintable() and (ord(c) < 256 or c == "…") else json.dumps(c)[1:-1]
    return "".join(map(letra, json.dumps(valor(x), ensure_ascii=False)))


def texto() -> str:
    lineas = []
    for nombre, tree, *veces in casos():
        lineas.append(en_json({"nombre": nombre, "tree": tree, **({"veces": veces[0]} if veces else {}), **respuesta(tree, *veces)}))
    return '{"casos": [\n' + ",\n".join(lineas) + "\n]}\n"


def main() -> int:
    nuevo = texto()
    if sys.argv[1:] == ["--check"]:
        if OUT.read_text(encoding="utf-8") != nuevo:
            print(f"{OUT} no está al día: corre python tests/vectors/generar_marcos_arbol.py", file=sys.stderr)
            return 1
        print(f"{OUT}: al día")
        return 0
    if sys.argv[1:]:
        print("uso: python tests/vectors/generar_marcos_arbol.py [--check]", file=sys.stderr)
        return 2
    OUT.write_text(nuevo, encoding="utf-8", newline="\n")
    print(f"{OUT}: {len(json.loads(nuevo)['casos'])} casos, {OUT.stat().st_size} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
