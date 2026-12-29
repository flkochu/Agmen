"""Genera tests/vectors/marcos_consulta.json: las consultas de marcos en el tiempo (RFC 0013 §3.8), con sus respuestas.

    python tests/vectors/generar_marcos.py          # necesita NumPy; escribe el archivo de al lado

Lo leen las tres bibliotecas que hacen esta cuenta: Python (python/test_frames_consulta.py) y, cuando existan, C++ y
JavaScript. Las respuestas salen de `Oraculo`, que hace la cuenta por otro camino (matrices de 4×4, el logaritmo de una
rotación, listas completas recorridas de principio a fin), y los textos están escritos aquí a mano: no se leen de la
implementación.

El formato: {"tolerancia", "casos": [{"nombre", "grabacion", "clock", "pasos": [paso, ...]}]}. Los instantes van en ns y en
texto, porque un número de JavaScript no guarda completos los de hoy. Cada paso es uno de estos:

    {"tree": {...}}                          llega un /frames (los campos de FrameTree; un campo que falta vale 0 o "")
    {"tree_note": "nobody"}                  nadie lo publica (al empezar es "new")
    {"note": "silent", "topic": "/odom"}     lo que se sabe de un topic del que no hay datos (Feed.note)
    {"sample": "/odom", "t": "…", "clock": 0, "source": 1, "pose": [x, y, z, qx, qy, qz, qw]}       una muestra
    {"sample": "/patas/estado", "t": "…", "clock": 0, "source": 1, "position": [0.1, null]}         (null = NaN)
    {"wrong_type": "Imu", "topic": "/odom"}  llega un mensaje de otro tipo
    {"lookup": {"source", "target", "at", "now"}, …respuesta}       "at": un instante o "LATEST"; "now": null si no se sabe
    {"lookup": {"source", "source_time", "target", "target_time", "fixed", "now"}, …respuesta}
        respuesta: "translation", "rotation" (x, y, z, w; o los cuatro con el signo contrario), "age" (s; null = nan), "held"
        o: "reason", y a veces "text" (es igual) o "starts" (así empieza)
        o nada: solo se pregunta, para que empiece a escuchar
    {"counts": "/odom", "received": 3, "used": 2, "discarded": {"OUT_OF_ORDER": 1}}
    {"said": ["⚠ …"]}                        todos los avisos hasta aquí, una vez cada uno
"""

from __future__ import annotations

import json
import math
import random
from pathlib import Path

import numpy as np

SEC = 1_000_000_000
KEEP, RESTART = 10 * SEC, SEC
FIXED, TOPIC, JOINT = 0, 1, 2
OUT = Path(__file__).with_name("marcos_consulta.json")
CEROS, SIN_GIRO = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]


# --- La cuenta, por otro camino ---------------------------------------------------------------------------------

def giro(q):
    """La matriz de un cuaternión (x, y, z, w): q · v · q*, como producto de dos matrices de 4×4."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    izq = np.array([[w, -z, y, x], [z, w, -x, y], [-y, x, w, z], [-x, -y, -z, w]])
    der = np.array([[w, -z, y, -x], [z, w, -x, -y], [-y, x, w, -z], [x, y, z, w]])
    return (izq @ der)[:3, :3]


def rodrigues(eje, angulo):
    x, y, z = np.asarray(eje, float) / np.linalg.norm(eje)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angulo) * k + (1 - math.cos(angulo)) * (k @ k)


def eje_angulo(r):
    """El logaritmo de una rotación, con el ángulo entre 0 y π."""
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    n = float(np.linalg.norm(v))
    return (v if n > 1e-15 else np.array([1.0, 0.0, 0.0])), math.atan2(n, (np.trace(r) - 1) / 2)


def mat(r, t):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = r, t
    return m


def cuaternion(r):
    """De matriz a cuaternión: el vector propio más grande de la matriz de Bar-Itzhack."""
    k = np.array([[r[0, 0] - r[1, 1] - r[2, 2], r[1, 0] + r[0, 1], r[2, 0] + r[0, 2], r[2, 1] - r[1, 2]],
                  [r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], r[2, 1] + r[1, 2], r[0, 2] - r[2, 0]],
                  [r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1], r[1, 0] - r[0, 1]],
                  [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)]]) / 3
    q = np.linalg.eigh(k)[1][:, -1]
    return q if q[3] >= 0 else -q


class Oraculo:
    """Guarda todo lo que llegó y contesta recorriéndolo entero, sin índices ni recortes."""

    def __init__(self, tree, grabacion=False):
        self.frames = {f["name"]: f for f in tree["frames"]}
        self.lugar = {n: (g["state"], i) for g in tree.get("joints", []) for i, n in enumerate(g["names"])}
        self.log = {}                                        # topic → [(t, pose o posiciones)], en el orden en que llegó
        self.keep = None if grabacion else KEEP

    def add(self, topic, t, valor):
        self.log.setdefault(topic, []).append((t, valor))

    def topic(self, f):
        return f["topic"] if f["kind"] == TOPIC else self.lugar[f["joint"]][0]

    def muestras(self, f):
        """Las muestras buenas de un marco: {t: valor}, con las reglas del historial."""
        out, ultimo = {}, None
        for t, valor in self.log.get(self.topic(f), []):
            if ultimo is not None and t < ultimo:
                if ultimo - t <= RESTART:
                    continue
                out = {}
            ultimo = t
            v = valor if f["kind"] == TOPIC else [valor[self.lugar[f["joint"]][1]]]
            if all(x is not None and math.isfinite(x) for x in v) and (
                    f["kind"] == JOINT or abs(math.hypot(*v[3:]) - 1) <= 1e-3):
                out[t] = v
        return out

    def subir(self, name):
        cadena = [self.frames[name]]
        while cadena[-1].get("parent"):
            cadena.append(self.frames[cadena[-1]["parent"]])
        return cadena

    def camino(self, source, target):
        """Los marcos del camino: los de un lado y no del otro."""
        a, b = self.subir(source), self.subir(target)
        de_b, de_a = {f["name"] for f in b}, {f["name"] for f in a}
        return [f for f in a if f["name"] not in de_b] + [f for f in b if f["name"] not in de_a]

    def consulta(self, source, target, at, now=None):
        """(matriz, edad, sostenido) o el motivo."""
        camino = self.camino(source, target)
        mueven = [(f, self.muestras(f), f.get("hold_ms", 0) * 1_000_000) for f in camino if f["kind"] != FIXED]
        if not all(m for _, m, _ in mueven):
            return "NO_DATA"
        pedido = at
        if at == "LATEST" and mueven:
            at = min([max(max(m) for _, m, _ in mueven)] + [max(m) + hold for _, m, hold in mueven])
            pedido = now if self.keep is not None else max(max(m) for _, m, _ in mueven)
        for _, m, _ in mueven:
            if at < min(m) or (self.keep is not None and at < max(m) - self.keep):
                return "TOO_OLD"
        if any(at > max(m) + hold for _, m, hold in mueven):
            return "NOT_YET"
        usados, valores = [at], {}
        for f, m, _ in mueven:
            antes = max(t for t in m if t <= at)
            if at > max(m):
                usados.append(antes)
                valores[f["name"]] = m[antes], m[antes], 0.0
            else:
                despues = min(t for t in m if t >= at)
                valores[f["name"]] = m[antes], m[despues], (at - antes) / (despues - antes) if despues > antes else 0.0
        mundo = {}
        for lado in (source, target):
            total = np.eye(4)
            for f in self.subir(lado):
                if f in camino:                              # más arriba es lo mismo para los dos
                    total = self.local(f, valores.get(f["name"])) @ total
            mundo[lado] = total
        edad = 0.0 if not mueven else math.nan if pedido is None else (pedido - min(usados)) / SEC
        return np.linalg.solve(mundo[target], mundo[source]), edad, bool(mueven) and min(usados) < at

    @staticmethod
    def local(f, movido):
        fijo = mat(giro(f.get("rotation", SIN_GIRO)), f.get("translation", CEROS))
        if f["kind"] == FIXED:
            return fijo
        a, b, u = movido
        if f["kind"] == TOPIC:
            ra, rb = giro(a[3:]), giro(b[3:])
            eje, angulo = eje_angulo(ra.T @ rb)
            return mat(ra @ rodrigues(eje, u * angulo), (1 - u) * np.array(a[:3]) + u * np.array(b[:3]))
        q = (1 - u) * a[0] + u * b[0]
        eje = np.array(f["axis"], float)
        if f.get("joint_type"):
            return fijo @ mat(np.eye(3), q * eje / np.linalg.norm(eje))
        return fijo @ mat(rodrigues(eje, q), CEROS)

    def dos(self, source, t1, target, t2, fixed, now=None):
        a = self.consulta(source, fixed, t1, now)
        b = self.consulta(fixed, target, t2, now)
        for x in (a, b):
            if isinstance(x, str):
                return x
        return b[0] @ a[0], max(a[1], b[1]), a[2] or b[2]


# --- Árboles y movimientos al azar ------------------------------------------------------------------------------

def cuaternion_al_azar(rng):
    q = [rng.gauss(0, 1) for _ in range(4)]
    n = math.hypot(*q)
    return [round(x / n, 7) for x in q]


def numeros(rng, n, hasta):
    return [round(rng.uniform(-hasta, hasta), 3) for _ in range(n)]


def al_azar(rng):
    """Un árbol: raíz, fijos, topics (con y sin hold_ms) y un grupo de articulaciones."""
    n, joints = rng.randint(3, 9), []
    frames = [{"name": "m0", "parent": "", "kind": FIXED}]
    for i in range(1, n):
        f = {"name": f"m{i}", "parent": f"m{rng.randrange(max(0, i - 3), i)}",
             "kind": rng.choice((FIXED, TOPIC, JOINT, JOINT)),
             "translation": numeros(rng, 3, 1), "rotation": cuaternion_al_azar(rng)}
        if f["kind"] == TOPIC:
            f |= {"topic": f"/t{i}", "hold_ms": rng.choice((0, 0, 700))}
        elif f["kind"] == JOINT:
            f |= {"joint": f"j{i}", "joint_type": rng.choice((0, 0, 1)), "axis": numeros(rng, 3, 1)}
            joints.append(f"j{i}")
        frames.append(f)
    rng.shuffle(joints)
    return {"frames": frames, "joints": [{"name": "g", "state": "/estado", "names": joints}] if joints else []}


def valor_al_azar(rng, tree, topic, malo=0.0):
    if topic != "/estado":
        q = cuaternion_al_azar(rng)
        return numeros(rng, 3, 2) + ([2.0 * x for x in q] if rng.random() < malo else q)
    return [None if rng.random() < malo else numeros(rng, 1, 7)[0] for _ in tree["joints"][0]["names"]]


def topics(tree):
    return [f["topic"] for f in tree["frames"] if f["kind"] == TOPIC] + (["/estado"] if tree["joints"] else [])


# --- El archivo -------------------------------------------------------------------------------------------------

def respuesta(r):
    if isinstance(r, str):
        return {"reason": r}
    m, edad, sostenido = r
    return {"translation": np.round(m[:3, 3], 12).tolist(), "rotation": np.round(cuaternion(m[:3, :3]), 12).tolist(),
            "age": None if math.isnan(edad) else edad, "held": sostenido}


class Caso:
    def __init__(self, nombre, tree=None, grabacion=False):
        self.pasos = []
        self.caso = {"nombre": nombre, "grabacion": grabacion, "clock": 0, "pasos": self.pasos}
        self.o = None
        if tree is not None:
            self.arbol(tree)

    def arbol(self, tree):
        self.pasos.append({"tree": tree})
        viejo, self.o = self.o, Oraculo(tree, self.caso["grabacion"])
        if viejo is not None:
            self.o.log = viejo.log
        return self

    def paso(self, **kw):
        self.pasos.append(kw)
        return self

    def escucha(self, source, target):
        return self.paso(lookup={"source": source, "target": target, "at": "0", "now": None})

    def muestra(self, topic, t, valor, clock=0, source=1):
        clave = "position" if topic in {g[0] for g in self.o.lugar.values()} else "pose"
        self.pasos.append({"sample": topic, "t": str(t), "clock": clock, "source": source,
                           clave: [None if x is None or x != x else x for x in valor]})
        if clock == 0:
            self.o.add(topic, t, valor)
        return self

    def pide(self, source, target, at, now=None, **dice):
        """`dice`: reason y text o starts, escritos a mano. Sin eso, la respuesta es la del oráculo."""
        return self.paso(lookup={"source": source, "target": target, "at": str(at), "now": None if now is None else str(now)},
                         **(dice or respuesta(self.o.consulta(source, target, at, now))))

    def dos(self, source, t1, target, t2, fixed, now=None):
        return self.paso(lookup={"source": source, "source_time": str(t1), "target": target, "target_time": str(t2),
                                 "fixed": fixed, "now": None if now is None else str(now)},
                         **respuesta(self.o.dos(source, t1, target, t2, fixed, now)))


def marco(name, parent="", xyz=None, **kw):
    f = {"name": name, "parent": parent, "kind": TOPIC if "topic" in kw else JOINT if "joint" in kw else FIXED}
    return f | ({"translation": xyz} if xyz else {}) | kw


def s(x):
    return round(x * SEC)


ROBOT = {"frames": [marco("map"), marco("odom", "map", topic="/localizacion", hold_ms=1500),
                    marco("base_link", "odom", topic="/odom"), marco("laser", "base_link", [0.1, 0.0, 0.2]),
                    marco("FR_hip", "base_link", [0.2, -0.05, 0.0], joint="FR_hip", axis=[1.0, 0.0, 0.0]),
                    marco("FR_calf", "FR_hip", [0.0, 0.0, -0.2], joint="FR_calf", axis=[0.0, 1.0, 0.0]), marco("mesa")],
         "joints": [{"name": "patas", "state": "/patas/estado", "names": ["FR_hip", "FR_calf"]}],
         "topics": [{"topic": "/laser", "frame": "laser"}]}
ESPERA = ". Usa @frames.on, que espera lo justo"
SIGUE = ": no uso esos datos. Los que sigan se cuentan sin repetirlo (frames.topics())"


def pose(x, y=0.0, yaw=0.0):
    return [x, y, 0.0, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


def motivos():
    c = Caso("los motivos")
    c.paso(lookup={"source": "laser", "target": "odom", "at": "0", "now": None}, reason="NO_TREE",
           text="todavía no llega /frames, que sale una vez por segundo. Si nadie lo publica: arranca con agmen run, o corre "
                "agmen frame publish robot.toml")
    c.paso(tree_note="nobody")
    c.paso(lookup={"source": "laser", "target": "odom", "at": "0", "now": None}, reason="NO_TREE",
           text="nadie publica /frames: arranca con agmen run, o corre agmen frame publish robot.toml")
    c.arbol(ROBOT)
    c.pide("lasr", "odom", 0, reason="UNKNOWN_FRAME", text="'lasr' no está en /frames. ¿Quisiste decir 'laser'?")
    c.pide("laser", "mesa", 0, reason="NO_PATH", starts="'laser' y 'mesa' no están en el mismo árbol")
    c.pide("laser", "odom", 0, reason="NO_DATA", text="acabo de empezar a escuchar /odom, de donde sale base_link, y todavía "
           "no llega nada. Pregunta otra vez en un momento, o usa @frames.on, que espera")
    c.paso(note="nobody", topic="/odom")
    c.pide("laser", "odom", 0, reason="NO_DATA",
           text="nadie publica /odom, de donde sale base_link: arranca el nodo que lo publica")
    c.paso(note="silent", topic="/odom")
    c.pide("laser", "odom", 0, reason="NO_DATA", text="hay quien publique /odom, de donde sale base_link, pero no ha llegado "
                                                      "nada")
    c.muestra("/odom", s(11.0), pose(0), clock=1)
    reloj = "/odom llega con reloj de simulación y este nodo usa el real"
    c.pide("laser", "odom", 0, reason="OTHER_CLOCK", text=reloj + ". Con agmen run, todos los nodos usan el mismo")
    for i in range(17):
        c.muestra("/odom", s(12.001 + i * 0.02), pose(i * 0.1, yaw=i * 0.2))
    c.pide("laser", "odom", s(12.340), s(12.341), reason="NOT_YET", text="odom → base_link: pediste t = 12.340 s y lo último "
           "de /odom es de 12.321 s (llega a 50 Hz)" + ESPERA)
    c.pide("laser", "odom", s(12.321) + 5000, reason="NOT_YET", text="odom → base_link: pediste t = 12.321005 s y lo último "
           "de /odom es de 12.321000 s (llega a 50 Hz)" + ESPERA)
    c.pide("laser", "odom", s(20), s(20.5), reason="NOT_YET", text="odom → base_link: pediste t = 20.000 s y lo último de "
           "/odom es de 12.321 s (llega a 50 Hz). Dejó de llegar hace 8.2 s: revisa a quien lo publica")
    c.pide("laser", "odom", s(20), s(12.33), reason="NOT_YET", text="odom → base_link: pediste t = 20.000 s y lo último de "
           "/odom es de 12.321 s (llega a 50 Hz). Ese instante es 7.7 s después de ahora")
    c.pide("laser", "odom", s(12), s(12.33), reason="TOO_OLD", text="pediste t = 12.000 s y lo primero que tengo de /odom es "
                                                                    "de 12.001 s: empecé a escucharlo después")
    for i in range(1, 11):
        c.muestra("/odom", s(12.321 + i), pose(1.6 + i, yaw=3.2 + i))
    c.pide("laser", "odom", s(8.2), s(22.4), reason="TOO_OLD", text="pediste hace 14.2 s y solo se guardan 10 s (de /odom)")
    c.pide("laser", "odom", s(12), reason="TOO_OLD", text="pediste 10.3 s antes de lo último de /odom y solo se guardan 10 s")
    # El borde del historial, exacto: ahí mismo se contesta, y 1 ns antes ya no.
    c.pide("laser", "odom", s(12.321)).pide("laser", "odom", s(22.321)).pide("laser", "odom", s(12.4))
    c.pide("laser", "odom", s(12.321) - 1, reason="TOO_OLD", starts="pediste 10.0 s antes de lo último de /odom")
    c.muestra("/odom", s(23), pose(0), clock=1)
    c.pide("laser", "odom", s(23), reason="OTHER_CLOCK", text=reloj + ". Con agmen run, todos los nodos usan el mismo")
    c.pide("laser", "odom", s(22), s(23))                    # lo que ya se sabe se sigue contestando
    c.paso(wrong_type="Imu", topic="/odom").muestra("/odom", s(23), pose(0))
    c.paso(counts="/odom", received=31, used=28, discarded={"OTHER_CLOCK": 2, "WRONG_TYPE": 1})
    c.paso(said=["⚠ " + reloj + SIGUE,
                 "⚠ /odom, de donde sale base_link, trae Imu y ahí va Odometry, Pose o Transform" + SIGUE])
    return c


def no_sirve():
    c = Caso("NO_DATA porque lo que llega no sirve", ROBOT).escucha("base_link", "odom").escucha("FR_hip", "base_link")
    c.paso(wrong_type="Imu", topic="/odom")
    c.pide("base_link", "odom", 0, reason="NO_DATA", text="/odom, de donde sale base_link, trae Imu y ahí va Odometry, Pose o "
                                                          "Transform")
    c.muestra("/odom", s(1), [math.nan] + pose(0)[1:])
    c.pide("base_link", "odom", s(1), reason="NO_DATA", text="lo que llega por /odom, de donde sale base_link, no sirve: trae "
                                                             "NaN o infinito")
    c.muestra("/odom", s(1), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0])
    c.pide("base_link", "odom", s(1), reason="NO_DATA", text="lo que llega por /odom, de donde sale base_link, no sirve: su "
                                                             "cuaternión mide 2 y una rotación mide 1")
    c.muestra("/patas/estado", s(1), [0.5, None]).muestra("/patas/estado", s(2), [0.7, None])
    c.pide("FR_hip", "base_link", s(1.5))                    # la otra articulación no estorba
    c.pide("FR_calf", "base_link", s(1.5), reason="NO_DATA", text="lo que llega por /patas/estado, de donde sale FR_calf, no "
                                                                  "sirve: la posición de 'FR_calf' es nan")
    c.muestra("/patas/estado", s(3), [0.9, 0.1]).pide("FR_calf", "base_link", s(3)).muestra("/patas/estado", s(4), [1.0, None])
    c.pide("FR_calf", "base_link", s(4), reason="NOT_YET", text="FR_hip → FR_calf: pediste t = 4.000 s y lo último de "
           "/patas/estado es de 3.000 s. Lo que llegó después no sirve: la posición de 'FR_calf' es nan")
    return c.paso(counts="/patas/estado", received=4, used=4, discarded={"BAD_SAMPLE": 3})


def tilde():
    c = Caso("un nombre con la tilde suelta", {"frames": [marco("odom"), marco("cámara", "odom", [1.0, 0.0, 0.0])]})
    c.pide("ca\u0301mara", "odom", 0, reason="UNKNOWN_FRAME", text="'ca\u0301mara' no está en /frames. Hay uno que se ve "
           "igual, pero está escrito con otros caracteres: aquí es 'ca\\u0301mara' y en su [[frame]] es 'c\\xe1mara'. Vuelve a "
           "escribirlo con el teclado, o cópialo de su [[frame]]")
    return c.pide("cámara", "odom", 0).pide("odom", "cámara", "LATEST").pide("odom", "odom", 5)


def sostener():
    c = Caso("hold_ms, LATEST y dos instantes", ROBOT).escucha("laser", "map")
    for i in range(4):
        c.muestra("/localizacion", s(i), pose(0.1 * i, 0.2, 0.05 * i))
    for i in range(41):
        c.muestra("/odom", s(1 + i * 0.1), pose(i * 0.02, yaw=-0.1 * i))
    now = s(5.02)
    c.pide("odom", "map", s(2.5)).pide("odom", "map", s(3)).pide("odom", "map", s(4.25), now).pide("odom", "map", s(4.5), now)
    c.pide("odom", "map", s(4.5) + 1, s(4.6), reason="NOT_YET", text="map → odom: pediste t = 4.500 s y lo último de "
           "/localizacion es de 3.000 s (llega a 1 Hz y su hold_ms, 1500, ya pasó)" + ESPERA)
    c.pide("odom", "map", s(8.1), s(8.1), reason="NOT_YET", text="map → odom: pediste t = 8.100 s y lo último de /localizacion "
           "es de 3.000 s (llega a 1 Hz y su hold_ms, 1500, ya pasó). Dejó de llegar hace 5.1 s: revisa a quien lo publica")
    c.pide("laser", "map", s(4.25), now).pide("laser", "map", "LATEST", now).pide("odom", "map", "LATEST", now)
    c.pide("laser", "odom", "LATEST", now).pide("laser", "odom", "LATEST").pide("laser", "map", s(2.05), now)
    c.dos("laser", s(3.33), "base_link", s(4.4), "odom", now).dos("laser", s(4.4), "laser", s(4.4), "map", now)
    c.dos("laser", s(3.33), "base_link", "LATEST", "map", now).dos("laser", s(0.5), "base_link", s(4.4), "odom", now)
    for i in range(12):                                      # /localizacion se calla más de 10 s
        c.muestra("/odom", s(5 + i), pose(i))
    return c.pide("laser", "map", "LATEST", s(16), reason="TOO_OLD", text="lo último de /localizacion es 13.0 s más viejo que "
                  "lo último de /odom, del que solo se guardan 10 s: /localizacion dejó de llegar. Revisa a quien lo publica")


def lento():
    c = Caso("un marco lento sin hold_ms", {"frames": [marco("map"), marco("odom", "map", topic="/localizacion")]})
    c.escucha("odom", "map").muestra("/localizacion", s(1), pose(0))
    c.pide("odom", "map", s(1.5), s(1.5), reason="NOT_YET", text="map → odom: pediste t = 1.500 s y lo último de /localizacion "
                                                                 "es de 1.000 s" + ESPERA)
    c.muestra("/localizacion", s(2), pose(1))
    return c.pide("odom", "map", s(2.5), s(2.5), reason="NOT_YET", text="map → odom: pediste t = 2.500 s y lo último de "
                  "/localizacion es de 2.000 s (llega a 1 Hz). Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms "
                  "en su [[frame]]")


def desorden():
    c = Caso("en desorden, repetidas y el reinicio", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(5), pose(0)).muestra("/odom", s(6), pose(1, yaw=1)).muestra("/odom", s(5.5), pose(50))
    c.pide("base_link", "odom", s(5.5))
    c.muestra("/odom", s(5), pose(60)).pide("base_link", "odom", s(5))             # exactamente 1 s: todavía es desorden
    c.muestra("/odom", s(6), pose(2, yaw=1)).pide("base_link", "odom", s(6)).pide("base_link", "odom", s(5.5))
    c.muestra("/odom", s(5) - 1, pose(7)).pide("base_link", "odom", s(5) - 1)      # un poco más: se reinició
    c.pide("base_link", "odom", s(5.5), reason="NOT_YET", starts="odom → base_link: pediste t = 5.500 s")
    c.muestra("/odom", s(5.5), pose(8)).pide("base_link", "odom", s(5.25))
    c.paso(counts="/odom", received=7, used=5, discarded={"OUT_OF_ORDER": 2})
    return c.paso(said=["⚠ /odom trae muestras en desorden (una de 0.500 s antes que la última)" + SIGUE,
                        "⚠ /odom retrocedió 1.000 s: se reinició quien lo publica. Vacié el historial de base_link"])


def dos_fuentes():
    c = Caso("dos fuentes", ROBOT).escucha("base_link", "odom")
    for t, fuente in ((1, 1), (2, 2), (3, 2), (4, 3)):       # se reinició dos veces: no se avisa
        c.muestra("/odom", s(t), pose(t), source=fuente)
    c.paso(said=[]).muestra("/odom", s(5), pose(3), source=2)
    c.paso(said=["⚠ dos nodos publican /odom, de donde sale base_link, y sus datos se mezclan. Un marco, un dueño: deja uno, "
                 "o declara un [[mux]] en ese topic"])
    return c.pide("base_link", "odom", s(4.5))


def otro_arbol():
    c = Caso("un árbol nuevo conserva lo que no cambió", ROBOT).escucha("FR_calf", "map")
    for i in range(3):
        c.muestra("/localizacion", s(i), pose(i, yaw=i)).muestra("/odom", s(i), pose(-i, yaw=i))
        c.muestra("/patas/estado", s(i), [0.3 * i, 1.0 - i])
    otro = json.loads(json.dumps(ROBOT))
    por = {f["name"]: f for f in otro["frames"]}
    por["laser"]["translation"], por["FR_calf"]["axis"], por["odom"]["hold_ms"] = [0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 0
    c.arbol(otro).pide("FR_calf", "map", s(1.5)).pide("laser", "odom", s(0.5))
    c.pide("odom", "map", s(2.5), reason="NOT_YET", starts="map → odom")
    cambiado = json.loads(json.dumps(otro))
    cambiado["joints"][0]["names"].reverse()                 # otro orden: lo guardado es de la otra articulación
    cambiado["frames"][2]["parent"] = "map"                  # y /odom se mide desde otro marco
    c.arbol(cambiado).pide("FR_calf", "base_link", s(1.5), reason="NO_DATA").pide("base_link", "map", s(1), reason="NO_DATA")
    c.o.log = {}
    return c.muestra("/patas/estado", s(3), [0.25, -0.5]).pide("FR_calf", "base_link", s(3))


def interpolar():
    media = {"frames": [marco("a"), marco("b", "a", topic="/b")]}
    q = cuaternion_al_azar(random.Random(1))
    for nombre, qa, qb in (("casi iguales", SIN_GIRO, [1e-9, 0.0, 0.0, 1.0]),
                           ("iguales con el signo contrario", q, [-x for x in q]),
                           ("el camino corto pasa por el signo contrario", SIN_GIRO, [0.0, 0.0, math.sin(1.6), math.cos(1.6)]),
                           ("casi media vuelta", SIN_GIRO, [0.0, 0.0, math.sin(1.57), math.cos(1.57)]),
                           ("no miden exactamente 1", [0.0, 0.0, 0.0, 1.0005], [0.6 * 0.9995, 0.0, 0.0, 0.8 * 0.9995])):
        c = Caso("interpolar: " + nombre, media).escucha("b", "a")
        t0 = 1_767_000_000_123_456_789                       # la hora de hoy, en ns: no cabe en un número de JavaScript
        c.muestra("/b", t0, [1.0, 2.0, 3.0, *qa]).muestra("/b", t0 + 7, [2.0, 0.0, 3.0, *qb])
        for i in range(8):
            c.pide("b", "a", t0 + i)
        yield c


def grabacion():
    c = Caso("una grabación", ROBOT, grabacion=True).escucha("base_link", "odom").escucha("odom", "map")
    c.paso(note="missing", topic="/localizacion")
    c.pide("odom", "map", 0, reason="NO_DATA", text="la grabación no trae /localizacion, de donde sale odom")
    for i in range(61):
        c.muestra("/odom", s(100 + i), pose(i, yaw=i))
    c.pide("base_link", "odom", s(100.5)).pide("base_link", "odom", "LATEST")      # 60 s atrás: no hay tope
    c.pide("base_link", "odom", s(99), reason="TOO_OLD", text="pediste t = 99.000 s y lo primero que trae la grabación de "
                                                              "/odom es de 100.000 s")
    return c.pide("base_link", "odom", s(161), reason="NOT_YET", text="odom → base_link: pediste t = 161.000 s y lo último de "
                  "/odom es de 160.000 s (llega a 1 Hz). La grabación no trae más")


def uno_al_azar(k):
    """Un árbol, tiempos y articulaciones al azar; con muestras en desorden, malas y algún reinicio."""
    rng = random.Random(1000 + k)
    tree = al_azar(rng)
    c = Caso(f"al azar {k}", tree)
    nombres, relojes = [f["name"] for f in tree["frames"]], {x: 0 for x in topics(tree)}
    for a in nombres:
        c.escucha(a, "m0")
    for _ in range(25):
        for x in relojes:
            relojes[x] += s(rng.choice((0.02, 0.4, 1.4)))
            atras = s(rng.uniform(0.0, 0.8)) if rng.random() < 0.1 else 0
            if rng.random() < 0.01:
                relojes[x] = max(0, relojes[x] - s(4))
            c.muestra(x, relojes[x] - atras, valor_al_azar(rng, tree, x, 0.05))
    fin = max(relojes.values(), default=s(1))
    for _ in range(12):
        a, b = rng.choice(nombres), rng.choice(nombres)
        c.pide(a, b, rng.choice(("LATEST", rng.randint(0, fin), rng.randint(max(0, fin - s(3)), fin))), fin)
        c.dos(a, rng.randint(fin // 2, fin), b, rng.randint(fin // 2, fin), rng.choice(nombres), fin)
    return c


def casos():
    yield from (motivos(), no_sirve(), tilde(), sostener(), lento(), desorden(), dos_fuentes(), otro_arbol(), grabacion())
    yield from interpolar()
    yield from map(uno_al_azar, range(12))


def main() -> None:
    lista = [c.caso for c in casos()]
    texto = ",\n".join('{"nombre": ' + json.dumps(c["nombre"], ensure_ascii=False)
                       + f', "grabacion": {json.dumps(c["grabacion"])}, "clock": {c["clock"]}, "pasos": [\n'
                       + ",\n".join(json.dumps(p, ensure_ascii=False) for p in c["pasos"]) + "\n]}" for c in lista)
    OUT.write_text('{"tolerancia": 1e-9, "casos": [\n' + texto + "\n]}\n", encoding="utf-8", newline="\n")
    print(f"{OUT}: {len(lista)} casos, {sum(len(c['pasos']) for c in lista)} pasos, {OUT.stat().st_size} bytes")


if __name__ == "__main__":
    main()
