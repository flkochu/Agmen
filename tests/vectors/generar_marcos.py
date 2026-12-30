"""Genera tests/vectors/marcos_consulta.json: las consultas de marcos en el tiempo (RFC 0013 §3.8), con sus respuestas.

    python tests/vectors/generar_marcos.py          # necesita NumPy; escribe el archivo de al lado

Lo leen las tres bibliotecas que hacen esta cuenta: Python (python/test_frames_consulta.py) y, cuando existan, C++ y
JavaScript. Las respuestas salen de `Oraculo`, que hace la cuenta por otro camino (matrices de 4×4, el logaritmo de una
rotación, listas completas recorridas de principio a fin), y los textos están escritos aquí a mano: no se leen de la
implementación.

El formato: {"tolerancia", "casos": [{"nombre", "grabacion", "clock", "pasos": [paso, ...]}], "tramos": [...]}. Un caso con "tf":
true escucha /tf (Buffer(tf=True)). Los instantes van en ns y en
texto, porque un número de JavaScript no guarda completos los de hoy. Cada paso es uno de estos:

    {"tree": {...}}                          llega un /frames (los campos de FrameTree; un campo que falta vale 0 o "")
    {"tree_note": "nobody"}                  nadie lo publica (al empezar es "new")
    {"note": "silent", "topic": "/odom"}     lo que se sabe de un topic del que no hay datos (Feed.note)
    {"sample": "/odom", "t": "…", "clock": 0, "source": 1, "pose": [x, y, z, qx, qy, qz, qw]}       una muestra
    {"sample": "/patas/estado", "t": "…", "clock": 0, "source": 1, "position": [0.1, null]}         (null = NaN;
        "inf" = infinito); "now", la hora de Agmen a la que llegó, si no es la misma que t; "real", lo mismo en tiempo
        real, si no es la misma que now; y "repeat" y "every": son varias, y cada una suma every a esas horas. A veces "host",
        la IP de donde llegó, y "wall", la hora de esta computadora al llegar
    {"sample": "/tf", "t": "…", "clock": 0, "source": 1, "tf": [[hijo, padre, timestamp, pose], ...]}   un FrameTransforms, y lo
        mismo que en los otros. Con "fill": n es uno solo, y se repite n veces con otro nombre: '#' es 0, 1, 2…
    {"clocks": {"10.0.0.2": ["robot", "30000000", "600000"]}, "real": "…"}     lo que se sabe de los relojes de otras
        computadoras: su nombre, cuánto va adelantado (null = sin medir) y ±cuánto, en ns; y a veces cuándo se midió, en
        tiempo real
    {"wrong_type": "Imu", "topic": "/odom"}  llega un mensaje de otro tipo; a veces con "source", "now" y "real"
    {"lookup": {"source", "target", "at", "now"}, …respuesta}       "at": un instante o "LATEST"; "now": null si no se sabe; y
        a veces "real", como en una muestra
    {"lookup": {"source", "source_time", "target", "target_time", "fixed", "now"}, …respuesta}
        respuesta: "translation", "rotation" (x, y, z, w; o los cuatro con el signo contrario), "age" (s; null = nan), "held"
        o: "reason", y a veces "text" (es igual) o "starts" (así empieza)
        o nada: solo se pregunta, para que empiece a escuchar
        y "clock_warning", si no es ""
        y a veces "apply", "apply_vector" o "apply_pose": [lo que recibe, lo que da]
    {"on": {"source", "target", "max_wait", "queue"}}        una lista de espera de @frames.on, vacía
    {"message": 1, "at": "…", "now": "…", "out": [salida]}   llega un mensaje; y lo que sale: {"id", "reason"} y a veces "text"
    {"pump": "…", "out": [salida]}                           pasa el tiempo (reason "" = se entrega)
    {"counts": "/odom", "received": 3, "used": 2, "discarded": {"OUT_OF_ORDER": 1}}
    {"said": ["⚠ …"]}                        todos los avisos hasta aquí, una vez cada uno

Cada uno de "tramos" es {"nombre", "silence": {topic: ns} (de quién no se mide su periodo), "mensajes": [[topic, t o null, source, now], ...], "tramos":
[{"ranges": {topic: [primero, después del último]}, "first", "last"}]}: dónde se parte una grabación.
"""

from __future__ import annotations

import json
import math
import random
from pathlib import Path

import numpy as np

SEC = 1_000_000_000
KEEP, RESTART, HUECO = 10 * SEC, SEC, SEC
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
        self.log = {}                                        # topic → [(t, pose o posiciones, fuente, cuándo llegó, en tiempo real, en qué lugar)]
        self.keep = None if grabacion else KEEP

    def add(self, topic, t, valor, fuente=1, llego=None, real=None, lugar=None):
        llego = t if llego is None else llego
        self.log.setdefault(topic, []).append((t, valor, fuente, llego, llego if real is None else real,
                                               lugar or self.lugares()))

    def lugares(self):
        return 1 + sum(map(len, self.log.values()))

    def add_tf(self, marcos, sobre, fuente, llego, real):
        """Los de un mensaje de /tf: cada uno es como un marco con su propio topic, y llegaron juntos."""
        lugar = self.lugares()
        for hijo, padre, t, valor in marcos:
            t = t or sobre
            f = self.frames.get(hijo)
            if t > sobre + RESTART or (f is not None and "tf" not in f):
                continue
            topic = "/tf " + hijo
            self.add(topic, t, valor, fuente, llego, real, lugar)
            entro = [x[2] for x in self.vida(topic)[0][-1][-1:]] == [lugar] and self.vale(valor)
            if f is None or (f["parent"] != padre and entro):     # atrasado o de otro nodo, sigue con el padre de antes
                self.frames[hijo] = {"name": hijo, "parent": padre, "kind": TOPIC, "topic": topic, "tf": lugar}

    def topic(self, f):
        return f["topic"] if f["kind"] == TOPIC else self.lugar[f["joint"]][0]

    @staticmethod
    def plazo(oidos):
        """Cuánto puede callar quien habló en esas horas: 3 periodos, entre 1 s y 3 s."""
        return min(3 * SEC, max(SEC, 3 * Oraculo.periodo(oidos))) if len(oidos) > 1 else 3 * SEC

    @staticmethod
    def periodo(oidos):
        """La mediana de los 8 últimos (de dos en medio, la mayor)."""
        ultimos = [oidos[i + 1] - oidos[i] for i in range(len(oidos) - 1)][-8:]
        return next((x for x in ultimos if sum(y < x for y in ultimos) <= len(ultimos) // 2 < sum(y <= x for y in ultimos)), 0)

    def vida(self, topic, hasta=math.inf):
        """Lo que pasó con un topic antes de ese lugar: (en trozos, uno por dueño, lo que se usa; si se duda del dueño; la última
        hora que entró; dónde volvió a empezar; la hora y el lugar de la primera)."""
        trozos, duenio, oidos, duda, ultima, reinicio, primera, otras = [[]], None, [], False, None, 0, None, []
        for t, valor, fuente, llego, real, lugar in self.log.get(topic, []):
            if lugar >= hasta:
                break
            antes = ultima is not None and t < ultima - RESTART
            if duenio not in (None, fuente):
                calla, de_verdad = abs(llego - oidos[-1][0]), abs(real - oidos[-1][1])
                reales = [y for _, y in oidos]
                normal = max(SEC // 10, 3 * self.periodo(reales) // 2)
                if antes:
                    otras.append(real)
                insiste = sum(min(normal, y - x) for x, y in zip(otras, otras[1:])) > 2 * normal
                if de_verdad <= self.plazo(reales) or (not insiste and calla <= self.plazo([x for x, _ in oidos])):
                    duda = duda or (antes and de_verdad > normal)
                    continue
                trozos.append([])
                oidos = []
                antes = antes or (bool(otras) and self.keep is not None)
                ultima = None if self.keep is not None or ultima is None else ultima + 1
            if oidos and llego < oidos[-1][0]:               # la hora de llegada volvió a empezar
                oidos = []
            duenio, duda, otras = fuente, False, []
            oidos.append((llego, real))
            if antes:
                reinicio = lugar
            if primera is None:
                primera = t, lugar
            if ultima is None or t >= ultima or t < ultima - RESTART:
                trozos[-1].append((t, valor, lugar, antes))
                ultima = t
        return trozos, duda, ultima, reinicio, primera

    def muestras(self, f, desde=0):
        """Las muestras buenas de un marco, con las reglas del historial: {t: (valor, de qué dueño)}. `desde`: solo las que
        llegaron en ese lugar o después."""
        out = {}
        for n, trozo in enumerate(self.vida(self.topic(f))[0]):
            if n and self.keep is not None:
                out = {}
            for t, valor, lugar, antes in trozo:
                if antes:
                    out = {}
                v = valor if f["kind"] == TOPIC else [valor[self.lugar[f["joint"]][1]]]
                if self.vale(v) and lugar >= f.get("tf", 0):
                    out[t] = v, n, lugar
        return {t: (v, n) for t, (v, n, lugar) in out.items() if lugar >= desde}

    @staticmethod
    def vale(v):
        return all(x is not None and math.isfinite(x) for x in v) and (len(v) == 1 or abs(math.hypot(*v[3:]) - 1) <= 1e-3)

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

    def desde(self, *caminos):
        """Donde volvió a empezar el último de los topics de estos caminos: lo de antes no se usa. None: se duda de alguno."""
        usados = {self.topic(f) for c in caminos for f in c if f["kind"] != FIXED}
        if self.keep is None:
            return 0
        lugares = [0]
        for topic in usados:
            _, duda, _, reinicio, primera = self.vida(topic)
            if duda:
                return None
            lugares.append(reinicio)
            if primera is not None:                          # se empezó a escuchar, y otro ya iba por una hora de después
                ultimas = [self.vida(otro, primera[1])[2] for otro in usados - {topic}]
                if any(u is not None and u > primera[0] + RESTART for u in ultimas):
                    lugares.append(primera[1])
        return max(lugares)

    def consulta(self, source, target, at, now=None, desde=None):
        """(matriz, edad, sostenido) o el motivo."""
        camino = self.camino(source, target)
        desde = self.desde(camino) if desde is None else desde
        if desde is None:
            return "NO_DATA"
        mueven = [(f, self.muestras(f, desde), f.get("hold_ms", 0) * 1_000_000) for f in camino if f["kind"] != FIXED]
        if not all(m for _, m, _ in mueven):
            return "NO_DATA"
        pedido = at
        if at == "LATEST" and mueven:
            at = min([max(max(m) for _, m, _ in mueven)] + [max(m) + hold for _, m, hold in mueven])
            pedido = now if self.keep is not None else max(max(m) for _, m, _ in mueven)
        for _, m, _ in mueven:
            if at < min(m) or (self.keep is not None and at < max(m) - self.keep):
                return "TOO_OLD"
        sostenidos = set()                                   # en un hueco, la anterior vale hasta su hold_ms
        for f, m, hold in mueven:
            if min(m) < at < max(m) and at not in m:
                a, b = max(t for t in m if t < at), min(t for t in m if t > at)
                if b - a > max(HUECO, hold) or m[a][1] != m[b][1]:
                    if at > a + hold:
                        return "NO_DATA"
                    sostenidos.add(f["name"])
        if any(at > max(m) + hold for _, m, hold in mueven):
            return "NOT_YET"
        usados, valores = [at], {}
        for f, m, _ in mueven:
            antes = max(t for t in m if t <= at)
            if at > max(m) or f["name"] in sostenidos:
                usados.append(antes)
                valores[f["name"]] = m[antes][0], m[antes][0], 0.0
            else:
                despues = min(t for t in m if t >= at)
                valores[f["name"]] = m[antes][0], m[despues][0], (at - antes) / max(1, despues - antes)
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
        caminos = self.camino(source, fixed), self.camino(fixed, target)
        desde = self.desde(*caminos)
        if desde is None:
            return "NO_DATA"
        for c in caminos:                                    # si de un topic no hay nada, eso va primero
            if any(f["kind"] != FIXED and not self.muestras(f, desde) for f in c):
                return "NO_DATA"
        a = self.consulta(source, fixed, t1, now, desde)
        b = self.consulta(fixed, target, t2, now, desde)
        for x in (a, b):
            if isinstance(x, str):
                return x
        return b[0] @ a[0], math.nan if math.isnan(a[1] + b[1]) else max(a[1], b[1]), a[2] or b[2]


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
    def __init__(self, nombre, tree=None, grabacion=False, tf=False):
        self.pasos = []
        self.caso = {"nombre": nombre, "grabacion": grabacion, "clock": 0} | ({"tf": True} if tf else {}) | {"pasos": self.pasos}
        self.o = None
        if tree is not None:
            self.arbol(tree)

    def arbol(self, tree):
        self.pasos.append({"tree": tree})
        viejo, self.o = self.o, Oraculo(tree, self.caso["grabacion"])
        if viejo is not None:
            self.o.log = viejo.log
            self.o.frames = {n: f for n, f in viejo.frames.items() if "tf" in f} | self.o.frames
        return self

    def paso(self, **kw):
        self.pasos.append(kw)
        return self

    def escucha(self, source, target):
        return self.paso(lookup={"source": source, "target": target, "at": "0", "now": None})

    def muestra(self, topic, t, valor, clock=0, source=1, now=None, real=None, repeat=1, every=0, host=None,
                wall=None):
        clave = "position" if topic in {g[0] for g in self.o.lugar.values()} else "pose"
        self.pasos.append({"sample": topic, "t": str(t), "clock": clock, "source": source,
                           clave: [None if x is None or x != x else "inf" if x == math.inf else x for x in valor]}
                          | ({} if now in (None, t) else {"now": str(now)}) | ({} if real is None else {"real": str(real)})
                          | ({} if repeat == 1 else {"repeat": repeat, "every": str(every)})
                          | ({} if host is None else {"host": host}) | ({} if wall is None else {"wall": str(wall)}))
        for i in range(repeat if clock == 0 else 0):
            mas = [None if x is None else x + i * every for x in (t, now, real)]
            self.o.add(topic, mas[0], valor, source, *mas[1:])
        return self

    def tf(self, sobre, *marcos, source=1, clock=0, now=None, real=None, repeat=1, every=0, host=None, wall=None, fill=0, sin=False):
        """Un mensaje de /tf. Cada marco: (hijo, padre, pose), y a veces su timestamp (si no se da, el del sobre). `sin`: el
        oráculo no lo cuenta."""
        marcos = [(h, p, sobre if not t else t[0], v) for h, p, v, *t in marcos]
        self.pasos.append({"sample": "/tf", "t": str(sobre), "clock": clock, "source": source,
                           "tf": [[h, p, str(t), [None if x != x else x for x in v]] for h, p, t, v in marcos]}
                          | ({} if now is None else {"now": str(now)}) | ({} if real is None else {"real": str(real)})
                          | ({} if repeat == 1 else {"repeat": repeat, "every": str(every)}) | ({"fill": fill} if fill else {})
                          | ({} if host is None else {"host": host}) | ({} if wall is None else {"wall": str(wall)}))
        now = sobre if now is None else now
        for i in range(repeat if clock == 0 and not sin else 0):
            mas = i * every
            self.o.add_tf([(h.replace("#", str(j)), p, t and t + mas, v) for h, p, t, v in marcos for j in range(fill or 1)],
                          sobre + mas, source, now + mas, (now if real is None else real) + mas)
        return self

    def pide(self, source, target, at, now=None, real=None, **dice):
        """`dice`: reason y text o starts, escritos a mano. Sin eso, la respuesta es la del oráculo."""
        return self.paso(lookup={"source": source, "target": target, "at": str(at), "now": None if now is None else str(now)}
                         | ({} if real is None else {"real": str(real)}),
                         **(dice or respuesta(self.o.consulta(source, target, at, now))))

    def dos(self, source, t1, target, t2, fixed, now=None):
        return self.paso(lookup={"source": source, "source_time": str(t1), "target": target, "target_time": str(t2),
                                 "fixed": fixed, "now": None if now is None else str(now)},
                         **respuesta(self.o.dos(source, t1, target, t2, fixed, now)))


    def relojes(self, real, **de):
        """`de`: IP con guiones → (nombre, cuánto va adelantado, ±cuánto, y a veces cuándo se midió)."""
        return self.paso(clocks={ip.strip("_").replace("_", "."): [n, None if d is None else str(d), *map(str, mas)]
                                 for ip, (n, d, *mas) in de.items()}, real=str(real))

    def avisa(self, texto):
        """Lo que dice clock_warning en la consulta anterior."""
        self.pasos[-1]["clock_warning"] = texto
        return self

    def usa(self, source, target, at, punto, vector, postura):
        """La respuesta, y lo que da con un punto, un vector y una pose."""
        m = self.o.consulta(source, target, at)[0]
        p = m @ mat(giro(postura[3:]), postura[:3])
        self.pide(source, target, at)
        self.pasos[-1] |= {"apply": [punto, np.round(m[:3, :3] @ punto + m[:3, 3], 12).tolist()],
                           "apply_vector": [vector, np.round(m[:3, :3] @ vector, 12).tolist()],
                           "apply_pose": [postura, np.round([*p[:3, 3], *cuaternion(p[:3, :3])], 12).tolist()]}
        return self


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
    for i in range(51):
        if i % 10 == 0 and i <= 30:
            c.muestra("/localizacion", s(i / 10), pose(0.01 * i, 0.2, 0.005 * i))
        if i >= 10:
            c.muestra("/odom", s(i * 0.1), pose(i * 0.02, yaw=-0.1 * i))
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
                        "⚠ /odom retrocedió 1.000 s: se reinició quien lo publica. Vacié el historial de base_link" + REINICIO])


REINICIO = ", y con eso solo uso lo que los demás topics manden desde ahora"


def reinicios():
    """Un topic vuelve a empezar, y en su camino hay otros."""
    def corrida():
        c = Caso("", ROBOT).escucha("base_link", "map").escucha("odom", "map").escucha("FR_hip", "base_link")
        for i in range(17):
            c.muestra("/odom", s(i * 0.5), pose(0))
            if i % 2 == 0:
                c.muestra("/localizacion", s(i * 0.5), pose(i))
        return c.muestra("/patas/estado", s(8), [0.5, 0.5])

    def como(c, nombre):
        c.caso["nombre"] = nombre
        return c

    falta = ("/odom volvió a empezar, y de /localizacion, de donde sale odom, no ha llegado nada desde entonces: lo de antes no se "
             "junta con lo nuevo. Si /localizacion se publica una sola vez, declara odom como marco fijo, o repítelo, por ejemplo "
             "una vez por segundo")
    c = como(corrida(), "un topic vuelve a empezar: lo viejo de los otros no se junta con lo nuevo")
    c.pide("base_link", "map", "LATEST", s(8))
    for i in range(3, 7):
        c.muestra("/odom", s(i * 0.5), pose(5), now=s(8.5 + i * 0.5))
    c.pide("base_link", "map", s(2), s(12), reason="NO_DATA", text=falta)
    c.pide("base_link", "map", "LATEST", s(12), reason="NO_DATA", text=falta)
    c.dos("base_link", s(2), "odom", s(2), "map", s(12))     # con dos instantes también es un solo camino
    c.dos("odom", s(2), "odom", s(2), "map", s(12)).dos("map", s(2), "base_link", s(3), "odom", s(12))
    c.pide("odom", "map", s(2)).pide("odom", "map", "LATEST", s(12)).pide("base_link", "odom", s(2))     # los demás, igual
    c.pide("FR_hip", "base_link", s(8))
    c.muestra("/localizacion", s(2.5), pose(7), now=s(11.6))       # y retrocede también: ahora falta /odom
    c.pide("base_link", "map", s(2.5), s(12), reason="NO_DATA", text=falta.replace("/odom", "/x").replace(
        "/localizacion", "/odom").replace("/x", "/localizacion").replace("sale odom", "sale base_link").replace(
        "declara odom", "declara base_link"))
    c.muestra("/odom", s(3.5), pose(6), now=s(12)).pide("base_link", "map", s(3.5), s(12)).pide("base_link", "map", "LATEST", s(12))
    c.pide("base_link", "map", s(2.75), s(12), reason="TOO_OLD", text="pediste t = 2.750 s y de /odom solo sirve lo que hay "
           "desde t = 3.500 s: lo de antes ya no, porque /localizacion volvió a empezar. Pregunta otra vez en un momento")
    c.paso(said=[f"⚠ /odom retrocedió 6.500 s: se reinició quien lo publica. Vacié el historial de base_link{REINICIO}",
                 f"⚠ /localizacion retrocedió 5.500 s: se reinició quien lo publica. Vacié el historial de odom{REINICIO}"])
    yield c

    c = como(corrida(), "vuelve a empezar con otro nodo: también cuenta")
    for i in range(2):
        c.muestra("/odom", s(1 + i), pose(5), source=9, now=s(20 + i))
    c.pide("base_link", "map", s(1.5), s(21), reason="NO_DATA", text=falta)
    yield c.muestra("/localizacion", s(1.5), pose(1), now=s(21)).pide("base_link", "map", s(1.5), s(21))

    c = como(corrida(), "otro nodo que sigue la hora no es un reinicio")
    c.muestra("/odom", s(7), pose(5), source=9, now=s(20)).muestra("/odom", s(8.5), pose(5), source=9, now=s(20.1))
    yield c.pide("base_link", "map", s(7), s(21)).pide("base_link", "map", s(8.5), s(21))      # 1 s justo todavía no lo es

    c = Caso("un localizador que publica una sola vez", {"frames": [
        marco("map"), marco("odom", "map", topic="/localizacion", hold_ms=3_600_000), marco("base_link", "odom", topic="/odom")]})
    c.escucha("base_link", "map").muestra("/localizacion", s(20), pose(3))
    for i in range(3):
        c.muestra("/odom", s(20 + i), pose(i))
    c.pide("base_link", "map", s(21.5), s(22)).pide("base_link", "map", "LATEST", s(22))
    c.muestra("/odom", s(15), pose(0), now=s(23)).muestra("/odom", s(25), pose(1), now=s(33))
    c.pide("base_link", "map", "LATEST", s(33), reason="NO_DATA", text=falta)      # antes: x = 4, y nada lo decía
    c.pide("base_link", "map", s(1000), s(1000), reason="NO_DATA", text=falta)     # y así hasta que lo repita
    c.muestra("/localizacion", s(25), pose(3), now=s(34)).muestra("/odom", s(25.5), pose(2), now=s(34))
    c.pide("base_link", "map", s(25.5), s(34)).pide("base_link", "map", "LATEST", s(34))
    # Repetir la misma, con su t_data de antes, también vale: es que sigue siendo cierta
    c.muestra("/odom", s(24), pose(8), now=s(35)).pide("base_link", "map", "LATEST", s(35), reason="NO_DATA", text=falta)
    c.muestra("/localizacion", s(25), pose(3), now=s(35)).muestra("/odom", s(25.5), pose(8), now=s(35))
    yield c.pide("base_link", "map", s(25.5), s(35))

    c = como(corrida(), "vuelve a empezar con una muestra que no sirve")
    c.muestra("/odom", s(1), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0], now=s(9))
    c.pide("base_link", "map", s(1), reason="NO_DATA", text="lo que llega por /odom, de donde sale base_link, no sirve: su "
           "cuaternión mide 2 y una rotación mide 1").pide("odom", "map", s(1))
    c.muestra("/odom", s(1.1), pose(4), now=s(9.1)).muestra("/localizacion", s(1.1), pose(5), now=s(9.1))
    yield c.muestra("/odom", s(1.2), pose(6), now=s(9.2)).pide("base_link", "map", s(1.2)).pide("base_link", "odom", s(1.15))

    c = Caso("con el historial ya recortado, un reinicio todavía separa lo viejo de lo nuevo", ROBOT).escucha("base_link", "map")
    for topic in ("/odom", "/localizacion"):
        c.muestra(topic, s(50), pose(1), repeat=2600, every=s(0.01))               # 26 s a 100 Hz: caben 10
    c.muestra("/odom", s(70), pose(2), now=s(76), repeat=10, every=s(0.01))
    c.pide("base_link", "map", s(70.05), reason="NO_DATA", text=falta)
    yield c.muestra("/localizacion", s(76), pose(3)).muestra("/odom", s(76), pose(4)).pide("base_link", "map", s(76))

    c = como(corrida(), "un árbol nuevo no olvida que un topic volvió a empezar")
    c.muestra("/patas/estado", s(2), [0.5, 0.5], now=s(9)).muestra("/odom", s(2), pose(1), now=s(9))
    c.arbol(ROBOT).pide("base_link", "map", s(2), reason="NO_DATA", text=falta)
    c.muestra("/localizacion", s(2), pose(1), now=s(9.1)).muestra("/patas/estado", s(0.5), [0.5, 0.5], now=s(9.2))
    otro = json.loads(json.dumps(ROBOT))
    otro["joints"][0]["names"].append("FL_hip")              # ni aunque su mensaje cambie de forma
    c.arbol(otro).o.log["/patas/estado"] = []
    c.muestra("/patas/estado", s(2), [0.5, 0.5, 0.0], now=s(9.3))
    c.pide("FR_hip", "odom", s(2), reason="NO_DATA", starts="/patas/estado volvió a empezar, y de /odom, de donde sale base_link, ")
    yield c.pide("base_link", "odom", s(2))

    c = Caso("en una grabación cada topic se lee aparte: el orden entre ellos no dice nada", ROBOT, grabacion=True)
    c.escucha("base_link", "map")
    for t in (5, 6, 2, 3):
        c.muestra("/localizacion", s(t), pose(t))
    for t in (2, 3, 1.5, 2.5):
        c.muestra("/odom", s(t), pose(t))
    yield c.pide("base_link", "map", s(2)).pide("base_link", "odom", s(1.5)).pide("base_link", "odom", s(3), reason="NOT_YET")


DOS = ("⚠ dos nodos publican {}, de donde sale {}: uso el primero que llegó y tiro lo del otro. Un marco, un dueño: deja uno, o "
       "declara un [[mux]] en ese topic. Los que sigan se cuentan sin repetirlo (frames.topics())")


CALLADO = ("⚠ quien publica {} lleva {} s callado y ya lo publica otro nodo. Si no vuelve, en un momento uso al otro y vacío el "
           "historial de {}")


def dos_fuentes():
    c = Caso("dos fuentes a la vez: vale la primera", ROBOT).escucha("base_link", "odom")
    for i in range(50):                                      # una en x = 0 y otra en x = 100
        c.muestra("/odom", s(i * 0.02), pose(0), source=1).muestra("/odom", s(i * 0.02 + 0.01), pose(100), source=2)
    c.pide("base_link", "odom", s(0.5)).pide("base_link", "odom", s(0.503)).pide("base_link", "odom", "LATEST", s(1))
    c.paso(counts="/odom", received=100, used=50, discarded={"OTHER_SOURCE": 50})
    yield c.paso(said=[DOS.format("/odom", "base_link")])

    c = Caso("dos fuentes con relojes desfasados: no se vacía nada", ROBOT).escucha("base_link", "odom")
    for i in range(20):
        c.muestra("/odom", s(200 + i * 0.1), pose(i), source=1).muestra("/odom", s(100 + i * 0.1), pose(-i), source=2,
                                                                       now=s(200 + i * 0.1) + 5)
        c.muestra("/odom", s(300 + i * 0.1), pose(-i), source=3, now=s(200 + i * 0.1) + 6)
    c.pide("base_link", "odom", s(200)).pide("base_link", "odom", s(201.25))
    yield c.paso(counts="/odom", received=60, used=20, discarded={"OTHER_SOURCE": 40})

    c = Caso("un nodo que se reinicia: otro source_id", ROBOT).escucha("base_link", "odom")
    for i in range(5):
        c.muestra("/odom", s(7 + i / 4), pose(7 + i / 4))
    c.muestra("/odom", s(8.5), pose(0), source=2)            # medio segundo callado: todavía es normal
    c.pide("base_link", "odom", s(8.4), s(8.5), reason="NOT_YET", text="odom → base_link: pediste t = 8.400 s y lo último de /odom "
           "es de 8.000 s (llega a 4 Hz). Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms en su [[frame]]")
    c.paso(said=[]).muestra("/odom", s(9), pose(0), source=2)                      # 1 s justo: ya no lo es, y todavía no se usa
    c.pide("base_link", "odom", s(8.4), s(9), reason="NOT_YET", text="odom → base_link: pediste t = 8.400 s y lo último de /odom "
           "es de 8.000 s (llega a 4 Hz); quien publica /odom lleva 1.0 s callado y ya lo publica otro nodo. Si el primero no "
           "vuelve, uso al otro")
    c.pide("base_link", "odom", s(7.5)).paso(said=[CALLADO.format("/odom", "1.0", "base_link")])
    c.muestra("/odom", s(9), pose(0), source=2, now=s(8.6))  # (el aviso dice lo de la última vez, no lo de la primera)
    c.pide("base_link", "odom", s(8.4), s(9), reason="NOT_YET", text="odom → base_link: pediste t = 8.400 s y lo último de /odom "
           "es de 8.000 s (llega a 4 Hz); quien publica /odom lleva 0.6 s callado y ya lo publica otro nodo. Si el primero no "
           "vuelve, uso al otro")
    c.muestra("/odom", s(8.25), pose(8.25), now=s(9))        # y vuelve
    c.pide("base_link", "odom", s(8.4), s(9), reason="NOT_YET", text="odom → base_link: pediste t = 8.400 s y lo último de /odom "
           "es de 8.250 s (llega a 4 Hz). Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms en su [[frame]]")
    c.muestra("/odom", s(8.5), pose(8.5), now=s(9))
    c.muestra("/odom", s(10) + 1, pose(0), source=2)         # ya: se vacía, y nunca contesta x = 4
    c.pide("base_link", "odom", s(9.5), reason="TOO_OLD", text="pediste t = 9.500 s y lo primero que tengo de /odom es de "
                                                               "10.000 s: empecé a escucharlo después")
    c.muestra("/odom", s(12), pose(8), source=1)             # el de antes ya no manda, y el plazo del nuevo empieza de cero
    c.pide("base_link", "odom", "LATEST").muestra("/odom", s(10.5), pose(1), source=2)
    c.pide("base_link", "odom", s(10.25)).pide("base_link", "odom", "LATEST")
    c.paso(counts="/odom", received=13, used=9, discarded={"OTHER_SOURCE": 4})
    yield c.paso(said=[CALLADO.format("/odom", "1.0", "base_link"), DOS.format("/odom", "base_link"),
                       "⚠ quien publicaba /odom calló 1.0 s y ahora lo publica otro: vacié el historial de base_link"])

    c = Caso("lo primero que llega trae otro reloj: no se queda con el lugar", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(9), clock=1, source=2).muestra("/odom", s(1.1), pose(1)).pide("base_link", "odom", s(1.1))
    yield c.paso(counts="/odom", received=2, used=1, discarded={"OTHER_CLOCK": 1})

    # Con un hold_ms enorme el plazo es el mismo
    for hold in (1500, 30_000):
        c = Caso(f"el dueño de un marco de 1 Hz puede callar 3 s, con hold_ms = {hold}",
                 {"frames": [marco("map"), marco("odom", "map", topic="/localizacion", hold_ms=hold)]}).escucha("odom", "map")
        for i, t in enumerate((1, 2.2, 2.9, 4)):             # con algo de desorden en la llegada
            c.muestra("/localizacion", s(t), pose(i)).muestra("/localizacion", s(t + 0.4), pose(50), source=2)
        c.pide("odom", "map", s(4.5)).paso(said=[DOS.format("/localizacion", "odom")])
        c.muestra("/localizacion", s(5.5), pose(50), source=2).muestra("/localizacion", s(7), pose(50), source=2)
        c.pide("odom", "map", s(5.5))                        # 3 s justo, y sigue valiendo hasta su hold_ms
        c.muestra("/localizacion", s(7) + 1, pose(60), source=2)
        c.pide("odom", "map", "LATEST", s(7.1)).pide("odom", "map", s(5.5), reason="TOO_OLD")
        yield c.paso(counts="/localizacion", received=11, used=5, discarded={"OTHER_SOURCE": 6}).paso(said=[
            DOS.format("/localizacion", "odom"), CALLADO.format("/localizacion", "3.0", "odom"),
            "⚠ quien publicaba /localizacion calló 3.0 s y ahora lo publica otro: vacié el historial de odom"])

    c = Caso("mientras no se conoce su periodo, el dueño puede callar 3 s", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(0)).muestra("/odom", s(4), pose(9), source=2).pide("base_link", "odom", "LATEST", s(4))
    c.muestra("/odom", s(4) + 1, pose(9), source=2).pide("base_link", "odom", "LATEST", s(4)).muestra("/odom", s(5), pose(9),
                                                                                                   source=2)
    yield c.paso(said=[CALLADO.format("/odom", "3.0", "base_link"),          # y no "dos nodos publican"
                       "⚠ quien publicaba /odom calló 3.0 s y ahora lo publica otro: vacié el historial de base_link"])

    c = Caso("el periodo sale de los 8 últimos", ROBOT).escucha("base_link", "odom")
    for t in (0.1, 0.2, 0.3, 0.4, 0.5, 1, 1.5, 2, 2.6, 3.2, 3.8, 64):              # los 8 últimos: 3 de 0.5, 3 de 0.6, …
        c.muestra("/odom", s(t), pose(t))                    # …0.1 y una pausa de un minuto. La mediana es 0.6
    c.muestra("/odom", s(65.8), pose(0), source=2).pide("base_link", "odom", "LATEST", s(66))
    yield c.muestra("/odom", s(65.8) + 1, pose(0), source=2).pide("base_link", "odom", "LATEST", s(66))

    c = Caso("la hora de llegada vuelve a empezar: su periodo se mide otra vez", ROBOT, grabacion=True)
    c.escucha("base_link", "odom")
    for i in range(5):
        c.muestra("/odom", s(1 + i / 4), pose(i), now=s(50 + i / 4))
    c.muestra("/odom", s(3), pose(5), now=s(1)).muestra("/odom", s(3.2), pose(99), source=2, now=s(3.9))
    yield c.muestra("/odom", s(3.5), pose(6), now=s(4)).pide("base_link", "odom", s(3.25))

    # Un intruso no cambia el motivo ni lo que contesta el dueño
    c = Caso("otro nodo, con otro reloj o con otro tipo: el dueño sigue igual", ROBOT).escucha("base_link", "odom")
    for i in range(3):
        c.muestra("/odom", s(1 + i * 0.1), pose(i))
    pregunta = {"reason": "NOT_YET", "text": "odom → base_link: pediste t = 1.250 s y lo último de /odom es de 1.200 s (llega a 10 "
                                             "Hz)" + ESPERA}
    c.muestra("/odom", s(1.21), pose(9), clock=1, source=2).pide("base_link", "odom", s(1.25), s(1.25), **pregunta)
    c.paso(wrong_type="Imu", topic="/odom", source=2, now=str(s(1.22))).pide("base_link", "odom", s(1.25), s(1.25), **pregunta)
    intruso = ("⚠ /odom llega de otro nodo, con reloj de simulación y este nodo usa el real: no uso esos datos, y lo del primero "
               "sigue valiendo. Los que sigan se cuentan sin repetirlo (frames.topics())")
    tipo = "⚠ /odom, de donde sale base_link, trae Imu y ahí va Odometry, Pose o Transform" + SIGUE
    c.muestra("/odom", s(1.3), pose(3)).pide("base_link", "odom", s(1.25)).paso(said=[intruso, tipo])
    c.muestra("/odom", s(1.31), pose(9), clock=1)            # del mismo dueño, sí
    reloj = "/odom llega con reloj de simulación y este nodo usa el real"
    c.pide("base_link", "odom", s(1.4), reason="OTHER_CLOCK", text=reloj + ". Con agmen run, todos los nodos usan el mismo")
    c.muestra("/odom", s(1.4), pose(4)).pide("base_link", "odom", s(1.4))
    c.muestra("/odom", s(2.4) + 1, pose(9), clock=1, source=2)                     # el dueño murió y solo llega lo del otro
    c.pide("base_link", "odom", s(2.5), reason="OTHER_CLOCK", text=reloj + ". Con agmen run, todos los nodos usan el mismo")
    c.paso(counts="/odom", received=9, used=5, discarded={"OTHER_CLOCK": 3, "WRONG_TYPE": 1})
    yield c.paso(said=[intruso, tipo, "⚠ " + reloj + SIGUE])


def dos_horas():
    """La hora de Agmen puede ir más lento que la real, más rápido, o detenerse."""
    def corrida(nombre):
        c = Caso(nombre, ROBOT).escucha("base_link", "odom")
        return c.muestra("/odom", s(0.1), pose(1), now=s(0.1), real=s(100.1), repeat=79, every=s(0.1))       # hasta 7.9 s

    duda = ("quien publica /odom, de donde sale base_link, calló, y otro nodo lo publica con una hora de antes: parece que volvió a "
            "empezar. Espero a ver cuál de los dos sigue")
    c = corrida("el simulador vuelve a empezar y la hora de este nodo se detiene: nunca contesta la corrida vieja")
    ahora = s(7.9)
    c.muestra("/odom", s(0.1), pose(50), source=2, now=ahora, real=s(108))         # 0.1 s callado: todavía es normal
    c.pide("base_link", "odom", s(2), ahora, s(108))
    for i in range(2, 13):                                   # y desde aquí no se sabe cuál vale…
        c.muestra("/odom", s(i * 0.1), pose(50 + i), source=2, now=ahora, real=s(107.9 + i * 0.1))
        if i in (2, 9, 10):
            c.pide("base_link", "odom", s(1), ahora, s(107.9 + i * 0.1), reason="NO_DATA", text=duda)
            c.pide("base_link", "odom", "LATEST", ahora, s(107.9 + i * 0.1), reason="NO_DATA", text=duda)
    c.pide("base_link", "odom", s(1.15), ahora, s(109.1)).pide("base_link", "odom", "LATEST", ahora, s(109.1))   # …hasta 1 s
    c.pide("base_link", "odom", s(3), ahora, s(109.2), reason="NOT_YET", text="odom → base_link: pediste t = 3.000 s y lo último de "
           "/odom es de 1.200 s (llega a 10 Hz). Sí llega, pero con una hora 6.7 s atrás de la de este nodo: quien lo publica "
           "volvió a empezar, o los relojes no coinciden")
    c.pide("base_link", "odom", s(3), ahora, s(119.1), reason="NOT_YET", text="odom → base_link: pediste t = 3.000 s y lo último de "
           "/odom es de 1.200 s (llega a 10 Hz). Dejó de llegar hace 10.0 s: revisa a quien lo publica")
    c.paso(counts="/odom", received=91, used=81, discarded={"OTHER_SOURCE": 10})
    yield c.paso(said=[CALLADO.format("/odom", "0.6", "base_link"),
                       "⚠ quien publicaba /odom calló 1.1 s y ahora lo publica otro: vacié el historial de base_link"])

    c = corrida("vuelve el dueño: el otro era un intruso con la hora atrasada")
    for i in range(1, 10):
        c.muestra("/odom", s(2 + i * 0.1), pose(50), source=2, now=s(7.9 + i * 0.1), real=s(107.9 + i * 0.1))
    c.pide("base_link", "odom", s(2), s(8.8), s(108.8), reason="NO_DATA", text=duda)
    c.muestra("/odom", s(8.8), pose(2), now=s(8.8), real=s(108.8))
    yield c.pide("base_link", "odom", s(2), s(8.8), s(108.8)).pide("base_link", "odom", "LATEST", s(8.8), s(108.8))

    # Una pausa de un minuto. Al salir, el otro habla primero
    for atras in (0, 5):
        c = corrida(f"una pausa no es un silencio: el otro va {atras} s atrás")
        for i in range(4):                                   # publicaban a la vez desde antes
            c.muestra("/odom", s(8 + i * 0.1 - atras), pose(50), source=2, now=s(8.05 + i * 0.1), real=s(108.05 + i * 0.1))
            c.muestra("/odom", s(8.1 + i * 0.1), pose(2), now=s(8.1 + i * 0.1), real=s(108.1 + i * 0.1))
        c.muestra("/odom", s(8.41 - atras), pose(50), source=2, now=s(8.41), real=s(108.41))
        c.muestra("/odom", s(8.45 - atras), pose(50), source=2, now=s(8.45), real=s(168.45))
        c.muestra("/odom", s(8.5 - atras), pose(50), source=2, now=s(8.5), real=s(168.5))
        c.pide("base_link", "odom", s(8.2), s(8.5), s(168.5))
        yield c.muestra("/odom", s(8.51), pose(3), now=s(8.51), real=s(168.51)).pide("base_link", "odom", s(8.2), s(8.5), s(168.5))

    c = Caso("cámara lenta, a la décima parte: uno de 1 Hz calla 10 s y no pierde su lugar", ROBOT).escucha("odom", "map")
    for i in range(6):
        c.muestra("/localizacion", s(20 + i), pose(i), real=s(100 + 10 * i))
        c.muestra("/localizacion", s(20.5 + i), pose(50), source=2, real=s(105 + 10 * i))
    c.pide("odom", "map", s(23.5), s(25.6), s(156)).paso(counts="/localizacion", received=12, used=6, discarded={"OTHER_SOURCE": 6})
    yield c.pide("odom", "map", s(27), s(26), s(160), reason="NOT_YET", text="map → odom: pediste t = 27.000 s y lo último de "
                 "/localizacion es de 25.000 s (llega a 1 Hz y su hold_ms, 1500, ya pasó)" + ESPERA)

    c = Caso("cámara lenta: cuánto se espera y cuándo se duda salen del tiempo real", ROBOT).escucha("base_link", "odom")
    for i in range(9):                                       # 10 Hz de Agmen, 1 Hz de verdad
        c.muestra("/odom", s(8 + i * 0.1), pose(i), real=s(100 + i))
    c.muestra("/odom", s(5), pose(50), source=2, now=s(8.9), real=s(109.4)).pide("base_link", "odom", s(8.35), s(8.9), s(109.4))
    c.muestra("/odom", s(5.1), pose(50), source=2, now=s(8.9), real=s(109.5) + 1)
    c.pide("base_link", "odom", s(8.35), s(8.9), s(109.6), reason="NO_DATA", text=duda)
    c.muestra("/odom", s(8.9), pose(9), real=s(110)).pide("base_link", "odom", s(8.35), s(8.9), s(110))
    c.pide("base_link", "odom", s(10.5), s(10.5), s(114), reason="NOT_YET", text="odom → base_link: pediste t = 10.500 s y lo último "
           "de /odom es de 8.900 s (llega a 10 Hz). Sí llega, pero con una hora 1.6 s atrás de la de este nodo: quien lo publica "
           "volvió a empezar, o los relojes no coinciden")
    c.muestra("/odom", s(9.9), pose(60), source=2, real=s(120)).pide("base_link", "odom", s(8.35), s(9.9), s(120))
    yield c.muestra("/odom", s(9.9) + 1, pose(61), source=2, real=s(121)).pide("base_link", "odom", "LATEST", s(9.9), s(121))

    c = Caso("con un dueño lento, el otro tiene que hablar más de 3 periodos", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(8), pose(1), real=s(100), repeat=9, every=s(0.9))                                   # hasta 15.2 y 107.2
    c.muestra("/odom", s(5), pose(50), source=2, now=s(15.2), real=s(107.3), repeat=6, every=1).pide("base_link", "odom", s(15))
    for i in range(1, 6):
        c.muestra("/odom", s(5 + i * 0.1), pose(50), source=2, now=s(15.2), real=s(107.3 + i * 0.5))
    c.pide("base_link", "odom", s(5.2), s(15.2), s(109.8), reason="NO_DATA", text=duda)
    c.muestra("/odom", s(5.6), pose(60), source=2, now=s(15.2), real=s(110.3))                               # habló 3 s; pide 2.7
    yield c.pide("base_link", "odom", s(5.6), s(15.2), s(110.3))

    c = Caso("cámara rápida: cada reloj con su plazo", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(1), real=s(100)).muestra("/odom", s(2), pose(2), real=s(100.1))            # 3 s de Agmen, 1 real
    c.muestra("/odom", s(3), pose(3), real=s(100.2)).muestra("/odom", s(12), pose(50), source=2, real=s(101.1))
    c.pide("base_link", "odom", s(3), s(12), s(101.1)).muestra("/odom", s(17), pose(60), source=2, real=s(101.7))
    yield c.pide("base_link", "odom", "LATEST", s(17), s(101.7))

    c = Caso("de 100 ms para abajo no se duda de nadie", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(8), pose(1), real=s(100), repeat=11, every=s(0.02)).muestra("/odom", s(5), pose(50), source=2, now=s(8.2),
                                                                                  real=s(100.3))
    c.pide("base_link", "odom", s(8.1)).muestra("/odom", s(5), pose(50), source=2, now=s(8.2), real=s(100.3) + 1)
    yield c.pide("base_link", "odom", s(8.1), reason="NO_DATA", text=duda)

    c = Caso("el simulador nuevo alcanza la hora vieja mientras se duda: también volvió a empezar", ROBOT)
    c.escucha("base_link", "map").muestra("/localizacion", s(1.5), pose(9))
    c.muestra("/odom", s(0.1), pose(1), real=s(100.1), repeat=17, every=s(0.1))    # una corrida de 1.7 s
    for i in range(1, 10):
        c.muestra("/odom", s(i * 0.1), pose(50 + i), source=2, now=s(1.7), real=s(101.8 + i * 0.1))
    c.pide("base_link", "odom", s(0.8), s(1.7), s(102.7), reason="NO_DATA", text=duda)
    c.muestra("/odom", s(1), pose(60), source=2, now=s(1.7), real=s(102.8))
    yield c.pide("base_link", "odom", s(1), s(1.7), s(102.8)).pide("base_link", "map", s(1), s(1.7), s(102.8), reason="NO_DATA",
                                                                   starts="/odom volvió a empezar, y de /localizacion")

    c = Caso("otro tipo de otro nodo, con la hora detenida: vale el tiempo real", ROBOT).escucha("base_link", "odom")
    malo = "lo que llega por /odom, de donde sale base_link, no sirve: su cuaternión mide 2 y una rotación mide 1"
    c.muestra("/odom", s(1), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0], real=s(100))
    c.paso(wrong_type="Imu", topic="/odom", source=2, now=str(s(4.5)), real=str(s(101)))
    c.pide("base_link", "odom", s(1), s(4.5), s(101), reason="NO_DATA", text=malo)
    c.muestra("/odom", s(2), pose(1), clock=1, source=2, now=s(4.5), real=s(101))      # ni borra lo del dueño otro reloj
    yield c.pide("base_link", "odom", s(1), s(4.5), s(101), reason="NO_DATA", text=malo)

    c = Caso("cámara rápida, por 10: el dueño se cuida con el tiempo real", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(1), real=s(100), repeat=20, every=s(0.01))       # (los dos relojes suman lo mismo aquí)
    c.muestra("/odom", s(10.19), pose(50), source=2, real=s(101.09))               # 9 s de Agmen, 0.9 s de verdad
    c.pide("base_link", "odom", s(1.1), s(10.2), s(101.1)).muestra("/odom", s(11.3), pose(60), source=2, real=s(101.2))
    yield c.pide("base_link", "odom", "LATEST", s(11.3), s(101.2))

    c = Caso("se empieza a escuchar un topic que va por otra corrida", ROBOT).escucha("odom", "map")
    for i in range(9):
        c.muestra("/localizacion", s(i), pose(i))
    c.escucha("base_link", "map").muestra("/odom", s(0.4), pose(1), now=s(8)).muestra("/odom", s(0.5), pose(2), now=s(8))
    tarde = ("/odom, que se empezó a escuchar después, trae una hora de antes que la de /localizacion, y de /localizacion, de donde "
             "sale odom, no ha llegado nada desde entonces: lo de antes no se junta con lo nuevo. Si /localizacion se publica una "
             "sola vez, declara odom como marco fijo, o repítelo, por ejemplo una vez por segundo")
    c.pide("base_link", "map", s(0.5), s(8), reason="NO_DATA", text=tarde).pide("base_link", "odom", s(0.45), s(8))
    c.pide("odom", "map", s(5), s(8)).muestra("/localizacion", s(0.5), pose(50), now=s(8)).muestra("/odom", s(0.6), pose(3), now=s(8))
    yield c.pide("base_link", "map", s(0.6), s(8)).pide("base_link", "map", "LATEST", s(8))

    c = Caso("un sensor con la hora loca no estorba a los caminos que no pasan por él, ni con un árbol nuevo", ROBOT)
    c.escucha("FR_hip", "base_link").escucha("odom", "map").muestra("/patas/estado", s(500), [0.1, 0.2], now=s(8))
    c.muestra("/localizacion", s(8), pose(1)).escucha("base_link", "map").muestra("/odom", s(8.2), pose(2)).pide("base_link", "map",
                                                                                                              s(8.2))
    c.muestra("/patas/estado", s(500.1), [0.3, 0.2], now=s(8.2)).muestra("/odom", s(8.3), pose(2))
    c.pide("FR_hip", "map", s(8.2), reason="NO_DATA")
    yield c.arbol(ROBOT).pide("FR_hip", "odom", s(8.2), reason="TOO_OLD", text="pediste t = 8.200 s y de /patas/estado solo sirve lo "
                              "que hay desde t = 500.100 s: lo de antes ya no, porque /odom, que se empezó a escuchar después, trae "
                              "una hora de antes que la de /patas/estado. Pregunta otra vez en un momento")

    c = Caso("en una grabación no se duda: los tramos ya separan las corridas", ROBOT, grabacion=True).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(1)).muestra("/odom", s(2), pose(2)).muestra("/odom", s(0.5), pose(9), source=2, now=s(4))
    yield c.pide("base_link", "odom", s(1.5)).pide("base_link", "odom", "LATEST")

    c = Caso("se empieza a escuchar un topic que llega 1 s tarde: es normal", ROBOT).escucha("odom", "map").escucha("base_link", "map")
    c.muestra("/localizacion", s(8), pose(1)).muestra("/odom", s(7), pose(2), now=s(8)).muestra("/odom", s(8), pose(3), now=s(9))
    yield c.pide("base_link", "map", s(8), s(9))


def huecos():
    c = Caso("no se interpola sobre un hueco", ROBOT).escucha("base_link", "odom").escucha("odom", "map")
    c.escucha("FR_hip", "base_link")
    c.muestra("/odom", s(1), pose(0))
    c.muestra("/patas/estado", s(2), [0.5, 0.5])
    # hold_ms = 1500: hasta 1.5 s sí se interpola
    c.muestra("/localizacion", s(3), pose(0)).muestra("/localizacion", s(4.5), pose(3)).muestra("/odom", s(6), pose(10))
    c.muestra("/localizacion", s(6.1), pose(9)).muestra("/odom", s(7), pose(20))
    hueco = "entre t = 1.000 s y t = 6.000 s no llegó nada que sirva de /odom (5.0 s): no se sabe dónde estuvo base_link en t = "
    lento = ". Si cambia despacio, ponle hold_ms = 5000 o más en su [[frame]]"
    c.pide("base_link", "odom", s(3), reason="NO_DATA", text=hueco + "3.000 s" + lento)
    c.pide("base_link", "odom", s(1) + 1, reason="NO_DATA", text="entre t = 1.000000000 s y t = 6.000000000 s no llegó nada "
           "que sirva de /odom (5.0 s): no se sabe dónde estuvo base_link en t = 1.000000001 s" + lento)
    c.pide("base_link", "odom", s(1)).pide("base_link", "odom", s(6)).pide("base_link", "odom", s(6.5))      # y 1 s justo sí
    c.muestra("/odom", s(8) + 1, pose(30)).pide("base_link", "odom", s(7.5), reason="NO_DATA", text="entre t = 7.000 s y t = "
           "8.000 s no llegó nada que sirva de /odom (1.0 s): no se sabe dónde estuvo base_link en t = 7.500 s. Si cambia "
           "despacio, ponle hold_ms = 1001 o más en su [[frame]]")
    c.pide("odom", "map", s(3.5)).pide("odom", "map", s(6.0) + 1, reason="NO_DATA", text="entre t = 4.500 s y t = 6.100 s no "
           "llegó nada que sirva de /localizacion (1.6 s), y su hold_ms, 1500, ya pasó: no se sabe dónde estuvo odom en t = "
           "6.000 s. Si cambia despacio, ponle hold_ms = 1600 o más en su [[frame]]")
    c.pide("base_link", "map", s(3.5), reason="NO_DATA", text=hueco + "3.500 s" + lento)
    c.pide("base_link", "map", s(6.05), reason="NO_DATA", starts="entre t = 4.500 s y t = 6.100 s no llegó nada que sirva de "
                                                                 "/localizacion (1.6 s)")
    # Un hueco gana sobre NOT_YET: esperar no lo arregla
    c.pide("FR_hip", "odom", s(3), reason="NO_DATA", text=hueco + "3.000 s" + lento)
    # Una articulación que mandó nan un buen rato también deja un hueco; en ella hold_ms no existe
    for t in (3, 3.5, 4):
        c.muestra("/patas/estado", s(t), [None, 0.5])
    c.muestra("/patas/estado", s(5), [1.5, 0.5]).pide("FR_calf", "FR_hip", s(3.2))
    yield c.pide("FR_hip", "base_link", s(3.2), reason="NO_DATA", text="entre t = 2.000 s y t = 5.000 s no llegó nada que sirva "
                 "de /patas/estado (3.0 s): no se sabe dónde estuvo FR_hip en t = 3.200 s")

    # La misma pregunta, en vivo, después de llegar la muestra siguiente, y en una grabación: hold_ms vale igual
    for grabada in (False, True):
        c = Caso("hold_ms dentro de un hueco" + (", en una grabación" if grabada else ""), ROBOT, grabacion=grabada)
        c.escucha("odom", "map").muestra("/localizacion", s(1), pose(0)).muestra("/localizacion", s(2), pose(3, yaw=1))
        for _ in range(2):
            c.pide("odom", "map", s(3)).pide("odom", "map", s(3.5))
            c.pide("odom", "map", s(3.5) + 1, reason="NO_DATA" if _ else "NOT_YET")
            c.muestra("/localizacion", s(6), pose(9))
        yield c

    c = Caso("una grabación donde cambia quien publica: se guarda todo, y no se unen", ROBOT, grabacion=True)
    c.escucha("base_link", "odom").muestra("/odom", s(1), pose(7)).muestra("/odom", s(2), pose(8))
    c.muestra("/odom", s(2), pose(0), source=2, now=s(5.1)).muestra("/odom", s(2.4), pose(0), source=2, now=s(5.2))
    c.muestra("/odom", s(2.9), pose(1), source=2, now=s(5.4))
    c.pide("base_link", "odom", s(1.5)).pide("base_link", "odom", s(2)).pide("base_link", "odom", s(2.6))
    c.pide("base_link", "odom", s(2.2), reason="NO_DATA", text="entre t = 2.000 s y t = 2.400 s cambió quien publica /odom, y no "
           "se une lo de uno con lo del otro: no se sabe dónde estuvo base_link en t = 2.200 s")
    yield c.paso(said=["⚠ quien publicaba /odom calló 3.1 s y ahora lo publica otro: no uno lo de los dos en base_link",
                       "⚠ /odom trae muestras en desorden (una de 0.000000001 s antes que la última)" + SIGUE])


def usos():
    c = Caso("puntos, vectores y poses", ROBOT).escucha("FR_calf", "map")
    rng = random.Random(7)
    for t in (1, 2):
        c.muestra("/odom", s(t), numeros(rng, 3, 2) + cuaternion_al_azar(rng))
        c.muestra("/localizacion", s(t), numeros(rng, 3, 2) + cuaternion_al_azar(rng))
        c.muestra("/patas/estado", s(t), numeros(rng, 2, 3))
    for a, b in (("laser", "map"), ("map", "FR_calf"), ("laser", "base_link"), ("laser", "laser")):
        c.usa(a, b, s(1.3), numeros(rng, 3, 5), numeros(rng, 3, 5), numeros(rng, 3, 5) + cuaternion_al_azar(rng))
    return c


def espera():
    """La lista de un @frames.on."""
    c = Caso("los mensajes que esperan", ROBOT)
    c.paso(on={"source": "laser", "target": "odom", "max_wait": str(s(0.2)), "queue": 3})

    def llega(i, at, now, *out):
        return c.paso(message=i, at=str(s(at)), now=str(s(now)), out=[dict(zip(("id", "reason", "text"), x)) for x in out])

    def pasa(now, *out):
        return c.paso(pump=str(s(now)), out=[dict(zip(("id", "reason", "text"), x)) for x in out])

    llega(1, 1, 10)                                          # NO_DATA: recién se empieza a escuchar
    c.muestra("/odom", s(0.9), pose(0), now=s(10.05))
    llega(2, 1.1, 10.06)                                     # NOT_YET
    pasa(10.19)
    c.muestra("/odom", s(1.0), pose(1), now=s(10.19))
    pasa(10.19, (1, ""))
    c.muestra("/odom", s(1.2), pose(2), now=s(10.3))
    pasa(10.3, (2, ""))                                      # venció, pero ya se puede: se entrega
    for i in range(3, 6):
        llega(i, i, 10.3)
    llega(6, 6, 10.31, (3, "QUEUE_FULL", "se juntaron más de 3 mensajes esperando (el más viejo, por NOT_YET): sube queue="))
    pasa(10.49)
    pasa(10.5, (4, "NOT_YET"), (5, "NOT_YET"))               # justo a los 0.2 s
    c.muestra("/odom", s(6.5), pose(3), now=s(10.505))
    llega(7, 1.1, 10.505, (6, "NO_DATA"), (7, ""))           # un hueco: no se espera
    yield llega(8, 0.5, 10.6, (8, "TOO_OLD"))

    c = Caso("esperar siempre: el max_wait más grande que hay", ROBOT)
    c.paso(on={"source": "laser", "target": "odom", "max_wait": str(2**63 - 1), "queue": 3})
    c.paso(message=1, at=str(s(1)), now=str(s(1_800_000_000)), out=[])
    c.muestra("/odom", s(0.9), pose(0)).paso(pump=str(s(3_000_000_000)), out=[])     # 38 años después
    yield c.muestra("/odom", s(1.0), pose(1)).paso(pump=str(s(3_000_000_000)), out=[{"id": 1, "reason": ""}])


def otro_marco_del_mismo_topic():
    """Lo que un topic mandó antes de que un marco saliera de él no es de ese marco."""
    dos = {"frames": [marco("odom"), marco("base", "odom", topic="/odom"), marco("sombra", "base", topic="/odom")]}
    c = Caso("dos marcos del mismo topic, y un árbol nuevo agrega otro", dos).escucha("sombra", "odom")
    c.muestra("/odom", s(1), pose(1)).muestra("/odom", s(2), pose(2)).pide("sombra", "odom", s(1.5))
    tres = {"frames": [*dos["frames"][:2], marco("sombra", "odom", topic="/odom"), marco("nuevo", "base", topic="/odom")]}
    c.arbol(tres).pide("base", "odom", s(1.5))
    c.pide("nuevo", "base", s(1.5), reason="NO_DATA").pide("sombra", "odom", s(2), reason="NO_DATA")
    c.muestra("/odom", s(2), pose(3)).pide("nuevo", "odom", s(2)).pide("sombra", "odom", s(2))
    c.pide("nuevo", "odom", s(1.5), reason="TOO_OLD").pide("base", "odom", s(1.5))
    c.muestra("/odom", s(3), [math.nan, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    c.muestra("/odom", s(3), pose(4)).pide("nuevo", "sombra", s(2.5))
    return c.pide("sombra", "base", s(14), reason="NOT_YET")


def lo_malo_de_antes():
    """Lo último de un topic no sirvió, y eso solo se dice de los marcos que ya salían de él."""
    arbol = {"frames": [marco("mapa"), marco("odom", "mapa"), marco("base", "odom", topic="/odom")]}
    malo = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    dice = {"reason": "NO_DATA", "text": "lo que llega por /odom, de donde sale base, no sirve: su cuaternión mide 0 y una "
                                          "rotación mide 1"}
    c = Caso("lo malo de antes no es del marco nuevo, y lo de después sí", arbol).escucha("base", "odom")
    c.muestra("/odom", s(1), malo).pide("base", "odom", s(1), **dice)
    c.arbol({"frames": [*arbol["frames"][:2], marco("base", "mapa", topic="/odom")]})
    c.pide("base", "mapa", s(1), reason="NO_DATA", text="acabo de empezar a escuchar /odom, de donde sale base, y todavía no "
                                                               "llega nada. Pregunta otra vez en un momento, o usa @frames.on, que espera")
    return c.muestra("/odom", s(2), malo).pide("base", "mapa", s(2), **dice)


def otro_tipo_en_el_topic():
    """Si cambia lo que trae un topic, es otro: sus cuentas y su última hora no siguen."""
    def brazo(*nombres):
        return {"frames": [marco("o"), *(marco(n, "o", joint=n, axis=[0.0, 0.0, 1.0]) for n in nombres)],
                "joints": [{"name": "g", "state": "/x", "names": list(nombres)}]}

    c = Caso("un topic pasa de pose a articulaciones, y de una a dos", {"frames": [marco("o"), marco("a", "o", topic="/x")]})
    c.escucha("a", "o").muestra("/x", s(5), pose(1)).paso(counts="/x", received=1, used=1, discarded={})
    for i, nombres in enumerate((["a"], ["a", "b"]), 1):
        c.arbol(brazo(*nombres)).paso(counts="/x", received=0, used=0, discarded={})
        c.o.log = {}
        c.muestra("/x", s(5 - i / 2), [0.5] * i).pide("a", "o", s(5 - i / 2))
        c.paso(counts="/x", received=1, used=1, discarded={})
    return c


def tope_de_muestras():
    c = Caso("el tiempo casi no avanza: se guardan las 20 000 últimas", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(1), every=1000, repeat=20_001)
    c.pide("base_link", "odom", s(1), reason="TOO_OLD")
    return c.pide("base_link", "odom", s(1) + 1000)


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
    c.muestra("/patas/estado", s(3), [0.25, -0.5]).pide("FR_calf", "base_link", s(3)).muestra("/patas/estado", s(2.5), [9.0, 9.0])
    c.paso(counts="/patas/estado", received=5, used=4, discarded={"OUT_OF_ORDER": 1})     # las cuentas siguen
    renombrado = json.loads(json.dumps(cambiado))            # en el mismo lugar del mensaje, otra articulación
    renombrado["joints"][0]["names"] = ["FR_calf", "FR_thigh"]
    por = {f["name"]: f for f in renombrado["frames"]}
    por["FR_hip"]["joint"] = "FR_thigh"
    c.arbol(renombrado).pide("FR_calf", "FR_hip", s(3))
    return c.pide("FR_hip", "base_link", s(3), reason="NO_DATA")


def interpolar():
    media = {"frames": [marco("a"), marco("b", "a", topic="/b")]}
    q = cuaternion_al_azar(random.Random(1))
    for nombre, qa, qb in (("casi iguales", SIN_GIRO, [1e-9, 0.0, 0.0, 1.0]),
                           ("un giro de 0.4 microrradianes", SIN_GIRO, [2e-7, 0.0, 0.0, 1.0]),
                           ("un giro de 0.4 milirradianes", SIN_GIRO, [0.0, 2e-4, 0.0, 1.0]),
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
    # A media vuelta exacta hay dos caminos igual de cortos: va por el de los signos que traen
    for signo in (1.0, -1.0):
        c = Caso(f"interpolar: media vuelta exacta, w = {signo:g}", media).escucha("b", "a")
        c.muestra("/b", s(1), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, signo]).muestra("/b", s(1.5), [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0])
        yield c.paso(lookup={"source": "b", "target": "a", "at": str(s(1.25)), "now": None}, translation=CEROS,
                     rotation=[0.0, 0.0, math.sqrt(0.5), signo * math.sqrt(0.5)], age=0.0, held=False)


def sostenidos():
    """Dos marcos sostenidos a la vez, y cada mitad de una consulta con dos instantes."""
    arbol = {"frames": [marco("a"), marco("b", "a", topic="/b", hold_ms=3000), marco("c", "b", topic="/c", hold_ms=3000),
                        marco("d", "c", topic="/d")]}
    for hueco in (False, True):
        c = Caso("dos marcos sostenidos: la edad es la del más viejo" + (", dentro de un hueco" if hueco else ""), arbol)
        c.escucha("d", "a").muestra("/b", s(1), pose(1, yaw=1)).muestra("/c", s(2), pose(2, yaw=1))
        c.muestra("/d", s(2.5), pose(1)).muestra("/d", s(3), pose(3)).muestra("/d", s(3.5), pose(3))
        if hueco:
            c.muestra("/b", s(9), pose(9)).muestra("/c", s(9), pose(9))
        c.pide("c", "a", s(3)).pide("a", "c", s(3)).pide("d", "a", s(3)).pide("d", "a", s(3), s(4)).pide("d", "c", s(3))
        c.dos("d", s(3), "a", s(3), "c").dos("a", s(3), "d", s(3), "c").dos("c", s(3), "b", s(2.5), "a")
        yield c
    c = Caso("lo mismo, con el más viejo del otro lado", arbol).escucha("c", "a")
    c.muestra("/c", s(1), pose(1)).muestra("/b", s(2), pose(2)).pide("c", "a", s(3)).pide("a", "c", s(3))
    yield c.muestra("/c", s(9), pose(9)).muestra("/b", s(9), pose(9)).pide("c", "a", s(3)).pide("a", "c", s(3))
    c = Caso("la edad con dos instantes: si una no se sabe, no se sabe", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(1))
    c.dos("base_link", "LATEST", "base_link", s(1), "odom").dos("base_link", s(1), "base_link", "LATEST", "odom")
    yield c.dos("base_link", s(1), "laser", "LATEST", "odom", s(1.5)).dos("laser", "LATEST", "base_link", s(1), "odom", s(1.5))


def numeros_raros():
    c = Caso("infinito, y un cuaternión justo dentro y justo fuera de lo que se acepta", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", s(1), pose(0))
    c.muestra("/odom", s(1.2), [math.inf, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    c.pide("base_link", "odom", s(1.2), reason="NOT_YET", starts="odom → base_link: pediste t = 1.200 s y lo último de /odom es de "
           "1.000 s. Lo que llegó después no sirve: trae NaN o infinito")
    c.muestra("/odom", s(1.4), [5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0011]).pide("base_link", "odom", s(1.4), reason="NOT_YET")
    c.muestra("/odom", s(1.3), pose(9))                      # la mala también movió la hora: esto ya es desorden
    c.pide("base_link", "odom", s(1.3), reason="NOT_YET")
    c.muestra("/odom", s(1.4), [5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0009]).pide("base_link", "odom", s(1.4)).pide("base_link", "odom",
                                                                                                             s(1.1))
    yield c.paso(counts="/odom", received=5, used=2, discarded={"BAD_SAMPLE": 2, "OUT_OF_ORDER": 1})

    c = Caso("posiciones enormes: nunca contesta algo que no es un número", ROBOT).escucha("FR_hip", "map")
    q = [0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)]
    c.muestra("/odom", s(1), [1.7e308, 0.0, 0.0, *SIN_GIRO]).muestra("/odom", s(1.5), [-1.7e308, 0.0, 0.0, *SIN_GIRO])
    c.paso(lookup={"source": "base_link", "target": "odom", "at": str(s(1.25)), "now": None}, translation=[0.0, 0.0, 0.0],
           rotation=SIN_GIRO, age=0.0, held=False)
    c.muestra("/localizacion", s(1.5), [1.7e308, 1.7e308, 0.0, *q])
    c.muestra("/odom", s(2), [1.7e308, 1.7e308, 0.0, *SIN_GIRO])
    grande = ("las posiciones del camino son tan grandes que la cuenta no da un número. Revisa que sus topics las manden en "
              "metros")
    c.pide("base_link", "map", s(2), reason="NO_DATA", text=grande)
    yield c.paso(lookup={"source": "base_link", "source_time": str(s(2)), "target": "map", "target_time": str(s(2)),
                         "fixed": "odom", "now": None}, reason="NO_DATA", text=grande)

    # Un eje no tiene que medir 1, ni tener un tamaño normal
    for largo in (1e308, 5e-324):
        doc = json.loads(json.dumps(ROBOT))
        next(f for f in doc["frames"] if f["name"] == "FR_hip")["axis"] = [largo, 0.0, largo]
        c = Caso(f"un eje de {largo:g}", doc).escucha("FR_hip", "base_link").muestra("/patas/estado", s(1), [1.0, 0.0])
        q = math.sin(0.5) * math.sqrt(0.5)
        hip = next(f for f in ROBOT["frames"] if f["name"] == "FR_hip")
        yield c.paso(lookup={"source": "FR_hip", "target": "base_link", "at": str(s(1)), "now": None},
                     translation=hip["translation"], rotation=[q, 0.0, q, math.cos(0.5)], age=0.0, held=False)

    c = Caso("muchas muestras en poco tiempo: se guardan todas", ROBOT).escucha("base_link", "odom")
    for i in range(151):
        c.muestra("/odom", s(i * 0.01), pose(i))
    yield c.pide("base_link", "odom", s(0.005)).pide("base_link", "odom", s(1.495))


def lo_que_nadie_miraba():
    """Lo que encontró el módulo de JavaScript (python/test_panel_js.py) y ningún caso probaba."""
    for hold in (0, 5000):
        odom = {"frames": [marco("odom"), marco("base", "odom", topic="/odom", hold_ms=hold)]}
        c = Caso(f"en una grabación, volver a empezar borra las marcas de cambio de dueño, hold_ms {hold}", odom, grabacion=True)
        c.escucha("base", "odom")
        for t, quien in ((0, 1), (2, 1), (9, 2), (1, 2), (4, 2)):    # la marca queda en 2 s, que después es otra hora
            c.muestra("/odom", s(t), pose(t), source=quien)
        yield c.pide("base", "odom", s(2.5)) if hold else c.pide("base", "odom", s(2.5), reason="NO_DATA", text="entre t = 1.000 s y "
            "t = 4.000 s no llegó nada que sirva de /odom (3.0 s): no se sabe dónde estuvo base en t = 2.500 s. Si cambia despacio, "
            "ponle hold_ms = 3000 o más en su [[frame]]")

    c = Caso("50 s a 100 Hz: el historial se recorta muchas veces, y cada hora sigue con su pose", ROBOT).escucha("FR_hip", "odom")
    rng, n = random.Random(11), 23                           # cada pose dura 23 muestras
    for i in range(220):
        t = s(i * n * 0.01)
        c.muestra("/odom", t, numeros(rng, 3, 9) + cuaternion_al_azar(rng), repeat=n, every=s(0.01))
        c.muestra("/patas/estado", t, numeros(rng, 2, 3), repeat=n, every=s(0.01))
        if i % 11 == 10:
            fin = s((i * n + n - 1) * 0.01)
            c.pide("FR_hip", "odom", fin - rng.randrange(s(10))).pide("FR_hip", "odom", t - rng.randrange(s(0.01)))
    yield c.pide("FR_hip", "odom", fin - s(10)).pide("FR_hip", "odom", fin - s(10) - 1, reason="TOO_OLD")

    c = Caso("a un marco sostenido se le pregunta por el futuro", {"frames": [marco("odom"), marco("base", "odom", topic="/odom",
                                                                                                   hold_ms=3000)]})
    c.escucha("base", "odom").muestra("/odom", s(9.9), pose(1)).muestra("/odom", s(10), pose(2)).pide("base", "odom", s(12), s(12))
    yield c.pide("base", "odom", s(14), s(12), s(12), reason="NOT_YET", text="odom → base: pediste t = 14.000 s y lo último de /odom es "
                 "de 10.000 s (llega a 10 Hz y su hold_ms, 3000, ya pasó). Ese instante es 2.0 s después de ahora")

    for grabada in (False, True):
        c = Caso("un hueco de más de 10 s: hold_ms no es para eso" + (", en una grabación" if grabada else ""), ROBOT,
                 grabacion=grabada).escucha("base_link", "odom").muestra("/odom", s(1), pose(0)).muestra("/odom", s(11) + 1, pose(1))
        c.pide("base_link", "odom", s(6), reason="NO_DATA", text="entre t = 1.000 s y t = 11.000 s no llegó nada que sirva de /odom "
               "(10.0 s): no se sabe dónde estuvo base_link en t = 6.000 s")
        c = c.muestra("/odom", s(21) + 1, pose(2))           # 10 s justos sí
        yield c.pide("base_link", "odom", s(16), reason="NO_DATA", text="entre t = 11.000 s y t = 21.000 s no llegó nada que sirva de "
                     "/odom (10.0 s): no se sabe dónde estuvo base_link en t = 16.000 s. Si cambia despacio, ponle hold_ms = 10000 o "
                     "más en su [[frame]]")

    for nombres in (("abce", "abcf"), ("abcf", "abce")):
        yield Caso(f"dos nombres igual de parecidos, {' y '.join(nombres)}: el último en orden alfabético", {
            "frames": [marco(x) for x in nombres]}).pide("abcd", "abce", 0, reason="UNKNOWN_FRAME",
                                                         text="'abcd' no está en /frames. ¿Quisiste decir 'abcf'?")

    # Las horas salen de las cifras del entero: un double de 2026, en segundos, ya no distingue 100 ns
    hoy = 1_790_000_000_123_456_789
    c = Caso("dos horas de 2026 a 37 ns una de otra se escriben distintas", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", hoy, pose(1)).pide("base_link", "odom", hoy + 37, reason="NOT_YET", text="odom → base_link: pediste t = "
        "1790000000.123456826 s y lo último de /odom es de 1790000000.123456789 s" + ESPERA)
    c.pide("base_link", "odom", hoy - 200, reason="TOO_OLD", text="pediste t = 1790000000.123456589 s y lo primero que tengo de "
           "/odom es de 1790000000.123456789 s: empecé a escucharlo después")
    c.pide("base_link", "odom", hoy + 1500, reason="NOT_YET", text="odom → base_link: pediste t = 1790000000.123458 s y lo último de "
           "/odom es de 1790000000.123457 s" + ESPERA)
    yield c.pide("base_link", "odom", hoy + s(0.9999), reason="NOT_YET", text="odom → base_link: pediste t = 1790000001.123 s y lo "
                 "último de /odom es de 1790000000.123 s" + ESPERA)
    c = Caso("las horas antes de 1970 y las que redondean al segundo siguiente", ROBOT).escucha("base_link", "odom")
    c.muestra("/odom", -hoy, pose(1)).pide("base_link", "odom", 37 - hoy, reason="NOT_YET", text="odom → base_link: pediste t = "
        "-1790000000.123456752 s y lo último de /odom es de -1790000000.123456789 s" + ESPERA)
    c.muestra("/odom", s(1_790_000_000) - 400_000, pose(1))
    yield c.pide("base_link", "odom", s(1_790_000_000) + 1_000_000, reason="NOT_YET", starts="odom → base_link: pediste t = "
                 "1790000000.001 s y lo último de /odom es de 1790000000.000 s")
    # En las chicas, a la mitad exacta decide el double, como siempre: 0.0025 es un poco más que su mitad, y 0.0625 no
    for atras, dice in ((2_500_000, "0.003"), (62_500_000, "0.062")):
        c = Caso(f"redondear {atras} ns", ROBOT).escucha("base_link", "odom").muestra("/odom", s(1), pose(1))
        yield c.muestra("/odom", s(1) - atras, pose(1)).paso(said=[f"⚠ /odom trae muestras en desorden (una de {dice} s antes que la "
                                                                   f"última)" + SIGUE])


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
    fuentes = {x: 1 for x in relojes}
    for a in nombres:
        c.escucha(a, "m0")
    for _ in range(25):
        for x in relojes:
            relojes[x] += s(rng.choice((0.02, 0.2, 0.5, 0.9, 0.9, 1.3)))
            atras = s(rng.uniform(0.0, 0.8)) if rng.random() < 0.1 else 0
            if rng.random() < 0.01:
                relojes[x] = max(0, relojes[x] - s(4))
            if rng.random() < 0.02:
                fuentes[x] += 1
            otra = 100 if rng.random() < 0.05 else fuentes[x]
            c.muestra(x, relojes[x] - atras, valor_al_azar(rng, tree, x, 0.05), source=otra, now=relojes[x])
    fin = max(relojes.values(), default=s(1))
    for _ in range(12):
        a, b = rng.choice(nombres), rng.choice(nombres)
        c.pide(a, b, rng.choice(("LATEST", rng.randint(0, fin), rng.randint(max(0, fin - s(3)), fin))), fin)
        c.dos(a, rng.randint(fin // 2, fin), b, rng.randint(fin // 2, fin), rng.choice(nombres), fin)
    return c


NO_SON = ": las poses que salen de {} no son del instante que dicen. "
REVISA = "evisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)"


def medido(topic, nombre, va, error="0.6 ms"):
    return (f"{topic} viene de {nombre}, y su reloj va {va} respecto al de esta computadora (±{error})" + NO_SON.format(topic)
            + "No se sabe cuál de los dos relojes está mal: r" + REVISA)


def antes(topic, cuanto):
    return f"{topic} llega {cuanto} antes de la hora que trae, y nada se mide antes de que pase" + NO_SON.format(topic)


AQUI = "Lo publica un nodo de esta computadora: revisa su t_data, que es la hora de Agmen a la que se midió"


def alla(quien):
    return f"Viene de {quien}: su reloj va adelantado, el de aquí va atrasado, o su nodo pone mal el t_data. Primero r" + REVISA


def su_nodo(quien):
    return (f"Lo publica un nodo de {quien}, y su reloj sí coincide con el de aquí: revisa su t_data, que es la hora de Agmen a la "
            f"que se midió")


def reloj_de_otra():
    """RFC 0013 §3.9 y RFC 0011 §3.6: agmen run midió la diferencia. No se corrige: la respuesta es la misma, y lo dice."""
    c = Caso("la diferencia de reloj con otra computadora", ROBOT).escucha("laser", "map").escucha("FR_hip", "base_link")
    err, ms = 600_000, 1_000_000
    for i in range(3):
        c.muestra("/localizacion", s(i), pose(0.1 * i), host="127.0.0.1", wall=s(i))
        c.muestra("/odom", s(i), pose(i), host="10.0.0.2", wall=s(i) + 5 * ms)
        c.muestra("/patas/estado", s(i), [0.1 * i, 0.0], host="10.0.0.3", wall=s(i) + 5 * ms)
    c.pide("laser", "odom", s(1))                            # nadie ha dicho nada de los relojes
    c.relojes(s(2), _10_0_0_2=("robot", 10 * ms, err), _10_0_0_3=("brazo", -9 * ms, err)).pide("laser", "odom", s(1))
    c.relojes(s(2), _10_0_0_2=("robot", 10 * ms + 1, err)).pide("laser", "odom", s(1)).avisa(medido("/odom", "robot", "10.0 ms adelantado"))
    primero = "⚠ " + medido("/odom", "robot", "10.0 ms adelantado")
    c.paso(said=[primero])
    c.relojes(s(2), _10_0_0_2=("robot", 30 * ms, err))
    treinta = medido("/odom", "robot", "30.0 ms adelantado")
    c.pide("laser", "odom", "LATEST", s(2.1)).avisa(treinta).pide("laser", "map", s(1.5)).avisa(treinta)
    c.pide("odom", "map", s(1)).pide("FR_hip", "base_link", s(1)).pide("laser", "base_link", s(1)).pide("FR_hip", "laser", s(1))
    # La misma diferencia con otro ± o con otro nombre: el texto también cambia
    c.relojes(s(2), _10_0_0_2=("robot", 30 * ms, 2 * err)).pide("laser", "odom", s(1)).avisa(medido("/odom", "robot", "30.0 ms adelantado", "1.2 ms"))
    c.relojes(s(2), _10_0_0_2=("go2", 30 * ms, 2 * err)).pide("laser", "odom", s(1)).avisa(medido("/odom", "go2", "30.0 ms adelantado", "1.2 ms"))
    c.relojes(s(2), _10_0_0_2=("robot", 30 * ms, err)).pide("laser", "odom", s(1)).avisa(treinta)
    c.dos("laser", s(0.5), "base_link", s(1.5), "odom").avisa(treinta).dos("odom", s(0.5), "map", s(1.5), "map")
    c.pide("laser", "odom", s(3), s(3), reason="NOT_YET", starts="odom → base_link").avisa(treinta)
    c.pide("laser", "odom", s(-1), s(3), reason="TOO_OLD", starts="pediste").avisa(treinta)
    # El mismo reloj en otros topics: se dice del que más difiere, y de cada computadora sale un aviso
    c.escucha("FR_hip", "odom").avisa(treinta).relojes(s(2), _10_0_0_2=("robot", 30 * ms, err), _10_0_0_3=("brazo", -3500 * ms, 2 * err))
    brazo = medido("/patas/estado", "brazo", "3.50 s atrasado", "1.2 ms")
    c.pide("FR_hip", "odom", s(1)).avisa(brazo).pide("FR_hip", "base_link", s(1)).avisa(brazo).pide("laser", "odom", s(1)).avisa(treinta)
    c.dos("laser", s(1), "FR_hip", s(1), "odom").avisa(brazo).paso(said=[primero, "⚠ " + brazo])
    # Bien otra vez es por debajo de 8 ms. Sin medida no se dice nada, y sigue contando como mal
    c.relojes(s(2), _10_0_0_2=("robot", 8 * ms, err)).pide("laser", "odom", s(1)).avisa(medido("/odom", "robot", "8.0 ms adelantado"))
    c.relojes(s(2), _10_0_0_2=("robot", None, 0)).pide("laser", "odom", s(1)).relojes(s(2)).pide("laser", "odom", s(1))
    c.relojes(s(2), _10_0_0_2=("robot", -9 * ms, 10 * ms)).pide("laser", "odom", s(1))
    nueve = medido("/odom", "robot", "9.0 ms atrasado", "10.0 ms")
    c.avisa(nueve).paso(said=[primero, "⚠ " + brazo])
    c.relojes(s(32), _10_0_0_2=("robot", -9 * ms, 10 * ms)).paso(said=[primero, "⚠ " + brazo, "⚠ " + nueve])
    c.relojes(s(33), _10_0_0_2=("robot", 8 * ms - 1, err)).pide("laser", "odom", s(1))
    c.relojes(s(33), _10_0_0_2=("robot", 9 * ms, err)).pide("laser", "odom", s(1))
    c.relojes(s(62) - 1, _10_0_0_2=("robot", 2 * 3600 * SEC, err)).pide("laser", "odom", s(1))
    horas = medido("/odom", "robot", "2.0 h adelantado")
    c.avisa(horas).paso(said=[primero, "⚠ " + brazo, "⚠ " + nueve])
    c.relojes(s(62), _10_0_0_2=("robot", 2 * 3600 * SEC, err)).paso(said=[primero, "⚠ " + brazo, "⚠ " + nueve, "⚠ " + horas])
    # Con un árbol nuevo, lo que ya se sabía sigue
    c.arbol({**ROBOT, "frames": ROBOT["frames"] + [marco("caja", "laser", [0.0, 0.1, 0.0])]})
    c.pide("caja", "odom", s(1)).avisa(horas)
    # Si el mismo topic sale después de otra computadora, cuenta esa
    return c.muestra("/odom", s(3), pose(3), host="127.0.0.1", wall=s(3)).pide("laser", "odom", s(2.5))


def llega_antes():
    """Sin medida: una muestra que llega antes de su propia hora."""
    ms, wall = 1_000_000, s(100)
    c = Caso("una muestra que llega antes de su hora", ROBOT).escucha("laser", "map")
    c.muestra("/localizacion", wall, pose(0), host="127.0.0.1", wall=wall)
    c.muestra("/odom", wall + 10 * ms, pose(0), now=s(1), host="10.0.0.2", wall=wall).pide("laser", "odom", wall + 10 * ms)
    c.muestra("/odom", wall + 20 * ms + 1, pose(1), now=s(1.01), host="10.0.0.2", wall=wall + 10 * ms)
    c.pide("laser", "odom", wall + 15 * ms).avisa(antes("/odom", "10.0 ms") + alla("10.0.0.2")).pide("odom", "map", wall)
    c.muestra("/odom", wall + 2100 * ms, pose(2), now=s(1.1), host="10.0.0.2", wall=wall + 100 * ms)
    c.relojes(s(1.1), _10_0_0_2=("robot", None, 0)).pide("laser", "odom", "LATEST", wall + 100 * ms)
    c.avisa(antes("/odom", "2.00 s") + alla("robot")).paso(said=["⚠ " + antes("/odom", "10.0 ms") + alla("10.0.0.2")])
    # La medida manda; y si dice que los relojes coinciden, puede ser el nodo, o que el reloj cambió después de medirlo
    c.relojes(s(1.1), _10_0_0_2=("robot", 2 * SEC, 600_000)).pide("laser", "odom", wall + 15 * ms)
    c.avisa(medido("/odom", "robot", "2.00 s adelantado"))
    c.relojes(s(1.1), _10_0_0_2=("robot", 5 * ms, 600_000)).pide("laser", "odom", wall + 15 * ms)
    c.avisa(antes("/odom", "2.00 s") + alla("robot"))
    # …contando lo que ya se midió: 15 ms con uno que va 5 ± 0.6 no pasa de 10; 15.6 y 1 ns, sí
    for i, extra in enumerate((15 * ms + 600_000, 15 * ms + 600_001)):
        c.muestra("/odom", wall + (2200 + 100 * i) * ms + extra, pose(2), now=s(1.2 + i / 10), host="10.0.0.2", wall=wall + (2200 + 100 * i) * ms)
        c.relojes(s(1.2 + i / 10), _10_0_0_2=("robot", 5 * ms, 600_000)).pide("laser", "odom", wall + 15 * ms)
    c.avisa(antes("/odom", "15.6 ms") + alla("robot"))
    c.relojes(s(1.3), _10_0_0_2=("robot", -5 * ms, 600_000)).pide("laser", "odom", wall + 15 * ms)
    c.avisa(antes("/odom", "15.6 ms") + alla("robot"))
    # Se olvida 10 s después de la última, como el historial
    c.muestra("/odom", wall + 2400 * ms, pose(3), now=s(1.4), host="10.0.0.2", wall=wall + 2401 * ms)
    c.relojes(s(11.3)).pide("laser", "odom", wall + 15 * ms).avisa(antes("/odom", "15.6 ms") + alla("10.0.0.2"))
    c.relojes(s(11.3) + 1).pide("laser", "odom", wall + 15 * ms)
    otra = antes("/odom", "500.0 ms") + alla("10.0.0.2")
    c.muestra("/odom", wall + 13 * SEC, pose(3), now=s(31.01), host="10.0.0.2", wall=wall + 12500 * ms)
    c.pide("laser", "odom", wall + 13 * SEC).avisa(otra)     # si vuelve a pasar, se dice otra vez
    return c.paso(said=["⚠ " + antes("/odom", "10.0 ms") + alla("10.0.0.2"), "⚠ " + otra])


def el_reloj_o_el_nodo():
    """Llega antes de su hora, y el reloj coincide. Que es el nodo se dice solo si se midió mientras llegaba así."""
    ms, err = 1_000_000, 600_000
    antes50, casos = antes("/odom", "50.0 ms"), []

    def caso(nombre):
        casos.append(Caso(nombre, ROBOT).escucha("laser", "odom"))
        return casos[-1]

    def llegan(c, desde, n, adelanto):                       # n muestras a 10 Hz; `desde`: en ms
        return c.muestra("/odom", (desde + adelanto) * ms, pose(1), now=desde * ms, repeat=n, every=100 * ms, host="10.0.0.2",
                         wall=desde * ms)

    def mide(c, real, cuando, adelanto=0):
        c.relojes(real * ms, _10_0_0_2=("robot", adelanto * ms, err, cuando * ms if isinstance(cuando, int) else round(cuando * ms)))
        return c.pide("laser", "odom", "LATEST", real * ms)

    # Racha de 1000 a 3000. Con medio segundo de margen por lado, prueba algo lo medido entre 1500 y 2500
    c = llegan(caso("llega antes de su hora y es el nodo"), 1000, 21, 50)
    for cuando in (900, 1000, 1499.999999, 2500.000001, 3000):
        mide(c, 3000, cuando).avisa(antes50 + alla("robot"))
    c.relojes(3000 * ms, _10_0_0_2=("robot", 0, 11 * ms, 2000 * ms)).pide("laser", "odom", "LATEST", 3000 * ms).avisa(antes50 + alla("robot"))
    c.paso(said=["⚠ " + antes50 + alla("10.0.0.2")])
    mide(c, 3000, 1500).avisa(antes50 + su_nodo("robot"))
    # Ya se sabe: sigue valiendo para esta racha, aunque la medida siguiente sea de otro rato. Sin medida, no se afirma
    mide(c, 9000, 8900).avisa(antes50 + su_nodo("robot"))
    c.relojes(9000 * ms).pide("laser", "odom", "LATEST", 9000 * ms).avisa(antes50 + alla("10.0.0.2"))
    mide(c, 9000, 8900).avisa(antes50 + su_nodo("robot"))
    # Llega 10 ms antes que nunca: es lo mismo. Más que eso, algo cambió: puede ser el reloj
    mide(llegan(c, 9100, 1, 60), 9100, 8900).avisa(antes("/odom", "60.0 ms") + su_nodo("robot"))
    mide(llegan(c, 9200, 1, 45), 9200, 8900).avisa(antes("/odom", "45.0 ms") + su_nodo("robot"))
    mide(llegan(c, 9250, 1, 60), 9250, 8900).avisa(antes("/odom", "60.0 ms") + su_nodo("robot"))
    llegan(c, 9300, 1, 71).pide("laser", "odom", "LATEST", 9300 * ms).avisa(antes("/odom", "71.0 ms") + alla("robot"))
    mide(c, 9300, 8900).avisa(antes("/odom", "71.0 ms") + alla("robot"))
    # Una muestra que llega bien corta la racha
    llegan(c, 9400, 10, 71)
    mide(c, 10300, 9800).avisa(antes("/odom", "71.0 ms") + su_nodo("robot"))
    llegan(c, 10400, 1, 10).pide("laser", "odom", "LATEST", 10400 * ms).avisa(antes("/odom", "71.0 ms") + su_nodo("robot"))
    llegan(c, 10500, 6, 30).pide("laser", "odom", "LATEST", 11000 * ms).avisa(antes("/odom", "30.0 ms") + alla("robot"))
    mide(c, 11000, 9800).avisa(antes("/odom", "30.0 ms") + alla("robot"))
    # De cada causa, un aviso; y de cada computadora, a lo más uno cada 30 s: el que no toca todavía sale después
    treinta = antes("/odom", "30.0 ms") + su_nodo("robot")
    mide(llegan(c, 30500, 5, 30), 30999, 30200).avisa(treinta).paso(said=["⚠ " + antes50 + alla("10.0.0.2")])
    mide(c, 31000, 30200).avisa(treinta).paso(said=["⚠ " + antes50 + alla("10.0.0.2"), "⚠ " + treinta])
    # El nodo ahora se pasa por más del doble: es lo mismo que ya se dijo
    mide(llegan(c, 62000, 21, 70), 64000, 63000).avisa(antes("/odom", "70.0 ms") + su_nodo("robot"))
    c.paso(said=["⚠ " + antes50 + alla("10.0.0.2"), "⚠ " + treinta])

    c = llegan(caso("el reloj de la otra computadora salta mientras se mira"), 0, 30, 0)
    mide(c, 2900, 2000)
    mide(llegan(c, 3000, 40, 50), 6900, 2000).avisa(antes50 + alla("robot"))
    c.paso(said=["⚠ " + antes50 + alla("robot")])
    salto = medido("/odom", "robot", "50.0 ms adelantado")
    mide(c, 7000, 6000, 50).avisa(salto)
    mide(c, 32999, 32000, 50).avisa(salto).paso(said=["⚠ " + antes50 + alla("robot")])
    mide(c, 33000, 32000, 50).avisa(salto).paso(said=["⚠ " + antes50 + alla("robot"), "⚠ " + salto])
    mide(c, 70000, 69000, 60).avisa(medido("/odom", "robot", "60.0 ms adelantado"))
    c.paso(said=["⚠ " + antes50 + alla("robot"), "⚠ " + salto])

    # Se midió antes de la primera muestra: ya se sabe la causa, y dejar de saberla no es otro aviso
    c = caso("el reloj de la otra computadora, medido antes de que llegue algo").relojes(0, _10_0_0_2=("robot", 50 * ms, err, 0))
    mide(llegan(c, 0, 20, 50), 1900, 0, 50).avisa(salto)
    c.relojes(2000 * ms).pide("laser", "odom", "LATEST", 2000 * ms).avisa(antes50 + alla("10.0.0.2")).paso(said=["⚠ " + salto])

    c = llegan(caso("arreglan el reloj de la otra computadora"), 0, 31, 50)
    mide(c, 3000, 2000, 50).avisa(salto)
    llegan(c, 3100, 40, 0)
    mide(c, 7000, 6500).avisa(antes50 + alla("robot"))       # lo que llegó antes sigue en el historial
    mide(c, 13000, 12000).avisa(antes50 + alla("robot"))
    c.relojes(13000 * ms + 1, _10_0_0_2=("robot", 0, err, 12000 * ms)).pide("laser", "odom", "LATEST", 13000 * ms)
    c.paso(said=["⚠ " + antes50 + alla("10.0.0.2")])
    # Y si vuelve a pasar, se dice otra vez
    mide(c, 30000, 29000, 50).avisa(salto).paso(said=["⚠ " + antes50 + alla("10.0.0.2"), "⚠ " + salto])
    mide(c, 31000, 30000)
    mide(c, 59999, 59000, 50).avisa(salto).paso(said=["⚠ " + antes50 + alla("10.0.0.2"), "⚠ " + salto])
    mide(c, 60000, 59000, 50).avisa(salto).paso(said=["⚠ " + antes50 + alla("10.0.0.2"), "⚠ " + salto, "⚠ " + salto])

    # Vuelve con otra diferencia: al revés, más del doble o menos de la mitad. Si no, es lo mismo
    c, dichos = llegan(caso("el reloj de la otra computadora vuelve con otra diferencia"), 0, 1, 0), []
    for i, (cuanto, dice, nuevo) in enumerate((
            (-30, "30.0 ms atrasado", True), (None, "", False), (-31, "31.0 ms atrasado", False), (40, "40.0 ms adelantado", True),
            (80, "80.0 ms adelantado", False), (81, "81.0 ms adelantado", True), (41, "41.0 ms adelantado", False),
            (40, "40.0 ms adelantado", True), (20, "20.0 ms adelantado", False), (-20, "20.0 ms atrasado", True), (0, "", False),
            (-20, "20.0 ms atrasado", True))):
        real = (1 + 30 * i) * SEC
        c.relojes(real, _10_0_0_2=("robot", cuanto and cuanto * ms, err)).pide("laser", "odom", "LATEST", s(1))
        if dice:
            c.avisa(medido("/odom", "robot", dice))
        dichos += ["⚠ " + medido("/odom", "robot", dice)] * nuevo
        c.paso(said=list(dichos))

    # Con la red lenta: sirve si de todos modos pasa de 10 ms; si no, vale lo último que se supo, hasta 60 s y mientras se mida
    c = llegan(caso("la red lenta: no siempre alcanza para saber"), 0, 1, 0)

    def lenta(real, cuanto, mas_menos, dice="", dice_err="", nombre="robot"):
        c.relojes(real, _10_0_0_2=(nombre, cuanto, mas_menos)).pide("laser", "odom", "LATEST", s(1))
        if dice:
            c.avisa(medido("/odom", nombre, dice, dice_err))
    lenta(s(1), 30 * ms, 20 * ms)                            # 10 ms justos: no se sabe
    lenta(s(2), -30 * ms - 1, 20 * ms, "30.0 ms atrasado", "20.0 ms")
    c.paso(said=["⚠ " + medido("/odom", "robot", "30.0 ms atrasado", "20.0 ms")])
    lenta(s(3), -5 * ms, 11 * ms, "30.0 ms atrasado", "20.0 ms")
    lenta(s(62), 0, 10 * ms + 1, "30.0 ms atrasado", "20.0 ms", nombre="go2")
    lenta(s(62) + 1, -5 * ms, 11 * ms)
    lenta(s(63), -70 * ms, 40 * ms, "70.0 ms atrasado", "40.0 ms")      # más del doble, pero puede ser el ± de las medidas
    lenta(s(64), None, 0)
    lenta(s(65), -5 * ms, 11 * ms)                           # se dejó de medir: lo de antes ya no vale
    lenta(s(66), -91 * ms, 40 * ms, "91.0 ms atrasado", "40.0 ms")      # esto ya no
    lenta(s(67), 0, 7 * ms)
    lenta(s(68), -5 * ms, 11 * ms)                           # lo último que se supo es que va bien
    c.paso(said=["⚠ " + medido("/odom", "robot", *x) for x in (("30.0 ms atrasado", "20.0 ms"), ("91.0 ms atrasado", "40.0 ms"))])

    # …y lo último que se supo también sirve para decir que es el nodo
    c = llegan(caso("la red lenta, y es el nodo"), 1000, 21, 50)
    mide(c, 3000, 2000).avisa(antes50 + su_nodo("robot"))
    c.relojes(4000 * ms, _10_0_0_2=("robot", 0, 30 * ms, 3500 * ms)).pide("laser", "odom", "LATEST", 4000 * ms)
    c.avisa(antes50 + su_nodo("robot"))
    return casos


def dos_topics_de_la_misma():
    """El aviso nombra el primero de los topics de esa computadora, sin importar en qué orden se pidieron."""
    ms = 1_000_000
    c = Caso("dos topics de la misma computadora", ROBOT).escucha("laser", "odom").escucha("odom", "map")
    c.muestra("/odom", s(1), pose(0), host="10.0.0.2", wall=s(1)).muestra("/localizacion", s(1), pose(0), host="10.0.0.2", wall=s(1))
    # Llega 10.5 ms antes, y su reloj va atrasado: con el ± de la medida no alcanza para decir nada
    c.muestra("/odom", s(1) + 10_500_000, pose(0), now=s(1), host="10.0.0.2", wall=s(1))
    antes_de = antes("/odom", "10.5 ms") + alla("10.0.0.2")
    c.pide("laser", "odom", s(1)).avisa(antes_de).relojes(s(1), _10_0_0_2=("robot", -5 * ms, 600_000)).pide("laser", "odom", s(1))
    c.relojes(s(12)).pide("laser", "odom", s(1)).relojes(s(31), _10_0_0_2=("robot", 30 * ms, 600_000)).pide("laser", "odom", s(1))
    c.avisa(medido("/odom", "robot", "30.0 ms adelantado"))
    return c.paso(said=["⚠ " + antes_de, "⚠ " + medido("/localizacion", "robot", "30.0 ms adelantado")])


def llega_antes_de_aqui():
    c, wall = Caso("una muestra de aquí mismo que llega antes de su hora", ROBOT).escucha("base_link", "odom"), s(50)
    c.muestra("/odom", wall + s(2), pose(0), now=wall)       # no se dijo a qué hora llegó: no se compara
    c.pide("base_link", "odom", wall + s(2))
    c.muestra("/odom", wall + s(2.5), pose(1), now=wall + s(0.5), host="127.0.0.1", wall=wall + s(0.5))
    texto = antes("/odom", "2.00 s") + AQUI
    c.pide("base_link", "odom", wall + s(2.25)).avisa(texto)
    # El mismo nodo, ahora desde otra computadora y con el mismo adelanto
    c.muestra("/odom", wall + s(2.55), pose(1), now=wall + s(0.55), host="10.0.0.8", wall=wall + s(0.55))
    c.pide("base_link", "odom", wall + s(2.25)).avisa(antes("/odom", "2.00 s") + alla("10.0.0.8"))
    c.muestra("/odom", wall + s(2.55), pose(1), now=wall + s(0.55), host="127.0.0.1", wall=wall + s(0.55))
    c.pide("base_link", "odom", wall + s(2.25)).avisa(texto)
    # Lo que se tira de otro no dice nada del dueño; un dueño nuevo, sí
    c.muestra("/odom", wall + s(9), pose(9), source=2, now=wall + s(0.6), host="10.0.0.7", wall=wall + s(0.6))
    c.pide("base_link", "odom", wall + s(2.25)).avisa(texto)
    c.muestra("/odom", wall + s(5), pose(9), source=2, now=wall + s(5), host="10.0.0.7", wall=wall + s(5))
    c.pide("base_link", "odom", wall + s(5))
    return c


def llega_antes_en_simulacion(clock, cual):
    c = Caso(f"una hora {cual}: no se compara", ROBOT)
    c.caso["clock"] = clock
    c.escucha("base_link", "odom").muestra("/odom", s(9), pose(0), clock=clock, now=s(1), host="10.0.0.2", wall=s(1))
    c.relojes(s(1), _10_0_0_2=("robot", 2 * SEC, 600_000))
    c.paso(lookup={"source": "base_link", "target": "odom", "at": str(s(9)), "now": str(s(1))},
           translation=[0.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0], age=0.0, held=False)
    return c.paso(said=[])


# --- Los marcos que llegan por /tf (RFC 0013 §5.5) --------------------------------------------------------------

ACABO = "Acabo de empezar a escuchar /tf, por si llega por ahí. Pregunta otra vez en un momento, o usa @frames.on, que espera"
ESCUCHO = "Desde ahora escucho también /tf, por si llega por ahí"
MARCOS = "Marcos: map, odom, base_link, laser, FR_hip, FR_calf, mesa"
CUENTO = " Los que sigan se cuentan sin repetirlo (frames.topics())"
YA = "'tag' no está en /frames, y hace más de 10 s que no llega por /tf: quien lo publica dejó de verlo, o se detuvo"


def los_de_tf():
    def caso(nombre, *pide, tree=ROBOT, **kw):
        c = Caso("/tf: " + nombre, tree, tf=True, **kw)
        for source, target in pide or (("tag", "odom"),):
            c.escucha(source, target)
        return c

    # Al empezar, NO_DATA; el nombre parecido, desde la primera vez. Pasados 1.5 s (note), UNKNOWN_FRAME
    c = caso("al empezar", ("odom", "map")).paso(note="silent", topic="/localizacion").paso(said=[])
    c.pide("lasr", "map", 0, reason="NO_DATA", text="'lasr' no está en /frames. ¿Quisiste decir 'laser'? " + ACABO)
    c.pide("base_link", "tag", 0, reason="NO_DATA", text="'tag' no está en /frames. " + ACABO)
    c.pide("nada", "tag", 0, reason="NO_DATA", text="'nada' no está en /frames. " + ACABO)
    c.paso(note="silent", topic="/odom")                     # lo que mueve al que sí está ya se escucha
    c.paso(said=["'lasr' no está en /frames. ¿Quisiste decir 'laser'? " + ESCUCHO]).tf(s(1), ("tag", "odom", pose(1)))
    c.pide("tag", "odom", s(1)).pide("base_link", "tag", s(1), reason="NO_DATA", starts="hay quien publique /odom, de donde sale")
    c.pide("otro", "map", 0, reason="NO_DATA", text="'otro' no está en /frames. " + ACABO)
    for nota in ("silent", "nobody"):
        c.paso(note=nota, topic="/tf")
        c.pide("lasr", "map", 0, reason="UNKNOWN_FRAME", text="'lasr' no está en /frames ni llega por /tf. ¿Quisiste decir 'laser'?")
        c.pide("otro", "map", 0, reason="UNKNOWN_FRAME", text="'otro' no está en /frames ni llega por /tf. " + MARCOS)
        c.pide("tagg", "map", 0, reason="UNKNOWN_FRAME", text="'tagg' no está en /frames ni llega por /tf. ¿Quisiste decir 'tag'?")
    c.paso(wrong_type="Pose", topic="/tf")
    c.pide("otro", "map", 0, reason="UNKNOWN_FRAME", text="'otro' no está en /frames ni llega por /tf, que trae Pose y ahí va "
                                                          "FrameTransforms. " + MARCOS)
    yield c.pide("tag", "odom", s(1)).paso(counts="/tf", received=2, used=1, discarded={"WRONG_TYPE": 1})

    c = Caso("/tf: nadie lo escucha", ROBOT).pide("tag", "odom", 0, reason="UNKNOWN_FRAME", text="'tag' no está en /frames. " + MARCOS)
    yield c.paso(said=[])

    # Como uno con topic: se interpola, y se junta con los demás en el mismo instante
    c = caso("una etiqueta vista desde la cámara", ("tag", "base_link"), ("asa", "map"), ("laser", "map"))
    for i in range(31):
        c.muestra("/odom", s(5 + i / 10), pose(i / 10, yaw=i / 7))
        if i % 10 == 0:
            c.muestra("/localizacion", s(5 + i / 10), pose(0.01 * i, 0.2))
        c.tf(s(5.03 + i / 10), ("tag", "laser", pose(1 + i / 50, 0.3, i / 9), s(5 + i / 10)),
             ("asa", "tag", pose(0.05, yaw=1.0), s(5 + i / 10)))
    c.pide("tag", "map", s(6.04)).pide("asa", "map", s(6.04), s(8)).pide("map", "asa", s(7.77)).pide("asa", "tag", s(6.01))
    c.pide("asa", "FR_hip", s(6), reason="NO_DATA", starts="acabo de empezar a escuchar /patas/estado, de donde sale FR_hip")
    c.dos("tag", s(5.5), "tag", s(7.5), "odom", s(8)).dos("laser", s(5.5), "asa", s(7.5), "map", s(8))
    c.pide("tag", "laser", "LATEST", s(8.02)).pide("tag", "odom", "LATEST", s(8.02))
    c.pide("tag", "odom", s(8.05), s(8.06), reason="NOT_YET", text="laser → tag: pediste t = 8.050 s y lo último de tag en /tf es "
           "de 8.000 s (llega a 10 Hz)" + ESPERA)
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO]).paso(counts="/tf", received=62, used=62, discarded={})

    tarde = "lo último que todos pueden contestar es t = {0} s, por {1}, y lo primero que tengo de {2} es de {3} s. Al empezar es normal: "
    tarde += "pregunta otra vez en un momento. Si sigue igual, {1} dejó de llegar: revisa a quien lo publica"
    c = caso("la primera etiqueta es de antes que el primer /odom", ("tag", "base_link")).muestra("/odom", s(5.02), pose(1))
    c.tf(s(5.02), ("tag", "odom", pose(1), s(4.96))).pide("tag", "base_link", "LATEST", s(5.03), reason="TOO_OLD", text=tarde.format(
        "4.960", "tag en /tf", "/odom", "5.020"))
    c.muestra("/odom", s(5.1), pose(2)).tf(s(5.12), ("tag", "odom", pose(1), s(5.06))).pide("tag", "base_link", "LATEST", s(5.13))
    c.muestra("/odom", s(16), pose(2))
    yield c.pide("tag", "base_link", "LATEST", s(15), reason="TOO_OLD", text="lo último de tag en /tf es 10.9 s más viejo que lo último de "
                 "/odom, del que solo se guardan 10 s: tag en /tf dejó de llegar. Revisa a quien lo publica")

    c = caso("y 10 s después, ni un ns más", ("tag", "base_link")).muestra("/odom", s(5.02), pose(1)).tf(s(5.02), ("tag", "odom", pose(1), s(4.96)))
    c.muestra("/odom", s(14.96), pose(1)).pide("tag", "base_link", "LATEST", s(14.97), reason="TOO_OLD", text=tarde.format(
        "4.960", "tag en /tf", "/odom", "5.020"))
    yield c.muestra("/odom", s(14.96) + 1, pose(1)).pide("tag", "base_link", "LATEST", s(14.97), reason="TOO_OLD",
                                                        starts="lo último de tag en /tf es 10.0 s más viejo que lo último de /odom")
    c = caso("lo mismo con dos de /frames", ("laser", "map")).muestra("/odom", s(1), pose(1))
    c.muestra("/localizacion", s(1.1), pose(1)).pide("laser", "map", "LATEST", s(1.1), reason="TOO_OLD", text=tarde.format(
        "1.000", "/odom", "/localizacion", "1.100"))
    yield c.muestra("/odom", s(1.2), pose(1)).pide("laser", "map", "LATEST", s(1.2))

    # Vale el timestamp de cada marco; si es 0, la hora del sobre; y no puede ser de más de 1 s después
    c = caso("la hora de cada marco", ("tag", "odom"), ("caja", "odom"))
    c.tf(s(10), ("tag", "odom", pose(1), s(9)), ("caja", "odom", pose(5), 0)).tf(s(11), ("tag", "odom", pose(3), s(10)), ("caja", "odom", pose(6), 0))
    c.pide("tag", "odom", s(9.5)).pide("caja", "odom", s(10.5)).pide("caja", "tag", "LATEST", s(11.2))
    c.tf(s(12), ("tag", "odom", pose(4), s(13)), ("caja", "odom", pose(9), s(13) + 1)).pide("tag", "odom", s(12.5))
    c.pide("caja", "odom", s(11.5), s(12), reason="NOT_YET", text="odom → caja: pediste t = 11.500 s y lo último de caja en /tf es "
           "de 11.000 s (llega a 1 Hz). Lo que llegó después no sirve: su timestamp es de 1.0 s después de la hora a la que se mandó")
    c.tf(s(12.1), ("nueva", "odom", pose(4), s(20)))
    c.pide("nueva", "odom", s(12), s(12.2), reason="NO_DATA", text="lo que llega por /tf, de donde sale nueva, no sirve: su timestamp "
           "es de 7.9 s después de la hora a la que se mandó")
    c.paso(counts="/tf", received=7, used=5, discarded={"BAD_SAMPLE": 2})
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ /tf trae el marco 'caja' con timestamp = 0, o sea sin hora: uso la "
                       "de su mensaje. Llénalo con la hora a la que se midió (node.now(), si es de ahora).",
                       "⚠ caja en /tf trae un timestamp de 1.0 s después de la hora a la que se mandó, y nada se mide antes de que "
                       "pase" + SIGUE,
                       "⚠ nueva en /tf trae un timestamp de 7.9 s después de la hora a la que se mandó, y nada se mide antes de que "
                       "pase" + SIGUE])

    # Visto una sola vez: su edad; después, NOT_YET; a los 10 s de llegar, contra ahora, ya no existe
    c = caso("visto una sola vez").tf(s(20), ("tag", "odom", pose(2), s(19.5)))
    c.pide("tag", "odom", "LATEST", s(20)).pide("tag", "odom", "LATEST", s(30) - 1).pide("tag", "odom", s(19.5), s(29))
    c.pide("tag", "odom", s(19.6), s(19.7), reason="NOT_YET", text="odom → tag: pediste t = 19.600 s y lo último de tag en /tf es de "
           "19.500 s" + ESPERA)
    c.pide("tag", "odom", s(29), s(29), reason="NOT_YET", text="odom → tag: pediste t = 29.000 s y lo último de tag en /tf es de "
           "19.500 s. Dejó de llegar hace 9.0 s: quien lo publica dejó de verlo, o se detuvo")
    c.pide("tag", "odom", s(19), s(21), reason="TOO_OLD", text="pediste t = 19.000 s y lo primero que tengo de tag en /tf es de "
           "19.500 s: empecé a escucharlo después")
    c.pide("tag", "odom", "LATEST", s(30), reason="UNKNOWN_FRAME", text=YA).pide("tag", "odom", s(19.5), s(29), reason="UNKNOWN_FRAME",
                                                                                 text=YA)
    c.tf(s(31), ("tag", "odom", pose(3))).pide("tag", "odom", "LATEST", s(31.5)).pide("tag", "odom", s(20), s(31.5), reason="TOO_OLD")
    c.tf(s(41), ("otro", "odom", pose(3)))                   # sin que nadie pregunte también se olvida
    yield c.pide("tag", "odom", s(31), reason="UNKNOWN_FRAME", text=YA).pide("otro", "odom", "LATEST", s(41))

    # Lo que sigue llegando y no sirve no lo mantiene vivo, pero tampoco se olvida
    c = caso("sigue llegando, pero no sirve").tf(s(1), ("tag", "odom", pose(2)))
    for i in range(2, 12):
        c.tf(s(i), ("tag", "odom", [math.nan] + pose(0)[1:]))
    c.pide("tag", "odom", s(1), s(10.9))
    c.pide("tag", "odom", s(1), s(11.1), reason="NO_DATA", text="lo que llega por /tf, de donde sale tag, no sirve: trae NaN o infinito")
    yield c.tf(s(12), ("tag", "odom", pose(4))).pide("tag", "odom", "LATEST", s(12.5))

    c = caso("sigue llegando sin servir, y nadie había preguntado", ("otro", "odom")).tf(s(1), ("tag", "odom", pose(2)))
    for i in range(2, 12):
        c.tf(s(i), ("tag", "odom", [math.nan] + pose(0)[1:]))
    yield c.pide("tag", "odom", s(1), s(11.1), reason="NO_DATA", starts="lo que llega por /tf, de donde sale tag, no sirve")

    # Preguntar por un camino que ya no está no tira lo de los demás marcos
    c = caso("sin servir, junto a uno que ya no llega").tf(s(1), ("tag", "odom", pose(2)), ("otra", "odom", pose(3))).pide("tag", "otra", s(1), s(2))
    c.tf(s(5), ("tag", "odom", [math.nan] + pose(0)[1:])).pide("tag", "otra", s(1), s(12), reason="UNKNOWN_FRAME", starts="'otra' no está")
    yield c.pide("tag", "odom", s(1), translation=[2.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0], age=0.0, held=False)

    # Cambia de padre: nunca se interpola entre los dos
    c = caso("cambia de padre", ("tag", "map"), ("laser", "map")).paso(note="silent", topic="/tf")
    c.muestra("/localizacion", s(1), pose(0.5)).muestra("/localizacion", s(2), pose(1)).muestra("/odom", s(1), pose(0)).muestra("/odom", s(2), pose(9))
    c.tf(s(1), ("tag", "odom", pose(1))).tf(s(1.5), ("tag", "odom", pose(2))).pide("tag", "map", s(1.25))
    c.tf(s(1.8), ("tag", "laser", pose(3))).pide("tag", "map", s(1.8)).pide("tag", "laser", "LATEST", s(1.8))
    antes_ = "{} y tag en /tf cuelga de 'laser' desde t = 1.800 s; antes, de 'odom'. No se une lo de un padre con lo del otro: solo sirve "
    antes_ += "lo de después del cambio"
    c.pide("tag", "map", s(1.75), s(1.9), reason="TOO_OLD", text=antes_.format("pediste t = 1.750 s"))
    c.tf(s(1.9), ("tag", "odom", pose(50), s(1.7)))          # atrasado, con el padre de antes: no cambia nada
    c.tf(s(2), ("tag", "laser", pose(4))).pide("tag", "map", s(1.9))
    c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ tag en /tf trae muestras en desorden (una de 0.100 s antes que la última)" + SIGUE])
    c.tf(s(2.1), ("tag", "map", pose(8))).pide("tag", "map", "LATEST", s(2.2)).pide("laser", "tag", s(2), reason="TOO_OLD")
    c.tf(s(2.2), ("tag", "mesa", pose(8)))                   # el tercero en 10 s
    c.pide("tag", "map", "LATEST", s(2.2), reason="NO_PATH", starts="'tag' y 'map' no están en el mismo árbol")
    c.pide("tag", "mesa", "LATEST", s(2.2))
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ tag en /tf trae muestras en desorden (una de 0.100 s antes que la última)" + SIGUE,
                       "⚠ tag en /tf cambia de padre a cada rato, entre 'map' y 'mesa', y cada vez se vacía su historial. Un marco "
                       "cuelga de uno solo: publícalo siempre desde el mismo."])

    c = caso("cambia de padre dos veces en 10 s, y otra después")
    for t, padre in ((1, "odom"), (2, "laser"), (3, "odom"), (7.5, "odom"), (12.5, "laser")):
        c.tf(s(t), ("tag", padre, pose(t)))
    yield c.pide("tag", "laser", "LATEST", s(13)).paso(said=["'tag' no está en /frames. " + ESCUCHO])

    c = caso("con dos padres en el mismo mensaje").tf(s(1), ("tag", "map", pose(1)), ("otra", "odom", pose(1)), ("tag", "odom", pose(2)))
    c.pide("tag", "odom", s(1)).paso(counts="/tf", received=2, used=2, discarded={})
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ /tf trae el marco 'tag' con dos padres en el mismo mensaje: vale el "
                                                               "último, 'odom'."])

    # Los topes
    c = caso("más de 2000 marcos", ("m0", "odom")).tf(s(1), ("m#", "odom", pose(1)), fill=2001).pide("m1999", "m0", s(1))
    c.paso(note="silent", topic="/tf")
    c.pide("m2000", "odom", s(1), s(1), reason="UNKNOWN_FRAME", starts="'m2000' no está en /frames ni llega por /tf")
    c.tf(s(1.1), ("nueva", "odom", pose(1)), sin=True).pide("nueva", "odom", s(1), s(1.1), reason="UNKNOWN_FRAME")
    c.paso(counts="/tf", received=2002, used=2000, discarded={"TOO_MANY": 2})
    c.tf(s(11), ("nueva", "odom", pose(1))).pide("nueva", "odom", s(11), s(11))    # los otros ya caducaron
    yield c.paso(said=["'m0' no está en /frames. " + ESCUCHO, "⚠ /tf trae más de 2000 marcos a la vez: no uso los que pasan de ahí. ¿Un "
                       "nodo inventa un nombre nuevo en cada mensaje?" + CUENTO])

    # 20 marcos a 1 kHz son 100 000 muestras en 5 s. El de pocas las conserva todas
    c = caso("no caben 10 s", ("m0", "odom")).tf(s(0), ("quieto", "odom", pose(7)), repeat=100, every=1_000_000)
    c.tf(s(0.001), ("m#", "odom", pose(1), s(0.001)), fill=20, repeat=4995, every=1_000_000, sin=True)
    c.pide("m0", "odom", s(0.001), s(5), translation=[1.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0], age=0.0, held=False)
    c.tf(s(4.996), ("m#", "odom", pose(1), s(4.996)), fill=20, repeat=5, every=1_000_000, sin=True)
    poco = "pediste t = {} s y de {} en /tf solo tengo {} s, desde t = {} s: llegan tantas muestras por /tf que no caben 10 s. Publica "
    poco += "menos marcos, o a menos Hz"
    for m in ("m0", "m19"):                                  # en 4.996 no caben: 93 750 menos las 100 de quieto, entre 20: 4682
        c.pide(m, "odom", s(0.314), s(5), reason="TOO_OLD", text=poco.format("0.314", m, "4.7", "0.315"))
        c.pide(m, "odom", s(0.315), s(5), translation=[1.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0], age=0.0, held=False)
    yield c.pide("quieto", "odom", s(0), s(5))

    # Un dueño por marco
    c = caso("dos detectores, cada uno sus etiquetas", ("tag", "odom"), ("otra", "odom"))
    for i in range(30):
        c.tf(s(1 + i * 0.1), ("tag", "odom", pose(i)), source=1).tf(s(1 + i * 0.1), ("otra", "odom", pose(-i)), source=2)
    yield c.pide("tag", "otra", s(2.55)).paso(said=["'tag' no está en /frames. " + ESCUCHO])

    c = caso("el dueño de un marco se calla", ("tag", "odom"), ("otra", "odom"))
    for i in range(1, 21):
        c.tf(s(i * 0.1), ("tag", "odom", pose(i)), ("otra", "odom", pose(i)), source=1).tf(s(i * 0.1), ("tag", "odom", pose(99)), source=2)
    c.pide("tag", "odom", s(1.55), s(2)).tf(s(3), ("tag", "odom", pose(99)), source=2).pide("tag", "odom", s(2), s(3))
    c.pide("tag", "odom", s(2.5), s(3), reason="NOT_YET", text="odom → tag: pediste t = 2.500 s y lo último de tag en /tf es de 2.000 s "
           "(llega a 10 Hz); quien publica tag en /tf lleva 1.0 s callado y ya lo publica otro nodo. Si el primero no vuelve, uso al otro")
    c.tf(s(3.1), ("tag", "odom", pose(99)), source=2).pide("tag", "odom", "LATEST", s(3.1)).pide("otra", "odom", s(1.55), s(3.1))
    c.pide("tag", "odom", s(2), s(3.1), reason="TOO_OLD").paso(counts="/tf", received=62, used=41, discarded={"OTHER_SOURCE": 21})
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ dos nodos publican tag en /tf: uso el primero que llegó y tiro lo del "
                       "otro. Un marco, un dueño: quita uno, o dales nombres distintos." + CUENTO,
                       CALLADO.format("tag en /tf", "1.0", "tag"),
                       "⚠ quien publicaba tag en /tf calló 1.1 s y ahora lo publica otro: vacié el historial de tag"])

    # El reinicio, por marco: la etiqueta de la corrida anterior no se junta con el /odom nuevo
    c = caso("el simulador vuelve a empezar", ("tag", "odom"), ("caja", "odom"), ("base_link", "odom"))
    for i in range(20):
        c.muestra("/odom", s(50 + i / 10), pose(i)).tf(s(50 + i / 10), ("tag", "laser", pose(i)), ("caja", "odom", pose(i)))
    c.pide("tag", "odom", s(51.05)).muestra("/odom", s(1), pose(70), now=s(52)).pide("base_link", "odom", s(1))
    c.pide("tag", "odom", "LATEST", s(52), reason="NO_DATA", text="/odom volvió a empezar, y de /tf, de donde sale tag, no ha llegado "
           "nada desde entonces: lo de antes no se junta con lo nuevo. Si /tf se publica una sola vez, declara tag como marco fijo, o "
           "repítelo, por ejemplo una vez por segundo")
    c.pide("caja", "odom", s(51.05)).tf(s(1.1), ("tag", "laser", pose(3)), now=s(52.1)).muestra("/odom", s(1.2), pose(71), now=s(52.2))
    c.pide("tag", "odom", s(1.1)).pide("caja", "odom", s(51.05), s(52.2)).pide("tag", "caja", s(1.1), reason="NO_DATA")
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO,
                       "⚠ /odom retrocedió 50.900 s: se reinició quien lo publica. Vacié el historial de base_link" + REINICIO,
                       "⚠ tag en /tf retrocedió 50.800 s: se reinició quien lo publica. Vacié el historial de tag" + REINICIO])

    c = caso("uno que aparece con una hora de antes", ("tag", "odom"), ("base_link", "odom")).muestra("/odom", s(50), pose(0)).tf(
        s(50), ("nueva", "odom", pose(2)), ("tag", "laser", pose(3), s(3)), ("otra", "odom", pose(1), s(3)))
    c.pide("otra", "odom", s(3)).pide("tag", "odom", "LATEST", s(50), reason="NO_DATA", text="tag en /tf, que se empezó a escuchar "
           "después, trae una hora de antes que la de /odom, y de /odom, de donde sale base_link, no ha llegado nada desde entonces: lo "
           "de antes no se junta con lo nuevo. Si /odom se publica una sola vez, declara base_link como marco fijo, o repítelo, por "
           "ejemplo una vez por segundo")
    yield c

    # Lo de /frames manda
    c = caso("se llama como uno de /frames").tf(s(1), ("laser", "map", pose(50)), ("tag", "laser", pose(1)))
    c.pide("tag", "base_link", s(1)).pide("laser", "base_link", s(1)).paso(counts="/tf", received=2, used=1, discarded={"OTHER_SOURCE": 1})
    c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ /tf trae el marco 'laser', que ya está en /frames: vale el de /frames, y el de "
                 "/tf no lo uso (un marco, un dueño). Ponle otro nombre, o quita su [[frame]] de robot.toml." + CUENTO])
    c.arbol({**ROBOT, "frames": ROBOT["frames"] + [marco("tag", "mesa", [9.0, 0.0, 0.0])]}).pide("tag", "mesa", s(1))
    c.tf(s(2), ("tag", "laser", pose(1))).pide("tag", "mesa", s(2)).arbol(ROBOT)
    c.pide("tag", "laser", s(2), reason="NO_DATA").tf(s(3), ("tag", "laser", pose(4))).pide("tag", "laser", s(3))
    c.arbol({**ROBOT, "frames": ROBOT["frames"] + [marco("caja", "laser", [0.0, 0.1, 0.0])]})      # otro árbol: el historial sigue
    yield c.pide("tag", "caja", s(3)).pide("tag", "base_link", s(3))

    c = caso("cambia el árbol antes de volver a preguntar").muestra("/odom", s(1), pose(1)).tf(s(1), ("tag", "laser", pose(1)))
    c.pide("tag", "odom", s(1), reason="NO_DATA").muestra("/odom", s(2), pose(2)).tf(s(2), ("tag", "laser", pose(3))).pide("tag", "odom", s(2))
    c.arbol({**ROBOT, "frames": ROBOT["frames"] + [marco("caja", "laser", [0.0, 0.1, 0.0])]})
    yield c.muestra("/odom", s(3), pose(5)).tf(s(3), ("tag", "laser", pose(7))).pide("tag", "odom", s(2.5))

    c = caso("dos horas de antes en un mensaje", ("otra", "base_link")).muestra("/odom", s(50), pose(0))
    c.tf(s(50), ("nueva", "odom", pose(2), s(40))).tf(s(50.1), ("tercera", "odom", pose(1), s(39.5)), ("otra", "odom", pose(1), s(3)))
    yield c.pide("tercera", "nueva", s(39.5), reason="TOO_OLD").pide("otra", "nueva", "LATEST", s(50.1), reason="NO_DATA",
                                                                    starts="otra en /tf, que se empezó a escuchar después, trae una hora")

    c = caso("cambia el árbol antes de que llegue", ("tag", "base_link")).arbol(
        {**ROBOT, "frames": ROBOT["frames"] + [marco("caja", "laser", [0.0, 0.1, 0.0])]})
    yield c.muestra("/odom", s(1), pose(1)).tf(s(1), ("tag", "odom", pose(1))).pide("tag", "base_link", s(1))

    c = caso("no cuelga de ninguno de /frames").paso(note="silent", topic="/tf").tf(s(1), ("tag", "camara", pose(1)), ("laser2", "tag", pose(1)))
    lejos = ("'{}' llega por /tf y cuelga de 'camara', que no está en /frames ni llega por /tf. Todo lo de /tf tiene que colgar, directo o "
             "por otros de /tf, de un marco de /frames")
    c.pide("tag", "odom", s(1), reason="NO_PATH", text=lejos.format("tag")).pide("odom", "laser2", s(1), reason="NO_PATH", text=lejos.format("laser2"))
    c.tf(s(1.1), ("camara", "laser", pose(1))).pide("laser2", "laser", "LATEST", s(1.1))
    c.tf(s(1.2), ("camara", "laser2", pose(1)))
    yield c.pide("tag", "odom", s(1), reason="NO_PATH", text="'tag', que llega por /tf, no cuelga de ningún marco de /frames: 'tag' cuelga "
                 "de sí mismo (un ciclo). Revisa a quien lo publica")

    c = caso("un padre que todavía no llega").tf(s(1), ("tag", "camara", pose(1)))
    c.pide("tag", "odom", s(1), reason="NO_DATA", text="'tag' llega por /tf y cuelga de 'camara', que no está en /frames. " + ACABO)
    c.tf(s(1.1), ("camara", "laser", pose(1))).tf(s(9), ("tag", "camara", pose(2)))
    yield c.pide("tag", "laser", s(9), s(11.1), reason="NO_PATH", text="'tag' llega por /tf y cuelga de 'camara', que no está en /frames, y "
                 "hace más de 10 s que no llega por /tf. Todo lo de /tf tiene que colgar, directo o por otros de /tf, de un marco de /frames")

    c = caso("un padre que deja de llegar").tf(s(1), ("camara", "laser", pose(1)), ("tag", "camara", pose(1)), ("asa", "tag", pose(1)))
    c.pide("asa", "tag", s(1)).pide("camara", "asa", s(1)).tf(s(9), ("tag", "camara", pose(2)), ("asa", "tag", pose(2)))
    yield c.pide("asa", "tag", s(9), s(11) - 1).pide("asa", "tag", s(9), s(11), reason="NO_PATH")

    c = caso("un nombre que no se puede usar").tf(s(1), ("a/b", "odom", pose(1)), ("tag", "", pose(1)), ("", "odom", pose(1)), sin=True)
    c.pide("tag", "odom", s(1), reason="NO_DATA").paso(counts="/tf", received=3, used=0, discarded={"BAD_SAMPLE": 3})
    c.tf(s(1), ("bien", "odom", pose(1))).tf(s(1.1), ("bien", "a/b", pose(9)), sin=True).pide("bien", "odom", "LATEST", s(1.2))
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO,
                       "⚠ /tf trae un marco que no uso: el nombre 'a/b' lleva '/', que está reservado (para varios robots, RFC 0013 §4). Usa "
                       "otro signo, ej. 'a_b'." + CUENTO,
                       "⚠ /tf trae el marco 'tag', y no lo uso por su padre: name está vacío. Ponle un nombre al marco, ej. name = "
                       "\"base_link\"." + CUENTO,
                       "⚠ /tf trae un marco que no uso: name está vacío. Ponle un nombre al marco, ej. name = \"base_link\"." + CUENTO,
                       "⚠ /tf trae el marco 'bien', y no lo uso por su padre: el nombre 'a/b' lleva '/', que está reservado (para varios "
                       "robots, RFC 0013 §4). Usa otro signo, ej. 'a_b'." + CUENTO])

    c = caso("quien inventa nombres no se lleva los avisos").tf(s(1), ("tag", "odom", pose(1), 0), ("n#", "odom", pose(1), 0), fill=7)
    sin = "⚠ /tf trae el marco '{}' con timestamp = 0, o sea sin hora: uso la de su mensaje. Llénalo con la hora a la que se midió "
    sin += "(node.now(), si es de ahora)."
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO] + [sin.format(x) for x in ("tag", "n0", "n1", "n2")] + [
        sin.format("n3") + " Si hay más marcos así, ya no los digo."])

    c = caso("con otro reloj").tf(s(1), ("tag", "odom", pose(1)), clock=1)
    otro = "tag en /tf llega con reloj de simulación y este nodo usa el real"
    c.pide("tag", "odom", s(1), reason="OTHER_CLOCK", text=otro + ". Con agmen run, todos los nodos usan el mismo")
    c.tf(s(2), ("tag", "odom", pose(1))).tf(s(2.1), ("tag", "odom", pose(9)), clock=1, source=2).pide("tag", "odom", s(2))
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ " + otro + SIGUE, "⚠ tag en /tf llega de otro nodo, con reloj de simulación y "
                       "este nodo usa el real: no uso esos datos, y lo del primero sigue valiendo." + CUENTO])

    # Los relojes, por marco: cada uno, según de qué computadora llega
    ms, err = 1_000_000, 600_000
    c = caso("dos computadoras", ("tag", "odom"), ("otra", "odom")).tf(s(1), ("tag", "odom", pose(1)), source=1, host="10.0.0.2", wall=s(1))
    c.tf(s(1), ("otra", "odom", pose(2)), source=2, host="10.0.0.3", wall=s(1) - 50 * ms)
    c.pide("otra", "odom", s(1)).avisa(antes("otra en /tf", "50.0 ms") + alla("10.0.0.3")).pide("tag", "odom", s(1))
    c.relojes(s(1), _10_0_0_2=("robot", 30 * ms, err), _10_0_0_3=("pc", None, 0)).pide("tag", "odom", s(1))
    c.avisa(medido("tag en /tf", "robot", "30.0 ms adelantado")).pide("tag", "otra", s(1)).avisa(antes("otra en /tf", "50.0 ms") + alla("pc"))
    yield c.paso(said=["'tag' no está en /frames. " + ESCUCHO, "⚠ " + antes("otra en /tf", "50.0 ms") + alla("10.0.0.3"),
                       "⚠ " + medido("tag en /tf", "robot", "30.0 ms adelantado")])

    # @frames.on espera al principio, y a un padre que falta; no a un nombre que no llega
    c = caso("@frames.on").paso(on={"source": "tag", "target": "odom", "max_wait": str(s(0.5)), "queue": 9})
    c.paso(message=1, at=str(s(1)), now=str(s(1)), out=[]).tf(s(1.05), ("tag", "odom", pose(1), s(1)))
    c.paso(pump=str(s(1.1)), out=[{"id": 1, "reason": ""}]).paso(message=2, at=str(s(1.1)), now=str(s(1.1)), out=[])
    c.tf(s(1.2), ("tag", "odom", pose(1))).paso(pump=str(s(1.2)), out=[{"id": 2, "reason": ""}]).paso(note="silent", topic="/tf")
    c.paso(on={"source": "tagg", "target": "odom", "max_wait": str(s(0.5)), "queue": 9})
    yield c.paso(message=3, at=str(s(1)), now=str(s(1)), out=[{"id": 3, "reason": "UNKNOWN_FRAME"}])

    # En una grabación: no caduca, vale el último padre, y tampoco se interpola entre dos
    c = caso("una grabación", grabacion=True).paso(note="missing", topic="/tf")
    c.pide("tag", "odom", 0, reason="UNKNOWN_FRAME", text="'tag' no está en /frames, y la grabación no trae /tf. " + MARCOS)
    for i in range(1, 5):
        c.tf(s(i), ("tag", "odom", pose(i)), ("fija", "odom", pose(i)))
    for i in range(5, 40):
        c.tf(s(i), ("tag", "laser", pose(i)))
    c.pide("tag", "laser", s(5.5)).pide("fija", "odom", s(3.5)).pide("fija", "odom", "LATEST")
    c.pide("tag", "laser", s(4.5), reason="TOO_OLD", text="pediste t = 4.500 s y tag en /tf cuelga de 'laser' desde t = 5.000 s; antes, de "
           "'odom'. No se une lo de un padre con lo del otro: solo sirve lo de después del cambio")
    yield c.paso(said=["⚠ en la grabación, tag en /tf cambia de padre, de 'odom' a 'laser': vale el último, y lo de antes del cambio no se "
                       "puede consultar."])
    yield from map(tf_al_azar, range(5))


def tf_al_azar(k):
    """Etiquetas que aparecen, cambian de padre, llegan tarde, y dos nodos que las publican; con un árbol que se mueve."""
    rng = random.Random(3000 + k)
    tree = al_azar(rng)
    c = Caso(f"al azar con /tf {k}", tree, tf=True, grabacion=k == 4)
    fijos, tags, t = [f["name"] for f in tree["frames"]], [f"tag{i}" for i in range(4)], s(1)
    for a in fijos + tags:
        c.escucha(a, "m0")
    padres = {}
    for _ in range(40):
        t += s(rng.choice((0.05, 0.1, 0.1, 0.3, 1.1)))
        for x in topics(tree):
            if rng.random() < 0.8:
                c.muestra(x, t, valor_al_azar(rng, tree, x))
        marcos = []
        for j, tag in enumerate(tags):                       # cada una cuelga de lo fijo, o de una de antes
            if tag not in padres or rng.random() < 0.03:
                padres[tag] = rng.choice(fijos + [x for x in tags[:j] if x in padres])
            if rng.random() < 0.7:
                marcos.append((tag, padres[tag], valor_al_azar(rng, tree, "/tf", 0.03), t - s(rng.choice((0, 0, 0.02, 0.4)))))
        c.tf(t, *marcos, source=rng.choice((1, 1, 1, 1, 2)))
        if len(padres) == len(tags) and all(x in c.o.frames for x in tags):
            for _ in range(3):
                a, b = rng.choice(tags), rng.choice(fijos + tags)
                c.pide(a, b, rng.choice(("LATEST", t, rng.randint(max(0, t - s(3)), t))), t)
                c.dos(a, rng.randint(max(0, t - s(1)), t), b, rng.randint(max(0, t - s(1)), t), rng.choice(fijos), t)
    return c


def casos():
    yield from (motivos(), no_sirve(), tilde(), sostener(), lento(), desorden(), otro_arbol(), grabacion(), usos())
    yield from espera()
    yield from (otro_marco_del_mismo_topic(), lo_malo_de_antes(), otro_tipo_en_el_topic(), tope_de_muestras())
    yield from reinicios()
    yield from dos_fuentes()
    yield from dos_horas()
    yield from huecos()
    yield from interpolar()
    yield from sostenidos()
    yield from numeros_raros()
    yield from lo_que_nadie_miraba()
    yield from (reloj_de_otra(), llega_antes(), *el_reloj_o_el_nodo(), dos_topics_de_la_misma(), llega_antes_de_aqui(), llega_antes_en_simulacion(1, "de simulación"),
                llega_antes_en_simulacion(2, "de reproducción"))
    yield from los_de_tf()
    yield from map(uno_al_azar, range(12))


def tramos():
    """Dónde se parte una grabación. Lo que debe salir está escrito a mano."""
    def caso(nombre, mensajes, *salen, **silence):
        return {"nombre": nombre, "silence": {"/" + k: v for k, v in silence.items()},
                "mensajes": [[topic, None if t is None else str(s(t)), fuente, str(s(t or 0) if now is None else s(now))]
                             for topic, t, fuente, now in ((*m, *(1, None)[len(m) - 2:]) for m in mensajes)],
                "tramos": [{"ranges": dict(zip(("/odom", "/estado", "/frames"), filter(None, rangos))) if None not in rangos else
                            {k: v for k, v in zip(("/odom", "/estado", "/frames"), rangos) if v}, "first": str(s(a)),
                            "last": str(s(b))} for a, b, *rangos in salen]}

    o, e, f = "/odom", "/estado", "/frames"
    yield caso("uno solo, con algo de desorden", [(o, 0), (e, 0), (o, 1), (o, 0.5), (e, 1), (o, 2)], (0, 2, [0, 4], [0, 2]))
    yield caso("retrocede 1 s justo: no es otro tramo", [(o, 5), (o, 4), (o, 6)], (4, 6, [0, 3]))
    yield caso("vuelve a empezar todo a la vez", [(o, 0), (e, 0), (o, 9), (e, 9), (o, 0), (e, 0.1), (o, 3)],
               (0, 9, [0, 2], [0, 1 + 1]), (0, 3, [2, 4], [2, 3]))
    yield caso("un topic lento se entera después: lo suyo de en medio es del tramo anterior",
               [(o, 0), (e, 0), (o, 9), (e, 9), (o, 0), (e, 9.5), (o, 0.5), (e, 0.6), (o, 1)],
               (0, 9.5, [0, 2], [0, 3]), (0, 1, [2, 5], [3, 4]))
    yield caso("tres tramos", [(o, 0), (o, 9), (o, 0), (o, 8), (o, 2)], (0, 9, [0, 2]), (0, 8, [2, 4]), (2, 2, [4, 5]))
    yield caso("mucho después, uno solo: es otro tramo", [(o, 0), (e, 100), (o, 9), (o, 0), (e, 101), (o, 9), (e, 50)],
               (0, 100, [0, 2], [0, 1]), (0, 101, [2, 4], [1, 2]), (50, 50, None, [2, 3]))
    yield caso("otros nodos: cambian los source_id, y la hora de llegada también vuelve a empezar",
               [(f, 0), (o, 0.1), (o, 9), (f, 9), (f, 0, 2), (o, 0.1, 2), (o, 5, 2)],
               (0, 9, [0, 2], None, [0, 2]), (0, 5, [2, 4], None, [2, 3]), frames=2_500_000_000)
    yield caso("dos fuentes con relojes desfasados: no son tramos",
               [(o, 0), (o, 100, 2, 0.01), (o, 0.5), (o, 100.5, 2, 0.51), (o, 1), (o, -50, 2, 1.01), (o, 1.5)], (0, 1.5, [0, 7]))
    yield caso("los anuncios y lo de otro reloj no cuentan, pero ocupan su lugar", [(o, None), (o, 5), (o, None), (o, 1), (o, None)],
               (5, 5, [0, 3]), (1, 1, [3, 5]))
    # Lo del dueño nuevo, si no retrocede, es el mismo tramo
    yield caso("un nodo que se reinicia y sigue la hora", [(o, 1), (o, 2), (o, 5.5, 2), (o, 6, 2)], (1, 6, [0, 4]))
    # SETTLE_NS: 5 s, en el tiempo del tramo nuevo
    for tarde, salen in ((5, [(0, 9.5, [0, 2], [0, 3]), (0, 5, [2, 5], [3, 4])]),
                         (5.1, [(0, 9, [0, 2], [0, 2]), (0, 9.5, [2, 5], [2, 3]), (1, 1, None, [3, 4])])):
        yield caso(f"el lento se entera {tarde} s después", [(o, 0), (e, 0), (o, 9), (e, 9), (o, 0), (e, 9.5), (o, 3), (o, tarde),
                                                             (e, 1)], *salen)
    yield caso("uno que ya había vuelto a empezar, otra vez enseguida: es otro tramo",
               [(o, 0), (e, 0), (o, 9), (e, 9), (o, 0), (e, 0.1), (e, 3), (e, 0.5)],
               (0, 9, [0, 2], [0, 2]), (0, 3, [2, 3], [2, 4]), (0.5, 0.5, None, [4, 5]))
    # /frames puede callar 2.5 s, y no los 3 que saldrían de su periodo
    yield caso("a /frames no se le mide el periodo", [(f, 10), (f, 11), (f, 12), (f, 5, 2, 14.6)],
               (10, 12, None, None, [0, 3]), (5, 5, None, None, [3, 4]), frames=2_500_000_000)
    yield caso("lo mismo sin decirlo: todavía es del primero", [(f, 10), (f, 11), (f, 12), (f, 5, 2, 14.6), (f, 13, 1, 14.7)],
               (10, 13, None, None, [0, 5]))
    # La hora en que llegan también se detiene si el simulador vuelve a empezar mientras se graba. El primero no vuelve
    yield caso("el simulador se reinicia mientras se graba: la hora de llegada está detenida",
               [(o, 6), (o, 7), (o, 8), (o, 0, 2, 8), (o, 1, 2, 8), (o, 9, 2)], (6, 8, [0, 3]), (0, 9, [3, 6]))
    # …y el otro habla, desde ahí, más de lo que se le pide en vivo (3 periodos del dueño, entre 1 s y 3 s o más)
    yield caso("el último en hablar es un intruso con la hora atrasada: no es otro tramo",
               [(o, 6), (o, 4, 2, 6), (o, 7), (o, 5, 2, 7), (o, 8), (o, 6, 2, 8), (o, 7, 2, 8), (o, 9, 2, 8)], (6, 8, [0, 8]))
    yield caso("por la hora de llegada también puede ser bastante", [(o, 6), (o, 7), (o, 8), (o, 0, 2, 8), (o, 0.5, 2, 11.1)],
               (6, 8, [0, 3]), (0, 0.5, [3, 5]))
    for nombre, topic, salen, paso, dura, pide in (("menos de 1 s", o, ([0, 5],), 0.1, 0.9, {}),
                                                   ("menos de 3 periodos", o, ([0, 5],), 2, 5.5, {}),
                                                   ("menos de los 3 s de /frames", f, (None, None, [0, 5]), 0.1, 2.9, {"frames": s(3)})):
        yield caso(f"el otro habla {nombre}", [(topic, 6), (topic, 6 + paso), (topic, 6 + 2 * paso), (topic, 0, 2, 6 + 2 * paso),
                                               (topic, dura, 2, 6 + 2 * paso)], (6, 6 + 2 * paso, *salen), **pide)
    # El lento manda poco: basta con que otro topic ya haya vuelto a empezar. Pasados 5 s, ya no
    yield caso("vuelve a empezar uno rápido, y uno lento con dos mensajes",
               [(o, 6), (e, 6.5), (o, 7), (e, 7.5), (o, 8), (o, 0, 2, 8), (e, 7.9, 1, 8), (e, 0.5, 5, 8), (o, 1, 2, 8), (e, 1.5, 5, 8),
                (o, 9, 2)], (6, 8, [0, 3], [0, 3]), (0, 9, [3, 6], [3, 5]))
    yield caso("mucho después, un mensaje suelto de otro no abre un tramo",
               [(o, 6), (e, 6.5), (o, 7), (e, 7.5), (o, 8), (o, 0, 2, 8), (e, 8, 1, 8), (o, 5.5, 2, 8), (e, 0.5, 5, 8), (o, 9, 2)],
               (6, 8, [0, 3], [0, 2]), (0, 9, [3, 6], [2, 4]))
    yield caso("medio segundo de atraso no es otra corrida, aunque el primero no vuelva",
               [(o, 0), (o, 1), (o, 2), (o, 1.5, 2, 2), (o, 6, 2, 2)], (0, 2, [0, 5]))
    yield caso("después de un tramo, la hora de antes se mide con la de ese tramo",
               [(o, 8), (o, 9), (o, 0), (o, 1), (o, 5, 2, 1), (o, 9, 2, 1)], (8, 9, [0, 2]), (0, 1, [2, 6]))
    yield caso("de /frames no se mide el periodo: aunque salga seguido, su dueño puede callar 3 s",
               [("/frames", x) for x in (0, 0.1, 0.2)] + [("/frames", 1.5, 2, 1.5), ("/frames", -5, 2, 1.6), ("/frames", 3)],
               (0, 3, None, None, [0, 6]), frames=s(3))
    yield caso("otro nodo que sigue la hora no toma el lugar antes de tiempo, aunque el primero no vuelva",
               [(o, 0), (o, 1), (o, 2), (o, 2.1, 2), (o, 2.2, 2)], (0, 2, [0, 5]))
    yield caso("lo mismo, pero el primero vuelve: es un intruso",
               [(o, 0), (o, 4), (o, 8), (o, 0, 2, 8), (o, 1, 2, 8), (o, 9)], (0, 9, [0, 6]))


def main() -> None:
    lista = [c.caso for c in casos()]
    texto = ",\n".join('{"nombre": ' + json.dumps(c["nombre"], ensure_ascii=False)
                       + f', "grabacion": {json.dumps(c["grabacion"])}, "clock": {c["clock"]}, ' + ('"tf": true, ' if "tf" in c else "") + '"pasos": [\n'
                       + ",\n".join(json.dumps(p, ensure_ascii=False) for p in c["pasos"]) + "\n]}" for c in lista)
    cortes = ",\n".join(json.dumps(t, ensure_ascii=False) for t in tramos())
    OUT.write_text('{"tolerancia": 1e-9, "casos": [\n' + texto + '\n], "tramos": [\n' + cortes + "\n]}\n", encoding="utf-8",
                   newline="\n")
    print(f"{OUT}: {len(lista)} casos, {sum(len(c['pasos']) for c in lista)} pasos, {OUT.stat().st_size} bytes")


if __name__ == "__main__":
    main()
