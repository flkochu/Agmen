"""agmen.frames: las consultas de marcos en el tiempo (RFC 0013 §3.8 y §3.9).

- Los casos compartidos con C++ y JavaScript (tests/vectors/marcos_consulta.json): cada motivo con su texto.
- Contra una cuenta independiente con matrices de NumPy (el Oraculo de tests/vectors/generar_marcos.py): árboles, tiempos y
  articulaciones al azar, en el borde del historial y con muestras en desorden.
- En vivo, con un hub de verdad: el ejemplo del RFC, qué se escucha, @frames.on, el reloj en pausa, el cierre.
- Una grabación contesta lo mismo que en vivo.

    python -m unittest discover -s python
"""

from __future__ import annotations

import contextlib
import dataclasses
import dis
import importlib.util
import io
import json
import math
import os
import random
import re
import select
import socket
import subprocess
import sys
import tempfile
import threading
import time
import tracemalloc
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import agmen  # noqa: E402
from agmen import clock, frames as fr, frames_buffer as fb, frames_cmd as fc, frames_math as fm  # noqa: E402
from agmen import _mcap, frames_pub, hubproto as hp, msgs, pubsub, relojes, wire  # noqa: E402
from agmen import hub as hubmod  # noqa: E402
from agmen.clock import Clock  # noqa: E402
from agmen.frames import LATEST, FrameError, Frames  # noqa: E402
from agmen.record import Recorder  # noqa: E402
from agmen.relojes import Reloj  # noqa: E402

try:
    import numpy as np
except ImportError:          # el CI lo instala; sin NumPy, esas pruebas se saltan y lo dicen
    np = None

VECTORS = HERE.parent / "tests" / "vectors"
SEC = fb.SEC


def generador():
    spec = importlib.util.spec_from_file_location("generar_marcos", VECTORS / "generar_marcos.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def arbol(d: dict) -> msgs.FrameTree:
    """El FrameTree de un diccionario como los de marcos_consulta.json."""
    v, q = (lambda x: msgs.Vector3(*x)), (lambda x: msgs.Quaternion(*x))
    frames = [msgs.Frame(name=f["name"], parent=f.get("parent", ""), kind=msgs.FrameKind(f["kind"]),
                         translation=v(f.get("translation", (0, 0, 0))), rotation=q(f.get("rotation", (0, 0, 0, 1))),
                         topic=f.get("topic", ""), hold_ms=f.get("hold_ms", 0), joint=f.get("joint", ""),
                         joint_type=msgs.JointType(f.get("joint_type", 0)), axis=v(f.get("axis", (0, 0, 0))))
              for f in d["frames"]]
    joints = [msgs.JointGroup(name=g["name"], state=g["state"], command="", names=g["names"], kp=[], kd=[])
              for g in d.get("joints", [])]
    return msgs.FrameTree(robot="r", profile="real", version=d.get("version", 1), frames=frames, joints=joints,
                          topics=[msgs.TopicFrame(**t) for t in d.get("topics", [])])


def pose(valor) -> msgs.Pose:
    return msgs.Pose(position=msgs.Vector3(*valor[:3]), orientation=msgs.Quaternion(*valor[3:]))


def estado(valor):
    n = len(valor)
    return msgs.JointState[n](position=[math.nan if x is None else x for x in valor], velocity=[0.0] * n, effort=[0.0] * n)


def mensaje(p: dict, mas: int = 0):
    """El mensaje de un paso "sample" de marcos_consulta.json."""
    def numeros(valor):
        return [math.nan if x is None else float(x) for x in valor]

    if "tf" not in p:
        return pose(numeros(p["pose"])) if "pose" in p else estado(numeros(p["position"])) if p["position"] else None
    out = []
    for hijo, padre, t, valor in p["tf"]:
        x, t = numeros(valor), int(t)
        out += [msgs.FrameTransform(t and t + mas, padre, hijo.replace("#", str(i)), msgs.Vector3(*x[:3]), msgs.Quaternion(*x[3:]))
                for i in range(p.get("fill", 1))]
    return msgs.FrameTransforms(out)


def paquete(m, topic: str, t: int, clock: int = 0, source: int = 7) -> bytes:
    return bytes(wire.encode(m, 0, t, t, topic=topic, source_id=source, clock=clock))


def esperar(que, segundos: float = 5.0) -> bool:
    end = time.monotonic() + segundos
    while time.monotonic() < end:
        if que():
            return True
        time.sleep(0.005)
    return bool(que())


class Consola:
    """Un sys.stderr propio (una consola gráfica): con cada aviso consulta los marcos, desde otro hilo y desde el mismo. Si no le
    contestan en 5 s, el aviso se dijo con un candado tomado."""

    def __init__(self, consulta):
        self.consulta, self.dicho, self.atorados, self.dentro = consulta, [], [], threading.local()

    def write(self, texto):
        self.dicho.append(texto)
        if texto.strip() and not getattr(self.dentro, "si", False):
            self.dentro.si = True
            try:
                otro = threading.Thread(target=self.desde_otro, daemon=True)
                otro.start()
                otro.join(5)
                if otro.is_alive():
                    self.atorados.append(texto)                  # y desde el mismo hilo, ya no regresaría
                else:
                    self.consulta()
            finally:
                self.dentro.si = False
        return len(texto)

    def desde_otro(self):
        self.dentro.si = True
        self.consulta()

    def flush(self):
        pass


class Comparar(unittest.TestCase):
    def igual(self, r, translation, rotation, age, held, donde="", tol=1e-9):
        self.assertTrue(r, f"{donde}: {r}")
        t, q = r.transform.translation, r.transform.rotation
        for a, b in zip((t.x, t.y, t.z), translation, strict=True):
            self.assertAlmostEqual(a, b, delta=tol, msg=donde)
        q = (q.x, q.y, q.z, q.w)
        signo = math.copysign(1.0, sum(a * b for a, b in zip(q, rotation)))
        for a, b in zip(q, rotation, strict=True):
            self.assertAlmostEqual(a, signo * b, delta=tol, msg=donde)
        self.assertAlmostEqual(math.hypot(*q), 1.0, delta=1e-12)
        self.assertEqual(r.held, held, donde)
        if age is None:
            self.assertTrue(math.isnan(r.age), donde)
        else:
            self.assertAlmostEqual(r.age, age, delta=1e-9, msg=donde)


class TestVectores(Comparar):
    """tests/vectors/marcos_consulta.json. No necesita NumPy."""

    def test_casos(self):
        data = json.loads((VECTORS / "marcos_consulta.json").read_text(encoding="utf-8"))
        self.assertGreater(len(data["casos"]), 20)
        motivos = set()
        for caso in data["casos"]:
            with self.subTest(caso["nombre"]):
                motivos |= self.correr(caso, data["tolerancia"])
        self.assertEqual(motivos - {""}, {"NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "NO_TREE",
                                          "OTHER_CLOCK"})

    def correr(self, caso, tol) -> set:
        dicho, motivos = {}, set()
        b = fb.Buffer(keep=None if caso["grabacion"] else fb.HISTORY_NS, say=dicho.setdefault, recorded=caso["grabacion"],
                      tf=caso.get("tf", False))
        b.clock = caso["clock"]
        for i, p in enumerate(caso["pasos"]):
            donde = f"{caso['nombre']}, paso {i}: {json.dumps(p, ensure_ascii=False)[:300]}"
            if self.meter(b, p):
                pass
            elif "on" in p:
                on = p["on"]
                lista = fb.Waiting(int(on["max_wait"]), on["queue"],
                                   lambda held, on=on: b.lookup(on["source"], on["target"], held.at))
            elif "out" in p:
                now = int(p.get("pump", p.get("now")))
                if "message" in p:
                    lista.add(p["message"], int(p["at"]), now)
                salen = [{"id": h.item, "reason": r.reason, "text": r.text} for h, r in lista.pump(lambda now=now: now)]
                self.assertEqual([{k: x[k] for k in y} for x, y in zip(salen, p["out"])] + salen[len(p["out"]):], p["out"],
                                 donde)
            elif "counts" in p:
                f = b.feed(p["counts"])
                self.assertEqual((f.received, f.used, dict(f.discarded)), (p["received"], p["used"], p["discarded"]), donde)
            elif "said" in p:
                self.assertEqual(list(dicho.values()), p["said"], donde)
            else:
                r = self.preguntar(b, **p["lookup"])
                motivos.add(r.reason)
                self.assertEqual(r.clock_warning, p.get("clock_warning", ""), donde)
                if "reason" in p:
                    self.assertEqual((bool(r), r.reason), (False, p["reason"]), f"{donde}\n{r}")
                    self.assertTrue(math.isnan(r.age) and r.transform is None and not r.held, donde)
                    if "text" in p:
                        self.assertEqual(r.text, p["text"], donde)
                    self.assertTrue(r.text.startswith(p.get("starts", "")), f"{donde}\n{r}")
                elif "translation" in p:
                    self.igual(r, p["translation"], p["rotation"], p["age"], p["held"], donde, tol)
                    self.usos(r, p, donde, tol)
        return motivos

    @staticmethod
    def meter(b, p) -> bool:
        """Los pasos que no preguntan nada. False si no es uno de esos."""
        if "tree" in p:
            b.set_tree(arbol(p["tree"]))
        elif "tree_note" in p:
            b.tree_note = p["tree_note"]
        elif "note" in p:
            b.feed(p["topic"]).note = p["note"]
        elif "wrong_type" in p:
            b.wrong_type(p["topic"], p["wrong_type"], p.get("source"), int(p.get("now", 0)), int(p["real"]) if "real" in p else None)
        elif "sample" in p:
            now = int(p.get("now", p["t"]))
            for k in range(p.get("repeat", 1)):
                mas = k * int(p.get("every", 0))
                b.add(p["sample"], int(p["t"]) + mas, p["clock"], p["source"], mensaje(p, mas), now + mas, int(p.get("real", now)) + mas,
                      p.get("host", ""), int(p["wall"]) + mas if "wall" in p else None)
        elif "clocks" in p:
            b.set_clocks({ip: Reloj(n, None if d is None else int(d), *map(int, mas)) for ip, (n, d, *mas) in p["clocks"].items()},
                         int(p["real"]))
        else:
            return False
        return True

    def test_quien_recibe_un_aviso_puede_consultar(self):
        """Cada aviso que existe: se dice sin ningún candado tomado."""
        data, vistos = json.loads((VECTORS / "marcos_consulta.json").read_text(encoding="utf-8")), set()
        for caso in data["casos"]:
            ya, pares = set(), [("nadie", "nada")]

            def consulta():
                for par in pares:
                    b.lookup(*par, LATEST)
                b.topics()

            def di(clave, texto):
                que = ("relojes",) if clave[0] == "relojes" else ("tf" if clave[0] == "tf" else "un topic", clave[1])
                vistos.add(que)
                if que not in ya:
                    ya.add(que)
                    consola.write(texto)
            consola = Consola(consulta)
            b = fb.Buffer(keep=None if caso["grabacion"] else fb.HISTORY_NS, say=di, recorded=caso["grabacion"], tf=caso.get("tf", False))
            b.clock = caso["clock"]
            for p in caso["pasos"]:
                if not self.meter(b, p) and "lookup" in p:
                    self.preguntar(b, **p["lookup"])
                    pares[1:] = [(p["lookup"]["source"], p["lookup"]["target"])]
                self.assertFalse(b.notices._due, "se quedó sin decir")
            if feeds := b.feeds():
                b.unreadable(feeds[-1].topic, "roto")
                self.assertFalse(b.notices._due, "se quedó sin decir")
            self.assertEqual(consola.atorados, [], caso["nombre"])
        de_los_dos = {"BAD_SAMPLE", "OTHER_CLOCK", "OUT_OF_ORDER", "WRONG_TYPE", "callado", "dos", "dueño", "intruso", "reinicio"}
        self.assertEqual(vistos, {("relojes",)} | {("un topic", x) for x in de_los_dos} | {("tf", x) for x in (
            de_los_dos - {"WRONG_TYPE"} | {"declarado", "dos padres", "escucho", "lleno", "nombre", "padre", "t-cero"})})

    def usos(self, r, p, donde, tol):
        for que in ("apply", "apply_vector"):
            if que in p:
                for x, y in zip(getattr(r, que)(tuple(p[que][0])), p[que][1], strict=True):
                    self.assertAlmostEqual(x, y, delta=tol, msg=donde)
        if "apply_pose" in p:
            entra, sale = p["apply_pose"]
            q = r.apply_pose(pose(entra))
            self.assertIsInstance(q, msgs.Pose)
            t = msgs.Transform(translation=q.position, rotation=q.orientation)
            self.igual(fb.FrameResult(fm.pose_of(t), 0.0), sale[:3], sale[3:], 0.0, False, donde, tol)

    def test_tramos(self):
        data = json.loads((VECTORS / "marcos_consulta.json").read_text(encoding="utf-8"))
        self.assertGreater(len(data["tramos"]), 8)
        for caso in data["tramos"]:
            with self.subTest(caso["nombre"]):
                entran = [(t, None if x is None else int(x), f, int(now)) for t, x, f, now in caso["mensajes"]]
                self.assertEqual([{"ranges": x.ranges, "first": str(x.first), "last": str(x.last)}
                                  for x in fb.split_restarts(entran, caso["silence"])], caso["tramos"])

    @staticmethod
    def preguntar(b, source, target, now, real=None, at=None, source_time=None, target_time=None, fixed=None):
        def ns(x):
            return LATEST if x == "LATEST" else None if x is None else int(x)

        if fixed is None:
            return b.lookup(source, target, ns(at), ns(now), ns(real))
        return b.lookup_two(source, ns(source_time), target, ns(target_time), fixed, ns(now))

    @unittest.skipIf(np is None, "necesita NumPy")
    def test_el_archivo_es_el_del_generador(self):
        """Quien cambia el generador vuelve a escribir el archivo."""
        def parecido(a, b, donde):
            if isinstance(a, float) and isinstance(b, float):
                return self.assertAlmostEqual(a, b, delta=1e-8, msg=donde)
            self.assertEqual(type(a), type(b), donde)
            if isinstance(a, dict):
                self.assertEqual(list(a), list(b), donde)
                return [parecido(a[k], b[k], f"{donde}.{k}") for k in a]
            if isinstance(a, list):
                self.assertEqual(len(a), len(b), donde)
                return [parecido(x, y, f"{donde}[{i}]") for i, (x, y) in enumerate(zip(a, b))]
            self.assertEqual(a, b, donde)

        g, archivo = generador(), json.loads((VECTORS / "marcos_consulta.json").read_text(encoding="utf-8"))
        for clave, hechos in (("casos", [c.caso for c in g.casos()]), ("tramos", list(g.tramos()))):
            parecido(archivo[clave], json.loads(json.dumps(hechos)), "corre: python tests/vectors/generar_marcos.py")


@unittest.skipIf(np is None, "necesita NumPy")
class TestContraElOraculo(Comparar):
    """Muchos más casos al azar que los del archivo, con el historial lleno y recortado."""

    def test_al_azar(self):
        g, contestadas, motivos = generador(), 0, {}
        for semilla in range(40):
            rng = random.Random(semilla)
            tree = g.al_azar(rng)
            grabacion = semilla % 5 == 4
            o, b = g.Oraculo(tree, grabacion), fb.Buffer(keep=None if grabacion else fb.HISTORY_NS, recorded=grabacion)
            b.set_tree(arbol(tree))
            nombres, relojes = [f["name"] for f in tree["frames"]], {t: 0 for t in g.topics(tree)}
            fuentes, real = {t: 1 for t in relojes}, 0
            for n in nombres:
                b.lookup(n, "m0", 0)
            for vuelta in range(300):
                for topic in relojes:
                    relojes[topic] += rng.choice((2, 10, 40, 120)) * 1_000_000 if rng.random() < 0.99 else rng.choice(
                        (SEC, SEC + 1, 700_000_000, 1_600_000_000))
                    if rng.random() < 0.01:                  # otro nodo lo publica desde ahora: el de antes calló
                        fuentes[topic] += 1
                    otra = rng.random() < 0.05               # uno de más, con su propio reloj
                    atras = 0
                    if rng.random() < 0.1:                   # desorden, justo en el borde de 1 s, o un reinicio
                        atras = rng.choice((1, SEC, SEC + 1, rng.randrange(SEC))) if rng.random() < 0.2 else rng.randrange(
                            200_000_000)
                    t = relojes[topic] - atras
                    if atras > SEC:
                        relojes[topic] = t
                    valor = g.valor_al_azar(rng, tree, topic, 0.03)
                    fuente, ahora = 1000 if otra else fuentes[topic], relojes[topic]
                    t += rng.choice((0, 100 * SEC, -100 * SEC, -3 * SEC)) if otra else 0
                    if semilla % 3 == 1:                     # la hora de Agmen va más lento, más rápido o se detiene
                        real += rng.choice((1, 20, 90, 600, 1100)) * 1_000_000
                    o.add(topic, t, valor, fuente, ahora, real or ahora)
                    b.add(topic, t, 0, fuente, pose(valor) if topic != "/estado" else estado(valor), ahora, real or ahora)
                if vuelta % 60 == 59:
                    for _ in range(12):
                        contestadas += self.comparar(rng, o, b, nombres, max(relojes.values(), default=SEC), motivos)
        self.assertGreater(contestadas, 700)
        self.assertGreater(min(motivos["NOT_YET"], motivos["TOO_OLD"], motivos["NO_DATA"]), 50)

    def comparar(self, rng, o, b, nombres, fin, motivos) -> bool:
        source, target = rng.choice(nombres), rng.choice(nombres)
        bordes = [t + d for f in o.camino(source, target) if f["kind"] for m in [o.muestras(f)] if m
                  for t in (min(m), max(m), max(m) - fb.HISTORY_NS, rng.choice(list(m))) for d in (-1, 0, 1)]
        ats = [rng.choice(["LATEST", rng.randint(0, fin), rng.randint(max(0, fin - 10 * SEC), fin), *bordes])
               for _ in range(2)]
        mio = [LATEST if at == "LATEST" else at for at in ats]
        if rng.random() < 0.3:
            fijo = rng.choice(nombres)
            esperado = o.dos(source, ats[0], target, ats[1], fijo, fin)
            r = b.lookup_two(source, mio[0], target, mio[1], fijo, fin)
        else:
            esperado, r = o.consulta(source, target, ats[0], fin), b.lookup(source, target, mio[0], fin)
        donde = f"{source} → {target} en {ats}"
        if isinstance(esperado, str):
            self.assertEqual(r.reason, esperado, donde)
            motivos[esperado] = motivos.get(esperado, 0) + 1
            return False
        m, age, held = esperado
        self.igual(r, m[:3, 3], generador_cuaternion(m), age, held, donde)
        p = np.array([[1.0, -2.0, 0.5], [0.0, 0.0, 0.0]])
        np.testing.assert_allclose(r.apply(p), p @ m[:3, :3].T + m[:3, 3], atol=1e-9)
        return True


def generador_cuaternion(m):
    return _G.cuaternion(m[:3, :3])


_G = generador() if np is not None else None


class TestResultado(unittest.TestCase):
    def setUp(self):
        self.r = fb.FrameResult(fm.Rigid((1.0, 2.0, 3.0), (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))), 0.0)   # 90° en z

    def cerca(self, a, b):
        self.assertEqual(len(a), len(b))
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, delta=1e-12)

    def test_apply_sin_numpy(self):
        self.cerca(self.r.apply((1, 0, 0)), (1, 3, 3))
        self.assertIsInstance(self.r.apply((1, 0, 0)), tuple)
        a, b = self.r.apply([(1, 0, 0), [0.0, 1.0, 0.0]])
        self.cerca(a, (1, 3, 3))
        self.cerca(b, (0, 2, 3))
        self.assertEqual(self.r.apply([]), [])
        self.assertEqual(len(self.r.apply((p for p in [(0, 0, 0)] * 3))), 3)
        for malo in [(1, 2)], [(1, 2, 3, 4)], (1, 2):
            with self.assertRaisesRegex(ValueError, "3 números"):
                self.r.apply(malo)
        with self.assertRaisesRegex(ValueError, r"\(1, 2\). Agrega z = 0"):
            self.r.apply([(1, 2)])

    def test_vectores_y_poses(self):
        """Una velocidad solo gira; una pose se compone."""
        self.cerca(self.r.apply_vector((1, 0, 0)), (0, 1, 0))
        self.cerca(self.r.apply_vector([(1, 0, 0), (0, 0, 2)])[1], (0, 0, 2))
        v = self.r.apply_vector(msgs.Vector3(1.0, 0.0, 0.0))
        self.assertIsInstance(v, msgs.Vector3)
        self.cerca((v.x, v.y, v.z), (0, 1, 0))
        p = self.r.apply(msgs.Vector3(1.0, 0.0, 0.0))
        self.cerca((p.x, p.y, p.z), (1, 3, 3))
        aqui = pose([1, 0, 0, 0, 0, math.sqrt(0.5), math.sqrt(0.5)])
        for entra in (aqui, msgs.Odometry(pose=aqui), msgs.Transform(aqui.position, aqui.orientation)):
            q = self.r.apply_pose(entra)
            self.assertIsInstance(q, msgs.Pose)
            self.cerca((q.position.x, q.position.y, q.position.z), (1, 3, 3))
            self.assertAlmostEqual(abs(q.orientation.z), 1.0)              # 90° + 90°
        with self.assertRaisesRegex(ValueError, "NaN"):
            self.r.apply_pose(pose([math.nan, 0, 0, 0, 0, 0, 1]))
        with self.assertRaisesRegex(TypeError, "va una Pose"):
            self.r.apply_pose((1, 2, 3))

    @unittest.skipIf(np is None, "necesita NumPy")
    def test_apply_con_numpy(self):
        for dtype in ("f4", "f8", "i4"):
            for forma in ((3,), (1, 3), (3, 3), (0, 3), (4, 5, 3)):
                p = np.arange(math.prod(forma), dtype=dtype).reshape(forma)
                antes, out = p.copy(), self.r.apply(p)
                self.assertEqual((out.shape, out.dtype), (forma, np.float64))
                np.testing.assert_array_equal(p, antes)
                for x, y in zip(p.reshape(-1, 3), out.reshape(-1, 3)):
                    self.cerca(tuple(y), self.r.apply(tuple(map(float, x))))
        self.assertTrue(np.isnan(self.r.apply(np.array([[np.nan, 0, 0]]))).any())
        for malo in (np.zeros((3, 2)), np.zeros(4), np.array(1.0)):
            with self.assertRaisesRegex(ValueError, "última dimensión"):
                self.r.apply(malo)
        with self.assertRaisesRegex(ValueError, r"mide \(3, 2\).*Agrega z = 0: np.column_stack"):
            self.r.apply(np.zeros((3, 2)))
        np.testing.assert_allclose(self.r.apply_vector(np.eye(3)), [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], atol=1e-12)

    def test_sin_respuesta(self):
        r = fb.FrameResult(reason="NO_PATH", text="no hay camino")
        self.assertFalse(r)
        self.assertIsNone(r.transform)
        with self.assertRaisesRegex(FrameError, "NO_PATH: no hay camino"):
            r.apply([(0, 0, 0)])
        for f in (r.apply_vector, r.apply_pose):
            with self.assertRaises(FrameError):
                f((0, 0, 0))
        self.assertIn("NO_PATH", repr(r))
        self.assertEqual((self.r.reason, self.r.text), ("", ""))
        self.assertIsInstance(self.r.transform, msgs.Transform)

    def test_se_publica(self):
        """r.transform es el mensaje: se puede mandar tal cual."""
        self.assertEqual(msgs.Transform.decode_payload(self.r.transform.encode_payload()), self.r.transform)


class TestSinNumpy(unittest.TestCase):
    def test_no_lo_carga(self):
        code = ("import sys; sys.modules['numpy'] = None\n"
                "from agmen import frames, frames_buffer as fb, msgs\n"
                "b = fb.Buffer(); F = msgs.Frame\n"
                "b.set_tree(msgs.FrameTree(frames=[F('a'), F('b', 'a', translation=msgs.Vector3(1, 0, 0))]))\n"
                "print(b.lookup('b', 'a', 0).apply([(1, 2, 3)]))")
        out = subprocess.run([sys.executable, "-c", code], cwd=HERE, capture_output=True, text=True, timeout=60)
        self.assertEqual(out.stdout.strip(), "[(2.0, 2.0, 3.0)]", out.stderr)


ROBOT = {"frames": [{"name": "map", "kind": 0}, {"name": "odom", "parent": "map", "kind": 1, "topic": "/localizacion",
                                                 "hold_ms": 1500},
                    {"name": "base_link", "parent": "odom", "kind": 1, "topic": "/odom"},
                    {"name": "laser", "parent": "base_link", "kind": 0, "translation": [0.1, 0.0, 0.2]},
                    {"name": "camara", "parent": "base_link", "kind": 0, "translation": [0.0, 0.0, 0.5]},
                    {"name": "brazo", "parent": "base_link", "kind": 2, "joint": "codo", "axis": [0.0, 0.0, 1.0]}],
         "joints": [{"name": "brazo", "state": "/brazo/estado", "names": ["hombro", "codo"]}],
         "topics": [{"topic": "/laser", "frame": "laser"}, {"topic": "/imu", "frame": "base_link"}]}


class TestHistorial(unittest.TestCase):
    def test_ctrl_c_no_deja_tomado_el_candado(self):
        """Un Ctrl+C en cualquier vuelta de un ciclo suelta el candado: si no, la consulta siguiente se cuelga. (En Python 3.12 y
        3.13, dentro de una lista o un diccionario con `if`, no pasa por el final del `with`.)"""
        tree = {"frames": [{"name": "odom", "kind": 0}] + [{"name": f"m{i}", "parent": "odom", "kind": 1, "topic": f"/t{i}"} for i in range(3)]}
        saltos: dict = {}                                       # de cada función, dónde da otra vuelta

        def usar(b):
            b.set_tree(arbol(tree))
            for i in range(3):
                b.lookup(f"m{i}", "odom", 0)
            b.set_tree(arbol(tree))
            for t in (1, 2):                                    # y los marcos de /tf: uno normal, uno que pasa a ser de /frames…
                b.lookup("tag", "m1", LATEST, t * SEC, t * SEC, t * SEC)
                b.add("/tf", t * SEC, 0, 1, msgs.FrameTransforms([
                    msgs.FrameTransform(t * SEC, "m1" if t == 1 else "odom", n, rotation=msgs.Quaternion(w=1.0))
                    for n in ("tag", "caja", "tag")]), t * SEC, t * SEC)
            b.set_tree(arbol({"frames": [*tree["frames"], {"name": "caja", "parent": "odom", "kind": 0}]}))
            b.lookup("tag", "odom", LATEST, 20 * SEC, 20 * SEC, 20 * SEC)       # …y al final, ninguno: ya caducaron
            b.keep_only({"/t1", "/tf"})
            b.keep_only({"/t1"})

        def interrumpe(cual):
            """Usa un Buffer con un Ctrl+C en la vuelta número `cual`. None si no hubo tantas."""
            van = 0

            def traza(marco, evento, _):
                nonlocal van
                codigo = marco.f_code
                if codigo.co_filename != fb.__file__:
                    return None
                nuevo = not marco.f_trace_opcodes
                marco.f_trace_opcodes = True                    # en cada evento: Python 3.13 lo olvida
                if nuevo and sys.version_info[:2] == (3, 12):   # no le hace caso hasta el siguiente settrace
                    sys.settrace(traza)
                if codigo not in saltos:
                    saltos[codigo] = {i.offset for i in dis.get_instructions(codigo) if i.opname.startswith("JUMP_BACKWARD")}
                if evento == "opcode" and marco.f_lasti in saltos[codigo]:
                    van += 1
                    if van == cual:
                        raise KeyboardInterrupt
                return traza

            b, antes = fb.Buffer(tf=True, say=lambda *_: None), sys.gettrace()
            sys.settrace(traza)
            try:
                usar(b)
            except KeyboardInterrupt:
                return b
            finally:
                sys.settrace(antes)
            return None

        cual = 0
        while (b := interrumpe(cual := cual + 1)) is not None:
            self.assertFalse(b._lock.locked(), f"en la vuelta {cual}")
        self.assertGreater(cual, 20)

    def test_posicion_mala_despues_de_cambiar_el_arbol(self):
        """Lo mismo en C++: test_frames.cpp."""
        def con(nombre):
            return arbol({"frames": [{"name": "o", "kind": 0}, {"name": "a", "parent": "o", "kind": 2, "joint": nombre, "axis": [0, 0, 1]}],
                          "joints": [{"name": "g", "state": "/estado", "names": [nombre]}]})

        b = fb.Buffer()
        b.set_tree(con("hombro"))
        b.lookup("a", "o", LATEST)
        b.add("/estado", 1, 0, 1, estado([0.5]))
        self.assertTrue(b.lookup("a", "o", LATEST))
        b.set_tree(con("codo"))
        b.add("/estado", 2, 0, 1, estado([math.nan]))
        self.assertIn("la posición de 'codo' es nan", b.lookup("a", "o", LATEST).text)

    def test_una_hora_no_crece(self):
        """Una hora simulada: 12 articulaciones a 50 Hz y una odometría a 25 Hz. La memoria se queda como a los 20 s."""
        names = [f"j{i}" for i in range(12)]
        tree = {"frames": [{"name": "odom", "kind": 0}, {"name": "base", "parent": "odom", "kind": 1, "topic": "/odom"}]
                + [{"name": n, "parent": "base", "kind": 2, "joint": n, "axis": [0, 0, 1]} for n in names],
                "joints": [{"name": "g", "state": "/estado", "names": names}]}
        b = fb.Buffer()
        b.set_tree(arbol(tree))
        b.lookup("j0", "odom", 0)
        p, e = pose([0.0] * 6 + [1.0]), estado([0.5] * 12)
        tracemalloc.start()
        try:
            for i in range(180_000):
                t = i * 20_000_000
                b.add("/estado", t, 0, i % 3 if i % 97 == 0 else 7, e)
                if i % 2 == 0:
                    b.add("/odom", t, 0, 1, p)
                if i == 2_000:
                    antes = tracemalloc.get_traced_memory()[0]
            despues = tracemalloc.get_traced_memory()[0]
        finally:
            tracemalloc.stop()
        self.assertLess(despues, antes * 1.6 + 200_000)
        self.assertTrue(b.lookup("j3", "odom", t - 9 * SEC))
        self.assertEqual(b.lookup("j3", "odom", t - 11 * SEC).reason, "TOO_OLD")

    def test_tiempo_que_casi_no_avanza(self):
        """10 s de datos con 1 ns entre muestras no caben: hay un tope por marco."""
        h = fb.History(True, fb.HISTORY_NS)
        for i in range(3 * fb.MAX_SAMPLES):
            h.add(i, 0.0, i)
        times, _, start, n, _, _ = h.view()
        self.assertEqual((n - start, times[n - 1]), (fb.MAX_SAMPLES, 3 * fb.MAX_SAMPLES - 1))
        self.assertLess(n, 2 * fb.MAX_SAMPLES + 2)

    def test_recortar_no_pierde_el_orden_de_llegada(self):
        """Con el historial ya recortado, un topic que vuelve a empezar todavía separa lo de antes de lo de después."""
        b = fb.Buffer()
        b.set_tree(arbol({"frames": [{"name": "map", "kind": 0}, {"name": "odom", "parent": "map", "kind": 1, "topic": "/loc"},
                                     {"name": "base", "parent": "odom", "kind": 1, "topic": "/odom"}]}))
        b.lookup("base", "map", 0)
        paso = SEC // 100
        for i in range(4000):
            b.add("/odom", 50 * SEC + i * paso, 0, 1, pose([0, 0, 0, 0, 0, 0, 1]))
            b.add("/loc", 50 * SEC + i * paso, 0, 2, pose([0, 0, 0, 0, 0, 0, 1]))
        self.assertLess(len(b.feed("/loc").tracks[0].history.block.orders), 3 * fb.COMPACT)
        for i in range(10):                                  # /odom retrocede 5 s; /loc sigue
            b.add("/odom", 85 * SEC + i * paso, 0, 1, pose([1, 0, 0, 0, 0, 0, 1]), 90 * SEC + i * paso)
        r = b.lookup("base", "map", 85 * SEC + 5 * paso)
        self.assertEqual(r.reason, "NO_DATA", r)
        self.assertRegex(r.text, "^/odom volvió a empezar, y de /loc, de donde sale odom, no ha llegado nada desde entonces")
        b.add("/loc", 90 * SEC, 0, 2, pose([0, 0, 0, 0, 0, 0, 1]))
        b.add("/odom", 90 * SEC, 0, 1, pose([1, 0, 0, 0, 0, 0, 1]))
        self.assertTrue(b.lookup("base", "map", 90 * SEC))
        self.assertEqual(b.lookup("base", "map", 89 * SEC).reason, "TOO_OLD")

    def test_consultar_mientras_entra(self):
        """Un hilo mete y recorta; otros consultan. Lo que contestan siempre es la línea recta que se metió."""
        b = fb.Buffer()
        tree = {"frames": [{"name": "a", "kind": 0}, {"name": "b", "parent": "a", "kind": 2, "joint": "j", "joint_type": 1,
                                                      "axis": [1, 0, 0]}],
                "joints": [{"name": "g", "state": "/e", "names": ["j"]}]}
        b.set_tree(arbol(tree))
        b.lookup("b", "a", 0)
        paso, errores, hechas, fin = 1_000_000, [], [0], threading.Event()
        b.add("/e", 0, 0, 1, estado([0.0]))
        ahora = [0]

        def consultar(semilla):
            rng = random.Random(semilla)
            while not fin.is_set():
                at = max(0, ahora[0] - rng.randrange(9 * SEC))
                r = b.lookup("b", "a", at)
                if r.reason == "TOO_OLD" and at < ahora[0] - 9 * SEC:
                    continue                                 # a este hilo no le tocó correr en más de 1 s de datos
                if not r or abs(r.transform.translation.x - at / SEC) > 1e-6:
                    errores.append((at, ahora[0], r))
                    return
                hechas[0] += 1
                if rng.random() < 0.01 and not b.lookup("b", "a", LATEST):
                    errores.append("LATEST")

        hilos = [threading.Thread(target=consultar, args=(i,)) for i in range(3)]
        viejo = sys.getswitchinterval()
        sys.setswitchinterval(1e-5)
        try:
            for h in hilos:
                h.start()
            for i in range(1, 40_000):
                b.add("/e", i * paso, 0, 1, estado([i * paso / SEC]))
                ahora[0] = i * paso
                if i % 5000 == 0:                            # y a media corrida llega el árbol otra vez
                    b.set_tree(arbol(tree))
        finally:
            fin.set()
            sys.setswitchinterval(viejo)
            for h in hilos:
                h.join()
        self.assertEqual(errores, [])
        self.assertGreater(hechas[0], 200)

    def test_otra_articulacion_del_mismo_topic(self):
        """El mensaje trae todas: quien pregunta después por otra encuentra su historial."""
        d = json.loads(json.dumps(ROBOT))
        d["frames"].append({"name": "hombro", "parent": "base_link", "kind": 2, "joint": "hombro", "axis": [0, 0, 1]})
        b = fb.Buffer()
        b.set_tree(arbol(d))
        b.lookup("brazo", "base_link", 0)
        b.add("/brazo/estado", 5, 0, 1, estado([0.1, 0.2]))
        self.assertTrue(b.lookup("hombro", "base_link", 5))

    def test_pide_solo_lo_del_camino(self):
        pedidos = []
        b = fb.Buffer(on_topics=lambda: pedidos.append(sorted(b.topics())))
        b.set_tree(arbol(ROBOT))
        self.assertEqual(b.topics(), [])
        self.assertTrue(b.lookup("laser", "camara", 0))      # fijo: no hay nada que escuchar
        self.assertEqual(b.topics(), [])
        b.lookup("laser", "odom", 0)
        b.lookup("laser", "odom", 0)
        self.assertEqual(b.topics(), ["/odom"])
        b.lookup("brazo", "map", 0)
        self.assertEqual(sorted(b.topics()), ["/brazo/estado", "/localizacion", "/odom"])
        sin = json.loads(json.dumps(ROBOT))
        sin["frames"] = sin["frames"][:1]
        b.set_tree(arbol(sin))
        self.assertEqual(b.topics(), [])                     # ya nadie los necesita
        b.set_tree(arbol(ROBOT))
        self.assertEqual(len(b.topics()), 3)                 # y al volver el árbol, otra vez

    def test_arboles_mal_armados(self):
        """Lo que no revisa nadie antes no tumba una consulta."""
        nan = math.nan
        for cambio, frase in (({"translation": [nan, 0, 0]}, "la parte fija de 'laser' no sirve"),
                              ({"rotation": [0, 0, 0, 0]}, "la parte fija de 'laser' no sirve"),
                              ({"parent": "laser"}, "un ciclo"), ({"parent": "nadie"}, "que no está")):
            d = json.loads(json.dumps(ROBOT))
            d["frames"][3] |= cambio
            b = fb.Buffer()
            b.set_tree(arbol(d))
            r = b.lookup("laser", "odom", 0)
            self.assertEqual(r.reason, "NO_PATH")
            self.assertIn(frase, r.text)
        d = json.loads(json.dumps(ROBOT))
        d["frames"][5]["axis"] = [0, 0, 0]
        b.set_tree(arbol(d))
        self.assertIn("la parte fija de 'brazo'", b.lookup("brazo", "odom", 0).text)
        d["frames"][5] |= {"axis": [0, 0, 1], "joint": "nadie"}
        b.set_tree(arbol(d))
        self.assertEqual(b.lookup("brazo", "odom", 0).reason, "NO_DATA")


# --- En vivo ----------------------------------------------------------------------------------------------------

@dataclasses.dataclass
class LaserScan(wire.Message):
    """Lo que hace falta del LaserScan del bloque 5."""
    SCHEMA = "LaserScan{time timestamp;string frame_id;f32[] ranges}"
    timestamp: int = 0
    frame_id: str = ""
    ranges: list = dataclasses.field(default_factory=list)


@dataclasses.dataclass
class Chico(wire.Message):
    SCHEMA = "Chico{u32 n}"
    n: int = 0


class EnVivo(Comparar):
    def setUp(self):
        self.hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        parar = threading.Event()
        hilo = threading.Thread(target=self.hub.serve, args=(parar,), daemon=True)
        hilo.start()
        self.addCleanup(lambda: (parar.set(), hilo.join(3)))
        env = {k: v for k, v in os.environ.items() if k not in ("AGMEN_NODE", "AGMEN_CLOCK", "AGMEN_CLOCK_SOURCE")}
        entorno = mock.patch.dict(os.environ, env | {"AGMEN_HUB": f"127.0.0.1:{self.hub.sock.getsockname()[1]}"}, clear=True)
        entorno.start()
        self.addCleanup(entorno.stop)
        self.err = io.StringIO()
        err = contextlib.redirect_stderr(self.err)
        err.__enter__()
        self.addCleanup(lambda: err.__exit__(None, None, None))

    def abrir(self, x):
        self.addCleanup(x.close)
        return x

    def publicar_arbol(self, d=ROBOT):
        return self.abrir(frames_pub.FramesPublisher(arbol(d), say=lambda t: None).start())

    def nodo(self):
        n = self.abrir(agmen.Node("cerebro"))
        return n, Frames(n)

    def correr(self, node, mientras, segundos=20.0):
        """spin() en este hilo; `mientras()` en otro, y al terminar se detiene el nodo."""
        falla = []

        def hacer():
            try:
                mientras()
            except BaseException as e:  # noqa: BLE001
                falla.append(e)
            finally:
                with contextlib.suppress(RuntimeError):      # si spin_for ya salió con un error, el nodo se cerró
                    node.stop()

        h = threading.Thread(target=hacer, daemon=True)
        h.start()
        node.spin_for(segundos)
        h.join(5)
        if falla:
            raise falla[0]

    def reloj(self, modo="sim", **kw):
        clock.configure(modo, listen=False, **kw)
        self.addCleanup(lambda: clock.configure("real"))

    def escuchado(self) -> set:
        return {e.topic for e in list(self.hub.endpoints.values()) if e.kind == "sub"}


class TestEnVivo(EnVivo):
    def test_el_ejemplo_del_rfc(self):
        """§3.8, tal cual."""
        self.publicar_arbol()
        node = self.abrir(agmen.Node("cerebro"))
        puntos, vistos, t = [(1.0, 0.0, 0.0)], [], clock.now_ns()

        frames = Frames(node)                              # lee /frames; todavía no escucha ningún marco

        @frames.on(LaserScan, "/laser", target="odom")  # te lo entrega cuando ya se puede transformar
        def ver(s, r):
            puntos_en_odom = r.apply(puntos)               # r.transform es una Transform
            vistos.append((s.message.timestamp, puntos_en_odom, r))

        r = frames.lookup(source="laser", target="odom", at=t)   # contesta ya; nunca espera
        if not r:
            print(r.reason, r.text, file=self.err)         # por qué no (tabla de abajo)
        self.assertRegex(self.err.getvalue(), "NO_TREE todavía no llega /frames|NO_DATA acabo de empezar")

        odom, laser = self.abrir(agmen.Publisher(msgs.Odometry, "/odom")), self.abrir(agmen.Publisher(LaserScan, "/laser"))
        t1, t2 = t + 80_000_000, t + 160_000_000

        def datos():
            self.assertTrue(esperar(lambda: frames.topics() and odom.subscribers and laser.subscribers))
            laser.publish(LaserScan(timestamp=t1), t_data=t1)      # el láser llega antes que la odometría de su instante
            time.sleep(0.05)
            self.assertEqual(vistos, [])
            for k in range(3):
                odom.publish(msgs.Odometry(pose=pose([0.1 * k, 0, 0, 0, 0, 0, 1])), t_data=t + 80_000_000 * k)
            self.assertTrue(esperar(lambda: vistos))

        self.correr(node, datos)
        sello, p, r = vistos[0]
        self.assertEqual(sello, t1)
        for a, b in zip(p[0], (1.2, 0.0, 0.2)):
            self.assertAlmostEqual(a, b, delta=1e-9)
        self.assertEqual(type(r.transform), msgs.Transform)
        dos = frames.lookup(source="camara", source_time=t1, target="base_link", target_time=t2, fixed="odom")
        self.igual(dos, (-0.1, 0.0, 0.5), (0, 0, 0, 1), 0.0, False)
        self.assertEqual(self.escuchado(), {"/frames", "/odom", "/laser"})

    def test_solo_escucha_lo_que_se_consulta(self):
        self.publicar_arbol()
        _, frames = self.nodo()
        self.assertTrue(esperar(lambda: frames.lookup(source="laser", target="camara", at=LATEST)))
        time.sleep(0.2)
        self.assertEqual(self.escuchado(), {"/frames"})
        r = frames.lookup(source="laser", target="odom", at=LATEST)
        self.assertIn("acabo de empezar a escuchar /odom", r.text)
        self.assertTrue(esperar(lambda: self.escuchado() == {"/frames", "/odom"}))
        self.assertEqual([(t.topic, t.frames) for t in frames.topics()], [("/odom", ["base_link"])])

    def test_los_motivos_cambian_con_lo_que_pasa(self):
        _, frames = self.nodo()
        q = dict(source="base_link", target="odom", at=LATEST)
        self.assertIn("todavía no llega /frames", frames.lookup(**q).text)
        self.assertTrue(esperar(lambda: frames.lookup(**q).text.startswith("nadie publica /frames: arranca con agmen run")))
        self.publicar_arbol()
        self.assertTrue(esperar(lambda: "acabo de empezar" in frames.lookup(**q).text))
        self.assertTrue(esperar(lambda: "nadie publica /odom, de donde sale base_link" in frames.lookup(**q).text))
        odom = self.abrir(agmen.Publisher(msgs.Odometry, "/odom"))
        self.assertTrue(esperar(lambda: "hay quien publique /odom" in frames.lookup(**q).text))
        odom.publish(msgs.Odometry())
        self.assertTrue(esperar(lambda: frames.lookup(**q)))
        self.assertLess(frames.lookup(**q).age, 2.0)
        self.assertRegex(frames.lookup(**(q | {"at": clock.now_ns()})).text, "odom → base_link: pediste t = .* Usa @frames.on")
        self.assertTrue(esperar(lambda: "Dejó de llegar hace" in frames.lookup(**(q | {"at": clock.now_ns()})).text))

    def test_otro_tipo_y_otro_reloj(self):
        self.publicar_arbol()
        _, frames = self.nodo()
        q = dict(source="base_link", target="odom", at=LATEST)
        imu = self.abrir(agmen.Publisher(msgs.Imu, "/odom"))
        self.assertTrue(esperar(lambda: (imu.publish(msgs.Imu()), "trae Imu y ahí va Odometry, Pose o Transform"
                                         in frames.lookup(**q).text)[1]))
        imu.close()
        sock = wire.udp_socket()
        self.addCleanup(sock.close)
        pkt = paquete(msgs.Odometry(), "/odom", 5, clock=wire.CLOCK_SIM)
        puerto = frames._subs["/odom"].port
        self.assertTrue(esperar(lambda: (sock.sendto(pkt, ("127.0.0.1", puerto)),
                                         frames.lookup(**q).reason == "OTHER_CLOCK")[1]))
        self.assertIn("/odom llega con reloj de simulación y este nodo usa el real", frames.lookup(**q).text)
        self.assertEqual(frames.topics()[0].discarded.keys(), {"WRONG_TYPE", "OTHER_CLOCK"})

    def test_dos_nodos_mueven_el_mismo_marco(self):
        """Uno en x = 0 y otro en x = 100: antes contestaba 50, con age 0."""
        self.publicar_arbol()
        _, frames = self.nodo()
        q = dict(source="base_link", target="odom")
        uno, dos = (self.abrir(agmen.Publisher(msgs.Odometry, "/odom")) for _ in range(2))
        self.assertTrue(esperar(lambda: (frames.lookup(at=LATEST, **q), uno.subscribers and dos.subscribers)[1]))
        fin, xs = time.monotonic() + 0.6, set()
        while time.monotonic() < fin:
            uno.publish(msgs.Odometry())
            time.sleep(0.005)
            dos.publish(msgs.Odometry(pose=pose([100, 0, 0, 0, 0, 0, 1])))
            time.sleep(0.005)
            for at in (LATEST, clock.now_ns() - 15_000_000):
                r = frames.lookup(at=at, **q)
                if r:
                    xs.add(r.transform.translation.x)
        self.assertEqual(xs, {0.0})
        self.assertIn("dos nodos publican /odom, de donde sale base_link: uso el primero que llegó", self.err.getvalue())
        self.assertGreater(frames.topics()[0].discarded["OTHER_SOURCE"], 10)
        # Se calla el primero: pasa al otro después de 1 s, con el historial vacío
        def seguir():
            dos.publish(msgs.Odometry(pose=pose([100, 0, 0, 0, 0, 0, 1])))
            r = frames.lookup(at=LATEST, **q)
            return r.transform.translation.x == 100.0
        t0 = time.monotonic()
        self.assertTrue(esperar(seguir))
        self.assertGreater(time.monotonic() - t0, 0.9)
        self.assertIn("ahora lo publica otro: vacié el historial de base_link", self.err.getvalue())

    def test_un_arbol_que_mando_cualquiera(self):
        """"0.0.0.0:7999" abriría un puerto, y "*" escucharía todo: ese marco queda fuera, con lo que cuelga, y se dice."""
        _, frames = self.nodo()
        abiertos = []
        espia = mock.patch.object(fr, "RawSubscriber", side_effect=lambda t: abiertos.append(t) or pubsub.RawSubscriber(t))
        with espia, mock.patch("agmen.hub.SOURCE_GONE_S", 0.3):
            for i, malo in enumerate(("0.0.0.0:7999", "*", "127.0.0.1:0", "/con espacio", "sin_barra", "/frames")):
                d = json.loads(json.dumps(ROBOT))
                d["frames"][2]["topic"], d["version"] = malo, i + 2
                p = frames_pub.FramesPublisher(arbol(d), say=lambda t: None).start()
                self.assertTrue(esperar(lambda: self.err.getvalue().count("no uso el marco 'base_link'") == i + 1), malo)
                self.assertRegex(self.err.getvalue(), "Tampoco lo que cuelga de él: laser, camara, brazo")
                self.assertIn("acabo de empezar" if i == 0 else "/localizacion",
                              frames.lookup(source="odom", target="map", at=LATEST).text)       # lo demás sigue
                self.assertTrue(esperar(lambda: frames.lookup(source="base_link", target="odom", at=LATEST).reason == "UNKNOWN_FRAME"))
                p.close()
                time.sleep(0.4)
        self.assertEqual(set(abiertos), {"/localizacion", "/tf"})
        with mock.patch.object(frames._buffer, "set_tree", side_effect=AssertionError("no se aplica")):
            grande = msgs.FrameTree(frames=[msgs.Frame(name=f"m{i}") for i in range(2001)])
            self.assertFalse(fr._set_tree(frames._buffer, grande, frames._say_once))
        self.assertIn("no uso el /frames que llegó: trae 2001 marcos y el máximo es 2000", self.err.getvalue())

    def test_no_se_escucha_una_direccion(self):
        """Aunque el árbol no se hubiera revisado."""
        for malo in ("0.0.0.0:7999", "*", "127.0.0.1:0", "/con espacio"):
            d = json.loads(json.dumps(ROBOT))
            d["frames"][2]["topic"] = malo
            _, frames = self.nodo()
            q = dict(source="base_link", target="odom", at=LATEST)
            with mock.patch.object(fr, "RawSubscriber", side_effect=AssertionError("no se escucha")):
                frames._buffer.set_tree(arbol(d))
                self.assertTrue(esperar(lambda: "no puedo escuchar" in frames.lookup(**q).text))
            frames.close()

    def test_un_arbol_nuevo_a_media_corrida(self):
        p = self.publicar_arbol()
        _, frames = self.nodo()
        odom = self.abrir(agmen.Publisher(msgs.Odometry, "/odom"))
        q = dict(source="laser", target="odom")
        self.assertTrue(esperar(lambda: (frames.lookup(at=LATEST, **q), odom.subscribers)[1]))
        t = clock.now_ns()
        for k in range(3):
            odom.publish(msgs.Odometry(pose=pose([k, 0, 0, 0, 0, 0, 1])), t_data=t + k * 10_000_000)
        self.assertTrue(esperar(lambda: frames.lookup(at=t + 20_000_000, **q)))
        d = json.loads(json.dumps(ROBOT))
        d["frames"][3]["translation"] = [5.0, 0.0, 0.0]
        d["version"] = 2
        p.tree = arbol(d)
        self.assertTrue(esperar(lambda: frames.lookup(at=t, **q).transform.translation.x == 5.0))
        self.igual(frames.lookup(at=t + 5_000_000, **q), (5.5, 0, 0), (0, 0, 0, 1), 0.0, False)   # el historial sigue

    def test_argumentos(self):
        node, frames = self.nodo()
        for args, frase in (({}, "necesita at="), ({"at": 1.5}, "ns enteros"), ({"at": True}, "ns enteros"),
                            ({"at": 1, "fixed": "odom"}, "los tres"), ({"source_time": 1, "fixed": "odom"}, "los tres"),
                            ({"source_time": 1, "target_time": 2}, "los tres"),
                            ({"source_time": 1.0, "target_time": 2, "fixed": "odom"}, "source_time")):
            with self.assertRaisesRegex(TypeError, frase):
                frames.lookup(source="a", target="b", **args)
        with self.assertRaisesRegex(TypeError, "source es el nombre"):
            frames.lookup(source=3, target="b", at=LATEST)
        with self.assertRaises(TypeError):
            frames.lookup("a", "b", at=LATEST)               # sin orden que recordar
        for kw, error in (({"max_wait": -1}, ValueError), ({"max_wait": math.nan}, ValueError), ({"queue": 0}, ValueError),
                          ({"target": ""}, TypeError)):
            with self.assertRaises(error):
                frames.on(LaserScan, "/laser", lambda s, r: None, **({"target": "odom"} | kw))
        with self.assertRaisesRegex(TypeError, "from_recording"):
            Frames("robot.mcap")
        node.close()                                         # el nodo cierra sus Frames
        with self.assertRaisesRegex(RuntimeError, "ya se cerraron"):
            frames.lookup(source="a", target="b", at=LATEST)
        with self.assertRaisesRegex(RuntimeError, "ya se cerraron"):
            frames.on(LaserScan, "/laser", target="odom")
        frames.close()

    def test_cierre_limpio(self):
        antes = threading.active_count()
        self.publicar_arbol()
        for _ in range(5):
            node, frames = self.nodo()
            frames.on(LaserScan, "/laser", lambda s, r: None, target="odom")
            self.assertTrue(esperar(lambda: "/odom" in self.escuchado()))
            t0 = time.monotonic()
            node.close()
            self.assertLess(time.monotonic() - t0, 1.0)
            self.assertFalse(frames._thread.is_alive())
            self.assertTrue(esperar(lambda: "/odom" not in self.escuchado()))       # se dio de baja
        self.assertTrue(esperar(lambda: threading.active_count() <= antes + 3))

    def test_salir_sin_cerrar(self):
        code = ("import agmen; from agmen.frames import Frames, LATEST\n"
                "f = Frames(agmen.Node('n')); print(f.lookup(source='a', target='b', at=LATEST).reason)")
        out = subprocess.run([sys.executable, "-c", code], cwd=HERE, capture_output=True, text=True, timeout=30)
        self.assertEqual((out.returncode, out.stdout.strip(), out.stderr), (0, "NO_TREE", ""))

    @unittest.skipUnless(hasattr(os, "fork"), "solo donde hay fork")
    def test_fork(self):
        code = ("import os, sys, agmen; from agmen.frames import Frames, LATEST\n"
                "f = Frames(agmen.Node('n'))\n"
                "if os.fork() == 0:\n"
                "    try: f.lookup(source='a', target='b', at=LATEST)\n"
                "    except RuntimeError as e: print(e, flush=True)\n"
                "    os._exit(0)\n"
                "os.wait(); print(f.lookup(source='a', target='b', at=LATEST).reason)")
        out = subprocess.run([sys.executable, "-W", "ignore", "-c", code], cwd=HERE, capture_output=True, text=True, timeout=30)
        self.assertRegex(out.stdout, r"este Frames es del proceso padre.*\nNO_TREE", out.stderr)


# Un simulador que publica /clock y /odom con x = x0 + t, a 100 Hz
SIMULADOR = """
import sys, time, agmen
from agmen import clock, msgs
x0, dura = float(sys.argv[1]), float(sys.argv[2])
clock.configure('sim', stepped=True, listen=False)
reloj, odom = agmen.Publisher(clock.Clock, '/clock'), agmen.Publisher(msgs.Odometry, '/odom')
fin = time.monotonic() + 10
while not (reloj.subscribers and odom.subscribers) and time.monotonic() < fin:
    time.sleep(0.01)
inicio = time.monotonic()
while (s := time.monotonic() - inicio) < dura:
    t = int(s * 1e9) + 1
    clock.update(clock.Clock(t=t))
    reloj.publish(clock.Clock(t=t), t_data=t)
    pose = msgs.Pose(msgs.Vector3(x0 + s, 0.0, 0.0), msgs.Quaternion(0.0, 0.0, 0.0, 1.0))
    odom.publish(msgs.Odometry(pose=pose), t_data=t)
    time.sleep(0.01)
"""
# Un nodo que sigue vivo mientras el simulador se reinicia. Imprime [hora de Agmen, ¿ya llegó algo de la corrida 2?, x en t = 1 s,
# x en LATEST] (None: no se pudo contestar)
NODO = """
import json, os, subprocess, sys, time, agmen
from agmen import clock, frames_pub, msgs
from agmen.frames import Frames, LATEST
simulador = sys.argv[1]
def corre(*args):
    env = {k: v for k, v in os.environ.items() if not k.startswith('AGMEN_CLOCK')}
    return subprocess.Popen([sys.executable, '-c', simulador, *args], env=env)
V, Q, K = msgs.Vector3, msgs.Quaternion, msgs.FrameKind
arbol = msgs.FrameTree('r', 'p', 1, [msgs.Frame('odom'), msgs.Frame('base', 'odom', K.TOPIC, topic='/odom')], [], [])
publica = frames_pub.FramesPublisher(arbol, say=lambda t: None).start()
node = agmen.Node('n')
f = Frames(node)
def x(at):
    r = f.lookup(source='base', target='odom', at=at)
    return r.transform.translation.x if r else None
while not f.topics():                 # hasta que llegue el árbol
    x(LATEST)
    time.sleep(0.01)
corre('0', '3').wait()
time.sleep(0.05)
antes, vistos = f.topics()[0].received, [[clock.now_ns() / 1e9, False, x(10**9), x(LATEST)]]
p = corre('1000', '4')
while p.poll() is None:
    ya = f.topics()[0].received > antes
    time.sleep(0.01)
    vistos.append([clock.now_ns() / 1e9, ya, x(10**9), x(LATEST)])
print(json.dumps(vistos))
f.close(); node.close(); publica.close()
"""


class TestRelojDeOtraComputadora(EnVivo):
    """RFC 0013 §3.9: la odometría sale de otra computadora (127.0.0.2), y esta es 127.0.0.3 (AGMEN_NET_IP)."""

    def setUp(self):
        entorno = mock.patch.dict(os.environ, {"AGMEN_NET_IP": "127.0.0.3"})
        entorno.start()
        self.addCleanup(entorno.stop)
        super().setUp()
        pregunta = mock.patch.object(relojes, "RELOJ_PREGUNTA_S", 0.1)
        pregunta.start()
        self.addCleanup(pregunta.stop)
        self.puente = self.abrir(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.robot = self.abrir(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.robot.bind(("127.0.0.2", 0))

    def red(self, **campos):
        self.puente.sendto(hp.encode("red", peers="robot@127.0.0.2", modo="real", **campos), self.hub.sock.getsockname())

    def mover(self, adelanto=0):
        """Una odometría del robot, con su hora."""
        t = clock.now_ns() + adelanto
        for e in list(self.hub.endpoints.values()):
            if e.kind == "sub" and e.topic == "/odom":
                self.robot.sendto(paquete(msgs.Odometry(pose=pose([1.0, 0, 0, 0, 0, 0, 1])), "/odom", t), e.addr)

    def test_la_diferencia_que_midio_agmen_run(self):
        self.publicar_arbol()
        _, frames = self.nodo()

        def pide(que, source="laser", target="odom", **campos):
            def listo():
                self.red(**campos)
                self.mover()
                r = frames.lookup(source=source, target=target, at=LATEST)
                return r and que(r.clock_warning)
            return esperar(listo, 10)

        self.assertTrue(pide(lambda x: x == ""), self.err.getvalue())
        self.assertTrue(pide(lambda x: "robot, y su reloj va 30.0 ms adelantado" in x, relojes="robot:30000000:600000:0"),
                        self.err.getvalue())
        self.assertTrue(pide(lambda x: x == "", "laser", "base_link"))             # ese camino no usa nada del robot
        self.assertTrue(pide(lambda x: "va 31.0 ms adelantado" in x, relojes="robot:31000000:600000:0"))
        self.assertEqual(self.err.getvalue().count("⚠ /odom viene de robot"), 1, self.err.getvalue())
        self.assertTrue(pide(lambda x: x == "", relojes="robot:2000000:600000:0"))

    def test_sin_medida(self):
        self.publicar_arbol()
        _, frames = self.nodo()

        def listo():
            self.red(relojes="robot:-:anterior:-")
            self.mover(2 * SEC)
            r = frames.lookup(source="laser", target="odom", at=LATEST)
            return r and "Viene de robot: su reloj va adelantado" in r.clock_warning
        self.assertTrue(esperar(listo, 10), self.err.getvalue())
        self.assertRegex(self.err.getvalue(), r"⚠ /odom llega (2\.00|1\.9\d) s antes de la hora que trae")

    def test_en_simulacion_no_se_le_pregunta(self):
        self.reloj("sim")
        clock.update(Clock(t=50 * SEC))
        self.publicar_arbol()
        _, frames = self.nodo()

        def listo():
            self.red(relojes="robot:30000000:600000:0")
            t = clock.now_ns() + 2 * SEC
            for e in list(self.hub.endpoints.values()):
                if e.kind == "sub" and e.topic == "/odom":
                    self.robot.sendto(paquete(msgs.Odometry(pose=pose([1.0, 0, 0, 0, 0, 0, 1])), "/odom", t, wire.CLOCK_SIM), e.addr)
            self.r = frames.lookup(source="laser", target="odom", at=LATEST)
            return self.r
        self.assertTrue(esperar(listo, 10), self.err.getvalue())
        time.sleep(0.3)
        self.assertEqual((frames.lookup(source="laser", target="odom", at=LATEST).clock_warning, frames._hub), ("", None))

    def test_muchas_computadoras(self):
        """La lista llega en varias partes, y se recuerdan 256."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as otro:
            otro.bind(("127.0.0.1", 0))
            otro.settimeout(5)
            hub = relojes.DelHub(otro.getsockname())
            self.addCleanup(hub.cerrar)
            hub.preguntar()
            de = otro.recvfrom(100)[1]
            for i in range(300):
                otro.sendto(hp.encode("maq", name=f"m{i}", ip=f"10.0.{i // 256}.{i % 256}", reloj=i, err=3, edad="0.1"), de)
                hub.leer(1.0)
            self.assertTrue(esperar(lambda: hub.leer(1.0) or len(hub.relojes(1.0)) == 256))
            self.assertEqual(hub.relojes(1.0)["10.0.0.255"], Reloj("m255", 255, 3, 900_000_000))

    def test_un_hub_que_ya_no_esta(self):
        """Preguntarle no detiene a nadie, y lo que dijo caduca."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as otro:
            otro.bind(("127.0.0.1", 0))
            hub = relojes.DelHub(otro.getsockname())
            hub.preguntar()
            otro.settimeout(5)
            de = otro.recvfrom(100)
            self.assertEqual(de[0], hp.encode("query"))
            lineas = [hp.line("parte", i=1, de=1, n=1), hp.line("maq", name="robot", ip="10.0.0.2", reloj=5, err=3, edad="4.0"),
                      hp.line("maq", name="otra", ip="10.0.0.3", sin="vieja", edad="12.3"), hp.line("maq", name="lejos", sin="vieja"),
                      "agmen-hub/1 maq name=%ZZ ip=10.0.0.4", hp.line("maq", name="mala", ip="10.0.0.5", reloj="x", err=3)]
            otro.sendto("\n".join(lineas).encode(), de[1])
            self.assertTrue(esperar(lambda: hub.leer(100.0) or hub.relojes(100.0)))
        self.assertEqual(len(hub.relojes(100.0)), 3)
        hub.preguntar()                                      # nadie en ese puerto: el sistema lo dice en la siguiente lectura
        time.sleep(0.05)
        hub.leer(106.0)
        self.assertEqual(hub.relojes(110.0), {"10.0.0.2": Reloj("robot", 5, 3, 96 * SEC), "10.0.0.3": Reloj("otra"),
                                              "10.0.0.5": Reloj("mala")})
        self.assertEqual(hub.relojes(110.1), {})
        hub.cerrar()

    def test_cuando_deja_de_valer(self):
        """Lo que caduca es que agmen run ya no mida, no la edad de la medición que eligió."""
        antes = Reloj("robot", 5, 3, 91 * SEC), 100.0

        def dice(antes=antes, **campos):
            return relojes.DelHub._reloj("go2", relojes.leer_maq({k: str(v) for k, v in campos.items()}), antes, 104.0)
        self.assertEqual(dice(reloj=7, err=3, edad="9.9"), Reloj("go2", 7, 3, 94_100_000_000))
        self.assertEqual(dice(reloj=7, err=3), Reloj("go2", 7, 3))                 # no dijo cuándo: no se inventa
        self.assertEqual(dice(sin="vieja", edad="13.0"), Reloj("go2", 5, 3, 91 * SEC))
        for campos in ({"edad": "13.1"}, {}, {"edad": "11.0", "antes": None}):
            self.assertEqual(dice(sin="vieja", **campos), Reloj("go2"), campos)
        self.assertEqual(dice(sin="sin_conexion", edad="4.0"), Reloj("go2"))

    def test_dentro_de_on(self):
        """Los tiempos de verdad: se pregunta cada 4 s. El robot pone mal el t_data, y eso se afirma en cuanto se midió."""
        self.enterContext(mock.patch.object(relojes, "RELOJ_PREGUNTA_S", 4.0))
        self.publicar_arbol()
        node, frames = self.nodo()
        vistos, laser = [], self.abrir(agmen.Publisher(LaserScan, "/laser"))
        frames.on(LaserScan, "/laser", lambda s, r: vistos.append(r.clock_warning), target="odom")

        def datos():
            fin = time.monotonic() + 12
            while time.monotonic() < fin and not (vistos and "sí coincide" in vistos[-1]):
                self.red(relojes="robot:0:600000:1000")
                self.mover(50_000_000)
                t = clock.now_ns()
                laser.publish(LaserScan(timestamp=t), t_data=t)
                time.sleep(0.02)
        self.correr(node, datos)
        causas = [("sí coincide" in x, "Viene de " in x) for x in vistos if x]
        self.assertGreater(causas.count((False, True)), 20, self.err.getvalue())
        self.assertEqual((causas[-1], len(set(causas))), ((True, False), 2), self.err.getvalue())
        self.assertEqual(self.err.getvalue().count("⚠ /odom llega"), 1, self.err.getvalue())    # el otro toca a los 30 s


class TestLosTiemposDeVerdad(Comparar):
    """Medidor, hub, DelHub y Buffer de verdad, con el reloj de la prueba: un ping y un `red` cada 2 s, una pregunta al hub cada 4,
    la red de 0.6 a 6 ms, y las muestras a 10 Hz. Así la medida elegida llega con cualquier edad, de 0 a 10 s."""

    def corre(self, reloj_de, nodo_de=lambda s: 0, dura=300, semilla=1, mide=lambda s: True, tarda=(0.3, 3)):
        """`reloj_de(s)`, `nodo_de(s)`: a los `s` segundos, cuánto va adelantado el reloj del robot, y cuánto le suma su nodo (ms).
        `tarda`: lo que tarda un mensaje, entre estos dos (ms).
        → ([(s, clock_warning)], lo que salió en la consola)"""
        ahora, azar = 1000.0, random.Random(semilla)
        reloj = mock.Mock(wraps=time, monotonic=lambda: ahora)
        self.enterContext(mock.patch.object(hubmod, "time", reloj))
        hora = [0]
        medidor = relojes.Medidor(hora=lambda: hora[0], mono=lambda: ahora, res=0)
        hub = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
        self.addCleanup(hub.sock.close)
        aqui = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(aqui.close)
        aqui.bind(("127.0.0.1", 0))
        aqui.settimeout(5)
        pregunta = relojes.DelHub(aqui.getsockname())
        self.addCleanup(pregunta.cerrar)
        dicho, vistos = [], []
        b = fb.Buffer(say=lambda clave, texto: dicho.append(texto))
        b.set_tree(arbol(ROBOT))
        b.lookup("laser", "odom", 0)
        fase = azar.randrange(20)
        for paso in range(dura * 10):
            s = paso / 10
            ahora, pared = 1000.0 + s, 1_790_000_000 * SEC + paso * SEC // 10
            if paso % 20 == 0 and mide(s):
                ida, vuelta = (round(azar.uniform(tarda[0] * 1e6, tarda[1] * 1e6)) for _ in range(2))
                hora[0] = pared
                medidor.ping(None, float(paso))
                hora[0] = pared + ida + vuelta
                rx = pared + ida + reloj_de(s) * 1_000_000
                medidor.pong(None, {"t": float(paso), "reloj": {"rx": rx, "tx": rx}})
            if paso % 20 == fase:
                red = hp.encode("red", peers="robot@10.0.0.2", modo="real", relojes=relojes.formato_red([("robot", medidor.estado())]))
                hub.handle(red, ("127.0.0.1", 9), ahora)
            if paso % round(relojes.RELOJ_PREGUNTA_S * 10) == 0:
                pregunta.preguntar()
                aqui.sendto(hub.state_text().encode(), aqui.recvfrom(100)[1])
                self.assertTrue(select.select([pregunta], [], [], 5)[0])
            pregunta.leer(ahora)
            real = round(ahora * SEC)
            t = pared + (reloj_de(s) + nodo_de(s)) * 1_000_000
            b.add("/odom", t, wire.CLOCK_REAL, 1, pose([1.0, 0, 0, 0, 0, 0, 1]), real, real, "10.0.0.2", pared)
            b.set_clocks(pregunta.relojes(ahora), real)
            vistos.append((s, b.lookup("laser", "odom", LATEST).clock_warning))
        return vistos, dicho

    def test_no_aparece_y_desaparece(self):
        for ms in (-30, 30, -11):
            for semilla in range(4):
                with self.subTest(ms=ms, semilla=semilla):
                    vistos, dicho = self.corre(lambda s, ms=ms: ms, semilla=semilla)
                    self.assertEqual([s for s, aviso in vistos if s > 8 and not aviso], [])
                    self.assertEqual({x for _, x in vistos if "sí coincide" in x}, set())
                    self.assertLessEqual(len(dicho), 1 if ms < 0 else 2, dicho)
                    self.assertIn("y su reloj va", dicho[-1])

    def test_el_reloj_salta(self):
        for ms in (50, 15):
            for semilla in range(4):
                with self.subTest(ms=ms, semilla=semilla):
                    vistos, dicho = self.corre(lambda s, ms=ms: ms if 40 <= s < 80 else 0, dura=120, semilla=semilla)
                    self.assertEqual([x for _, x in vistos if "sí coincide" in x], [])
                    self.assertEqual([s for s, x in vistos if (41 <= s < 80) and not x], [])
                    self.assertEqual([s for s, x in vistos if (s < 40 or s > 80 + 20) and x], [])
                    self.assertIn("su reloj va adelantado, el de aquí va atrasado, o su nodo", dicho[0])
                    self.assertEqual((len(dicho), "y su reloj va" in dicho[1]), (2, True), dicho)

    def test_es_el_nodo(self):
        for semilla in range(4):
            with self.subTest(semilla=semilla):
                vistos, dicho = self.corre(lambda s: 0, lambda s: 50 if 40 <= s < 80 else 0, dura=120, semilla=semilla)
                self.assertEqual([s for s, x in vistos if 40 <= s < 80 and not x], [])
                cuando = [s for s, x in vistos if "su reloj sí coincide" in x]
                self.assertTrue(40.5 < cuando[0] < 57, cuando[0])      # 10 s de la ventana, 2 del `red` y 4 de la pregunta
                self.assertEqual([s for s, x in vistos if cuando[0] <= s < 80 and "su reloj sí coincide" not in x], [])
                self.assertEqual([("o su nodo" in x, "sí coincide" in x) for x in dicho], [(True, False), (False, True)])

    def test_la_red_lenta(self):
        """Un robot por WiFi: casi ninguna medida baja de ±10 ms. Ni se calla con el reloj mal, ni inventa con el reloj bien."""
        for red in ((2, 30), (5, 40)):
            for ms, avisos in ((-30, 1), (30, 2), (0, 0)):
                for semilla in range(4):
                    with self.subTest(red=red, ms=ms, semilla=semilla):
                        vistos, dicho = self.corre(lambda s, ms=ms: ms, semilla=semilla, tarda=red)
                        self.assertEqual([s for s, x in vistos if s > 20 and ("y su reloj va" in x) != (ms != 0)], [])
                        self.assertEqual({x for _, x in vistos if x and ms == 0}, set())
                        self.assertEqual(len(dicho), avisos, dicho)

    def test_avisos_con_medida(self):
        """El reloj en el puro límite, y un nodo que falla a ratos: a lo más un aviso cada 30 s."""
        for reloj, nodo in ((lambda s: -10, lambda s: 0), (lambda s: 0, lambda s: 50 if s % 25 < 5 else 0),
                            (lambda s: -30 if s % 60 < 30 else 40, lambda s: 0)):
            for semilla in range(3):
                _, dicho = self.corre(reloj, nodo, semilla=semilla)
                self.assertTrue(1 <= len(dicho) <= 10, (len(dicho), dicho))

    def test_ya_no_se_mide(self):
        """agmen run deja de medir a los 100 s: se dice hasta que se sabe, y no más."""
        vistos, _ = self.corre(lambda s: -30, dura=140, mide=lambda s: s <= 100)
        ultimo = max(s for s, x in vistos if x)
        self.assertTrue(110 <= ultimo <= 118, ultimo)


class TestHoraEnElFuturo(EnVivo):
    """Todo en una computadora, sin modo red: nadie mide nada."""

    def mover(self, topic, adelanto):
        self.publicar_arbol()
        _, frames = self.nodo()
        odom = self.abrir(agmen.Publisher(msgs.Odometry, topic))

        def listo():
            odom.publish(msgs.Odometry(pose=pose([1.0, 0, 0, 0, 0, 0, 1])), t_data=clock.now_ns() + adelanto)
            self.r = frames.lookup(source="laser", target="odom", at=LATEST)
            return self.r
        self.assertTrue(esperar(listo, 10), self.err.getvalue())
        for _ in range(20):
            listo()
            time.sleep(0.01)
        self.assertIsNone(frames._hub)                       # no hay nada que preguntarle
        return self.r.clock_warning

    def test_dos_segundos(self):
        self.assertIn("Lo publica un nodo de esta computadora", self.mover("/odom", 2 * SEC))
        self.assertEqual(self.err.getvalue().count("⚠ /odom llega"), 1, self.err.getvalue())

    def test_a_tiempo(self):
        self.assertEqual((self.mover("/odom", 0), self.err.getvalue().count("⚠")), ("", 0))

    def test_en_simulacion_no_se_compara(self):
        self.reloj("sim")
        clock.update(Clock(t=50 * SEC, speed=0.1))      # cámara lenta: los datos pueden ir por delante
        self.assertEqual((self.mover("/odom", 2 * SEC), self.err.getvalue().count("⚠")), ("", 0))


def girado(x, y, z, yaw):
    c, s_ = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s_, 0, x], [s_, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1.0]])


def en_tf(hijo, padre, m, t) -> msgs.FrameTransform:
    p = pose([*m[:3, 3], *_G.cuaternion(m[:3, :3])])
    return msgs.FrameTransform(t, padre, hijo, p.position, p.orientation)


class TestTf(EnVivo):
    """Los marcos que no están en /frames y llegan por /tf (RFC 0013 §5.5)."""

    def tf(self):
        return self.abrir(agmen.Publisher(msgs.FrameTransforms, "/tf"))

    @unittest.skipIf(np is None, "necesita NumPy")
    def test_el_detector_de_etiquetas(self):
        """Lo típico: una cámara montada en el robot, que avanza y gira, y un detector a 10 Hz que tarda 60 ms en encontrar una
        etiqueta que no se mueve. A la mitad se reinicia el detector. La etiqueta siempre sale donde está."""
        self.publicar_arbol()
        node, frames = self.nodo()
        odom, tf, laser = self.abrir(agmen.Publisher(msgs.Odometry, "/odom")), self.tf(), self.abrir(agmen.Publisher(LaserScan, "/laser"))
        etiqueta, camara, t0 = girado(3, 1, 0.8, 0.4), girado(0, 0, 0.5, 0), clock.now_ns()
        vistos, sueltas, mandados = [], [], []
        frames.on(LaserScan, "/laser", lambda s, r: vistos.append((s.message.timestamp, r)), target="tag")

        def robot(t):
            s_ = (t - t0) / 1e9
            return girado(0.8 * s_, 0.3 * s_, 0, 1.5 * s_)

        def datos():
            nonlocal tf
            cola, ahora = [], t0
            for k in range(300):                             # 6 s, a 50 Hz
                ahora = t0 + k * 20_000_000
                time.sleep(max(0, (ahora - clock.now_ns()) / 1e9))
                m = robot(ahora)
                odom.publish(msgs.Odometry(pose=pose([*m[:3, 3], *_G.cuaternion(m[:3, :3])])), t_data=ahora)
                if k % 5 == 0 and not 150 <= k < 170:        # de 3.0 a 3.4 s está apagado
                    cola.append((k + 3, en_tf("tag", "camara", np.linalg.inv(m @ camara) @ etiqueta, ahora)))
                if k == 170:
                    tf.close()
                    tf = self.tf()                           # otro proceso: otra fuente
                    self.assertTrue(esperar(lambda: tf.subscribers))
                while cola and cola[0][0] <= k:
                    x = cola.pop(0)[1]
                    tf.publish(msgs.FrameTransforms([x]), t_data=ahora)
                    laser.publish(LaserScan(timestamp=x.timestamp), t_data=ahora)
                    mandados.append(x.timestamp)
                sueltas.append((k, frames.lookup(source="tag", target="odom", at=LATEST)))
        self.correr(node, datos)

        def cerca(r, que):
            lejos = np.linalg.norm(r.apply((0.0, 0.0, 0.0)) - etiqueta[:3, 3])
            self.assertLess(lejos, 0.01, que)
        for k, r in sueltas:
            if r:
                cerca(r, k)
        contestan = [k for k, r in sueltas if r]
        for k, r in sueltas:
            if r.reason == "TOO_OLD":                        # al empezar: la primera etiqueta es de antes que el primer /odom que oí
                self.assertTrue(k < contestan[0] and "/odom" in r.text and "Al empezar es normal" in r.text, (k, r))
            elif not r:
                self.assertIn(r.reason, ("NO_TREE", "NO_DATA"), (k, r))
        self.assertLess(contestan[0], 50)
        self.assertEqual([k for k in range(contestan[0], 300) if k not in contestan and not 150 <= k < 260], [])
        self.assertIn(299, contestan)
        inversa = np.linalg.inv(etiqueta)
        for t, r in vistos:                                  # el láser, visto desde la etiqueta, en el instante de la detección
            debe = inversa @ robot(t) @ girado(0.1, 0, 0.2, 0)
            np.testing.assert_allclose(r.apply((0.0, 0.0, 0.0)), debe[:3, 3], atol=0.01)
        self.assertGreater(len(vistos), len(mandados) - 20)
        s_ = {x.topic: x for x in frames.topics()}["/tf"]
        self.assertEqual((s_.frames, s_.used + s_.discarded.get("OTHER_SOURCE", 0)), (["tag"], s_.received))
        self.assertEqual(self.err.getvalue().count("Desde ahora escucho también /tf"), 1, self.err.getvalue())

    def test_quien_no_lo_pide_no_lo_escucha(self):
        self.publicar_arbol()
        _, frames = self.nodo()
        self.assertTrue(esperar(lambda: frames.lookup(source="laser", target="map", at=LATEST).reason == "NO_DATA"))
        time.sleep(0.5)
        self.assertEqual((self.escuchado() - {"/frames", "/clock"}, {t.topic for t in frames.topics()}),
                         ({"/odom", "/localizacion"},) * 2)
        r = frames.lookup(source="lasr", target="map", at=LATEST)
        self.assertEqual((r.reason, "¿Quisiste decir 'laser'?" in r.text), ("NO_DATA", True), r.text)
        t0 = time.monotonic()
        self.assertTrue(esperar(lambda: "/tf" in self.escuchado()))
        self.assertTrue(esperar(lambda: frames.lookup(source="lasr", target="map", at=LATEST).reason == "UNKNOWN_FRAME"))
        self.assertTrue(1.0 < time.monotonic() - t0 < 3.5)

    def test_lo_que_no_sirve(self):
        """Un mensaje de más de 1 MiB se cuenta, se dice, y lo demás sigue."""
        self.publicar_arbol()
        _, frames = self.nodo()
        self.assertTrue(esperar(lambda: frames.lookup(source="tag", target="odom", at=LATEST).reason == "NO_DATA"))
        tf = self.tf()
        self.assertTrue(esperar(lambda: tf.subscribers))
        t = clock.now_ns()
        muchos = msgs.FrameTransforms([msgs.FrameTransform(t, "odom", f"m{i}", rotation=msgs.Quaternion(w=1.0)) for i in range(14_000)])
        self.assertGreater(len(muchos.encode_payload()), 1 << 20)
        tf.publish(muchos, t_data=t)
        self.assertTrue(esperar(lambda: "y el máximo es 1048576" in self.err.getvalue()), self.err.getvalue())
        tf.publish(msgs.FrameTransforms([msgs.FrameTransform(t, "odom", "tag", rotation=msgs.Quaternion(w=1.0))]), t_data=t)
        self.assertTrue(esperar(lambda: frames.lookup(source="tag", target="odom", at=t)))
        s_ = frames.topics()[-1]
        self.assertEqual((s_.topic, s_.frames, s_.used, s_.discarded), ("/tf", ["tag"], 1, {"BAD_SAMPLE": 1}))

    def test_no_se_puede_escuchar(self):
        self.publicar_arbol()
        _, frames = self.nodo()
        crudo = pubsub.RawSubscriber

        def falla(topic):
            if topic == "/tf":
                raise OSError("el puerto está ocupado")
            return crudo(topic)
        with mock.patch.object(fr, "RawSubscriber", falla):
            self.assertTrue(esperar(lambda: "el puerto está ocupado" in frames.lookup(source="tag", target="odom", at=LATEST).text))
        self.assertIn("no puedo escuchar /tf, por donde podría llegar", frames.lookup(source="tag", target="odom", at=LATEST).text)
        self.assertIn("⚠ no puedo escuchar /tf: el puerto está ocupado", self.err.getvalue())


class TestQuienRecibeLosAvisos(EnVivo):
    """sys.stderr puede ser del programa (una consola gráfica, un registro), y consultar los marcos con cada aviso, o hacer esperar
    a otro hilo que los consulta. Con un candado tomado se quedaría así para siempre."""

    def consola(self, consulta) -> Consola:
        c = Consola(consulta)
        err = contextlib.redirect_stderr(c)
        err.__enter__()
        self.addCleanup(lambda: err.__exit__(None, None, None))
        return c

    def test_en_vivo(self):
        pub = self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        odom, laser, tf = (self.abrir(agmen.Publisher(c, t)) for c, t in ((msgs.Odometry, "/odom"), (LaserScan, "/laser"),
                                                                          (msgs.FrameTransforms, "/tf")))
        crudo = pubsub.RawSubscriber

        def ocupado(topic):
            if topic == "/localizacion":
                raise OSError("el puerto está ocupado")
            return crudo(topic)
        sin_uno = mock.patch.object(fr, "RawSubscriber", ocupado)
        sin_uno.start()
        self.addCleanup(sin_uno.stop)
        node, frames = self.nodo()

        def consulta():
            for a, b in (("tag", "odom"), ("nadie", "map"), ("laser", "odom")):
                frames.lookup(source=a, target=b, at=LATEST)
            frames.lookup(source="tag", source_time=1, target="laser", target_time=2, fixed="odom")
            frames.topics(), frames.subscriptions()
        consola, llegaron = self.consola(consulta), []
        frames.on(LaserScan, "/laser", lambda s, r: llegaron.append(r), target="odom", max_wait=0.05)

        def dicen(que, mientras=lambda: None):
            def ya():
                mientras()
                return any(que in x for x in consola.dicho) or consola.atorados
            self.assertTrue(esperar(ya, 15), f"{que}: {consola.dicho}")
            self.assertEqual(consola.atorados, [])

        def mover(q=1.0, **kw):
            t = clock.now_ns()
            odom.publish(msgs.Odometry(pose=msgs.Pose(orientation=msgs.Quaternion(w=q))), t_data=t)
            tf.publish(msgs.FrameTransforms([msgs.FrameTransform(t, "odom", "tag", rotation=msgs.Quaternion(w=q))]), t_data=t)
            laser.publish(LaserScan(timestamp=t, **kw), t_data=t)

        def pasos():
            malo = arbol(ROBOT)
            malo.frames[1].parent = "no está"
            dicen("no uso el marco 'odom'", lambda: pub.publish(malo))
            dicen("no puedo escuchar /localizacion, de donde sale odom: el puerto está ocupado",
                  lambda: (pub.publish(arbol(ROBOT)), frames.lookup(source="laser", target="map", at=LATEST)))
            dicen("Desde ahora escucho también /tf")
            self.assertTrue(esperar(lambda: mover() or frames.lookup(source="tag", target="odom", at=LATEST)))
            dicen("tag en /tf trae una pose que no sirve", lambda: mover(q=0.0))
            dicen("/odom trae una pose que no sirve")
            dicen("dice frame_id = 'otro'", lambda: mover(frame_id="otro"))
            dicen("UNKNOWN_FRAME", lambda: mover(frame_id="otro"))
            dicen("su timestamp y su t_data difieren", lambda: laser.publish(LaserScan(timestamp=1), t_data=clock.now_ns()))
            dicen("TOO_OLD")
            with mock.patch.object(fr.Frames, "_serve", side_effect=[ValueError("se rompió"), *[None] * 10**4]):
                dicen("se rompió. Lo sigo intentando")
            n = len(llegaron)
            self.assertTrue(esperar(lambda: mover() or len(llegaron) > n + 3), "los marcos ya no llegan")
        self.correr(node, pasos, 60)

    def test_una_consola_que_falla(self):
        """El robot no se queda sin marcos porque su consola falle, y el aviso sale por la del sistema."""
        self.publicar_arbol()
        _, frames = self.nodo()
        self.assertTrue(esperar(lambda: frames.lookup(source="laser", target="map", at=LATEST).reason == "NO_DATA"))
        rota, sistema = mock.Mock(), io.StringIO()
        rota.write.side_effect = RuntimeError("la ventana ya se cerró")
        tf = self.abrir(agmen.Publisher(msgs.FrameTransforms, "/tf"))
        with contextlib.redirect_stderr(rota), mock.patch.object(sys, "__stderr__", sistema):
            self.assertEqual(frames.lookup(source="tag", target="odom", at=LATEST).reason, "NO_DATA")
            self.assertTrue(esperar(lambda: tf.subscribers))
            for q in (0.0, 1.0):
                t = clock.now_ns()
                tf.publish(msgs.FrameTransforms([msgs.FrameTransform(t, "odom", "tag", rotation=msgs.Quaternion(w=q))]), t_data=t)
            self.assertTrue(esperar(lambda: frames.lookup(source="tag", target="odom", at=LATEST)))
        dicho = sistema.getvalue().splitlines()
        self.assertEqual(len(dicho), 2, dicho)
        self.assertIn("Desde ahora escucho también /tf", dicho[0])
        self.assertIn("tag en /tf trae una pose que no sirve", dicho[1])
        self.assertTrue(all(x.endswith("(sys.stderr falló: RuntimeError('la ventana ya se cerró'))") for x in dicho), dicho)

        def falla(clave, _):                                         # y si falla el say de un Buffer, los demás avisos siguen
            pasaron.append(clave)
            if clave == 0:
                raise ValueError
        pasaron, avisos = [], fb.Notices(falla)
        for i in range(3):
            avisos.add(i, "")
        with self.assertRaises(ValueError):
            avisos.send()
        avisos.send()
        self.assertEqual(pasaron, [0, 1, 2])

    def en_cola(self, write):
        """Un nodo que acaba de recibir en /tf tres poses que no sirven, con una consola que hace `write` con cada aviso."""
        self.publicar_arbol()
        node, frames = self.nodo()
        self.assertTrue(esperar(lambda: frames.lookup(source="tag", target="odom", at=LATEST).reason == "NO_DATA"))
        tf = self.abrir(agmen.Publisher(msgs.FrameTransforms, "/tf"))
        self.assertTrue(esperar(lambda: tf.subscribers))
        dichos, faltaban, empezo = [], [], threading.Event()

        def escribe(texto):
            if "no sirve" in texto:
                dichos.append(texto)
                faltaban.append(len(frames._buffer.notices._due))
                empezo.set()
                write(frames)
            return len(texto)
        err = contextlib.redirect_stderr(mock.Mock(write=escribe))
        err.__enter__()
        self.addCleanup(lambda: err.__exit__(None, None, None))
        t = clock.now_ns()
        tf.publish(msgs.FrameTransforms([msgs.FrameTransform(t, "odom", n, rotation=msgs.Quaternion(w=0.0)) for n in "abc"]), t_data=t)
        self.assertTrue(empezo.wait(5))
        self.assertEqual(faltaban, [2])
        return node, frames, dichos

    def test_cerrar_con_la_consola_tapada(self):
        """Un tubo lleno que nadie lee: close() no espera más de 3 s, y lo que faltaba decir se tira."""
        for cual in ("frames", "node"):
            with self.subTest(cual):
                destapa = threading.Event()
                self.addCleanup(destapa.set)
                node, frames, dichos = self.en_cola(lambda _: destapa.wait(60))
                cierra, t0 = threading.Thread(target=(frames if cual == "frames" else node).close, daemon=True), time.monotonic()
                cierra.start()
                cierra.join(20)
                self.assertFalse(cierra.is_alive(), "close() espera a la consola")
                self.assertLess(time.monotonic() - t0, 4.5)
                destapa.set()
                frames._thread.join(5)
                self.assertFalse(frames._thread.is_alive())
                self.assertEqual(len(dichos), 1, dichos)

    def test_cerrar_con_una_consola_lenta(self):
        """El aviso que ya se estaba diciendo termina; los demás no empiezan."""
        _, frames, dichos = self.en_cola(lambda _: time.sleep(0.4))
        frames.close()
        self.assertFalse(frames._thread.is_alive())
        self.assertEqual(len(dichos), 1, dichos)

    def test_cerrar_desde_el_aviso(self):
        _, frames, dichos = self.en_cola(lambda f: f.close())
        frames._thread.join(5)
        self.assertFalse(frames._thread.is_alive())
        self.assertEqual(len(dichos), 1, dichos)

    def test_ctrl_c_no_pierde_avisos(self):
        """Un Ctrl+C en cualquier paso de estas funciones: el aviso sale entonces, o en lo que sigue. (Python lo atiende al volver de
        una llamada, al entrar a una función y en cada vuelta de un ciclo.) Aquí ninguno sale dos veces, pero uno que caiga adentro de
        print(), ya escrito el renglón y sin anotarse, sí lo repite: es mejor que perderlo."""
        dichos, pasos, donde = [], 0, {}
        for f_ in (fb.Notices.send, fb.Notices.add, fb.Buffer._plan_named, Frames._say_once):
            ins = list(dis.get_instructions(f_))
            donde[f_.__code__] = {y.offset for x, y in zip(ins, ins[1:]) if x.opname.startswith(("CALL", "RESUME"))} | \
                {x.offset for x in ins if x.opname.startswith("JUMP_BACKWARD")}

        def usar(f, b):
            f.dicho, f.consola = [], mock.Mock()
            f.consola.write.side_effect = lambda s: f.dicho.append(s) if s else None
            with contextlib.redirect_stderr(f.consola):
                b.lookup("tag", "m0", LATEST, SEC, SEC, SEC)
                for q in (0.0, 1.0):
                    b.add("/tf", SEC, 0, 1, msgs.FrameTransforms([msgs.FrameTransform(SEC, "m0", "tag", rotation=msgs.Quaternion(w=q))]))

        def nuevo():
            f = Frames.__new__(Frames)
            f._setup("nodo")
            b = fb.Buffer(tf=True, say=f._say_once)
            b.set_tree(arbol({"frames": [{"name": "m0", "kind": 0}]}))
            return f, b

        def interrumpe(cual) -> bool:
            van = 0

            def traza(marco, evento, _):
                nonlocal van
                if marco.f_code.co_filename != fb.__file__ and marco.f_code not in donde:
                    return None
                nuevo_ = not marco.f_trace_opcodes
                marco.f_trace_opcodes = True                         # en cada evento: Python 3.13 lo olvida
                if nuevo_ and sys.version_info[:2] == (3, 12):       # no le hace caso hasta el siguiente settrace
                    sys.settrace(traza)
                if evento == "opcode" and marco.f_lasti in donde.get(marco.f_code, ()):
                    van += 1
                    if van == cual:
                        raise KeyboardInterrupt
                return traza
            f, b = nuevo()
            antes = sys.gettrace()
            sys.settrace(traza)
            try:
                usar(f, b)
                return False
            except KeyboardInterrupt:
                return True
            finally:
                sys.settrace(antes)
                self.assertFalse(b._lock.locked())
                antes_ = f.dicho
                usar(f, b)
                with contextlib.redirect_stderr(f.consola):
                    b.notices.send()                                 # el que sigue
                dichos.append(sorted(antes_ + f.dicho))

        while interrumpe(pasos + 1):
            pasos += 1
        self.assertGreater(pasos, 30)
        self.assertEqual(len(dichos[-1]), 2, dichos[-1])             # sin interrumpir
        for i, x in enumerate(dichos):
            self.assertEqual(x, dichos[-1], i)

    def test_los_nombres_parecidos(self):
        """Con 2000 marcos en /tf, buscar el parecido tarda unos 40 ms: sin el candado, y una vez mientras sean los mismos."""
        b = fb.Buffer(tf=True)
        b.set_tree(arbol({"frames": [{"name": "odom", "kind": 0}]}))

        def llegan(*nombres):
            b.add("/tf", SEC, 0, 1, msgs.FrameTransforms([msgs.FrameTransform(SEC, "odom", n, rotation=msgs.Quaternion(w=1.0)) for n in nombres]))
        b.lookup("tag", "odom", LATEST)
        b.feed("/tf").note = "silent"
        llegan(*(f"caja_{i}" for i in range(1999)))
        tomado, busca = [], fm.similar

        def buscar(*a):
            tomado.append(b._lock.locked())
            return busca(*a)
        with mock.patch.object(fm, "similar", buscar):
            for _ in range(20):
                self.assertNotIn("Quisiste", b.lookup("tag", "odom", LATEST).text)
            self.assertEqual(tomado, [False])
            llegan("tagg")                                           # aparece otro: se busca otra vez
            for _ in range(3):
                self.assertIn("¿Quisiste decir 'tagg'?", b.lookup("tag", "odom", LATEST).text)
            self.assertEqual(tomado, [False] * 2)


class TestReinicioDelSimulador(EnVivo):
    def test_el_nodo_sigue_vivo(self):
        """El simulador (otro proceso) vuelve a empezar, y la hora del nodo se detiene hasta que la alcanza. Desde lo primero que
        llega de la corrida nueva, nunca se contesta la vieja."""
        env = os.environ | {"AGMEN_CLOCK": "sim", "AGMEN_CLOCK_SOURCE": "simulador"}
        out = subprocess.run([sys.executable, "-c", NODO, SIMULADOR], cwd=HERE, env=env, capture_output=True, text=True, timeout=90)
        self.assertEqual(out.returncode, 0, out.stderr)
        vistos = json.loads(out.stdout)
        hora, _, x, ultimo = vistos[0]
        self.assertAlmostEqual(x, 1.0, delta=0.02)           # la corrida 1
        self.assertAlmostEqual(ultimo, hora, delta=0.05)
        nuevos = [v for v in vistos if v[1]]
        self.assertGreater(len(nuevos), 50)
        self.assertEqual([v for v in nuevos if (v[2] or 1000) < 1000 or (v[3] or 1000) < 1000], [])
        detenida = [v for v in nuevos if v[0] == hora and v[2] is not None]
        self.assertGreater(len(detenida), 10, out.stderr)    # y contesta la nueva sin esperar a que la hora vuelva a andar
        self.assertAlmostEqual(detenida[0][2], 1001.0, delta=0.02)
        self.assertRegex(out.stderr, "quien publicaba /odom calló .* y ahora lo publica otro")


class TestEsperar(EnVivo):
    """@frames.on"""

    def preparar(self, target="odom", **kw):
        self.publicar_arbol()
        node, frames = self.nodo()
        vistos = []
        frames.on(LaserScan, "/laser", lambda s, r: vistos.append((s.message.timestamp, time.monotonic(), r)), target=target,
                  **kw)
        self.odom, self.laser = (self.abrir(agmen.Publisher(t, n)) for t, n in ((msgs.Odometry, "/odom"),
                                                                                (LaserScan, "/laser")))
        return node, frames, vistos

    def listo(self, frames, cuantos=1):
        self.assertTrue(esperar(lambda: frames.topics() and self.odom.subscribers and self.laser.subscribers == cuantos))

    def mover(self, t, x=0.0):
        self.odom.publish(msgs.Odometry(pose=pose([x, 0, 0, 0, 0, 0, 1])), t_data=t)

    def escanear(self, t, **kw):
        self.laser.publish(LaserScan(timestamp=t, **kw), t_data=t)

    def test_en_orden_y_a_tiempo(self):
        """200 escaneos; la odometría de cada instante llega después. Todos, en orden y dentro de max_wait."""
        node, frames, vistos = self.preparar(max_wait=1.0, queue=50)
        mandados = {}

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            for k in range(200):
                at = t + k * 5_000_000
                mandados[at] = time.monotonic()
                self.escanear(at)
                if k % 4 == 3:
                    time.sleep(0.02)
                    self.mover(at, k)
            self.assertTrue(esperar(lambda: len(vistos) == 200))

        self.correr(node, datos)
        self.assertEqual([v[0] for v in vistos], sorted(mandados))
        self.assertLess(max(v[1] - mandados[v[0]] for v in vistos), 1.0)
        s = frames.subscriptions()[0]
        self.assertEqual((s.received, s.delivered, s.waiting, s.dropped), (200, 200, 0, {}))

    def test_max_wait(self):
        """Lo que no llega a tiempo se tira, se cuenta y se dice una vez; lo de después sí se entrega."""
        node, frames, vistos = self.preparar(max_wait=0.15)

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            t0 = time.monotonic()
            for k in range(1, 6):
                self.escanear(t + k * SEC)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].dropped == {"NOT_YET": 5}))
            tardo = time.monotonic() - t0
            self.assertTrue(0.14 < tardo < 1.0, tardo)
            self.mover(t + 1000)
            self.escanear(t + 500)
            self.assertTrue(esperar(lambda: vistos))

        self.correr(node, datos)
        self.assertEqual(len(vistos), 1)
        dicho = [x for x in self.err.getvalue().splitlines() if "@frames.on" in x]
        self.assertEqual(len(dicho), 1, dicho)
        self.assertRegex(dicho[0], r"\[cerebro\] ⚠ @frames.on\('/laser', target='odom'\) tiró un mensaje. NOT_YET: odom → "
                                   r"base_link: pediste .*Esperé 0.15 s \(max_wait\)\. Los que sigan")
        self.assertNotIn("Usa @frames.on", dicho[0])

    def test_esperar_siempre(self):
        """Un max_wait enorme es "siempre": ni se desborda ni gasta la CPU preguntando."""
        for enorme in (1e300, 2**63 / 1e9):
            with self.subTest(max_wait=enorme):
                node, frames, vistos = self.preparar(max_wait=enorme)
                t = clock.now_ns()

                def datos():
                    self.listo(frames)
                    self.mover(t)
                    self.escanear(t + 10_000_000)
                    self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 1))
                    self.assertEqual(frames._patience(), fr.IDLE_S)
                    self.mover(t + 20_000_000)
                    self.assertTrue(esperar(lambda: vistos))

                self.correr(node, datos)
                self.assertEqual(frames.subscriptions()[0].dropped, {})
                node.close()

    def test_se_llena(self):
        node, frames, vistos = self.preparar(max_wait=30.0)

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            for k in range(1, 21):
                self.escanear(t + k * 1_000_000)
                time.sleep(0.005)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].received == 20))
            self.assertEqual(frames.subscriptions()[0].waiting, 8)
            self.mover(t + SEC)
            self.assertTrue(esperar(lambda: len(vistos) == 8))
            self.assertEqual([v[0] for v in vistos], [t + k * 1_000_000 for k in range(13, 21)])   # los más nuevos

        self.correr(node, datos)
        self.assertEqual(frames.subscriptions()[0].dropped, {"QUEUE_FULL": 12})
        self.assertRegex(self.err.getvalue(), r"tiró un mensaje. QUEUE_FULL: se juntaron más de 8 mensajes esperando \(el más "
                                              r"viejo, por NOT_YET\): sube queue=\. Los que sigan")
        interno = [s.type for s in node.subscriptions() if s.where.startswith("127.")]
        self.assertEqual(interno, ["AgmenInterno"])

    def test_al_cerrar_los_que_esperaban_se_cuentan(self):
        node, frames, vistos = self.preparar(max_wait=30.0)

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            for k in range(1, 4):
                self.escanear(t + k * 1_000_000)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 3))

        self.correr(node, datos)
        node.close()
        cuentas = frames.subscriptions()[0]
        self.assertEqual((cuentas.received, cuentas.delivered, cuentas.waiting, cuentas.dropped), (3, 0, 0, {"NOT_YET": 3}))
        self.assertEqual(vistos, [])

    def test_un_topic_que_vuelve_a_empezar(self):
        """@frames.on espera a que los demás topics del camino manden algo nuevo, y entrega con lo nuevo."""
        self.publicar_arbol()
        node, frames = self.nodo()
        vistos = []
        frames.on(LaserScan, "/laser", lambda s, r: vistos.append(r.transform.translation.x), target="map", max_wait=5.0)
        self.odom, self.laser, loc = (self.abrir(agmen.Publisher(t, n)) for t, n in (
            (msgs.Odometry, "/odom"), (LaserScan, "/laser"), (msgs.Pose, "/localizacion")))

        def usados(topic, n):
            return esperar(lambda: {x.topic: x.used for x in frames.topics()}.get(topic) == n)

        def datos():
            self.assertTrue(esperar(lambda: self.odom.subscribers and self.laser.subscribers and loc.subscribers))
            t = clock.now_ns()
            loc.publish(pose([100, 0, 0, 0, 0, 0, 1]), t_data=t)
            self.mover(t)
            self.escanear(t)
            self.assertTrue(esperar(lambda: len(vistos) == 1))
            self.mover(t - 5 * SEC, 1.0)                     # /odom vuelve a empezar; /localizacion todavía no
            self.assertTrue(usados("/odom", 2))
            self.escanear(t - 5 * SEC)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 1))
            r = frames.lookup(source="laser", target="map", at=t - 5 * SEC)
            self.assertRegex(f"{r.reason}: {r.text}", "^NO_DATA: /odom volvió a empezar, y de /localizacion, ")
            loc.publish(pose([7, 0, 0, 0, 0, 0, 1]), t_data=t - 5 * SEC)
            self.assertTrue(usados("/localizacion", 2))      # también retrocedió: ahora falta algo nuevo de /odom
            self.assertEqual(len(vistos), 1)
            self.mover(t - 5 * SEC, 1.0)
            self.assertTrue(esperar(lambda: len(vistos) == 2))

        self.correr(node, datos)
        self.assertAlmostEqual(vistos[0] - vistos[1], 100 - 8, delta=1e-9)      # 7 + 1, nunca 100 + 1

    def test_un_hueco_no_se_espera(self):
        node, frames, vistos = self.preparar(max_wait=30.0)

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            self.mover(t + 5 * SEC)
            self.escanear(t + 2 * SEC)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].dropped == {"NO_DATA": 1}, 2))

        self.correr(node, datos)
        self.assertEqual(vistos, [])
        self.assertRegex(self.err.getvalue(), r"NO_DATA: entre t = .* no llegó nada que sirva de /odom \(5\.0 s\)")

    def test_lo_que_no_se_arregla_esperando(self):
        """Un marco que no existe no se guarda max_wait: se tira ya, con la sugerencia."""
        node, frames, vistos = self.preparar(target="odon", max_wait=30.0)

        def datos():
            self.assertTrue(esperar(lambda: self.laser.subscribers and frames._buffer.has_tree))
            self.escanear(clock.now_ns())
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].dropped == {"UNKNOWN_FRAME": 1}, 2))

        self.correr(node, datos)
        self.assertIn("'odon' no está en /frames. ¿Quisiste decir 'odom'?", self.err.getvalue())
        self.assertEqual(vistos, [])

    def test_sin_arbol_espera(self):
        """Lo que llega antes que /frames se guarda (§6, reto 6)."""
        node, frames = self.nodo()
        vistos = []
        frames.on(LaserScan, "/laser", lambda s, r: vistos.append(r), target="base_link", max_wait=10.0)
        laser = self.abrir(agmen.Publisher(LaserScan, "/laser"))

        def datos():
            self.assertTrue(esperar(lambda: laser.subscribers))
            laser.publish(LaserScan())
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 1))
            self.publicar_arbol()
            self.assertTrue(esperar(lambda: vistos))

        self.correr(node, datos)
        self.igual(vistos[0], (0.1, 0, 0.2), (0, 0, 0, 1), 0.0, False)

    def test_marco_y_tiempo_del_mensaje(self):
        node, frames, vistos = self.preparar()
        frames.on(Chico, "/sin_marco", lambda s, r: None, target="odom")
        chico = self.abrir(agmen.Publisher(Chico, "/sin_marco"))

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            self.mover(t)
            self.mover(t + 1000)
            self.laser.publish(LaserScan(timestamp=t, frame_id="camara"), t_data=t + SEC)   # manda timestamp; y su frame_id
            self.assertTrue(esperar(lambda: vistos))
            self.assertTrue(esperar(lambda: chico.subscribers))
            chico.publish(Chico())
            self.assertTrue(esperar(lambda: frames.subscriptions()[1].dropped == {"UNKNOWN_FRAME": 1}))

        self.correr(node, datos)
        self.assertEqual(vistos[0][2].transform.translation.z, 0.5)
        dicho = self.err.getvalue()
        self.assertIn("su timestamp y su t_data difieren 1000.0 ms", dicho)
        self.assertIn("el mensaje dice frame_id = 'camara' y robot.toml dice frame = 'laser'", dicho)
        self.assertEqual(frames.subscriptions()[0].warnings, {"TIMESTAMP": 1, "FRAME_ID": 1})
        self.assertIn("/frames no dice en qué marco están medidos los datos de /sin_marco", dicho)

    def test_en_el_grupo_del_usuario(self):
        """La función corre en el hilo del grupo que se pidió, de una en una con las demás de ese grupo."""
        self.publicar_arbol()
        node, frames = self.nodo()
        ia = node.group("ia")
        hilos, dentro, choques = {"on": set(), "every": set(), "main": set()}, [0], [0]

        def ocupar(quien):
            hilos[quien].add(threading.get_ident())
            choques[0] += dentro[0]
            dentro[0] += 1
            time.sleep(0.002)
            dentro[0] -= 1

        frames.on(LaserScan, "/laser", lambda s, r: ocupar("on"), target="odom", group=ia, max_wait=2.0, queue=100)
        frames.on(LaserScan, "/laser", lambda s, r: hilos["main"].add(threading.get_ident()), target="odom")
        node.every(0.003, lambda: ocupar("every"), group=ia)
        self.odom, self.laser = (self.abrir(agmen.Publisher(t, n)) for t, n in ((msgs.Odometry, "/odom"),
                                                                                (LaserScan, "/laser")))

        def datos():
            self.assertTrue(esperar(lambda: frames.topics() and self.odom.subscribers and self.laser.subscribers == 2))
            t = clock.now_ns()
            self.mover(t)
            for k in range(1, 41):
                self.escanear(t + k * SEC // 100)
                time.sleep(0.004)
                self.mover(t + k * SEC // 100)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].delivered == 40))

        self.correr(node, datos)
        self.assertEqual(choques, [0])
        self.assertEqual(hilos["on"], hilos["every"])
        self.assertEqual(len(hilos["on"]), 1)
        self.assertEqual(hilos["main"], {threading.get_ident()})
        self.assertNotEqual(hilos["on"], hilos["main"])

    def test_un_error_del_usuario_detiene_al_nodo(self):
        node, frames, _ = self.preparar()

        def falla(s, r):
            raise KeyError("mi error")

        frames.on(LaserScan, "/laser", falla, target="odom")

        def datos():
            self.listo(frames, 2)
            t = clock.now_ns()
            self.escanear(t)
            time.sleep(0.05)
            self.mover(t - 1)
            self.mover(t + 1)
            time.sleep(3)

        with self.assertRaisesRegex(KeyError, "mi error"):
            self.correr(node, datos)

    def test_en_pausa_esperan(self):
        """Con la simulación en pausa los mensajes guardados esperan con ella; al seguir, se entregan o caducan."""
        self.reloj()
        clock.update(Clock(t=5 * SEC, speed=1.0, paused=True))
        node, frames, vistos = self.preparar(max_wait=0.1)

        def datos():
            self.listo(frames)
            self.mover(5 * SEC)
            self.escanear(5 * SEC + 1)
            self.escanear(9 * SEC)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 2))
            time.sleep(0.6)                                  # seis veces max_wait, de reloj de pared
            self.assertEqual(frames.subscriptions()[0].waiting, 2)
            self.mover(5 * SEC + 2)                          # en pausa también se entrega lo que ya se puede
            self.assertTrue(esperar(lambda: len(vistos) == 1))
            clock.update(Clock(t=5 * SEC, speed=1.0, paused=False))
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].dropped == {"NOT_YET": 1}))

        self.correr(node, datos)

    def test_paso_a_paso(self):
        """Con un simulador que avanza paso a paso, max_wait se mide con sus pasos."""
        self.reloj(stepped=True)
        clock.update(Clock(t=SEC))
        node, frames, _ = self.preparar(max_wait=0.1)

        def datos():
            self.listo(frames)
            self.mover(SEC)
            self.escanear(SEC + 1)
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].waiting == 1))
            clock.update(Clock(t=SEC + 90_000_000))
            time.sleep(0.2)
            self.assertEqual(frames.subscriptions()[0].waiting, 1)
            clock.update(Clock(t=SEC + 110_000_000))
            self.assertTrue(esperar(lambda: frames.subscriptions()[0].dropped == {"NOT_YET": 1}))

        self.correr(node, datos)

    def test_no_atrasa_los_temporizadores(self):
        """Un every(10 ms) junto a un @frames.on con mensajes que siempre esperan y caducan: no pierde ciclos."""
        node, frames, _ = self.preparar(max_wait=0.05)
        ciclos = [0]
        node.every(0.01, lambda: ciclos.__setitem__(0, ciclos[0] + 1))

        def datos():
            self.listo(frames)
            t = clock.now_ns()
            for k in range(300):
                self.mover(t + k)
                self.escanear(t + 3600 * SEC)                # nunca se va a poder
                time.sleep(0.005)

        self.correr(node, datos)
        reloj = next(x for x in node.timers())
        self.assertGreater(ciclos[0], 100)
        self.assertLess(reloj.skipped, 0.1 * ciclos[0], reloj)      # el margen es para un CI cargado


def en_uso(path: str) -> bool:
    """¿Este proceso tiene abierto o mapeado el archivo? (En Linux. En los demás, False: Windows lo dice al borrarlo.)"""
    if not sys.platform.startswith("linux"):
        return False
    path = os.path.realpath(path)
    with open("/proc/self/maps", encoding="utf-8", errors="replace") as f:
        if path in f.read():
            return True
    return any(os.path.realpath(x.path) == path for x in os.scandir("/proc/self/fd"))


class TestGrabacion(EnVivo):
    def grabar(self, eventos, horas=None, **writer) -> str:
        """Un .mcap con `eventos` [(topic, t, mensaje, reloj, fuente)], en ese orden. `horas`: el log_time de cada uno (si no,
        un segundo entre cada uno)."""
        d = tempfile.TemporaryDirectory()
        path = os.path.join(d.name, "r.mcap")
        self.addCleanup(d.cleanup)
        self.addCleanup(lambda: self.assertFalse(en_uso(path), "Windows no deja borrar un archivo abierto"))
        w, canales = _mcap.Writer(path, profile="agmen", **writer), {}
        for i, (topic, t, m, *resto) in enumerate(eventos):
            c = type(m)
            if topic not in canales:
                canales[topic] = w.add_channel(topic, "agmen", w.add_schema(c.LAYOUT.name, "agmen", c.SCHEMA_TEXT.encode()))
            w.add_message(canales[topic], horas[i] if horas else (i + 1) * SEC, t, i, paquete(m, topic, t, *resto))
        w.close()
        return path

    def abrir_grabacion(self, eventos, segment=None):
        rec = self.abrir(agmen.Recording(self.grabar(eventos)))
        return Frames.from_recording(rec, segment)

    def test_el_tiempo_vuelve_a_empezar(self):
        """La simulación se reinició a media grabación: el mismo instante pasa dos veces. No contesta el tramo equivocado."""
        otro = json.loads(json.dumps(ROBOT))
        otro["frames"][3]["translation"], otro["version"] = [7.0, 0.0, 0.0], 2
        eventos = []
        for d, x, n in ((ROBOT, 0, 20), (otro, 50, 10)):
            for k in range(n):
                if k % 5 == 0:
                    eventos.append(("/frames", k * SEC // 5, arbol(d), 1))
                eventos.append(("/odom", k * SEC // 5, msgs.Odometry(pose=pose([x + k, 0, 0, 0, 0, 0, 1])), 1))
        eventos.insert(-10, ("/imu", 0, msgs.Imu(), 1))
        for hora in ("vuelve", "sigue"):                     # el log_time de quien grabó con el reloj del robot, o con otro
            with self.subTest(hora):
                path = self.grabar(eventos, horas=[t for _, t, *_ in eventos] if hora == "vuelve" else None)
                rec = self.abrir(agmen.Recording(path))
                with self.assertRaises(ValueError) as e:
                    Frames.from_recording(rec)
                self.assertEqual(str(e.exception), "en r.mcap el tiempo vuelve a empezar y trae 2 tramos: 1, de t = 0.000 s a "
                                                   "t = 3.800 s; 2, de t = 0.000 s a t = 1.800 s. Di cuál quieres: "
                                                   "Frames.from_recording(rec, segment=1)")
                for i, x0, laser, fin in ((1, 0, 0.1, 19), (2, 50, 7.0, 9)):
                    g = Frames.from_recording(rec, segment=i)
                    r = g.lookup(source="laser", target="odom", at=SEC // 10)
                    self.assertAlmostEqual(r.transform.translation.x, x0 + 0.5 + laser)
                    r = g.lookup(source="base_link", target="odom", at=LATEST)
                    self.assertEqual(r.transform.translation.x, x0 + fin)
                    self.assertEqual(g.topics()[0].discarded, {})
                self.assertEqual(self.err.getvalue(), "")
                for malo, error in ((0, ValueError), (3, ValueError), (True, TypeError), ("1", TypeError)):
                    with self.assertRaises(error):
                        Frames.from_recording(rec, segment=malo)
        g = self.abrir_grabacion(eventos[:10], segment=1)
        self.assertTrue(g.lookup(source="base_link", target="odom", at=0))
        with self.assertRaisesRegex(ValueError, "trae un solo tramo: 1"):
            self.abrir_grabacion(eventos[:10], segment=2)

    @staticmethod
    def corrida(n=20, x0=0):
        return [e for k in range(n) for e in (
            ("/frames", k * SEC // 5, arbol(ROBOT), 1), ("/localizacion", k * SEC // 5, msgs.Pose(orientation=msgs.Quaternion(w=1.0)), 1),
            ("/odom", k * SEC // 5, msgs.Odometry(pose=pose([x0 + k, 0, 0, 0, 0, 0, 1])), 1))]

    @staticmethod
    def danar(path):
        """Cambia un byte a la mitad."""
        with open(path, "r+b") as f:
            f.seek(os.path.getsize(path) // 2)
            b = f.read(1)
            f.seek(-1, os.SEEK_CUR)
            f.write(bytes([b[0] ^ 0xFF]))

    @staticmethod
    def con_tf(eventos, marcos, desde=0, topic="/tf"):
        """`eventos`, y después de cada /odom una etiqueta: `marcos(k)` → (hijo, padre, x)."""
        out, k = [], desde
        for e in eventos:
            out.append(e)
            if e[0] == "/odom" and (que := marcos(k)):
                hijo, padre, x = que
                m = msgs.FrameTransform(e[1], padre, hijo, msgs.Vector3(x, 0.0, 0.0), msgs.Quaternion(w=1.0))
                out.append((topic, e[1], msgs.FrameTransforms([m]), 1))
            k += e[0] == "/odom"
        return out

    def test_tf(self):
        q = dict(source="tag", target="odom")
        g = self.abrir_grabacion(self.con_tf(self.corrida(), lambda k: ("tag", "base_link", 0.5) if k % 2 == 0 else None))
        self.assertAlmostEqual(g.lookup(**q, at=SEC).transform.translation.x, 5.5)
        self.assertAlmostEqual(g.lookup(**q, at=LATEST).transform.translation.x, 18.5)       # a la hora de la última etiqueta
        self.assertEqual(g.lookup(**q, at=19 * SEC // 5).reason, "NOT_YET")
        self.assertEqual(g.lookup(source="otra", target="odom", at=SEC).reason, "UNKNOWN_FRAME")
        # (/localizacion mueve al otro marco: se escucha desde que se pregunta, por si hace falta)
        self.assertEqual([(t.topic, t.frames, t.used) for t in g.topics()],
                         [("/localizacion", ["odom"], 20), ("/odom", ["base_link"], 20), ("/tf", ["tag"], 10)])
        self.assertEqual(self.err.getvalue().count("⚠"), 1, self.err.getvalue())             # solo que la primera trae timestamp = 0
        g = self.abrir_grabacion(self.corrida())
        r = g.lookup(**q, at=SEC)
        self.assertEqual((r.reason, "la grabación no trae /tf" in r.text), ("UNKNOWN_FRAME", True), r.text)
        # Cambia de padre: vale el último, y lo de antes ya no se sabe
        g = self.abrir_grabacion(self.con_tf(self.corrida(), lambda k: ("tag", "base_link", 0.5) if k < 10 else ("tag", "laser", 0.5)))
        self.assertAlmostEqual(g.lookup(**q, at=3 * SEC).transform.translation.x, 15.6)
        r = g.lookup(**q, at=SEC)
        self.assertEqual((r.reason, "antes, de 'base_link'" in r.text), ("TOO_OLD", True), r.text)
        self.assertIn("en la grabación, tag en /tf cambia de padre", self.err.getvalue())

    def test_tf_en_cada_tramo(self):
        """Las etiquetas de un tramo no se ven en el otro, y /tf no abre ni cierra tramos."""
        eventos = self.con_tf(self.corrida(), lambda k: ("tag", "base_link", 0.25)) + self.con_tf(
            self.corrida(15, 50), lambda k: ("tag", "base_link", 0.75) if k != 3 else ("nueva", "base_link", 0.0))
        rec = self.abrir(agmen.Recording(self.grabar(eventos)))
        for segment, x0, dx, n in ((1, 0, 0.25, 20), (2, 50, 0.75, 14)):
            g = Frames.from_recording(rec, segment)
            for k in (0, 1, 5, 14):
                self.assertAlmostEqual(g.lookup(source="tag", target="odom", at=k * SEC // 5).transform.translation.x, x0 + k + dx)
            self.assertEqual({t.topic: t for t in g.topics()}["/tf"].received, n + (segment == 2))
            r = g.lookup(source="nueva", target="odom", at=3 * SEC // 5)
            self.assertEqual((r.reason, bool(r)), ("UNKNOWN_FRAME", False) if segment == 1 else ("", True))

    def test_tf_cerca_de_un_reinicio(self):
        """No todos vuelven a empezar a la vez: cerca del cambio, cada etiqueta es del tramo del que su hora queda más cerca."""
        def una(nombre, t):
            return ("/tf", t, msgs.FrameTransforms([msgs.FrameTransform(t, "base_link", nombre, rotation=msgs.Quaternion(w=1.0))]), 1)
        uno, dos = self.corrida(40), self.corrida(40, 100)               # de 0 a 7.8 s, cada uno
        # Antes de que /odom vuelva a empezar llega una de la corrida nueva; y después, una atrasada de la anterior.
        # A más de 5 s del cambio no se reparte nada, diga lo que diga su hora: "sola" llega en 2.4 s, y "fin" en 6 s.
        eventos = [*uno[:39], una("sola", SEC // 10), *uno[39:], una("nueva", SEC // 10), *dos[:3], una("vieja", 7 * SEC), *dos[3:93],
                   una("fin", 76 * SEC // 10), *dos[93:]]
        rec = self.abrir(agmen.Recording(self.grabar(eventos)))
        for segment, estan in ((1, {"vieja", "sola"}), (2, {"nueva", "fin"})):
            g = Frames.from_recording(rec, segment)
            hay = {n for n in ("nueva", "vieja", "sola", "fin")
                   if g.lookup(source=n, target="base_link", at=LATEST).reason != "UNKNOWN_FRAME"}
            self.assertEqual(hay, estan, segment)

    def test_los_avisos_no_atoran(self):
        """Quien recibe un aviso puede consultar la misma grabación, también desde otro hilo; y lo leído no se revuelve."""
        def una(nombre, padre, t, w=1.0):
            return ("/tf", t, msgs.FrameTransforms([msgs.FrameTransform(t, padre, nombre, rotation=msgs.Quaternion(w=w))]), 1)
        otro = json.loads(json.dumps(ROBOT))
        otro["version"] = 2
        otro["frames"][3]["translation"] = [7.0, 0.0, 0.0]
        eventos = [*self.corrida(), una("tag", "odom", 1, 0.0), una("tag", "odom", SEC), una("tag", "laser", 2 * SEC), una("caja", "odom", 0),
                   ("/odom", 4 * SEC, msgs.Odometry(pose=pose([0.0] * 7)), 1), ("/frames", 4 * SEC, arbol(otro), 1)]
        path, g, r = self.grabar(eventos), None, []

        def consulta():
            if g is not None:
                r.append([g.lookup(source=a, target="odom", at=2 * SEC).reason for a in ("tag", "nadie", "base_link")])
                g.topics()
        consola = Consola(consulta)
        with contextlib.redirect_stderr(consola):
            g = Frames.from_recording(self.abrir(agmen.Recording(path)))
            self.assertTrue(g.lookup(source="tag", target="odom", at=2 * SEC))
            self.assertEqual({t.topic: (t.received, t.used) for t in g.topics()},
                             {"/localizacion": (20, 20), "/odom": (21, 20), "/tf": (4, 3)})
            g.close()
        self.assertEqual(consola.atorados, [])
        for que in ("árboles distintos", "/odom trae una pose que no sirve", "tag en /tf trae una pose que no sirve", "cambia de padre",
                    "sin hora"):
            self.assertEqual(sum(que in x for x in consola.dicho), 1, (que, consola.dicho))
        self.assertTrue(r and all(x == ["", "UNKNOWN_FRAME", ""] for x in r), r)

    def test_una_lectura_a_medias_no_cuenta(self):
        """Ctrl+C, o un error, a mitad de la primera consulta: la siguiente lee otra vez, y contesta como si nada."""
        uno = dict(source="base_link", target="odom", at=LATEST)
        dos = dict(source="base_link", target="map", at=LATEST)             # /odom y /localizacion
        ida = dict(source="laser", source_time=0, target="laser", target_time=3 * SEC, fixed="map")

        def todo(g):
            return [(r.reason, r.transform, r.age) for r in (g.lookup(**q) for q in (uno, dos, ida))], g.topics()

        for segment, eventos in ((None, self.corrida()), (2, self.corrida() + self.corrida(15, 50))):
            rec = self.abrir(agmen.Recording(self.grabar(eventos, chunk_size=2000)))
            bien = todo(Frames.from_recording(rec, segment))
            self.assertEqual(bien[0][0][1].translation.x, 64.0 if segment else 19.0)
            for clase, donde in ((fb.Buffer, "add"), (fr._RecordedFrames, "_load"), (fr._RecordedFrames, "_range"), (fr.wire, "parse")):
                for error in (KeyboardInterrupt, RuntimeError):
                    for cuando in (1, 6, 22, 38):
                        for q in (uno, dos, ida):
                            for antes in (False, True):                     # ¿ya había uno leído entero?
                                g = Frames.from_recording(rec, segment)
                                if antes:
                                    g.lookup(**uno)
                                quedan, fn = [cuando], getattr(clase, donde)

                                def corta(*a, **k):
                                    quedan[0] -= 1
                                    if quedan[0] == 0:
                                        raise error
                                    return fn(*a, **k)

                                with self.subTest(segment=segment, donde=donde, error=error, cuando=cuando, q=q, antes=antes), \
                                        mock.patch.object(clase, donde, corta):
                                    with contextlib.suppress(error):
                                        g.lookup(**q)
                                    self.assertTrue(quedan[0] > 0 or all(t.received in (15, 20) for t in g.topics()))
                                    quedan[0] = 10**9
                                    a, b = todo(g)
                                    self.assertEqual((a, sorted(b, key=str)), (bien[0], sorted(bien[1], key=str)))

    def test_from_recording_a_medias(self):
        """Lo mismo mientras lee /frames o busca los tramos: no queda nada, y la siguiente vez lee todo."""
        rec = self.abrir(agmen.Recording(self.grabar(self.corrida() + self.corrida(15, 50))))
        for clase, donde in ((msgs.FrameTree, "decode_payload"), (fr._RecordedFrames, "_pick"), (fr, "split_restarts")):
            with mock.patch.object(clase, donde, side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                Frames.from_recording(rec, 2)
            self.assertEqual(Frames.from_recording(rec, 2).lookup(source="base_link", target="odom", at=LATEST).transform.translation.x, 64.0)

    def test_grabacion_danada(self):
        """Nunca contesta como si estuviera completa: dice hasta dónde se lee."""
        path = self.grabar(self.corrida(), chunk_size=2000)
        rec = self.abrir(agmen.Recording(path))
        g, sano = Frames.from_recording(rec), rec._r._chunk_data
        q, rotos = dict(source="base_link", target="odom", at=LATEST), sorted(c.start for c in rec._r.chunks)[3:]

        def leer(info):                                      # se daña con todo ya abierto: la consulta repite el error
            if info.start in rotos:
                raise _mcap.McapError("el chunk está dañado (CRC)")
            return sano(info)

        dice = (r"r.mcap tiene una parte dañada desde \d+\.\d s: el chunk está dañado \(CRC\)\. Se lee bien hasta t = \d\.\d00 s, y no "
                r"contesto con una parte\. Para rescatar lo demás en otro archivo, sin tocar este: agmen info --reparar ")
        with mock.patch.object(rec._r, "_chunk_data", leer):
            for _ in range(3):
                with self.assertRaisesRegex(ValueError, dice):
                    g.lookup(**q)
                self.assertEqual(g.topics(), [])
        self.assertEqual(g.lookup(**q).transform.translation.x, 19.0)
        rec.close()
        self.danar(path)
        rec = self.abrir(agmen.Recording(path))
        for _ in range(2):
            with self.assertRaisesRegex(ValueError, dice):
                Frames.from_recording(rec)
        self.assertEqual(self.err.getvalue(), "")

    def test_grabacion_cortada(self):
        """Sin el final (se fue la luz) contesta con lo que hay, y avisa hasta dónde llega. Entera, no avisa."""
        path = self.grabar(self.corrida(), chunk_size=2000)
        with agmen.Recording(path) as rec:
            bloques = sorted((c.start, c.length) for c in rec._r.chunks)
        with open(path, "rb") as f:
            entera = f.read()
        q = dict(source="base_link", target="odom", at=LATEST)
        fin, medio = sum(bloques[8]), bloques[9][0] + 500
        for nombre, datos, por in (("a medio bloque", entera[:fin + 100], "se cortó al grabar, o se sigue grabando"),
                                   ("justo entre dos", entera[:fin], "se cortó al grabar, o se sigue grabando"),
                                   ("dañada y cortada", entera[:medio] + b"\xff" + entera[medio + 1:sum(bloques[10])],
                                    "el chunk está dañado (CRC)")):
            with self.subTest(nombre):
                with open(path, "wb") as f:
                    f.write(datos)
                self.err.truncate(0)
                with agmen.Recording(path) as rec:
                    g = Frames.from_recording(rec)
                    r = g.lookup(**q)
                    x = r.transform.translation.x
                    self.assertTrue(3 < x < 19, x)
                    dice = self.err.getvalue().strip("\0")
                    if "dañad" in por:                 # lo del lector, para quien no use Frames
                        self.assertIn("r.mcap: tiene una parte dañada: se lee hasta ", dice)
                        dice = dice[dice.index("\n") + 1:]
                    self.assertEqual(dice.count("\n"), 1, dice)
                    self.assertRegex(dice, re.escape(f"⚠ no se puede leer r.mcap completa ({por}). Se lee bien hasta t = ") +
                                     r"\d\.\d00 s, y contesto solo con eso")
                    hasta = float(dice.split("t = ")[1].split(" s")[0])
                    self.assertAlmostEqual(hasta, x / 5, delta=0.21)      # /odom es el último de cada vuelta
                    del g, r
        with open(path, "wb") as f:
            f.write(entera[:bloques[0][0]])
        self.err.truncate(0)
        Frames.from_recording(self.abrir(agmen.Recording(path)))
        self.assertIn("Hasta ahí no trae ningún mensaje", self.err.getvalue())

    def test_ceros_al_final(self):
        """Se fue la luz y quedaron ceros a medio bloque, justo en el nombre de su compresión: dice que está dañada, y no que falta un
        paquete."""
        path = self.grabar(self.corrida(), chunk_size=2000)
        with agmen.Recording(path) as rec:
            bloque = sorted(c.start for c in rec._r.chunks)[8]
        with open(path, "rb") as f:
            entera = f.read()
        nombre = bloque + 9 + 28                                # tras el registro, sus dos horas, su tamaño y su CRC
        with open(path, "wb") as f:
            f.write(entera[:nombre] + b"\x04\0\0\0" + bytes(len(entera) - nombre - 4))
        g = Frames.from_recording(self.abrir(agmen.Recording(path)))
        self.assertTrue(g.lookup(source="base_link", target="odom", at=LATEST))
        dice = self.err.getvalue()
        self.assertIn("no se puede leer r.mcap completa (el archivo está dañado: un bloque dice usar la compresión "
                      "'\\x00\\x00\\x00\\x00', y solo hay zstd y lz4). Se lee bien hasta t = ", dice)
        self.assertNotIn("pip install", dice)

    def test_indice_danado(self):
        """Con el índice del final dañado contesta lo mismo que con la grabación sana, y lo dice una vez."""
        path = self.grabar(self.corrida(), chunk_size=2000)
        with open(path, "rb") as f:
            entera = bytearray(f.read())
        pide = [dict(source=s, target=t, at=at) for s, t in (("base_link", "odom"), ("laser", "map")) for at in (0, SEC, 3 * SEC, LATEST)]

        def contesta():
            with agmen.Recording(path) as rec:
                g = Frames.from_recording(rec)
                return [(r.reason, r.transform) for r in (g.lookup(**q) for q in pide)]

        sana = contesta()
        self.assertEqual(self.err.getvalue(), "")
        pie = len(entera) - len(_mcap.MAGIC) - _mcap._FOOTER_LEN
        pos, indices = int.from_bytes(entera[pie + 9:pie + 17], "little"), []
        while pos < pie:
            op, largo = _mcap._REC.unpack_from(entera, pos)
            if op == _mcap.OP_CHUNK_INDEX:
                indices.append(pos + 9)
            pos += 9 + largo
        for k in indices[-3:]:                                  # sus dos horas, dónde está, cuánto mide y cuánto mide lo que sigue:
            for canal in range(3):                              # los canales que trae, cada uno con dónde está su índice
                entera[k + 36 + 10 * canal] ^= 0x40             # en los últimos bloques, otros que no existen
        with open(path, "wb") as f:
            f.write(entera)
        self.assertEqual(contesta(), sana)
        self.assertEqual((self.err.getvalue().count("el índice del final está dañado"), self.err.getvalue().count("\n")), (1, 1))

    def test_un_frames_que_no_se_lee(self):
        """Un /frames malo entre los buenos se dice."""
        g = self.abrir_grabacion([("/frames", 0, arbol(ROBOT)), ("/frames", SEC, msgs.Odometry())])
        self.assertTrue(g.lookup(source="laser", target="base_link", at=0))
        self.assertIn("⚠ un /frames de la grabación no es el FrameTree de esta versión de Agmen: uso los demás", self.err.getvalue())

    def test_al_cerrar_se_suelta_el_archivo(self):
        """Con los Frames, lo que contestaron o el error todavía guardados, close() suelta el archivo: en Windows, si no, no se
        puede borrar ni mover."""
        def consulta(rec, segment=None):
            g = Frames.from_recording(rec, segment)
            return (g, g.topics(), g.lookup(source="laser", source_time=0, target="laser", target_time=SEC, fixed="odom"),
                    [g.lookup(source="laser", target=t, at=at) for t in ("odom", "map", "nada") for at in (0, 99 * SEC, LATEST)])

        def ctrl_c(rec):
            def corta(*_):
                raise KeyboardInterrupt

            g = Frames.from_recording(rec)
            with mock.patch.object(fb.Buffer, "add", corta):     # y no un Mock, que guarda lo que le pasan
                g.lookup(source="laser", target="odom", at=0)

        malo = [("/frames", 0, arbol(ROBOT), 1), ("/odom", 0, msgs.Odometry(pose=pose([0] * 7)), 1)]
        for nombre, eventos, usar, error in (
                ("contesta", self.corrida(), consulta, None), ("un tramo de dos", self.corrida() * 2, lambda r: consulta(r, 2), None),
                ("no se dijo el tramo", self.corrida() * 2, consulta, "trae 2 tramos"),
                ("un dato que no sirve", malo, consulta, None), ("sin /frames", malo[1:], consulta, None),
                ("dañada", self.corrida(), consulta, "está dañado"), ("Ctrl+C al consultar", self.corrida(), ctrl_c, "")):
            with self.subTest(nombre):
                path = self.grabar(eventos, chunk_size=2000)     # varios bloques: el dañado no es el primero
                if nombre == "dañada":
                    self.danar(path)
                rec = self.abrir(agmen.Recording(path))
                try:
                    guardado, dice = usar(rec), None
                except (ValueError, KeyboardInterrupt) as e:     # y no assertRaises, que le quita las variables al error
                    guardado, dice = e, str(e)
                if error is None:
                    self.assertIsNone(dice)
                else:
                    self.assertIn(error, dice or "")
                rec.close()
                self.assertFalse(en_uso(path), guardado)
                self.assertNotIn("sigue abierta", self.err.getvalue())

    def test_el_simulador_se_reinicia_mientras_se_graba(self):
        """El log_time se detuvo hasta que el simulador alcanzó la hora anterior (RFC 0006). Son dos tramos, no uno sin lo nuevo."""
        otro = json.loads(json.dumps(ROBOT))
        otro["frames"][3]["translation"], otro["version"] = [7.0, 0.0, 0.0], 2
        eventos, horas, reloj = [], [], 0
        for d, x, fuente in ((ROBOT, 0, 7), (otro, 50, 8)):
            for k in range(20 if fuente == 7 else 30):
                t = k * SEC // 5
                reloj = max(reloj, t)
                for topic, m in (("/frames", arbol(d)), ("/odom", msgs.Odometry(pose=pose([x + k, 0, 0, 0, 0, 0, 1])))):
                    if topic == "/odom" or k % 5 == 0:
                        eventos.append((topic, t, m, 1, fuente))
                        horas.append(reloj)
        rec = self.abrir(agmen.Recording(self.grabar(eventos, horas)))
        with self.assertRaisesRegex(ValueError, r"trae 2 tramos: 1, de t = 0.000 s a t = 3.800 s; 2, de t = 0.000 s a t = 5.800 s"):
            Frames.from_recording(rec)
        for i, x in ((1, 0.5 + 0.1), (2, 50.5 + 7.0)):
            g = Frames.from_recording(rec, segment=i)
            self.assertAlmostEqual(g.lookup(source="laser", target="odom", at=SEC // 10).transform.translation.x, x)
            self.assertEqual(g.topics()[0].discarded, {})

    def test_dos_corridas_cortas(self):
        """La segunda dura menos de lo que se le pide a un /frames nuevo; pero en su tramo manda su árbol."""
        otro = json.loads(json.dumps(ROBOT))
        otro["frames"][3]["translation"], otro["version"] = [7.0, 0.0, 0.0], 2
        eventos, horas = [], []
        for d, x, fuente, n in ((ROBOT, 0, 7, 20), (otro, 50, 8, 11)):
            for k in range(n):
                t = k * SEC // 5
                if k % 5 == 0:
                    eventos.append(("/frames", t, arbol(d), 1, fuente))
                eventos.append(("/odom", t, msgs.Odometry(pose=pose([x + k, 0, 0, 0, 0, 0, 1])), 1, fuente))
                horas += [t if fuente == 7 else 19 * SEC // 5] * (len(eventos) - len(horas))
        rec = self.abrir(agmen.Recording(self.grabar(eventos, horas)))
        for i, x in ((1, 0.5 + 0.1), (2, 50.5 + 7.0)):
            g = Frames.from_recording(rec, segment=i)
            self.assertAlmostEqual(g.lookup(source="laser", target="odom", at=SEC // 10).transform.translation.x, x)

    def test_un_intruso_habla_al_ultimo(self):
        """Otro nodo, 2 s atrasado, publica a la vez. Que lo último grabado sea suyo no parte la grabación ni cambia el árbol."""
        otro = json.loads(json.dumps(ROBOT))
        otro["frames"][3]["translation"], otro["version"] = [7.0, 0.0, 0.0], 2
        eventos, horas = [], []
        for k in range(50):
            t = 10 * SEC + k * SEC // 10
            for fuente, d, atras in ((7, ROBOT, 0), (8, otro, 2 * SEC)):
                if k % 7 == 0:
                    eventos.append(("/frames", t - atras, arbol(d), 1, fuente))
                eventos.append(("/odom", t - atras, msgs.Odometry(pose=pose([fuente, 0, 0, 0, 0, 0, 1])), 1, fuente))
                horas += [t + fuente] * (len(eventos) - len(horas))
        g = Frames.from_recording(self.abrir(agmen.Recording(self.grabar(eventos, horas))))
        self.assertAlmostEqual(g.lookup(source="laser", target="odom", at=12 * SEC).transform.translation.x, 7.1)
        self.assertEqual(g.topics()[0].discarded, {"OTHER_SOURCE": 50})

    def test_un_tramo_sin_arbol(self):
        g = self.abrir_grabacion([("/frames", 0, arbol(ROBOT)), ("/odom", 9 * SEC, msgs.Odometry()),
                                  ("/odom", SEC, msgs.Odometry())], segment=2)
        r = g.lookup(source="base_link", target="odom", at=SEC)
        self.assertEqual(r.reason, "NO_TREE")
        self.assertIn("el tramo 2 de la grabación no trae /frames", r.text)

    def test_una_grabacion_en_simulacion(self):
        """El reloj de la grabación es el de su /frames. Y no hay tope de 10 s."""
        odo = [("/odom", k * SEC, msgs.Odometry(pose=pose([k, 0, 0, 0, 0, 0, 1])), 1) for k in range(60)]
        g = self.abrir_grabacion([("/frames", 0, arbol(ROBOT), 1), *odo, ("/odom", 70 * SEC, msgs.Odometry(), 0)])
        q = dict(source="base_link", target="odom")
        self.igual(g.lookup(at=SEC // 2, **q), (0.5, 0, 0), (0, 0, 0, 1), 0.0, False)
        self.igual(g.lookup(at=LATEST, **q), (59, 0, 0), (0, 0, 0, 1), 0.0, False)
        self.assertIn("/odom llega con reloj real y el /frames de esta grabación usa el de simulación",
                      g.lookup(at=61 * SEC, **q).text)
        self.assertEqual(g.topics()[0].discarded, {"OTHER_CLOCK": 1})
        g.close()
        with self.assertRaisesRegex(RuntimeError, "ya se cerraron"):
            g.lookup(at=LATEST, **q)

    def test_varios_arboles(self):
        """Vale el último; y si dos lo publicaban a la vez, el del primero."""
        otro = json.loads(json.dumps(ROBOT))
        otro["frames"][3]["translation"], otro["version"] = [7.0, 0.0, 0.0], 2
        q = dict(source="laser", target="base_link", at=0)
        g = self.abrir_grabacion([("/frames", 0, arbol(ROBOT)), ("/frames", SEC, arbol(otro))])
        self.assertEqual(g.lookup(**q).transform.translation.x, 7.0)
        self.assertRegex(self.err.getvalue(), "la grabación trae 2 árboles distintos en /frames: uso el último para todas las "
                                              "consultas. Cambió: .*'laser'")
        g = self.abrir_grabacion([("/frames", 0, arbol(d), 0, f) for d, f in ((ROBOT, 1), (otro, 2), (ROBOT, 1), (otro, 2))])
        self.assertEqual(g.lookup(**q).transform.translation.x, 0.1)

    def test_el_ultimo_arbol_no_sirve(self):
        """Sigue valiendo el anterior."""
        malo = msgs.FrameTree(version=9, frames=[msgs.Frame(name=f"m{i}") for i in range(2001)])
        g = self.abrir_grabacion([("/frames", 0, arbol(ROBOT)), ("/frames", SEC, malo)])
        self.assertTrue(g.lookup(source="laser", target="base_link", at=0))
        self.assertIn("trae 2001 marcos", self.err.getvalue())
        g = self.abrir_grabacion([("/frames", 0, malo)])
        self.assertIn("el /frames de la grabación no sirve", g.lookup(source="laser", target="odom", at=0).text)

    def test_sin_arbol(self):
        g = self.abrir_grabacion([("/odom", 0, msgs.Odometry())])
        r = g.lookup(source="laser", target="odom", at=0)
        self.assertEqual(r.reason, "NO_TREE")
        self.assertIn("la grabación no trae /frames", r.text)
        g = self.abrir_grabacion([("/frames", 0, msgs.Odometry())])
        self.assertIn("no es el FrameTree de esta versión", g.lookup(source="laser", target="odom", at=0).text)

    def test_lo_mismo_que_en_vivo(self):
        """Los mismos mensajes, por la red y desde el .mcap que grabó agmen record: contestan igual."""
        self.publicar_arbol()
        _, frames = self.nodo()
        odom = self.abrir(agmen.Publisher(msgs.Odometry, "/odom"))
        brazo = self.abrir(agmen.Publisher(msgs.JointState[2], "/brazo/estado"))
        rng = random.Random(3)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.mcap")
            grabador = Recorder(path, quiet=True).start()
            try:
                frames.lookup(source="brazo", target="odom", at=LATEST)
                self.assertTrue(esperar(lambda: (frames.lookup(source="brazo", target="odom", at=LATEST),
                                                 odom.subscribers == brazo.subscribers == 2)[1], 15))
                time.sleep(1.2)                              # que grabe un /frames
                t = clock.now_ns()
                for k in range(100):
                    q = [rng.gauss(0, 1) for _ in range(4)]
                    q = [x / math.hypot(*q) for x in q]
                    atras = 15_000_000 if k % 10 == 5 else 0
                    odom.publish(msgs.Odometry(pose=pose([rng.random() for _ in range(3)] + q)), t_data=t + k * SEC // 100 - atras)
                    brazo.publish(estado([math.nan, rng.uniform(-3, 3)]), t_data=t + k * SEC // 100 + 3)
                    time.sleep(0.002)
                self.assertTrue(esperar(lambda: [x.received for x in frames.topics()] == [100, 100]))
                time.sleep(0.5)
            finally:
                grabador.stop()
            with agmen.Recording(path) as rec:
                g = Frames.from_recording(rec)
                for _ in range(200):
                    at = t + rng.randrange(-SEC // 10, SEC + SEC // 10)
                    a, b = (f.lookup(source="brazo", target="laser", at=at) for f in (frames, g))
                    c, e = (f.lookup(source="brazo", target="odom", at=at) for f in (frames, g))
                    self.assertEqual((a.reason, a.transform, a.age, a.held) if a else a.reason,
                                     (b.reason, b.transform, b.age, b.held) if b else b.reason, f"\nen vivo: {a}\ngrabación: {b}")
                    self.assertEqual((c.reason, c.transform), (e.reason, e.transform))
                u = g.lookup(source="brazo", target="odom", at=LATEST)
                self.assertTrue(u)
                self.assertAlmostEqual(u.age, 3e-9)
                self.assertEqual([(x.topic, x.used, x.discarded) for x in g.topics()],
                                 [(x.topic, x.used, x.discarded) for x in frames.topics()])
                self.assertEqual(g.lookup(source="odom", target="map", at=t).text,
                                 "la grabación no trae /localizacion, de donde sale odom")
                with self.assertRaisesRegex(RuntimeError, "rec.messages"):
                    g.on(LaserScan, "/laser", target="odom")


if __name__ == "__main__":
    unittest.main()
