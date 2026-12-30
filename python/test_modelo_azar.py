"""[robot] model con robots y robot.toml al azar, contra MuJoCo (RFC 0013 §5.2 y D18; agmen.frames_config).

Cada semilla arma un robot (en MJCF o en URDF, con <mimic>), un [[joints]] con todas sus articulaciones o con algunas, y
[[frame]] que corrigen, cambian de padre, quitan lo que mueve o meten marcos nuevos. Si robot.toml se acepta, se mide cada
marco visto desde los demás, con el robot en posturas al azar:

- Uno que no queda donde MuJoCo, sin topic que lo diga, sin aviso y sin que robot.toml haya escrito otro xyz u otro giro, es
  una falla: un marco falso y callado.
- Un aviso, o un error de postura, de uno que sí queda donde MuJoCo, también es una falla.

    python -m unittest test_modelo_azar                          (desde python/)
    AGMEN_AZAR=5000:9000 python -m unittest test_modelo_azar     más semillas
"""

from __future__ import annotations

import importlib.util
import json
import math
import os
import random
import re
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from agmen import frames_math as fm  # noqa: E402
from agmen.frames_tree import frame_tree  # noqa: E402
from agmen.model import load_model  # noqa: E402
from agmen.run import ConfigError, load_config  # noqa: E402

EXACTO, A_MANO = 1e-6, 0.03                      # metros o radianes: con los números del modelo, y con los redondeados
# Tres giros en otro orden, que solo se nota en algunas posturas; y uno que imita a otro que imita a otro
DIFICILES = 41233, 104734
TIPOS_URDF = {"ball": "floating", "hinge": "continuous", "slide": "prismatic"}


def texto_de(valores) -> str:
    return " ".join(f"{v:.12g}" for v in valores)


def tabla(**campos) -> str:
    return "\n[[frame]]\n" + "".join(f"{k} = {json.dumps(v)}\n" for k, v in campos.items())


def desde(a: fm.Rigid, b: fm.Rigid) -> fm.Rigid:
    """b visto desde a."""
    return fm.compose(fm.inverse(a), b)


def distancia(a: fm.Rigid, b: fm.Rigid) -> float:
    giro = 2 * min(math.dist(a.rotation, b.rotation), math.dist(a.rotation, [-x for x in b.rotation]))
    return max(math.dist(a.translation, b.translation), giro)


class Robot:
    """Un árbol de cuerpos al azar. MuJoCo siempre lee el MJCF; agmen, ese mismo o su URDF."""

    def __init__(self, r: random.Random) -> None:
        self.urdf = r.random() < 0.4
        self.cuerpos = [{"n": "b0" if self.urdf else "world", "padre": None, "libre": False, "j": []}]
        self.imita: dict[str, tuple] = {}
        self.van = 0                                 # articulaciones
        for i in range(1, r.randrange(3, 8)):
            c = {"n": f"b{i}", "padre": r.randrange(max(0, i - 3), i), "libre": False, "j": [],
                 "pos": [round(r.uniform(-1, 1), 3) for _ in range(3)],
                 "rpy": [round(r.uniform(-3, 3), 3) for _ in range(3)] if r.random() < 0.7 else [0, 0, 0]}
            cuantas, bola = r.choice([0, 1, 1, 1]) if self.urdf else r.choice([0, 1, 1, 1, 2, 3]), r.random() < 0.06
            if not self.urdf:
                c["libre"] = c["padre"] == 0 and r.random() < 0.2
                c["n"] = c["n"] if i == 1 or r.random() < 0.92 else ""
            for _ in range(0 if c["libre"] else min(cuantas, 1) if bola else cuantas):
                c["j"].append(self.articulacion(r, "ball" if bola else r.choice(["hinge", "hinge", "slide"])))
            self.cuerpos.append(c)
        self.unas = {j["n"]: j for c in self.cuerpos for j in c["j"] if j["t"] != "ball" and j["n"]}

    def articulacion(self, r: random.Random, tipo: str) -> dict:
        self.van += 1
        n = f"j{self.van}"
        otras = [j["n"] for c in self.cuerpos for j in c["j"] if j["t"] != "ball"]
        if self.urdf and tipo != "ball" and otras and r.random() < 0.35:
            self.imita[n] = r.choice(otras), r.choice([1, 1, -1, 2]), r.choice([0, 0, 0.4])
        eje = r.choice([[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1], [round(r.gauss(0, 1), 3) for _ in range(3)]])
        return {"n": n if self.urdf or r.random() < 0.96 else "", "t": tipo, "eje": eje,
                "pos": [0, 0, 0] if self.urdf or r.random() < 0.6 else [round(r.uniform(-0.3, 0.3), 3) for _ in range(3)],
                "ref": 0 if self.urdf or r.random() < 0.8 else round(r.uniform(-1, 1), 3)}

    def gira_libre(self, n: str) -> bool:
        """¿Se mueve solo, él o el cuerpo sin nombre del que cuelga, sobre más de un eje? Y con nada más."""
        suyas: list[bool] = []
        c = next((c for c in self.cuerpos if c["n"] == n), None)
        while c is not None and c["padre"] is not None:
            suyas += [True] * c["libre"] + [j["t"] == "ball" for j in c["j"]]
            c = self.cuerpos[c["padre"]]
            if c["n"]:
                break
        return bool(suyas) and all(suyas)

    def mjcf(self) -> str:
        def nombre(n: str) -> str:
            return f'name="{n}" ' if n else ""

        def cuerpo(i: int) -> str:
            c, out = self.cuerpos[i], ""
            if i:
                out = f'<body {nombre(c["n"])}pos="{texto_de(c["pos"])}" euler="{texto_de(c["rpy"])}"><geom size=".3"/>'
                out += "<freejoint/>" * c["libre"]
                out += f'<site name="s{i}" pos=".1 .2 .3" euler=".3 0 0"/>' if c["n"] else ""
            for j in c["j"]:
                uno = f'axis="{texto_de(j["eje"])}" ref="{j["ref"]}" ' if j["t"] != "ball" else ""
                out += f'<joint {nombre(j["n"])}type="{j["t"]}" armature="1" {uno}pos="{texto_de(j["pos"])}"/>'
            out += "".join(cuerpo(h) for h, x in enumerate(self.cuerpos) if x["padre"] == i)
            return out + "</body>" * bool(i)

        return f'<mujoco><compiler angle="radian" eulerseq="XYZ"/><worldbody>{cuerpo(0)}</worldbody></mujoco>'

    def modelo(self) -> str:
        if not self.urdf:
            return self.mjcf()
        out = '<robot name="r"><link name="b0"/>'
        for i, c in enumerate(self.cuerpos[1:], 1):
            j = c["j"][0] if c["j"] else {"n": f"fija{i}", "t": "fixed"}
            out += (f'<link name="{c["n"]}"/><joint name="{j["n"]}" type="{TIPOS_URDF.get(j["t"], "fixed")}">'
                    f'<parent link="{self.cuerpos[c["padre"]]["n"]}"/><child link="{c["n"]}"/>'
                    f'<origin xyz="{texto_de(c["pos"])}" rpy="{texto_de(c["rpy"])}"/>')
            if j["n"] in self.unas:
                out += f'<axis xyz="{texto_de(j["eje"])}"/><limit lower="-1" upper="1" effort="1" velocity="1"/>'
            if j["n"] in self.imita:
                lider, por, mas = self.imita[j["n"]]
                out += f'<mimic joint="{lider}" multiplier="{por}" offset="{mas}"/>'
            out += "</joint>"
        return out + "</robot>"

    def posiciones(self, manda) -> dict[str, float]:
        """La de cada articulación, si `manda()` da la de las que no imitan a otra."""
        q: dict[str, float] = {}
        for n in self.unas:                          # (la imitada siempre está antes)
            lider, por, mas = self.imita.get(n, ("", 0, 0))
            q[n] = por * q[lider] + mas if lider else manda()
        return q


class Caso:
    def __init__(self, prueba: unittest.TestCase, semilla: int, carpeta: Path, cuenta: Counter) -> None:
        import mujoco

        self.prueba, self.r, self.cuenta = prueba, random.Random(semilla), cuenta
        self.robot = Robot(self.r)
        self.toml, modelo = carpeta / "robot.toml", carpeta / ("m.urdf" if self.robot.urdf else "m.xml")
        modelo.write_text(self.robot.modelo(), encoding="utf-8")
        self.inicio = f'[robot]\nname = "r"\nmodel = "{modelo.name}"\n\n[[node]]\nname = "n"\ncmd = "x"\n'
        self.m = mujoco.MjModel.from_xml_string(self.robot.mjcf())
        self.d = mujoco.MjData(self.m)
        self.padre = {f.name: f.parent for f in load_model(modelo).frames}
        self.grupo = [n for n in self.robot.unas if self.r.random() < 0.75 or semilla % 2]
        self.nuevos: list[str] = []

    def cargar(self, tablas):
        grupo = f'\n[[joints]]\nname = "g"\nstate = "/g"\nnames = {json.dumps(self.grupo)}\n' if self.grupo else ""
        self.toml.write_text(self.inicio + grupo + "".join(tablas), encoding="utf-8")
        return load_config(self.toml)

    def mujoco(self, q: dict[str, float]) -> dict[str, fm.Rigid]:
        """La postura de cada marco según MuJoCo. Lo que no es un número (libres, de bola, sin nombre), al azar."""
        import mujoco
        import numpy as np

        m, d, r = self.m, self.d, self.r
        for j in range(m.njnt):
            a, n = m.jnt_qposadr[j], {0: 7, 1: 4}.get(int(m.jnt_type[j]), 1)
            d.qpos[a:a + n] = q.get(m.joint(j).name, r.uniform(-1, 1)) if n == 1 else [r.gauss(0, 1) for _ in range(n)]
        mujoco.mj_kinematics(m, d)
        out = {}
        for uno, cuantos, pos, mat in ((m.body, m.nbody, d.xpos, d.xmat), (m.site, m.nsite, d.site_xpos, d.site_xmat)):
            for i in range(cuantos):
                giro = np.zeros(4)                   # w, x, y, z
                mujoco.mju_mat2Quat(giro, mat[i])
                out[uno(i).name] = fm.Rigid(tuple(map(float, pos[i])), tuple(map(float, np.roll(giro, -1))))
        out.pop("", None)
        if self.robot.urdf:
            out["b0"] = out.pop("world")
        return {n: p for n, p in out.items() if n in self.padre}

    def medir(self, cfg, q: dict[str, float]):
        """Cada marco del modelo visto desde otro, en /frames y en MuJoCo: (él, el otro, la distancia, los del camino). Sin los
        que nadie dice dónde están, ni los que un topic mueve respecto a un marco nuevo."""
        real, tree = self.mujoco(q), fm.Tree(frame_tree(cfg))
        aqui: dict[str, fm.Rigid] = {}

        def pose(n: str) -> fm.Rigid:
            if n not in aqui:
                f = tree.frames[n]
                if not f.parent:
                    aqui[n] = fm.IDENTITY
                elif f.kind == fm.TOPIC:             # trae la verdad: dónde está, visto desde su padre
                    llega = desde(real[f.parent], real[n]) if n in real and f.parent in real else fm.IDENTITY
                    aqui[n] = fm.compose(pose(f.parent), llega)
                else:
                    aqui[n] = fm.compose(pose(f.parent), fm.parent_from_frame(f, q.get(f.joint)))
            return aqui[n]

        def se_sabe(n: str) -> bool:
            f = tree.frames[n]
            return f.joint in self.grupo if f.kind == fm.JOINT else f.kind != fm.TOPIC or (n in real and f.parent in real)

        arriba = {n: [f.name for f in tree.ancestry(n)] for n in tree.frames if n in real}
        for i, a in enumerate(arriba):
            for b in list(arriba)[:i]:
                camino = [x for x in arriba[a] if x not in arriba[b]] + [x for x in arriba[b] if x not in arriba[a]]
                if arriba[a][-1] == arriba[b][-1] and all(map(se_sabe, camino)):
                    yield a, b, distancia(desde(pose(b), pose(a)), desde(real[b], real[a])), camino

    def revisar(self, cfg, tol: float) -> set[str]:
        """Los marcos de los que se avisa que no son como en el modelo. Falla si falta uno, o si sobra."""
        dichos = {m[1]: a for a in cfg.frame_detail.full if (m := re.match(
            r"robot\.toml:\d+: el marco '([^']+)' (?:ya no se mueve|no queda donde|dice joint)", a))}
        a_mano = {f.name for f in cfg.frames if "de tu robot.toml" in f.taken}
        quietos = {f.name for f in cfg.frames if f.kind == "fixed" and f.override and len(f.written) == 2 and
                   self.robot.gira_libre(f.name)}    # de bola o libre, y robot.toml dijo completo que no se mueve
        en_cero = {(a, b): e for a, b, e, _ in self.medir(cfg, self.robot.posiciones(float))}
        falsos, vistos = set(), set()
        for _ in range(3):
            for a, b, e, camino in self.medir(cfg, self.robot.posiciones(lambda: self.r.uniform(-1.5, 1.5))):
                self.cuenta["medidos"] += 1
                vistos.update(camino)
                if e > EXACTO:
                    falsos.update(camino)
                escrito = en_cero[a, b] > EXACTO and not a_mano.isdisjoint(camino)       # otro xyz u otro giro, a propósito
                if e > tol and not escrito and dichos.keys().isdisjoint(camino) and quietos.isdisjoint(camino):
                    self.prueba.fail(f"falso y callado: {a} visto desde {b}, a {e:.3g} de MuJoCo; pasa por {camino}\n" +
                                     self.toml.read_text(encoding="utf-8"))
        for n in dichos.keys() & vistos:
            self.prueba.assertIn(n, falsos, f"aviso falso: {dichos[n]}\n{self.toml.read_text(encoding='utf-8')}")
        return set(dichos)

    def corregir(self, cfg) -> tuple[str, list[str]]:
        """(un marco del modelo, los [[frame]] que lo corrigen)."""
        r, real = self.r, self.mujoco(dict.fromkeys(self.robot.unas, 0.0))
        n = r.choice(list(self.padre))
        otros = [x for x in (*self.padre, *self.nuevos) if x != n]
        padre = self.padre[n] if self.padre[n] and r.random() < 0.7 else r.choice(otros)
        campos: dict = {"name": n, "parent": padre}
        if r.random() < 0.75:
            campos["override"] = True
        tipo = r.choice(["fijo", "joint", "joint", "topic"])
        if tipo == "topic":
            return n, [tabla(**campos, topic=f"/{n}")]
        medio = []
        if r.random() < 0.15:                        # por un marco nuevo
            self.nuevos.append(f"n{len(self.nuevos)}")
            medio = [tabla(name=self.nuevos[-1], parent=padre, xyz=[0.1, 0, 0])]
            campos["parent"] = self.nuevos[-1]
        # Los números del modelo, a veces redondeados y a veces mal, o ninguno
        donde = desde(real.get(padre, fm.IDENTITY), real.get(n, fm.IDENTITY))
        if medio:
            donde = fm.compose(fm.Rigid((-0.1, 0.0, 0.0)), donde)
        cifras, mal = r.choice([12, 12, 4]), 0.2 * (r.random() < 0.08)
        if r.random() < 0.6:
            campos["xyz"] = [round(v, cifras) + mal for v in donde.translation]
        if r.random() < 0.6:
            campos["quat"] = [round(v, cifras) for v in donde.rotation]
        if tipo == "joint" and self.grupo:
            suyas = [j["n"] for c in self.robot.cuerpos if c["n"] == n for j in c["j"]]
            suyas += [self.robot.imita[j][0] for j in suyas if j in self.robot.imita]
            suyas = [j for j in suyas if j in self.grupo]
            j = r.choice(suyas if suyas and r.random() < 0.85 else self.grupo)
            campos["joint"] = j
            if j not in suyas or r.random() < 0.4:
                campos["axis"] = self.robot.unas[j]["eje"] if any(self.robot.unas[j]["eje"]) else [0, 0, 1]
        return n, [*medio, tabla(**campos)]

    def correr(self) -> None:
        r, cuenta = self.r, self.cuenta
        cfg, tablas, puestos = self.cargar([]), [], set()
        self.prueba.assertEqual(self.revisar(cfg, EXACTO), set())
        exactas = cfg.frame_detail.tables
        faltan = {n for n in re.findall(r"Primero declara '([^']+)'", exactas) if f'name = "{n}"' not in exactas}
        if exactas and not faltan and r.random() < 0.5:                  # las que dice agmen frame list, tal cual
            suyas = re.findall(r'joint = "([^"]+)"', exactas)
            self.grupo += [j for j in suyas if j not in self.grupo]
            tablas, puestos = ["\n" + exactas], set(re.findall(r'name = "([^"]+)"', exactas))
            cfg = self.cargar(tablas)
            self.prueba.assertEqual(self.revisar(cfg, EXACTO), set())
            cuenta["tablas exactas"] += 1
            if r.random() < 0.6:                                         # y con las articulaciones en otro orden
                r.shuffle(suyas)
                otras = [re.sub(r'joint = "[^"]+"', lambda _: f'joint = "{suyas.pop()}"', tablas[0])]
                try:
                    otra = self.cargar(otras)
                except ConfigError:
                    cuenta["revueltas, error"] += 1
                else:
                    self.revisar(otra, EXACTO)
            self.nuevos += [n for n in puestos if n not in self.padre]
        if r.random() < 0.4:
            self.nuevos.append("odom")
            tablas.append(tabla(name="odom"))
        for _ in range(r.randrange(1, 6)):
            nuevos = list(self.nuevos)
            n, suyas = self.corregir(cfg)
            if n in puestos:
                self.nuevos = nuevos
                continue
            try:
                cfg = self.cargar([*tablas, *suyas])
            except ConfigError as e:
                self.nuevos = nuevos
                cuenta["errores"] += 1
                if "no queda donde" in str(e):                           # ¿de verdad no?
                    otra = self.cargar([*tablas, *suyas, "override = true\n"])
                    medidos = [x for _ in range(3) for x in self.medir(otra, self.robot.posiciones(lambda: r.uniform(-1.5, 1.5)))]
                    self.prueba.assertTrue(any(e > EXACTO and n in camino for _, _, e, camino in medidos), f"error falso: {e}")
                    cuenta["errores de postura"] += 1
                continue
            tablas += suyas
            puestos.add(n)
            cuenta["correcciones"] += 1
            cuenta["con aviso"] += bool(self.revisar(cfg, A_MANO))


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "falta el paquete mujoco (pip install mujoco)")
class TestAlAzar(unittest.TestCase):
    def test_ningun_marco_falso_y_callado(self):
        desde_, hasta = map(int, os.environ.get("AGMEN_AZAR", "0:400").split(":"))
        cuenta: Counter = Counter()
        for semilla in (*DIFICILES, *range(desde_, hasta)):
            with self.subTest(semilla=semilla), tempfile.TemporaryDirectory() as carpeta:
                Caso(self, semilla, Path(carpeta), cuenta).correr()
        if hasta - desde_ >= 400:                    # que de verdad se esté probando algo
            for que in ("medidos", "tablas exactas", "revueltas, error", "correcciones", "con aviso", "errores de postura"):
                self.assertTrue(cuenta[que], (que, cuenta))
        if "AGMEN_AZAR" in os.environ:
            print(dict(cuenta), file=sys.stderr)


if __name__ == "__main__":
    unittest.main()
