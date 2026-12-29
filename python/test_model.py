"""Pruebas de agmen.model: los marcos que salen de un URDF o de un MJCF (RFC 0013 §3.6, D18).

El juez es MuJoCo: con ángulos al azar, componer los marcos tiene que dar lo mismo que su mj_kinematics.
La cuenta de esta prueba va con matrices, aparte de la del módulo (que usa cuaterniones). Las que piden MuJoCo
se saltan si no está (pip install mujoco), y la de la imagen, si además esta máquina no dibuja sin ventana.

    python -m unittest discover -s python -p test_model.py
"""

import importlib.util
import math
import os
import random
import re
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from agmen import frames_config
from agmen._shell import shell_command
from agmen.model import ModelError, _quiet, load_model

RAIZ = Path(__file__).resolve().parent.parent
ROBOT_XML = RAIZ / "examples" / "sim" / "robot.xml"
HAY_MUJOCO = importlib.util.find_spec("mujoco") is not None
SIN_MUJOCO = "falta MuJoCo: pip install mujoco (o pip install agmen[sim])"
TOL = 1e-9
con_mujoco = unittest.skipUnless(HAY_MUJOCO, SIN_MUJOCO)


# Dibuja lo que ve la cámara "ojo" y dice dónde quedó lo rojo. En un proceso aparte: si esta máquina no puede dibujar, un
# segundo intento en el mismo proceso (el de test_sim.py) aborta Python con MuJoCo 4.2.
DIBUJAR = """
import importlib.util, sys
spec = importlib.util.spec_from_file_location("fisica", sys.argv[1])
fisica = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fisica)
fisica.elegir_gl()                       # antes de importar mujoco
import mujoco, numpy
m = mujoco.MjModel.from_xml_path(sys.argv[2])
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
dibujo = mujoco.Renderer(m, 240, 320)
print("abrio", flush=True)
dibujo.update_scene(d, camera="ojo")
img = dibujo.render().astype(int)
filas, columnas = numpy.nonzero(img[..., 0] > img[..., 1] + img[..., 2] + 40)
print(len(filas), columnas.mean() + 0.5, filas.mean() + 0.5, flush=True)
"""


# ---------------------------------------------------------------------------
# La cuenta de referencia, con matrices

def por(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mover(t, r, p):
    return [t[i] + sum(r[i][k] * p[k] for k in range(3)) for i in range(3)]


def matriz(q):
    """Cuaternión x, y, z, w → matriz."""
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def giro(eje, ang):
    """Rodrigues: el giro de `ang` radianes sobre `eje` (que mide 1)."""
    x, y, z = eje
    c, s, k = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    return [[c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k]]


def componer(modelo, q, puestos=None):
    """{marco: (posición, matriz)} en la raíz. `q`: articulación → posición. `puestos`: marco → su pose en la raíz
    (los libres, que en un robot llegan por un topic)."""
    out = {}
    for f in modelo.frames:
        if puestos and f.name in puestos:
            out[f.name] = puestos[f.name]
            continue
        if f.kind == "unsupported":
            continue
        if f.parent and f.parent not in out:
            assert any(g.name == f.parent for g in modelo.frames), f"{f.name}: su padre no está"
            continue                                          # cuelga de uno que no se sabe dónde está
        t, r = out[f.parent] if f.parent else ([0.0] * 3, matriz((0, 0, 0, 1)))
        t, r = mover(t, r, f.translation), por(r, matriz(f.rotation))
        if f.kind == "joint" and f.joint_type == "revolute":
            r = por(r, giro(f.axis, q[f.joint]))
        elif f.kind == "joint":
            t = mover(t, r, [a * q[f.joint] for a in f.axis])
        out[f.name] = t, r
    return out


def distancia(a, b):
    """Lo que más difieren dos poses (metros, o elementos de la matriz)."""
    return max([abs(x - y) for x, y in zip(a[0], b[0])] + [abs(a[1][i][j] - b[1][i][j]) for i in range(3) for j in range(3)])


def marcos(modelo):
    return {f.name: f for f in modelo.frames}


# ---------------------------------------------------------------------------
# Los modelos

# Un brazo sobre una base fija al mundo, escrito dos veces. Los giros no son simétricos a propósito.
BRAZO_URDF = """<?xml version="1.0"?>
<!-- un comentario antes de la raíz -->
<robot name="brazo" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <mujoco><compiler fusestatic="false"/></mujoco>
  <link name="world"/>
  <!-- los hijos van antes que los padres: el orden del archivo no importa -->
  <link name="mano">INERCIA</link>
  <link name="brazo">INERCIA</link>
  <link name="antebrazo">INERCIA</link>
  <link name="base">INERCIA</link>
  <link name="ojo"/>
  <joint name="codo" type="continuous">
    <parent link="brazo"/><child link="antebrazo"/>
    <origin xyz="0.1 -0.02 0.3" rpy="0.4 -0.7 1.1"/><axis xyz="1 2 -2"/>
  </joint>
  <joint name="fija" type="fixed"><parent link="world"/><child link="base"/><origin xyz="1 2 0.5" rpy="0 0 0.9"/></joint>
  <joint name="hombro" type="revolute">
    <parent link="base"/><child link="brazo"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="riel" type="prismatic">
    <parent link="antebrazo"/><child link="mano"/>
    <origin xyz="0.05 0 0" rpy="-1.2 0.3 0.2"/><axis xyz="0 -3 4"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="monte" type="fixed"><parent link="mano"/><child link="ojo"/><origin rpy="1.5 0 -0.3"/></joint>
</robot>
""".replace("INERCIA", '<inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>')

# eulerseq="XYZ" = los ejes fijos del padre, en el orden x, y, z: el rpy de URDF. Con mallas que no están.
BRAZO_MJCF = """<mujoco>
  <compiler angle="radian" eulerseq="XYZ" fusestatic="true"/>
  <asset><mesh name="m" file="no_esta.stl"/><texture name="t" type="2d" file="no_esta.png"/><material name="q" texture="t"/>
    <hfield name="h" file="no_esta.png" size="1 1 1 1"/></asset>
  <default><geom material="q" type="mesh" mesh="m"/><site material="q"/>
    <default class="riel"><joint type="slide" axis="0 -3 4"/></default></default>
  <worldbody>
    <body name="base" pos="1 2 0.5" euler="0 0 0.9"><geom name="g"/>
      <body name="brazo" pos="0 0 0.2"><geom/><joint name="hombro" axis="0 0 1" range="-1 1"/>
        <body name="antebrazo" pos="0.1 -0.02 0.3" euler="0.4 -0.7 1.1"><geom/><joint name="codo" axis="1 2 -2"/>
          <body name="mano" pos="0.05 0 0" euler="-1.2 0.3 0.2"><geom/><joint name="riel" class="riel"/>
            <site name="ojo" euler="1.5 0 -0.3"/>
          </body></body></body></body>
  </worldbody>
  <actuator><position joint="codo" kp="3"/></actuator>
  <sensor><framepos objtype="geom" objname="g"/><accelerometer site="ojo"/></sensor>
  <contact><exclude body1="base" body2="mano"/></contact>
  <keyframe><key qpos="0.1 0.2 0.3"/></keyframe>
</mujoco>"""

# Lo que MuJoCo permite y se representa bien: cada forma de escribir un giro, defaults, grados, childclass, ref, pos
# de la articulación sobre su eje, <frame>, cuerpos fijos sin nombre, un cuerpo libre y cámaras de todas partes.
DIFICIL_MJCF = """<mujoco><compiler angle="degree"/>
  <default><joint axis="0 1 0" ref="25"/><camera fovy="50"/>
    <default class="pata"><joint axis="1 1 0" pos="0.2 0.2 0"/><geom size="0.1"/><site pos="0.01 0.02 0.03"/></default></default>
  <worldbody>
    <camera name="techo" pos="0 0 3" zaxis="0.1 0.2 1"/>
    <body name="tronco" pos="0 0 1" quat="1 2 3 4"><freejoint name="raiz"/><geom size="0.1"/>
      <camera name="ojos" pos="0.1 0 0.05" xyaxes="0 -1 0 0.3 0 1"/>
      <body name="cadera" pos="0.1 0.2 0" axisangle="1 2 3 40" childclass="pata"><joint name="cadera"/><geom/>
        <site name="tornillo"/>
        <frame pos="0 0 -0.1" euler="10 20 30">
          <body name="muslo" pos="0 0 -0.2" xyaxes="0 1 0 -1 0 0"><joint name="rodilla" ref="-70"/><geom/>
            <body pos="0.3 0 0" euler="0 50 0"><geom/>
              <body pos="0 0.1 0" euler="60 0 0"><geom/>
                <body name="pie" pos="0 0 -0.3" zaxis="1 1 1"><joint name="tobillo" type="slide" ref="0.4" axis="1 0 2"/><geom/>
                  <camera name="pie_cam" euler="10 -20 70"/><site name="suela" euler="0 45 10"/></body>
                <site name="hueso" class="main" fromto="0 0 0 0.1 0.2 0.3" type="capsule" size="0.01"/>
              </body></body></body></frame></body>
      <body name="rueda" pos="0 -0.2 0"><joint name="rueda" axis="0 1 0" pos="0 0.07 0" ref="0"/><geom size="0.1"/></body>
    </body>
    <body name="caja" pos="3 0 0"><joint name="caja" type="slide" axis="0 0 1" pos="1 2 3" ref="0"/><geom size="0.1"/></body>
    <body name="marca" mocap="true" pos="0 5 0"/>
  </worldbody></mujoco>"""


class Base(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.azar = random.Random(13)

    def archivo(self, texto, nombre="robot.xml"):
        p = self.dir / nombre
        p.write_bytes(texto if isinstance(texto, bytes) else texto.encode("utf-8"))
        return p

    def leer(self, texto, nombre="robot.xml"):
        return load_model(self.archivo(texto, nombre))

    def falla(self, texto, *partes, linea=None, nombre="robot.urdf"):
        """El modelo se rechaza y el error dice el archivo, cada una de `partes` y, si se da, la línea."""
        with self.assertRaises(ModelError) as c:
            self.leer(texto, nombre)
        e = c.exception
        for parte in (nombre, *partes):
            self.assertIn(parte, str(e))
        self.assertTrue(e.fix, str(e))
        if linea is not None:
            self.assertEqual(e.line, linea, str(e))
            self.assertIn(f"{nombre}:{linea}: ", str(e))
        return e

    def problema(self, modelo, nombre, *partes):
        """El marco sale "unsupported" con ese problema, sin una pose que se pueda usar, y check() lo dice."""
        f = marcos(modelo)[nombre]
        self.assertEqual(f.kind, "unsupported", f)
        self.assertTrue(all(map(math.isnan, f.translation + f.rotation)))
        self.assertIsNone(f.axis)
        for parte in partes:
            self.assertIn(parte, f.problem)
        with self.assertRaises(ModelError) as c:
            modelo.check(replaced={g.name for g in modelo.frames} - {nombre})
        self.assertIn(f.problem[1:], str(c.exception))
        self.assertIn(f.where, str(c.exception))
        return f

    def orden(self, modelo):
        vistos = {""}
        for f in modelo.frames:
            self.assertIn(f.parent, vistos, f"{f.name} sale antes que su padre")
            self.assertNotIn(f.name, vistos, "un marco repetido")
            vistos.add(f.name)

    def contra_mujoco(self, modelo, mj, m, imitan=None, veces=25, faltan=()):
        """Compone los marcos con posiciones al azar y los compara, uno por uno, con mj_kinematics.
        `imitan`: articulación → cómo sale su posición de las demás (el mimic de un URDF, que MuJoCo no hace)."""
        self.orden(modelo)
        d = mj.MjData(m)
        comparados = set()
        for _ in range(veces):
            q = {}
            for j in range(m.njnt):
                a = m.jnt_qposadr[j]
                if m.jnt_type[j] in (mj.mjtJoint.mjJNT_FREE, mj.mjtJoint.mjJNT_BALL):
                    if m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
                        d.qpos[a:a + 3] = [self.azar.uniform(-5, 5) for _ in range(3)]
                        a += 3
                    d.qpos[a:a + 4] = [self.azar.gauss(0, 1) for _ in range(4)]
                else:
                    q[m.joint(j).name] = self.azar.uniform(-4, 4)
            for nombre, f in (imitan or {}).items():
                q[nombre] = f(q)
            for nombre, v in q.items():
                if nombre:
                    d.joint(nombre).qpos[0] = v
            for i in range(m.nmocap):
                d.mocap_pos[i] = [self.azar.uniform(-5, 5) for _ in range(3)]
                d.mocap_quat[i] = [self.azar.gauss(0, 1) for _ in range(4)]
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            mj.mj_camlight(m, d)
            real = {}
            for i in range(m.nsite):
                real[m.site(i).name] = d.site_xpos[i].tolist(), d.site_xmat[i].reshape(3, 3).tolist()
            for i in range(m.ncam):
                r = d.cam_xmat[i].reshape(3, 3).tolist()
                # la cámara de MuJoCo mira hacia −z, con x a la derecha e y arriba; la nuestra, x al frente e y a la izquierda
                real[m.cam(i).name] = d.cam_xpos[i].tolist(), [[-f[2], -f[0], f[1]] for f in r]
                # x igual, y y z al revés: la imagen va hacia donde mira la cámara
                real[m.cam(i).name + "_optical"] = d.cam_xpos[i].tolist(), [[f[0], -f[1], -f[2]] for f in r]
            for i in range(m.nbody):
                w, x, y, z = d.xquat[i].tolist()
                real[m.body(i).name] = d.xpos[i].tolist(), matriz((x, y, z, w))
            libres = {f.name: real[f.name] for f in modelo.frames if f.kind == "free"}
            nuestro = componer(modelo, q, libres)
            for nombre, pose in nuestro.items():
                if nombre in real:
                    self.assertLess(distancia(pose, real[nombre]), TOL, f"el marco {nombre}, con {q}")
                    comparados.add(nombre)
        self.assertEqual({f.name for f in modelo.frames} - comparados, set(faltan), "marcos que no se compararon")

    def mujoco(self, ruta):
        import mujoco
        return mujoco, mujoco.MjModel.from_xml_path(str(ruta))


def solo_cinematica(texto):
    """El mismo MJCF sin mallas ni texturas: lo que MuJoCo solo, sin agmen.model, puede compilar aquí."""
    texto = re.sub(r"<asset>.*?</asset>", "", texto, flags=re.S)
    return texto.replace('material="q" type="mesh" mesh="m"', 'size="0.1"').replace('<site material="q"/>', "").replace(
        'fusestatic="true"', "")


class TestURDF(Base):
    def test_brazo(self):
        m = self.leer(BRAZO_URDF)                       # con extensión .xml: manda el contenido
        self.assertEqual(m.format, "urdf")
        self.assertEqual([f.name for f in m.frames], ["world", "base", "brazo", "antebrazo", "mano", "ojo"])
        self.assertEqual(m.joints, ("hombro", "codo", "riel"))
        self.assertEqual(m.notes, ())
        m.check()
        f = marcos(m)
        self.assertEqual((f["world"].kind, f["world"].parent), ("fixed", ""))
        self.assertEqual((f["base"].kind, f["base"].parent, f["base"].axis), ("fixed", "world", None))
        codo = f["antebrazo"]
        self.assertEqual((codo.kind, codo.joint, codo.joint_type, codo.parent), ("joint", "codo", "revolute", "brazo"))
        self.assertAlmostEqual(math.hypot(*codo.axis), 1, places=15)
        for a, b in zip(codo.axis, (1 / 3, 2 / 3, -2 / 3)):
            self.assertAlmostEqual(a, b, places=15)
        self.assertEqual(codo.translation, (0.1, -0.02, 0.3))
        self.assertEqual(f["mano"].joint_type, "prismatic")
        self.assertTrue(codo.where.endswith("robot.xml:12"), codo.where)
        self.assertEqual(BRAZO_URDF.splitlines()[codo.line - 1].strip(), '<joint name="codo" type="continuous">')

    def test_rpy_es_sobre_ejes_fijos(self):
        """rpy = primero x, luego y, luego z, sobre los ejes del padre (REP-103 y URDF): R = Rz·Ry·Rx."""
        t, r = componer(self.leer(BRAZO_URDF), {"hombro": 0, "codo": 0, "riel": 0})["brazo"]
        r2 = por(r, por(giro((0, 0, 1), 1.1), por(giro((0, 1, 0), -0.7), giro((1, 0, 0), 0.4))))
        nuestro = componer(self.leer(BRAZO_URDF), {"hombro": 0, "codo": 0, "riel": 0})["antebrazo"]
        self.assertLess(distancia((mover(t, r, (0.1, -0.02, 0.3)), r2), nuestro), 1e-15)

    @con_mujoco
    def test_brazo_contra_mujoco(self):
        """MuJoCo también lee URDF: el mismo archivo, dos lectores."""
        ruta = self.archivo(BRAZO_URDF, "robot.urdf")
        self.contra_mujoco(load_model(ruta), *self.mujoco(ruta))

    @con_mujoco
    def test_el_mismo_robot_en_los_dos(self):
        """El mismo robot en URDF y en MJCF da los mismos marcos (y las mismas articulaciones)."""
        u, x = self.leer(BRAZO_URDF, "a.urdf"), self.leer(BRAZO_MJCF, "a.xml")
        self.assertEqual((u.format, x.format), ("urdf", "mjcf"))
        self.assertEqual(u.joints, x.joints)
        self.assertEqual([f.name for f in u.frames], [f.name for f in x.frames])
        for a, b in zip(u.frames, x.frames):
            self.assertEqual((a.parent, a.kind, a.joint, a.joint_type), (b.parent, b.kind, b.joint, b.joint_type))
            for p, q in ((a.translation, b.translation), (a.rotation, b.rotation), (a.axis or (), b.axis or ())):
                self.assertEqual(len(p), len(q))
                self.assertLess(max(map(lambda c, d: abs(c - d), p, q), default=0), 1e-12, a.name)

    def urdf(self, articulacion, links="ab", antes=""):
        return (f'<robot name="r">{antes}\n' + "".join(f'<link name="{x}"/>' for x in links) + f"\n{articulacion}\n</robot>")

    def junta(self, resto="", tipo="revolute", nombre="j", padre="a", hijo="b"):
        return f'<joint name="{nombre}" type="{tipo}"><parent link="{padre}"/><child link="{hijo}"/>{resto}</joint>'

    def test_por_defecto(self):
        """Sin <origin> es la identidad, y sin <axis>, el eje es x."""
        b = marcos(self.leer(self.urdf(self.junta())))["b"]
        self.assertEqual((b.translation, b.rotation, b.axis), ((0, 0, 0), (0, 0, 0, 1), (1, 0, 0)))

    def test_quat_xyzw(self):
        """El quat_xyzw de los URDF nuevos: ignorarlo dejaría el marco sin girar."""
        b = marcos(self.leer(self.urdf(self.junta('<origin quat_xyzw="0.5 -0.5 0.5 0.5"/>'))))["b"]
        self.assertEqual(b.rotation, (0.5, -0.5, 0.5, 0.5))
        self.falla(self.urdf(self.junta('<origin quat_xyzw="0 0 0 2"/>')), "mide 2", linea=3)
        self.falla(self.urdf(self.junta('<origin rpy="0 0 0" quat_xyzw="0 0 0 1"/>')), "rpy y quat_xyzw", linea=3)

    def test_floating(self):
        m = self.leer(self.urdf(self.junta('<origin xyz="0 0 1"/>', "floating")))
        b = marcos(m)["b"]
        self.assertEqual((b.kind, b.joint, b.axis, b.translation), ("free", "", None, (0, 0, 1)))
        self.assertEqual(m.joints, ())
        m.check()

    def test_planar(self):
        """Planar no cabe en un eje, pero lo demás se lee igual; con un [[frame]] explícito, check() pasa."""
        m = self.leer(self.urdf(self.junta(tipo="planar") + "\n" + self.junta(nombre="k", padre="b", hijo="c"), "abc"))
        f = self.problema(m, "b", "planar", "[[frame]]", 'name = "b"')
        self.assertEqual(f.line, 3)
        self.assertEqual((marcos(m)["c"].kind, marcos(m)["c"].parent, m.joints), ("joint", "b", ("k",)))
        with self.assertRaises(ModelError):
            m.check()
        m.check(replaced=["b"])

    @con_mujoco
    def test_mimic_contra_mujoco(self):
        """Un dedo que imita al otro: igual o al revés, con offset. MuJoCo no imita, así que se le da la posición."""
        texto = BRAZO_URDF.replace('<limit lower="-1" upper="1" effort="1" velocity="1"/>\n  </joint>\n  <joint name="monte"',
                                   '<mimic joint="codo" multiplier="-1" offset="0.3"/>'
                                   '<limit lower="-1" upper="1" effort="1" velocity="1"/>\n  </joint>\n  <joint name="monte"')
        texto = texto.replace('<axis xyz="0 0 1"/>', '<axis xyz="0 0 1"/><mimic joint="codo" offset="-1.5"/>')
        self.assertEqual(texto.count("<mimic"), 2)
        ruta = self.archivo(texto, "robot.urdf")
        m = load_model(ruta)
        self.assertEqual((marcos(m)["mano"].joint, marcos(m)["mano"].joint_type), ("codo", "prismatic"))
        self.assertEqual(marcos(m)["brazo"].joint, "codo")
        self.contra_mujoco(m, *self.mujoco(ruta), imitan={"riel": lambda q: -q["codo"] + 0.3, "hombro": lambda q: q["codo"] - 1.5})

    def test_mimic_que_no_cabe(self):
        lider = self.junta() + "\n"
        for resto, tipo, parte in (('<mimic joint="j" multiplier="0.5"/>', "revolute", "multiplier = 0.5"),
                                   ('<mimic joint="j" multiplier="0"/>', "revolute", "multiplier = 0"),
                                   ('<mimic joint="k"/>', "revolute", "a su vez imita")):
            with self.subTest(resto):
                m = self.leer(self.urdf(lider + self.junta(resto, tipo, "k", "b", "c"), "abc"))
                self.problema(m, "c", "mimic", parte, "[[frame]]")
        m = self.leer(self.urdf(self.junta(tipo="fixed") + self.junta('<mimic joint="j"/>', nombre="k", padre="b", hijo="c"), "abc"))
        self.problema(m, "c", "no se mueve sobre un solo eje")
        self.falla(self.urdf(lider + self.junta('<mimic joint="jj"/>', nombre="k", padre="b", hijo="c"), "abc"),
                   "'jj'", "¿Quisiste decir 'j'?", linea=4)

    def test_xacro(self):
        e = self.falla(BRAZO_URDF, "pip install xacro", nombre="robot.urdf.xacro")
        entra, sale = (frames_config.short_path(os.path.join(os.path.dirname(e.file), x)) for x in ("robot.urdf.xacro",
                                                                                                    "robot.urdf"))
        self.assertIn(f"Conviértelo con: {shell_command('xacro', entra, '-o', sale)}   (viene", str(e))    # con su carpeta
        self.assertEqual(e.line, 0)
        self.falla('<robot xmlns:xacro="http://www.ros.org/wiki/xacro">\n<xacro:macro name="pata"/></robot>', "es un xacro",
                   "Conviértelo con: xacro", linea=2)
        self.falla(self.urdf(self.junta('<origin xyz="${largo} 0 0"/>')), "es un xacro", linea=3)
        self.falla('<robot><link name="$(arg p)base"/></robot>', "es un xacro", linea=1)
        # muchos URDF ya convertidos conservan el xmlns:xacro: esos sí valen (BRAZO_URDF lo trae)

    def test_errores_con_su_linea(self):
        j = self.junta
        for texto, partes, linea in (
                (self.urdf(j(padre="x")), ("'j'", "parent = 'x'", "no es ningún <link>"), 3),
                (self.urdf(j(padre="bas"), ("base", "b")), ("¿Quisiste decir 'base'?",), 3),
                (self.urdf(j() + "\n" + j(nombre="j", padre="b", hijo="c"), "abc"), ("'j' está dos veces", "línea 3"), 4),
                (self.urdf("", "aa"), ("'a' está dos veces",), 2),
                (self.urdf(j(hijo="c") + "\n" + j(nombre="k", padre="b", hijo="c"), "abc"),
                 ("'c' cuelga de dos articulaciones", "'j' (línea 3)", "'k'"), 4),
                (self.urdf(j(), "abc"), ("2 piezas que no cuelgan de ninguna", "'a', 'c'", "una sola raíz"), 2),
                (self.urdf(j() + j(nombre="k", padre="b", hijo="a")), ("'a', 'b'", "ciclo"), 3),
                (self.urdf(j(nombre="x", padre="b", hijo="c") + j(nombre="k", padre="c", hijo="b"), "abc"), ("ciclo",), 3),
                (self.urdf(j(tipo="revolut")), ("type = 'revolut'", "¿Quisiste decir 'revolute'?"), 3),
                (self.urdf('<joint name="j"><parent link="a"/><child link="b"/></joint>'), ("no tiene type",), 3),
                (self.urdf('<joint name="j" type="fixed"><parent link="a"/></joint>'), ("<child link",), 3),
                (self.urdf(j().replace('name="j"', "")), ("un <joint> no tiene name",), 3),
                (self.urdf(j('<axis xyz="0 0 0"/>')), ("mide 0",), 3),
                (self.urdf(j("<axis/>")), ("<axis>", "no tiene xyz"), 3),
                (self.urdf(j('<axis xyz="1 0 0"/><axis xyz="0 1 0"/>')), ("dos <axis>",), 3),
                (self.urdf(j('<origin xyz="1 2"/>')), ("xyz = '1 2'", "no son 3 números"), 3),
                (self.urdf(j('<origin xyz="1 2 nan"/>')), ("no son 3 números",), 3),
                (self.urdf(j('<origin xyz="1 2 1e999"/>')), ("no son 3 números",), 3),
                (self.urdf(j('<origin xyz="1 2 1_0"/>')), ("no son 3 números",), 3),
                (self.urdf(j('<origin xyz="1,2,3"/>')), ("no son 3 números",), 3),
                (self.urdf(j('<origin rpy_deg="0 0 90"/>')), ("'rpy_deg'", "no es de URDF"), 3),
                (self.urdf(j('<mimic joint="j" multiplier="x"/>')), ("multiplier = 'x'", "no es un número"), 3),
                (self.urdf(j(padre="a/b"), ("a/b", "b")), ("'a/b'", "reservado", "'a_b'"), 2),
                ("<robot>\n</robot>", ("ningún <link>",), 1),
                ("<robot>\n<link name='a'>\n</robot>", ("mal escrito",), 3)):
            with self.subTest(texto):
                self.falla(texto, *partes, linea=linea)

    def test_numeros_enormes(self):
        """Lo que se desborda al hacer la cuenta: se escala, o es un error; nunca un eje 0 ni un inf."""
        b = marcos(self.leer(self.urdf(self.junta('<axis xyz="1.7e308 0 1.7e308"/>'))))["b"]
        self.assertLess(math.dist(b.axis, (math.sqrt(0.5), 0, math.sqrt(0.5))), 1e-15)
        self.falla(self.urdf(self.junta() + self.junta('<origin xyz="1e308 0 0"/><mimic joint="j" offset="1.7e308"/>', "prismatic",
                                                       "k", "b", "c"), "abc"), "'c'", "no es finito", linea=3)

    def test_nombres_como_en_robot_toml(self):
        for nombre, parte in (("  ", "está vacío"), ("a ", "empieza o termina con un espacio"), (" a", "empieza o termina con un espacio"),
                              ("a&#10;b", "que no se ve"), ("a&#x200b;", "que no se ve"), ("/", "'base_link'")):
            with self.subTest(nombre):
                e = self.falla(f'<robot>\n<link name="{nombre}"/></robot>', parte, linea=2)
                self.assertTrue(str(e).isprintable())
        self.assertEqual(self.leer('<robot><link name="mi pieza"/></robot>').frames[0].name, "mi pieza")

    def test_signo_de_la_rotacion(self):
        """q y −q son el mismo giro: sale siempre el mismo. En media vuelta w es ±6e-17, y no puede decidir él."""
        def q(origen):
            return marcos(self.leer(self.urdf(self.junta(f"<origin {origen}/>", "fixed"))))["b"].rotation

        for a, b in (('rpy="3.141592653589793 0 0"', 'rpy="-3.141592653589793 0 0"'),
                     ('rpy="0 3.141592653589793 0"', 'rpy="0 -3.141592653589793 0"'),
                     ('rpy="0 0 3.141592653589793"', 'rpy="0 0 -3.141592653589793"'),
                     ('quat_xyzw="0 -0.6 0.8 0"', 'quat_xyzw="0 0.6 -0.8 0"'),
                     ('quat_xyzw="0.6 0 0.8 1e-17"', 'quat_xyzw="0.6 0 0.8 -1e-17"'),
                     ('quat_xyzw="-0.6 0 0 -0.8"', 'quat_xyzw="0.6 0 0 0.8"')):
            with self.subTest(a):
                self.assertLess(math.dist(q(a), q(b)), 1e-15)
                self.assertGreater(next(c for c in (q(a)[3], *q(a)[:3]) if abs(c) > 1e-9), 0)

    def test_orden_de_los_hermanos(self):
        """Los hijos salen en el orden de sus <joint> en el archivo, y cada uno con los suyos antes que su hermano."""
        j = self.junta
        m = self.leer(self.urdf(j(nombre="2", hijo="c") + j(nombre="1", hijo="b") + j(nombre="4", padre="c", hijo="e")
                                + j(nombre="3", hijo="d"), "abcde"))
        self.assertEqual([f.name for f in m.frames], ["a", "c", "e", "b", "d"])
        self.assertEqual(m.joints, ("2", "4", "1", "3"))

    def test_sensor(self):
        """El <sensor> de un URDF no da marco, y se dice."""
        m = self.leer(self.urdf(self.junta(), antes='\n<sensor name="laser"><parent link="a"/></sensor>'))
        self.assertEqual(len(m.notes), 1)
        self.assertIn("robot.xml:2: los <sensor>", m.notes[0])

    def test_entidades(self):
        """Una bomba de entidades (mil millones de "lol") no cuelga ni llena la memoria; ni un archivo de fuera."""
        bomba = '<!DOCTYPE robot [<!ENTITY a0 "lol">' + "".join(
            f'<!ENTITY a{i} "{f"&a{i - 1};" * 10}">' for i in range(1, 10)) + ']>\n<robot><link name="&a9;"/></robot>'
        t0 = time.monotonic()
        self.falla(bomba, "<!DOCTYPE", linea=1)
        self.falla('<!DOCTYPE robot SYSTEM "http://127.0.0.1:1/x.dtd">\n<robot><link name="a"/></robot>', "<!DOCTYPE")
        self.assertLess(time.monotonic() - t0, 5)
        self.leer('<!DOCTYPE robot>\n<robot><link name="a"/></robot>')

    def test_cadena_larga(self):
        """5000 piezas en fila: sin recursión y rápido."""
        n = 5000
        t0 = time.monotonic()
        m = self.leer("<robot>" + "".join(f'<link name="l{i}"/>' for i in range(n)) + "".join(
            self.junta(nombre=f"j{i}", padre=f"l{i}", hijo=f"l{i + 1}") for i in range(n - 1)) + "</robot>")
        self.assertEqual((len(m.frames), m.frames[-1].name, len(m.joints)), (n, f"l{n - 1}", n - 1))
        self.assertLess(time.monotonic() - t0, 20)

    def test_no_carga_mujoco(self):
        """Un URDF se lee sin importar mujoco (ni nada que no sea la biblioteca estándar)."""
        ruta = self.archivo(BRAZO_URDF, "robot.urdf")
        r = subprocess.run([sys.executable, "-c", "import sys; from agmen.model import load_model; load_model(sys.argv[1]); "
                            "print([m for m in ('mujoco', 'numpy') if m in sys.modules])", str(ruta)], capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=60,
                           env={**os.environ, "PYTHONPATH": str(RAIZ / "python"), "AGMEN_BACKEND": "pure"})
        self.assertEqual((r.stdout.strip(), r.returncode), ("[]", 0), r.stderr)


class TestArchivo(Base):
    def test_no_es_un_modelo(self):
        self.falla("<sdf/>", "<sdf>", "<robot> (URDF) o <mujoco> (MJCF)")
        self.falla("hola", "no es un XML")
        self.falla(b"", "no es un XML")
        self.falla(bytes(range(256)) * 4, "no es un XML")
        self.falla("<!-- sin cerrar <robot>", "no es un XML")
        self.falla("<mujocoinclude/>", "pedazo de modelo", "<include file=")

    def test_no_se_puede_leer(self):
        with self.assertRaisesRegex(ModelError, r"nada\.urdf: el archivo del modelo no existe\. Revisa la ruta"):
            load_model(self.dir / "nada.urdf")
        with self.assertRaisesRegex(ModelError, r"no es un archivo normal \(es una carpeta\)"):
            load_model(self.dir)
        with self.assertRaisesRegex(ModelError, r"a\?b\.urdf: no se puede leer el modelo") as c:
            load_model(self.dir / "a\0b.urdf")
        self.assertNotIn("\0", str(c.exception))

    @unittest.skipUnless(hasattr(os, "mkfifo") and os.path.exists("/dev/zero"), "aquí no hay tuberías con nombre ni /dev/zero")
    def test_archivos_que_no_acaban(self):
        """Una tubería colgaría a quien la lee, y /dev/zero llenaría la memoria (también desde un <include>)."""
        os.mkfifo(self.dir / "tubo.urdf")
        for ruta in ("/dev/zero", self.dir / "tubo.urdf"):
            with self.assertRaisesRegex(ModelError, "no es un archivo normal"):
                load_model(ruta)
        if HAY_MUJOCO:
            # un include, un submodelo (y lo suyo), y una malla: MuJoCo también se quedaría esperando
            for d in ("d", "s/d"):
                (self.dir / d).mkdir(parents=True)
                os.mkfifo(self.dir / d / f"tubo_{d[0]}.stl")
            self.archivo('<mujoco><compiler meshdir="d"/><asset><mesh file="tubo_s.stl"/></asset></mujoco>', "s/sub.xml")
            for texto, tubo in (('<include file="tubo.urdf"/>', "tubo.urdf"),
                                ('<asset><model name="s" file="tubo.urdf"/></asset>', "tubo.urdf"),
                                ('<asset><model name="s" file="s/sub.xml"/></asset>', "tubo_s.stl"),
                                ('<asset><mesh file="d/tubo_d.stl"/></asset>', "tubo_d.stl"),
                                ('<compiler assetdir="d"/><asset><mesh name="m" file="tubo_d.stl"/></asset><worldbody><body name="b">'
                                 '<joint name="j" axis="0 0 0"/><geom type="mesh" mesh="m"/></body></worldbody>', "tubo_d.stl")):
                with self.subTest(texto), self.assertRaisesRegex(ModelError, re.escape(tubo) + "', que no es un archivo normal"):
                    self.leer(f"<mujoco>{texto}</mujoco>")

    def test_tope_de_tamano(self):
        with mock.patch("agmen.model._MAX_BYTES", 1 << 20):
            self.leer(b'<robot><link name="a"/></robot>'.ljust(1 << 20))
            self.falla(b'<robot><link name="a"/></robot>'.ljust((1 << 20) + 1), "mide más de 1 MB")

    def test_codificaciones(self):
        for cod in ("utf-8-sig", "utf-16"):
            m = self.leer('<robot><link name="muñeca"/></robot>'.encode(cod))
            self.assertEqual(m.frames[0].name, "muñeca")

    def test_sin_mujoco(self):
        """Sin el paquete mujoco, un MJCF dice cómo instalarlo; si está roto, dice eso y no "instálalo"."""
        ruta = self.archivo("<mujoco/>")
        with mock.patch.dict(sys.modules, {"mujoco": None}):
            with self.assertRaises(ModelError) as c:
                load_model(ruta)
        self.assertIn('pip install "agmen[sim]"', str(c.exception))
        (self.dir / "falso").mkdir()
        (self.dir / "falso" / "mujoco.py").write_text("raise RuntimeError('invalid value for MUJOCO_GL')", encoding="utf-8")
        r = subprocess.run([sys.executable, "-c", "import sys; from agmen.model import load_model, ModelError\n"
                            "try: load_model(sys.argv[1])\nexcept ModelError as e: print(ascii(str(e)))", str(ruta)],
                           capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60,
                           env={**os.environ, "PYTHONPATH": os.pathsep.join([str(self.dir / "falso"), str(RAIZ / "python")])})
        self.assertIn("no carga (RuntimeError: invalid value for MUJOCO_GL)", r.stdout, r.stderr)


@con_mujoco
class TestMJCF(Base):
    def cuerpo(self, dentro, atributos='name="b"', resto="", antes=""):
        return (f"<mujoco>{antes}<worldbody>\n<body {atributos}><geom size=\"0.1\"/>\n{dentro}</body>\n{resto}</worldbody></mujoco>")

    def test_brazo(self):
        """Con mallas, texturas y un hfield que no están: solo se lee la cinemática. El juez es el mismo modelo sin ellas."""
        import mujoco
        m = self.leer(BRAZO_MJCF)
        self.assertEqual(marcos(m)["base"].kind, "fixed")       # con fusestatic="true", MuJoCo lo borraría
        self.assertEqual(marcos(m)["mano"].line, 11)
        with self.assertRaises(Exception):
            mujoco.MjModel.from_xml_path(str(self.dir / "robot.xml"))
        self.contra_mujoco(m, *self.mujoco(self.archivo(solo_cinematica(BRAZO_MJCF), "sin_mallas.xml")))

    def test_dificil(self):
        m = self.leer(DIFICIL_MJCF)
        m.check()
        self.contra_mujoco(m, *self.mujoco(self.dir / "robot.xml"))
        f = marcos(m)
        self.assertEqual({n for n, x in f.items() if x.kind == "free"}, {"tronco", "marca"})
        self.assertEqual({n for n, x in f.items() if x.kind == "joint"}, {"cadera", "muslo", "pie", "rueda", "caja"})
        self.assertEqual((f["pie"].parent, f["hueso"].parent), ("muslo", "muslo"))    # se saltó dos cuerpos sin nombre
        self.assertEqual(m.joints, ("cadera", "rodilla", "tobillo", "rueda", "caja"))
        self.assertEqual(len(m.notes), 1)
        self.assertRegex(m.notes[0], "cuerpos sin nombre: 2")

    def test_robot_del_tutorial(self):
        m = load_model(ROBOT_XML)
        self.contra_mujoco(m, *self.mujoco(ROBOT_XML), faltan={"rueda_loca"})
        self.assertEqual([f.name for f in m.frames], ["world", "robot", "rueda_izq", "rueda_der", "rueda_loca", "camara",
                                                      "camara_optical", "imu"])
        self.assertEqual(m.notes, ())
        self.problema(m, "rueda_loca", "de bola", 'name = "rueda_loca"')

    def test_optical_proyecta_un_punto(self):
        """La cámara del tutorial mira hacia +x: en camara_optical, lo de adelante tiene z > 0, lo de la derecha del
        robot x > 0 y lo de abajo y > 0."""
        t, r = componer(load_model(ROBOT_XML), {"rueda_izq": 0, "rueda_der": 0})["camara_optical"]

        def ver(p):
            d = [p[i] - t[i] for i in range(3)]
            return [round(sum(r[i][k] * d[i] for i in range(3)), 12) + 0.0 for k in range(3)]

        adelante = [t[0] + 2, t[1], t[2]]
        self.assertEqual(ver(adelante), [0, 0, 2])
        self.assertEqual(ver([adelante[0], t[1] - 0.5, t[2]]), [0.5, 0, 2])        # la derecha del robot es −y
        self.assertEqual(ver([adelante[0], t[1], t[2] - 0.3]), [0, 0.3, 2])

    def test_optical_con_una_imagen(self):
        """Una bola roja, dibujada por MuJoCo, sale en el pixel que dicen camara_optical (z al frente, x a la derecha, y
        abajo) y camara (x al frente, y a la izquierda, z arriba), también con la cámara inclinada y de lado."""
        ancho, alto, bola = 320, 240, (2.0, -0.6, 0.35)
        for euler in ("3 -4 5", "20 8 -12", "-35 5 -20"):
            with self.subTest(euler=euler):
                ruta = self.archivo(f"""<mujoco><worldbody><light pos="0 0 3"/>
                  <body name="cabeza" pos="0.1 0.2 0.5" euler="{euler}">
                    <camera name="ojo" pos="0.05 0 0.1" xyaxes="0 -1 0 0 0 1" fovy="60"/></body>
                  <geom type="sphere" size="0.05" pos="{bola[0]} {bola[1]} {bola[2]}" rgba="1 0 0 1"/>
                  </worldbody></mujoco>""")
                r = subprocess.run([sys.executable, "-c", DIBUJAR, str(RAIZ / "examples" / "sim" / "fisica.py"), str(ruta)],
                                   capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=120, cwd=self.dir)
                salida = r.stdout.split()
                if "abrio" not in salida:
                    motivo = (r.stderr.strip().splitlines() or [f"salió con {r.returncode}"])[-1]
                    self.skipTest(f"no hay OpenGL sin ventana aquí: {motivo[:200]}")
                self.assertEqual(len(salida), 4, r.stderr)
                pixeles, columna, fila = map(float, salida[1:])
                self.assertGreater(pixeles, 20, "la bola no salió en la imagen")
                poses = componer(load_model(ruta), {})

                def ver(marco, poses=poses):
                    t, r = poses[marco]
                    return (sum(r[i][k] * (bola[i] - t[i]) for i in range(3)) for k in range(3))

                f = alto / 2 / math.tan(math.radians(60) / 2)
                derecha, abajo, frente = ver("ojo_optical")
                x, y, z = ver("ojo")
                for d, a, z_ in ((derecha, abajo, frente), (-y, -z, x)):
                    self.assertGreater(z_, 0)
                    self.assertAlmostEqual(ancho / 2 + f * d / z_, columna, delta=1.0)
                    self.assertAlmostEqual(alto / 2 + f * a / z_, fila, delta=1.0)

    def test_numeros_que_no_son_finitos(self):
        """MuJoCo deja pasar nan e inf: aquí son un error, nunca un marco."""
        for dentro, atributos in (("", 'name="b" pos="inf 0 0"'), ("", 'name="b" pos="0 nan 0"'), ("", 'pos="0 nan 0"'),
                                  ('<site name="s" pos="0 nan 0"/>', 'name="b"'), ('<camera name="s" pos="0 0 -inf"/>', 'name="b"'),
                                  ('<joint name="j" ref="nan"/>', 'name="b"'), ('<joint name="j" axis="nan 0 1"/>', 'name="b"'),
                                  ('<joint name="j" type="slide" ref="inf"/>', 'name="b"'),
                                  ('<joint name="j" pos="nan 0 0"/>', 'name="b"'), ("<freejoint/>", 'name="b" pos="nan 0 0"')):
            with self.subTest(dentro + atributos):
                self.falla(self.cuerpo(dentro, atributos), "no es finito", nombre="robot.xml")
        self.falla(self.cuerpo("", 'pos="1.7e308 0 0"').replace("</body>", '<site name="s" pos="1.7e308 0 0"/></body>'),
                   "el marco 's'", "no es finito", nombre="robot.xml")

    def test_no_esta_en_utf8(self):
        """MuJoCo no convierte el texto, diga lo que diga el encoding: un nombre con ñ en cp1252 no se puede leer."""
        texto = "\n" + self.cuerpo("", 'name="muñeca"')
        for cabeza in ("", '<?xml version="1.0" encoding="windows-1252"?>'):
            self.falla((cabeza + texto).encode("cp1252"), "MuJoCo solo lee UTF-8", "Guarda el archivo en UTF-8", linea=3,
                       nombre="robot.xml")
        self.archivo('<mujocoinclude><body name="muñeca"/></mujocoinclude>'.encode("cp1252"), "parte.xml")
        self.falla('<mujoco><worldbody><include file="parte.xml"/></worldbody></mujoco>', "archivos que incluye", nombre="robot.xml")
        self.falla(self.cuerpo("").encode("utf-16"), "UTF-16", "UTF-8", nombre="robot.xml")
        self.assertIn("muñeca", marcos(self.leer(texto)))
        self.leer(("<!-- muñeca -->" + self.cuerpo("")).encode("cp1252"))       # en un comentario no estorba

    def test_nombres_como_en_robot_toml(self):
        for dentro, parte in (('<body name=" "/>', "está vacío"), ('<site name="a "/>', "termina con un espacio"),
                              ('<camera name="a&#x9;b"/>', "que no se ve")):
            with self.subTest(dentro):
                self.falla(self.cuerpo(dentro), parte, nombre="robot.xml")

    def test_grande_y_rapido(self):
        """6000 geoms con mallas que no están y 1000 cuerpos. Borrándolos uno por uno eran 30 s."""
        import mujoco
        ruta = self.archivo('<mujoco><asset><mesh name="m" file="no.stl"/></asset><worldbody><body name="b">'
                            + '<geom type="mesh" mesh="m"/>' * 6000 + "</body>"
                            + "".join(f'<body name="b{i}"><joint name="j{i}"/><geom type="mesh" mesh="m"/></body>' for i in range(1000))
                            + "</worldbody></mujoco>")
        t0 = time.monotonic()
        mujoco.MjSpec.from_file(str(ruta))                   # MuJoCo 3.3 a 3.8 tardan segundos solo en abrirlo
        t1 = time.monotonic()
        self.assertEqual(len(load_model(ruta).frames), 1002)
        self.assertLess(time.monotonic() - t1, 8 + 2 * (t1 - t0))

    def test_archivos_de_todas_las_clases(self):
        """Mallas, campos de altura, texturas y pieles que no están, con name y sin él: no hace falta ninguno."""
        m = self.leer('<mujoco><asset><mesh file="d/m.obj" scale="1e-6 1e-6 1e-6"/><mesh name="n" file="n.stl"/>'
                      '<hfield name="h" file="h.png" size="1 1 1 1"/><texture type="2d" file="d\\t.png"/>'
                      '<texture name="c" type="cube" file="c.png" gridsize="3 4" gridlayout=".U..LFRB.D.."/>'
                      '<texture name="s" type="skybox" fileright="a.png" fileup="b.png"/><material name="q" texture="t"/>'
                      '<skin name="k" file="k.skn"/><skin file="k2.skn"/></asset>'
                      '<worldbody><geom type="hfield" hfield="h"/><body name="b" pos="1 2 3">'
                      '<joint name="j"/><geom type="mesh" mesh="m" material="q"/><geom type="box" mesh="n"/></body></worldbody></mujoco>')
        self.assertEqual((marcos(m)["b"].translation, m.joints), ((1, 2, 3), ("j",)))

    def test_el_error_verdadero(self):
        """Un eje 0 y además una malla que no está: el error es el del eje."""
        texto = ('<mujoco><asset><mesh name="m" file="no_esta.stl"/></asset><worldbody><body name="b"><joint name="j" axis="0 0 0"/>'
                 '<geom type="mesh" mesh="m"/></body></worldbody></mujoco>')
        for t in (texto, texto.replace("</worldbody>", '<body name="l"><freejoint align="true"/><geom size="1"/></body></worldbody>')):
            self.assertNotIn("no_esta.stl", str(self.falla(t, "axis", nombre="robot.xml")))

    def test_sin_avisos_ni_archivos_ajenos(self):
        """Dos articulaciones sobre el mismo eje: MuJoCo avisa y escribe MUJOCO_LOG.TXT (o ni compila); aquí, nada. También
        cuando hay que compilar todo (align), y con un nan."""
        texto = ('<mujoco><compiler settotalmass="1"/><asset><mesh name="m" file="no.stl"/></asset><worldbody><body name="b">'
                 '<joint name="x"/><joint name="y"/><geom type="mesh" mesh="m"/></body></worldbody></mujoco>')
        completo = texto.replace('file="no.stl"', 'vertex="0 0 0 1 0 0 0 1 0 0 0 1"').replace(
            "</worldbody>", '<body name="l"><freejoint align="true"/><geom size="1"/></body></worldbody>')
        aparte = self.dir / "aparte"
        aparte.mkdir()
        nan = texto.replace('name="b"', 'name="b" pos="nan 0 0"')
        for nombre, t, sale in (("sin_malla.xml", texto, "('x', 'y')"), ("align.xml", completo, "('x', 'y')"),
                                ("nan.xml", nan, "error")):
            with self.subTest(nombre):
                r = subprocess.run([sys.executable, "-W", "always", "-c", "import sys; from agmen.model import *\n"
                                    "try: print(load_model(sys.argv[1]).joints)\nexcept ModelError: print('error')", str(self.archivo(t, nombre))], capture_output=True,
                                   text=True, encoding="utf-8", errors="replace", timeout=60, cwd=aparte,
                                   env={**os.environ, "PYTHONPATH": str(RAIZ / "python")})
                self.assertEqual((r.stdout.strip(), r.stderr, list(aparte.iterdir())), (sale, "", []))

    def test_varias_articulaciones(self):
        m = self.leer(self.cuerpo('<joint name="x" type="slide"/>\n<joint name="y"/>\n<body name="c"><joint name="z"/>'
                                  '<geom size="0.1"/></body><site name="s" pos="1 2 3"/>'))
        f = self.problema(m, "b", "2 articulaciones", "'x', 'y'", "[[frame]]")
        self.assertEqual((f.parent, f.line), ("world", 2))
        self.assertEqual(m.joints, ("x", "y", "z"))
        self.assertEqual((marcos(m)["c"].kind, marcos(m)["c"].parent), ("joint", "b"))   # lo demás se lee
        self.assertEqual(marcos(m)["s"].translation, (1, 2, 3))
        m.check(replaced={"b"})

    def test_bola(self):
        m = self.leer(self.cuerpo('<joint name="x" type="ball"/>'))
        self.problema(m, "b", "'x' es de bola", "[[frame]]")
        self.assertEqual((m.joints, [(j.name, j.joint_type, j.frame) for j in m.other_joints]), ((), [("x", "ball", "b")]))

    def test_articulacion_fuera_del_origen(self):
        """No cabe en un marco, y los dos [[frame]] que propone el error dan exactamente lo mismo que MuJoCo."""
        import mujoco
        m = self.leer(self.cuerpo('<joint name="x" axis="1 2 2" pos="0.3 0 0.1" ref="35"/>', 'name="b" pos="1 2 3" euler="10 20 30"'))
        f = self.problema(m, "b", "no gira en el origen del cuerpo", "[0.3, 0, 0.1]", "con dos [[frame]]")
        xyz, quat, axis, xyz2, quat2 = ([float(v) for v in x.split(",")] for x in re.findall(r"(?:xyz|quat|axis) = \[([^\]]*)\]", f.tables))
        self.assertNotIn("\n", f.problem)               # una línea: las tablas van aparte, y Model.check las dice
        with self.assertRaises(ModelError) as ctx:
            m.check()
        self.assertIn(f.tables, str(ctx.exception))
        self.assertEqual(quat2, [0, 0, 0, 1])           # entero: con override, lo que falte se toma del modelo
        mjm = mujoco.MjModel.from_xml_path(str(self.dir / "robot.xml"))
        d = mujoco.MjData(mjm)
        for q in (0.0, 1.3, -2.0):
            d.qpos[0] = q
            mujoco.mj_kinematics(mjm, d)
            r = por(matriz(quat), giro(axis, q))
            self.assertLess(math.dist(mover(xyz, r, xyz2), d.body("b").xpos), TOL)
            self.assertLess(distancia((xyz, r), (xyz, d.body("b").xmat.reshape(3, 3).tolist())), TOL)

    def test_el_marco_sugerido_no_choca(self):
        m = self.leer(self.cuerpo('<joint name="x" pos="1 0 0"/><site name="b_eje"/><camera name="b_eje2"/>'))
        self.assertIn('name = "b_eje3"\n  parent = "world"', marcos(m)["b"].tables)
        self.assertIn('name = "b"\n  parent = "b_eje3"', marcos(m)["b"].tables)

    def test_joint_info(self):
        """El tipo, el eje y el marco de cada articulación de un número, también en un cuerpo que no cabe; con <mimic>, lo
        suyo y no lo de su líder."""
        m = self.leer(self.cuerpo('<joint name="x" type="slide" axis="2 0 0"/><joint name="g" axis="0 0 -1"/><joint/>'))
        self.assertEqual([(j.name, j.joint_type, j.axis, j.frame) for j in m.joint_info],
                         [("x", "prismatic", (1, 0, 0), "b"), ("g", "revolute", (0, 0, -1), "b")])
        self.assertEqual([j.name for j in m.joint_info], list(m.joints))
        u = self.leer('<robot><link name="a"/><link name="b"/><link name="c"/><joint name="j" type="continuous"><parent link="a"/>'
                      '<child link="b"/></joint>\n<joint name="k" type="prismatic"><parent link="a"/><child link="c"/>'
                      '<axis xyz="0 0 2"/><mimic joint="j" multiplier="-1"/></joint></robot>', "r.urdf")
        self.assertEqual([(j.name, j.joint_type, j.axis, j.frame, j.line) for j in u.joint_info],
                         [("j", "revolute", (1, 0, 0), "b", 1), ("k", "prismatic", (0, 0, 1), "c", 2)])

    def test_rest(self):
        """Dónde está uno que no cabe, con sus articulaciones en cero: con ref no es donde dice su pos. Si cuelga de un
        cuerpo sin nombre que se mueve, no se sabe."""
        import mujoco
        for dentro in ('<joint name="x" axis="1 2 2" pos="0.3 0 0.1" ref="35"/>', '<joint axis="0 1 0" ref="20"/>',
                       '<joint name="x" type="slide" axis="1 1 0" ref=".4"/><joint name="y" axis="1 0 2" pos=".1 .2 0" ref="50"/>',
                       '<joint name="x" type="ball" pos=".1 0 0"/>'):
            with self.subTest(dentro):
                f = marcos(self.leer(self.cuerpo(dentro, 'name="b" pos="1 2 3" euler="10 20 30"')))["b"]
                m = mujoco.MjModel.from_xml_path(str(self.dir / "robot.xml"))
                d = mujoco.MjData(m)
                d.qpos[:] = [1, 0, 0, 0] if "ball" in dentro else 0
                mujoco.mj_kinematics(m, d)
                self.assertLess(math.dist(f.rest[0], d.body("b").xpos), TOL)
                self.assertLess(distancia((f.rest[0], matriz(f.rest[1])), (f.rest[0], d.body("b").xmat.reshape(3, 3).tolist())), TOL)
        perdido = self.leer('<mujoco><worldbody><body><joint name="x"/><geom size=".1"/><body name="b"/></body></worldbody></mujoco>')
        self.assertIsNone(marcos(perdido)["b"].rest)

    def test_sin_nombre_dentro_de_otro(self):
        """Dos cuerpos sin nombre que se mueven, uno dentro del otro: se dice el de más afuera."""
        m = self.leer(self.cuerpo('<joint name="x"/>\n<body><joint name="y"/><geom size="0.1"/><body name="c"/></body>', ""))
        self.assertRegex(self.problema(m, "c").problem, r"robot\.xml(:2)?\)")      # MuJoCo 3.2.7 no dice la línea

    def test_sin_nombre(self):
        """Sin nombre y sin moverse: no hay marco y se dice. Sin nombre y se mueve: lo que cuelga sale con su problema."""
        m = self.leer(self.cuerpo('<joint name="x"/><site/><camera/>\n<body name="c" pos="0 0 1"/><camera name="k"/><site name="s"/>',
                                  "", '<body><geom size="0.1"/><freejoint/></body>'))
        self.assertEqual([f.name for f in m.frames], ["world", "c", "k", "k_optical", "s"])
        for nombre in ("c", "k", "s"):
            f = self.problema(m, nombre, "cuelga de un cuerpo sin nombre que se mueve", "ponle name")
            self.assertEqual(f.parent, "world")
        self.assertEqual(marcos(m)["k_optical"].kind, "fixed")          # sigue fijo a su cámara, esté donde esté
        self.assertEqual(m.joints, ("x",))
        self.assertEqual([re.search(r": (\w+) sin nombre: (\d+)", n).groups() for n in m.notes],
                         [("cuerpos", "2"), ("cámaras", "1"), ("sites", "1")])

    def test_articulacion_sin_nombre(self):
        # Fijarlo a mano llevaría a otro aviso: lo que se pide es el nombre
        for dentro, partes in (("<joint/>", ("su articulación no tiene nombre", "ponle name a ese <joint>", "[[joints]]")),
                               ('<joint name="x"/><joint axis="0 1 0"/>', ("'sin nombre'", "ponle name a cada <joint>", "[[joints]]")),
                               ('<joint name="x" type="slide"/><joint type="ball"/>', ("una es de bola", "con topic"))):
            f = self.problema(self.leer(self.cuerpo(dentro)), "b", *partes)
            self.assertNotIn("override", f.problem)

    def test_nombres_repetidos(self):
        """Un cuerpo, una cámara y un site que se llaman igual: el cuerpo se queda el nombre, y se dice."""
        m = self.leer(self.cuerpo('<camera name="b" pos="1 0 0"/>\n<site name="b" pos="0 1 0"/><camera name="o"/><site name="o_optical"/>'
                                  '<site name="world"/>'))
        f = marcos(m)
        self.assertEqual([x.name for x in m.frames], ["world", "b", "b_camera", "b_optical", "o", "o_optical", "b_site",
                                                      "o_optical_site", "world_site"])
        self.assertEqual((f["b_camera"].translation, f["b_optical"].parent, f["b_site"].translation),
                         ((1, 0, 0), "b_camera", (0, 1, 0)))
        self.assertEqual(f["o_optical"].rotation, (-0.5, 0.5, -0.5, 0.5))     # el de optical = true
        self.assertEqual(len(m.notes), 4)
        self.assertIn("robot.xml:3: la cámara 'b' se llama igual que el cuerpo de robot.xml:2: su marco es 'b_camera'",
                      m.notes[0].replace(str(self.dir) + os.sep, ""))
        self.falla(self.cuerpo('<body name="b_site"/>\n<site name="b"/>'), "'b_site' también está ocupado", linea=4, nombre="robot.xml")

    def test_diagonal(self):
        for dentro, linea in (('<body name="a/b"/>', 3), ('\n<camera name="a/b"/>', 4), ('<site name="a/b"/>', 3)):
            self.falla(self.cuerpo(dentro), "'a/b'", "reservado", "'a_b'", linea=linea, nombre="robot.xml")
        self.assertEqual(self.leer(self.cuerpo('<joint name="a/b"/>')).joints, ("a/b",))   # en una articulación, sí vale

    def test_camara_que_se_mueve_sola(self):
        m = self.leer(self.cuerpo('<camera name="k" mode="targetbody" target="b"/>', resto='<camera name="w" mode="track"/>'))
        self.problema(m, "k", "mode = targetbody", 'mode="fixed"')
        self.problema(m, "w", "mode = track")
        self.assertEqual((marcos(m)["k_optical"].kind, marcos(m)["k_optical"].parent), ("fixed", "k"))

    def test_include(self):
        """Lo que viene de un <include> se lee, y el error dice en qué archivo y línea está."""
        (self.dir / "partes").mkdir()
        self.archivo('<mujocoinclude>\n\n<body name="b" pos="1 0 0">\n<site name="s"/><body name="c"><joint name="x" type="ball"/>'
                     '<geom size="1"/></body></body></mujocoinclude>', "partes/pata.xml")
        m = self.leer('<mujoco><worldbody><include file="partes/pata.xml"/></worldbody></mujoco>')
        self.assertEqual(marcos(m)["b"].translation, (1, 0, 0))
        self.assertEqual((Path(marcos(m)["b"].file), marcos(m)["b"].line), (self.dir / "partes" / "pata.xml", 3))
        with self.assertRaisesRegex(ModelError, r"pata\.xml:4: el marco 'c'"):
            m.check()
        self.falla('<mujoco><include file="no_esta.xml"/></mujoco>', "MuJoCo no puede leer el modelo", "no_esta.xml", nombre="m.xml")

    def test_alignfree(self):
        """Con alignfree, MuJoCo mueve el marco del cuerpo libre a su centro de masa: ahí las masas sí importan."""
        caja = '<geom type="box" size="1 2 3" pos="1 0 0" euler="10 20 30" {}/><site name="s"/><camera name="k" pos="1 2 3"/>'
        texto = ('<mujoco><compiler alignfree="true"/>{}<worldbody><body name="b" pos="0 0 5"><freejoint {}/>' + caja
                 + '</body></worldbody></mujoco>')
        ruta = self.archivo(texto.format("", "", ""))
        m = load_model(ruta)
        self.contra_mujoco(m, *self.mujoco(ruta))
        self.assertNotEqual(marcos(m)["s"].translation, (0, 0, 0))
        malla = '<asset><mesh name="m" file="no_esta.stl"/></asset>'
        self.falla(texto.format(malla, "", 'mesh="m"').replace('type="box"', 'type="mesh"'), "'b' usa align", 'align="false"',
                   "no_esta.stl", nombre="robot.xml")
        self.leer(texto.format(malla, 'align="false"', 'mesh="m"').replace('type="box"', 'type="mesh"')).check()
        # ahí se compila todo, y fusestatic tampoco debe borrar los cuerpos que no se mueven
        fijo = '<body name="f" pos="1 2 3"><geom size="1"/></body></worldbody>'
        m = self.leer(texto.format("", "", "").replace("/>", ' fusestatic="true"/>', 1).replace("</worldbody>", fijo))
        self.assertEqual(marcos(m)["f"].translation, (1, 2, 3))
        self.falla('<mujoco><compiler alignfree="true" fusestatic="true"/><worldbody><body name="b"><freejoint/><geom size="1"/>'
                   '<body name="c"/></body></worldbody></mujoco>', "alignfree junto con fusestatic", nombre="robot.xml")

    def test_attach(self):
        """Un submodelo se lee igual que con MuJoCo, con prefix y sin él, y con alignfree en cualquiera de los dos lados:
        ahí manda el <compiler> del submodelo. Sin las mallas sale lo mismo, o un error si hacen falta."""
        import mujoco
        alig, geoms, tetra = 'alignfree="true"', 'inertiafromgeom="true"', "v 1 2 3\nv 2 2 3\nv 1 4 3\nv 1 2 6\n"
        casos = [(p, c, s, j, malla) for p, c in (("", ""), ("p-", ""), ("p-", alig)) for s in ("", alig, geoms, f"{alig} {geoms}")
                 for j in ("", 'align="true"', 'align="false"') for malla in (False, True)]
        for prefijo, principal, sub, junta, malla in casos:
            geom = 'type="mesh" mesh="m" pos="1 0 0"' if malla else 'type="box" size="1 2 3" pos="1 0 0" euler="10 20 30"'
            self.archivo(f'<mujoco><compiler {sub}/><asset><mesh name="m" file="m.obj"/></asset><worldbody><body name="h" pos="0 0 5">'
                         f'<freejoint name="f" {junta}/><geom {geom}/><site name="s" pos="1 2 3"/></body><body name="g"/></worldbody>'
                         '</mujoco>', "sub.xml")
            ruta = self.archivo(f'<mujoco><compiler {principal}/><asset><model name="s" file="sub.xml"/></asset><worldbody>'
                                f'<frame pos="1 1 1" euler="10 0 0"><attach model="s" body="h" prefix="{prefijo}"/></frame>'
                                '<body name="a"><joint name="j"/><geom size="1"/></body></worldbody></mujoco>')
            with self.subTest(prefijo=prefijo, principal=principal, sub=sub, junta=junta, malla=malla):
                self.archivo(tetra + "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n", "m.obj")
                con = load_model(ruta)
                with _quiet(mujoco):                     # con prefix vacío, MuJoCo 4 avisa
                    self.contra_mujoco(con, *self.mujoco(ruta), veces=2)
                (self.dir / "m.obj").unlink()
                alineado = "true" in junta or (not junta and alig in sub)
                self.assertEqual(marcos(con)[f"{prefijo}s"].translation != (1, 2, 3), alineado)
                if alineado and malla:
                    with self.assertRaisesRegex(ModelError, f"{prefijo}h' usa align.*mallas"):
                        load_model(ruta)
                elif not alineado:
                    self.assertEqual(load_model(ruta), con)

    def test_attach_con_articulacion_y_mallas_que_no_estan(self):
        """También un submodelo de un submodelo, y sin nada que sostenga la masa del cuerpo más que la malla."""
        malla = '<asset><mesh name="m" file="no.stl"/>{}</asset>'
        self.archivo("<mujoco>" + malla.format("") + '<worldbody><body name="h"><joint name="j" ref="30"/><geom type="mesh" mesh="m"/>'
                     '<site name="s" pos="1 2 3"/></body></worldbody></mujoco>', "chico.xml")
        self.archivo("<mujoco>" + malla.format('<model name="u" file="chico.xml"/>') + '<worldbody><body name="g" pos="0 0 1">'
                     '<joint name="k"/><geom type="mesh" mesh="m"/><attach model="u" body="h" prefix="p-"/></body></worldbody></mujoco>',
                     "sub.xml")
        texto = ('<mujoco><asset><model name="u" file="sub.xml"/></asset><worldbody><attach model="u" body="g" prefix="q-"/>'
                 '</worldbody></mujoco>')
        m = self.leer(texto)
        m.check()
        self.assertEqual([(f.name, f.parent, f.kind) for f in m.frames],
                         [("world", "", "fixed"), ("q-g", "world", "joint"), ("q-p-h", "q-g", "joint"), ("q-p-s", "q-p-h", "fixed")])
        for nombre in ("sub.xml", "chico.xml"):
            t = (self.dir / nombre).read_text(encoding="utf-8")
            self.archivo(t.replace('<mesh name="m" file="no.stl"/>', "").replace('type="mesh" mesh="m"', 'size="1"'), nombre)
        self.contra_mujoco(m, *self.mujoco(self.dir / "robot.xml"))

    def test_fusestatic_con_alignfree(self):
        """Solo es un error si al fundir los hijos el cuerpo libre se queda solo, y si alguien pidió alignfree."""
        self.archivo('<mujoco><compiler alignfree="true"/><worldbody><body name="b"><freejoint/><geom size="1"/><body name="c">'
                     '<geom size="1"/></body></body></worldbody></mujoco>', "sub.xml")
        self.falla('<mujoco><compiler fusestatic="true"/><asset><model name="s" file="sub.xml"/></asset><worldbody>'
                   '<attach model="s" body="b" prefix="p-"/></worldbody></mujoco>', "'p-b' usa alignfree junto con fusestatic",
                   nombre="robot.xml")
        for alinear, dentro in (("", ""), (' alignfree="true"', '<body><joint name="j"/><geom size="1"/></body>')):
            m = self.leer(f'<mujoco><compiler fusestatic="true"{alinear}/><worldbody><body name="b"><freejoint/><geom size="1"/>'
                          f'<body name="c" pos="1 2 3"><geom size="1"/>{dentro}</body></body></worldbody></mujoco>')
            self.assertEqual(marcos(m)["c"].translation, (1, 2, 3))

        # align="true" en su articulación cuenta igual que alignfree
        texto = ('<mujoco><compiler fusestatic="true"/><worldbody><body name="b"><freejoint{}/><geom size="1"/><body name="c">'
                 '<geom size="1"/></body></body></worldbody></mujoco>')
        self.falla(texto.format(' align="true"'), "junto con fusestatic", nombre="robot.xml")
        self.leer(texto.format(' align="false"')).check()

    def test_inertiafromgeom_en_un_submodelo(self):
        """El centro de masa coincide con el origen, pero nadie pidió align: la malla que falta no hace falta."""
        for geom in ('size="1"', 'type="capsule" size="1" fromto="0 0 -1 0 0 1"'):
            self.archivo('<mujoco><compiler inertiafromgeom="true"/><asset><mesh name="m" file="no.stl"/></asset><worldbody>'
                         f'<body name="h"><freejoint/><geom {geom}/><geom type="mesh" mesh="m" mass="0"/><site name="s"/></body>'
                         '</worldbody></mujoco>', "sub.xml")
            m = self.leer('<mujoco><asset><model name="u" file="sub.xml"/></asset><worldbody><attach model="u" body="h" '
                          'prefix="p-"/></worldbody></mujoco>')
            self.assertEqual([f.name for f in m.frames], ["world", "p-h", "p-s"])

    def test_musculo_por_tendon(self):
        """MuJoCo simula para saber cuánto se estira un músculo, y a veces no acaba: aquí no hace falta saberlo."""
        m = self.leer(
            '<mujoco><option gravity="0 0 0"/><worldbody><site name="w" pos="0.0206 0 0.2363"/><body name="b"><joint name="j" '
            'axis="0 1 0" range="-60 60" limited="true"/><geom type="capsule" size="0.0483" fromto="0 0 0 0 0 -.3"/><site name="s" '
            'pos="0.0158 0 -.2"/><body name="c" pos="0 0 -.3"><joint name="k" axis="0 1 0"/><geom type="capsule" size="0.0483" '
            'fromto="0 0 0 0 0 -.3"/><site name="e" pos="0.0211 0 -.1"/></body></body></worldbody><tendon><spatial name="t">'
            '<site site="w"/><site site="s"/><site site="e"/></spatial></tendon><actuator><muscle name="m" tendon="t"/></actuator>'
            '</mujoco>')
        self.assertEqual(m.joints, ("j", "k"))

    def test_linea_de_lo_que_viene_de_otro_archivo(self):
        """MuJoCo dice la línea y no de qué archivo: si no se sabe, no se da ninguna."""
        self.archivo("<mujoco><worldbody>" + "\n" * 30 + '<body name="h"><joint type="ball"/><geom size="1"/></body></worldbody>'
                     '</mujoco>', "sub.xml")
        m = self.leer('<mujoco><asset><model name="u" file="sub.xml"/></asset><worldbody>\n<body name="b"/>\n'
                      '<attach model="u" body="h" prefix="p-"/></worldbody></mujoco>')
        self.assertEqual((marcos(m)["b"].line, marcos(m)["p-h"].line), (2, 0))

    def test_comentarios_sin_cerrar(self):
        t0 = time.monotonic()
        self.falla(b"<mujoco/>" + b"<!--" * 200_000, nombre="robot.xml")
        self.assertLess(time.monotonic() - t0, 10)

    def test_include_que_no_sirve(self):
        """Buscar en qué línea está cada cosa no tumba nada: si el modelo está mal, lo dice MuJoCo."""
        for d in ("rob", "ok/sub", "sub", "dir/sub/b.xml"):
            (self.dir / d).mkdir(parents=True)
        for archivo in ("a" * 300, "no_esta.xml", "sub", "a&#1;b.xml"):
            self.falla(f'<mujoco><include file="{archivo}"/></mujoco>', nombre="robot.xml")
        self.falla('<mujoco><include file="../rob/robot.xml"/></mujoco>', "already included", nombre="rob/robot.xml")
        # estos dos sí son válidos: MuJoCo busca primero en la carpeta del modelo principal
        z = '<mujocoinclude>\n<body name="z"/></mujocoinclude>'
        for d, dentro, bueno in (("ok", "../sub/a.xml", "sub/a.xml"), ("dir", "b.xml", "dir/b.xml")):
            self.archivo(f'<mujocoinclude><include file="{dentro}"/></mujocoinclude>', f"{d}/sub/a.xml")
            self.archivo(z, bueno)
            m = self.leer('<mujoco><worldbody><include file="sub/a.xml"/></worldbody></mujoco>', f"{d}/r.xml")
            self.assertEqual((marcos(m)["z"].line, Path(marcos(m)["z"].file).resolve()), (2, (self.dir / bueno).resolve()))

    @unittest.skipUnless(hasattr(os, "geteuid") and os.geteuid() != 0, "aquí no se puede quitar el permiso de leer")
    def test_include_sin_permiso(self):
        (self.dir / "sub").mkdir()
        self.archivo("<mujocoinclude/>", "sub/a.xml")
        (self.dir / "sub").chmod(0)
        self.addCleanup((self.dir / "sub").chmod, 0o700)
        self.falla('<mujoco><include file="sub/a.xml"/></mujoco>', nombre="robot.xml")

    def test_el_manejador_de_avisos_se_queda(self):
        import mujoco
        avisos = []
        antes = mujoco.get_mju_user_warning()
        self.addCleanup(mujoco.set_mju_user_warning, antes)
        mujoco.set_mju_user_warning(avisos.append)
        propio = mujoco.get_mju_user_warning()
        self.leer('<mujoco><worldbody><body name="b"/></worldbody></mujoco>')
        self.falla("<mujoco><bodi/></mujoco>", nombre="robot.xml")
        self.assertIs(mujoco.get_mju_user_warning(), propio)

    def test_mujoco_no_lo_puede_leer(self):
        e = self.falla('<mujoco><worldbody><bodi/></worldbody></mujoco>', "MuJoCo no puede leer el modelo", "bodi",
                       "python -m mujoco.viewer", nombre="robot.xml")
        self.assertNotIn("\n", str(e))
        self.falla(self.cuerpo('<body name="b"/>'), "repeated name 'b'", nombre="robot.xml")

    def test_solo_cinematica(self):
        """Lo que solo le importa a la simulación (masas, memoria) no impide leer los marcos."""
        m = self.leer('<mujoco><compiler inertiafromgeom="true"/><size memory="1K"/><worldbody><body name="b"><joint name="x"/>'
                      '<body name="c"><joint name="y"/></body></body></worldbody></mujoco>')
        self.assertEqual(m.joints, ("x", "y"))

    def test_comentario_que_expat_no_acepta(self):
        """MuJoCo acepta "--" en un comentario, y mucha gente los escribe."""
        m = self.leer("<!-- -- robot -- -->\n" + self.cuerpo('<site name="s"/>'))
        self.assertEqual([f.name for f in m.frames], ["world", "b", "s"])
        self.assertEqual(marcos(m)["b"].line, 3)

    def test_bomba_en_mjcf(self):
        bomba = '<!DOCTYPE mujoco [<!ENTITY a0 "lol">' + "".join(
            f'<!ENTITY a{i} "{f"&a{i - 1};" * 10}">' for i in range(1, 10)) + ']>\n<mujoco model="&a9;"/>'
        t0 = time.monotonic()
        try:
            self.leer(bomba)
        except ModelError:
            pass
        self.assertLess(time.monotonic() - t0, 10)


if __name__ == "__main__":
    unittest.main()
