"""El modelo del robot en robot.toml: [robot] model (RFC 0013 §3.6, §5.2 y D18; agmen.frames_config y agmen.model).

- El robot del tutorial (una copia) y un brazo en MJCF y en URDF: el árbol que publica agmen run, con las articulaciones
  al azar, contra MuJoCo.
- Lo que no cabe, lo que se mueve libre y lo que ningún [[joints]] nombra: qué queda en el árbol y qué se dice.
- Los nombres de [[joints]], override, los perfiles, y los errores con su archivo y su línea.
- Sin [robot] model no se carga agmen.model ni mujoco; con un URDF, mujoco no hace falta.

    python -m unittest discover -s python
"""

from __future__ import annotations

import contextlib
import importlib.util
import io
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from agmen import frames_math as fm  # noqa: E402
from agmen import model as agmen_model  # noqa: E402
from agmen.cli import main  # noqa: E402
from agmen.frames_tree import frame_tree  # noqa: E402
from agmen.run import ConfigError, joints_lines, load_config  # noqa: E402

TUTORIAL = HERE.parent / "examples" / "sim" / "robot.xml"
con_mujoco = unittest.skipUnless(importlib.util.find_spec("mujoco"), "falta el paquete mujoco (pip install mujoco)")

ROBOT = '[robot]\nname = "r"\nmodel = "{}"\n\n[[node]]\nname = "motor"\ncmd = "./motor"\n'     # model: la línea 3
RUEDAS = '''
[[joints]]
name = "ruedas"
state = "/ruedas/estado"
names = ["rueda_der", "rueda_izq"]
'''
ODOM = '''
[[frame]]
name = "robot"
parent = "world"
topic = "/odom"
'''
BRAZO = '''
[[joints]]
name = "brazo"
state = "/brazo/estado"
names = ["codo", "hombro", "pinza"]
'''

# El mismo brazo en los dos formatos: dos giros y un deslizamiento, con ejes y posturas torcidos.
URDF = '''<robot name="brazo">
<link name="base"/>
<link name="brazo"/>
<link name="antebrazo"/>
<link name="dedo"/>
<link name="camara"/>
<joint name="hombro" type="revolute"><parent link="base"/><child link="brazo"/>
<origin xyz="0.1 -0.2 0.3" rpy="0.4 -0.5 0.6"/><axis xyz="0 1 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<joint name="codo" type="continuous"><parent link="brazo"/><child link="antebrazo"/>
<origin xyz="0 0.05 0.4" rpy="-0.7 0.1 0"/><axis xyz="1 0 0"/></joint>
<joint name="pinza" type="prismatic"><parent link="antebrazo"/><child link="dedo"/>
<origin xyz="0.02 0 0.3"/><axis xyz="0 -1 2"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<joint name="tornillo" type="fixed"><parent link="antebrazo"/><child link="camara"/>
<origin xyz="0.01 0.02 0.03" rpy="0 1.2 0"/></joint>
</robot>
'''
MJCF = '''<mujoco><compiler angle="radian"/><worldbody>
<body name="base" pos="1 2 3" euler="0.3 0.2 0.1">
 <body name="brazo" pos="0.1 -0.2 0.3" axisangle="1 2 3 0.7">
  <joint name="hombro" axis="0 1 1" pos="0 0.02 0.02" ref="0.2"/><geom size="0.01"/>
  <camera name="ojo" pos="0 0 0.1" euler="0.5 0 0.4"/>
  <body name="antebrazo" pos="0 0.05 0.4">
   <joint name="codo" axis="1 0 0" pos="0.1 0 0"/><geom size="0.01"/>
   <body name="dedo" pos="0.02 0 0.3" euler="0 0 1">
    <joint name="pinza" type="slide" axis="0 -1 2"/><geom size="0.01"/><site name="punta" pos="0 0 0.05"/>
   </body>
  </body>
 </body>
</body></worldbody></mujoco>
'''


def grupo_de(*names: str) -> str:
    return f'\n[[joints]]\nname = "g"\nstate = "/g/estado"\nnames = {json.dumps(names)}\n'


class Caso(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def poner(self, modelo, resto: str = "", nombre: str = "brazo.urdf") -> Path:
        """Escribe el modelo y un robot.toml que lo usa. Devuelve la ruta de robot.toml."""
        (self.dir / nombre).write_text(modelo, encoding="utf-8")
        toml = self.dir / "robot.toml"
        toml.write_text(ROBOT.format(nombre) + resto, encoding="utf-8")
        return toml

    def cargar(self, modelo, resto: str = "", nombre: str = "brazo.urdf", profile=None):
        return load_config(self.poner(modelo, resto, nombre), profile)

    def error(self, resto: str, *partes: str, modelo=URDF, nombre="brazo.urdf", linea=None, profile=None) -> str:
        with self.assertRaises(ConfigError) as ctx:
            self.cargar(modelo, resto, nombre, profile)
        texto = str(ctx.exception)
        for p in partes:
            self.assertIn(p, texto)
        if linea is not None:
            self.assertTrue(texto.startswith(f"robot.toml:{linea}: "), texto)
        return texto


def linea(texto: str, trozo: str, nombre: str = "brazo.urdf") -> int:
    """La línea del último [[...]] hasta `trozo`, en el robot.toml de Caso.poner."""
    antes = (ROBOT.format(nombre) + texto[:texto.index(trozo) + len(trozo)]).split("\n")
    return max(i for i, x in enumerate(antes, start=1) if x.startswith("[["))


@con_mujoco
class TestContraMuJoCo(Caso):
    def comparar(self, modelo: str, resto: str, nombre: str, raiz: str, veces: int = 30, ajenos=()) -> list[str]:
        """Cada marco del árbol publicado que MuJoCo conoce, visto desde `raiz`, con el robot en posturas al azar.
        `ajenos`: los que solo están en robot.toml."""
        import mujoco
        import numpy as np

        cfg = self.cargar(modelo, resto, nombre)
        tree = fm.Tree(frame_tree(cfg))
        m = mujoco.MjModel.from_xml_path(str(self.dir / nombre))
        d = mujoco.MjData(m)
        azar = random.Random(7)
        for j in range(m.njnt):                          # las que no mueven ningún marco, en 0 (qpos0 es ref)
            if int(m.jnt_type[j]) in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
                d.qpos[m.jnt_qposadr[j]] = 0

        def pose(name):
            optical = name.endswith("_optical")
            for kind, where, rot in ((mujoco.mjtObj.mjOBJ_BODY, d.xpos, d.xmat),
                                     (mujoco.mjtObj.mjOBJ_CAMERA, d.cam_xpos, d.cam_xmat),
                                     (mujoco.mjtObj.mjOBJ_SITE, d.site_xpos, d.site_xmat)):
                i = mujoco.mj_name2id(m, kind, name.removesuffix("_optical"))
                if i >= 0:
                    turn = (np.diag([1, -1, -1]) if optical else         # la imagen: z al frente, x a la derecha
                            np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]) if where is d.cam_xpos else np.eye(3))
                    return where[i], rot[i].reshape(3, 3) @ turn         # la cámara: x al frente, z arriba
            raise AssertionError(f"MuJoCo no conoce '{name}'")

        conocidos = [n for n in tree.frames if "_eje" not in n and n not in ajenos]
        for _ in range(veces):
            moved = {}
            for f in tree.frames.values():
                if f.kind == fm.JOINT:
                    q = azar.uniform(-3, 3)
                    d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f.joint)]] = q
                    moved[f.name] = q
                elif f.kind == fm.TOPIC:
                    a = m.jnt_qposadr[m.body_jntadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f.name)]]
                    t = [azar.uniform(-5, 5) for _ in range(3)]
                    x, y, z, w = fm.unit([azar.gauss(0, 1) for _ in range(4)])
                    d.qpos[a:a + 7] = [*t, w, x, y, z]
                    moved[f.name] = fm.Rigid(tuple(t), (x, y, z, w))
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            p0, r0 = pose(raiz)
            for name in conocidos:
                got = tree.path(name, raiz).resolve(moved)
                p, r = pose(name)
                self.assertLess(np.abs(r0.T @ (p - p0) - got.translation).max(), 1e-6, name)
                turn = np.array([fm.rotate(got.rotation, e) for e in np.eye(3)]).T
                self.assertLess(np.abs(r0.T @ r - turn).max(), 1e-6, name)
        return list(tree.frames)

    def test_tutorial(self):
        texto = TUTORIAL.read_text(encoding="utf-8")
        self.assertEqual(set(self.comparar(texto, RUEDAS + ODOM, "robot.xml", "world")),
                         {"world", "robot", "rueda_izq", "rueda_der", "camara", "camara_optical", "imu"})
        self.assertEqual(self.cargar(texto, ODOM + RUEDAS, "robot.xml").frames,
                         self.cargar(texto, RUEDAS + ODOM, "robot.xml").frames)

    def test_brazo_mjcf(self):
        self.assertEqual(set(self.comparar(MJCF, BRAZO, "brazo.xml", "world")),
                         {"world", "base", "brazo", "antebrazo", "dedo", "ojo", "ojo_optical", "punta"})

    def test_lo_que_dice_el_aviso_sirve(self):
        """Un cuerpo que un solo marco no puede seguir queda fuera, y el aviso trae los [[frame]] exactos: copiados tal
        cual, no queda ningún aviso y todo coincide con MuJoCo."""
        base = ('<mujoco><worldbody><body name="base" pos="1 2 3" euler="10 20 30">{}<geom size=".1"/><body name="torre" '
                'pos="0 0 .3" euler="0 40 0"><geom size=".1"/></body></body></worldbody></mujoco>')
        plana = ('<joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>'
                 '<joint name="giro" axis="0 0 1"/>')
        for titulo, texto, grupo, marcos in (
                ("codo descentrado", MJCF.replace('pos="0.1 0 0"', 'pos="0.1 0.05 -0.02"'), BRAZO, 9),
                ("base plana", base.format(plana), grupo_de("x", "y", "giro"), 5),
                ("base plana, el giro primero", base.format('<joint name="giro" axis="0 0 1"/>' + plana.replace(
                    '<joint name="giro" axis="0 0 1"/>', "")), grupo_de("x", "y", "giro"), 5),
                ("todo junto", base.format('<joint name="a" axis="1 2 0" pos="0 0 .5" ref="25"/><joint name="b" type="slide" '
                                           'axis="0 1 1" pos="1 1 1" ref=".3"/><joint name="c" axis="0 1 0" pos=".1 0 0"/>'),
                 grupo_de("a", "b", "c"), 6)):
            with self.subTest(titulo):
                avisos = self.cargar(texto, grupo, "brazo.xml").warnings
                self.assertEqual(len(avisos), 1)
                tablas = avisos[0][avisos[0].index("  [[frame]]"):]
                cfg = self.cargar(texto, grupo + "\n" + tablas, "brazo.xml")
                self.assertEqual((cfg.warnings, len(cfg.frames)), ([], marcos))
                self.comparar(texto, grupo + "\n" + tablas, "brazo.xml", "world")

    def test_brazo_urdf(self):
        """El URDF, contra el mismo leído por MuJoCo (que necesita masas y no juntar las piezas fijas)."""
        import mujoco
        import numpy as np

        masa = '<inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>'
        texto = URDF.replace('"/>\n<link', f'">{masa}</link>\n<link').replace(
            '<link name="camara"/>', f'<link name="camara">{masa}</link>').replace(
            "<link", '<mujoco><compiler fusestatic="false" discardvisual="false"/></mujoco><link', 1)
        # La raíz de un URDF es "world" para MuJoCo, así que base es el origen
        cfg = self.cargar(texto, BRAZO)
        tree = fm.Tree(frame_tree(cfg))
        self.assertEqual(list(tree.frames), ["base", "brazo", "antebrazo", "dedo", "camara"])
        m = mujoco.MjModel.from_xml_path(str(self.dir / "brazo.urdf"))
        d = mujoco.MjData(m)
        azar = random.Random(3)
        for _ in range(30):
            q = {n: azar.uniform(-1, 1) for n in ("hombro", "codo", "pinza")}
            for n, v in q.items():
                d.qpos[m.joint(n).qposadr[0]] = v
            mujoco.mj_kinematics(m, d)
            moved = {f.name: q[f.joint] for f in tree.frames.values() if f.kind == fm.JOINT}
            for name in ("brazo", "antebrazo", "dedo", "camara"):
                got = tree.path(name, "base").resolve(moved)
                self.assertLess(np.abs(d.body(name).xpos - got.translation).max(), 1e-6, name)
                turn = np.array([fm.rotate(got.rotation, e) for e in np.eye(3)]).T
                self.assertLess(np.abs(d.body(name).xmat.reshape(3, 3) - turn).max(), 1e-6, name)


@con_mujoco
class TestTutorial(Caso):
    def tutorial(self, resto="", profile=None):
        return self.cargar(TUTORIAL.read_text(encoding="utf-8"), resto, "robot.xml", profile)

    def test_solo_con_model(self):
        """Sin escribir nada más arranca, y dice lo que falta: las ruedas, el cuerpo libre y la rueda loca."""
        cfg = self.tutorial()
        self.assertEqual([(f.name, f.parent, f.kind) for f in cfg.frames],
                         [("world", "", "fixed"), ("robot", "", "fixed"), ("rueda_izq", "robot", "joint"),
                          ("rueda_der", "robot", "joint"), ("camara", "robot", "fixed"),
                          ("camara_optical", "camara", "fixed"), ("imu", "robot", "fixed")])
        ruedas, libre, loca = cfg.warnings
        self.assertIn("rueda_izq, rueda_der", ruedas)
        self.assertIn("[[joints]] con state", ruedas)
        self.assertIn("se mueve libre robot", libre)
        self.assertIn('name = "robot", parent (ej. "world") y topic (ej. "/odom")', libre)
        self.assertRegex(loca, r"robot\.xml:\d+: el marco 'rueda_loca' del modelo queda fuera de /frames: .* de bola")
        self.assertIn('[[frame]] con name = "rueda_loca", parent = "robot"', loca)

    def test_completo(self):
        """Con las ruedas en [[joints]] y /odom, solo queda el aviso de la rueda loca; y si se declara, ninguno."""
        self.assertEqual(len(self.tutorial(RUEDAS + ODOM).warnings), 1)
        loca = '\n[[frame]]\nname = "rueda_loca"\nparent = "robot"\n'
        for extra in (loca + 'topic = "/loca"\n', loca + "xyz = [-0.07, 0, -0.02]\noverride = true\n"):
            cfg = self.tutorial(RUEDAS + ODOM + extra)
            self.assertEqual(cfg.warnings, [])
            self.assertEqual(cfg.frames[-1].name, "rueda_loca")

    def test_odom_y_map(self):
        """El cuerpo libre puede colgar de odom y map, que el modelo no conoce."""
        resto = ('\n[[frame]]\nname = "map"\n\n[[frame]]\nname = "odom"\nparent = "map"\ntopic = "/loc"\n'
                 + ODOM.replace("world", "odom"))
        cfg = self.tutorial(RUEDAS + resto)
        self.assertEqual(fm.Tree(frame_tree(cfg)).path("imu", "map").names, ["imu", "robot", "odom", "map"])

    def test_lo_que_quedaria_fijo(self):
        """Olvidar topic en un cuerpo libre lo dejaría fijo en un lugar falso: es un error, salvo con override."""
        texto = TUTORIAL.read_text(encoding="utf-8")
        for sin, queda in ((ODOM.replace('topic = "/odom"\n', ""), "quedaría fijo en 'world'"),
                           (ODOM.replace('topic = "/odom"\n', "xyz = [0, 0, 1]\n"), "quedaría fijo en 'world'"),
                           ('\n[[frame]]\nname = "robot"\n', "quedaría como una raíz"),
                           (ODOM.replace("topic", "joint").replace("/odom", "rueda_izq") + "axis = [0, 0, 1]\n" + RUEDAS,
                            "lo movería la articulación 'rueda_izq'")):
            with self.subTest(sin):
                self.error(sin, "'robot' se mueve libre en el modelo del robot (", "robot.xml:", queda, "topic = ",
                           "override = true", modelo=texto, nombre="robot.xml", linea=9)
        self.error(ODOM.replace('topic = "/odom"\n', 'profile = "sim"\n'), "en el perfil 'sim'", "quedaría fijo",
                   modelo=texto, nombre="robot.xml")
        for quieto in (ODOM.replace("topic = \"/odom\"", "override = true"), '\n[[frame]]\nname = "robot"\noverride = true\n'):
            self.assertEqual(len(self.tutorial(RUEDAS + quieto).warnings), 1)
        # Lo mismo con uno que no cabe
        self.error('\n[[frame]]\nname = "rueda_loca"\nparent = "robot"\nxyz = [0, 0, 1]\n', "'rueda_loca' está en el modelo",
                   "no cabe", "quedaría fijo en 'robot'", "override = true", modelo=texto, nombre="robot.xml", linea=9)

    def test_dos_raices(self):
        """NO_PATH nombra las dos raíces y dice qué [[frame]] las une."""
        cfg = self.tutorial(ODOM.replace("world", "odom") + '\n[[frame]]\nname = "odom"\n')
        with self.assertRaises(fm.FrameError) as ctx:
            fm.Tree(frame_tree(cfg)).path("imu", "world")
        self.assertEqual(ctx.exception.reason, "NO_PATH")
        self.assertIn("a la raíz 'odom' y el otro a 'world'", ctx.exception.text)
        self.assertIn('[[frame]] con name = "world", parent = "odom"', ctx.exception.text)
        cfg = self.tutorial(ODOM.replace("world", "odom") + '\n[[frame]]\nname = "odom"\n'
                            '\n[[frame]]\nname = "world"\nparent = "odom"\nxyz = [1, 0, 0]\n')
        self.assertEqual(fm.Tree(frame_tree(cfg)).path("imu", "world").names, ["imu", "robot", "odom", "world"])

    def test_nombrar_la_rueda_loca(self):
        for resto in ('\n[[frame]]\nname = "x"\nparent = "rueda_loca"\n', '\n[[topic]]\nname = "/x"\nframe = "rueda_loca"\n'):
            with self.assertRaises(ConfigError) as ctx:
                self.tutorial(resto)
            self.assertRegex(str(ctx.exception), r"^robot\.toml:9: .*'rueda_loca', que está en el modelo del robot \(.*robot\.xml"
                                                 r":\d+\) y no cabe en el árbol: .*de bola.*Escribe .* \[\[frame\]\]")

    def test_agmen_frame_list(self):
        toml = self.poner(TUTORIAL.read_text(encoding="utf-8"), RUEDAS + ODOM, "robot.xml")
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            self.assertEqual(main(["frame", "list", str(toml)]), 0)
        self.assertIn("camara_optical", out.getvalue())
        self.assertNotIn("rueda_loca", out.getvalue())
        self.assertEqual(err.getvalue().count("rueda_loca' del modelo queda fuera"), 1)


class TestUnion(Caso):
    BOLA = URDF.replace('<joint name="codo" type="continuous">', '<joint name="codo" type="planar">')

    def test_urdf(self):
        cfg = self.cargar(URDF, BRAZO)
        self.assertEqual([(f.name, f.joint) for f in cfg.frames],
                         [("base", ""), ("brazo", "hombro"), ("antebrazo", "codo"), ("dedo", "pinza"), ("camara", "")])
        self.assertEqual(cfg.warnings, [])

    def test_agrega_los_suyos_en_cualquier_orden(self):
        a = '\n[[frame]]\nname = "gafas"\nparent = "camara"\nxyz = [0, 0, 0.1]\n'
        b = '\n[[topic]]\nname = "/foto"\nframe = "camara"\n'
        uno, dos = self.cargar(URDF, BRAZO + a + b), self.cargar(URDF, b + a + BRAZO)
        self.assertEqual(uno.frames, dos.frames)
        self.assertEqual(uno.frames[-1].name, "gafas")

    def test_articulacion_sin_joints(self):
        cfg = self.cargar(URDF, BRAZO.replace('"codo", ', ""))
        self.assertEqual(len(cfg.warnings), 1)
        self.assertRegex(cfg.warnings[0], r"no están en ningún \[\[joints\]\] del perfil 'real': codo\..*\(antebrazo\)")
        with self.assertRaises(fm.FrameError) as ctx:
            fm.Tree(frame_tree(cfg)).path("dedo", "base")
        self.assertEqual(ctx.exception.reason, "NO_DATA")

    def test_joints_que_no_estan(self):
        mal = BRAZO.replace("codo", "coco")
        self.error(mal, "[[joints]] 'brazo' nombra 'coco'", "¿Quisiste decir 'codo'?", linea=9)
        self.error(BRAZO.replace("codo", "xyz"), "Las del modelo: hombro, codo, pinza", "joint = \"xyz\"", linea=9)
        self.error(BRAZO.replace("codo", "tornillo"), "de un solo eje", linea=9)
        # En otro perfil también, y si un [[frame]] la declara, vale
        self.error(mal + 'profile = "sim"\n', "'coco'", linea=9)
        garra = '\n[[frame]]\nname = "garra"\nparent = "dedo"\njoint = "garra"\naxis = [1, 0, 0]\n'
        cfg = self.cargar(URDF, BRAZO.replace('"codo"', '"codo", "garra"') + garra)
        self.assertEqual((cfg.frames[-1].joint, cfg.warnings), ("garra", []))

    def test_override(self):
        otro = '\n[[frame]]\nname = "brazo"\nparent = "base"\nxyz = [1, 0, 0]\n'
        self.error(BRAZO + otro, "'brazo' ya viene del modelo del robot (", "brazo.urdf:7)", "override = true",
                   linea=linea(BRAZO + otro, 'name = "brazo"\nparent'))
        cfg = self.cargar(URDF, BRAZO + otro + "override = true\n")
        self.assertEqual([f.name for f in cfg.frames], ["base", "antebrazo", "dedo", "camara", "brazo"])
        self.assertEqual(cfg.frames[-1].translation, (1, 0, 0))
        nada = otro.replace('"brazo"', '"braso"') + "override = true\n"
        self.error(BRAZO + nada, "el modelo no tiene ninguno llamado 'braso'", "¿Quisiste decir 'brazo'?")

    def test_la_raiz_del_modelo(self):
        """Colgarla de odom no pide override, porque el modelo no dice dónde está; repetirla sin parent, es un error."""
        base = '\n[[frame]]\nname = "odom"\n\n[[frame]]\nname = "base"\nparent = "odom"\ntopic = "/odom"\n'
        for extra in ("", "override = true\n"):
            tree = fm.Tree(frame_tree(self.cargar(URDF, BRAZO + base + extra)))
            self.assertEqual(tree.path("camara", "odom").names, ["camara", "antebrazo", "brazo", "base", "odom"])
        self.error(BRAZO + '\n[[frame]]\nname = "base"\n', "'base' ya viene del modelo", "es una raíz", "ponle parent")
        # Otro que no es la raíz: el error dice cuál es
        texto = self.error(BRAZO + base.replace('"base"', '"brazo"'), "'brazo' ya viene del modelo", "override = true",
                           "en el modelo es la raíz 'base': es a ese")
        self.assertNotIn("libre", texto)

    def test_articulacion_con_dos_puntos(self):
        """'robot0:codo', como en los modelos que ponen un prefijo."""
        con = [x.replace('"codo"', '"robot0:codo"') for x in (URDF, BRAZO)]
        cfg = self.cargar(*con)
        self.assertEqual((cfg.frames[2].joint, cfg.warnings), ("robot0:codo", []))
        self.assertEqual(fm.Tree(frame_tree(cfg)).path("dedo", "base").topics, ["/brazo/estado"])

    def test_dos_marcos_con_la_misma_articulacion(self):
        otro = '\n[[frame]]\nname = "x"\nparent = "base"\njoint = "codo"\naxis = [1, 0, 0]\n'
        self.error(BRAZO + otro, "'codo' mueve a dos marcos, 'antebrazo' y 'x'", "El otro viene del modelo")
        # Un <mimic> sí mueve dos, porque lo dice el modelo
        mimic = URDF.replace("</robot>", '<link name="dedo2"/><joint name="pinza2" type="prismatic"><parent link="antebrazo"/>'
                             '<child link="dedo2"/><axis xyz="0 1 0"/><limit lower="0" upper="1" effort="1" velocity="1"/>'
                             '<mimic joint="pinza" multiplier="-1"/></joint></robot>')
        self.assertEqual([f.name for f in self.cargar(mimic, BRAZO).frames if f.joint == "pinza"], ["dedo", "dedo2"])

    def test_lo_que_no_cabe(self):
        """Queda fuera con lo que cuelga; es un error si robot.toml lo nombra; y un [[frame]] lo trae de vuelta."""
        brazo = BRAZO.replace('"codo", ', "")
        cfg = self.cargar(self.BOLA, brazo)
        self.assertEqual([f.name for f in cfg.frames], ["base", "brazo"])
        self.assertIn("'antebrazo' del modelo queda fuera de /frames, con lo que cuelga de él (dedo, camara): ", cfg.warnings[0])
        self.error(brazo + '\n[[topic]]\nname = "/foto"\nframe = "camara"\n', "frame = 'camara', que está en el modelo",
                   "cuelga de 'antebrazo', y ", 'Escribe en robot.toml un [[frame]] con name = "antebrazo"', modelo=self.BOLA)
        self.error(brazo + '\n[[frame]]\nname = "x"\nparent = "antebrazo"\n', "cuelga de 'antebrazo', que está en el modelo",
                   'parent = "brazo"', modelo=self.BOLA)
        suyo = '\n[[frame]]\nname = "antebrazo"\nparent = "brazo"\ntopic = "/antebrazo"\n'
        cfg = self.cargar(self.BOLA, brazo + suyo)
        self.assertEqual(([f.name for f in cfg.frames], cfg.warnings), (["base", "brazo", "dedo", "camara", "antebrazo"], []))

    def test_muchos_que_no_caben(self):
        texto = "<robot><link name='base'/>" + "".join(
            f"<link name='b{i}'/><joint name='j{i}' type='planar'><parent link='base'/><child link='b{i}'/></joint>"
            for i in range(30)) + "</robot>"
        avisos = self.cargar(texto).warnings
        self.assertEqual(len(avisos), 6)
        self.assertIn("y 25 más quedan fuera", avisos[-1])
        self.assertIn("b5, b6, ", avisos[-1])
        self.assertIn(", b28, b29. Al declarar los de arriba", avisos[-1])

    def test_perfiles(self):
        """El modelo vale en todos; lo de robot.toml, en el suyo."""
        suyo = '\n[[frame]]\nname = "antebrazo"\nparent = "brazo"\ntopic = "/a"\nprofile = "sim"\n'
        resto = BRAZO.replace('"codo", ', "") + suyo
        self.assertEqual([f.name for f in self.cargar(self.BOLA, resto).frames], ["base", "brazo"])
        self.assertEqual(len(self.cargar(self.BOLA, resto, profile="sim").frames), 5)
        # Un marco para todos que cuelga de uno que solo está en sim
        fijo = '\n[[frame]]\nname = "x"\nparent = "dedo"\n'
        self.error(resto + fijo, "cuelga de 'dedo', que está en el modelo", modelo=self.BOLA)
        self.cargar(self.BOLA, resto + fijo, profile="sim")
        self.error(resto.replace('"sim"', '"real"') + fijo + 'profile = "sim"\n', "en el perfil 'sim'", modelo=self.BOLA)

    def test_avisos_del_modelo(self):
        cfg = self.cargar(URDF.replace("</robot>", '<sensor name="s"/></robot>'), BRAZO)
        self.assertEqual(len(cfg.warnings), 1)
        self.assertIn("los <sensor> de un URDF no dan marcos", cfg.warnings[0])


MIMIC = URDF.replace("</robot>", '''<link name="dedo2"/><joint name="pinza2" type="prismatic"><parent link="antebrazo"/>
<child link="dedo2"/><axis xyz="0 1 0"/><limit lower="0" upper="1" effort="1" velocity="1"/>
<mimic joint="pinza" multiplier="-1"/></joint></robot>''')


def tabla(name: str, parent: str | None = None, **campos) -> str:
    """Una tabla [[frame]]. Los valores se escriben con JSON, que para textos, números y listas es TOML."""
    campos = {"name": name, **({"parent": parent} if parent else {}), **campos}
    return "\n[[frame]]\n" + "".join(f"{k} = {json.dumps(v)}\n" for k, v in campos.items())


class TestCorregirElModelo(Caso):
    """§5.2, "Corregir desde robot.toml lo que trae el modelo": nada queda en un lugar falso sin decirlo."""

    def marcos(self, cfg) -> dict:
        return {f.name: f for f in cfg.frames}

    # --- Las cámaras ---

    @con_mujoco
    def test_recalibrar_una_camara(self):
        """Con override y solo xyz, la cámara sigue viendo al frente; y otro marco óptico colgado de ella da lo mismo."""
        texto = TUTORIAL.read_text(encoding="utf-8")
        for extra, optico, x in (("", "camara_optical", 0.105),
                                 (tabla("camara", "robot", xyz=[0.11, 0, 0.02], override=True), "camara_optical", 0.11),
                                 (tabla("otro", "camara", optical=True), "otro", 0.105),
                                 (tabla("camara_optical", "camara", optical=True, override=True), "camara_optical", 0.105)):
            with self.subTest(extra):
                tree = fm.Tree(frame_tree(self.cargar(texto, RUEDAS + ODOM + extra, "robot.xml")))
                t = tree.path(optico, "robot").resolve({})
                for eje, ve in (((0, 0, 1), (1, 0, 0)), ((1, 0, 0), (0, -1, 0)), ((0, 1, 0), (0, 0, -1))):
                    self.assertLess(math.dist(fm.rotate(t.rotation, eje), ve), 1e-9)       # al frente, derecha y abajo
                self.assertLess(math.dist(t.translation, (x, 0, 0.02)), 1e-9)

    # --- Lo que no se escribe, con override ---

    def lineas(self, cfg) -> list[str]:
        """Lo que dice agmen run de los marcos corregidos."""
        return [x for x in joints_lines(cfg) if x.startswith("marco corregido")]

    @con_mujoco
    def test_camara_inclinada(self):
        """Corregir solo la posición no le quita el giro; corregir solo el giro no la mueve; y para cero, se escribe."""
        texto = ('<mujoco><worldbody><body name="b" pos="0 0 1"><geom size=".1"/><camera name="camara" pos="0.1 0 0.2" '
                 'xyaxes="0 -1 0 0.5 0 0.866025"/></body></worldbody></mujoco>')
        for campos, xyz, rpy, dice in (
                ({"xyz": [0.11, 0, 0.2]}, (0.11, 0, 0.2), (0, 30, 0), "xyz de tu robot.toml; giro del modelo [0, 30, 0]"),
                ({"rpy_deg": [0, 28, 0]}, (0.1, 0, 0.2), (0, 28, 0), "xyz del modelo [0.1, 0, 0.2]; giro de tu robot.toml"),
                ({}, (0.1, 0, 0.2), (0, 30, 0), "xyz del modelo [0.1, 0, 0.2]; giro del modelo [0, 30, 0]"),
                ({"xyz": [0, 0, 0], "rpy_deg": [0, 0, 0]}, (0, 0, 0), (0, 0, 0), None)):
            with self.subTest(campos):
                cfg = self.cargar(texto, tabla("camara", "b", override=True, **campos), "m.xml")
                f = self.marcos(cfg)["camara"]
                self.assertLess(math.dist(f.translation, xyz), 1e-9)
                self.assertLess(math.dist(fm.rpy_deg(f.rotation), rpy), 1e-3)
                self.assertEqual((self.lineas(cfg), cfg.warnings), ([f"marco corregido, camara: {dice}"] if dice else [], []))

    def test_con_otro_padre_no_se_toma(self):
        for campos, falta in (({}, "no dice xyz ni rpy_deg"), ({"xyz": [0, 0, 1]}, "no dice rpy_deg"),
                              ({"quat": [0, 0, 0, 1]}, "no dice xyz")):
            resto = BRAZO + tabla("camara", "brazo", override=True, **campos)
            self.error(resto, "'camara' reemplaza al del modelo", falta, "brazo.urdf:13) midió dónde está desde 'antebrazo', y no "
                       "desde 'brazo'", "Escribe los dos, xyz y rpy_deg", "[0, 0, 0]", linea=linea(resto, 'name = "camara"'))
        cfg = self.cargar(URDF, BRAZO + tabla("camara", "brazo", xyz=[0, 0, 1], rpy_deg=[0, 0, 0], override=True))
        self.assertEqual((self.marcos(cfg)["camara"].rotation, self.lineas(cfg)), ((0, 0, 0, 1), []))
        self.error(BRAZO + tabla("camara", "antebraso", xyz=[0, 0, 1], override=True), "¿Quisiste decir 'antebrazo'?")
        # No aplica con topic, ni a la raíz, ni si se vuelve una raíz
        for name, campos in (("camara", {"parent": "brazo", "topic": "/c"}), ("camara", {}), ("base", {"parent": "x"})):
            cfg = self.cargar(URDF, BRAZO + tabla("x") + tabla(name, override=True, **campos))
            self.assertEqual((self.marcos(cfg)[name].translation, self.lineas(cfg)), ((0, 0, 0), []))

    @con_mujoco
    def test_lo_que_se_toma_contra_mujoco(self):
        """La postura que se toma es la de la articulación en cero, no la de ref: con joint, el marco se sigue moviendo igual
        que en MuJoCo; fijo, queda donde está con ella en 0. También uno que no cabe."""
        brazo = agmen_model.load_model(self.poner(MJCF, nombre="brazo.xml").with_name("brazo.xml"))
        frames = {f.name: f for f in brazo.frames}
        self.assertNotEqual(frames["brazo"].rotation, frames["antebrazo"].rotation)
        for name, joint in (("brazo", "hombro"), ("dedo", "pinza"), ("base", ""), ("antebrazo", "")):
            f = frames[name]
            xyz, quat = f.rest or (f.translation, f.rotation)
            for campos in ({}, {"xyz": xyz}, {"quat": quat}):
                for mueve in ({"joint": joint}, {}) if joint else ({},):
                    with self.subTest(name, campos=campos, mueve=mueve):
                        extra = tabla(name, f.parent, override=True, **campos, **mueve)
                        TestContraMuJoCo.comparar(self, MJCF, BRAZO + extra, "brazo.xml", "world", veces=5)
                        dicho, = self.lineas(self.cargar(MJCF, BRAZO + extra, "brazo.xml"))
                        con = {"brazo": ", con 'hombro' en 0", "dedo": ", con 'pinza' en 0", "base": "",
                               "antebrazo": ", con 'codo' en 0"}[name]
                        self.assertTrue(dicho.endswith(("]" if not campos or "quat" not in campos else "robot.toml") + con), dicho)

    @con_mujoco
    def test_libre_y_perdido(self):
        """Uno libre queda donde empieza en el modelo. Si el modelo no sabe dónde está, se piden los dos."""
        cfg = self.cargar(TUTORIAL.read_text(encoding="utf-8"), RUEDAS + tabla("robot", "world", override=True), "robot.xml")
        self.assertTrue(self.lineas(cfg)[0].endswith(", donde empieza en el modelo"))
        self.assertGreater(self.marcos(cfg)["robot"].translation[2], 0)
        self.error(tabla("b", "world", xyz=[0, 0, 1], override=True), "no dice rpy_deg", "no dice dónde está", "Escribe los dos",
                   modelo='<mujoco><worldbody><body><joint name="x"/><geom size=".1"/><body name="b"/></body></worldbody></mujoco>',
                   nombre="m.xml")

    @con_mujoco
    def test_uno_que_no_cabe_declarado_con_joint(self):
        """Sin override, porque el modelo lo dejó fuera, vale la misma regla: lo que falta se toma del modelo; con otro padre,
        o si el modelo no sabe dónde está, se piden los dos."""
        base = ('<mujoco><worldbody><body name="base" pos="1 2 3" euler="0 0 90"><joint name="x" type="slide" axis="1 0 0" '
                'ref=".5"/><joint name="giro" axis="0 0 1"/><geom size=".1"/><body name="torre" pos="0 0 .3"/></body>'
                '</worldbody></mujoco>')
        grupo = grupo_de("giro")
        for campos, dicho in (({}, "xyz del modelo [1, 1.5, 3]; giro del modelo [0, 0, 90]"),
                              ({"xyz": [1, 1.5, 3]}, "xyz de tu robot.toml; giro del modelo [0, 0, 90]"),
                              ({"rpy_deg": [0, 0, 90]}, "xyz del modelo [1, 1.5, 3]; giro de tu robot.toml")):
            with self.subTest(campos):
                suyo = tabla("base", "world", joint="giro", **campos)
                self.assertEqual(self.lineas(self.cargar(base, grupo + suyo, "b.xml")),
                                 [f"marco corregido, base: {dicho}, con 'x', 'giro' en 0"])
                TestContraMuJoCo.comparar(self, base, grupo + suyo, "b.xml", "world", veces=5)
        # El eje también es el de esa postura: con ref en el giro, x no va por el eje x del cuerpo
        TestContraMuJoCo.comparar(self, base.replace('axis="0 0 1"', 'axis="0 1 1" ref="70"'), grupo_de("x")
                                  + tabla("base", "world", joint="x"), "b.xml", "world", veces=5)
        riel = tabla("riel", "world", joint="x", axis=[1, 0, 0])
        self.error(grupo_de("x", "giro") + riel + tabla("base", "riel", joint="giro", xyz=[0, 0, 0]), "'base'", "no dice rpy_deg",
                   "desde 'world', y no desde 'riel'", "Escribe los dos", modelo=base, nombre="b.xml")
        perdido = ('<mujoco><worldbody><body><joint name="x"/><geom size=".1"/><body name="b"><joint name="g"/><geom size=".1"/>'
                   '</body></body></worldbody></mujoco>')
        self.error(grupo_de("g") + tabla("b", "world", joint="g", axis=[0, 0, 1]), "no dice xyz ni rpy_deg", "no dice dónde está",
                   modelo=perdido, nombre="m.xml")

    @con_mujoco
    def test_articulacion_que_no_gira_en_el_origen(self):
        """Un marco solo gira en su origen: al moverse se apartaría de MuJoCo. Es un error con las tablas exactas, y con
        override, un aviso. También si la aparta el ref de una deslizante que va después."""
        cuerpo = ('<mujoco><worldbody><body name="b" pos="1 0 0" euler="0 20 0">{}<geom size=".1"/></body></worldbody></mujoco>')
        for nombres, dentro, punto in (
                ("j", '<joint name="j" axis="0 0 1" pos="0.5 0 0"/>', "[0.5, 0, 0]"),
                ("jk", '<joint name="j" axis="0 0 1"/><joint name="k" type="slide" axis="1 0 0" ref=".3"/>', "[0.3, 0, 0]")):
            for campos in ({}, {"xyz": [1, 0, 0], "rpy_deg": [0, 20, 0], "axis": [0, 0, 1]}):
                with self.subTest(punto, campos=campos):
                    texto, grupo = cuerpo.format(dentro), grupo_de(*nombres)
                    suyo = tabla("b", "world", joint="j", **campos)
                    e = self.error(grupo + suyo, "'b' dice joint = \"j\"", "m.xml:1) esa articulación no gira en el origen de 'b'",
                                   f"pasa por {punto}", "override = true", modelo=texto, nombre="m.xml",
                                   linea=linea(grupo + suyo, 'joint = "j"', "m.xml"))
                    tablas = grupo + "\n" + e[e.index("  [[frame]]"):e.index("Si de verdad")]
                    self.assertEqual(self.cargar(texto, tablas, "m.xml").warnings, [])
                    TestContraMuJoCo.comparar(self, texto, tablas, "m.xml", "world", veces=5)
                    avisos = self.cargar(texto, grupo + suyo + "override = true\n", "m.xml").warnings
                    self.assertEqual(sum(punto in a and "Vale lo de robot.toml" in a for a in avisos), 1)
        # Sobre su eje, o si la que va después no lleva ref, un marco sí la puede seguir
        for dentro in ('<joint name="j" axis="0 0 1" pos="0 0 .5"/><joint name="k" axis="1 0 0"/>',
                       '<joint name="j" axis="0 0 1"/><joint name="k" type="slide" axis="1 0 0"/>'):
            suyo = grupo_de("j") + tabla("b", "world", joint="j")
            self.assertEqual(self.cargar(cuerpo.format(dentro), suyo, "m.xml").warnings, [])
            TestContraMuJoCo.comparar(self, cuerpo.format(dentro), suyo, "m.xml", "world", veces=5)
        # Con una sin nombre no hay tablas que dar
        self.error(grupo_de("j") + tabla("b", "world", joint="j"), "no gira en el origen", "Muévelo con topic", nombre="m.xml",
                   modelo=cuerpo.format('<joint name="j" axis="0 0 1" pos="0.5 0 0"/><joint axis="1 0 0"/>'))

    def test_mimic_con_offset(self):
        """Con offset, 'su líder en cero' y 'la suya en cero' no son la misma postura: vale la de la articulación escrita."""
        for multiplier in (1, -1, 2):
            texto = MIMIC.replace('multiplier="-1"', f'multiplier="{multiplier}" offset="0.2"')
            grupo = BRAZO.replace('"pinza"', '"pinza", "pinza2"')
            cfg = self.cargar(texto, grupo + tabla("dedo2", "antebrazo", joint="pinza2", **({"override": True} if multiplier < 2 else {})))
            f = self.marcos(cfg)["dedo2"]
            self.assertEqual((f.translation, f.axis), ((0, 0, 0), (0, 1, 0)))
            self.assertTrue(self.lineas(cfg)[0].endswith("con 'pinza2' en 0"))
            if multiplier < 2:
                for campos in ({"joint": "pinza"}, {}):
                    cfg = self.cargar(texto, BRAZO + tabla("dedo2", "antebrazo", override=True, **campos))
                    self.assertEqual(self.marcos(cfg)["dedo2"].translation, (0, 0.2, 0))
                    self.assertTrue(self.lineas(cfg)[0].endswith("con 'pinza' en 0"))

    def test_lo_que_cuelga_de_uno_que_no_cabe(self):
        """El modelo sabe dónde está el dedo visto desde el antebrazo, y también quedó fuera. Pero si el antebrazo sí está, o
        en otro perfil, el error es el de siempre: ya viene del modelo."""
        grupo, dedo = BRAZO.replace('"codo", ', ""), tabla("dedo", "antebrazo", joint="pinza")
        self.error(grupo + dedo.replace('"antebrazo"', '"brazo"'), "no dice xyz ni rpy_deg", "desde 'antebrazo'",
                   modelo=TestUnion.BOLA)
        self.error(grupo + dedo, "cuelga de 'antebrazo', que está en el modelo", modelo=TestUnion.BOLA)
        for profile in ({}, {"profile": "sim"}):
            suyo = tabla("antebrazo", "brazo", topic="/a", **profile)
            for padre in ("antebrazo", "brazo"):
                self.error(grupo + suyo + tabla("dedo", padre, joint="pinza", axis=[0, -1, 2], **profile),
                           "'dedo' ya viene del modelo", modelo=TestUnion.BOLA, profile=profile.get("profile"))

    def test_se_dice_una_vez(self):
        """En agmen run, como información y no como aviso; y solo en el perfil del [[frame]]."""
        resto = BRAZO + tabla("camara", "antebrazo", xyz=[0, 0, 1], override=True, profile="sim")
        self.assertEqual(self.lineas(self.cargar(URDF, resto)), [])
        cfg = self.cargar(URDF, resto, profile="sim")
        self.assertEqual(self.lineas(cfg), ["marco corregido, camara: xyz de tu robot.toml; giro del modelo [0, 68.75, 0]"])
        self.assertEqual(cfg.warnings, [])

    # --- Articulaciones de más de un eje ---

    @con_mujoco
    def test_articulacion_de_bola(self):
        texto = TUTORIAL.read_text(encoding="utf-8")
        bola = RUEDAS.replace('"rueda_der"', '"rueda_loca", "rueda_der"')
        loca = tabla("rueda_loca", "robot", joint="rueda_loca", axis=[0, 1, 0])
        self.error(bola + loca, "el marco 'rueda_loca' dice joint = \"rueda_loca\"", "robot.xml:", "es de bola", "topic = ",
                   modelo=texto, nombre="robot.xml", linea=linea(bola + loca, 'joint = "rueda_loca"', "robot.xml"))
        for extra in ("", tabla("rueda_loca", "robot", topic="/loca")):
            self.error(bola + extra, "[[joints]] 'ruedas' nombra 'rueda_loca'", "es de bola", "Quítala de [[joints]]", modelo=texto,
                       nombre="robot.xml", linea=linea(bola, 'name = "ruedas"', "robot.xml"))
        self.error(BRAZO, "nombra 'codo'", "es plana", modelo=TestUnion.BOLA)

    # --- joint_type y axis ---

    def test_toma_lo_que_no_se_escribe(self):
        """Reemplazar al dedo, que se desliza, sin joint_type no lo vuelve giratorio; y el eje es el del modelo."""
        eje = (0, -1 / math.sqrt(5), 2 / math.sqrt(5))
        for campos in ({}, {"joint_type": "prismatic"}, {"axis": [0, -1, 2]}, {"axis": [0, -0.45, 0.89]}):
            with self.subTest(campos):
                cfg = self.cargar(URDF, BRAZO + tabla("dedo", "antebrazo", joint="pinza", xyz=[0.021, 0, 0.3], override=True,
                                                      **campos))
                dedo = self.marcos(cfg)["dedo"]
                self.assertEqual((dedo.joint_type, cfg.warnings), ("prismatic", []))
                self.assertLess(math.dist(dedo.axis, eje), 0.01)

    def test_con_otro_nombre(self):
        """En otro marco, el tipo se toma igual; el eje se pide, porque se mide en los ejes de ese marco."""
        quieto = tabla("dedo", "antebrazo", xyz=[0, 0, 0.3], override=True)
        mal = BRAZO + quieto + tabla("riel", "antebrazo", joint="pinza")
        self.error(mal, "[[frame]] 'riel': falta 'axis'", "El modelo dice [0, -0.4472, 0.8944], pero en los ejes de 'dedo' (",
                   "brazo.urdf:11)", "escríbelo en los de 'riel'", linea=linea(mal, 'name = "riel"'))
        bien = BRAZO + tabla("riel", "antebrazo", joint="pinza", axis=[1, 0, 0]) + quieto.replace('"antebrazo"', '"riel"') + "rpy_deg = [0, 0, 0]\n"
        cfg = self.cargar(URDF, bien)
        self.assertEqual((self.marcos(cfg)["riel"].joint_type, cfg.warnings), ("prismatic", []))
        mal = bien.replace("axis = [1, 0, 0]", 'axis = [1, 0, 0]\njoint_type = "revolute"')
        texto = self.error(mal, 'con joint_type = "revolute"', 'joint_type = "prismatic"', "brazo.urdf:11", "Quita joint_type",
                           "corrígelo", linea=linea(mal, 'name = "riel"'))
        self.assertNotIn("override", texto)          # un marco con nombre nuevo no lo acepta

    def test_contradecir_al_modelo(self):
        """Con override vale lo de robot.toml, y se avisa con los dos valores. El eje al revés también contradice."""
        for campos, dos in (({"joint_type": "revolute"}, ('"revolute"', '"prismatic"')),
                            ({"axis": [0, 1, -2]}, ("[0, 0.4472, -0.8944]", "[0, -0.4472, 0.8944] (al revés)")),
                            ({"axis": [1, 0, 0], "joint_type": "revolute"}, ('"revolute" y axis = [1, 0, 0]', '"prismatic" y '))):
            with self.subTest(campos):
                resto = BRAZO + tabla("dedo", "antebrazo", joint="pinza", override=True, **campos)
                aviso, = self.cargar(URDF, resto).warnings
                for parte in (*dos, "brazo.urdf:11", "override = true", f"robot.toml:{linea(resto, 'name = ' + chr(34) + 'dedo')}: "):
                    self.assertIn(parte, aviso)
                self.assertIn("ya viene del modelo", self.error(resto.replace("override = true", "")))
        # En otro perfil, el aviso no sale; y el error, sí
        resto = BRAZO + tabla("dedo", "antebrazo", joint="pinza", override=True, axis=[1, 0, 0], profile="sim")
        self.assertEqual(self.cargar(URDF, resto).warnings, [])
        self.assertEqual(len(self.cargar(URDF, resto, profile="sim").warnings), 1)

    def test_eje_en_un_marco_girado(self):
        """El mismo eje físico, escrito en los ejes de un marco que robot.toml giró, no contradice al modelo."""
        q = fm.multiply(agmen_model.load_model(self.poner(URDF).with_name("brazo.urdf")).frames[2].rotation,
                        fm.about((0, 0, 1), math.pi / 2))
        cfg = self.cargar(URDF, BRAZO + tabla("antebrazo", "brazo", joint="codo", quat=q, axis=[0, -1, 0], override=True))
        self.assertEqual(cfg.warnings, [])

    @con_mujoco
    def test_eje_al_reves_en_uno_que_no_cabe(self):
        base = ('<mujoco><worldbody><body name="base"><joint name="x" type="slide" axis="1 0 0"/><joint name="giro" axis="0 0 1"/>'
                '<geom size=".1"/></body></worldbody></mujoco>')
        riel, aqui = tabla("riel", "world", joint="x", axis=[1, 0, 0]), {"xyz": [0, 0, 0], "rpy_deg": [0, 0, 0]}
        for eje, partes in (([0, 0, -1], ("[0, 0, -1]", "(al revés)")), ([0, 1, 0], ("[0, 1, 0]", "axis = [0, 0, 1]"))):
            self.error(grupo_de("x", "giro") + riel + tabla("base", "riel", joint="giro", axis=eje, **aqui), *partes, "Quita axis",
                       "o agrega override = true", modelo=base, nombre="b.xml")
        cfg = self.cargar(base, grupo_de("x", "giro") + riel + tabla("base", "riel", joint="giro", **aqui), "b.xml")
        self.assertEqual((cfg.warnings, [f.joint_type for f in cfg.frames]), ([], ["", "prismatic", "revolute"]))

    def test_sin_modelo_es_lo_de_siempre(self):
        toml = self.poner(URDF, BRAZO + tabla("raiz") + tabla("x", "raiz", joint="codo", axis=[0, 0, 1]))
        sin = toml.read_text(encoding="utf-8").replace('model = "brazo.urdf"\n', "")
        toml.write_text(sin, encoding="utf-8")
        self.assertEqual(load_config(toml).frames[1].joint_type, "revolute")
        toml.write_text(sin.replace("axis = [0, 0, 1]\n", ""), encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, r"^robot\.toml:\d+: \[\[frame\]\] 'x': falta 'axis'.*No hay uno por defecto"):
            load_config(toml)

    # --- Articulaciones que ya no mueven nada ---

    def test_articulacion_que_ya_no_mueve_nada(self):
        for campos, partes in (({"xyz": [0, 0, 0.4]}, ("que está fijo", 'escribe joint = "codo"')),
                               ({"joint": "hombro2", "axis": [1, 0, 0]}, ("que se mueve solo con 'hombro2'", "otro [[frame]]"))):
            with self.subTest(campos):
                resto = BRAZO.replace('"pinza"', '"pinza", "hombro2"') + tabla("antebrazo", "brazo", override=True, **campos)
                if "joint" not in campos:
                    resto = resto.replace(', "hombro2"', "")
                aviso, = self.cargar(URDF, resto).warnings
                for parte in ("la articulación 'codo' está en [[joints]]", "reemplazó a 'antebrazo'", "se enteran", *partes):
                    self.assertIn(parte, aviso)
                self.assertTrue(aviso.startswith(f"robot.toml:{linea(resto, 'antebrazo')}: "), aviso)
        # Con topic se sigue moviendo. Pero 'pinza' mueve a dos: si uno sale de un topic y el otro quedó fijo, ese no se entera
        cfg = self.cargar(URDF, BRAZO + tabla("antebrazo", "brazo", topic="/a", override=True))
        self.assertEqual(cfg.warnings, [])
        suyo = tabla("dedo", "antebrazo", topic="/d", override=True)
        self.assertEqual(self.cargar(MIMIC, BRAZO + suyo).warnings, [])
        aviso, = self.cargar(MIMIC, BRAZO + suyo + tabla("dedo2", "antebrazo", xyz=[0, 0, 1], override=True)).warnings
        self.assertIn("la articulación 'pinza' está en [[joints]]", aviso)
        self.assertIn("reemplazó a 'dedo2', que está fijo", aviso)
        # Si no está en [[joints]], o el marco quedó fuera (y ya tiene su aviso), no se dice
        cfg = self.cargar(URDF, BRAZO.replace('"codo", ', "") + tabla("antebrazo", "brazo", xyz=[0, 0, 0.4], override=True))
        self.assertEqual(cfg.warnings, [])
        cfg = self.cargar(TestUnion.BOLA, BRAZO.replace('"codo", ', ""))
        self.assertEqual(len(cfg.warnings), 1)

    @con_mujoco
    def test_base_plana_con_un_solo_marco(self):
        """Seguir solo el giro deja a la base en el origen: se dice con sus dos deslizamientos. También en frame list."""
        base = ('<mujoco><worldbody><body name="base"><joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" '
                'axis="0 1 0"/><joint name="giro" axis="0 0 1"/><geom size=".1"/></body></worldbody></mujoco>')
        toml = self.poner(base, grupo_de("x", "y", "giro") + tabla("base", "world", joint="giro", axis=[0, 0, 1]), "b.xml")
        aviso, = load_config(toml).warnings
        self.assertIn("las articulaciones 'x', 'y' están en [[joints]] y en el modelo, y ya no mueven ningún marco", aviso)
        self.assertIn("'giro'", aviso)
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            self.assertEqual(main(["frame", "list", str(toml)]), 0)
        self.assertIn("ya no mueven ningún marco", err.getvalue())

    # --- La raíz ---

    def test_raiz_sin_topic(self):
        """La raíz de un URDF con parent y nada más queda fija, y se avisa con las dos salidas."""
        odom = BRAZO + tabla("odom")
        aviso, = self.cargar(URDF, odom + tabla("base", "odom")).warnings
        for parte in ("'base', la raíz del modelo", "fija en 'odom'", "topic = ", "xyz = [0, 0, 0]"):
            self.assertIn(parte, aviso)
        for campos in ({"xyz": [0, 0, 0]}, {"rpy_deg": [0, 0, 0]}, {"topic": "/odom"}):
            self.assertEqual(self.cargar(URDF, odom + tabla("base", "odom", **campos)).warnings, [], campos)

    @con_mujoco
    def test_world_colgado_de_su_robot(self):
        """El mundo no cuelga del robot: ni directo, ni por un marco del robot, ni por uno de robot.toml."""
        texto = TUTORIAL.read_text(encoding="utf-8")
        libre = tabla("odom") + tabla("robot", "odom", topic="/odom")
        for extra, partes in ((tabla("world", "robot"), ("'robot' cuelga de 'world'",)),
                              (libre + tabla("world", "robot", xyz=[0, 0, 0]), ("'robot' cuelga de 'world'",)),
                              (libre + tabla("world", "imu", topic="/w"), ("'imu' cuelga de 'world'",)),
                              (libre + tabla("mesa", "imu") + tabla("world", "mesa"), ("'mesa' (que cuelga de 'imu')",))):
            with self.subTest(extra):
                self.error(RUEDAS + extra, "'world' cuelga de", "es al revés", "override = true", *partes, modelo=texto,
                           nombre="robot.xml", linea=linea(RUEDAS + extra, 'name = "world"', "robot.xml"))
        self.cargar(texto, RUEDAS + libre + tabla("world", "robot", override=True), "robot.xml")
        self.cargar(texto, RUEDAS + libre + tabla("mapa") + tabla("world", "mapa"), "robot.xml")

    # --- <mimic> ---

    def test_reemplazar_un_dedo_con_mimic(self):
        """La misma articulación mueve a los dos dedos en el modelo: reemplazar a cualquiera, o a los dos, no choca."""
        for dedos in (("dedo",), ("dedo2",), ("dedo", "dedo2")):
            with self.subTest(dedos):
                cfg = self.cargar(MIMIC, BRAZO + "".join(tabla(d, "antebrazo", joint="pinza", xyz=[0, 0, 0.3], override=True)
                                                         for d in dedos))
                m = self.marcos(cfg)
                self.assertEqual((cfg.warnings, m["dedo2"].axis), ([], (0, -1, 0)))      # al revés que su líder
                self.assertGreater(m["dedo"].axis[2], 0)
        self.error(BRAZO + tabla("dedo", "antebrazo", joint="pinza", override=True) + tabla("otro", "base", joint="pinza",
                                                                                            axis=[1, 0, 0]),
                   "'pinza' mueve a dos marcos", modelo=MIMIC)

    # --- La línea ---

    def test_linea_de_model_dentro_de_un_texto(self):
        toml = self.poner(URDF)
        toml.write_text('robot.model = "no.urdf"\nrobot.name = """\nmodel = "no.urdf"\n"""\n'
                        '[[node]]\nname = "a"\ncmd = "b"\n', encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, r"^robot\.toml: \[robot\] model: "):     # sin línea, antes que una falsa
            load_config(toml)
        toml.write_text("[robot]\nname = \'\'\'\nmodel = \"no.urdf\"\n\'\'\'\nmodel = \"no.urdf\"\n"
                        '[[node]]\nname = "a"\ncmd = "b"\n', encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, r"^robot\.toml:5: \[robot\] model: "):
            load_config(toml)


class TestErrores(Caso):
    def test_la_ruta(self):
        toml = self.poner(URDF)
        bien = toml.read_text(encoding="utf-8")
        for valor in ("3", '""', "true", '["a.urdf"]'):
            toml.write_text(bien.replace('"brazo.urdf"', valor), encoding="utf-8")
            with self.assertRaisesRegex(ConfigError, r"^robot\.toml:3: \[robot\] model es la ruta del modelo"):
                load_config(toml)
        toml.write_text(bien.replace("brazo.urdf", "no.urdf"), encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, r"^robot\.toml:3: \[robot\] model: .*no\.urdf: "):
            load_config(toml)
        toml.write_text(bien.replace("brazo.urdf", "a\\u0000b"), encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, r"^robot\.toml:3: \[robot\] model: "):
            load_config(toml)

    def test_ruta_relativa_a_robot_toml(self):
        (self.dir / "sim").mkdir()
        (self.dir / "robot").mkdir()
        (self.dir / "sim" / "b.urdf").write_text(URDF, encoding="utf-8")
        toml = self.dir / "robot" / "robot.toml"
        toml.write_text(ROBOT.format("../sim/b.urdf"), encoding="utf-8")
        self.assertEqual(len(load_config(toml).frames), 5)

    def test_modelo_roto(self):
        self.error("", "brazo.urdf:3: ", modelo="<robot>\n<link name='a'/>\n<link name='a/b'/></robot>", linea=3)
        self.error("", "brazo.urdf:2: ", "u0301", linea=3,
                   modelo="<robot>\n<link name='cama\u0301ra'/></robot>")

    def test_sin_mujoco(self):
        with mock.patch.dict(sys.modules, {"mujoco": None}):
            self.error("", "pip install", "URDF", modelo=MJCF, nombre="brazo.xml", linea=3)
            self.assertEqual(len(self.cargar(URDF, BRAZO).frames), 5)

    def test_una_sola_lectura(self):
        toml = self.poner(URDF, BRAZO + '\n[[topic]]\nname = "/x"\nprofile = ["sim", "banco"]\n')
        with mock.patch.object(agmen_model, "load_model", wraps=agmen_model.load_model) as leer:
            load_config(toml)
        self.assertEqual(leer.call_count, 1)

    def test_sin_model_no_se_carga_nada(self):
        """Ni agmen.model ni mujoco, aunque haya marcos; y con un URDF, mujoco tampoco."""
        toml = self.poner(URDF, '\n[[frame]]\nname = "extra"\n')
        con = toml.read_text(encoding="utf-8")
        code = ("import sys; from agmen.run import load_config; load_config(sys.argv[1]); "
                "print(*(m in sys.modules for m in ('agmen.model', 'mujoco')))")
        for texto, sale in ((con, "True False"), (con.replace('model = "brazo.urdf"\n', ""), "False False")):
            toml.write_text(texto, encoding="utf-8")
            out = subprocess.run([sys.executable, "-c", code, str(toml)], capture_output=True, text=True,
                                 env={**os.environ, "PYTHONPATH": str(HERE)})
            self.assertEqual((out.stdout.strip(), out.stderr), (sale, ""))

    def test_numeros_finitos(self):
        """Ningún NaN de los marcos que no caben llega al árbol."""
        tree = frame_tree(self.cargar(TestUnion.BOLA, BRAZO.replace('"codo", ', "")))
        for f in tree.frames:
            self.assertTrue(math.isfinite(f.translation.x) and math.isfinite(f.rotation.w))


if __name__ == "__main__":
    unittest.main()
