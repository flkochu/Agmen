"""/frames y agmen frame (RFC 0013 §3.7 y §3.8): agmen.frames_tree, frames_math, frames_pub y frames_cmd.

- El árbol de un robot.toml como FrameTree, y su `version`: la misma en otro proceso, con el último bit de cada cuenta
  cambiado y con el archivo en otro orden; distinta con cualquier cambio de verdad.
- Un /frames que llegó de cualquiera: checked_tree deja solo lo que sirve y dice lo demás.
- Las cuentas, contra matrices de NumPy, con árboles al azar (fijos, topics y articulaciones).
- Quién puede usar /frames y /tf (el hub y robot.toml), y el tipo de los topics que mueven un marco.
- El publicador: quien llega tarde, el reloj de simulación en pausa, dos publicadores, el cierre.
- agmen run --play: con /frames y sin él, igual y distinto del de hoy.
- agmen frame list y echo, con un hub de verdad en este proceso.

    python -m unittest discover -s python
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import math
import os
import random
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import agmen  # noqa: E402
from agmen import clock, frames_cmd, frames_config, frames_pub, frames_tree, hub, msgs, play, pubsub, wire  # noqa: E402
from agmen import frames_math as fm  # noqa: E402
from agmen import hubproto as hp  # noqa: E402
from agmen.record import Recorder  # noqa: E402
from agmen.run import ConfigError, load_config, prepare_hub  # noqa: E402
from puertos_prueba import puerto_libre  # noqa: E402

try:
    import numpy as np
except ImportError:          # el CI lo instala; sin NumPy, esas pruebas se saltan y lo dicen
    np = None

MINIMO = '[robot]\nname = "r"\n\n[[node]]\nname = "motor"\ncmd = "./build/bin/motor"\n'
TABLAS = ['''
[[topic]]
name = "/imu"
type = "Imu"
frame = "imu"
''', '''
[[topic]]
name = "/camara"
frame = "camara_optical"
''', '''
[[joints]]
name = "patas"
state = "/patas/estado"
command = "/patas/cmd"
names = ["cadera", "rodilla"]
kp = 25.1
kd = 0.5
''', '''
[[joints]]
name = "brazo"
state = "/brazo/estado"
names = ["codo"]
''', '''
[[frame]]
name = "odom"
''', '''
[[frame]]
name = "base_link"
parent = "odom"
topic = "/odom"
hold_ms = 100
''', '''
[[frame]]
name = "imu"
parent = "base_link"
xyz = [0.01, 0.0, 0.05]
rpy_deg = [180, 0, 33]
''', '''
[[frame]]
name = "camara"
parent = "base_link"
xyz = [0.1, 0.0, 0.08]
rpy_deg = [0, 12.5, 0]
''', '''
[[frame]]
name = "camara_optical"
parent = "camara"
optical = true
''', '''
[[frame]]
name = "muslo"
parent = "base_link"
xyz = [0.1, 0.05, 0.0]
rpy_deg = [0, 0, 7]
joint = "cadera"
axis = [1, 2, 0.5]
''', '''
[[frame]]
name = "pie"
parent = "muslo"
xyz = [0.0, 0.0, -0.2]
joint = "rodilla"
axis = [0, 0, 1]
joint_type = "prismatic"
''']


def cargar(texto: str, profile=None):
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "robot.toml"
        path.write_text(texto, encoding="utf-8")
        return load_config(path, profile)


def arbol(tablas=TABLAS):
    return frames_tree.frame_tree(cargar(MINIMO + "".join(tablas)))


def esperar(que, segundos: float = 5.0) -> bool:
    end = time.monotonic() + segundos
    while time.monotonic() < end:
        if que():
            return True
        time.sleep(0.01)
    return bool(que())


class TestArbol(unittest.TestCase):
    def test_el_mensaje(self):
        t = arbol()
        self.assertEqual((t.robot, t.profile), ("r", "real"))
        self.assertEqual([f.name for f in t.frames], ["odom", "base_link", "imu", "camara", "camara_optical", "muslo",
                                                      "pie"])
        por = {f.name: f for f in t.frames}
        self.assertEqual((por["odom"].parent, por["odom"].kind), ("", msgs.FrameKind.FIXED))
        self.assertEqual((por["base_link"].kind, por["base_link"].topic, por["base_link"].hold_ms),
                         (msgs.FrameKind.TOPIC, "/odom", 100))
        self.assertEqual((por["pie"].kind, por["pie"].joint, por["pie"].joint_type, por["pie"].axis),
                         (msgs.FrameKind.JOINT, "rodilla", msgs.JointType.PRISMATIC, msgs.Vector3(0.0, 0.0, 1.0)))
        self.assertEqual(por["imu"].translation, msgs.Vector3(0.01, 0.0, 0.05))
        g = t.joints[0]
        self.assertEqual((g.name, g.state, g.command, g.names), ("patas", "/patas/estado", "/patas/cmd",
                                                                ["cadera", "rodilla"]))
        self.assertEqual((g.kp, g.kd), ([25.1, 25.1], [0.5, 0.5]))
        self.assertEqual((t.joints[1].command, t.joints[1].kp), ("", []))
        self.assertEqual([(x.topic, x.frame) for x in t.topics], [("/imu", "imu"), ("/camara", "camara_optical")])
        vuelta = msgs.FrameTree.decode_payload(bytes(t.encode_payload()))
        self.assertEqual(vuelta.frames, t.frames)
        self.assertEqual(frames_tree.tree_version(vuelta), t.version)      # kp viajó como f32

    def test_sin_marcos_no_hay_arbol(self):
        self.assertIsNone(frames_tree.frame_tree(cargar(MINIMO + '\n[[topic]]\nname = "/imu"\n')))
        solo_joints = frames_tree.frame_tree(cargar(MINIMO + TABLAS[2]))
        self.assertEqual((solo_joints.frames, len(solo_joints.joints)), ([], 1))

    def test_marcos_de_otra_fuente(self):
        """make_tree recibe la lista, venga de donde venga (después, del modelo del robot)."""
        cfg = cargar(MINIMO + "".join(TABLAS))
        t = frames_tree.make_tree(cfg.name, cfg.profile, list(cfg.frames), cfg.joints,
                                  [(x.name, x.frame) for x in cfg.topics if x.frame])
        self.assertEqual(t, arbol())


class TestVersion(unittest.TestCase):
    def test_cabe_en_javascript(self):
        for i in range(200):
            v = frames_tree.make_tree("r", "real", [], topics=[(f"/t{i}", "a")]).version
            self.assertTrue(0 < v < 2 ** 53)

    def test_en_otro_proceso(self):
        code = ("import sys; sys.path.insert(0, sys.argv[1]); import test_frames_publicar as t; print(t.arbol().version)")
        for semilla, nucleo in (("1", "pure"), ("2", "auto")):
            env = {**os.environ, "PYTHONHASHSEED": semilla, "PYTHONUTF8": "1"}
            env.pop("AGMEN_BACKEND", None)
            if nucleo == "pure":
                env["AGMEN_BACKEND"] = "pure"
            p = subprocess.run([sys.executable, "-c", code, str(HERE)], capture_output=True, text=True, env=env,
                               timeout=60)
            self.assertEqual((p.returncode, p.stdout.strip()), (0, str(arbol().version)), p.stderr)

    def test_no_cambia_nunca(self):
        """Un valor fijo: si cambia la cuenta, dos versiones de Agmen dirían que un mismo árbol es distinto."""
        self.assertEqual(arbol().version, VERSION_FIJA)

    def test_otro_orden_en_el_archivo(self):
        rng = random.Random(1)
        for _ in range(20):
            tablas = TABLAS[:]
            rng.shuffle(tablas)
            self.assertEqual(arbol(tablas).version, arbol().version)

    def test_el_ultimo_bit(self):
        """Otra plataforma: cada seno, coseno y raíz puede salir un bit arriba o abajo."""
        rng = random.Random(2)
        for _ in range(100):
            t = arbol()
            for f in t.frames:
                for v, campos in ((f.rotation, "xyzw"), (f.axis, "xyz")):
                    for c in campos:
                        x = getattr(v, c)
                        setattr(v, c, rng.choice((x, math.nextafter(x, 9), math.nextafter(x, -9), -x if not x else x)))
            self.assertEqual(frames_tree.tree_version(t), t.version)

    def test_cualquier_cambio(self):
        def poner(ruta, valor):
            def cambio(t):
                *antes, ultimo = ruta
                for r in antes:
                    t = t[r] if isinstance(r, int) else getattr(t, r)
                if isinstance(ultimo, int):
                    t[ultimo] = valor
                else:
                    setattr(t, ultimo, valor)
            return cambio

        cambios = {
            "nombre": poner(["frames", 2, "name"], "imu2"), "padre": poner(["frames", 2, "parent"], "odom"),
            "kind": poner(["frames", 1, "kind"], msgs.FrameKind.FIXED), "topic": poner(["frames", 1, "topic"], "/o"),
            "hold": poner(["frames", 1, "hold_ms"], 101), "joint": poner(["frames", 5, "joint"], "codo"),
            "joint_type": poner(["frames", 5, "joint_type"], msgs.JointType.PRISMATIC),
            "10 nanómetros": poner(["frames", 2, "translation", "x"], 0.01000001),
            "giro": poner(["frames", 2, "rotation", "x"], 0.9),
            "eje": poner(["frames", 6, "axis"], msgs.Vector3(0.0, 0.0, -1.0)),
            "grupo": poner(["joints", 0, "name"], "p"), "estado": poner(["joints", 0, "state"], "/x"),
            "comando": poner(["joints", 0, "command"], "/x"), "kp": poner(["joints", 0, "kp", 0], 25.2),
            "kd": poner(["joints", 0, "kd"], []),
            "orden de las articulaciones": lambda t: t.joints[0].names.reverse(),
            "topic del marco": poner(["topics", 0, "topic"], "/x"), "marco del topic": poner(["topics", 0, "frame"], "odom"),
            "un marco menos": lambda t: t.frames.pop(), "un grupo menos": lambda t: t.joints.pop(),
            "un topic menos": lambda t: t.topics.pop(),
            "un nombre corrido": lambda t: (poner(["joints", 0, "state"], "/patas/estado/patas/cmd")(t),
                                            poner(["joints", 0, "command"], "")(t)),
        }
        vistas = {arbol().version: "el original"}
        for nombre, cambio in cambios.items():
            t = arbol()
            cambio(t)
            v = frames_tree.tree_version(t)
            self.assertNotIn(v, vistas, nombre)
            vistas[v] = nombre

    def test_el_robot_y_el_perfil_no_cuentan(self):
        """§3.7: resume lo de abajo (frames, joints y topics)."""
        t = arbol()
        t.robot, t.profile = "otro", "sim"
        self.assertEqual(frames_tree.tree_version(t), arbol().version)

    def test_version_no_se_cuenta_a_si_misma(self):
        t = arbol()
        t.version = 7
        self.assertEqual(frames_tree.tree_version(t), arbol().version)


VERSION_FIJA = 7428853766706106


class TestDiferencias(unittest.TestCase):
    def test_iguales(self):
        a, b = arbol(), arbol(TABLAS[::-1])
        b.profile, b.robot = "replay", "otro"          # el perfil y el robot no cuentan
        self.assertEqual(frames_tree.tree_diff(a, b), [])

    def test_dice_que_cambio(self):
        a, b = arbol(), arbol()
        b.joints[0].names = ["rodilla", "cadera"]
        b.joints[0].kp = [1.0, 2.0]
        b.frames[2].translation.z = 0.06
        b.frames[1].topic = "/odometria"
        b.frames[3].name = "camara2"
        b.topics[0].frame = "base_link"
        self.assertEqual(frames_tree.tree_diff(a, b), [
            "los nombres de [[joints]] 'patas': en la grabación, cadera, rodilla; en robot.toml, rodilla, cadera "
            "(cambian desde la articulación 1 de 2)",
            "en [[joints]] 'patas' cambia kp",
            "solo en la grabación: los marcos camara",
            "solo en robot.toml: los marcos camara2",
            "en el marco 'base_link' cambia su topic",
            "en el marco 'imu' cambia dónde está",
            "el frame de '/imu': en la grabación, 'imu'; en robot.toml, 'base_link'"])


class TestEntreDosComputadoras(unittest.TestCase):
    """El árbol en la sesión de agmen agent: session_fields (la laptop), parse_session y session_diff (el agente)."""

    @staticmethod
    def viaja(tree):
        return frames_tree.parse_session(json.loads(json.dumps(frames_tree.session_fields(tree))))

    def diff(self, a, b, told=()):
        for t in (a, b):
            if t is not None:
                t.version = frames_tree.tree_version(t)
        return frames_tree.session_diff(self.viaja(a), b, told)

    def test_iguales(self):
        otro_nombre, desordenado = arbol(), arbol(TABLAS[::-1])
        otro_nombre.robot = "otro"
        for b in (arbol(), otro_nombre, desordenado):
            self.assertEqual(self.diff(arbol(), b), [])
        self.assertEqual(self.diff(None, None), [])

    def test_viaja_entero(self):
        """Lo que no va es lo que ya va en nombres y ganancias; todo lo demás llega igual."""
        a = arbol()
        version, b = self.viaja(a)
        self.assertEqual((version, b.topics, b.frames[0].name), (a.version, a.topics, a.frames[0].name))
        for x, y in zip(a.frames, b.frames, strict=True):
            self.assertEqual((x.name, frames_tree._frame(x)), (y.name, frames_tree._frame(y)))
        self.assertEqual([(g.name, g.state, g.command, g.names, g.kp) for g in b.joints],
                         [("patas", "/patas/estado", "/patas/cmd", [], []), ("brazo", "/brazo/estado", "", [], [])])

    def test_el_ultimo_bit_no_cuenta(self):
        """Cada número en el borde de un redondeo: version cambia y el árbol es el mismo."""
        for campo, mover in (("translation", 1e-15), ("rotation", 1e-12), ("axis", 1e-12), ("translation", 9e-7)):
            with self.subTest(campo=campo, mover=mover):
                a, b = arbol(), arbol()
                borde = 0.0123456785 if campo == "translation" else 0.1234565
                getattr(a.frames[5], campo).y = borde - mover
                getattr(b.frames[5], campo).y = borde + mover / 100
                self.assertEqual(self.diff(a, b), [])
                self.assertNotEqual(a.version, b.version, "la prueba no prueba nada: version es la misma")

    def test_q_y_menos_q_son_el_mismo_giro(self):
        a, b = arbol(), arbol()
        q = b.frames[2].rotation
        b.frames[2].rotation = msgs.Quaternion(-q.x, -q.y, -q.z, -q.w)
        self.assertEqual(self.diff(a, b), [])

    def test_un_cambio_chico_de_verdad_si_cuenta(self):
        a, b = arbol(), arbol()
        b.frames[2].translation.z += 2e-6
        self.assertEqual(self.diff(a, b), ["en el marco 'imu' cambia dónde está ([0.01, 0, 0.05] en tu robot.toml, "
                                           "[0.01, 0, 0.050002] en su robot.toml)"])
        c = arbol()
        c.frames[2].rotation.x += 3e-6
        self.assertRegex(self.diff(a, c)[0], r"en el marco 'imu' cambia cómo está girado \((quat|rpy_deg) \[")

    def test_dice_que_cambia(self):
        a, b = arbol(), arbol()
        b.frames[1].kind, b.frames[1].topic, b.frames[1].hold_ms = msgs.FrameKind.FIXED, "", 0
        b.frames[3].rotation = a.frames[0].rotation
        b.frames[5].joint = "rodilla"
        b.frames[6].joint_type = msgs.JointType.REVOLUTE
        b.joints[1].state = "/z"
        b.topics[0].frame = "odom"
        self.assertEqual(self.diff(a, b), [
            "en [[joints]] 'brazo' cambia state ('/brazo/estado' en tu robot.toml, '/z' en su robot.toml)",
            "en el marco 'base_link' cambia lo que lo mueve (un topic en tu robot.toml, nada en su robot.toml), su topic "
            "('/odom' en tu robot.toml, ninguno en su robot.toml), hold_ms (100 en tu robot.toml, 0 en su robot.toml)",
            "en el marco 'camara' cambia cómo está girado (rpy_deg [0, 12.5, 0] en tu robot.toml, rpy_deg [0, 0, 0] en su "
            "robot.toml)",
            "en el marco 'muslo' cambia su articulación ('cadera' en tu robot.toml, 'rodilla' en su robot.toml)",
            "en el marco 'pie' cambia joint_type (prismatic en tu robot.toml, revolute en su robot.toml)",
            "el frame de '/imu': en tu robot.toml, 'imu'; en su robot.toml, 'odom'"])

    def test_solo_uno_tiene(self):
        for a, b, quien in ((arbol(), None, "tu"), (None, arbol(), "su")):
            self.assertEqual(self.diff(a, b), [
                f"solo en {quien} robot.toml: [[joints]] patas, brazo",
                f"solo en {quien} robot.toml: los marcos odom, base_link, imu, camara, camara_optical, muslo y 1 más",
                f"solo en {quien} robot.toml: el frame de /imu, /camara"])

    def test_kp_de_un_grupo_sin_command(self):
        """Esas ganancias no van en `ganancias` (que son del command), pero sí en /frames."""
        a, b = arbol(), arbol()
        a.joints[1].kp, b.joints[1].kp = [1.5], [2.5]
        self.assertEqual(self.diff(a, b), ["en [[joints]] 'brazo' cambia kp ([1.5] en tu robot.toml, [2.5] en su "
                                           "robot.toml)"])

    def test_lo_que_ya_se_dijo_no_se_repite(self):
        a, b = arbol(), arbol()
        b.joints = b.joints[1:]
        self.assertEqual(self.diff(a, b, {"/patas/estado", "/patas/cmd"}), [])
        self.assertEqual(self.diff(a, b), ["solo en tu robot.toml: [[joints]] patas"])

    def test_dos_nombres_que_se_ven_iguales(self):
        a, b = arbol(), arbol()
        a.frames[3].name, b.frames[3].name = "c\u00e1mara", "ca\u0301mara"
        self.assertEqual(self.diff(a, b), ["solo en tu robot.toml: los marcos c\\xe1mara",
                                           "solo en su robot.toml: los marcos ca\\u0301mara"])

    def test_sin_el_detalle(self):
        a, b = arbol(), arbol()
        corto = frames_tree.parse_session(frames_tree.session_summary(frames_tree.session_fields(a)))
        self.assertEqual(frames_tree.session_diff(corto, b), [])
        b.robot = "otro"
        self.assertEqual(frames_tree.session_diff(corto, b), [], "el nombre del robot no cuenta, tampoco sin el detalle")
        b.frames[2].topic = "/x"
        self.assertIn("tiene otros marcos u otras articulaciones", frames_tree.session_diff(corto, b)[0])
        self.assertEqual(frames_tree.session_diff(corto, b, {"/patas/cmd"}), [], "ya se dijo qué cambia")
        self.assertIn("en su robot.toml no", frames_tree.session_diff(corto, None)[0])

    def test_lo_mal_formado_se_rechaza(self):
        def con(**k):
            return {"version": 5, "frames": {}, "joints": {}, "topics": {}, **k}

        def marco(**k):
            return con(frames={"f": k})
        malos = [(x, "se esperaba un objeto") for x in (None, 7, True, "x", [], [1])]
        malos += [(con(version=x), "version no es") for x in (None, 0, -1, 1.0, True, "1", 1 << 53)]
        malos += [(con(robot="r"), "'robot', que esta versión no conoce"), (con(otra=1), "'otra', que esta versión no conoce")]
        malos += [({k: v for k, v in con().items() if k != falta}, f"{falta} no es un objeto")
                  for falta in ("frames", "joints", "topics")]
        malos += [(con(**{k: x}), f"{k} no es un objeto") for k in ("frames", "joints", "topics") for x in (None, 7, [])]
        malos += [(con(**{k: {"": x}}), "nombre vacío") for k, x in (("frames", {}), ("joints", {}), ("topics", "f"))]
        malos += [(con(frames={"f": x}), "se esperaba un objeto") for x in (None, 7, [])]
        malos += [(marco(**{k: x}), f"{k} no es un texto") for k in ("parent", "topic", "joint") for x in (None, 7, [])]
        malos += [(marco(**{k: x}), f"{k} no es un entero") for k in ("kind", "joint_type", "hold_ms")
                  for x in (None, "1", 1.0, True, -1)]
        malos += [(marco(**x), "no valen") for x in ({"kind": 3}, {"joint_type": 2}, {"hold_ms": 1 << 32}, {"kind": 10 ** 400})]
        malos += [(marco(**{k: x}), f"{k} no es una lista de") for k in ("translation", "rotation", "axis")
                  for n in (4 if k == "rotation" else 3,)
                  for x in (None, 7, [], [0] * (n - 1), [0] * (n + 1), *([0] * (n - 1) + [y] for y in
                                                                        ("0", None, True, math.nan, math.inf, 10 ** 400)))]
        malos += [(marco(modo=1), "'modo', que esta versión no conoce")]
        malos += [(con(joints={"j": {"kp": x}}), "kp no es una lista de números") for x in (None, 7, ["1"], [math.inf], [1e300])]
        malos += [(con(topics={"/a": x}), "no es un texto") for x in (None, 7, {})]
        for malo, dice in malos:
            with self.subTest(malo=repr(malo)[:90]):
                with self.assertRaises(ValueError) as ctx:
                    frames_tree.parse_session(malo)
                self.assertIn(dice, str(ctx.exception))
        self.assertIsNone(frames_tree.parse_session({}))
        self.assertEqual(frames_tree.parse_session(con())[1].frames, [])


# --- Un /frames que llegó ----------------------------------------------------------------------------------------

F, V, Q, K, J = msgs.Frame, msgs.Vector3, msgs.Quaternion, msgs.FrameKind, msgs.JointType
Z = V(0.0, 0.0, 1.0)


def por_topic(name, topic, parent="r", **kw):
    return F(name=name, parent=parent, kind=K.TOPIC, topic=topic, **kw)


def por_joint(name, joint, parent="r", axis=Z, **kw):
    return F(name=name, parent=parent, kind=K.JOINT, joint=joint, axis=axis, **kw)


def grupo(name="g", state="/s", names=("j",), **kw):
    return msgs.JointGroup(name=name, state=state, names=list(names), **kw)


class TestArbolQueLlego(unittest.TestCase):
    """frames_tree.checked_tree: la única revisión, la que usan list, echo y --play."""

    def revisar(self, *frames, joints=(), topics=()):
        t = msgs.FrameTree(robot="x", frames=[F(name="r"), *frames], joints=list(joints), topics=list(topics))
        bueno, problemas = frames_tree.checked_tree(t)
        self.assertEqual(bueno.version, frames_tree.tree_version(t))
        self.assertEqual((len(t.frames), len(t.joints), len(t.topics)), (1 + len(frames), len(joints), len(topics)))
        if not any("en esta versión de Agmen" in x for x in problemas):         # (ese, ni se lee)
            viaja = frames_tree.checked_tree(t.encode_payload())              # lo mismo desde los bytes
            self.assertEqual(repr((viaja.tree, viaja.problems)), repr((bueno, problemas)))
        for x in problemas:
            self.assertTrue(x.isprintable(), x)
            self.assertLess(len(x), 700)
        return [f.name for f in bueno.frames], bueno, problemas

    def test_los_de_robot_toml_pasan_enteros(self):
        for t in (arbol(), arbol(TABLAS[2:4]), msgs.FrameTree()):
            t.version = frames_tree.tree_version(t)
            self.assertEqual(frames_tree.checked_tree(t.encode_payload()).problems, [])
            self.assertEqual(frames_tree.checked_tree(t), (t, []))

    def test_un_marco_malo_queda_fuera(self):
        nan = math.nan
        g = grupo()
        for malo, dice in (
                (F(name=""), "está vacío"), (F(name="", parent="r"), "está vacío"), (F(name=" "), "está vacío"),
                (F(name="a/b", parent="r"), "reservado"), (F(name="a ", parent="r"), "espacio"),
                (F(name="a\x1b[2J\n", parent="r"), "no se ve"), (F(name="ca\u0301mara", parent="r"), "carácter aparte"),
                (F(name="a", parent="zz"), "cuelga de 'zz', que no está"),
                (F(name="a", parent="r", translation=V(nan, 0, 0)), "NaN o infinito"),
                (F(name="a", parent="r", translation=V(0, math.inf, 0)), "NaN o infinito"),
                (F(name="a", parent="r", rotation=Q(0, 0, 0, 0)), "su cuaternión mide 0"),
                (F(name="a", parent="r", rotation=Q(0, 0, 0, 2)), "su cuaternión mide 2"),
                (F(name="a", parent="r", kind=9), "kind = 9 no existe"),
                (por_joint("a", "j", joint_type=7), "joint_type = 7 no existe"),
                (por_joint("a", "j", axis=V()), "no se puede llevar a longitud 1"),
                (por_joint("a", "j", axis=V(nan, 0.0, 1.0)), "no se puede llevar a longitud 1"),
                (por_joint("a", ""), "el nombre de su articulación está vacío"),
                (por_joint("a", "j", translation=V(nan, 0, 0)), "NaN o infinito"),
                (por_topic("a", "/s"), "es de las articulaciones de 'g'"),
                (por_topic("a", "/x", translation=V(1, 0, 0)), "además trae una parte fija"),
                (por_topic("a", "/x", parent=""), "no hay respecto a qué ponerlo"),
                (por_joint("a", "j", parent=""), "no hay respecto a qué ponerlo"),
                (F(name="a", translation=V(1, 0, 0)), "no hay respecto a qué ponerlo"),
                *((por_topic("a", x), "inválido") for x in ("", "odom", "0.0.0.0:7999", "127.0.0.1:7999", "*", "/a b", "/",
                                                            "/a/", "/a\n", "//a", "/á")),
                *((por_topic("a", x), "es un topic de Agmen") for x in ("/frames", "/clock", "/mux/m"))):
            with self.subTest(malo=repr(malo)[:120]):
                hijos = [F(name="hijo", parent=malo.name), F(name="nieto", parent="hijo")] if malo.name else []
                quedan, _, problemas = self.revisar(malo, *hijos, F(name="b", parent="r"), joints=[g])
                self.assertEqual(quedan, ["r", "b"])
                self.assertEqual(len(problemas), 1, problemas)
                self.assertIn(dice, problemas[0])
                self.assertEqual("Tampoco lo que cuelga de él: hijo, nieto" in problemas[0], bool(hijos))

    def test_repetidos_y_ciclos(self):
        quedan, _, (uno,) = self.revisar(F(name="a", parent="r"), F(name="a", parent="r", translation=V(1, 0, 0)),
                                         F(name="b", parent="a"))
        self.assertEqual((quedan, uno), (["r"], "no uso el marco 'a': está 2 veces. Tampoco lo que cuelga de él: b"))
        quedan, _, (uno,) = self.revisar(F(name="a", parent="b"), F(name="b", parent="a"), F(name="c", parent="c"),
                                         F(name="d", parent="a"))
        self.assertEqual((quedan, uno), (["r"], "no uso los marcos a, b, c, d: cuelgan unos de otros en un ciclo, sin raíz"))
        # un marco malo dentro del ciclo: se dice una vez y nadie se pierde ni se repite
        quedan, _, (uno,) = self.revisar(F(name="a", parent="b", rotation=Q(0, 0, 0, 0)), F(name="b", parent="a"))
        self.assertEqual(quedan, ["r"])
        self.assertIn("Tampoco lo que cuelga de él: b", uno)

    def test_articulaciones(self):
        muchas = [f"q{i}" for i in range(4000)]
        for grupos, quedan, dice in (
                ([grupo(state="0.0.0.0:7999")], [], "inválido"), ([grupo(state="*")], [], "inválido"),
                ([grupo(command="odom")], [], "inválido"), ([grupo(state="/frames")], [], "topic de Agmen"),
                ([grupo(state="")], [], "no tiene state ni command"), ([grupo(command="/s")], [], "son el mismo topic"),
                ([grupo("\x1b[2J")], [], "ese nombre no vale"), ([grupo(names=[])], [], "vacía"),
                ([grupo(names=["j", "j"])], [], "está dos veces"), ([grupo(names=["a b"])], [], "tiene un espacio"),
                ([grupo(names=muchas)], [], "caracteres"),
                ([grupo("a", state="", command="/c", names=[f"{i:x}" for i in range(3500)])], [], "caben"),
                ([grupo("a", "/a"), grupo("a", "/b")], [], "está 2 veces"),
                ([grupo("a", "/a"), grupo("b", "/b", command="/a", names=["k"])], [], "otro grupo también usa '/a'"),
                ([grupo(kp=[math.nan])], ["g"], "no uso el kp"), ([grupo(kp=[1.0], kd=[1.0, 2.0])], ["g"], "no uso el kd")):
            with self.subTest(dice=dice, n=len(grupos[0].names)):
                with mock.patch("agmen.hubproto.JOINT_NAMES_MAX", 10 ** 6 if dice == "caben" else 8192):
                    _, bueno, problemas = self.revisar(joints=grupos)
                self.assertEqual([g.name for g in bueno.joints], quedan)
                self.assertTrue(problemas and all(dice in x for x in problemas), problemas)
        _, bueno, _ = self.revisar(joints=[grupo(kp=[math.nan], kd=[2.0])])
        self.assertEqual((bueno.joints[0].kp, list(bueno.joints[0].kd)), ([], [2.0]))
        # una articulación en dos grupos: no se sabe cuál lo mueve. En ninguno: se queda, y la consulta lo dice.
        quedan, bueno, (uno,) = self.revisar(por_joint("a", "j"), por_joint("b", "k"),
                                             joints=[grupo("g1", "/1"), grupo("g2", "/2")])
        self.assertEqual(quedan, ["r", "b"])
        self.assertIn("su articulación, 'j', está en 2 [[joints]]", uno)
        with self.assertRaises(fm.FrameError) as e:
            fm.Tree(bueno).path("b", "r")
        self.assertEqual(e.exception.reason, "NO_DATA")

    def test_el_frame_de_los_topics(self):
        T = msgs.TopicFrame
        _, bueno, problemas = self.revisar(por_topic("a", "/a"), F(name="malo", parent="zz"), topics=[
            T(topic="/bien", frame="a"), T(topic="*", frame="a"), T(topic="/clock", frame="a"), T(topic="/x", frame="no"),
            T(topic="/y", frame="malo"), T(topic="/a", frame="r"), T(topic="/dos", frame="r"), T(topic="/dos", frame="a")])
        self.assertEqual([t.topic for t in bueno.topics], ["/bien"])
        self.assertEqual(len(problemas), 7, problemas)
        for topic, dice in (("*", "inválido"), ("/clock", "topic de Agmen"), ("/x", "'no' no está en el árbol"),
                            ("/y", "'malo' no está en el árbol"), ("/a", "mueve al marco 'a'"), ("/dos", "está 2 veces")):
            self.assertTrue(any(f"del topic '{topic}': " in x and dice in x for x in problemas), (topic, problemas))

    def test_un_nombre_demasiado_largo(self):
        largo = "a" * frames_config.NAME_MAX
        self.assertEqual(self.revisar(F(name=largo, parent="r"))[0], ["r", largo])
        quedan, _, problemas = self.revisar(F(name="b" * 400_000, parent="r"), F(name="c", parent="b" * 400_000))
        self.assertEqual(quedan, ["r"])
        self.assertEqual(len(problemas), 1, problemas)
        self.assertIn("mide 400000 caracteres y el máximo es 200", problemas[0])

    def test_un_topic_que_mueve_dos_marcos(self):
        """En robot.toml es un error; si llega así, los dos valen: la pose es la misma."""
        self.assertEqual(self.revisar(por_topic("a", "/p"), por_topic("b", "/p"))[::2], (["r", "a", "b"], []))

    def test_tamano(self):
        T = msgs.TopicFrame
        n = frames_tree.LIST_MAX
        bueno = msgs.FrameTree(frames=[F(name="m0")] + [F(name=f"m{i}", parent=f"m{i - 1}") for i in range(1, n)])
        self.assertEqual(len(frames_tree.checked_tree(bueno).tree.frames), n)
        for grande, dice in ((msgs.FrameTree(frames=[*bueno.frames, F(name="x")]), "2001 marcos"),
                             (msgs.FrameTree(joints=[grupo()] * (n + 1)), "2001 grupos"),
                             (msgs.FrameTree(topics=[T(topic="/a", frame="a")] * (n + 1)), "2001 topics")):
            with self.assertRaises(frames_tree.BadTree) as e:
                frames_tree.checked_tree(grande)
            self.assertEqual(str(e.exception).split(" y ")[0], f"trae {dice}" + (" de articulaciones" if grande.joints else ""))
        # todo malo: rápido y con un tope a lo que se dice
        t0 = time.monotonic()
        quedan, _, problemas = self.revisar(*(F(name=f"m{i}", parent=f"no{i}") for i in range(n - 1)))
        self.assertEqual((quedan, len(problemas), problemas[-1]), (["r"], 13, f"y {n - 13} problemas más"))
        self.assertLess(time.monotonic() - t0, 3)

    def test_lo_que_no_se_puede_leer(self):
        bien = bytes(msgs.FrameTree(frames=[F(name="a", kind=K.JOINT)]).encode_payload())
        nueve = bytes(msgs.FrameTree(frames=[F(name="a", kind=9)]).encode_payload())      # de otra versión de Agmen
        for datos, dice in ((nueve, "'kind' llegó con 9"), (b"", ""), (bien[:-9], ""), (b"x" * 100, "")):
            with self.assertRaises(frames_tree.BadTree) as e:
                frames_tree.checked_tree(datos)
            self.assertTrue(str(e.exception).startswith("no se puede leer: "))
            self.assertIn(dice, str(e.exception))
        rng, bueno = random.Random(5), bytes(arbol().encode_payload())
        for _ in range(3000):                    # bytes cambiados: o BadTree, o un árbol que se puede usar
            datos = bytearray(bueno)
            for _ in range(rng.choice((1, 2, 8))):
                datos[rng.randrange(len(datos))] = rng.randrange(256)
            try:
                tree, _ = frames_tree.checked_tree(bytes(datos))
            except frames_tree.BadTree:
                continue
            frames_cmd.draw(tree)
            t = fm.Tree(tree)
            for f in tree.frames:
                camino = t.ancestry(f.name)
                self.assertEqual(camino[-1].parent, "")


# --- Las cuentas ------------------------------------------------------------------------------------------------

def _rot(q):
    """La matriz de un cuaternión x, y, z, w, por la fórmula de libro (no la de frames_math)."""
    v, w = np.array(q[:3]), q[3]
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + 2 * w * k + 2 * k @ k


def _rodrigues(eje, angulo):
    e = np.array(eje) / np.linalg.norm(eje)
    k = np.array([[0, -e[2], e[1]], [e[2], 0, -e[0]], [-e[1], e[0], 0]])
    return np.eye(3) + math.sin(angulo) * k + (1 - math.cos(angulo)) * k @ k


def _mat(r, t):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = r, t
    return m


@unittest.skipIf(np is None, "sin NumPy")
class TestContraMatrices(unittest.TestCase):
    def al_azar(self, rng, n):
        """Un árbol de n marcos y, por cada uno, su matriz padre ← hijo y lo que lo mueve."""
        def quat():
            return fm.unit([rng.gauss(0, 1) for _ in range(4)])

        frames, mats, moved, names = [], {}, {}, []
        for i in range(n):
            t, q = [rng.uniform(-2, 2) for _ in range(3)], quat()
            f = msgs.Frame(name=f"m{i}", parent=f"m{rng.randrange(i)}" if i else "",
                           translation=msgs.Vector3(*t), rotation=msgs.Quaternion(*q))
            kind = rng.choice(["fijo", "topic", "gira", "desliza"]) if i else "fijo"
            m = _mat(_rot(q), t)
            if kind == "topic":
                f.kind, f.topic = msgs.FrameKind.TOPIC, f"/t{i}"
                pose = msgs.Pose(position=f.translation, orientation=f.rotation)
                moved[f.name] = fm.pose_of(pose)
                f.translation, f.rotation = msgs.Vector3(), msgs.Quaternion()
            elif kind != "fijo":
                eje, x = [rng.gauss(0, 1) for _ in range(3)], rng.uniform(-4, 4)
                f.kind, f.joint, f.axis = msgs.FrameKind.JOINT, f"j{i}", msgs.Vector3(*fm.unit(eje))
                f.joint_type = msgs.JointType.REVOLUTE if kind == "gira" else msgs.JointType.PRISMATIC
                m = m @ (_mat(_rodrigues(eje, x), [0, 0, 0]) if kind == "gira" else
                         _mat(np.eye(3), np.array(eje) / np.linalg.norm(eje) * x))
                names.append(f.joint)
                moved[f.name] = x
            mats[f.name] = m
            frames.append(f)
        rng.shuffle(frames)
        return msgs.FrameTree(frames=frames, joints=[msgs.JointGroup(name="g", state="/e", names=names)]), mats, moved

    def test_arboles_al_azar(self):
        rng = random.Random(7)
        for ronda in range(60):
            message, mats, moved = self.al_azar(rng, rng.choice([1, 2, 5, 12, 40]))
            tree = fm.Tree(message)

            def raiz(name, tree=tree, mats=mats):
                m = np.eye(4)
                while name:
                    m, name = mats[name] @ m, tree.frames[name].parent
                return m

            for _ in range(10):
                a, b = rng.choice(message.frames).name, rng.choice(message.frames).name
                path = tree.path(a, b)
                r = path.resolve(moved)
                want = np.linalg.inv(raiz(b)) @ raiz(a)
                np.testing.assert_allclose(_mat(_rot(r.rotation), r.translation), want, atol=1e-11, err_msg=str(ronda))
                p = [rng.uniform(-3, 3) for _ in range(3)]
                np.testing.assert_allclose(fm.apply(r, p), (want @ [*p, 1])[:3], atol=1e-11)
                vuelta = tree.path(b, a).resolve(moved)
                np.testing.assert_allclose(fm.compose(r, vuelta).translation, [0, 0, 0], atol=1e-11)
                # Solo lo del camino: con lo demás borrado, da lo mismo.
                solo = {f.name: moved[f.name] for f in path.moving}
                self.assertEqual(path.resolve(solo), r)
                self.assertEqual((path.names[0], path.names[-1]), (a, b))
                for x, y in zip(path.names, path.names[1:], strict=False):
                    self.assertTrue(tree.frames[x].parent == y or tree.frames[y].parent == x)

    def test_rpy(self):
        from agmen.frames_config import rpy_deg_to_quat

        rng = random.Random(3)
        for i in range(500):
            rpy = [rng.uniform(-180, 180), rng.uniform(-90, 90), rng.uniform(-180, 180)]
            if i % 5 == 0:
                rpy[1] = rng.choice((90, -90))         # bloqueo de cardán: otros ángulos, el mismo giro
            q = rpy_deg_to_quat(*rpy)
            got = fm.rpy_deg(q)
            np.testing.assert_allclose(_rot(rpy_deg_to_quat(*got)), _rot(q), atol=2e-6)
            if i % 5:
                np.testing.assert_allclose(got, rpy, atol=1e-6)


class TestCaminos(unittest.TestCase):
    def falla(self, reason, texto, f):
        with self.assertRaises(fm.FrameError) as e:
            f()
        self.assertEqual(e.exception.reason, reason)
        self.assertIn(texto, e.exception.text)

    def test_los_topics_del_camino(self):
        tree = fm.Tree(arbol())
        self.assertEqual(tree.path("camara", "imu").topics, [])
        self.assertEqual(tree.path("camara", "odom").topics, ["/odom"])
        self.assertEqual(tree.path("pie", "camara").topics, ["/patas/estado"])
        self.assertEqual(tree.path("odom", "pie").topics, ["/patas/estado", "/odom"])
        self.assertEqual(tree.path("pie", "camara_optical").names, ["pie", "muslo", "base_link", "camara",
                                                                    "camara_optical"])
        self.assertEqual(tree.path("odom", "odom").resolve({}), fm.IDENTITY)

    def test_motivos(self):
        t = arbol()
        t.frames.append(msgs.Frame(name="mesa"))
        tree = fm.Tree(t)
        self.falla("UNKNOWN_FRAME", "'camra' no está en /frames. ¿Quisiste decir 'camara'?",
                   lambda: tree.path("camra", "odom"))
        self.falla("UNKNOWN_FRAME", "¿Quisiste decir 'odom'?", lambda: tree.path("imu", "ODOM"))
        self.falla("UNKNOWN_FRAME", "Marcos: odom", lambda: tree.path("imu", "zzz"))
        self.falla("NO_PATH", "'imu' y 'mesa' no están en el mismo árbol", lambda: tree.path("imu", "mesa"))
        t.joints[0].state = ""
        self.falla("NO_DATA", "nadie dice dónde está la articulación 'rodilla'", lambda: tree.path("pie", "muslo"))
        t.joints.clear()
        self.falla("NO_DATA", "no está en ningún [[joints]]", lambda: fm.Tree(t).path("pie", "muslo"))

    def test_arboles_mal_armados(self):
        """/frames lo puede publicar cualquiera: un ciclo o un padre que no está dan un error, no un bucle."""
        tree = fm.Tree(msgs.FrameTree(frames=[F(name="a", parent="b"), F(name="b", parent="a"), F(name="c", parent="x")]))
        self.falla("NO_PATH", "un ciclo", lambda: tree.path("a", "b"))
        self.falla("NO_PATH", "cuelga de 'x', que no está", lambda: tree.path("c", "a"))

    def test_los_textos_salen_limpios(self):
        feo = "a\x1b[31m\nb"
        tree = fm.Tree(msgs.FrameTree(robot=feo, frames=[
            F(name=feo), F(name=feo + "c", parent=feo + "no"), F(name=feo + "j", parent=feo, kind=K.JOINT, joint=feo),
            F(name="sola"), F(name="x" * 5000)], joints=[msgs.JointGroup(name=feo, names=[feo])]))
        for caso in ((feo + "z", "sola"), (feo, "sola"), (feo + "c", "sola"), (feo + "j", feo), ("zz\x07", "sola"),
                     ("x" * 4999, "sola")):
            with self.subTest(caso=caso), self.assertRaises(fm.FrameError) as e:
                tree.path(*caso)
            self.assertTrue(str(e.exception).isprintable(), str(e.exception))
            self.assertLess(len(str(e.exception)), 600)

    def test_un_camino_largo_sigue_midiendo_1(self):
        """El giro se acomoda al final: miles de productos lo irían sacando de 1."""
        q = msgs.Quaternion(*fm.about((1.0, 2.0, 3.0), 0.7))
        t = msgs.FrameTree(frames=[msgs.Frame(name="m0")] + [msgs.Frame(name=f"m{i}", parent=f"m{i - 1}", rotation=q)
                                                             for i in range(1, 2000)])
        giro = fm.Tree(t).path("m1999", "m0").resolve({}).rotation
        self.assertLess(abs(math.hypot(*giro) - 1.0), 3e-16)

    def test_muchos_marcos(self):
        uno = msgs.Vector3(1.0, 0.0, 0.0)
        t = msgs.FrameTree(frames=[F(name="m0")] + [F(name=f"m{i}", parent=f"m{i - 1}", translation=uno)
                                                    for i in range(1, 5000)])
        r = fm.Tree(t).path("m4999", "m0").resolve({})
        self.assertAlmostEqual(r.translation[0], 4999.0)
        self.assertLess(max(map(len, frames_cmd.draw(t))), 260)

    def test_datos_que_no_sirven(self):
        nan, V, Q = math.nan, msgs.Vector3, msgs.Quaternion
        for t, q in ((V(nan, 0, 0), Q()), (V(math.inf, 0, 0), Q()), (V(), Q(0.0, 0.0, nan, 1.0)),
                     (V(), Q(0.0, 0.0, 0.0, 0.0)), (V(), Q(0.0, 0.0, 0.0, 1.01))):
            with self.assertRaises(fm.BadSample):
                fm.pose_of(msgs.Pose(position=t, orientation=q))
        r = fm.pose_of(msgs.Transform(translation=V(1.0, 2.0, 3.0), rotation=Q(0.0, 0.0, 0.0, 1.0009)))
        self.assertEqual(r, fm.Rigid((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)))       # dentro de la milésima: se acomoda
        with self.assertRaises(fm.BadSample):
            fm.joint_motion(fm.REVOLUTE, (0, 0, 1), nan)
        with self.assertRaises(fm.BadSample):
            fm.unit((1.0, nan, 0.0))


# --- Con un hub -------------------------------------------------------------------------------------------------

@dataclasses.dataclass
class Otro(wire.Message):
    SCHEMA = "Otro{f32 x}"
    x: float = 0.0


@dataclasses.dataclass
class Odometry(wire.Message):
    """El mismo nombre, con otra forma."""
    SCHEMA = "Odometry{f32 x}"
    x: float = 0.0


class ConHub(unittest.TestCase):
    MARCOS: dict = {}
    ESPERADOS: list = []

    def setUp(self):
        self.logs: list[str] = []
        self.hub = hub.Hub("127.0.0.1:0", self.ESPERADOS, log=self.logs.append, frames=self.MARCOS)
        stop = threading.Event()
        hilo = threading.Thread(target=self.hub.serve, args=(stop,), daemon=True)
        hilo.start()
        env = {k: v for k, v in os.environ.items() if k not in ("AGMEN_NODE", "AGMEN_CLOCK", "AGMEN_CLOCK_SOURCE")}
        env["AGMEN_HUB"] = f"127.0.0.1:{self.hub.sock.getsockname()[1]}"
        p = mock.patch.dict(os.environ, env, clear=True)
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(clock.configure, clock.REAL)
        self.addCleanup(hilo.join, 5)
        self.addCleanup(stop.set)

    def abrir(self, x):
        self.addCleanup(x.close)
        return x

    def rechazo(self, crear) -> str:
        """El texto con que el hub rechaza a este Publisher o Subscriber."""
        x = self.abrir(crear())
        for _ in range(100):
            try:
                x.publish(Otro()) if hasattr(x, "publish") else x.receive(0.02)
            except wire.HubRejected as e:
                return str(e)
            time.sleep(0.02)
        self.fail("el hub no lo rechazó")


class TestTiposEnElHub(ConHub):
    MARCOS = {"/odom": "base_link", "/pose": "mesa", "/map": "odom"}
    ESPERADOS = [hub.Expected("/odom", "", False), hub.Expected("/pose", "", False), hub.Expected("/map", "", False)]

    def test_los_esquemas_escritos_en_el_hub(self):
        self.assertEqual(hub.FRAME_TREE_SCHEMA, f"{msgs.FrameTree.SCHEMA_ID:016x}")
        self.assertEqual(hub.POSE_SCHEMAS, {t.LAYOUT.name: f"{t.SCHEMA_ID:016x}"
                                            for t in (msgs.Odometry, msgs.Pose, msgs.Transform)})
        self.assertEqual((hub.builtin_type("/frames"), hub.builtin_type("/tf")), ("FrameTree", "FrameTransforms"))

    def test_otro_tipo_en_frames(self):
        for crear in (lambda: agmen.Publisher(Otro, "/frames"), lambda: agmen.Subscriber(Otro, "/frames")):
            texto = self.rechazo(crear)
            self.assertIn("'/frames' es de Agmen y es de tipo FrameTree", texto)
            self.assertIn("quiere usarlo con Otro. Usa otro nombre de topic", texto)
        rx = self.abrir(agmen.Subscriber(msgs.FrameTree, "/frames"))      # y el bueno sigue pudiendo
        pub = self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        self.assertTrue(esperar(lambda: pub.publish(arbol()) and rx.receive(0.05) is not None))

    def test_el_tipo_de_un_topic_de_marco(self):
        for tipo, topic in ((msgs.Odometry, "/odom"), (msgs.Transform, "/map")):
            self.abrir(agmen.Publisher(tipo, topic))
        time.sleep(0.3)
        self.assertFalse([x for x in self.logs if "⚠" in x], self.logs)
        self.abrir(agmen.Publisher(Otro, "/pose"))
        self.assertTrue(esperar(lambda: any("⚠" in x for x in self.logs)))
        aviso = next(x for x in self.logs if "⚠" in x)
        self.assertIn("'/pose' mueve al marco 'mesa'", aviso)
        self.assertIn("ahí va Odometry, Pose o Transform de agmen.msgs", aviso)
        self.assertIn("usa Otro: así no se sabe dónde está ese marco", aviso)

    def test_el_mismo_nombre_con_otra_forma(self):
        self.abrir(agmen.Publisher(Odometry, "/odom"))
        self.assertTrue(esperar(lambda: any("usa un Odometry con otra forma" in x for x in self.logs)), self.logs)

    def test_la_linea_de_comandos(self):
        self.assertEqual(hub.parse_frame_topics(["/odom=base_link", "/a=b=c"]), {"/odom": "base_link", "/a": "b=c"})
        for malo in ("/odom", "/odom=", "odom=x"):
            with self.assertRaises(hp.ProtocolError):
                hub.parse_frame_topics([malo])
        cfg, _ = prepare_hub(cargar(MINIMO + "".join(TABLAS[4:7])), ping=lambda _: None)
        self.assertIn("--frame-topic", " ".join(map(str, cfg.nodes[0].cmd)))
        self.assertIn("/odom=base_link", " ".join(map(str, cfg.nodes[0].cmd)))
        self.assertNotIn("--expect", " ".join(map(str, cfg.nodes[0].cmd)))    # sin [[topic]], nada de "no declarado"


class TestRobotToml(unittest.TestCase):
    """/frames y /tf son topics de Agmen: robot.toml no los usa con otro tipo."""

    def falla(self, tabla, *textos):
        with self.assertRaises(ConfigError) as e:
            cargar(MINIMO + tabla)
        for t in textos:
            self.assertIn(t, str(e.exception))

    def test_reservados(self):
        self.falla('\n[[topic]]\nname = "/frames"\ntype = "Imu"\n', "[[topic]] '/frames'", "de tipo FrameTree")
        self.falla('\n[[topic]]\nname = "/tf"\ntype = "Pose"\n', "de tipo FrameTransforms",
                   "[[topic]] '/tf' dice type = \"Pose\", y ese es un topic de Agmen: ")
        self.falla('\n[[mux]]\nname = "m"\noutput = "/frames"\n[[mux.input]]\nname = "x"\ntopic = "/b"\npriority = 1\n',
                   "[[mux]] 'm'", "'/frames'")
        self.falla('\n[web.teleop]\ntarget = "/tf"\n', "'/tf'", "FrameTransforms")
        self.falla('\n[[joints]]\nname = "g"\nstate = "/frames"\nnames = ["a"]\n', "/frames")
        self.falla('\n[[frame]]\nname = "a"\n[[topic]]\nname = "/frames"\nframe = "a"\n', "no lleva frame")

    def test_declararlos_bien(self):
        cfg = cargar(MINIMO + '\n[[topic]]\nname = "/frames"\ntype = "FrameTree"\nrequired = true\n[[topic]]\nname = "/tf"\n')
        self.assertEqual([t.name for t in cfg.topics], ["/frames", "/tf"])


class TestPublicador(ConHub):
    def publicar(self, tree=None, say=None):
        return self.abrir(frames_pub.FramesPublisher(tree or arbol(), say or self.logs.append).start())

    def test_quien_llega_tarde(self):
        self.publicar()
        time.sleep(0.5)
        tardes = []
        for i in range(6):
            time.sleep(0.13 * (i % 3))
            t0 = time.monotonic()
            with contextlib.closing(agmen.Subscriber(msgs.FrameTree, "/frames")) as rx:
                s = rx.receive(5)
                tardes.append(time.monotonic() - t0)
            self.assertEqual(frames_tree.tree_version(s.message), s.message.version)
            self.assertEqual(s.message.version, arbol().version)
        self.assertLess(max(tardes), 1.5)
        self.assertLess(sorted(tardes)[2], 0.6)        # en cuanto aparece: sin eso, la mitad tardaría más de medio s

    def test_una_vez_por_segundo(self):
        rx = self.abrir(agmen.Subscriber(msgs.FrameTree, "/frames"))
        self.publicar()
        self.assertIsNotNone(rx.receive(5))
        end, n = time.monotonic() + 3.3, 0
        while time.monotonic() < end:
            n += rx.receive(0.05) is not None
        self.assertIn(n, (2, 3, 4))

    def test_simulacion_en_pausa(self):
        """Con el tiempo detenido también sale, y lleva la hora y el reloj de la simulación."""
        clock.configure(clock.SIM, listen=False)
        clock.update(clock.Clock(t=5_000_000_000, speed=1.0, paused=True))
        rx = self.abrir(pubsub.RawSubscriber("/frames"))
        self.publicar()
        got = []
        end = time.monotonic() + 8
        while len(got) < 2 and time.monotonic() < end:
            raw = rx.receive_raw(0.2)
            if raw is not None:
                env, _ = wire.parse(raw[0])
                if env.encoding != wire.ENC_SCHEMA:
                    got.append((env.t_data, env.clock))
        self.assertEqual(got, [(5_000_000_000, wire.CLOCK_SIM)] * 2)

    def test_otro_publicador(self):
        otro = self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        with mock.patch.object(frames_pub, "CHECK_S", 0.3):
            self.publicar()
            self.assertTrue(esperar(lambda: any("también publica /frames" in x for x in self.logs)), self.logs)
            time.sleep(1.0)
        avisos = [x for x in self.logs if "también publica /frames" in x]
        self.assertEqual(len(avisos), 1)                # una vez, aunque siga ahí
        self.assertIn(f"(pid {os.getpid()})", avisos[0])
        self.assertIn("Deja uno solo", avisos[0])
        self.assertEqual(len(frames_pub.publishers()), 2)
        del otro

    def test_el_que_ya_no_late_no_cuenta(self):
        """El hub lo conserva unos segundos más: con la edad de su último latido se sabe que se fue."""
        def ep(i, **kw):
            return "ep", {"kind": "pub", "topic": "/frames", "id": str(i), **kw}
        lineas = [ep(1, age="0.9"), ep(2, age="1.7"), ep(3), ep(4, age="0", kind="sub"), ep(5, age="0", topic="/x")]
        with mock.patch.object(hub, "query", lambda *a, **k: lineas):
            self.assertEqual([e["id"] for e in frames_pub.publishers()], ["1", "3"])
            self.assertEqual([e["id"] for e in frames_pub.publishers(but="1")], ["3"])

    def test_cerrar(self):
        p = self.publicar()
        self.assertTrue(esperar(lambda: len(frames_pub.publishers()) == 1))
        t0 = time.monotonic()
        p.close()
        self.assertLess(time.monotonic() - t0, 1.0)
        self.assertFalse(p._thread.is_alive())
        self.assertTrue(esperar(lambda: not frames_pub.publishers(), 1.0))   # se despidió del hub


class TestReproduccion(ConHub):
    """agmen run --play: quién manda en /frames (frames_pub.plan)."""

    def grabar(self, trees, topics=("/frames",)):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        path = os.path.join(d.name, "vuelta.mcap")
        rec = Recorder(path, list(topics), quiet=True).start()
        with contextlib.closing(agmen.Publisher(msgs.FrameTree, "/frames")) as pub, \
                contextlib.closing(agmen.Publisher(msgs.Pose, "/pose")) as pose:
            for p, mensajes, topic in ((pub, trees, "/frames"), (pose, [msgs.Pose()] * 3, "/pose")):
                if topic in topics:
                    # Se espera al grabador sin mandarle nada: un mensaje de más, contado tarde, tapaba al último.
                    oye = getattr(p, "_beat", None) or p._drain_locked
                    self.assertTrue(esperar(lambda p=p, oye=oye: (oye(), p.subscribers)[1]))
                    antes = rec.summary.messages
                    for m in mensajes:
                        p.publish(m)
                    self.assertTrue(esperar(lambda n=antes + len(mensajes): rec.summary.messages >= n))
        rec.stop()
        return path

    def plan(self, path, tablas=TABLAS, topics=None, hub_on=True):
        cfg = cargar(MINIMO + "".join(tablas) + ("" if hub_on else "\n[hub]\nenabled = false\n"), "replay")
        if path is None:
            return *frames_pub.plan(cfg), None
        player = play.Player(path, topics, paused=True, quiet=True, from_run=True)
        try:
            return *frames_pub.plan(cfg, player), player
        finally:
            player.reader.close()

    def test_sin_play(self):
        tree, lines, _ = self.plan(None)
        self.assertEqual((tree.profile, lines), ("replay", []))
        tree, lines, _ = self.plan(None, hub_on=False)
        self.assertIsNone(tree)
        self.assertEqual(len(lines), 1)
        self.assertIn("sin hub", lines[0])

    def test_la_misma(self):
        """El árbol del perfil real, reproducido en replay: es el mismo."""
        tree, lines, _ = self.plan(self.grabar([arbol()] * 3))
        self.assertIsNone(tree)
        self.assertEqual(lines, ["marcos: manda el /frames de la grabación, igual al de robot.toml"])

    def test_distinta(self):
        """B4: los nombres de las articulaciones, y los marcos."""
        hoy = [t.replace('["cadera", "rodilla"]', '["rodilla", "cadera"]').replace("0.08]", "0.09]") for t in TABLAS]
        tree, (linea,), _ = self.plan(self.grabar([arbol()]), hoy)
        self.assertIsNone(tree)
        self.assertTrue(linea.startswith("⚠ manda el /frames de la grabación, y es distinto del robot.toml de hoy: "))
        self.assertIn("los nombres de [[joints]] 'patas': en la grabación, cadera, rodilla; en robot.toml, rodilla, "
                      "cadera (cambian desde la articulación 1 de 2)", linea)
        self.assertIn("en el marco 'camara' cambia dónde está", linea)

    def test_varios_arboles_y_muchas_diferencias(self):
        otro = arbol()
        otro.frames = [msgs.Frame(name="base_link"), *(msgs.Frame(name=f"z{i}", parent="base_link") for i in range(30))]
        otro.joints, otro.topics = [], []
        _, (linea,), _ = self.plan(self.grabar([arbol(), otro]))
        self.assertIn("trae 2 árboles distintos", linea)
        self.assertLess(len(linea), 900)

    def test_sin_frames_en_la_grabacion(self):
        path = self.grabar([], ["/pose"])
        tree, lines, _ = self.plan(path)
        self.assertEqual(tree.version, frames_tree.tree_version(tree))
        self.assertEqual(lines, ["la grabación no trae /frames: publico el árbol de robot.toml"])
        self.assertEqual(self.plan(path, [])[:2], (None, []))

    def test_una_grabacion_danada(self):
        """Con --play-topic, el reproductor no lee lo demás: un pedazo dañado en /frames se dice, sin traceback."""
        from agmen import _mcap

        path = self.grabar([arbol()], ["/frames", "/pose"])

        def messages(reader, topic):
            raise _mcap.McapError("chunk dañado")
        with mock.patch.object(_mcap, "indexed_messages", messages):
            tree, (linea,), _ = self.plan(path, topics=["/pose"])
        self.assertIsNotNone(tree)
        self.assertIn("⚠ el /frames de la grabación no sirve: no se puede leer completo (chunk dañado)", linea)

    def test_ningun_frames_grabado_sirve(self):
        """Solo uno publica /frames: agmen run, con el de robot.toml; el reproductor deja de mandar el dañado."""
        malo = msgs.FrameTree(frames=[msgs.Frame(name=f"m{i}") for i in range(2001)])
        with tempfile.TemporaryDirectory() as d:
            path = grabacion(os.path.join(d, "v.mcap"), malo, malo)
            tree, (linea,), player = self.plan(path)
            self.assertEqual(tree.version, arbol().version)
            self.assertNotIn("/frames", player.topics)
            self.assertIn("/patas/estado", player.topics)
            self.assertIn("no sirve: trae un mensaje que no sirve (trae 2001 marcos y el máximo es 2000). Publico el árbol "
                          "de robot.toml", linea)
            tree, (linea,), player = self.plan(path, [])
            self.assertEqual((tree, "/frames" in player.topics), (None, False))
            self.assertIn("Robot.toml no declara", linea)
            self.assertEqual(self.plan(path, topics=["/frames"])[2].topics, [])
            # uno sirve: manda la grabación, y lo que no sirve se dice
            tree, lines, player = self.plan(grabacion(os.path.join(d, "w.mcap"), malo, arbol()))
            self.assertEqual((tree, "/frames" in player.topics), (None, True))
            self.assertIn("trae un mensaje que no sirve", lines[0])
            self.assertIn("igual al de robot.toml", lines[1])

    def test_marcos_malos_en_la_grabacion(self):
        t = arbol()
        t.frames.append(msgs.Frame(name="", parent="odom"))
        with tempfile.TemporaryDirectory() as d:
            tree, lines, _ = self.plan(grabacion(os.path.join(d, "v.mcap"), t))
        self.assertIsNone(tree)
        self.assertIn("trae cosas que no sirven (no uso el marco '': name está vacío", lines[0])
        self.assertEqual(len(lines), 2)

    def test_otro_nombre_de_robot_es_el_mismo_arbol(self):
        otro = arbol()
        otro.robot = "x"
        otro.version = 9
        _, lines, _ = self.plan(self.grabar([arbol(), otro]))
        self.assertEqual(lines, ["marcos: manda el /frames de la grabación, igual al de robot.toml"])

    def test_un_robot_toml_enorme(self):
        """Más de 2000 marcos: nadie lo usaría, así que se dice en vez de publicarlo."""
        muchos = [f'\n[[frame]]\nname = "m{i}"\n' for i in range(2001)]
        tree, (linea,), _ = self.plan(None, muchos)
        self.assertIsNone(tree)
        self.assertEqual(linea, "⚠ no publico los marcos en /frames: el árbol de robot.toml trae 2001 marcos y el máximo es "
                                "2000")

    def test_solo_joints(self):
        """Con solo [[joints]] también hay /frames: lo publica agmen run y robot.toml lo cuenta entre sus topics."""
        from agmen import cli

        cfg, dicho = cargar(MINIMO + TABLAS[3]), []
        tree = cli._frames_for(cfg, mock.Mock(say=dicho.append))
        self.assertEqual(([g.name for g in tree.joints], tree.frames, dicho), (["brazo"], [], []))
        self.assertIn("/frames", cfg.topics_used())
        self.assertNotIn("/frames", cargar(MINIMO).topics_used())
        self.assertNotIn("/frames", cargar(MINIMO + TABLAS[3] + "\n[hub]\nenabled = false\n").topics_used())
        self.assertIsNone(cli._frames_for(cargar(MINIMO), mock.Mock(say=dicho.append)))
        with tempfile.TemporaryDirectory() as d:            # y con --play, lo mismo
            player = play.Player(grabacion(os.path.join(d, "v.mcap"), topics=("/imu",)), paused=True, quiet=True)
            tree, _ = cli._plan_play(cfg, mock.Mock(archivo="robot.toml", profile=None, http=None, skip=[]), player)
            player.reader.close()
        self.assertEqual([g.name for g in tree.joints], ["brazo"])

    def test_play_topic_sin_frames(self):
        path = self.grabar([arbol()], ["/frames", "/pose"])
        self.assertEqual(self.plan(path, topics=["/pose"])[1], [])       # iguales: no hay nada que decir
        self.assertIsNotNone(self.plan(path, topics=["/pose"])[0])
        tree, (linea,), _ = self.plan(path, TABLAS[:-1], topics=["/pose"])
        self.assertIsNotNone(tree)
        self.assertIn("solo en la grabación: los marcos pie", linea)
        self.assertIn("agrega --play-topic /frames", linea)

    def test_lo_que_falta_es_de_otro_perfil(self):
        """El capítulo 20: [[topic]] /camara es del perfil sim y se reproduce con replay. Dice que por eso falta."""
        sim = 'profile = "sim"\n'
        path = self.grabar([arbol()])
        aviso = "⚠ manda el /frames de la grabación, y es distinto del robot.toml de hoy: solo en la grabación: "
        self.assertEqual(self.plan(path, [TABLAS[0], TABLAS[1] + sim, *TABLAS[2:]])[1],
                         [aviso + "el frame de /camara (ese [[topic]] es del perfil 'sim', y aquí corre el perfil 'replay')"])
        varios = [TABLAS[0], TABLAS[1] + sim, *TABLAS[2:7], TABLAS[7] + sim, TABLAS[8] + sim, *TABLAS[9:]]
        self.assertIn("solo en la grabación: los marcos camara, camara_optical (esos [[frame]] son del perfil 'sim', y aquí "
                      "corre el perfil 'replay')", self.plan(path, varios)[1][0])
        # Uno es de otro perfil y el otro ya no está: solo se explica el primero
        self.assertIn("los marcos muslo, pie (el [[frame]] muslo es del perfil 'sim', y aquí corre el perfil 'replay')",
                      self.plan(path, [*TABLAS[:9], TABLAS[9] + sim])[1][0])
        # Ya no está en ningún perfil: no hay nada que explicar
        self.assertEqual(self.plan(path, [TABLAS[0], *TABLAS[2:]])[1], [aviso + "el frame de /camara"])

    def test_robot_toml_sin_marcos(self):
        tree, lines, _ = self.plan(self.grabar([arbol()]), [])
        self.assertIsNone(tree)
        self.assertEqual(lines, ["marcos: los de la grabación (7 marcos, 3 articulaciones); robot.toml no declara ninguno"])


# --- --play con otras articulaciones (RFC 0013 §5.2) -------------------------------------------------------------

T0 = 1_700_000_000_000_000_000
MUX = '''
[[mux]]
name = "m"
output = "/patas/cmd"
[[mux.input]]
name = "politica"
topic = "/politica/cmd"
priority = 1
'''


def grabacion(path, *trees, n=2, topics=("/patas/estado", "/patas/cmd", "/imu"), **kw):
    """Un .mcap con un /frames por segundo (los `trees`, en orden) y un mensaje de cada topic cada 100 ms."""
    from agmen import _mcap

    w = _mcap.Writer(path, profile="agmen", chunk_size=2000, **kw)
    w.add_attachment("robot.toml", "text/plain", b"[robot]")
    tipos = {t: msgs.JointState[n] if "estado" in t else msgs.JointCommand[n] if "cmd" in t else msgs.Imu for t in topics}
    if trees:
        tipos["/frames"] = msgs.FrameTree
    ch = {t: w.add_channel(t, "agmen", w.add_schema(c.LAYOUT.name, "agmen", c.SCHEMA_TEXT.encode()))
          for t, c in tipos.items()}
    for i in range(10 * max(1, len(trees))):
        t = T0 + i * 100_000_000
        for topic, clase in tipos.items():
            if topic == "/frames":
                if i % 10 == 0:
                    w.add_message(ch[topic], t, t, i, wire.encode(trees[i // 10], i, t, t, topic=topic, source_id=5))
                continue
            m = clase()
            if clase is not msgs.Imu:
                m = clase(position=[0.0] * n, **({"velocity": [0.0] * n, "effort": [0.0] * n} if "estado" in topic else
                                                 {"kp": [0.0] * n, "kd": [0.0] * n}))
            w.add_message(ch[topic], t, t, i, wire.encode(m, i, t, t, topic=topic, source_id=6))
    w.close()
    return path


class TestPlayOtrasArticulaciones(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = d.name
        self.path = os.path.join(d.name, "vuelta.mcap")

    def con(self, *nombres, grupo="patas"):
        """Un árbol con esa lista en el grupo de /patas/estado y /patas/cmd."""
        t = arbol()
        t.joints[0].names, t.joints[0].name = list(nombres), grupo
        t.joints[0].kp = t.joints[0].kd = []
        return t

    def revisar(self, tablas=(TABLAS[2],), topics=None):
        """(las líneas, el Player) de play_names.check; ValueError si no arranca."""
        from agmen import play_names
        from agmen.run import joint_names_table

        cfg = cargar(MINIMO + "".join(tablas), "replay")
        p = play.Player(self.path, topics, paused=True, quiet=True, from_run=True, names=joint_names_table(cfg))
        try:
            trees = frames_pub.recorded_trees(p)[0] if p.has_topic("/frames") else []
            return play_names.check(cfg, p, trees, "robot.toml"), p
        finally:
            p.reader.close()

    def falla(self, *textos, **kw) -> str:
        with self.assertRaises(ValueError) as e:
            self.revisar(**kw)
        for t in textos:
            self.assertIn(t, str(e.exception))
        return str(e.exception)

    def test_la_misma_lista(self):
        """También si el grupo se llama de otra forma: se compara por topic."""
        grabacion(self.path, self.con("cadera", "rodilla", grupo="piernas"))
        lines, p = self.revisar()
        self.assertEqual(lines, [])
        self.assertEqual(p.checked_names, {"/patas/estado", "/patas/cmd"})
        self.assertEqual(p.names["/patas/cmd"], ("cadera", "rodilla"))

    def test_otro_orden(self):
        grabacion(self.path, self.con("rodilla", "cadera"))
        texto = self.falla("'/patas/cmd', '/patas/estado': se grabó con otra lista", "en la grabación: rodilla, cadera\n",
                           "en robot.toml:   cadera, rodilla\n", "No arranco nada",
                           "la primera diferencia es la articulación 1: 'rodilla' en la grabación, 'cadera' en robot.toml",
                           "corrige robot.toml, o usa el del día en que se grabó (viene adjunto en la grabación",
                           f"agmen run robot.toml --play {self.path} --play-topic /imu")
        self.assertFalse(texto.rstrip().endswith("/frames"))          # el comando sugerido va sin el árbol de ese día

    def test_solo_los_que_se_reproducen(self):
        """Se compara con el /frames grabado aunque --play-topic no lo incluya; lo que no se reproduce no estorba, menos
        si /frames sí se reproduce: su lista valdría para todos."""
        grabacion(self.path, self.con("rodilla", "cadera"))
        self.assertEqual(self.revisar(topics=["/imu"])[0], [])
        self.falla("'/patas/estado', '/patas/cmd': el /frames de la grabación trae otra", topics=["/imu", "/frames"])
        self.assertNotIn("/patas/estado", self.falla("'/patas/cmd'", topics=["/patas/cmd"]))

    def test_el_comando_sugerido_sirve(self):
        import shlex

        grabacion(self.path, self.con("rodilla", "cadera"))
        orden = shlex.split(self.falla().split("solo lo demás, con los marcos de robot.toml: ")[1])
        pedidos = [b for a, b in zip(orden, orden[1:], strict=False) if a == "--play-topic"]
        self.assertEqual(self.revisar(topics=pedidos)[0], [])

    def test_el_comando_sugerido_conserva_tus_opciones(self):
        """Sin el --skip, el nodo y la grabación publicarían lo mismo a la vez."""
        import shlex

        from agmen._shell import shell_command
        from agmen.cli import main

        grabacion(self.path, self.con("rodilla", "cadera"))
        toml = os.path.join(self.dir, "mi robot.toml")
        Path(toml).write_text(MINIMO + '\n[[node]]\nname = "odometria"\ncmd = "./odo"\n' + TABLAS[2], encoding="utf-8")
        for puestas in ([], ["--profile", "real", "--http", "127.0.0.1:0", "--skip", "motor", "--skip", "odometria",
                             "--record", "--no-web", "--no-browser", "--red", "--no-net-check"]):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                self.assertEqual(main(["run", toml, *puestas, "--play", self.path, "--play-topic", "/imu",
                                       "--play-topic", "/patas/cmd"]), 2)
            orden = err.getvalue().split("con los marcos de robot.toml: ")[1].splitlines()[0]
            partes = ["agmen", "run", toml, *puestas, "--play", self.path, "--play-topic", "/imu"]
            self.assertEqual(orden, shell_command(*partes))
            if os.name != "nt":      # shlex lee como bash: en Windows se comería las \ de las rutas (test_comillas.py)
                self.assertEqual(shlex.split(orden), partes)

    def test_solo_en_el_arbol(self):
        """La grabación no trae los topics de las articulaciones, pero sí /frames con otra lista (consejo, §5.2)."""
        for nombres in (("rodilla", "cadera"), ("cadera",), ("cadera", "rodilla", "pie")):
            with self.subTest(nombres=nombres):
                grabacion(self.path, self.con(*nombres, grupo="otro_nombre"), topics=("/imu",))
                texto = self.falla(
                    "'/patas/estado', '/patas/cmd': el /frames de la grabación trae otra lista de articulaciones que "
                    "robot.toml, y quien lo escuche usaría esa\n", f"en la grabación: {', '.join(nombres)}\n",
                    "en robot.toml:   cadera, rodilla\n",
                    f"con los marcos de robot.toml: agmen run robot.toml --play {self.path} --play-topic /imu\n"[:-1])
                self.assertEqual(texto.count("cadera, rodilla\n"), 1, texto)
                self.assertEqual(self.revisar(topics=["/imu"])[0], [], "la salida que da el error")
        grabacion(self.path, self.con("cadera", "rodilla"), self.con("rodilla", "cadera"), topics=("/imu",))
        self.falla("(y la lista cambia a media grabación)")
        grabacion(self.path, self.con("rodilla", "cadera"), topics=("/patas/cmd", "/imu"))
        self.assertNotIn("/patas/estado", self.falla("'/patas/cmd': se grabó con otra lista"))   # una vez basta
        grabacion(self.path, self.con("rodilla", "cadera"), topics=())            # solo trae /frames: no queda qué reproducir
        self.assertNotIn("--play-topic", self.falla("trae otra lista"))

    def test_un_grupo_de_mas_o_de_menos_solo_avisa(self):
        for tablas, grupo in ((TABLAS[2:4], []), (TABLAS[3:4], arbol().joints[:1]), (TABLAS[4:5], arbol().joints)):
            t = arbol()
            t.joints = grupo
            grabacion(self.path, t, topics=("/imu",))
            self.assertEqual(self.revisar(tablas)[0], [])
            p = play.Player(self.path, None, paused=True, quiet=True)
            try:
                tree, lines = frames_pub.plan(cargar(MINIMO + "".join(tablas), "replay"), p)
            finally:
                p.reader.close()                      # en Windows no se puede reescribir un archivo que sigue abierto
            self.assertIsNone(tree)                                               # manda el de la grabación
            self.assertIn("⚠ manda el /frames de la grabación, y es distinto", lines[0])
            self.assertIn("[[joints]]", lines[0])

    def test_cambia_a_media_grabacion(self):
        """Basta un /frames distinto, sea el primero o el último."""
        for trees in ([("cadera", "rodilla"), ("rodilla", "cadera")], [("rodilla", "cadera"), ("cadera", "rodilla")]):
            grabacion(self.path, *(self.con(*x) for x in trees))
            self.falla("(y la lista cambia a media grabación)", "en la grabación: rodilla, cadera")

    def test_otro_numero(self):
        grabacion(self.path, n=3)                                     # sin /frames: lo dice el tipo grabado
        self.falla("'/patas/cmd', '/patas/estado': se grabó con 3 articulaciones y robot.toml dice 2", "cadera, rodilla")
        grabacion(self.path, self.con("a", "b", "c"), n=3)
        self.falla("en la grabación: a, b, c")
        self.assertEqual(self.revisar(topics=["/imu"])[0], [])

    def test_entrada_de_mux(self):
        """/politica/cmd no está en /frames: hereda la lista del command al que va su [[mux]]."""
        tablas = (TABLAS[2], MUX)
        grabacion(self.path, self.con("rodilla", "cadera"), topics=("/politica/cmd", "/imu"))
        self.falla("'/politica/cmd': se grabó con otra lista", tablas=tablas)
        grabacion(self.path, self.con("cadera", "rodilla"), topics=("/politica/cmd", "/imu"))
        lines, p = self.revisar(tablas)
        self.assertEqual((lines, p.checked_names), ([], {"/politica/cmd"}))
        grabacion(self.path, topics=("/politica/cmd",), n=5)
        self.falla("'/politica/cmd': se grabó con 5 articulaciones y robot.toml dice 2", tablas=tablas)

    def test_ya_no_esta_en_joints(self):
        grabacion(self.path, self.con("rodilla", "cadera"))
        lines, p = self.revisar((TABLAS[4],))
        self.assertEqual(p.names, {"/patas/cmd": ("rodilla", "cadera"), "/patas/estado": ("rodilla", "cadera")})
        self.assertIn("'/patas/cmd' ya no está en [[joints]] de robot.toml: lo reproduzco declarando la lista de la "
                      "grabación (rodilla, cadera (2 nombres))", lines)
        grabacion(self.path, self.con("rodilla", "cadera"), self.con("cadera", "rodilla"))
        lines, p = self.revisar((TABLAS[4],))
        self.assertEqual(p.names, {})
        self.assertIn("cambia a la mitad: lo reproduzco sin declarar ninguna", lines[0])

    def test_sin_frames_avisa(self):
        grabacion(self.path)
        lines, p = self.revisar()
        self.assertEqual((lines, p.checked_names), ([], set()))       # el aviso (⚠) lo da el Player al empezar: test_play

    def test_muchos_topics_y_nombres(self):
        otros = tuple(f"/t{i}" for i in range(30))
        muchos = [f"j{i}" for i in range(100)]
        grabacion(self.path, self.con(*muchos), n=100, topics=("/patas/cmd", *otros))
        texto = self.falla("y 36 más", "un --play-topic por cada topic que quieras, sin /patas/cmd ni /frames")
        self.assertLess(len(texto), 2500)

    def test_agmen_run_no_corre_nada(self):
        """Ni [robot] before, ni los nodos: sale con 2 y lo dice."""
        grabacion(self.path, self.con("rodilla", "cadera"))
        Path(self.dir, "huella.py").write_text("import sys; open(sys.argv[1], 'w').close()", encoding="utf-8")
        texto = ('[robot]\nname = "r"\nbefore = ["python huella.py before"]\n\n[[node]]\nname = "n"\n'
                 'cmd = "python huella.py nodo"\n\n[web]\nenabled = false\n' + TABLAS[2])
        Path(self.dir, "robot.toml").write_text(texto, encoding="utf-8")
        env = {**os.environ, "PYTHONPATH": str(HERE), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
               "AGMEN_HUB": "127.0.0.1:9"}
        p = subprocess.run([sys.executable, "-m", "agmen", "run", "robot.toml", "--play", self.path], cwd=self.dir, env=env,
                           capture_output=True, text=True, encoding="utf-8", timeout=60)
        self.assertEqual((p.returncode, p.stdout), (2, ""), p.stderr)
        self.assertTrue(p.stderr.startswith("error: --play: la grabación y robot.toml no tienen las mismas"), p.stderr)
        self.assertNotIn("Traceback", p.stderr)
        self.assertEqual(sorted(os.listdir(self.dir)), ["huella.py", "robot.toml", "vuelta.mcap"])

    def test_agmen_run_sin_nada_que_reproducir(self):
        """Solo trae un /frames que no sirve: se dice con palabras, no con un hueco."""
        malo = msgs.FrameTree(frames=[msgs.Frame(name=f"m{i}") for i in range(2001)])
        grabacion(self.path, malo, malo, topics=())
        Path(self.dir, "nada.py").write_text("import time; time.sleep(60)", encoding="utf-8")
        Path(self.dir, "robot.toml").write_text('[robot]\nname = "r"\n\n[[node]]\nname = "n"\ncmd = "python nada.py"\n\n'
                                                '[web]\nenabled = false\n', encoding="utf-8")
        env = {**os.environ, "PYTHONPATH": str(HERE), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
               "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        p = subprocess.Popen([sys.executable, "-u", "-m", "agmen", "run", "robot.toml", "--play", self.path], cwd=self.dir,
                             env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", **kw)
        salida = []
        hilo = threading.Thread(target=lambda: salida.extend(iter(p.stdout.readline, "")), daemon=True)
        hilo.start()
        try:
            self.assertTrue(esperar(lambda: "reproducción de" in "".join(salida), 30), salida)
        finally:
            p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
            try:
                p.wait(30)
            finally:
                p.kill()
                hilo.join(5)
                p.stdout.close()
        self.assertIn(f"reproducción de {self.path} (ningún topic que sirva; 1.0 s), lo manda", "".join(salida))

    def test_un_indice_que_lleva_a_otro_topic(self):
        """El mensaje al que lleva el índice dice de qué canal es: si no es el pedido, el archivo está dañado."""
        from agmen import _mcap

        grabacion(self.path, arbol())
        data = bytearray(Path(self.path).read_bytes())
        with _mcap.Reader(self.path) as r:
            pide, otro = (next(c.id for c in r.channels.values() if c.topic == t) for t in ("/frames", "/imu"))
            chunk = next(c for c in r.chunks if pide in c.index and otro in c.index)
        # MessageIndex: opcode (1), largo (8), canal (2), tamaño de la lista (4) y (hora, lugar) de cada mensaje
        lugar = {c: chunk.index[c] + 1 + 8 + 2 + 4 + 8 for c in (pide, otro)}
        data[lugar[pide]:lugar[pide] + 8] = data[lugar[otro]:lugar[otro] + 8]
        Path(self.path).write_bytes(data)
        with _mcap.Reader(self.path) as r, self.assertRaisesRegex(_mcap.McapError, "el índice de un chunk lleva a otro topic"):
            list(_mcap.indexed_messages(r, "/frames"))

    def test_por_el_indice(self):
        """Leer /frames por el índice da lo mismo que recorrer todo; cortada (sin índice), también."""
        from agmen import _mcap

        try:
            import zstandard  # noqa: F401
            formatos = ("", "zstd")
        except ImportError:
            formatos = ("",)
        trees = [self.con(f"a{i}", "b") for i in range(12)]

        def leer(it):
            return [(m.channel.id, m.sequence, m.log_time, m.publish_time, bytes(m.data)) for m in it]
        for comp in formatos:
            grabacion(self.path, *trees, compression=comp)
            with _mcap.Reader(self.path) as r:
                self.assertGreater(len(r.chunks), 5)
                self.assertTrue(all(c.index for c in r.chunks))
                todo = leer(r.messages(["/frames"]))
                with mock.patch.object(r, "messages", side_effect=AssertionError("recorrió todo")):
                    self.assertEqual(leer(_mcap.indexed_messages(r, "/frames")), todo)
                self.assertEqual(len(todo), 12)
        grabacion(self.path, *trees)
        cortada = os.path.join(self.dir, "cortada.mcap")
        Path(cortada).write_bytes(Path(self.path).read_bytes()[:-3000])
        with _mcap.Reader(cortada) as r:
            self.assertFalse(r.complete)
            n = len(leer(_mcap.indexed_messages(r, "/frames")))
            self.assertGreater(n, 5)
            self.assertEqual(n, len(leer(r.messages(["/frames"]))))


class RelojDeMentira:
    """El tiempo, los mensajes y el "para ya" de un FrameEcho, sin hilos ni red: nada depende de lo cargada que esté la
    máquina. Hace de time, de select y de stop (threading.Event) en frames_cmd; el tiempo solo pasa cuando FrameEcho
    espera. `llegan`: {topic: [(cuándo, mensaje)]}. `paron`: (cuándo, cuánto): ese rato el proceso no corre, y lo que
    llega se queda en la cola, como con la máquina cargada."""

    def __init__(self, llegan, hasta: float, paron=None) -> None:
        self.ahora, self.hasta, self.paron = 0.0, hasta, paron
        self.colas = {topic: [(t, wire.encode(m, i, 1, topic=topic, source_id=7)) for i, (t, m) in enumerate(ms)]
                      for topic, ms in llegan.items()}

    def monotonic(self) -> float:
        return self.ahora

    def monotonic_ns(self) -> int:
        return round(self.ahora * 1e9)

    def pasa(self, segundos: float) -> None:
        self.ahora += max(segundos, 0.001)
        if self.paron is not None and self.ahora >= self.paron[0]:
            self.ahora, self.paron = self.ahora + self.paron[1], None

    sleep = wait = pasa

    def is_set(self) -> bool:
        return self.ahora >= self.hasta

    def select(self, leen, _escriben, _errores, segundos):
        self.pasa(min([segundos, *(cola[0][0] - self.ahora for cola in self.colas.values() if cola)]))
        return leen, [], []

    def suscriptor(self, topic):
        cola = self.colas[topic]

        def receive_raw(timeout=0):
            if timeout and not (cola and cola[0][0] <= self.ahora):
                self.pasa(min([timeout, *(t - self.ahora for t, _ in cola[:1])]))
            return (cola.pop(0)[1], "127.0.0.1:1") if cola and cola[0][0] <= self.ahora else None
        return mock.Mock(receive_raw=receive_raw, filenos=lambda: [0])


# --- agmen frame ------------------------------------------------------------------------------------------------

class TestComandos(ConHub):
    def setUp(self):
        super().setUp()
        self.poses = {}

    def publicar(self, tree=None):
        return self.abrir(frames_pub.FramesPublisher(tree or arbol(), self.logs.append).start())

    def correr(self, *args):
        """agmen frame … en este proceso: (código, stdout, stderr)."""
        from agmen.cli import main

        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = main(["frame", *args])
        return code, out.getvalue(), err.getvalue()

    def emitir(self, topic, tipo, *mensajes, cada=0.02):
        """Publica los mensajes, en círculo, hasta el final de la prueba."""
        pub, stop = agmen.Publisher(tipo, topic), threading.Event()

        def run():
            i = 0
            while not stop.is_set():
                pub.publish(mensajes[i % len(mensajes)])
                i += 1
                stop.wait(cada)
            pub.close()
        hilo = threading.Thread(target=run, daemon=True)
        hilo.start()
        self.addCleanup(hilo.join, 5)
        self.addCleanup(stop.set)

    def test_list(self):
        self.publicar()
        code, out, err = self.correr("list")
        self.assertEqual((code, err), (0, ""))
        lineas = out.splitlines()
        self.assertIn(f"# robot 'r' · perfil real · 7 marcos, 3 articulaciones · versión {arbol().version} · /frames de",
                      lineas[0])
        self.assertIn("└─ base_link", out)
        self.assertRegex(out, r"\nodom +raíz\n")
        self.assertRegex(out, r"├─ camara +fijo +xyz \(0\.1, 0, 0\.08\) m · giro \(0, 12\.5, 0\)°")
        self.assertRegex(out, r"└─ pie +articulación +rodilla, se desliza sobre \(0, 0, 1\) · /patas/estado\[1\]")
        self.assertRegex(out, r"base_link +topic +/odom · hold_ms 100")
        self.assertRegex(out, r"/camara +camara_optical")

    def test_list_de_un_archivo(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(MINIMO + "".join(TABLAS), encoding="utf-8")
            code, out, _ = self.correr("list", path)
            self.assertEqual(code, 0)
            self.assertIn("no de /frames", out)
            Path(path).write_text(MINIMO, encoding="utf-8")
            code, _, err = self.correr("list", path)
            self.assertEqual(code, 1)
            self.assertIn("no declara marcos", err)
            self.assertEqual(self.correr("list", os.path.join(d, "no.toml"))[0], 2)

    def test_un_archivo_sin_nodos(self):
        """Para ver o publicar el árbol no hacen falta nodos; para agmen run, sí."""
        from agmen.cli import main

        texto = '[robot]\nname = "r"\n' + "".join(TABLAS[4:6])
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(texto, encoding="utf-8")
            code, out, err = self.correr("list", path)
            self.assertEqual((code, err), (0, ""))
            self.assertIn("└─ base_link", out)
            vistos = []
            with mock.patch("agmen.cli._wait_for_ctrl_c", lambda stop: vistos.append(esperar(lambda: "/frames" in {
                    e.topic for e in list(self.hub.endpoints.values())}))):
                code, out, err = self.correr("publish", path)
            self.assertEqual((code, err, vistos), (0, "", [True]))
            self.assertIn("# publico /frames: robot 'r'", out)
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                self.assertEqual(main(["run", path, "--no-web"]), 2)
            self.assertTrue(err.getvalue().startswith(f"error en {path}: no declara ningún nodo. "), err.getvalue())
            Path(path).write_text("node = 3\n" + texto, encoding="utf-8")      # mal escrito sí es un error, también aquí
            self.assertEqual(self.correr("list", path)[0], 2)

    def test_los_errores_dicen_el_archivo_una_vez(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(MINIMO + TABLAS[6], encoding="utf-8")
            code, _, err = self.correr("list", path)
            self.assertEqual(code, 2)
            self.assertTrue(err.startswith(f"error en {path}:8: el marco 'imu' cuelga de 'base_link', que no existe"), err)
            self.assertEqual(err.count("robot.toml:"), 1, err)
            Path(path).write_text(MINIMO + "".join(f'\n[[frame]]\nname = "m{i}"\n' for i in range(2001)), encoding="utf-8")
            code, _, err = self.correr("list", path)
        self.assertEqual((code, err),
                         (1, f"error: el árbol de {path} trae 2001 marcos y el máximo es 2000. Con más, /frames no se publica: "
                             f"nadie podría preguntar por un marco, ni verlos en Foxglove. Quita los que nadie usa, de "
                             f"robot.toml o del modelo\n"))

    def test_skip_no_se_confunde_con_autostart(self):
        """Los dos dejan el nodo sin arrancar, y el aviso dice cuál de los dos fue."""
        from agmen.run import Launcher

        cfg = cargar(MINIMO + '\n[[node]]\nname = "vision"\ncmd = "./vision"\nautostart = false\n')
        motor, vision = cfg.nodes
        motor.autostart, motor.by_skip = False, True                 # lo que hace agmen run --skip motor
        self.assertFalse(vision.by_skip)
        salida, dicho = io.StringIO(), []
        lanzador = Launcher(cfg, salida)
        with mock.patch.object(lanzador, "say", dicho.append):
            lanzador.start_all()
        self.assertEqual(dicho[:2], ["'motor' no arranca: lo pediste con --skip; si lo quieres, inícialo desde el panel",
                                     "'vision' no arranca solo (autostart = false); inícialo desde el panel"])

    def test_topic_list(self):
        """/frames es de Agmen: con [[topic]] declarados no se marca como ajeno a robot.toml; los demás, sí."""
        from agmen.cli import main

        self.hub.expected["/imu"] = hub.Expected("/imu", "", False)
        self.publicar()
        self.abrir(agmen.Publisher(Otro, "/otro"))
        self.assertTrue(esperar(lambda: {e.topic for e in list(self.hub.endpoints.values())} == {"/frames", "/otro"}))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(main(["topic", "list"]), 0)
        lineas = {x.split()[0]: x for x in out.getvalue().splitlines() if x.startswith("/")}
        self.assertNotIn("robot.toml", lineas["/frames"])
        self.assertIn("no está en robot.toml", lineas["/otro"])

    def test_dos_publicadores_distintos(self):
        self.publicar()
        otro = arbol()
        otro.frames.pop()
        self.publicar(otro)
        time.sleep(0.5)
        code, _, err = self.correr("list")
        self.assertEqual(code, 0)
        self.assertIn("hay dos publicadores de /frames con árboles distintos", err)

    def test_no_tree(self):
        with mock.patch.object(frames_cmd, "TREE_WAIT_S", 0.3):
            for args in (["list"], ["echo", "a", "b"]):
                code, out, err = self.correr(*args)
                self.assertEqual((code, out), (1, ""))
                self.assertEqual(err.strip(), "NO_TREE: nadie publica /frames: arranca con agmen run, o corre agmen frame "
                                              "publish robot.toml")
            self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))         # anunciado, pero no manda (una pausa)
            self.assertIn("no llegó nada. Si es una reproducción en pausa", self.correr("list")[2])
        with mock.patch.dict(os.environ, {"AGMEN_HUB": "127.0.0.1:9"}):
            t0 = time.monotonic()
            self.assertIn("(no hay un agmen hub en 127.0.0.1:9)", self.correr("list")[2])
            self.assertLess(time.monotonic() - t0, 2.5)

    def test_un_hub_que_tarda_no_es_que_nadie_publica(self):
        """Con la computadora cargada el hub tarda en contestar quién publica: se insiste, y si no contesta se dice eso."""
        self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        real, veces = frames_pub.publishers, []

        def tarda(**kw):
            veces.append(1)
            if len(veces) < 3:
                raise ConnectionError("no contesta")
            return real(**kw)
        with mock.patch.object(frames_cmd, "TREE_WAIT_S", 0.3), mock.patch.object(frames_pub, "publishers", tarda):
            self.assertIn("no llegó nada. Si es una reproducción en pausa", self.correr("list")[2])
        with mock.patch.object(frames_cmd, "TREE_WAIT_S", 0.3), mock.patch.object(frames_cmd, "HUB_WAIT_S", 0.5), \
                mock.patch.object(frames_pub, "publishers", side_effect=ConnectionError("no contesta")):
            err = self.correr("list")[2]
            self.assertIn("no contesta en 0.5 s: no sé si alguien publica /frames", err)
            self.assertNotIn("nadie publica", err)
            self.publicar()
            with mock.patch.object(frames_cmd, "TREE_WAIT_S", 3.0):
                code, out, _ = self.correr("list")
            self.assertEqual(code, 0)
            self.assertIn("/frames de no sé quién (el hub no contesta)", out)

    def test_un_hub_lento(self):
        """Contesta en 1.3 s, a todo: hay hub, y hay quien publica."""
        real = self.hub._handle_one

        def lento(op, *args):
            if op in ("ping", "query"):
                time.sleep(1.3)
            return real(op, *args)
        self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        with mock.patch.object(self.hub, "_handle_one", lento), mock.patch.object(frames_cmd, "TREE_WAIT_S", 0.3):
            self.assertIn("no llegó nada. Si es una reproducción en pausa", self.correr("list")[2])
            self.publicar()
            with mock.patch.object(frames_cmd, "TREE_WAIT_S", 5.0):
                code, out, err = self.correr("list")
        self.assertEqual(code, 0, err)
        self.assertIn("└─ base_link", out)

    def test_un_hub_que_no_contesta(self):
        """El puerto está abierto y nadie contesta (kill -STOP): no se sabe si alguien publica, y no se inventa."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as mudo:
            mudo.bind(("127.0.0.1", 0))
            donde = f"127.0.0.1:{mudo.getsockname()[1]}"
            with mock.patch.dict(os.environ, {"AGMEN_HUB": donde}), mock.patch.object(frames_cmd, "HUB_WAIT_S", 0.5):
                for args in (["list"], ["echo", "a", "b"]):
                    code, out, err = self.correr(*args)
                    self.assertEqual((code, out), (1, ""))
                    self.assertTrue(err.startswith(f"NO_TREE: el agmen hub de {donde} no contesta en 0.5 s: no sé si "), err)
                    self.assertNotIn("nadie publica", err)
                    self.assertNotIn("no hay un agmen hub", err)
        self.assertEqual(frames_cmd.HUB_WAIT_S, 3.0)

    def test_no_gira_si_el_error_es_inmediato(self):
        """En Windows, preguntar a un puerto cerrado falla en el acto."""
        veces = []

        def falla(**kw):
            veces.append(1)
            raise ConnectionError
        with mock.patch.object(frames_cmd, "HUB_WAIT_S", 0.5), mock.patch.object(frames_pub, "publishers", falla):
            self.assertIsNone(frames_cmd._sources())
        self.assertIn(len(veces), range(2, 8))

    def test_cambia_el_camino(self):
        """El título del camino nuevo sale antes de su primera pose, aunque el árbol acabe de cambiar."""
        T, dicho, stop = msgs.FrameTree, [], threading.Event()
        caminos = [T(frames=[F(name="r"), por_topic("a", f"/p{i}")]) for i in (1, 2)]
        for i in (1, 2):
            self.emitir(f"/p{i}", msgs.Pose, msgs.Pose(position=V(i, 0, 0)))
        pub, actual = agmen.Publisher(T, "/frames"), [caminos[0]]

        def manda():
            while not stop.wait(0.03):
                pub.publish(actual[0])
            pub.close()
        manda = threading.Thread(target=manda, daemon=True)
        manda.start()
        eco = frames_cmd.FrameEcho("a", "r", 0, dicho.append, dicho.append)
        hilo = threading.Thread(target=eco.run, args=(stop,), daemon=True)
        hilo.start()

        def pose(i):
            return f"xyz (   {i}.0000,"
        try:
            for i in (1, 2, 1, 2):                                # el segundo cambio, menos de 5 s después del primero
                actual[0], desde = caminos[i - 1], len(dicho)
                self.assertTrue(esperar(lambda i=i, desde=desde: any(pose(i) in x for x in dicho[desde:]), 4), dicho[-5:])
            quieto = [x for x in dicho if x.startswith("# a visto desde r")]
            self.assertEqual(len(quieto), 4, quieto)
            # y si no para: uno por segundo, como mucho
            desde, t0 = len(dicho), time.monotonic()
            with mock.patch.object(frames_cmd, "TREE_PERIOD_S", 0.05):
                while time.monotonic() - t0 < 3:
                    actual[0] = caminos[int((time.monotonic() - t0) / 0.15) % 2]
                    time.sleep(0.02)
        finally:
            stop.set()
            hilo.join(5)
            manda.join(5)
            eco.close()
        self.assertLessEqual(sum(x.startswith("# a visto desde r") for x in dicho[desde:]), 4)
        titulo = None
        for x in dicho:                                           # ninguna pose sale con el título de otro camino
            if x.startswith("# a visto desde r"):
                titulo = 1 if "/p1" in x else 2
            elif x.startswith("xyz"):
                self.assertIn(pose(titulo), x)

    def test_sin_salida(self):
        """agmen frame … >&-: Python arranca con sys.stdout = None."""
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(MINIMO + "".join(TABLAS), encoding="utf-8")
            for cual, codigo, args in (("stdout", 0, ["list", path]), ("stderr", 0, ["list", path]),
                                       ("stdout", 1, ["echo", "a", "b"]), ("stderr", 1, ["echo", "a", "b"])):
                with self.subTest(cual=cual, args=args):
                    p = subprocess.run([sys.executable, "-c", f"import sys; sys.{cual} = None\nfrom agmen.cli import main\n"
                                                              f"sys.exit(main(['frame', *sys.argv[1:]]))", *args],
                                       env={**os.environ, "PYTHONPATH": str(HERE), "PYTHONUTF8": "1",
                                            "AGMEN_HUB": "127.0.0.1:9"},
                                       capture_output=True, text=True, encoding="utf-8", timeout=30)
                    self.assertEqual(p.returncode, codigo, p.stderr)
                    self.assertNotIn("Traceback", p.stderr)
                    if cual == "stderr":
                        self.assertNotIn("NO_TREE", p.stdout)      # un error no se cuela en la salida

    def test_cuando_se_acepta_a_otro_publicador(self):
        """3 s sin nada del primero (RFC 0013 §5.2), en agmen frame y en el panel."""
        from agmen.panel import foxglove

        self.assertEqual((hub.SOURCE_GONE_S, foxglove.SOURCE_TIMEOUT_NS), (3.0, 3_000_000_000))
        feed = self.abrir(frames_cmd.TreeFeed(self.logs.append))
        otro = arbol()
        otro.frames.pop()

        def llega(tree, source):
            feed._next.clear()
            datos = [(wire.encode(tree, 0, 1, topic="/frames", source_id=source), "x"), None]
            with mock.patch.object(feed.rx, "receive_raw", lambda t: datos.pop(0)):
                return feed.poll()
        self.assertTrue(llega(arbol(), 1))
        feed._heard -= 2.5
        self.assertFalse(llega(otro, 2))
        self.assertIn("hay dos publicadores", self.logs[-1])
        feed._heard -= 0.6
        self.assertTrue(llega(otro, 2))
        self.assertEqual((feed._source, len(feed.tree.frames)), (2, len(otro.frames)))

    def test_muchos_publicadores(self):
        """Se guarda algo de SOURCES_MAX como mucho, y nunca se tira lo de quien se usa."""
        feed = self.abrir(frames_cmd.TreeFeed(self.logs.append))
        feed._source, feed._heard = 1, time.monotonic()
        datos = [(wire.encode(arbol(), 0, 1, topic="/frames", source_id=i), "x") for i in range(1, 60)] + [None]
        with mock.patch.object(feed.rx, "receive_raw", lambda t: datos.pop(0)), \
                mock.patch.object(frames_cmd, "DRAIN_S", 30.0):
            feed._drain(0)
        self.assertEqual(len(feed._new), frames_cmd.SOURCES_MAX)
        self.assertEqual((1 in feed._new, 59 in feed._new), (True, True))

    def inundar(self, *trees, cada=0.01):
        self.emitir("/frames", msgs.FrameTree, *trees, cada=cada)

    def enormes(self, n=1992):
        """Árboles válidos que cambian: cada uno tarda en revisarse más que lo que tarda en llegar el siguiente."""
        fijos = [F(name=f"g{j}", parent="odom") for j in range(n - 3)]
        return [msgs.FrameTree(robot="r", frames=[F(name="odom"), por_topic("base", "/odom", "odom"),
                                                  F(name="c", parent="base", translation=V(i, 0, 0)), *fijos])
                for i in range(6)]

    def test_un_frames_que_no_para(self):
        """100 árboles distintos por segundo: list termina, y de lo que llega solo se revisa lo más nuevo."""
        self.inundar(*self.enormes())
        real, veces = frames_tree.checked_tree, []
        with mock.patch.object(frames_tree, "checked_tree", lambda p: (veces.append(1), real(p))[1]):
            t0 = time.monotonic()
            code, out, err = self.correr("list")
            self.assertEqual((code, err), (0, ""))
            self.assertLess(time.monotonic() - t0, 6)
            self.assertIn("1992 marcos", out)
            self.assertLessEqual(len(veces), 2)
            veces.clear()
            t0 = time.monotonic()
            with mock.patch.object(frames_cmd, "CHANGE_SAY_S", 60.0):      # aunque la máquina vaya cargada y tarde más
                _, say = self.eco("c", "odom", hasta="nada que lo diga", segundos=3.0, falla=False)
            self.assertLessEqual(len(veces), 1 + (time.monotonic() - t0) / frames_cmd.TREE_PERIOD_S)
        self.assertEqual(sum("cambió" in x for x in say), 1, say)

    def test_uno_que_no_sirve_y_no_para(self):
        """Todos malos y todos distintos: el plazo de wait() se cumple igual."""
        malos = [msgs.FrameTree(frames=[F(name=f"m{i}_{j}") for j in range(2001)]) for i in range(6)]
        self.inundar(*malos)
        with mock.patch.object(frames_cmd, "TREE_WAIT_S", 1.0):
            t0 = time.monotonic()
            code, out, err = self.correr("list")
        self.assertEqual((code, out, len(err.splitlines())), (1, "", 2), err)
        self.assertLess(time.monotonic() - t0, 5)

    def test_llega_mas_rapido_de_lo_que_se_lee(self):
        """La cola nunca se vacía: poll() vuelve igual, y wait() mira su plazo."""
        feed, n = self.abrir(frames_cmd.TreeFeed(self.logs.append)), iter(range(10 ** 9))
        malo = msgs.FrameTree(frames=[F(name="a", kind=9)])

        def siempre(timeout):
            if time.monotonic() - t0 > 8:
                return None                                                       # (que la prueba no se quede colgada)
            return wire.encode(malo, next(n), 1, topic="/frames", source_id=7), "x"
        with mock.patch.object(feed.rx, "receive_raw", siempre), mock.patch.object(frames_cmd, "TREE_WAIT_S", 0.5):
            t0 = time.monotonic()
            self.assertIn("no sirve", feed.wait())
            self.assertLess(time.monotonic() - t0, 5)

    def test_se_usa_el_ultimo(self):
        """Lo que se saltó no importa, pero el último sí: al dejar de cambiar, queda ese."""
        *_, ultimo = trees = self.enormes(5)
        feed = self.abrir(frames_cmd.TreeFeed(self.logs.append))
        pub = self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))
        self.assertTrue(esperar(lambda: pub.publish(trees[0]) and feed.poll(0.02)))
        for t in trees * 3:
            pub.publish(t)
        self.assertTrue(esperar(lambda: feed.poll(0.02) and feed.version == frames_tree.tree_version(ultimo)))
        self.assertGreater(feed.changes, 10)

    def test_avisos_con_tope(self):
        """Cada cosa se dice una vez; y si cada árbol trae otras, hay un máximo."""
        def malos(i, n):
            return msgs.FrameTree(frames=[F(name="r"), F(name="a", parent="r", translation=V(i, 0, 0)),
                                          *(F(name=f"x{i * k}", parent="zz") for k in range(1, n))])
        dicho = []
        feed = self.abrir(frames_cmd.TreeFeed(dicho.append))
        pub = self.abrir(agmen.Publisher(msgs.FrameTree, "/frames"))

        def manda(t):
            self.assertTrue(esperar(lambda: pub.publish(t) and feed.poll(0.02)))
        with mock.patch.object(frames_cmd, "TREE_PERIOD_S", 0.0):
            for i in range(3):
                manda(msgs.FrameTree(frames=[F(name="r"), F(name="a", parent="r", translation=V(i, 0, 0)),
                                             F(name="x", parent="zz")]))
            self.assertEqual(dicho, ["⚠ /frames: no uso el marco 'x': cuelga de 'zz', que no está"])
            for i in range(10, 30):
                manda(malos(i, 6))
        self.assertEqual(len(dicho), frames_cmd.NOTICES_MAX + 1)
        self.assertIn("ya no digo más", dicho[-1])

    def eco_de_mentira(self, frames, segundos: float = 5.0, paron=None, calma: float = 0.5, tope: float = 60.0,
                       revisa: float = 0.05):
        """Un FrameEcho de "a" vista desde "r" con el reloj de RelojDeMentira. Devuelve (lo que mostró, [(cuándo, lo que
        avisó)])."""
        odom = [(0.02 * i, msgs.Pose()) for i in range(int(segundos / 0.02))]
        reloj = RelojDeMentira({"/frames": frames, "/odom": odom}, segundos, paron)
        out, say = [], []
        with mock.patch.object(frames_cmd, "time", reloj), mock.patch.object(frames_cmd, "select", reloj), \
                mock.patch.object(pubsub, "RawSubscriber", reloj.suscriptor), \
                mock.patch.object(frames_cmd, "TREE_PERIOD_S", revisa), mock.patch.object(frames_cmd, "CHANGE_SAY_S", calma), \
                mock.patch.object(frames_cmd, "CHANGE_SAY_MAX_S", tope):
            eco = frames_cmd.FrameEcho("a", "r", 0, out.append, lambda x: say.append((round(reloj.ahora, 1), x)))
            self.assertEqual(eco.run(reloj), 0)
        return out, say

    @staticmethod
    def cambios(desde: float, hasta: float, cada: float = 0.01, distintos: int = 10 ** 9):
        """[(cuándo, árbol)]: un /frames que cambia sin parar; se repite cada `distintos` árboles (o nunca)."""
        base = [F(name="r"), por_topic("m", "/odom", "r")]
        return [(desde + cada * i, msgs.FrameTree(frames=[*base, F(name="a", parent="m", translation=V(i % distintos, 0, 0))]))
                for i in range(round((hasta - desde) / cada))]

    RESUMEN = r"^# el árbol de /frames cambió \d+ veces en \d+ s\. Mira quién lo publica"

    def test_echo_resume_los_cambios(self):
        """El primero, enseguida; si sigue cambiando, cuántas veces y cada vez más espaciado."""
        out, say = self.eco_de_mentira(self.cambios(0, 5))
        self.assertEqual(say[1][1], "# cambió el árbol de /frames", say)
        for _, x in say[2:]:
            self.assertRegex(x, self.RESUMEN)
        t0 = say[1][0]
        self.assertLessEqual(t0, 0.2)
        self.assertEqual([round(t - t0, 1) for t, _ in say[1:]], [0.0, 0.5, 1.5, 3.5], say)
        for (t, x), rato in zip(say[2:], (0.5, 1.0, 2.0), strict=True):          # 100 por segundo, y cada uno cuenta los suyos
            self.assertAlmostEqual(int(x.split(" cambió ")[1].split()[0]), 100 * rato, delta=15, msg=say)
        self.assertGreater(len(out), 50)                        # y las poses siguen saliendo
        self.assertFalse(any("NO_DATA" in x for _, x in say))

    def test_echo_el_resumen_no_se_espacia_sin_fin(self):
        self.assertEqual((frames_cmd.CHANGE_SAY_S, frames_cmd.CHANGE_SAY_MAX_S), (5.0, 60.0))
        _, say = self.eco_de_mentira(self.cambios(0, 7), 7.0, tope=1.5)
        cuando = [t for t, _ in say[1:]]
        self.assertEqual([round(b - a, 1) for a, b in zip(cuando, cuando[1:], strict=False)], [0.5, 1.0, 1.5, 1.5, 1.5], say)

    def test_echo_arboles_que_se_repiten(self):
        """Cada revisión puede encontrar justo el mismo árbol, y no por eso dejó de cambiar."""
        for distintos, cada in ((5, 0.01), (2, 0.013), (2, 0.025), (2, 0.05)):
            with self.subTest(distintos=distintos, cada=cada):
                _, say = self.eco_de_mentira(self.cambios(0, 5, cada, distintos))
                self.assertEqual(say[1][1], "# cambió el árbol de /frames", say)
                self.assertEqual([round(t - say[1][0], 1) for t, _ in say[1:]], [0.0, 0.5, 1.5, 3.5], say)
        _, say = self.eco_de_mentira(self.cambios(0, 30, 0.013, 2), 30.0, calma=5.0, revisa=0.5)       # como de verdad
        self.assertEqual(len(say), 4, say)                      # el título, el primero, y a los 5 y a los 15 s

    def test_echo_parado_no_es_quieto(self):
        """Este proceso se queda parado (la máquina va cargada) y el árbol nunca dejó de cambiar: sigue el resumen."""
        for paron in ((0.3, 1.2), (0.6, 2.5), (1.0, 3.0), (1.7, 5.0)):
            with self.subTest(paron=paron):
                _, say = self.eco_de_mentira(self.cambios(0, 12), 12.0, paron)
                self.assertEqual(say[1][1], "# cambió el árbol de /frames", say)
                self.assertGreater(len(say), 3)
                for _, x in say[2:]:
                    self.assertRegex(x, self.RESUMEN)

    def test_echo_vuelve_a_empezar_si_estuvo_quieto(self):
        """Si de verdad dejó de cambiar un rato, lo siguiente se dice enseguida y la espera vuelve a la de antes. Sigue
        llegando el mismo árbol cada segundo, como con agmen run."""
        fijo = self.cambios(0, 1)[-1][1]
        latidos = [(1.0 + i, fijo) for i in range(8)]
        _, say = self.eco_de_mentira([*self.cambios(0, 1), *latidos, *self.cambios(9, 11)], 11.0)
        otra = [(t, x) for t, x in say if t >= 9]
        self.assertEqual(otra[0][1], "# cambió el árbol de /frames", say)
        self.assertLess(otra[0][0], 9.2)
        self.assertRegex(otra[1][1], self.RESUMEN)
        self.assertEqual(round(otra[1][0] - otra[0][0], 1), 0.5, say)

    def test_echo_quieto_y_luego_parado(self):
        """Estuvo quieto 9 s y se vio; después el proceso se para justo cuando vuelve a cambiar, y al seguir ya son muchos
        cambios: sigue siendo el primero tras un rato quieto."""
        fijo = self.cambios(0, 1)[-1][1]
        latidos = [(1.0 + i, fijo) for i in range(9)]
        _, say = self.eco_de_mentira([*self.cambios(0, 1), *latidos, *self.cambios(10, 12)], 12.0, (9.95, 1.0))
        otra = [(t, x) for t, x in say if t >= 9.9]
        self.assertEqual(otra[0][1], "# cambió el árbol de /frames", say)
        self.assertRegex(otra[1][1], self.RESUMEN)
        self.assertEqual(round(otra[1][0] - otra[0][0], 1), 0.5, say)

    def test_ctrl_c_mientras_revisa(self):
        """Un árbol enorme se está revisando y llega Ctrl+C: sale con 0, como siempre, y no como si hubiera un error."""
        suelta = threading.Event()
        self.addCleanup(suelta.set)
        with mock.patch("agmen.cli._wait_for_ctrl_c", lambda stop: time.sleep(0.2)), \
                mock.patch.object(frames_cmd.FrameEcho, "run", lambda *a: suelta.wait(10) and 1):
            self.assertEqual(self.correr("echo", "a", "b")[0], 0)

    def test_echo_fijo(self):
        self.publicar()
        code, out, _ = self.correr("echo", "camara_optical", "camara")
        self.assertEqual(code, 0)
        self.assertRegex(out, r"^xyz \( +0\.0000, +0\.0000, +0\.0000\) m · giro \( -90\.00, +0\.00, +-90\.00\)° · todo el")

    def test_count_sin_datos(self):
        """Con --count es un comando que termina: si no sale ninguna pose, lo dice y sale con 1."""
        self.assertEqual(frames_cmd.COUNT_WAIT_S, 10.0)
        self.publicar()
        with mock.patch.object(frames_cmd, "COUNT_WAIT_S", 2.0):
            code, out, err = self.correr("echo", "camara", "odom", "--count", "3")
            self.assertEqual((code, out), (1, ""))
            self.assertIn("NO_DATA: nadie publica /odom, de donde sale base_link\n", err)
            self.assertTrue(err.endswith("\nNO_DATA: en 2 s no salió ninguna pose (llevo 0 de 3): de /odom no ha llegado nada "
                                         "que sirva, y de ahí sale base_link. Sin --count, espero hasta Ctrl+C\n"), err)
            # Sin --count sigue esperando
            _, say = self.eco("camara", "odom", hasta="no salió ninguna", segundos=3.0, falla=False)
            self.assertFalse(any("no salió ninguna" in x for x in say), say)
            # Y si salen, llega hasta el final aunque en total tarde más que eso
            self.emitir("/odom", msgs.Odometry, msgs.Odometry())
            code, out, err = self.correr("echo", "camara", "odom", "--count", "7", "--max-hz", "2")
        self.assertEqual((code, len(out.splitlines())), (0, 7), err)

    def test_echo_en_vivo(self):
        """pie → odom: un topic, una articulación que gira y una que se desliza, contra la cuenta a mano."""
        self.publicar()
        odo = msgs.Odometry()
        odo.pose.position, odo.pose.orientation = msgs.Vector3(1.0, 2.0, 0.0), msgs.Quaternion(0.0, 0.0, 1.0, 0.0)
        J = msgs.JointState[2]
        self.emitir("/odom", msgs.Odometry, odo)
        self.emitir("/patas/estado", J, J(position=[0.5, 0.1], velocity=[0.0, 0.0], effort=[0.0, 0.0]))
        code, out, err = self.correr("echo", "pie", "odom", "--count", "3", "--max-hz", "0")
        self.assertEqual(code, 0, err)
        self.assertEqual(len(out.splitlines()), 3)
        self.assertIn("pie → muslo → base_link → odom · escucho /patas/estado, /odom", err)
        tree = fm.Tree(arbol())
        por = tree.frames
        t = fm.compose(fm.Rigid((1.0, 2.0, 0.0), (0.0, 0.0, 1.0, 0.0)),
                       fm.compose(fm.parent_from_frame(por["muslo"], 0.5),
                                  fm.Rigid((0.0, 0.0, float(J(position=[0.5, 0.1]).position[1]) - 0.2))))
        self.assertIn("xyz ({:9.4f}, {:9.4f}, {:9.4f}) m".format(*t.translation), out)
        self.assertRegex(out, r"edad 0\.\d+ s \(/")

    def test_echo_un_solo_instante(self):
        """La misma regla que lookup(at=LATEST): /odom avanza 1 m por segundo y las patas llegan 0.5 s tarde; todo el camino se
        contesta en el último instante de las patas, no lo último de cada uno."""
        self.publicar()
        eco, J, t = self.abrir(frames_cmd.FrameEcho("muslo", "odom", 0, (salio := []).append, print)), msgs.JointState[2], 0
        eco.feed.tree = arbol()
        eco._use_tree()
        eco._title = lambda: None
        for k in range(21):
            t = clock.now_ns() if not k else t + 100_000_000
            odo = msgs.Odometry()
            odo.pose.position.x = k / 10
            self.assertTrue(eco._take("/odom", wire.encode(odo, k, t, topic="/odom", source_id=1)))
            if k <= 15:
                eco._take("/patas/estado", wire.encode(J(position=[0.0, 0.0], velocity=[0.0] * 2, effort=[0.0] * 2), k, t,
                                                       topic="/patas/estado", source_id=2))
        self.assertTrue(eco.show())
        muslo = fm.Tree(arbol()).frames["muslo"].translation.x
        self.assertIn(f"xyz ({1.5 + muslo:9.4f},", salio[0])
        self.assertIn("(/patas/estado)", salio[0])

    def test_echo_count_dice_por_que_no_salio(self):
        """Llega de todos los topics, pero ningún instante lo pueden contestar todos: --count se rinde y dice eso."""
        self.publicar()
        eco, J = self.abrir(frames_cmd.FrameEcho("muslo", "odom", 0, print, (dicho := []).append)), msgs.JointState[2]
        eco.feed.tree = arbol()
        eco._use_tree()
        t = clock.now_ns()
        eco._take("/odom", wire.encode(msgs.Odometry(), 0, t, topic="/odom", source_id=1))
        eco._take("/patas/estado", wire.encode(J(position=[0.0, 0.0], velocity=[0.0] * 2, effort=[0.0] * 2), 0, t - 5 * 10**9,
                                               topic="/patas/estado", source_id=2))
        self.assertEqual(sorted(eco.last), ["/odom", "/patas/estado"])
        self.assertFalse(eco.show())
        self.assertIn(dicho[-1].rstrip("."), eco._gave_up([], 1))
        self.assertNotIn("no deja de cambiar", eco._gave_up([], 1))

    def test_echo_solo_nombra_los_marcos_del_camino(self):
        """/patas/estado mueve también el pie, que no está entre el muslo y odom."""
        self.publicar()
        eco = self.abrir(frames_cmd.FrameEcho("muslo", "odom", 0, print, (dicho := []).append))
        eco.feed.tree = arbol()
        eco._use_tree()
        self.assertEqual(eco.buffer.feed("/patas/estado").moves, "muslo, pie")
        eco.since = dict.fromkeys(eco.since, float("-inf"))
        eco._missing()
        self.assertIn("NO_DATA: nadie publica /patas/estado, de donde sale muslo", dicho)
        self.assertIn("y de ahí sale muslo. Sin --count", eco._gave_up(["/patas/estado"], 1))

    def test_echo_dos_fuentes(self):
        self.publicar()
        self.emitir("/odom", msgs.Odometry, msgs.Odometry(), cada=0.01)
        time.sleep(0.2)
        lejos = msgs.Odometry()
        lejos.pose.position.x = 100.0
        self.emitir("/odom", msgs.Odometry, lejos, cada=0.01)
        out, say = self.eco("base_link", "odom", hasta="dos nodos publican /odom")
        self.assertEqual(len({x.split("·")[0] for x in out}), 1, out)
        self.assertEqual([x for x in say if "dos nodos" in x and "frames.topics" in x], [])

    def test_echo_solo_escucha_el_camino(self):
        self.publicar()
        self.emitir("/odom", msgs.Odometry, msgs.Odometry())
        self.correr("echo", "imu", "odom", "--count", "1")
        self.assertTrue(any("escucha /odom" in x for x in self.logs))
        self.assertFalse(any("escucha /patas/estado" in x for x in self.logs))

    def test_echo_motivos(self):
        t = arbol()
        t.frames.append(msgs.Frame(name="mesa"))
        self.publicar(t)
        self.assertEqual(self.correr("echo", "camra", "odom")[::2],
                         (1, "UNKNOWN_FRAME: 'camra' no está en /frames. ¿Quisiste decir 'camara'?\n"))
        code, _, err = self.correr("echo", "imu", "mesa")
        self.assertEqual(code, 1)
        self.assertIn("NO_PATH: 'imu' y 'mesa' no están en el mismo árbol", err)

    def eco(self, *args, hasta: str, segundos: float = 6.0, falla: bool = True):
        """Un FrameEcho en un hilo hasta que diga `hasta` (con falla=False, `segundos`). Devuelve (lo que mostró, lo que
        avisó)."""
        out, say, stop = [], [], threading.Event()
        eco = frames_cmd.FrameEcho(*args, 0, out.append, say.append)
        hilo = threading.Thread(target=eco.run, args=(stop,), daemon=True)
        hilo.start()
        try:
            dijo = esperar(lambda: any(hasta in x for x in out + say), segundos)
            self.assertTrue(dijo or not falla, (out, say))
            time.sleep(0.3)
        finally:
            stop.set()
            hilo.join(5)
            eco.close()
        self.assertFalse(hilo.is_alive())
        return out, say

    def test_no_data(self):
        self.publicar()
        out, say = self.eco("camara", "odom", hasta="NO_DATA")
        self.assertIn("NO_DATA: nadie publica /odom, de donde sale base_link", say)
        self.assertEqual(out, [])

    def test_otro_tipo(self):
        self.publicar()
        self.emitir("/odom", Otro, Otro())
        out, say = self.eco("camara", "odom", hasta="NO_DATA")
        self.assertIn("NO_DATA: /odom, de donde sale base_link, trae Otro y ahí va Odometry, Pose o Transform", say)
        self.assertEqual(out, [])

    def test_lo_que_llega_mal_no_entra(self):
        self.publicar()
        mala = msgs.Pose(position=msgs.Vector3(math.nan, 0.0, 0.0))
        self.emitir("/odom", msgs.Pose, mala, msgs.Pose(position=msgs.Vector3(4.0, 0.0, 0.0)))
        out, say = self.eco("base_link", "odom", hasta="xyz (")
        self.assertTrue(all("4.0000" in x for x in out), out)
        self.assertEqual(sum("trae NaN o infinito" in x for x in say), 1)

    def test_otro_reloj(self):
        """/frames y este nodo van con el reloj real; /odom, con el de la simulación."""
        self.publicar()
        with mock.patch.dict(os.environ, {"AGMEN_CLOCK": "real"}):
            pkt = pubsub.RawPublisher("/odom")
            self.addCleanup(pkt.close)
            T = msgs.Odometry
            pkt.set_schema(T.SCHEMA_TEXT, "Odometry", T.SCHEMA_ID)
            stop = threading.Event()

            def run():
                i = 0
                while not stop.wait(0.05):
                    data = bytearray(wire.encode(T(), i, 1_000_000_000, topic="/odom"))
                    data[play._OFF_CLOCK] = wire.CLOCK_SIM
                    pkt.send(bytes(data))
                    i += 1
            hilo = threading.Thread(target=run, daemon=True)
            hilo.start()
            try:
                out, say = self.eco("base_link", "odom", hasta="OTHER_CLOCK")
            finally:
                stop.set()
                hilo.join(5)
        self.assertIn("OTHER_CLOCK: /odom llega con reloj de simulación y este nodo usa el real", say)
        self.assertEqual(out, [])

    def test_cambia_el_arbol(self):
        """Se cierra quien publicaba y otro publica un árbol distinto: echo sigue con el nuevo."""
        uno = self.publicar()
        self.emitir("/odom", msgs.Pose, msgs.Pose())
        out, say, stop = [], [], threading.Event()
        eco = frames_cmd.FrameEcho("camara", "odom", 0, out.append, say.append)
        hilo = threading.Thread(target=eco.run, args=(stop,), daemon=True)
        hilo.start()
        try:
            self.assertTrue(esperar(lambda: any("0.0800" in x for x in out)), say)
            uno.close()
            nuevo = arbol()
            nuevo.frames[3].translation.z = 0.5
            self.publicar(nuevo)
            self.assertTrue(esperar(lambda: any("0.5000" in x for x in out), 8), say)
        finally:
            stop.set()
            hilo.join(5)
            eco.close()
        self.assertTrue(any("cambió el árbol" in x for x in say))

    def test_otro_marco_en_el_mismo_topic(self):
        """El árbol nuevo mueve otro marco con el mismo topic: lo que llegó con el de antes ya no vale."""
        T = msgs.FrameTree
        uno = self.publicar(T(frames=[F(name="r"), por_topic("a", "/p"), F(name="c", parent="a", translation=V(1, 0, 0))]))
        self.emitir("/p", msgs.Pose, msgs.Pose(position=V(0.0, 5.0, 0.0)))
        out, say, stop, vuelve = [], [], threading.Event(), []
        eco = frames_cmd.FrameEcho("c", "r", 0, out.append, say.append)
        hilo = threading.Thread(target=lambda: vuelve.append(eco.run(stop)), daemon=True)
        hilo.start()
        try:
            self.assertTrue(esperar(lambda: any("(   1.0000,    5.0000" in x for x in out)), say)
            uno.close()
            self.publicar(T(frames=[F(name="r"), por_topic("b", "/p"), F(name="c", parent="b", translation=V(2, 0, 0))]))
            self.assertTrue(esperar(lambda: any("(   2.0000,    5.0000" in x for x in out), 8), say)
        finally:
            stop.set()
            hilo.join(5)
            eco.close()
        self.assertEqual(vuelve, [0])

    def test_al_cambiar_el_arbol_se_suelta_lo_de_antes(self):
        """Lo último de cada topic y los topics que ya no hacen falta."""
        T, eco = msgs.FrameTree, self.abrir(frames_cmd.FrameEcho("c", "r", 0, print, print))
        eco.feed.tree = T(frames=[F(name="r"), por_topic("a", "/p"), por_topic("c", "/q", "a")])
        eco._use_tree()
        viejo = eco.rx["/q"]
        self.assertTrue(eco._take("/p", wire.encode(msgs.Pose(), 0, 1, topic="/p")))
        self.assertEqual(list(eco.last), ["/p"])
        eco.feed.tree = T(frames=[F(name="r"), por_topic("b", "/p"), F(name="c", parent="b")])
        eco._use_tree()
        self.assertEqual((eco.last, list(eco.rx)), ({}, ["/p"]))
        with self.assertRaises(RuntimeError):
            viejo.receive_raw(0)

    def test_un_arbol_hostil_no_atora_a_list(self):
        """Un marco sin nombre era un bucle sin fin. Lo malo se dice y lo demás se dibuja."""
        self.publicar(msgs.FrameTree(robot="\x1b[2J", frames=[
            F(name=""), F(name="r"), F(name="a", parent="zz"), F(name="b", parent="b"), F(name="bien", parent="r")]))
        code, out, err = self.correr("list")
        self.assertEqual((code, len(out.splitlines())), (0, 5))
        self.assertIn("└─ bien", out)
        self.assertEqual(err.count("⚠ /frames: no uso"), 3, err)
        self.assertNotIn("\x1b", out + err)

    def test_echo_solo_escucha_topics(self):
        """Lo que llega por la red nunca es una dirección donde escuchar."""
        abiertos, real = [], pubsub.RawSubscriber
        self.enterContext(mock.patch.object(pubsub, "RawSubscriber", lambda t: (abiertos.append(t), real(t))[1]))
        for topic in ("0.0.0.0:7999", "*", "", "odom", "/a b", "/frames"):
            with self.subTest(topic=topic):
                p = self.publicar(msgs.FrameTree(frames=[F(name="r"), por_topic("a", topic)]))
                code, out, err = self.correr("echo", "a", "r")
                p.close()
                self.assertEqual((code, out), (1, ""))
                self.assertIn("⚠ /frames: no uso el marco 'a': ", err)
                self.assertIn("UNKNOWN_FRAME: 'a' no está en /frames", err)
                self.assertTrue(esperar(lambda: not frames_pub.publishers()))
        self.assertEqual(set(abiertos), {"/frames"})

    def test_echo_con_lo_que_antes_tronaba(self):
        g = grupo()
        for marco, grupos in ((F(name="a", parent="r", translation=V(math.nan, 0, 0)), []),
                              (F(name="a", parent="r", rotation=Q(0, 0, 0, 0)), []),
                              (por_joint("a", "j", axis=V()), [g]), (por_topic("a", "/s"), [g])):
            p = self.publicar(msgs.FrameTree(frames=[F(name="r"), marco], joints=grupos))
            code, out, err = self.correr("echo", "a", "r")
            p.close()
            self.assertEqual((code, out, "Traceback" in err), (1, "", False), err)
            self.assertIn("⚠ /frames: no uso el marco 'a'", err)
            self.assertTrue(esperar(lambda: not frames_pub.publishers()))

    def test_un_arbol_que_no_se_puede_leer(self):
        """Se dice eso, y no que no llegó nada; con uno bueno antes, sigue valiendo."""
        self.publicar(msgs.FrameTree(frames=[F(name="a", kind=9)]))
        with mock.patch.object(frames_cmd, "TREE_WAIT_S", 2.0):
            for args in (["list"], ["echo", "a", "b"]):
                code, out, err = self.correr(*args)
                self.assertEqual((code, out, len(err.splitlines())), (1, "", 2), err)
                self.assertIn("⚠ no uso un /frames que llegó: no se puede leer: 'kind' llegó con 9", err)
                self.assertIn("NO_TREE: lo que llega por /frames no sirve", err)

    def test_sigue_valiendo_el_anterior(self):
        p, dicho = self.publicar(), []
        feed = self.abrir(frames_cmd.TreeFeed(dicho.append))
        self.assertIsNone(feed.wait())
        p.tree = msgs.FrameTree(frames=[F(name="a", kind=9)])                      # el mismo publicador
        self.assertTrue(esperar(lambda: feed.poll() or dicho))
        self.assertEqual((feed.tree.version, len(dicho)), (arbol().version, 1))
        p.tree = arbol(TABLAS[:-1])
        self.assertTrue(esperar(feed.poll))
        self.assertEqual((len(feed.tree.frames), len(dicho)), (6, 1))

    def test_echo_no_gira_si_falta_un_topic(self):
        """Llega /odom y /patas/estado no: antes, un núcleo al 100 %."""
        self.publicar()
        self.emitir("/odom", msgs.Pose, msgs.Pose())
        eco, stop, vueltas = frames_cmd.FrameEcho("pie", "odom", 5, print, lambda _: None), threading.Event(), [0]

        def poll(real=eco.feed.poll):
            vueltas[0] += 1
            return real()
        hilo = threading.Thread(target=eco.run, args=(stop,), daemon=True)
        hilo.start()
        try:
            self.assertTrue(esperar(lambda: "/odom" in eco.last))
            eco.feed.poll = poll
            time.sleep(1.5)
        finally:
            stop.set()
            hilo.join(5)
            eco.close()
        self.assertTrue(5 <= vueltas[0] <= 30, vueltas)

    def test_mas_topics_que_sockets(self):
        self.publicar()
        with mock.patch.object(pubsub, "RawSubscriber", lambda t, real=pubsub.RawSubscriber: real(t) if t == "/frames" else
                               (_ for _ in ()).throw(OSError(24, "Too many open files"))):
            code, _, err = self.correr("echo", "camara", "odom")
        self.assertEqual(code, 1)
        self.assertIn("NO_DATA: no puedo escuchar /odom (topics del camino: 1)", err)

    # --- como otro proceso

    def proceso(self, *args, **kw):
        """agmen frame … en otro proceso. Su salida se lee como texto: en Windows los renglones terminan en \\r\\n."""
        env = {k: v for k, v in os.environ.items() if k != "PYTHONWARNINGS"}
        env.update(PYTHONPATH=str(HERE), PYTHONUTF8="1")
        p = subprocess.Popen([sys.executable, "-m", "agmen", "frame", *args], env=env, text=True,
                             encoding="utf-8", **kw)
        self.addCleanup(p.wait)
        self.addCleanup(p.kill)
        return p

    def test_nadie_lee_la_salida(self):
        """agmen frame … | head -1: sale con 0 y sin quejarse."""
        self.publicar()
        self.emitir("/odom", msgs.Pose, msgs.Pose())
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(MINIMO + "".join(TABLAS), encoding="utf-8")
            for args, juntos in ((("list",), False), (("list", path), False), (("echo", "camara", "odom"), False),
                                 (("echo", "camara", "odom"), True), (("echo", "imu", "camara"), False)):
                with self.subTest(args=args, juntos=juntos):
                    lee, escribe = os.pipe()
                    os.close(lee)
                    p = self.proceso(*args, stdout=escribe, stderr=escribe if juntos else subprocess.PIPE)
                    os.close(escribe)
                    err = p.communicate(timeout=20)[1] or ""
                    self.assertEqual(p.returncode, 0, err)
                    for feo in ("Traceback", "BrokenPipe", "Exception"):
                        self.assertNotIn(feo, err)

    def test_nadie_lee_ya(self):
        """head se va después de la primera línea."""
        self.publicar()
        self.emitir("/odom", msgs.Pose, msgs.Pose())
        p = self.proceso("echo", "camara", "odom", stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertIn("xyz (", p.stdout.readline())
        p.stdout.close()
        self.assertEqual(p.wait(20), 0)
        err = p.stderr.read()
        p.stderr.close()
        self.assertNotIn("Traceback", err)
        self.assertNotIn("Exception", err)

    def test_echo_usa_el_reloj_del_robot(self):
        """Con simulación o --play, echo toma el reloj de /frames, y desde la primera línea sabe la hora."""
        for modo in (clock.SIM, clock.REPLAY):
            with self.subTest(modo=modo):
                servidor = clock.ClockServer(mode=modo, t=1_000_000_000_000)
                servidor.start()
                p = self.publicar()
                pub, stop = agmen.Publisher(msgs.Pose, "/odom"), threading.Event()
                hilo = threading.Thread(target=lambda pub=pub, stop=stop: [pub.publish(msgs.Pose())
                                                                           for _ in iter(lambda: stop.wait(0.02), True)])
                hilo.start()
                try:
                    eco = self.proceso("echo", "camara", "odom", "--count", "1", stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE)
                    try:
                        out, err = eco.communicate(timeout=15)
                    except subprocess.TimeoutExpired:
                        eco.kill()
                        self.fail(f"echo no mostró nada: {eco.communicate()}")
                finally:
                    stop.set()
                    hilo.join()
                    pub.close()
                    p.close()
                    servidor.close()
                self.assertEqual(eco.returncode, 0, err)
                self.assertRegex(out, r"edad 0\.\d+ s \(/odom\)\n$")
                self.assertTrue(esperar(lambda: not frames_pub.publishers()))

    def test_publish_no_se_encima(self):
        self.publicar()
        self.assertTrue(esperar(lambda: len(frames_pub.publishers()) == 1))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.toml")
            Path(path).write_text(MINIMO + "".join(TABLAS), encoding="utf-8")
            code, _, err = self.correr("publish", path)
        self.assertEqual(code, 1)
        self.assertIn("ya publica /frames: solo uno a la vez", err)


if __name__ == "__main__":
    unittest.main()
