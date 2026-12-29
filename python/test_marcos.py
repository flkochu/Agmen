"""Los marcos en robot.toml: [[frame]] y [[topic]] frame (RFC 0013 §3.6; agmen.frames_config). Sin procesos ni red.

- El ejemplo completo de §3.6 y el árbol de §3.11 cargan; los cinco errores de §3.6 salen con su texto y su línea.
- Cada clave y cada combinación, con su error. Las rotaciones, contra matrices hechas con NumPy.
- El árbol: padres, dueños, ciclos, articulaciones, topics y perfiles; árboles al azar y de miles de marcos.
- La línea de cada tabla, con comentarios, textos y listas que parecen tablas.
- Un robot.toml sin marcos da lo mismo que antes, y ni siquiera carga agmen.frames_config.

    python -m unittest discover -s python
"""

from __future__ import annotations

import dataclasses
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from agmen import frames_config as fc  # noqa: E402
from agmen.run import ConfigError, JointsConfig, TopicConfig, joints_lines, load_config, prepare_hub  # noqa: E402

try:
    import numpy as np
except ImportError:          # el CI lo instala; sin NumPy, esas pruebas se saltan y lo dicen
    np = None

MINIMO = '[robot]\nname = "r"\n\n[[node]]\nname = "motor"\ncmd = "./build/bin/motor --rate 10"\n'
BASE = MINIMO + '\n[[frame]]\nname = "base_link"\n'      # la raíz más simple; su [[frame]] está en la línea 8

PATAS = '''
[[joints]]
name = "patas"
state = "/patas/estado"
command = "/patas/cmd"
names = ["FR_hip", "FR_thigh", "FR_calf"]
'''

# §3.6, tal cual (más FR_hip, del que cuelga FR_thigh y que el RFC no escribe).
EJEMPLO = MINIMO + PATAS + '''
[[frame]]
name = "map"                   # LA RAÍZ: no cuelga de nadie, así que no lleva parent (§5.2)

[[frame]]
name = "base_link"             # el centro del robot
parent = "odom"
topic = "/odom"                # SE MUEVE: su pose llega por /odom (Odometry, Pose o Transform)

[[frame]]
name = "odom"
parent = "map"
topic = "/localizacion"        # lo publica quien se localiza, despacio (1 vez por segundo)
hold_ms = 1500                 # su última muestra sigue valiendo 1.5 s (§3.8)

[[frame]]
name = "imu"                   # FIJO: atornillado al robot
parent = "base_link"
xyz = [0.05, 0.0, 0.03]        # metros
rpy_deg = [0, 0, 180]          # grados (§3.2); o quat = [x, y, z, w]

[[frame]]
name = "camara"
parent = "base_link"
xyz = [0.08, 0.0, 0.06]

[[frame]]
name = "camara_optical"        # el marco en que se mide la imagen
parent = "camara"
optical = true                 # en vez de rpy_deg: z al frente, x a la derecha, y abajo

[[frame]]
name = "FR_hip"
parent = "base_link"
xyz = [0.19, -0.05, 0.0]
joint = "FR_hip"
axis = [1, 0, 0]

[[frame]]                      # MOVIDO POR UNA ARTICULACIÓN (D10): nadie publica su transformación
name = "FR_thigh"
parent = "FR_hip"
xyz = [0.0, -0.08, 0.0]        # dónde está la articulación, vista desde el padre (y rpy_deg, si está girada)
joint = "FR_thigh"             # una de [[joints]]
axis = [0, 1, 0]               # gira sobre y
joint_type = "revolute"        # gira (por defecto); "prismatic" si se desliza

[[topic]]
name = "/imu"
type = "Imu"
frame = "imu"                  # los datos de /imu están medidos en el marco "imu"
'''


def marco(name="imu", parent="base_link", **campos) -> str:
    """Una tabla [[frame]]. Los valores se escriben con JSON, que para textos, números y listas es TOML."""
    if parent is not None:
        campos = {"parent": parent, **campos}
    return f"\n[[frame]]\nname = {json.dumps(name, ensure_ascii=False)}\n" + "".join(
        f"{k} = {json.dumps(v, ensure_ascii=False)}\n" for k, v in campos.items())


def linea_de(text: str, trozo: str) -> int:
    """La línea (desde 1) donde está `trozo`, que sale una sola vez."""
    assert text.count(trozo) == 1, (text.count(trozo), trozo)
    return text[:text.index(trozo)].count("\n") + 1


def tabla_de(text: str, trozo: str) -> int:
    """La línea del último [[...]] antes de `trozo`."""
    antes = text[:text.index(trozo)].split("\n")
    return max(i for i, x in enumerate(antes, start=1) if x.startswith("[["))


class Caso(unittest.TestCase):
    def load(self, text: str, profile=None):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "robot.toml"
            path.write_text(text, encoding="utf-8")
            return load_config(path, profile)

    def marcos(self, text: str, profile=None) -> dict:
        return {f.name: f for f in self.load(text, profile).frames}

    def error(self, text: str, *trozos: str, linea: int | None = None, profile=None) -> str:
        with self.assertRaises(ConfigError) as ctx:
            self.load(text, profile)
        msg = str(ctx.exception)
        for t in trozos:
            self.assertIn(t, msg)
        self.assertTrue(msg.startswith("robot.toml:"), msg)
        if linea is not None:
            self.assertTrue(msg.startswith(f"robot.toml:{linea}: " if linea else "robot.toml: "), msg)
        return msg


class TestEjemplos(Caso):
    def test_el_del_rfc(self):
        cfg = self.load(EJEMPLO)
        m = {f.name: f for f in cfg.frames}
        self.assertEqual(list(m), ["map", "base_link", "odom", "imu", "camara", "camara_optical", "FR_hip", "FR_thigh"])
        self.assertEqual(m["map"], fc.FrameConfig("map"))
        self.assertEqual(m["base_link"], fc.FrameConfig("base_link", "odom", "topic", topic="/odom"))
        self.assertEqual(m["odom"], fc.FrameConfig("odom", "map", "topic", topic="/localizacion", hold_ms=1500))
        self.assertEqual((m["imu"].kind, m["imu"].translation), ("fixed", (0.05, 0.0, 0.03)))
        for got, want in zip(m["imu"].rotation, (0, 0, 1, 0)):
            self.assertAlmostEqual(got, want, places=15)
        self.assertEqual((m["camara"].kind, m["camara"].rotation), ("fixed", (0.0, 0.0, 0.0, 1.0)))
        self.assertEqual(m["camara_optical"].rotation, (-0.5, 0.5, -0.5, 0.5))
        self.assertEqual(m["FR_thigh"], fc.FrameConfig("FR_thigh", "FR_hip", "joint", (0.0, -0.08, 0.0),
                                                       joint="FR_thigh", joint_type="revolute", axis=(0.0, 1.0, 0.0)))
        self.assertEqual([(t.name, t.frame) for t in cfg.topics], [("/imu", "imu")])
        self.assertEqual(m["FR_thigh"].line, linea_de(EJEMPLO, "[[frame]]                      # MOVIDO"))
        self.assertEqual(cfg.warnings, [])

    def test_los_topics_de_los_marcos_cuentan(self):
        cfg = self.load(EJEMPLO)
        self.assertLessEqual({"/odom", "/localizacion", "/imu", "/patas/estado"}, cfg.topics_used())
        hub = next(n for n in prepare_hub(cfg, ping=lambda _: None)[0].nodes if n.name == "hub")
        esperados = [hub.cmd[i + 1] for i, a in enumerate(hub.cmd) if a == "--expect"]
        self.assertEqual(esperados, ["/imu=Imu", "/patas/estado=JointState", "/patas/cmd=JointCommand", "/odom",
                                     "/localizacion"])

    def test_el_hub_guarda_el_tipo_del_topic_declarado(self):
        cfg = self.load(BASE + marco("b", topic="/odom") + '[[topic]]\nname = "/odom"\ntype = "Odometry"\n')
        hub = next(n for n in prepare_hub(cfg, ping=lambda _: None)[0].nodes if n.name == "hub")
        self.assertEqual([hub.cmd[i + 1] for i, a in enumerate(hub.cmd) if a == "--expect"], ["/odom=Odometry"])

    def test_sin_topic_declarado_el_hub_no_revisa_nombres(self):
        """Igual que con [[joints]]: sin ningún [[topic]], el hub no avisa de los topics que nadie declaró."""
        cfg = self.load(BASE + marco("b", topic="/odom"))
        hub = next(n for n in prepare_hub(cfg, ping=lambda _: None)[0].nodes if n.name == "hub")
        self.assertNotIn("--expect", hub.cmd)

    def test_el_robot_de_dos_ruedas(self):
        """§3.11: odom → base_link → imu, camara → camara_optical; aquí la raíz es odom."""
        cfg = self.load(MINIMO + marco("odom", None) + marco("base_link", "odom", topic="/odom")
                        + marco("imu", "base_link", xyz=[0, 0, 0.05]) + marco("camara", "base_link", xyz=[0.1, 0, 0])
                        + marco("camara_optical", "camara", optical=True)
                        + '[[topic]]\nname = "/imu"\nframe = "imu"\n[[topic]]\nname = "/camara"\nframe = "camara_optical"\n')
        self.assertEqual({f.name: f.parent for f in cfg.frames},
                         {"odom": "", "base_link": "odom", "imu": "base_link", "camara": "base_link",
                          "camara_optical": "camara"})

    def test_la_cabecera(self):
        self.assertEqual(joints_lines(self.load(EJEMPLO))[-1],
                         "marcos: 8 (raíz map) · 2 por topic (/odom, /localizacion) · 2 por articulación · 3 fijos")
        self.assertEqual(len(joints_lines(self.load(EJEMPLO))), 2)       # la de [[joints]] y la de los marcos
        self.assertEqual(joints_lines(self.load(BASE)), ["marcos: 1 (raíz base_link)"])
        self.assertEqual(joints_lines(self.load(BASE + marco("mesa", None) + marco("imu"))),
                         ["marcos: 3 (raíces base_link, mesa) · 1 fijo"])
        self.assertEqual(joints_lines(self.load(MINIMO + "".join(marco(f"m{i}", None) for i in range(9)))),
                         ["marcos: 9 (raíces m0, m1, m2, m3 y 5 más)"])


class TestLosCincoErrores(Caso):
    """Los de §3.6, con ese texto y la línea de su tabla."""

    def test_padre_que_no_existe(self):
        texto = EJEMPLO.replace('name = "imu"                   # FIJO: atornillado al robot\nparent = "base_link"',
                                'name = "imu"\nparent = "base_lnk"')
        n = tabla_de(texto, "base_lnk")
        msg = self.error(texto, linea=n)
        self.assertEqual(msg, f"robot.toml:{n}: el marco 'imu' cuelga de 'base_lnk', que no existe. "
                              f"¿Quisiste decir 'base_link'?")

    def test_ciclo(self):
        texto = MINIMO + marco("base_link", "camara") + marco("camara", "base_link")
        self.error(texto, "robot.toml:12: 'camara' y 'base_link' forman un ciclo: base_link → camara → base_link")

    def test_dos_padres(self):
        texto = MINIMO + marco("odom", None) + marco("base_link", "odom", topic="/odom") + marco("laser", "base_link") \
            + marco("laser", "odom", xyz=[1, 0, 0])
        self.error(texto, "el marco 'laser' está declarado dos veces (con padres 'base_link' y 'odom'): un marco, un "
                          "padre. El otro está en la línea 16", linea=20)

    def test_marco_de_un_topic(self):
        texto = EJEMPLO.replace('frame = "imu" ', 'frame = "imuu"')
        n = linea_de(texto, "[[topic]]")
        self.assertEqual(self.error(texto), f"robot.toml:{n}: el topic '/imu' dice frame = \"imuu\", que no está en "
                                            f"[[frame]]. ¿Quisiste decir 'imu'?")

    def test_articulacion(self):
        texto = EJEMPLO.replace('joint = "FR_thigh" ', 'joint = "FR_thihg" ')
        n = tabla_de(texto, "FR_thihg")
        self.assertEqual(self.error(texto), f"robot.toml:{n}: el marco 'FR_thigh' dice joint = \"FR_thihg\", que no está "
                                            f"en ningún [[joints]]. ¿Quisiste decir 'FR_thigh'?")


class TestClaves(Caso):
    def test_clave_desconocida(self):
        self.error(BASE + marco(xzy=[0, 0, 0]), "clave desconocida 'xzy' en [[frame]] 'imu'. ¿Quisiste decir 'xyz'?",
                   linea=11)
        self.error(BASE + marco(masa=3), "clave desconocida 'masa'", "Claves válidas: axis, hold_ms", linea=11)

    def test_rpy_no_existe(self):
        self.error(BASE + marco(rpy=[0, 0, 1.57]), "no existe 'rpy'", "rpy_deg", "grados", linea=11)

    def test_nombres(self):
        self.error(MINIMO + '\n[[frame]]\nparent = "x"\n', "[[frame]] #1: falta 'name'", linea=8)
        for malo, porque in (("", "está vacío"), ("   ", "está vacío"), ("a/b", "reservado"), ("/", "reservado"),
                             ("a\tb", "no se ve"), ("a\nb", "no se ve"), ("a\u200bb", "no se ve"), ("a\u00a0b", "no se ve"),
                             (" imu", "espacio"), ("imu ", "espacio"), (3, "un texto"), (["a"], "un texto")):
            with self.subTest(malo):
                self.error(BASE + marco(malo), porque, linea=11)
        for bueno in ("imu", "FR_hip", "brazo.codo-1", "cámara", "mi marco", "カメラ"):
            with self.subTest(bueno):
                self.assertIn(bueno, self.marcos(BASE + marco(bueno)))

    def test_nombre_demasiado_largo(self):
        largo = "a" * fc.NAME_MAX
        self.assertIn(largo, self.marcos(BASE + marco(largo)))
        texto = self.error(BASE + marco(largo + "a"), "mide 201 caracteres y el máximo es 200. Acórtalo", linea=11)
        self.assertLess(len(texto), 300)

    def test_parent_mal_escrito(self):
        for malo in ("", "  ", 3, ["base_link"], True):
            with self.subTest(malo):
                self.error(BASE + marco(parent=malo), "parent es el nombre del marco", "quita parent", linea=11)

    def test_frame_no_es_una_lista_de_tablas(self):
        self.error('frame = "imu"\n' + MINIMO, "se declara como [[frame]]")
        self.error('frame = [1]\n' + MINIMO, "se declara como [[frame]]")
        self.error(MINIMO + '[frame]\nname = "imu"\n', "se declara como [[frame]]")

    def test_un_marco_solo_con_parent_esta_en_el_mismo_lugar(self):
        self.assertEqual(self.marcos(BASE + marco())["imu"], fc.FrameConfig("imu", "base_link"))
        f = fc.FrameConfig("x")
        self.assertEqual((f.kind, f.translation, f.rotation), ("fixed", (0, 0, 0), (0, 0, 0, 1)))

    def test_vectores(self):
        for clave, n in (("xyz", 3), ("rpy_deg", 3), ("quat", 4), ("axis", 3)):
            extra = {"joint": "FR_hip"} if clave == "axis" else {}
            for malo in (1.0, "0 0 0", [], [0] * (n - 1), [0] * (n + 1), {"x": 1}):
                with self.subTest(clave=clave, malo=malo):
                    self.error(BASE + PATAS + marco(**extra) + f"{clave} = "
                               + ("{ x = 1 }" if isinstance(malo, dict) else json.dumps(malo)) + "\n",
                               f"{clave} son {n} números", "llegó", linea=17)
            for malo, porque in (("true", "no es un número"), ('"1"', "no es un número"), ("nan", "nan no es un número f"),
                                 ("inf", "no es un número finito"), ("-inf", "no es un número finito"),
                                 ("1" + "0" * 400, "demasiado grande no es un número finito"), ("[1]", "no es un número")):
                with self.subTest(clave=clave, malo=malo[:9]):
                    self.error(BASE + PATAS + marco(**extra) + f"{clave} = [0, {malo}" + ", 0" * (n - 2) + "]\n",
                               f"{clave}[1] = ", porque, linea=17)

    def test_enteros_enormes_en_hexadecimal(self):
        """Python no escribe en decimal un entero de más de 4300 dígitos: el error tampoco se cae por eso."""
        enorme = 16 ** 5000
        for clave, valor, texto in (("xyz", enorme, "xyz son 3 números"), ("xyz", [enorme, 0, 0], "no es un número finito"),
                                    ("profile", enorme, "profile es un perfil"),
                                    ("profile", [enorme], "un entero demasiado grande no es un nombre de perfil válido"),
                                    ("zzz", enorme, "clave desconocida 'zzz'"), ("parent", enorme, "un entero demasiado")):
            with self.subTest(clave), self.assertRaises(ConfigError) as ctx:
                fc._parse_frame({"name": "imu", "parent": "base_link", clave: valor}, "[[frame]] #1")
            self.assertIn(texto, str(ctx.exception))
            self.assertLess(len(str(ctx.exception)), 400)
        with self.assertRaisesRegex(ConfigError, "un entero demasiado grande"):
            fc._parse_frame({"name": "imu", "parent": "b", "topic": "/odom", "hold_ms": enorme}, "[[frame]] #1")
        with self.assertRaisesRegex(ConfigError, "^robot.toml:"):
            self.load(BASE + marco() + "profile = [0x" + "f" * 4000 + "]\n")

    def test_menos_cero(self):
        f = self.marcos(BASE + marco(xyz=[-0.0, 0, 0], quat=[-0.0, 0, 0, 1]))["imu"]
        self.assertEqual([math.copysign(1, x) for x in (*f.translation, *f.rotation)], [1.0] * 7)

    def test_quat(self):
        s = math.sqrt(0.5)
        self.assertEqual(self.marcos(BASE + marco(quat=[0, 0, 0, 1]))["imu"].rotation, (0.0, 0.0, 0.0, 1.0))
        q = self.marcos(BASE + marco(quat=[0, 0, 0.7071, 0.7071]))["imu"].rotation   # cuatro decimales: se normaliza
        self.assertAlmostEqual(math.hypot(*q), 1.0, places=15)
        self.assertAlmostEqual(q[2], s, places=15)
        for largo in (1.0009, 0.9991):
            self.assertEqual(self.marcos(BASE + marco(quat=[largo, 0, 0, 0]))["imu"].rotation, (1.0, 0.0, 0.0, 0.0))
        for largo in (1.0011, 0.9989, 0, 2, 1e200):
            self.error(BASE + marco(quat=[0, 0, 0, largo]), "una rotación mide 1", "x, y, z, w", linea=11)

    def test_optical_solo_true(self):
        for malo in (False, 1, "si"):
            self.error(BASE + marco(optical=malo), "optical solo puede ser true", linea=11)

    def test_axis(self):
        f = self.marcos(BASE + PATAS + marco(joint="FR_hip", axis=[0, 3, -4]))["imu"]
        self.assertEqual((f.axis, f.joint_type), ((0.0, 0.6, -0.8), "revolute"))
        for e in ("1e300", "1e-300", "5e-324", "1.7e308"):              # ni se sale por arriba ni por abajo
            f = self.marcos(BASE + PATAS + marco(joint="FR_hip") + f"axis = [{e}, {e}, 0]\n")["imu"]
            self.assertAlmostEqual(f.axis[0], math.sqrt(0.5), places=15)
        self.error(BASE + PATAS + marco(joint="FR_hip", axis=[0, 0, 0]), "no apunta a ningún lado", linea=17)
        self.error(BASE + PATAS + marco(joint="FR_hip"), "falta 'axis'", "No hay uno por defecto", linea=17)

    def test_joint_type(self):
        f = self.marcos(BASE + PATAS + marco(joint="FR_hip", axis=[1, 0, 0], joint_type="prismatic"))["imu"]
        self.assertEqual(f.joint_type, "prismatic")
        self.error(BASE + PATAS + marco(joint="FR_hip", axis=[1, 0, 0], joint_type="prismatica"), "no es válido",
                   "¿Quisiste decir 'prismatic'?", linea=17)
        self.error(BASE + PATAS + marco(joint="FR_hip", axis=[1, 0, 0], joint_type=1), "no es válido", linea=17)

    def test_joint_mal_escrito(self):
        for malo in ("", 3, ["FR_hip"]):
            self.error(BASE + PATAS + marco(joint=malo, axis=[1, 0, 0]), "joint es el nombre de una artic", linea=17)

    def test_topic(self):
        for malo in ("odom", "", "/con espacio", "/a//b", "*"):
            self.error(BASE + marco(topic=malo), "[[frame]] 'imu' topic: ", "topic inválido", linea=11)
        self.error(BASE + marco(topic=5), "topic es de dónde llega su pose", linea=11)
        for suyo in ("/clock", "/mux/ruedas", "/frames", "/tf"):
            self.error(BASE + marco(topic=suyo), "es un topic de Agmen", linea=11)

    def test_hold_ms(self):
        for bueno, vale in ((0, 0), (1500, 1500), (1500.0, 1500), (2**32 - 1, 2**32 - 1)):
            f = self.marcos(BASE + marco(topic="/odom", hold_ms=bueno))["imu"]
            self.assertEqual((f.hold_ms, type(f.hold_ms)), (vale, int))
        self.assertEqual(self.marcos(BASE + marco(topic="/odom"))["imu"].hold_ms, 0)
        for malo in ("-1", "1.5", "true", '"1500"', "nan", "inf", str(2**32)):
            self.error(BASE + marco(topic="/odom") + f"hold_ms = {malo}\n", "hold_ms son los milisegundos", linea=11)

    def test_override_sin_modelo(self):
        self.error(BASE + marco(override=True), "override = true", "no usa ningún modelo", "Quita override", linea=11)
        self.assertFalse(self.marcos(BASE + marco(override=False))["imu"].override)
        self.error(BASE + marco(override=1), "override es true o false", linea=11)

    def test_frame_de_un_topic_mal_escrito(self):
        for malo in ('""', "3", "true", '" "'):
            self.error(BASE + f'\n[[topic]]\nname = "/imu"\nframe = {malo}\n', "frame es el nombre del marco", linea=11)


class TestCombinaciones(Caso):
    """Una sola clase por marco. Se prueban TODAS las combinaciones de claves, contra las que valen."""
    CLAVES = {"xyz": [1, 2, 3], "rpy_deg": [0, 0, 90], "quat": [0, 0, 0, 1], "optical": True, "topic": "/odom",
              "hold_ms": 100, "joint": "FR_hip", "axis": [0, 0, 1], "joint_type": "prismatic"}

    @staticmethod
    def vale(c: set) -> str | None:
        giros = c & {"rpy_deg", "quat", "optical"}
        if "topic" in c:
            return "topic" if c <= {"topic", "hold_ms"} else None
        if len(giros) > 1 or "hold_ms" in c:
            return None
        if "joint" in c:
            return "joint" if "optical" not in c else None      # sin axis: lo revisa check_frames
        return "fixed" if not c & {"axis", "joint_type"} else None

    def test_todas(self):
        claves, valen = list(self.CLAVES), 0
        raw = {"name": "imu", "parent": "base_link"}
        for bits in range(2 ** len(claves)):
            c = {k for i, k in enumerate(claves) if bits >> i & 1}
            with self.subTest(sorted(c)):
                tabla = {**raw, **{k: self.CLAVES[k] for k in c}}
                if (kind := self.vale(c)) is not None:
                    self.assertEqual(fc._parse_frame(tabla, "x").kind, kind)
                    valen += 1
                else:
                    self.assertRaises(ConfigError, fc._parse_frame, tabla, "x")
                # Una raíz no lleva ninguna.
                raiz = {k: v for k, v in tabla.items() if k != "parent"}
                if c:
                    with self.assertRaises(ConfigError) as ctx:
                        fc._parse_frame(raiz, "x")
                    self.assertIn("es una raíz, y una raíz no lleva", str(ctx.exception))
                else:
                    self.assertEqual(fc._parse_frame(raiz, "x").parent, "")
        self.assertEqual(valen, 2 + 8 + 24)     # topic (con o sin hold_ms); fijo: xyz × giro; joint: xyz × giro × tipo × eje

    def test_los_textos(self):
        self.error(BASE + marco(topic="/odom", joint="a"), "lleva topic y joint", linea=11)
        self.error(BASE + marco(topic="/odom", xyz=[0, 0, 0], optical=True), "lleva topic y xyz y optical",
                   "la pose completa llega en el mensaje de '/odom'", linea=11)
        self.error(BASE + marco(quat=[0, 0, 0, 1], optical=True), "lleva quat y optical", "Deja una", linea=11)
        self.error(BASE + marco(xyz=[0, 0, 0], hold_ms=3), "lleva hold_ms y no topic", linea=11)
        self.error(BASE + marco(axis=[0, 0, 1]), "lleva axis y no joint", linea=11)
        self.error(BASE + marco(joint="a", axis=[1, 0, 0], optical=True), "lleva joint y optical", linea=11)
        self.error(MINIMO + marco("imu", None, xyz=[0, 0, 1], quat=[0, 0, 0, 1]), "no lleva parent, así que es una raíz",
                   "no lleva xyz ni quat", "quita xyz y quat", linea=8)


@unittest.skipIf(np is None, "NumPy no está instalado: las rotaciones no se compararon con matrices")
class TestRotaciones(Caso):
    """Contra una cuenta independiente: las matrices de cada giro, multiplicadas con NumPy."""

    @staticmethod
    def sobre(eje: int, grados: float):
        a, b = [i for i in range(3) if i != eje]
        c, s = math.cos(math.radians(grados)), math.sin(math.radians(grados))
        m = np.eye(3)
        m[a, a], m[a, b], m[b, a], m[b, b] = c, -s, s, c
        if eje == 1:                       # con y, el orden (x, z) es de mano izquierda
            m = m.T
        return m

    @staticmethod
    def matriz(q):
        """La del cuaternión, girando cada eje con v + 2w(u × v) + 2u × (u × v)."""
        u, w = np.array(q[:3]), q[3]
        return np.array([v + 2 * w * np.cross(u, v) + 2 * np.cross(u, np.cross(u, v)) for v in np.eye(3)]).T

    def test_los_giros_de_esta_prueba_son_de_mano_derecha(self):
        for eje in range(3):
            siguiente = np.eye(3)[(eje + 1) % 3]
            np.testing.assert_allclose(self.sobre(eje, 90) @ siguiente, np.eye(3)[(eje + 2) % 3], atol=1e-15)

    def test_rpy_deg(self):
        rng = random.Random(13)
        casos = [[rng.uniform(-400, 400) for _ in range(3)] for _ in range(300)]
        casos += [[a, b, c] for a in (-180, -90, 0, 90, 180) for b in (-90, 0, 90) for c in (-90, 0, 90, 180, 360)]
        for r, p, y in casos:
            q = fc.rpy_deg_to_quat(r, p, y)
            self.assertAlmostEqual(math.hypot(*q), 1.0, places=14)
            # Ejes fijos del padre, primero x: el último que se aplica queda a la izquierda.
            want = self.sobre(2, y) @ self.sobre(1, p) @ self.sobre(0, r)
            np.testing.assert_allclose(self.matriz(q), want, atol=1e-12, err_msg=str((r, p, y)))

    def test_desde_robot_toml(self):
        f = self.marcos(BASE + marco(rpy_deg=[10, 20.5, -30]))["imu"]
        np.testing.assert_allclose(self.matriz(f.rotation), self.sobre(2, -30) @ self.sobre(1, 20.5) @ self.sobre(0, 10),
                                   atol=1e-12)
        a = self.marcos(BASE + marco(quat=[0.1, -0.2, 0.3, math.sqrt(1 - 0.14)]))["imu"].rotation
        np.testing.assert_allclose(a, [0.1, -0.2, 0.3, math.sqrt(1 - 0.14)], atol=1e-15)       # el orden no cambia

    def test_optical(self):
        """Visto desde un marco x al frente, y a la izquierda, z arriba: z al frente, x a la derecha, y abajo."""
        m = self.matriz(self.marcos(BASE + marco(optical=True))["imu"].rotation)
        frente, izquierda, arriba = np.eye(3)
        np.testing.assert_allclose(m @ [0, 0, 1], frente, atol=1e-15)
        np.testing.assert_allclose(m @ [1, 0, 0], -izquierda, atol=1e-15)
        np.testing.assert_allclose(m @ [0, 1, 0], -arriba, atol=1e-15)
        self.assertAlmostEqual(abs(np.dot(fc.OPTICAL, fc.rpy_deg_to_quat(-90, 0, -90))), 1.0, places=15)


class TestArbol(Caso):
    def test_sin_parecido_dice_como_declarar_la_raiz(self):
        self.error(MINIMO + marco("base_link", "odom", topic="/odom"), "cuelga de 'odom', que no existe",
                   "Si 'odom' es la raíz del árbol, declárala, sin parent", '[[frame]]\n  name = "odom"', linea=8)
        self.error(BASE + marco("imu", "world"), "Marcos declarados: base_link. Si 'world' es la raíz", linea=11)

    def test_no_se_sugiere_a_si_mismo(self):
        msg = self.error(BASE + marco("camara", "camera"), "cuelga de 'camera', que no existe")
        self.assertNotIn("'camara'?", msg)

    def test_mayusculas(self):
        self.error(MINIMO + marco("IMU", None) + marco("x", "imu"), "¿Quisiste decir 'IMU'?")

    def test_varias_raices(self):
        cfg = self.load(BASE + marco("mesa", None) + marco("vaso", "mesa"))
        self.assertEqual([f.name for f in cfg.frames if not f.parent], ["base_link", "mesa"])

    def test_de_si_mismo(self):
        self.error(BASE + marco("imu", "imu"), "el marco 'imu' cuelga de sí mismo", linea=11)

    def test_ciclo_de_tres_con_ramas(self):
        texto = BASE + marco("a", "c") + marco("rama", "a") + marco("b", "a") + marco("c", "b") + marco("hoja", "rama")
        self.error(texto, "'c', 'b' y 'a' forman un ciclo: b → c → a → b", linea=linea_de(texto, 'name = "c"') - 1)

    def test_ciclo_enorme_se_acorta(self):
        texto = MINIMO + "".join(marco(f"m{i}", f"m{(i + 1) % 3000}") for i in range(3000))
        msg = self.error(texto, "3000 marcos forman un ciclo: ", " más) … → ")
        self.assertLess(len(msg), 300)

    def test_repetido(self):
        self.error(BASE + marco() + marco(xyz=[1, 0, 0]), "dos veces (las dos veces con padre 'base_link')", linea=15)
        self.error(BASE + marco("base_link", None), "las dos veces sin padre", linea=11)
        self.error(BASE + marco("odom", None) + marco("base_link", "odom"), "una vez con padre 'odom' y otra sin padre",
                   "línea 8", linea=14)

    def test_un_topic_un_marco(self):
        self.error(BASE + marco("a", topic="/p") + marco("b", topic="/p"), "el topic '/p' mueve a dos marcos, 'a' y 'b'",
                   "línea 11", linea=16)

    def test_una_articulacion_un_marco(self):
        j = {"joint": "FR_hip", "axis": [1, 0, 0]}
        self.error(BASE + PATAS + marco("a", **j) + marco("b", **j),
                   "la articulación 'FR_hip' mueve a dos marcos, 'a' y 'b'", linea=23)

    def test_joint_sin_grupos_y_sin_parecido(self):
        j = {"joint": "codo", "axis": [1, 0, 0]}
        self.error(BASE + marco(**j), "que no está en ningún [[joints]]", 'names = ["codo"]', linea=11)
        self.error(BASE + PATAS + marco(**j), "Articulaciones declaradas: FR_hip, FR_thigh, FR_calf", linea=17)

    def test_joint_en_dos_grupos(self):
        """Dos [[joints]] con el mismo nombre ya no cargan; y el árbol también lo rechaza si le llegan así."""
        otro = PATAS.replace("patas", "brazo")
        with self.assertRaisesRegex(ConfigError, "'FR_hip' está en dos grupos"):
            self.load(BASE + PATAS + otro + marco(joint="FR_hip", axis=[1, 0, 0]))
        grupos = [JointsConfig("patas", ("a", "b"), "/p"), JointsConfig("brazo", ("b",), "/b")]
        marcos = [fc.FrameConfig("r"), fc.FrameConfig("m", "r", "joint", joint="b", joint_type="revolute", axis=(1, 0, 0))]
        with self.assertRaisesRegex(ConfigError, "que está en dos grupos, .*'patas' y 'brazo'"):
            fc.check_frames(marcos, "real", ("real",), grupos, [])

    def test_topic_que_ya_lleva_otro_tipo(self):
        self.error(BASE + PATAS + marco(topic="/patas/estado"), "que es el state del [[joints]] 'patas' (JointState)",
                   linea=17)
        topic = '\n[[topic]]\nname = "/odom"\ntype = "{}"\n'
        self.error(BASE + marco(topic="/odom") + topic.format("Twist"), 'dice type = "Twist"',
                   "Odometry, Pose o Transform", linea=11)
        for tipo in ("Odometry", "Pose", "Transform", ""):
            self.assertEqual(len(self.load(BASE + marco(topic="/odom") + topic.format(tipo)).frames), 2)

    def test_grupo_sin_state_se_avisa(self):
        cfg = self.load(BASE + PATAS.replace('state = "/patas/estado"\n', "") + marco(joint="FR_hip", axis=[1, 0, 0]))
        self.assertEqual(len(cfg.warnings), 1)
        self.assertIn("[[joints]] 'patas' no tiene state, y sus articulaciones mueven marcos (imu)", cfg.warnings[0])

    def test_topic_con_frame_y_sin_marcos(self):
        self.error(MINIMO + '\n[[topic]]\nname = "/imu"\nframe = "imu"\n', "que no está en [[frame]]", "Declara el marco",
                   linea=8)
        self.error(BASE + '\n[[topic]]\nname = "/imu"\nframe = "zzz"\n', "Marcos declarados: base_link", linea=11)

    def test_nombres_largos_no_llenan_la_pantalla(self):
        self.assertLess(len(self.error(BASE + marco("x" * 5000, "y" * 5000))), 700)

    def test_modelo(self):
        """Los marcos del modelo del robot (D18) pasan por la misma revisión; override los reemplaza en su perfil."""
        F = fc.FrameConfig
        modelo = [F("base"), F("brazo", "base"), F("mano", "brazo", file="brazo.xml", line=7)]

        def check(declarados, profile="real"):
            return fc.check_frames(declarados, profile, ("real", "sim"), [], [], model=modelo)[0]
        self.assertEqual([f.name for f in check([F("imu", "mano")])], ["base", "brazo", "mano", "imu"])
        with self.assertRaises(ConfigError) as ctx:
            check([F("mano", "base", file="robot.toml", line=9)])
        self.assertEqual(str(ctx.exception),
                         "robot.toml:9: el marco 'mano' ya viene del modelo del robot (brazo.xml:7), donde cuelga de "
                         "'brazo': un marco, un padre. Quita este [[frame]] y vale el del modelo; o agrégale override = "
                         "true, y este reemplaza al del modelo")
        with self.assertRaisesRegex(ConfigError, "'base' ya viene del modelo del robot, donde es una raíz.*ponle parent"):
            check([F("base")])
        with self.assertRaisesRegex(ConfigError, "'mano' cuelga de 'base', que es la raíz.*override = true"):
            check([F("base", "mano")])
        with self.assertRaisesRegex(ConfigError, r"^brazo.xml:3: modelo del robot: el nombre .*u0301"):
            fc.check_frames([], "real", ("real",), [], [], model=[F("ca\u0301mara", file="brazo.xml", line=3)])
        otra = F("mano", "base", override=True, profiles=("sim",), written=("xyz", "giro"))
        self.assertEqual({f.name: f.parent for f in check([otra], "sim")}, {"base": "", "brazo": "base", "mano": "base"})
        self.assertEqual({f.name: f.parent for f in check([otra])}["mano"], "brazo")
        with self.assertRaisesRegex(ConfigError, "el modelo no tiene ninguno llamado 'mno'. ¿Quisiste decir 'mano'"):
            check([F("mno", "base", override=True)])
        with self.assertRaisesRegex(ConfigError, "'mano' y 'base' forman|'base', 'mano' y 'brazo' forman"):
            check([F("base", "mano", override=True)])


class TestTopicConOtroTipo(Caso):
    """El topic de un marco que ya lleva otro tipo, por el panel o por un [[mux]] de [[joints]]: antes de arrancar."""
    ODOM = BASE + marco("b", topic="/odom")

    def test_teleop(self):
        self.error(self.ODOM + '[web.teleop]\ntarget = "/odom"\n', "el marco 'b' dice topic = \"/odom\", y [web.teleop] "
                   "manda MotorCommand a ese topic. La pose de un marco llega en Odometry, Pose o Transform", linea=11)
        self.assertTrue(self.load(self.ODOM + '[web.teleop]\ntarget = "/cmd"\n').frames)

    def test_mandos(self):
        agmen_file = json.dumps(str(HERE / "agmen" / "msgs.agmen"))
        v, q = "{ x = 0, y = 0, z = 0 }", "{ x = 0, y = 0, z = 0, w = 1 }"
        pose = f"{{ position = {v}, orientation = {q} }}"
        valores = {"Twist": f"{{ linear = {v}, angular = {v} }}", "Pose": pose,
                   "Transform": f"{{ translation = {v}, rotation = {q} }}",
                   "Odometry": f"{{ pose = {pose}, linear_velocity = {v}, angular_velocity = {v} }}"}
        for tipo, valor in valores.items():
            texto = (f'{self.ODOM}[[web.command]]\nname = "a"\ntarget = "/odom"\ntype = "{tipo}"\n'
                     f'messages = {agmen_file}\n[[web.command.button]]\nlabel = "x"\nvalue = {valor}\n')
            with self.subTest(tipo):
                if tipo == "Twist":
                    self.error(texto, "[[web.command]] 'a' manda Twist a ese topic", linea=11)
                else:
                    self.assertEqual(len(self.load(texto).frames), 2)

    def test_en_otro_perfil(self):
        texto = self.ODOM + '[profile.sim.web.teleop]\ntarget = "/odom"\n'
        self.error(texto, "[profile.sim.web.teleop] manda MotorCommand a ese topic (en el perfil 'sim', que se revisa "
                          "aunque ahora uses 'real')", linea=11)
        self.error(texto, "a ese topic. La pose", linea=11, profile="sim")
        self.load(BASE + marco("b", topic="/odom", profile="real") + '[profile.sim.web.teleop]\ntarget = "/odom"\n')

    MUX = '\n[[mux]]\nname = "m"\noutput = "{}"\n[[mux.input]]\nname = "p"\ntopic = "{}"\npriority = 1\n'

    def test_entrada_de_un_mux_con_lista(self):
        mux = self.MUX.format("/patas/cmd", "/odom")
        self.error(self.ODOM + PATAS + mux, "que es la entrada 'p' del [[mux]] 'm' (que escribe en '/patas/cmd') y lleva "
                   "el JointCommand del [[joints]] 'patas'", linea=11)
        encadenado = self.MUX.format("/patas/cmd", "/medio") + self.MUX.format("/medio", "/odom").replace('"m"', '"n"')
        self.error(self.ODOM + PATAS + encadenado, "la entrada 'p' del [[mux]] 'n'", linea=11)

    def test_salida_de_un_mux_con_lista(self):
        self.error(self.ODOM.replace("/odom", "/patas/cmd") + PATAS + self.MUX.format("/patas/cmd", "/x"),
                   "el command del [[joints]] 'patas'", linea=11)

    def test_un_mux_puede_elegir_quien_mueve_el_marco(self):
        """§3.7, un marco, un dueño: dos formas de localizarse, y un [[mux]] en el topic del marco."""
        self.assertEqual(len(self.load(self.ODOM + PATAS + self.MUX.format("/odom", "/odom/ruedas")).frames), 2)


class TestTopicQueMueveUnMarcoNoLlevaFrame(Caso):
    """§5.2: su parent ya dice respecto a qué se mide."""
    TOPIC = '\n[[topic]]\nname = "/odom"\nframe = "{}"\n'

    def test_error(self):
        for otro in ("base_link", "b", "no_existe"):         # el padre, él mismo o cualquiera
            texto = BASE + marco("b", topic="/odom") + self.TOPIC.format(otro)
            self.assertEqual(self.error(texto), "robot.toml:16: el topic '/odom' no puede llevar frame: mueve al marco 'b' "
                             f"([[frame]], línea 11) y se mide respecto a su padre, 'base_link'. Quita la línea frame = "
                             f"\"{otro}\" de este [[topic]]")

    def test_por_perfiles(self):
        marco_real = BASE + marco("b", topic="/odom", profile="real")
        solo_sim = marco_real + self.TOPIC.format("base_link") + 'profile = "sim"\n'
        for perfil in ("real", "sim"):                       # nunca corren juntos: vale
            self.load(solo_sim, perfil)
        siempre = marco_real + self.TOPIC.format("base_link")
        self.error(siempre, "no puede llevar frame (en el perfil 'real'): mueve", linea=17)
        self.error(siempre, "no puede llevar frame (en el perfil 'real', que se revisa aunque ahora uses 'sim')", linea=17,
                   profile="sim")

    def test_un_marco_del_modelo_reemplazado(self):
        F, topics = fc.FrameConfig, [TopicConfig("/odom", frame="mapa")]
        modelo = [F("mapa"), F("base", "mapa")]
        self.assertEqual(len(fc.check_frames([], "real", ("real", "sim"), [], topics, model=modelo)[0]), 2)
        nuevo = F("base", "mapa", "topic", topic="/odom", override=True)
        with self.assertRaisesRegex(ConfigError, "'/odom' no puede llevar frame: mueve al marco 'base' .*padre, 'mapa'"):
            fc.check_frames([nuevo], "real", ("real", "sim"), [], topics, model=modelo)
        solo_sim = dataclasses.replace(nuevo, profiles=("sim",))
        with self.assertRaisesRegex(ConfigError, "no puede llevar frame .en el perfil 'sim', que se revisa"):
            fc.check_frames([solo_sim], "real", ("real", "sim"), [], topics, model=modelo)
        real = [TopicConfig("/odom", frame="mapa", profiles=("real",))]
        self.assertEqual(len(fc.check_frames([solo_sim], "sim", ("real", "sim"), [], real, model=modelo)[0]), 2)


class TestNombresQueSeVenIguales(Caso):
    JUNTA, SUELTA = "c\u00e1mara", "ca\u0301mara"

    def test_la_tilde_suelta_no_vale_en_un_nombre(self):
        self.assertIn(self.JUNTA, self.marcos(BASE + marco(self.JUNTA)))
        self.error(BASE + marco(self.SUELTA), "en un carácter aparte: es 'ca\\u0301mara', y se ve igual que "
                   "'c\\xe1mara'", "Vuelve a escribirlo con el teclado", linea=11)
        self.error(BASE + marco(self.JUNTA) + marco(self.SUELTA), "en un carácter aparte", linea=15)

    def test_nombrar_un_marco_con_la_tilde_suelta(self):
        casos = (marco("x", self.SUELTA), f'\n[[topic]]\nname = "/x"\nframe = "{self.SUELTA}"\n')
        for caso in casos:
            msg = self.error(BASE + marco(self.JUNTA) + caso, "Hay uno que se ve igual, pero está escrito con otros "
                             "caracteres: aquí es 'ca\\u0301mara' y en su [[frame]] es 'c\\xe1mara'", linea=15)
            self.assertNotIn("¿Quisiste decir", msg)

    def test_letra_de_otro_alfabeto(self):
        self.error(BASE + marco("camara") + marco("x", "c\u0430mara"), "¿Quisiste decir 'camara'? Pueden verse iguales y "
                   "no lo son: aquí es 'c\\u0430mara' y allá, 'camara'", linea=15)

    def test_otras_escrituras_sin_forma_compuesta(self):
        for nombre in ("カメラ", "ガ", "привет", "q\u0301"):   # q con tilde no existe en un solo carácter: vale
            self.assertIn(nombre, self.marcos(BASE + marco(nombre)))


class TestLineaDeComandosDelHub(Caso):
    def test_los_topics_de_los_marcos_se_mencionan(self):
        muchos = "".join(marco(f"objeto_{i}", topic=f"/objetos/numero_{i}/pose") for i in range(900))
        topic = '\n[[topic]]\nname = "/a"\n'
        with self.assertRaisesRegex(ConfigError, r"^los topics de \[\[topic\]\] y de los \[\[frame\]\] no caben .*menos topics$"):
            prepare_hub(self.load(BASE + muchos + topic), ping=lambda _: None)
        with self.assertRaisesRegex(ConfigError, r"^los nombres de \[\[joints\]\] y los topics de \[\[topic\]\] y de los "):
            prepare_hub(self.load(BASE + PATAS + muchos + topic), ping=lambda _: None)


class TestPerfiles(Caso):
    DOS = (BASE.replace('name = "base_link"', 'name = "odom"')
           + marco("base_link", "odom", topic="/odom", profile="real")
           + marco("base_link", "odom", topic="/mundo/base", profile="sim"))

    def test_un_marco_sale_de_otro_topic_en_cada_perfil(self):
        for perfil, topic in (("real", "/odom"), ("sim", "/mundo/base")):
            cfg = self.load(self.DOS, perfil)
            self.assertEqual([(f.name, f.topic) for f in cfg.frames], [("odom", ""), ("base_link", topic)])
            self.assertIn(topic, cfg.topics_used())
            self.assertEqual(len({"/odom", "/mundo/base"} & cfg.topics_used()), 1)
        self.assertEqual([f.name for f in self.load(self.DOS, "replay").frames], ["odom"])

    def test_lo_que_falta_solo_en_un_perfil_se_dice_al_usarlo(self):
        texto = self.DOS + marco("imu", "base_link") + '\n[[topic]]\nname = "/x"\nframe = "base_link"\n'
        for perfil in ("real", "sim"):
            self.load(texto, perfil)
        self.error(texto, "'imu' cuelga de 'base_link', que no existe en el perfil 'replay' (está en: perfiles 'real', "
                          "'sim')", "Agrega 'replay' al profile de 'base_link'", linea=23, profile="replay")
        self.error(self.DOS + '\n[[topic]]\nname = "/x"\nframe = "base_link"\n',
                   "que no está en [[frame]] en el perfil 'replay'", linea=23, profile="replay")

    def test_articulacion_de_otro_perfil(self):
        texto = BASE + PATAS + 'profile = "sim"\n' + marco(joint="FR_hip", axis=[1, 0, 0])
        self.load(texto, "sim")
        self.error(texto, "que no está en ningún [[joints]] del perfil 'real' (está en 'patas', perfil 'sim')", linea=18)

    def test_un_error_en_otro_perfil_no_espera(self):
        """Lo que nombra a 'sim' se revisa también al correr en real, como los topics de [[joints]]."""
        que = "(en el perfil 'sim', que se revisa aunque ahora uses 'real')"
        self.error(BASE + marco("a", "base_lin", profile="sim"), "que no existe " + que, linea=11)
        self.error(BASE + marco("a", profile="sim") + marco("a", xyz=[1, 0, 0]), "dos veces", que, linea=16)
        self.error(BASE + marco("a", "b", profile="sim") + marco("b", "a", profile="sim"), "ciclo", que, linea=16)
        self.error(BASE + marco("a", topic="/p", profile="sim") + marco("b", topic="/p"), "mueve a dos marcos", que)
        self.error(BASE + marco("a", joint="z", axis=[1, 0, 0], profile="sim"), "ningún [[joints]] " + que)
        self.error(BASE + '[[topic]]\nname = "/i"\nframe = "z"\nprofile = "sim"\n', "no está en [[frame]] " + que)

    def test_el_mismo_error_en_el_activo(self):
        self.error(BASE + marco("a", profile="sim") + marco("a", xyz=[1, 0, 0]), "un padre (en el perfil 'sim'). ",
                   profile="sim")

    def test_perfiles_que_no_coinciden(self):
        texto = BASE + marco("a", topic="/p", profile=["real", "mesa"]) + marco("b", topic="/p", profile="sim")
        self.assertEqual([f.name for f in self.load(texto, "mesa").frames], ["base_link", "a"])    # [[frame]] crea perfiles
        self.assertEqual(self.load(texto).profiles, ("real", "sim", "replay", "mesa"))

    def test_un_perfil_mal_escrito(self):
        avisos = self.load(BASE + marco(profile="simu")).warnings
        self.assertEqual(len(avisos), 1)
        self.assertIn("[[frame]] 'imu': profile = \"simu\" y ningún otro [[node]], [[mux]], [[topic]] o [[frame]] nombra",
                      avisos[0])
        self.assertIn("'imu' solo se usa con --profile simu", avisos[0])
        self.error(BASE + marco(profile=3), "[[frame]] 'imu': profile es un perfil", linea=11)
        with self.assertRaisesRegex(ConfigError, r"\[\[node\]\], \[\[mux\]\], \[\[topic\]\] o \[\[frame\]\] lo nombra"):
            self.load(BASE, "zzz")


class TestLineas(Caso):
    def lineas(self, text: str, key="frame") -> list[int]:
        fc.tomllib.loads(text)              # solo TOML válido, como en load_config
        return fc.table_lines(text, key)

    def test_lo_que_parece_tabla(self):
        texto = '''# [[frame]]
a = "[[frame]]"
b = """
[[frame]]
\\"""
[[frame]]
comillas al final: """""
c = \'\'\'
[[frame]] \\\'\'\'
d = ["#", [["frame"]], '[[frame]]',   # ]]]] """
[["frame"]],
]
e = { x = "[[frame]]" }
[[frame]]        # 14 """ [[ \'\'\'
name = \'c:\\\'    # la barra no escapa nada
  [[ frame ]]    # 16
[["frame"]]      # 17
[[ 'frame' ]]    # 18
[["fr\\u0061me"]]  # 19
[[frame.punto]]
[frame.sub]
[[otra.frame]]
[["fra me"]]
[[frame2]]
f = [ """x"""" ] # "
[[frame]]'''
        self.assertEqual(self.lineas(texto), [14, 16, 17, 18, 19, 26])

    def test_vacio(self):
        self.assertEqual(self.lineas(""), [])
        self.assertEqual(self.lineas("a = 1"), [])

    def test_windows(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "robot.toml"
            path.write_bytes((BASE + 'x = """\n\n"""\n').replace("x = ", "# ").replace('"""', "")
                             .replace("\n", "\r\n").encode() + marco("imu", "bas").replace("\n", "\r\n").encode())
            with self.assertRaisesRegex(ConfigError, "^robot.toml:14: "):
                load_config(path)

    def test_en_linea_no_hay_linea(self):
        """frame = [{...}] vale, pero no se sabe en qué línea va cada tabla: el error va sin línea."""
        texto = 'frame = [{name = "a"},\n{name = "b", parent = "aa"}]\ntopic = [{name = "/i", frame = "z"}]\n' + MINIMO
        self.assertEqual(self.error(texto), "robot.toml: el marco 'b' cuelga de 'aa', que no existe. ¿Quisiste decir 'a'?")
        self.error(texto.replace('"aa"', '"a"'), "el topic '/i' dice frame", linea=0)

    def test_al_azar(self):
        """Pedazos de TOML al azar: las líneas que salen son las de las tablas que tomllib ve, en orden."""
        rng = random.Random(7)
        ruido = ['# [[frame]] "\n', 'k{} = "[[frame]] \\" #"\n', "k{} = '[[frame]]\\'\n", 'k{} = """\n[[frame]]\n\\"""\n""""\n',
                 "k{} = '''\n[[frame]]\n'''''\n", 'k{} = [[["frame"]],\n[["frame"]], # ]\n]\n', "\n", "   \t\n", "[t{}]\n",
                 "[[otra]]\n", 'k{} = {{ a = [[ "frame" ]] }}\n', "[[frame.x{}]]\n"]
        for _ in range(300):
            texto, want, n = "", [], 0
            for i in range(rng.randrange(1, 25)):
                if rng.random() < 0.4:
                    want.append(texto.count("\n") + 1)
                    texto += rng.choice(["[[frame]]\n", "  [[frame]] # x\n", '[["frame"]]\n']) + f"marca = {n}\n"
                    n += 1
                else:
                    trozo = rng.choice(ruido)
                    if trozo.startswith("[[frame.x") and not n:
                        continue            # (sin un [[frame]] antes, [[frame.x]] crea una tabla y no una lista)
                    texto += trozo.format(i) if "{}" in trozo else trozo
            data = fc.tomllib.loads(texto)
            self.assertEqual([f["marca"] for f in data.get("frame", [])], list(range(n)), texto)
            self.assertEqual(fc.table_lines(texto, "frame"), want, texto)


class TestAlAzar(Caso):
    def test_arboles(self):
        """Árboles al azar, declarados en cualquier orden, cargan; con un cambio que los rompe, no."""
        rng = random.Random(3)
        for vuelta in range(200):
            n = rng.randrange(2, 40)
            padre = {f"m{i}": f"m{rng.randrange(i)}" if i and rng.random() < 0.9 else "" for i in range(n)}
            nombres = list(padre)
            rng.shuffle(nombres)
            marcos = [fc.FrameConfig(x, padre[x], line=i + 1, file="r.toml") for i, x in enumerate(nombres)]
            with self.subTest(vuelta):
                got, *_ = fc.check_frames(marcos, "real", ("real",), [], [])
                self.assertEqual(got, marcos)
                x = rng.choice(nombres)
                abajo = {x}                      # x y lo que cuelga de él: colgarlo de ahí hace un ciclo
                for y in padre:                  # (en padre, el padre va siempre antes que el hijo)
                    if padre[y] in abajo:
                        abajo.add(y)
                malo = rng.choice(sorted(abajo))
                roto = [dataclasses.replace(f, parent=malo) if f.name == x else f for f in marcos]
                with self.assertRaisesRegex(ConfigError, "ciclo" if malo != x else "sí mismo"):
                    fc.check_frames(roto, "real", ("real",), [], [])
                sin = [f for f in marcos if f.name != x]
                if any(f.parent == x for f in sin):
                    self.assertRaisesRegex(ConfigError, f"cuelga de '{x}', que no existe", fc.check_frames, sin, "real",
                                           ("real",), [], [])

    def test_el_ciclo_que_se_escribe_es_de_verdad(self):
        rng = random.Random(5)
        vistos = 0
        for _ in range(300):
            n = rng.randrange(2, 9)
            padre = {f"m{i}": f"m{rng.randrange(n)}" for i in range(n)}      # sin raíz: siempre hay un ciclo
            with self.assertRaises(ConfigError) as ctx:
                fc.check_frames([fc.FrameConfig(a, b) for a, b in padre.items()], "real", ("real",), [], [])
            msg = str(ctx.exception)
            if "forman un ciclo: " not in msg:
                continue
            vistos += 1
            cadena = msg.split("forman un ciclo: ")[1].split(". ")[0].split(" → ")
            self.assertEqual(cadena[0], cadena[-1])
            self.assertEqual(len(set(cadena)), len(cadena) - 1)
            for p, h in zip(cadena, cadena[1:]):
                self.assertEqual(padre[h], p, msg)
        self.assertGreater(vistos, 50)


class TestGrandes(Caso):
    N = 5000

    def medir(self, marcos, error=None):
        t = time.perf_counter()
        if error is None:
            fc.check_frames(marcos, "real", ("real", "sim", "replay"), [], [])
        else:
            self.assertRaisesRegex(ConfigError, error, fc.check_frames, marcos, "real", ("real", "sim", "replay"), [], [])
        self.assertLess(time.perf_counter() - t, 1.0)

    def test_5000_marcos(self):
        F, n = fc.FrameConfig, self.N
        cadena = [F("m0")] + [F(f"m{i}", f"m{i - 1}") for i in range(1, n)]      # 5000 niveles
        self.medir(cadena)
        self.medir(cadena[::-1])
        self.medir([F("m0")] + [F(f"m{i}", "m0") for i in range(1, n)])          # todos del mismo padre
        self.medir([F("m0", f"m{n - 1}")] + cadena[1:], "5000 marcos forman un ciclo")
        self.medir(cadena[1:], "cuelga de 'm0', que no existe")

    def test_leer_el_archivo(self):
        """El archivo entero, con sus líneas: que nada sea cuadrático (el TOML de 5000 tablas tarda lo suyo)."""
        texto = BASE + "".join(marco(f"m{i}", f"m{i - 1}" if i else "base_link", xyz=[i, 0, 0]) for i in range(self.N))
        data = fc.tomllib.loads(texto)
        t = time.perf_counter()
        marcos = fc.parse_frames(data, fc.Places("robot.toml", texto, data))
        fc.check_frames(marcos, "real", ("real", "sim", "replay"), [], [])
        self.assertLess(time.perf_counter() - t, 2.0)
        self.assertEqual(marcos[-1].line, 11 + 5 * (self.N - 1))
        self.assertEqual(len(self.load(texto).frames), self.N + 1)


class TestSinMarcos(Caso):
    """Un robot.toml que no habla de marcos no cambia en nada."""
    TEXTO = MINIMO + PATAS + '\n[[topic]]\nname = "/imu"\ntype = "Imu"\n[web]\nenabled = false\n[[mux]]\nname = "m"\n' \
        'output = "/a"\n[[mux.input]]\nname = "x"\ntopic = "/b"\npriority = 1\n'

    def test_la_configuracion(self):
        cfg = self.load(self.TEXTO)
        self.assertEqual(cfg.frames, [])
        self.assertEqual(cfg.topics[0].frame, "")
        self.assertEqual(cfg.topics_used(), {"/imu", "/patas/estado", "/patas/cmd", "/a", "/b", "/mux/m",
                                             "/frames"})             # el de sus [[joints]]
        self.assertEqual(len(joints_lines(cfg)), 1)
        self.assertEqual(self.load("frame = []\n" + self.TEXTO).frames, [])

    def test_no_se_carga_el_modulo(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "robot.toml"
            path.write_text(self.TEXTO, encoding="utf-8")
            code = ("import sys; from agmen.run import *; from agmen.run import joints_lines\n"
                    "c = load_config(sys.argv[1]); joints_lines(c); c.topics_used(); prepare_hub(c, ping=lambda _: None)\n"
                    "sys.exit('agmen.frames_config' in sys.modules)")
            out = subprocess.run([sys.executable, "-c", code, str(path)], capture_output=True, text=True,
                                 env={**os.environ, "PYTHONPATH": str(HERE)})
            self.assertEqual((out.returncode, out.stderr), (0, ""))

    def test_el_panel_tampoco_los_carga(self):
        """agmen run abre el panel siempre: sin marcos, ni los módulos de marcos ni los mensajes se cargan al arrancar."""
        code = ("import sys, agmen.panel.server\n"
                "print([m for m in ('frames_config', 'frames_math', 'frames_tree', 'frames_pub', 'model', 'msgs')\n"
                "       if 'agmen.' + m in sys.modules])")
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                             env={**os.environ, "PYTHONPATH": str(HERE)})
        self.assertEqual((out.stdout, out.stderr), ("[]\n", ""))


if __name__ == "__main__":
    unittest.main()
