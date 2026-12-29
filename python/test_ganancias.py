"""Las ganancias de [[joints]] para quien aplica el comando (RFC 0013 §5.1, B2): agmen.msgs.gains.

- Contra los casos compartidos con C++ (tests/vectors/ganancias.txt, que también revisa tests/test_gains.cpp): los
  mismos bits de f32, la misma línea y los mismos errores, palabra por palabra.
- fill(): cambia los NaN de kp y kd, por articulación, y nada más (también con NumPy y con el tipo de un .agmen).
- Lo que agmen run le pone a cada nodo (AGMEN_JOINT_GAINS): el perfil activo, nunca lo heredado, y el tope de Windows.
- De punta a punta: agmen run y agmen agent lanzan un nodo que imprime sus ganancias.

    python -m unittest discover -s python
"""

from __future__ import annotations

import contextlib
import io
import json
import math
import os
import signal
import socket
import struct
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
from agmen import joints as J  # noqa: E402
from agmen import msgs, run  # noqa: E402
from agmen.msgs import JointCommand, JointState, gains  # noqa: E402
from agmen.run import ConfigError, load_config  # noqa: E402
import test_agent  # noqa: E402  (el agente de prueba: ServerCase)

ROOT = HERE.parent
VECTORS = ROOT / "tests" / "vectors" / "ganancias.txt"
GENERADOR = ROOT / "tests" / "vectors" / "generar_ganancias.py"
ENV = "AGMEN_JOINT_GAINS"
NAN = math.nan

try:
    import numpy as np
except ImportError:          # el CI lo instala; sin NumPy, esas pruebas se saltan y lo dicen
    np = None


def bits(values) -> str:
    return ",".join(struct.pack(">f", v).hex() for v in values)


def respaldo(text: str):
    if text == "-":
        return None
    return [float(x) for x in text.split(",")] if "," in text else float(text)


class Caso(unittest.TestCase):
    """Cada prueba, como un proceso nuevo: sin la variable y sin nada dicho."""

    def setUp(self):
        p = mock.patch.dict(os.environ)
        p.start()
        self.addCleanup(p.stop)
        os.environ.pop(ENV, None)
        p = mock.patch.object(J, "_GAINS_SAID", {})
        p.start()
        self.addCleanup(p.stop)

    def pedir(self, *args, env: str | None = None, **kw):
        """(las ganancias, lo que dijo por stderr)."""
        if env is not None:
            os.environ[ENV] = env
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            g = gains(*args, **kw)
        return g, err.getvalue()


class TestVectores(Caso):
    def test_el_archivo_sale_del_generador(self):
        out = subprocess.run([sys.executable, str(GENERADOR)], capture_output=True, check=True).stdout
        self.assertEqual(out.decode("utf-8").replace("\r\n", "\n"), VECTORS.read_text(encoding="utf-8"),
                         "corre: python tests/vectors/generar_ganancias.py > tests/vectors/ganancias.txt")

    def test_los_casos(self):
        filas = [ln.split("\t") for ln in VECTORS.read_text(encoding="utf-8").splitlines() if ln[:1] not in ("", "#")]
        self.assertGreaterEqual(len(filas), 60)
        for kind, label, env, topic, n, kp, kd, kp_bits, kd_bits, text in filas:
            with self.subTest(label):
                J._GAINS_SAID.clear()
                n = int(n)
                args = {"env": env, "kp": respaldo(kp), "kd": respaldo(kd)}
                if kind == "error":
                    with self.assertRaises(J.GainsError) as ctx:
                        self.pedir(topic, n, **args)
                    self.assertEqual(str(ctx.exception), text)
                    self.assertEqual(J._GAINS_SAID, {})             # un error no dice nada más
                    continue
                self.assertEqual(kind, "ok")
                g, dicho = self.pedir(topic, n, **args)
                for got, want in ((g.kp, kp_bits), (g.kd, kd_bits)):
                    self.assertIsInstance(got, tuple)
                    self.assertEqual(bits(got), want if "," in want else ",".join([want] * n))
                    self.assertEqual(got, struct.unpack(f"{n}f", struct.pack(f"{n}f", *got)))   # ya son f32
                self.assertEqual(dicho, text + "\n")
                self.assertEqual(self.pedir(topic, n, **args), (g, ""))   # la misma línea no se repite

    def test_lo_que_escribe_agmen_run_se_lee_igual(self):
        grupos = [("/a", 2, (0.1, 3.4028234663852886e38), None), ("/b/c", 3, (20.0,) * 3, (1e-45, 0.0, 5.0)),
                  ("/d", 1, None, None)]
        text = J.format_gains(grupos)
        self.assertEqual(text, "/a=2:3dcccccd,7f7fffff:;/b/c=3:41a00000:00000001,00000000,40a00000;/d=1::")
        leido = J.parse_gains(text)
        self.assertEqual(list(leido), ["/a", "/b/c", "/d"])
        self.assertEqual(J.format_gains((t, *g) for t, g in leido.items()), text)
        self.assertEqual((J.format_gains([]), J.parse_gains("-")), ("-", {}))


class TestGains(Caso):
    def test_la_misma_linea_no_se_repite_y_una_distinta_si_sale(self):
        def dice(topic, kp):
            return self.pedir(topic, 1, kp=kp, kd=1)[1]

        self.assertIn("ganancias de '/a': kp 1, kd 1 (", dice("/a", 1))
        self.assertEqual(dice("/a", 1), "")
        self.assertIn("ganancias de '/a': kp 2, kd 1 (", dice("/a", 2))    # otras ganancias en el mismo topic
        self.assertIn("ganancias de '/b': kp 1, kd 1 (", dice("/b", 1))
        self.assertEqual(dice("/a", 1), "")
        # Con el tope se olvidan las viejas: una línea se puede repetir, nunca callar.
        for i in range(2 * J._GAINS_SAID_MAX):
            self.assertEqual(dice("/tope", i).count("\n"), 1)
            self.assertLessEqual(len(J._GAINS_SAID), J._GAINS_SAID_MAX)
        self.assertEqual((dice("/tope", 0).count("\n"), dice("/tope", 0)), (1, ""))

    def test_un_topic_con_salto_de_linea(self):
        with self.assertRaises(J.GainsError) as ctx:
            gains("/a\n", 2, kp=1, kd=1)
        self.assertEqual(str(ctx.exception), "nombre de topic inválido '/a\n': empieza con '/' y usa letras, dígitos y "
                                             "'_' separados por '/', ej. /imu o /arca9/articulaciones")

    def test_una_linea_con_varios_hilos(self):
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            hilos = [threading.Thread(target=gains, args=("/a", 1), kwargs={"kp": 1, "kd": 1}) for _ in range(8)]
            for h in hilos:
                h.start()
            for h in hilos:
                h.join()
        self.assertEqual(err.getvalue().count("ganancias de '/a'"), 1)

    def test_respaldo_que_no_son_numeros(self):
        malos = [("20", "kp = '20' no es un número"), (True, "kp = True no es un número"), ({1: 2}, "kp = {1: 2} no es"),
                 ([1, None], "kp[1] = None no es un número"), ([1, "x"], "kp[1] = 'x' no es"), (b"ab", "kp = b'ab' no es"),
                 (10 ** 400, "kp es un entero que no cabe en un f32"), ([], "la lista tiene 0 y las articulaciones son 2"),
                 ("x" * 100, "… no es un número")]
        for kp, frag in malos:
            with self.subTest(kp=str(kp)[:20]), self.assertRaises(J.GainsError) as ctx:
                gains("/a", 2, kp=kp, kd=1)
            self.assertIn("ganancias de '/a': el kp del driver no vale: ", str(ctx.exception))
            self.assertIn(frag, str(ctx.exception))
            self.assertLess(len(str(ctx.exception)), 300)

    def test_n_y_topic(self):
        for n in (0, -1, 3273):
            with self.subTest(n=n), self.assertRaises(ValueError):
                gains("/a", n, kp=1, kd=1)
        for n in ("12", 12.0, None, True):
            with self.subTest(n=n), self.assertRaises(TypeError):
                gains("/a", n, kp=1, kd=1)
        with self.assertRaises(J.GainsError) as ctx:
            gains(7, 12, kp=1, kd=1)
        self.assertIn("topic es un texto", str(ctx.exception))

    @unittest.skipIf(np is None, "NumPy no está instalado: el respaldo con NumPy no se revisó")
    def test_respaldo_con_numpy(self):
        g, _ = self.pedir("/a", np.int64(2), kp=np.array([1.5, 2.5], "f4"), kd=np.float32(0.1))
        self.assertEqual(g.kp, (1.5, 2.5))
        self.assertEqual(bits(g.kd), "3dcccccd,3dcccccd")
        self.assertTrue(all(type(v) is float for v in g.kp + g.kd))
        for malo in (np.array([1.0, NAN]), np.zeros((2, 2)), np.array([True, False])):
            with self.subTest(malo=malo), self.assertRaises(J.GainsError):
                gains("/a", 2, kp=malo, kd=1)

    def test_una_variable_que_no_es_ascii(self):
        """Un byte que no es UTF-8 (en Linux llega como un sustituto suelto): el error de siempre."""
        for env in ("/a\udcff=1::", "/a=1:\u0664\u0661a00000:", "/a=\u0661::"):
            with self.subTest(env=ascii(env)), mock.patch.object(J.os, "environ", {ENV: env}), \
                    self.assertRaises(J.GainsError) as ctx:
                gains("/a", 1, kp=1, kd=1)
            self.assertIn("está mal escrita", str(ctx.exception))
            str(ctx.exception).encode()     # se puede imprimir


class TestFill(Caso):
    def setUp(self):
        super().setUp()
        self.g, _ = self.pedir("/a", 3, kp=[20, 25, 40], kd=0.5)

    def comando(self, cls=None, arr=list):
        return (cls or JointCommand[3])(position=arr([NAN, 1.5, NAN]), velocity=arr([NAN, 0.0, 1.0]),
                                        effort=arr([0.0, -2.0, math.inf]), kp=arr([NAN, 0.0, NAN]),
                                        kd=arr([1.0, NAN, 0.0]))

    def revisar(self, cmd, out):
        self.assertIsNot(out, cmd)
        self.assertIs(type(out), type(cmd))
        self.assertEqual(list(out.kp), [20.0, 0.0, 40.0])       # un cero que mandó alguien se respeta
        self.assertEqual(list(out.kd), [1.0, 0.5, 0.0])
        for f in ("position", "velocity", "effort"):
            self.assertEqual(bits(getattr(out, f)), bits(getattr(cmd, f)))
            self.assertIsNot(getattr(out, f), getattr(cmd, f))
        self.assertTrue(math.isnan(out.position[0]) and math.isnan(cmd.kp[0]))   # el que llegó no cambia
        self.assertEqual(len(out.encode_payload()), 60)

    def test_listas(self):
        cmd = self.comando()
        self.revisar(cmd, self.g.fill(cmd))
        out = self.g.fill(JointCommand[3]())
        self.assertEqual((out.kp, out.kd), ([20.0, 25.0, 40.0], [0.5] * 3))
        self.assertTrue(all(map(math.isnan, out.position)))

    @unittest.skipIf(np is None, "NumPy no está instalado: fill con NumPy no se revisó")
    def test_numpy(self):
        Cmd = msgs.types(numpy=True).JointCommand[3]
        cmd = Cmd.decode_payload(self.comando().encode_payload())      # arreglos de solo lectura, como llegan
        self.assertFalse(cmd.kp.flags.writeable)
        out = self.g.fill(cmd)
        self.revisar(cmd, out)
        for f in ("position", "velocity", "effort", "kp", "kd"):
            self.assertEqual(getattr(out, f).dtype, np.float32)
            self.assertTrue(getattr(out, f).flags.writeable)
        f8 = self.comando(arr=np.array)                                 # y la clase normal con arreglos
        self.revisar(f8, self.g.fill(f8))

    def test_el_mismo_tipo_de_un_agmen(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "mio.agmen"
            path.write_text("package mio\n\nmessage JointCommand {\n" + "".join(
                f"    f32[3] {f} = nan\n" for f in ("position", "velocity", "effort", "kp", "kd")) + "}\n", "utf-8")
            cmd = self.comando(agmen.load(path).JointCommand)
        self.revisar(cmd, self.g.fill(cmd))

    def test_lo_que_no_es_un_comando_de_n(self):
        for cmd, frag in ((JointCommand[2](), "llegó JointCommand[2]"), (JointState[3](), "llegó JointState[3]"),
                          (None, "llegó NoneType")):
            with self.subTest(frag), self.assertRaises(J.GainsError) as ctx:
                self.g.fill(cmd)
            self.assertIn("se esperaba un JointCommand[3] (las ganancias son de 3 articulaciones); " + frag,
                          str(ctx.exception))

    def no_llena(self, campo, valor, texto):
        cmd = JointCommand[3]()
        setattr(cmd, campo, valor)               # crear el mensaje ya revisa el largo; cambiar un campo, no
        with self.subTest(campo=campo, valor=J._short(valor)), self.assertRaises(J.GainsError) as ctx:
            self.g.fill(cmd)
        self.assertEqual(str(ctx.exception), "fill: " + texto)

    def test_campos_mal_formados(self):
        lista = "debe ser una lista o un arreglo de 3 números (uno por articulación); llegó "
        for campo in ("kp", "kd", "position", "effort"):
            self.no_llena(campo, [1.0, 2.0], f"'{campo}' debe tener 3 elementos (uno por articulación), tiene 2")
            self.no_llena(campo, None, f"'{campo}' {lista}None")
            self.no_llena(campo, 5.0, f"'{campo}' {lista}5.0")
            self.no_llena(campo, "abc", f"'{campo}' {lista}'abc'")
            self.no_llena(campo, b"abc", f"'{campo}' {lista}b'abc'")
            self.no_llena(campo, [None, 1, 2], f"{campo}[0] = None no es un número válido")
            self.no_llena(campo, [1, "2", 3], f"{campo}[1] = '2' no es un número válido")
            self.no_llena(campo, [1, 2, [3]], f"{campo}[2] = [3] no es un número válido")
            self.no_llena(campo, [1, 2, 10 ** 5000], f"{campo}[2] = un entero enorme no es un número válido")

    @unittest.skipIf(np is None, "NumPy no está instalado: los arreglos mal formados no se revisaron")
    def test_arreglos_mal_formados(self):
        for campo in ("kp", "position"):
            for forma in ((3, 1), (1, 3), (3, 3), ()):
                self.no_llena(campo, np.zeros(forma), f"'{campo}' debe ser una lista o un arreglo de 3 números (uno por "
                                                      f"articulación); llegó un arreglo de float64 de forma {forma}")
            self.no_llena(campo, np.zeros(4), f"'{campo}' debe tener 3 elementos (uno por articulación), tiene 4")
            self.no_llena(campo, np.array([None, 1, 2]), f"{campo}[0] = None no es un número válido")
            self.no_llena(campo, np.array([1j, 1, 2]), f"'{campo}' debe ser una lista o un arreglo de 3 números (uno "
                                                      f"por articulación); llegó un arreglo de complex128 de forma (3,)")
        cmd = JointCommand[3](kp=np.array([1, 2, 3]))                      # enteros: no hay NaN que cambiar
        self.assertEqual(list(self.g.fill(cmd).kp), [1, 2, 3])

    @unittest.skipIf(np is None, "NumPy no está instalado: las máscaras no se revisaron")
    def test_con_mascara_no_se_manda_nada(self):
        """np.ma: NumPy pierde la máscara al copiar, y al motor le llegaría lo que se descartó (999)."""
        m = np.ma
        for campo in ("position", "velocity", "effort", "kp", "kd"):
            for v in (m.array([5.0, 999.0, 7.0], mask=[0, 1, 0]), m.array([5, 999, 7], mask=[0, 1, 0]),
                      m.array([5.0, 999.0, 7.0], mask=[0, 1, 0], dtype="f4"), [5.0, m.masked, 7.0],
                      [5.0, m.array(999.0, mask=True), 7.0], m.array([5.0, 6.0, 7.0]),      # sin nada tapado, igual
                      np.array([5.0, m.array(999.0, mask=True), 7.0], dtype=object)):
                for cls in (JointCommand[3], msgs.types(numpy=True).JointCommand[3]):
                    cmd = cls(**{campo: v})
                    with self.subTest(campo=campo, v=repr(v)), self.assertRaises(J.GainsError) as ctx:
                        self.g.fill(cmd)
                    texto = str(ctx.exception)
                    self.assertTrue(texto.startswith(f"fill: '{campo}': llegó un arreglo con máscara (np.ma)"), texto)
                    # Lo que dice el error funciona copiado tal cual.
                    lleno = eval(texto.rsplit("va en nan: ", 1)[1], {"np": np, "arreglo": v})
                    out = self.g.fill(cls(**{campo: lleno}))
                    got = getattr(cls.decode_payload(out.encode_payload()), campo)
                    self.assertNotIn(999.0, list(got))
                    tapado = "sin nada tapado" if isinstance(v, m.MaskedArray) and not v.mask.any() else "tapado"
                    if tapado == "tapado" and campo in ("kp", "kd"):
                        self.assertEqual(list(got), [5.0, getattr(self.g, campo)[1], 7.0])
                    elif tapado == "tapado":
                        self.assertTrue(math.isnan(got[1]) and got[0] == 5.0)

    @unittest.skipIf(np is None, "NumPy no está instalado: las máscaras no se revisaron")
    def test_respaldo_con_mascara(self):
        for v in (np.ma.array([1.0, 999.0], mask=[0, 1]), np.ma.array([1.0, 2.0]), np.ma.array(999.0, mask=True),
                  [1.0, np.ma.masked], np.ma.masked):
            for args in ({"kp": v, "kd": 1}, {"kp": 1, "kd": v}):
                with self.subTest(repr(v)), self.assertRaisesRegex(J.GainsError, r"trae una máscara \(np.ma\), y una "
                                                                                r"ganancia no puede faltar"):
                    gains("/a", 2, **args)


# --- lo que agmen run le pone a cada nodo --------------------------------------------------------------------------

NODO = '[[node]]\nname = "driver"\ncmd = "python driver.py"\n'


def grupo(name="patas", n=2, **campos) -> str:
    valores = {"name": name, "command": f"/{name}/cmd", "names": [f"{name}{i}" for i in range(n)], **campos}
    return "\n[[joints]]\n" + "".join(f"{k} = {json.dumps(v)}\n" for k, v in valores.items() if v is not None)


class TestRobotToml(Caso):
    def load(self, text: str, profile=None):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "robot.toml"
            path.write_text(text, encoding="utf-8")
            return load_config(path, profile)

    def texto(self, text: str, profile=None) -> str:
        cfg = self.load(text, profile)
        todos = {n.joint_gains for n in cfg.nodes}
        self.assertEqual(len(todos), 1)
        return todos.pop()

    def test_el_nombre_es_el_mismo(self):
        self.assertEqual((run.GAINS_ENV, J.GAINS_ENV), (ENV, ENV))

    def test_los_grupos_con_command(self):
        self.assertEqual(self.texto(NODO), "-")
        self.assertEqual(self.texto(NODO + grupo(command=None, state="/patas/estado", kp=1)), "-")
        self.assertEqual(self.texto(NODO + grupo()), "/patas/cmd=2::")
        self.assertEqual(self.texto(NODO + grupo(kp=20, kd=[0.5, 0]) + grupo("brazo", 1, kd=1)),
                         "/patas/cmd=2:41a00000:3f000000,00000000;/brazo/cmd=1::3f800000")

    def test_el_mux_tambien(self):
        mux = ('\n[[mux]]\nname = "m"\noutput = "/patas/cmd"\n[[mux.input]]\nname = "ia"\ntopic = "/ia"\n'
               'priority = 1\n')
        cfg = self.load(NODO + mux + grupo(kp=1, kd=1))
        self.assertEqual({n.name: n.joint_gains for n in cfg.nodes},
                         dict.fromkeys(("m", "driver"), "/patas/cmd=2:3f800000:3f800000"))

    def test_gana_el_grupo_del_perfil_activo(self):
        t = NODO + grupo(kp=20, kd=1, profile="real") + grupo(kp=5, kd=2, profile="sim")
        self.assertEqual(self.texto(t), "/patas/cmd=2:41a00000:3f800000")
        self.assertEqual(self.texto(t, "sim"), "/patas/cmd=2:40a00000:40000000")
        self.assertEqual(self.texto(t, "replay"), "-")

    def test_no_caben_en_windows(self):
        distintas = [i / 7 for i in range(1500)]
        cabe = grupo("a", 1500, kp=distintas, kd=distintas)
        self.assertLess(len(ENV) + 1 + len(self.texto(NODO + cabe)) + 1, 32767)
        no_cabe = NODO + cabe + grupo("b", 400, kp=distintas[:400], kd=distintas[:400])
        with self.assertRaises(ConfigError) as ctx:
            self.load(no_cabe)
        for frag in ("las ganancias (kp y kd) de los [[joints]] no caben en la variable de entorno AGMEN_JOINT_GAINS",
                     "caben 32748 (el tope de Windows)", "El grupo que más ocupa es 'a'", "Usa un solo número (ej. kp = 20.0)"):
            self.assertIn(frag, str(ctx.exception))
        # En otro perfil también se dice al cargar, y en cuál.
        with self.assertRaises(ConfigError) as ctx:
            self.load(NODO + grupo("a", 1500, kp=distintas, kd=distintas, profile="sim")
                      + grupo("b", 400, kp=distintas[:400], kd=distintas[:400], profile="sim"))
        self.assertIn("en el perfil 'sim'", str(ctx.exception))
        # El tope, exacto.
        with mock.patch.object(J, "GAINS_MAX", len("/a/cmd=1::")):
            self.load(NODO + grupo("a", 1))
        with mock.patch.object(J, "GAINS_MAX", len("/a/cmd=1::") - 1), self.assertRaises(ConfigError):
            self.load(NODO + grupo("a", 1))

    def test_la_variable_en_env_avisa(self):
        nodo = NODO + f'env = {{ {ENV} = "/x=1::", OTRA = "1" }}\n'
        cfg = self.load(nodo + grupo(kp=1, kd=1))
        aviso, = cfg.warnings
        self.assertEqual(aviso, "[[node]] 'driver': env trae AGMEN_JOINT_GAINS, y no se usa: esa variable es interna, la "
                                "pone agmen run con las ganancias de [[joints]]. Quítala de env y declara kp y kd en "
                                "[[joints]]")

    def lanzado(self, joint_gains: str, **env) -> dict:
        """El entorno con el que agmen run lanza un nodo."""
        vistos = []

        def popen(*a, env, **kw):
            vistos.append(env)
            raise OSError("solo se mira el entorno")

        cfg = run.NodeConfig("n", ["x"], env=env, joint_gains=joint_gains)
        nodo = run.Node(cfg, HERE, run.LogBook(), lambda *a: None)
        with mock.patch.object(run.subprocess, "Popen", popen):
            nodo.start()
        return vistos[0]

    def test_siempre_la_fija_o_la_quita(self):
        os.environ[ENV] = "/afuera=1::"
        self.assertEqual(self.lanzado("/a=1::", **{ENV: "/env=1::"})[ENV], "/a=1::")
        self.assertEqual(self.lanzado("-", **{ENV: "/env=1::"})[ENV], "-")
        self.assertNotIn(ENV, self.lanzado("", **{ENV: "/env=1::"}))       # el agmen hub: no es un nodo del robot
        self.assertNotIn(ENV, self.lanzado(""))
        with mock.patch.object(run.os, "name", "nt"):
            self.assertTrue(run._is_gains_env("agmen_joint_gains"))
        if os.name != "nt":
            self.assertFalse(run._is_gains_env("agmen_joint_gains"))


DRIVER_PY = f'''
import sys
sys.path.insert(0, {str(HERE)!r})
from agmen.msgs import JointCommand, gains
try:
    g = gains("/patas/cmd", int(sys.argv[1]), kd=0.25)
    print("GANANCIAS", g.kp, g.kd, g.fill(JointCommand[int(sys.argv[1])]()).kp, flush=True)
except ValueError as e:
    print("ERROR", e, flush=True)
'''


class TestAgmenRun(Caso):
    """agmen run de verdad, con un nodo que imprime sus ganancias."""

    def correr(self, toml: str, listo, *args: str) -> str:
        """Lo que imprime agmen run hasta que `listo(texto)` (o 60 s); después se detiene como con Ctrl+C."""
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "driver.py").write_text(DRIVER_PY, encoding="utf-8")
            path = Path(d) / "robot.toml"
            path.write_text(toml + "\n[hub]\nenabled = false\n\n[web]\nenabled = false\n", encoding="utf-8")
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.bind(("127.0.0.1", 0))
                hub = f"127.0.0.1:{s.getsockname()[1]}"
            env = {**os.environ, "PYTHONPATH": str(HERE), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1", "AGMEN_HUB": hub,
                   ENV: "/patas/cmd=2:3f800000:3f800000"}      # la de un agmen run de afuera: no debe llegar
            kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
            p = subprocess.Popen([sys.executable, "-m", "agmen", "run", str(path), "--no-browser", *args], env=env, cwd=d,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True,
                                 encoding="utf-8", errors="replace", **kw)
            lineas: list[str] = []
            lector = threading.Thread(target=lambda: lineas.extend(iter(p.stdout.readline, "")), daemon=True)
            lector.start()
            try:
                fin = time.monotonic() + 60
                while time.monotonic() < fin and p.poll() is None and not listo("".join(lineas)):
                    time.sleep(0.05)
            finally:
                if p.poll() is None:
                    p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
                try:
                    p.wait(30)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
                lector.join(10)
                p.stdout.close()
        return "".join(lineas)

    def test_de_punta_a_punta(self):
        toml = ('[[node]]\nname = "driver"\ncmd = ["python", "driver.py", "2"]\n'
                '[[node]]\nname = "otro"\ncmd = ["python", "driver.py", "3"]\n'
                + grupo(kp=[20, 0.1], kd=0.5, profile="real") + grupo(kp=5, profile="sim"))
        ambos = lambda t: "GANANCIAS (" in t and "ERROR " in t and "[agmen] " in t  # noqa: E731
        out = self.correr(toml, ambos)
        self.assertIn("[agmen] ganancias de '/patas/cmd': kp por articulación (0.1 a 20), kd 0.5 (de [[joints]] en "
                      "robot.toml)", out)
        self.assertIn("GANANCIAS (20.0, 0.10000000149011612) (0.5, 0.5) [20.0, 0.10000000149011612]", out)
        self.assertIn("ERROR ganancias de '/patas/cmd': el número de articulaciones no coincide: este nodo usa 3 y el "
                      "[[joints]] de ese topic en robot.toml nombra 2", out)
        out = self.correr(toml, ambos, "--profile", "sim")
        self.assertIn("[agmen] ⚠ ganancias de '/patas/cmd': kp 5 (de [[joints]] en robot.toml), kd 0.25 (del driver: el "
                      "[[joints]] de ese topic no declara kd). Para que el simulador y el robot usen las mismas, declara "
                      "kd en ese [[joints]]", out)
        self.assertIn("GANANCIAS (5.0, 5.0) (0.25, 0.25) [5.0, 5.0]", out)

    def test_sin_joints_no_llega_la_de_afuera(self):
        out = self.correr('[[node]]\nname = "driver"\ncmd = ["python", "driver.py", "2"]\n',
                          lambda t: "ERROR " in t or "GANANCIAS (" in t)
        self.assertIn("ERROR ganancias de '/patas/cmd': no hay kp: ningún [[joints]] de este perfil de robot.toml tiene "
                      "command = \"/patas/cmd\", y el driver no dio respaldo para kp.", out)
        self.assertNotIn("GANANCIAS (", out)


class TestAgmenAgent(test_agent.ServerCase):
    """Un nodo con `machine` lo lanza agmen agent en la otra computadora: también recibe las ganancias."""

    def test_las_del_robot_toml_y_el_perfil_de_la_sesion(self):
        (self.dir / "driver.py").write_text(DRIVER_PY, encoding="utf-8")
        with mock.patch.dict(os.environ, {ENV: "/patas/cmd=2:3f800000:3f800000"}):   # la de afuera no debe llegar
            self.start_server(write=False)
            self.toml.write_text(
                f'[robot]\nname = "r"\n\n[[machine]]\nname = "robot"\nhost = "127.0.0.1:{self.port}"\n\n'
                f'[[node]]\nname = "motor"\ncmd = ["python", {json.dumps(str(self.dir / "driver.py"))}, "2"]\n'
                'machine = "robot"\n\n[hub]\nenabled = false\n\n[web]\nenabled = false\n'
                + grupo(kp=20, kd=0.5, profile="real") + grupo(kp=5, kd=1, profile="sim"), encoding="utf-8")
            msg = test_agent.agent.session_message(load_config(self.toml, "sim"), "robot", "sim")
            cli, ok = self.sesion(msg=msg)
            self.assertEqual(ok["op"], "sesion_ok", ok)
            self.assertTrue(cli.wait(lambda ms: any("GANANCIAS (" in m.get("linea", "") for m in ms)), cli.msgs)
        lineas = [m["linea"] for m in cli.all("log", nodo="motor")]
        self.assertIn("[agmen] ganancias de '/patas/cmd': kp 5, kd 1 (de [[joints]] en robot.toml)", lineas)
        self.assertIn("GANANCIAS (5.0, 5.0) (1.0, 1.0) [5.0, 5.0]", lineas)


if __name__ == "__main__":
    unittest.main()
