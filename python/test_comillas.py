"""Los comandos que Agmen sugiere copiar llevan las comillas que pide la terminal (agmen._shell).

    python -m unittest discover -s python -p "test_comillas.py"

Las dos reglas (Linux y macOS; Windows) se prueban como texto en cualquier sistema. Además, de ida y vuelta: el comando
se le da a la terminal de verdad (bash y sh, y zsh si está; en Windows cmd y PowerShell) y se mira qué le llega al
programa. Lo de Windows lo corre el CI.
"""

import argparse
import base64
import contextlib
import io
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from agmen import _shell
from agmen._shell import option, shell_command

IGUALES = ["robot.toml", "examples/tutorial/robot_dos.toml", "/tmp/x/robot.toml", "--play-topic", "/patas/cmd",
           "127.0.0.1:8080", "--mjcf=/tmp/robot.xml", "cañón/robot_ñandú.toml", "grabaciones/2026-12-29_10-00.mcap"]
RAROS = ["l'odo", "robot(1).toml", "robot's.toml", "a&b", "mi robot.toml", "a;b", "a|b", "a<b>c", "a^b", "x=1,2", "@lista",
         "#uno", "*", "a?b", "[a]{b,c}", "~/robot.toml", "a!b", "‘raras’ comillas", "sangría\u00a0dura", "=ls",
         "a=~/x", "a=b:~/x"]
SOLO_POWERSHELL = ["$HOME x", "$HOME", "$(whoami)", "a`b", "100%", "%PATH%", "l'odo $HOME", "‘a’ $b", "“a” b"]
EN_WINDOWS_NO = ['a"b', '"', "a\nb", "a\r\nb", "a\tb"]       # nadie los puede escribir ahí para un programa
MUESTRA = "import json, sys\nprint(json.dumps(sys.argv[1:]))\n"
NOTA = " (cópialo en PowerShell, no en cmd)"


class TestReglas(unittest.TestCase):
    def test_lo_que_no_necesita_comillas_queda_igual(self):
        for windows in (False, True):
            for elsewhere in (False, True):
                self.assertEqual(shell_command("agmen", "run", *IGUALES, windows=windows, elsewhere=elsewhere),
                                 " ".join(["agmen", "run", *IGUALES]))
        ruta = r"C:\Users\RUNNER~1\AppData\Local\Temp\robot.toml"      # así es la carpeta temporal en Windows
        self.assertEqual(shell_command("agmen", "run", ruta, windows=True), f"agmen run {ruta}")

    def test_linux_y_macos(self):
        for texto, espera in (("l'odo", "'l'\"'\"'odo'"), ("robot(1).toml", "'robot(1).toml'"), ("$HOME x", "'$HOME x'"),
                              ("a&b", "'a&b'"), (r"a\b", r"'a\b'"), ("", "''"), ("~/x", "'~/x'"), ("a\nb", "'a\nb'"),
                              ("=ls", "'=ls'"), ("a=~/x", "'a=~/x'"), ("='x", "'='\"'\"'x'"), ("a=b", "a=b")):
            self.assertEqual(shell_command("agmen", texto, windows=False), f"agmen {espera}")

    def test_windows_vale_en_cmd_y_en_powershell(self):
        for texto in RAROS:
            self.assertEqual(shell_command("agmen", texto, windows=True), f'agmen "{texto}"')
        self.assertEqual(shell_command("agmen", "", windows=True), 'agmen ""')
        self.assertEqual(shell_command("agmen", "C:\\mi robot\\", windows=True), 'agmen "C:\\mi robot\\\\"')
        self.assertEqual(shell_command("agmen", "C:\\mi robot\\x.toml", windows=True), 'agmen "C:\\mi robot\\x.toml"')

    def test_windows_lo_que_no_vale_en_los_dos_sale_para_powershell_y_lo_dice(self):
        for texto in [*SOLO_POWERSHELL, "a„b"]:
            sale = shell_command("agmen", "run", texto, "--sim", windows=True)
            doble = re.sub("(['‘’‚‛])", r"\1\1", texto)
            self.assertEqual(sale, f"agmen run '{doble}' --sim{NOTA}")

    def test_windows_lo_que_no_tiene_forma_se_dice(self):
        for texto in EN_WINDOWS_NO:
            sale = shell_command("agmen", "run", "mi robot.toml", *option("--skip", texto), windows=True)
            self.assertEqual(sale, f"agmen run … (no te doy el comando entero: {texto!r} lleva comillas dobles, un salto "
                                   "de línea u otro carácter de control, y en Windows no se puede escribir en la terminal; "
                                   "cámbiale el nombre)")
            self.assertNotIn("\n", sale)

    def test_un_guion_al_principio(self):
        self.assertEqual(option("--skip", "motor"), ["--skip", "motor"])
        self.assertEqual(option("--skip", "-x"), ["--skip=-x"])
        for windows in (False, True):
            self.assertEqual(shell_command("agmen", *option("--skip", "-x"), windows=windows), "agmen --skip=-x")
            self.assertEqual(shell_command("agmen", "--skip=-x.y", "-o", "a-b.c", windows=windows),
                             "agmen --skip=-x.y -o a-b.c")
        for texto in ("-x.toml", "-a-b.toml", "-x:1"):          # PowerShell los parte: -x y .toml
            self.assertEqual(shell_command("agmen", texto, windows=True), f'agmen "{texto}"')
        self.assertEqual(shell_command("agmen", "-x.toml", windows=False), "agmen -x.toml")

    def test_en_otra_computadora_vale_en_todos_si_se_puede(self):
        for windows in (False, True):
            for texto in ("mi robot.toml", "l'odo", "a&b", "robot(1).toml"):
                self.assertEqual(shell_command("agmen", texto, windows=windows, elsewhere=True), f'agmen "{texto}"')
            # si no se puede, el de este sistema
            for texto in ("$HOME x", "a`b", "%PATH%", "a b!", r"a \b", 'a"b', "a\nb"):
                self.assertEqual(shell_command("agmen", texto, windows=windows, elsewhere=True),
                                 shell_command("agmen", texto, windows=windows))

    def test_sin_decir_el_sistema_usa_el_de_esta_computadora(self):
        for nombre in ("nt", "posix"):
            with mock.patch.object(_shell, "os", mock.Mock()) as falso:
                falso.name = nombre
                self.assertEqual(shell_command("agmen", "l'odo"), shell_command("agmen", "l'odo", windows=nombre == "nt"))


class TestIdaYVuelta(unittest.TestCase):
    """El comando, a la terminal de verdad: al programa le llega cada parte como era."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = Path(d.name)
        self.programa = self.dir / "l'odo & (1).py"
        self.programa.write_text(MUESTRA, encoding="utf-8")
        for nombre in ("a.toml", "axb"):          # para que * y a?b tengan con qué expandirse
            (self.dir / nombre).write_text("", encoding="utf-8")

    def correr(self, orden, partes, **kw):
        p = subprocess.run(orden, cwd=self.dir, capture_output=True, timeout=60, **kw)
        salida = p.stdout.decode("ascii", "replace")
        self.assertEqual(p.returncode, 0, (orden, salida, p.stderr))
        self.assertEqual(json.loads(salida), partes, orden)

    @unittest.skipIf(os.name == "nt", "las terminales de Linux y macOS")
    def test_bash_sh_y_zsh(self):
        partes = [*IGUALES, *RAROS, *SOLO_POWERSHELL, *EN_WINDOWS_NO, "C:\\mi robot\\", "", "-x.toml", "--skip=-x"]
        orden = shell_command(sys.executable, str(self.programa), *partes)
        otra = [p for p in partes if not re.search(r'[$`%"“”„!\\\0-\x1f]', p)]        # lo que se copia en otra computadora
        vistas = 0
        for terminal in filter(None, map(shutil.which, ("bash", "sh", "zsh"))):
            with self.subTest(terminal=terminal):
                self.correr([terminal, "-c", orden], partes)
                self.correr([terminal, "-c", shell_command(sys.executable, str(self.programa), *otra, elsewhere=True)], otra)
                for parte in partes:                   # y una por una, por si una comilla de una tapa la falta en otra
                    self.correr([terminal, "-c", shell_command(sys.executable, str(self.programa), parte)], [parte])
                vistas += 1
        self.assertGreater(vistas, 0, "no hay ni sh")

    @unittest.skipUnless(os.name == "nt", "cmd solo existe en Windows")
    def test_cmd(self):
        partes = [*IGUALES, *RAROS, "C:\\mi robot\\", "-x.toml", "--skip=-x"]
        for grupo in (partes, *([p] for p in partes)):
            orden = shell_command(sys.executable, str(self.programa), *grupo)
            self.assertNotIn(NOTA, orden)
            self.correr(f'cmd /d /s /c "{orden}"', grupo)         # /s: cmd quita solo las comillas de afuera

    @unittest.skipUnless(os.name == "nt", "Windows PowerShell solo existe en Windows")
    def test_powershell(self):
        # Sin EN_WINDOWS_NO: PowerShell 5.1, el que trae Windows, le quita las " a lo que le pasa a un programa, y para eso
        # shell_command() no da un comando (test_windows_lo_que_no_tiene_forma_se_dice).
        partes = [*IGUALES, *RAROS, *SOLO_POWERSHELL, "C:\\mi robot\\", "-x.toml", "--skip=-x"]
        for grupo in (partes, RAROS, SOLO_POWERSHELL):
            orden = shell_command(sys.executable, str(self.programa), *grupo).removesuffix(NOTA)
            codigo = base64.b64encode(f"& {orden}\nexit $LASTEXITCODE".encode("utf-16-le")).decode()
            self.correr(["powershell", "-NoProfile", "-NonInteractive", "-EncodedCommand", codigo], grupo)


class TestMensajes(unittest.TestCase):
    """Cada mensaje que sugiere un comando con un dato lo arma con shell_command()."""

    RARO = "l'odo & (1)"

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = Path(d.name)

    def errores(self, que, *args):
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(err):
            codigo = que(*args)
        return codigo, err.getvalue()

    def test_el_perfil_replay_sin_play(self):
        from agmen.cli import main

        toml = self.dir / f"{self.RARO}.toml"
        toml.write_text('[robot]\nname = "r"\n\n[[node]]\nname = "motor"\ncmd = "./motor"\nprofile = ["real", "replay"]\n',
                        encoding="utf-8")
        codigo, texto = self.errores(main, ["run", str(toml), "--profile", "replay"])
        self.assertEqual(codigo, 2)
        self.assertIn(f"es el de --play: {shell_command('agmen', 'run', str(toml), '--play', 'ARCHIVO.mcap')}\n", texto)

    def test_el_agente_no_contesta(self):
        from agmen import agent
        from agmen.run import load_config

        toml = self.dir / f"{self.RARO}.toml"
        with socket.socket() as s:                 # un puerto que nadie atiende
            s.bind(("127.0.0.1", 0))
            puerto = s.getsockname()[1]
        toml.write_text(f'[robot]\nname = "r"\n\n[[machine]]\nname = "robot"\nhost = "127.0.0.1:{puerto}"\n\n[[node]]\n'
                        'name = "motor"\ncmd = "./motor"\nmachine = "robot"\n', encoding="utf-8")
        link = agent.AgentLink(load_config(toml).machines[0], toml_hint=str(toml))
        with self.assertRaises(agent.LinkError) as ctx:
            link.open("aaaa-bbbb-cccc", "")
        self.assertEqual(ctx.exception.code, "rechazada")
        self.assertTrue(str(ctx.exception).endswith(
            f"En robot: {shell_command('agmen', 'agent', str(toml), elsewhere=True)}"), ctx.exception)

    def test_los_marcos_del_archivo(self):
        """Con su carpeta: se copia desde donde se corrió, no desde donde está el archivo."""
        from agmen.frames_config import _Tree
        from agmen.run import load_config

        toml = Path(os.path.realpath(self.dir)) / "carpeta" / f"{self.RARO}.toml"
        toml.parent.mkdir()
        toml.write_text('[robot]\nname = "r"\nmodel = "m.urdf"\n\n[[node]]\nname = "motor"\ncmd = "./motor"\n', encoding="utf-8")
        (toml.parent / "m.urdf").write_text("<robot><link name='base'/>" + "".join(
            f"<link name='b{i}'/><joint name='j{i}' type='planar'><parent link='base'/><child link='b{i}'/></joint>"
            for i in range(30)) + "</robot>", encoding="utf-8")
        antes = os.getcwd()
        self.addCleanup(os.chdir, antes)
        os.chdir(toml.parent.parent)
        aviso = load_config(toml).warnings[-1]
        os.chdir(antes)
        self.assertTrue(aviso.endswith(
            f"Todos: {shell_command('agmen', 'frame', 'list', os.path.join('carpeta', toml.name))}"), aviso)
        for perfil, resto in (("sim", ["--profile", "sim"]), ("-x", ["--profile=-x"])):
            arbol = mock.Mock(places=mock.Mock(path="robot.toml"), profile=perfil)
            self.assertEqual(_Tree.command.fget(arbol), shell_command("agmen", "frame", "list", "robot.toml", *resto))

    def test_olvidar_la_clave(self):
        from agmen import cli

        for nombre, resto in (("robot", ["--forget-key", "robot"]), ("-x", ["--forget-key=-x"])):
            link = mock.Mock(toml_hint=f"{self.RARO}.toml")
            link.name = nombre
            self.assertIn(f"bórrala con {shell_command('agmen', 'run', link.toml_hint, *resto)} y vuelve",
                          cli._key_hint(link, "guardada", "clave"))
            self.assertIn(f"en la terminal de {nombre}", cli._key_hint(link, "escrita", "clave"))
            self.assertEqual(cli._key_hint(link, "guardada", "otro"), "")

    def test_las_opciones_que_se_conservan(self):
        from agmen import cli

        args = argparse.Namespace(profile="-x", http=None, skip=["motor", "-x"], record=True, no_web=False, no_browser=False,
                                  red=False, no_net_check=False)
        self.assertEqual(cli._other_options(args), ["--profile=-x", "--skip", "motor", "--skip=-x", "--record"])

    def test_el_modelo(self):
        from agmen import model

        xacro = self.dir / f"{self.RARO}.xacro"
        xacro.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"/>', encoding="utf-8")
        with self.assertRaises(model.ModelError) as ctx:
            model.load_model(xacro)
        self.assertIn(f"Conviértelo con: {shell_command('xacro', str(xacro), '-o', str(xacro.with_suffix('.urdf')))}   (viene",
                      str(ctx.exception))
        try:
            import mujoco  # noqa: F401
        except ImportError:
            self.skipTest("falta MuJoCo para el otro mensaje del modelo: pip install \"agmen[sim]\"")
        malo = self.dir / f"{self.RARO}.xml"
        malo.write_text('<mujoco><worldbody><body name="a"><joint type="nada"/></body></worldbody></mujoco>',
                        encoding="utf-8")
        with self.assertRaises(model.ModelError) as ctx:
            model.load_model(malo)
        self.assertIn(f"abra con: {shell_command('python', '-m', 'mujoco.viewer', f'--mjcf={malo}')}", str(ctx.exception))

    def test_gen_desactualizado(self):
        from agmen import gen
        from agmen.cli import main

        esquema = self.dir / f"{self.RARO}.agmen"
        esquema.write_text("package prueba\n\nstruct Uno {\n  f32 x\n}\n", encoding="utf-8")
        codigo, texto = self.errores(gen.main, argparse.Namespace(archivos=[str(esquema)], cpp=str(self.dir), python=None,
                                                                  check=False, check_files=True))
        self.assertEqual(codigo, 1, texto)
        self.assertIn(f"(corre {shell_command('agmen', 'gen', str(esquema), '--cpp', str(self.dir))} para regenerarlo)", texto)
        with contextlib.redirect_stdout(io.StringIO()):                 # y ese comando sí lo regenera
            self.assertEqual(main(["gen", str(esquema), "--cpp", str(self.dir)]), 0)
        self.assertEqual(self.errores(main, ["gen", str(esquema), "--cpp", str(self.dir), "--check-files"])[0], 0)

    def test_una_grabacion_sin_indice(self):
        from agmen import _mcap, record

        ruta = self.dir / f"{self.RARO}.mcap"
        w = _mcap.Writer(str(ruta), profile="agmen")
        w.close()
        entero = ruta.read_bytes()
        ruta.write_bytes(entero[:len(entero) // 2])
        codigo, texto = self.errores(record.cmd_info, argparse.Namespace(archivo=str(ruta), reparar=False))
        self.assertEqual(codigo, 0, texto)
        self.assertIn(f"arreglarlo en una copia: {shell_command('agmen', 'info', '--reparar', str(ruta))}\n", texto)

    def test_solo_lo_demas_de_la_grabacion(self):
        """El comando que sale al no coincidir las articulaciones, a bash de verdad."""
        from test_frames_publicar import MINIMO, TABLAS, grabacion

        from agmen import frames_tree
        from agmen.cli import main
        from agmen.run import load_config

        toml, mcap = self.dir / f"{self.RARO}.toml", self.dir / "robot's (2) $HOME.mcap"
        toml.write_text(MINIMO + TABLAS[2].replace('"cadera", "rodilla"', '"rodilla", "cadera"'), encoding="utf-8")
        grabacion(str(mcap), frames_tree.frame_tree(load_config(toml)))
        toml.write_text(MINIMO + TABLAS[2], encoding="utf-8")
        codigo, texto = self.errores(main, ["run", str(toml), "--skip", "motor", "--play", str(mcap)])
        self.assertEqual(codigo, 2, texto)
        orden = texto.split("con los marcos de robot.toml: ")[1].splitlines()[0]
        partes = ["agmen", "run", str(toml), "--skip", "motor", "--play", str(mcap), "--play-topic", "/imu"]
        self.assertEqual(orden, shell_command(*partes))
        if os.name != "nt" and shutil.which("bash"):
            p = subprocess.run(["bash", "-c", f"agmen() {{ printf '%s\\0' agmen \"$@\"; }}\n{orden}"], capture_output=True,
                               text=True, timeout=60)
            self.assertEqual(p.stdout.split("\0")[:-1], partes, p.stderr)

    def test_ningun_comando_se_arma_a_mano(self):
        """Un comando con un dato metido en el texto (agmen run {archivo}) no lleva comillas: va con shell_command()."""
        a_mano = re.compile(r"agmen (?:run|agent|web|info|gen|record|play|echo|frame \w+|topic \w+|node \w+)"
                            r"(?: --?[a-z-]+| [\w-]+\.toml)* \{[^}]*\}")
        valen = {"agmen topic hz {args.topic}"}                      # "# agmen topic hz /imu · …" es un título
        vistos = set()
        for archivo in sorted((Path(_shell.__file__).parent).rglob("*.py")):
            texto = archivo.read_text(encoding="utf-8")
            vistos |= {(archivo.name, m) for m in a_mano.findall(texto) if m not in valen}
        self.assertEqual(vistos, set())


if __name__ == "__main__":
    unittest.main()
