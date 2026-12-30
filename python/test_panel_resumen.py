"""El inspector del panel con mensajes grandes (RFC 0013 §3.5 y §7, bloque 5): un resumen, y no los megas.

    python -m unittest discover -s python
"""

import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from agmen import Tensor, msgs, wire
from agmen.panel import foxglove as fox
from agmen.panel import summaries
from test_foxglove_grandes import PLAN, camino, laser, mapa, nube, tf
from test_web import PanelCase

try:
    import numpy as np
except ImportError:
    np = None

CAMPO, TIPO = msgs.PackedElementField, msgs.NumericType


def renglones(msg) -> dict:
    """{nombre: texto}, y que todo sea texto que cabe en un renglón."""
    out = summaries.lines(type(msg).SCHEMA_ID, wire.parse(wire.encode(msg, 1, topic="/x"))[1])
    for nivel, nombre, texto in out:
        assert type(nivel) is int and type(nombre) is type(texto) is str and len(texto) <= 400, (nivel, nombre, texto)
    return {n: t for _, n, t in out}


class TestRenglones(unittest.TestCase):
    def test_laser(self):
        r = renglones(laser([1.0, math.inf, -math.inf, math.nan, 0.5], intensities=[1, 2, 3, 4, 9]))
        self.assertEqual({k: r[k] for k in ("ranges", "con distancia", "sin eco (+inf)", "demasiado cerca (-inf)",
                                            "lectura mala (NaN)", "lo más cerca", "lo más lejos", "intensities")},
                         {"ranges": "5 rayos", "con distancia": "2", "sin eco (+inf)": "1", "demasiado cerca (-inf)": "1",
                          "lectura mala (NaN)": "1", "lo más cerca": "0.5 m, a 1 rad (57.3°)",
                          "lo más lejos": "1 m, a -1 rad (-57.3°)", "intensities": "5 · de 1 a 9"})
        self.assertEqual(renglones(laser([]))["con distancia"], "0")
        self.assertEqual(renglones(laser([1.0]))["ranges"], "1 rayo")
        self.assertIn("debe haber una por rayo", renglones(laser([1.0, 2.0], intensities=[1.0]))["⚠"])

    @unittest.skipUnless(np, "necesita NumPy")
    def test_nube(self):
        r = renglones(nube(2000))
        self.assertEqual((r["puntos"], r["con posición"], r["data"]), ("2 000 de 12 bytes", "1 999", "24 000 bytes"))
        self.assertEqual((r["fields"], r["x"], r["z"]), ("3 campos", "FLOAT32 · byte 0 · de 0 a 1999",
                                                         "FLOAT32 · byte 8 · de 0 a 0 · 1 NaN o infinito"))
        self.assertEqual(renglones(nube(0))["x"], "FLOAT32 · byte 0 · vacío")

    @unittest.skipUnless(np, "necesita NumPy")
    def test_mapa(self):
        r = renglones(mapa())
        self.assertEqual({k: r[k] for k in ("celdas", "mide", "occupancy", "libres (0)", "ocupadas (100)", "no se sabe (-1)",
                                            "en medio")},
                         {"celdas": "2 renglones × 3 columnas", "mide": "0.15 × 0.1 m", "occupancy": "INT8 · byte 0 · de -1 a 100",
                          "libres (0)": "2", "ocupadas (100)": "2", "no se sabe (-1)": "2", "en medio": "0"})
        alturas = mapa(fields=[CAMPO("altura", 0, TIPO.FLOAT16)], cell_stride=2, row_stride=6,
                       data=struct.pack("<6e", 0, 1, 2, 3, math.nan, -4))
        r = renglones(alturas)
        self.assertEqual(r["altura"], "FLOAT16 · byte 0 · de -4 a 3 · 1 NaN o infinito")
        self.assertNotIn("libres (0)", r)

    def test_sin_numpy_dice_lo_que_puede(self):
        with mock.patch.object(summaries, "_numpy", lambda: None):
            r = renglones(nube(2000))
            self.assertEqual((r["puntos"], r["x"]), ("2 000 de 12 bytes", "FLOAT32 · byte 0"))
            self.assertIn("pip install numpy", r["mínimo y máximo"])
            self.assertEqual(renglones(mapa())["celdas"], "2 renglones × 3 columnas")
            self.assertEqual(renglones(laser())["ranges"], "5 rayos")

    def test_camino_marcos_y_trayectoria(self):
        r = renglones(camino(101))
        self.assertEqual((r["poses"], r["largo del camino"], r["x"]), ("101 poses", "100 m", "de 0 a 100"))
        self.assertEqual(renglones(camino(0))["poses"], "0 poses")
        r = renglones(tf(*(("odom", f"m{k}") for k in range(40))))
        self.assertEqual((r["transforms"], r["odom → m0"], r["…"]), ("40 marcos", "x 1 · y 2 · z 3", "y 28 más"))
        r = renglones(PLAN)
        self.assertEqual((r["joints"], r["instantes"], r["positions"], r["velocities"]),
                         ("brazo", "2", "2 × 2 · de 0 a 3 · 1 NaN o infinito", "vacío"))
        self.assertIn("positions", r["⚠"], "quien mueve el robot la rechazaría: aquí se ve por qué")
        buena = msgs.JointTrajectory(joints="brazo", time_from_start=[0, 10**9], positions=Tensor((2, 1), [0.0, 1.0]))
        self.assertNotIn("⚠", renglones(buena))

    def test_un_mensaje_que_no_cuadra_se_dice(self):
        malos = [nube(data=bytes(13)), nube(point_stride=0), nube(fields=[]), nube(fields=[CAMPO("x", 99, TIPO.FLOAT32)]),
                 nube(fields=[CAMPO("x" * 5000, 0, TIPO.UNKNOWN)]), mapa(row_stride=0), mapa(cell_size=msgs.Vector2(0, 1)),
                 mapa(column_count=2**32 - 1)]
        for m in malos:
            self.assertIn("⚠", renglones(m), m)
            with mock.patch.object(summaries, "_numpy", lambda: None):
                self.assertIn("⚠", renglones(m), m)
        self.assertIn("⚠", dict((n, t) for _, n, t in summaries.lines(msgs.Grid.SCHEMA_ID, b"basura")))

    def test_los_nombres_de_la_red_van_cortos_y_sin_invisibles(self):
        r = renglones(nube(frame_id="\x1b[31m" + "x" * 500))
        self.assertLess(len(r["frame_id"]), 70)
        self.assertNotIn("\x1b", r["frame_id"])


class TestSinCargarDeMas(unittest.TestCase):
    def test_los_ids_escritos_son_los_de_agmen_msgs(self):
        self.assertEqual(summaries.BIG_SCHEMAS, {n: getattr(msgs, n).SCHEMA_ID for n in summaries.BIG_SCHEMAS})
        tipos = fox.SCHEMAS["foxglove.PointCloud"]["properties"]["fields"]["items"]["properties"]["type"]["oneOf"]
        self.assertEqual([(t["title"], t["const"]) for t in tipos], [(n.name, int(n)) for n in TIPO])

    def test_el_panel_arranca_sin_los_mensajes_ni_los_marcos(self):
        code = ("import sys, agmen.panel.server\n"
                "print([m for m in ('frames_config', 'frames_math', 'frames_tree', 'msgs') if 'agmen.' + m in sys.modules])")
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60,
                             env={**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parent)})
        self.assertEqual((out.stdout, out.stderr), ("[]\n", ""))


class TestPorLaRed(PanelCase):
    def juntar(self, c, segundos):
        """Lo que le llega a un navegador, sin los anuncios ni el estado: (paquetes, resúmenes)."""
        paquetes, resumenes, fin = [], [], time.monotonic() + segundos
        c.sock.settimeout(None)
        lector = threading.Thread(target=lambda: [
            (paquetes if isinstance(m, bytes) else resumenes).append(m) for m in iter(c.recv, None)
            if (wire.parse(m)[0].encoding != wire.ENC_SCHEMA if isinstance(m, bytes) else '"op": "summary"' in m)], daemon=True)
        lector.start()
        while time.monotonic() < fin:
            time.sleep(0.01)
        return paquetes, [json.loads(r) for r in resumenes]

    def test_quien_pide_resumen_no_recibe_los_megas(self):
        pub = self.pub(msgs.PointCloud, "/nube")
        chica = self.pub(msgs.Pose, "/pose")
        con, sin = self.connect(), self.connect()
        con.send_text(json.dumps({"op": "subscribe", "topic": "/nube", "max_hz": 30, "summary": True}))
        con.send_text(json.dumps({"op": "subscribe", "topic": "/pose", "max_hz": 0, "summary": True}))
        sin.send_text(json.dumps({"op": "subscribe", "topic": "/nube", "max_hz": 0}))
        time.sleep(0.3)
        parar = threading.Event()

        def robot():
            m = nube(50_000)
            while not parar.wait(0.02):
                pub.publish(m)
                chica.publish(msgs.Pose())
        hilo = threading.Thread(target=robot, daemon=True)
        hilo.start()
        try:
            paquetes, resumenes = self.juntar(con, 2.0)
            enteros, ninguno = self.juntar(sin, 0.5)
        finally:
            parar.set()
            hilo.join()
        self.assertTrue(4 <= len(resumenes) <= 13, len(resumenes))              # 5 por segundo, como mucho
        self.assertTrue(all(len(p) < 1000 for p in paquetes), "de la nube, ni un byte")
        self.assertGreater(len(paquetes), 20, "un mensaje chico va como siempre")
        self.assertTrue(enteros and all(len(p) > 600_000 for p in enteros), "quien no lo pide, igual que antes")
        self.assertEqual(ninguno, [])
        r = resumenes[-1]
        self.assertEqual((r["topic"], r["type"], r["schema"]), ("/nube", "PointCloud", msgs.PointCloud.LAYOUT.text))
        self.assertGreater(r["bytes"], 600_000)
        self.assertRegex(r["source"], r"^0x[0-9a-f]{16}$")
        self.assertIn([0, "puntos", "50 000 de 12 bytes"], r["lines"])
        self.assertLess(len(json.dumps(r)), 2000)

    def test_solo_si_alguien_lo_pide_y_el_hilo_se_acaba(self):
        pub = self.pub(msgs.PointCloud, "/nube")
        resumen = self.panel.bridge.summaries
        c = self.connect()
        with mock.patch.object(summaries, "lines", side_effect=AssertionError("nadie lo pidió")):
            c.send_text('{"op": "subscribe", "topic": "*", "max_hz": 0}')
            time.sleep(0.2)
            pub.publish(nube())
            time.sleep(0.2)
            self.assertIsNone(resumen.thread)
        with mock.patch.object(summaries, "IDLE_S", 0.1):
            c.send_text('{"op": "subscribe", "topic": "*", "max_hz": 0, "summary": true}')
            time.sleep(0.2)
            pub.publish(nube())
            m = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and '"summary"' in m))
            self.assertEqual(m["topic"], "/nube")
            time.sleep(0.5)
            self.assertIsNone(resumen.thread)

    def test_un_error_al_resumir_se_dice_y_sigue(self):
        pub = self.pub(msgs.PointCloud, "/nube")
        c = self.connect()
        c.send_text('{"op": "subscribe", "topic": "/nube", "summary": true}')
        time.sleep(0.2)
        with mock.patch.object(summaries, "lines", side_effect=KeyError("ups")):
            pub.publish(nube())
            m = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and '"summary"' in m))
        self.assertEqual(m["lines"], [[0, "⚠", "no pude resumirlo: KeyError: 'ups'"]])
        time.sleep(0.3)
        pub.publish(nube())
        m = json.loads(self.recv_until(c, lambda m: isinstance(m, str) and '"summary"' in m))
        self.assertIn([0, "fields", "3 campos"], m["lines"])

    def test_se_resume_sin_el_candado(self):
        pub = self.pub(msgs.PointCloud, "/nube")
        c, tomado, de_verdad = self.connect(), [], summaries.lines
        c.send_text('{"op": "subscribe", "topic": "/nube", "summary": true}')
        time.sleep(0.2)
        with mock.patch.object(summaries, "lines",
                               lambda *a: tomado.append(threading.current_thread().name) or de_verdad(*a)):
            pub.publish(nube())
            self.recv_until(c, lambda m: isinstance(m, str) and '"summary"' in m)
        self.assertEqual(tomado, ["panel-resumenes"], "nunca en el hilo que recibe")


class TestHilo(unittest.TestCase):
    ENV = wire.Envelope(schema_id=msgs.PointCloud.SCHEMA_ID, source_id=7, topic_id=1)

    def test_descansa(self):
        """Una nube de un millón de puntos tarda; el hilo no pasa de una quinta parte de un núcleo. Con un reloj de mentira:
        solo se usa perf_counter, porque monotonic avanza a saltos en Windows y el descanso saldría corto."""
        s, ahora, descansos, listo = summaries.Summaries(threading.Lock()), [100.0], [], threading.Event()
        reloj = mock.Mock(spec=["perf_counter", "sleep"], perf_counter=lambda: ahora[0],
                          sleep=lambda t: (descansos.append(t), listo.set()))

        def lento(*_):
            ahora[0] += 0.05
            return "{}"
        with mock.patch.object(summaries, "summary", lento), mock.patch.object(summaries, "time", reloj), \
                mock.patch.object(summaries, "IDLE_S", 0.05):
            for _ in range(3):
                listo.clear()
                with s.lock:
                    s.put_locked("/nube", None, self.ENV, b"", [])
                self.assertTrue(listo.wait(5))
            fin = time.monotonic() + 5
            while s.thread is not None and time.monotonic() < fin:
                time.sleep(0.01)
        self.assertEqual([round(d, 6) for d in descansos], [0.2] * 3)

    def test_el_que_ya_esperaba_recibe_el_mas_nuevo(self):
        """A dos navegadores les toca en momentos distintos: el segundo no le quita el suyo al primero."""
        s = summaries.Summaries(threading.Lock())
        s.thread = threading.current_thread()          # que no arranque: aquí se mira lo que guarda
        ana, beto = object(), object()
        for payload, sockets in ((b"1", [ana]), (b"2", [beto]), (b"3", [beto])):
            s.put_locked("/nube", None, self.ENV, payload, sockets)
        ((_, _, _, payload, sockets),) = s.waiting.values()
        self.assertEqual((payload, sockets), (b"3", [beto, ana]))


@unittest.skipUnless(shutil.which("node"), "necesita Node")
class TestPagina(unittest.TestCase):
    """El JavaScript del panel que enseña el resumen, con un DOM de mentira."""

    def test_los_renglones_van_como_texto(self):
        html = (Path(summaries.__file__).with_name("index.html")).read_text(encoding="utf-8")
        script = html[html.index("function renderInspector(force)"):html.index("setInterval(renderInspector")]
        utiles = html[html.index("function esc(t)"):].splitlines()[0]
        mensaje = json.loads(summaries.summary("/nube", msgs.PointCloud.LAYOUT, wire.Envelope(
            schema_id=msgs.PointCloud.SCHEMA_ID, source_id=7, seq=2**60 + 1, t_data=5),
            wire.parse(wire.encode(nube(frame_id="<img src=x>"), 1, topic="/nube"))[1]))
        js = f"""
{utiles}
const box = {{}}, $ = (id) => id === "insp" ? box : {{ checked: false }};
const focus = "/nube", tstate = {{ "/nube": {{ last: {{ sum: {json.dumps(mensaje)} }} }} }};
const fmtTime = (ns) => typeof ns === "bigint" ? "hora" : "MAL", fmtBytes = (n) => n + " B", rec = null;
{script}
renderInspector();
process.stdout.write(JSON.stringify(box.innerHTML));"""
        r = subprocess.run(["node", "-e", js], capture_output=True, text=True, encoding="utf-8", timeout=30)
        self.assertEqual(r.returncode, 0, r.stderr)
        got = json.loads(r.stdout)
        self.assertNotIn("<img", got)
        for texto in ("&lt;img src=x&gt;", "PointCloud · seq 1152921504606846977 · emisor 0x0000000000000007 · hora", ">fields<",
                      '<span class="f">  position</span>'):
            self.assertIn(texto, got)

    def js(self, desde: str, hasta: str, prueba: str, antes: str = ""):
        """Corre un pedazo de la página, y después `prueba`, que escribe su resultado con out(…)."""
        html = (Path(summaries.__file__).with_name("index.html")).read_text(encoding="utf-8")
        r = subprocess.run(["node", "-e", antes + html[html.index(desde):html.index(hasta)]
                            + "\nfunction out(x) { process.stdout.write(JSON.stringify(x)); process.exit(0); }\n" + prueba],
                           capture_output=True, text=True, encoding="utf-8", timeout=30)
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    def test_la_pagina_pide_el_resumen_y_la_camara_no(self):
        pide = self.js("function subscribe(t)", "function resubscribe()", """
const mandado = [], liveSend = (m) => mandado.push(m), rateFor = () => 30, slowNote = { "/nube": "tu red" };
subscribe("/nube"); out([slowNote, ...mandado]);""")
        self.assertEqual(pide, [{}, {"op": "subscribe", "topic": "/nube", "max_hz": 30, "summary": True}])

    ATRASO = ("const LATE_MS", "// ---------- nodos ----------")
    FALSA = """
const caja = { style: {} }, $ = () => caja, selected = new Set(["/camara"]), ts = { cam: { meta: {} } }, T = () => ts;
let connected = true, rec = null;
"""

    def test_cuanto_va_atrasado(self):
        got = self.js(*self.ATRASO, """
out([[{ at: 0, ms: 0 }, 9e9], [{ at: 100, ms: 700 }, 200], [{ at: 100, ms: 700 }, 4600]].map((x) => lateNow(...x)));""")
        self.assertEqual(got, [0, 700, 4000], "lo que dice el panel, o lo que lleva callado")

    def test_al_reconectar_y_al_volver_la_imagen_se_quita_el_letrero(self):
        got = self.js("let ws = null", "// ---------- nodos ----------", """
const caja = { style: {}, classList: { toggle() {} } }, $ = () => caja, selected = new Set(["/camara"]), T = () => ({});
const location = { search: "", protocol: "http:", host: "x" }, allStop = () => 0;
const resubscribe = () => 0, onState = () => 0, clearTimeout = () => 0;
let rec = null, llega; class WebSocket { constructor() { llega = this; } }
connect(); llega.onopen();
llega.onmessage({ data: '{"op":"state","late_ms":2300}' });
llega.onmessage({ data: '{"op":"error","topic":"/camara","msg":"tu red no alcanza"}' });
const r = [caja.textContent];
llega.onclose(); r.push(caja.style.display); connect(); llega.onopen(); showLate(); r.push(caja.style.display); out(r);""".replace(
            "const caja", "var caja"), antes="var toast = () => 0, setTimeout = () => 0, Agmen = { Decoder: class {} };\n")
        self.assertRegex(got[0], r"(?s)^⚠ Lo que ves va atrasado 2\.3 s.*\n⚠ tu red no alcanza$")
        self.assertEqual(got[1:], ["none", "none"])
        got = self.js("function handleData(m, srcNow)", "// ---------- cámara: Imagen", """
var slowNote = { "/camara": "x", "/otra": "y" }, selected = new Set(["/camara", "/otra"]), T = () => ({}), follow = () => false;
var Agmen = { hex64: () => "" };
handleData({ topic: "/camara", env: {} }, 0); out(slowNote);""")
        self.assertEqual(got, {"/otra": "y"})

    def test_dice_que_va_atrasado_y_que_imagen_se_detuvo(self):
        got = self.js(*self.ATRASO, self.FALSA + """
const r = [], ve = () => { showLate(); r.push([caja.style.display, caja.textContent]); };
late = { at: performance.now(), ms: 999 }; ve();
late.ms = 2300; ve();
onSlow({ topic: "/camara", msg: "tu red no alcanza" }); onSlow({ topic: "/otra", msg: "no se mira" }); ve();
late.ms = 0; ve(); r.push(ts.cam.meta.textContent);
rec = {}; ve(); rec = null; connected = false; ve(); out(r);""")
        atraso = got[1][1]
        self.assertRegex(atraso, r"^⚠ Lo que ves va atrasado 2\.3 s: el robot ya no está ahí")
        self.assertEqual(got, [["none", ""], ["block", atraso], ["block", atraso + "\n⚠ tu red no alcanza"],
                               ["block", "⚠ tu red no alcanza"], "⚠ imagen detenida: tu red no alcanza", ["none", ""], ["none", ""]])

    def test_lo_que_foxglove_no_dibuja_no_se_promete(self):
        html = (Path(summaries.__file__).with_name("index.html")).read_text(encoding="utf-8")
        ids = html[html.index("const BIG = new Set("):html.index("function foxDraws")]
        self.assertEqual({int(x, 16) for x in re.findall(r"0x[0-9a-f]{16}", ids)}, set(summaries.BIG_SCHEMAS.values()))
        funcion = next(x for x in html.splitlines() if x.startswith("function foxDraws"))
        js = funcion + """
process.stdout.write(JSON.stringify([["PointCloud", "/a"], ["FrameTransforms", "/tf"], ["FrameTransforms", "/objetos"],
                                     ["JointTrajectory", "/plan"]].map((x) => foxDraws(...x))));"""
        r = subprocess.run(["node", "-e", js], capture_output=True, text=True, encoding="utf-8", timeout=30)
        self.assertEqual((r.stdout, r.stderr), ("[true,true,false,false]", ""))
        self.assertIn('(foxDraws(type, topic) ? " Para verlo dibujado, conecta Foxglove." : "")', html)

    def test_en_una_grabacion_se_dice_que_el_resumen_solo_sale_en_vivo(self):
        html = (Path(summaries.__file__).with_name("index.html")).read_text(encoding="utf-8")
        ids = html[html.index("const BIG = new Set("):html.index("function foxDraws")]
        utiles = html[html.index("function esc(t)"):].splitlines()[0]
        script = html[html.index("function fmtVal(v)"):html.index("setInterval(renderInspector")]
        for msg, dice in ((nube(), True), (msgs.Odometry(), False)):
            cable = wire.encode(msg, 1, topic="/x").hex()
            js = f"""
const Agmen = require({json.dumps(str(Path(summaries.__file__).with_name("agmen.js")))});
{utiles}
{ids}
const box = {{}}, $ = (id) => id === "insp" ? box : {{ checked: false }}, focus = "/x", tstate = {{}};
const layout = new Agmen.Layout({json.dumps(type(msg).LAYOUT.text)}), env = Agmen.parseEnvelope(Buffer.from("{cable}", "hex"));
const rows = layout.decodeRows(env.payload);
tstate[focus] = {{ last: {{ m: {{ env, layout, rows }}, row: rows[0] }} }};
let rec = {{}};
{script}
renderInspector(); const grabado = box.innerHTML; rec = null; renderInspector();
process.stdout.write(JSON.stringify([grabado, box.innerHTML]));"""
            r = subprocess.run(["node", "-e", js], capture_output=True, text=True, encoding="utf-8", timeout=30)
            self.assertEqual(r.returncode, 0, r.stderr)
            grabado, vivo = json.loads(r.stdout)
            self.assertEqual("su resumen solo sale en vivo" in grabado and "agmen export" in grabado, dice)
            self.assertNotIn("solo sale en vivo", vivo)


if __name__ == "__main__":
    sys.exit(unittest.main())
