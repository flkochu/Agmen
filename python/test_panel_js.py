"""El JavaScript del panel.

1. Debe ser válido: un error de sintaxis deja la página en "conectando…" sin
   decir nada.
2. `agmen.js` (el formato v1 en JavaScript, la tercera implementación junto a
   C++ y Python) debe dar EXACTAMENTE lo mismo que Python con los vectores de
   prueba compartidos (tests/vectors/v1.txt): texto canónico, schema_id,
   tamaño, sobre, anuncios y valores decodificados. Y con los de los mensajes
   estándar (tests/vectors/estandar.txt, RFC 0013), NaN incluidos.
3. `frames.js` (dónde está cada marco, RFC 0013 §3.8) debe contestar lo mismo
   que agmen.frames: todos los vectores de tests/vectors/marcos_consulta.json
   y de tests/vectors/marcos_arbol.json (los /frames buenos y malos),
   y muchos casos al azar. El panel no lo carga al abrir.

Usa Node si está instalado; si no, se salta (en el CI de GitHub Node siempre
está).

    python -m unittest discover -s python
"""

import json
import math
import random
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from agmen import frames_buffer as fb  # noqa: E402
from agmen import frames_math as fm  # noqa: E402
from agmen import frames_config, frames_tree, hub, hubproto, joints, msgs, relojes, schema, wire  # noqa: E402

PANEL = HERE / "agmen" / "panel"
INDEX = PANEL / "index.html"
AGMEN_JS = PANEL / "agmen.js"
MCAP_JS = PANEL / "mcap.js"
FRAMES_JS = PANEL / "frames.js"
MARCOS = HERE.parent / "tests" / "vectors" / "marcos_consulta.json"
ARBOLES = MARCOS.with_name("marcos_arbol.json")
MCAP_VECTOR = HERE.parent / "tests" / "vectors" / "grabacion.mcap"
VECTORS = HERE.parent / "tests" / "vectors" / "v1.txt"
VECTORS_ESTANDAR = HERE.parent / "tests" / "vectors" / "estandar.txt"
VECTORS_GRANDES = HERE.parent / "tests" / "vectors" / "grandes.txt"
SAFE = 2**53 - 1

NODE_SCRIPT = r"""
const A = require(process.argv[2]);
const cases = JSON.parse(require("fs").readFileSync(0, "utf8"));
const big = (k, v) => typeof v === "bigint" ? (v >= -9007199254740991n && v <= 9007199254740991n ? Number(v) : v.toString()) : v;
const hex = (s) => Uint8Array.from(s.match(/../g) || [], (h) => parseInt(h, 16));
const tohex = (b) => Array.from(b, (x) => x.toString(16).padStart(2, "0")).join("");
const norm = (v) => {
  if (v instanceof Uint8Array) return { $bytes: tohex(v) };
  if (A.isTensor(v)) return { shape: v.shape, data: Array.from(v.data) };
  if (ArrayBuffer.isView(v)) return Array.from(v);
  if (Array.isArray(v)) return v.map(norm);
  if (v !== null && typeof v === "object") { const o = {}; for (const k of Object.keys(v)) o[k] = norm(v[k]); return o; }
  return v;
};
const out = cases.map((c) => {
  try {
    if (c.kind === "arrow") {
      const L = new A.Layout(c.input);
      return { text: L.text, id: A.hex64(L.schemaId), encoding: L.encoding, rows: norm(L.decodeRows(hex(c.payload))) };
    }
    if (c.kind === "schema") {
      const L = new A.Layout(c.input);
      return { text: L.text, id: A.hex64(L.schemaId), size: L.size, rows: L.decodeRows(hex(c.payload)) };
    }
    if (c.kind === "message") {
      const env = A.parseEnvelope(hex(c.packet));
      const L = new A.Layout(c.text);
      return { schema: A.hex64(env.schemaId), topic: A.hex64(env.topicId), source: A.hex64(env.sourceId),
               seq: env.seq, t_data: env.tData, t_pub: env.tPub, rows: norm(L.decodeRows(env.payload)) };
    }
    if (c.kind === "announcement") {
      const d = new A.Decoder();
      const m = d.feed(hex(c.packet));
      return { kind: m.kind, topic: m.topic, text: m.layout.text, source: A.hex64(m.env.sourceId) };
    }
    if (c.kind === "fnv") return { hash: A.hex64(A.fnv1a64(c.input)) };
    if (c.kind === "bad") { try { new A.Layout(c.input); return { ok: true }; } catch (e) { return { error: e.message }; } }
  } catch (e) { return { error: String(e && e.stack || e) }; }
});
process.stdout.write(JSON.stringify(out, big));
"""


def _norm(v):
    """Como lo devuelve el script de Node: enteros de 64 bits fuera del rango exacto de JS, como texto;
    bytes como {"$bytes": hex}; tensores como {"shape", "data"}."""
    if isinstance(v, bool):
        return v
    if isinstance(v, (bytes, bytearray, memoryview)):
        return {"$bytes": bytes(v).hex()}
    if hasattr(v, "shape") and hasattr(v, "tolist"):
        return {"shape": list(v.shape), "data": _norm(v.reshape(-1).tolist())}
    if isinstance(v, int):
        return v if -SAFE <= v <= SAFE else str(v)
    if isinstance(v, list):
        return [_norm(x) for x in v]
    if isinstance(v, dict):
        return {k: _norm(x) for k, x in v.items()}
    return v


def _cases():
    cases, expected = [], []
    for line in VECTORS.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#"):
            continue
        cols = line.split("\t")
        kind = cols[0]
        if kind == "schema":
            _, entrada, canon, sid, size, _valores, payload = cols
            lay = schema.Layout(canon)
            cases.append({"kind": "schema", "input": entrada, "payload": payload})
            expected.append({"text": canon, "id": sid, "size": int(size),
                             "rows": _norm(lay.unpack_rows(bytes.fromhex(payload)))})
        elif kind == "message":
            _, canon, topic, src, seq, t_data, t_pub, payload, packet = cols
            env, body = wire.parse(bytes.fromhex(packet))
            cases.append({"kind": "message", "text": canon, "packet": packet})
            expected.append({"schema": f"0x{schema.schema_id(canon):016x}", "topic": f"0x{wire.topic_id(topic):016x}",
                             "source": f"0x{int(src, 16):016x}", "seq": _norm(int(seq)), "t_data": _norm(int(t_data)),
                             "t_pub": _norm(int(t_pub)), "rows": _norm(schema.Layout(canon).unpack_rows(body))})
        elif kind == "arrow":
            _, entrada, canon, sid, _valores, payload = cols
            cases.append({"kind": "arrow", "input": entrada, "payload": payload})
            expected.append({"text": canon, "id": sid, "encoding": 2,
                             "rows": _norm(schema.Layout(canon).unpack_rows(bytes.fromhex(payload)))})
        elif kind == "announcement":
            _, canon, topic, src, _seq, _t, packet = cols
            cases.append({"kind": "announcement", "packet": packet})
            expected.append({"kind": "announcement", "topic": topic, "text": canon, "source": f"0x{int(src, 16):016x}"})
        elif kind == "fnv1a64":
            _, texto, h = cols
            cases.append({"kind": "fnv", "input": texto})
            expected.append({"hash": h})
    return cases, expected


@unittest.skipIf(shutil.which("node") is None, "Node no está instalado")
class TestPanelJs(unittest.TestCase):
    def _node(self, *args, stdin: str = "") -> subprocess.CompletedProcess:
        return subprocess.run(["node", *args], input=stdin, capture_output=True, text=True, encoding="utf-8")

    def test_sintaxis(self):
        scripts = re.findall(r"<script>(.*?)</script>", INDEX.read_text(encoding="utf-8"), re.S)
        self.assertTrue(scripts, "index.html no tiene <script>")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "panel.js"
            path.write_text("\n".join(scripts), encoding="utf-8")
            r = self._node("--check", str(path))
            self.assertEqual(r.returncode, 0, r.stderr)
        for js in (AGMEN_JS, MCAP_JS, FRAMES_JS):
            r = self._node("--check", str(js))
            self.assertEqual(r.returncode, 0, r.stderr)

    def _run(self, cases):
        with tempfile.TemporaryDirectory() as d:
            script = Path(d) / "vectores.js"
            script.write_text(NODE_SCRIPT, encoding="utf-8")
            r = self._node(str(script), str(AGMEN_JS), stdin=json.dumps(cases))
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    def test_vectores_iguales_a_python(self):
        cases, expected = _cases()
        self.assertGreater(len(cases), 15, "no se leyeron los vectores")
        got = self._run(cases)
        for case, exp, res in zip(cases, expected, got, strict=True):
            with self.subTest(case=case.get("input") or case.get("text") or case["kind"]):
                self.assertEqual(res, exp)

    def test_vectores_estandar(self):
        """Los mensajes estándar chicos (RFC 0013, tests/vectors/estandar.txt): agmen.js da el mismo
        texto canónico, schema_id y tamaño, y lee los mismos valores que Python, NaN incluidos. flatten
        (las gráficas) y summarize (el inspector) no truenan con NaN."""
        script = r"""
const A = require(process.argv[2]);
const c = JSON.parse(require("fs").readFileSync(0, "utf8"));
const hex = (s) => Uint8Array.from(s.match(/../g) || [], (h) => parseInt(h, 16));
// NaN no existe en JSON (JSON.stringify lo vuelve null): se marca para compararlo con Python.
const norm = (v) => typeof v === "number" && Number.isNaN(v) ? { $nan: true }
  : Array.isArray(v) ? v.map(norm)
  : v !== null && typeof v === "object" ? Object.fromEntries(Object.entries(v).map(([k, x]) => [k, norm(x)])) : v;
const out = { tipos: c.tipos.map((t) => { const L = new A.Layout(t); return { text: L.text, id: A.hex64(L.schemaId), size: L.size,
                                                                              encoding: L.encoding }; }),
              valores: c.valores.map(([t, p]) => { const rows = new A.Layout(t).decodeRows(hex(p));
                                                   const flat = A.flatten(rows[0]); A.summarize(rows[0]);
                                                   return { rows: norm(rows), nan: Object.keys(flat).filter((k) => Number.isNaN(flat[k])) }; }) };
process.stdout.write(JSON.stringify(out));
"""
        import math

        def norm(v):
            if isinstance(v, float) and math.isnan(v):
                return {"$nan": True}
            if isinstance(v, list):
                return [norm(x) for x in v]
            if isinstance(v, dict):
                return {k: norm(x) for k, x in v.items()}
            return v

        tipos, valores = [], []
        for line in VECTORS_ESTANDAR.read_text(encoding="utf-8").splitlines():
            cols = line.split("\t")
            if cols[0] == "tipo":
                tipos.append(cols)
            elif cols[0] == "valor":
                valores.append(cols)
        canon = {c[1]: c[3] for c in tipos}
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "estandar.js"
            path.write_text(script, encoding="utf-8")
            r = self._node(str(path), str(AGMEN_JS), stdin=json.dumps(
                {"tipos": [c[3] for c in tipos], "valores": [[canon[c[1]], c[4]] for c in valores]}))
        self.assertEqual(r.returncode, 0, r.stderr)
        got = json.loads(r.stdout)
        self.assertEqual(len(got["tipos"]), 10)
        for cols, res in zip(tipos, got["tipos"], strict=True):
            with self.subTest(cols[1]):
                self.assertEqual(res, {"text": cols[3], "id": cols[4], "size": int(cols[5]), "encoding": 1})
        for cols, res in zip(valores, got["valores"], strict=True):
            with self.subTest(f"{cols[1]} {cols[2]}"):
                rows = schema.Layout(canon[cols[1]]).unpack_rows(bytes.fromhex(cols[4]))
                self.assertEqual(res["rows"], norm(rows))
                self.assertEqual(res["rows"], norm([json.loads(cols[3])]))
                if cols[1] == "Imu" and cols[2] in ("por_defecto", "sin_orientacion"):
                    self.assertEqual(sorted(res["nan"]), ["orientation.w", "orientation.x", "orientation.y", "orientation.z"])

    def test_vectores_frame_tree(self):
        """FrameTree (RFC 0013 §3.7), que va en arrow: agmen.js da el mismo texto y schema_id, y lee lo mismo
        que Python: enums, structs en listas, listas vacías y acentos."""
        cols = [line.split("\t") for line in VECTORS_ESTANDAR.read_text(encoding="utf-8").splitlines()]
        (tipo,) = [c for c in cols if c[0] == "tipo_arrow"]
        valores = [c for c in cols if c[0] == "valor_arrow"]
        self.assertEqual(len(valores), 4)
        got = self._run([{"kind": "arrow", "input": tipo[3], "payload": c[4]} for c in valores])
        for c, res in zip(valores, got, strict=True):
            with self.subTest(c[2]):
                self.assertEqual(res, {"text": tipo[3], "id": tipo[4], "encoding": 2, "rows": [_norm(json.loads(c[3]))]})

    def test_vectores_grandes(self):
        """Los mensajes estándar grandes (RFC 0013 §3.5, tests/vectors/grandes.txt): agmen.js da el mismo texto y
        schema_id, y lee lo mismo que Python (nubes, mapas, láser, trayectorias; vacíos y llenos)."""
        import math

        cols = [line.split("\t") for line in VECTORS_GRANDES.read_text(encoding="utf-8").splitlines()]
        tipos = {c[1]: c for c in cols if c[0] == "tipo"}
        valores = [c for c in cols if c[0] == "valor"]
        self.assertEqual((len(tipos), len(valores)), (8, 21))
        got = self._run([{"kind": "arrow", "input": tipos[c[1]][3], "payload": c[4]} for c in valores])

        def json_de_js(v):
            """JSON no tiene NaN ni infinitos: JSON.stringify los escribe como null."""
            if isinstance(v, float) and not math.isfinite(v):
                return None
            if isinstance(v, list):
                return [json_de_js(x) for x in v]
            return {k: json_de_js(x) for k, x in v.items()} if isinstance(v, dict) else v

        for c, res in zip(valores, got, strict=True):
            with self.subTest(f"{c[1]} {c[2]}"):
                rows = _norm(schema.Layout(tipos[c[1]][3]).unpack_rows(bytes.fromhex(c[4])))
                self.assertEqual(res, {"text": tipos[c[1]][3], "id": tipos[c[1]][4], "encoding": 2, "rows": json_de_js(rows)})

    def test_inspector_muestra_nan(self):
        """El inspector del panel (fmtVal en index.html) escribe NaN, no null ni un error."""
        m = re.search(r"^function fmtVal\(v\) \{.*?^\}", INDEX.read_text(encoding="utf-8"), re.S | re.M)
        self.assertIsNotNone(m, "no encontré fmtVal en index.html")
        script = m.group(0) + "\nprocess.stdout.write(JSON.stringify([fmtVal(NaN), fmtVal(-Infinity), fmtVal(1.5), fmtVal(3)]));"
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "fmt.js"
            path.write_text(script, encoding="utf-8")
            r = self._node(str(path))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout), ["NaN", "-Infinity", "1.5", "3"])

    def test_errores_claros(self):
        bad = ["Foo{float x}", "Foo{optional f32 s}", "Foo{tensor<bool,2> t}", "Foo{f32 a;f32 a}", "Foo{f32[0] a}", "Foo{}", "Foo{f32 x} extra"]
        got = self._run([{"kind": "bad", "input": b} for b in bad])
        for text, res in zip(bad, got, strict=True):
            with self.subTest(text):
                self.assertIn("error", res, f"'{text}' debió ser un error")
        self.assertIn("usa 'f32'", got[0]["error"])

    def test_regresiones_del_fuzzer(self):
        """Las entradas de tests/fuzz/regresiones/ (las que rompieron C++ o Python):
        agmen.js las acepta o lanza AgmenError, nunca otro error. Y los mismos
        límites y reglas que C++ y Python (python/test_fuzz.py)."""
        from agmen import arrow

        root = HERE.parent / "tests" / "fuzz" / "regresiones"
        cases = []
        for target in ("wire", "layout", "arrow"):
            for f in sorted((root / target).iterdir()):
                data = f.read_bytes()
                if target == "arrow":
                    nl = data.index(b"\n")
                    cases.append({"name": f"{target}/{f.name}", "kind": "arrow", "schema": data[:nl].decode(),
                                  "payload": data[nl + 1:].hex()})
                else:
                    cases.append({"name": f"{target}/{f.name}", "kind": target, "data": data.hex()})
        nested = lambda n: "A{" * n + "u8 x" + "} a" * (n - 1) + "}"   # noqa: E731
        expect = {}
        for text, ok in [(nested(32), True), (nested(33), False), ("A{u8" + "[1]" * 31 + " x}", True),
                         ("A{u8" + "[1]" * 32 + " x}", False), ("A{u8[1048576][2047] x}", True),
                         ("A{u8[1048576][2048] x}", False), ("A{u8[1048576][1500] a;u8[1048576][1500] b;string s}", True)]:
            name = f"límite {len(expect)} ({len(text)} letras): {text[:30]}"
            cases.append({"name": name, "kind": "layout", "data": text.encode().hex()})
            expect[name] = ok
        # Un tensor con forma negativa ([-1, -2] "mide" 2) y offsets negativos: datos equivocados sin error.
        nodes = [(1, 0), (1, 0), (2, 0), (1, 0), (2, 0)]
        bufs = [b"", b"", struct.pack("<2i", 0, 2), b"", b"\x01\x02", b"", b"", struct.pack("<2i", -1, -2)]
        cases.append({"name": "tensor-forma-negativa", "kind": "arrow", "schema": "A{tensor<u8,2> t}",
                      "payload": arrow.assemble(nodes, bufs, 1).hex()})
        expect["tensor-forma-negativa"] = False
        script = ("const A=require(process.argv[2]);const c=JSON.parse(require('fs').readFileSync(0,'utf8'));"
                  "const hex=(s)=>Uint8Array.from(s.match(/../g)||[],(h)=>parseInt(h,16));"
                  "process.stdout.write(JSON.stringify(c.map((k)=>{try{"
                  "if(k.kind==='wire')new A.Decoder().feed(hex(k.data));"
                  "else if(k.kind==='layout')new A.Layout(new TextDecoder().decode(hex(k.data)));"
                  "else new A.Layout(k.schema).decodeRows(hex(k.payload));return 'ok'}"
                  "catch(e){return e instanceof A.AgmenError?'error':'OTRO '+e.name+': '+e.message}})));")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "s.js"
            path.write_text(script, encoding="utf-8")
            r = self._node(str(path), str(AGMEN_JS), stdin=json.dumps(cases))
        self.assertEqual(r.returncode, 0, r.stderr)
        got = json.loads(r.stdout)
        self.assertGreater(len(got), 15)
        for case, res in zip(cases, got, strict=True):
            with self.subTest(case["name"]):
                self.assertIn(res, ("ok", "error"))
                if case["name"] in expect:
                    self.assertEqual(res, "ok" if expect[case["name"]] else "error")
        offs = next(res for case, res in zip(cases, got) if case["name"] == "arrow/offsets-negativos")
        self.assertEqual(offs, "error")

    def test_paquete_invalido(self):
        # El mismo paquete que acepta Python, con un byte cambiado en cada regla del sobre.
        msg = wire.ImuSample((0.1, 0.2, 9.8), (0.0, 0.0, 0.1))
        good = bytearray(wire.encode(msg, 3, topic="/imu"))
        variants = {
            "magic": bytes(b"XGM") + bytes(good[3:]),
            "v0": bytes(good[:3]) + b"\x00" + bytes(good[4:]),
            "largo": bytes(good[:-1]),
            "flags": bytes(good[:7]) + b"\x80" + bytes(good[8:]),
        }
        script = ("const A=require(process.argv[2]);const c=JSON.parse(require('fs').readFileSync(0,'utf8'));"
                  "const hex=(s)=>Uint8Array.from(s.match(/../g),(h)=>parseInt(h,16));"
                  "process.stdout.write(JSON.stringify(c.map((p)=>{try{A.parseEnvelope(hex(p));return 'ok'}"
                  "catch(e){return e.message}})));")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "s.js"
            path.write_text(script, encoding="utf-8")
            r = self._node(str(path), str(AGMEN_JS), stdin=json.dumps([good.hex()] + [v.hex() for v in variants.values()]))
        self.assertEqual(r.returncode, 0, r.stderr)
        res = json.loads(r.stdout)
        self.assertEqual(res[0], "ok")
        for name, msg_ in zip(variants, res[1:], strict=True):
            with self.subTest(name):
                self.assertNotEqual(msg_, "ok")
        self.assertIn("v0", res[2])



# Lee cada archivo con mcap.js (por partes de 4 KB, como File.slice) y con su
# decodificador agmen.js, y lo devuelve en JSON para compararlo con Python.
MCAP_SCRIPT = r"""
const M = require(process.argv[2]), A = require(process.argv[3]), fs = require("fs");
const files = JSON.parse(fs.readFileSync(0, "utf8"));
const piecewise = (b, name) => ({ name, size: b.length, reads: 0,
  read(pos, n) { this.reads++; if (n > 4 * 1024 * 1024) throw new Error("lectura enorme"); return Promise.resolve(b.subarray(pos, pos + n)); } });
(async () => {
  const out = [];
  for (const f of files) {
    try {
      const src = piecewise(fs.readFileSync(f), f.split(/[\\/]/).pop());
      const r = await M.open(src);
      const msgs = await r.allMessages();
      const topics = {};
      for (const c of r.channels.values()) topics[c.topic] = c.messageEncoding;
      const first = msgs.find((m) => r.channels.get(m.channelId).topic === "/imu");
      let decoded = null;
      if (first) {
        const sch = r.schemas.get(r.channels.get(first.channelId).schemaId);
        const L = new A.Layout(new TextDecoder().decode(sch.data)), env = A.parseEnvelope(first.data);
        decoded = { seq: Number(env.seq), rows: L.decodeRows(env.payload) };
      }
      out.push({ complete: r.complete, truncated: r.truncated, broken: r.broken, damaged: r.damaged, profile: r.profile, library: r.library, topics,
                 count: r.statistics.messageCount, start: r.start.toString(), end: r.end.toString(),
                 meta: Object.fromEntries(r.metadata.map((m) => [m.name, m.values])), decoded,
                 msgs: msgs.map((m) => [r.channels.get(m.channelId).topic, m.logTime.toString(), m.publishTime.toString(),
                                         m.sequence, Buffer.from(m.data).toString("hex")]) });
    } catch (e) {
      out.push({ error: e instanceof M.McapError ? "McapError: " + e.message : e instanceof A.AgmenError ? "AgmenError: " + e.message
                        : "OTRO " + String(e && e.stack || e) });
    }
  }
  process.stdout.write(JSON.stringify(out));
})();
"""


@unittest.skipIf(shutil.which("node") is None, "Node no está instalado")
class TestMcapJs(unittest.TestCase):
    """mcap.js (el lector del panel, RFC 0010) lee lo mismo que el de Python."""

    def _run(self, paths):
        with tempfile.TemporaryDirectory() as d:
            script = Path(d) / "mcap.js"
            script.write_text(MCAP_SCRIPT, encoding="utf-8")
            r = subprocess.run(["node", str(script), str(MCAP_JS), str(AGMEN_JS)], input=json.dumps([str(p) for p in paths]),
                               capture_output=True, text=True, encoding="utf-8")
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    def _python(self, path):
        from agmen import _mcap

        with _mcap.Reader(str(path)) as r:
            msgs = [[m.channel.topic, str(m.log_time), str(m.publish_time), m.sequence, bytes(m.data).hex()]
                    for m in r.messages()]
            return {"complete": r.complete, "truncated": r.truncated, "broken": r.damaged, "msgs": msgs, "meta": dict(r.metadata)}

    def test_el_vector(self):
        got = self._run([MCAP_VECTOR])[0]
        exp = self._python(MCAP_VECTOR)
        self.assertNotIn("error", got)
        self.assertEqual(got["msgs"], exp["msgs"])
        self.assertEqual((got["complete"], got["truncated"], got["profile"], got["library"]), (True, False, "agmen", "agmen 0.12.0"))
        self.assertEqual(got["topics"], {"/imu": "agmen", "/camara": "agmen"})
        self.assertEqual(got["count"], 15)
        self.assertEqual(got["meta"], exp["meta"])
        self.assertEqual(got["decoded"]["rows"][0]["ay"], wire.ImuSample.decode_payload(
            wire.parse(bytes.fromhex(exp["msgs"][0][4]))[1]).accel[1])

    def test_comprimidas_y_cortadas(self):
        """Sin comprimir y con lz4, completas y cortadas en varios puntos: lo mismo que Python
        (hasta el último chunk completo). Nunca otro error que McapError."""
        from agmen import _mcap

        data = MCAP_VECTOR.read_bytes()
        with tempfile.TemporaryDirectory() as d:
            paths = []
            try:
                _mcap._need("lz4")
                lz4 = Path(d) / "lz4.mcap"
                w = _mcap.Writer(str(lz4), chunk_size=600, compression="lz4")
                with _mcap.Reader(str(MCAP_VECTOR)) as r:
                    ids = {}
                    for c in r.channels.values():
                        s = r.schemas[c.schema_id]
                        ids[c.id] = w.add_channel(c.topic, "agmen", w.add_schema(s.name, s.encoding, bytes(s.data)))
                    for m in r.messages():
                        w.add_message(ids[m.channel.id], m.log_time, m.publish_time, m.sequence, bytes(m.data))
                    m = None             # la última vista del archivo: que close() lo pueda soltar
                w.close()
                paths.append(lz4)
            except _mcap.McapError:
                pass                                 # sin lz4 instalado
            for cut in (len(data) // 3, len(data) // 2, len(data) * 4 // 5, len(data) - 10):
                p = Path(d) / f"cortada-{cut}.mcap"
                p.write_bytes(data[:cut])
                paths.append(p)
            got = self._run(paths)
            for p, g in zip(paths, got, strict=True):
                with self.subTest(p.name):
                    self.assertNotIn("error", g, g.get("error"))
                    exp = self._python(p)
                    self.assertEqual(g["msgs"], exp["msgs"])
                    self.assertEqual(g["complete"], exp["complete"])

    def test_indice_danado(self):
        """Un bit cambiado en el resumen o en el pie: no se usa, se lee todo y sale lo mismo que de la sana, como en Python. Con
        CRC 0 (quien lo escribió no lo calculó) se acepta."""
        import random

        data = MCAP_VECTOR.read_bytes()
        pie = len(data) - 8 - 29
        inicio = int.from_bytes(data[pie + 9:pie + 17], "little")
        rng = random.Random(4)
        with tempfile.TemporaryDirectory() as d:
            paths = [MCAP_VECTOR, Path(d) / "sin-crc.mcap"]
            paths[1].write_bytes(data[:pie + 25] + bytes(4) + data[-8:])
            for k in [*range(pie + 9, pie + 29), *rng.sample(range(inicio, pie), 150)]:
                bad = bytearray(data)
                bad[k] ^= 1 << rng.randrange(8)
                paths.append(Path(d) / f"byte-{k}.mcap")
                paths[-1].write_bytes(bytes(bad))
            sana, sin_crc, *malas = self._run(paths)
        self.assertEqual((sana["damaged"], sana["complete"]), (False, True))
        self.assertEqual(sin_crc, sana)
        for p, g in zip(paths[2:], malas, strict=True):
            with self.subTest(p.name):
                self.assertEqual(g, {**sana, "damaged": True, "complete": False})

    def test_ceros_desde_medio_encabezado(self):
        """Parecía un bloque vacío y sano. Con el índice es un error; sin él, se lee hasta ahí, como en Python."""
        import contextlib
        import io

        from agmen import _mcap

        data = bytearray(MCAP_VECTOR.read_bytes())
        with _mcap.Reader(bytes(data)) as r:
            segundo = sorted(c.start for c in r.chunks)[1]
        data[segundo + 25:segundo + 120] = bytes(95)
        with tempfile.TemporaryDirectory() as d:
            con, sin = Path(d) / "con.mcap", Path(d) / "sin.mcap"
            con.write_bytes(data)
            sin.write_bytes(data[:-10])
            got = self._run([con, sin])
            with contextlib.redirect_stderr(io.StringIO()) as err:
                exp = self._python(sin)
        self.assertIn("tiene una parte dañada", err.getvalue())
        self.assertRegex(got[0]["error"], r"con\.mcap tiene una parte dañada desde \d+\.\d s: .*sus datos no miden lo que mide el registro\. "
                                          r"Para rescatar lo demás en otro archivo, sin tocar este: agmen info --reparar con\.mcap$")
        self.assertTrue(exp["truncated"])
        self.assertEqual((got[1]["msgs"], got[1]["truncated"], got[1]["complete"]), (exp["msgs"], True, False))

    def test_campos_de_mas_y_huecos_como_python(self):
        """Un bloque con campos nuevos al final (MCAP lo permite) se lee sin aviso; y con un hueco de ceros de 512 bytes, un bit
        cambiado o el final cortado, lee lo mismo que Python y dice igual si hay una parte dañada. Nunca faltan mensajes callados."""
        import contextlib
        import io

        from agmen import _mcap

        rng = random.Random(8)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "v.mcap"
            with _mcap.Writer(str(p), profile="agmen", chunk_size=1500) as w:
                c = w.add_channel("/x", "agmen", w.add_schema("X", "agmen", b"agmen/1 X{f32 x}"))
                for i in range(80):
                    w.add_message(c, i + 1, i + 1, i, rng.randbytes(120))
            data = p.read_bytes()
            fin = struct.unpack_from("<Q", data, len(data) - 28)[0]
            with _mcap.Reader(data) as r:
                bloques = [(c.start, c.length) for c in r.chunks]
            inicio, largo = bloques[3]
            mas = b"\x05\0\0\0campo"
            casos = [data[:inicio + 1] + struct.pack("<Q", largo - 9 + len(mas)) + data[inicio + 9:inicio + largo] + mas + data[inicio + largo:fin],
                     data[:fin], data[:bloques[-1][0] + 100], data[:bloques[-1][0]] + bytes(3000)]
            sanos = len(casos)
            # Dañadas al final, sin ningún bloque bueno después: el largo del último bloque, el de su índice (y el del resumen, para
            # que no se use), y ceros con algo detrás
            ultimo, mide = bloques[-1]
            for b, donde in ((data[:ultimo + mide], ultimo + 5), (data[:-10] + bytes([data[-10] ^ 1]) + data[-9:], ultimo + mide + 5)):
                casos.append(b[:donde] + b"\1" + b[donde + 1:])
            casos.append(data[:ultimo] + bytes(100) + b"x" * 50)
            rotos = len(casos)
            for k, donde in enumerate([*range(60, fin - 512, 97), *range(inicio, inicio + 60), *(rng.randrange(60, fin) for _ in range(150))]):
                bad = bytearray(data)
                if donde < fin - 512 and k < fin // 97 + 40:
                    bad[donde:donde + 512] = bytes(512)
                else:
                    bad[donde] ^= 1 << rng.randrange(8)
                casos += [bytes(bad), bytes(bad[:rng.choice((fin, bloques[-1][0] + 100))])]
            paths = [Path(d) / f"{k}.mcap" for k in range(len(casos))]
            for x, b in zip(paths, casos, strict=True):
                x.write_bytes(b)
            exp = []
            for x in paths:
                try:
                    with contextlib.redirect_stderr(io.StringIO()):
                        exp.append(self._python(x))
                except _mcap.McapError as e:
                    exp.append({"error": str(e)})
            got = self._run(paths)
        self.assertEqual([(len(g["msgs"]), g["broken"]) for g in got[:2]], [(80, False)] * 2)
        self.assertEqual([g["broken"] for g in got[:sanos]], [False] * sanos)
        self.assertEqual([g["broken"] for g in got[sanos:rotos]], [True] * 3)
        vistos = set()
        for k, (g, e) in enumerate(zip(got, exp, strict=True)):
            with self.subTest(k):
                self.assertEqual("error" in g, "error" in e, (g.get("error"), e.get("error")))
                if "error" not in g:
                    self.assertEqual((len(g["msgs"]), g["truncated"], g["broken"]), (len(e["msgs"]), e["truncated"], e["broken"]))
                    # sin orden: las horas del encabezado de un bloque no llevan CRC, y con ellas se ordenan los bloques
                    self.assertEqual(sorted(g["msgs"]), sorted(e["msgs"]))
                    vistos.add((g["complete"], g["broken"]))
                    if k >= sanos and g["complete"]:
                        self.assertEqual(len(g["msgs"]), 80)
        self.assertEqual(vistos, {(True, False), (False, False), (False, True)})

    def test_danado_solo_da_mcaperror(self):
        import random

        data = MCAP_VECTOR.read_bytes()
        rng = random.Random(10)
        with tempfile.TemporaryDirectory() as d:
            paths = []
            for k in range(60):
                bad = bytearray(data)
                for _ in range(rng.randint(1, 8)):
                    bad[rng.randrange(len(bad))] = rng.randrange(256)
                p = Path(d) / f"danado-{k}.mcap"
                p.write_bytes(bytes(bad))
                paths.append(p)
            not_mcap = Path(d) / "no.mcap"
            not_mcap.write_bytes(b"hola, no soy un mcap")
            paths.append(not_mcap)
            got = self._run(paths)
        for p, g in zip(paths, got, strict=True):
            with self.subTest(p.name):
                self.assertFalse(g.get("error", "").startswith("OTRO"), g.get("error"))
        self.assertIn("no es un archivo MCAP", got[-1]["error"])

    def test_zstd_sin_servidor_lo_dice(self):
        from agmen import _mcap

        try:
            _mcap._need("zstd")
        except _mcap.McapError:
            self.skipTest("sin zstandard")
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "z.mcap"
            w = _mcap.Writer(str(p), compression="zstd")
            c = w.add_channel("/imu", "agmen", w.add_schema("ImuSample", "agmen", wire.ImuSample.SCHEMA_TEXT.encode()))
            w.add_message(c, 1, 1, 0, wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, topic="/imu"))
            w.close()
            data = p.read_bytes()
            sin_indice = Path(d) / "s.mcap"          # no es "se cortó": falta quien la descomprima
            sin_indice.write_bytes(data[:-10])
            got = self._run([p, sin_indice])
        for g in got:
            self.assertIn("agmen web", g["error"])

    def test_un_chunk_que_el_panel_no_pudo_dar(self):
        """zstd: lo descomprime el panel. Un daño se dice tal cual; que falte zstandard no es un daño."""
        script = r"""
            const M = require(process.argv[1]);
            (async () => {
              const out = [];
              for (const body of [{ error: "tiene una parte dañada", damaged: true }, { error: "falta zstandard", damaged: false }]) {
                globalThis.fetch = async () => ({ status: 400, json: async () => body });
                try { await M.urlSource("/r", 1, "r", "/c").decompress({ start: 3 }); } catch (e) { out.push([e.constructor.name, e.message]); }
              }
              process.stdout.write(JSON.stringify(out));
            })();"""
        r = subprocess.run(["node", "-e", script, str(MCAP_JS)], capture_output=True, text=True, encoding="utf-8")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout), [["McapError", "tiene una parte dañada"],
                                                ["CannotDecompress", "el panel no pudo descomprimir la grabación: falta zstandard"]])


# Corre los pasos de marcos_consulta.json (su formato está en generar_marcos.py) y devuelve lo que contestó cada uno. No
# compara nada: eso lo hace Python, con las mismas tolerancias que test_frames_consulta.py.
# Con "sin_revisar", los árboles entran como en el Buffer de Python, que no los revisa (marcos_consulta.json trae algunos que
# checked_tree no dejaría pasar: un marco que mueve un topic, con números en su parte fija, que nadie usa).
FRAMES_TREE = r"""
const F = require(process.argv[2]);
const v = ([x, y, z]) => ({ x, y, z }), q = ([x, y, z, w]) => ({ x, y, z, w });
const number = (x) => x === null ? NaN : Number(x === "inf" ? Infinity : x === "-inf" ? -Infinity : x);
const vec = (f, key, make, zero) => ({ [key]: make((f[key] || zero).map(number)) });
const tree = (t) => ({
  robot: "r", profile: "real", version: 1n,
  frames: t.frames.map((f) => ({ parent: "", topic: "", hold_ms: 0, joint: "", joint_type: 0, ...f, ...vec(f, "translation", v, [0, 0, 0]),
                                 ...vec(f, "rotation", q, [0, 0, 0, 1]), ...vec(f, "axis", v, [0, 0, 0]) })),
  joints: (t.joints || []).map((g) => ({ command: "", ...g, kp: (g.kp || []).map(number), kd: (g.kd || []).map(number) })), topics: t.topics || [] });
const fails = (f) => { try { return ["nada", f()]; } catch (e) { return e.name + ": " + e.message; } };
"""
FRAMES_SCRIPT = FRAMES_TREE + r"""
const data = JSON.parse(require("fs").readFileSync(0, "utf8"));
const big = (x) => x === null || x === undefined ? x : BigInt(x);
const pose = (p) => ({ position: v(p), orientation: q(p.slice(3)) });
const plain = (p) => [...Object.values(p.position), ...Object.values(p.orientation)];
const transforms = ({ tf, fill = 1 }, more) => ({ transforms: tf.flatMap(([child, parent_frame_id, t, p]) => {
  const { position: translation, orientation: rotation } = pose(p.map(number)), timestamp = BigInt(t) && BigInt(t) + more;
  return Array.from({ length: fill }, (_, i) => ({ child_frame_id: child.replace("#", i), parent_frame_id, timestamp, translation, rotation }));
}) });
const instants = ["at", "source_time", "target_time", "now", "real"];
const said = (r) => ({ ok: r.ok, reason: r.reason, text: r.text, age: Number.isNaN(r.age) ? null : r.age, held: r.held,
  clock_warning: r.clock_warning,
  transform: r.transform && [...Object.values(r.transform.translation), ...Object.values(r.transform.rotation)] });
function run(c) {
  const told = new Map();
  const b = new F.Buffer({ keep: c.grabacion ? null : F.HISTORY_NS, recorded: c.grabacion, tf: c.tf === true, say: (k, t) => told.has(k) || told.set(k, t) });
  b.clock = c.clock;
  let list;
  return c.pasos.map((p) => {
    if (p.tree && c.sin_revisar) return b._use(tree(p.tree)), null;
    if (p.tree) { if (!b.set_tree(tree(p.tree))) throw new Error("no usó el árbol"); return null; }
    if (p.tree_note) { b.tree_note = p.tree_note; return null; }
    if (p.note) { const f = b.feed(p.topic); if (f) f.note = p.note; return null; }
    if (p.wrong_type) return b.wrong_type(p.topic, p.wrong_type, p.source, big(p.now), big(p.real));
    if (p.sample) {
      const values = (p.pose || p.position || []).map(number), message = p.pose ? pose(values) : { position: values };
      const now = BigInt(p.now === undefined ? p.t : p.now), real = p.real === undefined ? now : BigInt(p.real);
      let last;
      for (let k = 0n; k < BigInt(p.repeat || 1); k++) {
        const more = k * BigInt(p.every || 0);
        last = b.add(p.sample, BigInt(p.t) + more, p.clock, p.source, p.tf ? transforms(p, more) : message, now + more, real + more, p.host, p.wall && BigInt(p.wall) + more);
      }
      return last;
    }
    if (p.clocks)
      return b.set_clocks(new Map(Object.entries(p.clocks).map(([ip, [name, ahead, err, at]]) => [ip, {
        name, ahead: big(ahead), err: big(err), at: big(at) }])),
        BigInt(p.real)), null;
    if (p.on) {
      const { source, target, max_wait, queue } = p.on;
      list = new F.Waiting(BigInt(max_wait), queue, (held) => b.lookup({ source, target, at: held.at }));
      return null;
    }
    if (p.out) {
      const now = BigInt(p.pump === undefined ? p.now : p.pump);
      if (p.message) list.add(p.message, BigInt(p.at), now);
      return [...list.pump(() => now)].map(([held, r]) => ({ id: held.item, reason: r.reason, text: r.text }));
    }
    if (p.counts) { const f = b.feed(p.counts); return f && [f.received, f.used, { ...f.discarded }]; }
    if (p.said) return [...told.values()];
    const ask = { ...p.lookup };
    for (const k of instants) if (typeof ask[k] === "string") ask[k] = ask[k] === "LATEST" ? F.LATEST : BigInt(ask[k]);
    const r = b.lookup(ask), out = said(r);
    for (const k of ["apply", "apply_vector"]) if (p[k]) out[k] = r[k](p[k][0]);
    if (p.apply_pose) out.apply_pose = plain(r.apply_pose(pose(p.apply_pose[0])));
    return out;
  });
}
const out = {
  casos: (data.casos || []).map((c) => { try { return run(c); } catch (e) { return String(e.stack); } }),
  tramos: (data.tramos || []).map((c) => F.split_restarts(c.mensajes.map(([topic, t, source, now]) => [topic, big(t), source, BigInt(now)]), c.silence)),
};
process.stdout.write(JSON.stringify(out, (k, x) => typeof x === "bigint" ? x.toString() : x));
"""


@unittest.skipIf(shutil.which("node") is None, "Node no está instalado")
class TestFramesJs(unittest.TestCase):
    """frames.js contesta lo mismo que agmen.frames (RFC 0013 §3.8, D12)."""

    def node(self, script: str, stdin: str = "") -> str:
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "marcos.js"
            path.write_text(script, encoding="utf-8")
            r = subprocess.run(["node", str(path), str(FRAMES_JS), str(AGMEN_JS)], input=stdin, capture_output=True, text=True,
                               encoding="utf-8")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stderr, "")
        return r.stdout

    def cerca(self, a, b, donde, tol=1e-9):
        self.assertEqual(len(a), len(b), donde)
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, delta=tol, msg=donde)

    def igual(self, r, translation, rotation, age, held, donde, tol):
        """Como Comparar.igual de test_frames_consulta.py."""
        self.assertTrue(r["ok"], f"{donde}: {r}")
        self.cerca(r["transform"][:3], translation, donde, tol)
        q = r["transform"][3:]
        signo = math.copysign(1.0, sum(a * b for a, b in zip(q, rotation)))
        self.cerca(q, [signo * x for x in rotation], donde, tol)
        self.assertAlmostEqual(math.hypot(*q), 1.0, delta=1e-12)
        self.assertEqual((r["held"], r["reason"], r["text"]), (held, "", ""), donde)
        self.assertEqual(r["age"] is None, age is None, donde)
        self.assertAlmostEqual(r["age"] or 0.0, age or 0.0, delta=1e-9, msg=donde)

    def test_vectores(self):
        data = json.loads(MARCOS.read_text(encoding="utf-8"))
        for caso in data["casos"]:
            caso["sin_revisar"] = caso["nombre"].startswith("al azar")
        got, tol, motivos, revisados = json.loads(self.node(FRAMES_SCRIPT, json.dumps(data))), data["tolerancia"], set(), 0
        self.assertGreater(len(data["casos"]), 20)
        self.assertGreater(len(data["tramos"]), 8)
        for caso, salen in zip(data["casos"], got["casos"], strict=True):
            with self.subTest(caso["nombre"]):
                self.assertIsInstance(salen, list, salen)
                for i, (p, r) in enumerate(zip(caso["pasos"], salen, strict=True)):
                    donde = f"{caso['nombre']}, paso {i}: {json.dumps(p, ensure_ascii=False)[:300]}\n{r}"
                    if "lookup" in p:
                        self.assertEqual(r["clock_warning"], p.get("clock_warning", ""), donde)
                    if "out" in p:
                        self.assertEqual([{k: x[k] for k in y} for x, y in zip(r, p["out"])] + r[len(p["out"]):], p["out"], donde)
                    elif "counts" in p:
                        self.assertEqual(r, [p["received"], p["used"], p["discarded"]], donde)
                    elif "said" in p:
                        self.assertEqual(r, p["said"], donde)
                    elif "reason" in p:
                        self.assertEqual((r["ok"], r["reason"]), (False, p["reason"]), donde)
                        self.assertEqual((r["age"], r["transform"], r["held"]), (None, None, False), donde)
                        self.assertEqual(r["text"], p.get("text", r["text"]), donde)
                        self.assertTrue(r["text"].startswith(p.get("starts", "")), donde)
                    elif "translation" in p:
                        self.igual(r, p["translation"], p["rotation"], p["age"], p["held"], donde, tol)
                        for que in ("apply", "apply_vector"):
                            if que in p:
                                self.cerca(r[que], p[que][1], donde, tol)
                        if "apply_pose" in p:
                            sale = {**r, "transform": r["apply_pose"], "age": 0.0, "held": False}
                            self.igual(sale, p["apply_pose"][1][:3], p["apply_pose"][1][3:], 0.0, False, donde, tol)
                    else:
                        self.assertTrue({"tree", "tree_note", "note", "wrong_type", "sample", "on", "lookup", "clocks"} & set(p), donde)
                        continue
                    revisados += 1
                    if "lookup" in p:
                        motivos.add(r["reason"])
        self.assertGreater(revisados, 600)
        self.assertEqual(motivos, {"", "NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "NO_TREE", "OTHER_CLOCK"})
        for caso, salen in zip(data["tramos"], got["tramos"], strict=True):
            with self.subTest(caso["nombre"]):
                self.assertEqual(salen, caso["tramos"])

    # --- al azar, contra Python ---
    @staticmethod
    def al_azar(rng, base: int, tf: bool = False) -> dict:
        """Un caso con un árbol, muestras y preguntas al azar: huecos, desorden, reinicios, otros dueños, otros relojes, NaN,
        árboles nuevos y nombres mal escritos. `tf`: además, marcos que llegan por /tf."""
        sec = 1_000_000_000

        def giro():
            v = [rng.gauss(0, 1) for _ in range(4)]
            return [x / math.hypot(*v) for x in v]

        def nuevo():
            frames, juntas = [{"name": "m0", "kind": 0}, {"name": "isla", "kind": 0}], []
            for i in range(1, 9):
                f = {"name": f"m{i}", "parent": rng.choice(frames[-4:] if i > 2 else frames[:1])["name"], "kind": rng.choice((0, 1, 1, 2, 2))}
                if f["kind"] == 1:
                    f.update(topic=rng.choice(("/a", "/b", "/c")), hold_ms=rng.choice((0, 0, 40, 1500, 12000)))
                else:
                    f.update(translation=[rng.uniform(-3, 3) for _ in range(3)], rotation=giro())
                if f["kind"] == 2:
                    f.update(joint=f["name"], joint_type=rng.choice((0, 0, 1)), axis=[rng.gauss(0, 2) for _ in range(3)])
                    juntas.append(f["name"])
                frames.append(f)
            return {"frames": frames, "joints": [{"name": "g", "state": "/j", "names": juntas}] if juntas else [], "topics": []}

        arbol, grabacion = nuevo(), rng.random() < 0.25
        t = {k: base + rng.randrange(sec) for k in ("/a", "/b", "/c", "/j")}
        duenio, real, pasos = dict.fromkeys(t, 1), base, [{"tree": arbol}]
        nombres = [f["name"] for f in arbol["frames"]] * 4 + ["M3", "m33"]
        paso = {k: rng.choice((3, 20, 90, 400, 1000)) * 1_000_000 for k in t}
        tags = {f"tag{i}": [rng.choice(nombres), 1, True] for i in range(5)} if tf else {}      # su padre, su dueño, y si se ve
        nombres += [*tags] * 6

        def de_tf():
            """Un mensaje de /tf: cada marco con su hora, su padre y su dueño, y a veces algo de todo eso mal."""
            ultimo, juntos = max(t.values()), []
            quien = rng.choice([x[1] for x in tags.values()]) if rng.random() < 0.97 else 99
            for tag, suyo in tags.items():
                if rng.random() < 0.02:
                    suyo[0] = rng.choice(nombres + ["nadie"])
                if rng.random() < 0.01:
                    suyo[1] += 1
                if rng.random() < 0.04:
                    suyo[2] = not suyo[2]
                if suyo[2] and (suyo[1] == quien or quien == 99):
                    hora = ultimo - rng.choice((0, 0, 0, rng.randrange(400_000_000), -rng.randrange(1_500_000_000) * (rng.random() < 0.05)))
                    juntos.append([tag if rng.random() < 0.99 else rng.choice(("m3", "a/b", "tag0")), suyo[0] if rng.random() < 0.99 else "m1",
                                   str(hora if rng.random() < 0.97 else 0),
                                   [rng.uniform(-9, 9) if rng.random() < 0.995 else None for _ in range(3)] + giro()])
            return {"sample": "/tf", "t": str(ultimo), "clock": 1 if rng.random() < 0.02 else 0, "source": quien, "now": str(ultimo),
                    "real": str(real), "tf": juntos}

        def pregunta():
            ultimo = max(t.values())
            a, b = rng.choice(nombres), rng.choice(nombres)
            ats = [rng.choice(("LATEST", str(rng.choice(list(t.values())) + rng.choice((-1, 0, 1, -900, 5_000_000)) - rng.choice(
                (0, 0, 10 * sec, rng.randrange(12 * sec)))))) for _ in range(2)]
            hora = {"now": rng.choice((None, str(ultimo), str(ultimo + rng.randrange(4 * sec)))), "real": str(real)}
            if hora["now"] is None:
                del hora["real"]
            if rng.random() < 0.3:
                return {"lookup": {"source": a, "source_time": ats[0], "target": b, "target_time": ats[1], "fixed": rng.choice(nombres), **hora}}
            return {"lookup": {"source": a, "target": b, "at": ats[0], **hora}}

        con_relojes, casas = rng.random() < 0.5, ("127.0.0.1", "10.0.0.2", "10.0.0.3")
        casa = {k: rng.choice(casas) for k in t}
        cerca = (0, 7_999_999, 8_000_000, 9_000_000, 10_000_000, 10_000_001, 14_000_000, 2_250_000_000, 7200 * sec, rng.randrange(sec))
        antes = {k: rng.choice(cerca) for k in t}            # cuánto antes de su hora llega cada topic; casi siempre, lo mismo
        pasos += [pregunta() for _ in range(12)]
        for vuelta in range(400):
            k = rng.choice(list(t))
            avanza = paso[k] if rng.random() < 0.97 else rng.choice((sec, sec + 1, 2 * sec, 4 * sec))
            t[k] += avanza
            real += rng.choice((avanza, avanza // 3, 5_000_000))
            if rng.random() < 0.01:
                t[k] -= rng.choice((sec, sec + 1, 5 * sec))
            if rng.random() < 0.02:
                duenio[k] += 1
            otro = rng.random() < 0.05
            valor = ({"position": [rng.uniform(-9, 9) if rng.random() < 0.97 else rng.choice((None, "inf", "-inf"))
                                   for _ in (arbol["joints"] or [{"names": []}])[0]["names"]]} if k == "/j" else
                     {"pose": [rng.uniform(-9, 9) if rng.random() < 0.995 else None for _ in range(3)] + [
                         x * rng.choice((1, 1, 1, 1.0005, 1.002)) for x in giro()]})
            pasos.append({"sample": k, "t": str(t[k] - (rng.randrange(1, 300_000_000) if rng.random() < 0.05 else 0)
                                                - (3 * sec if otro and rng.random() < 0.5 else 0)),
                          "clock": 1 if rng.random() < 0.02 else 0, "source": 99 if otro else duenio[k], "now": str(t[k]), "real": str(real), **valor})
            if con_relojes:
                if rng.random() < 0.1:
                    antes[k] = rng.choice(cerca)
                pasos[-1] |= {"host": casa[k] if rng.random() < 0.98 else rng.choice(casas),
                              "wall": str(t[k] - antes[k] - rng.choice((0, 0, 3_000_000, 11_000_000)))}
                if rng.random() < 0.05:          # …y los relojes de las otras computadoras
                    pasos.append({"real": str(real), "clocks": {ip: [
                        f"c{ip[-1]}", None if rng.random() < 0.2 else str(rng.choice(cerca[:5] + cerca) * rng.choice((-1, 1))),
                        str(rng.choice((0, 600_000, 10_000_000, 10_000_001, 40_000_000))),
                        *[str(real - rng.randrange(8 * sec))] * (rng.random() < 0.7)]
                        for ip in casas[1:] if rng.random() < 0.8}})
            if rng.random() < 0.01:
                pasos.append({"wrong_type": "Imu", "topic": k, "source": rng.choice((duenio[k], 99)), "now": str(t[k]), "real": str(real)})
            if rng.random() < 0.004:             # otro árbol, a veces casi igual: se conserva lo que no cambió
                arbol = nuevo() if rng.random() < 0.3 else {**arbol, "frames": [
                    {**f, "hold_ms": 700} if f["kind"] == 1 else f for f in arbol["frames"]]}
                pasos.append({"tree": arbol})
            if tf and rng.random() < 0.3:
                pasos.append(de_tf())
                if con_relojes:
                    pasos[-1] |= {"host": rng.choice(casas), "wall": str(int(pasos[-1]["t"]) - rng.choice(cerca))}
            if tf and rng.random() < 0.01:
                pasos.append({"note": rng.choice(("silent", "nobody", "missing", "error", "new")), "topic": "/tf"} if rng.random() < 0.8 else
                             {"wrong_type": "Pose", "topic": "/tf", "source": 1, "now": str(t[k]), "real": str(real)})
            pasos += [pregunta() for _ in range(rng.choice((0, 0, 1, 2)))]
        fin = [{"counts": "/tf"}] * tf + [{"said": True}]
        return {"nombre": "al azar", "grabacion": grabacion, "clock": 0, "pasos": pasos + fin} | ({"tf": True} if tf else {})

    @staticmethod
    def python(caso) -> list:
        """Lo mismo que FRAMES_SCRIPT, con agmen.frames_buffer."""
        from test_frames_consulta import TestVectores, arbol, mensaje

        dicho, out = {}, []
        b = fb.Buffer(keep=None if caso["grabacion"] else fb.HISTORY_NS, say=dicho.setdefault, recorded=caso["grabacion"],
                      tf=caso.get("tf", False))
        for p in caso["pasos"]:
            if "tree" in p:
                for f in (tree := json.loads(json.dumps(p["tree"])))["frames"]:
                    f["axis"] = [math.nan if x is None else x for x in f.get("axis", (0.0, 0.0, 0.0))]
                out.append(b.set_tree(arbol(tree)))
            elif "wrong_type" in p:
                out.append(b.wrong_type(p["topic"], p["wrong_type"], p["source"], int(p["now"]), int(p["real"])))
            elif "sample" in p:
                out.append(b.add(p["sample"], int(p["t"]), p["clock"], p["source"], mensaje(p), int(p["now"]), int(p["real"]),
                                 p.get("host", ""), int(p["wall"]) if "wall" in p else None))
            elif "note" in p:
                f = b.feed(p["topic"])
                if f is not None:
                    f.note = p["note"]
                out.append(None)
            elif "counts" in p:
                f = b.feed(p["counts"])
                out.append(f and [f.received, f.used, dict(f.discarded)])
            elif "clocks" in p:
                out.append(b.set_clocks({ip: relojes.Reloj(n, None if d is None else int(d), *map(int, mas))
                                         for ip, (n, d, *mas) in p["clocks"].items()},
                                        int(p["real"])))
            elif "said" in p:
                out.append(list(dicho.values()))
            else:
                r = TestVectores.preguntar(b, **p["lookup"]) if "fixed" not in p["lookup"] or "real" not in p["lookup"] else \
                    b.lookup_two(*TestFramesJs.dos(p["lookup"]))
                t = None if r.transform is None else [*vars(r.transform.translation).values(), *vars(r.transform.rotation).values()]
                out.append({"ok": bool(r), "reason": r.reason, "text": r.text, "age": None if math.isnan(r.age) else r.age, "held": r.held,
                            "transform": t, "clock_warning": r.clock_warning})
        return out

    @staticmethod
    def dos(x):
        def ns(t):
            return fb.LATEST if t == "LATEST" else int(t)
        return x["source"], ns(x["source_time"]), x["target"], ns(x["target_time"]), x["fixed"], int(x["now"]), int(x["real"])

    def comparar(self, casos, texto=lambda t: t) -> dict:
        got, motivos = json.loads(self.node(FRAMES_SCRIPT, json.dumps({"casos": casos}))), {}
        for n, (caso, salen) in enumerate(zip(casos, got["casos"], strict=True)):
            self.assertIsInstance(salen, list, salen)
            for i, (p, r, e) in enumerate(zip(caso["pasos"], salen, self.python(caso), strict=True)):
                donde = f"caso {n}, paso {i}: {json.dumps(p)[:300]}\njs: {r}\npy: {e}"
                if "said" in p:
                    self.assertEqual(list(map(texto, r)), list(map(texto, e)), donde)
                elif "lookup" not in p:
                    self.assertEqual(r, e, donde)
                else:
                    motivos[e["reason"]] = motivos.get(e["reason"], 0) + 1
                    self.assertEqual((r["ok"], r["reason"], texto(r["text"]), r["held"]), (e["ok"], e["reason"], texto(e["text"]), e["held"]), donde)
                    self.assertEqual((r["age"], r["clock_warning"]), (e["age"], e["clock_warning"]), donde)
                    if e["clock_warning"]:
                        motivos["reloj"] = motivos.get("reloj", 0) + 1
                    if e["ok"]:
                        self.cerca(r["transform"], e["transform"], donde)
        return motivos

    def test_al_azar_igual_que_python(self):
        rng = random.Random(13)
        motivos = self.comparar([self.al_azar(rng, 0) for _ in range(40)])
        self.assertGreater(motivos[""], 2500)
        self.assertGreater(min(motivos[k] for k in ("NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "OTHER_CLOCK", "reloj")), 20, motivos)

    def test_al_azar_con_tf_igual_que_python(self):
        rng = random.Random(18)
        motivos = self.comparar([self.al_azar(rng, 0, tf=True) for _ in range(40)])
        self.assertGreater(motivos[""], 1500)
        self.assertGreater(min(motivos[k] for k in ("NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "OTHER_CLOCK", "reloj")), 20, motivos)

    @staticmethod
    def odom(hold: int, muestras, preguntas, grabacion: bool) -> dict:
        """odom → base por /odom. Cada muestra: (segundo, source_id); cada pregunta: (segundo, ahora)."""
        def ns(s):
            return None if s is None else str(round(s * 1e9))

        base = {"name": "base", "parent": "odom", "kind": 1, "topic": "/odom", "hold_ms": hold}
        pregunta = [{"lookup": {"source": "base", "target": "odom", "at": ns(at), "now": ns(now)}} for at, now in [(0, None), *preguntas]]
        return {"grabacion": grabacion, "clock": 0, "pasos": [{"tree": {"frames": [{"name": "odom", "kind": 0}, base]}}, pregunta[0]] + [
            {"sample": "/odom", "t": ns(t), "clock": 0, "source": quien, "pose": [t, 0, 0, 0, 0, 0, 1], "now": ns(t), "real": ns(t)}
            for t, quien in muestras] + pregunta[1:]}

    def test_casos_que_no_estan_en_los_vectores(self):
        """Cada uno, igual que Python: una marca de cambio de dueño que un reinicio borra; un hueco de más de 10 s; y un
        marco sostenido al que le preguntan por el futuro."""
        reinicio = [(0, 1), (2, 1), (9, 2), (1, 2), (4, 2)]
        self.assertEqual(self.comparar([self.odom(0, reinicio, [(2.5, None)], True)]), {"NO_DATA": 2})
        self.assertEqual(self.comparar([self.odom(5000, reinicio, [(2.5, None)], True)]), {"NO_DATA": 1, "": 1})
        self.comparar([self.odom(h, [(0, 1), (12, 1)], [(11, None)], True) for h in (0, 40)])
        self.comparar([self.odom(3000, [(9.9, 1), (10, 1)], [(14, 12), (14, 14), (12, 12), (16, 15)], False)])

    def test_un_historial_largo(self):
        """Dos minutos a 50 Hz, donde nada vale lo mismo: el historial se recorre muchas veces y nunca mezcla lo de una hora
        con lo de otra."""
        rng = random.Random(17)
        arbol = {"frames": [{"name": "odom", "kind": 0}, {"name": "base", "parent": "odom", "kind": 1, "topic": "/odom"},
                            {"name": "j", "parent": "base", "kind": 2, "joint": "j", "axis": [0, 0, 1]}],
                 "joints": [{"name": "g", "state": "/j", "names": ["j"]}]}
        pasos = [{"tree": arbol}, {"lookup": {"source": "j", "target": "odom", "at": "0", "now": None}}]
        for i in range(6000):
            t = str(i * 20_000_000)
            comun = {"t": t, "clock": 0, "source": 1, "now": t, "real": t}
            pasos += [{"sample": "/odom", "pose": [i, -i, 0.5 * i, 0, 0, 0, 1], **comun}, {"sample": "/j", "position": [i * 0.01], **comun}]
            if i % 9 == 0:
                pasos.append({"lookup": {"source": "j", "target": "odom", "at": str(max(0, i * 20_000_000 - rng.randrange(10_000_000_000))), "now": t}})
        self.assertEqual(self.comparar([{"grabacion": False, "clock": 0, "pasos": pasos}]), {"NO_DATA": 1, "": 667})

    def test_tramos_al_azar(self):
        """split_restarts: corridas cortas y largas, topics lentos, intrusos y mensajes que no cuentan."""
        rng, sec, casos = random.Random(16), 1_000_000_000, []
        for _ in range(300):
            paso = {k: rng.choice((50, 200, 1000, 2500)) * 1_000_000 for k in ("/a", "/b", "/c")}
            sigue, mensajes, llego, base = dict.fromkeys(paso, 0), [], 0, rng.choice((0, 1_790_000_000_123_456_789))
            for corrida in range(rng.randint(1, 4)):
                fin, inicio = rng.choice((1, 3, 8, 20)) * sec, llego
                sigue = {k: rng.randrange(p) for k, p in paso.items()}
                while min(sigue.values()) < fin:
                    k = min(sigue, key=sigue.get)
                    t = base + sigue[k]
                    llego = inicio + sigue[k] if rng.random() < 0.5 else max(llego, sigue[k])
                    if rng.random() < 0.05:
                        mensajes.append([k, None if rng.random() < 0.5 else str(t - rng.choice((0, 2, 50)) * sec), 77, str(llego)])
                    mensajes.append([k, str(t - (rng.randrange(sec) if rng.random() < 0.03 else 0)), corrida if k == "/a" else 5, str(llego)])
                    sigue[k] += paso[k]
            casos.append({"mensajes": mensajes, "silence": {"/b": 2 * sec} if rng.random() < 0.3 else {}})
        got, partidas = json.loads(self.node(FRAMES_SCRIPT, json.dumps({"tramos": casos})))["tramos"], 0
        for caso, salen in zip(casos, got, strict=True):
            entran = [(t, None if x is None else int(x), f, int(now)) for t, x, f, now in caso["mensajes"]]
            self.assertEqual(salen, [{"ranges": x.ranges, "first": None if x.first is None else str(x.first),
                                      "last": None if x.last is None else str(x.last)} for x in fb.split_restarts(entran, caso["silence"])])
            partidas += len(salen) > 1
        self.assertGreater(partidas, 100)

    def test_con_la_hora_de_hoy(self):
        """En 2026 un ns no cabe en un double: las respuestas son las mismas, y los textos también, salvo las cifras de las
        horas (Python las pasa por un double)."""
        rng, numeros = random.Random(14), re.compile(r"\d+\.\d+ s")
        motivos = self.comparar([self.al_azar(rng, 1_790_000_000_123_456_789) for _ in range(15)], lambda t: numeros.sub("# s", t))
        self.assertGreater(motivos[""], 500)

    def test_nombres_y_numeros_en_los_textos(self):
        """El nombre más parecido y los números, escritos como Python."""
        rng = random.Random(15)
        letras = "abcdeáñAB_12 ßẞıİσς\u0430\U0001f916\u0301"
        nombres = ["".join(rng.choices(letras, k=rng.randint(1, 9))) for _ in range(60)] + ["x" * 150 + "ab" * 40, "base_link", "BASE_LINK",
                                                                                          "\uff42ase_link", "a\u200bb", "c\u00e1mara"]
        pares = [(rng.choice(nombres), rng.sample(nombres, rng.randint(0, 12))) for _ in range(600)]
        pares += [("bas\u0435_link", ["base_link"]), ("ca\u0301mara", ["c\u00e1mara"]), ("ab" * 40 + "x" * 170, [nombres[60]]), ("ab", ["a\u200bb"]),
                  ("y" * 5000, ["a"]), ("base_link", ["\uff42ase_link"]),
                  ("abcd", ["abce", "abcf"]), ("abcd", ["abcf", "abce"])]
        ejes = [[0.0, -0.0, 0.0], [1e-320, 0.0, 0.0], [None, 0.0, 1e-7], [1.5, None, -1e16], [123456789012345.0, None, 1e-4], [1e-5, None, 1e15]]
        medidas = [0.5, 2, 1.0015, 1.00125, 1e5, 1e6, 1234565, 1e200, 1.5e-7, 0.99895, 12345.65, 0]
        base = {"frames": [{"name": "r", "kind": 0}], "joints": [], "topics": []}

        def mide(x):
            return {**base, "frames": base["frames"] + [{"name": "a", "parent": "r", "kind": 0, "rotation": [0, 0, 0, x]}]}

        def eje(v):
            return {**base, "frames": base["frames"] + [{"name": "a", "parent": "r", "kind": 2, "joint": "a", "axis": v}],
                    "joints": [{"name": "g", "state": "/j", "names": ["a"]}]}

        def pide(a):
            return {"lookup": {"source": a, "target": "r", "at": "0", "now": None}}

        pasos = []
        for name, hay in pares:
            pasos += [{"tree": {**base, "frames": [{"name": n, "kind": 0} for n in dict.fromkeys(hay)]}}, pide(name)]
        for m in medidas:
            pasos += [{"tree": mide(m)}, pide("a")]
        for v in ejes:
            pasos += [{"tree": eje(v)}, pide("a")]
        motivos = self.comparar([{"grabacion": False, "clock": 0, "pasos": pasos, "sin_revisar": True}])
        self.assertGreater(motivos["UNKNOWN_FRAME"], 400)
        # los segundos: con 1, 3, 6 y 9 decimales, y las mitades exactas
        horas = [rng.randrange(10**rng.randint(1, 15)) * rng.choice((1, -1)) for _ in range(3000)] + [
            k * 62_500_000 for k in range(200)] + [k * 500_000 for k in range(400)]
        got = json.loads(self.node("""const F = require(process.argv[2]), t = JSON.parse(require("fs").readFileSync(0, "utf8"));
process.stdout.write(JSON.stringify(t.map((x) => [1, 3, 6, 9].map((d) => F.seconds(BigInt(x), d)))));""", json.dumps(horas)))
        self.assertEqual(got, [[fb.seconds(t, d) for d in (1, 3, 6, 9)] for t in horas])

    # --- un /frames que llegó ---
    ARBOL = FRAMES_TREE + r"""
const { casos } = JSON.parse(require("fs").readFileSync(0, "utf8"));
process.stdout.write(JSON.stringify(casos.map((c) => {
  const t = Object.fromEntries(Object.entries(c.tree).map(([k, x]) => [k, c.veces && c.veces[k] ? Array(c.veces[k]).fill(x[0]) : x]));
  const m = tree({ joints: [], topics: [], ...t }), said = [], b = new F.Buffer({ say: (k, text) => said.push(text) });
  const used = b.set_tree(m);
  let r;
  try { r = F.checked_tree(m); } catch (e) {
    if (e instanceof F.BadTree) return { error: e.message, used, said, had: b.has_tree };
    throw e;
  }
  return { frames: r.tree.frames.map((f) => f.name), joints: r.tree.joints.map((g) => [g.name, g.kp.length, g.kd.length]),
           topics: r.tree.topics.map((x) => x.topic), problems: r.problems, used, said, had: b.has_tree, same: r.tree.frames.every((f) => m.frames.includes(f)),
           alone: b.set_tree(r.tree) && F.checked_tree(r.tree).problems };
})));
"""

    def arboles(self, casos) -> None:
        for caso, r in zip(casos, json.loads(self.node(self.ARBOL, json.dumps({"casos": casos}))), strict=True):
            with self.subTest(caso["nombre"]):
                quiere = {k: v for k, v in caso.items() if k not in ("nombre", "tree", "veces")}
                self.assertEqual({k: r[k] for k in quiere}, quiere)
                if "error" in quiere:                       # nada: sigue el anterior, y se dice
                    self.assertEqual((r["used"], r["had"], r["said"]), (False, False, [f"⚠ no uso el /frames que llegó: {r['error']}"]))
                else:                                       # lo que queda, intacto, y ya no tiene problemas
                    self.assertEqual((r["used"], r["had"], r["said"]), (True, True, [f"⚠ /frames: {p}" for p in quiere["problems"]]))
                    self.assertEqual((r["same"], r["alone"]), (True, []))

    def test_los_arboles_que_llegan(self):
        """tests/vectors/marcos_arbol.json: lo mismo que agmen.frames_tree.checked_tree."""
        self.arboles(json.loads(ARBOLES.read_text(encoding="utf-8"))["casos"])

    def test_arboles_al_azar_igual_que_python(self):
        from test_frames_arbol import generador

        g, rng, casos, malos, tirados = generador(), random.Random(18), [], 0, 0
        raros = ["", " ", "a b", "á", "a\u0301", "\u00e1", "x/y", "/", "it's", '"', "\\", "\x00", "\x7f", "\ufeff", "\x85", "\u2028", "__proto__",
                 "ﬁ", "🤖" * 201, "z" * 200, "z" * 201, "\n" * 70 + "'", "\ue000", "-a", "a:b", "valueOf", "\ud7ff", "\U0001f1f2\U0001f1fd", "a" * 64, "a" * 65]
        letras = "ab/:-_. '\"\\,=áñ\u0301\u200b\n\x01\U0001f916\U000e0001\u212b"
        for n in range(1500):
            nombres = [f"m{i}" for i in range(rng.randint(1, 12))]
            def nombre(suelto=0.05):
                x = rng.random()
                if x < suelto:
                    return rng.choice(raros)
                return "".join(rng.choices(letras, k=rng.randint(1, 90))) if x < 1.5 * suelto else rng.choice(nombres)
            def topic():
                return rng.choice(["/a", "/b", "/c", "/d", "/e/f"] * 6 + ["", "/a/", "a", "/á", "/frames", "/clock", "/tf", "/mux/", "/mux/a",
                                                                        "/mux", "1.2.3.4:5", "/" + "y" * 400, "/a\n", nombre(0.5)])
            def numero(x=0.0):
                return x if rng.random() < 0.97 else rng.choice((math.nan, math.inf, -math.inf, 1e-320, 1e308, -0.0, 0.1, 1 / 3))
            def marco(i):
                kind = rng.choice((0, 0, 1, 2) * 50 + (7,))
                f = {"name": nombre() if i and rng.random() < 0.1 else f"m{i}", "kind": kind,
                     "parent": "" if not i else nombre(0.03) if rng.random() < 0.15 else f"m{rng.randrange(i)}",
                     "topic": topic() if kind == 1 or rng.random() < 0.1 else ""}
                if rng.random() < 0.02:
                    f["parent"] = ""
                if kind != 1 and f["parent"] or rng.random() < 0.05:
                    f["translation"] = [numero(rng.uniform(-3, 3)) for _ in range(3)]
                    f["rotation"] = rng.choice(([0.0, 0.0, numero(0.6), 0.8], [numero(), 0.0, 0.0, numero(1.0)], 
                                                [0.0, 0.0, 0.0, rng.uniform(0.9985, 1.0015)]))
                if kind == 2:
                    f.update(joint=rng.choice((nombre(0.1), "j0", "j1", "j2")), axis=[numero(), numero(1.0), numero()],
                             joint_type=rng.choice((0, 1) * 50 + (2,)))
                return f
            tree = {"frames": [marco(i) for i in range(rng.randint(1, 14))],
                    "joints": [{"name": rng.choice(("g1", "g2", "g3", "g4", nombre(0.1))), "state": topic(), "command": rng.choice(("", topic())),
                                "names": rng.sample(["j0", "j1", "j2", "j3", "m1"], rng.randint(1, 3)) + [nombre(0.3)] * (rng.random() < 0.2),
                                "kp": [rng.choice((1.0,) * 9 + (math.nan, math.inf)) for _ in range(rng.choice((0, 1, 2)))]} for _ in range(rng.randint(0, 4))],
                    "topics": [{"topic": topic(), "frame": nombre()} for _ in range(rng.randint(0, 5))]}
            quiere = g.respuesta(tree)
            malos += bool(quiere.get("problems"))
            tirados += "error" in quiere
            casos.append({"nombre": f"al azar {n}", "tree": json.loads(g.en_json(tree)), **quiere})
        self.assertGreater(malos, 1000)
        self.assertGreater(tirados, 50)
        self.assertGreater(len({len(c.get("frames", ())) for c in casos}), 8)
        self.arboles(casos)

    def test_el_mismo_arbol_no_cuesta(self):
        """/frames sale cada segundo. Igual al anterior (aunque sea otro objeto), no se rehace nada; con un cambio, se
        conserva el historial de lo que no cambió. Y una cadena de 2000 marcos, todos consultados, no congela la página."""
        out = json.loads(self.node(FRAMES_TREE + r"""
let calls = 0;
const said = [], b = new F.Buffer({ say: (k, t) => said.push(t), on_topics() { calls++; } });
const robot = (more = {}, group = {}) => tree({ frames: [{ name: "r", kind: 0 }, { name: "a", parent: "r", kind: 1, topic: "/a", ...more },
  { name: "j", parent: "a", kind: 2, joint: "j", axis: [0, 0, 1] }], joints: [{ name: "g", state: "/j", names: ["i", "j"], ...group }] });
const ask = (source, at = F.LATEST) => b.lookup({ source, target: "r", at }), out = { calls: [] }, step = () => out.calls.push(calls);
b.set_tree(robot()); step();
ask("a"); step(); ask("a"); step(); ask("j"); step(); b.lookup({ source: "j", target: "a", at: F.LATEST }); step();
b.add("/a", 5n, 0, 1, { position: v([1, 2, 3]), orientation: q([0, 0, 0, 1]) }); b.add("/j", 5n, 0, 1, { position: [0, 1] });
const path = b.path("a", "r");
b.set_tree(robot()); step();
out.same = b.path("a", "r") === path;
b.set_tree(robot({ hold_ms: 5 })); step();
out.other = [b.path("a", "r") === path, b.topics(), ask("a").ok, ask("j").ok];
const lugar = (frame) => { const t = robot({ hold_ms: 5 }); t.topics.push({ topic: "/laser", frame }); return t; }, history = b.feed("/a").tracks[0].history;
b.set_tree(lugar("a")); out.where = [b.frame_of("/laser")];                // solo cambia el marco de un topic
b.set_tree(lugar("j")); out.where.push(b.frame_of("/laser"), b.frame_of("/imu"));
b.set_tree(robot({ hold_ms: 5 })); out.where.push(b.frame_of("/laser"), b.feed("/a").tracks[0].history === history && ask("a").ok);
b.set_tree(robot({}, { names: ["i", "j", "k"] }));                    // otro mensaje: lo de antes no se sabe leer con el nuevo
out.names = [ask("a").ok, ask("j").reason, b.feed("/j").count];
b.set_tree(robot({}, { names: ["j", "i"] }));
out.moved = ask("j").reason;
const big = tree({ frames: Array(2001).fill({ name: "x", kind: 0 }) });
out.big = [b.set_tree(big), b.set_tree(big), ask("a").ok, said.length, said[0]];
const N = 1999, chain = (last) => tree({ frames: [{ name: "r", kind: 0 }, ...Array.from({ length: N }, (_, i) => ({
  name: `m${i}`, parent: i ? `m${i - 1}` : "r", kind: i % 2, ...(i % 2 ? { topic: `/t${i}`, hold_ms: i === N - 2 ? last : 0 } : {}) }))] });
const c = new F.Buffer(), first = chain(0);
const ms = (f) => { const t = process.hrtime.bigint(); f(); return Number(process.hrtime.bigint() - t) / 1e6; };
c.set_tree(first);
for (let i = 0; i < N; i++) c.lookup({ source: `m${i}`, target: "r", at: F.LATEST });
const again = chain(0), changed = chain(9);
Object.assign(out, { topics: c.topics().length, again: ms(() => c.set_tree(again)), changed: ms(() => c.set_tree(changed)), topics2: c.topics().length });
process.stdout.write(JSON.stringify(out));
"""))
        self.assertEqual(out["calls"], [1, 2, 2, 3, 3, 3, 4])                       # (solo cuando hay topics nuevos, o cambió el árbol)
        self.assertTrue(out["same"])
        self.assertEqual(out["other"], [False, ["/a", "/j"], True, True])
        self.assertEqual(out["where"], ["a", "j", None, None, True])
        self.assertEqual((out["names"], out["moved"]), ([True, "NO_DATA", 3], "NO_DATA"))
        self.assertEqual(out["big"], [False, False, True, 2, "⚠ no uso el /frames que llegó: trae 2001 marcos y el máximo es 2000"])
        self.assertEqual((out["topics"], out["topics2"]), (999, 999))
        self.assertLess(out["again"], 100)                                       # (unos 5 ms, y antes 24 s)
        self.assertLess(out["changed"], 3000)

    def test_lo_que_no_es_un_FrameTree(self):
        out = json.loads(self.node(FRAMES_TREE + r"""
const b = new F.Buffer({ say() {} }), good = () => tree({ frames: [{ name: "r", kind: 0 }], joints: [{ name: "g", state: "/s", names: ["j"] }],
                                                           topics: [{ topic: "/x", frame: "r" }] });
b.set_tree(good());
const change = (f) => { const t = good(); f(t); return t; };
const cases = [null, undefined, "x", 3, [good()], {}, { position: v([0, 0, 0]) }, change((t) => { t.joints = null; }), change((t) => { t.frames[0] = null; }),
  change((t) => { t.frames[0].name = 3; }), change((t) => { delete t.frames[0].rotation; }), change((t) => { t.frames[0].translation.z = "0"; }),
  change((t) => { t.frames[0].hold_ms = NaN; }), change((t) => { t.frames[0].kind = 0n; }),
  change((t) => { t.joints[0].names = "j"; }), change((t) => { t.joints[0].names = [1]; }),
  change((t) => { t.joints[0].kp = undefined; }), change((t) => { t.topics[0] = { topic: "/x" }; })];
const typed = change((t) => { t.joints[0].kp = Float32Array.of(1); });
process.stdout.write(JSON.stringify({ errors: cases.map((x) => fails(() => b.set_tree(x))), other: fails(() => F.checked_tree({})),
  ok: b.lookup({ source: "r", target: "r", at: 0n }).ok, typed: F.checked_tree(typed).problems }));
"""))
        comun = "va un FrameTree (el mensaje de /frames, como lo decodifica agmen.js) y "
        for e, dice in zip(out["errors"], (
                "llegó null", "llegó undefined", "llegó string", "llegó number", "llegó una lista: si son las filas de decodeRows, pásale la primera",
                "frames no es una lista", "frames no es una lista", "joints no es una lista", "frames[0] no es un objeto", "frames[0].name no es un texto",
                "en frames[0].rotation falta el número x", "en frames[0].translation falta el número z", "frames[0].hold_ms no es un entero de 32 bits",
                "frames[0].kind no es un entero de 32 bits", "joints[0].names no es una lista de textos", "joints[0].names no es una lista de textos",
                "joints[0].kp no es una lista de números", "topics[0].frame no es un texto"), strict=True):
            self.assertEqual(e, f"TypeError: set_tree: {comun}{dice}")
        self.assertEqual((out["other"], out["ok"], out["typed"]), (f"TypeError: checked_tree: {comun}frames no es una lista", True, []))

    def test_un_arbol_mal_armado_nunca_es_un_bucle(self):
        """Sin revisar (el Buffer de Python tampoco lo revisa), un árbol mal armado da su motivo; igual que Python."""
        a, b = {"name": "a", "parent": "b", "kind": 0}, {"name": "b", "parent": "a", "kind": 0}
        def pide(x, y):
            return {"lookup": {"source": x, "target": y, "at": "0", "now": None}}

        ciclos = [{"tree": {"frames": [a, b, {"name": "c", "parent": "c", "kind": 0}, {"name": "d", "parent": "zz", "kind": 0}]}},
                  pide("a", "b"), pide("b", "a"), pide("c", "c"), pide("d", "d"), pide("a", "c")]
        mezcla = [{"tree": {"frames": [{"name": "r", "kind": 0}, {"name": "p", "parent": "r", "kind": 1, "topic": "/x"},
                                       {"name": "j", "parent": "r", "kind": 2, "joint": "j", "axis": [0, 0, 1]}],
                            "joints": [{"name": "g", "state": "/x", "names": ["j"]}]}}, pide("p", "r"), pide("j", "r"), pide("p", "r")]
        motivos = self.comparar([{"grabacion": False, "clock": 0, "pasos": pasos, "sin_revisar": True} for pasos in (ciclos, mezcla)])
        self.assertEqual(motivos, {"NO_PATH": 6, "NO_DATA": 2})

    def test_como_unir_dos_raices(self):
        raices = ["map", "odom", "world", "r", "s"]
        pasos = [{"tree": {"frames": [{"name": n, "kind": 0} for n in raices]}}] + [
            {"lookup": {"source": a, "target": b, "at": "0", "now": None}} for a in raices for b in raices if a != b]
        self.assertEqual(self.comparar([{"grabacion": False, "clock": 0, "pasos": pasos}]), {"NO_PATH": 20})

    def test_el_ejemplo_de_arriba(self):
        """El código del encabezado, tal cual, con dos publicadores de /frames: se usa el del primero, con su reloj, hasta que
        calla 3 s de verdad. La hora de Agmen está detenida, como al reiniciar el simulador."""
        js = FRAMES_JS.read_text(encoding="utf-8")
        crea = re.search(r"^//   (const F = AgmenFrames, .*)$", js, re.M).group(1)
        usa = re.search(r"^//   (if \(quien\.takes.*)$", js, re.M).group(1)
        out = json.loads(self.node(f"globalThis.AgmenFrames = require(process.argv[2]);\n{FRAMES_TREE.split(chr(10), 2)[2]}{crea}\n" + r"""
const S = 1000000000n, seen = [];
const llega = (t, name, sourceId, clock) => { const now = 100n * S, real = t * S / 10n, env = { sourceId, clock }, fila = tree({ frames: [{ name, kind: 0 }] });
  """ + usa + r"""
  seen.push([b.lookup({ source: name, target: name, at: 0n }).ok, b.clock]); };
llega(0n, "a", 7n, 1); llega(5n, "b", 8n, 0); llega(10n, "a", 7, 1);           // (7 y 7n son el mismo)
llega(39n, "b", 8n, 0); llega(41n, "b", 8n, 0); llega(45n, "a", 7n, 1);
process.stdout.write(JSON.stringify(seen));
"""))
        self.assertEqual(out, [[True, 1], [False, 1], [True, 1], [False, 1], [True, 0], [False, 0]])

    # --- lo que es solo de JavaScript ---
    def test_el_reloj_es_un_numero(self):
        out = json.loads(self.node(FRAMES_TREE + r"""
const b = new F.Buffer({ say() {} });
b.set_tree(tree({ frames: [{ name: "r", kind: 0 }, { name: "a", parent: "r", kind: 1, topic: "/a" }] }));
const ask = () => b.lookup({ source: "a", target: "r", at: F.LATEST }), pose = { position: v([1, 2, 3]), orientation: q([0, 0, 0, 1]) };
ask();
const errors = [0n, undefined, null, "0", 0.5].map((c) => fails(() => b.add("/a", 5n, c, 1, pose)));
errors.push(fails(() => { b.clock = 0n; }), fails(() => { b.clock = undefined; }));
const none = b.feed("/a").received, raro = [b.add("/a", 5n, 9, 1, pose), ask().reason];
b.clock = 1;
process.stdout.write(JSON.stringify({ errors, none, raro, simulado: [b.clock, b.add("/a", 6n, 1, 1, pose), ask().ok] }));
"""))
        for e, llego in zip(out["errors"], ("0n", "undefined", "null", '"0"', "0.5", "0n", "undefined"), strict=True):
            self.assertRegex(e, rf"^TypeError: (add: )?clock es un número: 0 real, .*\(env\.clock\); llegó {re.escape(llego)}$")
        self.assertEqual((out["none"], out["raro"], out["simulado"]), (0, [False, "OTHER_CLOCK"], [1, True, True]))

    def test_apply_dice_que_llego(self):
        """Todas las formas de dar los puntos, también una lista de { x, y, z }; y lo que no es un punto, con su porqué."""
        out = json.loads(self.node(FRAMES_TREE + r"""
const b = new F.Buffer();
b.set_tree(tree({ frames: [{ name: "r", kind: 0 }, { name: "a", parent: "r", kind: 0, translation: [10, 20, 30] }] }));
const r = b.lookup({ source: "a", target: "r", at: F.LATEST }), p = v([1, 2, 3]);
const plain = (x) => JSON.parse(JSON.stringify(x, (k, y) => typeof y === "bigint" ? `${y}n` : ArrayBuffer.isView(y) ? Array.from(y) : y));
process.stdout.write(JSON.stringify({
  ok: [[p, p], [p, p, p], [p, [1, 2, 3]], [Float32Array.of(1, 2, 3)], { shape: [1n, 3n], data: Float32Array.of(1, 2, 3) },
    { shape: [3], data: Int8Array.of(1, 2, 3) }, new Float32Array(0), []].map((x) => plain(r.apply(x))),
  bad: [null, undefined, "abc", 7, 3n, {}, { x: 1, y: 2 }, { x: "1", y: 2, z: 3 }, [1, 2], [1, 2, 3, 4], [1, 2, 3, 4, 5, 6], Array(300).fill(0),
    [1, "2", 3], [1n, 2n, 3n], [null, p], [p, null], [p, { x: 1, y: 2 }], [[1, 2, 3], [1, 2]], [p, 5], new Float32Array(4), new BigInt64Array(3),
    new DataView(new ArrayBuffer(24)), { shape: [3, 2], data: new Float32Array(6) }, { shape: [9, 3], data: new Float32Array(9) }, { shape: [], data: new Float32Array(1) }].map((x) => fails(() => r.apply(x))),
  vector: fails(() => r.apply_vector([1, 2])),
  pose: [null, p, { position: p, orientation: q([0, 0, 0, 2]) }, { position: v([NaN, 0, 0]), orientation: q([0, 0, 0, 1]) }].map((x) => fails(() => r.apply_pose(x))),
}));
"""))
        yo, lista = {"x": 11, "y": 22, "z": 33}, [11, 22, 33]
        self.assertEqual(out["ok"], [[yo] * 2, [yo] * 3, [yo, lista], [lista], {"shape": ["1n", "3n"], "data": lista}, {"shape": [3], "data": lista},
                                     [], []])
        formas = "va un punto [x, y, z] o { x, y, z }, una lista de puntos, un TypedArray con x, y, z seguidos o un tensor N×3; llegó "
        uno, de = "un punto va con 3 números, [x, y, z] o { x, y, z }; llegó ", "de la lista va con 3 números, [x, y, z] o { x, y, z }; llegó "
        for e, dice in zip(out["bad"], (
                f"TypeError: apply: {formas}null", f"TypeError: apply: {formas}undefined", f'TypeError: apply: {formas}"abc"', f"TypeError: apply: {formas}7",
                f"TypeError: apply: {formas}3n", f"TypeError: apply: {uno}{{}}", f"TypeError: apply: {uno}{{ x, y }}",
                f"TypeError: apply: {uno}{{ x, y, z }}",
                f"RangeError: apply: {uno}[1, 2]. Agrega z = 0", f"RangeError: apply: {uno}[1, 2, 3, 4]",
                f"RangeError: apply: {uno}[1, 2, 3, 4, 5, 6]. Si son varios puntos seguidos, van en un Float64Array",
                f"RangeError: apply: {uno}una lista de 300. Si son varios puntos seguidos, van en un Float64Array", f'RangeError: apply: {uno}[1, "2", 3]',
                f"RangeError: apply: {uno}[1n, 2n, 3n]", f"RangeError: apply: {uno}[null, {{ x, y, z }}]. Agrega z = 0",
                f"TypeError: apply: el punto 1 {de}null", f"TypeError: apply: el punto 1 {de}{{ x, y }}",
                f"RangeError: apply: el punto 1 {de}[1, 2]. Agrega z = 0",
                f"TypeError: apply: el punto 1 {de}5", "RangeError: apply: el arreglo trae 4 números y van de 3 en 3 (x, y, z)",
                "TypeError: apply: el arreglo va con números, no con enteros de 64 bits", f"TypeError: apply: {formas}un DataView",
                "RangeError: apply: el tensor mide 3×2 y su última dimensión debe ser 3 (x, y, z). Agrega z = 0",
                "RangeError: apply: el tensor dice que mide 9×3 y trae 9 números",
                "RangeError: apply: el tensor mide 0 y su última dimensión debe ser 3 (x, y, z)"),
                strict=True):
            self.assertEqual(e, dice)
        self.assertEqual(out["vector"], f"RangeError: apply_vector: {uno}[1, 2]. Agrega z = 0")
        for e, dice in zip(out["pose"], ("TypeError: apply_pose: va una Pose", "TypeError: apply_pose: va una Pose",
                                         "Error: apply_pose: esa pose no sirve (su cuaternión mide 2", "Error: apply_pose: esa pose no sirve (trae NaN"), strict=True):
            self.assertTrue(e.startswith(dice), e)

    def test_lo_que_nadie_miraba(self):
        """Un Transform, un hold_ms de más de 2^31, un mensaje sin números, un error de quien lo usa, un hueco visto desde
        FrameError, un topic llamado __proto__, los segundos de más de 26 días y los avisos de la consola, que no se acumulan sin fin."""
        out = json.loads(self.node(FRAMES_TREE + r"""
const S = 1000000000n, one = q([0, 0, 0, 1]);
let boom = false;
const b = new F.Buffer({ say() {}, on_topics() { if (boom) throw new RangeError("mío"); } });
b.set_tree(tree({ frames: [{ name: "r", kind: 0 }, { name: "a", parent: "r", kind: 1, topic: "/a", hold_ms: 3000000000 },
                           { name: "b", parent: "r", kind: 1, topic: "/b" }] }));
const ask = (source, at = F.LATEST) => b.lookup({ source, target: "r", at });
ask("a");
const out = { transform: [b.add("/a", S, 0, 1, { translation: v([1, 2, 3]), rotation: one }), ask("a").transform.translation],
              hold: ask("a", 2999999n * S).ok };
out.text = [{ position: { x: "1", y: 2, z: 3 }, orientation: one }, { position: { x: 1, y: 2 }, orientation: one }, { position: v([1, 2, 3]) }]
  .map((m) => fails(() => b.add("/a", 2n * S, 0, 1, m)));
out.after = b.feed("/a").received;
boom = true;
out.mine = fails(() => ask("b"));
boom = false;
ask("b");
for (const t of [1n, 2n, 9n]) b.add("/b", t * S, 0, 1, { position: v([0, 0, 0]), orientation: one });
const gap = ask("b", 5n * S);
let thrown;
try { gap.apply([0, 0, 0]); } catch (e) { thrown = e; }
out.gap = [gap.reason, F.waits(gap), thrown.reason, F.waits(thrown), F.waits(ask("b", 10n * S))];
out.proto = F.split_restarts([["__proto__", 5n * S, 1, 0], ["__proto__", 0n, 1, S]]).map((s) => Object.entries(s.ranges));
out.seconds = [(1n << 52n) + 1n, (1n << 53n) - 1n, (1n << 58n) + 1n, -(1n << 62n) - 1n].map((t) => [t.toString(), F.seconds(t, 9)]);
const warned = [], warn = console.warn;
console.warn = (t) => warned.push(t);
const c = new F.Buffer(), bad = (i) => tree({ frames: [{ name: `m${i}`, parent: "zz", kind: 0 }] });
for (let i = 0; i < 300; i++) { c.set_tree(bad(i)); c.set_tree(bad(i)); }
c.set_tree(bad(0));
console.warn = warn;
out.warned = [warned.length, warned[0] === warned[300]];
process.stdout.write(JSON.stringify(out));
"""))
        self.assertEqual((out["transform"], out["hold"]), ([True, {"x": 1, "y": 2, "z": 3}], True))
        for e in out["text"]:
            self.assertRegex(e, "^TypeError: va una Pose, un Transform o un Odometry, y falta el número [xz]$")
        self.assertEqual(out["after"], 1)
        self.assertEqual(out["mine"], "RangeError: mío")
        self.assertEqual(out["gap"], ["NO_DATA", False, "NO_DATA", False, True])
        self.assertEqual(out["proto"], [[["__proto__", [0, 1]]], [["__proto__", [1, 2]]]])
        for t, texto in out["seconds"]:
            t = int(t)
            self.assertEqual(texto, f"{'-' * (t < 0)}{abs(t) // 10**9}.{abs(t) % 10**9:09d} s")
        self.assertEqual(out["warned"], [301, True])

    def test_ningun_ns_se_pierde(self):
        """Dos muestras de hoy a 100 ns una de otra, y preguntas en medio: con un double saldrían en el mismo instante. Un
        número que no cabe exacto es un error, no un redondeo."""
        out = json.loads(self.node(r"""
const F = require(process.argv[2]), T = 1790000000123456789n, v = (x, y, z) => ({ x, y, z }), one = { x: 0, y: 0, z: 0, w: 1 };
const frame = (name, parent, topic) => ({ name, parent, kind: topic ? 1 : 0, topic, hold_ms: 0, joint: "", joint_type: 0, translation: v(0, 0, 0),
                                          rotation: one, axis: v(0, 0, 0) });
const b = new F.Buffer();
b.set_tree({ frames: [frame("odom", "", ""), frame("base", "odom", "/odom")], joints: [], topics: [] });
const ask = (at, more) => b.lookup({ source: "base", target: "odom", at, ...more });
ask(F.LATEST);
const put = (t, x) => b.add("/odom", t, 0, 0xfedcba9876543210n, { pose: { position: v(x, 0, 0), orientation: one } });
put(T, 0); put(T + 100n, 100);
const fails = (f) => { try { f(); return "nada"; } catch (e) { return e.name + ": " + e.message; } };
process.stdout.write(JSON.stringify({
  x: [0n, 1n, 37n, 99n, 100n].map((d) => ask(T + d).transform.translation.x),
  text: ask(T + 101n).text, age: ask(F.LATEST, { now: T + 101n }).age, otro: put(T + 200n, 7),
  latest: ask(F.LATEST).transform.translation.x, sin_hora: Number.isNaN(ask(F.LATEST).age), chico: ask(5).reason,
  errores: [() => ask(Number(T)), () => ask(1.5), () => ask("1"), () => ask(undefined), () => ask(1n << 63n), () => put(Number(T), 1), () => ask(T, { nwo: T }),
    () => b.lookup({ source: 3, target: "odom", at: T }), () => b.lookup({ source: "base", target: "odom", at: T, fixed: "odom" }),
    () => b.add("/odom", T, 0, 2 ** 60, {}), () => b.add("/odom", T, 0, 1, { position: [1] }), () => new F.Buffer({ kep: 1 }),
    () => ask(0).apply([1, 2, 3])].map(fails) }));
"""))
        self.assertEqual(out["x"], [0, 1, 37, 99, 100])
        self.assertIn("pediste t = 1790000000.123456890 s y lo último de /odom es de 1790000000.123456889 s", out["text"])
        self.assertEqual((out["age"], out["otro"], out["latest"], out["sin_hora"], out["chico"]), (1e-9, True, 7, True, "TOO_OLD"))
        for e, dice in zip(out["errores"], (
                "RangeError: .*no cabe exacto.*BigInt", "TypeError: .*BigInt", "TypeError: .*BigInt", "TypeError: lookup necesita at",
                "RangeError: .*64 bits", "RangeError: .*no cabe exacto", "TypeError: .*no existe la opción nwo", "TypeError: .*source es el nombre",
                "TypeError: .*dos instantes", "RangeError: source_id.*no cabe exacto", "TypeError: va una Pose.*falta el número",
                "TypeError: .*no existe la opción kep", "FrameError: TOO_OLD: "), strict=True):
            self.assertRegex(e, dice)

    def test_con_lo_que_decodifica_agmen_js(self):
        """Los bytes de la red, por agmen.js, a frames.js: /frames, un Odometry, un JointState y un FrameTransforms. Y apply con lo que trae un
        mensaje: puntos sueltos, un TypedArray y un tensor."""
        v, q = msgs.Vector3, msgs.Quaternion
        arbol = msgs.FrameTree(robot="r", profile="real", version=1, topics=[msgs.TopicFrame(topic="/laser", frame="brazo")], frames=[
            msgs.Frame(name="odom"), msgs.Frame(name="base", parent="odom", kind=msgs.FrameKind.TOPIC, topic="/odom", hold_ms=500),
            msgs.Frame(name="brazo", parent="base", kind=msgs.FrameKind.JOINT, translation=v(1.0, 0.0, 0.0), joint="codo", axis=v(0.0, 0.0, 1.0))],
            joints=[msgs.JointGroup(name="g", state="/j", command="", names=["hombro", "codo"], kp=[], kd=[])])
        t = 1_790_000_000_123_456_789
        odo = msgs.Odometry(pose=msgs.Pose(position=v(0.0, 2.0, 0.0), orientation=q(0.0, 0.0, 0.0, 1.0)))
        junta = msgs.JointState[2](position=[9.0, math.pi / 2], velocity=[0.0] * 2, effort=[0.0] * 2)
        tag = msgs.FrameTransforms([msgs.FrameTransform(t, "brazo", "tag", v(0.0, 0.0, 3.0), q(0.0, 0.0, 0.0, 1.0))])
        paquetes = [[m.SCHEMA_TEXT, bytes(wire.encode(m, 0, t, t, topic=topic, source_id=2**64 - 5)).hex(), topic]
                    for topic, m in (("/odom", odo), ("/j", junta), ("/tf", tag))]
        out = json.loads(self.node(r"""
const F = require(process.argv[2]), A = require(process.argv[3]), d = JSON.parse(require("fs").readFileSync(0, "utf8"));
const hex = (s) => Uint8Array.from(s.match(/../g) || [], (h) => parseInt(h, 16));
const b = new F.Buffer({ tf: true, say() {} });
b.set_tree(new A.Layout(d.arbol[0]).decodeRows(hex(d.arbol[1]))[0]);
const first = b.lookup({ source: "brazo", target: "odom", at: F.LATEST }), topics = b.topics();
b.lookup({ source: "tag", target: "odom", at: F.LATEST });
let t;
for (const [schema, bytes, topic] of d.paquetes) {
  const env = A.parseEnvelope(hex(bytes));
  t = env.tData;
  if (!b.add(topic, env.tData, env.clock, env.sourceId, new A.Layout(schema).decodeRows(env.payload)[0])) throw new Error(topic);
}
const r = b.lookup({ source: b.frame_of("/laser"), target: "odom", at: t });
const tag = b.lookup({ source: "tag", target: "odom", at: t }).apply([0, 0, 0]);
const cloud = { shape: [2, 3], data: Float32Array.of(0, 0, 0, 1, 0, 0) };
const fails = (p) => { try { r.apply(p); return "nada"; } catch (e) { return e.message; } };
process.stdout.write(JSON.stringify({ first: first.reason, topics, tag, later: b.topics(), one: r.apply([1, 0, 0]), obj: r.apply({ x: 1, y: 0, z: 0 }), list: r.apply([[0, 0, 0], [1, 0, 0]]),
  none: r.apply([]), flat: Array.from(r.apply(cloud.data)), tensor: { shape: r.apply(cloud).shape, data: Array.from(r.apply(cloud).data) }, only: r.apply_vector([1, 0, 0]),
  kind: r.apply(cloud).data.constructor.name, same: Array.from(cloud.data),
  bad: [[1, 2], [[1, 2, 3, 4]], [1, "2", 3], new Float32Array(4), { shape: [3, 2], data: new Float32Array(6) }, new BigInt64Array(3), 7].map(fails) }));
""", json.dumps({"arbol": [arbol.SCHEMA_TEXT, arbol.encode_payload().hex()], "paquetes": paquetes})))
        self.assertEqual((out["first"], out["topics"], out["none"], out["kind"]), ("NO_DATA", ["/j", "/odom"], [], "Float64Array"))
        a, c, f32 = [1.0, 2.0, 0.0], [1.0, 3.0, 0.0], 1e-6             # (las posiciones de un JointState son f32)
        self.assertIn("/tf", out["later"])
        self.cerca(out["tag"], [1.0, 2.0, 3.0], "una etiqueta de /tf", f32)
        self.cerca(out["one"], c, "un punto", f32)
        self.cerca([out["obj"][k] for k in "xyz"], c, "un Vector3", f32)
        self.cerca(sum(out["list"], []), a + c, "una lista", f32)
        self.cerca(out["flat"], a + c, "un TypedArray", f32)
        self.cerca(out["tensor"]["data"], a + c, "un tensor", f32)
        self.cerca(out["only"], [0.0, 1.0, 0.0], "un vector solo gira", f32)
        self.assertEqual((out["tensor"]["shape"], out["same"]), ([2, 3], [0, 0, 0, 1, 0, 0]))
        for e, dice in zip(out["bad"], ("Agrega z = 0", "3 números", "3 números", "de 3 en 3", "Agrega z = 0", "64 bits", "una lista de puntos"), strict=True):
            self.assertTrue(e.startswith("apply: "), e)
            self.assertIn(dice, e)

    COSTO = r"""
const F = require(process.argv[2]), N = 12, MS = 1000000n, T = 1790000000123456789n;
const v = (x, y, z) => ({ x, y, z }), one = { x: 0, y: 0, z: 0, w: 1 };
const frame = (name, parent, kind, more) => ({ name, parent, kind, topic: "", hold_ms: 0, joint: "", joint_type: 0, translation: v(kind === 1 || !parent ? 0 : 0.1, 0, 0),
                                               rotation: one, axis: v(0, 1, 1), ...more });
const names = Array.from({ length: N }, (_, i) => `j${i}`);
const robot = (options) => {
  const b = new F.Buffer(options);
  b.set_tree({ frames: [frame("odom", "", 0), frame("base", "odom", 1, { topic: "/odom" }),
    ...names.map((n, i) => frame(n, i ? names[i - 1] : "base", 2, { joint: n }))], joints: [{ name: "g", state: "/j", command: "", names, kp: [], kd: [] }], topics: [] });
  b.lookup({ source: "j11", target: "odom", at: F.LATEST });
  return b;
};
const state = { position: Array(N).fill(0.3) }, pose = { position: v(1, 2, 3), orientation: one };
const bytes = (b) => b.feeds().flatMap((f) => f.tracks).reduce((s, t) => s + t.history.bytes, 0);
"""

    def test_la_memoria_tiene_tope(self):
        """10 s de cada marco, y nunca más de 20 000 muestras aunque el tiempo casi no avance; en una grabación, que se guarda
        entera, un error que lo dice."""
        out = json.loads(self.node(self.COSTO + r"""
let b = robot({ say() {} }), at20 = 0;
for (let i = 0; i < 60000; i++) {                          // 20 minutos a 50 Hz
  b.add("/j", T + BigInt(i) * 20n * MS, 0, i % 97 ? 7 : i % 3, state);
  if (i % 2) b.add("/odom", T + BigInt(i) * 20n * MS, 0, 1, pose);
  if (i === 1000) at20 = bytes(b);
}
const long = { at20, end: bytes(b), kept: b.feed("/j").tracks[0].history.n - b.feed("/j").tracks[0].history.start };
b = robot();
for (let i = 0; i < 100000; i++) b.add("/odom", T + BigInt(i), 0, 1, pose);
const h = b.feed("/odom").tracks[0].history, slow = { kept: h.n - h.start, bytes: h.bytes };
b = robot({ keep: null, recorded: true, say() {} });
let error = "nada", n = 0;
for (const f of b.feeds()) for (const t of f.tracks) Object.defineProperty(t.history, "bytes", { get() { return this.times.length * 4096; } });   // (sin apartarlos de verdad)
try { for (; n < 1e6; n++) b.add("/j", T + BigInt(n), 0, 1, state); } catch (e) { error = e.name + ": " + e.message; }
process.stdout.write(JSON.stringify({ long, slow, error, n, sigue: b.lookup({ source: "j0", target: "base", at: T + 5n }).ok }));
"""))
        self.assertLessEqual(out["long"]["end"], 2 * out["long"]["at20"], out)
        self.assertLess(out["long"]["end"], 1_000_000)
        self.assertTrue(480 < out["long"]["kept"] <= 502, out)          # (lo del otro no entra)
        self.assertEqual(out["slow"]["kept"], 20_000)
        self.assertLess(out["slow"]["bytes"], 5_000_000)
        self.assertRegex(out["error"], "RangeError: esta grabación no cabe .*por pedazos")
        self.assertTrue(1000 < out["n"] < 1e6 and out["sigue"], out)

    def test_lo_que_cuesta(self):
        """Una consulta con 12 articulaciones y el historial lleno, en menos de 0.1 ms."""
        out = json.loads(self.node(self.COSTO + r"""
const b = robot();
for (let i = 0; i < 5000; i++) {                           // 10 s a 500 Hz
  b.add("/j", T + BigInt(i) * 2n * MS, 0, 7, state);
  if (i % 10 === 0) b.add("/odom", T + BigInt(i) * 2n * MS, 0, 1, pose);
}
const each = [];
for (let round = 0; round < 40; round++) {
  const start = process.hrtime.bigint();
  for (let i = 0; i < 200; i++) if (!b.lookup({ source: "j11", target: "odom", at: T + BigInt(round * 200 + i) * MS + 1n }).ok) throw new Error("no contestó");
  each.push(Number(process.hrtime.bigint() - start) / 200 / 1e6);
}
each.sort((x, y) => x - y);
process.stdout.write(JSON.stringify(each[each.length >> 1]));
"""))
        self.assertLess(out, 0.1)

    def test_el_panel_no_lo_carga_al_abrir(self):
        self.assertNotIn("frames.js", INDEX.read_text(encoding="utf-8"))
        self.assertNotRegex(FRAMES_JS.read_text(encoding="utf-8"), r"\brequire\(|\bimport\b|Date\.now|performance\.")

    def test_un_u_feff_al_principio_no_se_borra(self):
        """TextDecoder lo quita si no se le dice que no: el marco "U+FEFF y base" se volvía 'base'."""
        from agmen import _mcap

        arbol = msgs.FrameTree(frames=[msgs.Frame(name="r"), msgs.Frame(name="\ufeffbase", parent="r"), msgs.Frame(name="base", parent="r")])
        with tempfile.TemporaryDirectory() as d:
            w = _mcap.Writer(str(Path(d) / "b.mcap"))
            c = w.add_channel("/\ufeff", "agmen", w.add_schema("\ufeffTipo", "agmen", wire.ImuSample.SCHEMA_TEXT.encode()))
            w.add_message(c, 1, 1, 0, wire.encode(wire.ImuSample((1, 2, 3), (4, 5, 6)), 0, topic="/imu"))
            w.close()
            dato = (Path(d) / "b.mcap").read_bytes()
        script = r"""
const F = require(process.argv[2]), A = require(process.argv[3]), M = require(process.argv[3].replace("agmen.js", "mcap.js"));
const d = JSON.parse(require("fs").readFileSync(0, "utf8")), hex = (s) => new Uint8Array(Buffer.from(s, "hex"));
const m = new A.Layout(d.arbol[0]).decodeRows(hex(d.arbol[1]))[0], r = F.checked_tree(m);
(async () => {
  const reader = await M.open(M.bytesSource(hex(d.mcap)));
  process.stdout.write(JSON.stringify({ names: m.frames.map((f) => f.name), quedan: r.tree.frames.map((f) => f.name), problems: r.problems,
    schemas: [...reader.schemas.values()].map((s) => s.name) }));
})();
"""
        out = json.loads(self.node(script, json.dumps({"arbol": [arbol.SCHEMA_TEXT, bytes(arbol.encode_payload()).hex()], "mcap": dato.hex()})))
        self.assertEqual(out["names"], ["r", "\ufeffbase", "base"])
        self.assertEqual((out["quedan"], out["problems"]), (["r", "base"], frames_tree.checked_tree(bytes(arbol.encode_payload())).problems))
        self.assertEqual(out["schemas"], ["\ufeffTipo"])
        for path in (*PANEL.glob("*.js"), INDEX):            # y que no vuelva a entrar por otro lado
            for uso in re.findall(r"new TextDecoder\(.*", path.read_text(encoding="utf-8")):
                self.assertIn("ignoreBOM: true", uso, path.name)

    def test_el_panel_lo_sirve(self):
        """Como agmen.js y mcap.js: sin la clave del panel, que es solo código."""
        from agmen.panel.server import Panel

        panel = Panel("127.0.0.1:0", None, "prueba", None, None, topics=False, token="clave")
        panel.start()
        self.addCleanup(panel.shutdown)
        with urllib.request.urlopen(f"http://127.0.0.1:{panel.port}/frames.js", timeout=10) as r:
            self.assertEqual((r.status, r.headers["Content-Type"]), (200, "text/javascript; charset=utf-8"))
            self.assertEqual(r.read(), FRAMES_JS.read_bytes())

    def test_las_mismas_constantes_que_python(self):
        js = FRAMES_JS.read_text(encoding="utf-8")
        for name in ("MAX_SAMPLES", "PERIODS", "RATE_SAMPLES", "SLOW_HZ", "RESTART_NS", "GAP_NS", "STOPPED_NS", "HISTORY_NS", "SILENCE_NS",
                     "SILENCE_MAX_NS", "DOUBT_NS", "SETTLE_NS", "CLOCK_MEMORY_NS", "CLOCK_NOTICE_NS", "TF_SAMPLES", "TF_NOTICES", "TF_PLANS"):
            valor = re.search(rf"\b{name} = ([^,;]+)", js).group(1)
            valor = re.sub(r"(\d)n\b", r"\1", valor)
            self.assertEqual(eval(valor, {"SEC": fb.SEC, "MS": 1_000_000}), getattr(fb, name), name)     # noqa: S307
        self.assertIn(f"QUAT_TOLERANCE = {fm.QUAT_TOLERANCE:g}".replace("0.001", "1e-3"), js)
        for name, valor in (("LIST_MAX", frames_tree.LIST_MAX), ("PROBLEMS_MAX", frames_tree.PROBLEMS_MAX), ("NAME_MAX", frames_config.NAME_MAX),
                            ("JOINT_NAME_MAX", hubproto.JOINT_NAME_MAX), ("JOINT_NAMES_MAX", hubproto.JOINT_NAMES_MAX),
                            ("SOURCE_GONE_NS", f"{hub.SOURCE_GONE_S:g}n * SEC")):
            self.assertRegex(js, rf"\b{name} = {re.escape(str(valor))}[,;]")
        # un grupo con los nombres más cortos que hay (de 1 y de 2 letras) no llega a lo que cabe en un comando: por eso
        # frames.js no revisa ese tope
        cortos = (hubproto.JOINT_NAMES_MAX + 1 - 63 * 2) // 3 + 63
        self.assertLess(cortos, min(joints.max_joints(k) for k in ("JointState", "JointCommand")))

    def test_los_avisos_salen_en_la_consola(self):
        """Sin say, un aviso va a la consola una vez: nada falla en silencio."""
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "s.js"
            path.write_text(self.COSTO + r"""
const b = robot();
for (let i = 0; i < 5; i++) b.add("/odom", T, 0, 1, { position: v(NaN, 0, 0), orientation: one });
""", encoding="utf-8")
            r = subprocess.run(["node", str(path), str(FRAMES_JS)], capture_output=True, text=True, encoding="utf-8")
        self.assertEqual((r.returncode, r.stdout), (0, ""), r.stderr)
        self.assertEqual(r.stderr.strip(), "[agmen] ⚠ /odom trae una pose que no sirve (trae NaN o infinito): no uso esos datos. "
                                           "Los que sigan se cuentan sin repetirlo (frames.topics())")


if __name__ == "__main__":
    unittest.main()
