"""El JavaScript del panel.

1. Debe ser válido: un error de sintaxis deja la página en "conectando…" sin
   decir nada.
2. `agmen.js` (el formato v1 en JavaScript, la tercera implementación junto a
   C++ y Python) debe dar EXACTAMENTE lo mismo que Python con los vectores de
   prueba compartidos (tests/vectors/v1.txt): texto canónico, schema_id,
   tamaño, sobre, anuncios y valores decodificados. Y con los de los mensajes
   estándar (tests/vectors/estandar.txt, RFC 0013), NaN incluidos.
3. `frames.js` (dónde está cada marco, RFC 0013 §3.8) debe contestar lo mismo
   que agmen.frames: todos los vectores de tests/vectors/marcos_consulta.json,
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
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from agmen import frames_buffer as fb  # noqa: E402
from agmen import frames_math as fm  # noqa: E402
from agmen import msgs, schema, wire  # noqa: E402

PANEL = HERE / "agmen" / "panel"
INDEX = PANEL / "index.html"
AGMEN_JS = PANEL / "agmen.js"
MCAP_JS = PANEL / "mcap.js"
FRAMES_JS = PANEL / "frames.js"
MARCOS = HERE.parent / "tests" / "vectors" / "marcos_consulta.json"
MCAP_VECTOR = HERE.parent / "tests" / "vectors" / "grabacion.mcap"
VECTORS = HERE.parent / "tests" / "vectors" / "v1.txt"
VECTORS_ESTANDAR = HERE.parent / "tests" / "vectors" / "estandar.txt"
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
const piecewise = (b) => ({ name: "", size: b.length, reads: 0,
  read(pos, n) { this.reads++; if (n > 4 * 1024 * 1024) throw new Error("lectura enorme"); return Promise.resolve(b.subarray(pos, pos + n)); } });
(async () => {
  const out = [];
  for (const f of files) {
    try {
      const src = piecewise(fs.readFileSync(f));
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
      out.push({ complete: r.complete, truncated: r.truncated, profile: r.profile, library: r.library, topics,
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
            return {"complete": r.complete, "truncated": r.truncated, "msgs": msgs, "meta": dict(r.metadata)}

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
            got = self._run([p])[0]
        self.assertIn("agmen web", got["error"])


# Corre los pasos de marcos_consulta.json (su formato está en generar_marcos.py) y devuelve lo que contestó cada uno. No
# compara nada: eso lo hace Python, con las mismas tolerancias que test_frames_consulta.py.
FRAMES_SCRIPT = r"""
const F = require(process.argv[2]);
const data = JSON.parse(require("fs").readFileSync(0, "utf8"));
const v = ([x, y, z]) => ({ x, y, z }), q = ([x, y, z, w]) => ({ x, y, z, w }), big = (x) => x === null || x === undefined ? x : BigInt(x);
const number = (x) => x === null ? NaN : Number(x === "inf" ? Infinity : x === "-inf" ? -Infinity : x);
const tree = (t) => ({
  frames: t.frames.map((f) => ({ parent: "", topic: "", hold_ms: 0, joint: "", joint_type: 0, ...f, translation: v(f.translation || [0, 0, 0]),
                                 rotation: q(f.rotation || [0, 0, 0, 1]), axis: v((f.axis || [0, 0, 0]).map(number)) })),
  joints: t.joints || [], topics: t.topics || [] });
const pose = (p) => ({ position: v(p), orientation: q(p.slice(3)) });
const plain = (p) => [...Object.values(p.position), ...Object.values(p.orientation)];
const instants = ["at", "source_time", "target_time", "now", "real"];
const said = (r) => ({ ok: r.ok, reason: r.reason, text: r.text, age: Number.isNaN(r.age) ? null : r.age, held: r.held,
  transform: r.transform && [...Object.values(r.transform.translation), ...Object.values(r.transform.rotation)] });
function run(c) {
  const told = new Map();
  const b = new F.Buffer({ keep: c.grabacion ? null : F.HISTORY_NS, recorded: c.grabacion, say: (k, t) => told.has(k) || told.set(k, t) });
  b.clock = c.clock;
  let list;
  return c.pasos.map((p) => {
    if (p.tree) return b.set_tree(tree(p.tree));
    if (p.tree_note) { b.tree_note = p.tree_note; return null; }
    if (p.note) { b.feed(p.topic).note = p.note; return null; }
    if (p.wrong_type) return b.wrong_type(p.topic, p.wrong_type, p.source, big(p.now), big(p.real));
    if (p.sample) {
      const values = (p.pose || p.position).map(number), message = p.pose ? pose(values) : { position: values };
      const now = BigInt(p.now === undefined ? p.t : p.now), real = p.real === undefined ? now : BigInt(p.real);
      let last;
      for (let k = 0n; k < BigInt(p.repeat || 1); k++) {
        const more = k * BigInt(p.every || 0);
        last = b.add(p.sample, BigInt(p.t) + more, p.clock, p.source, message, now + more, real + more);
      }
      return last;
    }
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
    if (p.counts) { const f = b.feed(p.counts); return [f.received, f.used, f.discarded]; }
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
        got, tol, motivos, revisados = json.loads(self.node(FRAMES_SCRIPT, json.dumps(data))), data["tolerancia"], set(), 0
        self.assertGreater(len(data["casos"]), 20)
        self.assertGreater(len(data["tramos"]), 8)
        for caso, salen in zip(data["casos"], got["casos"], strict=True):
            with self.subTest(caso["nombre"]):
                self.assertIsInstance(salen, list, salen)
                for i, (p, r) in enumerate(zip(caso["pasos"], salen, strict=True)):
                    donde = f"{caso['nombre']}, paso {i}: {json.dumps(p, ensure_ascii=False)[:300]}\n{r}"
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
                        self.assertTrue({"tree", "tree_note", "note", "wrong_type", "sample", "on", "lookup"} & set(p), donde)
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
    def al_azar(rng, base: int) -> dict:
        """Un caso con un árbol, muestras y preguntas al azar: huecos, desorden, reinicios, otros dueños, otros relojes, NaN,
        árboles nuevos y nombres mal escritos."""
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
            if rng.random() < 0.01:
                pasos.append({"wrong_type": "Imu", "topic": k, "source": rng.choice((duenio[k], 99)), "now": str(t[k]), "real": str(real)})
            if rng.random() < 0.004:             # otro árbol, a veces casi igual: se conserva lo que no cambió
                arbol = nuevo() if rng.random() < 0.3 else {**arbol, "frames": [
                    {**f, "hold_ms": 700} if f["kind"] == 1 else f for f in arbol["frames"]]}
                pasos.append({"tree": arbol})
            pasos += [pregunta() for _ in range(rng.choice((0, 0, 1, 2)))]
        return {"nombre": "al azar", "grabacion": grabacion, "clock": 0, "pasos": pasos + [{"said": True}]}

    @staticmethod
    def python(caso) -> list:
        """Lo mismo que FRAMES_SCRIPT, con agmen.frames_buffer."""
        from test_frames_consulta import TestVectores, arbol, estado, pose

        dicho, out = {}, []
        b = fb.Buffer(keep=None if caso["grabacion"] else fb.HISTORY_NS, say=dicho.setdefault, recorded=caso["grabacion"])
        for p in caso["pasos"]:
            if "tree" in p:
                for f in (tree := json.loads(json.dumps(p["tree"])))["frames"]:
                    f["axis"] = [math.nan if x is None else x for x in f.get("axis", (0.0, 0.0, 0.0))]
                out.append(b.set_tree(arbol(tree)))
            elif "wrong_type" in p:
                out.append(b.wrong_type(p["topic"], p["wrong_type"], p["source"], int(p["now"]), int(p["real"])))
            elif "sample" in p:
                valor = [math.nan if x is None else float(x) for x in p.get("pose", p.get("position"))]
                f = b.feed(p["sample"])
                m = pose(valor) if "pose" in p else estado(valor) if valor else None
                out.append(f is not None and b.add(p["sample"], int(p["t"]), p["clock"], p["source"], m, int(p["now"]), int(p["real"])))
            elif "said" in p:
                out.append(list(dicho.values()))
            else:
                r = TestVectores.preguntar(b, **p["lookup"]) if "fixed" not in p["lookup"] or "real" not in p["lookup"] else \
                    b.lookup_two(*TestFramesJs.dos(p["lookup"]))
                t = None if r.transform is None else [*vars(r.transform.translation).values(), *vars(r.transform.rotation).values()]
                out.append({"ok": bool(r), "reason": r.reason, "text": r.text, "age": None if math.isnan(r.age) else r.age, "held": r.held,
                            "transform": t})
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
                    self.assertEqual(r["age"], e["age"], donde)
                    if e["ok"]:
                        self.cerca(r["transform"], e["transform"], donde)
        return motivos

    def test_al_azar_igual_que_python(self):
        rng = random.Random(13)
        motivos = self.comparar([self.al_azar(rng, 0) for _ in range(40)])
        self.assertGreater(motivos[""], 2500)
        self.assertGreater(min(motivos[k] for k in ("NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "OTHER_CLOCK")), 20, motivos)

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
        motivos = self.comparar([{"grabacion": False, "clock": 0, "pasos": pasos}])
        self.assertGreater(motivos["UNKNOWN_FRAME"], 400)
        # los segundos: con 1, 3, 6 y 9 decimales, y las mitades exactas
        horas = [rng.randrange(10**rng.randint(1, 15)) * rng.choice((1, -1)) for _ in range(3000)] + [
            k * 62_500_000 for k in range(200)] + [k * 500_000 for k in range(400)]
        got = json.loads(self.node("""const F = require(process.argv[2]), t = JSON.parse(require("fs").readFileSync(0, "utf8"));
process.stdout.write(JSON.stringify(t.map((x) => [1, 3, 6, 9].map((d) => F.seconds(BigInt(x), d)))));""", json.dumps(horas)))
        self.assertEqual(got, [[fb.seconds(t, d) for d in (1, 3, 6, 9)] for t in horas])

    # --- lo que es solo de JavaScript ---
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
        """Los bytes de la red, por agmen.js, a frames.js: /frames, un Odometry y un JointState. Y apply con lo que trae un
        mensaje: puntos sueltos, un TypedArray y un tensor."""
        v, q = msgs.Vector3, msgs.Quaternion
        arbol = msgs.FrameTree(robot="r", profile="real", version=1, topics=[msgs.TopicFrame(topic="/laser", frame="brazo")], frames=[
            msgs.Frame(name="odom"), msgs.Frame(name="base", parent="odom", kind=msgs.FrameKind.TOPIC, topic="/odom", hold_ms=500),
            msgs.Frame(name="brazo", parent="base", kind=msgs.FrameKind.JOINT, translation=v(1.0, 0.0, 0.0), joint="codo", axis=v(0.0, 0.0, 1.0))],
            joints=[msgs.JointGroup(name="g", state="/j", command="", names=["hombro", "codo"], kp=[], kd=[])])
        t = 1_790_000_000_123_456_789
        odo = msgs.Odometry(pose=msgs.Pose(position=v(0.0, 2.0, 0.0), orientation=q(0.0, 0.0, 0.0, 1.0)))
        junta = msgs.JointState[2](position=[9.0, math.pi / 2], velocity=[0.0] * 2, effort=[0.0] * 2)
        paquetes = [[m.SCHEMA_TEXT, bytes(wire.encode(m, 0, t, t, topic=topic, source_id=2**64 - 5)).hex(), topic]
                    for topic, m in (("/odom", odo), ("/j", junta))]
        out = json.loads(self.node(r"""
const F = require(process.argv[2]), A = require(process.argv[3]), d = JSON.parse(require("fs").readFileSync(0, "utf8"));
const hex = (s) => Uint8Array.from(s.match(/../g) || [], (h) => parseInt(h, 16));
const b = new F.Buffer();
b.set_tree(new A.Layout(d.arbol[0]).decodeRows(hex(d.arbol[1]))[0]);
const first = b.lookup({ source: "brazo", target: "odom", at: F.LATEST }), topics = b.topics();
let t;
for (const [schema, bytes, topic] of d.paquetes) {
  const env = A.parseEnvelope(hex(bytes));
  t = env.tData;
  if (!b.add(topic, env.tData, env.clock, env.sourceId, new A.Layout(schema).decodeRows(env.payload)[0])) throw new Error(topic);
}
const r = b.lookup({ source: b.frame_of("/laser"), target: "odom", at: t });
const cloud = { shape: [2, 3], data: Float32Array.of(0, 0, 0, 1, 0, 0) };
const fails = (p) => { try { r.apply(p); return "nada"; } catch (e) { return e.message; } };
process.stdout.write(JSON.stringify({ first: first.reason, topics, one: r.apply([1, 0, 0]), obj: r.apply({ x: 1, y: 0, z: 0 }), list: r.apply([[0, 0, 0], [1, 0, 0]]),
  none: r.apply([]), flat: Array.from(r.apply(cloud.data)), tensor: { shape: r.apply(cloud).shape, data: Array.from(r.apply(cloud).data) }, only: r.apply_vector([1, 0, 0]),
  kind: r.apply(cloud).data.constructor.name, same: Array.from(cloud.data),
  bad: [[1, 2], [[1, 2, 3, 4]], [1, "2", 3], new Float32Array(4), { shape: [3, 2], data: new Float32Array(6) }, new BigInt64Array(3), 7].map(fails) }));
""", json.dumps({"arbol": [arbol.SCHEMA_TEXT, arbol.encode_payload().hex()], "paquetes": paquetes})))
        self.assertEqual((out["first"], out["topics"], out["none"], out["kind"]), ("NO_DATA", ["/j", "/odom"], [], "Float64Array"))
        a, c, f32 = [1.0, 2.0, 0.0], [1.0, 3.0, 0.0], 1e-6             # (las posiciones de un JointState son f32)
        self.cerca(out["one"], c, "un punto", f32)
        self.cerca([out["obj"][k] for k in "xyz"], c, "un Vector3", f32)
        self.cerca(sum(out["list"], []), a + c, "una lista", f32)
        self.cerca(out["flat"], a + c, "un TypedArray", f32)
        self.cerca(out["tensor"]["data"], a + c, "un tensor", f32)
        self.cerca(out["only"], [0.0, 1.0, 0.0], "un vector solo gira", f32)
        self.assertEqual((out["tensor"]["shape"], out["same"]), ([2, 3], [0, 0, 0, 1, 0, 0]))
        for e, dice in zip(out["bad"], ("Agrega z = 0", "3 números", "3 números", "de 3 en 3", "Agrega z = 0", "64 bits", "falta el número"), strict=True):
            self.assertIn(dice, e)

    COSTO = r"""
const F = require(process.argv[2]), N = 12, MS = 1000000n, T = 1790000000123456789n;
const v = (x, y, z) => ({ x, y, z }), one = { x: 0, y: 0, z: 0, w: 1 };
const frame = (name, parent, kind, more) => ({ name, parent, kind, topic: "", hold_ms: 0, joint: "", joint_type: 0, translation: v(0.1, 0, 0.2), rotation: one,
                                               axis: v(0, 1, 1), ...more });
const names = Array.from({ length: N }, (_, i) => `j${i}`);
const robot = (options) => {
  const b = new F.Buffer(options);
  b.set_tree({ frames: [frame("odom", "", 0), frame("base", "odom", 1, { topic: "/odom" }),
    ...names.map((n, i) => frame(n, i ? names[i - 1] : "base", 2, { joint: n }))], joints: [{ name: "g", state: "/j", names }], topics: [] });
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

    def test_las_mismas_constantes_que_python(self):
        js = FRAMES_JS.read_text(encoding="utf-8")
        for name in ("MAX_SAMPLES", "PERIODS", "RATE_SAMPLES", "SLOW_HZ", "RESTART_NS", "GAP_NS", "STOPPED_NS", "HISTORY_NS", "SILENCE_NS",
                     "SILENCE_MAX_NS", "DOUBT_NS", "SETTLE_NS"):
            valor = re.search(rf"\b{name} = ([^,;]+)", js).group(1)
            valor = re.sub(r"(\d)n\b", r"\1", valor)
            self.assertEqual(eval(valor, {"SEC": fb.SEC, "MS": 1_000_000}), getattr(fb, name), name)     # noqa: S307
        self.assertIn(f"QUAT_TOLERANCE = {fm.QUAT_TOLERANCE:g}".replace("0.001", "1e-3"), js)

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
