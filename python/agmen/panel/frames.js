// frames.js — ¿dónde está A visto desde B a la hora t? En el navegador (RFC 0013 §3.8, D12).
//
// Es la tercera implementación de esas cuentas, junto a agmen.frames (Python) y <agmen/frames.hpp> (C++): contesta lo
// mismo, con los mismos motivos y los mismos textos, y pasa los mismos vectores (tests/vectors/marcos_consulta.json, ver
// python/test_panel_js.py). Las reglas del historial están explicadas en agmen/frames_buffer.py; las de un /frames que
// llegó, en agmen/frames_tree.py (y tests/vectors/marcos_arbol.json); aquí solo se repiten. Los nombres son los de Python,
// tal cual (apply_vector, hold_ms, source_time).
//
//   const F = AgmenFrames, b = new F.Buffer(), quien = new F.Owner();
//   // Cada /frames que llega (`fila`: el mensaje, como lo decodifica agmen.js; `env`: su sobre):
//   if (quien.takes(env.sourceId, real, real, false, F.SOURCE_GONE_NS) !== false) { b.clock = env.clock; b.set_tree(fila); }
//
//   let r = b.lookup({ source: "laser", target: "odom", at: F.LATEST });
//   // La primera vez es NO_DATA. Desde aquí b.topics() dice qué hay que escuchar: ["/odom"]
//   b.add("/odom", env.tData, env.clock, env.sourceId, fila, now, real);
//   r = b.lookup({ source: "laser", target: "odom", at: t, now, real });
//   if (r.ok) r.apply([1, 0, 0]); else console.log(r.reason, r.text);
//
// - Un resultado de JavaScript siempre es "verdadero" en un if: aquí se pregunta r.ok (en Python, `if r:`).
// - Las horas van en ns y en BigInt, como las da agmen.js. Un número también vale si es entero y cabe exacto (hasta 2^53);
//   si no, es un error: la hora de hoy en ns no cabe, y redondeada caería hasta 128 ns al lado.
// - set_tree revisa lo que llegó: se queda con lo que sirve y dice el resto (checked_tree). Si es el mismo de antes, que es lo
//   normal cada segundo, no hace nada.
//
// Lo que le toca a quien lo usa, porque aquí no hay reloj ni red:
// - `now` (la hora de Agmen) y `real` (una que no se detiene, ej. el tiempo desde que se abrió la página), en ns, en add y en
//   lookup.
// - El reloj: b.clock es 0 (real), 1 (de simulación) o 2 (de reproducción), y al empezar 0. Un dato con otro reloj no se usa
//   (OTHER_CLOCK), así que va el del sobre de /frames.
// - Quién publica /frames, si son dos: Owner se queda con el primero mientras siga hablando. Pasarle a set_tree los dos lo
//   cambia todo una y otra vez. Va `real` en los dos lugares: la hora de Agmen se detiene al reiniciar el simulador, y con
//   ella el que ya no está parecería seguir hablando. (Los datos traen su dueño: de esos se encarga add.)
// - Los relojes de otras computadoras, si lo que llega no es todo de una: `host` (la IP de donde llegó) y `wall` (la hora de esta
//   computadora) en add, y cada pocos segundos b.set_clocks con lo que midió agmen run. Si pasan de 10 ms, la respuesta lo dice en
//   r.clock_warning. Sin eso no se sabe, y no se dice nada.
// - Decir por qué no hay árbol o datos, si lo sabe: b.tree_note = "nobody" y b.feed(topic).note = "nobody", "silent"…
// - Los marcos que no están en /frames y llegan por /tf (RFC 0013 §5.5), si se quieren: new F.Buffer({ tf: true }). b.topics()
//   pide "/tf" cuando una consulta lo necesita. A los 1.5 s de pedirlo, b.feed("/tf").note = "silent" (o "nobody"): hasta entonces un
//   marco que no se conoce es NO_DATA, y después UNKNOWN_FRAME. Sin `now` en lookup, los que dejaron de llegar no se olvidan.
//
// El panel no lo carga al abrir: lo carga quien lo necesite. Sin dependencias. Funciona en el navegador (global
// `AgmenFrames`) y en Node (require).
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.AgmenFrames = api;
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  const SEC = 1000000000n, MS = 1000000n;
  const HISTORY_NS = 10n * SEC;           // estos valen lo mismo que en frames_buffer.py, y ahí se explican
  const RESTART_NS = SEC, GAP_NS = SEC, STOPPED_NS = SEC;
  const MAX_SAMPLES = 20000;
  const TF_TOPIC = "/tf", TF_SAMPLES = 100000, TF_NOTICES = 5, TF_PLANS = 256;
  const SILENCE_NS = SEC, SILENCE_MAX_NS = 3n * SEC, DOUBT_NS = 100n * MS, SETTLE_NS = 5n * SEC;
  const SOURCE_GONE_NS = 3n * SEC;        // /frames sale cada segundo: con cuánto silencio se pierde a su dueño (hub.py)
  const SURE_NS = 500n * MS;
  const CLOCK_MEMORY_NS = 60n * SEC, CLOCK_NOTICE_NS = 30n * SEC;    // cuánto vale la última medida que alcanzó; cada cuánto se avisa, por computadora
  const CLOCK_BAD_NS = 10n * MS, CLOCK_GOOD_NS = 8n * MS;                // como en relojes.py: mal al pasar de 10 ms, y bien por debajo de 8
  const PERIODS = 8, RATE_SAMPLES = 50, SLOW_HZ = 5;
  const MAX_BYTES = 512 * 1024 * 1024;    // solo aquí: lo más que guarda una grabación entera (keep: null)
  const FIXED = 0, TOPIC = 1, JOINT = 2, PRISMATIC = 1;
  const QUAT_TOLERANCE = 1e-3;
  const LIST_MAX = 2000, PROBLEMS_MAX = 12, NAME_MAX = 200;              // de un /frames: como en frames_tree.py y frames_config.py
  const JOINT_NAME_MAX = 64, JOINT_NAMES_MAX = 8192;                     // como en hubproto.py

  const NO_TREE = "NO_TREE", UNKNOWN_FRAME = "UNKNOWN_FRAME", NO_PATH = "NO_PATH", NO_DATA = "NO_DATA",
    OTHER_CLOCK = "OTHER_CLOCK", TOO_OLD = "TOO_OLD", NOT_YET = "NOT_YET", QUEUE_FULL = "QUEUE_FULL";
  const OUT_OF_ORDER = "OUT_OF_ORDER", BAD_SAMPLE = "BAD_SAMPLE", WRONG_TYPE = "WRONG_TYPE", OTHER_SOURCE = "OTHER_SOURCE",
    TOO_MANY = "TOO_MANY";
  const WAITING = [NO_TREE, NO_DATA, NOT_YET];
  const COUNTED = " Los que sigan se cuentan sin repetirlo (frames.topics())";
  const CLOCK_NAMES = ["real", "de simulación", "de reproducción"];
  const WAIT = ". Usa @frames.on, que espera lo justo", WAIT_NEW = ". Pregunta otra vez en un momento, o usa @frames.on, que espera";
  const WAIT_SLOW = ". Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms en su [[frame]]";
  const PUBLISH_TREE = "arranca con agmen run, o corre agmen frame publish robot.toml";
  const THIS_HOST = ["", "127.0.0.1"];     // lo que llega de aquí mismo (o no se sabe de dónde)
  const LATEST = Symbol("LATEST");        // at: LATEST — lo último que haya; el resultado dice de cuándo es (r.age)

  /** Una consulta que no se puede contestar: `reason` es el motivo y `text` dice qué hacer. */
  class FrameError extends Error {
    constructor(reason, text, gap = false) {
      super(`${reason}: ${text}`);
      this.name = "FrameError"; this.reason = reason; this.text = text;
      this._gap = gap;                    // un hueco en los datos: no se arregla esperando
    }
  }
  /** Una pose, una articulación o un marco con números que no valen. */
  class BadSample extends Error {}
  /** Un /frames del que no se usa nada: es de otra versión de Agmen, o pasa de LIST_MAX. */
  class BadTree extends Error {}

  const waits = (e) => WAITING.includes(e.reason) && !e._gap;
  const min = (a, b) => (b < a ? b : a), max = (a, b) => (b > a ? b : a), abs = (a) => (a < 0n ? -a : a);

  /** Un entero de 64 bits, en BigInt. Nunca redondea: lo que no cabe exacto es un error. */
  function int64(x, what, unsigned = false) {
    if (typeof x === "number") {
      if (!Number.isInteger(x)) throw new TypeError(`${what} va en BigInt; llegó ${x}`);
      if (!Number.isSafeInteger(x)) throw new RangeError(`${what} = ${x} no cabe exacto en un número de JavaScript: pásalo en BigInt`);
      x = BigInt(x);
    } else if (typeof x !== "bigint") throw new TypeError(`${what} va en BigInt; llegó ${x === null ? "null" : typeof x}`);
    if ((unsigned ? BigInt.asUintN(64, x) : BigInt.asIntN(64, x)) !== x) throw new RangeError(`${what} = ${x} no cabe en 64 bits`);
    return x;
  }
  const ns = (x, what) => int64(x, `${what} (una hora en ns)`);
  const nsOrNull = (x, what) => (x === undefined || x === null ? null : ns(x, what));
  const sourceId = (x) => int64(x, "source_id", true);
  function clockNumber(x, what) {         // 0n no es 0: se compararía mal y todo llegaría "con otro reloj"
    if (Number.isInteger(x)) return x;
    throw new TypeError(`${what} es un número: 0 real, 1 de simulación o 2 de reproducción (env.clock); llegó ${tell(x)}`);
  }

  // ---------------- números en un texto, escritos como Python ----------------
  /** Las cifras de `int`.`frac` redondeadas a `digits` decimales; la mitad exacta va al par. */
  function round(int, frac, digits) {
    const kept = int + frac.slice(0, digits), rest = frac.slice(digits), half = "5".padEnd(rest.length, "0");
    const up = rest !== "" && (rest > half || (rest === half && "13579".includes(kept[kept.length - 1])));
    return (BigInt(kept) + (up ? 1n : 0n)).toString().padStart(digits + 1, "0");
  }

  /** f"{t / 1e9:.{digits}f} s". Hasta 26 días es la misma cuenta que en Python. Más allá sale de las cifras del entero: un
   *  double de 2026 en segundos ya no distingue 100 ns, y dos horas distintas se escribirían iguales. */
  function seconds(t, digits = 3) {
    const size = abs(t);
    let parts;
    if (size < 1n << 51n) parts = (Number(size) / 1e9).toFixed(70).split(".");
    else { const s = size.toString(); parts = [s.slice(0, -9), s.slice(-9)]; }
    const s = round(parts[0], parts[1], digits), at = s.length - digits;
    return `${t < 0n ? "-" : ""}${s.slice(0, at)}.${s.slice(at)} s`;
  }
  /** Una duración sin signo, como relojes.fmt_ms: "2.1 ms", "3.40 s", "2.5 h". */
  function duration(t) {
    const size = abs(t), [per, digits, unit] = size < SEC ? [1e6, 1, "ms"] : size < 3600n * SEC ? [1e9, 2, "s"] : [3.6e12, 1, "h"];
    const s = round(...(Number(size) / per).toFixed(70).split("."), digits), at = s.length - digits;
    return `${s.slice(0, at)}.${s.slice(at)} ${unit}`;
  }
  const digitsFor = (gap) => (gap >= 1000000n ? 3 : gap >= 1000n ? 6 : 9);

  /** f"{x:.{p}g}"; sin `p`, repr(x). */
  function general(x, p = 0) {
    if (!Number.isFinite(x)) return Number.isNaN(x) ? "nan" : x < 0 ? "-inf" : "inf";
    let [m, e] = Math.abs(x).toExponential(p ? 70 : undefined).split("e");
    e = Number(e);
    let d = m.replace(".", "");
    if (p) { d = round(d[0], d.slice(1), p - 1); if (d.length > p) e++; }
    d = d.replace(/0+$/, "") || "0";
    const sign = x < 0 || Object.is(x, -0) ? "-" : "", whole = p ? "" : ".0";
    if (e < -4 || e >= (p || 16)) {
      const power = (e < 0 ? "-" : "+") + String(Math.abs(e)).padStart(2, "0");
      return `${sign}${d[0]}${d.length > 1 ? "." + d.slice(1) : ""}e${power}`;
    }
    if (e < 0) return `${sign}0.${"0".repeat(-e - 1)}${d}`;
    return sign + (d.length > e + 1 ? `${d.slice(0, e + 1)}.${d.slice(e + 1)}` : d.padEnd(e + 1, "0") + whole);
  }

  // ---------------- nombres en un texto ----------------
  /** Un nombre acotado y sin lo que no se ve. Lo pudo mandar cualquiera. */
  function show(name, limit = 96) {
    const text = [...name.slice(0, 2 * limit + 2)].map((c) => (c !== " " && /[\p{C}\p{Z}]/u.test(c) ? "?" : c));
    return text.length <= limit ? text.join("") : text.slice(0, limit - 1).join("") + "…";
  }
  const some = (names, limit = 8) => names.slice(0, limit).map((n) => show(n)).join(", ")
    + (names.length > limit ? ` y ${names.length - limit} más` : "");
  /** Una letra, como la escribe Python cuando no se ve: \\x1b, \\u0301, \\U0001f916. */
  function escaped(c) {
    const n = c.codePointAt(0), hex = n.toString(16);
    return n < 256 ? "\\x" + hex.padStart(2, "0") : n < 65536 ? "\\u" + hex.padStart(4, "0") : "\\U" + hex.padStart(8, "0");
  }
  const codes = (name) => show([...name].map((c) => (c.codePointAt(0) < 128 ? c : escaped(c))).join(""), 80);

  /** Cuánto se parecen dos textos: SequenceMatcher(None, a, b).ratio() de Python. */
  function likeness(a, b) {
    const where = new Map();
    b.forEach((c, j) => { if (where.has(c)) where.get(c).push(j); else where.set(c, [j]); });
    if (b.length >= 200) for (const [c, at] of where) if (at.length > Math.floor(b.length / 100) + 1) where.delete(c);
    let same = 0;
    const todo = [[0, a.length, 0, b.length]];
    while (todo.length) {
      const [alo, ahi, blo, bhi] = todo.pop();
      let i0 = alo, j0 = blo, size = 0, row = new Map();
      for (let i = alo; i < ahi; i++) {
        const next = new Map();
        for (const j of where.get(a[i]) || []) {
          if (j < blo || j >= bhi) continue;
          const k = (row.get(j - 1) || 0) + 1;
          next.set(j, k);
          if (k > size) { i0 = i - k + 1; j0 = j - k + 1; size = k; }
        }
        row = next;
      }
      while (i0 > alo && j0 > blo && a[i0 - 1] === b[j0 - 1]) { i0--; j0--; size++; }
      while (i0 + size < ahi && j0 + size < bhi && a[i0 + size] === b[j0 + size]) size++;
      if (!size) continue;
      same += size;
      todo.push([alo, i0, blo, j0], [i0 + size, ahi, j0 + size, bhi]);
    }
    return 2 * same / (a.length + b.length);
  }

  /** El nombre más parecido a `name`, o null. */
  function similar(name, options) {
    // como casefold() de Python: sin mayúsculas, ß = ss, y la ı turca aparte
    const fold = (s) => s.toLowerCase().toUpperCase().toLowerCase(), plain = (s) => s.normalize("NFC").replace(/[^ı]+/g, fold);
    const goal = plain(name), b = [...name];
    let best = null, score = 0.6;
    for (const o of options) if (plain(o) === goal) return o;
    for (const o of options) {
      const a = [...o];
      if (2 * Math.min(a.length, b.length) / (a.length + b.length) < score) continue;     // ni aunque coincidiera todo
      const s = likeness(a, b);
      if (s > score || (s === score && (best === null || after(a, [...best])))) { best = o; score = s; }
    }
    return best;
  }
  function after(a, b) {                  // ¿a > b, letra por letra?
    for (let i = 0; i < a.length && i < b.length; i++) if (a[i] !== b[i]) return a[i].codePointAt(0) > b[i].codePointAt(0);
    return a.length > b.length;
  }

  // Lo que Unicode cuenta como latino y no es de un teclado (un ancho completo, el signo de kelvin, un número romano…).
  const ODD_LATIN = /[ªº\u02b0-\u02b8\u02e0-\u02e4\u1d2c-\u1d5c\u1d9b-\u1dbe\u2071\u207f\u212a\u212b\u2132\u214e\u2160-\u2188\uff21-\uff5a]/;
  const foreign = (c) => c.codePointAt(0) > 127 && (!/\p{Script=Latin}/u.test(c) || ODD_LATIN.test(c));

  /** "¿Quisiste decir…?"; y si en pantalla los dos se ven iguales, en qué se distinguen. */
  function meant(name, near) {
    if (name.normalize("NFC") === near.normalize("NFC"))
      return `Hay uno que se ve igual, pero está escrito con otros caracteres: aquí es '${codes(name)}' y en su [[frame]] es `
        + `'${codes(near)}'. Vuelve a escribirlo con el teclado, o cópialo de su [[frame]]`;
    const a = [...name], b = [...near];
    if (a.some((c, i) => i < b.length && c !== b[i] && (foreign(c) || foreign(b[i]))))
      return `¿Quisiste decir '${show(near, 80)}'? Pueden verse iguales y no lo son: aquí es '${codes(name)}' y allá, '${codes(near)}'`;
    return `¿Quisiste decir '${show(near, 80)}'?`;
  }

  // ---------------- las cuentas (frames_math.py) ----------------
  // Una transformación es { translation: [x, y, z], rotation: [x, y, z, w] }: primero gira y después mueve.
  const rigidOf = (translation, rotation) => ({ translation, rotation });
  const IDENTITY = rigidOf([0, 0, 0], [0, 0, 0, 1]);

  function unit(v) {
    let sum = 0;
    for (const x of v) sum += x * x;
    if (sum > 1e-200 && sum < 1e200) { const n = Math.sqrt(sum); return v.map((x) => x / n); }     // lo de siempre
    const top = Math.max(...v.map(Math.abs));                                                     // (NaN si hay un NaN)
    if (!(top > 0 && top < Infinity)) throw new BadSample(`(${v.map((x) => general(x)).join(", ")}) no se puede llevar a longitud 1`);
    const scaled = v.map((x) => x / top), n = Math.hypot(...scaled);
    return scaled.map((x) => x / n);
  }

  function multiply([ax, ay, az, aw], [bx, by, bz, bw]) {
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
  }

  function rotate([x, y, z, w], [vx, vy, vz]) {
    const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
    return [vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx];
  }

  function apply(t, p) {
    const v = rotate(t.rotation, p);
    return [t.translation[0] + v[0], t.translation[1] + v[1], t.translation[2] + v[2]];
  }
  const compose = (a, b) => rigidOf(apply(a, b.translation), multiply(a.rotation, b.rotation));

  function inverse({ translation, rotation: [x, y, z, w] }) {
    const back = [-x, -y, -z, w];
    return rigidOf(rotate(back, translation).map((v) => -v), back);
  }

  function slerp(a, b, u) {
    if (a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0) b = b.map((x) => -x);
    const angle = 2 * Math.atan2(Math.hypot(...a.map((x, i) => b[i] - x)), Math.hypot(...a.map((x, i) => b[i] + x)));
    const s = Math.sin(angle);
    if (s < 1e-12) return a;
    const ka = Math.sin((1 - u) * angle) / s, kb = Math.sin(u * angle) / s;
    return unit(a.map((x, i) => ka * x + kb * b[i]));
  }

  function line(a, b, u) {
    const d = b - a;
    return Number.isFinite(d) ? a + d * u : a * (1 - u) + b * u;
  }
  const interpolate = (a, b, u) => (typeof a === "number" ? line(a, b, u)
    : rigidOf(a.translation.map((x, i) => line(x, b.translation[i], u)), slerp(a.rotation, b.rotation, u)));

  // ---------------- de un mensaje a una pose ----------------
  function numbers(v, keys) {             // un campo que falta no es un NaN: es otro mensaje
    return keys.map((k) => {
      if (v === null || typeof v !== "object" || typeof v[k] !== "number") throw new TypeError(`falta el número ${k}`);
      return v[k];
    });
  }
  const xyz = (v) => numbers(v, ["x", "y", "z"]), xyzw = (v) => numbers(v, ["x", "y", "z", "w"]);

  /** [translation, rotation] de un Odometry, un Pose o un Transform, sin revisar los números. TypeError si es otra cosa. */
  function poseNumbers(message) {
    const m = (message && message.pose) || message;
    try {
      return m && m.translation ? [xyz(m.translation), xyzw(m.rotation)] : [xyz(m && m.position), xyzw(m && m.orientation)];
    } catch (e) {
      throw new TypeError(`va una Pose, un Transform o un Odometry, y ${e.message}`);
    }
  }

  function rigid(t, q) {
    if (!t.every(Number.isFinite) || !q.every(Number.isFinite)) throw new BadSample("trae NaN o infinito");
    const length = Math.hypot(...q);
    if (Math.abs(length - 1) > QUAT_TOLERANCE) throw new BadSample(`su cuaternión mide ${general(length, 6)} y una rotación mide 1`);
    return rigidOf(t, unit(q));
  }

  /** La función: lo que mueve al marco (su pose, o la posición de su articulación) → el marco visto desde su padre. */
  function parentFrom(frame) {
    if (frame.kind === TOPIC) return (moved) => moved;
    const fixed = rigid(xyz(frame.translation), xyzw(frame.rotation));
    if (frame.kind !== JOINT) return () => fixed;
    const axis = unit(xyz(frame.axis));
    if (frame.joint_type === PRISMATIC) return (position) => rigidOf(apply(fixed, axis.map((x) => x * position)), fixed.rotation);
    return (position) => {
      const s = Math.sin(position / 2);
      return rigidOf(fixed.translation, multiply(fixed.rotation, [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(position / 2)]));
    };
  }

  // ---------------- un /frames que llegó (frames_tree.py) ----------------
  /** TypeError si no es un FrameTree. BadTree si trae un kind o un joint_type que no existe (Python no lo puede leer: es de
   *  otra versión de Agmen, y medio árbol engaña más que ninguno) o si es demasiado grande. Lo demás lo ve only_good. */
  function check_shape(who, message) {
    const bad = (text) => { throw new TypeError(`${who}: va un FrameTree (el mensaje de /frames, como lo decodifica agmen.js) y ${text}`); };
    const object = (x) => x !== null && typeof x === "object";
    const numeric = (x) => (Array.isArray(x) && x.every((v) => typeof v === "number")) || x instanceof Float32Array || x instanceof Float64Array;
    if (Array.isArray(message)) bad("llegó una lista: si son las filas de decodeRows, pásale la primera");
    if (!object(message)) bad(`llegó ${message === null ? "null" : typeof message}`);
    for (const key of ["frames", "joints", "topics"]) if (!Array.isArray(message[key])) bad(`${key} no es una lista`);
    for (const f of message.frames)
      for (const [key, name, values] of [["kind", "FrameKind", ["FIXED", "TOPIC", "JOINT"]], ["joint_type", "JointType", ["REVOLUTE", "PRISMATIC"]]])
        if (object(f) && Number.isInteger(f[key]) && !(f[key] in values))
          throw new BadTree(`no se puede leer: '${key}' llegó con ${f[key]}, que no es un ${name} (${values.join(", ")}). ¿Lo publica otra versión de `
            + "Agmen?");
    for (const [key, what] of [["frames", "marcos"], ["joints", "grupos de articulaciones"], ["topics", "topics"]])
      if (message[key].length > LIST_MAX) throw new BadTree(`trae ${message[key].length} ${what} y el máximo es ${LIST_MAX}`);
    const each = (key, texts, more) => message[key].forEach((x, i) => {
      const at = `${key}[${i}]`;
      if (!object(x)) bad(`${at} no es un objeto`);
      for (const k of texts) if (typeof x[k] !== "string") bad(`${at}.${k} no es un texto`);
      more(x, at);
    });
    each("frames", ["name", "parent", "topic", "joint"], (f, at) => {
      for (const k of ["kind", "joint_type", "hold_ms"])
        if (!Number.isInteger(f[k]) || f[k] < 0 || f[k] > 0xffffffff) bad(`${at}.${k} no es un entero de 32 bits`);
      for (const [k, read] of [["translation", xyz], ["rotation", xyzw], ["axis", xyz]])
        try { read(f[k]); } catch (e) { bad(`en ${at}.${k} ${e.message}`); }
    });
    each("joints", ["name", "state", "command"], (g, at) => {
      if (!Array.isArray(g.names) || !g.names.every((n) => typeof n === "string")) bad(`${at}.names no es una lista de textos`);
      for (const k of ["kp", "kd"]) if (!numeric(g[k])) bad(`${at}.${k} no es una lista de números`);
    });
    each("topics", ["topic", "frame"], () => {});
  }

  /** Revisa un /frames que llegó. Lo pudo publicar cualquiera: un marco que no cumple las reglas de robot.toml queda fuera
   *  con lo que cuelga de él; un grupo de articulaciones o el frame de un topic, solo. Devuelve { tree, problems }: lo que
   *  sirve, y por qué no lo demás. BadTree si no sirve nada; TypeError si no es un FrameTree.
   *
   *  tree.version es la que llegó, sin comprobar: Python la calcula otra vez. */
  function checked_tree(message) {
    check_shape("checked_tree", message);
    return only_good(message);
  }

  function only_good(message) {
    const problems = [], joints = good_groups(message, problems), frames = good_frames(message, joints, problems);
    const topics = good_topics(message, frames, problems);
    if (problems.length > PROBLEMS_MAX) problems.splice(PROBLEMS_MAX, Infinity, `y ${problems.length - PROBLEMS_MAX} problemas más`);
    return { tree: { ...message, frames, joints, topics }, problems };
  }

  const clip = (text) => show(text, 40), quoted = (text) => `'${show(text, 80)}'`;
  const few = (names) => names.slice(0, 6).map(clip).join(", ") + (names.length > 6 ? ` y ${names.length - 6} más` : "");
  const letters = (text) => [...text].length;
  const visible = (c) => c === " " || !/[\p{C}\p{Z}]/u.test(c);
  function counter(items) {
    const out = new Map();
    for (const x of items) out.set(x, (out.get(x) || 0) + 1);
    return out;
  }

  /** repr(text) de Python. */
  function repr(text) {
    const quote = text.includes("'") && !text.includes('"') ? '"' : "'";
    const named = { "\n": "\\n", "\r": "\\r", "\t": "\\t", "\\": "\\\\", [quote]: "\\" + quote };
    return quote + [...text].map((c) => named[c] || (visible(c) ? c : escaped(c))).join("") + quote;
  }

  /** Por qué un texto no es un topic tuyo; null si lo es. */
  function topic_problem(topic) {
    if (!/^(?:\/[A-Za-z0-9_]+)+$/.test(topic))
      return show(`nombre de topic inválido '${topic}': empieza con '/' y usa letras, dígitos y '_' separados por '/', ej. /imu o `
        + "/arca9/articulaciones", 300);
    return ["/clock", "/frames", "/tf"].includes(topic) || topic.startsWith("/mux/") ? `'${topic}' es un topic de Agmen` : null;
  }

  /** Por qué no vale el nombre de un marco (frames_config._check_name); null si vale. */
  function name_problem(name) {
    if (/^(?:[^\S\ufeff]|[\x1c-\x1f\x85])*$/.test(name)) return 'name está vacío. Ponle un nombre al marco, ej. name = "base_link"';
    const long = letters(name), shown = () => show(repr(name), 60), nfc = name.normalize("NFC");
    if (long > NAME_MAX) return `el nombre ${quoted(name)} mide ${long} caracteres y el máximo es ${NAME_MAX}. Acórtalo`;
    if (![...name].every(visible))
      return `el nombre ${shown()} tiene un carácter que no se ve (un control, un salto de línea o un espacio raro): nadie podría escribirlo `
        + "igual. Bórralo";
    if (name.startsWith(" ") || name.endsWith(" "))
      return `el nombre ${shown()} empieza o termina con un espacio: casi no se nota, y nadie lo escribiría igual. Bórralo`;
    if (name.includes("/"))
      return `el nombre ${quoted(name)} lleva '/', que está reservado (para varios robots, RFC 0013 §4). Usa otro signo, ej. `
        + show(repr(name.replace(/^\/+|\/+$/g, "").replaceAll("/", "_") || "base_link"), 60);
    if (nfc !== name)
      return `el nombre ${quoted(name)} trae una tilde (u otro signo) en un carácter aparte: es '${codes(name)}', y se ve igual que `
        + `'${codes(nfc)}', que es otro nombre. Pasa al copiar un texto de macOS o de un PDF. Vuelve a escribirlo con el teclado`;
    return null;
  }

  /** Por qué no vale el nombre de una articulación (hubproto.joint_name_problem); null si vale. */
  function joint_problem(name) {
    if (/^[A-Za-z0-9_][A-Za-z0-9_./:-]*$/.test(name))
      return name.length > JOINT_NAME_MAX ? `mide ${name.length} caracteres y el máximo es ${JOINT_NAME_MAX}` : null;
    if (!name) return "está vacío";
    const c = [...name].find((x) => !/^[A-Za-z0-9_./:-]$/.test(x));
    if (c === undefined) return `empieza con '${name[0]}'; el primer carácter es una letra, un dígito o '_'`;
    const code = c.codePointAt(0), hex = (n) => code.toString(16).padStart(n, "0"), known = { " ": "un espacio", ",": "una coma", "=": "un '='" };
    if (known[c]) return `tiene ${known[c]}`;
    if (code < 32 || code === 127) return `tiene un carácter de control (0x${hex(2)})`;
    return visible(c) ? `tiene '${c}'` : `tiene un carácter que no se ve (U+${hex(4).toUpperCase()})`;
  }

  /** Por qué no vale la lista de nombres de un grupo (hubproto.check_joint_names); null si vale. */
  function joints_problem(names) {
    if (!names.length) return 'names está vacía: pon los nombres de las articulaciones en orden, ej. ["cadera", "rodilla"] (o no la pases)';
    const seen = new Map();
    let size = names.length - 1;
    for (const [k, n] of names.entries()) {
      const why = joint_problem(n);
      if (why !== null) {
        const start = [...n].slice(0, JOINT_NAME_MAX).map((c) => (visible(c) ? c : "?")).join("");
        return `names[${k}] = ${repr(start + (letters(n) > JOINT_NAME_MAX ? "…" : ""))} no es un nombre de articulación válido (${why}). Usa letras `
          + "(sin acentos), dígitos, '_', '-', '.', '/' o ':', y empieza con letra, dígito o '_', como en el modelo (MuJoCo o URDF), "
          + 'ej. "FR_hip" o "brazo/codo.1"';
      }
      if (seen.has(n))
        return `'${n}' está dos veces en names (names[${seen.get(n)}] y names[${k}]). Cada articulación va una sola vez: quita una o corrige el nombre`;
      seen.set(n, k);
      size += n.length;
    }
    return size <= JOINT_NAMES_MAX ? null : `names ocupa ${size} caracteres (los ${names.length} nombres separados por comas) y el máximo es `
      + `${JOINT_NAMES_MAX}: usa nombres más cortos o reparte las articulaciones en varios grupos (un topic por grupo)`;
  }

  function good_groups(message, problems) {
    const names = counter(message.joints.map((g) => g.name)), topics = counter(message.joints.flatMap((g) => [...new Set([g.state, g.command])]));
    const why = (g) => {
      if (!/^[A-Za-z0-9_-]+$/.test(g.name)) return "ese nombre no vale: letras sin acentos, dígitos, '_' o '-'";
      if (names.get(g.name) > 1) return `está ${names.get(g.name)} veces`;
      const problem = joints_problem(g.names);
      if (problem) return show(problem, 300);
      if (!g.state && !g.command) return "no tiene state ni command";
      if (g.state === g.command) return "state y command son el mismo topic";
      for (const topic of [g.state, g.command]) {
        if (!topic) continue;
        const bad = topic_problem(topic);
        if (bad) return bad;
        if (topics.get(topic) > 1) return `otro grupo también usa '${clip(topic)}'`;
      }                                   // (Python mira además que quepan en su mensaje: con JOINT_NAMES_MAX siempre caben)
      return null;
    };
    const good = [];
    for (let g of message.joints) {
      const problem = why(g);
      if (problem) { problems.push(`no uso el [[joints]] '${clip(g.name)}': ${problem}`); continue; }
      for (const key of ["kp", "kd"]) {
        if ((!g[key].length || g[key].length === g.names.length) && g[key].every(Number.isFinite)) continue;
        problems.push(`no uso el ${key} del [[joints]] '${g.name}': no es un número por articulación`);
        g = { ...g, [key]: [] };
      }
      good.push(g);
    }
    return good;
  }

  function good_frames(message, joints, problems) {
    const names = counter(message.frames.map((f) => f.name)), owners = counter(joints.flatMap((g) => g.names)), carried = new Map();
    for (const g of message.joints) for (const t of [g.state, g.command]) if (t) carried.set(t, g.name);
    const still = ({ translation: t, rotation: q }) => t.every((x) => x === 0) && q.every((x, i) => x === IDENTITY.rotation[i]);
    const why = (f) => {
      const problem = name_problem(f.name);
      if (problem) return problem;
      if (names.get(f.name) > 1) return `está ${names.get(f.name)} veces`;
      let fixed;
      try {
        fixed = rigid(xyz(f.translation), xyzw(f.rotation));
        if (f.kind === JOINT) unit(xyz(f.axis));
      } catch (e) {
        if (!(e instanceof BadSample)) throw e;
        return `su parte fija o su eje no sirve: ${e.message}`;
      }
      if (!f.parent && (f.kind !== FIXED || !still(fixed))) return "no tiene padre y dice dónde está: no hay respecto a qué ponerlo";
      if (f.parent && !names.has(f.parent)) return `cuelga de '${clip(f.parent)}', que no está`;
      if (f.kind === TOPIC) {
        if (!still(fixed)) return "lo mueve un topic y además trae una parte fija";
        return topic_problem(f.topic) || (carried.has(f.topic)
          ? `su topic, '${clip(f.topic)}', es de las articulaciones de '${clip(carried.get(f.topic))}'` : null);
      }
      if (f.kind === JOINT) {
        const bad = joint_problem(f.joint);
        if (bad) return `el nombre de su articulación ${bad}`;
        if (owners.get(f.joint) > 1) return `su articulación, '${f.joint}', está en ${owners.get(f.joint)} [[joints]]`;
      }
      return null;
    };
    const below = new Map(), bad = new Map();
    for (const f of message.frames) {
      if (f.parent) { if (below.has(f.parent)) below.get(f.parent).push(f.name); else below.set(f.parent, [f.name]); }
      if (bad.has(f.name)) continue;
      const problem = why(f);
      if (problem) bad.set(f.name, problem);
    }
    /** Los que cuelgan de `start`, a cualquier profundidad, sin pasar por uno malo. */
    const fall = (start) => {
      const out = [], stack = [...start], seen = new Set(start);
      while (stack.length)
        for (const name of below.get(stack.pop()) || [])
          if (!seen.has(name) && !bad.has(name)) { seen.add(name); out.push(name); stack.push(name); }
      return out;
    };
    const roots = message.frames.filter((f) => !f.parent && !bad.has(f.name)).map((f) => f.name), good = new Set([...roots, ...fall(roots)]);
    const lost = new Set([...names.keys()].filter((n) => !good.has(n) && !bad.has(n)));
    for (const [name, problem] of bad) {
      const with_it = fall([name]).filter((n) => lost.has(n));
      for (const n of with_it) lost.delete(n);
      problems.push(`no uso el marco '${clip(name)}': ${problem}${with_it.length ? `. Tampoco lo que cuelga de él: ${few(with_it)}` : ""}`);
    }
    if (lost.size) problems.push(`no uso los marcos ${few([...lost])}: cuelgan unos de otros en un ciclo, sin raíz`);
    return message.frames.filter((f) => good.has(f.name));
  }

  function good_topics(message, frames, problems) {
    const count = counter(message.topics.map((t) => t.topic)), there = new Set(frames.map((f) => f.name)), told = new Set();
    const moves = new Map(frames.filter((f) => f.kind === TOPIC).map((f) => [f.topic, f.name]));
    return message.topics.filter(({ topic, frame }) => {
      const problem = topic_problem(topic) || (count.get(topic) > 1 ? `está ${count.get(topic)} veces`
        : !there.has(frame) ? `'${clip(frame)}' no está en el árbol`
        : moves.has(topic) ? `ese topic mueve al marco '${clip(moves.get(topic))}'` : null);
      if (problem && !told.has(topic)) problems.push(`no uso el frame del topic '${clip(topic)}': ${problem}`);
      if (problem) told.add(topic);
      return !problem;
    });
  }

  // ---------------- el árbol ----------------
  /** Cómo unir dos raíces en robot.toml. De las dos, cuelga la que no es la de afuera (map, luego odom, luego world). */
  function join(a, b) {
    const outer = ["map", "odom", "world"], place = (n) => (outer.indexOf(n) + 1 || 9);
    const [parent, child] = place(b) < place(a) ? [b, a] : [a, b];
    return `Para unirlas, dile a robot.toml de dónde cuelga una: [[frame]] con name = "${child}", parent = "${parent}" y topic = "/…" si se `
      + "mueve, o xyz si no";
  }

  /** Un FrameTree (el mensaje de /frames), listo para consultarlo. El que llega de la red pasa antes por checked_tree. Uno
   *  mal armado da un FrameError, nunca un bucle. */
  class Tree {
    constructor(message) {
      this.message = message;
      this.frames = new Map(message.frames.map((f) => [f.name, f]));
      this.joints = new Map();            // articulación → [su grupo, en qué lugar de names está]
      for (const g of message.joints) g.names.forEach((n, i) => this.joints.set(n, [g, i]));
      this._steps = new Map();            // marco → su parentFrom
      this._moved = null;                 // topic → los marcos que mueve
    }

    /** La función que da ese marco visto desde su padre (parentFrom), que se hace una sola vez. */
    step(frame) {
      if (frame.kind === TOPIC) return parentFrom(frame);
      let from = this._steps.get(frame.name);
      if (from === undefined) {
        try { from = parentFrom(frame); } catch (e) {
          if (!(e instanceof BadSample)) throw e;
          throw new FrameError(NO_PATH, `el árbol de /frames está mal armado: la parte fija de '${frame.name}' no sirve (${e.message}). `
            + "Revisa a quien lo publica");
        }
        this._steps.set(frame.name, from);
      }
      return from;
    }

    /** Los marcos que mueve un topic: [el marco, con qué se reconoce su historial, en qué lugar del mensaje va, cuántos trae]. */
    moved_by(topic) {
      if (this._moved === null) {
        this._moved = new Map();
        const put = (key, entry) => { if (this._moved.has(key)) this._moved.get(key).push(entry); else this._moved.set(key, [entry]); };
        for (const f of this.frames.values()) {
          if (f.kind === TOPIC) put(f.topic, [f, JSON.stringify([f.name, f.parent]), 0, 0]);
          else if (f.kind === JOINT && this.joints.has(f.joint)) {
            const [group, index] = this.joints.get(f.joint), n = group.names.length;
            put(group.state, [f, JSON.stringify([f.name, f.joint, index, n]), index, n]);
          }
        }
      }
      return this._moved.get(topic);
    }

    find(name) {
      const frame = this.frames.get(name);
      if (frame) return frame;
      throw new FrameError(UNKNOWN_FRAME, `'${show(name)}' no está en /frames. ${this.meant(name) || this.names()}`);
    }

    /** El marco más parecido a ese nombre, en palabras; "" si ninguno se parece. `others`: más nombres donde buscar. */
    meant(name, others = []) {
      const near = similar(name, [...this.frames.keys(), ...others]);
      return near === null ? "" : meant(name, near);
    }

    names() { return this.frames.size ? `Marcos: ${some([...this.frames.keys()])}` : "Ese árbol no tiene ningún marco"; }

    /** El marco, su padre, el padre de su padre… hasta la raíz. */
    ancestry(name) {
      const out = [this.find(name)], seen = new Set([name]);
      for (let last = out[0]; last.parent; out.push(last)) {
        const parent = last.parent;
        if (seen.has(parent) || !this.frames.has(parent)) {
          const why = seen.has(parent) ? "cuelga de sí mismo (un ciclo)" : `cuelga de '${show(parent)}', que no está`;
          throw new FrameError(NO_PATH, `el árbol de /frames está mal armado: '${show(last.name)}' ${why}. Revisa a quien lo publica`);
        }
        seen.add(parent);
        last = this.frames.get(parent);
      }
      return out;
    }

    path(source, target) { return this.between(source, target, this.ancestry(source), this.ancestry(target)); }

    /** El camino, si ya se tiene lo que hay de cada uno hasta su raíz (ancestry). */
    between(source, target, up, down) {
      const last = (l, n = 1) => l[l.length - n].name;
      if (last(up) !== last(down)) {
        const a = show(last(up)), b = show(last(down));
        throw new FrameError(NO_PATH, `'${show(source)}' y '${show(target)}' no están en el mismo árbol: uno llega a la raíz '${a}' y el otro a `
          + `'${b}'. ${join(a, b)}`);
      }
      while (up.length > 1 && down.length > 1 && last(up, 2) === last(down, 2)) { up.pop(); down.pop(); }
      const top = up.pop().name;
      down.pop();
      return new Path(this, top, up, down);
    }

    topic_of(frame) {
      if (frame.kind === TOPIC) return frame.topic;
      const group = (this.joints.get(frame.joint) || [null])[0];
      if (group && group.state) return group.state;
      throw new FrameError(NO_DATA, `nadie dice dónde está la articulación '${show(frame.joint)}', de donde sale '${show(frame.name)}': `
        + (group ? `[[joints]] '${show(group.name)}' no tiene state` : "no está en ningún [[joints]]"));
    }
  }

  /** El camino entre dos marcos: los que hay que subir desde el origen (`up`) y desde el destino (`down`) hasta `top`. */
  class Path {
    constructor(tree, top, up, down) {
      this.tree = tree; this.top = top; this.up = up; this.down = down;
      this.moving = [...up, ...down].filter((f) => f.kind !== FIXED);
      this.sources = this.moving.map((f) => [f.name, tree.topic_of(f)]);
      this.topics = [...new Set(this.sources.map(([, topic]) => topic))];
    }

    get names() { return [...this.up.map((f) => f.name), this.top, ...this.down.map((f) => f.name).reverse()]; }

    /** Revisa la parte fija de cada marco, una vez: resolve ya no puede fallar. */
    prepare() {
      const step = (f) => [f.name, this.tree.step(f)];
      this._up = this.up.map(step); this._down = this.down.map(step);
      return this;
    }

    /** destino ← origen. `moved`: Map(marco que se mueve → la pose de su topic, o la posición de su articulación). */
    resolve(moved) {
      const climb = (steps) => steps.reduce((total, [name, from]) => compose(from(moved.get(name)), total), IDENTITY);
      const t = this._down.length ? compose(inverse(climb(this._down)), climb(this._up)) : climb(this._up);
      return finite(t);
    }
  }

  /** La misma, y su rotación mide 1. FrameError si la cuenta se salió de lo que cabe en un double. */
  function finite(t) {
    if (!t.translation.every(Number.isFinite) || !t.rotation.every(Number.isFinite))
      throw new FrameError(NO_DATA, "las posiciones del camino son tan grandes que la cuenta no da un número. Revisa que sus topics "
        + "las manden en metros", true);
    return rigidOf(t.translation, unit(t.rotation));
  }

  // ---------------- el resultado ----------------
  const vector = ([x, y, z]) => ({ x, y, z }), quaternion = ([x, y, z, w]) => ({ x, y, z, w });

  /** Lo que contesta una consulta:
   *    ok         si se pudo contestar
   *    transform  lleva los puntos de source a target: { translation: { x, y, z }, rotation: { x, y, z, w } }, o null
   *    age        segundos entre el instante pedido (con LATEST, ahora) y el dato más viejo que se usó; NaN si no se sabe
   *    held       si un marco con hold_ms usó una muestra anterior al instante, sin interpolar
   *    reason     "" o el motivo; y text, el motivo en palabras y qué hacer */
  class FrameResult {
    constructor(t, age = NaN, held = false, reason = "", text = "", gap = false) {
      this.ok = t !== null; this.age = age; this.held = held; this.reason = reason; this.text = text;
      this.clock_warning = "";            // o por qué la hora de un topic del camino no es de fiar (ver Buffer.set_clocks)
      this.transform = t && { translation: vector(t.translation), rotation: quaternion(t.rotation) };
      this._rigid = t; this._gap = gap;
    }

    /** PUNTOS de source, vistos desde target: los gira y los mueve. Va un punto [x, y, z] o { x, y, z }, una lista de
     *  puntos (de los dos), un TypedArray con x, y, z seguidos, o un tensor N×3 de agmen.js. Devuelve lo mismo que recibe;
     *  los arreglos, en Float64Array. FrameError si la consulta no se pudo contestar. */
    apply(points) { return each("apply", points, this._solved()); }

    /** VECTORES medidos en los ejes de source (velocidades, fuerzas, normales): solo los gira. */
    apply_vector(vectors) { return each("apply_vector", vectors, rigidOf([0, 0, 0], this._solved().rotation)); }

    /** Una POSE medida en source (Pose, Transform, o la de un Odometry), vista desde target: una Pose. */
    apply_pose(pose) {
      const mine = this._solved();
      let values;
      try { values = poseNumbers(pose); } catch (e) { throw new TypeError(`apply_pose: ${e.message}`); }
      let theirs;
      try { theirs = rigid(...values); } catch (e) { throw new BadSample(`apply_pose: esa pose no sirve (${e.message})`); }
      const t = compose(mine, theirs);
      return { position: vector(t.translation), orientation: quaternion(unit(t.rotation)) };
    }

    _solved() {
      if (!this.ok) throw new FrameError(this.reason, this.text, this._gap);
      return this._rigid;
    }
  }

  /** Un valor cualquiera, para un error: acotado. */
  function tell(x) {
    if (typeof x === "string") return show(JSON.stringify(x), 40);
    if (typeof x === "bigint") return `${x}n`;
    if (Array.isArray(x) || (ArrayBuffer.isView(x) && !(x instanceof DataView)))
      return x.length > 6 ? `una lista de ${x.length}` : `[${Array.from(x, (v) => (Array.isArray(v) ? "[…]" : tell(v))).join(", ")}]`;
    if (x === null || typeof x !== "object") return String(x);
    return show(`{ ${Object.keys(x).slice(0, 6).join(", ")} }`, 60).replace("{  }", "{}");
  }

  const SHAPES = "un punto [x, y, z] o { x, y, z }, una lista de puntos, un TypedArray con x, y, z seguidos o un tensor N×3";

  function each(who, points, t) {
    const fail = (text, Kind = RangeError) => { throw new Kind(`${who}: ${text}`); }, list = (x) => Array.isArray(x) || ArrayBuffer.isView(x);
    const flat = (data) => {
      if (data instanceof DataView) fail(`va ${SHAPES}; llegó un DataView`, TypeError);
      if (data instanceof BigInt64Array || data instanceof BigUint64Array) fail("el arreglo va con números, no con enteros de 64 bits", TypeError);
      if (data.length % 3) fail(`el arreglo trae ${data.length} números y van de 3 en 3 (x, y, z)`);
      const out = new Float64Array(data.length);
      for (let i = 0; i < data.length; i += 3) out.set(apply(t, [data[i], data[i + 1], data[i + 2]]), i);
      return out;
    };
    const one = (p, i) => {               // `i`: cuál de la lista; null si es uno solo
      const which = i === null ? "un punto" : `el punto ${i} de la lista`, both = "va con 3 números, [x, y, z] o { x, y, z }";
      if (list(p)) {
        if (p.length === 3 && Array.prototype.every.call(p, (x) => typeof x === "number")) return apply(t, p);
        fail(`${which} ${both}; llegó ${tell(p)}${p.length === 2 ? ". Agrega z = 0" : i === null && p.length > 3 && p.length % 3 === 0
          ? ". Si son varios puntos seguidos, van en un Float64Array" : ""}`);
      }
      let values;
      try { values = xyz(p); } catch (e) { fail(`${which} ${both}; llegó ${tell(p)}`, TypeError); }
      return vector(apply(t, values));
    };
    if (ArrayBuffer.isView(points)) return flat(points);
    if (Array.isArray(points)) {
      const many = points.length && points[0] !== null && typeof points[0] === "object";
      return many ? points.map(one) : points.length ? one(points, null) : [];
    }
    if (points === null || typeof points !== "object") fail(`va ${SHAPES}; llegó ${tell(points)}`, TypeError);
    if (Array.isArray(points.shape) && ArrayBuffer.isView(points.data)) {
      const shape = points.shape.map(Number), last = shape[shape.length - 1];
      if (last !== 3) fail(`el tensor mide ${shape.join("×") || "0"} y su última dimensión debe ser 3 (x, y, z)${last === 2 ? ". Agrega z = 0" : ""}`);
      if (shape.reduce((a, b) => a * b) !== points.data.length) fail(`el tensor dice que mide ${shape.join("×")} y trae ${points.data.length} números`);
      return { shape: points.shape, data: flat(points.data) };
    }
    return one(points, null);
  }

  // ---------------- un topic, un dueño ----------------
  /** De quién es un topic: el primer source_id que llegó, mientras siga hablando (frames_buffer.Owner). Buffer.add lo hace
   *  solo; para /frames lo usa quien recibe: ver takes, y arriba el ejemplo. */
  class Owner {
    constructor() {
      this.source = null;
      this.heard = [];                    // cuándo llegó lo último del dueño: [hora de Agmen, tiempo real]
      this.rival = false; this.doubt = false;
      this.quiet = 0n; this.later = 0n; this.talked = 0n;
    }

    period(which) {
      const gaps = [];
      for (let i = 1; i < this.heard.length; i++) gaps.push(this.heard[i][which] - this.heard[i - 1][which]);
      gaps.sort((a, b) => (a < b ? -1 : a > b ? 1 : 0));
      return gaps.length ? gaps[gaps.length >> 1] : null;
    }

    silence(which = 1) {
      const period = this.period(which);
      return period === null ? SILENCE_MAX_NS : min(SILENCE_MAX_NS, max(SILENCE_NS, 3n * period));
    }

    patience() { return max(DOUBT_NS, 3n * (this.period(1) || 0n) / 2n); }

    gaps(now, real) {
      const [heard, seen] = this.heard[this.heard.length - 1];
      return [abs(now - heard), abs(real - seen)];
    }

    speaks(source, now, real, frozen = false, silence = null) {
      if (this.source === null || source === this.source) return false;
      const [gap, really] = this.gaps(now, real);
      return really <= (silence || this.silence(1)) || (!frozen && gap <= (silence || this.silence(0)));
    }

    /** ¿Se usa lo que llegó de `source` (env.sourceId)? true, o false si el dueño es otro. null: se usa, y el dueño acaba de
     *  cambiar. `now` y `real`: como en Buffer.add (para /frames, `real` en los dos). `silence`: cuánto puede callar su dueño antes de perderlo; null = según
     *  cada cuánto manda, entre 1 y 3 s. `back` y `gone` son de Buffer y split_restarts. */
    takes(source, now, real, back = false, silence = null, gone = false) {
      source = sourceId(source); now = ns(now, "now"); real = ns(real, "real");
      if (back && source !== this.source) {
        if (this.later) this.talked += min(real - this.later, this.patience());
        this.later = real;
      }
      const frozen = this.talked > 0n && this.talked > 2n * this.patience();
      if (!gone && this.speaks(source, now, real, frozen, silence)) {
        this.rival = true;
        const [gap, really] = this.gaps(now, real);
        if (2n * really > this.silence(1) && (back || 2n * gap > this.silence(0))) this.quiet = really;
        this.doubt = this.doubt || (back && really > this.patience());
        return false;
      }
      const changed = this.source !== null && this.source !== source;
      if (changed || (this.heard.length && now < this.heard[this.heard.length - 1][0])) this.heard = [];
      this.source = source; this.quiet = 0n; this.doubt = false; this.later = 0n; this.talked = 0n;
      this.heard.push([now, real]);
      if (this.heard.length > PERIODS + 1) this.heard.shift();
      if (!changed) return true;
      this.rival = false;
      return null;
    }

    /** En una grabación: ¿`source`, que trae una hora de antes, es la corrida que empieza? */
    heir(source, row, t, now, ends, silence, sure) {
      if (ends.get(this.source)[0] > row) return false;
      const [, last, seen] = ends.get(source);
      return sure || max(last - t, seen - now) > max(silence || this.silence(1), 2n * this.patience());
    }
  }

  // ---------------- el historial ----------------
  /** Dónde entraría x en a[lo:hi], que está en orden: antes de los iguales, o después (`right`). */
  function bisect(a, x, lo, hi, right) {
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (a[mid] < x || (right && a[mid] === x)) lo = mid + 1; else hi = mid;
    }
    return lo;
  }

  /** Las muestras de un marco, en orden de tiempo: van de `start` a `n`. En arreglos de números, que ocupan poco y no se
   *  copian al consultar (en JavaScript nadie mete una muestra a media consulta). */
  class History {
    constructor(numbers, keep, room) {
      this.width = numbers ? 1 : 7;       // una posición, o x, y, z y el cuaternión
      this.keep = keep; this.room = room;
      this.clear();
    }

    clear() {
      this.start = this.n = 0;
      this.breaks = [];                   // la hora de la primera muestra de cada dueño nuevo (grabaciones)
      this.lost = null;                   // la hora de lo último que se tiró por no caber, y no por viejo
      this._size(64);
    }

    get length() { return this.n - this.start; }

    _size(cap) {
      const grown = (Kind, old, width = 1) => {
        const a = new Kind(cap * width);
        if (this.n) a.set(old.subarray(0, this.n * width));
        return a;
      };
      this.times = grown(BigInt64Array, this.times);
      this.orders = grown(Float64Array, this.orders);
      this.values = grown(Float64Array, this.values, this.width);
    }

    get bytes() { return this.times.length * (16 + 8 * this.width); }

    new_owner() {
      if (this.keep !== null) this.clear();
      else if (this.n) this.breaks.push(this.times[this.n - 1] + 1n);
    }

    add(t, value, order) {                // t nunca es menor que el último (lo cuida Buffer.add)
      if (!(this.n > this.start && this.times[this.n - 1] === t)) {
        if (this.n === this.times.length) this._more();
        this.times[this.n++] = t;
      }
      const i = this.n - 1;
      this.orders[i] = order;
      if (this.width === 1) this.values[i] = value;
      else { this.values.set(value.translation, 7 * i); this.values.set(value.rotation, 7 * i + 3); }
      if (this.keep === null) return;
      const cut = t - this.keep;
      for (; this.start + 1 < this.n; this.start++) {
        if (this.times[this.start + 1] <= cut) continue;
        if (this.length <= MAX_SAMPLES) break;
        this.lost = this.times[this.start];
      }
    }

    /** Se queda con las últimas `most`. */
    shrink(most) {
      if (this.length <= most) return;
      this.start = this.n - most;
      this.lost = this.times[this.start - 1];
    }

    _more() {                             // ya no cabe: se recorre lo que sirve al principio, o se duplica
      const { start, n, width } = this;
      if (2 * start < n) { this.room(this.bytes); return this._size(2 * n); }
      this.times.copyWithin(0, start, n); this.orders.copyWithin(0, start, n);
      this.values.copyWithin(0, start * width, n * width);
      this.n = n - start; this.start = 0;
    }

    at(i) {
      if (this.width === 1) return this.values[i];
      const v = this.values, k = 7 * i;
      return rigidOf([v[k], v[k + 1], v[k + 2]], [v[k + 3], v[k + 4], v[k + 5], v[k + 6]]);
    }

    /** ¿Cambió el dueño entre esas dos muestras? */
    broken(before, after) {
      const b = this.breaks, n = b.length;
      return n > 0 && bisect(b, before, 0, n, true) < bisect(b, after, 0, n, true);
    }
  }

  /** Un marco que se mueve: de qué topic sale, en qué lugar del mensaje va, y su historial. */
  class Track {
    constructor(frame, key, index, feed, history, bad) {
      this.frame = frame; this.key = key; this.index = index; this.feed = feed; this.history = history;
      this.bad = bad;                     // por qué no sirvió lo último que llegó ("" si sirvió)
      this.hold = frame.kind === TOPIC ? BigInt(frame.hold_ms) * MS : 0n;
      this.before = ["", 0n];             // de /tf: de quién colgaba antes ("" = de nadie más), y desde qué hora cuelga del de ahora
    }
  }

  /** Las muestras que llegan antes de su t_data: por cuánto (by) y cuándo (at) la última; y de la racha, sin una sola que
   *  llegue bien, cuándo empezó (since), por cuánto la que más (most), y si los relojes se midieron en medio, y coincidían
   *  (sure). */
  /** ¿Ya es otra diferencia, y no la que se dijo? Al revés, más del doble o menos de la mitad; y no por el ± de las medidas. */
  const another = ([was, was_err], skew, err) => abs(skew - was) > err + was_err
    && (skew * was < 0n || abs(skew) > 2n * abs(was) || 2n * abs(skew) < abs(was));

  const NOT_EARLY = Object.freeze({ by: 0n, at: 0n, since: 0n, most: 0n, sure: false });

  /** Un topic que se escucha, y sus cuentas. O un marco de los que llegan por /tf (`name`): cada uno va por su lado. */
  class Feed {
    constructor(topic, count, name = "", now = 0n) {
      this.topic = topic; this.count = count;                // cuántas articulaciones trae su JointState (0: es una pose)
      this.name = name;                                      // el marco, si es uno de /tf ("" = un topic)
      this.seen = this.good = now;                           // de /tf: cuándo llegó lo último de su dueño, y lo último que entró
      this.turns = [];                                       // de /tf: cuándo cambió de padre, las últimas veces
      this.tracks = [];
      this.note = "new"; this.detail = "";                   // sin datos: "new", "nobody", "silent", "missing" o "error"
      this.wrong = ""; this.clock = null; this.last = null;
      this.owner = new Owner();
      this.restarted = 0; this.began = 0; this.ahead = new Set();
      this.host = "";                                        // de qué IP llega lo del dueño ("" = no se sabe)
      this.early = NOT_EARLY; this.streak = false;           // ¿la última llegó antes de su t_data?
      this.skew = [0n, ""];                                  // cuánto difiere el reloj de donde viene, y qué decir ("" = nada)
      this.received = 0; this.used = 0; this.discarded = {};
    }
    get moves() { return this.tracks.slice(0, 4).map((t) => t.frame.name).join(", ") + (this.tracks.length > 4 ? "…" : ""); }
    get needs() {
      return this.count ? `JointState[${this.count}]` : this.topic === TF_TOPIC ? "FrameTransforms" : "Odometry, Pose o Transform";
    }
    get key() { return this.name ? JSON.stringify([this.topic, this.name]) : this.topic; }
    /** Cómo se dice en un texto. */
    get what() { return this.name ? `${show(this.name)} en ${this.topic}` : this.topic; }
  }

  /** A la consola, una vez por clave. */
  function sayOnce() {
    const told = new Set();
    return (key, text) => {
      if (told.has(key)) return;
      if (told.size >= 256) told.clear();                    // claves que cambian sin fin no llenan la memoria
      told.add(key);
      console.warn(`[agmen] ${text}`);
    };
  }

  /** Los marcos que llegan por /tf. No dependen del árbol: siguen con uno nuevo. */
  class Tf {
    constructor() {
      this.feed = null;                   // el topic; null mientras ninguna consulta lo necesite
      this.frames = new Map();            // nombre → su Feed
      this.gone = new Set();              // los que dejaron de llegar
      this.version = 0;                   // cambia si aparece o se va uno, o cambia de padre
      this.total = 0;                     // cuántas muestras guardan entre todos
      this.swept = 0n;                    // cuándo se buscaron los que ya no llegan
      this.topics = new Set();            // los topics que piden los caminos con marcos de /tf
      this.told = new Map();              // aviso → los marcos de los que ya se dijo
    }
  }

  /** El historial de los marcos y sus consultas.
   *    keep       cuántos ns se guardan; null = todo, para una grabación (hasta 512 MB: más es un RangeError)
   *    recorded   true si lee una grabación
   *    say        (clave, texto): a dónde van los avisos, que se dicen una vez por clave; si no se da, a la consola
   *    on_topics  se llama cuando una consulta pide topics nuevos
   *    tf         true si quien lo usa escucha /tf cuando topics() lo pida; si no, un marco que no está en /frames es UNKNOWN_FRAME */
  class Buffer {
    constructor({ keep = HISTORY_NS, say = sayOnce(), on_topics = () => {}, recorded = false, tf = false, ...rest } = {}) {
      unknown("Buffer", rest);
      this.keep = nsOrNull(keep, "keep"); this.recorded = recorded;
      this._clock = 0;
      this.tree_note = "new";             // sin árbol: "new", "nobody", o el motivo en palabras
      this._say = say; this._on_topics = on_topics;
      this._pairs = new Map();            // los caminos que alguien consultó
      this._state = null;
      this._received = null;              // el último árbol que se usó, como llegó (en un texto)
      this._order = 0;                    // cuántas muestras han llegado, de todos los topics
      this._clocks = new Map();           // IP → el reloj de esa computadora (set_clocks)
      this._skewed = new Set();           // las IP con el reloj mal, según esa medida
      this._known = new Map();            // IP → su última medida que alcanzó para saber, y hasta cuándo se repitió: [r, real]
      this._warned = new Map();           // de las IP que siguen mal, qué causas ya se dijeron, y con cuánto ±
      this._said = new Map();             // IP → cuándo se dijo algo de ella
      this._warnings = 0;                 // cuántos de esos avisos van
      this._room = (more) => this._check_room(more);
      this._newest = null;                // ningún topic va por una hora de después de esta
      this._ahead = [0, 0n, new Set()];   // lo último que contestó _who_is_ahead, y de qué
      this._tf = tf ? new Tf() : null;
    }

    // --- el árbol ---
    /** Un /frames que llegó, de un solo publicador (ver arriba). Lo revisa (checked_tree), usa lo que sirve y avisa de lo demás.
     *  El historial de lo que no cambió se conserva. Si es igual al anterior no hace nada. true si se usa; false si no sirve:
     *  sigue valiendo el anterior. TypeError si no es un FrameTree. */
    set_tree(message) {
      try { check_shape("set_tree", message); } catch (e) {
        if (!(e instanceof BadTree)) throw e;
        this._say(`árbol ${e.message}`, `⚠ no uso el /frames que llegó: ${e.message}`);
        return false;
      }
      const received = JSON.stringify([message.frames, message.joints, message.topics]);       // (es más barato que revisarlo)
      if (received === this._received) return true;
      const { tree, problems } = only_good(message);
      for (const problem of problems) this._say(`árbol ${tree.version} ${problem}`, `⚠ /frames: ${problem}`);
      this._received = received;
      this._use(tree);
      return true;
    }

    /** Un árbol ya revisado. */
    _use(message) {
      const old = this._state, tree = new Tree(message);
      const state = { tree, plans: new Map(), named: new Map(), feeds: new Map(), tracks: new Map(),
        where: new Map(message.topics.map((t) => [t.topic, t.frame])) };
      for (const [source, target] of this._pairs.values()) {
        try { for (const topic of tree.path(source, target).topics) this._listen(state, old, topic); } catch (e) {
          if (!(e instanceof FrameError)) throw e;           // (si en este árbol no hay camino, la consulta dirá por qué)
        }
      }
      const tf = this._tf;
      if (tf) {
        for (const topic of tf.topics) this._listen(state, old, topic);
        for (const name of [...tf.frames.keys()].filter((n) => tree.frames.has(n))) {
          this._forget(name);             // ahora lo dice /frames
          tf.gone.delete(name);
        }
      }
      this._state = state;
      this._on_topics();
    }

    /** El reloj con el que se comparan los datos: 0 real, 1 de simulación, 2 de reproducción. Al empezar, el real. */
    get clock() { return this._clock; }
    set clock(clock) { this._clock = clockNumber(clock, "clock"); }

    get has_tree() { return this._state !== null; }
    /** En qué marco se mide lo que llega por `topic`, según /frames; null si no lo dice. */
    frame_of(topic) { return (this._state && this._state.where.get(topic)) || null; }
    /** El camino entre dos marcos; desde ahora se piden sus topics. FrameError si no hay. */
    path(source, target) { return this._plan(source, target).path; }

    /** `now`: la hora de Agmen, si se sabe: los marcos de /tf que ya no llegan no valen. */
    _plan(source, target, now = null) {
      const state = this._state;
      if (!state) throw this.no_tree();
      const key = JSON.stringify([source, target]), known = state.feeds.size, plan = state.plans.get(key);
      if (plan) return plan;
      if (this._tf && !(state.tree.frames.has(source) && state.tree.frames.has(target))) return this._plan_named(state, key, source, target, now);
      const made = this._make_plan(state, state.tree.path(source, target));
      state.plans.set(key, made);
      this._pairs.set(key, [source, target]);
      if (state.feeds.size > known) this._on_topics();
      return made;
    }

    /** `named`: los de /tf que hay hasta llegar a uno de /frames. */
    _make_plan(state, path, named = []) {
      path.prepare();
      const feeds = new Map();
      const tracks = path.sources.map(([name, topic]) => {
        if (!state.tree.frames.has(name)) {                  // de /tf
          const feed = this._tf.frames.get(name);
          feeds.set(feed.key, feed);
          return feed.tracks[0];
        }
        feeds.set(topic, this._listen(state, null, topic));
        return state.tracks.get(name);
      });
      const lost = tracks.indexOf(undefined);
      if (lost >= 0)
        throw new FrameError(NO_PATH, `el árbol de /frames está mal armado: del mismo topic de donde sale '${path.moving[lost].name}' salen `
          + "poses y articulaciones. Revisa a quien lo publica");
      return { path, tracks, feeds: [...feeds.values()], named, version: named.length ? this._tf.version : 0 };
    }

    /** El Feed de un topic de /frames; si falta, se empieza a escuchar. null si en ese árbol no mueve nada. */
    _listen(state, old, topic) {
      if (!state.feeds.has(topic)) {
        const feed = this._feed(state.tree, topic, (old && old.feeds.get(topic)) || null);
        if (!feed) return null;
        state.feeds.set(topic, feed);
        for (const track of feed.tracks) state.tracks.set(track.frame.name, track);
      }
      return state.feeds.get(topic);
    }

    // --- los caminos con marcos de /tf ---
    _plan_named(state, key, source, target, now) {
      const tf = this._tf, plan = state.named.get(key);
      if (plan && this._still(plan, now)) return plan;
      const known = state.feeds.size, opened = tf.feed === null;
      if (opened) {
        tf.feed = new Feed(TF_TOPIC, 0);
        const name = state.tree.frames.has(source) ? target : source;
        if (!this.recorded)
          this._say(JSON.stringify(["tf", "escucho"]), `'${show(name)}' no está en /frames${this._meant(state, name)[1]}Desde ahora escucho `
            + "también /tf, por si llega por ahí");
      }
      const draft = () => {
        try { return this._draft(state, key, source, target, now); } catch (e) {
          if (e instanceof FrameError) return e;
          throw e;
        }
      };
      let made = draft();
      if (opened || state.feeds.size > known) this._on_topics();
      if (opened) made = draft();         // una grabación ya lo leyó
      if (made instanceof FrameError) throw made;
      this._still(made, now);             // (tira lo que ya no sirve)
      return made;
    }

    _draft(state, key, source, target, now) {
      const { tree } = state, tf = this._tf;
      for (const name of [source, target]) {
        if (!tree.frames.has(name)) continue;
        for (const f of tree.ancestry(name)) {               // lo que mueve al que sí está, aunque del otro no se sepa nada
          if (f.kind === FIXED) continue;
          let topic;
          try { topic = tree.topic_of(f); } catch (e) {
            if (!(e instanceof FrameError)) throw e;
            continue;
          }
          this._listen(state, null, topic);
          tf.topics.add(topic);
        }
      }
      const up = this._ancestry(state, source, now), down = this._ancestry(state, target, now);
      const named = [...up, ...down].filter((f) => !tree.frames.has(f.name)).map((f) => tf.frames.get(f.name));
      const plan = this._make_plan(state, tree.between(source, target, up, down), named);
      for (const f of plan.feeds) if (!f.name) tf.topics.add(f.topic);
      if (state.named.size >= TF_PLANS) state.named.clear();
      state.named.set(key, plan);
      return plan;
    }

    /** Tree.ancestry, si además se cuentan los marcos de /tf. */
    _ancestry(state, name, now) {
      const out = [], seen = new Set(), tf = this._tf;
      while (!state.tree.frames.has(name)) {
        if (seen.has(name))
          throw new FrameError(NO_PATH, `'${show(out[0].name)}', que llega por /tf, no cuelga de ningún marco de /frames: '${show(name)}' `
            + "cuelga de sí mismo (un ciclo). Revisa a quien lo publica");
        let feed = tf.frames.get(name);
        if (feed && this._late(feed.seen, now)) { this._forget(name); feed = undefined; }
        if (!feed) throw this._unknown(state, name, out.length ? out[0].name : "");
        out.push(feed.tracks[0].frame);
        seen.add(name);
        name = feed.tracks[0].frame.parent;
      }
      return [...out, ...state.tree.ancestry(name)];
    }

    /** ¿Sigue siendo ese el camino? */
    _still(plan, now) {
      const tf = this._tf;
      if (plan.version !== tf.version || plan.named.some((feed) => this._late(feed.seen, now))) return false;
      for (const feed of plan.named) {
        const { history } = feed.tracks[0];
        if (history.length && this._late(feed.good, now)) {  // sigue llegando, pero nada que sirva
          tf.total -= history.length;
          history.clear();
        }
      }
      return true;
    }

    _late(at, now) { return this.keep !== null && now !== null && abs(now - at) >= HISTORY_NS; }

    _forget(name) {
      const tf = this._tf;
      tf.total -= tf.frames.get(name).tracks[0].history.length;
      tf.frames.delete(name);
      if (tf.gone.size >= LIST_MAX) tf.gone.clear();
      tf.gone.add(name);
      tf.version++;
    }

    /** El nombre parecido, para el final de una frase; y para el medio. */
    _meant(state, name) {
      const near = state.tree.meant(name, this._tf.frames.keys());
      return near ? [`. ${near}`, near.endsWith("?") ? `. ${near} ` : `. ${near}. `] : ["", ". "];
    }

    /** No se sabe qué es `name`. `below`: el marco de /tf que se pidió y que cuelga de él ("" = se pidió `name`). */
    _unknown(state, name, below) {
      const { feed, gone } = this._tf, [near, then] = this._meant(state, name);
      let who = below ? `'${show(below)}' llega por /tf y cuelga de '${show(name)}', que` : `'${show(name)}'`;
      if (gone.has(name)) {
        who += " no está en /frames, y hace más de 10 s que no llega por /tf";
        if (!below) return new FrameError(UNKNOWN_FRAME, `${who}: quien lo publica dejó de verlo, o se detuvo`);
      } else if (feed.note === "new")
        return new FrameError(NO_DATA, `${who} no está en /frames${then}Acabo de empezar a escuchar /tf, por si llega por ahí${WAIT_NEW}`);
      else if (feed.note === "error")
        return new FrameError(NO_DATA, `${who} no está en /frames, y no puedo escuchar /tf, por donde podría llegar: ${feed.detail}`);
      else if (feed.note === "missing") who += " no está en /frames, y la grabación no trae /tf";
      else who += " no está en /frames ni llega por /tf" + (feed.wrong ? `, que trae ${feed.wrong} y ahí va ${feed.needs}` : "");
      if (below)
        return new FrameError(NO_PATH, `${who}. Todo lo de /tf tiene que colgar, directo o por otros de /tf, de un marco de /frames${near}`);
      return new FrameError(UNKNOWN_FRAME, who + (near || `. ${state.tree.names()}`));
    }

    /** El topic con TODOS los marcos que mueve, no solo los del camino: el mensaje ya llega entero. null si no mueve ninguno. */
    _feed(tree, topic, old) {
      const moved = tree.moved_by(topic);
      if (!moved) return null;
      const count = moved[0][3], feed = new Feed(topic, count), same = old !== null && old.count === count;
      if (same) Object.assign(feed, old, { tracks: [] });    // sus cuentas siguen
      else if (old) feed.restarted = old.restarted;          // lo de los demás topics sigue siendo de antes de eso
      const were = new Map(same ? old.tracks.map((t) => [t.key, t]) : []);
      for (const [f, key, index, n] of moved) {
        if (n !== count) continue;        // un topic con una pose y articulaciones a la vez: gana el primero
        const was = were.get(key);
        feed.tracks.push(new Track(f, key, index, feed, was ? was.history : new History(count > 0, this.keep, this._room),
          was ? was.bad : ""));
      }
      return feed;
    }

    _check_room(more) {
      if (this.keep !== null) return;     // en vivo ya tiene su tope: 10 s, y MAX_SAMPLES por marco
      let used = more;
      for (const feed of this._everyone()) for (const t of feed.tracks) used += t.history.bytes;
      if (used > MAX_BYTES)
        throw new RangeError(`esta grabación no cabe en la memoria del navegador (más de ${MAX_BYTES / 1024 / 1024} MB de marcos): `
          + "léela por pedazos, con un Buffer para cada uno");
    }

    // --- lo que llega ---
    /** Los topics que hay que escuchar: los de los caminos que se han consultado. */
    topics() { return this.feeds().map((f) => f.topic); }
    /** Los topics, con sus cuentas. Los marcos de /tf van aparte: moved_by. */
    feeds() { return [...(this._state ? this._state.feeds.values() : []), ...(this._tf && this._tf.feed ? [this._tf.feed] : [])]; }
    feed(topic) { return (topic === TF_TOPIC ? this._tf && this._tf.feed : this._state && this._state.feeds.get(topic)) || null; }
    /** Los marcos que salen de un topic. */
    moved_by(feed) { return feed.topic === TF_TOPIC ? [...this._tf.frames.keys()] : feed.tracks.map((t) => t.frame.name); }
    /** De quién es cada cosa: los topics de /frames, y cada marco de /tf. */
    _everyone() { return [...(this._state ? this._state.feeds.values() : []), ...(this._tf ? this._tf.frames.values() : [])]; }

    /** Una muestra de `topic`: un Odometry, Pose, Transform o JointState, como lo decodifica agmen.js. `t`: su t_data;
     *  `now`: la hora de aquí a la que llegó (si no se da, `t`); `real`: lo mismo en tiempo real, que no se detiene (si no se
     *  da, `now`). `clock` y `source`: env.clock y env.sourceId. `host`: la IP de donde llegó; `wall`: la hora de esta computadora
     *  al llegar, para comparar con `t` (si no se da, no se compara). true si entró. Si el topic trae otro tipo, va por wrong_type.
     *  Por /tf van varios, un FrameTransforms, y cada uno trae su hora: true si entró alguno. */
    add(topic, t, clock, source, message, now = null, real = null, host = "", wall = null) {
      const feed = this.feed(topic);
      if (!feed) return false;
      t = ns(t, "t"); source = sourceId(source); clock = clockNumber(clock, "add: clock");
      now = now === null ? t : ns(now, "now"); real = real === null ? now : ns(real, "real");
      if (typeof host !== "string") throw new TypeError(`add: host es una IP; llegó ${tell(host)}`);
      wall = nsOrNull(wall, "wall");
      const from = { t, clock, source, now, real, host, wall };
      if (topic === TF_TOPIC) return this._add_named(feed, named(message), from);
      const value = feed.count ? positions(feed, message) : poseNumbers(message);
      feed.received++; this._order++;
      if (!this._enter(feed, t, from)) return false;
      return feed.count ? this._put_positions(feed, t, value) : this._put_pose(feed, t, value);
    }

    /** ¿Entra lo de la hora `t`? Es lo mismo para un topic y para un marco de /tf. `from`: su sobre (con su hora) y cómo llegó. */
    _enter(feed, t, { t: sent, clock, source, now, real, host, wall }) {
      if (clock !== this.clock) {
        if (feed.owner.speaks(source, now, real)) {          // lo de otro nodo no cambia lo que se sabe del dueño
          count(feed, OTHER_CLOCK);
          this._notice(feed, "intruso", `⚠ ${this._other_clock_text(feed, clock, "de otro nodo, ")}: no uso esos datos, y lo del `
            + `primero sigue valiendo.${COUNTED}`);
          return false;
        }
        feed.clock = clock; feed.seen = now;
        return this._discard(feed, OTHER_CLOCK, this._other_clock_text(feed, clock));
      }
      if (t > sent + RESTART_NS) {        // con esa hora no se sabría ni si volvió a empezar
        if (feed.owner.speaks(source, now, real)) { count(feed, OTHER_SOURCE); return false; }
        feed.seen = now;
        const after = `${seconds(t - sent, 1)} después de la hora a la que se mandó`;
        for (const track of feed.tracks) track.bad = `su timestamp es de ${after}`;
        return this._discard(feed, BAD_SAMPLE, `${feed.what} trae un timestamp de ${after}, y nada se mide antes de que pase`);
      }
      const again = feed.owner.later !== 0n;                 // ¿el otro empezó con una hora de antes, aunque ya la alcanzó?
      let back = feed.last !== null && t < feed.last - RESTART_NS;
      if (!this._mine(feed, source, now, real, back)) return false;
      back = back || (again && feed.last === null);
      feed.clock = null; feed.wrong = "";
      const early = wall !== null && clock === 0 ? t - wall : 0n;
      if (early > CLOCK_BAD_NS || feed.streak || host !== feed.host) {
        const moved = host !== feed.host, now_early = early > CLOCK_BAD_NS;
        if (moved) { feed.host = host; feed.early = NOT_EARLY; }
        const was = feed.early, more = now_early && (!feed.streak || early > was.most + CLOCK_BAD_NS);
        if (more) feed.early = { by: early, at: real, since: real, most: early, sure: false };    // otra racha: algo cambió
        else if (now_early) feed.early = { ...was, by: early, at: real, most: max(was.most, early) };
        feed.streak = now_early;
        if (moved || more || (now_early && !feed.skew[1])) this._judge(feed, real);
      }
      if (this.keep !== null) {
        if (back) feed.restarted = this._order;
        else if (!feed.began) {
          feed.began = this._order;
          feed.ahead = this._who_is_ahead(t);
        }
      }
      if (feed.last !== null && t < feed.last) {
        const by = feed.last - t;
        if (by <= RESTART_NS)
          return this._discard(feed, OUT_OF_ORDER, `${feed.what} trae muestras en desorden (una de ${seconds(by, digitsFor(by))} `
            + "antes que la última)");
        for (const track of feed.tracks) track.history.clear();
        this._notice(feed, "reinicio", `⚠ ${feed.what} retrocedió ${seconds(by)}: se reinició quien lo publica. Vacié el historial de `
          + `${feed.moves}, y con eso solo uso lo que los demás topics manden desde ahora`);
      }
      feed.last = t; feed.seen = now;
      if (this._newest === null || t > this._newest) this._newest = t;
      return true;
    }

    /** Los que ya van por una hora de más de RESTART_NS después de `t` (su `key`). No cuentan los que llegaron en el mismo mensaje. */
    _who_is_ahead(t) {
      if (this._newest === null || this._newest <= t + RESTART_NS) return new Set();
      if (this._ahead[0] !== this._order || this._ahead[1] !== t) {      // en un mensaje de /tf, casi todos traen la misma hora
        const all = this._everyone().filter((f) => f.last !== null);
        this._newest = all.length ? all.map((f) => f.last).reduce(max) : null;
        this._ahead = [this._order, t, new Set(all.filter((f) => f.last > t + RESTART_NS && f.began !== this._order).map((f) => f.key))];
      }
      return this._ahead[2];
    }

    _pose_of(feed, value) {               // null si no sirve
      try { return rigid(...value); } catch (e) {
        if (!(e instanceof BadSample)) throw e;
        for (const track of feed.tracks) track.bad = e.message;
        this._discard(feed, BAD_SAMPLE, `${feed.what} trae una pose que no sirve (${e.message})`);
        return null;
      }
    }

    // --- los marcos que llegan por /tf ---
    _add_named(feed, transforms, from) {
      const tf = this._tf, last = new Map(), more = Math.max(0, transforms.length - LIST_MAX);
      let used = 0;
      this._order++;
      feed.wrong = "";
      if (this.keep !== null && abs(from.now - tf.swept) >= SEC) this._sweep(from.now);
      for (const x of transforms.slice(0, LIST_MAX)) {       // si viene dos veces en el mismo mensaje, vale la última
        const was = last.get(x.name);
        if (was && was.parent !== x.parent)
          this._tell("dos padres", x.name, `⚠ /tf trae el marco '${show(x.name)}' con dos padres en el mismo mensaje: vale el último, `
            + `'${show(x.parent)}'.`);
        last.set(x.name, x);
      }
      for (const x of last.values()) used += this._add_one(feed, x, from) ? 1 : 0;
      if (more) this._full(feed, more);
      feed.received += last.size + more;
      feed.used += used;
      if (this.keep !== null && tf.total > TF_SAMPLES) this._shrink();
      return used > 0;
    }

    _add_one(topic, { name, parent, timestamp, value }, from) {
      const tf = this._tf, { now } = from;
      const refuse = (why, counted, text) => {
        count(topic, counted);
        this._tell(why, name, `⚠ /tf trae ${text}.${COUNTED}`);
        return false;
      };
      if (this._state.tree.frames.has(name))
        return refuse("declarado", OTHER_SOURCE, `el marco '${show(name)}', que ya está en /frames: vale el de /frames, y el de /tf no lo uso `
          + "(un marco, un dueño). Ponle otro nombre, o quita su [[frame]] de robot.toml");
      let feed = tf.frames.get(name);
      if (feed && this._late(feed.seen, now)) { this._forget(name); feed = undefined; }
      const isNew = !feed, wrong = isNew ? name_problem(name) : null;
      if (wrong) return refuse("nombre", BAD_SAMPLE, `un marco que no uso: ${show(wrong, 398)}`);
      if (isNew || parent !== feed.tracks[0].frame.parent) {
        const problem = name_problem(parent);
        if (problem) return refuse("nombre", BAD_SAMPLE, `el marco '${show(name)}', y no lo uso por su padre: ${show(problem, 398)}`);
      }
      if (isNew) {
        if (tf.frames.size >= LIST_MAX) this._sweep(now);
        if (tf.frames.size >= LIST_MAX) return this._full(topic, 1);
        feed = new Feed(TF_TOPIC, 0, name, now);
        feed.discarded = topic.discarded;                    // se cuentan juntos
        feed.tracks = [this._named_track(feed, parent)];
      }
      let track = feed.tracks[0], t = timestamp;
      const before = track.history.length;
      if (t <= 0n) {
        this._tell("t-cero", name, `⚠ /tf trae el marco '${show(name)}' con timestamp = ${t}, o sea sin hora: uso la de su mensaje. Llénalo `
          + "con la hora a la que se midió (node.now(), si es de ahora).");
        t = from.t;
      }
      const pose = this._enter(feed, t, from) ? this._pose_of(feed, value) : null;
      if (pose) {
        if (parent !== track.frame.parent) track = this._new_parent(feed, parent, t, now);
        track.bad = "";
        track.history.add(t, pose, this._order);
        feed.good = now; feed.tracks = [track];
      }
      tf.total += feed.tracks[0].history.length - before;
      if (isNew) { tf.frames.set(name, feed); tf.gone.delete(name); tf.version++; }
      return pose !== null;
    }

    _named_track(feed, parent) {
      const frame = { name: feed.name, parent, kind: TOPIC, topic: TF_TOPIC, hold_ms: 0 };
      return new Track(frame, "", 0, feed, new History(false, this.keep, this._room), "");
    }

    /** Cambió de padre: su historial vuelve a empezar. */
    _new_parent(feed, parent, t, now) {
      const old = feed.tracks[0].frame.parent, track = this._named_track(feed, parent);
      feed.turns = [...feed.turns.filter((x) => abs(now - x) < HISTORY_NS).slice(-2), now];
      if (this.recorded)
        this._tell("padre", feed.name, `⚠ en la grabación, ${feed.what} cambia de padre, de '${show(old)}' a '${show(parent)}': vale el `
          + "último, y lo de antes del cambio no se puede consultar.");
      else if (feed.turns.length === 3)   // va y viene: no es algo que el robot tomó y soltó
        this._tell("padre", feed.name, `⚠ ${feed.what} cambia de padre a cada rato, entre '${show(old)}' y '${show(parent)}', y cada vez se `
          + "vacía su historial. Un marco cuelga de uno solo: publícalo siempre desde el mismo.");
      this._tf.version++;
      track.before = [old, t];
      return track;
    }

    /** Olvida los que ya no llegan. */
    _sweep(now) {
      this._tf.swept = now;
      for (const f of [...this._tf.frames.values()]) if (this._late(f.seen, now)) this._forget(f.name);
    }

    _full(feed, n) {
      count(feed, TOO_MANY, n);
      this._say(JSON.stringify(["tf", "lleno"]), `⚠ /tf trae más de ${LIST_MAX} marcos a la vez: no uso los que pasan de ahí. ¿Un nodo `
        + `inventa un nombre nuevo en cada mensaje?${COUNTED}`);
      return false;
    }

    /** Ya no caben: recorta lo más viejo de los que más tienen, todos hasta el mismo largo. Deja un hueco, para no hacerlo en
     *  cada muestra. */
    _shrink() {
      const histories = [...this._tf.frames.values()].map((f) => f.tracks[0].history);
      const sizes = histories.map((h) => h.length).sort((a, b) => a - b);
      let left = TF_SAMPLES - Math.floor(TF_SAMPLES / 16);
      for (const [i, n] of sizes.entries()) {
        const rest = sizes.length - i;
        if (n * rest > left) {
          for (const h of histories) h.shrink(Math.max(1, Math.floor(left / rest)));
          break;
        }
        left -= n;
      }
      this._tf.total = histories.reduce((sum, h) => sum + h.length, 0);
    }

    _notice(feed, why, text) {
      if (feed.name) this._tell(why, feed.name, text); else this._say(`${feed.topic} ${why}`, text);
    }

    /** Los avisos de TF_NOTICES marcos de /tf por motivo: quien inventa nombres no se lleva los de los demás. */
    _tell(why, name, text) {
      const all = this._tf.told;
      if (!all.has(why)) all.set(why, new Set());
      const told = all.get(why);
      if (told.has(name) || told.size >= TF_NOTICES) return;
      told.add(name);
      this._say(JSON.stringify(["tf", why, name]), text + (told.size === TF_NOTICES ? " Si hay más marcos así, ya no los digo." : ""));
    }

    _put_pose(feed, t, value) {
      const pose = this._pose_of(feed, value);
      if (!pose) return false;
      for (const track of feed.tracks) { track.bad = ""; track.history.add(t, pose, this._order); }
      feed.used++;
      return true;
    }

    _put_positions(feed, t, values) {
      const bad = [];
      for (const track of feed.tracks) {
        const value = values[track.index];
        if (Number.isFinite(value)) { track.bad = ""; track.history.add(t, value, this._order); continue; }
        track.bad = `la posición de '${track.frame.joint}' es ${general(value)}`;
        bad.push(track.frame.joint);
      }
      if (bad.length)
        this._discard(feed, BAD_SAMPLE, `${feed.topic} trae posiciones que no son un número (${some(bad)})`,
          "sus marcos se quedan con lo anterior y los demás siguen");
      if (bad.length === feed.tracks.length) return false;
      feed.used++;
      return true;
    }

    /** Por `topic` llegó un mensaje de otro tipo, `name`. `source`, `now` y `real`: como en add, si se saben. */
    wrong_type(topic, name, source = null, now = 0n, real = null) {
      const feed = this.feed(topic);
      if (!feed) return;
      feed.received++;
      now = ns(now, "now"); real = real === null ? now : ns(real, "real");
      if (source === null || !feed.owner.speaks(sourceId(source), now, real)) feed.wrong = name;
      this._discard(feed, WRONG_TYPE, `${topic}${feed.moves && `, de donde sale ${feed.moves},`} trae ${name} y ahí va ${feed.needs}`);
    }

    /** Por `topic` llegó un mensaje que no se pudo leer. */
    unreadable(topic, problem) {
      const feed = this.feed(topic);
      if (!feed) return;
      feed.received++;
      for (const track of feed.tracks) track.bad = problem;
      this._discard(feed, BAD_SAMPLE, `${topic} trae un mensaje que no se puede leer (${problem})`);
    }

    _discard(feed, why, text, then = "no uso esos datos") {
      count(feed, why);
      this._notice(feed, why, `⚠ ${text}: ${then}.${COUNTED}`);
      return false;
    }

    /** ¿Es del dueño del topic? */
    _mine(feed, source, now, real, back) {
      const { owner } = feed, rival = owner.rival, silent = owner.heard.length ? owner.gaps(now, real)[1] : 0n;
      const mine = owner.takes(source, now, real, back);
      if (mine === false) {
        count(feed, OTHER_SOURCE);
        if (owner.quiet)
          this._notice(feed, "callado", `⚠ ${this._quiet_text(feed)}. Si no vuelve, en un momento uso al otro y vacío `
            + `el historial de ${feed.moves}`);
        return false;
      }
      if (mine === null) {
        for (const track of feed.tracks) track.history.new_owner();
        feed.last = this.keep !== null || feed.last === null ? null : feed.last + 1n;      // (la misma hora, ya no)
        if (feed.last !== null) this._newest = max(this._newest, feed.last);
        this._notice(feed, "dueño", `⚠ quien publicaba ${feed.what} calló ${seconds(silent, 1)} y ahora lo publica otro: `
          + (this.keep === null ? `no uno lo de los dos en ${feed.moves}` : `vacié el historial de ${feed.moves}`));
      } else if (rival) {
        owner.rival = false;
        this._notice(feed, "dos", `⚠ dos nodos publican ${feed.what}${feed.name ? "" : `, de donde sale ${feed.moves}`}: uso el primero que `
          + `llegó y tiro lo del otro. Un marco, un dueño: ${feed.name ? "quita uno, o dales nombres distintos"
            : "deja uno, o declara un [[mux]] en ese topic"}.${COUNTED}`);
      }
      return true;
    }

    // --- los relojes de otras computadoras ---
    /** Lo que se sabe del reloj de cada computadora: un Map de su IP a { name, ahead, err, at }, en ns (ahead: cuánto va
     *  adelantado respecto al de aquí, null si no se sabe; err: ± cuánto; at: cuándo se midió, como `real`, y sin él no se
     *  afirma que el reloj esté bien). Se llama cada rato, aunque no haya nada nuevo: también caduca lo
     *  que se vio en las muestras. `real`: como en add. */
    set_clocks(clocks, real) {
      if (!(clocks instanceof Map)) throw new TypeError(`set_clocks va con un Map de IP a { name, ahead, err, at }; llegó ${tell(clocks)}`);
      real = ns(real, "set_clocks: real");
      const own = new Map();
      for (const [host, { name, ahead = null, err = 0n, at = null }] of clocks)
        own.set(host, { name: String(name), ahead: nsOrNull(ahead, "set_clocks: ahead"), err: ns(err, "set_clocks: err"),
          at: nsOrNull(at, "set_clocks: at") });
      this._clocks = own;
      const known = new Map();
      for (const [host, r] of own) {
        const was = this._known.get(host);
        if (r.ahead === null) continue;
        if (r.err <= CLOCK_BAD_NS || abs(r.ahead) - r.err > CLOCK_BAD_NS) known.set(host, [r, real]);
        else if (was && real - was[1] <= CLOCK_MEMORY_NS) known.set(host, [{ ...was[0], name: r.name }, was[1]]);
      }
      this._known = known;
      const first = (a, b) => (a === b ? 0 : after([...a], [...b]) ? 1 : -1);
      const feeds = this._everyone().sort((a, b) => first(a.topic, b.topic) || first(a.name, b.name));     // el aviso nombra el primero
      this._skewed = new Set(feeds.map((f) => f.host).filter((host) => this._is_skewed(host)));
      for (const feed of feeds) {
        if (feed.early.by && real - feed.early.at > HISTORY_NS) feed.early = NOT_EARLY;    // ya no queda en el historial
        this._judge(feed, real);
      }
      for (const host of this._warned.keys())    // si se arregla y vuelve a pasar, se repite
        if (!this._skewed.has(host) && !feeds.some((f) => f.host === host && f.early.by)) this._warned.delete(host);
      for (const [host, at] of this._said) if (real - at >= CLOCK_NOTICE_NS) this._said.delete(host);
    }

    /** La última medida de su reloj que alcanzó para saber si va mal, mientras se siga midiendo. */
    _measured(host) {
      const known = this._known.get(host);
      return known ? known[0] : null;
    }

    _is_skewed(host) {
      const r = this._measured(host), was = this._skewed.has(host);
      return r ? abs(r.ahead) > (was ? CLOCK_GOOD_NS - 1n : CLOCK_BAD_NS) : was;
    }

    /** ¿Es de fiar la hora de este topic? Deja en feed.skew lo que dirán las consultas, y avisa una vez por computadora y por
     *  causa; o más, si la diferencia ya es otra. */
    _judge(feed, real) {
      const { what, host } = feed, r = this._measured(host), early = feed.early.by;
      const wrong = `las poses que salen de ${what} no son del instante que dicen`;
      const check = "evisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)";
      let skew = 0n, text = "", cause = "";                  // cause: "reloj", "nodo", o "" si no se sabe cuál de los dos
      if (this.clock !== 0) ;             // en simulación y en reproducción la hora es una para todos
      else if (r && this._skewed.has(host)) {
        skew = r.ahead; cause = "reloj";
        text = `${what} viene de ${r.name}, y su reloj va ${duration(skew)} ${skew > 0n ? "adelantado" : "atrasado"} respecto al de esta `
          + `computadora (±${duration(r.err)}): ${wrong}. No se sabe cuál de los dos relojes está mal: r${check}`;
      } else if (early > CLOCK_BAD_NS + (r ? max(r.ahead, 0n) + r.err : 0n)) {
        skew = early;
        if (r && r.at !== null && feed.early.since + SURE_NS <= r.at && r.at <= feed.early.at - SURE_NS)
          feed.early = { ...feed.early, sure: true };
        const sure = r && feed.early.sure;
        if (sure || THIS_HOST.includes(host)) cause = "nodo";
        const known = this._clocks.get(host), then = "revisa su t_data, que es la hora de Agmen a la que se midió";
        text = `${what} llega ${duration(early)} antes de la hora que trae, y nada se mide antes de que pase: ${wrong}. `
          + (sure ? `Lo publica un nodo de ${r.name}, y su reloj sí coincide con el de aquí: ${then}`
            : THIS_HOST.includes(host) ? `Lo publica un nodo de esta computadora: ${then}`
              : `Viene de ${known ? known.name : host}: su reloj va adelantado, el de aquí va atrasado, o su nodo pone mal el t_data. `
                + `Primero r${check}`);
      }
      feed.skew = [skew, text];
      if (!text) return;
      if (!this._warned.has(host)) this._warned.set(host, new Map());
      const told = this._warned.get(host), err = r ? r.err : 0n;
      const news = told.has(cause) ? cause === "reloj" && another(told.get(cause), skew, err)
        : cause !== "" || !told.size;                        // que ya no se sepa la causa no es una noticia
      if (!news || (this._said.has(host) && real - this._said.get(host) < CLOCK_NOTICE_NS)) return;    // (o se dirá en otro set_clocks)
      told.set(cause, [skew, err]); this._said.set(host, real);
      this._say(`relojes ${host} ${++this._warnings}`, `⚠ ${text}`);
    }

    // --- consultar ---
    /** Lo que lleva los puntos de `source` a `target` en el instante `at` (ns en BigInt, o LATEST). Contesta ya, con lo que
     *  hay; si no se puede, r.ok es false y trae `reason` y `text`.
     *
     *  Con dos instantes: `source` como estaba en `source_time`, visto desde `target` como está en `target_time`; `fixed` es
     *  un marco que no se movió entre los dos (casi siempre "odom").
     *
     *  `now`: la hora de Agmen, para la edad y los textos; sin ella, con LATEST la edad es NaN. `real`: el tiempo real, como
     *  en add (si no se da, `now`). */
    lookup({ source, target, at = null, source_time = null, target_time = null, fixed = null, now = null, real = null, ...rest } = {}) {
      unknown("lookup", rest);
      const instant = (name, value) => (value === LATEST ? LATEST : ns(value, `lookup: ${name}`));
      for (const [name, value] of [["source", source], ["target", target], ...(fixed === null ? [] : [["fixed", fixed]])])
        if (typeof value !== "string") throw new TypeError(`lookup: ${name} es el nombre de un marco; llegó ${String(value)}`);
      now = nsOrNull(now, "lookup: now"); real = real === null ? now : ns(real, "lookup: real");
      if (source_time === null && target_time === null && fixed === null) {
        if (at === null) throw new TypeError("lookup necesita at: el instante en ns (ej. env.tData), o at: LATEST para lo último que haya");
        at = instant("at", at);
        return this._answer((plans) => {
          const plan = this._plan(source, target, now);
          plans.push(plan);
          const [moved, age, held] = this._moved(this._views(plan)[0], at, now, real);
          return new FrameResult(plan.path.resolve(moved), age, held);
        });
      }
      if (at !== null || source_time === null || target_time === null || fixed === null)
        throw new TypeError("lookup con dos instantes lleva source_time, target_time y fixed (los tres, y sin at)");
      const first_at = instant("source_time", source_time), second_at = instant("target_time", target_time);
      return this._answer((plans) => {
        const first = this._plan(source, fixed, now), second = this._plan(fixed, target, now);
        plans.push(first, second);
        const [a, b] = this._views(first, second);
        const [moved_a, age_a, held_a] = this._moved(a, first_at, now, real), [moved_b, age_b, held_b] = this._moved(b, second_at, now, real);
        const t = finite(compose(second.path.resolve(moved_b), first.path.resolve(moved_a)));
        return new FrameResult(t, Math.max(age_a, age_b), held_a || held_b);               // (NaN si una es NaN)
      });
    }

    /** La respuesta, o por qué no; y lo que haya que decir de los relojes, del topic que más difiere. */
    _answer(ask) {
      const plans = [];
      let r, worst = 0n;
      try { r = ask(plans); } catch (e) {
        if (!(e instanceof FrameError)) throw e;
        r = new FrameResult(null, NaN, false, e.reason, e.text, e._gap);
      }
      for (const { feeds } of plans)
        for (const { skew: [by, text] } of feeds) if (text && abs(by) > worst) { worst = abs(by); r.clock_warning = text; }
      return r;
    }

    /** De cada marco que se mueve, en cada camino: su Track y desde qué muestra vale. Si uno de sus topics volvió a empezar,
     *  de los demás solo lo que llegó después. FrameError si de alguno no hay nada. */
    _views(...plans) {
      const feeds = plans.flatMap((p) => p.feeds);
      let restart = 0, who = "";          // desde qué orden vale lo de los demás, y por qué
      for (const feed of feeds) {
        if (feed.owner.doubt && this.keep !== null)
          throw new FrameError(NO_DATA, `quien publica ${feed.what}${feed.name ? "" : `, de donde sale ${feed.moves},`} calló, y otro nodo lo `
            + "publica con una hora de antes: parece que volvió a empezar. Espero a ver cuál de los dos sigue");
        if (feed.restarted > restart) { restart = feed.restarted; who = `${feed.what} volvió a empezar`; }
        if (feed.ahead.size && feed.began > restart) {
          const other = feeds.find((f) => feed.ahead.has(f.key));
          if (other) {
            restart = feed.began;
            who = `${feed.what}, que se empezó a escuchar después, trae una hora de antes que la de ${other.what}`;
          }
        }
      }
      return plans.map((plan) => plan.tracks.map((track) => {
        const h = track.history;
        if (h.n === h.start) throw this._no_data(track, "");
        if (h.orders[h.start] >= restart) return { track, h, start: h.start, after: "" };
        const start = bisect(h.orders, restart, h.start, h.n, false);
        if (start === h.n) throw this._no_data(track, who);
        return { track, h, start, after: who };              // after: por qué se quitó lo del principio
      }));
    }

    /** [Map(marco que se mueve → lo que lo mueve en `at`), la edad, si algo se sostuvo con hold_ms]. */
    _moved(views, at, now, real) {
      const moved = new Map();
      if (!views.length) return [moved, 0, false];
      const newest = views.map((v) => v.h.times[v.h.n - 1]), last = newest.reduce(max);
      let asked = at, slowest = null, late = 0;
      if (at === LATEST) {                // el último instante que todos pueden contestar
        let i = 0;
        views.forEach((v, k) => { if (newest[k] + v.track.hold < newest[i] + views[i].track.hold) i = k; });
        at = min(last, newest[i] + views[i].track.hold);
        slowest = [views[i].track.feed, newest[i]];
        asked = this.recorded ? last : now;
      }
      views.forEach((v, i) => {
        if (at < v.h.times[v.start] || (this.keep !== null && at < newest[i] - this.keep)) throw this._too_old(v, at, newest[i], now, slowest);
        if (at - newest[i] - v.track.hold > at - newest[late] - views[late].track.hold) late = i;
      });
      let oldest = at, held = false;
      for (const { track, h, start } of views) {
        const i = bisect(h.times, at, start, h.n, true) - 1, before = h.times[i];
        let value = h.at(i);
        if (before < at) {
          let hold = i === h.n - 1;
          if (!hold) {
            const next = h.times[i + 1], gap = next - before;
            hold = (gap > GAP_NS && gap > track.hold) || h.broken(before, next);
            if (!hold) value = interpolate(value, h.at(i + 1), Number(at - before) / Number(gap));
            else if (at - before > track.hold) throw this._gap(track, at, before, next);
          }
          if (hold) { oldest = min(oldest, before); held = true; }
        }
        moved.set(track.frame.name, value);
      }
      if (at > newest[late] + views[late].track.hold)        // después de los huecos: esos no se arreglan esperando
        throw this._not_yet(views[late], at, now, real);
      return [moved, asked === null ? NaN : Number(asked - oldest) / 1e9, held];
    }

    // --- por qué no ---
    no_tree() {
      return new FrameError(NO_TREE, this.tree_note === "new"
        ? `todavía no llega /frames, que sale una vez por segundo. Si nadie lo publica: ${PUBLISH_TREE}`
        : this.tree_note === "nobody" ? `nadie publica /frames: ${PUBLISH_TREE}` : this.tree_note);
    }

    _other_clock_text(feed, clock, who = "") {
      return `${feed.what} llega ${who}con reloj ${CLOCK_NAMES[clock] || "?"} y ${this.recorded ? "el /frames de esta grabación" : "este nodo"} `
        + `usa el ${CLOCK_NAMES[this.clock] || "?"}`;
    }

    _not_ours(feed) {                     // OTHER_CLOCK, si lo que llega ahora es de otro reloj
      return feed.clock === null ? null : new FrameError(OTHER_CLOCK, this._other_clock_text(feed, feed.clock)
        + (this.recorded ? "" : ". Con agmen run, todos los nodos usan el mismo"));
    }

    _quiet_text(feed) { return `quien publica ${feed.what} lleva ${seconds(feed.owner.quiet, 1)} callado y ya lo publica otro nodo`; }

    _no_data(track, restarted) {
      const { feed } = track, { topic } = feed, { name } = track.frame, other = this._not_ours(feed);
      if (other) return other;
      const no = (text) => new FrameError(NO_DATA, text);
      if (feed.wrong) return no(`${topic}, de donde sale ${name}, trae ${feed.wrong} y ahí va ${feed.needs}`);
      if (track.bad) return no(`lo que llega por ${topic}, de donde sale ${name}, no sirve: ${track.bad}`);
      if (restarted)
        return no(`${restarted}, y de ${topic}, de donde sale ${name}, no ha llegado nada desde entonces: lo de antes no se junta con lo `
          + `nuevo. Si ${topic} se publica una sola vez, declara ${name} como marco fijo, o repítelo, por ejemplo una vez por segundo`);
      if (feed.owner.quiet) return no(`no hay nada de ${topic}, de donde sale ${name}: ${this._quiet_text(feed)}`);
      switch (feed.note) {
        case "nobody": return no(`nadie publica ${topic}, de donde sale ${name}: arranca el nodo que lo publica`);
        case "silent": return no(`hay quien publique ${topic}, de donde sale ${name}, pero no ha llegado nada`);
        case "missing": return no(`la grabación no trae ${topic}, de donde sale ${name}`);
        case "error": return no(`no puedo escuchar ${topic}, de donde sale ${name}: ${feed.detail}`);
        default: return no(`acabo de empezar a escuchar ${topic}, de donde sale ${name}, y todavía no llega nada${WAIT_NEW}`);
      }
    }

    _gap(track, at, before, next) {
      const { name, kind, hold_ms } = track.frame, topic = track.feed.what, d = digitsFor(min(at - before, next - at)), gap = next - before;
      const where = `entre t = ${seconds(before, d)} y t = ${seconds(next, d)}`;
      if (track.history.broken(before, next))
        return new FrameError(NO_DATA, `${where} cambió quien publica ${topic}, y no se une lo de uno con lo del otro: no se sabe dónde `
          + `estuvo ${name} en t = ${seconds(at, d)}`, true);
      let text = `${where} no llegó nada que sirva de ${topic} (${seconds(gap, 1)})${track.hold ? `, y su hold_ms, ${hold_ms}, ya pasó` : ""}: `
        + `no se sabe dónde estuvo ${name} en t = ${seconds(at, d)}`;
      if (kind === TOPIC && !track.feed.name && gap <= HISTORY_NS)
        text += `. Si cambia despacio, ponle hold_ms = ${(gap + MS - 1n) / MS} o más en su [[frame]]`;
      return new FrameError(NO_DATA, text, true);
    }

    _too_old(view, at, last, now, slowest) {
      const { feed, frame, before: [parent, since] } = view.track, topic = feed.what, first = view.h.times[view.start], d = digitsFor(first - at);
      const what = slowest ? `lo último que todos pueden contestar es t = ${seconds(at, d)}, por ${slowest[0].what},` : `pediste t = ${seconds(at, d)}`;
      const old = (text) => new FrameError(TOO_OLD, text);
      const kept = this.keep === null ? "" : `solo se guardan ${general(Number(this.keep) / 1e9, 6)} s`;
      if (view.after)                     // nadie dejó de llegar
        return old(`${what} y de ${topic} solo sirve lo que hay desde t = ${seconds(first, d)}: lo de antes ya no, porque ${view.after}. `
          + "Pregunta otra vez en un momento");
      if (parent && first === since)
        return old(`${what} y ${topic} cuelga de '${show(frame.parent)}' desde t = ${seconds(first, d)}; antes, de '${show(parent)}'. No se une `
          + "lo de un padre con lo del otro: solo sirve lo de después del cambio");
      if (feed.name && view.h.lost !== null && view.h.lost >= last - this.keep)
        return old(`${what} y de ${topic} solo tengo ${seconds(last - first, 1)}, desde t = ${seconds(first, d)}: llegan tantas muestras por /tf `
          + `que no caben ${general(Number(this.keep) / 1e9, 6)} s. Publica menos marcos, o a menos Hz`);
      if (slowest && this.keep !== null && at >= last - this.keep)     // quizá nadie dejó de llegar
        return old(`${what} y lo primero que tengo de ${topic} es de ${seconds(first, d)}. Al empezar es normal: pregunta otra vez en un `
          + `momento. Si sigue igual, ${slowest[0].what} dejó de llegar: revisa a quien lo publica`);
      if (slowest)
        return old(`lo último de ${slowest[0].what} es ${seconds(last - slowest[1], 1)} más viejo que lo último de ${topic}, del que `
          + `${kept || "no hay nada tan viejo"}: ${slowest[0].what} dejó de llegar. Revisa a quien lo publica`);
      if (this.keep !== null && at < last - this.keep)
        return old(now !== null && now - at > this.keep ? `pediste hace ${seconds(now - at, 1)} y ${kept} (de ${topic})`
          : `pediste ${seconds(last - at, 1)} antes de lo último de ${topic} y ${kept}`);
      return old(`pediste t = ${seconds(at, d)} y lo primero que ${this.recorded ? "trae la grabación" : "tengo"} de ${topic} es de `
        + `${seconds(first, d)}${this.recorded ? "" : ": empecé a escucharlo después"}`);
    }

    _not_yet({ track, h, start }, at, now, real) {
      const { feed, frame } = track, other = this._not_ours(feed);
      if (other) return other;
      const last = h.times[h.n - 1], first = Math.max(start, h.n - RATE_SAMPLES), d = digitsFor(at - last);
      const hz = h.n - 1 > first ? (h.n - 1 - first) * 1e9 / Number(last - h.times[first]) : 0;
      const notes = hz ? [`llega a ${general(hz, 3)} Hz`] : [];
      if (frame.kind === TOPIC && frame.hold_ms) notes.push(`y su hold_ms, ${frame.hold_ms}, ya pasó`);
      const text = `${frame.parent} → ${frame.name}: pediste t = ${seconds(at, d)} y lo último de ${feed.what} es de ${seconds(last, d)}`
        + (notes.length ? ` (${notes.join(" ")})` : "");
      const not = (more) => new FrameError(NOT_YET, text + more);
      if (this.recorded) return not(". La grabación no trae más");
      if (feed.wrong || track.bad) return not(`. Lo que llegó después no sirve: ${track.bad || `es ${feed.wrong}, y ahí va ${feed.needs}`}`);
      if (feed.owner.quiet) return not(`; ${this._quiet_text(feed)}. Si el primero no vuelve, uso al otro`);
      if (now !== null) {
        const late = now - last;
        if (late > STOPPED_NS && late > track.hold && !(hz && late <= 5e9 / hz)) {
          const heard = feed.owner.heard, silent = real - heard[heard.length - 1][1];
          return not(silent > max(STOPPED_NS, 5n * (feed.owner.period(1) || 0n))           // de verdad no llega
            ? `. Dejó de llegar hace ${seconds(silent, 1)}: ${feed.name ? "quien lo publica dejó de verlo, o se detuvo" : "revisa a quien lo publica"}`
            : `. Sí llega, pero con una hora ${seconds(late, 1)} atrás de la de este nodo: quien lo publica volvió a empezar, o los relojes no `
              + "coinciden");
        }
        if (at - now > STOPPED_NS) return not(`. Ese instante es ${seconds(at - now, 1)} después de ahora`);
      }
      return not(hz > 0 && hz <= SLOW_HZ && frame.kind === TOPIC && !frame.hold_ms && !feed.name ? WAIT_SLOW : WAIT);
    }
  }

  const count = (feed, why, n = 1) => { feed.discarded[why] = (feed.discarded[why] || 0) + n; };

  /** Los marcos de un FrameTransforms. TypeError si es otra cosa. */
  function named(message) {
    const bad = (text) => { throw new TypeError(`por ${TF_TOPIC} va un FrameTransforms y ${text}; si llegó otra cosa, dilo con wrong_type`); };
    if (!message || !Array.isArray(message.transforms)) bad("no trae transforms");
    return message.transforms.map((x) => {
      if (!x || typeof x.child_frame_id !== "string" || typeof x.parent_frame_id !== "string") bad("sus marcos no traen sus nombres");
      return { name: x.child_frame_id, parent: x.parent_frame_id, timestamp: ns(x.timestamp, "timestamp"), value: poseNumbers(x) };
    });
  }

  function positions(feed, message) {
    const p = message && message.position;
    if (!p || p.length !== feed.count || !Array.prototype.every.call(p, (x) => typeof x === "number"))
      throw new TypeError(`por ${feed.topic} va ${feed.needs}, con sus posiciones en position; si llegó otra cosa, dilo con wrong_type`);
    return p;
  }

  function unknown(who, rest) {           // una opción mal escrita no se ignora
    const [name] = Object.keys(rest);
    if (name !== undefined) throw new TypeError(`${who}: no existe la opción ${name}`);
  }

  // ---------------- los mensajes que esperan ----------------
  /** Los mensajes guardados hasta que se puedan transformar, en el orden en que llegaron. `answer(held)` hace su consulta: un
   *  FrameResult. `max_wait` en ns. */
  class Waiting {
    constructor(max_wait, queue, answer) {
      this.max_wait = ns(max_wait, "max_wait"); this.queue = queue; this.answer = answer; this.pending = [];
    }

    add(item, at, now) {
      this.pending.push({ item, at: ns(at, "at"), deadline: ns(now, "now") + this.max_wait, reason: NOT_YET });
    }

    /** Los que quedaban, al cerrar. */
    drain() { return this.pending.splice(0); }

    /** [mensaje, resultado] de los que ya se deciden: si r.ok, se entrega; si no, se tira. `now()` da la hora. */
    *pump(now) {
      const { pending } = this;
      while (pending.length) {
        const held = pending[0], r = this.answer(held);
        if (!r.ok && waits(r) && now() < held.deadline) { held.reason = r.reason; break; }
        pending.shift();
        yield [held, r];
      }
      while (pending.length > this.queue) {
        const held = pending.shift();
        yield [held, new FrameResult(null, NaN, false, QUEUE_FULL,
          `se juntaron más de ${this.queue} mensajes esperando (el más viejo, por ${held.reason}): sube queue=`)];
      }
    }
  }

  // ---------------- los tramos de una grabación ----------------
  /** Parte una grabación donde el tiempo vuelve a empezar (frames_buffer.split_restarts, con sus límites). `entries`: [topic,
   *  t_data, source_id, cuándo llegó] en el orden en que se grabaron; t_data null = no cuenta. `silence`: { topic: ns }, de los
   *  topics donde no se mide, cuánto calla su dueño antes de perderlo. Devuelve [{ ranges: { topic: [primero, después del
   *  último] }, first, last }]. */
  function split_restarts(entries, silence = {}) {
    const rows = [], ends = new Map(), may = new Map(Object.entries(silence).map(([k, v]) => [k, ns(v, "silence")]));
    for (const [topic, t, source, now] of entries) {
      const row = [topic, nsOrNull(t, "t"), sourceId(source), ns(now, "now")];
      if (row[1] !== null) {
        if (!ends.has(topic)) ends.set(topic, new Map());
        ends.get(topic).set(row[2], [rows.length, row[1], row[3]]);
      }
      rows.push(row);
    }
    const seen = new Map(), ahead = new Set(), segments = [];
    const open = () => segments.push({ ranges: Object.create(null), first: null, last: null });
    const saw = (segment, s) => {
      if (s.first === null) return;
      segment.first = segment.first === null ? s.first : min(segment.first, s.first);
      segment.last = segment.last === null ? s.last : max(segment.last, s.last);
    };
    let began = 0n, clock = 0n;           // del tramo de ahora: con qué hora empezó, y por cuál va
    open();
    rows.forEach(([topic, t, source, now], row) => {
      if (!seen.has(topic)) seen.set(topic, { owner: new Owner(), count: 0, first: null, last: null, before: null, newest: null });
      const s = seen.get(topic), i = s.count++, { ranges } = segments[segments.length - 1], quiet = may.get(topic) || null;
      if (ranges[topic]) ranges[topic][1] = i + 1; else ranges[topic] = [i, i + 1];
      if (t === null) return;
      const back = s.newest !== null && t < s.newest - RESTART_NS;
      const late = segments.length > 1 && !ahead.has(topic) && clock - began <= SETTLE_NS;           // le toca volver a empezar
      const gone = back && s.owner.heir(source, row, t, now, ends.get(topic), quiet, late);
      if (s.owner.takes(source, now, now, back, quiet, gone) === false) return;
      s.newest = t;
      if (s.last !== null && t < s.last - RESTART_NS) {
        const [start] = ranges[topic];
        delete ranges[topic];
        if (late) {                       // lo suyo de este tramo era todavía del anterior
          const old = segments[segments.length - 2];
          if (old.ranges[topic]) old.ranges[topic][1] = i; else old.ranges[topic] = [start, i];
          saw(old, s);
        } else {
          if (i > start) ranges[topic] = [start, i];
          for (const other of seen.values()) {
            saw(segments[segments.length - 1], other);
            other.before = other.last; other.first = other.last = null;
          }
          open();
          began = clock = t;
          ahead.clear();
        }
        segments[segments.length - 1].ranges[topic] = [i, i + 1];
        s.first = s.last = null;
        ahead.add(topic);
      }
      if (s.first === null) {
        s.first = s.last = t;
        if (s.before === null || t < s.before - RESTART_NS) ahead.add(topic);
      }
      s.first = min(s.first, t); s.last = max(s.last, t);
      if (ahead.has(topic)) clock = max(clock, t);
    });
    for (const s of seen.values()) saw(segments[segments.length - 1], s);
    return segments;
  }

  return { Buffer, LATEST, FrameResult, FrameError, BadSample, BadTree, Tree, Owner, Waiting, checked_tree, waits, split_restarts, similar, seconds,
           NO_TREE, UNKNOWN_FRAME, NO_PATH, NO_DATA, OTHER_CLOCK, TOO_OLD, NOT_YET, QUEUE_FULL,
           OUT_OF_ORDER, BAD_SAMPLE, WRONG_TYPE, OTHER_SOURCE, TOO_MANY, HISTORY_NS, SOURCE_GONE_NS, MAX_SAMPLES,
           MAX_BYTES, LIST_MAX, TF_TOPIC, TF_SAMPLES };
});
