"""¿Agmen trabaja en paralelo o en serie? Esta prueba lo mide.

En un sistema EN SERIE las cosas esperan turno: el tiempo total es la SUMA de
lo que tarda cada parte, y si una parte se atora, se atoran todas. En uno EN
PARALELO las partes avanzan al mismo tiempo: el tiempo total se acerca al de
la parte más lenta, y una parte atorada no detiene a las demás.

Cada prueba compara lo que tardaría en serie contra lo que se mide:

  1. Cálculo: N nodos que usan 100 % de CPU, ¿se reparten los núcleos?
  2. Bloqueo: un nodo atorado (esperando un puerto serial, por ejemplo) y otro
     que usa toda una CPU, ¿frenan a un nodo de control de 50 Hz?
  3. Terminal: un nodo que imprime sin parar en una terminal lenta (como la
     de Windows), ¿frena a los demás?
  4. Apagado: N nodos que tardan 1 s en cerrar, ¿Ctrl+C tarda N s o 1 s?
  5. Panel: varios navegadores conectados a la vez, ¿se turnan o se atienden
     en paralelo?
  6. Dentro de un nodo (agmen::Node, RFC 0006): un control a 1 kHz junto a una
     "IA" que calcula 80 ms. Con la IA en otro grupo (otro hilo), ¿el control
     pierde ciclos? Y la misma IA en el mismo grupo, para ver la diferencia.
  7. Cámara (RFC 0008): una imagen de 640×480 a 30 fps (27 MB/s) por TCP hacia
     el panel y dos navegadores, uno que no lee. ¿El navegador rápido recibe
     ≥ 25 por segundo? ¿El control a 1 kHz de la prueba 6 pierde ciclos por
     la cámara?
  8. Foxglove (RFC 0013, reto 11): el estado de 12 articulaciones a 500 Hz y
     un Foxglove que mira los marcos (/tf). ¿Las cuentas se quedan en 30 por
     segundo? ¿Frenan al nodo o al control a 1 kHz? ¿Cuánta CPU usan?
  9. Nube (RFC 0013 §3.5): 100 000 puntos a 10 Hz (12 MB/s) hacia un Foxglove,
     que la recibe entera en JSON, y el inspector del panel, que recibe un
     resumen. ¿Les llega? ¿Frena al nodo, al control a 1 kHz o al alto de la
     teleoperación, que vigila el mismo proceso?

Funciona en Windows y Linux. Las pruebas 1 a 5 y 7 a 9 no necesitan
compilar nada; la 6 (y el control de la 7 a la 9) usan build/bin/doble_ritmo (si no
está, se salta y lo dice).

    python scripts/paralelo_check.py
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

for _stream in (sys.stdout, sys.stderr):
    _stream.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))

from agmen.panel import Panel, Teleop  # noqa: E402
from agmen.run import Launcher, load_config  # noqa: E402

CORES = os.cpu_count() or 1
TMP = Path(tempfile.mkdtemp(prefix="agmen-paralelo-"))
rows: list[tuple[str, str, str, bool, str]] = []

# --- programas de los nodos de prueba --------------------------------------

NODOS = {
    "calculo.py": """
import sys
n = int(sys.argv[1]); x = 0
for i in range(n):
    x = (x * 31 + i) % 1000003
""",
    # Un nodo de control a 50 Hz: anota cuántos ciclos dio, cuántos llegaron
    # tarde (> 20 ms, un periodo completo) y su peor atraso.
    "latido.py": """
import sys, time
dur, out = float(sys.argv[1]), sys.argv[2]
period = 0.02; t0 = time.perf_counter(); nxt = t0; worst = 0.0; n = 0; late = 0
while time.perf_counter() - t0 < dur:
    nxt += period
    print("latido " + "x" * 1000, flush=True)   # 1 KB por ciclo: llena el pipe rápido
    n += 1
    now = time.perf_counter()
    if now > nxt:
        worst = max(worst, now - nxt)
        if now - nxt > period:
            late += 1
    else:
        time.sleep(nxt - now)
open(out, "w").write(f"{n} {worst} {late}")
""",
    "ruidoso.py": """
line = "ruido " + "y" * 200
while True:
    print(line, flush=True)
""",
    "atorado.py": """
import time
time.sleep(3600)   # como un nodo esperando un puerto serial que no contesta
""",
    "acaparador.py": """
x = 0
while True:
    x += 1
""",
    # Tarda 1 s en cerrar cuando le piden detenerse (guarda datos, frena motores...).
    "lento_al_cerrar.py": """
import signal, sys, time
def cerrar(*_):
    time.sleep(1.0)
    sys.exit(0)
signal.signal(signal.SIGINT, cerrar)
if hasattr(signal, "SIGBREAK"):
    signal.signal(signal.SIGBREAK, cerrar)
print("listo", flush=True)
while True:
    time.sleep(0.05)
""",
    # Una cámara de 640×480 a 30 fps (RFC 0008): cada imagen mide 921 600 bytes.
    "camara.py": """
import sys, time
import numpy as np
import agmen
from agmen.msgs import Imagen
dur = float(sys.argv[1])
node = agmen.Node("camara")
pub = node.publisher(Imagen, "/camara")
frame = np.zeros((480, 640, 3), dtype=np.uint8)
frame[:, :, 2] = 200
n = [0]
@node.every(1 / 30)
def leer():
    n[0] += 1
    frame[0, 0, 0] = n[0] % 256
    pub.publish(Imagen.from_array(frame, frame_id="camara"))
node.spin_for(dur)
print(f"RESULTADO publicadas={n[0]} descartadas={pub.dropped}", flush=True)
""",
    # Los navegadores de la prueba de la cámara, en su propio proceso (como los de
    # verdad): si leyeran en el proceso del panel, competirían con el puente por el GIL.
    "navegadores.py": """
import json, sys, threading
from agmen import ws, wire
from agmen.msgs import Imagen
url, lento = sys.argv[1], sys.argv[2] == "1"
rapido = ws.connect(url, protocols=["agmen.ws.v1"])
conns = [rapido]
if lento:
    conns.append(ws.connect(url, protocols=["agmen.ws.v1"]))   # se suscribe y nunca lee
for c in conns:
    c.send_text(json.dumps({"op": "subscribe", "topic": "/camara", "max_hz": 30}))
n, ok = [0], [True]
def leer():
    while (m := rapido.recv()) is not None:
        if isinstance(m, bytes):
            env, payload = wire.parse(m)
            if env.encoding == wire.ENC_ARROW:
                img = Imagen.decode_payload(payload)
                ok[0] = ok[0] and (img.width, img.height) == (640, 480) and len(img.data) == 921600
                n[0] += 1
threading.Thread(target=leer, daemon=True).start()
print("listo", flush=True)
sys.stdin.readline()          # la prueba avisa cuando la cámara terminó
print(f"RESULTADO rapido={n[0]} ok={int(ok[0])}", flush=True)
for c in conns:
    c.close()
""",
    # Un robot de cuatro patas: el estado de sus 12 articulaciones a 500 Hz, y
    # el árbol de marcos que publicaría agmen run.
    "patas.py": """
import sys
import agmen
from agmen.msgs import Frame, FrameTree, JointGroup, JointState, Vector3
dur = float(sys.argv[1])
names = [f"{pata}_{parte}" for pata in ("FR", "FL", "RR", "RL") for parte in ("cadera", "muslo", "pantorrilla")]
frames = [Frame(name="base_link")]
for i, n in enumerate(names):
    frames.append(Frame(name=n, parent=names[i - 1] if i % 3 else "base_link", kind=2, joint=n,
                        translation=Vector3(0.0, 0.0, -0.2), axis=Vector3(0.0, 1.0, 0.0)))
arbol = FrameTree(robot="patas", version=1, frames=frames,
                  joints=[JointGroup(name="patas", state="/patas/estado", names=names)])
node = agmen.Node("patas")
marcos = node.publisher(FrameTree, "/frames")
estado = node.publisher(JointState[12], "/patas/estado")
n = [0]
node.every(1.0)(lambda: marcos.publish(arbol))
@node.every(1 / 500)
def leer():
    n[0] += 1
    estado.publish(JointState[12](position=[n[0] * 0.001] * 12, velocity=[1.0] * 12))
node.spin_for(dur)
print(f"RESULTADO publicadas={n[0]}", flush=True)
""",
    # Un Foxglove que pide /tf y cuenta los mensajes que traen las 12 articulaciones.
    "foxglove.py": """
import json, sys, threading
from agmen import ws
c = ws.connect(sys.argv[1], protocols=["foxglove.websocket.v1"])
n, ok = [0], [True]
def leer():
    while (m := c.recv()) is not None:
        if isinstance(m, str):
            for ch in json.loads(m).get("channels", []):
                if ch["topic"] == "/tf":
                    c.send_text(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": ch["id"]}]}))
        else:
            n[0] += 1
            ok[0] = ok[0] and len(json.loads(m[13:])["transforms"]) == 12
threading.Thread(target=leer, daemon=True).start()
print("listo", flush=True)
sys.stdin.readline()
print(f"RESULTADO tf={n[0]} ok={int(ok[0])}", flush=True)
c.close()
""",
    # Un lidar: 100 000 puntos (1.2 MB) a 10 Hz.
    "nube.py": """
import sys
import numpy as np
import agmen
from agmen.msgs import PointCloud
dur = float(sys.argv[1])
node = agmen.Node("lidar")
pub = node.publisher(PointCloud, "/nube")
puntos = np.random.default_rng(1).normal(size=(100_000, 3)).astype("f4")
n = [0]
@node.every(1 / 10)
def leer():
    n[0] += 1
    pub.publish(PointCloud.from_array(puntos, frame_id="lidar"))
node.spin_for(dur)
print(f"RESULTADO publicadas={n[0]}", flush=True)
""",
    # Un Foxglove que pide la nube, y un navegador que la mira en el inspector.
    "miran_la_nube.py": """
import json, sys, threading
from agmen import ws
fox = ws.connect(sys.argv[1], protocols=["foxglove.websocket.v1"])
nav = ws.connect(sys.argv[1], protocols=["agmen.ws.v1"])
fox.max_message = 16 << 20
nav.send_text(json.dumps({"op": "subscribe", "topic": "/nube", "max_hz": 30, "summary": True}))
nubes, resumenes, ok = [0], [0], [True]
def lee_fox():
    while (m := fox.recv()) is not None:
        if isinstance(m, str):
            for ch in json.loads(m).get("channels", []):
                if ch["topic"] == "/nube":
                    fox.send_text(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": ch["id"]}]}))
        else:
            nubes[0] += 1
            ok[0] = ok[0] and len(m) > 1_600_000 and m.endswith(b'"}')
def lee_nav():
    while (m := nav.recv()) is not None:
        resumenes[0] += isinstance(m, str) and '"100 000 de 12 bytes"' in m
for f in (lee_fox, lee_nav):
    threading.Thread(target=f, daemon=True).start()
print("listo", flush=True)
sys.stdin.readline()
print(f"RESULTADO nubes={nubes[0]} resumenes={resumenes[0]} ok={int(ok[0])}", flush=True)
fox.close(); nav.close()
""",
}
for name, code in NODOS.items():
    (TMP / name).write_text(code.lstrip(), encoding="utf-8")


class Silencio:
    """Terminal falsa: no ensucia la salida de la prueba."""

    def write(self, text):
        pass

    def flush(self):
        pass


class TerminalLenta(Silencio):
    """Terminal que tarda 30 ms por línea (exagera la consola de Windows)."""

    def __init__(self):
        self.lines = 0

    def write(self, text):
        self.lines += 1
        time.sleep(0.03)


def launcher(nodes: list[tuple[str, list[str]]], stream=None) -> Launcher:
    toml = ['[robot]\nname = "prueba de paralelismo"\n']
    for name, args in nodes:
        toml.append(f'[[node]]\nname = "{name}"\ncmd = {json.dumps(["python", *args])}\n')
    toml.append("[web]\nenabled = false\n")
    path = TMP / f"robot-{time.monotonic_ns()}.toml"
    path.write_text("\n".join(toml), encoding="utf-8")
    return Launcher(load_config(path), stream=stream if stream is not None else Silencio())


def wait_exit(lan: Launcher, timeout: float = 60.0) -> None:
    end = time.monotonic() + timeout
    for node in lan.nodes.values():
        while node.proc is None and time.monotonic() < end:
            time.sleep(0.01)
        if node.proc is not None:
            node.proc.wait(max(0.1, end - time.monotonic()))


def row(name, serial, measured, ok, note=""):
    rows.append((name, serial, measured, ok, note))
    print(f"{'OK   ' if ok else 'FALLA'} {name}: en serie {serial}, medido {measured}" + (f" — {note}" if note else ""),
          flush=True)


def read_latido(path: Path) -> tuple[int, float, int]:
    n, worst, late = path.read_text().split()
    return int(n), float(worst) * 1000, int(late)


BASE: dict[str, tuple[int, float, int]] = {}


def latido_solo() -> tuple[int, float, int]:
    """El mismo nodo de 50 Hz, SOLO, en esta misma máquina: la referencia.

    Muestra cuánto se atrasa la máquina por sí sola (en las máquinas virtuales
    del CI, `sleep(20 ms)` a veces despierta 50 ms después), para no culpar de
    eso a los demás nodos."""
    if "solo" not in BASE:
        out = TMP / "latido-solo.txt"
        lan = launcher([("latido", [str(TMP / "latido.py"), "3", str(out)])])
        lan.start_all()
        lan.nodes["latido"].proc.wait(30)
        lan.stop_all()
        BASE["solo"] = read_latido(out)
    return BASE["solo"]


def juzgar_latido(n: int, expected: int, worst: float, late: int) -> tuple[bool, str, str]:
    """¿El nodo de control trabajó en paralelo con los demás?

    En serie, el nodo ESPERA a otro y el atraso SE ACUMULA: pierde ciclos
    (antes de la corrección de 0.3.0: 132/200 ciclos y 1.5 s de atraso; con un
    nodo atorado, 0 ciclos). Un atraso que se recupera en el siguiente ciclo no
    es eso: es la máquina (las virtuales del CI despiertan tarde de un sleep).
    Por eso pasa si da >= 95 % de sus ciclos y ningún atraso llega a 500 ms.
    """
    ok = n >= 0.95 * expected and worst < 500
    measured = f"{n}/{expected} ciclos, peor atraso {worst:.1f} ms, {late} ciclos tarde (> 20 ms)"
    n0, worst0, late0 = latido_solo()
    note = f"referencia, el mismo nodo solo en esta máquina: peor atraso {worst0:.1f} ms, {late0}/{n0} tarde"
    return ok, measured, note


# --- 1. cálculo ------------------------------------------------------------

def prueba_calculo() -> None:
    # Calibrar el trabajo para que un nodo solo tarde ~0.8 s en esta máquina.
    t0 = time.perf_counter()
    x = 0
    for i in range(300_000):
        x = (x * 31 + i) % 1000003
    per_iter = (time.perf_counter() - t0) / 300_000
    iters = str(int(0.8 / per_iter))

    lan = launcher([("calc0", [str(TMP / "calculo.py"), iters])])
    t0 = time.perf_counter()
    lan.start_all()
    wait_exit(lan)
    t1 = time.perf_counter() - t0

    n = max(2, min(4, CORES))
    lan = launcher([(f"calc{i}", [str(TMP / "calculo.py"), iters]) for i in range(n)])
    t0 = time.perf_counter()
    lan.start_all()
    wait_exit(lan)
    tn = time.perf_counter() - t0

    serial = n * t1
    speedup = serial / tn
    if CORES >= 2:
        ok = tn < 0.75 * serial
        note = f"×{speedup:.1f} más rápido que en serie ({n} nodos, {CORES} núcleos)"
    else:
        ok, note = True, "esta máquina tiene 1 núcleo: no se puede medir"
    row(f"{n} nodos de cálculo al 100 %", f"{serial:.2f} s", f"{tn:.2f} s", ok, note)


# --- 2. un nodo atorado y uno que acapara CPU --------------------------------

def prueba_bloqueo() -> None:
    out = TMP / "latido-bloqueo.txt"
    lan = launcher([
        ("atorado", [str(TMP / "atorado.py")]),
        ("acaparador", [str(TMP / "acaparador.py")]),
        ("latido", [str(TMP / "latido.py"), "3", str(out)]),
    ])
    lan.start_all()
    lan.nodes["latido"].proc.wait(30)
    lan.stop_all()
    n, worst, late = read_latido(out)
    ok, measured, note = juzgar_latido(n, 150, worst, late)
    row("control a 50 Hz junto a un nodo atorado y otro al 100 % de CPU",
        "no avanza (espera al atorado)", measured, ok, note)


# --- 3. terminal lenta ------------------------------------------------------

def prueba_terminal() -> None:
    out = TMP / "latido-terminal.txt"
    term = TerminalLenta()
    lan = launcher([
        ("ruidoso", [str(TMP / "ruidoso.py")]),
        ("latido", [str(TMP / "latido.py"), "4", str(out)]),
    ], stream=term)
    lan.start_all()
    lan.nodes["latido"].proc.wait(60)
    lan.stop_all()
    n, worst, late = read_latido(out)
    ok, measured, note = juzgar_latido(n, 200, worst, late)
    row("control a 50 Hz junto a un nodo que imprime sin parar (terminal lenta)",
        "se atrasa al ritmo de la terminal", measured, ok,
        "; ".join(filter(None, [note, f"la terminal mostró {term.lines} líneas; el panel guardó {lan.logs.next_idx}"])))


# --- 4. apagado -------------------------------------------------------------

def prueba_apagado() -> None:
    n = 4
    lan = launcher([(f"lento{i}", [str(TMP / "lento_al_cerrar.py")]) for i in range(n)])
    lan.start_all()
    end = time.monotonic() + 20
    while time.monotonic() < end:
        lines, _ = lan.logs.since(0)
        if sum(1 for line in lines if line["text"] == "listo") == n:
            break
        time.sleep(0.05)
    t0 = time.perf_counter()
    lan.stop_all()
    t = time.perf_counter() - t0
    row(f"Ctrl+C con {n} nodos que tardan 1 s en cerrar", f"{n:.1f} s", f"{t:.2f} s", t < 2.5)


# --- 5. panel con varios navegadores ---------------------------------------

def prueba_panel() -> None:
    lan = launcher([("atorado", [str(TMP / "atorado.py")])])
    panel = Panel("127.0.0.1:8190", "127.0.0.1:7490", "prueba", lan, None, topics=False)
    panel.start()
    lan.start_all()
    from agmen import ws

    streams = []
    try:
        # 3 "navegadores" con el WebSocket abierto (nunca termina).
        for _ in range(3):
            c = ws.connect("ws://127.0.0.1:8190/ws", protocols=["agmen.ws.v1"])
            c.sock.settimeout(5)
            assert json.loads(c.recv())["op"] == "hello"
            streams.append(c)
        worst = 0.0
        for _ in range(10):
            t0 = time.perf_counter()
            urllib.request.urlopen("http://127.0.0.1:8190/api/state", timeout=5).read()
            worst = max(worst, time.perf_counter() - t0)

        # Y los 3 siguen recibiendo el estado al mismo tiempo (cada 0.5 s).
        def next_state(c):
            return any(isinstance(m, str) and json.loads(m)["op"] == "state" for m in (c.recv() for _ in range(6)))
        alive = all(next_state(c) for c in streams)
    finally:
        for c in streams:
            c.close()
        lan.stop_all()
        panel.shutdown()
    row("panel con 3 navegadores conectados + consultas",
        "las consultas esperan a que cierre un navegador", f"peor respuesta {worst * 1000:.0f} ms",
        worst < 0.5 and alive)


# --- 6. dentro de un nodo: grupos --------------------------------------------

def _doble_ritmo() -> Path | None:
    for rel in ("build/bin/doble_ritmo", "build/bin/Release/doble_ritmo", "build/bin/Debug/doble_ritmo"):
        for ext in ("", ".exe"):
            p = ROOT / (rel + ext)
            if p.exists():
                return p
    return None


def _correr_doble_ritmo(exe: Path, mode: str, seconds: float) -> tuple[int, int, float]:
    """mode: "" (IA en otro grupo), "--mismo-grupo" o "--sin-ia"."""
    import subprocess

    args = [str(exe), str(seconds)] + ([mode] if mode else [])
    out = subprocess.run(args, capture_output=True, text=True, encoding="utf-8", errors="replace",
                         timeout=seconds + 30, check=False).stdout
    line = next((ln for ln in out.splitlines() if ln.startswith("RESULTADO")), None)
    if line is None:
        raise RuntimeError(f"doble_ritmo no dio resultado:\n{out}")
    f = dict(kv.split("=") for kv in line.split()[1:])
    return int(f["ciclos"]), int(f["saltados"]), float(f["peor_ms"])


def _juicio_grupos(ideal: int, solo: int, otro: int, mismo: int) -> tuple[bool, bool]:
    """(pasa, hay CPU de sobra) a partir de los ciclos saltados en cada caso.

    Con CPU de sobra (el control solo sostiene 1 kHz) la IA en otro grupo debe
    costar casi nada: a lo más 10 % de ciclos extra. Sin ella (las virtuales de
    macOS del CI pierden 450-860 de 3000 ciclos estando SOLAS, y varía así de
    una vuelta a otra) solo se puede distinguir lo importante: que en otro
    grupo el control quede más cerca de "solo" que de "mismo grupo" (si los
    grupos no corrieran en paralelo, quedaría pegado a "mismo grupo")."""
    headroom = solo <= 0.10 * ideal
    near_solo = otro <= solo + 0.10 * ideal if headroom else otro <= solo + 0.5 * (mismo - solo)
    return near_solo and mismo >= otro + 0.30 * ideal, headroom


def prueba_grupos() -> None:
    """La pregunta: ¿la IA en otro grupo le quita ciclos al control?

    No todas las máquinas sostienen 1 kHz ni con el control SOLO (las
    virtuales de macOS del CI despiertan 1-2 ms tarde de cada sleep). Por eso
    se compara contra una referencia: el mismo control sin IA, en esta misma
    máquina. "Solo" y "otro grupo" se corren dos veces, alternadas, y cuenta
    la mejor de cada uno (una sola vuelta varía mucho en una máquina virtual).
    El criterio está en _juicio_grupos.
    """
    exe = _doble_ritmo()
    if exe is None:
        print("SALTO dentro de un nodo: no encontré build/bin/doble_ritmo (compila con cmake --build build)")
        return
    seconds = 3.0
    ideal = int(seconds * 1000)
    solos, otros = [], []
    for _ in range(2):
        solos.append(_correr_doble_ritmo(exe, "--sin-ia", seconds))
        otros.append(_correr_doble_ritmo(exe, "", seconds))
    _, sk_s, worst_s = _correr_doble_ritmo(exe, "--mismo-grupo", seconds)
    _, sk_b, worst_b = min(solos, key=lambda r: r[1])
    n_o, sk_o, worst_o = min(otros, key=lambda r: r[1])
    BASE["sin-ia"] = sk_b
    ok, headroom = _juicio_grupos(ideal, sk_b, sk_o, sk_s)
    note = (f"referencia, el control solo (sin IA) en esta máquina: {sk_b} saltados, peor atraso {worst_b:.1f} ms "
            f"(vueltas: solo {', '.join(str(r[1]) for r in solos)}; otro grupo {', '.join(str(r[1]) for r in otros)})")
    if not headroom:
        note += (" — esta máquina no sostiene 1 kHz ni sin la IA: se exige que en otro grupo quede más cerca de "
                 "solo que de mismo grupo")
    row("dentro de un nodo: control 1 kHz + IA de 80 ms en OTRO grupo",
        f"el control pierde ~{int(0.8 * ideal)} de {ideal} ciclos (mismo grupo: medido {sk_s}, peor atraso "
        f"{worst_s:.0f} ms)",
        f"{n_o} ciclos, {sk_o} saltados ({100 * sk_o / ideal:.1f} %), peor atraso {worst_o:.1f} ms", ok, note)


# --- 7. cámara: datos grandes hacia el panel y dos navegadores --------------

def _camara_vuelta(port: int, lento: bool, seconds: float, exe: Path | None) -> dict:
    """Una vuelta: hub + panel + cámara + navegadores (+ el control a 1 kHz)."""
    import subprocess

    from agmen import hub as hubmod

    h = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
    old_hub = os.environ.get("AGMEN_HUB")
    os.environ["AGMEN_HUB"] = f"127.0.0.1:{h.sock.getsockname()[1]}"
    hub_stop = threading.Event()
    threading.Thread(target=h.serve, args=(hub_stop,), daemon=True).start()
    panel = Panel(f"127.0.0.1:{port}", None, "prueba", None, None, topics=True)
    panel.start()
    env = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8"}
    nav = None
    results: dict = {}
    try:
        nav = subprocess.Popen([sys.executable, str(TMP / "navegadores.py"), f"ws://127.0.0.1:{port}/ws",
                                "1" if lento else "0"], env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                               text=True, encoding="utf-8", errors="replace")
        if nav.stdout.readline().strip() != "listo":
            raise RuntimeError("los navegadores de prueba no se conectaron al panel")
        time.sleep(0.3)
        cam = subprocess.Popen([sys.executable, str(TMP / "camara.py"), str(seconds)], env=env,
                               stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace")
        time.sleep(0.5)
        control = None
        if exe is not None:
            control = threading.Thread(target=lambda: results.update(ctrl=_correr_doble_ritmo(exe, "--sin-ia", 3.0)))
            control.start()
        t0 = time.perf_counter()
        out, _ = cam.communicate(timeout=seconds + 30)
        elapsed = time.perf_counter() - t0 + 0.5
        if control is not None:
            control.join(40)
        time.sleep(0.3)
        nav_out, _ = nav.communicate("fin\n", timeout=20)
        dropped = panel.bridge.info()["dropped"]
    finally:
        if nav is not None and nav.poll() is None:
            nav.kill()
        panel.shutdown()
        hub_stop.set()
        if old_hub is None:
            os.environ.pop("AGMEN_HUB", None)
        else:
            os.environ["AGMEN_HUB"] = old_hub

    def fields(text: str, default: str) -> dict:
        line = next((ln for ln in text.splitlines() if ln.startswith("RESULTADO")), default)
        return dict(kv.split("=") for kv in line.split()[1:])

    cam_f = fields(out, "RESULTADO publicadas=0 descartadas=0")
    nav_f = fields(nav_out, "RESULTADO rapido=0 ok=0")
    published, received = int(cam_f["publicadas"]), int(nav_f["rapido"])
    return {"fps": received / elapsed, "share": received / published if published else 0.0,
            "ok": nav_f["ok"] == "1", "published": published, "dropped": dropped, "ctrl": results.get("ctrl")}


def prueba_camara() -> None:
    """Una cámara de 640×480 a 30 fps son 27 MB/s. El publicador manda por TCP
    al panel, y el panel reenvía a cada navegador por su cola acotada: el que
    no lee pierde imágenes, el rápido recibe casi todas (RFC 0008, D6).

    La pregunta es la de la regla 12: ¿el navegador que no lee frena a la
    cámara, al otro navegador o al control a 1 kHz? Si el puente lo esperara,
    el rápido se quedaría casi en cero (comprobado: 2 imágenes/s contra 29).

    No todas las máquinas mueven 27 MB/s por Python a 30 fps: las virtuales
    de macOS del CI (3 núcleos) no llegan ni sin el navegador lento, y ahí lo
    que publica la cámara varía ±30 % de una vuelta a otra. Por eso:
    - se compara contra una referencia en esta misma máquina (la misma cámara
      y el mismo control, con solo el navegador rápido), como en la prueba de
      grupos;
    - para el navegador rápido se mide qué parte de lo publicado le llegó, que
      no depende de cuánto pudo publicar la cámara;
    - cada vuelta se corre dos veces, alternadas, y cuenta la mejor;
    - si la máquina sostiene la cámara (≥ 25 imágenes/s en la referencia) se
      exige 80 % y que el control no pierda más del 10 % de ciclos extra; si
      no hay CPU de sobra, solo se distingue lo que se puede distinguir (que
      nadie se quede en menos de la mitad) y el control se informa."""
    try:
        import numpy  # noqa: F401
    except ImportError:
        print("SALTO cámara: sin NumPy (pip install numpy)")
        return
    seconds = 4.0
    exe = _doble_ritmo()
    refs, runs = [], []
    for i in range(2):
        refs.append(_camara_vuelta(8191 + 2 * i, False, seconds, exe))
        runs.append(_camara_vuelta(8192 + 2 * i, True, seconds, exe))

    def best(vueltas: list[dict]) -> dict:
        ctrls = [v["ctrl"] for v in vueltas if v["ctrl"] is not None]
        return {"fps": max(v["fps"] for v in vueltas), "share": max(v["share"] for v in vueltas),
                "published": max(v["published"] for v in vueltas), "ok": all(v["ok"] for v in vueltas),
                "dropped": min(v["dropped"] for v in vueltas),
                "skipped": min(c[1] for c in ctrls) if ctrls else None,
                "worst": min(c[2] for c in ctrls) if ctrls else None}

    ref, run = best(refs), best(runs)
    headroom = ref["fps"] >= 25
    k = 0.8 if headroom else 0.5
    ok = (ref["ok"] and run["ok"] and ref["published"] > 0 and run["dropped"] > 0
          and run["share"] >= k * ref["share"] and run["published"] >= k * ref["published"])
    note = (f"le llegó el {100 * run['share']:.0f} % de lo publicado (referencia, solo el navegador rápido: "
            f"{100 * ref['share']:.0f} %, {ref['fps']:.0f} imágenes/s); la cámara publicó {run['published']} "
            f"(referencia: {ref['published']}); el navegador que no lee perdió {run['dropped']} imágenes")
    if not headroom:
        note += " — esta máquina no sostiene 30 fps ni sin el navegador que no lee: se exige la mitad"
    if run["skipped"] is not None and ref["skipped"] is not None:
        sk_b = BASE.get("sin-ia")
        extra = run["skipped"] - ref["skipped"]
        if headroom:
            ok = ok and extra <= 0.10 * 3000
        note += (f"; control a 1 kHz: {run['skipped']} ciclos saltados (con la cámara y solo el navegador rápido: "
                 f"{ref['skipped']}" + (f"; sin cámara: {sk_b}" if sk_b is not None else "")
                 + f"), peor atraso {run['worst']:.1f} ms" + ("" if headroom else " (sin CPU de sobra: solo se informa)"))
    else:
        note += "; sin build/bin/doble_ritmo: no se midió el control a 1 kHz"
    row("cámara 640×480 a 30 fps (27 MB/s) al panel y 2 navegadores, uno que no lee",
        "el navegador que no lee frena a la cámara y al otro",
        f"el navegador rápido recibió {run['fps']:.0f} imágenes/s", ok, note)


def _medir_altos(port: int, motor, seconds: float, out: list) -> None:
    """Maneja desde un "navegador" y se calla, una y otra vez: cuántos ms tarda el alto en llegar al motor."""
    from agmen import wire, ws

    nav = ws.connect(f"ws://127.0.0.1:{port}/ws", protocols=["agmen.ws.v1"])
    threading.Thread(target=lambda: [0 for _ in iter(nav.recv, None)], daemon=True).start()
    motor.settimeout(5)

    def hasta(quieto: bool) -> None:
        while True:
            env, payload = wire.parse(motor.recv(2048))
            if env.encoding == wire.ENC_COMPACT and (not any(payload)) == quieto:
                return

    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        nav.send_text('{"op": "teleop", "left": 0.5, "right": 0.5}')
        hasta(False)
        t0 = time.perf_counter()
        hasta(True)
        out.append(1000 * (time.perf_counter() - t0))
        time.sleep(0.03 + 0.017 * (len(out) % 6))      # el panel manda 60 por segundo como mucho; y así cambia la fase
    nav.close()


def _foxglove_vuelta(foxglove: bool, seconds: float, exe: Path | None, robot_py: str = "patas.py",
                     cliente_py: str = "foxglove.py", altos: bool = False) -> dict:
    """Una vuelta: hub + panel + un robot, 12 articulaciones a 500 Hz (+ un Foxglove con /tf, + el control a 1 kHz,
    + los altos de la teleoperación)."""
    import socket
    import subprocess

    from agmen import hub as hubmod

    h = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
    old_hub = os.environ.get("AGMEN_HUB")
    os.environ["AGMEN_HUB"] = f"127.0.0.1:{h.sock.getsockname()[1]}"
    hub_stop = threading.Event()
    threading.Thread(target=h.serve, args=(hub_stop,), daemon=True).start()
    motor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    motor.bind(("127.0.0.1", 0))
    teleop = Teleop("127.0.0.1:%d" % motor.getsockname()[1], 0.8) if altos else None
    panel = Panel("127.0.0.1:0", None, "prueba", None, teleop, topics=True)
    panel.start()
    env = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8"}
    ms: list[float] = []
    pipes = {"env": env, "stdout": subprocess.PIPE, "text": True, "encoding": "utf-8", "errors": "replace"}
    procs = []
    results: dict = {}

    def fields(text: str) -> dict:
        line = next((ln for ln in text.splitlines() if ln.startswith("RESULTADO")), None)
        if line is None:
            raise RuntimeError(f"un programa de prueba no dio resultado:\n{text}")
        return dict(kv.split("=") for kv in line.split()[1:])

    try:
        if foxglove:
            fox = subprocess.Popen([sys.executable, str(TMP / cliente_py),
                                    f"ws://127.0.0.1:{panel.port}/ws"], stdin=subprocess.PIPE, **pipes)
            procs.append(fox)
            if fox.stdout.readline().strip() != "listo":
                raise RuntimeError("el Foxglove de prueba no se conectó al panel")
        robot = subprocess.Popen([sys.executable, str(TMP / robot_py), str(seconds)], **pipes)
        procs.append(robot)
        control = None
        if exe is not None:
            control = threading.Thread(target=lambda: results.update(ctrl=_correr_doble_ritmo(exe, "--sin-ia", 3.0)))
            control.start()
        cpu, t0 = time.process_time(), time.perf_counter()
        if altos:
            _medir_altos(panel.port, motor, seconds - 0.5, ms)
        out, _ = robot.communicate(timeout=seconds + 30)
        cpu, elapsed = time.process_time() - cpu, time.perf_counter() - t0
        if control is not None:
            control.join(40)
        got = fields(fox.communicate("fin\n", timeout=20)[0]) if foxglove else {"ok": "1"}
    finally:
        for p in procs:
            if p.poll() is None:
                p.kill()
        panel.shutdown()
        if teleop:
            teleop.pub.close()
        motor.close()
        hub_stop.set()
        if old_hub is None:
            os.environ.pop("AGMEN_HUB", None)
        else:
            os.environ["AGMEN_HUB"] = old_hub
    return {**{k: int(v) for k, v in got.items()}, "published": int(fields(out)["publicadas"]), "ok": got["ok"] == "1",
            "cpu": 100 * cpu / elapsed, "ctrl": results.get("ctrl"), "altos": ms}


def _control_1khz(ok: bool, refs: list[dict], runs: list[dict], ref_name: str) -> tuple[bool, str]:
    """Lo que perdió el control a 1 kHz, la mejor de cada una. Se exige solo si en la referencia casi no perdió ciclos."""
    if any(v["ctrl"] is None for v in refs + runs):
        return ok, "; sin build/bin/doble_ritmo: no se midió el control a 1 kHz"
    skipped, skipped_ref = (min(v["ctrl"][1] for v in vs) for vs in (runs, refs))
    headroom = skipped_ref <= 0.02 * 3000
    if headroom:
        ok = ok and skipped - skipped_ref <= 0.10 * 3000
    return ok, (f"; control a 1 kHz: {skipped} ciclos saltados ({ref_name}: {skipped_ref})"
                + ("" if headroom else " (sin CPU de sobra: solo se informa)"))


def prueba_foxglove() -> None:
    """Foxglove no sabe calcular dónde está una articulación: lo hace el
    puente, en el proceso de `agmen run` (RFC 0013, §3.10 y reto 11). El
    estado llega a 500 Hz y las cuentas se hacen 30 veces por segundo como
    mucho, en un hilo aparte.

    El límite que no depende de la máquina es ese: 30 mensajes de /tf por
    segundo. Lo demás se compara contra la misma vuelta sin Foxglove, y cuenta
    la mejor de dos: el nodo publica lo mismo (≥ 80 %) y el panel no usa más
    de 25 puntos de CPU extra (medido: de 2 a 4; el margen es para las
    máquinas virtuales del CI). El control a 1 kHz se exige solo si en la
    vuelta sin Foxglove casi no perdió ciclos; si no, se informa."""
    seconds = 4.0
    exe = _doble_ritmo()
    refs, runs = [], []
    for _ in range(2):
        refs.append(_foxglove_vuelta(False, seconds, exe))
        runs.append(_foxglove_vuelta(True, seconds, exe))
    published, published_ref = (max(v["published"] for v in vs) for vs in (runs, refs))
    cpu, cpu_ref = (min(v["cpu"] for v in vs) for vs in (runs, refs))
    most = max(v["tf"] for v in runs)
    ok = (all(v["ok"] for v in runs) and published >= 0.8 * published_ref > 0 and cpu - cpu_ref <= 25
          and 5 * seconds <= most <= 30 * seconds + 5)       # (5: los que caen en los bordes)
    note = (f"cada mensaje, con los 12 marcos; el nodo publicó {published} estados (sin Foxglove: {published_ref}); el "
            f"panel usó {cpu:.1f} % de un núcleo (sin Foxglove: {cpu_ref:.1f} %)")
    ok, control = _control_1khz(ok, refs, runs, "sin Foxglove")
    note += control
    row("12 articulaciones a 500 Hz y un Foxglove que mira sus marcos", "500 cuentas por segundo",
        f"{most / seconds:.0f} por segundo", ok, note)


def prueba_nube() -> None:
    """La nube entera pasa a JSON en el proceso del panel, el mismo que da el
    alto si el navegador que maneja se calla (a los 300 ms, revisado cada 100).

    Se compara contra la misma vuelta sin nadie mirando la nube, y cuenta la
    mejor de dos, con los límites de las otras pruebas: el nodo publica lo
    mismo (≥ 80 %), a Foxglove le llega ≥ 80 % de lo publicado, el panel no
    usa más de 25 puntos de CPU extra (medido: 3 a 4) y el control a 1 kHz no
    pierde más del 10 % de ciclos extra. El alto no tarda 100 ms más, que es
    cada cuánto revisa el vigilante (medido tres veces, con la máquina
    cargada: 385 ms; sin nadie mirando, de 386 a 392)."""
    try:
        import numpy  # noqa: F401
    except ImportError:
        print("SALTO nube: sin NumPy (pip install numpy)")
        return
    seconds = 4.0
    exe = _doble_ritmo()
    refs, runs = [], []
    for _ in range(2):
        refs.append(_foxglove_vuelta(False, seconds, exe, "nube.py", "miran_la_nube.py", altos=True))
        runs.append(_foxglove_vuelta(True, seconds, exe, "nube.py", "miran_la_nube.py", altos=True))
    published, published_ref = (max(v["published"] for v in vs) for vs in (runs, refs))
    cpu, cpu_ref = (min(v["cpu"] for v in vs) for vs in (runs, refs))
    stop, stop_ref = (min(max(v["altos"]) for v in vs) for vs in (runs, refs))
    share = max(v["nubes"] / max(1, v["published"]) for v in runs)
    summaries = max(v["resumenes"] for v in runs) / seconds
    ok = (all(v["ok"] for v in runs) and published >= 0.8 * published_ref > 0 and share >= 0.8 and 2 <= summaries <= 6
          and cpu - cpu_ref <= 25 and stop - stop_ref <= 100)
    note = (f"a Foxglove le llegó el {100 * share:.0f} % de lo publicado, y al inspector {summaries:.0f} resúmenes por "
            f"segundo; el nodo publicó {published} (sin nadie mirando: {published_ref}); el alto de la teleoperación "
            f"tardó {stop:.0f} ms, el peor (sin nadie mirando: {stop_ref:.0f}); el panel usó {cpu:.1f} % de un núcleo "
            f"(sin nadie mirando: {cpu_ref:.1f} %)")
    ok, control = _control_1khz(ok, refs, runs, "sin nadie mirando")
    row("nube de 100 000 puntos a 10 Hz (12 MB/s), un Foxglove y el inspector", "el alto espera a cada conversión",
        f"alto a los {stop:.0f} ms", ok, note + control)


def main() -> int:
    print(f"Agmen · prueba de paralelismo · {CORES} núcleos · Python {sys.version.split()[0]} · {sys.platform}\n")
    for prueba in (prueba_calculo, prueba_bloqueo, prueba_terminal, prueba_apagado, prueba_panel, prueba_grupos,
                   prueba_camara, prueba_foxglove, prueba_nube):
        try:
            prueba()
        except Exception as e:  # noqa: BLE001 — que una prueba rota no esconda las demás
            row(prueba.__name__, "-", "-", False, f"{type(e).__name__}: {e}")

    print("\nResumen")
    print("-------")
    for name, serial, measured, ok, _ in rows:
        print(f"  {'✔' if ok else '✖'} {name}\n      en serie: {serial}\n      medido:   {measured}")
    failed = sum(1 for r in rows if not r[3])
    print("\n" + (f"Agmen trabaja en paralelo en las {len(rows)} pruebas." if not failed
                  else f"{failed} prueba(s) fallaron."))
    print("Nota: dentro de un nodo, lo de un mismo grupo corre en orden; cada node.group(...) es otro hilo.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
