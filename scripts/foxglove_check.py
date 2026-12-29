"""Compatibilidad con Foxglove, probada con el cliente OFICIAL de Foxglove.

Instala `@foxglove/ws-protocol` (el cliente que usan Foxglove y Lichtblick
para el protocolo foxglove.websocket.v1) en una carpeta temporal y lo conecta a:

  1. `agmen web` con un publisher de C++: ve el canal /imu con su esquema y
     recibe los mensajes en JSON.
  2. `agmen run` con el robot del tutorial y unos [[frame]]: los marcos de /tf
     son los del /frames que publica agmen run (RFC 0013 §3.10).

    python scripts/foxglove_check.py              # se salta si no hay Node/npm
    python scripts/foxglove_check.py --required   # en el CI: si no se puede, falla

Requiere haber compilado antes (build/bin/publisher y build/bin/tutorial_motor).
"""

import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

for _stream in (sys.stdout, sys.stderr):
    _stream.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parent.parent
EXE = ".exe" if sys.platform == "win32" else ""
BIN = ROOT / "build" / "bin"


def free(kind) -> str:
    """Una dirección libre: no choca con otro agmen."""
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return f"127.0.0.1:{s.getsockname()[1]}"


HTTP, LISTEN = free(socket.SOCK_STREAM), free(socket.SOCK_DGRAM)
ENV = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
       "AGMEN_HUB": free(socket.SOCK_DGRAM)}
failed = False
REQUIRED = "--required" in sys.argv
VERSION = "0.8.0"   # @foxglove/ws-protocol

CLIENT = r"""
const { FoxgloveClient } = require("@foxglove/ws-protocol");
const { WebSocket } = require("ws");
const client = new FoxgloveClient({ ws: new WebSocket(process.argv[2], [FoxgloveClient.SUPPORTED_SUBPROTOCOL]) });
const want = JSON.parse(process.argv[3]);      // topic → cuántos mensajes esperar
const got = {};
const out = { serverInfo: null, channels: [], messages: [], errors: [] };
const subs = new Map(), dec = new TextDecoder();
client.on("serverInfo", (i) => { out.serverInfo = i; });
client.on("advertise", (chs) => {
  for (const ch of chs) {
    out.channels.push({ ...ch, schema: JSON.parse(ch.schema) });
    subs.set(client.subscribe(ch.id), ch.topic);
  }
});
client.on("message", ({ subscriptionId, timestamp, data }) => {
  const topic = subs.get(subscriptionId);
  out.messages.push({ topic, timestamp: timestamp.toString(), data: JSON.parse(dec.decode(data)) });
  got[topic] = (got[topic] || 0) + 1;
  if (Object.entries(want).every(([t, n]) => (got[t] || 0) >= n)) finish();
});
client.on("error", (e) => out.errors.push(String((e && e.message) || e)));
let done = false;
function finish() { if (done) return; done = true; client.close(); process.stdout.write(JSON.stringify(out), () => process.exit(0)); }
setTimeout(finish, 15000);
"""


def skip(why: str) -> None:
    print(f"{'FALLA' if REQUIRED else 'SALTADA'} compatibilidad con Foxglove: {why}")
    sys.exit(1 if REQUIRED else 0)


def check(name: str, ok: bool, detail: str = "") -> None:
    global failed
    failed = failed or not ok
    print(f"{'OK  ' if ok else 'FALLA'} {name}" + (f": {detail}" if detail and not ok else ""), flush=True)


def client(node: str, work: Path, want: dict) -> dict:
    """Conecta el cliente oficial, que pide todos los topics, hasta que lleguen los mensajes de `want`."""
    for _ in range(40):
        try:
            urllib.request.urlopen(f"http://{HTTP}/", timeout=2)
            break
        except OSError:
            time.sleep(0.5)
    r = subprocess.run([node, str(work / "check.js"), f"ws://{HTTP}/ws", json.dumps(want)], cwd=work,
                       capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=40)
    if r.returncode != 0:
        print(f"FALLA el cliente de Foxglove terminó con error:\n{r.stderr[:800]}")
        sys.exit(1)
    return json.loads(r.stdout)


def con_agmen_web(node: str, work: Path) -> None:
    panel = subprocess.Popen([sys.executable, "-m", "agmen", "web", "--no-browser", "--http", HTTP,
                              "--listen", LISTEN], env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    pub = None
    try:
        pub = subprocess.Popen([str(BIN / f"publisher{EXE}"), "--to", "/imu", "--rate", "100", "--count", "2000"],
                               env=ENV, stdout=subprocess.DEVNULL)
        time.sleep(1.5)
        out = client(node, work, {"/imu": 20})
    finally:
        for p in (pub, panel):
            if p and p.poll() is None:
                p.kill()
                p.wait()
    imu = next((c for c in out["channels"] if c["topic"] == "/imu"), None)
    msgs = [m for m in out["messages"] if m["topic"] == "/imu"]
    check(f"el cliente oficial de Foxglove (@foxglove/ws-protocol {VERSION}) ve /imu (ImuSample, JSON Schema) y recibe "
          f"{len(msgs)} mensajes, ej. {msgs[-1]['data'] if msgs else '-'}",
          out["serverInfo"] is not None and imu is not None and imu["encoding"] == "json"
          and imu["schemaEncoding"] == "jsonschema"
          and set(imu["schema"]["properties"]) == {"ax", "ay", "az", "gx", "gy", "gz"}
          and len(msgs) >= 20 and abs(msgs[-1]["data"]["az"] - 9.81) < 1e-3 and not out["errors"],
          json.dumps(out)[:1200])


# Lo que se le agrega al robot.toml del tutorial: un nodo con la odometría, que el tutorial no tiene, y los marcos.
MARCOS = """
[[node]]
name = "odometria"
cmd = "python odometria.py"

[[topic]]
name = "/odom"
type = "Odometry"

[[frame]]
name = "odom"

[[frame]]
name = "base_link"
parent = "odom"
topic = "/odom"

[[frame]]
name = "imu"
parent = "base_link"
xyz = [0.05, 0.0, 0.03]

[[frame]]
name = "camara"
parent = "base_link"
xyz = [0.08, 0.0, 0.06]

[[frame]]
name = "camara_optical"
parent = "camara"
optical = true
"""

ODOMETRIA = """
import time
import agmen
from agmen import msgs
pub = agmen.Publisher(msgs.Odometry, "/odom")
o = msgs.Odometry(pose=msgs.Pose(msgs.Vector3(1.0, 2.0, 0.0), msgs.Quaternion(0.0, 0.0, 0.6, 0.8)))
try:
    while True:
        pub.publish(o)
        time.sleep(0.05)
except KeyboardInterrupt:
    pass
"""


def con_agmen_run(node: str, work: Path) -> None:
    """Nadie arma aquí un FrameTree: el único que publica /frames es agmen run, con lo que dice robot.toml."""
    sys.path.insert(0, str(ROOT / "python"))
    from agmen.frames_tree import frame_tree
    from agmen.run import load_config

    robot = work / "tutorial"
    shutil.copytree(ROOT / "examples" / "tutorial", robot)
    text = (robot / "robot.toml").read_text(encoding="utf-8")
    for old, new in (('before = ["cmake --build ../../build --config Release"]\n', ""),       # ya está compilado
                     ("../../build", (ROOT / "build").as_posix()), ("127.0.0.1:8080", HTTP), ("127.0.0.1:7400", LISTEN)):
        if old not in text:
            check(f"el robot.toml del tutorial trae {old!r}", False, "cambió: ajusta scripts/foxglove_check.py")
            return
        text = text.replace(old, new)
    (robot / "robot.toml").write_text(text + MARCOS, encoding="utf-8")
    (robot / "odometria.py").write_text(ODOMETRIA, encoding="utf-8")
    tree = frame_tree(load_config(robot / "robot.toml"))

    kwargs = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
    log = work / "run.txt"
    with open(log, "w", encoding="utf-8") as f:
        run = subprocess.Popen([sys.executable, "-m", "agmen", "run", str(robot / "robot.toml"), "--no-browser"],
                               env=ENV, stdout=f, stderr=subprocess.STDOUT, **kwargs)
        try:
            out = client(node, work, {"/frames": 2, "/odom": 5, "/tf": 10, "/imu": 5})
        finally:
            if run.poll() is None:
                run.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
            try:
                run.wait(timeout=40)
            except subprocess.TimeoutExpired:
                run.kill()
                run.wait()
    said = log.read_text(encoding="utf-8", errors="replace")

    of = lambda topic: [m["data"] for m in out["messages"] if m["topic"] == topic]       # noqa: E731
    types = {c["topic"]: c["schemaName"] for c in out["channels"]}       # el último: un topic puede cambiar de canal
    versions = {m["version"] for m in of("/frames")}
    check("agmen run: a Foxglove le llega el /frames que publica agmen run, el del robot.toml",
          versions == {tree.version}, f"{versions}, y el de robot.toml es {tree.version}\n{said[-1500:]}")
    check("agmen run: /tf y /odom llegan con los tipos de Foxglove",
          (types.get("/tf"), types.get("/odom")) == ("foxglove.FrameTransforms", "foxglove.Odometry"), str(types))
    got = {}
    for m in of("/tf"):
        for t in m["transforms"]:
            got[t["child_frame_id"]] = (t["parent_frame_id"], [round(v, 6) for v in (*t["translation"].values(),
                                                                                      *t["rotation"].values())])
    want = {"base_link": ("odom", [1, 2, 0, 0, 0, 0.6, 0.8]), "imu": ("base_link", [0.05, 0, 0.03, 0, 0, 0, 1]),
            "camara": ("base_link", [0.08, 0, 0.06, 0, 0, 0, 1]),
            "camara_optical": ("camara", [0, 0, 0, -0.5, 0.5, -0.5, 0.5])}
    check(f"agmen run: los {len(want)} marcos de /tf están donde dice robot.toml", got == want, str(got))
    odom = of("/odom")[-1] if of("/odom") else {}
    check("agmen run: /odom va de odom a base_link",
          (odom.get("frame_id"), odom.get("body_frame_id")) == ("odom", "base_link"), str(odom))
    check("agmen run: sin errores en Foxglove ni avisos de los marcos, y Ctrl+C cierra bien",
          not out["errors"] and "/frames" not in "".join(ln for ln in said.splitlines() if "⚠" in ln)
          and "Traceback" not in said and run.returncode == 0, f"{out['errors']} {run.returncode}\n{said[-1500:]}")


def main() -> None:
    node, npm = shutil.which("node"), shutil.which("npm")
    if not node or not npm:
        skip("no hay Node/npm en esta máquina")
    work = Path(tempfile.mkdtemp(prefix="agmen-foxglove-"))
    try:
        (work / "package.json").write_text('{"name":"agmen-foxglove-check","private":true}', encoding="utf-8")
        r = subprocess.run([npm, "install", "--silent", "--no-audit", "--no-fund", f"@foxglove/ws-protocol@{VERSION}", "ws@8"],
                           cwd=work, capture_output=True, text=True, encoding="utf-8", errors="replace", shell=sys.platform == "win32")
        if r.returncode != 0:
            skip(f"no se pudo instalar @foxglove/ws-protocol (¿sin internet?): {r.stderr.strip()[:300]}")
        (work / "check.js").write_text(CLIENT, encoding="utf-8")
        con_agmen_web(node, work)
        con_agmen_run(node, work)
        sys.exit(1 if failed else 0)
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
