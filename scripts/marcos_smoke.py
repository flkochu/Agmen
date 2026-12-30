"""Prueba de /frames y de `agmen frame` (RFC 0013 §3.7), de punta a punta y con procesos de verdad.

Un robot de dos ruedas como el de §3.11 (odom → base_link → imu, camara → camara_optical), con su perfil `sim`:

  a) agmen run publica /frames; lo reciben un nodo con el núcleo de C++ y uno en Python puro, y quien llega tarde lo
     tiene en menos de 1 s; `agmen frame list` y `agmen frame echo` lo muestran; un segundo publicador no arranca.
  b) --sim en pausa: /frames sigue llegando, y se graba.
  c) --play de esa grabación: manda el /frames grabado; con otros marcos en robot.toml, avisa qué cambió; con otro
     orden de articulaciones no arranca (§5.2), aunque solo lo diga su /frames, y el comando que sugiere sí funciona.
  d) agmen frame publish, sin agmen run.
  e) un robot.toml sin marcos: ni un topic, ni una línea de más.

Todo se cierra con Ctrl+C, sin traceback. Funciona en Windows y Linux. No necesita compilar nada (con agmen._core
compilado prueba además el núcleo de C++).

    python scripts/marcos_smoke.py
"""

import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

# En Windows, la salida a un archivo/CI usa cp1252 y truena con acentos o "→".
for _stream in (sys.stdout, sys.stderr):
    _stream.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
from puertos_prueba import puerto_libre  # noqa: E402

WORK = ROOT / "build" / "marcos_smoke"         # build/ no se sube al repositorio
HUB = f"127.0.0.1:{puerto_libre()}"            # no choca con otro agmen, ni consigo mismo
ENV = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8", "NO_COLOR": "1",
       "AGMEN_HUB": HUB}
for _clave in ("AGMEN_CLOCK", "AGMEN_CLOCK_SOURCE", "AGMEN_NODE", "AGMEN_BACKEND"):
    ENV.pop(_clave, None)
results = []

SIN_MARCOS = '''\
[robot]
name = "ruedas"

[[node]]
name = "odometria"
cmd = "python odometria.py"

[web]
enabled = false

[profile.sim.clock]
mode = "sim"
paused = true
'''

MARCOS = '''
[[topic]]
name = "/imu"
type = "Imu"
frame = "imu"

[[joints]]
name = "ruedas"
state = "/ruedas/estado"
names = ["izquierda", "derecha"]

[[frame]]
name = "odom"

[[frame]]
name = "base_link"
parent = "odom"
topic = "/odom"

[[frame]]
name = "imu"
parent = "base_link"
xyz = [0.0, 0.0, 0.05]

[[frame]]
name = "camara"
parent = "base_link"
xyz = [0.10, 0.0, 0.08]

[[frame]]
name = "camara_optical"
parent = "camara"
optical = true
'''

ODOMETRIA = '''\
"""Dice siempre que el robot está en (1, 2, 0), mirando a la izquierda, y (salvo con sin_ruedas) que no giran."""
import sys
import time

import agmen
from agmen import msgs

pub = agmen.Publisher(msgs.Odometry, "/odom")
ruedas = None
if "sin_ruedas" not in sys.argv:
    ruedas = agmen.Publisher(msgs.JointState[2], "/ruedas/estado", names=["izquierda", "derecha"])
o = msgs.Odometry()
o.pose.position = msgs.Vector3(1.0, 2.0, 0.0)
o.pose.orientation = msgs.Quaternion(0.0, 0.0, 0.5 ** 0.5, 0.5 ** 0.5)
try:
    while True:
        pub.publish(o)
        if ruedas:
            ruedas.publish(msgs.JointState[2]())
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
'''

RECIBE = '''\
"""Recibe un /frames y dice cuánto tardó, con qué núcleo y qué trae."""
import time

import agmen
from agmen import _backend, frames_tree, msgs, wire

t0 = time.monotonic()
s = agmen.Subscriber(msgs.FrameTree, "/frames").receive(5.0)
if s is None:
    print("NADA")
else:
    t = s.message
    print(f"{time.monotonic() - t0:.3f} {'cpp' if _backend.NATIVE else 'pure'} {wire.CLOCKS[s.envelope.clock]} {t.robot} "
          f"{t.profile} {t.version} {t.version == frames_tree.tree_version(t)} "
          + ",".join(f"{f.parent}>{f.name}" for f in t.frames))
'''
ARBOL = ">odom,odom>base_link,base_link>imu,base_link>camara,camara>camara_optical"


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"{'OK  ' if ok else 'FALLA'} {name}" + (f" — {detail}" if detail and not ok else ""), flush=True)


def esperar(que, segundos=20.0):
    end = time.monotonic() + segundos
    while time.monotonic() < end:
        if que():
            return True
        time.sleep(0.1)
    return False


def publicadores(topic: str = "/frames") -> list[str]:
    """Los nodos que publican ese topic, según el hub."""
    from agmen import hub

    try:
        return [f["node"] for op, f in hub.query(HUB, timeout=0.5, say=None)
                if op == "ep" and f.get("kind") == "pub" and f.get("topic") == topic]
    except (ConnectionError, OSError):
        return []


def hub_libre():
    from agmen.hub import ping

    return esperar(lambda: ping(HUB) is None)


def start(*args):
    """agmen … en segundo plano; su salida, a un archivo."""
    hub_libre()
    kwargs = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
    log = open(WORK / "salida.txt", "w+", encoding="utf-8", errors="replace")
    p = subprocess.Popen([sys.executable, "-m", "agmen", *map(str, args)], cwd=WORK, env=ENV, stdout=log,
                         stderr=subprocess.STDOUT, **kwargs)
    p.log = log
    return p


def stop(p, name) -> str:
    """Ctrl+C, y que termine bien. Devuelve lo que dijo."""
    if p.poll() is None:
        p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
    try:
        p.wait(timeout=40)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()
    p.log.close()
    out = (WORK / "salida.txt").read_text(encoding="utf-8", errors="replace")
    check(f"{name} Ctrl+C cierra todo, sin traceback", p.returncode == 0 and "Traceback" not in out,
          f"código {p.returncode}: {out[-1500:]}")
    return out


def correr(*args, env=None):
    r = subprocess.run([sys.executable, *map(str, args)], cwd=WORK, env={**ENV, **(env or {})}, capture_output=True,
                       text=True, encoding="utf-8", errors="replace", timeout=60)
    return r.returncode, r.stdout, r.stderr


def recibe(backend="pure") -> list[str]:
    code, out, err = correr("recibe.py", env={"AGMEN_BACKEND": backend} if backend else None)
    if code or not out.strip():
        print(err, file=sys.stderr)
    return out.split() or ["NADA"]


def main():
    from agmen import _backend

    shutil.rmtree(WORK, ignore_errors=True)
    WORK.mkdir(parents=True)
    for nombre, texto in (("robot.toml", SIN_MARCOS + MARCOS), ("sin.toml", SIN_MARCOS),
                          ("otro.toml", (SIN_MARCOS + MARCOS).replace("0.08", "0.09")),
                          ("orden.toml", (SIN_MARCOS + MARCOS).replace('["izquierda", "derecha"]',
                                                                       '["derecha", "izquierda"]')),
                          ("sin_ruedas.toml", (SIN_MARCOS + MARCOS).replace("odometria.py", "odometria.py sin_ruedas")),
                          ("odometria.py", ODOMETRIA), ("recibe.py", RECIBE)):
        (WORK / nombre).write_text(texto, encoding="utf-8")

    print("\n== a) agmen run ==", flush=True)
    code, lista, _ = correr("-m", "agmen", "frame", "list", "robot.toml")
    version = lista.split("versión ")[1].split()[0] if code == 0 else "?"
    p = start("run", "robot.toml")
    try:
        check("a) agmen run publica /frames", esperar(lambda: publicadores() == ["agmen run"]), str(publicadores()))
        for backend, nucleo in (("", "cpp" if _backend.NATIVE else "pure"), ("pure", "pure")):
            r = recibe(backend)
            check(f"a) lo recibe un nodo con el núcleo {nucleo}, y es el de robot.toml",
                  r[1:] == [nucleo, "real", "ruedas", "real", version, "True", ARBOL], str(r))
            check("a) quien llega tarde lo tiene en menos de 1 s", r[0] != "NADA" and float(r[0]) < 1.0, r[0])
        code, out, err = correr("-m", "agmen", "frame", "list")
        check("a) agmen frame list lo dibuja", code == 0 and "└─ camara_optical" in out and version in out
              and "/frames de 'agmen run'" in out, out + err)
        code, out, err = correr("-m", "agmen", "frame", "echo", "camara", "odom", "--count", "2")
        check("a) agmen frame echo camara odom", code == 0 and len(out.splitlines()) == 2
              and "xyz (   1.0000,    2.1000,    0.0800) m · giro (   0.00,    0.00,   90.00)°" in out, out + err)
        code, _, err = correr("-m", "agmen", "frame", "publish", "robot.toml")
        check("a) agmen frame publish no se encima", code == 1 and "ya publica /frames" in err, err)
    finally:
        out = stop(p, "a)")
    check("a) sin avisos", "⚠" not in out, out)

    print("\n== b) --sim en pausa, grabando ==", flush=True)
    p = start("run", "robot.toml", "--sim", "--record")
    try:
        check("b) agmen run publica /frames", esperar(lambda: publicadores() == ["agmen run"]))
        r = recibe()
        check("b) llega con la simulación en pausa, y con su reloj", r[2:5] == ["simulación", "ruedas", "sim"], str(r))
        time.sleep(2.0)
    finally:
        stop(p, "b)")
    mcap = next(iter(sorted(WORK.rglob("*.mcap"))), None)
    check("b) quedó la grabación", mcap is not None)
    if mcap is None:
        return finish()
    _, out, _ = correr("-m", "agmen", "info", mcap)
    check("b) y trae /frames", "/frames" in out, out)

    print("\n== c) --play ==", flush=True)
    for toml, texto in (("robot.toml", "marcos: manda el /frames de la grabación, igual al de robot.toml"),
                        ("otro.toml", "⚠ manda el /frames de la grabación, y es distinto del robot.toml de hoy: en el "
                                      "marco 'camara' cambia dónde está")):
        p = start("run", toml, "--play", mcap)
        try:
            check(f"c) {toml}: /frames lo publica la reproducción", esperar(lambda: len(publicadores()) == 1))
            time.sleep(1.5)
            check(f"c) {toml}: y nadie más", len(publicadores()) == 1, str(publicadores()))
        finally:
            out = stop(p, f"c) {toml}:")
        check(f"c) {toml}: dice quién manda y qué cambió", texto in out, out)
    hub_libre()
    code, out, err = correr("-m", "agmen", "run", "orden.toml", "--play", mcap)
    check("c) orden.toml: con otro orden de articulaciones no arranca, y dice las dos listas", code == 2 and not out
          and "en la grabación: izquierda, derecha\n" in err and "en robot.toml:   derecha, izquierda\n" in err, out + err)
    p = start("run", "orden.toml", "--play", mcap, "--play-topic", "/odom", "--skip", "odometria")   # (declara el otro orden)
    try:
        check("c) orden.toml: reproduciendo solo lo demás (como sugiere), sí arranca", "--play-topic /odom" in err
              and "--play-topic /frames" not in err and esperar(lambda: publicadores() == ["agmen run"]), err)
    finally:
        stop(p, "c) orden.toml:")

    # Lo mismo con una grabación que trae /odom y /frames, y ningún topic de las ruedas.
    p = start("run", "sin_ruedas.toml", "--sim", "--record")
    try:
        check("c) sin_ruedas.toml: graba", esperar(lambda: publicadores() == ["agmen run"]))
        time.sleep(2.5)
    finally:
        stop(p, "c) sin_ruedas.toml:")
    sin_ruedas = next(iter(x for x in WORK.rglob("*.mcap") if x != mcap), "no_hay.mcap")
    code, out, err = correr("-m", "agmen", "run", "orden.toml", "--play", sin_ruedas, "--skip", "odometria")
    check("c) la grabación solo trae el otro orden en su /frames: tampoco arranca, y dice las dos listas", code == 2
          and not out and "'/ruedas/estado': el /frames de la grabación trae otra lista" in err
          and "en la grabación: izquierda, derecha\n" in err and "en robot.toml:   derecha, izquierda\n" in err, out + err)
    sugerido = shlex.split(err.split("con los marcos de robot.toml: ")[-1].splitlines()[0],
                           posix=os.name != "nt") if code == 2 else []
    p = start(*(sugerido[1:] or ["version"]))          # tal cual salió: con el --skip que se escribió
    try:
        check("c) el comando que sugiere arranca, y /frames lo publica agmen run", sugerido[-2:] == ["--play-topic", "/odom"]
              and esperar(lambda: publicadores() == ["agmen run"]), str(sugerido))
        time.sleep(1.5)
        check("c) y /odom lo publica solo la reproducción: conserva el --skip odometria", "--skip" in sugerido
              and publicadores("/odom") == ["agmen run"], str(publicadores("/odom")))
        _, out, _ = correr("-m", "agmen", "frame", "list")
        check("c) y el árbol es el de robot.toml, con su orden", "derecha, izquierda" in out, out)
    finally:
        stop(p, "c) lo sugerido:")

    print("\n== d) agmen frame publish ==", flush=True)
    p = start("frame", "publish", "robot.toml", "--profile", "sim")
    try:
        check("d) publica /frames sin agmen run", esperar(lambda: publicadores() == ["agmen frame publish"]))
        r = recibe()
        check("d) y llega, del perfil pedido", r[4:5] == ["sim"] and r[7:] == [ARBOL], str(r))
    finally:
        stop(p, "d)")

    print("\n== e) sin marcos ==", flush=True)
    p = start("run", "sin.toml")
    try:
        from agmen import hub

        def topics():
            try:
                return {f["name"] for op, f in hub.query(HUB, timeout=0.5, say=None) if op == "topic"}
            except (ConnectionError, OSError):
                return set()
        esperar(lambda: {"/odom", "/ruedas/estado"} <= topics())
        time.sleep(1.5)
        check("e) no hay /frames", topics() == {"/odom", "/ruedas/estado"}, str(topics()))
        check("e) agmen frame list dice qué hacer", "NO_TREE: nadie publica /frames: arranca con agmen run, o corre agmen "
              "frame publish robot.toml" in correr("-m", "agmen", "frame", "list")[2])
    finally:
        out = stop(p, "e)")
    check("e) agmen run no dice nada de marcos", not [x for x in out.splitlines() if "agmen  " in x and "marco" in x], out)
    return finish()


def finish():
    ok = all(results)
    presion = Path("/proc/pressure/memory")         # Linux: si la máquina entera se queda esperando memoria, todo espera
    if not ok and presion.exists():
        print("(la máquina, % del tiempo esperando memoria: " + presion.read_text().splitlines()[-1] + ")", flush=True)
    print(f"\n{'TODO BIEN' if ok else 'HAY FALLAS'}: {sum(results)}/{len(results)}", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
