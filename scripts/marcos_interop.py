"""Python y C++ consultan los mismos marcos en vivo y contestan lo mismo (RFC 0013 §3.8).

Un robot de mentira publica /frames, /odom, /loc (lento, con hold_ms) y un brazo de 12 articulaciones. Este script
(agmen.frames) y tests/marcos_peer.cpp (agmen::Frames) escuchan a la vez y contestan cientos de consultas: de muchos
instantes, con LATEST, de dos instantes, y las que no se pueden contestar. Se comparan el motivo, la transformación y el
texto; y lo que entregó frames.on. Al final, paquetes mal hechos: los dos los cuentan, dicen lo mismo y siguen.

Requiere haber compilado antes:

    python scripts/marcos_interop.py            # usa build/bin
    python scripts/marcos_interop.py otro/bin
"""

import math
import os
import random
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

for _stream in (sys.stdout, sys.stderr):
    _stream.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
for _clave in ("AGMEN_CLOCK", "AGMEN_CLOCK_SOURCE", "AGMEN_NODE"):
    os.environ.pop(_clave, None)

import agmen  # noqa: E402
from agmen import clock, hub, msgs, wire  # noqa: E402
from agmen.frames import LATEST, Frames  # noqa: E402

PEER = (Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "build" / "bin") / ("marcos_peer" + ".exe" * (sys.platform == "win32"))
MS = 1_000_000
N = 12
NOMBRES = [f"j{i}" for i in range(1, N + 1)]
Brazo = msgs.JointState[N]


def marco(name, parent="", x=0.0, **mas):
    return msgs.Frame(name=name, parent=parent, translation=msgs.Vector3(x, 0.0, 0.1 if x else 0.0), rotation=msgs.Quaternion(w=1.0), **mas)


def arbol() -> msgs.FrameTree:
    fijo, topic, joint = msgs.FrameKind.FIXED, msgs.FrameKind.TOPIC, msgs.FrameKind.JOINT
    marcos = [marco("map", kind=fijo), marco("odom", "map", kind=topic, topic="/loc", hold_ms=300),
              marco("base", "odom", kind=topic, topic="/odom"), marco("laser", "base", 0.4, kind=fijo), marco("mesa", kind=fijo),
              marco("nadie", "base", kind=topic, topic="/nadie"), marco("roto", "base", kind=topic, topic="/roto")]
    for i, n in enumerate(NOMBRES):
        marcos.append(marco(n, NOMBRES[i - 1] if i else "base", 0.1, kind=joint, joint=n, axis=msgs.Vector3(0.0, 0.0, 1.0)))
    return msgs.FrameTree(robot="interop", version=1, frames=marcos,
                          joints=[msgs.JointGroup(name="brazo", state="/brazo", names=NOMBRES)],
                          topics=[msgs.TopicFrame(topic="/laser", frame="laser")])


def pose(x: float, giro: float) -> tuple:
    return msgs.Vector3(x, -x / 2, 0.0), msgs.Quaternion(0.0, 0.0, math.sin(giro / 2), math.cos(giro / 2))


def esperar(que: str, cond, seg: float = 20.0) -> None:
    fin = time.monotonic() + seg
    while not cond():
        if time.monotonic() > fin:
            raise SystemExit(f"FALLA: pasaron {seg:g} s y no: {que}")
        time.sleep(0.02)


def main() -> int:
    if not PEER.exists():
        print(f"FALLA: no existe {PEER}: compila antes (cmake --build build)")
        return 1
    parar = threading.Event()
    h = hub.Hub("127.0.0.1:0", log=lambda t: None)
    threading.Thread(target=h.serve, args=(parar,), daemon=True).start()
    os.environ["AGMEN_HUB"] = f"127.0.0.1:{h.sock.getsockname()[1]}"
    cpp = subprocess.Popen([str(PEER)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8", bufsize=1)

    def pregunta(linea: str) -> str:
        cpp.stdin.write(linea + "\n")
        cpp.stdin.flush()
        return cpp.stdout.readline().rstrip("\n")

    node = agmen.Node("marcos_py")
    frames = Frames(node)
    entregados = {}
    frames.on(msgs.Pose, "/laser", lambda s, r: entregados.__setitem__(s.envelope.t_data, r.apply_pose(s.message).position.x),
              target="odom", max_wait=20.0, queue=1000)
    girando = threading.Thread(target=node.spin, daemon=True)
    try:
        assert cpp.stdout.readline().strip() == "listo", "marcos_peer no arrancó"
        girando.start()
        pubs = {t: agmen.Publisher(tipo, t) for tipo, t in ((msgs.FrameTree, "/frames"), (msgs.Odometry, "/odom"), (msgs.Pose, "/loc"),
                                                            (Brazo, "/brazo"), (msgs.Pose, "/laser"))}
        calentar = [("j12", "map"), ("nadie", "base")]

        def listos() -> bool:
            pubs["/frames"].publish(arbol())
            for s, t in calentar:
                frames.lookup(source=s, target=t, at=LATEST)
                pregunta(f"C {s} {t} LATEST")
            return all(pubs[t].subscribers == 2 for t in ("/odom", "/loc", "/brazo", "/laser"))

        esperar("los dos escuchan /odom, /loc, /brazo y /laser", listos)

        # Un nombre que no se conoce es NO_DATA mientras se espera a /tf (1.5 s), y después UNKNOWN_FRAME (RFC 0013 §5.5).
        esperar("los dos dejan de esperar a /tf", lambda: pregunta("C lasr base LATEST").startswith("R UNKNOWN_FRAME|")
                and frames.lookup(source="lasr", target="base", at=LATEST).reason == "UNKNOWN_FRAME")

        # 3 s de robot, con un hueco de 1.2 s en /odom. t_data es el del plan: los dos reciben lo mismo.
        t0 = clock.now_ns()
        cero = [0.0] * N
        enviados = dict.fromkeys(("/odom", "/loc", "/brazo", "/laser"), 0)

        def manda(topic, mensaje, t):
            pubs[topic].publish(mensaje, t_data=t)
            enviados[topic] += 1

        for ms in range(0, 3000, 10):
            espera = (t0 + ms * MS - clock.now_ns()) / 1e9
            if espera > 0:
                time.sleep(espera)
            t = t0 + ms * MS
            if ms % 100 == 50 and not 900 < ms < 2300:
                manda("/laser", msgs.Pose(*pose(1.0, 0.2)), t + 3 * MS)          # antes que la /odom de su instante
            if ms % 20 == 0 and not 1000 <= ms < 2200:
                manda("/odom", msgs.Odometry(pose=msgs.Pose(*pose(ms / 1000, ms / 700))), t)
            if ms % 200 == 0:
                manda("/loc", msgs.Pose(*pose(5.0 + ms / 9000, 0.3)), t)
            manda("/brazo", Brazo([math.sin(ms / 300 + i) for i in range(N)], cero, cero), t)

        def recibido() -> bool:
            aqui = {s.topic: s.used for s in frames.topics()}
            return all(aqui.get(t) == n and pregunta(f"U {t}") == f"U {n}" for t, n in enviados.items() if t != "/laser")

        esperar("a los dos les llegó todo", recibido)
        esperar("frames.on entregó todo", lambda: len(entregados) == enviados["/laser"] == len(pregunta("O").split()) - 1)

        azar, fallas, motivos = random.Random(13), 0, {}
        todos = ["map", "odom", "base", "laser", "mesa", "nadie", "lasr", *NOMBRES]

        def comparar(linea: str, r) -> None:
            nonlocal fallas
            motivo, nums, held, texto = pregunta(linea).removeprefix("R ").split("|", 3)
            motivos[r.reason or "ok"] = motivos.get(r.reason or "ok", 0) + 1
            suyos = [float(x) for x in nums.split()]
            t = r.transform
            mios = [*(t.translation.x, t.translation.y, t.translation.z), *(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)] if r else suyos
            # Cada uno pregunta en su propio instante: "hace 1.234 s" y las horas pueden no ser las mismas.
            iguales = re.sub(r"[\d.]+", "#", texto) == re.sub(r"[\d.]+", "#", r.text or "")
            if motivo != (r.reason or "") or bool(int(held)) != r.held or not iguales or max(abs(a - b) for a, b in zip(mios, suyos)) > 1e-9:
                fallas += 1
                if fallas <= 5:
                    print(f"FALLA {linea}\n  Python: {r.reason} {mios} held={r.held} {r.text}\n  C++:    {motivo} {suyos} held={held} {texto}")

        def hora() -> int:
            return t0 + azar.randrange(-300 * MS, 3400 * MS)

        for i in range(1200):
            s, d = azar.choice(todos), azar.choice(todos)
            if i % 4 == 0:
                a, b = hora(), hora()
                comparar(f"D {s} {a} {d} {b} odom", frames.lookup(source=s, source_time=a, target=d, target_time=b, fixed="odom"))
            elif i % 10 == 1:
                comparar(f"C {s} {d} LATEST", frames.lookup(source=s, target=d, at=LATEST))
            else:
                a = hora()
                comparar(f"C {s} {d} {a}", frames.lookup(source=s, target=d, at=a))
        print(f"{'OK   ' if not fallas else 'FALLA'} 1200 consultas iguales en Python y C++: {fallas} distintas; {motivos}")
        if faltan := {"ok", "NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME"} - motivos.keys():
            fallas += 1
            print(f"FALLA ninguna consulta contestó {', '.join(sorted(faltan))}")
        suyos = {int(t): float(x) for t, x in (p.split(":") for p in pregunta("O").split()[1:])}
        bien = list(suyos) == list(entregados) and all(abs(suyos[t] - x) < 1e-9 for t, x in entregados.items())
        print(f"{'OK   ' if bien else 'FALLA'} frames.on entregó los mismos {len(suyos)} mensajes, en el mismo orden y con la misma pose")

        # Paquetes mal hechos en /roto: se cuentan, se sigue escuchando, y uno bueno después sirve.
        roto = agmen.Publisher(msgs.Pose, "/roto")

        def los_dos(motivo: str) -> str:
            r = frames.lookup(source="roto", target="base", at=LATEST)
            texto = (r.text or "").replace("b'XXX'", '"XXX"')   # el núcleo de cada lenguaje escribe esos bytes a su modo
            aqui, alla = (r.reason or "", texto), pregunta("C roto base LATEST").removeprefix("R ").split("|", 3)
            if aqui != (motivo, alla[3]) or alla[0] != motivo:
                malos.append(f"Python: {aqui}\n  C++:    {alla}")
            return aqui[1]

        malos = []
        frames.lookup(source="roto", target="base", at=LATEST)
        pregunta("C roto base LATEST")
        esperar("los dos escuchan /roto", lambda: roto.subscribers == 2)
        puertos = [int(f["addr"].rsplit(":", 1)[1]) for op, f in hub.query(os.environ["AGMEN_HUB"], say=None)
                   if op == "ep" and f.get("kind") == "sub" and f.get("topic") == "/roto"]
        bueno = wire.encode(msgs.Pose(*pose(1.0, 0.0)), 0, clock.now_ns(), topic="/roto", source_id=7)
        nan = wire.encode(msgs.Pose(*pose(math.nan, 0.0)), 0, clock.now_ns(), topic="/roto", source_id=7)
        with wire.udp_socket() as s:
            for n, malo in enumerate((bueno[:-3], b"XXX" + bueno[3:], bueno[:20], nan), 1):
                for puerto in puertos:
                    s.sendto(malo, ("127.0.0.1", puerto))
                esperar(f"los dos cuentan el paquete malo {n}", lambda n=n: pregunta("B /roto") == f"B {n}" and any(
                    t.topic == "/roto" and t.discarded["BAD_SAMPLE"] == n for t in frames.topics()))
                print(f"      {los_dos('NO_DATA')}")
            t = clock.now_ns()
            for puerto in puertos:                         # del mismo publicador: el topic ya tiene dueño
                s.sendto(wire.encode(msgs.Pose(*pose(2.0, 0.0)), 1, t, topic="/roto", source_id=7), ("127.0.0.1", puerto))
        esperar("uno bueno después de los malos sirve", lambda: frames.lookup(source="roto", target="base", at=t)
                and pregunta(f"C roto base {t}").startswith("R |2 "))
        print(f"{'OK   ' if len(puertos) == 2 and not malos else 'FALLA'} 4 paquetes mal hechos: los dos los cuentan, dicen lo mismo y "
              f"siguen" + "".join(f"\n  {m}" for m in malos))
        bien = bien and len(puertos) == 2 and not malos

        cpp.stdin.close()
        limpio = cpp.wait(10) == 0
        print(f"{'OK   ' if limpio else 'FALLA'} marcos_peer cierra bien")
        return 0 if bien and limpio and not fallas else 1
    finally:
        if cpp.poll() is None:
            cpp.kill()
        node.stop()
        frames.close()
        girando.join(5)
        parar.set()


if __name__ == "__main__":
    sys.exit(main())
