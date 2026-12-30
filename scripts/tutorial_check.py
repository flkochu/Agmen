"""Verifica que el código del tutorial funcione tal como lo describe.

Corre en el CI: si un cambio rompe el tutorial, el CI falla.

    python scripts/tutorial_check.py
"""

import contextlib
import importlib.util
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

# En Windows, la salida a un archivo/CI usa cp1252 y truena con acentos o "→".
for _stream in (sys.stdout, sys.stderr):
    _stream.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
from puertos_prueba import puerto_libre  # noqa: E402
EXE = ".exe" if sys.platform == "win32" else ""
BIN = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "build" / "bin"
ENV = {**os.environ, "PYTHONPATH": str(ROOT / "python"), "PYTHONIOENCODING": "utf-8"}


def run_case(name, sender_cmd, expected, motor_args=()):
    """El motor C++ escucha 4 s; el emisor le manda `expected` comandos. Los dos por correr(): si alguno se cuelga,
    se dice y se mata su árbol, sin traceback."""
    env = {**ENV, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}   # (si algo buscara un hub: el suyo)
    motor: dict = {}
    tope = 30
    hilo = threading.Thread(target=lambda: motor.update(r=correr([str(BIN / f"tutorial_motor{EXE}"), "4",
                                                                  *motor_args], tope, env=env)), daemon=True)
    hilo.start()
    time.sleep(0.8)
    emisor, parcial_emisor = correr(sender_cmd, tope, env=env)
    hilo.join(correr_peor(tope))   # lo más que tarda correr() del motor, aun si se cuelga y hay que matarlo
    r, parcial = motor.get("r", (None, "(el motor no terminó)"))
    out = (r.stdout + r.stderr) if r is not None else parcial
    m = re.search(r"recibidos=(\d+) errores=(\d+)", out)
    ok = (r is not None and emisor is not None and emisor.returncode == 0
          and m is not None and int(m.group(1)) == expected and m.group(2) == "0"
          and "ALTO" in out)  # al terminar el emisor, el motor debe frenar solo
    print(f"{'OK  ' if ok else 'FALLA'} {name}: {m.group(0) if m else 'sin resumen'}, "
          f"freno de seguridad {'sí' if 'ALTO' in out else 'NO'}")
    if emisor is None:
        print(f"     el emisor se colgó (más de 30 s); lo maté a él y a sus hijos\n{parcial_emisor}")
    elif emisor.returncode != 0:
        print(f"     el emisor salió con {emisor.returncode}\n{emisor.stdout}{emisor.stderr}")
    if r is None:
        print("     el motor se colgó (más de 30 s); lo maté a él y a sus hijos")
    if not ok:
        print(out)
    return ok


def run_vision() -> bool:
    """Capítulos 14 y 15 (RFC 0008 y 0009): camara.py (Imagen de 640×480 a 30 fps) →
    vision_contador (C++) e ia.py (NumPy sin copiar), todos por topics y, en la
    misma computadora, por memoria compartida."""
    try:
        import numpy  # noqa: F401
    except ImportError:
        print("SALTO capítulo 14: sin NumPy")
        return True
    from agmen import hub as hubmod

    h = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
    env = {**ENV, "AGMEN_HUB": f"127.0.0.1:{h.sock.getsockname()[1]}"}
    stop = threading.Event()
    threading.Thread(target=h.serve, args=(stop,), daemon=True).start()
    vision = ROOT / "examples" / "vision"
    # El contador corre hasta que la cámara termina (y entonces Ctrl+C): no se
    # puede saber cuánto tarda la cámara en arrancar (una webcam real en
    # Windows tarda 1-5 s en abrir, y una máquina cargada, más).
    group = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
    if os.name != "nt":
        group = {"start_new_session": True}   # su propio grupo: si se cuelga, matar_arbol mata también a sus hijos
    contador = subprocess.Popen([str(BIN / f"vision_contador{EXE}"), "60"], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", env=env,
                                **group)
    ia = subprocess.Popen([sys.executable, str(vision / "ia.py")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, encoding="utf-8", errors="replace", env=env, **group)

    def subs_of(topic: str) -> int:
        try:
            return sum(1 for e in list(h.endpoints.values()) if e.kind == "sub" and e.topic == topic)
        except RuntimeError:          # el hilo del hub cambió el diccionario mientras se contaba
            return 0

    deadline = time.monotonic() + 20
    while subs_of("/camara") < 2 and time.monotonic() < deadline:   # los dos ya escuchan
        time.sleep(0.05)
    cam, cam_parcial = correr([sys.executable, str(vision / "camara.py"), "--seconds", "3"], 60, env=env)
    time.sleep(0.3)                   # que lleguen las últimas imágenes
    contador.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
    out, contador_ok = esperar(contador, 20)
    ia.terminate()
    ia_out, ia_ok = esperar(ia, 10)
    stop.set()
    colgados = [que for que, bien in (("la cámara (60 s)", cam is not None), ("el contador (20 s tras Ctrl+C)",
                                      contador_ok), ("la IA (10 s tras terminate)", ia_ok)) if not bien]
    if cam is None:
        cam = subprocess.CompletedProcess([], -1, cam_parcial, "")
    m = re.search(r"RESULTADO vistas=(\d+) compartidas=(\d+)", out)
    vistas = int(m.group(1)) if m else 0
    compartidas = int(m.group(2)) if m else 0
    verdes = re.findall(r"(\d+) píxeles verdes", out)
    ia_m = re.findall(r"miré (\d+) imágenes \((\d+) por memoria compartida\)", ia_out)
    ia_vistas = int(ia_m[-1][0]) if ia_m else 0
    ia_compartidas = int(ia_m[-1][1]) if ia_m else 0
    pm = re.search(r"terminé: (\d+) imágenes publicadas", cam.stdout)
    publicadas = int(pm.group(1)) if pm else 0
    # Contra lo que la cámara publicó de verdad: en una máquina cargada (macOS del
    # CI) no llega a 30 fps, y eso no es culpa de quien recibe. El contador debe
    # ver casi todas; la IA usa queue=1 y se salta las viejas a propósito.
    # Capítulo 15: casi todas por memoria compartida (las primeras, mientras la
    # prueba va y viene, pueden llegar por TCP).
    ok = (publicadas >= 30 and vistas >= 0.8 * publicadas and verdes and int(verdes[-1]) == 3600
          and ia_vistas >= 0.5 * publicadas and "confianza 1.00" in ia_out and cam.returncode == 0
          and compartidas >= 0.8 * vistas and ia_compartidas >= 0.8 * ia_vistas and not colgados)
    print(f"{'OK  ' if ok else 'FALLA'} capítulos 14 y 15: cámara Python -> contador C++ e IA Python: la cámara "
          f"publicó {publicadas}, C++ vio {vistas} ({compartidas} por memoria compartida, "
          f"{verdes[-1] if verdes else '?'} píxeles verdes), la IA miró {ia_vistas} ({ia_compartidas} por memoria "
          f"compartida)")
    for que in colgados:
        print(f"     se colgó {que}; lo maté a él y a sus hijos")
    if not ok:
        print(out, ia_out, cam.stdout, cam.stderr)
    return ok


def run_dataset() -> bool:
    """Capítulo 16 (RFC 0010): la IMU de C++ → agmen record → dataset.py (agmen.Recording y Parquet)."""
    import tempfile

    from agmen import hub as hubmod

    h = hubmod.Hub("127.0.0.1:0", log=lambda t: None)
    env = {**ENV, "AGMEN_HUB": f"127.0.0.1:{h.sock.getsockname()[1]}"}
    stop = threading.Event()
    threading.Thread(target=h.serve, args=(stop,), daemon=True).start()
    work = Path(tempfile.mkdtemp(prefix="agmen-cap16-"))
    rec = None
    try:
        grupo = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
                 else {"start_new_session": True})
        rec = subprocess.Popen([sys.executable, "-m", "agmen", "record", "-o", str(work / "vuelta1.mcap"),
                                "--duration", "6s", "/imu"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                               errors="replace", env=env, **grupo)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not any(e.kind == "sub" and e.topic == "/imu"
                                                      for e in list(h.endpoints.values())):
            time.sleep(0.05)
        pub, pub_parcial = correr([str(BIN / f"publisher{EXE}"), "--rate", "100", "--to", "/imu", "--count", "200"], 30,
                                  env=env)
        rec_out, rec_ok = esperar(rec, 30)
        stop.set()
        r, parcial = correr([sys.executable, str(ROOT / "examples" / "tutorial" / "dataset.py"), "vuelta1.mcap"], 60,
                            cwd=work, env=env)
        colgados = [que for que, bien in (("el publisher de la IMU (30 s)", pub is not None),
                                          ("agmen record (30 s)", rec_ok), ("dataset.py (60 s)", r is not None))
                    if not bien]
        if r is None:
            r = subprocess.CompletedProcess([], -1, parcial, "")
        out = r.stdout + r.stderr
        m = re.search(r"/imu: (\d+) mensajes de ImuSample", out)
        n = int(m.group(1)) if m else 0
        try:
            import pyarrow  # noqa: F401
            tables = "huecos en seq: 0" in out and (work / "dataset" / "imu.parquet").is_file()
        except ImportError:
            tables = "pip install agmen[datasets]" in out
        ok = (r.returncode == 0 and rec.returncode == 0 and n >= 180 and "az promedio 9.81" in out and tables
              and not colgados)
        print(f"{'OK  ' if ok else 'FALLA'} capítulo 16: IMU C++ -> agmen record -> dataset.py: {n} mensajes de 200, "
              f"{'tabla y Parquet' if tables else 'SIN tabla'}")
        for que in colgados:
            print(f"     se colgó {que}; lo maté a él y a sus hijos")
        if not ok:
            print(rec_out, pub_parcial, out)
        return ok
    finally:   # su directorio, también si falló o se colgó algo
        stop.set()
        if rec is not None and rec.poll() is None:
            # Sigue vivo (algo tronó antes de esperarlo): en Windows tendría abierto el .mcap y el directorio no se
            # podría borrar. Se mata con sus hijos y se recoge.
            matar_arbol(rec)
            try:
                rec.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                print(f"     agmen record (pid {rec.pid}) no terminó ni con SIGKILL en 10 s")
        shutil.rmtree(work, ignore_errors=True)


# ---------------------------------------------------------------------------
# Capítulos 19 (RFC 0013 §3.4, articulaciones) y 20 (§3.6 y §3.7, marcos). El código y las salidas se sacan del
# propio capítulo, de los bloques marcados con <!-- tutorial_check: NOMBRE --> en la
# línea de antes de la valla. Si el capítulo y lo que pasa de verdad no coinciden,
# la prueba dice cuál línea del capítulo no salió.
# ---------------------------------------------------------------------------

CAP19 = ROOT / "docs" / "tutorial" / "19-articulaciones.md"
CAP20 = ROOT / "docs" / "tutorial" / "20-marcos.md"
CAP22 = ROOT / "docs" / "tutorial" / "22-consultar-marcos.md"
_MARCA = re.compile(r"^(\s*)<!-- tutorial_check: (\S+) -->\s*$")


class Bloque:
    """Un bloque de código del capítulo: su texto y la línea del .md donde empieza."""

    def __init__(self, nombre: str, linea: int, lineas: list[str]) -> None:
        self.nombre, self.linea, self.lineas = nombre, linea, lineas

    @property
    def texto(self) -> str:
        return "\n".join(self.lineas) + "\n"

    def numeradas(self) -> list[tuple[int, str]]:
        """(línea del .md, texto) de cada línea que no está vacía."""
        return [(self.linea + i, t) for i, t in enumerate(self.lineas) if t.strip()]


def bloques_marcados(md: Path) -> dict[str, Bloque]:
    lineas = md.read_text(encoding="utf-8").splitlines()
    rel = md.relative_to(ROOT).as_posix()
    bloques: dict[str, Bloque] = {}
    for i, linea in enumerate(lineas):
        m = _MARCA.match(linea)
        if not m:
            continue
        sangria, nombre = len(m.group(1)), m.group(2)
        valla = lineas[i + 1] if i + 1 < len(lineas) else ""
        if not valla.lstrip().startswith("```"):
            raise ValueError(f"{rel}:{i + 1}: la marca '{nombre}' debe ir justo antes de la valla ``` del bloque")
        cuerpo, j = [], i + 2
        while j < len(lineas) and not lineas[j].lstrip().startswith("```"):
            cuerpo.append(lineas[j][sangria:] if lineas[j][:sangria].strip() == "" else lineas[j])
            j += 1
        if j == len(lineas):
            raise ValueError(f"{rel}:{i + 2}: el bloque '{nombre}' no se cierra (falta la valla ```)")
        if nombre in bloques:
            raise ValueError(f"{rel}:{i + 1}: la marca '{nombre}' está dos veces")
        bloques[nombre] = Bloque(nombre, i + 3, cuerpo)
    return bloques


def normalizar(texto: str) -> str:
    """Solo lo que cambia en cada corrida: versión, puertos, pid, tiempos, el ángulo
    que se lee (depende de cuándo arrancó cada nodo) y los espacios de las columnas. Del
    capítulo 20: el avance del robot en agmen frame echo, el resumen del árbol (sus últimos
    dígitos dependen de la computadora), el nombre de la grabación y las \\ de Windows."""
    t = re.sub(r"\x1b\[[0-9;]*m", "", texto)
    t = re.sub(r"\bAgmen \d+\.\d+\.\d+\S*", "Agmen X.Y.Z", t)
    t = re.sub(r"\b127\.0\.0\.1:\d+", "127.0.0.1:PUERTO", t)
    t = re.sub(r"\bpid \d+", "pid N", t)
    t = re.sub(r"latió hace [\d.]+ s", "latió hace T s", t)
    t = re.sub(r"\bversión \d+", "versión V", t)
    t = re.sub(r"\bxyz \( +-?\d+\.\d{4},", "xyz ( X,", t)
    t = re.sub(r"\bedad [\d.]+ s", "edad T s", t)
    t = re.sub(r"\bagmen-\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d\.mcap", "agmen-FECHA_HORA.mcap", t)
    t = re.sub(r"; [\d.]+ s\), lo manda", "; T s), lo manda", t).replace("\\", "/")
    t = re.sub(r"cadera FR = -?\d+\.\d+ rad", "cadera FR = X rad", t)
    return re.sub(r"\s+", " ", t).strip()


# El [web] listen del panel cuando robot.toml no lo dice (el robot.toml del capítulo no lo dice). Al correr agmen run,
# Capitulo le pone uno libre (otro programa puede tener este) y, en lo que sale, lo traduce de vuelta a este.
_LISTEN_CAPITULO = "127.0.0.1:7400"

_HUB_DE = re.compile(r"\[hub\] \S+ '([^']+)' ")


def _quien(linea_normalizada: str) -> str:
    """De quién es una línea de agmen run, para el orden: la columna ("hub │ …" → "hub"; "" si no la lleva). Las
    líneas del hub sobre un registro ("hub │ [hub] ▶ 'politica' publica …") van cada una por su lado: el hub las
    escribe en el orden en que le llegan los registros, y eso depende de qué nodo arranca antes (y, dentro de un
    nodo, el Subscriber se registra al crearse y el Publisher al publicar su primer mensaje)."""
    quien, barra, resto = linea_normalizada.partition(" │ ")
    if not barra or " " in quien:
        return ""
    return f"{quien}:{resto}" if _HUB_DE.match(resto) else quien


def faltan(esperado: Bloque, salida: str) -> list[tuple[int, str, str]]:
    """Las líneas del bloque del capítulo que no salen así (normalizadas) en la salida: (línea del .md, texto, qué
    pasó). Dos casos:

    - Falta: cada línea del capítulo se busca después de la anterior del MISMO origen (ver _quien: las de procesos
      distintos se mezclan según quién escribe primero, y ese orden no se exige), y una línea real sirve para una
      sola del capítulo (si el capítulo la muestra dos veces, tiene que salir dos veces).
    - Sale de más: una línea del capítulo que en la salida real sale más veces que en el capítulo (un aviso que
      debía salir una vez y salió dos). Se cuentan sus copias en toda la salida.
    - Salió y el capítulo no la muestra: un aviso (⚠) o error (✗) real de agmen run o del hub (columnas `agmen │`
      y `hub │`) que no sirvió para ninguna línea del bloque. Esas se reportan con la línea donde empieza el bloque
      y el texto real."""
    crudas = salida.splitlines()
    reales = [normalizar(t) for t in crudas]
    usadas: set[int] = set()
    desde: dict[str, int] = {}          # por proceso: la línea real siguiente a la última que se encontró
    malas = []
    lineas = [(n, t, normalizar(t)) for n, t in esperado.numeradas()]
    en_capitulo: dict[str, int] = {}
    for _, _, e in lineas:
        en_capitulo[e] = en_capitulo.get(e, 0) + 1
    for n, t, e in lineas:
        quien = _quien(e)
        k = next((i for i in range(desde.get(quien, 0), len(reales)) if i not in usadas and reales[i] == e), None)
        if k is None:
            malas.append((n, t, "dice esto y no salió así"))
            continue
        usadas.add(k)
        desde[quien] = k + 1
    dichas: set[str] = set()
    for n, t, e in lineas:
        if e in dichas:
            continue
        dichas.add(e)
        veces = reales.count(e)
        if veces > en_capitulo[e]:
            malas.append((n, t, f"dice esto y salió {veces} veces y el capítulo la muestra {en_capitulo[e]}"))
    for i, r in enumerate(reales):
        if i in usadas or not ("⚠" in r or "✗" in r):
            continue
        if _quien(r).split(":", 1)[0] in ("agmen", "hub"):
            malas.append((esperado.linea, crudas[i], "es el bloque, y esta línea real salió y el capítulo no la "
                                                      "muestra"))
    return sorted(malas)


_VALOR = re.compile(r"[-+\d\[\](){}'\"]|(nan|inf|True|False|None)\b")


def impreso_igual(real: str, comentario: str) -> bool:
    """¿Lo que imprimió `print(...)` es lo que dice su comentario? Completo: el comentario es el valor, y puede
    seguirle una explicación separada por DOS o más espacios ("[0.0, 0.0]   por defecto: 0"), que no parece más valor.
    Con un solo espacio no: "JointState[4]" no es igual a "# JointState[4] position=[…]" (lo que sigue podría ser
    parte de lo que debía imprimirse), ni "0.0" a "# 0.0 1.0"."""
    if real == comentario:
        return True
    if not real or not comentario.startswith(real):
        return False
    resto = comentario[len(real):]
    if not resto.startswith("  "):
        return False
    resto = resto.strip()
    return bool(resto) and _VALOR.match(resto) is None


def matar_arbol(proc: subprocess.Popen, salida: str = "") -> None:
    """Mata a `proc` y a sus hijos y nietos: su grupo de procesos (lo arrancó correr() en uno propio) y, como en
    Capitulo.agmen_run, los pid que salieron como "▶ iniciado (pid N)" (los nodos de un agmen run)."""
    pids = re.findall(r"▶ iniciado \(pid (\d+)\)", salida)
    if os.name == "nt":
        for pid in [str(proc.pid), *pids]:
            subprocess.run(["taskkill", "/PID", pid, "/T", "/F"], capture_output=True)
    else:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            pass
        for pid in pids:
            try:
                os.kill(int(pid), signal.SIGKILL)
            except OSError:
                pass
    try:
        proc.kill()
    except OSError:
        pass


def esperar(proc: subprocess.Popen, tope: float) -> tuple[str, bool]:
    """Espera a que `proc` termine (hasta `tope` s) y devuelve (su salida, True). Si se cuelga no lanza
    TimeoutExpired: mata a todo su árbol de procesos (matar_arbol) y devuelve (lo que alcanzó a escribir, False).
    Nunca deja a `proc` sin wait(). Para un proceso con stdout (y stderr, si va aparte) en tubería."""
    try:
        out, err = proc.communicate(timeout=tope)
        return (out or "") + (err or ""), True
    except subprocess.TimeoutExpired as e:
        # (lo que alcanzó a leer viene en bytes, aunque la tubería sea de texto)
        parcial = "".join(x.decode("utf-8", "replace") if isinstance(x, bytes) else x
                          for x in (e.stdout, e.stderr) if x)
    matar_arbol(proc, parcial)
    try:
        out, err = proc.communicate(timeout=10)
        parcial = (out or "") + (err or "")
    except subprocess.TimeoutExpired:   # algún nieto que no se dejó matar sigue con la tubería: no se espera más
        for f in (proc.stdout, proc.stderr):
            if f is not None:
                f.close()
        try:
            proc.wait(timeout=10)       # el proceso mismo ya recibió SIGKILL: que no quede sin recoger
        except subprocess.TimeoutExpired:
            parcial += f"\n(el proceso {proc.pid} no terminó ni con SIGKILL en 10 s)"
    return parcial, False


# Lo más que esperar() tarda de más tras matar un árbol colgado: communicate(10) y luego wait(10).
_ESPERA_AL_MATAR = 10 + 10


def correr_peor(tope: float) -> float:
    """Lo más que puede tardar correr(cmd, tope): el tope y, si se colgó, lo que espera al matarlo."""
    return tope + _ESPERA_AL_MATAR


def correr(cmd: list[str], tope: float, **kw) -> tuple[subprocess.CompletedProcess | None, str]:
    """Como subprocess.run(cmd, capture_output=True, timeout=tope), pero si se cuelga no lanza TimeoutExpired:
    mata a todo su árbol de procesos y devuelve (None, lo que alcanzó a escribir). Si termina: (resultado, "")."""
    grupo = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
             else {"start_new_session": True})
    proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            encoding="utf-8", errors="replace", **grupo, **kw)
    try:
        out, err = proc.communicate(timeout=tope)
    except subprocess.TimeoutExpired:
        parcial, termino = esperar(proc, 0)    # (vence enseguida: mata el árbol y recoge lo que haya)
        if not termino:
            return None, parcial
        out, err = parcial, ""                  # (terminó justo entre las dos esperas)
    return subprocess.CompletedProcess(cmd, proc.returncode, out, err), ""


class Capitulo:
    """Lo común de los capítulos que se revisan contra sus propios bloques: correr de verdad y comparar."""

    def __init__(self, numero: int, md: Path, work: Path) -> None:
        self.numero, self.rel = numero, md.relative_to(ROOT).as_posix()
        self.work, self.ok, self.b = work, True, bloques_marcados(md)
        # El capítulo corre "python simulador.py": primero el Python de esta prueba.
        path = os.pathsep.join([str(Path(sys.executable).parent), os.environ.get("PATH", "")])
        # PYTHONUNBUFFERED: lo que un nodo imprime sin flush no se queda atrás de lo que escribe en stderr (agmen run
        # ya se lo pone a sus nodos; aquí también a agmen run y a los fragmentos), así el orden por columna es real.
        self.env = {**ENV, "PATH": path, "NO_COLOR": "1", "PYTHONUNBUFFERED": "1"}
        self.listen = _LISTEN_CAPITULO   # el [web] listen del agmen run en curso (ver agmen_run)

    def traduce(self, texto: str) -> str:
        """Lo que sale de agmen run (o de un comando con él corriendo), con el [web] listen libre que se le puso
        traducido de vuelta al del capítulo: lo que se compara es lo que vería quien corre el capítulo."""
        if self.listen == _LISTEN_CAPITULO:
            return texto
        # (?!\d): el puerto entero, no el principio de otro más largo (127.0.0.1:5432 dentro de …:54321).
        return re.sub(re.escape(self.listen) + r"(?!\d)", _LISTEN_CAPITULO, texto)

    def reporta(self, nombre: str, ok: bool, detalle: str = "", salida: str = "") -> bool:
        print(f"{'OK  ' if ok else 'FALLA'} capítulo {self.numero}: {nombre}" + ("" if ok or not detalle else f"\n{detalle}"))
        if not ok and salida:
            print(f"--- salida real ---\n{salida.rstrip()}\n--- fin de la salida real ---")
        self.ok &= ok
        return ok

    def compara(self, nombre: str, esperado: Bloque, salida: str) -> bool:
        malas = faltan(esperado, salida)
        detalle = "\n".join(f"  {self.rel}:{n} {que}:\n    {t.strip()}" for n, t, que in malas)
        return self.reporta(nombre, not malas, detalle, salida)

    def identico(self, nombre: str, esperado: Bloque, salida: str) -> bool:
        """Como compara(), pero completo: ni una línea de menos, ni de más, ni en otro orden."""
        dichas, reales = esperado.numeradas(), [t for t in salida.splitlines() if t.strip()]
        for k in range(max(len(dichas), len(reales))):
            n, dice = dichas[k] if k < len(dichas) else (esperado.linea, "(nada: el capítulo no la muestra)")
            sale = reales[k] if k < len(reales) else "(nada)"
            if k >= len(dichas) or dice.rstrip() != sale.rstrip():
                return self.reporta(nombre, False, f"  {self.rel}:{n} dice:\n    {dice}\n  y salió:\n    {sale}", salida)
        return self.reporta(nombre, True)

    def python(self, que: str, codigo: str) -> subprocess.CompletedProcess | None:
        """Corre un fragmento. None si se colgó (más de 60 s): ya se reportó FALLA y no quedó ningún proceso."""
        archivo = self.work / "fragmento.py"
        archivo.write_text(codigo, encoding="utf-8")
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        r, parcial = correr([sys.executable, str(archivo)], 60, cwd=self.work, env=env)
        if r is None:
            self.reporta(f"{que}: el fragmento se colgó (más de 60 s); lo maté a él y a sus hijos", False,
                         salida=parcial)
        return r

    def error(self, que: str, codigo: str, esperado: str, ajuste=None) -> None:
        """El fragmento truena y la última línea (la que lee el usuario) es la del capítulo. `ajuste(texto)`, si
        se da, se aplica a las dos (lo esperado y lo real) antes de comparar: para un número que cambia."""
        r = self.python(que, codigo)
        if r is None:
            return
        ultima = (r.stderr.strip().splitlines() or [""])[-1]
        real = ultima if r.returncode != 0 else f"(no tronó)\n{r.stdout}"
        bloque = self.b[esperado]
        if ajuste is not None:
            bloque = Bloque(bloque.nombre, bloque.linea, [ajuste(t) for t in bloque.lineas])
            real = ajuste(real)
        self.compara(f"{que}: el error del capítulo", bloque, real)

    def impresos(self, que: str, bloque: Bloque, antes: str = "") -> None:
        """Un fragmento con `print(...)  # lo que sale`: cada línea que imprime es el comentario. `antes`: código que
        corre primero (ej. SIN_NUMPY)."""
        esperados, lineas = [], bloque.numeradas()
        for k, (n, t) in enumerate(lineas):
            if t.startswith("print("):
                comentario = t.split("#", 1)[1].strip() if "#" in t else None
                if comentario is None and k + 1 < len(lineas) and lineas[k + 1][1].startswith("#"):
                    n, comentario = lineas[k + 1][0], lineas[k + 1][1][1:].strip()
                esperados.append((n, comentario or ""))
        r = self.python(que, antes + bloque.texto)
        if r is None:
            return
        reales = r.stdout.splitlines()
        malas = [f"  {self.rel}:{n} dice '{c}' y salió '{reales[i] if i < len(reales) else '(nada)'}'"
                 for i, (n, c) in enumerate(esperados) if i >= len(reales) or not impreso_igual(reales[i], c)]
        ok = r.returncode == 0 and len(reales) == len(esperados) and not malas
        self.reporta(f"{que}: imprime lo que dicen sus comentarios", ok,
                     "\n".join(malas) or f"  esperaba {len(esperados)} líneas", r.stdout + r.stderr)

    def agmen_run(self, carpeta: Path, listo, tope: float, mientras=None, archivo: str = "robot.toml",
                  args: tuple = ()) -> str:
        """Corre `agmen run ARCHIVO ARGS` en la carpeta hasta que `listo(salida)` (o el tope), y lo
        detiene como Ctrl+C. Con su propio hub y panel en puertos libres (también el [web] listen del
        panel: se le agrega al ARCHIVO de la carpeta, y en la salida se traduce de vuelta al del
        capítulo). `mientras(env)` corre con el robot vivo. Nunca deja procesos: si agmen run no se
        detiene, se matan él y sus nodos."""
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        toml = carpeta / archivo
        texto = toml.read_text(encoding="utf-8")
        if re.search(r"^\s*\[web\]", texto, re.M):
            self.reporta("el robot.toml del capítulo ya trae [web]: tutorial_check no sabe darle al panel un "
                         "[web] listen libre (ajusta Capitulo.agmen_run)", False, salida=texto)
            return ""
        self.listen = f"127.0.0.1:{puerto_libre()}"
        # (en la carpeta queda el archivo del capítulo: agmen run lo lee al arrancar, y luego se deja como estaba)
        toml.write_text(f'{texto.rstrip()}\n\n[web]\nlisten = "{self.listen}"\n', encoding="utf-8")
        http = self.http = f"127.0.0.1:{puerto_libre()}"
        try:
            return self.agmen_vivo(["run", archivo, *args, "--no-browser", "--http", http], carpeta, env, listo, tope,
                                   mientras)
        finally:
            toml.write_text(texto, encoding="utf-8")

    def agmen_vivo(self, args: list[str], carpeta: Path, env: dict, listo, tope: float, mientras=None) -> str:
        """`agmen ARGS`, un comando que no termina solo: hasta `listo(salida)` (o el tope), y se detiene como Ctrl+C."""
        grupo = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        proc = subprocess.Popen([sys.executable, "-m", "agmen", *args], cwd=carpeta, env=env,
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                encoding="utf-8", errors="replace", **grupo)
        lineas: list[str] = []

        # Se lee mientras corre: si nadie lee, la tubería se llena y agmen run se traba.
        lector = threading.Thread(target=lambda: lineas.extend(proc.stdout), daemon=True)
        lector.start()
        try:
            fin = time.monotonic() + tope
            while time.monotonic() < fin and proc.poll() is None and not listo(self.traduce("".join(lineas))):
                time.sleep(0.1)
            # Un poco más con el robot vivo: una línea que sale de más (un aviso repetido) suele salir justo
            # después de la primera, y faltan() la cuenta solo si alcanzó a salir.
            time.sleep(1.5)
            if mientras is not None and proc.poll() is None:
                mientras(env)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                lector.join(5)
                for pid in re.findall(r"▶ iniciado \(pid (\d+)\)", "".join(lineas)):   # sus nodos, si quedaron
                    if os.name == "nt":
                        subprocess.run(["taskkill", "/PID", pid, "/T", "/F"], capture_output=True)
                    else:
                        try:
                            os.kill(int(pid), signal.SIGKILL)
                        except OSError:
                            pass
                self.reporta(f"agmen {args[0]} no se detuvo en 20 s con Ctrl+C: lo maté a él y a sus nodos", False)
            lector.join(10)
        return self.traduce("".join(lineas))


class Cap19(Capitulo):
    def __init__(self, work: Path) -> None:
        super().__init__(19, CAP19, work)

    # -- el robot de la sección 4, con agmen run de verdad --------------------------------------

    def carpeta(self, nombre: str, robot: str, politica: str) -> Path:
        d = self.work / nombre / "patas"
        d.mkdir(parents=True)
        for archivo, texto in (("robot.toml", robot), ("simulador.py", self.b["simulador.py"].texto),
                               ("politica.py", politica)):
            (d / archivo).write_text(texto, encoding="utf-8")
        return d

    def robot(self) -> None:
        robot, politica = self.b["robot.toml"].texto, self.b["politica.py"].texto
        nombres = re.search(r'^names = (\[.*?\])', robot, re.M)
        if not self.reporta("robot.toml trae names = [...] en [[joints]]", nombres is not None, salida=robot):
            return
        lista = nombres.group(1)
        if not self.reporta("politica.py declara NOMBRES y names=NOMBRES en su Publisher",
                            f"NOMBRES = {lista}" in politica and ", names=NOMBRES)" in politica, salida=politica):
            return

        # 1. El orden bueno: la salida de la sección 4, y topic info y topic list de la sección 7.
        esperado = self.b["salida-run"]
        vistos: dict[str, str] = {}
        colgados: list[str] = []

        def consulta(env: dict) -> None:
            for clave, args in (("salida-topic-info", ["info", "/patas/estado"]), ("salida-topic-list", ["list"])):
                fin = time.monotonic() + 10
                while True:   # hasta que el hub tenga a todos (con tope)
                    r, parcial = correr([sys.executable, "-m", "agmen", "topic", *args], 30, env=env)
                    if r is None:
                        colgados.append(f"agmen topic {' '.join(args)}")
                        vistos[clave] = f"(agmen topic {' '.join(args)} se colgó más de 30 s)\n{parcial}"
                        break
                    vistos[clave] = self.traduce(r.stdout + r.stderr)
                    if not faltan(self.b[clave], vistos[clave]) or time.monotonic() > fin:
                        break
                    time.sleep(0.3)

        t0 = time.monotonic()
        salida = self.agmen_run(self.carpeta("bueno", robot, politica), lambda s: not faltan(esperado, s), 30,
                                consulta)
        self.compara(f"agmen run con el orden bueno: la salida de la sección 4 ({time.monotonic() - t0:.1f} s)",
                     esperado, salida)
        for que in colgados:
            self.reporta(f"{que} se colgó (más de 30 s) con el robot corriendo; lo maté a él y a sus hijos", False)
        for clave, que in (("salida-topic-info", "agmen topic info /patas/estado"),
                           ("salida-topic-list", "agmen topic list")):
            self.compara(f"{que} con el robot corriendo (sección 7)", self.b[clave], vistos.get(clave, ""))

        # 2. El orden cambiado en la política (FL_hip primero, como en la sección 5): el hub la rechaza.
        nombres_py = re.findall(r'"([^"]+)"', lista)
        cambiada = ["FL_hip"] + [n for n in nombres_py if n != "FL_hip"]
        malo = politica.replace(f"NOMBRES = {lista}", "NOMBRES = [" + ", ".join(f'"{n}"' for n in cambiada) + "]", 1)
        esperado = self.b["salida-orden"]
        salida = self.agmen_run(self.carpeta("orden", robot, malo), lambda s: not faltan(esperado, s), 20)
        self.compara("con el orden cambiado (FL_hip primero), el hub rechaza a la política", esperado, salida)

        # 3. Sin names= en el Publisher del comando: un aviso del hub y la política sigue.
        sin_lista = politica.replace(", names=NOMBRES)", ")", 1)
        esperado = self.b["salida-sin-lista"]
        salida = self.agmen_run(self.carpeta("sin-lista", robot, sin_lista), lambda s: not faltan(esperado, s), 20)
        self.compara("sin names= en el Publisher: el aviso del hub", esperado, salida)

        # 4. Lo mismo, con require_names = true en [[joints]]: el hub la rechaza.
        exige = robot.rstrip("\n") + "\nrequire_names = true\n"
        try:
            import tomllib

            j = tomllib.loads(exige)["joints"]
            bien = len(j) == 1 and j[0].get("require_names") is True
        except ImportError:   # Python < 3.11: agmen run lo revisa igual
            bien = True
        if self.reporta("require_names = true queda dentro de [[joints]] (es la última tabla del robot.toml)", bien,
                        salida=exige):
            esperado = self.b["salida-require_names"]
            salida = self.agmen_run(self.carpeta("exige", exige, sin_lista), lambda s: not faltan(esperado, s), 20)
            self.compara("con require_names = true, el hub rechaza al que publica sin lista", esperado, salida)

        # 5. Un nombre repetido en names: agmen run lo dice antes de arrancar nada (sección 4).
        esperado = self.b["salida-robot_error"]
        d = self.work / "repetido" / "patas"
        d.mkdir(parents=True)
        repetida = list(nombres_py)
        repetida[2] = repetida[0]
        (d / "robot_error.toml").write_text(
            robot.replace(lista, "[" + ", ".join(f'"{n}"' for n in repetida) + "]", 1), encoding="utf-8")
        # Con su propio hub en un puerto libre, como los demás: si por error arrancara, no toca el de nadie.
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        r, parcial = correr([sys.executable, "-m", "agmen", "run", "patas/robot_error.toml", "--no-web"], 60,
                            cwd=d.parent, env=env)
        if r is None:
            self.reporta("un nombre repetido en names: agmen run se colgó (más de 60 s) en vez de salir con el "
                         "error; lo maté a él y a sus nodos", False, salida=parcial)
            return
        salida = r.stdout + r.stderr
        self.compara("un nombre repetido en names: agmen run no arranca y lo dice", esperado, salida)
        self.reporta("... y sale con código 2", r.returncode == 2, f"  salió con {r.returncode}")

    # -- los fragmentos cortos de Python ------------------------------------------------------

    def fragmentos(self) -> None:
        self.impresos("JointState[4]() (sección 2)", self.b["nan-por-defecto"])
        self.impresos("JointCommand[4] y sus valores por defecto (sección 3)", self.b["comando-por-defecto"])
        con_set = self.b["names-set"].texto
        self.error("names= con un set", con_set, "error-names-set")
        # names=[] y la lista corta (sección 5 y 8): el capítulo solo muestra el error, el código
        # es el del set con otra lista.
        nombres = re.findall(r'"([^"]+)"', self.b["robot.toml"].texto.split("names = ", 1)[1].splitlines()[0])
        poner = re.compile(r"names=\{.*?\}")
        self.error("names=[]", poner.sub("names=[]", con_set, 1), "error-names-vacia")
        tres = "names=[" + ", ".join(f'"{n}"' for n in nombres[:3]) + "]"
        self.error("names= con 3 nombres y JointCommand[4]", poner.sub(lambda _: tres, con_set, 1),
                   "error-names-cuantos")
        self.error("un nombre con espacio", self.b["names-espacio"].texto, "error-names-espacio")
        self.error("JointState[5454]", self.b["jointstate-5454"].texto, "error-jointstate-5454")
        # El registro que no cabe (sección 8): el nodo, el topic y el tipo salen del propio error.
        texto = self.b["error-registro"].texto
        m = re.search(r"Publisher en '([^']+)'.*el nombre del nodo, (\d+) bytes; el esquema de (\w+)", texto)
        if self.reporta("el error del registro dice topic, tamaño del nombre y tipo", m is not None, salida=texto):
            topic, largo, tipo = m.groups()
            # El total depende de cuántos dígitos tiene el pid (la línea de registro lleva pid=): se enmascara en
            # los dos lados, y aparte se revisa que el número real sí pase el tope de un datagrama.
            medidas: list[int] = []
            mide = re.compile(r"mide (\d+) bytes y en un datagrama caben (\d+)")

            def sin_total(texto: str) -> str:
                for total, tope in mide.findall(texto):
                    medidas.append(int(total) - int(tope))
                return mide.sub(r"mide N bytes y en un datagrama caben \2", texto)
            self.error(f"un nombre de nodo de {largo} caracteres",
                       f"from agmen import Node\nfrom agmen.msgs import {tipo}\n\n"
                       f"nodo = Node('n' * {largo})\nnodo.publisher({tipo}[4], {topic!r})\n", "error-registro",
                       sin_total)
            self.reporta("... y el registro que dice medir pasa el tope de un datagrama",
                         len(medidas) == 2 and all(x > 0 for x in medidas),
                         f"  diferencias (medida - tope), capítulo y real: {medidas}")


def run_articulaciones() -> bool:
    """Capítulo 19 (RFC 0013 §3.4): JointState[N], JointCommand[N], [[joints]] y names=."""
    import shutil
    import tempfile

    work = Path(tempfile.mkdtemp(prefix="agmen-cap19-"))
    t0 = time.monotonic()
    try:
        try:
            cap = Cap19(work)
        except (OSError, ValueError) as e:
            print(f"FALLA capítulo 19: no pude leer los bloques del capítulo: {e}")
            return False
        faltantes = [n for n in ("robot.toml", "simulador.py", "politica.py", "salida-run", "salida-orden",
                                 "salida-sin-lista", "salida-require_names", "salida-robot_error",
                                 "salida-topic-info", "salida-topic-list", "nan-por-defecto",
                                 "comando-por-defecto", "names-set", "error-names-set", "error-names-vacia",
                                 "error-names-cuantos", "names-espacio", "error-names-espacio", "jointstate-5454",
                                 "error-jointstate-5454", "error-registro") if n not in cap.b]
        if faltantes:
            print(f"FALLA capítulo 19: faltan las marcas <!-- tutorial_check: ... --> de: {', '.join(faltantes)}")
            return False
        if shutil.which("python", path=cap.env["PATH"]) is None:
            print("FALLA capítulo 19: el robot.toml del capítulo corre 'python simulador.py' y no hay ningún "
                  "'python' en el PATH. Instala Python con ese nombre (o un entorno virtual) y vuelve a correr")
            return False
        cap.fragmentos()
        cap.robot()
        print(f"     capítulo 19: {time.monotonic() - t0:.1f} s en total")
        return cap.ok
    finally:
        shutil.rmtree(work, ignore_errors=True)


class Cap20(Capitulo):
    """Marcos. El robot es una copia de examples/tutorial y examples/sim: las rutas que salen son las del capítulo."""

    ROBOT, MIO = "examples/tutorial/robot_marcos.toml", "examples/tutorial/mi_robot.toml"

    def __init__(self, work: Path) -> None:
        super().__init__(20, CAP20, work)
        for d in ("tutorial", "sim"):
            shutil.copytree(ROOT / "examples" / d, work / "examples" / d,
                            ignore=shutil.ignore_patterns("__pycache__", "grabaciones"))
        self.robot = (work / self.ROBOT).read_text(encoding="utf-8")

    def lista(self, que: str, bloque: str, texto: str, codigo: int = 0, archivo: str = MIO, avisos: int | None = None):
        """`agmen frame list ARCHIVO` con ese texto: sale el bloque, con ese código y (si se da) ese número de avisos."""
        (self.work / archivo).write_text(texto, encoding="utf-8")
        r, parcial = correr([sys.executable, "-m", "agmen", "frame", "list", archivo], 60, cwd=self.work, env=self.env)
        if r is None:
            self.reporta(f"{que}: agmen frame list se colgó (más de 60 s); lo maté", False, salida=parcial)
            return
        salida = r.stderr + r.stdout          # como en la terminal: los avisos salen antes que el árbol
        self.compara(que, self.b[bloque], salida)
        if r.returncode != codigo:
            self.reporta(f"{que}: el código", False, f"  salió con {r.returncode} y debía ser {codigo}")
        n = sum(t.startswith("⚠") for t in salida.splitlines())
        if avisos is not None and n != avisos:
            self.reporta(f"{que}: los avisos", False, f"  salieron {n} y debían ser {avisos}", salida)

    def con(self, bloque: str) -> str:
        return f"{self.robot.rstrip()}\n\n{self.b[bloque].texto}"

    def codigo(self) -> None:
        nodo = (ROOT / "examples" / "tutorial" / "odometria.py").read_text(encoding="utf-8")
        self.reporta("el odometria.py del capítulo es examples/tutorial/odometria.py", self.b["odometria.py"].texto == nodo,
                     "  no son iguales: copia uno en el otro")

    def sin_mujoco(self) -> None:
        self.lista("sin el paquete mujoco, el error dice cómo instalarlo (sección 5)", "salida-sin-mujoco", self.robot, 2,
                   self.ROBOT)

    def arboles(self) -> None:
        self.lista("agmen frame list (sección 1)", "salida-list", self.robot, archivo=self.ROBOT, avisos=1)
        self.lista("un marco fijo (sección 2)", "salida-lidar", self.con("frame-lidar"))
        i = self.robot.index("[[joints]]")
        self.lista("sin [[joints]] (sección 4)", "salida-sin-joints", self.robot[:i], avisos=2)
        self.lista("un modelo que no existe (sección 5)", "salida-no_existe",
                   self.robot.replace("../sim/robot.xml", "no_existe.xml"), 2)
        self.lista("la rueda loca con topic: sin avisos (sección 6.1)", "salida-loca-topic", self.con("frame-loca-topic"),
                   avisos=0)
        fija = self.con("frame-loca-fija")
        self.lista("la rueda loca fija a propósito: sin avisos (sección 6.1)", "salida-loca-fija", fija, avisos=0)
        sin_giro = re.sub(r"^rpy_deg = \[0, 0, 0\].*\n", "", fija, flags=re.M)
        self.lista("la misma sin rpy_deg: un aviso (sección 6.1)", "salida-loca-incompleta", sin_giro, avisos=1)
        self.lista("la rueda loca sin topic ni override (sección 6.1)", "salida-loca-error",
                   re.sub(r"^(xyz = \[-0\.07|override = true).*\n", "", sin_giro, flags=re.M), 2)
        i = self.robot.index('[[frame]]\nname = "robot"')
        self.lista("sin el [[frame]] de robot (sección 6.2)", "salida-libre",
                   self.robot[:i] + self.robot[self.robot.index("[[topic]]", i):], avisos=2)
        self.dos_ejes()
        camara = self.con("frame-camara")
        self.lista("la cámara movida con override (sección 6.4)", "salida-camara", camara, avisos=1)
        self.lista("la misma sin override (sección 6.4)", "salida-camara-error",
                   re.sub(r"^override = true.*\n", "", camara, flags=re.M), 2)
        self.lista("frame en el topic que mueve al robot (sección 8)", "salida-odom-frame",
                   self.robot + '\n[[topic]]\nname = "/odom"\ntype = "Odometry"\nframe = "robot"\n', 2)

    def dos_ejes(self) -> None:
        """Sección 6.3: una copia del modelo con otra articulación en rueda_izq, como la describe el capítulo."""
        sim = self.work / "examples" / "sim"
        modelo, n = re.subn(r'(\n *)(<joint name="rueda_izq"[^>]*/>)',
                            r'\1\2\1<joint name="rueda_izq_2" axis="1 0 0" pos="0 0 0.02"/>',
                            (sim / "robot.xml").read_text(encoding="utf-8"))
        if n != 1:
            self.reporta("examples/sim/robot.xml ya no tiene la articulación rueda_izq que usa la sección 6.3", False)
            return
        (sim / "dos_ejes.xml").write_text(modelo, encoding="utf-8")
        texto = self.robot.replace("robot.xml\"", "dos_ejes.xml\"") + (
            '\n[[frame]]\nname = "rueda_izq"\nparent = "robot"\nxyz = [0.04, 0.09, 0]\njoint = "rueda_izq"\n'
            'axis = [0, 1, 0]\noverride = true\n')
        self.lista("dos articulaciones en un cuerpo: el aviso (sección 6.3)", "salida-dos-ejes", texto)
        self.lista("... y los [[frame]] para copiar (sección 6.3)", "salida-dos-ejes-tablas", texto)

    def pregunta(self, env: dict, vistos: dict, clave: str, args: list[str], codigo: int = 0) -> None:
        """Un comando `agmen frame …` con algo corriendo: guarda lo que salió, para compararlo después."""
        r, parcial = correr([sys.executable, "-m", "agmen", "frame", *args], 40, cwd=self.work, env=env)
        vistos[clave] = (f"(agmen frame {' '.join(args)} se colgó más de 40 s)\n{parcial}" if r is None else
                         r.stderr + r.stdout + ("" if r.returncode == codigo else f"\n(salió con {r.returncode} y debía ser "
                                                                                  f"{codigo})\n"))
        if r is not None and r.returncode != codigo:
            self.reporta(f"agmen frame {' '.join(args)}: el código", False, f"  salió con {r.returncode}", vistos[clave])

    def en_vivo(self) -> None:
        vistos: dict[str, str] = {}

        # 1. El árbol sin robot (sección 7), y sin nadie en /odom (sección 3)
        def sin_odom(env: dict) -> None:
            self.pregunta(env, vistos, "salida-echo-count", ["echo", "robot", "odom", "--count", "3"], 1)

        (self.work / self.ROBOT).write_text(self.robot, encoding="utf-8")
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        esperado = self.b["salida-publish"]
        salida = self.agmen_vivo(["frame", "publish", self.ROBOT], self.work, env, lambda s: not faltan(esperado, s), 20,
                                 sin_odom)
        self.compara("agmen frame publish (sección 7)", esperado, salida)
        eco = vistos.get("salida-echo-count", "")
        self.compara("agmen frame echo sin nadie en /odom (sección 3)", self.b["salida-echo-no_data"], eco)
        self.compara("... y con --count sale con 1 y dice por qué (sección 3)", self.b["salida-echo-count"], eco)

        # 2. El robot en MuJoCo con su /odom, grabando (secciones 3, 7 y 11)
        def con_robot(env: dict) -> None:
            rueda = self.b["salida-echo-rueda"]          # (sin --count no termina solo: hasta que salga, y Ctrl+C)
            vistos["salida-echo-rueda"] = self.agmen_vivo(["frame", "echo", "rueda_izq", "odom"], self.work, env,
                                                          lambda s: not faltan(rueda, s), 15)
            self.pregunta(env, vistos, "salida-echo", ["echo", "robot", "odom", "--max-hz", "2", "--count", "3"])
            self.pregunta(env, vistos, "salida-echo-camara", ["echo", "camara_optical", "odom", "--max-hz", "2", "--count", "1"])
            self.pregunta(env, vistos, "salida-list-vivo", ["list"])

        (self.work / self.ROBOT).write_text(self.con("nodo-odometria"), encoding="utf-8")
        esperado = self.b["salida-run"]
        salida = self.agmen_run(self.work, lambda s: not faltan(esperado, s), 40, con_robot, self.ROBOT, ("--sim", "--record"))
        self.compara("agmen run --sim con odometria.py (sección 3)", esperado, salida)
        for clave, que in (("salida-echo", "agmen frame echo robot odom (sección 3)"),
                           ("salida-echo-camara", "agmen frame echo camara_optical odom (sección 3)"),
                           ("salida-echo-rueda", "agmen frame echo rueda_izq odom: nadie publica las ruedas (sección 4)"),
                           ("salida-list-vivo", "agmen frame list con el robot corriendo (sección 7)")):
            self.compara(que, self.b[clave], vistos.get(clave, ""))

        # 3. Reproducir esa grabación, y con las ruedas en otro orden (sección 11)
        grabadas = sorted((self.work / "examples" / "tutorial" / "grabaciones").glob("*.mcap"))
        if not self.reporta("agmen run --record dejó la grabación en examples/tutorial/grabaciones", len(grabadas) == 1,
                            f"  hay {len(grabadas)}", salida):
            return
        mcap = grabadas[0].relative_to(self.work).as_posix()

        def sin_camara(texto: str) -> str:   # donde MuJoCo sí puede dibujar, /camara también está en la grabación
            texto = texto.replace(".mcap (/camara, ", ".mcap (").replace("--play-topic /camara ", "")
            aviso = "[hub] ⚠ 'agmen run' publica '/camara', que no está declarado en robot.toml."   # si alcanza a salir
            return "\n".join(x for x in texto.split("\n") if x.partition("│ ")[2].strip() != aviso)

        esperado = self.b["salida-play"]
        salida = sin_camara(self.agmen_run(self.work, lambda s: not faltan(esperado, sin_camara(s)), 30, None, self.ROBOT,
                                           ("--play", mcap, "--skip", "odometria")))
        self.compara("agmen run --play --skip odometria (sección 11)", esperado, salida)
        orden = "examples/tutorial/robot_orden.toml"
        (self.work / orden).write_text(self.con("nodo-odometria").replace('["rueda_izq", "rueda_der"]',
                                                                          '["rueda_der", "rueda_izq"]'), encoding="utf-8")
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        r, parcial = correr([sys.executable, "-m", "agmen", "run", orden, "--play", mcap, "--skip", "odometria"], 60, cwd=self.work,
                            env=env)
        self.compara("reproducir con las ruedas en otro orden: no arranca (sección 11)", self.b["salida-orden"],
                     sin_camara(parcial if r is None else r.stdout + r.stderr))
        if r is None or r.returncode == 0:
            self.reporta("... y sale con un error", False, "  se colgó" if r is None else "  salió con 0")


def run_marcos() -> bool:
    """Capítulo 20 (RFC 0013 §3.6 y §3.7): [[frame]], [robot] model, agmen frame y /frames."""
    import importlib.util
    import tempfile

    work = Path(tempfile.mkdtemp(prefix="agmen-cap20-"))
    t0 = time.monotonic()
    try:
        try:
            cap = Cap20(work)
        except (OSError, ValueError) as e:
            print(f"FALLA capítulo 20: no pude leer los bloques del capítulo: {e}")
            return False
        usadas = set(re.findall(r'"((?:salida|frame|nodo)-[\w-]+|odometria\.py)"',
                                Path(__file__).read_text(encoding="utf-8").split("class Cap20", 1)[1]))
        if usadas != set(cap.b):
            print(f"FALLA capítulo 20: las marcas <!-- tutorial_check: ... --> no son las que se revisan. Faltan: "
                  f"{', '.join(sorted(usadas - set(cap.b))) or 'ninguna'}. De más: "
                  f"{', '.join(sorted(set(cap.b) - usadas)) or 'ninguna'}")
            return False
        cap.codigo()
        if importlib.util.find_spec("mujoco") is None:
            cap.sin_mujoco()
            # El CI siempre lo instala: ahí, que falte es un error, no una prueba que se salta sin que nadie lo vea.
            falta = bool(os.environ.get("CI"))
            print(f"{'FALLA' if falta else 'SALTA'} capítulo 20: lo demás necesita MuJoCo (pip install mujoco)")
            return cap.ok and not falta
        if shutil.which("python", path=cap.env["PATH"]) is None:
            print("FALLA capítulo 20: robot_marcos.toml corre 'python ../sim/mundo.py' y no hay ningún 'python' en el PATH")
            return False
        cap.arboles()
        cap.en_vivo()
        print(f"     capítulo 20: {time.monotonic() - t0:.1f} s en total")
        return cap.ok
    finally:
        shutil.rmtree(work, ignore_errors=True)


CAP21 = ROOT / "docs" / "tutorial" / "21-mensajes-grandes.md"


# Como si NumPy no estuviera instalado: importarlo da ImportError, también dentro de agmen.
SIN_NUMPY = 'import sys\nsys.modules["numpy"] = None\n'
ORDENES = ("orden-hub", "orden-echo", "orden-sensor")      # las terminales de la sección 10
PASAR_A_OTRA_TERMINAL_S = 6.0


class Cap21(Capitulo):
    """Mensajes grandes (RFC 0013 §3.5 y §5.3). Los fragmentos corren con el Python de esta prueba (con NumPy, como
    dice el capítulo, y los de "Sin NumPy", sin él); el inspector y el aviso de red lenta salen de las mismas funciones que usa el panel; los
    comandos de la sección 10 se leen del capítulo y corren tal cual, en su orden, con un hub propio."""

    def __init__(self, work: Path) -> None:
        super().__init__(21, CAP21, work)

    def fragmentos(self) -> None:
        self.impresos("el láser con NumPy (sección 1)", self.b["laser-numpy"])
        self.impresos("el láser sin NumPy (sección 1)", self.b["laser-sin-numpy"], SIN_NUMPY)
        self.impresos("frenar con un mensaje recibido (sección 1)", self.b["comparar-inf"])
        self.impresos("frenar con un mensaje recibido, sin NumPy (sección 1)", self.b["comparar-sin-numpy"], SIN_NUMPY)
        self.impresos("la nube (sección 2)", self.b["nube"])
        self.impresos("el mapa de ocupación (sección 3)", self.b["mapa"])
        self.impresos("la trayectoria y check() (sección 4)", self.b["trayectoria"])
        for nombre in ("error-ma", "error-timestamp", "error-tamano", "error-forma", "error-joints"):
            self.error(f"{nombre} (sección 5)", self.b[nombre].texto, f"{nombre}-texto")
        r = self.python("el inspector del láser (sección 7)", self.b["resumen-laser-codigo"].texto)
        if r is not None:
            self.identico("el inspector del láser, completo (sección 7)", self.b["resumen-laser"], r.stdout + r.stderr)
        r = self.python("el aviso de red lenta (sección 9)", self.b["aviso-lento-codigo"].texto)
        if r is not None:
            self.identico("el aviso de red lenta, completo (sección 9)", self.b["aviso-lento"], r.stdout + r.stderr)

    def echo(self) -> None:
        """Los comandos de la sección 10, leídos del capítulo: cada uno en su terminal, en el orden en que aparecen, y con
        el tiempo que tarda una persona en pasar a la siguiente (más de lo que publica el sensor: si el capítulo lo pusiera
        antes que el eco, el eco se quedaría esperando, y aquí se ve). Lo único que se agrega es un puerto libre para el
        hub: --listen, porque `agmen hub` no lee AGMEN_HUB."""
        hub = f"127.0.0.1:{puerto_libre()}"
        env = {**self.env, "AGMEN_HUB": hub}
        abiertas: dict[str, subprocess.Popen] = {}
        try:
            for nombre in sorted(ORDENES, key=lambda n: self.b[n].linea):
                comandos = [t.split("#", 1)[0].split() for _, t in self.b[nombre].numeradas()]
                comandos = [c for c in comandos if c]
                programa = {"agmen": [sys.executable, "-m", "agmen"], "python": [sys.executable]}
                if len(comandos) != 1 or comandos[0][0] not in programa or not set("&|;<>").isdisjoint("".join(comandos[0])):
                    self.reporta(f"{nombre}: un solo comando de agmen o de python, que sirva igual en Windows y en Linux",
                                 False, salida=self.b[nombre].texto)
                    return
                if abiertas:
                    try:
                        list(abiertas.values())[-1].wait(timeout=PASAR_A_OTRA_TERMINAL_S)
                    except subprocess.TimeoutExpired:
                        pass
                abiertas[nombre] = subprocess.Popen([*programa[comandos[0][0]], *comandos[0][1:],
                                                     *(["--listen", hub] if nombre == "orden-hub" else [])], cwd=ROOT, env=env,
                                                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                                    stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                                    errors="replace", start_new_session=True)
            sensor, termino = esperar(abiertas["orden-sensor"], 60)
            if not self.reporta("el sensor de mentira publica y termina (sección 10)",
                                termino and abiertas["orden-sensor"].returncode == 0, salida=sensor):
                return
            salida, termino = esperar(abiertas["orden-echo"], 10)
            if self.reporta("en ese orden, agmen topic echo recibe un mensaje y termina (sección 10)",
                            termino and abiertas["orden-echo"].returncode == 0, salida=salida):
                # (el eco puede perderse el primer mensaje en una computadora lenta: los números de ranges cambian, su total no)
                numeros = lambda t: re.sub(r"[\d.]+(?=, )", "#", t) if "ranges:" in t else t          # noqa: E731
                b = self.b["echo-laser"]
                self.compara("agmen topic echo /laser (sección 10)",
                             Bloque(b.nombre, b.linea, [numeros(t) for t in b.lineas]),
                             "\n".join(map(numeros, salida.splitlines())))
            self.reporta("el hub sigue corriendo al final (sección 10)", abiertas["orden-hub"].poll() is None)
        finally:
            for proc in abiertas.values():
                if proc.poll() is None:
                    matar_arbol(proc)
                if proc.stdout is not None:
                    proc.stdout.close()

    def python_sin_numpy_listo(self) -> bool:
        """El capítulo necesita NumPy en el Python que corre la prueba (lo dice al principio y en la sección 1)."""
        return importlib.util.find_spec("numpy") is not None


def run_grandes() -> bool:
    """Capítulo 21 (RFC 0013 §3.5 y §5.3): mensajes grandes, sus errores, el inspector y el aviso de red lenta."""
    import shutil
    import tempfile

    work = Path(tempfile.mkdtemp(prefix="agmen-cap21-"))
    t0 = time.monotonic()
    try:
        try:
            cap = Cap21(work)
        except (OSError, ValueError) as e:
            print(f"FALLA capítulo 21: no pude leer los bloques del capítulo: {e}")
            return False
        faltantes = [n for n in ("laser-numpy", "laser-sin-numpy", "comparar-inf", "comparar-sin-numpy", "nube", "mapa", "trayectoria", "error-ma",
                                 "error-ma-texto", "error-timestamp", "error-timestamp-texto", "error-tamano",
                                 "error-tamano-texto", "error-forma", "error-forma-texto", "error-joints",
                                 "error-joints-texto", "resumen-laser-codigo", "resumen-laser",
                                 "aviso-lento-codigo", "aviso-lento", *ORDENES, "echo-laser") if n not in cap.b]
        if faltantes:
            print(f"FALLA capítulo 21: faltan las marcas <!-- tutorial_check: ... --> de: {', '.join(faltantes)}")
            return False
        if not cap.python_sin_numpy_listo():
            print("FALLA capítulo 21: los fragmentos usan NumPy y el Python de esta prueba no lo tiene. Instálalo "
                  "con 'pip install numpy' y vuelve a correr")
            return False
        cap.fragmentos()
        cap.echo()
        print(f"     capítulo 21: {time.monotonic() - t0:.1f} s en total")
        return cap.ok
    finally:
        shutil.rmtree(work, ignore_errors=True)


class Cap22(Capitulo):
    """Consultar los marcos. Corre los comandos del capítulo, en su orden: los toma de sus bloques bash. Lo que cambia en
    cada corrida (horas, edades, cuentas) se tapa con tapa(); lo demás se compara entero."""

    ROBOT = "examples/tutorial/robot_consulta.toml"
    COMANDOS = (                                          # todos los bloques bash del capítulo, en su orden
        f"agmen run {ROBOT}",
        "python convertir.py",
        "python caja_lenta.py",
        f"agmen run {ROBOT} --sim",
        "python examples/tutorial/preguntas.py",
        f"agmen run {ROBOT}",
        "cmake -S . -B build -DCMAKE_BUILD_TYPE=Release\ncmake --build build --config Release --parallel",
        "./build/donde_caja",
        f"agmen run {ROBOT} --record",
        "python caja_grabada.py examples/tutorial/grabaciones/agmen-FECHA_HORA.mcap",
        f"agmen run {ROBOT} --sim",
        "AGMEN_CLOCK=sim python examples/tutorial/preguntas.py",
        f"agmen run {ROBOT} --play examples/tutorial/grabaciones/agmen-FECHA_HORA.mcap"
        " --skip odometria --skip vision --skip seguir",
        f"agmen run {ROBOT}",
        "python examples/tutorial/donde_etiqueta.py",
        "python examples/tutorial/etiquetas.py",
    )
    _TAPAS = (
        (r"\bt = \d+\.\d+ s", "t = T s"),
        (r"\bes de \d+\.\d+ s", "es de T s"),
        (r"\(llega a [\d.]+ Hz\)", "(llega a H Hz)"),
        (r"\bcalló [\d.]+ s", "calló T s"),
        (r"(¿dónde está el robot\?\n  sí: x = )\d+\.\d{3} m", r"\1X m"),
        (r"(con LATEST: x = |robot de ahora: x = )\d+\.\d{3} m", r"\1X m"),
        (r"entregados \d+ de \d+ · ", "entregados N de M · "),
        (r"\bcorrió \d+ veces", "corrió N veces"),
        (r"\bde hace \d+\.\d s$", "de hace E s"),
        (r"(?m)^\d+ mensajes con pose", "N mensajes con pose"),
        # (qué motivos salen al arrancar cambia; que sean de verdad motivos de arranque, no)
        (r"\{(('(NO_TREE|NO_DATA|NOT_YET|TOO_OLD|QUEUE_FULL)': \d+)(, |(?=\})))*\}", "{…}"),
    )

    def __init__(self, work: Path) -> None:
        super().__init__(22, CAP22, work)
        for d in ("tutorial", "sim"):
            shutil.copytree(ROOT / "examples" / d, work / "examples" / d,
                            ignore=shutil.ignore_patterns("__pycache__", "grabaciones"))
        self.usados: set[str] = set()

    def bloque(self, nombre: str) -> Bloque:
        self.usados.add(nombre)
        if nombre not in self.b:
            raise ValueError(f"{self.rel}: falta la marca <!-- tutorial_check: {nombre} -->")
        return self.b[nombre]

    def tapa(self, texto: str) -> str:
        for patron, cambio in self._TAPAS:
            texto = re.sub(patron, cambio, texto, flags=re.M)
        return "\n".join(re.sub(r"\s+│ ", " │ ", t.rstrip()) for t in texto.strip().splitlines())

    @staticmethod
    def raros(texto: str) -> list[str]:
        """Los números que tapa() quita y no pueden ser. Las mismas reglas para el bloque del capítulo y lo que salió."""
        malos: list[str] = []

        def debe(ok: bool, que: str) -> None:
            if not ok:
                malos.append(que)

        def numeros(patron: str) -> list[tuple[float, ...]]:
            return [tuple(float(x) for x in m.groups()) for m in re.finditer(patron, texto, re.M)]

        def suma(motivos: str) -> int:
            return sum(int(n) for n in re.findall(r"': (\d+)", motivos))

        for (x,) in numeros(r"con LATEST: x = (\d+\.\d{3}) m"):
            debe(10.0 < x <= 10.05, f"LATEST da {x}, y se pasa por lo que avanza el robot: entre 10.000 y 10.050")
        lejos = [x for (x,) in numeros(r"robot de ahora: x = (\d+\.\d{3}) m")]
        debe(all(0 < x < 10 for x in lejos) and all(0.05 <= a - b <= 0.2 for a, b in zip(lejos, lejos[1:])),
             f"la caja está a {lejos} del robot, y debe bajar unos 0.1 m en cada línea, desde menos de 10")
        for (x,) in numeros(r"¿dónde está el robot\?\n  sí: x = (\d+\.\d{3}) m"):
            debe(0 < x < 5, f"el robot lleva segundos avanzando a 0.1 m/s, y está en x = {x}")
        for pedido, ultimo in numeros(r"NOT_YET: .*pediste t = (\d+\.\d+) s .* es de (\d+\.\d+) s"):
            debe(0 < pedido - ultimo < 1, f"NOT_YET pide {pedido} y lo último es de {ultimo}: debe ser un poco antes")
        for pedido, primero in numeros(r"TOO_OLD: pediste t = (\d+\.\d+) s .* es de (\d+\.\d+) s"):
            debe(0 < primero - pedido < 10, f"TOO_OLD pide {pedido} y lo primero es de {primero}: debe ser un poco después")
        for (hz,) in numeros(r"llega a ([\d.]+) Hz"):
            debe(10 <= hz <= 30, f"/odom llega a 20 Hz, y dice {hz}")
        for (s,) in numeros(r"calló ([\d.]+) s"):
            debe(3 < s < 15, f"/odom calló unos 5 s, y dice {s}")
        for (n,) in numeros(r"corrió (\d+) veces"):
            debe(150 <= n <= 205, f"el control corre 50 veces por segundo, 4 s, y dice {n:.0f}")
        edades = [e for (e,) in numeros(r"etiqueta_7 en odom: .* de hace (\d+\.\d) s$")]
        if edades:
            crece = [e for e in edades if e > 0.4]          # (sin detector: de segundo en segundo, hasta que se olvida)
            debe(edades[0] <= 0.4 and bool(crece) and edades[-len(crece):] == crece and crece[0] <= 1.4
                 and 8.5 <= crece[-1] <= 10.3 and all(0.7 <= b - a <= 1.3 for a, b in zip(crece, crece[1:])),
                 f"las edades de la etiqueta son {edades}: con detector, 0.1 o 0.2 s; sin él, crecen 1 s por línea hasta casi 10")
        for n, motivos in re.findall(r"(?m)^(\d+) mensajes con pose\. Sin pose: (\{.*\})", texto):
            debe(50 <= int(n) <= 1000 and suma(motivos) <= 40, f"{n} mensajes con pose y {suma(motivos)} sin ella, en unos 10 s")
        imu = re.findall(r"entregados (\d+) de (\d+) · tirados (\{.*\})", texto)
        for n, de, motivos in imu:          # (los que faltan están en la cola: caben 8, y alguno que va llegando)
            debe(int(n) > 0 and 0 <= int(de) - int(n) - suma(motivos) <= 12, f"entregados {n} de {de}, y tirados {motivos}")
        debe(all(150 <= int(b[1]) - int(a[1]) <= 250 for a, b in zip(imu, imu[1:])), "la IMU manda unos 200 cada 2 s")
        debe(len({motivos for _, _, motivos in imu[1:]}) <= 1, "lo que se tira es del arranque: ya no debe subir")
        return malos

    def rangos(self, nombre: str, salida: str) -> str:
        """Lo raro del bloque del capítulo y de lo que salió, para decirlo ("" si nada)."""
        b = self.bloque(nombre)
        return "\n".join([*(f"  {self.rel}:{b.linea} el bloque '{nombre}': {m}" for m in self.raros(b.texto)),
                          *(f"  en la salida real: {m}" for m in self.raros(salida))])

    def igual(self, que: str, nombre: str, salida: str) -> None:
        """La salida entera es el bloque, línea por línea."""
        igual, raro = self.tapa(self.bloque(nombre).texto) == self.tapa(salida), self.rangos(nombre, salida)
        self.reporta(que, igual and not raro,
                     raro if igual else f"  {self.rel}:{self.b[nombre].linea} el bloque '{nombre}' no es lo que salió", salida)

    def mismas(self, que: str, nombre: str, patron: str, salida: str, minimo: int = 1) -> None:
        """Las líneas de la salida con ese patrón (las que se repiten mientras corre) son, todas, las del bloque. En el
        bloque no puede haber otras, salvo las de agmen (que revisa compara)."""
        bloque = [t for t in self.bloque(nombre).lineas if t.strip() and not t.startswith("agmen ")]
        reales = [t for t in salida.splitlines() if re.search(patron, t)]
        ok = bool(bloque) and len(reales) >= minimo and {self.tapa(t) for t in bloque} == {self.tapa(t) for t in reales}
        raro = self.rangos(nombre, "\n".join(reales))
        self.reporta(que, ok and not raro,
                     raro if ok else f"  {self.rel}:{self.b[nombre].linea} el bloque '{nombre}': sus líneas con «{patron}» no son "
                                     f"las que salieron ({len(reales)}, y debían ser {minimo} o más)", salida)

    def python(self, que: str, comando: str, env: dict, tope: float = 40) -> str:
        """`python ARCHIVO ARGS` del capítulo: su stdout. (Los avisos van en stderr: salen si algo falla.)"""
        r, parcial = correr([sys.executable, *comando.split()[1:]], tope, cwd=self.work, env=env)
        if r is None or r.returncode != 0:
            self.reporta(f"{que}: {comando}", False, "  se colgó" if r is None else f"  salió con {r.returncode}",
                         parcial if r is None else r.stdout + r.stderr)
            return parcial if r is None else r.stdout
        return r.stdout

    def corre_robot(self, comando: str, listo, tope: float, mientras=None) -> str:
        """`agmen run ARCHIVO ARGS`, tal como está en el capítulo."""
        archivo, *args = comando.split()[2:]
        return self.agmen_run(self.work, listo, tope, mientras, archivo, tuple(args))

    def codigo(self) -> bool:
        """Lo que no hay que correr: los comandos, los archivos copiados en el capítulo y los fragmentos."""
        texto = CAP22.read_text(encoding="utf-8")
        reales = tuple(m.rstrip("\n") for m in re.findall(r"^```bash\n(.*?)^```", texto, re.S | re.M))
        ok = self.reporta("los comandos del capítulo son los que se corren aquí, en el mismo orden", reales == self.COMANDOS,
                          "\n".join(f"  el {i + 1}: el capítulo dice {a!r}\n         y aquí {b!r}" for i, (a, b) in enumerate(
                              zip([*reales, *[None] * 20], [*self.COMANDOS, *[None] * 20])) if a != b))
        ejemplos = ROOT / "examples" / "tutorial"
        for nombre in ("donde_caja.py", "imu_en_odom.py", "seguir.py", "donde_caja.cpp", "etiquetas.py", "donde_etiqueta.py"):
            ok &= self.reporta(f"el {nombre} del capítulo es examples/tutorial/{nombre}",
                               self.bloque(nombre).texto == (ejemplos / nombre).read_text(encoding="utf-8"),
                               "  no son iguales: copia uno en el otro")
        for parte, nombre in (("parte-vision", "vision.py"), ("parte-instantes", "donde_caja.py")):
            junto = " ".join((ejemplos / nombre).read_text(encoding="utf-8").split())
            ok &= self.reporta(f"el fragmento '{parte}' está en {nombre}", " ".join(self.bloque(parte).texto.split()) in junto,
                               "  el archivo ya no lo tiene así")
        for nombre in ("convertir.py", "caja_lenta.py", "caja_grabada.py"):
            (self.work / nombre).write_text(self.bloque(nombre).texto, encoding="utf-8")
        return ok

    def hold(self) -> None:
        """Sección 9: el [[frame]] con hold_ms, en lugar del odom fijo."""
        toml = (self.work / self.ROBOT).read_text(encoding="utf-8")
        nuevo = toml.replace('[[frame]]\nname = "odom"\nparent = "map"\n', self.bloque("hold-toml").texto)
        archivo = "examples/tutorial/con_hold.toml"
        (self.work / archivo).write_text(nuevo, encoding="utf-8")
        r, parcial = correr([sys.executable, "-m", "agmen", "frame", "list", archivo], 60, cwd=self.work, env=self.env)
        salida = parcial if r is None else r.stderr + r.stdout
        self.reporta("un marco con hold_ms (sección 9)", nuevo != toml and r is not None and r.returncode == 0
                     and "/correccion" in salida, "  agmen frame list no lo aceptó, o no lo muestra", salida)

    def sin_simulacion(self) -> None:
        """Secciones 1 a 4: el robot corriendo, y en la otra terminal convertir.py y caja_lenta.py."""
        vistos: dict[str, str] = {}

        def otra_terminal(env: dict) -> None:
            vistos["convertir"] = self.python("sección 3", self.COMANDOS[1], env)
            vistos["lenta"] = self.python("sección 4", self.COMANDOS[2], env)
            sin_grupo = self.bloque("caja_lenta.py").texto.replace(", group=ia)", ")")
            (self.work / "sin_grupo.py").write_text(sin_grupo, encoding="utf-8")
            vistos["sin_grupo"] = self.python("sección 4, sin group", "python sin_grupo.py", env)

        salida = self.corre_robot(self.COMANDOS[0], lambda s: s.count("en odom: x = ") >= 3, 40, otra_terminal)
        b = self.bloque("ver-run")
        fijas = Bloque(b.nombre, b.linea, ["" if t.startswith("donde_caja") else t for t in b.lineas])
        self.compara("agmen run (sección 1)", fijas, salida)
        self.mismas("... la caja, siempre en x = 10.000 m de odom, y el robot se acerca (sección 1)", "ver-run",
                    "^donde_caja.* x = ", salida, 3)
        self.igual("convertir.py (sección 3)", "ver-convertir", vistos.get("convertir", ""))
        lenta, sin_grupo = vistos.get("lenta", ""), vistos.get("sin_grupo", "")
        self.mismas("caja_lenta.py (sección 4)", "ver-caja_lenta", ".", lenta, 4)
        a, b2 = (re.search(r"corrió (\d+) veces", t) for t in (lenta, sin_grupo))
        self.reporta("... con group= el control no se frena, y sin él sí (sección 4)",
                     bool(a and b2) and int(a.group(1)) > 3 * int(b2.group(1)), "", lenta + sin_grupo)

    def simulacion(self) -> None:
        """Sección 4: la IMU con @frames.on."""
        salida = self.corre_robot(self.COMANDOS[3], lambda s: s.count("aceleración en odom") >= 3, 60)
        self.mismas("imu_en_odom.py con --sim: lo que tira es del arranque (sección 4)", "ver-imu", "aceleración en odom", salida, 3)

        # Si /odom llega antes que la IMU no se tira nada, y eso cambia de una corrida a otra. Aquí se provoca: odometria.py
        # espera a que imu_en_odom ya haya tirado algo (sin /odom no caben más de 8). Lo que guarda es de antes que /odom.
        carpeta, archivo = (self.work / self.ROBOT).parent, "examples/tutorial/odometria_al_final.toml"
        ya, toml = carpeta / "ya", (self.work / self.ROBOT).read_text(encoding="utf-8")
        cambiado = toml.replace('"python odometria.py"', '"python odometria_al_final.py"')
        self.reporta("robot_consulta.toml corre odometria.py", cambiado != toml, "  esta prueba la retrasa, y ya no sabe cómo")
        (self.work / archivo).write_text(cambiado, encoding="utf-8")
        (carpeta / "odometria_al_final.py").write_text(
            "import pathlib, runpy, time\n"
            "aqui = pathlib.Path(__file__).parent\n"
            "while not (aqui / 'ya').exists():\n"
            "    time.sleep(0.02)\n"
            "runpy.run_path(str(aqui / 'odometria.py'), run_name='__main__')\n", encoding="utf-8")

        def listo(s: str) -> bool:
            if re.search(r"(?m)^imu_en_odom.*QUEUE_FULL: ", s):
                ya.touch()
            return "aceleración en odom" in s

        salida = self.corre_robot(self.COMANDOS[3].replace(self.ROBOT, archivo), listo, 60)
        self.mismas("... si /odom llega al final, tira los de antes y avisa (sección 4)", "ver-imu-aviso",
                    r"^imu_en_odom.*TOO_OLD: ", salida)
        cuentas = re.findall(r"(?m)^imu_en_odom.*tirados \{.*'TOO_OLD': (\d+)", salida)
        avisos = len(re.findall(r"(?m)^imu_en_odom.*TOO_OLD: ", salida))
        self.reporta("... una sola vez, y los cuenta (sección 4)", avisos == 1 and bool(cuentas) and 1 <= int(cuentas[0]) <= 12,
                     f"  {avisos} avisos; tirados por TOO_OLD: {cuentas or 'ninguno'}, y caben 8 (y alguno que va llegando)", salida)

    def compila(self) -> Path | None:
        """Sección 7: el proyecto del capítulo, con la carpeta de Agmen en su lugar (una ruta, en vez de una copia)."""
        if shutil.which("cmake") is None:
            falta = bool(os.environ.get("CI"))
            self.ok &= not falta
            print(f"{'FALLA' if falta else 'SALTA'} capítulo 22: la sección 7 necesita cmake")
            for nombre in ("CMakeLists.txt", "ver-cpp", "parte-etiqueta-pregunta", "parte-etiqueta-publica"):
                self.bloque(nombre)
            return None
        proyecto = self.work / "mi_robot"
        proyecto.mkdir()
        (proyecto / "donde_caja.cpp").write_text(self.bloque("donde_caja.cpp").texto, encoding="utf-8")
        cmake, n = re.subn(r"add_subdirectory\(agmen\)", lambda m: f'add_subdirectory("{ROOT.as_posix()}" agmen)',
                           self.bloque("CMakeLists.txt").texto)
        (proyecto / "CMakeLists.txt").write_text(cmake, encoding="utf-8")
        # La sección 10: donde_caja.cpp con cada fragmento en su lugar. Se compilan junto con él.
        antes, resto = self.bloque("donde_caja.cpp").texto.split("    int cuenta = 0;\n")
        despues = resto.split('    }, {.target = "odom"});\n')[1]
        pregunta = self.bloque("parte-etiqueta-pregunta").texto
        publica = (self.bloque("parte-etiqueta-publica").texto
                   + "    node.every(std::chrono::milliseconds(50), [&] { publica(node.now(), 2.0); });\n")
        for nombre, cuerpo in (("pregunta_etiqueta", pregunta), ("publica_etiqueta", publica)):
            (proyecto / f"{nombre}.cpp").write_text(antes + cuerpo + despues, encoding="utf-8")
            with (proyecto / "CMakeLists.txt").open("a", encoding="utf-8") as f:
                f.write(f"add_executable({nombre} {nombre}.cpp)\ntarget_link_libraries({nombre} PRIVATE agmen::frames)\n")
        for linea in self.COMANDOS[6].splitlines():
            r, parcial = correr([*linea.split(), *(["2"] if linea.endswith("--parallel") else [])], 900, cwd=proyecto,
                                env=self.env)
            if n != 1 or r is None or r.returncode != 0:
                self.reporta(f"donde_caja.cpp compila (sección 7): {linea}", False, "",
                             parcial if r is None else (r.stdout + r.stderr)[-4000:])
                return None
        exe = proyecto / "build" / ("Release/donde_caja.exe" if EXE else "donde_caja")
        if EXE and not exe.exists():                                    # (Ninja o NMake: sin la carpeta Release)
            exe = proyecto / "build" / "donde_caja.exe"
        self.reporta("donde_caja.cpp compila con el CMakeLists.txt del capítulo (sección 7)", exe.exists(), f"  no está {exe.name}")
        return exe if exe.exists() else None

    @contextlib.contextmanager
    def terminal(self, cmd: list[str], cwd: Path, env: dict):
        """Otra terminal con un comando que no termina solo: `dijo(patron, n, tope)` espera a que salga n veces y devuelve lo
        que ha salido. Al salir del with se detiene como Ctrl+C."""
        grupo = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {}
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", **grupo)
        lineas: list[str] = []
        lector = threading.Thread(target=lambda: lineas.extend(proc.stdout), daemon=True)
        lector.start()

        def dijo(patron: str, n: int = 1, tope: float = 20) -> str:
            fin = time.monotonic() + tope
            while time.monotonic() < fin and proc.poll() is None and len(re.findall(patron, "".join(lineas))) < n:
                time.sleep(0.05)
            return "".join(lineas)

        try:
            yield dijo
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                self.reporta(f"{Path(cmd[-1]).name} no se detuvo con Ctrl+C: lo maté", False)
            lector.join(5)

    def en_cpp(self, exe: Path, env: dict) -> str:
        """./build/donde_caja (o el de la etiqueta) hasta que diga tres veces dónde está, y Ctrl+C."""
        with self.terminal([str(exe)], exe.parent.parent, env) as dijo:
            return dijo("en odom", 3)

    def panel(self, nodo: str, accion: str) -> None:
        """El botón ■ o ▶ de un nodo en el panel."""
        peticion = urllib.request.Request(f"http://{self.http}/api/node/{nodo}/{accion}", data=b"", method="POST",
                                          headers={"X-Agmen": "1"})
        try:
            with urllib.request.urlopen(peticion, timeout=10) as r:
                r.read()
        except OSError as e:
            self.reporta(f"el panel: {accion} {nodo}", False, f"  {e}")

    def errores(self) -> None:
        """Secciones 5 a 7: preguntas.py sin robot y con él, el robot sin /odom, y donde_caja.cpp."""
        env = {**self.env, "AGMEN_HUB": f"127.0.0.1:{puerto_libre()}"}
        self.igual("preguntas.py sin robot (sección 5)", "ver-sin-robot", self.python("sección 5", self.COMANDOS[4], env))
        exe = self.exe = self.compila()                    # (antes de arrancar el robot: que no pase la primera caja)
        vistos: dict[str, str] = {}

        def otra_terminal(env: dict) -> None:
            vistos["preguntas"] = self.python("sección 5", self.COMANDOS[4], env)
            (self.work / "con_relojes.py").write_text(
                "import time\nfrom agmen import Node\nfrom agmen.frames import LATEST, Frames\n"
                "nodo = Node('con_relojes')\nframes = Frames(nodo)\n"
                "while not frames.lookup(source='robot', target='odom', at=LATEST):\n    time.sleep(0.05)\n"
                + self.bloque("parte-relojes").texto + "nodo.close()\n", encoding="utf-8")
            vistos["relojes"] = self.python("sección 9, r.clock_warning", "python con_relojes.py", env)
            self.panel("odometria", "stop")
            time.sleep(5)
            self.panel("odometria", "start")
            time.sleep(4)
            if exe is not None:
                vistos["cpp"] = self.en_cpp(exe, env)

        salida = self.corre_robot(self.COMANDOS[5], lambda s: "│ avanzo" in s, 40, otra_terminal)
        self.igual("preguntas.py con el robot corriendo (sección 5)", "ver-preguntas", vistos.get("preguntas", ""))
        self.reporta("r.clock_warning no dice nada en una sola computadora (sección 9)",
                     vistos.get("relojes", "").startswith("estoy en x = "), "", vistos.get("relojes", ""))
        desde = salida.find("agmen ", max(0, salida.find("panel web: stop") - 20))
        crudo = salida[desde:].split("deteniendo todos los nodos")[0]
        despues = self.tapa(crudo)
        b = self.bloque("ver-seguir")
        self.compara("■ y ▶ a odometria: el robot se detiene y vuelve a avanzar (sección 6)",
                     Bloque(b.nombre, b.linea, [self.tapa(t) for t in b.lineas]), despues)
        raro = self.rangos("ver-seguir", crudo)
        self.reporta("... unos 5 s después (sección 6)", not raro, raro, crudo)
        suyas = [[t for t in x.splitlines() if t.startswith("seguir │") and "■" not in t]
                 for x in (self.tapa(b.texto), despues)]
        self.reporta("... y seguir.py no dice nada más (sección 6)", suyas[0] == suyas[1], "", despues)
        if exe is not None:
            self.mismas("donde_caja en C++ (sección 7)", "ver-cpp", " x = ", vistos.get("cpp", ""), 3)

    def grabacion(self) -> None:
        """Secciones 8 y 9: grabar, preguntarle a la grabación, el otro reloj y reproducir."""
        salida = self.corre_robot(self.COMANDOS[8], lambda s: s.count("en odom: x = ") >= 4, 40)
        grabadas = sorted((self.work / "examples" / "tutorial" / "grabaciones").glob("*.mcap"))
        if not self.reporta("--record dejó la grabación en examples/tutorial/grabaciones (sección 8)", len(grabadas) == 1,
                            f"  hay {len(grabadas)}", salida):
            return
        con_nombre = [c.replace("agmen-FECHA_HORA.mcap", grabadas[0].name) for c in self.COMANDOS]
        self.igual("caja_grabada.py (sección 8)", "ver-grabada", self.python("sección 8", con_nombre[9], self.env))
        vistos: dict[str, str] = {}

        def otra_terminal(env: dict) -> None:
            vistos["otro"] = self.python("sección 9", self.COMANDOS[4], env)
            vistos["sim"] = self.python("sección 9", self.COMANDOS[11].split(" ", 1)[1], {**env, "AGMEN_CLOCK": "sim"})

        self.corre_robot(self.COMANDOS[10], lambda s: "│ avanzo" in s, 60, otra_terminal)
        self.igual("preguntas.py a mano, con --sim (sección 9)", "ver-otro-reloj", vistos.get("otro", ""))
        self.reporta("... y con AGMEN_CLOCK=sim sí contesta (sección 9)",
                     vistos.get("sim", "").startswith("¿dónde está el robot?\n  sí: x = "), "", vistos.get("sim", ""))
        salida = self.corre_robot(con_nombre[12], lambda s: s.count("en odom: x = ") >= 3, 40)
        self.mismas("agmen run --play: contesta lo mismo (sección 9)", "ver-run", "^donde_caja.* x = ", salida, 3)

    def relojes(self) -> None:
        """Sección 9: los dos avisos. Aquí no hay dos computadoras: al historial se le dice lo que midió agmen run y de dónde
        llega /odom, con los números del bloque, y se compara lo que avisa."""
        from agmen import msgs, wire
        from agmen.frames_buffer import LATEST, Buffer
        from agmen.relojes import Reloj

        medido, antes = self.bloque("ver-relojes").texto, self.bloque("ver-relojes-antes").texto
        m = re.search(r"va ([\d.]+) ms adelantado .*\(±([\d.]+) ms\)", medido)
        a = re.search(r"llega ([\d.]+) ms antes .* Viene de ([\d.]+):", antes)
        if not (m and a):
            self.reporta("los avisos de relojes (sección 9)", False, "  no encuentro sus números")
            return
        dif, err, adelanto = (round(float(x) * 1e6) for x in (*m.groups(), a[1]))
        self.reporta("... sus números son posibles, y el texto los repite igual (sección 9)", abs(dif - 30_000_000) <= 500_000
                     and err <= 1_000_000 and 0 <= dif - adelanto <= 5_000_000
                     and f"**`{m[1]} ms adelantado (±{m[2]} ms)`**" in CAP22.read_text(encoding="utf-8"),
                     "  el reloj iba 30 ms adelantado, y lo que tarda el mensaje se resta")
        arbol = msgs.FrameTree(robot="r", profile="real", version=1, joints=[], topics=[], frames=[
            msgs.Frame(name="odom", kind=msgs.FrameKind.FIXED),
            msgs.Frame(name="robot", parent="odom", kind=msgs.FrameKind.TOPIC, topic="/odom")])
        for que, clocks, bloque in (("medido por agmen run", {a[2]: Reloj("robot", dif, err)}, medido),
                                    ("antes de medir", {}, antes)):
            dicho: list[str] = []
            b, ya = Buffer(say=lambda _, texto, dicho=dicho: dicho.append(texto)), time.monotonic_ns()
            b.set_tree(arbol)
            b.lookup("robot", "odom", LATEST)               # (el historial escucha solo lo que se le pide)
            pared = time.time_ns()                          # llega ahora. Sin medida, la hora que trae es de más adelante
            b.add("/odom", pared + (0 if clocks else adelanto), wire.CLOCK_REAL, 1, msgs.Pose(), ya, ya, a[2], pared)
            b.set_clocks(clocks, ya)
            self.reporta(f"el aviso de relojes, {que} (sección 9)", [f"[pregunta] {t}" for t in dicho] == bloque.splitlines(),
                         f"  sale {dicho}")

    def etiqueta(self) -> None:
        """Sección 10: un marco que llega por /tf. Las tres terminales, en el orden del capítulo, y los fragmentos de C++."""
        vistos: dict[str, str] = {}
        dentro = [[sys.executable, *self.COMANDOS[i].split()[1:]] for i in (14, 15)]

        def otras_terminales(env: dict) -> None:
            with self.terminal(dentro[0], self.work, env) as pregunta:
                pregunta("UNKNOWN_FRAME: ")
                with self.terminal(dentro[1], self.work, env):
                    pregunta("en odom: x = ", 4)
                    if self.exe is not None:
                        vistos["cpp"] = self.en_cpp(self.exe.with_name(self.exe.name.replace("donde_caja", "pregunta_etiqueta")), env)
                vistos["pregunta"] = pregunta("hace más de 10 s", 1, 15)
                if self.exe is not None:                   # la etiqueta olvidada vuelve, ahora de un nodo en C++
                    publica = self.exe.with_name(self.exe.name.replace("donde_caja", "publica_etiqueta"))
                    with self.terminal([str(publica)], self.work, env):
                        antes = len(vistos["pregunta"])
                        cuantas = vistos["pregunta"].count("en odom: x = ")
                        vistos["vuelve"] = pregunta("en odom: x = ", cuantas + 2)[antes:]

        self.corre_robot(self.COMANDOS[13], lambda s: s.count("en odom: x = ") >= 1, 40, otras_terminales)

        def sin_repetir(texto: str) -> list[str]:
            lineas = self.tapa(texto).splitlines()
            return [t for i, t in enumerate(lineas) if (i == 0 or t != lineas[i - 1]) and not t.startswith("NO_TREE: ")]

        salida, b = vistos.get("pregunta", ""), self.bloque("ver-etiqueta")
        raro = self.rangos("ver-etiqueta", salida)
        igual = sin_repetir(b.texto) == sin_repetir(salida)
        self.reporta("donde_etiqueta.py, sin detector, con él y otra vez sin él (sección 10)", igual and not raro,
                     raro if igual else f"  {self.rel}:{b.linea} el bloque 'ver-etiqueta' no es lo que salió", salida)
        if self.exe is not None:
            suyas = [t for t in b.lineas if t.startswith("etiqueta_7 en odom: ")]
            cpp = [t for t in vistos.get("cpp", "").splitlines() if "en odom: " in t]
            self.reporta("la misma pregunta en C++ (sección 10)", len(cpp) >= 3 and {self.tapa(t) for t in cpp}
                         == {self.tapa(t) for t in suyas}, "", vistos.get("cpp", ""))
            self.reporta("el fragmento de C++ que publica: la etiqueta olvidada vuelve (sección 10)",
                         vistos.get("vuelve", "").count("etiqueta_7 en odom: x = ") >= 2, "", vistos.get("vuelve", ""))


def run_consultar() -> bool:
    """Capítulo 22 (RFC 0013 §3.8): agmen.frames, <agmen/frames.hpp> y @frames.on."""
    import importlib.util
    import tempfile

    work = Path(tempfile.mkdtemp(prefix="agmen-cap22-"))
    t0 = time.monotonic()
    try:
        cap = Cap22(work)
        cap.codigo()
        if importlib.util.find_spec("mujoco") is None:
            falta = bool(os.environ.get("CI"))
            print(f"{'FALLA' if falta else 'SALTA'} capítulo 22: lo demás necesita MuJoCo (pip install mujoco)")
            return cap.ok and not falta
        if shutil.which("python", path=cap.env["PATH"]) is None:
            print("FALLA capítulo 22: robot_consulta.toml corre 'python odometria.py' y no hay ningún 'python' en el PATH")
            return False
        cap.hold()
        cap.relojes()
        cap.sin_simulacion()
        cap.simulacion()
        cap.errores()
        cap.grabacion()
        cap.etiqueta()
        cap.reporta("cada bloque marcado se revisa", cap.usados == set(cap.b),
                    f"  sin revisar: {', '.join(sorted(set(cap.b) - cap.usados))}")
        print(f"     capítulo 22: {time.monotonic() - t0:.1f} s en total")
        return cap.ok
    except (OSError, ValueError) as e:
        print(f"FALLA capítulo 22: {e}")
        return False
    finally:
        shutil.rmtree(work, ignore_errors=True)


def _cap3():
    destino = f"127.0.0.1:{puerto_libre()}"
    return ([sys.executable, str(ROOT / "examples" / "tutorial" / "cerebro.py"), "40", "--destino", destino], 40,
            ("--escuchar", destino))


def main():
    sys.path.insert(0, str(ROOT / "python"))
    results = [
        run_case("capítulo 2: controlador C++ -> motor C++",
                 [str(BIN / f"tutorial_controlador{EXE}"), "100"], 100),
        # El capítulo 2 usa la dirección fija del ejemplo (127.0.0.1:7500: tutorial_controlador no deja
        # cambiarla); el 3, una libre (cerebro.py --destino y tutorial_motor --escuchar).
        run_case("capítulo 3: cerebro Python -> motor C++", *_cap3()),
        run_vision(),
        run_dataset(),
        run_articulaciones(),
        run_marcos(),
        run_grandes(),
        run_consultar(),
    ]
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
