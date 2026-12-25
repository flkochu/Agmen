"""Genera tests/vectors/ganancias.txt: AGMEN_JOINT_GAINS y las ganancias que da la biblioteca (RFC 0013 §5.1, B2).

    python tests/vectors/generar_ganancias.py > tests/vectors/ganancias.txt

Cada caso es una llamada: el valor de la variable de entorno, el topic, cuántas articulaciones y las ganancias del
driver; y lo que debe salir: los bits de los f32 de kp y kd y la línea que se dice, o el texto del error. Los textos
y los bits se escriben aquí a mano, no se leen de la implementación: así el archivo revisa a las dos, la de Python
(agmen.joints.gains, python/test_ganancias.py) y la de C++ (<agmen/gains.hpp>, tests/test_gains.cpp).
"""

import sys

T = "/patas/cmd"
MAL = ("la variable de entorno AGMEN_JOINT_GAINS está mal escrita: ",
       ". La pone agmen run en cada nodo que lanza: no la escribas a mano. Arreglo: quítala de tu entorno, o lanza el "
       "nodo con agmen run (con la misma versión de Agmen que usa el nodo)")
MISMAS = ". Para que el simulador y el robot usen las mismas, "
DECL = "(de [[joints]] en robot.toml)"
SOLO = "a este nodo no lo lanzó agmen run, que es quien le pasa las de [[joints]]"
SOLO_FIX = "lánzalo con agmen run y declara kp y kd en el [[joints]] de ese topic"
OTRO = f"ningún [[joints]] de este perfil de robot.toml tiene command = \"{T}\""
OTRO_FIX = "declara kp y kd en un [[joints]] con ese command"
CEROS = ("Agmen no pone ceros: kp = kd = 0 es par puro, y un robot de patas se cae")
ES = "Es un número ≥ 0 para todas las articulaciones o una lista con uno por articulación (2 en total)"

B20, B05, B01, B0, BMAX = "41a00000", "3f000000", "3dcccccd", "00000000", "7f7fffff"   # 20, 0.5, 0.1, 0, el máximo


def ok(label, env, n, kp, kd, kp_bits, kd_bits, line, topic=T):
    return ("ok", label, env, topic, n, kp, kd, kp_bits, kd_bits, line)


def error(label, env, n, kp, kd, text, topic=T):
    return ("error", label, env, topic, n, kp, kd, "", "", text)


def mal(label, env, problem):
    # Con respaldo del driver: ni así se ignora una variable mal escrita.
    return error(label, env, 2, "1", "1", problem.join(MAL))


UNO = f"{T}=12:{B20}:{B05}"
CASOS = [
    # --- de [[joints]]
    ok("un numero", UNO, 12, "-", "-", B20, B05, f"[agmen] ganancias de '{T}': kp 20, kd 0.5 {DECL}"),
    ok("gana joints al respaldo", UNO, 12, "99", "9", B20, B05, f"[agmen] ganancias de '{T}': kp 20, kd 0.5 {DECL}"),
    ok("listas", f"{T}=3:{B20},{B05},{B01}:{B0},{B05},{B20}", 3, "-", "-", f"{B20},{B05},{B01}", f"{B0},{B05},{B20}",
       f"[agmen] ganancias de '{T}': kp por articulación (0.1 a 20), kd por articulación (0 a 20) {DECL}"),
    ok("lista de iguales", f"{T}=2:{B20},{B20}:{B05}", 2, "-", "-", B20, B05,
       f"[agmen] ganancias de '{T}': kp 20, kd 0.5 {DECL}"),
    ok("cero declarado y maximo", f"{T}=1:{B0}:{BMAX}", 1, "-", "-", B0, BMAX,
       f"[agmen] ganancias de '{T}': kp 0, kd 3.40282e+38 {DECL}"),
    ok("segundo grupo", f"/brazo/cmd=2::;{UNO};/x=3272:{B0}:", 12, "-", "-", B20, B05,
       f"[agmen] ganancias de '{T}': kp 20, kd 0.5 {DECL}"),
    # --- del driver
    ok("sin agmen run", "", 2, "0.1", "0.5,20", B01, f"{B05},{B20}",
       f"[agmen] ⚠ ganancias de '{T}': kp 0.1, kd por articulación (0.5 a 20) (del driver: {SOLO}){MISMAS}{SOLO_FIX}"),
    ok("sin joints con command", "-", 2, "20", "0", B20, B0,
       f"[agmen] ⚠ ganancias de '{T}': kp 20, kd 0 (del driver: {OTRO}){MISMAS}{OTRO_FIX}"),
    ok("topic de ningun joints", f"/brazo/cmd=2:{B0}:{B0}", 2, "20", "0.5", B20, B05,
       f"[agmen] ⚠ ganancias de '{T}': kp 20, kd 0.5 (del driver: {OTRO}){MISMAS}{OTRO_FIX}"),
    ok("joints sin ganancias", f"{T}=2::", 2, "20", "0.5", B20, B05,
       f"[agmen] ⚠ ganancias de '{T}': kp 20, kd 0.5 (del driver: el [[joints]] de ese topic no declara kp ni kd)"
       f"{MISMAS}declara kp y kd en ese [[joints]]"),
    ok("kd del driver", f"{T}=2:{B20}:", 2, "1", "0.5", B20, B05,
       f"[agmen] ⚠ ganancias de '{T}': kp 20 {DECL}, kd 0.5 (del driver: el [[joints]] de ese topic no declara kd)"
       f"{MISMAS}declara kd en ese [[joints]]"),
    ok("kp del driver", f"{T}=2::{B05}", 2, "20", "-", B20, B05,
       f"[agmen] ⚠ ganancias de '{T}': kp 20 (del driver: el [[joints]] de ese topic no declara kp), kd 0.5 {DECL}"
       f"{MISMAS}declara kp en ese [[joints]]"),
    ok("menos cero es cero", "-", 1, "-0.0", "0", B0, B0,
       f"[agmen] ⚠ ganancias de '{T}': kp 0, kd 0 (del driver: {OTRO}){MISMAS}{OTRO_FIX}"),
    ok("el respaldo mas grande", "-", 1, "3.4028234663852886e38", "1e-45", BMAX, "00000001",
       f"[agmen] ⚠ ganancias de '{T}': kp 3.40282e+38, kd 1.4013e-45 (del driver: {OTRO}){MISMAS}{OTRO_FIX}"),
    # --- sin nada: error, nunca ceros
    error("sin nada", "", 12, "-", "-",
          f"ganancias de '{T}': no hay kp ni kd: {SOLO}, y el driver no dio respaldo para kp ni kd. Arreglo: "
          f"{SOLO_FIX}, o pasa a esta función lo que usa el driver (kp y kd). {CEROS}"),
    error("solo kp del driver", "-", 12, "20", "-",
          f"ganancias de '{T}': no hay kd: {OTRO}, y el driver no dio respaldo para kd. Arreglo: {OTRO_FIX}, o pasa a "
          f"esta función lo que usa el driver (kd). {CEROS}"),
    error("joints sin kp", f"{T}=2::{B05}", 2, "-", "1",
          f"ganancias de '{T}': no hay kp: el [[joints]] de ese topic no declara kp, y el driver no dio respaldo para "
          f"kp. Arreglo: declara kp en ese [[joints]], o pasa a esta función lo que usa el driver (kp). {CEROS}"),
    # --- el numero de articulaciones
    error("n distinta", UNO, 2, "1", "1",
          f"ganancias de '{T}': el número de articulaciones no coincide: este nodo usa 2 y el [[joints]] de ese topic "
          f"en robot.toml nombra 12. Corrige el número en el nodo, o names en robot.toml"),
    # --- respaldo invalido, aunque no haga falta
    error("nan", f"{T}=2:{B20}:{B05}", 2, "nan", "-",
          f"ganancias de '{T}': el kp del driver no vale: kp = nan no es un número finito. {ES}"),
    error("infinito", "", 2, "1", "0.5,inf",
          f"ganancias de '{T}': el kd del driver no vale: kd[1] = inf no es un número finito. {ES}"),
    error("menos infinito", "", 2, "-inf", "1",
          f"ganancias de '{T}': el kp del driver no vale: kp = -inf no es un número finito. {ES}"),
    error("negativo", "", 2, "20,-0.1", "1",
          f"ganancias de '{T}': el kp del driver no vale: kp[1] = -0.1 es negativo. {ES}"),
    error("no cabe en f32", "", 2, "1e39", "1",
          f"ganancias de '{T}': el kp del driver no vale: kp = 1e+39 no cabe en un f32 (máximo 3.40282e+38). {ES}"),
    error("lista de otro largo", "", 2, "1", "1,2,3",
          f"ganancias de '{T}': el kd del driver no vale: la lista tiene 3 y las articulaciones son 2. {ES}"),
    error("topic invalido", UNO, 12, "1", "1",
          "nombre de topic inválido 'patas/cmd': empieza con '/' y usa letras, dígitos y '_' separados por '/', ej. "
          "/imu o /arca9/articulaciones", topic="patas/cmd"),
    # --- la variable mal escrita: nunca se ignora
    mal("basura", "hola", "el grupo 1 no es topic=n:kp:kd"),
    mal("con un campo de mas", f"{T}=2:{B20}:{B05}:", "el grupo 1 no es topic=n:kp:kd"),
    mal("con un campo de menos", f"{UNO};/b=2:{B20}", "el grupo 2 no es topic=n:kp:kd"),
    mal("punto y coma al final", f"{UNO};", "el grupo 2 no es topic=n:kp:kd"),
    mal("vacio y un grupo", f"-;{UNO}", "el grupo 1 no es topic=n:kp:kd"),
    mal("topic sin diagonal", f"patas=2:{B20}:{B05}", "el topic del grupo 1 no es válido"),
    mal("topic vacio", f"=2:{B20}:{B05}", "el topic del grupo 1 no es válido"),
    mal("porcentaje mal escrito", f"/a%2=2:{B20}:{B05}", "el topic del grupo 1 no es válido"),
    mal("porcentaje con signo", f"/a%+1=2:{B20}:{B05}", "el topic del grupo 1 no es válido"),
    *(mal(f"topic {v!r} de otro grupo", f"{v}=1::;{T}=2:{B20}:{B05}", "el topic del grupo 1 no es válido")
      for v in ("/a%FF", "/a%C3%B1", "/a%0A", "/a%0Ab", "/%61", "/", "/a/", "//a", "/a b", "/a-b")),
    mal("topic sin escapar", f"/ñ=2:{B20}:{B05}", "el topic del grupo 1 no es válido"),
    mal("topic repetido", f"{UNO};{UNO}", "el topic del grupo 2 está repetido"),
    *(mal(f"n {n!r}", f"{T}={n}:{B20}:{B05}", "la n del grupo 1 no es un entero de 1 a 3272")
      for n in ("", "0", "02", "-1", "+2", "2.0", " 2", "3273", "99999999999999999999", "x")),
    *(mal(f"kp {v!r}", f"{T}=2:{v}:{B05}",
          "el kp del grupo 1 no es válido (cada número son los 8 dígitos hexadecimales de un f32 finito y ≥ 0)")
      for v in ("20", "20.0", "41A00000", "41a0000", "41a000000", "0x41a000", " 41a0000", f"{B20},", f",{B20}",
                "7f800000", "7fc00000", "bf800000", "80000000", "ff800000")),
    mal("kd mal escrito", f"{T}=2:{B20}:nan", "el kd del grupo 1 no es válido (cada número son los 8 dígitos "
        "hexadecimales de un f32 finito y ≥ 0)"),
    mal("lista de otro largo en la variable", f"{T}=2:{B20}:{B05},{B05},{B05}",
        "el kd del grupo 1 trae 3 números y su n es 2"),
    mal("el error esta en otro grupo", f"{T}=2:{B20}:{B05};/b=0::", "la n del grupo 2 no es un entero de 1 a 3272"),
]


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    print("# Casos de prueba de AGMEN_JOINT_GAINS y de las ganancias de [[joints]] (RFC 0013 §5.1, B2). Generado por")
    print("# generar_ganancias.py. Columnas separadas por TAB; kp y kd: '-' = nada, un número, o una lista con comas.")
    print("# Los bits: uno para todas las articulaciones o uno por articulación.")
    print("#")
    print("# resultado  etiqueta  AGMEN_JOINT_GAINS  topic  n  kp_driver  kd_driver  bits_kp  bits_kd  texto")
    for caso in CASOS:
        print("\t".join(map(str, caso)))


if __name__ == "__main__":
    main()
