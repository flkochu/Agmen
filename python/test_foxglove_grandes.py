"""Foxglove con los mensajes grandes y el /tf de Agmen (RFC 0013 §3.5, §3.7 y §3.10), en vivo y al exportar.

- LaserScan, PointCloud, Grid y PosesInFrame salen con su nombre de Foxglove y cumplen su esquema oficial (la copia de
  tests/vectors/foxglove/). JointTrajectory no tiene uno: va como cualquier tipo de Agmen. FrameTransforms, tampoco
  fuera de /tf.
- El /tf de Agmen va dentro del único canal /tf, y un marco de robot.toml no lo mueve nadie más.
- La conversión solo ocurre si alguien la pidió, y sin el candado del puente: ahí espera el alto de la teleoperación.

    python -m unittest discover -s python
"""

import base64
import json
import math
import random
import struct
import sys
import time
import unittest
from unittest import mock

from agmen import Tensor, arrow, msgs, schema, wire
from agmen.frames_tree import LIST_MAX
from agmen.panel import foxglove as fox
from agmen.panel import foxglove_big as big
from agmen.panel import foxglove_frames as ff
from agmen.panel import foxglove_live as live
from test_foxglove_marcos import (MS, POSE, POSE_JSON, T0, T0_JSON, Caso, F, Q, V, dos_ruedas, errores, esperar,
                                  json_estricto, oficial)
from test_foxglove_marcos import TestExport as _Export
from test_foxglove_marcos import TestHilo as _Hilo

FT = msgs.FrameTransform
CAMPO, TIPO = msgs.PackedElementField, msgs.NumericType


def laser(ranges=(1.0, math.inf, -math.inf, math.nan, 2.5), **k) -> msgs.LaserScan:
    return msgs.LaserScan(**{"timestamp": T0, "frame_id": "laser", "pose": POSE, "start_angle": -1.0, "end_angle": 1.0,
                             "ranges": list(ranges), "intensities": [], **k})


def nube(n=3, **k) -> msgs.PointCloud:
    puntos = b"".join(struct.pack("<fff", i, i / 2, math.nan if i == 1 else 0) for i in range(n))
    return msgs.PointCloud(**{"timestamp": T0, "frame_id": "lidar", "pose": POSE, "point_stride": 12, "data": puntos,
                              "fields": [CAMPO(c, 4 * i, TIPO.FLOAT32) for i, c in enumerate("xyz")], **k})


def mapa(**k) -> msgs.Grid:
    return msgs.Grid(**{"timestamp": T0, "frame_id": "map", "pose": POSE, "column_count": 3,
                        "cell_size": msgs.Vector2(0.05, 0.05), "row_stride": 4, "cell_stride": 1,
                        "fields": [CAMPO("occupancy", 0, TIPO.INT8)], "data": bytes([255, 0, 100, 0] * 2), **k})


def camino(n=3) -> msgs.PosesInFrame:
    return msgs.PosesInFrame(timestamp=T0, frame_id="map", poses=[msgs.Pose(V(k, 0, 0), Q()) for k in range(n)])


def tf(*marcos, t=T0) -> msgs.FrameTransforms:
    """marcos: (padre, hijo) o (padre, hijo, translation, rotation)."""
    return msgs.FrameTransforms([FT(t, p, h, *(r or (V(1, 2, 3), Q()))) for p, h, *r in marcos])


GRANDES = {"/laser": laser([1.0, math.inf, -math.inf, 2.5]), "/nube": nube(), "/mapa": mapa(), "/camino": camino()}
PLAN = msgs.JointTrajectory(timestamp=T0, joints="brazo", time_from_start=[0, MS],
                            positions=Tensor((2, 2), [0.0, 1.0, math.nan, 3.0]))


PLAN_JSON = {"timestamp": T0, "joints": "brazo", "time_from_start": [0, MS],
             "positions": {"shape": [2, 2], "data": [0.0, 1.0, None, 3.0]},
             **{k: {"shape": [0, 0], "data": []} for k in ("velocities", "accelerations", "effort")}}


class CasoGrande(Caso):
    def pedir(self, topic, cls):
        """Un Foxglove ya suscrito a un topic que se acaba de anunciar."""
        self.anunciar(topic, cls)
        self.anunciados[topic] = cls
        return self.foxglove(topic)


class TestMensajesGrandes(CasoGrande):
    def ver(self, topic, msg, t=T0 + 7):
        f = self.pedir(topic, type(msg))
        self.mandar(topic, msg, t=t)
        esperar(lambda: f.mensajes(topic))
        return f, [m for _, m in f.mensajes(topic)]

    def test_los_cuatro_cumplen_su_esquema_oficial(self):
        for topic, msg in GRANDES.items():
            with self.subTest(topic):
                tipo = f"foxglove.{type(msg).LAYOUT.name}"
                f, (m,) = self.ver(topic, msg)
                self.assertEqual(f.tipo(topic), tipo)
                self.cumple(tipo, m)
                self.assertEqual([t for t, _ in f.mensajes(topic)], [T0 + 7], "el tiempo del canal, el del sobre")
        self.assertEqual(self.panel.logs.lineas, [])

    def test_los_datos_llegan_enteros(self):
        _, (m,) = self.ver("/nube", nube(1000))
        self.assertEqual(base64.b64decode(m["data"]), nube(1000).data)
        self.assertEqual((m["timestamp"], m["pose"], m["frame_id"], m["point_stride"]), (T0_JSON, POSE_JSON, "lidar", 12))
        self.assertEqual(m["fields"][1], {"name": "y", "offset": 4, "type": 7})
        _, (m,) = self.ver("/mapa", mapa())
        self.assertEqual(base64.b64decode(m["data"]), bytes([255, 0, 100, 0] * 2))
        self.assertEqual((m["column_count"], m["row_stride"], m["cell_stride"], m["cell_size"]), (3, 4, 1, {"x": 0.05, "y": 0.05}))
        _, (m,) = self.ver("/camino", camino(5000))
        self.assertEqual([p["position"]["x"] for p in m["poses"]], list(range(5000)))

    def test_un_rayo_sin_eco_llega_como_infinito(self):
        """null se dibujaría a 0 m. NaN tampoco es una distancia: igual que sin eco, no se dibuja, y se dice."""
        f = self.pedir("/laser", msgs.LaserScan)
        self.mandar("/laser", laser([1.0, math.inf, -math.inf, math.nan, 2.5] * 2000, intensities=[math.nan, 3.0] * 5000))
        esperar(lambda: f.ws.datos)
        crudo = f.ws.datos[0][2]
        self.assertIn(b"[1.0,1e999,-1e999,1e999,2.5,", crudo)
        m = json_estricto(crudo)
        self.assertEqual(m["ranges"], [1.0, math.inf, -math.inf, math.inf, 2.5] * 2000)
        self.assertEqual(m["intensities"], [], "Foxglove pinta el infinito con el color máximo")
        self.assertEqual(len(self.avisos("'/laser': 2000 lecturas malas (NaN) se ven en Foxglove como sin eco; la grabación "
                                         "conserva el original")), 1)
        self.assertEqual(len(self.avisos("'/laser': sus intensities traen NaN o infinito")), 1)
        f.limpiar()
        self.mandar("/laser", laser([1.0, math.inf], intensities=[3.0, math.inf]))
        self.mandar("/laser", laser([1.0, math.inf], intensities=[3.0, 4.0]))
        esperar(lambda: len(f.ws.datos) == 2)
        self.assertEqual([m["intensities"] for _, m in f.mensajes("/laser")], [[], [3.0, 4.0]])
        self.assertEqual((len(self.panel.logs.lineas), self.b.info()["foxglove_notices"]), (2, 3))

    def test_nan_donde_foxglove_pide_un_numero(self):
        mala = msgs.Pose(V(math.nan, 0, 0), Q())
        girada = msgs.Pose(V(), Q(0, 0, 0, 1.01))           # la misma regla que en /tf: un cuaternión mide 1
        c = camino(5)
        c.poses[2], c.poses[4] = mala, girada
        casos = {"/laser": (laser(pose=mala), "su pose no sirve (trae NaN o infinito)"),
                 "/laser2": (laser(end_angle=math.nan), "su start_angle o su end_angle es NaN"),
                 "/nube": (nube(pose=girada), "su pose no sirve (su cuaternión mide 1.01 y una rotación mide 1)"),
                 "/mapa": (mapa(cell_size=msgs.Vector2(math.inf, 1)), "su cell_size es NaN o infinito"),
                 "/mapa2": (mapa(pose=girada), "su pose no sirve (su cuaternión"),
                 "/camino": (c, "2 de sus 5 poses no sirven; la primera es poses[2] (trae NaN o infinito)")}
        for topic, (msg, texto) in casos.items():
            f = self.pedir(topic, type(msg))
            for _ in range(3):
                self.mandar(topic, msg)
            (aviso,) = esperar(lambda: self.avisos(f"'{topic}': {texto}"))       # noqa: B023
            self.assertIn("ese mensaje no se manda a Foxglove, y lo que ahí se ve es el último bueno", aviso)
            esperar(lambda: not self.b.foxglove.busy)
            self.assertEqual(f.mensajes(topic), [])
        self.assertEqual(len(self.panel.logs.lineas), len(casos), "cada uno, una vez")
        esperar(lambda: self.b.info()["dropped"] == 3 * len(casos))

    def test_lo_que_no_cuadra_no_se_manda(self):
        """La misma revisión que el inspector, con y sin NumPy. Antes se mandaba sin decir nada."""
        malos = {"row_stride es 2 y un renglón de 3 columnas de 1 bytes mide 3": mapa(row_stride=2),
                 "cell_size es (-0.05, 0.05)": mapa(cell_size=msgs.Vector2(-0.05, 0.05)),
                 "point_stride es 0": nube(point_stride=0),
                 "el campo 'x' (FLOAT32) va del byte 10 al 14 y point_stride es 12: se sale":
                     nube(fields=[CAMPO("x", 10, TIPO.FLOAT32)]),
                 "el campo 'x' es de tipo 99": nube(fields=[CAMPO("x", 0, 99)]),
                 "hay 5 distancias y 2 intensidades": laser(intensities=[1.0, 2.0])}
        for texto, m in malos.items():
            topic, dicho = f"/{type(m).LAYOUT.name}", {}
            with self.subTest(texto), mock.patch.dict(sys.modules, {"numpy": None}):
                self.assertIsNone(fox.view_of(topic, type(m).LAYOUT, None).json(wire_row(m), T0, dicho.__setitem__))
                (aviso,) = dicho.values()
                self.assertTrue(aviso.startswith(f"'{topic}' no cuadra: ") and texto in aviso, aviso)
                self.assertTrue(aviso.endswith("no se manda a Foxglove, y lo que ahí se ve es el último bueno"), aviso)
        f = self.pedir("/mapa", msgs.Grid)
        for m in (mapa(row_stride=2), mapa()):
            self.mandar("/mapa", m)
        esperar(lambda: f.ws.datos)
        self.assertEqual([m["row_stride"] for _, m in f.mensajes("/mapa")], [4])
        self.assertEqual((len(self.avisos("'/mapa' no cuadra: row_stride es 2")), self.b.info()["dropped"]), (1, 1))

    def test_demasiadas_poses_no_frenan_a_las_articulaciones(self):
        f = self.pedir("/camino", msgs.PosesInFrame)
        with mock.patch.object(schema.Layout, "unpack_rows", side_effect=AssertionError("leerlo ya sería lento")):
            self.mandar("/camino", camino(20_000))
            (aviso,) = esperar(lambda: self.avisos("'/camino' trae unas 200"))
        self.assertIn("Foxglove recibe hasta 5000 por mensaje: ese no se le manda", aviso)
        self.assertIn("Publica una de cada 5; en la grabación y en agmen export van todas", aviso)
        self.mandar("/camino", camino(fox.MAX_POSES))
        esperar(lambda: f.ws.datos)
        self.assertEqual(self.b.info()["dropped"], 1)

    def test_el_timestamp_del_mensaje(self):
        """§3.2: a Foxglove va el del mensaje. Se avisa si es 0 y el del sobre no, y si siempre difieren más de 1 ms."""
        f = self.pedir("/nube", msgs.PointCloud)
        self.mandar("/nube", nube(timestamp=0), t=T0)
        esperar(lambda: f.ws.datos)
        self.assertEqual([(t, m["timestamp"]) for t, m in f.mensajes("/nube")], [(T0, {"sec": 0, "nsec": 0})])
        self.assertIn("node.now()", self.avisos("'/nube': su timestamp es 0, o sea 1970")[0])
        g = self.pedir("/laser", msgs.LaserScan)
        def laseres(n, tarde):
            for _ in range(n):
                k = len(g.ws.datos)
                self.mandar("/laser", laser([1.0]), t=T0 + tarde)
                esperar(lambda: len(g.ws.datos) == k + 1)
        laseres(fox.LATE_IN_A_ROW + 5, MS)                 # 1 ms justo: bien
        laseres(fox.LATE_IN_A_ROW - 1, 5 * MS)             # algunos tarde: normal
        laseres(1, 0)
        laseres(fox.LATE_IN_A_ROW - 1, 5 * MS)
        self.assertEqual(self.avisos("'/laser'"), [])
        laseres(10, 5 * MS)
        (aviso,) = self.avisos("'/laser'")
        self.assertIn("difieren 5.0 ms", aviso)
        self.assertIn("t_data=msg.timestamp", aviso)

    def test_marcos_fuera_de_tf_van_como_datos(self):
        for topic, como in (("/objetos", "Publícalo ahí"), ("/tf_static", "[[frame]]")):
            f, (m,) = self.ver(topic, tf(("odom", "caja"), t=5))
            self.assertEqual(f.tipo(topic), "FrameTransforms", "sin tipo de Foxglove")
            self.assertEqual(m["transforms"][0]["timestamp"], 5, "tal como está en el mensaje")
            (aviso,) = self.avisos(f"Foxglove recibe '{topic}' (FrameTransforms) como datos")
            self.assertIn(como, aviso)
            self.assertNotIn("/frames", aviso)
        self.arbol(dos_ruedas())
        self.mandar("/objetos", tf(("odom", "caja")))
        self.assertEqual(len(self.panel.logs.lineas), 2, "el árbol no cambia nada: no se repite")

    def test_en_que_marco(self):
        """La causa más común de «no sale nada»: un frame_id vacío o mal escrito."""
        a = dos_ruedas()
        a.frames.append(F(name="roto", parent="nada"))
        self.arbol(a)
        for topic in ("/bien", "/mal", "/vacio", "/roto", "/lejos"):
            self.anunciar(topic, msgs.LaserScan)
            self.anunciados[topic] = msgs.LaserScan
        self.foxglove("/bien", "/mal", "/vacio", "/roto", "/lejos")
        def todos():
            for topic, marco in (("/bien", "camara"), ("/mal", "camra"), ("/vacio", ""), ("/roto", "roto"), ("/lejos", "zzz")):
                self.mandar(topic, laser([1.0], frame_id=marco))
        with mock.patch.object(live, "CHECK_PERIOD_S", 0.02), mock.patch.object(live, "NO_TREE_S", 0.2):
            t0 = time.monotonic()
            todos()
            esperar(lambda: self.avisos("'/vacio' llega con frame_id vacío"))
            esperar(lambda: self.avisos("'/mal' se mide en el marco 'camra', que no está en /frames ni en /tf"))
            self.assertGreaterEqual(time.monotonic() - t0, 0.2, "su marco podría venir en camino")
            esperar(lambda: len(self.avisos("se mide en el marco")) == 3)
            for _ in range(5):
                todos()
                time.sleep(0.03)
        self.assertIn("¿Quisiste decir 'camara'?", self.avisos("'camra'")[0])
        self.assertIn("está en robot.toml pero no se puede usar", self.avisos("'/roto' se mide")[0])
        self.assertIn("Los que hay: 'base_link'", self.avisos("'zzz'")[0])
        self.assertEqual((self.avisos("'/bien'"), len(self.avisos("se mide en el marco")), len(self.avisos("frame_id vacío"))),
                         ([], 3, 1))

    def test_un_marco_de_tf_tambien_cuenta(self):
        self.arbol(dos_ruedas())
        for topic, cls in (("/laser", msgs.LaserScan), ("/tf", msgs.FrameTransforms)):
            self.anunciar(topic, cls)
            self.anunciados[topic] = cls
        with mock.patch.object(live, "CHECK_PERIOD_S", 0.02), mock.patch.object(live, "NO_TREE_S", 0.1):
            f = self.foxglove("/laser")
            self.mandar("/laser", laser([1.0], frame_id="caja"))
            time.sleep(0.3)
            self.assertEqual(self.panel.logs.lineas, [], "nadie mira /tf: no se sabe si ese marco existe")
            g = self.foxglove("/tf")
            for _ in range(10):
                self.mandar("/tf", tf(("odom", "caja")))
                self.mandar("/laser", laser([1.0], frame_id="caja"))
                time.sleep(0.02)
            self.assertEqual(self.panel.logs.lineas, [])
            self.mandar("/laser", laser([1.0], frame_id="caj"))
            esperar(lambda: self.avisos("¿Quisiste decir 'caja'?"))
        self.assertTrue(f.ws.datos and g.ws.datos)

    def test_la_trayectoria_va_con_su_tipo_de_agmen(self):
        f, (m,) = self.ver("/plan", PLAN)
        self.assertEqual(f.tipo("/plan"), "JointTrajectory")
        self.assertEqual(m, PLAN_JSON)

    def test_un_tensor_es_lo_que_dice_su_esquema_con_y_sin_numpy(self):
        """Antes, con NumPy, salía como listas anidadas y el esquema anunciado decía {"shape", "data"}."""
        lay = schema.Layout("Red{tensor<f32,2> a;Capa{tensor<u8,1> t;f32[] v}[] capas;tensor<f64,3> vacio}")
        fila = {"a": Tensor((2, 3), [0.0, math.nan, 2.0, 3.0, math.inf, 5.0]), "capas": [{"t": Tensor((2,), [1, 2]), "v": [0.5]}],
                "vacio": Tensor((0, 4, 2), [])}
        raw = lay.pack(fila)
        for np in (arrow._np(), None):
            with mock.patch.object(arrow, "_np", lambda np=np: np):
                view, (row,) = fox.view_of("/red", lay, None), lay.unpack_rows(raw)
                m = json_estricto(view.json(row, 0))
                self.assertEqual(m, {"a": {"shape": [2, 3], "data": [0, None, 2, 3, None, 5]},
                                     "capas": [{"t": {"shape": [2], "data": [1, 2]}, "v": [0.5]}],
                                     "vacio": {"shape": [0, 4, 2], "data": []}})
                self.assertEqual(m, fox.foxglove_row(lay, row))
                self.assertEqual(errores({**m, "a": {"shape": [1, 1], "data": [1.5]}}, view.schema), [])

    def test_un_mensaje_que_no_se_puede_leer_se_dice(self):
        f = self.pedir("/nube", msgs.PointCloud)
        env = wire.Envelope(encoding=wire.ENC_ARROW, schema_id=msgs.PointCloud.SCHEMA_ID, topic_id=wire.topic_id("/nube"),
                            source_id=1)
        for _ in range(2):
            self.b.on_data(b"", env, b"basura" * 9000, msgs.PointCloud.LAYOUT)
        esperar(lambda: self.avisos("'/nube' trae mensajes que no se pueden leer"))
        self.assertEqual((f.mensajes("/nube"), len(self.panel.logs.lineas)), ([], 1))

    def test_un_tipo_propio_con_el_mismo_nombre_no_se_toca(self):
        lay = schema.Layout("LaserScan{f64[] ranges}")
        self.assertEqual(fox.view_of("/x", lay, None).name, "LaserScan")


def wire_row(msg) -> dict:
    return type(msg).LAYOUT.unpack_rows(wire.parse(wire.encode(msg, 1, topic="/x"))[1])[0]


class TestJson(unittest.TestCase):
    def test_lo_mismo_que_jsonable(self):
        """Por pedazos o de una vez, el mismo JSON."""
        azar = random.Random(5)
        valores = [{}, {"a": []}, [], {"é\"\n": "ñ\\"}, {"b": b""}, {"b": bytes(range(256)) * 5000}, True, None, 3, math.nan,
                   {"x": [1.5, math.nan, math.inf, -math.inf] * 3000}, {"x": [math.nan]}, {"x": [True, False] * 5000},
                   {"s": ["NaN", "Infinity"] * 3000}, {"l": [[1.0, math.nan], [2.0]]}, {"t": Tensor((2,), [1.0, math.nan])},
                   {"d": [{"b": b"xx", "f": math.nan}] * 5000}, {"i": [azar.getrandbits(60) for _ in range(9000)]},
                   {"m": memoryview(bytes(10)), "n": -1.5e-300}]
        for v in valores:
            self.assertEqual(json_estricto(big.to_json(v)), schema.jsonable(v))

    def test_las_imagenes_como_antes(self):
        for msg in (msgs.Imagen(T0, "c", 2, 2, "mono8", 2, bytes(4)), msgs.ImagenComprimida(T0, "c", "jpeg", b"abc"), PLAN):
            lay, row = type(msg).LAYOUT, wire_row(msg)
            self.assertEqual(json_estricto(fox.view_of("/c", lay, None).json(row, 0)), fox.foxglove_row(lay, row))


class TestCosto(CasoGrande):
    def test_nadie_la_pidio_nadie_la_convierte(self):
        """Ni con un Foxglove conectado: solo si está suscrito a ese topic."""
        self.foxglove("/otro")
        with mock.patch.object(schema.Layout, "unpack_rows", side_effect=AssertionError("no debía leerse")):
            for topic, msg in {**GRANDES, "/tf": tf(("odom", "caja"))}.items():
                self.mandar(topic, msg)
            time.sleep(0.05)
        self.assertEqual((list(self.b.foxglove.busy), self.panel.logs.lineas), ([], []))

    def test_quien_llega_tarde_y_un_canal_que_se_dejo(self):
        f = self.pedir("/nube", msgs.PointCloud)
        self.b._fox_op(f.c, '{"op": "unsubscribe", "subscriptionIds": [1]}')
        self.mandar("/nube", nube())
        self.assertFalse(self.b.foxglove.busy)

    def test_uno_que_no_cabe_se_dice(self):
        f = self.pedir("/nube", msgs.PointCloud)
        with mock.patch.object(live, "MAX_DATA", 1 << 20):
            for k in range(3):
                self.mandar("/nube", nube(data=bytes(12 * 100_000)))
                esperar(lambda: self.b.info()["dropped"] == k + 1)       # noqa: B023
        self.assertEqual(f.ws.datos, [])
        self.assertEqual(len(self.avisos("un mensaje de '/nube' mide 2 MiB al mandarlo a Foxglove")), 1)


class TestHiloGrandes(_Hilo):
    """Paso a paso, como TestHilo, sin repetir sus pruebas."""

    def quieto(self, *topics):
        for topic in topics:
            if topic not in self.anunciados and topic != "/tf":
                self.anunciados[topic] = {"/imagen": msgs.Imagen}.get(topic) or type(GRANDES[topic])
                self.anunciar(topic, self.anunciados[topic])
        return super().quieto(*topics)

    def test_se_convierte_sin_el_candado(self):
        self.anunciar("/tf", msgs.FrameTransforms)
        self.anunciados["/tf"] = msgs.FrameTransforms
        self.arbol(dos_ruedas())
        f = self.quieto(*GRANDES, "/tf", "/imagen")
        tomado = []

        def sin_candado(de_verdad):
            return lambda *a, **k: tomado.append(self.b.lock.locked()) or de_verdad(*a, **k)
        f.limpiar()
        with mock.patch.object(schema.Layout, "unpack_rows", sin_candado_metodo(schema.Layout.unpack_rows, tomado, self.b.lock)), \
                mock.patch.object(big, "to_json", sin_candado(big.to_json)), \
                mock.patch.object(ff, "transform_json", sin_candado(ff.transform_json)), \
                mock.patch.object(live.FoxgloveClient, "send", sin_candado_metodo(live.FoxgloveClient.send, tomado, self.b.lock)):
            for topic, msg in {**GRANDES, "/tf": tf(("odom", "caja")), "/imagen": msgs.Imagen(data=bytes(9))}.items():
                self.mandar(topic, msg)
                self.assertEqual(tomado, [], topic)
            while self.fg.busy:
                self.assertEqual(self.fg._step(time.monotonic()) == 0, bool(self.fg.busy))
        self.assertGreaterEqual(len(tomado), 6 * 3)
        # Los marcos fijos salen con el candado: son del árbol y ya están en JSON.
        self.assertEqual(sum(tomado), sum(1 for sid, *_ in f.ws.datos if f.subs[sid] == "/tf") - 1)
        self.assertEqual({f.subs[sid] for sid, *_ in f.ws.datos}, {*GRANDES, "/tf", "/imagen"})

    def test_por_turnos_y_solo_lo_mas_nuevo(self):
        """Una nube que llega más rápido de lo que se convierte no deja sin turno al láser, ni junta memoria."""
        f = self.quieto("/nube", "/laser")
        medio_mega = bytes(12 * 50_000)
        for k in range(10):
            self.mandar("/nube", nube(data=medio_mega), t=T0 + k)
            self.mandar("/laser", laser(), t=T0 + k)
        ch = next(c for c in self.fg.channels.values() if c.topic == "/nube")
        self.assertEqual((len(ch.waiting), self.fg.skipped, self.b.info()["dropped"]), (1, 9, 9))
        self.assertEqual(ch.waiting_bytes, len(ch.waiting[0][0]))
        for _ in range(3):
            self.fg._step(time.monotonic())
        self.assertEqual([t - T0 for t, _ in f.mensajes("/nube")], [9])
        self.assertEqual([t - T0 for t, _ in f.mensajes("/laser")], [0, 1], "los chicos no se tiran")

    def test_lo_chico_de_tamano_fijo_se_convierte_al_llegar(self):
        """Y solo eso: lo que pasa de SMALL_BYTES espera al hilo, porque el que recibe tiene el candado del puente."""
        chico, grande = msgs.JointState[8](), msgs.JointState[1000]()
        self.anunciar("/chico", type(chico))
        self.anunciar("/grande", type(grande))
        self.anunciados.update({"/chico": type(chico), "/grande": type(grande)})
        f = super().quieto("/chico", "/grande")
        self.mandar("/chico", chico)
        self.mandar("/grande", grande)
        self.assertEqual([len(f.mensajes(t)) for t in ("/chico", "/grande")], [1, 0])
        self.fg._step(time.monotonic())
        self.assertEqual(len(f.mensajes("/grande")), 1)

    def test_si_cambia_de_tipo_mientras_se_convierte_no_va_al_canal_nuevo(self):
        """El JSON se armó con el tipo anterior, y Foxglove ya se suscribió al canal que lo reemplaza."""
        tipo = msgs.JointState[1000]
        self.anunciar("/motores", tipo)
        self.anunciados["/motores"] = tipo
        f = super().quieto("/motores")
        a = dos_ruedas()
        a.joints = [msgs.JointGroup(name="motores", state="/motores", names=[f"m{k}" for k in range(1000)])]
        de_verdad = live.FoxgloveFeed._convert

        def llega_un_arbol(*x):
            out = de_verdad(*x)
            self.arbol(a, aplicar=False)
            self.fg.refresh_tree()
            self.assertEqual(f.tipo("/motores"), "foxglove.JointStates")
            return out
        self.mandar("/motores", tipo())
        with mock.patch.object(live.FoxgloveFeed, "_convert", staticmethod(llega_un_arbol)):
            self.fg._step(time.monotonic())
        self.assertEqual(f.ws.datos, [])
        self.mandar("/motores", tipo())
        self.fg._step(time.monotonic())
        self.assertEqual(len(f.mensajes("/motores")), 1)

    def test_si_a_nadie_le_cabe_ni_se_convierte(self):
        f = self.quieto("/nube")
        f.ws.cabe = False
        self.mandar("/nube", nube())
        with mock.patch.object(schema.Layout, "unpack_rows", side_effect=AssertionError("su red no alcanza")):
            self.fg._step(time.monotonic())
        self.assertEqual(self.b.info()["dropped"], 1)

    def test_volver_a_suscribirse_es_pedir_que_se_intente(self):
        f = self.quieto("/nube")
        sid, cid = next(iter(f.subs)), next(iter(f.c.subs.values()))
        self.fg.unsubscribe(f.c, [sid])
        self.fg.subscribe(f.c, [(sid + 5, cid)])
        self.assertEqual(f.ws.pedidos[-2:], [-sid, sid + 5])

    def test_una_red_que_no_alcanza_se_le_dice_a_ese_foxglove(self):
        self.anunciar("/tf", msgs.FrameTransforms)
        f, otro = self.quieto("/nube", "/imagen", "/tf"), self.quieto("/nube")
        textos = {f.subs[sid]: (self.fg.slow(f.c, sid, 6_000_000, 1.2, 10.0), f.estados()[-1])[1] for sid in f.subs}
        self.assertEqual(textos["/imagen"], "tu red no alcanza para la imagen cruda de '/imagen' (5.0 MB/s, y un mensaje mide "
                                            "6.0 MB): no se te manda, para que lo demás no te llegue tarde. Usa JPEG "
                                            "(ImagenComprimida) o baja la resolución. Pruebo otra vez en 10 s; si tu red ya "
                                            "mejoró, quita el topic y vuelve a ponerlo, o recarga la página")
        self.assertIn("no alcanza para '/nube' (5.0", textos["/nube"])
        self.assertIn("no alcanza para '/tf' (5.0", textos["/tf"])
        self.fg.slow(f.c, 99, 1, 1.0, 1.0)             # ya se fue: nada
        self.assertEqual(otro.estados(), [])

    def test_lo_grande_no_se_copia_para_cada_quien(self):
        ws_real = mock.Mock(send_binary=mock.Mock(return_value=True))
        c, data = live.FoxgloveClient(ws_real, "x"), b"{}"
        c.send(7, 5, data)
        (args, kw), = ws_real.send_binary.call_args_list
        self.assertIs(args[0], data)
        self.assertEqual(kw, {"head": live._FOX_DATA.pack(1, 7, 5), "key": 7})

    def test_se_va_el_ultimo_y_suelta_lo_guardado(self):
        f = self.quieto("/nube")
        self.mandar("/nube", nube())
        ch = self.fg.busy[0]
        self.foxes.remove(f)
        self.fg.disconnect(f.c)
        self.assertIsNone(self.fg._step(time.monotonic()))
        self.assertEqual((len(self.fg.busy), len(ch.waiting), ch.waiting_bytes), (0, 0, 0))

    def test_dejo_de_pedirlo_mientras_esperaba(self):
        f = self.quieto("/nube")
        self.mandar("/nube", nube())
        self.b._fox_op(f.c, '{"op": "unsubscribe", "subscriptionIds": [1]}')
        with mock.patch.object(schema.Layout, "unpack_rows", side_effect=AssertionError("ya nadie la quiere")):
            self.fg._step(time.monotonic())
        self.assertEqual((f.ws.datos, len(self.fg.busy)), ([], 0))

    def test_una_nube_en_el_topic_de_un_marco_no_se_lee(self):
        """Un [[frame]] cuyo topic trae una nube: se dice, y no se decodifica con el candado tomado."""
        self.arbol(dos_ruedas())
        self.quieto("/tf")
        with mock.patch.object(schema.Layout, "unpack_rows", side_effect=AssertionError("no debía leerse")):
            self.mandar("/odom", nube())
        self.assertEqual(len(self.avisos("llega con el tipo 'PointCloud'")), 1)


for _nombre in [n for n in dir(_Hilo) if n.startswith("test_")]:
    setattr(TestHiloGrandes, _nombre, None)          # ya corren en test_foxglove_marcos.py
del _nombre, _Hilo


def sin_candado_metodo(de_verdad, tomado, candado):
    def metodo(self, *a, **k):
        tomado.append(candado.locked())
        return de_verdad(self, *a, **k)
    return metodo


class TestTfDeAgmen(CasoGrande):
    """§3.7 y §3.10: los marcos que no se conocen de antemano, dentro del único canal /tf."""

    def recibidos(self, f) -> dict:
        out = {}
        for _, m in f.mensajes("/tf"):
            self.cumple("foxglove.FrameTransforms", m)
            out.update({x["child_frame_id"]: (x["parent_frame_id"], x["translation"]["x"]) for x in m["transforms"]})
        return out

    def con_arbol(self, arbol=None):
        self.arbol(arbol or dos_ruedas())
        f = self.pedir("/tf", msgs.FrameTransforms)
        esperar(lambda: self.recibidos(f))
        f.limpiar()
        return f

    def test_van_en_el_mismo_canal(self):
        f = self.con_arbol()
        self.assertEqual([c["topic"] for c in f.canales.values()].count("/tf"), 1)
        self.mandar("/tf", tf(("odom", "caja"), ("caja", "tapa", V(9, 0, 0), Q(0, 0, 0.6, 0.8)), t=T0 - 5), t=T0)
        esperar(lambda: self.recibidos(f).keys() >= {"caja", "tapa"})
        self.assertEqual(self.recibidos(f)["tapa"], ("caja", 9))
        t, m = next((t, m) for t, m in f.mensajes("/tf") if m["transforms"][0]["child_frame_id"] == "caja")
        self.assertEqual((t, m["transforms"][0]["timestamp"]), (T0, fox._time(T0 - 5)), "cada marco lleva su tiempo")
        self.assertEqual(self.panel.logs.lineas, [])

    def test_el_canal_aparece_cuando_se_anuncia_y_no_se_ofrece_aparte(self):
        f = self.foxglove("/tf")
        self.anunciar("/tf", msgs.FrameTransforms)
        self.assertEqual([c["schemaName"] for c in esperar(lambda: f.leer() or f.canales).values()], ["foxglove.FrameTransforms"])
        (antes,) = f.canales
        self.arbol(dos_ruedas())
        self.assertEqual([c for c in f.canales if f.canales[c]["topic"] == "/tf"], [antes], "el árbol usa el mismo canal")
        self.arbol(msgs.FrameTree(frames=[F(name="solo")]))
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms", "sigue, aunque el árbol no tenga nada que mandar")
        self.assertEqual([m["op"] for m in f.ws.textos].count("unadvertise"), 0)

    def test_dos_tipos_en_tf(self):
        """Primero uno que no es: se retira cuando llega el de verdad."""
        self.mandar("/tf", POSE)
        f = self.foxglove("/tf")
        self.assertEqual(f.tipo("/tf"), "Pose")
        self.anunciar("/tf", msgs.FrameTransforms)
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms")
        self.assertEqual(len(self.avisos("el topic /tf llega con el tipo 'Pose'")), 1)

    def test_un_marco_de_robot_toml_no_lo_mueve_nadie_mas(self):
        f = self.con_arbol()
        for _ in range(3):
            self.mandar("/tf", tf(("odom", "base_link", V(99, 0, 0), Q()), ("caja", "odom"), ("imu", "caja", V(7, 0, 0), Q())))
        esperar(lambda: "caja" in self.recibidos(f))
        self.assertNotIn(99, [x for _, x in self.recibidos(f).values()])
        self.assertNotIn("odom", self.recibidos(f), "tampoco una raíz: quien quiera moverla, que la declare")
        for nombre in ("base_link", "odom"):
            (aviso,) = self.avisos(f"/tf trae el marco '{nombre}', que ya está en robot.toml")
            self.assertIn("vale el de robot.toml", aviso)

    def test_un_marco_declarado_que_no_sirvio_tampoco(self):
        a = dos_ruedas()
        a.frames.append(F(name="roto", parent="odom", rotation=Q(0, 0, 0, 0)))
        f = self.con_arbol(a)
        self.mandar("/tf", tf(("odom", "roto"), ("roto", "encima"), ("odom", "caja")))
        esperar(lambda: "caja" in self.recibidos(f))
        self.assertLessEqual({"caja"}, set(self.recibidos(f)))
        self.assertFalse({"roto", "encima"} & set(self.recibidos(f)))

    def test_lo_que_llega_mal_no_entra_y_se_dice(self):
        f = self.con_arbol()
        malos = {"a/b": "'a/b' lleva '/'", "": "name está vacío", " x": "empieza o termina con un espacio", "x\u202e": "que no se ve",
                 "nan": "'nan' no se manda a Foxglove mientras siga así"}
        marcos = [("odom", n) for n in malos if n != "nan"]
        marcos += [("odom", "nan", V(math.nan, 0, 0), Q()), ("odom", "giro", V(), Q(0, 0, 0, 0)), ("no/vale", "z"), ("odom", "caja")]
        for _ in range(3):
            self.mandar("/tf", tf(*marcos))
        esperar(lambda: "caja" in self.recibidos(f))
        esperar(lambda: not self.b.foxglove.busy)
        self.assertEqual({h for h in self.recibidos(f) if h not in ("imu", "camara", "camara_optical")}, {"caja"})
        for texto in (*malos.values(), "'giro' no se manda", "'no/vale' lleva '/'"):
            self.assertEqual(len(self.avisos(texto)), 1, texto)

    def test_debe_colgar_de_robot_toml(self):
        f = self.con_arbol()
        self.mandar("/tf", tf(("nadie", "suelto"), ("b", "a"), ("a", "b"), ("yo", "yo"), ("caja", "tapa"), ("odom", "caja")))
        esperar(lambda: "tapa" in self.recibidos(f))
        self.assertFalse({"suelto", "a", "b", "yo"} & set(self.recibidos(f)))
        self.assertIn("llega hasta 'nadie', que no está en /frames ni en /tf", self.avisos("'suelto'")[0])
        self.assertEqual(len(self.avisos("un ciclo, sin raíz")), 3)
        self.mandar("/tf", tf(("odom", "nadie")))          # el padre lo publica otro nodo, y llega después
        self.mandar("/tf", tf(("nadie", "suelto")))
        esperar(lambda: "suelto" in self.recibidos(f))

    def test_el_padre_puede_llegar_en_otro_orden_y_cambiar(self):
        f = self.con_arbol()
        self.mandar("/tf", tf(("mesa", "vaso"), ("odom", "mesa")))
        esperar(lambda: "vaso" in self.recibidos(f))
        self.mandar("/tf", tf(("base_link", "vaso", V(5, 0, 0), Q())))
        esperar(lambda: self.recibidos(f).get("vaso") == ("base_link", 5))
        self.assertEqual(self.panel.logs.lineas, [])

    def test_sin_frames_pasan_despues_de_esperarlo(self):
        f = self.pedir("/tf", msgs.FrameTransforms)
        self.mandar("/tf", tf(("mundo", "caja")))
        esperar(lambda: not self.b.foxglove.busy)
        time.sleep(0.02)
        self.assertEqual(self.recibidos(f), {}, "/frames tarda hasta un segundo: podría ser un marco del robot")
        self.assertEqual(self.panel.logs.lineas, [])
        self.mandar("/tf", tf(("mundo", "mesa", V(4, 0, 0), Q())), source=2)
        self.mandar("/tf", tf(("mundo", "caja", V(5, 0, 0), Q()), t=T0 + 1), t=T0 + 9)
        esperar(lambda: not self.b.foxglove.busy)
        self.b.foxglove.named.since -= live.NO_TREE_S
        esperar(lambda: self.recibidos(f), 3)              # sin que llegue otro mensaje
        self.assertEqual(self.recibidos(f), {"caja": ("mundo", 5), "mesa": ("mundo", 4)}, "el último de cada marco")
        self.assertEqual([t for t, _ in f.mensajes("/tf")], [T0 + 9])
        self.assertEqual({k: v.source for k, v in self.b.foxglove.named_frames.known.items()}, {"caja": 1, "mesa": 2})
        self.assertEqual(len(self.avisos("sin revisar de qué cuelgan: no ha llegado /frames")), 1)
        self.mandar("/tf", tf(("mundo", "caja"), ("y", "x"), ("x", "y")))
        esperar(lambda: len(self.avisos("un ciclo, sin raíz")) == 2)
        self.assertEqual(len(self.panel.logs.lineas), 3)

    def test_lo_que_esperaba_sale_cuando_llega_frames(self):
        f = self.pedir("/tf", msgs.FrameTransforms)
        self.mandar("/tf", tf(("odom", "caja"), ("odom", "imu", V(99, 0, 0), Q())))
        esperar(lambda: not self.b.foxglove.busy)
        self.arbol(dos_ruedas())
        esperar(lambda: "caja" in self.recibidos(f), 3)
        self.assertEqual(self.recibidos(f)["imu"][1], 0.05, "gana robot.toml")
        self.assertEqual((self.avisos("sin revisar"), len(self.avisos("ya está en robot.toml"))), ([], 1))

    def test_uno_que_deja_de_llegar_se_dice(self):
        f = self.con_arbol()
        self.mandar("/tf", tf(("odom", "mesa")))
        esperar(lambda: "mesa" in self.recibidos(f))
        with mock.patch.object(big, "NAMED_LIFE_NS", 1):
            (aviso,) = esperar(lambda: self.avisos("'mesa' de /tf lleva más de"), 3)
        self.assertIn("Foxglove lo sigue dibujando donde estaba. Repítelo, o decláralo como [[frame]]", aviso)

    def test_nadie_miraba_tf_y_nada_caduco(self):
        """Mientras nadie mira /tf no se lee: que un marco no llegue no quiere decir que se dejó de publicar."""
        f = self.con_arbol()
        self.mandar("/tf", tf(("odom", "mesa")))
        esperar(lambda: "mesa" in self.recibidos(f))
        (sid,) = f.subs
        self.b._fox_op(f.c, json.dumps({"op": "unsubscribe", "subscriptionIds": [sid]}))
        with mock.patch.object(big, "NAMED_LIFE_NS", 10**8), mock.patch.object(live, "CHECK_PERIOD_S", 0.02):
            time.sleep(0.2)
            self.foxglove("/tf")
            esperar(lambda: not self.b.foxglove.named_frames.known)
            time.sleep(0.05)
        self.assertEqual(self.panel.logs.lineas, [])

    def test_por_que_va_como_datos_se_arregla_y_vuelve(self):
        ahora = [0]
        self.b.foxglove.notices._clock = lambda: ahora[0]
        bueno, malo = dos_ruedas(), dos_ruedas()
        malo.topics = []
        self.anunciar("/meta", msgs.Pose)
        self.anunciados["/meta"] = msgs.Pose
        f = self.foxglove("/meta")
        for k, arbol in enumerate((malo, bueno, malo)):
            ahora[0] = k * 100 * 10**9
            with mock.patch.object(live, "TREE_PERIOD_S", 0.0):
                self.arbol(arbol)
            f.leer()                                       # al cambiar de tipo es otro canal: se suscribe otra vez
            self.mandar("/meta", POSE)
        self.assertEqual(len(self.avisos("robot.toml no dice en qué marco")), 2)

    def test_dos_nodos_con_el_mismo_marco(self):
        f = self.con_arbol()
        for k in range(4):
            self.mandar("/tf", tf(("odom", "caja", V(k, 0, 0), Q())), source=1)
            self.mandar("/tf", tf(("odom", "caja", V(50 + k, 0, 0), Q())), source=2)
        esperar(lambda: self.recibidos(f).get("caja") == ("odom", 3))
        esperar(lambda: not self.b.foxglove.busy)
        self.assertEqual([m["transforms"][0]["translation"]["x"] for _, m in f.mensajes("/tf")
                          if m["transforms"][0]["child_frame_id"] == "caja"], [0, 1, 2, 3], "un marco, un dueño")
        self.assertEqual(len(self.avisos("dos nodos publican el marco 'caja' en /tf")), 1)
        esperar(lambda: self.b.info()["dropped"] == 4)

    def test_un_marco_de_tf_sin_timestamp(self):
        f = self.con_arbol()
        self.mandar("/tf", tf(("odom", "caja"), t=0))
        esperar(lambda: "caja" in self.recibidos(f))
        self.assertEqual(len(self.avisos("el marco 'caja' trae timestamp = 0, o sea 1970")), 1)

    def test_un_mensaje_enorme_no_se_lee(self):
        f = self.con_arbol()
        muchos = msgs.FrameTransforms([FT(0, "odom", f"m{k}", V(), Q()) for k in range(20_000)])
        self.mandar("/tf", muchos)
        esperar(lambda: self.avisos("un mensaje de /tf mide"))
        self.assertNotIn("m0", self.recibidos(f))


class TestNamedFrames(unittest.TestCase):
    def setUp(self):
        self.n, self.dicho = big.NamedFrames(), {}
        payload = wire.parse(wire.encode(dos_ruedas(), 1, topic="/frames"))[1]
        self.tree = ff.read_tree(payload)

    def meter(self, *nombres, ahora=0, padre="odom", quien=1):
        return len(self.n.accept(wire_row(tf(*((padre, n) for n in nombres)))["transforms"], self.tree, ahora,
                                 self.decir, quien))

    def decir(self, k, texto):
        if texto:
            self.dicho[k] = texto
        else:
            self.dicho.pop(k, None)

    def test_2000_a_la_vez_y_caducan(self):
        tope = LIST_MAX
        self.assertEqual(self.meter(*(f"m{k}" for k in range(tope))), tope)
        self.assertEqual((self.meter("otro"), list(self.dicho)), (0, ["tf-lleno"]))
        self.assertEqual((self.meter("m0", "m5"), self.dicho), (2, {}), "los que ya estaban, sí")
        self.assertEqual(self.meter("m0", "m1", ahora=9_000_000_000), 2)
        self.assertEqual(self.meter("otro", ahora=11_000_000_000), 1, "los que dejaron de llegar hacen lugar")
        self.assertEqual(set(self.n.known), {"m0", "m1", "otro"})
        self.assertEqual(self.meter(*(f"n{k}" for k in range(tope + 1)), ahora=30_000_000_000), tope)

    def test_uno_que_ahora_esta_en_robot_toml_no_caduco(self):
        """Llegó por /tf antes que /frames. Que ya no se repita es lo correcto; si se repite, son dos dueños."""
        con_arbol, self.tree = self.tree, None
        self.meter("imu", "caja")
        self.tree = con_arbol
        self.n.expire(11_000_000_000, self.decir, self.tree)
        self.assertEqual((self.n.known, list(self.dicho)), ({}, [("tf", "caducó", "caja")]))
        self.dicho.clear()
        self.tree = None
        self.meter("imu", ahora=12_000_000_000)
        self.tree = con_arbol
        self.assertEqual(self.meter("imu", ahora=12_500_000_000), 0)
        self.assertEqual((self.n.known, list(self.dicho)), ({}, [("tf", "declarado", "imu")]))
        self.n.expire(30_000_000_000, self.decir, None)
        self.assertEqual(list(self.dicho), [("tf", "declarado", "imu")])

    def test_un_padre_que_dejo_de_llegar(self):
        self.meter("mesa")
        self.assertEqual(self.meter("vaso", padre="mesa", ahora=9_000_000_000), 1)
        self.assertEqual(self.meter("vaso", padre="mesa", ahora=12_000_000_000), 0)
        self.assertIn("llega hasta 'mesa', que lleva más de 10 s sin repetirse en /tf. Repítelo",
                      self.dicho["tf", "suelto", "vaso"], "y no «no está en /tf»")
        self.assertIn("'mesa' de /tf lleva más de 10 s sin repetirse", self.dicho["tf", "caducó", "mesa"])
        self.meter("mesa", ahora=12_000_000_000)
        self.assertEqual(self.meter("vaso", padre="mesa", ahora=12_000_000_000), 1)
        self.assertEqual(self.dicho, {}, "ya se arregló")

    def test_un_dueno_a_la_vez(self):
        s = 1_000_000_000
        self.assertEqual((self.meter("a", quien=1), self.meter("a", quien=2, ahora=s)), (1, 0))
        self.assertEqual(self.dicho, {}, "todavía puede ser un nodo que se reinició")
        self.assertEqual([self.meter("a", quien=2, ahora=k * s) for k in (2, 3, 4)], [0, 1, 1], "a los 3 s, el nuevo")
        self.assertEqual((self.dicho, self.n.left_out), ({}, 2), "un reinicio no se avisa")
        self.assertEqual((self.meter("a", quien=1, ahora=5 * s), self.meter("a", quien=2, ahora=6 * s)), (0, 1))
        self.assertIn("dos nodos publican el marco 'a'", self.dicho["tf", "dueños", "a"])
        self.meter("a", quien=2, ahora=7 * s)
        self.assertEqual(self.dicho, {})

    def test_dos_nodos_por_turnos_lentos(self):
        """Cada uno calla más de 3 s: los dos entran, y al volver el primero se ve que son dos."""
        s = 1_000_000_000
        self.assertEqual([self.meter("a", quien=1 + k % 2, ahora=4 * k * s) for k in range(3)], [1, 1, 1])
        self.assertIn(("tf", "dueños", "a"), self.dicho)

    def test_un_marco_que_cambia_de_padre_a_cada_rato(self):
        s = 1_000_000_000
        for k in range(3):                                 # tomó algo y lo soltó: bien
            self.meter("a", padre=("odom", "base_link")[k % 2], ahora=k * s)
        self.assertEqual(self.dicho, {})
        self.assertEqual(self.meter("a", padre="base_link", ahora=3 * s), 1, "se manda, y se dice")
        self.assertIn("entre 'odom' y 'base_link'", self.dicho["tf", "padre", "a"])

    def test_el_reloj_regresa(self):
        """Una simulación que empieza otra vez: se olvida lo de antes, sin decir que caducó."""
        self.meter("a", ahora=100_000_000_000)
        self.assertEqual((self.meter("b", ahora=5), set(self.n.known), self.dicho), (1, {"b"}, {}))

    def test_lo_que_espera_a_frames_tiene_tope(self):
        fila = wire_row(tf(("odom", "x")))["transforms"][0]
        for k in range(3 * LIST_MAX):
            self.n.hold([{**fila, "child_frame_id": f"m{k}"}], 1)
        self.assertEqual((len(self.n.held), list(self.n.held)[-1]), (LIST_MAX, f"m{3 * LIST_MAX - 1}"))
        for k in range(20):
            self.n.hold([{**fila, "child_frame_id": f"{k}" * 100_000}], 1)
        self.assertLessEqual(sum(map(len, self.n.held)), big.MAX_TF_BYTES)
        self.assertGreater(self.n.left_out, 0)

    def test_los_avisos_tienen_tope(self):
        for k in range(50):
            self.meter(f"x/{k}")
            self.meter(f"s{k}", padre="nadie")
        self.assertEqual(len(self.dicho), 2 * big.NOTICES)
        self.assertEqual(sum("ya no los digo" in t for t in self.dicho.values()), 2)

    def test_una_cadena_de_2000_no_cuesta_un_cuadrado(self):
        cadena = [("odom", "c0")] + [(f"c{k}", f"c{k + 1}") for k in range(LIST_MAX - 1)]
        filas = wire_row(tf(*reversed(cadena)))["transforms"]
        t0 = time.monotonic()
        self.assertEqual(len(self.n.accept(filas, self.tree, 0, lambda k, t: t and self.fail(t))), LIST_MAX)
        self.assertLess(time.monotonic() - t0, 1.0)

    def test_un_ciclo_no_borra_lo_que_se_sabia(self):
        self.meter("a")
        self.meter("b", padre="a")
        self.assertEqual(self.meter("a", padre="b"), 0)
        self.assertIn("un ciclo", self.dicho["tf", "suelto", "a"])
        self.assertEqual(self.meter("b", padre="a"), 1, "a sigue en odom")

    def test_dos_padres_en_un_mensaje(self):
        out = self.n.accept(wire_row(tf(("nadie", "a"), ("odom", "a")))["transforms"], self.tree, 0,
                            lambda k, t: self.dicho.update({k: t}))
        self.assertEqual([json.loads(x)["parent_frame_id"] for x in out], ["odom"])
        self.assertIn("vale el último, 'odom'", self.dicho["tf", "dos padres", "a"])

    def test_al_azar_nunca_hay_un_ciclo_ni_un_marco_suelto(self):
        """Contra la definición: siguiendo los padres de lo que pasó se llega siempre a un marco de robot.toml."""
        azar = random.Random(11)
        nombres = ["odom", "base_link", "nadie", *"abcdefgh"]
        for _ in range(2000):
            n, padres = big.NamedFrames(), {}
            for paso in range(4):
                marcos = [(azar.choice(nombres), azar.choice(nombres)) for _ in range(azar.randint(1, 8))]
                out = n.accept(wire_row(tf(*marcos))["transforms"], self.tree, paso, lambda *a: None)
                for x in map(json.loads, out):
                    padres[x["child_frame_id"]] = x["parent_frame_id"]       # lo que Foxglove ya sabe
                for hijo in padres:
                    visto = [hijo]
                    self.assertNotIn(hijo, ("odom", "base_link"))
                    donde = padres[hijo]
                    while donde not in ("odom", "base_link"):
                        self.assertNotIn(donde, visto)
                        self.assertIn(donde, padres)
                        visto.append(donde)
                        donde = padres[donde]


class TestExportGrandes(_Export):
    """agmen export --foxglove: lo mismo que en vivo."""

    def test_los_grandes_y_el_tf(self):
        ms = [(0, "/frames", dos_ruedas()), *((1 + k, t, m) for k, (t, m) in enumerate(GRANDES.items())), (8, "/plan", PLAN),
              (9, "/tf", tf(("odom", "caja"), ("odom", "imu", V(99, 0, 0), Q()), t=T0)), (10, "/tf", tf(("caja", "tapa")))]
        n, tipos, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual(n, 1 + len(GRANDES) + 1)
        self.assertEqual(tipos, {"/frames": ["FrameTree"], "/tf": ["foxglove.FrameTransforms"], "/plan": ["JointTrajectory"],
                                 **{t: [f"foxglove.{type(m).LAYOUT.name}"] for t, m in GRANDES.items()}})
        for t, m in GRANDES.items():
            (_, x), = datos[t]
            self.assertEqual(errores(x, oficial(tipos[t][0])), [])
            row = wire_row(m)
            self.assertEqual(x, json_estricto(fox.view_of(t, type(m).LAYOUT, None).json(row, 0)))
        self.assertEqual(datos["/plan"][0][1], PLAN_JSON)
        marcos = {x["child_frame_id"]: x for _, m in datos["/tf"] for x in m["transforms"]}
        self.assertEqual(set(marcos), {"imu", "camara", "camara_optical", "caja", "tapa"})
        self.assertEqual(marcos["imu"]["translation"]["x"], 0.05, "gana robot.toml")
        self.assertEqual((err.count("⚠"), err.count("se mide en el marco"), err.count("no completos: 1")), (6, 4, 1), err)
        self.assertIn("/tf trae el marco 'imu', que ya está en robot.toml", err)

    def test_solo_el_tf(self):
        path = self.grabar([(0, "/frames", dos_ruedas()), (1, "/tf", tf(("odom", "caja")))])
        _, tipos, datos, err = self.exportar(path, ["/tf"])
        self.assertEqual((list(tipos), [x["child_frame_id"] for _, m in datos["/tf"] for x in m["transforms"]]), (["/tf"], ["caja"]))
        self.assertIn("no escribo los marcos de robot.toml en /tf: agrega /frames", err)
        _, _, _, err = self.exportar(path, ["/frames"])
        self.assertIn("en /tf faltan los marcos que mueven '/tf'", err)

    def test_sin_frames_y_sin_mensajes(self):
        _, tipos, datos, err = self.exportar(self.grabar([(0, "/tf", tf(("mundo", "caja")))]))
        self.assertEqual((tipos, len(datos["/tf"])), ({"/tf": ["foxglove.FrameTransforms"]}, 1))
        self.assertEqual((err.count("\n"), err.count("sin revisar de qué cuelgan: no ha llegado /frames")), (1, 1))

    def test_los_avisos_de_en_vivo_tambien(self):
        c = camino()
        c.poses[1].orientation = Q(0, 0, 0, 0)
        a = dos_ruedas()
        ms = [(0, "/frames", a), (1, "/laser", laser(intensities=[1.0, 2.0, 3.0, 4.0, math.nan], timestamp=0, frame_id="camra")),
              (2, "/camino", c), (3, "/tf_static", tf(("odom", "x"))), (4, "/objetos", tf(("odom", "x"))),
              (5, "/nube", nube(frame_id="")), (6, "/mapa", mapa(frame_id="caja")), (7, "/tf", tf(("odom", "caja"))),
              (8, "/tf", tf(("odom", "caja")), 2), (9, "/tf", tf(("odom", "caja"))), (11_000, "/frames", a)]
        n, tipos, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual((n, tipos["/tf_static"], tipos["/objetos"], tipos["/camino"]),
                         (7, ["FrameTransforms"], ["FrameTransforms"], ["foxglove.PosesInFrame"]))
        self.assertNotIn("/camino", datos)
        self.assertEqual(datos["/laser"][0][1]["intensities"], [])
        for texto in ("'/laser': 1 lectura mala (NaN) se ve", "'/laser': sus intensities", "'/laser': su timestamp es 0",
                      "'/laser' se mide en el marco 'camra', que no está en /frames ni en /tf", "¿Quisiste decir 'camara'?",
                      "'/camino': 1 de sus 3 poses no sirven; la primera es poses[1]", "'/tf_static' (FrameTransforms) como datos",
                      "'/objetos' (FrameTransforms) como datos", "'/nube' llega con frame_id vacío",
                      "dos nodos publican el marco 'caja'", "'caja' de /tf lleva más de 10 s", "no se escribieron, o no completos: 2"):
            self.assertEqual(err.count(texto), 1, (texto, err))
        self.assertEqual(err.count("⚠"), 11, err)


class TestAvisos(unittest.TestCase):
    """Una vez por motivo; otra, si se arregló y volvió a pasar tras 60 s."""

    def setUp(self):
        self.ahora, self.dicho = 0, []
        self.n = fox.Notices(self.dicho.append, lambda: self.ahora)

    def pasa(self, seg, found):
        self.ahora = seg * 10**9
        self.n.message("/x", found)

    def test_otra_vez_solo_si_se_arreglo_y_volvio_tras_60_s(self):
        for seg in range(0, 200, 10):                      # sin parar: una vez
            self.pasa(seg, {"pose": "mal"})
        self.assertEqual(self.dicho, ["mal"])
        self.pasa(200, {})
        self.pasa(249, {"pose": "a los 59 s"})             # la última fue a los 190
        self.pasa(250, {})
        self.assertEqual(self.dicho, ["mal"])
        self.pasa(309, {"pose": "otra vez"})
        self.assertEqual(self.dicho, ["mal", "otra vez"])
        self.pasa(310, {"pose": "otra vez", "otro": "otro motivo"})
        self.assertEqual(self.dicho, ["mal", "otra vez", "otro motivo"])
        self.assertEqual((self.n.total, self.n.texts), (24, ["mal", "otro motivo"]), "cuenta todas; a quien llega, sin repetir")

    def test_las_repeticiones_no_gastan_el_tope(self):
        for k in range(3 * fox.MAX_NOTICES):
            self.pasa(k * 100, {"pose": "mal"})
            self.pasa(k * 100 + 1, {})
        self.assertEqual((len(self.dicho), len(self.n.texts), len(self.n.keys)), (3 * fox.MAX_NOTICES, 1, 1))


for _nombre in [n for n in dir(_Export) if n.startswith("test_")]:
    setattr(TestExportGrandes, _nombre, None)
del _nombre, _Export

if __name__ == "__main__":
    sys.exit(unittest.main())
