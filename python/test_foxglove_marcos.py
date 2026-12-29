"""Foxglove con los mensajes chicos y los marcos (RFC 0013 §3.10), en vivo y en agmen export --foxglove.

- Lo que se manda cumple el esquema OFICIAL de Foxglove (una copia, con su origen y su licencia, en
  tests/vectors/foxglove/), y los esquemas que anuncia Agmen no contradicen al oficial.
- El tiempo sale del sobre; el marco y los nombres, de /frames. Lo que falta no se inventa, y se dice una vez.
- Las transformaciones dan lo mismo que una cuenta independiente con matrices (NumPy).
- Sin Foxglove, ni un cálculo; un cliente que no lee no frena a nadie; un árbol nuevo entra sin reconectar.
- Un árbol o un mensaje hostil no tumba al puente.

    python -m unittest discover -s python
"""

import base64
import contextlib
import io
import json
import math
import os
import random
import re
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from agmen import _mcap, msgs, schema, wire
from agmen import frames_math as fm
from agmen.frames_tree import LIST_MAX, BadTree, checked_tree
from agmen.panel import bridge as bridge_mod
from agmen.panel import foxglove as fox
from agmen.panel import foxglove_frames as ff
from agmen.panel import foxglove_live as live
from agmen.recording import Recording

try:
    import numpy as np
except ImportError:
    np = None

ROOT = Path(__file__).resolve().parent.parent
ESQUEMAS = ROOT / "tests" / "vectors" / "foxglove"
T0 = 1_700_000_000_123_456_789
MS = 1_000_000
F, V, Q = msgs.Frame, msgs.Vector3, msgs.Quaternion
FIXED, TOPIC, JOINT = msgs.FrameKind.FIXED, msgs.FrameKind.TOPIC, msgs.FrameKind.JOINT


def oficial(nombre: str) -> dict:
    return json.loads((ESQUEMAS / f"{nombre.removeprefix('foxglove.')}.json").read_text(encoding="utf-8"))


def errores(valor, esquema: dict, en: str = "$") -> list[str]:
    """Un validador de JSON Schema chico: lo que usan los esquemas de Foxglove. Además no acepta campos que el
    esquema no tenga: Foxglove los ignoraría sin decir nada. Lo que no conoce del esquema, lo dice."""
    if "oneOf" in esquema:                 # un enum de Foxglove
        return [] if type(valor) is int and valor in [x["const"] for x in esquema["oneOf"]] else [f"{en}: {valor!r} no está"]
    raros = set(esquema) - {"type", "properties", "required", "items", "minimum", "maximum", "minItems", "maxItems",
                            "title", "description", "$comment", "$schema", "contentEncoding"}
    out = [f"{en}: el validador no conoce {raros}"] if raros else []
    tipo = esquema["type"]
    if tipo == "object":
        if not isinstance(valor, dict):
            return [f"{en}: no es un objeto"]
        out += [f"{en}: falta {k}" for k in esquema.get("required", ()) if k not in valor]
        for k, v in valor.items():
            if k in esquema["properties"]:
                out += errores(v, esquema["properties"][k], f"{en}.{k}")
            else:
                out.append(f"{en}: sobra {k}")
    elif tipo == "array":
        if not isinstance(valor, list):
            return [f"{en}: no es una lista"]
        if not esquema.get("minItems", 0) <= len(valor) <= esquema.get("maxItems", len(valor)):
            out.append(f"{en}: trae {len(valor)} elementos")
        for i, v in enumerate(valor):
            out += errores(v, esquema["items"], f"{en}[{i}]")
    elif tipo == "string":
        if not isinstance(valor, str):
            out.append(f"{en}: no es texto")
        elif esquema.get("contentEncoding") == "base64":
            try:
                base64.b64decode(valor, validate=True)
            except ValueError as e:
                out.append(f"{en}: no es base64: {e}")
    elif isinstance(valor, bool) or not isinstance(valor, int if tipo == "integer" else (int, float)):
        out.append(f"{en}: {valor!r} no es {tipo}")
    elif not esquema.get("minimum", valor) <= valor <= esquema.get("maximum", valor):
        out.append(f"{en}: {valor} fuera de rango")
    return out


def json_estricto(data: bytes):
    def no(c):
        raise ValueError(f"{c} no es JSON")
    return json.loads(data, parse_constant=no)


class FalsoWS:
    """Lo que el puente le mandaría a un Foxglove, en orden."""

    def __init__(self, acepta=True):
        self.acepta, self.textos, self.datos, self.dropped = acepta, [], [], 0
        self.cabe = True                   # ¿alcanza la red para lo grande?

    def send_text(self, t):
        self.textos.append(json.loads(t))

    def retry(self, key):
        self.pedidos = [*getattr(self, "pedidos", ()), key]

    def forget(self, key):
        self.pedidos = [*getattr(self, "pedidos", ()), -key]

    def takes(self, key, n):
        return self.cabe

    def send_binary(self, b, keep=False, head=b"", key=None):
        if not self.acepta:
            self.dropped += 1
            return False
        b = head + b
        op, sid, t = live._FOX_DATA.unpack_from(b)
        assert op == 1
        self.datos.append((sid, t, bytes(b[13:])))
        return True


class Logs:
    def __init__(self):
        self.lineas = []

    def add(self, node, text, kind="out"):
        self.lineas.append(text)


class PanelFalso:
    def __init__(self):
        self.logs = Logs()


class Foxglove:
    """Un cliente que hace lo que hace Foxglove: se suscribe por topic y, si un canal se retira y vuelve con otro
    id, se suscribe otra vez. Rechaza (falla) dos canales con el mismo topic."""

    def __init__(self, puente, *topics, acepta=True):
        self.puente, self.topics = puente, topics
        self.ws = FalsoWS(acepta)
        self.c = live.FoxgloveClient(self.ws, "prueba")
        self.canales, self.subs, self.visto, self.sid = {}, {}, 0, 0
        puente.foxglove.connect(self.c)
        self.leer()

    def leer(self):
        while self.visto < len(self.ws.textos):
            m = self.ws.textos[self.visto]
            self.visto += 1
            if m["op"] == "unadvertise":
                for cid in m["channelIds"]:
                    del self.canales[cid]
            elif m["op"] == "advertise":
                for ch in m["channels"]:
                    if ch["topic"] in {c["topic"] for c in self.canales.values()}:
                        raise AssertionError(f"dos canales con el topic {ch['topic']}")
                    self.canales[ch["id"]] = ch
                    if ch["topic"] in self.topics:
                        self.sid += 1
                        self.subs[self.sid] = ch["topic"]
                        err = self.puente._fox_op(self.c, json.dumps({"op": "subscribe", "subscriptions": [
                            {"id": self.sid, "channelId": ch["id"]}]}))
                        assert err is None, err

    def tipo(self, topic):
        self.leer()
        return {c["topic"]: c["schemaName"] for c in self.canales.values()}.get(topic)

    def mensajes(self, topic):
        """[(t, json)] de un topic, revisados contra el esquema oficial si el tipo es de Foxglove."""
        self.leer()
        out = []
        for sid, t, data in list(self.ws.datos):
            if self.subs.get(sid) == topic:
                out.append((t, json_estricto(data)))
        return out

    def limpiar(self):
        self.ws.datos.clear()

    def estados(self):
        return [m["message"] for m in self.ws.textos if m["op"] == "status"]


def esperar(cond, segundos=5.0):
    fin = time.monotonic() + segundos
    while time.monotonic() < fin:
        if v := cond():
            return v
        time.sleep(0.005)
    raise AssertionError("no pasó a tiempo")


class Caso(unittest.TestCase):
    def setUp(self):
        self.panel = PanelFalso()
        self.b = bridge_mod.Bridge(self.panel)
        self.seq = 0
        self.anunciados = {}
        self.foxes = []

    def tearDown(self):
        for f in self.foxes:
            self.b.foxglove.disconnect(f.c)
        esperar(lambda: self.b.foxglove.thread is None)

    def foxglove(self, *topics, acepta=True):
        f = Foxglove(self.b, *topics, acepta=acepta)
        self.foxes.append(f)
        return f

    def anunciar(self, topic, cls, source=1):
        data = wire.encode_announcement(cls.SCHEMA_TEXT if hasattr(cls, "SCHEMA_TEXT") else cls.LAYOUT.text, topic,
                                        source_id=source)
        env, payload = wire.parse(data)
        name, text = wire.read_announcement(env, payload)
        self.b.on_announcement(data, env, name, schema.Layout(text))

    def mandar(self, topic, msg, t=T0, source=1):
        cls = type(msg)
        if self.anunciados.get(topic) is not cls:
            self.anunciados[topic] = cls
            self.anunciar(topic, cls, source)
        self.seq += 1
        data = wire.encode(msg, self.seq, t_data=t, topic=topic, source_id=source)
        env, payload = wire.parse(data)
        self.b.on_data(data, env, payload, cls.LAYOUT)

    def arbol(self, arbol, t=T0, source=1, aplicar=True):
        self.mandar("/frames", arbol, t, source)
        if aplicar and self.b.fox:
            esperar(lambda: not self.b.foxglove.dirty)
            with self.b.foxglove.tree_lock:
                pass

    def avisos(self, texto):
        return [x for x in self.panel.logs.lineas if texto in x]

    def cumple(self, tipo, valor):
        self.assertEqual(errores(valor, oficial(tipo)), [])


def dos_ruedas() -> msgs.FrameTree:
    """El robot de dos ruedas del RFC 0013 §3.11."""
    return msgs.FrameTree(robot="ruedas", profile="real", version=1, frames=[
        F(name="odom"),
        F(name="base_link", parent="odom", kind=TOPIC, topic="/odom"),
        F(name="imu", parent="base_link", translation=V(0.05, 0, 0.03), rotation=Q(0, 0, 1, 0)),
        F(name="camara", parent="base_link", translation=V(0.08, 0, 0.06)),
        F(name="camara_optical", parent="camara", rotation=Q(-0.5, 0.5, -0.5, 0.5)),
    ], joints=[msgs.JointGroup(name="ruedas", state="/ruedas/estado", names=["izquierda", "derecha"])],
        topics=[msgs.TopicFrame("/imu", "imu"), msgs.TopicFrame("/meta", "odom")])


POSE = msgs.Pose(V(1, 2, 3), Q(0, 0, 0.6, 0.8))
POSE_JSON = {"position": {"x": 1.0, "y": 2.0, "z": 3.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.6, "w": 0.8}}
T0_JSON = {"sec": 1_700_000_000, "nsec": 123_456_789}


class TestEsquemas(unittest.TestCase):
    def test_los_anunciados_no_contradicen_al_oficial(self):
        def dentro(mio, suyo, en):
            if "oneOf" in suyo:
                self.assertEqual(mio, {"title": suyo["title"], "oneOf": [
                    {"title": x["title"], "const": x["const"]} for x in suyo["oneOf"]]}, en)
                return
            self.assertEqual(mio.get("contentEncoding"), suyo.get("contentEncoding"), en)
            self.assertEqual(mio["type"], suyo["type"], en)
            if mio["type"] == "object":
                self.assertLessEqual(set(mio["properties"]), set(suyo["properties"]), en)
                self.assertLessEqual(set(suyo.get("required", ())), set(mio["properties"]), en)
                if "required" in mio:
                    self.assertEqual(mio["required"], suyo["required"], en)
                for k, v in mio["properties"].items():
                    dentro(v, suyo["properties"][k], f"{en}.{k}")
            elif mio["type"] == "array":
                dentro(mio["items"], suyo["items"], en + "[]")

        self.assertEqual(set(fox.SCHEMAS), {"foxglove.PoseInFrame", "foxglove.Odometry", "foxglove.JointStates",
                                            "foxglove.FrameTransforms", "foxglove.LaserScan", "foxglove.PointCloud",
                                            "foxglove.Grid", "foxglove.PosesInFrame"})
        for nombre, mio in fox.SCHEMAS.items():
            suyo = oficial(nombre)
            self.assertEqual((mio["title"], suyo["title"]), (nombre, nombre))
            dentro(mio, suyo, nombre)

    def test_el_validador_de_la_prueba_si_rechaza(self):
        e = oficial("PoseInFrame")
        bueno = {"timestamp": T0_JSON, "frame_id": "odom", "pose": POSE_JSON}
        self.assertEqual(errores(bueno, e), [])
        for malo in ({**bueno, "frame_id": None}, {k: v for k, v in bueno.items() if k != "pose"},
                     {**bueno, "otro": 1}, {**bueno, "timestamp": {"sec": 1, "nsec": 10**9}},
                     {**bueno, "timestamp": {"sec": -1, "nsec": 0}},
                     {**bueno, "pose": {**POSE_JSON, "position": {"x": 1.0, "y": None, "z": 0.0}}}):
            self.assertTrue(errores(malo, e), malo)

    def test_un_tipo_propio_con_el_mismo_nombre_no_se_toca(self):
        arbol = ff.Tree(frame_of={"/x": "odom"}, joints={"/x": ["a", "b"]})
        for texto in ("Pose{f64 x;f64 y}", "JointState{f32[2] position}", "Odometry{f64 x}",
                      "JointState{f32[2] position;f32[3] velocity;f32[2] effort}"):
            lay = schema.Layout(texto)
            v = fox.view_of("/x", lay, arbol)
            self.assertEqual((v.name, v.why), (lay.name, ""))


class TestMensajesChicos(Caso):
    def test_pose_odometria_y_articulaciones(self):
        f = self.foxglove("/meta", "/odom", "/ruedas/estado", "/imu")
        self.arbol(dos_ruedas())
        self.mandar("/meta", POSE)
        self.mandar("/odom", msgs.Odometry(POSE, V(0.5, 0, 0), V(0, 0, 0.25)))
        self.mandar("/ruedas/estado", msgs.JointState[2](position=[1.5, -2.0], velocity=[0.5, 0.25]))
        self.mandar("/imu", msgs.Imu())
        self.assertEqual({t: f.tipo(t) for t in ("/meta", "/odom", "/ruedas/estado", "/imu", "/tf")},
                         {"/meta": "foxglove.PoseInFrame", "/odom": "foxglove.Odometry",
                          "/ruedas/estado": "foxglove.JointStates", "/imu": "Imu", "/tf": "foxglove.FrameTransforms"})
        # Se anunciaron después del árbol, y Foxglove se suscribió al leer: se mandan otra vez.
        self.mandar("/meta", POSE)
        self.mandar("/odom", msgs.Odometry(POSE, V(0.5, 0, 0), V(0, 0, 0.25)))
        self.mandar("/ruedas/estado", msgs.JointState[2](position=[1.5, -2.0], velocity=[0.5, 0.25]))
        ((t, m),) = f.mensajes("/meta")
        self.assertEqual((t, m), (T0, {"timestamp": T0_JSON, "frame_id": "odom", "pose": POSE_JSON}))
        self.cumple("PoseInFrame", m)
        ((t, m),) = f.mensajes("/odom")
        self.assertEqual((t, m), (T0, {"timestamp": T0_JSON, "frame_id": "odom", "body_frame_id": "base_link",
                                       "pose": POSE_JSON, "linear_velocity": {"x": 0.5, "y": 0.0, "z": 0.0},
                                       "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.25}}))
        self.cumple("Odometry", m)
        ((t, m),) = f.mensajes("/ruedas/estado")
        # El par no se midió (NaN): en Foxglove es opcional, y no va.
        self.assertEqual((t, m), (T0, {"timestamp": T0_JSON, "joints": [
            {"name": "izquierda", "position": 1.5, "velocity": 0.5},
            {"name": "derecha", "position": -2.0, "velocity": 0.25}]}))
        self.cumple("JointStates", m)
        self.assertEqual(self.panel.logs.lineas, [])

    def test_pose_que_mueve_un_marco_se_mide_en_su_padre(self):
        a = msgs.FrameTree(frames=[F(name="map"), F(name="odom", parent="map", kind=TOPIC, topic="/loc")])
        self.arbol(a)
        f = self.foxglove("/loc")
        self.mandar("/loc", POSE)
        f.leer()
        self.mandar("/loc", POSE)
        self.assertEqual(f.mensajes("/loc")[-1][1]["frame_id"], "map")

    def test_velocidad_sin_medir_y_pose_con_nan(self):
        self.arbol(dos_ruedas())
        self.anunciar("/odom", msgs.Odometry)
        f = self.foxglove("/odom", "/tf")
        nan = math.nan
        f.limpiar()
        self.mandar("/odom", msgs.Odometry(POSE, V(nan, 0, 0), V(0, 0, 1)))
        ((_, m),) = f.mensajes("/odom")
        self.assertNotIn("linear_velocity", m)
        self.assertEqual(m["angular_velocity"]["z"], 1.0)
        self.cumple("Odometry", m)
        self.assertEqual(len(f.mensajes("/tf")), 1)
        f.limpiar()
        for _ in range(5):
            self.mandar("/odom", msgs.Odometry(msgs.Pose(V(1, nan, 0), Q()), V(), V()))
            self.mandar("/odom", msgs.Odometry(msgs.Pose(V(1, 0, 0), Q(0, 0, 0, 1.01)), V(), V()))
        self.assertEqual(f.mensajes("/odom"), [], "la misma regla que en /tf: un cuaternión que no mide 1 no se manda")
        self.assertEqual(self.b.info()["dropped"], 20, "10 en /odom y 10 en /tf")
        self.assertEqual([x for x in f.mensajes("/tf") if "base_link" == x[1]["transforms"][0]["child_frame_id"]], [])
        (aviso,) = self.avisos("'/odom': su pose no sirve (")
        self.assertIn("lo que ahí se ve es el último bueno", aviso)
        self.assertEqual(len(self.avisos("el marco 'base_link' no se manda")), 1)

    def test_sin_arbol_como_hoy_y_se_dice_una_vez(self):
        for topic, msg in (("/odom", msgs.Odometry(POSE, V(), V())), ("/meta", POSE),
                           ("/ruedas/estado", msgs.JointState[2](position=[1, 2]))):
            self.mandar(topic, msg)
        f = self.foxglove("/odom", "/meta", "/ruedas/estado")
        self.assertEqual([f.tipo(t) for t in ("/odom", "/meta", "/ruedas/estado", "/tf")],
                         ["Odometry", "Pose", "JointState", None])
        self.mandar("/meta", POSE)
        self.assertEqual(f.mensajes("/meta"), [(T0, POSE_JSON)])
        self.assertEqual(self.panel.logs.lineas, [], "al arrancar, /frames puede tardar: todavía no se dice")
        with mock.patch.object(live, "NO_TREE_S", 0.0):
            for _ in range(5):
                self.mandar("/meta", POSE)
                self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
        self.assertEqual(len(self.avisos("no ha llegado /frames")), 1)
        self.assertEqual(len(self.panel.logs.lineas), 1)
        self.assertEqual(len(f.estados()), 1, "Foxglove también lo dice, en su lista de problemas")

    def test_topic_que_no_esta_en_el_arbol(self):
        self.arbol(dos_ruedas())
        casos = {"/otra": (POSE, "Pose", "no dice en qué marco"),
                 "/odom2": (msgs.Odometry(POSE, V(), V()), "Odometry", "ningún [[frame]] de robot.toml lleva topic"),
                 "/brazo": (msgs.JointState[2](), "JointState", "ningún [[joints]]"),
                 "/ruedas/estado": (msgs.JointState[3](), "JointState", "trae 3 articulaciones y robot.toml nombra 2")}
        for topic, (msg, _, _) in casos.items():
            self.mandar(topic, msg)
        f = self.foxglove(*casos)
        for _ in range(3):
            for topic, (msg, _, _) in casos.items():
                self.mandar(topic, msg)
        for topic, (msg, tipo, aviso) in casos.items():
            with self.subTest(topic):
                self.assertEqual(f.tipo(topic), tipo)
                self.assertEqual(len(f.mensajes(topic)), 3)
                self.assertNotIn("frame_id", f.mensajes(topic)[0][1])
                self.assertEqual(len([x for x in self.avisos(aviso) if f"'{topic}'" in x]), 1)

    def test_el_aviso_de_la_odometria_dice_como_arreglarlo(self):
        a = dos_ruedas()
        a.topics = [msgs.TopicFrame("/ruedas/odom", "base_link")]
        self.arbol(a)
        for topic in ("/visual", "/ruedas/odom"):
            self.anunciar(topic, msgs.Odometry)
        self.foxglove("/visual", "/ruedas/odom")
        for topic in ("/visual", "/ruedas/odom"):
            self.mandar(topic, msgs.Odometry(POSE, V(), V()))
        (visual, ruedas) = self.avisos("Agrega un [[frame]] propio con ese topic")
        self.assertIn('name = "base_link_ruedas", parent = \'odom\', topic = \'/visual\'', visual)
        self.assertNotIn("quita frame", visual)
        self.assertIn('parent = \'base_link\', topic = \'/ruedas/odom\', y quita frame del [[topic]]', ruedas)

    def test_un_marco_que_quedo_fuera_no_se_usa(self):
        """F5: un marco declarado, pero fuera del árbol, no sirve de frame_id: Foxglove no sabría dónde está."""
        a = dos_ruedas()
        a.frames += [F(name="perdido", parent="nada"),
                     F(name="roto", parent="odom", translation=V(math.nan, 0, 0)),
                     F(name="hijo", parent="perdido", kind=TOPIC, topic="/hijo")]
        a.topics += [msgs.TopicFrame("/p", "perdido"), msgs.TopicFrame("/r", "roto")]
        self.arbol(a)
        topics = {"/p": "perdido", "/r": "roto", "/hijo": "hijo", "/meta": None}
        for t in topics:
            self.anunciar(t, msgs.Pose)
        f = self.foxglove(*topics)
        for t in topics:
            self.mandar(t, POSE)
        self.assertEqual({t: f.tipo(t) for t in topics},
                         {"/p": "Pose", "/r": "Pose", "/hijo": "Pose", "/meta": "foxglove.PoseInFrame"})
        for t, marco in topics.items():
            if marco:
                self.assertEqual(f.mensajes(t), [(T0, POSE_JSON)])
                self.assertEqual(len(self.avisos(f"{t}' (Pose) como datos, sin dibujarla: su marco '{marco}' no se puede usar")), 1)

    def test_un_joints_que_no_sirve_no_da_nombres(self):
        a = brazo()
        a.joints[0].names = ["j_a", "j_a"]
        self.arbol(a)
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.foxglove("/brazo/estado")
        self.mandar("/brazo/estado", msgs.JointState[2]())
        self.assertEqual(f.tipo("/brazo/estado"), "JointState")
        self.assertEqual(len(self.avisos("no uso el [[joints]] 'brazo'")), 1)
        self.assertEqual(len(self.avisos("sin nombres: su [[joints]], 'brazo', no se puede usar")), 1)

    def test_nadie_mira_nadie_avisa(self):
        self.arbol(dos_ruedas())
        f = self.foxglove()
        self.mandar("/otra", POSE)
        self.assertEqual((f.tipo("/otra"), self.panel.logs.lineas), ("Pose", []))


class TestTf(Caso):
    def test_el_arbol_del_ejemplo_llega_completo(self):
        """RFC 0013 §3.11: odom → base_link → imu, camara → camara_optical."""
        self.arbol(dos_ruedas(), t=T0 + 5)
        self.anunciar("/odom", msgs.Odometry)
        f = self.foxglove("/tf")
        self.mandar("/odom", msgs.Odometry(POSE, V(), V()), t=T0 + 7)
        got = {}
        for t, m in f.mensajes("/tf"):
            self.cumple("FrameTransforms", m)
            for x in m["transforms"]:
                self.assertEqual(x["timestamp"]["sec"] * 10**9 + x["timestamp"]["nsec"], t)
                got[x["child_frame_id"]] = (x["parent_frame_id"], t, tuple(x["translation"].values()),
                                            tuple(x["rotation"].values()))
        self.assertEqual(got, {
            "base_link": ("odom", T0 + 7, *fm.pose_of(POSE)),
            "imu": ("base_link", T0 + 5, (0.05, 0, 0.03), (0, 0, 1, 0)),
            "camara": ("base_link", T0 + 5, (0.08, 0, 0.06), (0, 0, 0, 1)),
            "camara_optical": ("camara", T0 + 5, (0, 0, 0), (-0.5, 0.5, -0.5, 0.5))})
        self.assertEqual(self.panel.logs.lineas, [])

    def test_los_tres_tipos_que_mueven_un_marco(self):
        a = msgs.FrameTree(frames=[F(name="map"), *(F(name=n, parent="map", kind=TOPIC, topic="/" + n) for n in "abcd")])
        self.arbol(a)
        f = self.foxglove("/tf")
        self.mandar("/a", POSE)
        self.mandar("/b", msgs.Transform(V(1, 2, 3), Q(0, 0, 0.6, 0.8)))
        self.mandar("/c", msgs.Odometry(POSE, V(), V()))
        for _ in range(3):
            self.mandar("/d", msgs.Twist())
        got = [x for _, m in f.mensajes("/tf") for x in m["transforms"]]
        self.assertEqual([x["child_frame_id"] for x in got], ["a", "b", "c"])
        for x in got:
            self.assertEqual(x["translation"], POSE_JSON["position"])
            for k, v in POSE_JSON["orientation"].items():
                self.assertAlmostEqual(x["rotation"][k], v, places=15)
        (aviso,) = self.panel.logs.lineas
        self.assertIn("'/d' mueve al marco 'd', pero llega con el tipo 'Twist'", aviso)

    def test_el_cuaternion_se_manda_midiendo_1(self):
        """Se acepta hasta una milésima de diferencia, pero lo que sale mide 1 (los fijos, los de topics y los de
        articulaciones)."""
        q = Q(0.6003, 0, 0, 0.8004)
        a = brazo()
        a.frames[1].rotation = a.frames[3].rotation = q
        a.frames.append(F(name="t", parent="base", kind=TOPIC, topic="/t"))
        self.arbol(a)
        for topic, cls in (("/t", msgs.Transform), ("/brazo/estado", msgs.JointState[2])):
            self.anunciar(topic, cls)
        f = self.foxglove("/tf")
        self.mandar("/t", msgs.Transform(V(), q))
        self.mandar("/brazo/estado", msgs.JointState[2](position=[1, 0]))
        got = esperar(lambda: {x["child_frame_id"]: x["rotation"] for _, m in f.mensajes("/tf")
                                     for x in m["transforms"]} if len(f.ws.datos) >= 3 else None)
        self.assertEqual(set(got), {"a", "b", "punta", "t"})
        for nombre, r in got.items():
            self.assertAlmostEqual(math.hypot(*r.values()), 1.0, places=14, msg=nombre)

    def test_fijos_una_vez_por_segundo_y_al_suscribirse(self):
        self.arbol(dos_ruedas())
        with mock.patch.object(live, "FIXED_PERIOD_S", 0.2):
            f = self.foxglove("/tf")
            self.assertEqual(len(f.mensajes("/tf")), 1, "de una vez")
            self.arbol(dos_ruedas(), t=T0 + 9)           # el mismo árbol: solo cambia el tiempo
            time.sleep(1.1)
        n = len(f.mensajes("/tf"))
        self.assertTrue(4 <= n <= 7, n)
        for t, m in (f.mensajes("/tf")[0], f.mensajes("/tf")[-1]):       # los dos tiempos, el de afuera y el del JSON
            self.assertEqual(len(m["transforms"]), 3)
            for x in m["transforms"]:
                self.assertEqual(x["timestamp"], {"sec": t // 10**9, "nsec": t % 10**9})
        self.assertEqual(f.mensajes("/tf")[-1][0], T0 + 9)

    def test_articulaciones_30_por_segundo_y_la_ultima_llega(self):
        a = brazo()
        self.arbol(a)
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.foxglove("/tf")
        f.limpiar()
        t0 = time.monotonic()
        for k in range(400):
            self.mandar("/brazo/estado", msgs.JointState[2](position=[k / 100, 0]), t=T0 + k)
            time.sleep(0.002)
        dura = time.monotonic() - t0
        esperar(lambda: f.mensajes("/tf")[-1][0] == T0 + 399)      # aunque ya no llegue nada más
        n = len([m for _, m in f.mensajes("/tf") if m["transforms"][0]["child_frame_id"] == "a"])
        self.assertLessEqual(n, dura * 30 + 2)
        self.assertGreater(n, dura * 30 * 0.4)

    def test_nan_en_una_articulacion(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.foxglove("/tf")
        for k in range(3):
            f.limpiar()
            self.mandar("/brazo/estado", msgs.JointState[2](position=[math.nan, 0.5]), t=T0 + k)
            (x,) = esperar(lambda: [x for _, m in f.mensajes("/tf") for x in m["transforms"]
                                    if x["child_frame_id"] in "ab"])
            self.assertEqual(x["child_frame_id"], "b", "el que sí tiene posición, llega")
        self.assertEqual(len(self.avisos("la articulación 'j_a' llega sin posición")), 1)
        self.assertEqual(len(self.panel.logs.lineas), 1)

    def test_estado_con_otro_numero_de_articulaciones(self):
        self.arbol(brazo())
        f = self.foxglove("/tf")
        for _ in range(2):
            self.mandar("/brazo/estado", msgs.JointState[3](position=[0, 0, 0]))
            esperar(lambda: self.avisos("mueve marcos con 2 articulaciones"))
        self.assertEqual(len(self.panel.logs.lineas), 1)
        self.assertFalse([1 for _, m in f.mensajes("/tf") for x in m["transforms"] if x["child_frame_id"] in "ab"])

    def test_un_tf_de_otro_tipo_no_se_ofrece_junto_al_de_los_marcos(self):
        self.mandar("/tf", POSE)
        f = self.foxglove("/tf")
        self.assertEqual(f.tipo("/tf"), "Pose", "sin árbol, como cualquier topic")
        self.arbol(dos_ruedas())
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms")
        (aviso,) = self.avisos("el topic /tf llega con el tipo 'Pose' y debe ser FrameTransforms")
        self.assertIn("Publícalo en otro topic", aviso)
        self.arbol(msgs.FrameTree(frames=[F(name="solo")]))
        self.assertEqual(f.tipo("/tf"), "Pose", "un árbol con pura raíz no tiene nada que mandar")


def brazo() -> msgs.FrameTree:
    return msgs.FrameTree(frames=[
        F(name="base"),
        F(name="a", parent="base", kind=JOINT, translation=V(0, 0, 1), joint="j_a", axis=V(0, 0, 1)),
        F(name="b", parent="a", kind=JOINT, joint="j_b", joint_type=msgs.JointType.PRISMATIC, axis=V(1, 0, 0)),
        F(name="punta", parent="b", translation=V(0.1, 0, 0))],
        joints=[msgs.JointGroup(name="brazo", state="/brazo/estado", names=["j_a", "j_b"])])


class TestSinFoxglove(Caso):
    def test_ni_un_calculo(self):
        """Sin Foxglove no se lee el árbol, no se decodifica nada, no hay hilo; y conectado pero sin pedir /tf no se
        calcula ninguna transformación."""
        prohibido = AssertionError("no debía calcularse nada")
        hilos = lambda: [t.name for t in threading.enumerate() if t.name == "panel-foxglove"]   # noqa: E731
        with mock.patch.object(ff, "read_tree", side_effect=prohibido), \
                mock.patch.object(fm, "parent_from_frame", side_effect=prohibido), \
                mock.patch.object(ff, "transforms_json", side_effect=prohibido), \
                mock.patch.object(schema.Layout, "unpack_rows", side_effect=prohibido):
            for k in range(3):
                a = brazo()
                a.version = k                             # distinto cada vez
                self.arbol(a)
                self.mandar("/brazo/estado", msgs.JointState[2](position=[k, 0]))
                self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
            self.assertEqual((hilos(), self.b.foxglove.pending, self.b.foxglove.tree), ([], {}, None))
        f = self.foxglove()
        with mock.patch.object(fm, "parent_from_frame", side_effect=prohibido), \
                mock.patch.object(ff, "transforms_json", side_effect=prohibido), \
                mock.patch.object(schema.Layout, "unpack_rows", side_effect=prohibido):
            for k in range(3):
                self.mandar("/brazo/estado", msgs.JointState[2](position=[k, 0]))
            time.sleep(0.1)
            self.assertEqual(self.b.foxglove.pending, {})
        self.assertEqual(len(hilos()), 1)
        self.foxes.remove(f)
        self.b.foxglove.disconnect(f.c)
        esperar(lambda: not hilos())

    def test_se_va_el_ultimo_y_deja_de_calcular(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.foxglove("/tf")
        self.assertEqual(len(self.b.foxglove.tf_subs), 1)
        self.b._fox_op(f.c, json.dumps({"op": "unsubscribe", "subscriptionIds": [1]}))
        self.mandar("/brazo/estado", msgs.JointState[2](position=[0, 0]))
        self.assertEqual((self.b.foxglove.tf_subs, self.b.foxglove.pending), ([], {}))


class TestArbolNuevo(Caso):
    def test_llega_despues_de_conectarse(self):
        """Foxglove se conecta antes que /frames: los topics cambian de tipo y sigue suscrito, sin reconectar."""
        self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
        self.mandar("/imu", msgs.Imu())
        f = self.foxglove("/odom", "/tf", "/imu")
        imu = [c for c in f.canales.values() if c["topic"] == "/imu"]
        self.assertEqual(f.tipo("/odom"), "Odometry")
        self.arbol(dos_ruedas())
        self.assertEqual((f.tipo("/odom"), f.tipo("/tf")), ("foxglove.Odometry", "foxglove.FrameTransforms"))
        self.assertEqual([c for c in f.canales.values() if c["topic"] == "/imu"], imu, "ese canal no cambió")
        f.limpiar()
        self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
        self.cumple("Odometry", f.mensajes("/odom")[-1][1])

    def test_cambia_a_media_sesion(self):
        self.arbol(dos_ruedas())
        self.anunciar("/odom", msgs.Odometry)
        f = self.foxglove("/odom", "/tf")
        antes = dict(f.canales)
        nuevo = dos_ruedas()
        nuevo.frames[0].name = nuevo.frames[1].parent = nuevo.topics[1].frame = "mundo"
        nuevo.frames[2].translation = V(9, 0, 0)
        f.limpiar()
        self.arbol(nuevo)
        self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
        self.assertEqual(f.mensajes("/odom")[-1][1]["frame_id"], "mundo")
        tf = {x["child_frame_id"]: x for _, m in f.mensajes("/tf") for x in m["transforms"]}
        self.assertEqual((tf["base_link"]["parent_frame_id"], tf["imu"]["translation"]["x"]), ("mundo", 9.0))
        self.assertEqual(f.canales, antes, "los tipos son los mismos: no hizo falta retirar ningún canal")

    def test_pedir_un_canal_que_se_acaba_de_retirar(self):
        """Foxglove pide un canal mientras el puente lo cambia por otro: no es un error suyo."""
        self.mandar("/odom", msgs.Odometry(POSE, V(), V()))
        f = self.foxglove()
        (viejo,) = f.canales
        self.arbol(dos_ruedas())
        pedir = lambda cid: self.b._fox_op(f.c, json.dumps(       # noqa: E731
            {"op": "subscribe", "subscriptions": [{"id": 1, "channelId": cid}]}))
        self.assertIsNone(pedir(viejo))
        self.assertEqual(f.c.subs, {})
        self.assertIn("canales desconocidos", pedir(999))

    def test_reiniciar_agmen_run_no_es_dos_publicadores(self):
        """F6: un solo cambio de source_id (antes de 3 s) no avisa, y el aviso queda para cuando sí se alternen."""
        self.foxglove("/tf")
        self.arbol(dos_ruedas(), source=1)
        for _ in range(3):
            self.arbol(brazo(), source=2)
        self.assertEqual(self.avisos("se alternan"), [])
        with mock.patch.object(fox, "SOURCE_TIMEOUT_NS", 0):
            self.arbol(brazo(), source=2)              # el de antes ya se calló: vale el nuevo
        self.arbol(brazo(), source=2)
        self.assertEqual((list(self.b.foxglove.tree.joint_frames), self.avisos("se alternan")), (["/brazo/estado"], []))
        self.arbol(dos_ruedas(), source=3)
        self.arbol(brazo(), source=2)                  # ahora sí: 2, 3, 2
        self.assertEqual(len(self.avisos("se alternan")), 1)

    def test_quien_se_conecta_despues_recibe_los_avisos_ya_dados(self):
        self.arbol(dos_ruedas())
        self.mandar("/otra", POSE)
        primero = self.foxglove("/otra")
        self.mandar("/otra", POSE)
        segundo = self.foxglove("/otra")
        self.mandar("/otra", POSE)
        self.assertEqual(len(primero.estados()), 1)
        self.assertEqual(segundo.estados(), primero.estados())
        self.assertEqual(len(self.panel.logs.lineas), 1, "en los logs no se repite")
        for k in range(fox.MAX_NOTICES * 2):
            self.b.foxglove.say(k, f"aviso {k}")
        self.assertEqual(len(self.foxglove().estados()), fox.MAX_NOTICES)

    def test_dos_publicadores_no_hacen_parpadear(self):
        f = self.foxglove("/tf")
        self.arbol(dos_ruedas(), source=1)
        for _ in range(3):
            self.arbol(brazo(), source=2)
            self.arbol(dos_ruedas(), source=1)
        self.assertEqual(self.b.foxglove.tree.moved, {"/odom": [("odom", "base_link")]})
        self.assertEqual(len(self.avisos("dos publicadores se alternan en /frames")), 1)
        with mock.patch.object(fox, "SOURCE_TIMEOUT_NS", 0):       # el primero se calló
            self.arbol(brazo(), source=2)
        self.assertEqual(list(self.b.foxglove.tree.joint_frames), ["/brazo/estado"])
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms")


class TestHilo(Caso):
    """El hilo de los marcos, paso a paso: `quieto` no lo deja arrancar y la prueba da las vueltas."""

    def quieto(self, *topics):
        with mock.patch.object(live.FoxgloveFeed, "_run", lambda self: None):
            f = self.foxglove(*topics)
        self.fg = self.b.foxglove
        return f

    def tearDown(self):
        self.b.foxglove.thread = None
        super().tearDown()

    def estado(self, v=0.5, t=T0):
        self.mandar("/brazo/estado", msgs.JointState[2](position=[v, 0]), t=t)

    def movidos(self, f):
        return [x["child_frame_id"] for _, m in f.mensajes("/tf") for x in m["transforms"]
                if x["child_frame_id"] in ("a", "b", "c")]

    def test_un_arbol_nuevo_vacia_lo_que_esperaba(self):
        """El estado se midió con el árbol anterior: con el nuevo podría mover otra cosa."""
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.quieto("/tf")
        self.estado()
        self.assertEqual(list(self.fg.pending), ["/brazo/estado"])
        self.arbol(dos_ruedas(), aplicar=False)
        self.fg.refresh_tree()
        self.assertEqual(self.fg.pending, {})
        self.fg._step(time.monotonic())
        self.assertEqual(self.movidos(f), [])

    def test_las_cuentas_de_un_arbol_viejo_no_se_mandan(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.quieto("/tf")
        self.estado()
        trabajo, viejo = dict(self.fg.pending), self.fg.tree
        nuevo = brazo()
        nuevo.frames[1].translation = V(5, 0, 0)
        self.arbol(nuevo, aplicar=False)
        self.fg.refresh_tree()                        # …mientras el hilo hacía las cuentas con el viejo
        self.fg._joints(trabajo, viejo)
        self.assertEqual(self.movidos(f), [])
        self.fg._joints(trabajo, self.fg.tree)
        self.assertEqual(self.movidos(f), ["a", "b"])

    def test_se_va_el_que_miraba_y_se_vacia_todo(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.quieto("/tf")
        for irse in (lambda: self.b._fox_op(f.c, '{"op": "unsubscribe", "subscriptionIds": [1]}'),
                     lambda: (self.foxes.remove(f), self.fg.disconnect(f.c))):
            self.b._fox_op(f.c, json.dumps({"op": "subscribe", "subscriptions": [
                {"id": 1, "channelId": self.fg.tf.id}]}))
            self.estado()
            self.assertEqual((len(self.fg.tf_subs), len(self.fg.pending)), (1, 1))
            irse()
            self.assertEqual((self.fg.tf_subs, self.fg.pending), ([], {}))
            f.limpiar()
            self.estado()
            self.mandar("/odom", msgs.Odometry())
            self.assertEqual((self.fg.pending, f.ws.datos), ({}, []))

    def test_las_cuentas_van_sin_el_candado(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        f = self.quieto("/tf")
        self.estado()
        tomado, de_verdad = [], fm.parent_from_frame

        def cuenta(*a):
            tomado.append(self.b.lock.locked())
            return de_verdad(*a)
        with mock.patch.object(fm, "parent_from_frame", cuenta):
            self.fg._step(time.monotonic())
        self.assertEqual((tomado, self.movidos(f)), ([False, False], ["a", "b"]))
        leido, de_verdad_arbol = [], ff.read_tree
        with mock.patch.object(ff, "read_tree", lambda p: leido.append(self.b.lock.locked()) or de_verdad_arbol(p)):
            self.arbol(dos_ruedas(), aplicar=False)
            self.fg._step(time.monotonic())
        self.assertEqual(leido, [False])

    def test_el_arbol_se_lee_dos_veces_por_segundo_como_mucho(self):
        self.quieto("/tf")
        with mock.patch.object(ff, "read_tree", wraps=ff.read_tree) as leer:
            for k in range(1000):                     # 10 s simulados, un árbol distinto cada 10 ms
                a = brazo()
                a.version = k
                self.arbol(a, aplicar=False)
                self.fg._step(1000 + k * 0.01)
        self.assertEqual(leer.call_count, 20)

    def test_un_error_no_mata_al_hilo_ni_se_calla(self):
        self.arbol(brazo())
        self.anunciar("/brazo/estado", msgs.JointState[2])
        with mock.patch.object(live, "RETRY_S", 0.01):
            f = self.foxglove("/tf")
            with mock.patch.object(fm, "parent_from_frame", side_effect=KeyError("ups")):
                for _ in range(3):
                    self.estado()
                    esperar(lambda: self.avisos("error al preparar un mensaje o los marcos"))
                    time.sleep(0.05)
            f.limpiar()
            esperar(lambda: (self.estado(), time.sleep(0.02), self.movidos(f))[2])
        (aviso,) = self.panel.logs.lineas
        self.assertRegex(aviso, "KeyError: .*ups")
        self.assertEqual(len(f.estados()), 1)
        self.foxes.remove(f)
        self.b.foxglove.disconnect(f.c)
        esperar(lambda: self.b.foxglove.thread is None)


class TestSuscripciones(Caso):
    """Lo que manda un cliente no puede hacer crecer lo que se hace con el candado del puente (reto 11)."""

    def pedir(self, f, op, valor):
        clave = "subscriptions" if op == "subscribe" else "subscriptionIds"
        return self.b._fox_op(f.c, json.dumps({"op": op, clave: valor}))

    def test_una_por_canal(self):
        """El protocolo de Foxglove: "a client may only have one subscription for each channel at a time"."""
        self.arbol(dos_ruedas())
        self.anunciar("/odom", msgs.Odometry)
        f = self.foxglove()
        tf, odom = self.b.foxglove.tf.id, next(i for i, c in f.canales.items() if c["topic"] == "/odom")
        err = self.pedir(f, "subscribe", [{"id": i, "channelId": tf} for i in range(30_000)])
        self.assertIn("ignoré 29999 suscripciones repetidas", err)
        self.assertEqual(f.c.subs, {0: tf})
        self.assertIsNone(self.pedir(f, "subscribe", [{"id": 0, "channelId": tf}]), "la misma otra vez no es un error")
        self.assertIn("ignoré 1 ", self.pedir(f, "subscribe", [{"id": 5, "channelId": tf}]))
        self.assertIn("ignoré 1 ", self.pedir(f, "subscribe", [{"id": 0, "channelId": odom}]), "ese id está en uso")
        self.assertEqual(f.c.subs, {0: tf})
        self.assertEqual(len(f.ws.datos), 1, "los fijos, una sola vez")
        self.assertIsNone(self.pedir(f, "unsubscribe", [*range(20_000)]))
        self.assertEqual((f.c.subs, f.c.by_channel, self.b.foxglove.tf_subs), ({}, {}, []))
        self.assertIsNone(self.pedir(f, "subscribe", [{"id": 0, "channelId": odom}, {"id": 1, "channelId": tf}]))
        self.assertEqual(f.c.subs, {0: odom, 1: tf})

    def test_canales_que_no_son(self):
        f = self.foxglove()
        for malo in (None, -1, 1.5, "1", [], {}, 1 << 40):
            self.assertIn("canales desconocidos", self.pedir(f, "subscribe", [{"id": 1, "channelId": malo}]))
        err = self.pedir(f, "subscribe", [{"id": i, "channelId": i + 1000} for i in range(30_000)])
        self.assertLess(len(err), 200)
        self.assertEqual(f.c.subs, {})


class TestClienteLento(Caso):
    def test_no_frena_al_que_si_lee(self):
        self.arbol(dos_ruedas())
        self.anunciar("/odom", msgs.Odometry)
        lento, bueno = self.foxglove("/tf", "/odom", acepta=False), self.foxglove("/tf", "/odom")
        t0 = time.monotonic()
        for k in range(200):
            self.mandar("/odom", msgs.Odometry(POSE, V(), V()), t=T0 + k)
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertGreaterEqual(len(bueno.mensajes("/tf")), 201)
        self.assertEqual((len(lento.ws.datos), lento.ws.dropped >= 400), (0, True))


def _hostiles() -> dict:
    mal = {
        "padre_que_no_existe": ([F(name="r"), F(name="x", parent="nada"), F(name="y", parent="x")],
                                ["cuelga de 'nada', que no está. Tampoco lo que cuelga de él: y"]),
        "ciclo": ([F(name="r"), F(name="x", parent="z"), F(name="y", parent="x"), F(name="z", parent="y")],
                  ["no uso los marcos x, y, z: cuelgan unos de otros en un ciclo"]),
        "su_propio_padre": ([F(name="r"), F(name="x", parent="x")], ["en un ciclo"]),
        "repetido": ([F(name="r"), F(name="x", parent="r"), F(name="x")], ["'x': está 2 veces"]),
        "nan": ([F(name="r"), F(name="x", parent="r", translation=V(math.nan, 0, 0))], ["parte fija"]),
        "infinito": ([F(name="r"), F(name="x", parent="r", translation=V(0, math.inf, 0))], ["parte fija"]),
        "cuaternion_en_cero": ([F(name="r"), F(name="x", parent="r", rotation=Q(0, 0, 0, 0))], ["y una rotación mide 1"]),
        "eje_en_cero": ([F(name="r"), F(name="x", parent="r", kind=JOINT, joint="j_a")], ["o su eje no sirve"]),
        "eje_nan": ([F(name="r"), F(name="x", parent="r", kind=JOINT, joint="j_a", axis=V(math.nan, 0, 1))], ["o su eje no sirve"]),
        "articulacion_que_no_existe": ([F(name="r"), F(name="x", parent="r", kind=JOINT, joint="zz", axis=V(1, 0, 0))],
                                       ["no mando a Foxglove los marcos 'x': nadie dice dónde están sus articulaciones"]),
        "topic_vacio": ([F(name="r"), F(name="x", parent="r", kind=TOPIC)], ["no uso el marco 'x': "]),
        "sin_nombre": ([F(name="r"), F(name="", parent="r")], ["name está vacío"]),
        "nombre_enorme": ([F(name="r"), F(name="/" * 5000, parent="r")], ["mide 5000 caracteres y el máximo es 200"]),
        "invisible": ([F(name="r"), F(name="\x1b[31m\u202e", parent="nada")], ["un carácter que no se ve"]),
        "raiz_con_lugar": ([F(name="r"), F(name="x", translation=V(1, 0, 0))], ["no hay respecto a qué ponerlo"]),
        "topic_que_no_es_topic": ([F(name="r"), F(name="x", parent="r", kind=TOPIC, topic="127.0.0.1:80")],
                                  ["no uso el marco 'x': "]),
    }
    return mal


class TestHostil(Caso):
    def test_arboles_raros(self):
        self.anunciar("/odom", msgs.Odometry)
        f = self.foxglove("/tf")
        for nombre, (frames, avisos) in _hostiles().items():
            with self.subTest(nombre), mock.patch.object(live, "TREE_PERIOD_S", 0.0):
                self.panel.logs.lineas.clear()
                self.b.foxglove.notices.keys.clear()
                self.b.foxglove.notices.texts.clear()
                f.limpiar()
                frames = [*frames, F(name="bueno", parent="r")]
                a = msgs.FrameTree(frames=frames, joints=[msgs.JointGroup(name="g", state="/e", names=["j_a"])])
                self.arbol(a)
                self.arbol(a)
                got = [x["child_frame_id"] for _, m in f.mensajes("/tf") for x in m["transforms"]]
                self.assertEqual(set(got), {"bueno"})
                for aviso in avisos:
                    self.assertEqual(len(self.avisos(aviso)), 1, self.panel.logs.lineas)
                for linea in self.panel.logs.lineas:
                    self.assertTrue(linea.isprintable() and len(linea) < 600, linea)

    def mandar_crudo(self, valores: dict | None = None, payload: bytes | None = None):
        lay = msgs.FrameTree.LAYOUT
        payload = lay.pack(valores) if payload is None else payload
        self.anunciar("/frames", msgs.FrameTree)
        env = wire.Envelope(encoding=wire.ENC_ARROW, schema_id=lay.schema_id, topic_id=live.FRAMES_ID, source_id=1,
                            t_data=T0)
        self.b.on_data(b"", env, payload, lay)
        esperar(lambda: not self.b.foxglove.dirty)
        with self.b.foxglove.tree_lock:
            pass

    def test_enums_que_no_existen(self):
        """Una clase de marco o de articulación de una versión más nueva: no se puede leer, y sigue el árbol anterior."""
        for campo, valor in (("joint_type", 9), ("kind", 200)):
            with self.subTest(campo):
                valores = msgs.FrameTree.LAYOUT.unpack(brazo().encode_payload())
                valores["frames"][2][campo] = valor
                with self.assertRaisesRegex(BadTree, f"'{campo}' llegó con {valor}"):
                    ff.read_tree(msgs.FrameTree.LAYOUT.pack(valores))
        self.arbol(brazo())
        f = self.foxglove("/tf")
        self.mandar_crudo(valores)
        (aviso,) = self.panel.logs.lineas
        self.assertIn("/frames no sirve y no se usa (sigo con el árbol anterior): no se puede leer: ", aviso)
        self.assertIn("¿Lo publica otra versión de Agmen?", aviso)
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms")

    def test_cada_marco_que_queda_fuera_se_dice(self):
        """El mismo motivo con otro marco es otro aviso; el mismo marco, no. Con tope."""
        self.foxglove("/tf")
        with mock.patch.object(live, "TREE_PERIOD_S", 0.0):
            for malos in (["uno"], ["uno", "dos"], ["uno", "dos"], ["dos"]):
                self.arbol(msgs.FrameTree(frames=[F(name="r"), *(F(name=n, parent="nada") for n in malos)]))
        self.assertEqual(self.panel.logs.lineas,
                         [f"panel: /frames: no uso el marco '{n}': cuelga de 'nada', que no está" for n in ("uno", "dos")])
        avisos = []
        n = fox.Notices(avisos.append)
        for k in range(300):                             # un árbol distinto cada vez, con 2000 nombres malos
            malos = [F(name=f"m{k}_{i}", parent="nada") for i in range(LIST_MAX if k == 0 else 50)]
            n.tree(ff.read_tree(msgs.FrameTree(frames=malos).encode_payload()))
            if k == 0:
                self.assertEqual((len(avisos), avisos[-1]), (13, "/frames: y 1988 problemas más"))
        self.assertEqual((len(avisos), len(n.keys)), (fox.MAX_NOTICES, fox.MAX_NOTICES))
        self.assertIn("ya no digo más", avisos[-1])

    def test_sirve_lo_mismo_que_en_checked_tree(self):
        """Una sola revisión (frames_tree.checked_tree): lo que ella deja pasar es lo que llega a Foxglove. Dos marcos
        con el mismo topic se quedan los dos, así que se mandan los dos."""
        a = brazo()
        a.frames += [F(name="x", parent="base", kind=TOPIC, topic="/t"), F(name="y", parent="x", kind=TOPIC, topic="/t"),
                     F(name="con/diagonal", parent="base"), F(name="eje_largo", parent="base", kind=JOINT, joint="j_a",
                                                              axis=V(0, 0, 5))]
        limpio, problemas = checked_tree(a)
        t = ff.read_tree(a.encode_payload())
        self.assertEqual(t.problems, problemas)
        self.arbol(a)
        f = self.foxglove("/tf")
        self.anunciar("/brazo/estado", msgs.JointState[2])
        self.mandar("/t", POSE)
        self.mandar("/brazo/estado", msgs.JointState[2](position=[1, 0]))
        got = esperar(lambda: d if len(d := {x["child_frame_id"]: x for _, m in f.mensajes("/tf")
                                             for x in m["transforms"]}) == 6 else None)
        self.assertEqual(set(got), {fr.name for fr in limpio.frames if fr.parent})
        self.assertEqual((got["y"]["parent_frame_id"], got["y"]["translation"]), ("x", POSE_JSON["position"]))
        self.assertAlmostEqual(got["eje_largo"]["rotation"]["z"], math.sin(0.5))

    def test_un_nombre_rechazado_no_sirve_de_frame_id(self):
        """400 000 caracteres con una '/': el marco no entra, y su nombre tampoco como marco de un topic."""
        largo = "x/" * 200_000
        a = msgs.FrameTree(frames=[F(name="r"), F(name=largo, parent="r"), F(name="ok", parent="r")],
                           topics=[msgs.TopicFrame("/p", largo)])
        self.arbol(a)
        self.anunciar("/p", msgs.Pose)
        f = self.foxglove("/p")
        self.mandar("/p", POSE)
        self.assertEqual((f.tipo("/p"), f.mensajes("/p")), ("Pose", [(T0, POSE_JSON)]))
        self.assertTrue(all(len(x) < 400 for x in self.panel.logs.lineas), self.panel.logs.lineas)

    def test_arbol_enorme_o_roto_no_reemplaza_al_bueno(self):
        f = self.foxglove("/tf")
        self.arbol(dos_ruedas())
        muchos = msgs.FrameTree(frames=[F(name="r"), *(F(name=f"m{i}", parent="r") for i in range(LIST_MAX))])
        bueno = dos_ruedas().encode_payload()
        for payload in (muchos.encode_payload(), b"\0" * (ff.MAX_TREE_BYTES + 1), b"", b"\xff" * 100,
                        bueno[:len(bueno) // 2]):
            self.mandar_crudo(payload=payload)
            self.assertEqual(self.b.foxglove.tree.fixed, 3)
        self.assertEqual(len(self.avisos("/frames no sirve")), 1)
        self.assertEqual(f.tipo("/tf"), "foxglove.FrameTransforms")

    def test_un_arbol_de_mas_de_1_mb_ni_se_lee(self):
        self.foxglove("/tf")
        with mock.patch.object(ff, "read_tree", wraps=ff.read_tree) as leer:
            self.mandar_crudo(payload=b"\0" * (ff.MAX_TREE_BYTES + 1))
        leer.assert_not_called()
        self.assertEqual(len(self.avisos("mide 1048577 bytes (el máximo es 1048576)")), 1)

    def test_bytes_al_azar(self):
        """Un /frames con bytes cambiados: lo que sea, menos una excepción."""
        rnd = random.Random(13)
        bueno = brazo().encode_payload()
        for _ in range(1500):
            b = bytearray(bueno)
            for _ in range(rnd.randint(1, 6)):
                b[rnd.randrange(len(b))] = rnd.randrange(256)
            with contextlib.suppress(BadTree):
                t = ff.read_tree(bytes(b))
                json_estricto(t.fixed_json(T0))
                for topic in t.joint_frames:
                    items, _ = t.joints_json(topic, [0.5] * len(t.joints[topic]), T0)
                    json_estricto(ff.transforms_json(items))

    def test_una_cadena_muy_larga_no_agota_la_pila(self):
        n = LIST_MAX
        a = msgs.FrameTree(frames=[F(name="0"), *(F(name=str(i), parent=str(i - 1)) for i in range(1, n))])
        self.assertEqual(ff.read_tree(a.encode_payload()).fixed, n - 1)

    def test_frames_de_otro_tipo(self):
        for _ in range(2):
            self.mandar("/frames", POSE)
        self.assertEqual(len(self.avisos("/frames llega con el tipo 'Pose'")), 1)

    def test_los_avisos_tienen_tope(self):
        for k in range(fox.MAX_NOTICES * 2):
            self.b.foxglove.say(k, f"aviso {k}")
        self.assertEqual(len(self.panel.logs.lineas), fox.MAX_NOTICES)
        self.assertIn("ya no digo más", self.panel.logs.lineas[-1])


@unittest.skipIf(np is None, "sin NumPy")
class TestContraNumPy(unittest.TestCase):
    """La cuenta independiente: matrices de 4×4 y el giro como exponencial de una matriz, sin cuaterniones."""

    @staticmethod
    def giro(eje, angulo):
        x, y, z = eje
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return np.eye(3) + math.sin(angulo) * k + (1 - math.cos(angulo)) * (k @ k)      # Rodrigues

    @staticmethod
    def matriz(q):
        x, y, z, w = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    @staticmethod
    def pose(r, t):
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = r, t
        return m

    def test_cadenas_al_azar(self):
        rnd = np.random.default_rng(13)
        for vuelta in range(60):
            n = int(rnd.integers(1, 13))
            frames, esperadas = [F(name="raiz")], {}
            q32 = rnd.uniform(-7, 7, n).astype(np.float32)
            for i in range(n):
                eje_fijo, eje = rnd.normal(size=3), rnd.normal(size=3)
                eje_fijo, eje = eje_fijo / np.linalg.norm(eje_fijo), eje / np.linalg.norm(eje)
                ang, t = float(rnd.uniform(-math.pi, math.pi)), rnd.uniform(-2, 2, 3)
                fija = Q(*(float(c) for c in eje_fijo * math.sin(ang / 2)), math.cos(ang / 2))
                desliza = bool(rnd.integers(2))
                frames.append(F(name=f"m{i}", parent=frames[int(rnd.integers(len(frames)))].name, kind=JOINT,
                                translation=V(*map(float, t)), rotation=fija, joint=f"j{i}",
                                joint_type=msgs.JointType(int(desliza)), axis=V(*map(float, eje))))
                v = float(q32[i])
                mueve = self.pose(np.eye(3), eje * v) if desliza else self.pose(self.giro(eje, v), np.zeros(3))
                esperadas[f"m{i}"] = self.pose(self.giro(eje_fijo, ang), t) @ mueve
            orden = list(rnd.permutation(n))           # el orden del estado no es el del árbol
            a = msgs.FrameTree(frames=frames, joints=[msgs.JointGroup(name="g", state="/e", names=[f"j{i}" for i in orden])])
            tree = ff.read_tree(a.encode_payload())
            self.assertEqual(tree.problems, [])
            Estado = msgs.JointState[n]
            payload = Estado(position=[float(q32[i]) for i in orden]).encode_payload()
            items = fox.joint_transforms("/e", tree, Estado.LAYOUT, payload, T0, lambda k, texto: texto and self.fail(texto))
            datos = json_estricto(ff.transforms_json(items))
            self.assertEqual(errores(datos, oficial("FrameTransforms")), [])
            got = {x["child_frame_id"]: self.pose(self.matriz(list(x["rotation"].values())),
                                                  list(x["translation"].values())) for x in datos["transforms"]}
            self.assertEqual(set(got), set(esperadas))
            for k, m in esperadas.items():
                np.testing.assert_allclose(got[k], m, atol=1e-12, err_msg=f"vuelta {vuelta}, {k}")


class TestExport(unittest.TestCase):
    """agmen export --foxglove con el /frames de la grabación."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = d.name

    def grabar(self, mensajes, nombre="g.mcap"):
        """mensajes: [(ms, topic, mensaje)] o [(ms, topic, mensaje, source_id)], en orden."""
        path = os.path.join(self.dir, nombre)
        w = _mcap.Writer(path)
        canales = {}
        for i, (ms, topic, m, *source) in enumerate(mensajes):
            if topic not in canales:
                lay = type(m).LAYOUT
                canales[topic] = w.add_channel(topic, "agmen", w.add_schema(lay.name, "agmen", lay.text.encode()))
            t = T0 + ms * MS
            w.add_message(canales[topic], t, t, i, wire.encode(m, i, t_data=t - 1, t_pub=t, topic=topic,
                                                             source_id=source[0] if source else 1))
        w.close()
        return path

    def exportar(self, path, topics=None):
        out, err = os.path.join(self.dir, "fox.mcap"), io.StringIO()
        with Recording(path) as r, contextlib.redirect_stderr(err):
            n = r.to_foxglove(out, topics)
        datos, tipos = {}, {}
        with _mcap.Reader(out) as r:
            for c in r.channels.values():
                tipos.setdefault(c.topic, []).append(r.schemas[c.schema_id].name)
            for topic, log, m in [(m.channel.topic, m.log_time, json_estricto(bytes(m.data))) for m in r.messages()]:
                datos.setdefault(topic, []).append((log, m))
        for topic, nombres in tipos.items():
            for nombre in nombres:
                if nombre in fox.SCHEMAS and len(nombres) == 1:
                    for _, m in datos.get(topic, ()):
                        self.assertEqual(errores(m, oficial(nombre)), [])
        return n, tipos, datos, err.getvalue()

    def recorrido(self):
        ms = [(0, "/odom", msgs.Odometry(POSE, V(), V()))]            # antes del primer /frames
        for k in range(2000):
            if k % 1000 == 100:
                ms.append((k, "/frames", dos_ruedas()))
            if k % 2 == 0:
                ms.append((k + 1, "/ruedas/estado", msgs.JointState[2](position=[k / 100, 0])))
            if k % 100 == 50:
                ms.append((k + 1, "/meta", POSE))
        return ms

    def test_lo_mismo_que_en_vivo(self):
        a = dos_ruedas()
        a.frames.append(F(name="rueda", parent="base_link", kind=JOINT, joint="izquierda", axis=V(0, 1, 0)))
        ms = [(t, topic, a if topic == "/frames" else m) for t, topic, m in self.recorrido()]
        n, tipos, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual((n, err), (len(ms), ""))
        self.assertEqual(tipos, {"/odom": ["foxglove.Odometry"], "/frames": ["FrameTree"], "/meta": ["foxglove.PoseInFrame"],
                                 "/ruedas/estado": ["foxglove.JointStates"], "/tf": ["foxglove.FrameTransforms"]})
        self.assertEqual(datos["/odom"][0][1]["timestamp"], fox._time(T0 - 1))
        por_hijo = {}
        for log, m in datos["/tf"]:
            for x in m["transforms"]:
                por_hijo.setdefault(x["child_frame_id"], []).append((log, x))
        self.assertEqual({k: len(v) for k, v in por_hijo.items() if k not in ("rueda",)},
                         {"base_link": 1, "imu": 2, "camara": 2, "camara_optical": 2}, "los fijos, uno por segundo")
        ruedas = por_hijo["rueda"]
        self.assertTrue(55 <= len(ruedas) <= 61, len(ruedas))          # 2 s a 30 por segundo, como mucho
        saltos = [b[0] - a[0] for a, b in zip(ruedas, ruedas[1:-1])]
        self.assertGreaterEqual(min(saltos), fox.JOINT_PERIOD_NS)
        ultimo = max(t for t, topic, _ in ms if topic == "/ruedas/estado")
        self.assertEqual(ruedas[-1][1]["timestamp"], fox._time(T0 + ultimo * MS - 1), "la última posición llega")
        logs = [log for log, _ in datos["/tf"]]
        self.assertEqual(logs, sorted(logs))

    def test_sin_frames_como_hoy(self):
        ms = [(k, t, m) for k in range(3) for t, m in (("/odom", msgs.Odometry(POSE, V(), V())), ("/meta", POSE))]
        n, tipos, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual((n, tipos), (6, {"/odom": ["Odometry"], "/meta": ["Pose"]}))
        self.assertEqual(datos["/meta"][0][1], POSE_JSON)
        self.assertEqual(err.count("no ha llegado /frames"), 1)
        self.assertEqual(err.count("\n"), 1)

    def test_solo_algunos_topics(self):
        """El /frames de la grabación dice los marcos aunque no se exporte; /tf va solo si se pide /frames."""
        path = self.grabar(self.recorrido())
        _, tipos, _, err = self.exportar(path, ["/meta"])
        self.assertEqual(tipos, {"/meta": ["foxglove.PoseInFrame"]})
        self.assertIn("no escribo los marcos de robot.toml en /tf: agrega /frames a la lista", err)
        self.assertEqual(err.count("\n"), 1)
        _, tipos, _, err = self.exportar(path, ["/frames"])
        self.assertEqual(sorted(tipos), ["/frames", "/tf"])
        self.assertIn("en /tf faltan los marcos que mueven '/odom': agrégalos a la lista", err)
        self.assertEqual(err.count("\n"), 1)
        _, _, _, err = self.exportar(path, ["/frames", "/odom"])
        self.assertEqual(err, "")

    def test_sin_marcos_no_se_pide_frames(self):
        solo_nombres = msgs.FrameTree(joints=dos_ruedas().joints)
        path = self.grabar([(0, "/frames", solo_nombres), (1, "/ruedas/estado", msgs.JointState[2]())])
        _, tipos, _, err = self.exportar(path, ["/ruedas/estado"])
        self.assertEqual((tipos, err), ({"/ruedas/estado": ["foxglove.JointStates"]}, ""))

    def test_dos_publicadores_grabados(self):
        """La misma regla que en vivo: vale el primero; un reinicio no avisa, y su árbol vale a los 3 s."""
        def marcos(ms):
            _, _, datos, err = self.exportar(self.grabar(ms))
            return [m["transforms"][0]["child_frame_id"] for _, m in datos["/tf"]], err

        ms = [(k * 500, "/frames", (dos_ruedas(), brazo())[k % 2], 1 + k % 2) for k in range(9)]
        got, err = marcos(ms)
        self.assertEqual(set(got), {"imu"})
        self.assertEqual(err.count("dos publicadores se alternan en /frames"), 1)
        ms = [(0, "/frames", dos_ruedas(), 1), *((k * 1000, "/frames", brazo(), 2) for k in range(1, 6))]
        got, err = marcos(ms)
        self.assertEqual((got, err), (["imu"] * 3 + ["punta"] * 3, ""))

    def test_el_arbol_cambia_a_media_grabacion(self):
        otro = dos_ruedas()
        otro.topics = []
        otro.frames[2].translation = V(9, 0, 0)
        ms = [(0, "/frames", dos_ruedas()), (10, "/meta", POSE), (20, "/frames", otro), (30, "/meta", POSE)]
        n, tipos, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual((n, tipos["/meta"]), (4, ["foxglove.PoseInFrame", "Pose"]))
        self.assertEqual([("frame_id" in m) for _, m in datos["/meta"]], [True, False])
        self.assertEqual([m["transforms"][0]["translation"]["x"] for _, m in datos["/tf"]], [0.05, 9.0])
        self.assertIn("no dice en qué marco está", err)

    def test_frames_de_otro_tipo_o_que_no_sirve(self):
        """No es cierto que falte /frames: se dice qué tiene de malo, y solo eso."""
        _, tipos, _, err = self.exportar(self.grabar([(0, "/frames", msgs.Twist()), (1, "/odom", msgs.Odometry())]))
        self.assertEqual(tipos, {"/frames": ["Twist"], "/odom": ["Odometry"]})
        self.assertIn("/frames llega con el tipo 'Twist', que no es el FrameTree de esta versión de Agmen", err)
        self.assertEqual(err.count("\n"), 1, err)
        muchos = msgs.FrameTree(frames=[F(name=str(i)) for i in range(LIST_MAX + 1)])
        _, _, _, err = self.exportar(self.grabar([(0, "/frames", muchos), (1, "/odom", msgs.Odometry())]))
        self.assertIn("/frames no sirve y no se usa (Foxglove no recibe los marcos): trae 2001 marcos", err)
        self.assertEqual(err.count("\n"), 1, err)

    def test_el_estado_que_esperaba_usa_su_arbol(self):
        """Al cambiar de árbol, el estado que esperaba turno se escribe con el suyo, no con el nuevo."""
        otro = brazo()
        otro.frames[1].name = otro.frames[2].parent = "otro"
        e = lambda v: msgs.JointState[2](position=[v, 0])      # noqa: E731
        _, _, datos, err = self.exportar(self.grabar([
            (0, "/frames", brazo()), (1, "/brazo/estado", e(0)), (5, "/brazo/estado", e(1)),
            (10, "/frames", otro), (50, "/brazo/estado", e(2))]))
        mueve = [(x["child_frame_id"], x["timestamp"]["nsec"] - T0_JSON["nsec"]) for _, m in datos["/tf"]
                 for x in m["transforms"] if x["child_frame_id"] in ("a", "otro")]
        self.assertEqual((mueve, err), ([("a", MS - 1), ("a", 5 * MS - 1), ("otro", 50 * MS - 1)], ""))

    def test_nan_y_arboles_malos(self):
        roto = dos_ruedas()
        roto.frames[2].parent = "nada"
        nan = msgs.JointState[2](position=[math.nan, 0])
        roto.frames.append(F(name="rueda", parent="base_link", kind=JOINT, joint="izquierda", axis=V(0, 1, 0)))
        ms = [(0, "/frames", roto)]
        for k in range(1, 5):
            ms += [(k * 100, "/ruedas/estado", nan), (k * 100 + 1, "/meta", msgs.Pose(V(math.inf, 0, 0), Q()))]
        n, _, datos, err = self.exportar(self.grabar(ms))
        self.assertEqual(n, 5, "las poses con infinito no se escriben")
        self.assertNotIn("/meta", datos)
        for aviso in ("no uso el marco 'imu': cuelga de 'nada', que no está", "'izquierda' llega sin posición",
                      "'/meta': su pose no sirve (trae NaN o infinito)", "mensajes que no se escribieron, o no completos: 4"):
            self.assertEqual(err.count(aviso), 1, err)
        self.assertNotIn("rueda", json.dumps(datos["/tf"]))

    def test_un_tf_grabado_de_otro_tipo(self):
        ms = [(0, "/frames", dos_ruedas()), (1, "/tf", POSE), (2, "/tf", POSE)]
        n, tipos, _, err = self.exportar(self.grabar(ms))
        self.assertEqual((n, tipos["/tf"]), (1, ["foxglove.FrameTransforms"]))
        self.assertEqual(err.count("el topic /tf llega con el tipo 'Pose'"), 1)


class TestDocumentados(unittest.TestCase):
    def test_la_copia_de_los_esquemas_dice_su_origen(self):
        texto = (ESQUEMAS / "ORIGEN.txt").read_text(encoding="utf-8")
        self.assertIn("foxglove/foxglove-sdk", texto)
        self.assertIn("MIT License", (ESQUEMAS / "LICENSE").read_text(encoding="utf-8"))
        self.assertEqual(sorted(re.findall(r"  (\w+)\.json", texto)), sorted(p.stem for p in ESQUEMAS.glob("*.json")))


if __name__ == "__main__":
    sys.exit(unittest.main())
