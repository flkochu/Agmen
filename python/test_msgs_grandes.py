"""Los mensajes estándar grandes de agmen.msgs (RFC 0013 §3.5, bloque 5): LaserScan, PointCloud, Grid, PosesInFrame,
FrameTransforms y JointTrajectory.

- Los tipos contra los vectores compartidos (tests/vectors/grandes.txt), que también revisan C++
  (tests/test_grandes.cpp) y JavaScript (python/test_panel_js.py); y los que ya existían, sin cambios.
- as_array(): sin copiar, y con un error claro (nunca una lectura fuera de `data`) si los datos no cuadran.
- from_array(): lo normal (N×3, N×4, con nombres, no contiguo, big-endian) y lo que no se puede.
- El mapa de ocupación (D17) y la revisión de una trayectoria (D16), con y sin NumPy.

    python -m unittest discover -s python
"""

from __future__ import annotations

import collections
import contextlib
import io
import json
import math
import os
import pickle
import re
import struct
import subprocess
import sys
import unittest
import warnings
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import agmen  # noqa: E402
from agmen import idl, msgs, schema, wire  # noqa: E402
from agmen.msgs import (Grid, JointTrajectory, LaserScan, NumericType, PackedElementField, PointCloud, Pose,  # noqa: E402
                        Vector2, Vector3)

try:
    import numpy as np
except ImportError:
    np = None

ROOT = HERE.parent
VECTORS = ROOT / "tests" / "vectors" / "grandes.txt"
GENERADOR = ROOT / "tests" / "vectors" / "generar_grandes.py"
DEFS = {s.name: s for s in idl.parse_file(msgs.PATH).structs}
N = NumericType

# RFC 0013 §3.5: los campos en orden, tal como están ahí (los de Foxglove, menos JointTrajectory).
RFC = {
    "LaserScan": "time timestamp;string frame_id;Pose pose;f64 start_angle;f64 end_angle;f64[] ranges;f64[] intensities",
    "PackedElementField": "string name;u32 offset;NumericType type",
    "PointCloud": "time timestamp;string frame_id;Pose pose;u32 point_stride;PackedElementField[] fields;bytes data",
    "Grid": "time timestamp;string frame_id;Pose pose;u32 column_count;Vector2 cell_size;u32 row_stride;u32 cell_stride;"
            "PackedElementField[] fields;bytes data",
    "PosesInFrame": "time timestamp;string frame_id;Pose[] poses",
    "FrameTransform": "time timestamp;string parent_frame_id;string child_frame_id;Vector3 translation;Quaternion rotation",
    "FrameTransforms": "FrameTransform[] transforms",
    "JointTrajectory": "time timestamp;string joints;duration[] time_from_start;tensor<f32,2> positions;"
                       "tensor<f32,2> velocities;tensor<f32,2> accelerations;tensor<f32,2> effort",
}


def load_vectors():
    """{nombre: (clase, canónico, schema_id)}, [(nombre, etiqueta, valores, payload)], [(etiqueta, payload, error)]."""
    tipos, valores, trayectorias = {}, [], []
    for line in VECTORS.read_text(encoding="utf-8").splitlines():
        c = line.split("\t")
        if c[0] == "tipo":
            tipos[c[1]] = (c[2], c[3], int(c[4], 16))
        elif c[0] == "valor":
            valores.append((c[1], c[2], json.loads(c[3]), bytes.fromhex(c[4])))
        elif c[0] == "trayectoria":
            trayectorias.append((c[1], bytes.fromhex(c[2]), "" if c[3] == "-" else c[3]))
    return tipos, valores, trayectorias


def plano(v):
    """Lo decodificado, en la forma del archivo de vectores, con NaN comparable."""
    if isinstance(v, float) and math.isnan(v):
        return "nan"
    if isinstance(v, (bytes, memoryview)):
        return bytes(v).hex()
    if isinstance(v, dict):
        return {k: plano(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [plano(x) for x in v]
    if hasattr(v, "shape"):                        # numpy.ndarray o agmen.Tensor
        data = v.data if isinstance(v, agmen.Tensor) else v.reshape(-1)
        return {"shape": list(v.shape), "data": [plano(float(x)) for x in data]}
    return v


class TestVectores(unittest.TestCase):
    def setUp(self):
        self.tipos, self.valores, self.trayectorias = load_vectors()
        self.assertEqual(list(self.tipos), list(RFC))
        self.assertGreaterEqual(len(self.valores), 21)

    def payload(self, tipo, etiqueta):
        return next(p for n, e, _, p in self.valores if (n, e) == (tipo, etiqueta))

    def test_el_archivo_sale_del_generador(self):
        env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
        out = subprocess.run([sys.executable, str(GENERADOR)], capture_output=True, env=env, check=True).stdout
        self.assertEqual(out.decode("utf-8").replace("\r\n", "\n"), VECTORS.read_text(encoding="utf-8"),
                         "corre: python tests/vectors/generar_grandes.py > tests/vectors/grandes.txt")

    def test_los_del_rfc(self):
        for name, campos in RFC.items():
            with self.subTest(name):
                d = DEFS[name]
                self.assertEqual(";".join(
                    f"{'tensor<%s,%d>' % f.type.tensor if f.type.tensor else f.type.name}{'[]' * len(f.type.dims)} {f.name}"
                    for f in d.fields), campos)
                self.assertTrue(d.arrow)
                self.assertEqual(self.tipos[name], (d.kind, d.text, d.schema_id))
                self.assertEqual(getattr(msgs, name).__module__, "agmen.msgs")
        self.assertEqual({k: int(v) for k, v in N.__members__.items()},
                         {"UNKNOWN": 0, "UINT8": 1, "INT8": 2, "UINT16": 3, "INT16": 4, "UINT32": 5, "INT32": 6,
                          "FLOAT32": 7, "FLOAT64": 8, "FLOAT16": 9})

    def test_los_que_ya_existian_no_cambian(self):
        """schema_id de todo lo que había en agmen.msgs antes de este bloque (calculados en d44a1d9)."""
        antes = json.loads((VECTORS.parent / "schema_ids_d44a1d9.json").read_text(encoding="utf-8"))
        self.assertEqual(len(antes), 17)
        self.assertEqual({n: f"{DEFS[n].schema_id:#018x}" for n in antes}, antes)
        self.assertEqual(set(DEFS) - set(antes), set(RFC))

    def test_valores(self):
        """Con el texto del esquema (como agmen topic echo) y con las clases, normales y numpy=True."""
        for name, etiqueta, valores, payload in self.valores:
            layout = schema.Layout(self.tipos[name][1])
            with self.subTest(f"{name} {etiqueta}"):
                self.assertEqual(plano(layout.unpack(payload)), plano(valores))
                self.assertEqual(layout.pack(layout.unpack(payload)), payload)
                if etiqueta == "por_defecto":
                    self.assertEqual(layout.pack(getattr(msgs, name)()), payload)
            for numpy in (False, True) if np is not None else (False,):
                with self.subTest(f"{name} {etiqueta} numpy={numpy}"):
                    cls = getattr(msgs.types(numpy), name)
                    m = cls.decode_payload(payload) if issubclass(cls, wire.Message) else cls.from_dict(layout.unpack(payload))
                    self.assertEqual(layout.pack(m), payload)
                    self.assertEqual(layout.pack(pickle.loads(pickle.dumps(m))) if not numpy else payload, payload)

    def test_un_tipo_que_no_existe_no_se_acepta(self):
        campo = PackedElementField("x", 0, N.FLOAT32)
        nube = PointCloud(point_stride=4, fields=[campo], data=b"\0" * 4)
        campo.type = 10
        with self.assertRaisesRegex(wire.WireError, "'type' llegó con 10, que no es un NumericType"):
            PointCloud.decode_payload(nube.encode_payload())

    def test_tensores_sin_llenar(self):
        """Los mismos bytes que en C++ (tests/test_grandes.cpp), y el codificador sigue estricto."""
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        r = u.Red(capas=[u.Capa("a"), u.Capa()])
        self.assertEqual(u.Red.decode_payload(r.encode_payload()).encode_payload(), r.encode_payload())
        r.capas[1].pesos = agmen.Tensor((), [])
        with self.assertRaisesRegex(schema.SchemaError, r"llegó con 0 dimensiones \(\): para dejarlo vacío, "
                                                        r"agmen.Tensor\(\(0, 0, 0\), \[\]\)"):
            r.encode_payload()
        r.capas[1].pesos = agmen.Tensor((1, 2), [1.0, 2.0])
        with self.assertRaisesRegex(schema.SchemaError, r"llegó con 2 dimensiones \(1, 2\)$"):
            r.encode_payload()


class TestTrayectoria(unittest.TestCase):
    """JointTrajectory.check(): los mismos casos y los mismos textos que C++."""

    def setUp(self):
        self.casos = load_vectors()[2]
        self.assertGreaterEqual(len(self.casos), 24)

    def revisa(self, t) -> str:
        try:
            t.check()
        except wire.WireError as e:
            return str(e)
        return ""

    def test_los_mismos_casos_que_cpp(self):
        for etiqueta, payload, error in self.casos:
            for numpy in (False, True) if np is not None else (False,):
                with self.subTest(etiqueta, numpy=numpy):
                    self.assertEqual(self.revisa(msgs.types(numpy).JointTrajectory.decode_payload(payload)), error)

    def test_sin_numpy(self):
        """En un robot sin NumPy, los mismos errores."""
        script = ("import sys; sys.modules['numpy'] = None\n"
                  "from agmen.msgs import JointTrajectory, PointCloud\nfrom agmen import wire\n"
                  "for line in sys.stdin:\n"
                  "    try:\n        JointTrajectory.decode_payload(bytes.fromhex(line)).check(); print('-')\n"
                  "    except wire.WireError as e: print(e)\n"
                  "try: PointCloud().as_array()\nexcept ImportError as e: print(e)\n")
        env = {**os.environ, "PYTHONIOENCODING": "utf-8", "PYTHONPATH": str(HERE)}
        r = subprocess.run([sys.executable, "-c", script], input="".join(p.hex() + "\n" for _, p, _ in self.casos),
                           capture_output=True, encoding="utf-8", env=env)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(),
                         [e or "-" for _, _, e in self.casos] + ["PointCloud.as_array() necesita NumPy: pip install numpy"])

    def test_armada_a_mano(self):
        t = JointTrajectory(joints="b", time_from_start=[0, 1.5], positions=agmen.Tensor((2, 1), [1.0, 2.0]))
        self.assertIn("time_from_start[1] es 1.5: va en nanosegundos enteros", self.revisa(t))
        t = JointTrajectory(joints="b", time_from_start=[0], positions=agmen.Tensor((1, 2), [1.0]))
        self.assertIn("trae 1 datos", self.revisa(t))
        t = JointTrajectory(joints="b", time_from_start=[0], positions=[[1.0]])
        self.assertIn("pásale un numpy.ndarray", self.revisa(t))
        t = JointTrajectory(joints="b", time_from_start=[0], positions=agmen.Tensor((1, 1), [1.0]))
        self.assertEqual(self.revisa(t), "")
        # Lo que se revisa es lo que viaja: positions va en f32 y los tiempos en int64.
        for joints in (5, None, b"brazo", ["brazo"]):
            t = JointTrajectory(joints=joints, time_from_start=[0], positions=agmen.Tensor((1, 1), [1.0]))
            self.assertIn(f"joints es {joints!r}: va el nombre de su grupo", self.revisa(t))
        for forma in (5, None, ("a", "b")):
            with self.subTest(forma), self.assertRaisesRegex(schema.SchemaError, "la forma es una lista de enteros"):
                agmen.Tensor(forma, [1.0])
        T = agmen.Tensor
        for texto, kw in (
                ("positions[0, 1] es 1e+39: no cabe en f32", {"positions": T((1, 2), [1.0, 1e39])}),
                ("velocities[0, 0] es -1e+39: no cabe en f32", {"velocities": T((1, 1), [-1e39])}),
                ("positions[0, 0] es 'a': debe ser un número", {"positions": T((1, 1), ["a"])}),
                ("positions[0, 0] es None: debe ser un número", {"positions": T((1, 1), [None])}),
                ("'positions' debe ser una lista o un arreglo, no str", {"positions": T((1, 1), "a")}),
                ("'positions' no es una matriz de números", {"positions": {"shape": ("a", "b"), "data": [1.0]}}),
                ("time_from_start[0] es 9223372036854775808 ns y sumado a timestamp (0) no cabe",
                 {"time_from_start": [2**63]}),
                ("llegaron 0 y None", {"time_from_start": None}),
                ("llegaron 1.5 y [0]", {"timestamp": 1.5})):
            with self.subTest(texto):
                base = {"joints": "b", "time_from_start": [0], "positions": T((1, 1), [1.0])}
                self.assertIn(texto, self.revisa(JointTrajectory(**{**base, **kw})))

    @unittest.skipIf(np is None, "sin NumPy")
    def test_armada_a_mano_con_arreglos(self):
        def error(a, **kw):
            return self.revisa(JointTrajectory(joints="b", time_from_start=[0], positions=a, **kw))
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            self.assertIn("positions[0, 1] es 1e+39: no cabe en f32", error(np.array([[1.0, 1e39]])))
            self.assertIn("positions[0, 1] es infinito", error(np.array([[1.0, math.inf]])))
            self.assertIn("positions: se esperaban números y llegó un arreglo de <U1", error(np.array([["a"]])))
            self.assertIn("positions: se esperaban números y llegó un arreglo de object", error(np.array([[None]])))
            mascara = np.ma.array([[1.0]], mask=[[True]])
            self.assertIn("positions: llegó un arreglo con máscara", error(mascara))
            self.assertIn("effort: llegó un arreglo con máscara", error(np.ones((1, 1)), effort=mascara))
            self.assertIn("timestamp trae una máscara", error(np.ones((1, 1)), timestamp=np.ma.array(5, mask=True)))
            self.assertEqual(error(np.array([[1.0, 3.4e38]])), "")
            self.assertEqual(error(np.array([[1, 2]])), "")

    @unittest.skipIf(np is None, "sin NumPy")
    def test_as_array_y_from_array(self):
        q = np.arange(12.0).reshape(4, 3)                       # f64, como sale de casi todo
        t = JointTrajectory.from_array(q, np.arange(4) * 20_000_000, "brazo", velocities=q * 2, timestamp=7)
        self.assertEqual((t.timestamp, t.joints, t.time_from_start), (7, "brazo", [0, 20_000_000, 40_000_000, 60_000_000]))
        payload = t.encode_payload()
        a = JointTrajectory.decode_payload(payload).as_array()
        self.assertEqual((a.dtype, a.shape), (np.dtype("<f4"), (4, 3)))
        np.testing.assert_array_equal(a, q)
        self.assertTrue(np.shares_memory(a, np.frombuffer(payload, "u1")))
        self.assertEqual(JointTrajectory.decode_payload(payload).effort.shape, (0, 0))
        f4 = q.astype("f4")
        self.assertTrue(np.shares_memory(JointTrajectory.from_array(f4, range(4), "b").as_array(), f4))
        np.testing.assert_array_equal(JointTrajectory.from_array(q.astype(">f4"), range(4), "b").as_array(), q)
        for texto, args, kw in (
                ("nanosegundos enteros", (q, [0, 0.02, 0.04, 0.06]), {}),
                ("nanosegundos enteros", (q, 20_000_000), {}),
                ("time_from_start trae 3 instantes", (q, range(3)), {}),
                ("llegó con 1 dimensiones", (q[0], range(3)), {}),
                ("positions[0, 0] es infinito", (np.full((4, 3), 1e300), range(4)), {}),    # no cabe en f32
                ("positions[0, 0] es NaN", (np.full((4, 3), np.nan), range(4)), {}),
                ("effort tiene forma [3, 3]", (q, range(4)), {"effort": q[:3]}),
                ("se esperaban números", (q.astype("U3"), range(4)), {}),
                ("una posición ni un tiempo pueden faltar", (np.ma.array(q, mask=q > 3), range(4)), {}),
                ("time_from_start: llegó un arreglo con máscara", (q, np.ma.arange(4)), {}),
                ("no cabe en un time", (q, range(4)), {"timestamp": 2**63 - 3})):
            with self.subTest(texto), self.assertRaises(wire.WireError) as cm:
                JointTrajectory.from_array(*args, "brazo", **kw)
            self.assertIn(texto, str(cm.exception))
        sin_columnas = JointTrajectory.from_array(q, range(4), "b", velocities=np.zeros((4, 0)))
        self.assertEqual(JointTrajectory.decode_payload(sin_columnas.encode_payload()).velocities.shape, (4, 0))
        with self.assertRaisesRegex(wire.WireError, "joints está vacío"):
            JointTrajectory.from_array(q, range(4), "")
        with self.assertRaises(TypeError):
            JointTrajectory.from_array(q, range(4))             # el grupo no se adivina
        with self.assertRaisesRegex(wire.WireError, "no trae ningún instante"):
            JointTrajectory(joints="b").as_array()              # as_array() la revisa: nunca sale una incoherente


@unittest.skipIf(np is None, "sin NumPy")
class ConNumpy(unittest.TestCase):
    def falla(self, texto, f, *args, **kw):
        with self.subTest(texto):
            with self.assertRaises(wire.WireError) as cm:
                f(*args, **kw)
            self.assertIn(texto, str(cm.exception))


class TestPointCloud(ConNumpy):
    def test_sin_copiar(self):
        puntos = np.random.default_rng(1).random((1000, 4)).astype("f4")
        nube = PointCloud.from_array(puntos, frame_id="lidar", timestamp=5, pose=Pose(Vector3(1, 2, 3)))
        self.assertTrue(np.shares_memory(nube.data, puntos), "contiguo y little-endian: tampoco se copia al armarla")
        payload = nube.encode_payload()
        got = PointCloud.decode_payload(payload)
        self.assertEqual((got.timestamp, got.frame_id, got.pose.position.z, got.point_stride), (5, "lidar", 3.0, 16))
        self.assertEqual([(f.name, f.offset, f.type) for f in got.fields],
                         [("x", 0, N.FLOAT32), ("y", 4, N.FLOAT32), ("z", 8, N.FLOAT32), ("intensity", 12, N.FLOAT32)])
        a = got.as_array()
        self.assertTrue(np.shares_memory(a, np.frombuffer(payload, "u1")))
        self.assertFalse(a.flags.writeable)
        self.assertEqual(a.shape, (1000,))
        for k, name in enumerate(("x", "y", "z", "intensity")):
            np.testing.assert_array_equal(a[name], puntos[:, k])

    def test_todos_los_tipos(self):
        """Con campos desordenados, huecos y float16: cada número es el que puso struct.pack en el vector."""
        payload = next(p for n, e, _, p in load_vectors()[1] if e == "todos_los_tipos")
        a = PointCloud.decode_payload(payload).as_array()
        self.assertEqual(a.dtype["half"], np.dtype("<f2"))
        self.assertEqual([a[0][n].item() for n in ("u8", "i8", "u16", "i16", "half", "u32", "i32", "x", "y", "f64")],
                         [200, -100, 60000, -30000, 1.5, 4_000_000_000, -2_000_000_000, 1.25, -2.5, 1e-300])
        self.assertTrue(np.isnan(a["y"][1]) and np.isinf(a["f64"][1]))       # NaN: un punto sin medida, tal cual
        # Y de regreso: los mismos campos, huecos y bytes.
        otra = PointCloud.from_array(a, timestamp=1)
        self.assertEqual((otra.point_stride, bytes(otra.data)), (32, bytes(PointCloud.decode_payload(payload).data)))
        self.assertEqual([(f.name, f.offset, f.type) for f in otra.fields],
                         [(f.name, f.offset, f.type) for f in PointCloud.decode_payload(payload).fields])

    def test_cada_tipo_de_ida_y_vuelta(self):
        for dt in ("u1", "i1", "u2", "i2", "u4", "i4", "f2", "f4", "f8"):
            for orden in "<>":
                with self.subTest(orden + dt):
                    x = np.array([[0, 1, 2], [3, 4, 100]], dtype=orden + dt)
                    got = PointCloud.decode_payload(PointCloud.from_array(x).encode_payload()).as_array()
                    self.assertEqual(got.dtype["x"], np.dtype("<" + dt))
                    np.testing.assert_array_equal(np.stack([got["x"], got["y"], got["z"]], 1), x)

    def test_from_array_no_contiguo_y_big_endian(self):
        base = np.arange(60, dtype="f4").reshape(10, 6)
        for etiqueta, a in (("columnas", base[:, 1:4]), ("salteado", base[::2, :3]), ("al revés", base[::-1, 2::-1]),
                            ("fortran", np.asfortranarray(base[:, :3])), ("big-endian", base[:, :3].astype(">f4")),
                            ("lista", base[:, :3].tolist())):
            with self.subTest(etiqueta):
                got = PointCloud.decode_payload(PointCloud.from_array(a).encode_payload()).as_array()
                np.testing.assert_array_equal(np.stack([got["x"], got["y"], got["z"]], 1), np.asarray(a))
        s = np.zeros(6, dtype=[("x", ">f4"), ("n", ">u2"), ("y", "<f8")])
        s["x"], s["n"], s["y"] = np.arange(6), 258, 0.5
        got = PointCloud.from_array(s[::2]).as_array()
        self.assertEqual((got["x"].tolist(), got["n"].tolist(), got["y"].tolist()), ([0, 2, 4], [258] * 3, [0.5] * 3))
        self.assertEqual(got.dtype.itemsize, 14)

    def test_los_huecos_salen_en_cero(self):
        """Lo que hay entre campos nunca se publica: podría ser memoria vieja del proceso o un campo que se quitó."""
        dt = np.dtype({"names": ["x", "y", "z", "i"], "formats": ["<f4", "<f4", "<f4", ">f4"],
                       "offsets": [0, 4, 8, 16], "itemsize": 32})
        crudo = np.frombuffer(bytearray(b"\xee" * 32 * 400), dt)       # con basura en los huecos
        for n in dt.names:
            crudo[n] = 1.5
        huecos = np.ones(32, bool)
        huecos[[*range(12), *range(16, 20)]] = False
        for etiqueta, a in (("contiguo", crudo), ("salteado", crudo[::2]), ("filtrado", crudo[crudo["x"] > 0]),
                            ("menos campos", crudo[["x", "y", "z"]])):
            with self.subTest(etiqueta):
                nube = PointCloud.from_array(a)
                b = np.frombuffer(bytes(nube.data), "u1").reshape(-1, 32)
                self.assertFalse(b[:, huecos].any())
                if etiqueta == "menos campos":
                    self.assertFalse(b[:, 16:20].any(), "el campo que se quitó no viaja")
                got = nube.as_array()
                for n in a.dtype.names:
                    self.assertEqual((len(got), set(got[n].tolist())), (len(a), {1.5}))
        mapa = Grid.from_array(crudo.reshape(20, 20)[:, ::2], 1)
        self.assertFalse(np.frombuffer(bytes(mapa.data), "u1").reshape(-1, 32)[:, huecos].any())
        self.assertEqual((mapa.as_array().shape, set(mapa.as_array()["i"].ravel().tolist())), ((20, 10), {1.5}))
        self.assertTrue((crudo.view("u1").reshape(-1, 32)[:, huecos] == 0xEE).all(),
                        "el arreglo de quien publica no se toca")
        junto = np.zeros(5, [("x", "<f4"), ("y", "<f4")])
        self.assertTrue(np.shares_memory(PointCloud.from_array(junto).data, junto), "sin huecos no se copia")

    def test_vacia_y_campos_a_mano(self):
        got = PointCloud.decode_payload(PointCloud.from_array(np.zeros((0, 3), "f4")).encode_payload())
        self.assertEqual(got.as_array().shape, (0,))
        nube = PointCloud.from_array(np.zeros((2, 5), "f4"), ("x", "y", "z", "ring", "intensity"))
        self.assertEqual(nube.as_array().dtype.names, ("x", "y", "z", "ring", "intensity"))
        self.assertEqual(PointCloud.from_array(np.zeros((2, 2), "f4"), ("x", "y")).as_array().dtype.names, ("x", "y"))

    def test_as_array_datos_que_no_cuadran(self):
        def nube(fields, stride, n):
            return PointCloud(point_stride=stride, fields=[PackedElementField(*f) for f in fields], data=bytes(n))
        x, y = ("x", 0, N.FLOAT32), ("y", 4, N.FLOAT32)
        for texto, args in (
                ("fields está vacío", ([], 12, 12)),
                ("point_stride es 0", ([x], 0, 12)),
                ("point_stride es 4294967295", ([x], 2**32 - 1, 0)),
                ("no es un número entero de puntos de 8 bytes", ([x, y], 8, 20)),
                ("el campo 'y' (FLOAT32) va del byte 4 al 8 y point_stride es 7: se sale", ([x, y], 7, 7)),
                ("va del byte 4294967295 al 4294967303", ([("x", 2**32 - 1, N.FLOAT64)], 8, 8)),
                ("los campos 'x' y 'b' se enciman ('b' empieza en el byte 3 y 'x' termina en el 4)",
                 ([("b", 3, N.UINT8), x], 8, 8)),
                ("el campo 'x' está dos veces", ([x, ("x", 4, N.FLOAT32)], 8, 8)),
                ("un campo no tiene nombre", ([("", 0, N.UINT8)], 1, 1)),
                ("el campo 'x' es de tipo UNKNOWN", ([("x", 0, N.UNKNOWN)], 4, 4)),
                ("el campo 'x' es de tipo 10, que no es un NumericType", ([("x", 0, 10)], 4, 4))):
            self.falla(texto, nube(*args).as_array)
        self.assertEqual(nube([("x", 0, 7)], 4, 8).as_array().dtype["x"], np.dtype("<f4"))   # el entero también vale
        for malos in (5, None, "xyz", [5], np.array(["x", "y"]), [PackedElementField(5, 0, N.FLOAT32)], [PackedElementField("x", "0", N.FLOAT32)]):
            with self.subTest(malos), self.assertRaisesRegex(wire.WireError, "fields (es una lista de|está vacío)"):
                PointCloud(point_stride=4, fields=malos, data=bytes(4)).as_array()
        for tipo in (np.uint32, np.int64):                      # un uint32 no da la vuelta al sumarle el tamaño
            self.falla("va del byte 4294967295 al 4294967299 y point_stride es 8: se sale",
                       nube([("x", tipo(2**32 - 1), N.FLOAT32)], 8, 8).as_array)
        self.assertEqual(nube([("x", np.uint32(4), np.uint8(7))], np.uint32(8), 16).as_array().shape, (2,))
        for malo in (None, "4", 4.0):
            self.falla(f"PointCloud: point_stride es {malo!r}: debe ser un entero", nube([x], malo, 4).as_array)
        self.falla("'data' debe ser bytes", PointCloud(point_stride=4, fields=[PackedElementField(*x)],
                                                       data="hola").as_array)

    def test_from_array_que_no_se_puede(self):
        f = PointCloud.from_array
        for texto, args in (
                ("usa arreglo.reshape(-1, 3)", (np.zeros((4, 5, 3), "f4"),)),
                ("no de forma (3,)", (np.zeros(3, "f4"),)),
                ("con 5 columnas no sé cómo se llaman", (np.zeros((2, 5), "f4"),)),
                ("fields trae 2 nombres y el arreglo 3 columnas", (np.zeros((2, 3), "f4"), ("x", "y"))),
                ("al menos dos de x, y, z", (np.zeros((2, 3), "f4"), ("a", "b", "x"))),
                ("el campo 'x' está dos veces", (np.zeros((2, 3), "f4"), ("x", "x", "y"))),
                ("es int64 y Foxglove no tiene ese tipo", (np.zeros((2, 3), "i8"),)),
                ("es bool y Foxglove", (np.zeros((2, 3), bool),)),
                ("es complex64 y Foxglove", (np.zeros((2, 3), "c8"),)),
                ("no pude hacer un arreglo", ([[1, 2, 3], [4]],)),
                ("no pases fields=", (np.zeros(2, [("x", "f4"), ("y", "f4")]), ("x", "y"))),
                ("fields son los nombres de las columnas, en orden, ej. (\"x\", \"y\", \"z\", \"intensity\"); llegó 5",
                 (np.zeros((2, 3), "f4"), 5)),
                ("llegó ('x', 'y', 5)", (np.zeros((2, 3), "f4"), ("x", "y", 5))),
                ("fields son los nombres", (np.zeros((2, 3), "f4"), {"x", "y", "z"})),       # un set no tiene orden
                ("llegó un arreglo con máscara (np.ma)", (np.ma.zeros((2, 3), "f4"),)),
                ("np.ma.stack(arreglo).filled(np.nan)", ([np.ma.zeros(3, "f4")] * 2,)),
                ("usa arreglo.reshape(-1)", (np.zeros((2, 2), [("x", "f4"), ("y", "f4")]),)),
                ("el campo 'p' trae varios números", (np.zeros(2, [("x", "f4"), ("y", "f4"), ("p", "f4", 3)]),)),
                ("se enciman", (np.zeros(2, np.dtype({"names": ["x", "y"], "formats": ["<f4", "<f4"],
                                                      "offsets": [0, 2]})),))):
            self.falla(texto, f, *args)


class TestGrid(ConNumpy):
    def test_ocupacion(self):
        celdas = np.array([[-1, 0, 100], [50, -1, 1]])
        mapa = Grid.from_occupancy(celdas, 0.05, occupied=100, frame_id="map", pose=Pose(Vector3(-1, -2, 0)))
        self.assertEqual([(f.name, f.offset, f.type) for f in mapa.fields], [("occupancy", 0, N.INT8)])
        self.assertEqual((mapa.column_count, mapa.row_stride, mapa.cell_stride, mapa.cell_size), (3, 3, 1, Vector2(0.05, 0.05)))
        payload = mapa.encode_payload()
        got = Grid.decode_payload(payload)
        for a in (got.occupancy(), got.as_array()):
            self.assertEqual(a.dtype, np.int8)
            np.testing.assert_array_equal(a, celdas)
            self.assertTrue(np.shares_memory(a, np.frombuffer(payload, "u1")))
        otra = Grid.from_occupancy(got.occupancy(), 0.05, occupied=100, timestamp=got.timestamp, frame_id="map",
                                   pose=got.pose)
        self.assertEqual(otra.encode_payload(), payload, "ida y vuelta: occupancy() → from_occupancy(occupied=100)")
        f = Grid.from_occupancy
        self.falla("hay una celda en 101", f, [[0, 101]], 1, occupied=100)
        self.falla("hay una celda en -2", f, [[0, -2]], 1, occupied=100)
        self.falla("hay una celda en 255", f, np.full((2, 2), 255, "u1"), 1, occupied=100)  # lo de un PGM: no es -1
        for vale in ([[0, 0]], [[-1, -1]], [[-1, 0]], [[0, 2]], [[0, 100]]):
            self.assertEqual(f(vale, 1, occupied=100).occupancy().tolist(), vale)

    def test_occupied_1(self):
        f = Grid.from_occupancy
        for dt in ("i1", "i8", "f2"):
            a = np.array([[-1, 0, 1], [1, 1, 0]], "i1").astype(dt)
            if dt == "f2":
                self.falla("se esperaban enteros", f, a, 1, occupied=1)
                continue
            m = f(a, 1, occupied=1)
            self.assertEqual(m.occupancy().tolist(), [[-1, 0, 100], [100, 100, 0]])
            self.assertEqual(a.tolist(), [[-1, 0, 1], [1, 1, 0]], "el arreglo de quien publica no se toca")
        self.assertEqual(f(np.array([[0, 1]], "u8"), 1, occupied=1).occupancy().tolist(), [[0, 100]])
        self.assertEqual(f(np.zeros((0, 2), "i1"), 1, occupied=1).occupancy().shape, (0, 2))
        for malo, a in ((50, [[0, 50]]), (100, [[0, 1, 100]]), (-2, [[1, -2]]), (2, [[2]]),
                        (255, np.array([[1, 255]], "u1"))):                         # nada se recorta
            self.falla(f"hay una celda en {malo} y con occupied=1 solo van", f, a, 1, occupied=1)

    def test_occupied_es_obligatorio(self):
        f = Grid.from_occupancy
        for a in ([[0, 1]], [[0, 100]], [[0, 0]]):                                  # siempre, no según los datos
            with self.assertRaises(wire.WireError) as cm:
                f(a, 1)
            for parte in ("di con occupied=", "occupied=1 si trae -1, 0 y 1 (no se sabe, libre, ocupado)",
                          "occupied=100 si va de -1 a 100"):
                self.assertIn(parte, str(cm.exception))
        for malo in (True, 0, 50, 255, "1", 1.0, np.array([1, 2])):
            self.falla("solo puede ser 1 o 100", f, [[0]], 1, occupied=malo)
        self.assertEqual(f([[0, 1]], 1, occupied=np.int64(1)).occupancy().tolist(), [[0, 100]])
        with self.assertRaises(TypeError):
            f([[0]], 1, 100)                                                        # solo por nombre

    def test_maximo_1_avisa_una_vez(self):
        """Con occupied=100, un máximo de 1 nunca es un error: un aviso, una sola vez por proceso."""
        script = ("import sys\nfrom agmen import msgs\n"
                  "for numpy in (False, True):\n"
                  "    G = msgs.types(numpy).Grid\n"
                  "    for a in ([[0, 0]], [[-1, -1]], [[0, 2]], [[0, 100]]):\n"
                  "        G.from_occupancy(a, 1, occupied=100)\n"
                  "    print('hasta aquí, nada', file=sys.stderr) if not numpy else None\n"
                  "    for a in ([[0, 1]], [[-1, 1]]):\n"
                  "        assert G.from_occupancy(a, 1, occupied=100).occupancy().tolist() == a\n"
                  "        G.from_occupancy([[0, 1]], 1, occupied=1)\n")
        env = {**os.environ, "PYTHONIOENCODING": "utf-8", "PYTHONPATH": str(HERE)}
        r = subprocess.run([sys.executable, "-c", script], capture_output=True, encoding="utf-8", env=env)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(r.stderr.startswith("hasta aquí, nada"), r.stderr)
        self.assertEqual(r.stderr.count("⚠"), 1, r.stderr)
        self.assertIn("es 1 % ocupado (casi libre). Si en tu mapa 1 es ocupado, usa occupied=1", r.stderr)

    def receta(self, a, **kw) -> str:
        """La receta que da el error (la llamada completa), o ""."""
        with self.assertRaises(wire.WireError) as cm:
            Grid.from_occupancy(a, 1, **kw)
        m = re.search(r": (Grid\.from_occupancy\(.*\))$", str(cm.exception))
        return m.group(1) if m else ""

    def test_las_recetas_no_danan_el_mapa(self):
        """Lo que dice el error, copiado y pegado, da el mapa correcto: una pared nunca queda libre."""
        nan = math.nan
        for a, bien in (
                (np.array([[0.0, 100.0, 0.0]]), [[0, 100, 0]]),                  # np.zeros() lleno de 0 y 100
                (np.array([[-1.0, 0.0, 99.6, 1.5]]), [[-1, 0, 100, 2]]),
                (np.array([[nan, 0.0, 100.0]]), [[-1, 0, 100]]),
                (np.array([[0.5, nan, 1.0, 0.0, -1.0]]), [[50, -1, 100, 0, -1]]),
                (np.array([[0.0, 1.0]], dtype="f2"), [[0, 100]]),
                (np.zeros((1, 2)), [[0, 0]]), (np.full((1, 2), -1.0), [[-1, -1]]), (np.full((1, 2), nan), [[-1, -1]]),
                (np.array([[True, False]]), [[100, 0]])):
            for kw in ({}, {"occupied": 1}, {"occupied": 100}):
                with self.subTest(a=a.tolist(), dtype=str(a.dtype), **kw):
                    receta = self.receta(a, **kw)
                    with warnings.catch_warnings():
                        warnings.simplefilter("error")                          # ni desborda ni convierte un NaN
                        mapa = eval(receta, {"np": np, "a": a, "Grid": Grid, "cell_size": 0.05})
                        lista = a.tolist()                                      # y si llegó como lista
                        otro = eval(self.receta(lista, **kw), {"np": np, "a": lista, "Grid": Grid, "cell_size": 0.05})
                    self.assertEqual(mapa.occupancy().tolist(), bien)
                    self.assertEqual(otro.occupancy().tolist(), bien)
        # Lo que no se entiende no lleva receta: dice qué llegó.
        for a in ([[0.0, 255.0]], [[-2.0, 1.0]], [[0.0, math.inf]], [[-0.5, 1.0]], [[-0.5, 50.0]]):
            self.assertEqual(self.receta(a), "", a)
        self.falla("Van de 0 a 255: no son por cientos", Grid.from_occupancy, [[0.0, 255.0]], 1)
        self.assertEqual(self.receta([["a", "b"]]), "")

    def test_occupancy_de_otra_cosa(self):
        self.falla("este trae 'altura' (FLOAT32)", Grid.from_array(np.zeros((2, 2), "f4"), 1, "altura").occupancy)
        self.falla("este trae ninguno", Grid().occupancy)
        self.falla("fields es una lista de PackedElementField", Grid(cell_stride=1, fields=5).occupancy)
        self.falla("hay una celda en -100", Grid.from_array(np.full((2, 2), -100, "i1"), 1, "occupancy").occupancy)

    def test_un_campo_y_varios(self):
        alturas = np.arange(6, dtype="f4").reshape(2, 3)
        g = Grid.decode_payload(Grid.from_array(alturas, (0.5, 0.25), "elevation").encode_payload())
        self.assertEqual((g.cell_size, g.row_stride, g.fields[0].name), (Vector2(0.5, 0.25), 12, "elevation"))
        np.testing.assert_array_equal(g.as_array(), alturas)
        self.assertEqual(Grid.from_array(alturas, 1).fields[0].name, "value")
        np.testing.assert_array_equal(Grid.from_array(alturas.T, 1).as_array(), alturas.T)          # no contiguo
        np.testing.assert_array_equal(Grid.from_array(alturas.astype(">f8"), 1).as_array(), alturas)
        color = np.zeros((2, 3), [(c, "u1") for c in ("red", "green", "blue", "alpha")])
        color["blue"] = [[1, 2, 3], [4, 5, 6]]
        g = Grid.decode_payload(Grid.from_array(color, 1).encode_payload())
        self.assertEqual((g.as_array().shape, g.cell_stride), ((2, 3), 4))
        np.testing.assert_array_equal(g.as_array()["blue"], color["blue"])

    def test_renglones_con_relleno(self):
        payload = next(p for n, e, _, p in load_vectors()[1] if e == "con_relleno")
        a = Grid.decode_payload(payload).as_array()
        self.assertTrue(np.shares_memory(a, np.frombuffer(payload, "u1")))
        self.assertEqual((a["clase"].tolist(), a["elevation"].tolist()),
                         ([[1, 2], [3, 4], [5, 6]], [[1.5, -1.0], [3.5, -3.0], [5.5, -5.0]]))

    def test_datos_que_no_cuadran(self):
        def g(**kw):
            base = {"column_count": 3, "cell_size": Vector2(1, 1), "row_stride": 12, "cell_stride": 4,
                    "fields": [PackedElementField("v", 0, N.FLOAT32)], "data": bytes(24)}
            return Grid(**{**base, **kw}).as_array
        self.assertEqual(g()().shape, (2, 3))
        self.assertEqual(g(data=b"")().shape, (0, 3))
        for texto, kw in (
                ("column_count es 0", {"column_count": 0}),
                ("row_stride es 0 y un renglón de 3 columnas", {"row_stride": 0}),
                ("row_stride es 11 y un renglón de 3 columnas de 4 bytes mide 12", {"row_stride": 11}),
                ("mide 17179869180", {"column_count": 2**32 - 1}),
                ("cell_stride es 0", {"cell_stride": 0}),
                ("cell_stride es 3: se sale", {"cell_stride": 3}),
                ("no es un número entero de renglones de 12 bytes", {"data": bytes(23)}),
                ("fields está vacío", {"fields": []}),
                ("de tipo UNKNOWN", {"fields": [PackedElementField("v")]}),
                ("se enciman", {"fields": [PackedElementField("v", 0, N.FLOAT32), PackedElementField("w", 2, N.INT8)]}),
                ("column_count es None: debe ser un entero", {"column_count": None}),
                ("row_stride trae una máscara", {"row_stride": np.ma.array(12, mask=True)}),
                ("row_stride es '12': debe ser un entero", {"row_stride": "12"}),
                ("cell_stride es None: debe ser un entero", {"cell_stride": None}),
                ("mide 17179869180", {"column_count": np.uint32(2**32 - 1), "cell_stride": np.uint32(4)}),
                ("cell_size es None: debe ser un Vector2", {"cell_size": None}),
                ("cell_size es (0, 0)", {"cell_size": Vector2()}),
                ("cell_size es (nan, 1)", {"cell_size": Vector2(math.nan, 1)}),
                ("cell_size es (inf, 1)", {"cell_size": Vector2(math.inf, 1)}),
                ("cell_size es (1, -1)", {"cell_size": Vector2(1, -1)})):
            self.falla(texto, g(**kw))

    def test_from_array_que_no_se_puede(self):
        f = Grid.from_array
        for texto, args in (
                ("no de forma (4,)", (np.zeros(4), 1)),
                ("usa un arreglo con campos con nombre", (np.zeros((2, 2, 3)), 1)),
                ("0 columnas", (np.zeros((2, 0)), 1)),
                ("cell_size es (nan, nan)", (np.zeros((2, 2)), math.nan)),
                ("cell_size es (0, 0)", (np.zeros((2, 2)), 0)),
                ("cell_size son los metros por celda", (np.zeros((2, 2)), "0.05 m")),
                ("cell_size son los metros por celda", (np.zeros((2, 2)), (1, 2, 3))),
                ("cell_size son los metros por celda", (np.zeros((2, 2)), None)),
                ("el campo 'value' es int64", (np.zeros((2, 2), "i8"), 1)),
                ("field es el nombre del valor de cada celda", (np.zeros((2, 2), "f4"), 1, 5)),
                ("llegó un arreglo con máscara", (np.ma.zeros((2, 2), "f4"), 1)),
                ("no pases field=", (np.zeros((2, 2), [("a", "u1")]), 1, "b"))):
            self.falla(texto, f, *args)
        # El error de la máscara dice qué poner, y copiado funciona (como en TestRecetasDeMascara).
        for dt in ("i1", "u1", "u4", "i8", "?", "f4"):
            a = np.ma.array(np.array([[0, 1]], dt), mask=[[0, 1]])
            with self.subTest(dt), self.assertRaises(wire.WireError) as cm:
                Grid.from_occupancy(a, 1, occupied=1)
            lleno = eval(str(cm.exception).rsplit("(no se sabe): ", 1)[1], {"np": np, "arreglo": a})
            if dt != "f4":
                self.assertEqual(Grid.from_occupancy(lleno, 1, occupied=1).occupancy().tolist(), [[0, -1]])


class TestLaserScan(ConNumpy):
    def test_ida_y_vuelta(self):
        r = np.array([1.0, math.inf, -math.inf, math.nan, 2.5], dtype="f4")
        scan = LaserScan.from_array(r, -1, 1, intensities=[1, 2, 3, 4, 5], frame_id="laser", timestamp=9)
        payload = scan.encode_payload()
        got = LaserScan.decode_payload(payload)
        self.assertEqual((got.timestamp, got.frame_id, got.start_angle, got.intensities), (9, "laser", -1.0, [1, 2, 3, 4, 5]))
        np.testing.assert_array_equal(got.as_array(), r)                        # inf y NaN tienen significado: tal cual
        np.testing.assert_allclose(got.angles(), [-1, -0.5, 0, 0.5, 1])
        self.assertEqual(LaserScan.from_array([1.0], 0, 0).angles().tolist(), [0.0])
        for rayos, algo in (([1.0, -math.inf], True), ([1.0, math.nan, math.inf], False), ([0.4, math.nan], True)):
            self.assertEqual((LaserScan.from_array(rayos, 0, 1).as_array() < 0.5).any(), algo)   # el ejemplo de as_array()
        self.assertEqual(LaserScan().as_array().shape, (0,))
        np.testing.assert_array_equal(LaserScan.from_array(np.arange(8, dtype=">f4")[::2], 0, 1).as_array(), [0, 2, 4, 6])

    def test_sin_copiar_con_numpy(self):
        payload = LaserScan.from_array(np.arange(100.0), 0, 1).encode_payload()
        got = msgs.types(numpy=True).LaserScan.decode_payload(payload)
        self.assertTrue(np.shares_memory(got.as_array(), np.frombuffer(payload, "u1")))
        self.assertFalse(got.as_array().flags.writeable)

    def test_errores(self):
        f = LaserScan.from_array
        for texto, args, kw in (
                ("hay 3 distancias y 2 intensidades", ([1, 2, 3], 0, 1), {"intensities": [1, 2]}),
                ("start_angle es nan", ([1, 2], math.nan, 1), {}),
                ("end_angle es inf", ([1, 2], 0, math.inf), {}),
                ("valen lo mismo (0) y hay 2 rayos", ([1, 2], 0, 0), {}),
                ("son números (en radianes)", ([1, 2], "0", None), {}),
                ("no de forma (2, 2)", ([[1, 2], [3, 4]], 0, 1), {}),
                ("se esperaban números", (["a", "b"], 0, 1), {}),
                ("ranges: llegó un arreglo con máscara", (np.ma.zeros(2), 0, 1), {}),
                ("intensities: llegó un arreglo con máscara", (np.zeros(2), 0, 1), {"intensities": np.ma.zeros(2)}),
                ("intensities debe ser una lista", ([1], 0, 1), {"intensities": [[1]]})):
            self.falla(texto, f, *args, **kw)
        self.falla("hay 2 distancias y 1 intensidades", LaserScan(end_angle=1.0, ranges=[1, 2], intensities=[1]).as_array)
        self.falla("o [] si el láser no las da; llegó None", LaserScan(intensities=None).as_array)
        self.falla("ranges: se esperaban números", LaserScan(ranges=None).as_array)
        self.falla("start_angle es None", LaserScan(start_angle=None).as_array)
        np.testing.assert_allclose(LaserScan(end_angle=2**70, ranges=[1, 2, 3]).angles(), [0, 2.0**69, 2.0**70])
        self.falla("deben ser números", LaserScan(start_angle=10**400, ranges=[1, 2]).angles)
        self.falla("valen lo mismo", LaserScan(ranges=[1, 2]).angles)


class TestPuntosDelLaser(unittest.TestCase):
    """LaserScan.points(), contra ángulos puestos a mano. Con y sin NumPy, lo mismo."""
    G90 = math.pi / 2
    CASOS = [
        # rayos a la derecha (-90°), al frente y a la izquierda
        (dict(ranges=[2.0, 3.0, 4.0], start_angle=-G90, end_angle=G90), [(0, -2, 0), (3, 0, 0), (0, 4, 0)]),
        (dict(ranges=[1.0, 2.0], start_angle=math.pi / 4, end_angle=math.pi / 4 * 3),
         [(math.sqrt(0.5), math.sqrt(0.5), 0), (-math.sqrt(2), math.sqrt(2), 0)]),
        (dict(ranges=[1.0, 1.0], start_angle=G90, end_angle=0.0), [(0, 1, 0), (1, 0, 0)]),            # gira al revés
        (dict(ranges=[5.0], start_angle=G90, end_angle=G90), [(0, 5, 0)]),
        (dict(ranges=[math.inf, 3.0, math.nan, -math.inf, 4.0], start_angle=-G90, end_angle=G90), [None, (
            3 * math.sqrt(0.5), -3 * math.sqrt(0.5), 0), None, None, (0, 4, 0)]),
        (dict(ranges=[math.inf, math.nan], end_angle=1.0), [None, None]),
        (dict(), []),
        # El láser está movido en su marco: 1 m al frente, 0.5 m arriba y girado 90° a la izquierda.
        (dict(ranges=[2.0, 3.0], start_angle=0.0, end_angle=G90,
              pose=Pose(Vector3(1, 0, 0.5), msgs.Quaternion(0, 0, math.sqrt(0.5), math.sqrt(0.5)))),
         [(1, 2, 0.5), (-2, 0, 0.5)]),
        # Solo movido, sin girar.
        (dict(ranges=[2.0, math.nan, 3.0], start_angle=0.0, end_angle=G90, pose=Pose(Vector3(1, -2, 0.5))),
         [(3, -2, 0.5), None, (1, 1, 0.5)]),
        # Un cuaternión que mide 1.0009 se acepta y no estira los puntos: 1000 m siguen siendo 1000 m.
        (dict(ranges=[1000.0, 1000.0], start_angle=0.0, end_angle=G90, pose=Pose(Vector3(), msgs.Quaternion(0, 0, 0, 1.0009))),
         [(1000, 0, 0), (0, 1000, 0)]),
        (dict(ranges=[1000.0], pose=Pose(Vector3(), msgs.Quaternion(0, 0, 0.9991 * math.sqrt(0.5), 0.9991 * math.sqrt(0.5)))),
         [(0, 1000, 0)]),
        # De cabeza (180° sobre x): la izquierda queda a la derecha.
        (dict(ranges=[2.0, math.inf, 3.0], start_angle=-G90, end_angle=G90,
              pose=Pose(Vector3(0, 0, 1), msgs.Quaternion(1, 0, 0, 0))), [(0, 2, 1), None, (0, -3, 1)]),
        # 120° sobre (1, 1, 1): x → y → z → x. Con la rotación al revés daría otra cosa.
        (dict(ranges=[2.0, 3.0], start_angle=0.0, end_angle=G90,
              pose=Pose(Vector3(), msgs.Quaternion(0.5, 0.5, 0.5, 0.5))), [(0, 2, 0), (0, 0, 3)]),
    ]

    def revisar(self, points, tupla):
        nan = (math.nan,) * 3
        for campos, bien in self.CASOS:
            for keep in (False, True):
                want = [w or nan for w in bien if w or keep]
                with self.subTest(campos=campos, keep=keep):
                    got = points(LaserScan(**campos), keep_invalid=keep)
                    self.assertEqual(len(got), len(want))
                    self.assertIsInstance(got, list if tupla else np.ndarray)
                    for g, w in zip(got, want):
                        for a, b in zip(g, w):
                            self.assertTrue(math.isnan(a) if math.isnan(b) else abs(a - b) < 1e-9, (got, want))

    @unittest.skipIf(np is None, "sin NumPy")
    def test_con_numpy(self):
        self.revisar(LaserScan.points, False)
        a = LaserScan().points()
        self.assertEqual((a.shape, a.dtype), ((0, 3), np.float64))
        scan = LaserScan.from_array(np.random.default_rng(3).random(50), -1, 1)
        got = msgs.types(numpy=True).LaserScan.decode_payload(scan.encode_payload()).points()
        self.assertTrue((got[:, 2] == 0).all())
        np.testing.assert_allclose(np.hypot(got[:, 0], got[:, 1]), scan.as_array())
        np.testing.assert_allclose(np.arctan2(got[:, 1], got[:, 0]), scan.angles())

    def test_sin_numpy(self):
        with mock.patch.dict(sys.modules, {"numpy": None}):
            self.revisar(LaserScan.points, True)
            self.assertEqual(LaserScan(ranges=[1.0], end_angle=0.0).points(), [(1.0, 0.0, 0.0)])
            self.errores()
            self.ultimo_rayo()

    @unittest.skipIf(np is None, "sin NumPy")
    def test_errores_con_numpy(self):
        self.errores()
        self.ultimo_rayo()

    def ultimo_rayo(self):
        """El último rayo va exacto en end_angle: sumando pasos no cae ahí."""
        for n, start, end in ((4, -2.2, 2.1), (7, 2.0, -0.4), (11, 1.6, -3.0)):
            self.assertNotEqual(math.sin(start + (n - 1) * ((end - start) / (n - 1))), math.sin(end))
            y = LaserScan(ranges=[1.0] * n, start_angle=start, end_angle=end).points()[-1][1]
            self.assertLessEqual(abs(y - math.sin(end)), math.ulp(y) / 2)

    @unittest.skipIf(np is None, "sin NumPy")
    def test_valores_extremos(self):
        """Lo mismo con y sin NumPy: los puntos, o un WireError. Nunca un inf ni un nan que no se pidió, ni un aviso."""
        H, Q = 1.7e308, msgs.Quaternion
        q45 = Q(0, 0, math.sin(math.pi / 8), math.cos(math.pi / 8))

        def puntos(campos, **kw):
            with warnings.catch_warnings():
                warnings.simplefilter("error")
                try:
                    return [tuple(p) for p in LaserScan(**{"end_angle": 1.0, **campos}).points(**kw)]
                except wire.WireError as e:
                    return str(e)

        for campos, texto in (
                ({"ranges": [1.0, 2.0, 3.0], "start_angle": -H, "end_angle": H}, "su diferencia no cabe en un f64"),
                ({"ranges": [1.0, 2.0], "end_angle": 10**400}, "deben ser números"),
                ({"ranges": [1.0, 2.0], "end_angle": 2**70}, None),
                ({"ranges": [H, 1.0]}, None),
                ({"ranges": [1.0, H], "pose": Pose(Vector3(H, H, 0), q45)}, "ranges[1] es 1.7e+308 m: su punto"),
                ({"ranges": [H], "pose": Pose(Vector3(H, 0, 0))}, "ranges[0] es 1.7e+308 m: su punto"),
                ({"ranges": [math.inf, H], "pose": Pose(Vector3(H, H, 0), q45)}, "ranges[1] es 1.7e+308 m: su punto"),
                ({"ranges": [10**400, 1]}, "ranges: trae un entero que no cabe en un f64"),
                ({"ranges": [10**400, 1.0]}, "ranges"),
                ({"ranges": [2**70, 1]}, None), ({"ranges": [2**70]}, None), ({"ranges": (1, 2)}, None),
                ({"ranges": [True, False]}, "ranges: se esperaba"), ({"ranges": [True, 2.0]}, "ranges: se esperaba"),
                ({"ranges": [1.0, None]}, "ranges"), ({"ranges": ["1", "2"]}, "ranges"), ({"ranges": "12"}, "ranges"),
                ({"ranges": [[1.0, 2.0]]}, "ranges"), ({"ranges": None}, "ranges"),
                ({"ranges": [1.0], "pose": Pose(Vector3(10**400, 0, 0))}, "no cabe en un f64"),
                ({"ranges": [1.0], "pose": Pose(Vector3(), Q(0, 0, 0, 10**400))}, "no cabe en un f64"),
                ({"ranges": [1.0], "pose": Pose(Vector3(math.inf, 0, 0))}, "trae NaN o infinito"),
                ({"ranges": [1.0], "pose": Pose(Vector3(), Q(1e200, 0, 0, 1e200))}, "una rotación mide 1"),
                ({"ranges": [1.0], "pose": Pose(Vector3(), Q(0, 0, 0, 1.0011))}, "una rotación mide 1"),
                ({"ranges": [1.0], "pose": Pose(None, None)}, "debe ser una Pose"),
                ({"ranges": [1.0], "pose": Pose(Vector3("a", 0, 0))}, "debe ser una Pose")):
            for kw in ({}, {"keep_invalid": True}):
                with self.subTest(campos=repr(campos)[:80], **kw):
                    con = puntos(campos, **kw)
                    with mock.patch.dict(sys.modules, {"numpy": None}):
                        sin = puntos(campos, **kw)
                    for got in (con, sin):
                        if texto:
                            self.assertIsInstance(got, str)
                            self.assertIn(texto, got)
                        else:
                            self.assertTrue(all(math.isfinite(x) for p in got for x in p), got)
                    if not texto:
                        np.testing.assert_allclose(con, sin, rtol=1e-12)
        for args in (([1.0, 2.0], 0, 10**400), ([10**400, 2.0], 0, 1), ([1.0, 2.0], -H, H), ([True, 2.0], 0, 1)):
            with self.assertRaises(wire.WireError):
                LaserScan.from_array(*args, timestamp=5)

    def errores(self):
        Q = msgs.Quaternion
        for texto, campos in (
                ("pose es None: debe ser una Pose", {"pose": None}),
                ("mide 0 y una rotación mide 1", {"pose": Pose(Vector3(), Q(0, 0, 0, 0))}),
                ("mide 2 y una rotación mide 1", {"pose": Pose(Vector3(), Q(0, 0, 0, 2))}),
                ("no dice dónde está el láser", {"pose": Pose(Vector3(math.nan, 0, 0))}),
                ("valen lo mismo", {"end_angle": 0.0}), ("hay 2 distancias y 1 intensidades", {"intensities": [1.0]}),
                ("ranges: se esperaba", {"ranges": ["a", "b"]}), ("end_angle es nan", {"end_angle": math.nan})):
            with self.subTest(texto), self.assertRaises(wire.WireError) as cm:
                LaserScan(**{"ranges": [1.0, 2.0], "end_angle": 1.0, **campos}).points()
            self.assertIn(texto, str(cm.exception))


@unittest.skipIf(np is None, "sin NumPy")
class TestMascaras(ConNumpy):
    """np.ma: lo que tapa la máscara nunca se publica, y lo que el error dice que hagas funciona copiado tal cual."""

    def receta(self, valor, f, sep: str):
        with self.assertRaises((ValueError, wire.WireError)) as cm:
            f(valor)
        return eval(str(cm.exception).rsplit(sep, 1)[1], {"np": np, "arreglo": valor})

    def test_las_recetas_con_nan(self):
        xyz, tapa = [[1, 2, 3], [4, 5, 9]], [[0, 0, 0], [0, 0, 1]]
        casos = [np.ma.array(np.array(xyz, dt), mask=tapa) for dt in ("f2", "f4", ">f4", "f8", "u1", "i2", "i4", "i8", "?")]
        casos += [[np.ma.array([1, 2, 3]), np.ma.array([4, 5, 9], mask=[0, 0, 1])],               # listas de arreglos
                  [[1.0, 2.0, 3.0], np.ma.array([4.0, 5.0, 9.0], mask=[0, 0, 1])]]
        for a in casos:
            with self.subTest(repr(a)):
                nube = PointCloud.from_array(self.receta(a, PointCloud.from_array, "con nan: ")).as_array()
                self.assertTrue(np.isnan(nube["z"][1]) and nube["z"][0] and nube["y"][1])
                rayos = a[1] if isinstance(a, np.ndarray) else [np.ma.masked if k == 2 else v for k, v in enumerate(a[1])]
                for f in (lambda r: LaserScan.from_array(r, 0, 1), lambda r: LaserScan(ranges=r).encode_payload()):
                    r = self.receta(rayos, f, "con nan: ")
                    self.assertEqual(np.isnan(LaserScan.from_array(r, 0, 1).as_array()).tolist(), [False, False, True])
                T = lambda v: JointTrajectory.from_array(np.ones((2, 3)), [0, 1], "b", velocities=v)    # noqa: E731
                self.assertTrue(np.isnan(T(self.receta(a, T, "con nan: ")).velocities[1, 2]))
        dt = np.dtype({"names": ["x", "y", "ring", "t"], "formats": ["<f4", "<f4", "<u2", "<u4"], "offsets": [0, 4, 8, 12]})
        a = np.ma.array(np.ones(2, dt), mask=[(0, 0, 1, 0), (1, 0, 0, 1)])
        nube = PointCloud.from_array(self.receta(a, PointCloud.from_array, "con nan: ")).as_array()
        self.assertEqual([np.isnan(nube[n]).tolist() for n in dt.names],
                         [[False, True], [False, False], [True, False], [False, True]])
        a = np.ma.array(np.ones(2, [("x", "f4"), ("y", "f4")]), mask=[(0, 1), (0, 0)])
        nube = PointCloud.from_array(self.receta(a, PointCloud.from_array, "con nan: ")).as_array()
        self.assertEqual((np.isnan(nube["y"]).tolist(), nube.dtype["y"]), ([True, False], np.dtype("<f4")))
        a = np.ma.array(np.ones((1, 2), [("altura", "f4"), ("clase", "u1")]), mask=[[(0, 1), (1, 0)]])
        mapa = Grid.from_array(self.receta(a, lambda v: Grid.from_array(v, 1), "con nan: "), 1).as_array()
        self.assertEqual(np.isnan(mapa["clase"]).tolist(), [[True, False]])

    def test_las_recetas_con_menos_1(self):
        for dt in ("i1", "i2", "i4", "u1", "u2", "u4", "?", "f4"):
            for a in (np.ma.array(np.array([[0, 1]], dt), mask=[[1, 0]]), [np.ma.array(np.array([0, 1], dt), mask=[1, 0])]):
                with self.subTest(repr(a)):
                    lleno = self.receta(a, lambda v: Grid.from_occupancy(v, 1, occupied=1), "(no se sabe): ")
                    self.assertEqual(lleno.tolist(), [[-1, 1]])
                    if dt != "f4":
                        self.assertEqual(Grid.from_occupancy(lleno, 1, occupied=1).occupancy().tolist(), [[-1, 100]])
                        g = Grid.from_array(self.receta(a, lambda v: Grid.from_array(v, 1), "(no se sabe): "), 1)
                        self.assertEqual(g.as_array().tolist(), [[-1, 1]])
                    else:
                        g = Grid.from_array(self.receta(a, lambda v: Grid.from_array(v, 1), "con nan: "), 1)
                        self.assertTrue(np.isnan(g.as_array()[0, 0]))
                        self.falla("ocupación, llena esos lugares con -1 (no se sabe)", Grid.from_array, a, 1)
        for dt in ("i1", "u1"):                        # el campo data de una Grid, a mano
            a = np.ma.array(np.array([0, 100], dt), mask=[1, 0])
            lleno = self.receta(a, lambda v: Grid(data=v).encode_payload(), "con -1: ")
            self.assertEqual(Grid.decode_payload(Grid(data=lleno).encode_payload()).data, b"\xff\x64")

    def test_a_cualquier_nivel(self):
        """Un np.ma dentro de listas dentro de listas: el mismo error, y la receta copiada tapa lo que tapaba."""
        m = np.ma
        px, no = m.array([1, 2, 3], mask=[0, 1, 0], dtype="u1"), m.array(9, mask=True)
        imagen = msgs.Imagen.from_array
        for a in ([[px, px]], [[[1, no, 3], [4, 5, 6]]], ([px], [px]), np.array([[no, 1]], dtype=object)):
            self.falla("Imagen.from_array: llegó un arreglo con máscara", imagen, a)
        self.falla("llegó un arreglo con máscara", PointCloud.from_array, [[1.0, 2.0, 3.0], [1.0, m.masked, 3.0]])
        self.falla("llegó un arreglo con máscara", PointCloud.from_array, [[1, 2, 3], [1, no, 3]])       # no un MaskError
        si, tapa = m.array(True), m.array(False, mask=True)
        for a, bien in (([[si, tapa]], [[100, -1]]), ([[True, tapa], [False, si]], [[100, -1], [0, 100]]),
                        ([[1, no]], [[100, -1]]), ([[0, m.masked], [1, 0]], [[0, -1], [100, 0]])):
            with self.subTest(repr(a)):
                lleno = self.receta(a, lambda v: Grid.from_occupancy(v, 1, occupied=1), "(no se sabe): ")
                if lleno.dtype.kind == "f":                 # np.ma.masked es un f64: el siguiente error da su receta
                    with self.assertRaises(wire.WireError) as cm:
                        Grid.from_occupancy(lleno, 1, occupied=1)
                    mapa = eval(str(cm.exception).rsplit("probabilidades: ", 1)[1],
                                {"np": np, "a": lleno, "Grid": Grid, "cell_size": 1})
                    self.assertEqual(mapa.occupancy().tolist(), bien)
                    continue
                self.assertEqual(Grid.from_occupancy(lleno, 1, occupied=1).occupancy().tolist(), bien)
        a = [[1.0, 2.0, m.array(9.0, mask=True)], [4.0, 5.0, 6.0]]
        nube = PointCloud.from_array(self.receta(a, PointCloud.from_array, "con nan: ")).as_array()
        self.assertEqual(np.isnan(nube["z"]).tolist(), [True, False])
        v = m.array([1.0, 9.0], mask=[0, 1])
        for a in ([[[v, v], [v, v]]], [[v], [m.array([1.0, 2.0])]]):                                     # más hondo
            self.assertEqual(eval(agmen.arrow.fill_nan(a), {"np": np, "arreglo": a}).tolist().__repr__().count("nan"),
                             4 if len(a) == 1 else 1)
        # Lo mismo puesto directo en un campo (compact y arrow).
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        for malo in ([[1, no], [3, 4]], [m.array([1, 2], mask=[0, 1]), [3, 4]], np.array([[1, no], [3, 4]], dtype=object)):
            for T in (u.TablaChica, u.Tabla):
                with self.subTest(T.__name__, malo=repr(malo)), self.assertRaisesRegex(schema.SchemaError, "con máscara"):
                    T(enteros=malo).encode_payload()
        self.falla("time_from_start: llegó un arreglo con máscara",
                   JointTrajectory(joints="b", time_from_start=np.array([no], dtype=object),
                                   positions=np.ones((1, 1))).check)
        with self.assertRaisesRegex(schema.SchemaError, "'time_from_start': llegó un arreglo con máscara"):
            JointTrajectory(time_from_start=np.array([no], dtype=object)).encode_payload()
        # Y lo que no trae máscaras pasa igual: listas de arreglos, objetos, una lista que se contiene a sí misma.
        for a in ([[1, 2, 3]], [np.ones(3), np.ones(3)], np.array([[1, None]], dtype=object), [], "texto", 5, None):
            self.assertIsNone(schema.mask_depth(a))
        rara, doble = [1], [2.0]
        rara.append(rara)
        doble += [doble, doble]                                     # crecería al doble en cada nivel
        muchas = []
        muchas += [muchas] * 1000
        for a in (rara, doble, muchas):
            self.assertIsNone(schema.mask_depth(a))
            a.append(no)
            self.assertIsNotNone(schema.mask_depth(a))
        self.falla("llegó un arreglo con máscara", PointCloud.from_array, doble)       # y la receta también termina

    def test_mascaras_en_dos_niveles(self):
        """Una en la lista y otra más adentro: la receta va por la más honda y no pierde ninguna."""
        a = [np.ma.array([1.0, 99.0, 3.0], mask=[0, 1, 0]), [4.0, 5.0, np.ma.array(99.0, mask=True)]]
        for v in (a, a[::-1]):
            self.assertEqual(schema.mask_depth(v), 2)
            nube = PointCloud.from_array(self.receta(v, PointCloud.from_array, "con nan: ")).as_array()
            self.assertEqual(sum(int(np.isnan(nube[n]).sum()) for n in "xyz"), 2)
            self.assertFalse(any((nube[n] == 99).any() for n in "xyz"))

    def test_numpy_ma_a_medio_cargar(self):
        """NumPy importa numpy.ma al usarlo (np.median): mientras otro hilo lo importa, ya está en sys.modules pero
        vacío. El lazo de control no se puede caer por eso."""
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        with mock.patch.dict(sys.modules, {"numpy.ma": type(sys)("numpy.ma")}):
            self.assertFalse(schema.is_masked([1.0]))
            self.assertIsNone(schema.mask_depth([[1.0]]))
            with contextlib.redirect_stderr(io.StringIO()):
                g = msgs.gains("/ma/cmd", 2, kp=[1.0, 2.0], kd=np.array([3.0, 4.0]))
            for v in ([5.0, math.nan], np.array([5.0, math.nan])):
                self.assertEqual(list(g.fill(msgs.JointCommand[2](kp=v)).kp), [5.0, 2.0])
            u.Chico(si=np.bool_(True), n=np.int32(5)).encode_payload()
            u.Listas(si=[np.bool_(True), False], textos=["a"], trozos=[b"b"]).encode_payload()
            for f in (lambda: PointCloud.from_array([[1.0, 2.0, 3.0]]), lambda: Grid.from_occupancy([[0]], 1, occupied=1),
                      lambda: LaserScan.from_array([1.0, 2.0], 0, 1, timestamp=5), lambda: JointTrajectory.from_array(
                          [[1.0]], [0], "b"), lambda: LaserScan(ranges=np.ones(3), end_angle=1.0)):
                self.assertTrue(f().encode_payload())

    def test_una_mascara_mientras_se_importa_numpy_ma(self):
        """De verdad a medio importar: numpy.ma.core ya hizo la clase y numpy.ma todavía no la tiene. Otro hilo con una
        máscara recibe su error (la receta espera a que termine el import), y nunca publica lo tapado."""
        r = subprocess.run([sys.executable, "-c", """
import importlib.abc, sys, threading
import numpy as np
from agmen import arrow, schema, wire
from agmen.msgs import PointCloud
dentro, sigue = threading.Event(), threading.Event()
class Para(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path, target=None):
        if name == "numpy.ma.extras" and not dentro.is_set():
            dentro.set()
            sigue.wait(20)
sys.meta_path.insert(0, Para())
t = threading.Thread(target=lambda: np.median([1.0, 2.0]))
t.start()
assert dentro.wait(20)
assert not hasattr(sys.modules["numpy.ma"], "MaskedArray"), "ya no está a medias: cambia la prueba"
a = sys.modules["numpy.ma.core"].masked_array([[1.0, 77.0, 3.0]], mask=[[0, 1, 0]])
print(schema.is_masked(a), schema.mask_depth([a]))
dicho = []
def otro():
    try:
        dicho.append(PointCloud.from_array([a[0]]))
    except Exception as e:
        dicho.append(f"{type(e).__name__}: {e}")
o = threading.Thread(target=otro)
o.start()
o.join(0.3)
sigue.set()
o.join(20)
t.join(20)
print(*dicho)
"""], capture_output=True, text=True, encoding="utf-8", timeout=60, cwd=HERE,
                           env={**os.environ, "PYTHONPATH": str(HERE), "PYTHONIOENCODING": "utf-8"})
        self.assertEqual(r.returncode, 0, r.stderr)
        vio, dicho = r.stdout.splitlines()
        self.assertEqual(vio, "True 1")
        self.assertTrue(dicho.startswith("WireError: PointCloud.from_array: llegó un arreglo con máscara"), dicho)
        self.assertTrue(dicho.endswith("np.ma.stack(arreglo).filled(np.nan)"), dicho)

    def test_la_receta_no_pasa_de_8_niveles(self):
        """Más hondo no es un arreglo de nadie: receta corta, y una lista que se contiene a sí misma no la hace crecer."""
        def honda(niveles):
            v = np.ma.array([1.0, 2.0], mask=[0, 1])
            for _ in range(niveles):
                v = [v]
            return v
        texto, _ = agmen.arrow.mask_expr(honda(7))
        self.assertEqual(texto.count("np.ma.stack"), 7)
        self.assertEqual(eval(texto, {"np": np, "arreglo": honda(7)}).shape, (1,) * 7 + (2,))
        for n in (8, 9, 40):
            self.assertEqual(agmen.arrow.mask_expr(honda(n))[0], "np.ma.stack(arreglo)")

    def test_un_valor_suelto(self):
        """bool, enteros, time y enums: el mismo error en compact y en arrow. Un decimal sale como nan."""
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        si = np.ma.array(True, mask=True)
        for T in (u.Chico, u.Suelto):
            for campo, malo in (("si", si), ("si", np.ma.masked), ("si", np.ma.array(False, mask=True)),
                                ("n", np.ma.masked), ("n", np.ma.array(5, mask=True)), ("t", np.ma.array(5, mask=True)),
                                ("tipo", np.ma.masked)):
                with self.subTest(T.__name__, campo=campo, malo=repr(malo)):
                    with self.assertRaises(schema.SchemaError) as cm:
                        T(**{campo: malo}).encode_payload()
                    self.assertTrue(str(cm.exception).startswith(f"'{campo}': llegó un valor con máscara (np.ma)"))
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                self.assertTrue(math.isnan(T.decode_payload(T(x=np.ma.masked).encode_payload()).x))
            # Lo que no está tapado pasa, y un entero que no lo es da su error de siempre.
            m = T(si=np.ma.array(True), n=np.ma.array(5), x=np.bool_(True))
            self.assertEqual(T.decode_payload(m.encode_payload()), T(si=True, n=5, x=1.0))
            self.assertEqual(T.decode_payload(T(si=np.bool_(True)).encode_payload()), T(si=True))
            with self.assertRaises((TypeError, ValueError)) as cm:
                T(n=None).encode_payload()
            self.assertNotIn("máscara", str(cm.exception))
        for m, donde in ((u.Chico(dos=np.ma.array([True, False], mask=[0, 1])), "'dos[1]'"), (u.Chico(dos=[False, si]), "'dos[1]'"),
                         (u.Chico(enteros=np.ma.array([1, 2], mask=[0, 1])), "'enteros[1]'"), (u.Listas(si=[True, si]), "'si[]'")):
            with self.subTest(donde), self.assertRaisesRegex(schema.SchemaError, re.escape(donde) + ": llegó un valor con máscara"):
                m.encode_payload()
        for si in ([True, False, True], np.array([True, False, True]), [np.bool_(True), 0, 1]):
            self.assertEqual(u.Listas.decode_payload(u.Listas(si=si).encode_payload()).si, [True, False, True])


class TestValoresRaros(unittest.TestCase):
    """Un bool que no es un número y un entero que no cabe: un error corto que dice dónde. Con y sin NumPy."""

    @unittest.skipIf(np is None, "sin NumPy")
    def test_un_bool_a_cualquier_nivel(self):
        si = np.bool_(True)
        T = lambda v: JointTrajectory.from_array(v, [0, 1], "b")                 # noqa: E731
        for v in ([[True, 2.0], [3.0, 4.0]], [[1.0, 2.0], (3.0, si)], [np.array([1.0, 2.0]), np.array([True, False])],
                  [[1, 2], [3, si]], [collections.deque([1.0, 2.0]), collections.deque([1.0, si])]):
            with self.subTest(repr(v)), self.assertRaisesRegex(wire.WireError, "positions: se esperaban números y llegó un b"):
                T(v)
        for v in ([si, 2.0], (1.0, si), [True, 2], [np.array(True), 2.0]):
            with self.subTest(repr(v)), self.assertRaisesRegex(wire.WireError, "ranges: se esperaban números y llegó un bool"):
                LaserScan.from_array(v, 0, 1)
            with self.assertRaisesRegex(wire.WireError, "ranges: se esperaban números"):
                LaserScan(ranges=v, end_angle=1.0).points()
        for v in ([si, False], [True, False], np.array([True, False]), np.array([1.0, si], dtype=object)):
            with self.subTest(repr(v)), self.assertRaisesRegex(wire.WireError, "se esperaban números y llegó un arreglo de"):
                LaserScan.from_array(v, 0, 1)
        for v in ([np.ones(2), [1, np.int8(2)]], [range(2), (1.5, 2)]):          # y lo que sí son números, pasa
            self.assertEqual(T(v).positions.tolist(), [list(x) for x in v])
        self.assertEqual(LaserScan.from_array([np.float32(1), 2], 0, 1).ranges.tolist(), [1.0, 2.0])

    @unittest.skipIf(np is None, "sin NumPy")
    def test_en_nubes_y_mapas_el_bool_no_se_busca(self):
        """Lo que dice el docstring de _numbers: ahí buscarlo costaría 40 %."""
        self.assertEqual(PointCloud.from_array([[True, 2.0, 3.0]]).as_array()["x"].tolist(), [1.0])
        with self.assertRaisesRegex(wire.WireError, "es bool y Foxglove no tiene ese tipo"):
            PointCloud.from_array([[True, False, True]])

    def test_un_entero_que_no_cabe(self):
        self.enteros()
        with mock.patch.dict(sys.modules, {"numpy": None}):
            self.enteros()

    def enteros(self):
        G = 10**400
        for donde, m in (("end_angle", LaserScan(end_angle=G)), ("start_angle", LaserScan(start_angle=-G)),
                         ("ranges[1]", LaserScan(ranges=[1.0, G])), ("intensities[0]", LaserScan(intensities=[G, 1.0])),
                         ("pose.position.x", PointCloud(pose=Pose(Vector3(G, 0, 0)))),
                         ("cell_size.y", Grid(cell_size=msgs.Vector2(1, G)))):
            for f in (m.encode_payload, lambda m=m: wire.encode(m, 1, topic="/x")):
                with self.subTest(donde), self.assertRaises(wire.WireError) as cm:
                    f()
                self.assertEqual(str(cm.exception), f"'{donde}': trae un entero que no cabe en un f64")

    @unittest.skipIf(np is None, "sin NumPy")
    def test_un_arreglo_de_objetos_que_no_cabe(self):
        with self.assertRaisesRegex(wire.WireError, "'ranges': trae un entero que no cabe en un f64"):
            LaserScan(ranges=np.array([10**400, 1], dtype=object)).encode_payload()

    def test_los_errores_no_traen_400_cifras(self):
        campo, T = msgs.PackedElementField, agmen.Tensor
        for G in (10**400, -10**400, 10**5000):            # con más de 4300 cifras, Python ni las escribe
            casos = [LaserScan(ranges=[1.0, 2.0], end_angle=G).points,
                     LaserScan(ranges=[1.0, 2.0], end_angle=1.0, pose=G).points,
                     JointTrajectory(joints="b", time_from_start=[G], positions=T((1, 1), [1.0])).check,
                     JointTrajectory(joints="b", time_from_start=[1], timestamp=abs(G), positions=T((1, 1), [1.0])).check,
                     JointTrajectory(joints="b", time_from_start=[0], positions=T((1, 1), [G])).check,
                     JointTrajectory(joints=G, time_from_start=[0]).check,
                     JointTrajectory(positions=T((G, 1), [])).encode_payload,
                     JointTrajectory(positions=T((1, 1, G), [])).encode_payload]
            if np is not None:
                a = campo("a", 0, 2)
                celda = {"cell_size": msgs.Vector2(1, 1), "cell_stride": 1, "fields": [a]}
                casos += [lambda G=G: LaserScan.from_array([1.0], G, 1.0),
                          lambda G=G: LaserScan.from_array([1.0], 0, 1, intensities=G),
                          lambda G=G: LaserScan.from_array([1.0], 0, 1, timestamp=[G]),
                          lambda G=G: PointCloud.from_array([[1.0, 2.0, 3.0]], fields=G),
                          PointCloud(point_stride=G, fields=[a]).as_array,
                          PointCloud(point_stride=4, fields=G).as_array, PointCloud(point_stride=4, fields=[G]).as_array,
                          PointCloud(point_stride=4, fields=[campo("a", G, 2)]).as_array,
                          PointCloud(point_stride=4, fields=[campo("a", 0, G)]).as_array,
                          lambda G=G: Grid.from_array([[1]], G), lambda G=G: Grid.from_array([[1]], 1, field=G),
                          lambda G=G: Grid.from_occupancy([[1]], 1, occupied=G),
                          Grid(**{**celda, "cell_size": msgs.Vector2(G, 1)}).as_array,
                          Grid(**celda, column_count=G, row_stride=1).as_array,
                          Grid(**celda, column_count=1, row_stride=G, data=b"a").as_array]
            for k, f in enumerate(casos):
                with self.subTest(k, cifras=5000 if G == 10**5000 else 400, menos=G < 0):
                    try:
                        f()
                    except (wire.WireError, schema.SchemaError) as e:
                        self.assertNotRegex(str(e), r"\d{80}")
                        self.assertLess(len(str(e)), 420)


class TestDesdeUnAgmen(ConNumpy):
    def test_import_y_numpy(self):
        """Quien importa agmen/msgs.agmen, y quien usa numpy=True, tiene las mismas ayudas y sus propias clases."""
        for numpy in (False, True):
            t = msgs.types(numpy)
            self.assertIs(type(t.PointCloud.from_array(np.zeros((1, 3), "f4")).fields[0]), t.PackedElementField)
            g = t.Grid.from_occupancy([[0]], 1, occupied=1)
            self.assertIs(type(g.cell_size), t.Vector2)
            self.assertEqual(g.occupancy().tolist(), [[0]])
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        self.assertIs(type(u.Red().plan), JointTrajectory)

    def test_la_hora_es_la_de_agmen(self):
        """Sin timestamp, la hora del reloj de Agmen (en una simulación, la simulada), no la del sistema."""
        def armar(**kw):
            return (PointCloud.from_array(np.zeros((1, 3), "f4"), **kw), Grid.from_array(np.zeros((1, 1), "f4"), 1, **kw),
                    Grid.from_occupancy([[0]], 1, occupied=100, **kw), LaserScan.from_array([1.0], 0, 0, **kw),
                    JointTrajectory.from_array([[1.0]], [0], "b", **kw))
        with mock.patch.object(wire, "now_ns", return_value=42):
            self.assertEqual([m.timestamp for m in armar()], [42] * 5)
            self.assertEqual([m.timestamp for m in armar(timestamp=0)], [0] * 5)        # 0 es una hora, no "no la di"
            self.assertEqual([m.timestamp for m in armar(timestamp=np.int64(7))], [7] * 5)
        # time.time() son segundos: truncado, serían 1.8 s después de 1970.
        for f in (lambda t: PointCloud.from_array(np.zeros((1, 3), "f4"), timestamp=t),
                  lambda t: Grid.from_array(np.zeros((1, 1), "f4"), 1, timestamp=t),
                  lambda t: Grid.from_occupancy([[0]], 1, occupied=1, timestamp=t),
                  lambda t: LaserScan.from_array([1.0], 0, 0, timestamp=t),
                  lambda t: JointTrajectory.from_array([[1.0]], [0], "b", timestamp=t),
                  lambda t: msgs.Imagen.from_array(np.zeros((1, 1), "u1"), timestamp=t)):
            for malo in (1767000000.5, "5", np.float64(1.0)):
                self.falla("timestamp trae una máscara", f, np.ma.array(5, mask=True))
                self.falla(f"timestamp es {malo!r}: son nanosegundos, en un entero. La hora de Agmen es "
                           f"agmen.clock.now_ns()", f, malo)

    def test_mascara_puesta_directo_en_un_campo(self):
        """Publicar sin pasar por from_array() ni check(): el mismo error, en cualquier tipo arrow."""
        u = agmen.load(ROOT / "tests" / "grandes_usuario.agmen")
        f8, i8 = np.ma.array([1.0, 9.0], mask=[0, 1]), np.ma.array([1, 9], mask=[0, 1])
        matriz = np.ma.array([[1.0, 9.0]], mask=[[0, 1]], dtype="f4")
        nan, valor, mapa = "arreglo.filled(np.nan)", "no tome por un dato bueno", "arreglo.astype(np.int8).filled(-1)"
        for campo, pista, m in (
                ("ranges", nan, LaserScan(ranges=f8)), ("intensities", nan, LaserScan(intensities=f8.astype("f4"))),
                ("ranges", "np.ma.stack(arreglo).filled(np.nan)", LaserScan(ranges=[f8, f8])),
                ("ranges", "np.ma.stack(arreglo).filled(np.nan)", LaserScan(ranges=[1.0, np.ma.masked])),
                ("ranges", "arreglo.astype(np.float64).filled(np.nan)", LaserScan(ranges=i8)),
                ("data", mapa, Grid(data=i8.astype("i1"))), ("data", mapa, PointCloud(data=i8.astype("u1"))),
                ("textos", valor, u.Listas(textos=np.ma.array(["a", "b"], mask=[0, 1]))),
                ("trozos[]", mapa, u.Listas(trozos=[b"a", i8.astype("u1")])),
                ("si", valor, u.Listas(si=np.ma.array([True, False], mask=[0, 1]))),
                ("capas", valor, u.Red(capas=np.ma.array([u.Capa(), u.Capa()], mask=[0, 1], dtype=object))),
                ("positions", nan, JointTrajectory(positions=matriz)),
                ("effort", nan, JointTrajectory(effort=agmen.Tensor((1, 2), matriz.reshape(-1)))),
                ("time_from_start", valor, JointTrajectory(time_from_start=i8)),
                ("capas[].pesos", nan, u.Red(capas=[u.Capa(pesos=matriz.reshape(1, 1, 2))]))):
            with self.subTest(campo, tipo=type(m).__name__):
                with self.assertRaises(ValueError) as cm:
                    m.encode_payload()
                self.assertTrue(str(cm.exception).startswith(f"'{campo}"), cm.exception)
                self.assertIn("llegó un arreglo con máscara (np.ma) y la máscara no viaja", str(cm.exception))
                self.assertIn(pista, str(cm.exception))

    def test_imagen_con_mascara(self):
        self.falla("Imagen.from_array: llegó un arreglo con máscara", msgs.Imagen.from_array, np.ma.zeros((2, 2), "u1"))

    def test_sin_numpy_el_error_es_claro(self):
        with mock.patch.dict(sys.modules, {"numpy": None}):
            with self.assertRaisesRegex(ImportError, "necesita NumPy: pip install numpy"):
                LaserScan().as_array()


if __name__ == "__main__":
    unittest.main()
