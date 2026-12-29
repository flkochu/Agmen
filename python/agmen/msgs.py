"""agmen.msgs — los mensajes estándar de Agmen: `Imagen` e `ImagenComprimida`,
con los mismos campos que los tipos de Foxglove (RFC 0008, D4), `MuxEstado`,
quién tiene el mando de un `[[mux]]` (RFC 0012), y los mensajes chicos de
geometría, velocidad, odometría e IMU (RFC 0013): `Vector2`, `Vector3`,
`Quaternion`, `Pose`, `Transform`, `Twist`, `Odometry`, `Vector3f`,
`Quaternionf` e `Imu`. El estado y el comando de N articulaciones,
`JointState[N]` y `JointCommand[N]` (RFC 0013 §3.4; viven en agmen.joints). Y
lo que va en `/frames` (RFC 0013 §3.7): `FrameTree`, con `Frame`, `JointGroup`,
`TopicFrame`, `FrameKind` y `JointType`. Y los mensajes grandes, con los campos de
Foxglove (RFC 0013 §3.5): `LaserScan`, `PointCloud`, `Grid` (con
`PackedElementField` y `NumericType`), `PosesInFrame`, `FrameTransforms` (con
`FrameTransform`) y `JointTrajectory`.

    from agmen.msgs import Imagen, ImagenComprimida, MuxEstado, Pose, Quaternion

    img = Imagen.from_array(frame, encoding="bgr8")     # desde OpenCV / NumPy
    arr = img.as_array()                                 # (alto, ancho, 3) sin copiar

    q = Quaternion.from_wxyz(data.qpos[3:7])             # MuJoCo pone w primero
    w, x, y, z = q.wxyz()

    nube = PointCloud.from_array(puntos)                 # (N, 3) o (N, 4); ver agmen/_arrays.py
    nube.as_array()["x"]                                 # sin copiar
    mapa = Grid.from_occupancy(celdas, 0.05, occupied=1) # -1 no se sabe, 0 libre, 1 ocupado; con por cientos, occupied=100
    trayectoria.check()                                  # antes de mover el robot

Los tipos salen de `msgs.agmen` (el mismo archivo que importa tu `.agmen` con
`import "agmen/msgs.agmen"` y que genera `agmen::msgs::Imagen` en C++).
"""

from __future__ import annotations

from pathlib import Path

from . import _arrays, gen, joints, wire

PATH = Path(__file__).with_name("msgs.agmen")

# encoding → (canales, dtype de NumPy, bytes por píxel). Los nombres son los de Foxglove/ROS.
ENCODINGS: dict[str, tuple[int, str, int]] = {
    "rgb8": (3, "u1", 3), "bgr8": (3, "u1", 3), "8UC3": (3, "u1", 3),
    "rgba8": (4, "u1", 4), "bgra8": (4, "u1", 4),
    "mono8": (1, "u1", 1), "8UC1": (1, "u1", 1),
    "mono16": (1, "<u2", 2), "16UC1": (1, "<u2", 2),
    "32FC1": (1, "<f4", 4),
    "bayer_rggb8": (1, "u1", 1), "bayer_bggr8": (1, "u1", 1), "bayer_gbrg8": (1, "u1", 1), "bayer_grbg8": (1, "u1", 1),
    "yuyv": (2, "u1", 2), "yuv422_yuy2": (2, "u1", 2), "uyvy": (2, "u1", 2), "yuv422": (2, "u1", 2),
}


def _layout(encoding: str) -> tuple[int, str, int]:
    try:
        return ENCODINGS[encoding]
    except KeyError:
        raise wire.WireError(f"encoding de imagen desconocido '{encoding}'. Usa uno de: "
                             f"{', '.join(ENCODINGS)}") from None


def _as_array(self):
    """La imagen como numpy.ndarray de (alto, ancho) o (alto, ancho, canales),
    sin copiar los píxeles (de solo lectura si vienen de la red)."""
    import numpy as np

    channels, dtype, bpp = _layout(self.encoding)
    step = self.step or self.width * bpp
    need = step * self.height
    if self.height and self.width and step < self.width * bpp:
        raise wire.WireError(f"Imagen: step ({step}) es menor que ancho × bytes por píxel ({self.width * bpp})")
    buf = memoryview(self.data)
    if buf.nbytes < need:
        raise wire.WireError(f"Imagen de {self.width}×{self.height} {self.encoding}: hacen falta {need} bytes y "
                             f"trae {buf.nbytes}")
    rows = np.frombuffer(buf, dtype="u1", count=need).reshape(self.height, step)
    pixels = rows[:, :self.width * bpp]
    if dtype != "u1":
        pixels = np.ascontiguousarray(pixels).view(dtype)    # una fila de u2/f4 (contigua si step = ancho×bpp)
    return pixels.reshape(self.height, self.width) if channels == 1 else pixels.reshape(self.height, self.width, channels)


def _from_array(cls, array, encoding: str | None = None, *, timestamp: int | None = None, frame_id: str = ""):
    """Arma una Imagen desde un numpy.ndarray (alto, ancho[, canales]). Si no
    das `encoding`, se deduce: 3 canales u8 → "bgr8" (lo que da OpenCV),
    4 → "bgra8", 1 u8 → "mono8", u16 → "mono16", f32 → "32FC1"."""
    import numpy as np

    a = _arrays._array(np, array, "Imagen.from_array", "Llena esos lugares con arreglo.filled(valor), el que "
                       "quieras que se vea ahí")
    if a.ndim == 2:
        a = a.reshape(a.shape[0], a.shape[1], 1)
    if a.ndim != 3:
        raise wire.WireError(f"Imagen.from_array: se esperaba un arreglo (alto, ancho) o (alto, ancho, canales), "
                             f"no de forma {a.shape}")
    h, w, c = a.shape
    if encoding is None:
        if a.dtype == np.uint8:
            encoding = {1: "mono8", 2: "yuyv", 3: "bgr8", 4: "bgra8"}.get(c)
        elif a.dtype == np.uint16 and c == 1:
            encoding = "mono16"
        elif a.dtype == np.float32 and c == 1:
            encoding = "32FC1"
        if encoding is None:
            raise wire.WireError(f"Imagen.from_array: no sé qué encoding darle a un arreglo {a.dtype} con {c} canales: "
                                 f"pásalo (encoding=...)")
    channels, dtype, bpp = _layout(encoding)
    if c != channels:
        raise wire.WireError(f"Imagen.from_array: '{encoding}' tiene {channels} canales y el arreglo trae {c}")
    data = np.ascontiguousarray(a, dtype=dtype)
    return cls(timestamp=wire.now_ns() if timestamp is None else int(timestamp), frame_id=frame_id,
               width=w, height=h, encoding=encoding, step=w * bpp, data=data.reshape(-1).view("u1"))


def _wxyz(self) -> tuple:
    """La rotación como (w, x, y, z): w primero, como MuJoCo. Los campos del
    mensaje van x, y, z, w (RFC 0013 §3.2): así el orden nunca se adivina."""
    return (self.w, self.x, self.y, self.z)


def _from_wxyz(cls, *wxyz):
    """Arma la rotación a partir de (w, x, y, z), w primero, como MuJoCo:
    from_wxyz(w, x, y, z) o from_wxyz(arreglo_de_4) (una lista, una tupla o un
    numpy.ndarray, ej. data.qpos[3:7]). Solo cambia el orden: no normaliza."""
    values = wxyz[0] if len(wxyz) == 1 else wxyz
    text = (str, bytes, bytearray)      # float("1") y list(b"1234") "funcionan": un texto no es un cuaternión
    # Sin orden fijo (set, dict) o bytes crudos (memoryview): no son (w, x, y, z), aunque se puedan recorrer.
    not_ordered = (*text, set, frozenset, dict, memoryview)
    try:
        if isinstance(values, not_ordered):
            raise TypeError
        values = list(values)               # una vez: también si es un iterador
        if any(isinstance(v, text) for v in values):
            raise TypeError
        w, x, y, z = (float(v) for v in values)
    except (TypeError, ValueError):
        raise wire.WireError(f"{cls.__name__}.from_wxyz: se esperaban 4 números (w, x, y, z), w primero; llegó "
                             f"{wxyz!r}") from None
    return cls(x=x, y=y, z=z, w=w)


_cache: dict[bool, object] = {}


def types(numpy: bool = False):
    """El módulo con los tipos estándar (como agmen.load(msgs.agmen, numpy=numpy))."""
    mod = _cache.get(numpy)
    if mod is None:
        mod = gen.load(PATH, numpy=numpy)
        mod.Imagen.as_array = _as_array
        mod.Imagen.from_array = classmethod(_from_array)
        for q in (mod.Quaternion, mod.Quaternionf):
            q.wxyz = _wxyz
            q.from_wxyz = classmethod(_from_wxyz)
        _arrays.attach(mod)                     # PointCloud, Grid, LaserScan y JointTrajectory
        # JointState[12], JointCommand[12] (RFC 0013 §3.4): con numpy=True, los arreglos llegan como numpy.ndarray.
        mod.JointState = joints.JointState if not numpy else joints.JointFamily("JointState", numpy=True)
        mod.JointCommand = joints.JointCommand if not numpy else joints.JointFamily("JointCommand", numpy=True)
        _cache[numpy] = mod
    return mod


_mod = types()
Imagen = _mod.Imagen
ImagenComprimida = _mod.ImagenComprimida
MuxEstado = _mod.MuxEstado
Vector2 = _mod.Vector2
Vector3 = _mod.Vector3
Quaternion = _mod.Quaternion
Pose = _mod.Pose
Transform = _mod.Transform
Twist = _mod.Twist
Odometry = _mod.Odometry
Vector3f = _mod.Vector3f
Quaternionf = _mod.Quaternionf
Imu = _mod.Imu
FrameKind = _mod.FrameKind
JointType = _mod.JointType
Frame = _mod.Frame
JointGroup = _mod.JointGroup
TopicFrame = _mod.TopicFrame
FrameTree = _mod.FrameTree
LaserScan = _mod.LaserScan
NumericType = _mod.NumericType
PackedElementField = _mod.PackedElementField
PointCloud = _mod.PointCloud
Grid = _mod.Grid
PosesInFrame = _mod.PosesInFrame
FrameTransform = _mod.FrameTransform
FrameTransforms = _mod.FrameTransforms
JointTrajectory = _mod.JointTrajectory
JointState = joints.JointState          # JointState[12]: la clase para 12 articulaciones
JointCommand = joints.JointCommand
gains = joints.gains                    # gains("/patas/cmd", 12): kp y kd de [[joints]] (RFC 0013 §5.1, B2)
# Que se llamen agmen.msgs.Imagen (en repr y en pickle) y no agmen_msgs.msgs.Imagen:
# así otro proceso los encuentra con solo importar agmen.
for _cls in (Imagen, ImagenComprimida, MuxEstado, Vector2, Vector3, Quaternion, Pose, Transform, Twist, Odometry,
             Vector3f, Quaternionf, Imu, FrameKind, JointType, Frame, JointGroup, TopicFrame, FrameTree,
             LaserScan, NumericType, PackedElementField, PointCloud, Grid, PosesInFrame, FrameTransform,
             FrameTransforms, JointTrajectory):
    _cls.__module__ = __name__

__all__ = ["ENCODINGS", "Frame", "FrameKind", "FrameTransform", "FrameTransforms", "FrameTree", "Grid", "Imagen",
           "ImagenComprimida", "Imu", "JointCommand", "JointGroup", "JointState", "JointTrajectory", "JointType",
           "LaserScan", "MuxEstado", "NumericType", "Odometry", "PATH", "PackedElementField", "PointCloud", "Pose",
           "PosesInFrame", "Quaternion", "Quaternionf", "TopicFrame", "Transform", "Twist", "Vector2", "Vector3",
           "Vector3f", "gains", "types"]
