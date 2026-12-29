"""agmen._mcap: el lector y el escritor de MCAP de Agmen (RFC 0010).

El juez es la biblioteca oficial (`pip install mcap`, que el CI instala): lo que
escribe Agmen lo lee ella, y lo que escribe ella lo lee Agmen, con y sin
compresión. Además: un archivo cortado en cualquier punto (el grabador se cayó)
se lee hasta el último chunk completo, `repair` le devuelve el índice, y un
archivo dañado solo lanza McapError.
"""

from __future__ import annotations

import argparse
import collections
import contextlib
import errno
import io
import os
import random
import struct
import sys
import tempfile
import unittest
from unittest import mock

import agmen
from agmen import _mcap, record

try:
    from mcap.reader import make_reader
    from mcap.writer import CompressionType
    from mcap.writer import Writer as OfficialWriter
except ImportError:   # pragma: no cover - el CI la instala
    make_reader = None

COMPRESSIONS = [None] + [c for c in ("zstd", "lz4") if c in _mcap._compressors()]


def read(path) -> bytes:
    with open(path, "rb") as f:
        return f.read()


def sample(path, compression=None, chunk_size=50_000):
    """Escribe una grabación de prueba: una IMU a menudo y una imagen de vez en
    cuando, con metadatos y un adjunto. Devuelve lo que se mandó."""
    rng = random.Random(7)
    w = _mcap.Writer(path, profile="agmen", library="agmen prueba", chunk_size=chunk_size, compression=compression)
    s1 = w.add_schema("Imu", "agmen", b"agmen/1 Imu{f32 x}")
    s2 = w.add_schema("Img", "agmen", b"agmen/1 Img{bytes data}")
    c1 = w.add_channel("/imu", "agmen", s1, {"schema_id": "1"})
    c2 = w.add_channel("/img", "agmen", s2)
    sent = []
    t = 1_000
    for i in range(400):
        t += rng.randint(1, 1000)
        if i % 10 == 0:
            data = bytes([i % 256]) * 5000
            w.add_message(c2, t, t - 5, i, data[:64], memoryview(data)[64:])   # en dos pedazos
            sent.append(("/img", t, i, data))
        else:
            data = i.to_bytes(4, "little") * 3
            w.add_message(c1, t, t - 1, i, data)
            sent.append(("/imu", t, i, data))
    w.add_metadata("agmen.grabacion", {"version": "prueba", "host": "aquí"})
    w.add_attachment("robot.toml", "text/plain", b"[robot]\nname = 'x'\n", log_time=t)
    w.close()
    return sent


class TestIdaYVuelta(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def test_agmen_lee_lo_que_escribe(self):
        for comp in COMPRESSIONS:
            with self.subTest(compresion=comp):
                p = os.path.join(self.dir, f"a-{comp}.mcap")
                sent = sample(p, comp)
                with _mcap.Reader(p) as r:
                    self.assertTrue(r.complete)
                    self.assertEqual(r.profile, "agmen")
                    got = [(m.channel.topic, m.log_time, m.sequence, bytes(m.data)) for m in r.messages()]
                    self.assertEqual(got, sent)
                    self.assertEqual([bytes(m.data) for m in r.messages("/img")],
                                     [x[3] for x in sent if x[0] == "/img"])
                    t1 = sent[100][1]
                    self.assertEqual([m.sequence for m in r.messages(start=t1, end=t1 + 1)], [sent[100][2]])
                    self.assertEqual(r.metadata, [("agmen.grabacion", {"version": "prueba", "host": "aquí"})])
                    self.assertEqual(bytes(r.attachments[0].data), b"[robot]\nname = 'x'\n")
                    self.assertEqual(r.statistics["message_count"], 400)

    @unittest.skipIf(make_reader is None, "sin la biblioteca mcap oficial")
    def test_la_biblioteca_oficial_lee_lo_de_agmen(self):
        for comp in COMPRESSIONS:
            with self.subTest(compresion=comp):
                p = os.path.join(self.dir, f"o-{comp}.mcap")
                sent = sample(p, comp)
                with open(p, "rb") as f:
                    r = make_reader(f, validate_crcs=True)
                    got = [(ch.topic, m.log_time, m.sequence, m.data)
                           for _, ch, m in r.iter_messages(log_time_order=True)]
                    self.assertEqual(got, sent)
                    summary = r.get_summary()
                    self.assertEqual(summary.statistics.message_count, 400)
                    self.assertGreater(len(summary.chunk_indexes), 1)
                    self.assertEqual(r.get_header().profile, "agmen")
                    self.assertEqual([m.name for m in r.iter_metadata()], ["agmen.grabacion"])
                    self.assertEqual([a.name for a in r.iter_attachments()], ["robot.toml"])

    @unittest.skipIf(make_reader is None, "sin la biblioteca mcap oficial")
    def test_agmen_lee_lo_de_la_biblioteca_oficial(self):
        kinds = [CompressionType.NONE] + [k for k, name in ((CompressionType.ZSTD, "zstd"), (CompressionType.LZ4, "lz4"))
                                          if name in COMPRESSIONS]
        for comp in kinds:
            with self.subTest(compresion=comp.name):
                p = os.path.join(self.dir, f"of-{comp.name}.mcap")
                with open(p, "wb") as f:
                    w = OfficialWriter(f, chunk_size=20_000, compression=comp)
                    w.start(profile="x", library="oficial")
                    sid = w.register_schema("S", "jsonschema", b"{}")
                    a = w.register_channel("/a", "json", sid)
                    b = w.register_channel("/b", "json", sid)
                    sent = []
                    for i in range(300):
                        data = (b'{"i": %d}' % i) * (1 + i % 50)
                        w.add_message(a if i % 3 else b, log_time=10 * i, data=data, publish_time=10 * i, sequence=i)
                        sent.append(("/a" if i % 3 else "/b", 10 * i, data))
                    w.add_metadata("m", {"k": "v"})
                    w.finish()
                with _mcap.Reader(p) as r:
                    self.assertTrue(r.complete)
                    self.assertEqual([(m.channel.topic, m.log_time, bytes(m.data)) for m in r.messages()], sent)
                    self.assertEqual(r.metadata, [("m", {"k": "v"})])


class TestArchivoCortado(unittest.TestCase):
    """Si el grabador se cae, se lee hasta el último chunk completo (D9)."""

    def test_cortado_en_cualquier_punto(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "x.mcap")
        w = _mcap.Writer(p, chunk_size=1500)
        cid = w.add_channel("/s", "agmen", w.add_schema("S", "agmen", b"agmen/1 S{u8 x}"))
        for i in range(60):
            w.add_message(cid, 1000 + i, 1000 + i, i, bytes([i]) * 100)
        w.close()
        full = read(p)
        best = 0
        for cut in range(len(full)):
            try:
                r = _mcap.Reader(full[:cut])
            except _mcap.McapError:
                self.assertLess(cut, 40, "solo si falta el encabezado")
                continue
            got = [m.sequence for m in r.messages()]
            self.assertEqual(got, list(range(len(got))), f"corte en {cut}: en orden y sin huecos")
            self.assertGreaterEqual(len(got), best - 60)
            best = max(best, len(got))
            if cut < len(full):
                self.assertFalse(r.complete)
        self.assertEqual(best, 60)

    def test_reparar(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "x.mcap")
        sent = sample(p, chunk_size=5000)
        full = read(p)
        cut = os.path.join(d, "cortado.mcap")
        with open(cut, "wb") as f:
            f.write(full[: len(full) * 2 // 3])
        with _mcap.Reader(cut) as r:
            self.assertFalse(r.complete)
            salvados = sum(1 for _ in r.messages())
        fixed = os.path.join(d, "reparado.mcap")
        info = _mcap.repair(cut, fixed)
        self.assertEqual(info["messages"], salvados)
        self.assertGreater(salvados, 100)
        with _mcap.Reader(fixed) as r:
            self.assertTrue(r.complete)
            self.assertEqual([bytes(m.data) for m in r.messages()], [x[3] for x in sent[:salvados]])
        if make_reader is not None:
            with open(fixed, "rb") as f:
                self.assertEqual(sum(1 for _ in make_reader(f, validate_crcs=True).iter_messages()), salvados)


class TestArchivoDanado(unittest.TestCase):
    def test_solo_mcaperror(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "x.mcap")
        for comp in COMPRESSIONS:
            with self.subTest(compresion=comp):
                sample(p, comp, chunk_size=3000)
                full = read(p)
                rng = random.Random(3)
                kinds = collections.Counter()
                for _ in range(800):
                    b = bytearray(full)
                    for _ in range(rng.randint(1, 6)):
                        b[rng.randrange(len(b))] = rng.randrange(256)
                    try:
                        with contextlib.redirect_stderr(io.StringIO()):      # los avisos de índice dañado
                            r = _mcap.Reader(bytes(b))
                        for _ in r.messages():
                            pass
                        kinds["ok"] += 1
                    except _mcap.McapError:
                        kinds["McapError"] += 1
                self.assertEqual(set(kinds) - {"ok", "McapError"}, set())

    def test_no_es_mcap(self):
        for data in (b"", b"hola", b"\x89MCAP0\r\n", b"\x89MCAP0\r\n" + b"\x01" + b"\xff" * 8):
            with self.assertRaises(_mcap.McapError):
                _mcap.Reader(data)

    def test_compresion_que_falta(self):
        if "zstd" in COMPRESSIONS:
            self.skipTest("zstandard está instalado")
        with self.assertRaisesRegex(_mcap.McapError, "pip install agmen"):
            _mcap.Writer(os.path.join(tempfile.mkdtemp(), "x.mcap"), compression="zstd")



class TestResumenDanado(unittest.TestCase):
    """El CRC del resumen se revisa: con el índice dañado se saltarían bloques enteros sin decir nada."""

    AVISO = "el índice del final está dañado (su CRC no coincide) y no lo uso"

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = os.path.join(d.name, "x.mcap")
        sample(self.path, chunk_size=3000)
        self.full = read(self.path)
        self.pie = len(self.full) - len(_mcap.MAGIC) - _mcap._FOOTER_LEN
        self.inicio = struct.unpack_from("<Q", self.full, self.pie + 9)[0]

    def escribe(self, *cambios) -> str:
        b = bytearray(self.full)
        for donde, valor in cambios:
            b[donde:donde + len(valor)] = valor
        with open(self.path, "wb") as f:
            f.write(b)
        _mcap._told_damaged.clear()
        return self.path

    @staticmethod
    def todo(r):
        return ([(m.channel.topic, m.sequence, m.log_time, m.publish_time, bytes(m.data)) for m in r.messages()],
                [bytes(m.data) for m in _mcap.indexed_messages(r, "/img")], r.metadata,
                [(a.name, bytes(a.data)) for a in r.attachments])

    def leer(self, path=None):
        with contextlib.redirect_stderr(io.StringIO()) as e, _mcap.Reader(path or self.path) as r:
            return self.todo(r), r.complete, r.summary_damaged, e.getvalue()

    def test_un_bit_cambiado_en_cualquier_lugar(self):
        """Se lee lo mismo que de la grabación sana, y se avisa una vez."""
        sana = self.leer()
        self.assertEqual(sana[1:], (True, False, ""))
        rng = random.Random(5)
        # Todo el pie (menos su opcode y su largo: sin ellos no hay resumen), y 200 lugares del resumen
        lugares = [*range(self.pie + 9, self.pie + 29), *rng.sample(range(self.inicio, self.pie), 200)]
        for k in lugares:
            with self.subTest(byte=k - self.inicio):
                todo, complete, danado, dice = self.leer(self.escribe((k, bytes([self.full[k] ^ 1 << rng.randrange(8)]))))
                self.assertEqual(todo, sana[0])
                self.assertEqual((complete, danado, dice.count(self.AVISO), dice.count("\n")), (False, True, 1, 1), dice)

    def test_sin_crc_se_acepta(self):
        """0 quiere decir que el programa que lo escribió no lo calculó."""
        self.escribe((self.pie + 25, bytes(4)))
        self.assertEqual(self.leer()[1:], (True, False, ""))

    def test_se_dice_una_vez_por_archivo(self):
        self.escribe((self.inicio + 20, b"\xff"))
        self.assertIn(self.AVISO, self.leer()[3])
        self.assertEqual(self.leer()[3], "")
        self.escribe((self.inicio + 21, b"\xff\xff"))
        self.assertIn(self.AVISO, self.leer()[3])

    def test_ademas_un_bloque_danado(self):
        """Sin índice no se sabe seguir después de un bloque dañado: no se dice que se leyó todo."""
        with _mcap.Reader(self.full) as r:
            tercero = sorted(c.start for c in r.chunks)[2]
        self.escribe((self.inicio + 20, b"\xff"), (tercero + 100, bytes([self.full[tercero + 100] ^ 1])))
        dice = self.leer()[3]
        self.assertEqual((dice.count("\n"), dice.count("tiene una parte dañada: se lee hasta ")), (2, 1), dice)

    def test_reparar(self):
        sana = self.leer()[0]
        self.escribe((self.inicio + 20, b"\xff"))
        with contextlib.redirect_stderr(io.StringIO()):
            _mcap.repair(self.path, self.path + ".bien")
        self.assertEqual(self.leer(self.path + ".bien"), (sana, True, False, ""))


class TestReparar(unittest.TestCase):
    """agmen info --reparar no puede perder nada: el original solo se cambia si le falta el índice o el final sin terminar."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = d.name
        self.path = os.path.join(d.name, "vuelta.mcap")
        self.otra = os.path.join(d.name, "vuelta-rescatada.mcap")

    def graba(self, compression=None, base=0):
        """252 mensajes en 25 bloques o más; en `self.bloques`, dónde empieza cada uno, cuánto mide y sus números."""
        rng = random.Random(3)
        with _mcap.Writer(self.path, profile="agmen", chunk_size=3000, compression=compression) as w:
            c = w.add_channel("/imu", "agmen", w.add_schema("X", "agmen", b"agmen/1 X{f32 x}"))
            for i in range(252):
                w.add_message(c, base + i * 10**7, i, i, rng.randbytes(270))
            w.add_metadata("agmen.grabacion", {"version": "prueba"})
            w.add_attachment("robot.toml", "text/plain", b"[robot]")
        with _mcap.Reader(self.path) as r:
            self.bloques = [(c.start, c.length, [m[2] for m in r._chunk_records(c) if m[0] == _mcap.OP_MESSAGE]) for c in r.chunks]
            self.fin = struct.unpack_from("<Q", r._b, len(r._b) - 28)[0]       # donde empieza el resumen
        self.assertGreaterEqual(len(self.bloques), 25)
        self.datos = bytearray(read(self.path))

    def indice(self):
        self.datos[self.fin + 20] ^= 1

    def bloque(self, k):
        self.datos[self.bloques[k][0] + 200] ^= 1

    def cortada(self, k=-1):
        del self.datos[self.bloques[k][0] + 100:]

    def escribe(self):
        with open(self.path, "wb") as f:
            f.write(self.datos)
        _mcap._told_damaged.clear()

    def info(self, reparar=True):
        self.escribe()
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
            code = record.cmd_info(argparse.Namespace(archivo=self.path, reparar=reparar))
        return code, err.getvalue() + out.getvalue()

    def intacta(self, *mas):
        self.assertEqual(read(self.path), bytes(self.datos), "el original cambió")
        self.assertEqual(sorted(os.listdir(self.dir)), sorted(["vuelta.mcap", *mas]))

    def numeros(self, path):
        with _mcap.Reader(path) as r:
            self.assertTrue(r.complete)
            self.assertEqual((dict(r.metadata), [a.name for a in r.attachments]), self.extra)
            return [m.sequence for m in r.messages()], {c.compression for c in r.chunks}

    extra = ({"agmen.grabacion": {"version": "prueba"}}, ["robot.toml"])

    @unittest.skipUnless("zstd" in COMPRESSIONS and "lz4" in COMPRESSIONS, "sin zstandard o lz4")
    def test_sin_el_paquete_no_la_toca(self):
        for comp, paquete, modulo in (("zstd", "zstandard", "zstandard"), ("lz4", "lz4", "lz4.frame")):
            for dano in (self.indice, self.cortada):
                with self.subTest(comp, dano=dano.__name__), mock.patch.dict(sys.modules, {modulo: None}):
                    with mock.patch.dict(sys.modules, {modulo: sys.modules.get(modulo)}):
                        del sys.modules[modulo]
                        self.graba(comp)
                    dano()
                    falta = f"falta el paquete {paquete}: pip install agmen[grabar]"
                    code, dice = self.info()
                    self.assertEqual(code, 1, dice)
                    self.assertIn(falta, dice)
                    self.assertNotIn("✓", dice)
                    self.intacta()
                    # Y al leer: tampoco "se lee bien hasta aquí"
                    code, dice = self.info(reparar=False)
                    self.assertEqual(code, 1, dice)
                    self.assertIn(falta, dice)
                    with contextlib.redirect_stderr(io.StringIO()), self.assertRaisesRegex(_mcap.MissingPackage, "pip install"):
                        agmen.Recording(self.path)

    def test_un_bloque_danado_en_medio(self):
        """El original no se toca; lo demás, también lo de después, va a otro archivo que no pisa nada."""
        for danos in ((self.indice,), (self.cortada,), ()):
            with self.subTest([d.__name__ for d in danos]):
                self.graba(base=1_790_000_000 * 10**9)
                self.bloque(12)
                for d in danos:
                    d()
                enteros = self.bloques[:-1] if self.cortada in danos else self.bloques
                quedan = [n for k, b in enumerate(enteros) if k != 12 for n in b[2]]
                self.extra = ({}, []) if self.cortada in danos else TestReparar.extra
                code, dice = self.info()
                self.assertEqual(code, 1, dice)
                self.intacta("vuelta-rescatada.mcap")
                self.assertEqual(self.numeros(self.otra)[0], quedan)
                self.assertIn(f"y no la toqué. Rescaté {len(quedan)} mensajes en {os.path.realpath(self.otra)}", dice)
                antes, despues = self.bloques[11][2][-1], self.bloques[13][2][0]
                self.assertRegex(dice, rf"falta desde {antes / 100:.1f} s \(\d\d:\d\d:\d\d\) hasta {despues / 100:.1f} s \(.*\)\. "
                                       r"Sin leer: 3 kB")
                code, dice = self.info()
                self.intacta("vuelta-rescatada.mcap", "vuelta-rescatada-2.mcap")
                os.remove(self.otra)
                os.remove(self.otra.replace("rescatada", "rescatada-2"))
                dice = self.info(reparar=False)[1]
                if danos:                      # sano, el índice no deja verlo hasta leer ese bloque
                    self.assertRegex(dice, rf"tiene una parte dañada: se lee hasta {antes / 100:.1f} s \(\d\d:\d\d:\d\d\), y lo que sigue "
                                           r"no\. Para rescatar lo demás en otro archivo, sin tocar este: agmen info --reparar ")
                    self.assertNotIn("le falta el índice", dice)

    def test_el_largo_de_un_bloque_danado(self):
        """Parece un final cortado (el registro no cabe), y después hay bloques buenos: no lo es."""
        self.graba()
        self.indice()
        self.datos[self.bloques[12][0] + 5] = 1
        self.assertEqual(self.info()[0], 1)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(self.numeros(self.otra)[0], [n for k, b in enumerate(self.bloques) if k != 12 for n in b[2]])

    def test_el_largo_de_otro_registro_danado(self):
        """El índice de un bloque, o un adjunto: lo que sigue (o el adjunto) se perdería al reemplazar."""
        self.graba()
        self.cortada()
        inicio, largo, _ = self.bloques[12]
        self.datos[inicio + largo + 5] = 1
        self.extra = ({}, [])
        self.assertEqual(self.info()[0], 1)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:-1] for n in b[2]])
        os.remove(self.otra)
        self.graba()
        self.indice()
        adjunto = self.datos.index(b"robot.toml") - 4 - 16 - 9
        self.assertEqual(self.datos[adjunto], _mcap.OP_ATTACHMENT)
        self.datos[adjunto + 5] = 1
        self.extra = TestReparar.extra[0], []
        self.assertEqual(self.info()[0], 1)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(len(self.numeros(self.otra)[0]), 252)

    def test_lo_que_no_se_entiende_no_se_tira(self):
        """Al reescribir se perdería: un registro que no se conoce, uno con más campos, o un adjunto que no pasa su CRC."""
        meta = _mcap._str("x") + _mcap._map({"a": "b"})
        for nombre, registro in (("desconocido", _mcap._record(0x80, b"hola")), ("con más campos", _mcap._record(_mcap.OP_METADATA, meta + b"mas")),
                                 ("adjunto", None)):
            with self.subTest(nombre):
                self.graba()
                if registro is None:
                    self.datos[self.datos.index(b"[robot]")] ^= 1
                    self.extra = TestReparar.extra[0], []
                else:
                    self.datos[self.fin - 13:self.fin - 13] = registro       # antes de DataEnd
                    self.extra = TestReparar.extra
                self.datos[-10] ^= 1
                self.assertEqual(self.info()[0], 1)
                self.intacta("vuelta-rescatada.mcap")
                self.assertEqual(len(self.numeros(self.otra)[0]), 252)
                os.remove(self.otra)

    def test_el_tipo_de_un_registro_danado(self):
        """Un bloque que parece el pie del archivo, el índice de un bloque que parece un mensaje, y ceros con datos detrás."""
        for nombre, k, en, cambio, faltan in (("bloque → pie", 12, 0, bytes([_mcap.OP_FOOTER]), 12),
                                              ("índice → mensaje", 12, None, bytes([_mcap.OP_MESSAGE]), None),
                                              ("ceros en el último", -2, 0, bytes(100), -2)):
            with self.subTest(nombre):
                self.graba()
                self.cortada()
                inicio, largo, _ = self.bloques[k]
                en = inicio + (largo if en is None else en)
                self.datos[en:en + len(cambio)] = cambio
                self.extra = ({}, [])
                self.assertEqual(self.info()[0], 1)
                self.intacta("vuelta-rescatada.mcap")
                sin = self.bloques[faltan] if faltan is not None else None
                self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:-1] if b is not sin for n in b[2]])
                os.remove(self.otra)

    def test_mensajes_de_un_canal_que_no_esta(self):
        self.graba()
        with _mcap.Writer(self.path) as w:
            c = w.add_channel("/x", "agmen", w.add_schema("X", "agmen", b"x"))
            for i in range(10):
                w.add_message(c + i % 2, i, i, i, b"dato")
        self.datos = bytearray(read(self.path))
        self.datos[-60] ^= 1
        self.extra = ({}, [])
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("5 mensajes no se pudieron rescatar: lo que dice de qué topic son", dice)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(self.numeros(self.otra)[0], [0, 2, 4, 6, 8])

    def test_el_ultimo_bloque_danado(self):
        """Nada bueno después, pero el bloque está ahí: tampoco es un final sin terminar."""
        for donde, cortada in ((5, False), (0, False), (200, True), (5, True)):
            with self.subTest(donde=donde, cortada=cortada):
                self.graba()
                self.indice()
                inicio, largo, _ = self.bloques[-1]
                if cortada:                  # justo tras el bloque: el archivo no trae nada más
                    del self.datos[inicio + largo:]
                    self.extra = ({}, [])
                self.datos[inicio + donde] ^= 1
                self.assertEqual(self.info()[0], 1)
                self.intacta("vuelta-rescatada.mcap")
                self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:-1] for n in b[2]])
                os.remove(self.otra)
                self.extra = TestReparar.extra

    def test_se_pierde_el_nombre_del_topic(self):
        """El primer bloque trae los canales: sin él ni el índice no se sabe de qué topic es lo demás."""
        self.graba()
        self.indice()
        self.bloque(0)
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("lo que dice de qué topic son está en la parte dañada", dice)
        self.intacta()

    def test_un_bit_en_cualquier_lugar(self):
        """Si la reemplaza, trae todos los mensajes. (No se revisan las horas del encabezado de un bloque: MCAP no les pone CRC.)"""
        rng = random.Random(11)
        for k in range(300):
            self.graba()
            if k % 3 == 1:
                self.indice()
            elif k % 3 == 2:
                self.cortada()
            quedan = [n for b in (self.bloques[:-1] if k % 3 == 2 else self.bloques) for n in b[2]]
            donde = rng.randrange(8, min(self.fin, self.bloques[-1][0] if k % 3 == 2 else self.fin))
            self.datos[donde] ^= 1 << rng.randrange(8)
            self.escribe()
            with self.subTest(donde=donde, modo=k % 3):
                try:
                    got = _mcap.repair_in_place(self.path)
                except _mcap.McapError:
                    self.intacta()
                    continue
                if got["replaced"]:
                    with _mcap.Reader(self.path) as r:
                        self.assertEqual([m.sequence for m in r.messages()], quedan)
                elif got["output"]:
                    self.intacta("vuelta-rescatada.mcap")
                    os.remove(self.otra)

    def test_conserva_la_compresion_y_el_orden(self):
        for comp in COMPRESSIONS:
            for dano in (self.indice, self.cortada):
                with self.subTest(comp, dano=dano.__name__):
                    self.graba(comp)
                    dano()
                    self.extra = ({}, []) if dano == self.cortada else TestReparar.extra
                    os.chmod(self.path, 0o640)
                    code, dice = self.info()
                    self.assertEqual(code, 0, dice)
                    self.assertIn("índice reescrito", dice)
                    self.assertEqual(os.listdir(self.dir), ["vuelta.mcap"])
                    enteros = self.bloques[:-1] if dano == self.cortada else self.bloques
                    self.assertEqual(self.numeros(self.path), ([n for b in enteros for n in b[2]], {comp or ""}))
                    if os.name == "posix":
                        self.assertEqual(os.stat(self.path).st_mode & 0o777, 0o640)
        # La simulación se reinició: la hora volvió a empezar, y el orden en que llegaron no se pierde
        with _mcap.Writer(self.path, chunk_size=100) as w:
            c = w.add_channel("/x", "agmen", w.add_schema("X", "agmen", b"x"))
            for i in range(40):
                w.add_message(c, i % 20, 0, i, bytes(30))
        self.datos = bytearray(read(self.path))
        self.datos[-60] ^= 1
        self.assertEqual(self.info()[0], 0)
        with _mcap.Reader(self.path) as r:
            orden = [m[2] for info in sorted(r.chunks, key=lambda c: c.start) for m in r._chunk_records(info) if m[0] == _mcap.OP_MESSAGE]
        self.assertEqual(orden, list(range(40)))

    def test_ceros_al_final(self):
        """Se fue la luz: los ceros desde el fin de un bloque son un final sin terminar."""
        self.graba()
        inicio, largo, _ = self.bloques[20]
        self.datos[inicio + largo:] = bytes(5000)
        self.extra = ({}, [])
        self.assertEqual(self.info()[0], 0)
        self.assertEqual(self.numeros(self.path)[0], [n for b in self.bloques[:21] for n in b[2]])

    def test_sana_no_se_toca(self):
        self.graba()
        code, dice = self.info()
        self.assertEqual(code, 0)
        self.assertIn("su índice está bien y se lee completa; no la toqué", dice)
        self.intacta()

    def test_sin_ningun_mensaje_no_se_toca(self):
        self.graba()
        self.cortada(0)
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("no pude leer ningún mensaje completo; no toqué el archivo", dice)
        self.intacta()

    def test_si_se_interrumpe_queda_como_estaba(self):
        """Ctrl+C, disco lleno o el disco que escribe otra cosa: ni el original cambia ni queda el temporal."""
        escribe, cuantas = _mcap.Writer._write, [0]

        def falla(error, en):
            def _write(w, data):
                cuantas[0] += 1
                if cuantas[0] == en:
                    raise error
                escribe(w, data)
            return mock.patch.object(_mcap.Writer, "_write", _write)

        lleno = OSError(errno.ENOSPC, "No space left on device")
        mocks = [("ctrl+c", falla(KeyboardInterrupt(), 40), 130, "cancelado (Ctrl+C)"),
                 ("disco lleno", falla(lleno, 40), 1, "No space left on device"),
                 ("disco lleno al empezar", falla(lleno, 1), 1, "No space left on device"),
                 ("disco lleno al cerrar", mock.patch.object(_mcap.os, "fsync", side_effect=lleno), 1, "No space left"),
                 ("ctrl+c al releer", mock.patch.object(_mcap, "_check_copy", side_effect=KeyboardInterrupt()), 130, "cancelado"),
                 ("ctrl+c al reemplazar", mock.patch.object(_mcap.os, "replace", side_effect=KeyboardInterrupt()), 130, "cancelado"),
                 ("en uso", mock.patch.object(_mcap.os, "replace", side_effect=PermissionError("en uso")), 1, "en uso")]
        for nombre, m, codigo, texto in mocks:
            for dano in (self.indice, lambda: self.bloque(12)):
                with self.subTest(nombre):
                    cuantas[0] = -10**9
                    self.graba()
                    dano()
                    cuantas[0] = 0
                    with m:
                        code, dice = self.info()
                    self.assertEqual(code, codigo, dice)
                    self.assertIn(texto, dice)
                    self.assertIn("quedó como estaba", dice)
                    self.assertNotIn("✓", dice)
                    self.intacta()

    def test_relee_lo_que_escribio(self):
        """Si la copia no trae lo mismo, no reemplaza."""
        self.graba()
        self.indice()
        suma, veces = _mcap.Writer.add_message, [0]

        def pierde_uno(w, *a):
            veces[0] += 1
            if veces[0] != 100:
                suma(w, *a)

        with mock.patch.object(_mcap.Writer, "add_message", pierde_uno):
            code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("la copia no salió igual (251 mensajes de 252); no toqué el archivo", dice)
        self.intacta()

    def test_se_sigue_grabando(self):
        self.graba()
        self.cortada()
        reescribe = _mcap._rewrite

        def crece(r, output):
            self.datos += b"mas"
            with open(self.path, "ab") as f:
                f.write(b"mas")
            return reescribe(r, output)

        with mock.patch.object(_mcap, "_rewrite", crece):
            code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("cambió mientras lo leía (¿se sigue grabando?)", dice)
        self.intacta()

    def test_quien_la_lea_lo_avisa(self):
        """Sin índice, la lectura para en lo dañado: lo dicen Recording, agmen play, export… una vez por archivo. Si solo le falta el
        final (o nada), no hay parte dañada que avisar."""
        from agmen import play

        for abre in (_mcap.Reader, agmen.Recording, lambda p: play.Player(p)):
            for dano, avisos in (((), 0), ((self.cortada,), 0), ((self.cortada, lambda: self.bloque(12)), 1)):
                with self.subTest(abre=abre, avisos=avisos):
                    self.graba()
                    for d in reversed(dano):
                        d()
                    self.escribe()
                    with contextlib.redirect_stderr(io.StringIO()) as err:
                        for _ in range(2):
                            x = abre(self.path)
                            getattr(x, "reader", x).close()
                    self.assertEqual(err.getvalue().count("tiene una parte dañada: se lee hasta 1.2 s, y lo que sigue no"), avisos, err.getvalue())
                    self.assertEqual(err.getvalue().count("\n"), avisos, err.getvalue())

    def con_campos_de_mas(self, k, mas=b"\x05\0\0\0campo"):
        """El bloque k, como lo escribiría una versión futura de MCAP: con un campo nuevo al final. Sin índice."""
        inicio, largo, _ = self.bloques[k]
        self.datos[inicio + 1:inicio + 9] = struct.pack("<Q", largo - 9 + len(mas))
        self.datos[inicio + largo:inicio + largo] = mas

    def test_un_bloque_con_campos_de_mas(self):
        """MCAP lo permite: se lee sin aviso. Al reescribirlo, ese campo se perdería: --reparar no lo reemplaza."""
        for comp in COMPRESSIONS:
            for k in (12, 0, -1):
                with self.subTest(comp, k=k):
                    self.graba(comp)
                    self.con_campos_de_mas(k)
                    del self.datos[self.fin:]                  # el índice apunta a donde estaban antes
                    self.escribe()
                    with contextlib.redirect_stderr(io.StringIO()) as err, _mcap.Reader(self.path) as r:
                        self.assertEqual([m.sequence for m in r.messages()], list(range(252)))
                        self.assertFalse(r.damaged)
                    self.assertEqual(err.getvalue(), "")
                    code, dice = self.info()
                    self.assertEqual(code, 1)
                    self.assertIn("trae datos de más que esta versión de Agmen no entiende, y al reescribirla se perderían, y no la toqué. "
                                  "Rescaté 252 mensajes", dice)
                    self.assertNotIn("dañada", dice)
                    self.assertNotIn("falta", dice)
                    self.intacta("vuelta-rescatada.mcap")
                    os.remove(self.otra)
        self.graba()                                           # y se encuentra al buscar después de uno dañado
        self.con_campos_de_mas(-1)
        self.datos[self.bloques[-2][0]:self.bloques[-2][0] + 100] = bytes(100)
        del self.datos[self.fin:]
        self.escribe()
        self.info()
        self.assertEqual(self.numeros(self.otra)[0][-len(self.bloques[-1][2]):], self.bloques[-1][2])
        os.remove(self.otra)
        self.graba()                                           # y cortado a la mitad de un bloque así: le falta el final
        self.con_campos_de_mas(-1)
        self.cortada()
        self.extra = ({}, [])
        self.assertEqual(self.info()[0], 0)
        self.assertEqual(self.numeros(self.path)[0], [n for b in self.bloques[:-1] for n in b[2]])

    def test_el_largo_alcanza_a_otros_registros(self):
        """El largo dañado de un bloque se traga los registros de después: no son campos de más, y no se pierden callados."""
        self.graba()
        self.cortada()
        inicio, largo, _ = self.bloques[12]
        self.datos[inicio + 1:inicio + 9] = struct.pack("<Q", largo - 9 + 7000)
        self.extra = ({}, [])
        self.assertEqual(self.info()[0], 1)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:-1] for n in b[2]])

    def test_huecos_de_512_bytes(self):
        """Un sector en ceros en cualquier lugar: si falta algún mensaje, se dice."""
        for comp in COMPRESSIONS:
            self.graba(comp)
            sana = bytes(self.datos)
            for con_indice in (True, False):
                callados = 0
                for donde in [*range(100, self.fin - 512, 331), *(b[0] + k for b in self.bloques[1:4] for k in range(60))]:
                    self.datos = bytearray(sana if con_indice else sana[:self.fin])
                    self.datos[donde:donde + 512] = bytes(512)
                    try:
                        with contextlib.redirect_stderr(io.StringIO()), _mcap.Reader(bytes(self.datos)) as r:
                            callados += sum(1 for _ in r.messages()) < 252 and not r.damaged
                    except _mcap.McapError:
                        pass
                self.assertEqual(callados, 0, (comp, con_indice))

    def test_ceros_desde_medio_encabezado(self):
        """Un hueco que empieza en el tamaño del bloque: parecía un bloque vacío y sano, y sus mensajes faltaban callados."""
        self.graba()
        inicio, largo, _ = self.bloques[12]
        self.datos[inicio + 9 + 16:inicio + 1000] = bytes(1000 - 25)
        self.escribe()
        with _mcap.Reader(self.path) as r, self.assertRaisesRegex(_mcap.McapError, "sus datos no miden lo que mide el registro"):
            list(r.messages())
        self.indice()
        self.escribe()
        with contextlib.redirect_stderr(io.StringIO()), _mcap.Reader(self.path) as r:
            self.assertEqual((r.truncated, r.damaged, len(r.chunks)), (True, True, 12))


class TestCompresionQueNoExiste(unittest.TestCase):
    def test_ceros_es_un_archivo_danado(self):
        """Se fue la luz y quedaron ceros donde iba el nombre de la compresión: no falta ningún paquete."""
        for nombre in ("\0\0\0\0", "zst\0", "gzip"):
            with self.subTest(nombre), self.assertRaises(_mcap.McapError) as e:
                _mcap._need(nombre)
            self.assertIn("el archivo está dañado", str(e.exception))
            self.assertNotIn("pip", str(e.exception))
            self.assertTrue(str(e.exception).isprintable(), str(e.exception))


class TestVector(unittest.TestCase):
    """tests/vectors/grabacion.mcap (RFC 0010 §6.6): la leen igual el lector de Agmen, la
    biblioteca oficial y el de JavaScript (test_panel_js), y el escritor la escribe igual."""

    VECTOR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tests", "vectors", "grabacion.mcap")

    def test_el_escritor_escribe_los_mismos_bytes(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "generar_mcap", os.path.join(os.path.dirname(self.VECTOR), "generar_mcap.py"))
        gen = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gen)
        out = os.path.join(tempfile.mkdtemp(), "otra.mcap")
        from pathlib import Path

        gen.build(Path(out))
        self.assertEqual(read(out), read(self.VECTOR), "si cambió el formato a propósito: python tests/vectors/generar_mcap.py")

    def test_lo_mismo_que_la_biblioteca_oficial(self):
        with _mcap.Reader(self.VECTOR) as r:
            ours = [(m.channel.topic, m.log_time, m.publish_time, m.sequence, bytes(m.data)) for m in r.messages()]
            self.assertTrue(r.complete)
            self.assertEqual(len(r.chunks), 4)
            self.assertEqual(dict(r.metadata)["agmen.perdidos"], {"/imu antes de llegar": "1", "total": "1"})
        self.assertEqual(len(ours), 15)
        if make_reader is None:
            self.skipTest("sin la biblioteca oficial de mcap")
        with open(self.VECTOR, "rb") as f:
            theirs = [(c.topic, m.log_time, m.publish_time, m.sequence, m.data)
                      for _, c, m in make_reader(f).iter_messages(log_time_order=True)]
        self.assertEqual(ours, theirs)


if __name__ == "__main__":
    unittest.main()
