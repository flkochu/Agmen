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
import re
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
        info = _mcap.repair(cut)
        fixed = info["output"]
        self.assertEqual((info["messages"], info["whole"], fixed), (salvados, False, os.path.join(d, "cortado-rescatada.mcap")))
        self.assertEqual(read(cut), full[: len(full) * 2 // 3])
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
            nueva = _mcap.repair(self.path)["output"]
        self.assertEqual(self.leer(nueva), (sana, True, False, ""))


class TestReparar(unittest.TestCase):
    """agmen info --reparar nunca toca el original (ni un byte, ni su fecha), y dice lo que falta en la copia."""

    FECHA = 1_600_000_000 * 10**9

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = d.name
        self.path = os.path.join(d.name, "vuelta.mcap")
        self.otra = os.path.join(d.name, "vuelta-rescatada.mcap")
        self.reparada = os.path.join(d.name, "vuelta-reparada.mcap")

    def graba(self, compression=None, base=0):
        """252 mensajes en 25 bloques o más; en `self.bloques`, dónde empieza cada uno, cuánto mide y sus números."""
        for f in os.listdir(self.dir):
            os.remove(os.path.join(self.dir, f))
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
        os.utime(self.path, ns=(self.FECHA, self.FECHA))
        _mcap._told_damaged.clear()

    def info(self, reparar=True):
        self.escribe()
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
            code = record.cmd_info(argparse.Namespace(archivo=self.path, reparar=reparar))
        return code, err.getvalue() + out.getvalue()

    def intacta(self, *mas):
        self.assertEqual(read(self.path), bytes(self.datos), "el original cambió")
        self.assertEqual(os.stat(self.path).st_mtime_ns, self.FECHA)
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
                self.assertIn(f"no se puede leer todo {self.path}. Copié {len(quedan)} mensajes en {self.otra}\n", dice)
                antes, despues = self.bloques[11][2][-1], self.bloques[13][2][0]
                self.assertRegex(dice, rf"sin leer: desde {antes / 100:.1f} s \(\d\d:\d\d:\d\d\) hasta {despues / 100:.1f} s \(\d\d:\d\d:\d\d\).*\(3 kB\)\n")
                self.assertIn(f"no toqué {self.path}: bórrala tú", dice)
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
        """El índice de un bloque, o un adjunto: lo que sigue sí se copia."""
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

    def test_registros_de_otra_herramienta(self):
        """MCAP los permite: no son un daño. No se copian, y se dice."""
        meta = _mcap._str("x") + _mcap._map({"a": "b"})
        privado = _mcap._record(0x80, b"hola")
        dentro = _mcap._record(_mcap.OP_CHUNK, struct.pack("<QQQI", 0, 0, len(privado), 0) + _mcap._str("")
                               + struct.pack("<Q", len(privado)) + privado)
        for nombre, registro in (("privado", privado), ("privado, dentro de un bloque", dentro),
                                 ("con más campos", _mcap._record(_mcap.OP_METADATA, meta + b"mas"))):
            with self.subTest(nombre):
                self.graba()
                self.datos[self.fin - 13:self.fin - 13] = registro       # antes de DataEnd
                del self.datos[self.fin + len(registro):]
                self.extra = (TestReparar.extra[0] | ({"x": {"a": "b"}} if nombre == "con más campos" else {}), ["robot.toml"])
                code, dice = self.info()
                self.assertEqual(code, 0, dice)
                self.assertIn("trae datos de otra herramienta, que Agmen no copia (1 registro)", dice)
                self.assertNotIn("dañada", dice)
                self.assertNotIn("sin leer", dice)
                self.intacta("vuelta-reparada.mcap")
                self.assertEqual(len(self.numeros(self.reparada)[0]), 252)
                os.remove(self.reparada)

    def test_el_encabezado_del_archivo_danado(self):
        """Los primeros bytes: no se puede abrir, pero --reparar copia todos los mensajes."""
        for donde in (8, 16, 17, 23):
            with self.subTest(donde=donde):
                self.graba()
                self.datos[donde] ^= 0x80
                dice = self.info(reparar=False)[1]
                self.assertIn("el principio está dañado", dice)
                self.assertIn("agmen info --reparar ", dice)
                code, dice = self.info()
                self.assertEqual(code, 1)
                self.assertIn("sin leer: desde el principio hasta 0.0 s", dice)
                self.intacta("vuelta-rescatada.mcap")
                self.assertEqual(self.numeros(self.otra)[0], list(range(252)))

    def test_el_largo_del_indice_de_un_bloque_se_salta_otro(self):
        """El largo dañado cae justo donde parece empezar otro registro: el bloque de en medio también se copia."""
        self.graba()
        inicio, largo, _ = self.bloques[12]
        despues = self.bloques[14][0]
        self.datos[inicio + largo + 1:inicio + largo + 9] = struct.pack("<Q", despues - inicio - largo - 9)
        self.assertEqual(self.info()[0], 1)
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(self.numeros(self.otra)[0], list(range(252)))

    def test_un_adjunto_danado(self):
        self.graba()
        self.datos[self.datos.index(b"[robot]")] ^= 1
        self.extra = TestReparar.extra[0], []
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertRegex(dice, r"sin leer: desde 2\.5 s hasta el final \(\d\d bytes\)")
        self.intacta("vuelta-rescatada.mcap")
        self.assertEqual(len(self.numeros(self.otra)[0]), 252)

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
        self.assertIn("no copié 5 mensajes más: lo que dice de qué topic son", dice)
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
        """Lo que dice coincide con lo que falta: si no lo dice, están todos."""
        rng = random.Random(11)
        for k in range(300):
            self.graba()
            if k % 3 == 1:
                self.indice()
            elif k % 3 == 2:
                del self.datos[sum(self.bloques[-1][:2]):]              # sin final, y con todos sus bloques
            quedan = [n for b in self.bloques for n in b[2]]
            self.datos[rng.randrange(8, sum(self.bloques[-1][:2]))] ^= 1 << rng.randrange(8)
            self.escribe()
            with self.subTest(k=k):
                try:
                    got = _mcap.repair(self.path)
                except _mcap.McapError:
                    self.intacta()
                    continue
                if got["output"] is None:
                    self.intacta()
                    with _mcap.Reader(self.path) as r:
                        self.assertEqual([m.sequence for m in r.messages()], quedan)
                    continue
                self.intacta(os.path.basename(got["output"]))
                with _mcap.Reader(got["output"]) as r:
                    leidos = [m.sequence for m in r.messages()]
                self.assertEqual(got["output"], self.reparada if got["whole"] else self.otra)
                self.assertEqual(len(leidos), got["messages"])
                if got["whole"]:               # al revés no: lo que no se leyó puede ser el índice de un bloque
                    self.assertEqual(leidos, quedan)
                self.assertEqual([n for n in quedan if n in leidos], leidos)
                self.assertEqual(got["whole"], not got["unread"] and not got["orphans"])
                os.remove(got["output"])

    def test_conserva_la_compresion_y_los_permisos(self):
        for comp in COMPRESSIONS:
            for dano in (self.indice, self.cortada):
                with self.subTest(comp, dano=dano.__name__):
                    self.graba(comp)
                    dano()
                    cortada = dano == self.cortada
                    self.extra = ({}, []) if cortada else TestReparar.extra
                    self.escribe()
                    os.chmod(self.path, 0o440)                 # de solo lectura: también se puede
                    self.addCleanup(lambda: os.path.exists(self.path) and os.chmod(self.path, 0o640))
                    got = _mcap.repair(self.path)
                    nueva = self.otra if cortada else self.reparada
                    self.assertEqual((got["output"], got["whole"], got["unread"]), (nueva, not cortada, 100 if cortada else 0))
                    self.intacta(os.path.basename(nueva))
                    enteros = self.bloques[:-1] if cortada else self.bloques
                    self.assertEqual(self.numeros(nueva), ([n for b in enteros for n in b[2]], {comp or ""}))
                    if os.name == "posix":
                        self.assertEqual((os.stat(self.path).st_mode & 0o777, os.stat(nueva).st_mode & 0o777), (0o440, 0o640))
                    os.chmod(self.path, 0o640)
                    os.remove(nueva)

    def test_conserva_el_orden(self):
        # La simulación se reinició: la hora volvió a empezar, y el orden en que llegaron no se pierde
        with _mcap.Writer(self.path, chunk_size=100) as w:
            c = w.add_channel("/x", "agmen", w.add_schema("X", "agmen", b"x"))
            for i in range(40):
                w.add_message(c, i % 20, 0, i, bytes(30))
        self.datos = bytearray(read(self.path))
        self.datos[-60] ^= 1
        self.assertEqual(self.info()[0], 0)
        with _mcap.Reader(self.reparada) as r:
            orden = [m[2] for info in sorted(r.chunks, key=lambda c: c.start) for m in r._chunk_records(info) if m[0] == _mcap.OP_MESSAGE]
        self.assertEqual(orden, list(range(40)))

    def test_ceros_al_final(self):
        """Se fue la luz y quedaron ceros. Al leerla no es una parte dañada; al copiarla se dice cuánto no se leyó."""
        self.graba()
        inicio, largo, _ = self.bloques[20]
        self.datos[inicio + largo:] = bytes(5000)
        self.extra = ({}, [])
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertRegex(dice, r"sin leer: desde .* hasta el final \(5 kB\)")
        self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:21] for n in b[2]])
        self.intacta("vuelta-rescatada.mcap")

    def test_sana_no_se_toca(self):
        self.graba()
        code, dice = self.info()
        self.assertEqual(code, 0)
        self.assertIn(f"✓ {self.path} está bien: leí 252 mensajes y su índice", dice)
        self.intacta()

    def test_sin_ningun_mensaje_no_se_toca(self):
        self.graba()
        self.cortada(0)
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("no encontré ningún bloque de mensajes que se pueda leer", dice)
        self.assertIn("\n  No toqué la grabación", dice)
        self.intacta()
        self.sueltos()                                         # sin bloques, y dañada desde el primer mensaje
        self.datos[self.puestos[0] + 5] = 1
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("si es de otra herramienta y no usa bloques, no busqué después de la parte dañada", dice)
        self.intacta()

    def test_si_se_interrumpe_queda_como_estaba(self):
        """Ctrl+C, disco lleno o sin permiso: ni el original cambia ni queda la copia a medias, y dice qué hacer."""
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
                 ("disco lleno", falla(lleno, 40), 1, "se llenó el disco"),
                 ("disco lleno al empezar", falla(lleno, 1), 1, "Libera espacio"),
                 ("disco lleno al cerrar", mock.patch.object(_mcap.os, "fsync", side_effect=lleno), 1, "se llenó el disco"),
                 ("ctrl+c al releer", mock.patch.object(_mcap, "_check_copy", side_effect=KeyboardInterrupt()), 130, "cancelado"),
                 ("ctrl+c al ponerle su nombre", mock.patch.object(_mcap.os, "replace", side_effect=KeyboardInterrupt()), 130, "cancelado"),
                 ("en uso", mock.patch.object(_mcap.os, "replace", side_effect=PermissionError(errno.EACCES, "Permission denied")), 1,
                  f"no tengo permiso para escribir en {self.dir}, donde va la copia. Pasa la grabación"),
                 ("archivo muy grande", falla(OSError(errno.EFBIG, "File too large"), 40), 1,
                  f"el disco de {self.dir} no admite un archivo tan grande"),
                 ("otro error", mock.patch.object(_mcap.os, "replace", side_effect=OSError(errno.EIO, "I/O")), 1, "error del sistema")]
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
                    self.assertRegex(dice, "[Nn]o toqué ")
                    self.assertNotIn("✓", dice)
                    self.assertNotIn("ya estaba lista", dice)
                    self.intacta()

    def test_ctrl_c_con_la_copia_lista(self):
        """Mientras mira si el archivo sigue creciendo: la copia ya está completa, y dice dónde."""
        self.graba()
        self.indice()
        with mock.patch.object(record, "_still_recording", side_effect=KeyboardInterrupt()):
            code, dice = self.info()
        self.assertEqual(code, 130)
        self.assertIn(f"cancelado (Ctrl+C); no toqué {self.path}. La copia ya estaba lista, en {self.reparada}", dice)
        self.intacta("vuelta-reparada.mcap")
        self.assertEqual(len(self.numeros(self.reparada)[0]), 252)

    def test_el_reloj_volvio_a_empezar(self):
        """Lo dañado está justo donde se reinició la simulación: la hora de después es menor que la de antes."""
        with _mcap.Writer(self.path, chunk_size=3000) as w:
            c = w.add_channel("/imu", "agmen", w.add_schema("X", "agmen", b"agmen/1 X{f32 x}"))
            for i in range(300):
                w.add_message(c, i % 150 * 10**7, i, i, bytes(270))
                if i in (139, 149, 159):
                    w.flush_chunk()
        with _mcap.Reader(self.path) as r:
            for info in r.chunks:
                if any(m[0] == _mcap.OP_MESSAGE and 140 <= m[2] < 150 for m in r._chunk_records(info)):
                    inicio = info.start
                    break
        self.datos = bytearray(read(self.path))
        self.datos[inicio + 200] ^= 1
        code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("sin leer: desde 1.4 s hasta 0.0 s (el reloj volvió a empezar) (", dice)

    def test_relee_lo_que_escribio(self):
        """Si la copia no trae lo mismo, no se queda."""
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
        self.assertIn("la copia no salió igual (251 mensajes de 252), y la borré", dice)
        self.intacta()

    def test_se_sigue_grabando(self):
        self.graba()
        del self.datos[self.fin:]
        reescribe = _mcap._rewrite

        def crece(r, output):
            with open(self.path, "ab") as f:
                f.write(b"mas")
            return reescribe(r, output)

        with mock.patch.object(_mcap, "_rewrite", crece):
            code, dice = self.info()
        self.assertEqual(code, 1)
        self.assertIn("el archivo creció mientras lo leía: parece que se sigue grabando. La copia tiene lo que había hasta ahora", dice)
        self.assertNotIn("bórrala", dice)
        self.assertEqual(read(self.path), bytes(self.datos) + b"mas")
        self.assertEqual(len(self.numeros(self.reparada)[0]), 252)
        self.assertIn("le falta el índice: se sigue grabando, o el grabador no cerró el archivo", self.info(reparar=False)[1])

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
        """MCAP lo permite: se lee sin aviso. Ese campo no se copia, y se dice."""
        for comp in COMPRESSIONS:
            for k in (12, 0, -1):
                with self.subTest(comp, k=k):
                    self.graba(comp)
                    self.con_campos_de_mas(k)
                    del self.datos[self.fin + 9:]              # el índice apunta a donde estaban antes
                    self.escribe()
                    with contextlib.redirect_stderr(io.StringIO()) as err, _mcap.Reader(self.path) as r:
                        self.assertEqual([m.sequence for m in r.messages()], list(range(252)))
                        self.assertFalse(r.damaged)
                    self.assertEqual(err.getvalue(), "")
                    code, dice = self.info()
                    self.assertEqual(code, 0)
                    self.assertIn("trae datos de otra herramienta, que Agmen no copia (1 registro)", dice)
                    self.assertNotIn("dañada", dice)
                    self.assertNotIn("sin leer", dice)
                    self.intacta("vuelta-reparada.mcap")
                    self.assertEqual(len(self.numeros(self.reparada)[0]), 252)
                    os.remove(self.reparada)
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
        self.assertEqual(self.info()[0], 1)
        self.assertEqual(self.numeros(self.otra)[0], [n for b in self.bloques[:-1] for n in b[2]])

    def test_el_largo_alcanza_a_otros_registros(self):
        """El largo dañado de un bloque se traga los registros de después: no son campos de más, y no se pierden callados."""
        self.extra = ({}, [])
        for opcode, exacto in ((_mcap.OP_CHUNK, False), (_mcap.OP_CHUNK, True), (0x86, True)):
            with self.subTest(opcode=opcode, exacto=exacto):         # exacto: termina justo donde empieza otro bloque
                self.graba()
                self.cortada()
                inicio, largo, _ = self.bloques[12]
                hasta = self.bloques[14][0] if exacto else inicio + largo + 7000
                self.datos[inicio:inicio + 9] = struct.pack("<BQ", opcode, hasta - inicio - 9)
                self.assertEqual(self.info()[0], 1)
                self.intacta("vuelta-rescatada.mcap")
                self.assertEqual(self.numeros(self.otra)[0], [n for k, b in enumerate(self.bloques[:-1])
                                                              if k != 12 or opcode == _mcap.OP_CHUNK for n in b[2]])

    def sueltos(self, cuantos=252):
        """Un MCAP de otra herramienta: sin bloques, y con un metadato y un adjunto. En self.puestos, dónde va cada mensaje."""
        rng = random.Random(4)
        with _mcap.Writer(self.path) as w:
            c = w.add_channel("/imu", "agmen", w.add_schema("X", "agmen", b"agmen/1 X{f32 x}"))
            w._write(_mcap._record(_mcap.OP_SCHEMA, struct.pack("<H", 1) + _mcap._str("X") + _mcap._str("agmen") + _mcap._str("abc")))
            w._write(_mcap._record(_mcap.OP_CHANNEL, struct.pack("<HH", c, 1) + _mcap._str("/imu") + _mcap._str("agmen") + _mcap._map({})))
            self.puestos = []
            for i in range(cuantos):
                self.puestos.append(w.bytes_written)
                w._write(_mcap._record(_mcap.OP_MESSAGE, struct.pack("<HIQQ", c, i, i * 10**7, i) + rng.randbytes(270)))
            w.add_metadata("agmen.grabacion", {"version": "prueba"})
            w.add_attachment("robot.toml", "text/plain", b"[robot]")
            w.message_count, w._counts = cuantos, {c: cuantos}
        self.datos = bytearray(read(self.path))

    def test_sin_bloques(self):
        """El largo de un mensaje suelto dañado: de 252 quedaban 40, con ✓."""
        self.sueltos()
        code, dice = self.info()                               # sana, pero sin índice de sus mensajes: se copia, sin duplicar nada
        self.assertEqual(code, 0, dice)
        self.intacta("vuelta-reparada.mcap")
        self.assertEqual(self.numeros(self.reparada)[0], list(range(252)))
        os.remove(self.reparada)
        for con_final in (True, False):
            with self.subTest(con_final=con_final):
                self.sueltos()
                if not con_final:
                    del self.datos[self.puestos[-1] + 100:]
                self.datos[self.puestos[40] + 5] = 1
                faltan = len(self.datos) - self.puestos[40]
                code, dice = self.info()
                self.assertEqual(code, 1, dice)
                self.assertNotIn("✓", dice)
                self.assertIn(f"sin leer: desde 0.4 s hasta el final ({record.size_text(faltan)})", dice)
                self.assertIn("es un archivo sin bloques, de otra herramienta: no busqué después de la parte dañada", dice)
                self.assertEqual("su índice dice que había 252 mensajes" in dice, con_final, dice)
                self.intacta("vuelta-rescatada.mcap")
                self.extra = ({}, [])
                self.assertEqual(self.numeros(self.otra)[0], list(range(40)))
                os.remove(self.otra)
                self.assertIn("tiene una parte dañada: se lee hasta 0.4 s", self.info(reparar=False)[1])

    def test_un_mensaje_suelto_con_el_largo_danado(self):
        """El largo cabe en el archivo, pero termina en medio de otro mensaje: no se copia con bytes ajenos."""
        self.sueltos()
        self.datos[self.puestos[40] + 1] += 3
        code, dice = self.info()
        self.assertEqual(code, 1, dice)
        self.extra = ({}, [])
        self.assertEqual(self.numeros(self.otra)[0], list(range(40)))

    def test_las_horas_del_encabezado(self):
        """No llevan CRC, y sin índice son las que se usan: en la copia van las de sus mensajes."""
        for con_indice in (True, False):
            with self.subTest(con_indice=con_indice):
                self.graba()
                self.datos[self.bloques[12][0] + 9 + 7] = 1
                if not con_indice:
                    self.indice()
                code, dice = self.info()
                self.assertEqual(code, 0, dice)
                self.intacta("vuelta-reparada.mcap")
                with _mcap.Reader(self.reparada) as r:
                    self.assertEqual([m.sequence for m in r.messages()], list(range(252)))
                    self.assertEqual(sorted(c.message_start_time for c in r.chunks), [b[2][0] * 10**7 for b in self.bloques])
                os.remove(self.reparada)

    def test_quien_lee_un_bloque_danado(self):
        """Con el índice sano: el error dice el archivo, desde qué hora y qué hacer."""
        from agmen import play

        self.graba()
        self.bloque(12)
        self.escribe()
        desde = self.bloques[12][2][0] / 100
        espera = (re.escape(f"{self.path} tiene una parte dañada desde {desde:.1f} s: el chunk está dañado (CRC). Para rescatar lo demás en "
                            "otro archivo, sin tocar este: agmen info --reparar ") + ".*vuelta.mcap'?$")

        def leer(p):
            with _mcap.Reader(p) as r:
                list(r.messages())

        for abre in (leer, play.Player):
            with self.subTest(abre=abre), self.assertRaisesRegex(_mcap.McapError, espera):
                abre(self.path)

    def test_info_mira_los_encabezados(self):
        """Con el índice sano, agmen info no lee los datos; pero si un encabezado no cuadra con él, lo dice."""
        for donde, dice_algo in ((0, True), (1, True), (2, True), (3, True), (9 + 2, True), (9 + 28, True), (200, False)):
            with self.subTest(donde=donde):
                self.graba()
                self.datos[self.bloques[12][0] + donde] ^= 1
                code, dice = self.info(reparar=False)
                self.assertEqual(code, 0)
                self.assertEqual(f"⚠ tiene una parte dañada desde {self.bloques[12][2][0] / 100:.1f} s. Para rescatar" in dice, dice_algo, dice)
        self.graba()
        dice = self.info(reparar=False)[1]
        self.assertNotIn("⚠", dice)
        self.assertIn("no leí los datos, solo el índice. Para revisarlos completos, sin tocar el archivo: agmen info --reparar ", dice)
        self.assertNotIn("no leí los datos", self.info()[1])       # con --reparar sí los leyó
        registro = _mcap._record
        with mock.patch.object(_mcap, "_record", lambda op, d: b"" if op == _mcap.OP_STATISTICS else registro(op, d)):
            self.graba()                                           # con índice y sin estadísticas: hay que contarlos
        dice = self.info(reparar=False)[1]
        with _mcap.Reader(self.path) as r:
            self.assertEqual((r.complete, r.statistics), (True, None))
        self.assertIn("252", dice)
        self.assertNotIn("no leí los datos", dice)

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
