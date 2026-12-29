"""Un Subscriber que estrena el puerto de otro que murió sin despedirse (os._exit, kill -9, un corte de luz).

Hasta que el hub da por muerto al de antes (EXPIRE_S), los publicadores de SU topic siguen mandando a ese puerto. Lo que
llega es de otro topic: se descarta y se cuenta en `rejected`. Antes, uno de otro tipo tumbaba al nodo (WireError TIPO
INCOMPATIBLE; así falló una vez test_fork en el CI) y uno del MISMO tipo se entregaba como si fuera del topic pedido. Un
tipo distinto en su propio topic sigue siendo el error de siempre.

No espera a que el sistema repita un puerto: le dice al hub que el muerto estaba en el puerto del nuevo.
Con los dos núcleos; en C++, test_puerto_reusado de tests/test_red.cpp.

El hub de ahora quita al muerto en cuanto late quien tiene su puerto (TestElHub): los casos del receptor usan uno que no lo
hace, como los de antes de 0.15.0.
"""

import io
import os
import socket
import subprocess
import sys
import threading
import time
import unittest
from contextlib import redirect_stderr
from dataclasses import dataclass
from unittest import mock

from agmen import _backend, pubsub, wire
from agmen import hub as H
from agmen import hubproto as hp
from agmen.msgs import Imagen
from agmen.node import Node, _PureNode
from puertos_prueba import puerto_libre


@dataclass
class Chico(wire.Message):
    SCHEMA = "ChicoPuerto{u32 n}"
    n: int


def imagen(v, lado=128):
    return Imagen(timestamp=0, frame_id="x", width=lado, height=lado, encoding="mono8", step=lado,
                  data=bytes([v]) * (lado * lado))


def hasta(cond, cada=lambda: None, tope=10.0):
    fin = time.monotonic() + tope
    while time.monotonic() < fin:
        cada()
        if cond():
            return True
    return False


class _Base:
    Sub = Pub = None
    HUB_DE_ANTES = True

    def setUp(self):
        self.addr = f"127.0.0.1:{puerto_libre()}"
        self.hub = H.Hub(self.addr, [], log=lambda _t: None, grace_s=0.3)
        self.sale_de = {}               # puerto del socket de control -> el puerto del que el hub cree que salió
        atiende = self.hub.handle
        self.hub.handle = lambda data, addr, now: atiende(data, (addr[0], self.sale_de.get(addr[1], addr[1])), now)
        if self.HUB_DE_ANTES:
            self.hub._retire_previous = lambda _f, _src: set()
        self.stop = threading.Event()
        hilo = threading.Thread(target=self.hub.serve, args=(self.stop,), daemon=True)
        hilo.start()
        self.addCleanup(hilo.join, 3)
        self.addCleanup(self.stop.set)
        parche = mock.patch.dict("os.environ", {"AGMEN_HUB": self.addr})
        parche.start()
        self.addCleanup(parche.stop)
        self.control = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.control.close)

    def abre(self, o):
        self.addCleanup(o.close)
        return o

    def muerto(self, topic, tipo, sub):
        """Registra un Subscriber de `topic` en los puertos de `sub`, que no latirá más: lo que el hub guarda de un
        proceso que terminó sin despedirse, cuando el sistema le da su puerto a `sub`. Como el de verdad, se registró
        desde su puerto; ahora lo tiene `sub`, así que se le dice al hub que el datagrama salió de ahí."""
        self.control.bind(("127.0.0.1", 0))
        self.sale_de[self.control.getsockname()[1]] = sub.port
        linea = hp.encode("sub", id=f"{wire.new_source_id():016x}", node="muerto", pid="1", topic=topic,
                          schema=f"{tipo.SCHEMA_ID:016x}", type=tipo.NAME, port=sub.port, tcp=sub.tcp_port or "")
        self.control.sendto(linea, ("127.0.0.1", int(self.addr.rsplit(":", 1)[1])))
        self.assertTrue(hasta(lambda: any(e.node == "muerto" and e.src == e.addr
                                          for e in list(self.hub.endpoints.values()))))


class _Casos(_Base):
    def test_otro_tipo_no_tumba_al_nodo(self):
        """Lo del CI: el Subscriber de Imagen en el puerto UDP que era de /viejo, de ChicoPuerto."""
        err = io.StringIO()
        with redirect_stderr(err):
            si, pi = self.abre(self.Sub(Imagen, "/nuevo")), self.abre(self.Pub(Imagen, "/nuevo"))
            self.muerto("/viejo", Chico, si)
            pc = self.abre(self.Pub(Chico, "/viejo"))
            n, llegaron = 0, []

            def paso():
                nonlocal n
                pc.publish(Chico(n))
                pi.publish(imagen(7))
                n += 1
                s = si.receive(0.01)                       # sin WireError
                if s is not None:
                    llegaron.append(bytes(s.message.data[:4]))

            self.assertTrue(hasta(lambda: si.rejected > 20 and len(llegaron) > 20, paso))
        self.assertEqual(set(llegaron), {b"\7" * 4})
        self.assertEqual(si.announced.keys(), {Imagen.SCHEMA_ID})      # tampoco sus anuncios
        # Una vez, con los dos topics y la salida para quien publica directo.
        self.assertEqual(err.getvalue().count("llegó un mensaje de otro topic"), 1, err.getvalue())
        self.assertRegex(err.getvalue(), r"'/nuevo': llegó un mensaje de otro topic, '/viejo', de 127\.0\.0\.1:\d+: .*"
                                         r"Publisher\(Tipo, direccion, topic=\"/nuevo\"\).*Publisher<Tipo>\(direccion, \"/nuevo\"\)")

    def test_el_mismo_tipo_no_se_entrega_como_propio(self):
        """El caso callado: los dos topics del mismo tipo."""
        with redirect_stderr(io.StringIO()):
            sub = self.abre(self.Sub(Chico, "/brazo/izq"))
            self.muerto("/brazo/der", Chico, sub)
            ajeno, propio = self.abre(self.Pub(Chico, "/brazo/der")), self.abre(self.Pub(Chico, "/brazo/izq"))
            llegaron = []

            def paso():
                ajeno.publish(Chico(666))
                propio.publish(Chico(1))
                s = sub.receive(0.01)
                if s is not None:
                    llegaron.append(s.message.n)

            self.assertTrue(hasta(lambda: sub.rejected > 20 and len(llegaron) > 20, paso))
        self.assertEqual(set(llegaron), {1})

    def test_grandes_por_tcp_y_memoria_compartida(self):
        """El puerto TCP también se hereda. Los bloques de memoria compartida ajenos se devuelven: a su publicador no se
        le acaban, y lo propio sigue llegando."""
        with redirect_stderr(io.StringIO()):
            sub = self.abre(self.Sub(Imagen, "/cam/izq"))
            self.muerto("/cam/der", Imagen, sub)
            ajeno, propio = self.abre(self.Pub(Imagen, "/cam/der")), self.abre(self.Pub(Imagen, "/cam/izq"))
            llegaron = []

            def paso():
                ajeno.publish(imagen(66))
                propio.publish(imagen(1))
                s = sub.receive(0.01)
                while s is not None:
                    llegaron.append(s.message.data[0])
                    s = sub.receive(0)

            self.assertTrue(hasta(lambda: sub.rejected > 5 and len(llegaron) > 5, paso))
            if _comparte():
                self.assertTrue(hasta(lambda: ajeno.shm_subscribers == 1, paso))
                # Con 8 sin devolver, el publicador dejaría de mandar y `rejected` de subir.
                antes, respaldos = sub.rejected, ajeno.shm_fallbacks
                self.assertTrue(hasta(lambda: sub.rejected > antes + 50, paso))
                self.assertEqual(ajeno.shm_fallbacks, respaldos)
        self.assertEqual(set(llegaron), {1})

    def test_desde_un_node_se_puede_decir_el_topic(self):
        """El aviso pide topic=: Node.publisher() también lo acepta."""
        sub = self.abre(self.Sub(Chico, "/mio"))
        for nodo in {Node, _PureNode}:
            n = nodo("directo")
            self.addCleanup(n.stop)
            pub = self.abre(n.publisher(Chico, f"127.0.0.1:{sub.port}", topic="/mio"))
            self.assertEqual(pub.topic, "/mio")
            llegaron = []
            self.assertTrue(hasta(lambda: llegaron, lambda: (pub.publish(Chico(3)), llegaron.extend(
                [s.message.n for s in [sub.receive(0.05)] if s]))))
        self.assertEqual(sub.rejected, 0)

    def test_el_aviso_una_vez_por_quien_y_topic(self):
        """Con el topic_id si llegó un dato sin su anuncio; con un tope, para que una avalancha no llene la salida."""
        err = io.StringIO()
        with redirect_stderr(err):
            sub = self.abre(self.Sub(Chico, "/mio"))
            n = 300
            for k in range(n):
                for _ in "ab":
                    self.control.sendto(wire.encode(Chico(5), topic=f"/t{k}", source_id=1, seq=0),
                                        ("127.0.0.1", sub.port))
                sub.receive(0)
            self.assertTrue(hasta(lambda: sub.rejected == 2 * n, lambda: sub.receive(0.01)))
        self.assertEqual(err.getvalue().count("llegó un mensaje de otro topic, topic_id "), 256)
        self.assertEqual(err.getvalue().count(f"topic_id {wire.topic_id('/t7'):016x}, de"), 1)

    def test_otro_tipo_en_su_topic_sigue_siendo_error(self):
        sub = self.abre(self.Sub(wire.ImuSample, "/mio"))
        pub = self.abre(self.Pub(Chico, f"127.0.0.1:{sub.port}", topic="/mio"))
        with self.assertRaisesRegex(wire.WireError, "TIPO INCOMPATIBLE.*ChicoPuerto"):
            for n in range(100):
                pub.publish(Chico(n))
                sub.receive(0.05)
        self.assertEqual(sub.rejected, 0)

    def test_sin_topic_y_con_direccion_fija_se_acepta(self):
        """topic_id 0 no dice de quién es; y quien escucha una dirección no pidió ningún topic."""
        for where, topic in (("/mio", ""), ("127.0.0.1:0", "/el/que/sea"), ("127.0.0.1:0", "")):
            with self.subTest(where=where, topic=topic):
                sub = self.abre(self.Sub(Chico, where))
                puerto = sub.port
                s = None
                paquete = wire.encode(Chico(5), topic=topic, source_id=1, seq=0)
                for _ in range(100):
                    self.control.sendto(paquete, ("127.0.0.1", puerto))
                    s = sub.receive(0.05)
                    if s is not None:
                        break
                self.assertEqual(s.message.n, 5)
                self.assertEqual(sub.rejected, 0)

    def test_lo_que_no_es_un_sobre_sigue_siendo_error(self):
        sub = self.abre(self.Sub(Chico, "/mio"))
        bueno = wire.encode(Chico(5), topic="/otro", source_id=1, seq=0)
        for malo in (b"hola", b"X" * 80, b"AGM\0" + bueno[4:], bueno[:40]):
            with self.subTest(malo=malo[:8]), self.assertRaises(wire.WireError):
                self.control.sendto(malo, ("127.0.0.1", sub.port))
                hasta(lambda: False, lambda: sub.receive(0.05), 2)
        self.assertEqual(sub.rejected, 0)


FORK = r"""
import os, sys, time
import agmen
from agmen import pubsub
from test_puerto_reusado import Chico
Sub = getattr(pubsub, sys.argv[1])
a = Sub(Chico, "/f")
listo, w = os.pipe()
pid = os.fork()
yo = a if pid else Sub(Chico, "/f")
if pid == 0:
    os.write(w, b"x")
else:
    os.read(listo, 1)
    pub = agmen.Publisher(Chico, "/f")
    while pub.subscribers < 2:
        pub.publish(Chico(0)); time.sleep(0.02)
n, k, fin = [], 0, time.monotonic() + 3      # varios latidos de los dos
while time.monotonic() < fin:
    if pid and k < 200:
        k += 1
        pub.publish(Chico(k)); time.sleep(0.01)
    s = yo.receive(0.02)
    if s is not None and s.message.n:
        n.append(s.message.n)
if pid == 0:
    os._exit(0 if n == list(range(1, 201)) else 1)
print("hijo", os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1]), "padre", n == list(range(1, 201)), flush=True)
"""


class _ElHub(_Base):
    """El hub quita al muerto en cuanto late quien tiene su puerto, sin esperar EXPIRE_S."""
    HUB_DE_ANTES = False

    def nodos(self):
        return [(e.node, e.topic) for e in list(self.hub.endpoints.values()) if e.kind == "sub"]

    def test_mismo_topic_una_sola_vez(self):
        """Reiniciar el nodo en el mismo puerto: cada mensaje llegaba dos veces."""
        sub, pub = self.abre(self.Sub(Chico, "/m")), self.abre(self.Pub(Chico, "/m"))
        self.assertTrue(hasta(lambda: pub.subscribers == 1, lambda: pub.publish(Chico(0))))
        self.muerto("/m", Chico, sub)                      # todavía sin que `sub` vuelva a latir
        while sub.receive(0.1) is not None:
            pass
        for n in range(1, 101):
            pub.publish(Chico(n))
        llegaron = []
        while (s := sub.receive(0.3)) is not None:
            llegaron.append(s.message.n)
        self.assertEqual(llegaron, list(range(1, 101)))
        self.assertTrue(hasta(lambda: [n == "muerto" for n, _ in self.nodos()] == [False], lambda: sub.receive(0.05),
                              tope=2.5), self.nodos())             # queda solo el vivo, y antes de EXPIRE_S

    def test_otro_topic_deja_de_llegar(self):
        with redirect_stderr(io.StringIO()):
            sub = self.abre(self.Sub(Chico, "/nuevo"))
            self.muerto("/viejo", Chico, sub)
            pub = self.abre(self.Pub(Chico, "/viejo"))
            self.assertTrue(hasta(lambda: self.nodos() and all(t == "/nuevo" for _, t in self.nodos()),
                                  lambda: sub.receive(0.05), tope=2.5), self.nodos())
            self.assertTrue(hasta(lambda: pub.subscribers == 0, lambda: pub.publish(Chico(1)), tope=1.0))

    @unittest.skipUnless(hasattr(os, "fork"), "sin fork")
    def test_fork_padre_e_hijo(self):
        """El hijo cierra lo que heredó y abre lo suyo: al Subscriber vivo del padre no lo quita nadie."""
        r = subprocess.run([sys.executable, "-W", "ignore", "-c", FORK, self.Sub.__name__], capture_output=True, text=True,
                           timeout=60, cwd=os.path.dirname(os.path.abspath(__file__)))
        self.assertEqual(r.stdout.strip(), "hijo 0 padre True", r.stderr)


def _comparte() -> bool:
    from agmen import _shm
    return _shm.enabled()


class TestPuro(_Casos, unittest.TestCase):
    Sub, Pub = pubsub._PureSubscriber, pubsub._PurePublisher

    def test_raw(self):
        """RawSubscriber (el que usa el [[mux]]): solo lo de su topic; con "*", todo."""
        with redirect_stderr(io.StringIO()):
            raw, todo = self.abre(pubsub.RawSubscriber("/mux/a")), self.abre(pubsub.RawSubscriber("*"))
            for topic in ("/mux/b", "/mux/a"):
                for rx in (raw, todo):
                    self.control.sendto(wire.encode(Chico(5), topic=topic, source_id=1, seq=0), ("127.0.0.1", rx.port))
            self.assertEqual(wire.parse(raw.receive_raw(2)[0])[0].topic_id, wire.topic_id("/mux/a"))
            self.assertEqual([wire.parse(todo.receive_raw(2)[0])[0].topic_id for _ in "ab"],
                             [wire.topic_id("/mux/b"), wire.topic_id("/mux/a")])
        self.assertEqual((raw.rejected, todo.rejected), (1, 0))


@unittest.skipUnless(_backend.NATIVE, "sin núcleo de C++ (AGMEN_BACKEND=pure o sin compilar)")
class TestNativo(_Casos, unittest.TestCase):
    Sub, Pub = getattr(pubsub, "_NativeSubscriber", None), getattr(pubsub, "_NativePublisher", None)


@unittest.skipUnless(_backend.NATIVE, "sin núcleo de C++ (AGMEN_BACKEND=pure o sin compilar)")
class TestNativoRecibeDePuro(_Casos, unittest.TestCase):
    Sub, Pub = getattr(pubsub, "_NativeSubscriber", None), pubsub._PurePublisher


class TestElHubPuro(_ElHub, unittest.TestCase):
    Sub, Pub = pubsub._PureSubscriber, pubsub._PurePublisher


@unittest.skipUnless(_backend.NATIVE, "sin núcleo de C++ (AGMEN_BACKEND=pure o sin compilar)")
class TestElHubNativo(_ElHub, unittest.TestCase):
    Sub, Pub = getattr(pubsub, "_NativeSubscriber", None), getattr(pubsub, "_NativePublisher", None)


if __name__ == "__main__":
    unittest.main()
