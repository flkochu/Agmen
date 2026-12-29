"""Los árboles de marcos que llegan por /frames, buenos y malos: tests/vectors/marcos_arbol.json, que comparten Python, C++ y
JavaScript (python/test_panel_js.py). Aquí, `agmen.frames_tree.checked_tree`; el formato está en generar_marcos_arbol.py."""

from __future__ import annotations

import importlib.util
import json
import unittest
from pathlib import Path

from agmen import frames_tree, msgs

VECTORS = Path(__file__).resolve().parent.parent / "tests" / "vectors"


def generador():
    spec = importlib.util.spec_from_file_location("generar_marcos_arbol", VECTORS / "generar_marcos_arbol.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestVectoresDelArbol(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = generador()
        cls.texto = (VECTORS / "marcos_arbol.json").read_text(encoding="utf-8")
        cls.casos = json.loads(cls.texto)["casos"]

    def test_al_dia(self):
        self.assertEqual(self.texto, self.g.texto(), "corre: python tests/vectors/generar_marcos_arbol.py")
        self.assertGreater(len(self.casos), 50)

    def test_lo_que_dice_el_archivo(self):
        """Lo mismo, leyendo solo el archivo: el mensaje, y también sus bytes."""
        numeros = self.g.numeros
        self.g.numeros = lambda v: numeros([{"inf": self.g.INF, "-inf": -self.g.INF}.get(x, x) for x in v])
        self.addCleanup(setattr, self.g, "numeros", numeros)
        for caso in self.casos:
            with self.subTest(caso["nombre"]):
                quiere = {k: v for k, v in caso.items() if k not in ("nombre", "tree", "veces")}
                self.assertEqual(self.g.respuesta(caso["tree"], caso.get("veces")), quiere)
                m = self.g.mensaje(caso["tree"], caso.get("veces"))
                try:
                    bueno, problemas = frames_tree.checked_tree(bytes(m.encode_payload()))
                except frames_tree.BadTree as e:
                    if "error" in quiere:
                        self.assertEqual(str(e), quiere["error"])
                    else:                                    # un kind que no existe: Python ni lo lee
                        self.assertIn("en esta versión de Agmen", " ".join(quiere["problems"]))
                    continue
                self.assertEqual(problemas, quiere["problems"])
                self.assertEqual([f.name for f in bueno.frames], quiere["frames"])
                suyos = {f.name: f for f in m.frames}        # un marco que queda no cambia
                self.assertEqual(bytes(msgs.FrameTree(frames=bueno.frames).encode_payload()),
                                 bytes(msgs.FrameTree(frames=[suyos[f.name] for f in bueno.frames]).encode_payload()))


if __name__ == "__main__":
    unittest.main()
