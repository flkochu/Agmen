"""Junta los ejemplos de C++ de los marcos, tal como se leen en <agmen/frames.hpp> y en el RFC 0013 §5.4, en un programa que
CMake compila (tests, ejemplos_marcos): un ejemplo que no compila es un error de la compilación.

    python tests/ejemplos_marcos.py include/agmen/frames.hpp docs/rfc/0013-….md salida.cpp
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

# Lo que los ejemplos dan por hecho: los tipos y las variables del que lee.
ANTES = """// Lo escribe tests/ejemplos_marcos.py
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

{includes}

using namespace std::chrono_literals;
using M = agmen::msgs::Pose;
using Lidar = agmen::msgs::Odometry;
static std::vector<agmen::msgs::Vector3> puntos(const Lidar& m) {{ return {{m.pose.position}}; }}

int main() {{
    [[maybe_unused]] const std::int64_t t = 1, t1 = 1, t2 = 2;
{header}
}}

void rfc(agmen::Node& node, agmen::Frames& frames, const std::string& topic, std::int64_t t);
void rfc(agmen::Node& node, agmen::Frames& frames, const std::string& topic, std::int64_t t) {{
    const agmen::Group grupo = node.group("ia");
    const auto fn = [](const agmen::Sample<M>&, const agmen::FrameResult&) {{}};
{rfc}
}}
"""


def main(header: str, rfc: str, out: str) -> None:
    comment = Path(header).read_text(encoding="utf-8").split("#pragma once")[0]
    example = re.search(r"(?:^//(?:   .*)?\n)+", comment, re.M).group()          # hasta donde sigue el texto
    code = [line[5:] for line in example.splitlines()]
    includes = [x for x in code if x.startswith("#include")]
    section = Path(rfc).read_text(encoding="utf-8").split("**En C++ (`<agmen/frames.hpp>`).**")[1].split("**Para después.**")[0]
    calls = re.findall(r"`(frames\.\w+(?:<\w+>)?\(.+?\))`", section)
    if not includes or len(code) < 10 or len(calls) < 2:
        raise SystemExit("ejemplos_marcos: no encuentro los ejemplos. ¿Cambió cómo están escritos?")
    Path(out).write_text(ANTES.format(includes="\n".join(includes), header="\n".join("    " + x for x in code if x not in includes),
                                      rfc="\n".join(f"    (void)({x});" for x in calls)), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main(*sys.argv[1:])
