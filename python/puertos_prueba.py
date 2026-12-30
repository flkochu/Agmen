"""El puerto libre que usan las pruebas y los scripts cuando hay que dar el NÚMERO y no un socket abierto (AGMEN_HUB,
--http, una dirección donde no escucha nadie).

No sirve pedirlo con bind(0), cerrarlo y pasarlo: el sistema da uno de los que reparte a cualquiera, y antes de que lo
abra quien debe lo puede tomar otro socket que pida uno (pasó en el CI: a `agmen run` le quitó el puerto del hub un nodo
del propio robot). Este se elige FUERA de los que reparte el sistema."""

import random
import socket

from agmen.hub import ephemeral_range

_DADOS: set[int] = set()


def puerto_libre(ip: str = "127.0.0.1") -> int:
    """Un puerto de `ip` que nadie usa en UDP ni en TCP. No se repite en este proceso."""
    low, _ = ephemeral_range()          # Linux: de fábrica 32768; Windows y macOS: 49152
    rango = range(12000, low)           # abajo de 12000, los que usan los ejemplos y muchos programas (7390, 8080...)
    if len(rango) < 1000:
        raise RuntimeError(f"este sistema reparte los puertos desde el {low}: no quedan bastantes de 12000 en adelante "
                           f"para las pruebas. En Linux: sysctl -w net.ipv4.ip_local_port_range='32768 60999'")
    for _ in range(200):                # solo para saltar los ocupados
        puerto = random.choice(rango)
        if puerto in _DADOS:
            continue
        try:
            for tipo in (socket.SOCK_DGRAM, socket.SOCK_STREAM):
                with socket.socket(socket.AF_INET, tipo) as s:
                    s.bind((ip, puerto))
        except OSError:
            continue
        _DADOS.add(puerto)
        return puerto
    raise RuntimeError(f"no encontré un puerto libre en {ip} entre {rango.start} y {rango.stop - 1}")
