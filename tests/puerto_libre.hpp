// El puerto libre que usan las pruebas cuando hay que dar el NÚMERO y no un socket abierto (lo mismo que
// python/puertos_prueba.py). Si basta con "un puerto", pide el 0 y lee cuál tocó (local_port()).
//
// Está FUERA de los que el sistema reparte a quien no pide uno (Linux: de fábrica desde el 32768; Windows y
// macOS: desde el 49152). Uno de esos, fijo o pedido con el 0 y cerrado, lo puede tener cualquier otro
// programa: test_node usaba del 47811 al 47817 y a veces terminaba con "Address already in use". Tampoco
// sirve uno fijo de abajo: dos ctest a la vez lo piden los dos.
#pragma once

#include <agmen/net.hpp>

#include <fstream>
#include <random>
#include <set>
#include <stdexcept>
#include <string>

inline int puerto_libre() {
    int tope = 32768;
#ifdef __linux__
    if (std::ifstream f("/proc/sys/net/ipv4/ip_local_port_range"); f) f >> tope;
#endif
    if (tope < 13000) throw std::runtime_error("el sistema reparte casi todos los puertos: no hay para la prueba");
    static std::mt19937 azar{std::random_device{}()};
    static std::set<int> dados;
    std::uniform_int_distribution<int> uno(12000, tope - 1);
    for (int i = 0; i < 200; ++i) {   // solo para saltar los ocupados
        const int puerto = uno(azar);
        const std::string donde = "127.0.0.1:" + std::to_string(puerto);
        try {
            const auto udp = agmen::net::UdpSocket::bind(donde);
            const auto tcp = agmen::net::TcpListener::bind(donde);
        } catch (const agmen::net::NetError&) {
            continue;
        }
        if (dados.insert(puerto).second) return puerto;
    }
    throw std::runtime_error("no encontré un puerto libre para la prueba");
}
