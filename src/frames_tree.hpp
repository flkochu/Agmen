// frames_tree.hpp — un /frames que llegó, revisado (interno). Es checked_tree de python/agmen/frames_tree.py, con las
// mismas reglas y los mismos textos (tests/vectors/marcos_arbol.json).
#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "agmen/msgs.hpp"

namespace agmen::frames {

inline constexpr std::size_t kListMax = 2000;           // marcos, grupos o topics de un árbol, como mucho (§5.2); y marcos de /tf
inline constexpr std::size_t kTfBytesMax = 1 << 20;     // un mensaje de /tf, como mucho (igual que en el puente de Foxglove)

/// Un /frames que no se puede usar entero: no se puede leer (o es de otra versión de Agmen: trae un kind o un
/// joint_type que no existe), o es demasiado grande. Sigue valiendo el anterior.
class BadTree : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

struct CheckedTree {
    msgs::FrameTree tree;                // solo lo que sirve; `version` es la que llegó
    std::vector<std::string> problems;   // qué quedó fuera y por qué, una frase por causa
};

/// Lo que queda se puede usar sin más revisión: nombres únicos, todo marco llega a una raíz, topics que son topics (y
/// nunca una dirección), rotaciones que miden 1, ejes que no son cero, y un topic trae poses o articulaciones, no las dos.
[[nodiscard]] CheckedTree checked_tree(wire::ByteView payload);
[[nodiscard]] CheckedTree checked_tree(msgs::FrameTree received);

/// ¿Son el mismo árbol? No cuentan el robot, el perfil, ni el orden de las listas; los números, a 9 decimales la posición
/// y a 6 el giro y el eje (el último bit de un seno cambia de una computadora a otra).
[[nodiscard]] bool same_tree(const msgs::FrameTree& a, const msgs::FrameTree& b);

/// Por qué un texto no es un topic tuyo: no lo es, o es de Agmen; "" si lo es.
[[nodiscard]] std::string topic_problem(const std::string& topic);

}  // namespace agmen::frames
