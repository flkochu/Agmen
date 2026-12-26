// <agmen/gains.hpp> se basta solo: esta unidad de traducción no incluye nada más. Además es la segunda que lo
// incluye en test_gains: si algo del header no fuera inline, el programa no enlazaría.
#include <agmen/gains.hpp>

agmen::JointGains<2> gains_solo(std::string_view topic) { return agmen::joint_gains<2>(topic, 1.5, {0.25, 0.5}); }
