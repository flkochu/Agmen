// operator new que cuenta, para las pruebas que miden si algo reserva memoria. En su propio archivo: junto al código que lo
// usa, GCC lo mete en línea y avisa de un free() que no cuadra con su new (-Wmismatched-new-delete), sin razón.
#include <cstddef>
#include <cstdlib>
#include <new>

namespace {
thread_local std::size_t t_allocations = 0;
}

/// Cuántas veces reservó memoria este hilo.
std::size_t allocations_here() noexcept;
std::size_t allocations_here() noexcept { return t_allocations; }

void* operator new(std::size_t size) {
    ++t_allocations;
    if (void* p = std::malloc(size == 0 ? 1 : size)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
