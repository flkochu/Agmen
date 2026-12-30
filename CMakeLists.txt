cmake_minimum_required(VERSION 3.20)

# La versión vive en un solo lugar: el archivo VERSION (ver docs/VERSIONES.md).
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" AGMEN_VERSION LIMIT_COUNT 1)
# Si cambia VERSION, CMake se vuelve a configurar solo (y agmen::kVersion se actualiza).
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")

project(agmen
    VERSION ${AGMEN_VERSION}
    DESCRIPTION "Agmen: el sistema nervioso para robótica, IA e IoT"
    LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Opciones
# ---------------------------------------------------------------------------
# Ejemplos y pruebas solo por defecto cuando Agmen es el proyecto principal
# (no cuando alguien lo incluye con add_subdirectory en su propio robot).
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(AGMEN_TOP_LEVEL ON)
else()
    set(AGMEN_TOP_LEVEL OFF)
endif()
# pip install (scikit-build-core define SKBUILD): solo el módulo de Python.
if(SKBUILD)
    set(AGMEN_DEV_DEFAULT OFF)
else()
    set(AGMEN_DEV_DEFAULT ${AGMEN_TOP_LEVEL})
endif()
option(AGMEN_BUILD_EXAMPLES "Compilar los ejemplos y el tutorial" ${AGMEN_DEV_DEFAULT})
option(AGMEN_BUILD_TESTS    "Compilar las pruebas"                ${AGMEN_DEV_DEFAULT})
option(AGMEN_PYTHON         "Compilar agmen._core, el núcleo de C++ para Python (necesita nanobind)" ${AGMEN_TOP_LEVEL})
option(AGMEN_WERROR         "Tratar las advertencias como errores (CI)" OFF)
option(AGMEN_SANITIZE       "Activar AddressSanitizer + UBSan (solo GCC/Clang)" OFF)
option(AGMEN_TSAN           "Activar ThreadSanitizer, para buscar carreras entre hilos (solo GCC/Clang; excluye AGMEN_SANITIZE)" OFF)
option(AGMEN_FUZZ           "Compilar los fuzzers de libFuzzer con ASan + UBSan (tests/fuzz; solo Clang)" OFF)

if(AGMEN_TSAN AND (AGMEN_SANITIZE OR AGMEN_FUZZ))
    message(FATAL_ERROR "AGMEN_TSAN no se combina con AGMEN_SANITIZE ni con AGMEN_FUZZ: son sanitizadores distintos, compila cada uno en su carpeta")
endif()
if(AGMEN_TSAN AND MSVC)
    message(FATAL_ERROR "AGMEN_TSAN es solo para GCC/Clang")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Tipo de compilación" FORCE)
endif()

# Fuzzing (tests/fuzz/README.md): todo el código, núcleo incluido, con la
# cobertura de libFuzzer, ASan y UBSan (un comportamiento indefinido detiene
# el fuzzer en vez de solo avisar).
if(AGMEN_FUZZ)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        message(FATAL_ERROR "AGMEN_FUZZ necesita Clang (libFuzzer): -DCMAKE_CXX_COMPILER=clang++")
    endif()
    add_compile_options(-fsanitize=fuzzer-no-link,address,undefined -fno-sanitize-recover=undefined
                        -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=address,undefined)
endif()

# Todos los ejecutables en build/bin, también con Visual Studio (multi-config).
if(AGMEN_TOP_LEVEL)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
    foreach(cfg Debug Release RelWithDebInfo MinSizeRel)
        string(TOUPPER ${cfg} CFG)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CFG} ${CMAKE_BINARY_DIR}/bin)
    endforeach()
endif()

# ---------------------------------------------------------------------------
# Advertencias: el compilador es nuestro primer revisor de código.
# ---------------------------------------------------------------------------
function(agmen_set_warnings target)
    if(MSVC)
        # /utf-8: el código fuente tiene acentos.
        target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8)
        if(AGMEN_WERROR)
            target_compile_options(${target} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion)
        if(AGMEN_WERROR)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
        if(AGMEN_SANITIZE)
            target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target} PRIVATE -fsanitize=address,undefined)
        endif()
        if(AGMEN_TSAN)
            # -O1 -g: las pilas de ThreadSanitizer con archivo:línea. No se mezcla con ASan.
            target_compile_options(${target} PRIVATE -fsanitize=thread -fno-omit-frame-pointer -g -O1)
            # GCC avisa (-Wtsan) de los atomic_thread_fence del núcleo (la memoria compartida), que TSan no
            # modela: el aviso se queda, pero con AGMEN_WERROR no tumba el build. Esas rutas quedan SIN
            # cubrir por TSan (no ve el orden que dan los fence: ni avisa bien ni avisa de más ahí); las
            # cubren las pruebas de memoria compartida y la revisión, no este build.
            # Con -O1 + -fsanitize=thread, GCC 13 da un -Wmaybe-uninitialized falso con std::optional
            # (examples/nivel0/common.hpp: SeqTracker::expected_), que con -O2/-O3 no da: también queda
            # como aviso, sin tumbar el build con AGMEN_WERROR (los builds normales siguen con -Werror).
            if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
                target_compile_options(${target} PRIVATE -Wno-error=tsan -Wno-error=maybe-uninitialized)
            endif()
            target_link_options(${target} PRIVATE -fsanitize=thread)
        endif()
    endif()
endfunction()

# ---------------------------------------------------------------------------
# Núcleo: agmen::core
# ---------------------------------------------------------------------------
add_library(agmen_core
    src/wire.cpp
    src/net.cpp
    src/platform.cpp
    src/hubproto.cpp
    src/clock.cpp
    src/node.cpp
    src/arrow.cpp
    src/layout.cpp
    src/log.cpp
    src/pubsub.cpp
    src/shm.cpp)
add_library(agmen::core ALIAS agmen_core)
# El módulo de Python (agmen._core) es una biblioteca compartida: el núcleo
# tiene que poder ir dentro de ella.
set_target_properties(agmen_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# agmen/version.hpp se genera desde VERSION.
configure_file(include/agmen/version.hpp.in ${CMAKE_CURRENT_BINARY_DIR}/generated/agmen/version.hpp @ONLY)

target_include_directories(agmen_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/generated>
    $<INSTALL_INTERFACE:include>)
target_compile_features(agmen_core PUBLIC cxx_std_20)
agmen_set_warnings(agmen_core)

if(WIN32)
    # Windows 10+; ws2_32 = sockets, winmm = timeBeginPeriod.
    target_compile_definitions(agmen_core PUBLIC _WIN32_WINNT=0x0A00 WIN32_LEAN_AND_MEAN NOMINMAX)
    target_link_libraries(agmen_core PUBLIC ws2_32 winmm)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # shm_open (memoria compartida, RFC 0009) vive en librt antes de glibc 2.34
    # (las wheels manylinux_2_28 se compilan con glibc 2.28).
    target_link_libraries(agmen_core PUBLIC rt)
endif()

# ---------------------------------------------------------------------------
# Los marcos de referencia: agmen::frames (RFC 0013 §3.8)
# ---------------------------------------------------------------------------
# Aparte del núcleo (D12): quien no consulta marcos no la enlaza. La wheel de Python no la lleva: allá es
# agmen.frames, en Python.
if(NOT SKBUILD)
    add_library(agmen_frames
        src/frames.cpp
        src/frames_buffer.cpp
        src/frames_math.cpp
        src/frames_text.cpp
        src/frames_tree.cpp)
    add_library(agmen::frames ALIAS agmen_frames)
    target_link_libraries(agmen_frames PUBLIC agmen_core)
    set_target_properties(agmen_frames PROPERTIES POSITION_INDEPENDENT_CODE ON)
    agmen_set_warnings(agmen_frames)
endif()

# Mensajes en archivos .agmen → código de C++ (RFC 0005): agmen_add_messages().
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/AgmenMessages.cmake)

# ---------------------------------------------------------------------------
# agmen._core: el núcleo de C++ para Python (RFC 0007)
# ---------------------------------------------------------------------------
# En el repositorio se compila junto con todo lo demás y queda en python/agmen/,
# así `python -m unittest discover -s python` ya usa el núcleo de C++. Con
# `pip install` lo compila scikit-build-core y va dentro de la wheel.
if(AGMEN_FUZZ AND NOT SKBUILD)
    # Un módulo con ASan no se puede cargar en un Python normal.
    message(STATUS "agmen._core: no (AGMEN_FUZZ)")
elseif(AGMEN_PYTHON OR SKBUILD)
    find_package(Python 3.11 COMPONENTS Interpreter Development.Module
                 OPTIONAL_COMPONENTS Development.SABIModule)
    if(Python_FOUND)
        execute_process(COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
                        OUTPUT_VARIABLE AGMEN_NANOBIND_DIR OUTPUT_STRIP_TRAILING_WHITESPACE
                        RESULT_VARIABLE AGMEN_NANOBIND_RC ERROR_QUIET)
        if(AGMEN_NANOBIND_RC EQUAL 0)
            list(APPEND CMAKE_PREFIX_PATH "${AGMEN_NANOBIND_DIR}")
            find_package(nanobind CONFIG)
        endif()
    endif()
    if(nanobind_FOUND)
        nanobind_add_module(agmen_python STABLE_ABI NB_STATIC python/src/core.cpp)
        set_target_properties(agmen_python PROPERTIES OUTPUT_NAME _core)
        target_link_libraries(agmen_python PRIVATE agmen_core)
        # Las advertencias son para nuestro código, no para las de nanobind.
        target_include_directories(agmen_python SYSTEM PRIVATE ${NB_DIR}/include ${Python_INCLUDE_DIRS})
        if(MSVC)
            target_compile_options(agmen_python PRIVATE /W4 /permissive- /utf-8)
        else()
            agmen_set_warnings(agmen_python)
        endif()
        if(SKBUILD)
            install(TARGETS agmen_python LIBRARY DESTINATION agmen)
        elseif(AGMEN_TSAN)
            # Con ThreadSanitizer el _core NO se deja en python/agmen (taparía al normal): sale en
            # <build>/python_tsan/agmen/, junto a enlaces al resto del paquete. Se usa con
            #   PYTHONPATH=<build>/python_tsan LD_PRELOAD=$(gcc -print-file-name=libtsan.so) python ...
            set(AGMEN_TSAN_PKG ${CMAKE_BINARY_DIR}/python_tsan/agmen)
            file(MAKE_DIRECTORY ${AGMEN_TSAN_PKG})
            file(GLOB AGMEN_PKG_FILES ${CMAKE_CURRENT_SOURCE_DIR}/python/agmen/*)
            foreach(f ${AGMEN_PKG_FILES})
                get_filename_component(fname ${f} NAME)
                if(NOT fname MATCHES "^_core" AND NOT fname STREQUAL "__pycache__")
                    file(CREATE_LINK ${f} ${AGMEN_TSAN_PKG}/${fname} SYMBOLIC)
                endif()
            endforeach()
            set_target_properties(agmen_python PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${AGMEN_TSAN_PKG})
            foreach(cfg Debug Release RelWithDebInfo MinSizeRel)
                string(TOUPPER ${cfg} CFG)
                set_target_properties(agmen_python PROPERTIES LIBRARY_OUTPUT_DIRECTORY_${CFG} ${AGMEN_TSAN_PKG})
            endforeach()
        else()
            set_target_properties(agmen_python PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python/agmen)
            foreach(cfg Debug Release RelWithDebInfo MinSizeRel)
                string(TOUPPER ${cfg} CFG)
                set_target_properties(agmen_python PROPERTIES
                    LIBRARY_OUTPUT_DIRECTORY_${CFG} ${CMAKE_CURRENT_SOURCE_DIR}/python/agmen)
            endforeach()
        endif()
        message(STATUS "agmen._core (Python ${Python_VERSION}, nanobind ${nanobind_VERSION}): sí")
    elseif(SKBUILD)
        message(FATAL_ERROR "pip install necesita nanobind para compilar agmen._core")
    else()
        message(STATUS "agmen._core: no (falta nanobind: pip install nanobind). Python usará la versión pura.")
    endif()
endif()

# ---------------------------------------------------------------------------
# Ejemplos y pruebas
# ---------------------------------------------------------------------------
if(AGMEN_BUILD_EXAMPLES)
    foreach(name publisher subscriber)
        add_executable(${name} examples/nivel0/${name}.cpp)
        target_link_libraries(${name} PRIVATE agmen::core)
        agmen_set_warnings(${name})
    endforeach()
    # Código del tutorial (docs/tutorial). Se compila y se prueba en el CI.
    # motor_command.hpp sale de motor_command.agmen (capítulo 11).
    agmen_add_messages(tutorial_msgs examples/tutorial/motor_command.agmen)
    foreach(name motor controlador)
        add_executable(tutorial_${name} examples/tutorial/${name}.cpp)
        target_link_libraries(tutorial_${name} PRIVATE tutorial_msgs)
        agmen_set_warnings(tutorial_${name})
    endforeach()
    # Un nodo, dos ritmos (capítulo 12, RFC 0006; scripts/paralelo_check.py).
    add_executable(doble_ritmo examples/nodos/doble_ritmo.cpp)
    target_link_libraries(doble_ritmo PRIVATE tutorial_msgs)
    agmen_set_warnings(doble_ritmo)
    # Los mensajes de un perro robot de 12 servos (capítulo 11, scripts/gen_smoke.py).
    agmen_add_messages(arca9_msgs examples/mensajes/arca9.agmen)
    add_executable(arca9_eco examples/mensajes/arca9_eco.cpp)
    target_link_libraries(arca9_eco PRIVATE arca9_msgs)
    agmen_set_warnings(arca9_eco)
    # Una cámara en C++ (capítulo 14, RFC 0008): Imagen viene con Agmen (<agmen/msgs.hpp>).
    add_executable(vision_contador examples/vision/contador.cpp)
    target_link_libraries(vision_contador PRIVATE agmen::core)
    agmen_set_warnings(vision_contador)
endif()

if(AGMEN_BUILD_TESTS)
    enable_testing()
    add_executable(test_wire tests/test_wire.cpp)
    target_link_libraries(test_wire PRIVATE agmen::core)
    # Los mismos vectores de prueba que revisa Python (python/test_vectores.py).
    target_compile_definitions(test_wire PRIVATE
        AGMEN_VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/v1.txt")
    agmen_set_warnings(test_wire)
    add_test(NAME wire COMMAND test_wire)

    # Esquemas en tiempo de ejecución (RFC 0007) contra los vectores.
    add_executable(test_layout tests/test_layout.cpp)
    target_link_libraries(test_layout PRIVATE agmen::core)
    target_compile_definitions(test_layout PRIVATE
        AGMEN_VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/v1.txt")
    agmen_set_warnings(test_layout)
    add_test(NAME layout COMMAND test_layout)

    add_executable(test_arrow tests/test_arrow.cpp)
    target_link_libraries(test_arrow PRIVATE agmen::core)
    target_compile_definitions(test_arrow PRIVATE
        AGMEN_VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/v1.txt")
    agmen_set_warnings(test_arrow)
    add_test(NAME arrow COMMAND test_arrow)

    add_executable(test_tcp tests/test_tcp.cpp)
    target_link_libraries(test_tcp PRIVATE agmen::core)
    agmen_set_warnings(test_tcp)
    add_test(NAME tcp COMMAND test_tcp)

    # Los nodos en modo red: escuchan en la red cuando su hub lo dice (RFC 0011 §2 y §3).
    add_executable(test_red tests/test_red.cpp)
    target_link_libraries(test_red PRIVATE agmen::core)
    agmen_set_warnings(test_red)
    add_test(NAME red COMMAND test_red)

    # Memoria compartida para los mensajes grandes (RFC 0009).
    add_executable(test_shm tests/test_shm.cpp)
    target_link_libraries(test_shm PRIVATE agmen::core)
    agmen_set_warnings(test_shm)
    add_test(NAME shm COMMAND test_shm)

    # platform::env: el entorno siempre en UTF-8 (en Windows se lee en ancho).
    add_executable(test_platform tests/test_platform.cpp)
    target_link_libraries(test_platform PRIVATE agmen::core)
    agmen_set_warnings(test_platform)
    add_test(NAME platform COMMAND test_platform)

    # log::write: cada aviso, entero en una sola escritura.
    add_executable(test_log tests/test_log.cpp)
    target_link_libraries(test_log PRIVATE agmen::core)
    agmen_set_warnings(test_log)
    add_test(NAME log COMMAND test_log)

    # Node y el reloj de Agmen (RFC 0006).
    add_executable(test_node tests/test_node.cpp)
    target_link_libraries(test_node PRIVATE agmen::core)
    agmen_set_warnings(test_node)
    add_test(NAME node COMMAND test_node)

    # Ctrl+C y SIGTERM: la segunda señal solo mata al nodo 1 s después de la primera (con procesos de verdad).
    add_executable(test_senales tests/test_senales.cpp)
    target_link_libraries(test_senales PRIVATE agmen::core)
    agmen_set_warnings(test_senales)
    add_test(NAME senales COMMAND test_senales)

    # Los objetos del núcleo desde varios hilos a la vez (PR "hilos"). Con -DAGMEN_TSAN=ON, ThreadSanitizer
    # dice además si hay carreras de datos.
    add_executable(test_hilos tests/test_hilos.cpp)
    target_link_libraries(test_hilos PRIVATE agmen::core)
    agmen_set_warnings(test_hilos)
    add_test(NAME hilos COMMAND test_hilos)

    # El C++ que genera agmen gen pone los mismos bytes que los vectores.
    agmen_add_messages(vectores_msgs tests/vectors/v1.agmen)
    add_executable(test_gen tests/test_gen.cpp)
    target_link_libraries(test_gen PRIVATE vectores_msgs)
    target_compile_definitions(test_gen PRIVATE
        AGMEN_VECTORS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/v1.txt")
    agmen_set_warnings(test_gen)
    add_test(NAME gen COMMAND test_gen)

    # Los mensajes estándar chicos de <agmen/msgs.hpp> (RFC 0013) contra sus
    # vectores, los mismos que revisan Python y JavaScript; y `= nan` en .agmen.
    agmen_add_messages(valores_nan_msgs tests/valores_nan.agmen)
    add_executable(test_msgs tests/test_msgs.cpp)
    target_link_libraries(test_msgs PRIVATE valores_nan_msgs)
    target_compile_definitions(test_msgs PRIVATE
        AGMEN_ESTANDAR_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/estandar.txt")
    agmen_set_warnings(test_msgs)
    add_test(NAME msgs COMMAND test_msgs)

    # Los mensajes estándar grandes (RFC 0013 §3.5) contra sus vectores, los mismos que revisan Python y
    # JavaScript; tensores sin llenar; y agmen::msgs::check() de <agmen/trajectory.hpp>, también con -ffast-math.
    agmen_add_messages(grandes_usuario_msgs tests/grandes_usuario.agmen)
    add_executable(test_grandes tests/test_grandes.cpp)
    target_link_libraries(test_grandes PRIVATE grandes_usuario_msgs)
    target_compile_definitions(test_grandes PRIVATE
        AGMEN_GRANDES_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/grandes.txt")
    agmen_set_warnings(test_grandes)
    add_test(NAME grandes COMMAND test_grandes)

    add_executable(test_trajectory_fast tests/test_trajectory_fast.cpp)
    target_link_libraries(test_trajectory_fast PRIVATE agmen::core)
    agmen_set_warnings(test_trajectory_fast)
    if(MSVC)
        target_compile_options(test_trajectory_fast PRIVATE /fp:fast)
    else()
        target_compile_options(test_trajectory_fast PRIVATE -O2 -ffast-math)
        target_link_options(test_trajectory_fast PRIVATE -ffast-math)
    endif()
    add_test(NAME trajectory_fast COMMAND test_trajectory_fast)

    # Pruebas de cazador del bloque 1 del RFC 0013: los headers se bastan solos, un .agmen de usuario
    # que importa agmen/msgs.agmen, y el compañero de C++ de scripts/estandar_smoke.py.
    add_executable(test_geometry_solo tests/test_geometry_solo.cpp tests/test_geometry_solo2.cpp)
    target_link_libraries(test_geometry_solo PRIVATE agmen::core)
    agmen_set_warnings(test_geometry_solo)
    add_test(NAME geometry_solo COMMAND test_geometry_solo)

    agmen_add_messages(usuario_msgs tests/usuario_msgs.agmen)
    add_executable(test_estandar_usuario tests/test_estandar_usuario.cpp)
    target_link_libraries(test_estandar_usuario PRIVATE usuario_msgs)
    agmen_set_warnings(test_estandar_usuario)
    add_test(NAME estandar_usuario COMMAND test_estandar_usuario)

    add_executable(estandar_peer tests/estandar_peer.cpp)
    target_link_libraries(estandar_peer PRIVATE agmen::core)
    agmen_set_warnings(estandar_peer)

    # JointState<N> y JointCommand<N> de <agmen/joints.hpp> (RFC 0013 §3.4, D5 = f): contra sus vectores
    # (los mismos de Python y JavaScript), contra el mismo tipo escrito en un .agmen normal, código general
    # sobre N y el header solo en otra unidad de traducción; y el compañero de C++ de scripts/estandar_smoke.py.
    agmen_add_messages(joints_usuario_msgs tests/joints_usuario.agmen)
    add_executable(test_joints tests/test_joints.cpp tests/test_joints_solo.cpp)
    target_link_libraries(test_joints PRIVATE joints_usuario_msgs)
    target_compile_definitions(test_joints PRIVATE
        AGMEN_JOINTS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/joints.txt")
    agmen_set_warnings(test_joints)
    add_test(NAME joints COMMAND test_joints)

    # Las ganancias de [[joints]] para quien aplica el comando (RFC 0013 §5.1, B2): contra los mismos casos que
    # Python (python/test_ganancias.py), con <agmen/gains.hpp> en dos unidades de traducción.
    add_executable(test_gains tests/test_gains.cpp tests/test_gains_solo.cpp)
    target_link_libraries(test_gains PRIVATE agmen::core)
    target_compile_definitions(test_gains PRIVATE
        AGMEN_GAINS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/ganancias.txt")
    agmen_set_warnings(test_gains)
    add_test(NAME gains COMMAND test_gains)

    # <agmen/gains.hpp> compilado como lo haría un driver con -ffast-math: un NaN no debe llegar al motor.
    add_executable(test_gains_fast tests/test_gains_fast.cpp)
    target_link_libraries(test_gains_fast PRIVATE agmen::core)
    agmen_set_warnings(test_gains_fast)
    if(MSVC)
        target_compile_options(test_gains_fast PRIVATE /fp:fast)
    else()
        # -O2 también en Debug: sin optimizar, el compilador no aprovecha lo que supone -ffast-math.
        target_compile_options(test_gains_fast PRIVATE -O2 -ffast-math)
        target_link_options(test_gains_fast PRIVATE -ffast-math)
    endif()
    add_test(NAME gains_fast COMMAND test_gains_fast)

    # Los nombres de las articulaciones declarados al hub desde C++ (RFC 0013 §3.4, D6 = d).
    add_executable(test_nombres tests/test_nombres.cpp)
    target_link_libraries(test_nombres PRIVATE agmen::core)
    agmen_set_warnings(test_nombres)
    add_test(NAME nombres COMMAND test_nombres)

    add_executable(joints_peer tests/joints_peer.cpp)
    target_link_libraries(joints_peer PRIVATE agmen::core)
    agmen_set_warnings(joints_peer)

    # Los marcos (RFC 0013 §3.8): las cuentas y el historial contra los mismos casos que Python
    # (python/test_frames_consulta.py), y agmen::Frames con un nodo, por la red y desde varios hilos.
    add_executable(test_frames tests/test_frames.cpp)
    target_link_libraries(test_frames PRIVATE agmen::frames)
    target_include_directories(test_frames PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)   # sus partes internas
    target_compile_definitions(test_frames PRIVATE
        AGMEN_MARCOS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/marcos_consulta.json"
        AGMEN_ARBOL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors/marcos_arbol.json")
    agmen_set_warnings(test_frames)
    add_test(NAME frames COMMAND test_frames)
    add_executable(test_frames_vivo tests/test_frames_vivo.cpp tests/cuenta_memoria.cpp)
    target_link_libraries(test_frames_vivo PRIVATE agmen::frames)
    target_include_directories(test_frames_vivo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    agmen_set_warnings(test_frames_vivo)
    add_test(NAME frames_vivo COMMAND test_frames_vivo)
    # Destruir Frames desde su propio hilo: el programa dice qué pasó y termina.
    add_test(NAME frames_en_su_hilo COMMAND test_frames_vivo destruir_en_su_hilo)
    set_tests_properties(frames_en_su_hilo PROPERTIES
        PASS_REGULAR_EXPRESSION "destruiste Frames en su propio hilo .*usa close" FAIL_REGULAR_EXPRESSION "terminate called;FALLA")

    # Los ejemplos del encabezado y del RFC 0013 §5.4, tal cual: solo se compilan.
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    set(ejemplos_de ${CMAKE_CURRENT_SOURCE_DIR}/include/agmen/frames.hpp
                    ${CMAKE_CURRENT_SOURCE_DIR}/docs/rfc/0013-mensajes-estandar-y-marcos.md)
    add_custom_command(
        OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/generated/ejemplos_marcos.cpp
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/ejemplos_marcos.py ${ejemplos_de}
                ${CMAKE_CURRENT_BINARY_DIR}/generated/ejemplos_marcos.cpp
        DEPENDS tests/ejemplos_marcos.py ${ejemplos_de}
        VERBATIM)
    add_executable(ejemplos_marcos ${CMAKE_CURRENT_BINARY_DIR}/generated/ejemplos_marcos.cpp)
    target_link_libraries(ejemplos_marcos PRIVATE agmen::frames)
    agmen_set_warnings(ejemplos_marcos)

    # El compañero de C++ de scripts/marcos_interop.py (no es una prueba por sí solo).
    add_executable(marcos_peer tests/marcos_peer.cpp)
    target_link_libraries(marcos_peer PRIVATE agmen::frames)
    agmen_set_warnings(marcos_peer)

    # Fuzzers (tests/fuzz). Las entradas que alguna vez rompieron el
    # decodificador (tests/fuzz/regresiones/) se vuelven a correr con cualquier
    # compilador; con AGMEN_FUZZ=ON (Clang) además salen los fuzzers de libFuzzer.
    foreach(name wire layout arrow)
        add_executable(replay_${name} tests/fuzz/fuzz_${name}.cpp tests/fuzz/replay.cpp)
        target_link_libraries(replay_${name} PRIVATE agmen::core)
        agmen_set_warnings(replay_${name})
        add_test(NAME fuzz_regresiones_${name}
                 COMMAND replay_${name} ${CMAKE_CURRENT_SOURCE_DIR}/tests/fuzz/regresiones/${name})
        if(AGMEN_FUZZ)
            add_executable(fuzz_${name} tests/fuzz/fuzz_${name}.cpp)
            target_link_libraries(fuzz_${name} PRIVATE agmen::core)
            target_link_options(fuzz_${name} PRIVATE -fsanitize=fuzzer)
            agmen_set_warnings(fuzz_${name})
        endif()
    endforeach()
endif()
