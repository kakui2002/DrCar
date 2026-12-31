# SPDX-License-Identifier: GPL-3.0-or-later
# libopendiag — Portable C99/C11 OBD-II / UDS / ISO-TP / KWP / J1850 / BLE Protocol Library
# Authors: 郭知秋, Grok Bot

set(LIBOPENDIAG_SRCS
    "src/od_isotp.c"
    "src/od_obd.c"
    "src/od_uds.c"
    "src/od_kwp.c"
    "src/od_j1850.c"
    "src/od_ble_frame.c"
    "src/od_elm327.c"
    "src/od_decode.c"
    "src/od_sniffer_proto.c"
)

if(ESP_PLATFORM)
    idf_component_register(
        SRCS ${LIBOPENDIAG_SRCS}
        INCLUDE_DIRS "include"
    )
    target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu11)
    return()
endif()

cmake_minimum_required(VERSION 3.16)
project(libopendiag VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(OPENDIAG_BUILD_TESTS "Build host unit tests" ON)
option(OPENDIAG_BUILD_EXAMPLES "Build CLI example" ON)

add_library(opendiag STATIC ${LIBOPENDIAG_SRCS})
target_include_directories(opendiag PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

if(MSVC)
    target_compile_options(opendiag PRIVATE /W4)
else()
    target_compile_options(opendiag PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(OPENDIAG_BUILD_EXAMPLES)
    add_executable(opendiag_cli examples/opendiag_cli.c)
    target_link_libraries(opendiag_cli PRIVATE opendiag)
    if(NOT MSVC)
        target_compile_options(opendiag_cli PRIVATE -Wall -Wextra -Werror)
    endif()
endif()

if(OPENDIAG_BUILD_TESTS)
    enable_testing()
    add_executable(test_libopendiag tests/test_libopendiag.c)
    target_link_libraries(test_libopendiag PRIVATE opendiag)
    if(NOT MSVC)
        target_compile_options(test_libopendiag PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME libopendiag_unit_tests COMMAND test_libopendiag)

    add_executable(test_decode tests/test_decode.c)
    target_link_libraries(test_decode PRIVATE opendiag)
    if(NOT MSVC)
        target_compile_options(test_decode PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME libopendiag_decode_tests COMMAND test_decode ${CMAKE_CURRENT_SOURCE_DIR}/packs)
endif()

if(OPENDIAG_BUILD_EXAMPLES)
    add_executable(opendiag_decode_cli examples/opendiag_decode_cli.c)
    target_link_libraries(opendiag_decode_cli PRIVATE opendiag)
    if(NOT MSVC)
        target_compile_options(opendiag_decode_cli PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
endif()
