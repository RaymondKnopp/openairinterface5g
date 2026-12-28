# SPDX-License-Identifier: LicenseRef-CSSL-1.0
#
# Hexagon inner-RX offload module: libinner_rx_hexagon.so for the application processor and libirx_hexagon_skel.so for
# the DSPs, which has to be installed on the target where FastRPC looks for it (e.g. /usr/lib/rfsa/adsp).

find_package(HexagonSDK REQUIRED)

set(_idl ${CMAKE_CURRENT_SOURCE_DIR}/inc/irx_hexagon.idl)
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/irx_hexagon_stub.c ${CMAKE_CURRENT_BINARY_DIR}/irx_hexagon.h
  COMMAND ${HexagonSDK_QAIC} -mdll -o ${CMAKE_CURRENT_BINARY_DIR}
          -I${HexagonSDK_INCLUDE_DIR} -I${HexagonSDK_INCLUDE_DIR}/stddef ${_idl}
  DEPENDS ${_idl}
  VERBATIM
)
# objects of the module and of its test
add_library(inner_rx_hexagon_obj OBJECT src/nr_irx_hexagon.c ${CMAKE_CURRENT_BINARY_DIR}/irx_hexagon_stub.c)
target_include_directories(inner_rx_hexagon_obj PRIVATE inc ../inc ${OPENAIR_DIR}/common ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(inner_rx_hexagon_obj PRIVATE HexagonSDK::cdsprpc)
set_target_properties(inner_rx_hexagon_obj PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(inner_rx_hexagon MODULE $<TARGET_OBJECTS:inner_rx_hexagon_obj>)
target_link_libraries(inner_rx_hexagon PRIVATE HexagonSDK::cdsprpc)
set_target_properties(inner_rx_hexagon PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

set(HEXAGON_DSP_ARCH "v73" CACHE STRING "Hexagon architecture of the target CDSP (QCS9075: v73)")
include(ExternalProject)
ExternalProject_Add(irx_hexagon_skel
  SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dsp
  BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR}/dsp
  CMAKE_ARGS
    -DCMAKE_TOOLCHAIN_FILE=${CMAKE_SOURCE_DIR}/cmake_targets/cross-hexagon-cdsp.cmake
    -DHEXAGON_TOOLS_ROOT=${HexagonSDK_TOOLS_ROOT}
    -DHEXAGON_SDK_ROOT=${HEXAGON_SDK_ROOT}
    -DHEXAGON_DSP_ARCH=${HEXAGON_DSP_ARCH}
    -DCMAKE_INSTALL_PREFIX=${CMAKE_BINARY_DIR}
  BUILD_ALWAYS ON
)
add_dependencies(inner_rx_hexagon irx_hexagon_skel)

# against the CPU receiver, on the target
if (ENABLE_TESTS)
  add_executable(test_irx_hexagon test/test_irx_hexagon.c $<TARGET_OBJECTS:inner_rx_hexagon_obj>)
  target_include_directories(test_irx_hexagon PRIVATE ../inc)
  target_link_libraries(test_irx_hexagon PRIVATE HexagonSDK::cdsprpc PHY_NR nr_phy_common minimal_lib m pthread)
  add_dependencies(tests test_irx_hexagon)
  add_test(NAME test_irx_hexagon COMMAND ./test_irx_hexagon)
  set_tests_properties(test_irx_hexagon PROPERTIES SKIP_RETURN_CODE 77)
endif()
