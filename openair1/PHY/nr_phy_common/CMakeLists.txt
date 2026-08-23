# SPDX-License-Identifier: LicenseRef-CSSL-1.0

add_library(nr_phy_common src/nr_phy_common.c
                          src/nr_channel_compensation.c
                          src/nr_compute_llr.c
                          src/nr_layer_demapping.c)
target_link_libraries(nr_phy_common PRIVATE UTIL PHY_COMMON)
target_include_directories(nr_phy_common PUBLIC inc/)

add_library(nr_ue_phy_meas src/nr_ue_phy_meas.c)
target_include_directories(nr_ue_phy_meas PUBLIC inc/)
target_link_libraries(nr_ue_phy_meas PUBLIC utils)

if (ENABLE_TESTS)
  add_subdirectory(tests)
endif()

# Build the Hexagon PUSCH inner-RX offload ARM stub (libinnerrx_hexagon.so).
# Requires the Hexagon SDK. The DSP skel (libinner_rx_hexagon_skel.so) is built
# separately with the hexagon-clang toolchain -- see hexagon_inner_rx/dsp/Makefile.
#
# Enable with: cmake ... -DHEXAGON_INNERRX=ON -DHEXAGON_SDK_ROOT=/opt/Hexagon_SDK/6.4.0.2
# Select at runtime with: --loader.innerrx.shlibversion _hexagon
option(HEXAGON_INNERRX "Build Hexagon inner-RX offload ARM stub (libinnerrx_hexagon.so)" OFF)

if(HEXAGON_INNERRX)
  if(NOT HEXAGON_SDK_ROOT)
    message(FATAL_ERROR "HEXAGON_INNERRX=ON requires -DHEXAGON_SDK_ROOT=<path>")
  endif()
  add_subdirectory(hexagon_inner_rx)
endif()
