# SPDX-License-Identifier: LicenseRef-CSSL-1.0
#
# libinnerrx_hexagon.so — the ARM half of the PUSCH inner-RX offload.
#
# Built ONLY when cross-compiling for aarch64 with the Hexagon SDK present.
# That guard is the whole reason this is a shared library: everything it links
# (libcdsprpc, rpcmem, dspqueue) is Qualcomm-only, so nr-softmodem must not
# depend on it and x86 builds must not see it.
#
# The DSP half (libinner_rx_hexagon_skel.so) needs a different toolchain and is
# built by dsp/Makefile, the same way sim/Makefile builds the simulator harness.

# Reached only via -DHEXAGON_INNERRX=ON (see ../CMakeLists.txt), which also
# requires -DHEXAGON_SDK_ROOT. Same gating as the LDPC offload.
if(NOT EXISTS "${HEXAGON_SDK_ROOT}/incs/dspqueue.h")
  message(FATAL_ERROR "inner_rx: no dspqueue.h under HEXAGON_SDK_ROOT=${HEXAGON_SDK_ROOT}")
endif()

set(QAIC_EXE "${HEXAGON_SDK_ROOT}/ipc/fastrpc/qaic/bin/qaic")
if(NOT EXISTS "${QAIC_EXE}")
  message(FATAL_ERROR "inner_rx: qaic not found at ${QAIC_EXE}")
endif()

set(IDL "${CMAKE_CURRENT_SOURCE_DIR}/inc/inner_rx_hexagon.idl")
add_custom_command(
  OUTPUT  "${CMAKE_CURRENT_BINARY_DIR}/inner_rx_hexagon.h"
          "${CMAKE_CURRENT_BINARY_DIR}/inner_rx_hexagon_stub.c"
  COMMAND "${QAIC_EXE}" -mdll -o "${CMAKE_CURRENT_BINARY_DIR}"
          -I "${HEXAGON_SDK_ROOT}/incs" -I "${HEXAGON_SDK_ROOT}/incs/stddef" "${IDL}"
  DEPENDS "${IDL}"
  COMMENT "qaic: inner_rx_hexagon.idl")

add_library(innerrx_hexagon SHARED
  "${CMAKE_CURRENT_SOURCE_DIR}/src/nr_innerrx_hexagon_lib.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/inner_rx_hexagon_arm.c"
  "${CMAKE_CURRENT_BINARY_DIR}/inner_rx_hexagon_stub.c")

# libinnerrx_hexagon.so — the loader prepends "lib" and looks up the
# "_hexagon" version suffix (--loader.innerrx.shlibversion _hexagon).
set_target_properties(innerrx_hexagon PROPERTIES OUTPUT_NAME "innerrx_hexagon")

target_include_directories(innerrx_hexagon PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  "${CMAKE_CURRENT_BINARY_DIR}"
  "${HEXAGON_SDK_ROOT}/incs"
  "${HEXAGON_SDK_ROOT}/incs/stddef"
  "${HEXAGON_SDK_ROOT}/ipc/fastrpc/rpcmem/inc"
  "${OPENAIR_DIR}"
  "${OPENAIR1_DIR}")

# libcdsprpc provides remote_handle64_open, rpcmem_* and the dspqueue entry
# points. It lives in the SDK's ship directory, not the cross sysroot, so find it
# explicitly (UbuntuARM_aarch64 for DragonWing HLOS, android_aarch64 fallback).
find_library(CDSPRPC_LIB
  NAMES cdsprpc
  PATHS "${HEXAGON_SDK_ROOT}/ipc/fastrpc/remote/ship/UbuntuARM_aarch64"
        "${HEXAGON_SDK_ROOT}/ipc/fastrpc/remote/ship/android_aarch64"
  NO_DEFAULT_PATH
  REQUIRED)
message(STATUS "innerrx_hexagon: cdsprpc -> ${CDSPRPC_LIB}")

# Do NOT link the SDK's rpcmem.a. Every rpcmem symbol we need comes from the
# device's libcdsprpc.so; rpcmem.a holds only deprecated no-op stubs for
# rpcmem_init/rpcmem_deinit, and linking it shadows the real ones, leaving the
# DMA heap uninitialised so rpcmem_alloc() fails. (Learned by the LDPC offload.)
target_link_libraries(innerrx_hexagon PRIVATE "${CDSPRPC_LIB}" pthread)
