# SPDX-License-Identifier: LicenseRef-CSSL-1.0
#
# libinner_rx_hexagon_skel.so — the DSP half of the inner-RX offload.
#
# Separate from CMake because it needs the Hexagon toolchain rather than the
# aarch64 cross compiler; same arrangement as sim/Makefile.
#
#   make / make clean
#
# -mhvx-ieee-fp is REQUIRED: the Q6_Vsf_* IEEE float ops are declared in
# hvx_hexagon_protos.h but are NOT selectable on v73 without it, and the ML LLR
# seed uses them ("Cannot select: intrinsic llvm.hexagon.V6.vadd.sf.sf.128B").
#
# This skel must run in SIGNED PD: VTCM is mandatory (Q6_vscatter is VTCM-only,
# with no fallback) and HAP_compute_res.h puts weak compute_resource_* symbols in
# the dynsym that the IQ-9075 RTLD rejects at dlopen time in unsigned PD.

SDK      ?= /opt/Hexagon_SDK/6.4.0.2
HEXTOOLS ?= $(SDK)/tools/HEXAGON_Tools/19.0.04/Tools
CC       := $(HEXTOOLS)/bin/hexagon-clang
QAIC     := $(SDK)/ipc/fastrpc/qaic/bin/qaic

TOP := ..
GEN := gen

CFLAGS := -O3 -mv73 -mhvx -mhvx-length=128B -mhvx-ieee-fp -fPIC -Wall
INCS   := -I$(SDK)/incs -I$(SDK)/incs/stddef -I$(GEN) -I$(TOP)

KERNELS := $(TOP)/src/inner_rx_stage1_hvx.c \
           $(TOP)/src/inner_rx_llr64_hvx.c \
           $(TOP)/src/inner_rx_llr256_hvx.c \
           $(TOP)/src/inner_rx_demap_hvx.c
SRCS := $(TOP)/src/inner_rx_hexagon_imp.c $(GEN)/inner_rx_hexagon_skel.c $(KERNELS)

all: libinner_rx_hexagon_skel.so

$(GEN)/inner_rx_hexagon_skel.c: $(TOP)/inc/inner_rx_hexagon.idl
	mkdir -p $(GEN)
	$(QAIC) -mdll -o $(GEN) -I $(SDK)/incs -I $(SDK)/incs/stddef $<

libinner_rx_hexagon_skel.so: $(SRCS)
	$(CC) $(CFLAGS) $(INCS) -shared -o $@ $(SRCS)

clean:
	rm -rf $(GEN) libinner_rx_hexagon_skel.so

.PHONY: all clean
