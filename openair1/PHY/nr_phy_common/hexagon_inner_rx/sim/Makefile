# SPDX-License-Identifier: LicenseRef-CSSL-1.0
#
# Hexagon simulator build for the inner-RX stage-1 kernel.
# Mirrors nrLDPC_decoder_hexagon/sim/Makefile.
#
#   make                       build the scalar baseline
#   make sim VEC=<vector.bin>  run it under hexagon-sim
#   make HVX=1 && make sim     once inner_rx_stage1_hvx() exists
#
# Vector files come from ../gen_vectors (built on the host; see ../README.md).

HEXAGON_TOOLS ?= /opt/Hexagon_SDK/6.4.0.2/tools/HEXAGON_Tools/19.0.04/Tools
CC  := $(HEXAGON_TOOLS)/bin/hexagon-clang
SIM := $(HEXAGON_TOOLS)/bin/hexagon-sim

CFLAGS := -O3 -mv73 -mhvx -mhvx-length=128B -mhvx-ieee-fp -Wall
INCS   := -I..

SRCS := inner_rx_sim_main.c
ifeq ($(HVX),1)
CFLAGS += -DINNER_RX_KERNEL_HVX
SRCS   += ../src/inner_rx_stage1_hvx.c ../src/inner_rx_llr64_hvx.c ../src/inner_rx_demap_hvx.c ../src/inner_rx_llr256_hvx.c ../src/inner_rx_ml2_hvx.c
TARGET := inner_rx_sim_hvx
else
TARGET := inner_rx_sim_scalar
endif

VEC ?= ../vec.bin

all: $(TARGET)

$(TARGET): $(SRCS) ../inner_rx_stage1_scalar.h ../inner_rx_vec.h
	$(CC) $(CFLAGS) $(INCS) -o $@ $(SRCS) -lhexagon

sim: $(TARGET)
	$(SIM) -mv73 --pmu_statsfile sim_stats.txt ./$(TARGET) -- $(VEC)

clean:
	rm -f inner_rx_sim_scalar inner_rx_sim_hvx sim_stats.txt

.PHONY: all sim clean
