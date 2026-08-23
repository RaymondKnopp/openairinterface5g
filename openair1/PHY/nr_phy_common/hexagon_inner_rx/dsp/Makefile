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
# Signed PD needs testsig-<serial>.so in /usr/lib/rfsa/adsp/; regenerate it with
#   $(SDK)/tools/elfsigner/elfsigner.py -t 0x<serial>
# reading <serial> from /sys/devices/soc0/serial_number on the board.
#
# ---------------------------------------------------------------------------
# THE FLAGS BELOW ARE NOT DECORATIVE. They mirror what the SDK's CMake
# toolchain emits for a skel, and a hand-rolled "hexagon-clang -shared" that
# omits them produces a library that LOADS but whose dspqueue_import() fails
# with AEE_EBADSTATE (0x8000040D) -- a failure that points nowhere near the
# build. Specifically:
#
#   -G0 and -L.../v73/G0/pic : the SDK's v73 target libraries are built with a
#       small-data threshold of 0. Linking G0 libraries into a non-G0 shared
#       object mismatches GP-relative addressing.
#   --wrap=malloc/calloc/free/realloc/memalign : routes allocation to the
#       FastRPC-aware heap. dspqueue allocates internally, so without the wrap
#       its bookkeeping lands in memory the framework does not recognise.
#   -Bsymbolic : bind our own globals internally, so the skel cannot be
#       satisfied by a same-named symbol elsewhere in the PD.
#   -lc : without it the only NEEDED entry is libgcc.so and libc symbols are
#       left to whatever the RTLD happens to provide.
#   --no-threads, -fno-zero-initialized-in-bss, -fdata-sections, -soname : as
#       the SDK emits; kept so this build stays diffable against it.
# ---------------------------------------------------------------------------

SDK      ?= /opt/Hexagon_SDK/6.4.0.2
HEXTOOLS ?= $(SDK)/tools/HEXAGON_Tools/19.0.04/Tools
CC       := $(HEXTOOLS)/bin/hexagon-clang
QAIC     := $(SDK)/ipc/fastrpc/qaic/bin/qaic

TOP := ..
GEN := gen
TARGET := libinner_rx_hexagon_skel.so

HEXLIB := $(HEXTOOLS)/target/hexagon/lib

CFLAGS := -mv73 -G0 -O3 -Wall -fpic -fno-zero-initialized-in-bss -fdata-sections \
          -mhvx -mhvx-length=128B -mhvx-ieee-fp

# qurt/posix/rtld/rpcmem includes are what the SDK puts on a skel's line; the
# HAP_* and dspqueue headers need them.
INCS := -I$(SDK)/rtos/qurt/computev73/include \
        -I$(SDK)/rtos/qurt/computev73/include/qurt \
        -I$(SDK)/rtos/qurt/computev73/include/posix \
        -I$(SDK)/ipc/fastrpc/rtld/ship/hexagon_toolv19_v73 \
        -I$(SDK)/ipc/fastrpc/rpcmem/inc \
        -isystem $(SDK)/incs \
        -isystem $(SDK)/incs/stddef \
        -isystem $(SDK)/ipc/fastrpc/incs \
        -I$(GEN) -I$(TOP)

LDFLAGS := -mv73 -G0 -fpic -shared \
           -Wl,-Bsymbolic \
           -Wl,-L$(HEXLIB)/v73/G0/pic -Wl,-L$(HEXLIB)/ \
           -Wl,--no-threads \
           -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free \
           -Wl,--wrap=realloc -Wl,--wrap=memalign \
           -Wl,-soname,$(TARGET)

KERNELS := $(TOP)/src/inner_rx_stage1_hvx.c \
           $(TOP)/src/inner_rx_llr64_hvx.c \
           $(TOP)/src/inner_rx_llr256_hvx.c \
           $(TOP)/src/inner_rx_demap_hvx.c
SRCS := $(TOP)/src/inner_rx_hexagon_imp.c $(GEN)/inner_rx_hexagon_skel.c $(KERNELS)
OBJS := $(patsubst %.c,$(GEN)/%.o,$(notdir $(SRCS)))

all: $(TARGET)

$(GEN)/inner_rx_hexagon_skel.c: $(TOP)/inc/inner_rx_hexagon.idl
	mkdir -p $(GEN)
	$(QAIC) -mdll -o $(GEN) -I $(SDK)/incs -I $(SDK)/incs/stddef $<

$(GEN)/%.o: $(TOP)/src/%.c $(GEN)/inner_rx_hexagon_skel.c
	mkdir -p $(GEN)
	$(CC) $(CFLAGS) $(INCS) -c -o $@ $<

$(GEN)/inner_rx_hexagon_skel.o: $(GEN)/inner_rx_hexagon_skel.c
	$(CC) $(CFLAGS) $(INCS) -c -o $@ $<

$(TARGET): $(OBJS)
	$(CC) $(LDFLAGS) -o $@ -Wl,--start-group $(OBJS) -Wl,--end-group -lc

clean:
	rm -rf $(GEN) $(TARGET)

.PHONY: all clean
