# hexagon_inner_rx — test harness for the HVX inner-RX port

Design rationale and staging: [`../src/nr_inner_rx_hexagon.md`](../src/nr_inner_rx_hexagon.md).

This directory lets an inner-RX kernel be written, made **bit-exact against the production ARM
kernel**, and cycle-counted on Hexagon v73 — with **no DSP, no FastRPC and no working CDSP
driver**, using the Hexagon SDK's instruction-set simulator. That matters because CDSP FastRPC
does not currently come up on our own kernel builds (`~/qcom-cdsp-fastrpc-issue.md`), and this
work must not wait on it.

## Layout

    inner_rx_vec.h              vector-file format (v2), shared by both sides
    inner_rx_stage1_scalar.h    portable bit-exact scalar model of stage 1
    gen_vectors.c               host/ARM: emit vectors + golden from the REAL kernel
    sim/inner_rx_sim_main.c     Hexagon: load, run, compare, count cycles
    sim/Makefile                hexagon-clang + hexagon-sim
    src/inner_rx_stage1_hvx.c   the HVX kernel (to be written — staging step 2)

"Stage 1" is MRC compensation + Gram off-diagonals (`rho01`/`rho10`) + the n1-scaled per-layer
magnitudes: everything in `nr_inner_rx_2layer_ml` before `nr_compute_ML_llr`.

## 1. Generate vectors (host or ARM)

Golden output comes from `nr_inner_rx_2layer_ml()` itself, so "correct" means bit-identical to
what the gNB computes today. `gen_vectors` additionally recomputes the same result via the
untiled scalar model plus the public `nr_compute_ML_llr()` and asserts equality — that check
passing is what makes `inner_rx_stage1_scalar.h` trustworthy as the model the HVX kernel is
written against.

    R=<oai-root>
    gcc -O2 -mavx2 -o gen_vectors \
      -I$R -I$R/openair1 -I$R/common/utils -I$R/common/utils/simde \
      -I$R/openair1/PHY/nr_phy_common/inc \
      -I$R/openair1/PHY/nr_phy_common/hexagon_inner_rx \
      $R/openair1/PHY/nr_phy_common/hexagon_inner_rx/gen_vectors.c \
      $R/openair1/PHY/nr_phy_common/src/{nr_channel_compensation.c,nr_compute_llr.c,nr_phy_common.c,nr_layer_demapping.c} \
      $R/openair1/PHY/TOOLS/{log2_approx.c,oai_arith_operations.c} \
      stub.c -lm

`stub.c` supplies `exit_function`, `g_log`, `logRecord_mt`, `idft`, `get_sin_cos` — none are
reached on the 2-layer ML path; they exist only so the harness links without dragging in OAI's
logging and config machinery.

    ./gen_vectors vec.bin [length] [nb_rx_ant] [mod_order] [output_shift] [seed]
    env OAI_LBEST=1 OAI_LBEST_PAT=2 ./gen_vectors vec_lbest2.bin

Two gotchas, both of which cost time to find:

- **Do not use `-march=native`.** It trips a simde/AVX-512 immediate bug with GCC 13. Use
  `-mavx2` (which is the width the x86 dispatcher selects anyway).
- **Buffers must be 64-byte aligned** (the harness uses 128 so the same buffers suit HVX). The
  kernels do *aligned* vector loads — `inner_rx()` declares its buffers
  `__attribute__((aligned(64)))`. `calloc` gives 16 and segfaults inside
  `nr_inner_rx_2layer_ml_w256`.

`nr_compute_ML_llr` reads `OAI_LBEST`/`OAI_LBEST_PAT` from the environment. Both paths inside
`gen_vectors` run in one process so they always agree, but **a vector file is only valid for the
gate settings it was generated under** — the header does not record them, so name files
accordingly.

Verified bit-exact over 8 configurations: `nb_rx_ant` ∈ {1,2,4}, `mod_order` ∈ {2,4,6,8},
`output_shift` ∈ {5,6,8}, `length` ∈ {1200,3276}, and all of default / `OAI_LBEST=1` /
`OAI_LBEST_PAT=2`.

## 2. Run on Hexagon

    cd sim
    make                                  # scalar baseline
    make sim VEC=../vec.bin

Note `hexagon-sim` needs `--` before the program's own arguments, otherwise it reports
"More than one non-option on command line".

Current scalar baseline (273 PRB, 4 Rx, 2 layers, 64QAM, shift 6):

    stage-1 vs golden: rxC0 rxC1 mag0 mag1 rho01 rho10 -- all OK (3276 REs)
    cycles/symbol = 1543024  ->  1057.6 us @ 1459 MHz
    per-slot estimate (12 PUSCH symbols) = 12691 us

For scale: ARM's *entire* fused inner_rx (stage 1 + ML LLR + demap + descramble) is 4840 µs per
slot on the A78C, of which the standalone-compensation line is ~1501 µs. So scalar-on-Hexagon
is ~8× slower than ARM at the same stage, which is what one expects before vectorizing — HVX
has 32 int16 lanes per 128-byte vector against NEON's 8.

Once `inner_rx_stage1_hvx()` exists:

    make HVX=1 && make sim HVX=1 VEC=../vec.bin

It has the same signature as the scalar model and is held to the same golden, so `RESULT: PASS`
means bit-exact with the deployed gNB.

## 3. Real-signal vectors

The tracer already records exactly these buffers — `T_GNB_PHY_UL_FD_PUSCH_IQ` (`rxFext`) and
`T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL` (`chFext`) — so a captured slot can be replayed through
the same harness instead of PRNG input. Note those tracer paths are 1-layer / 1-antenna only
today, so extending them is a prerequisite for 2-layer real-signal replay.
