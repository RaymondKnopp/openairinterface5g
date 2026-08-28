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

## On-target shadow validation (2026-08-26)

`OAI_INNERRX_SHADOW=1` runs both paths and diffs the codeword. The native result is what goes
downstream during a shadow run, so BLER during one is the native BLER by design.

Recipe, on the board over adb (no network needed on the CDSP kernel):

    cd /data/oai && export LD_LIBRARY_PATH=/data/oai:/data/oai/lib
    export OAI_INNERRX=_hexagon OAI_INNERRX_SHADOW=1
    ./nr_ulsim -n10 -s35 -R 273 -r 273 -u 1 -W 1 -y 1 -z 4 -m 20 -i 0,1

Three arguments are load-bearing and each cost time to rediscover:

  * `-i 0,1` sets `chest_time=1`. Without it the gate REFUSES (ulsim defaults to 0) and the
    run silently measures the native path.
  * `-R 273` as well as `-r 273`. Passing only `-r` segfaults (carrier stays at the default
    2048-pt FFT and nr_est_delay/idft overrun).
  * `-z` is gNB RX antennas, `-y` is UE TX. `-W` is layers.

### Single layer: clean at all four modulation orders

10 slots each, 273 PRB, 4 Rx, chest_time 1. `diff` counts codeword LLRs differing from native:

    MCS  4  qm=2   75348 LLRs/slot   diff 0   (10/10 slots)
    MCS 13  qm=4  150696            diff 0
    MCS 20  qm=6  226044            diff 0
    MCS 20 -q1 qm=8  301392         diff 0

Bit-exact, hashes equal. Per-slot cost the DSP reports (inv/mrc/llr/scatter/descr us):

    qm=2   56/585/20/12/95     DSP compute  768 us, ARM submit+wait  938 us
    qm=4   90/580/37/14/175                 896            1113
    qm=6   94/591/21/18/216                 940            1079
    qm=8   94/587/79/18/297                1075            1246

ARM pays extract ~103 us and copyout 11-46 us; the rest of submit+wait is DSP time it can
overlap. Note `mrc` (~585 us) dominates and is essentially flat across modulation order --
it is the per-symbol MRC, not the LLR.

### 2-layer 256QAM is BROKEN, and it is pre-existing

Not caused by the single-layer work. Verified by A/B: the skel built from 2718e34b78 (before
any of it) gives the same failure.

    2-layer 256QAM offload:  BLER 1.0, BER 0.62, throughput 0    <-- random output
    2-layer 256QAM native:   BLER 0,   BER 7.8e-4, throughput 100%
    shadow diff: 98.78% of LLRs differ, ~50% of them sign flips

It is NOT a detector-pattern mismatch. That was the first hypothesis and it is wrong, so do
not spend time re-deriving it:

  * The ARM hardcodes `.lbest_pattern = (qm == 8) ? 1 : 0` (nr_ulsch_demodulation.c) and
    ignores the environment -- but pattern 1 (3x3, 9 candidates) is exactly what
    inner_rx_llr256_hvx.c documents as supported AND what nr_compute_ML_llr uses as its
    default when OAI_LBEST_PAT256 is unset. The hardcode is correct.
  * The native side selects its 256QAM kernel through a DIFFERENT pair of variables:
    `OAI_LBEST_Q15_256=1` enables the q15 reduced kernel and `OAI_LBEST_PAT256` picks its
    pattern (0=5x5/25cand, 1=3x3/9cand, 2=5-plus/5cand, other=full256). Plain
    `OAI_LBEST_PAT` is 64QAM only and does nothing here.
  * Forcing native to the matching reduced search (`OAI_LBEST_Q15_256=1 OAI_LBEST_PAT256=1`)
    still leaves 98.77% differing, as does PAT256=0.

So both sides are asking for the same detector and still disagree: the fault is in the HVX
256QAM 2-layer kernel or its integration, not in configuration. Note the sim harness passes
this kernel against golden, so whatever is wrong is not exercised by the current vectors --
suspect the seed/reciprocal path or a slot-scale input the harness holds constant.

Until it is fixed, 2-layer 256QAM should not be offloaded -- the gate currently accepts it.

By contrast 2-layer 64QAM is healthy: BLER 0, 100% throughput, and only ~20 LLRs of 452088
differ (magnitude-only, maxabs 16), which is the same before and after the single-layer work.

## Fusing inner-RX with LDPC: decided AGAINST (2026-08-26)

Both were on the table: one HVX context doing inner-RX *and* deinterleave/rate-dematch/
decode for a single segment (fused), versus all 14 symbols of inner-RX as one stage, its
descrambled LLRs left in VTCM, then the parallel LDPC batch (separated). Decision:
**separated stages, in ONE FastRPC dispatch, LLRs resident in VTCM.**

The fused design's real attraction -- LLRs never touching DDR -- does not require fusion.
It requires both stages in one PD sharing a VTCM buffer, which stage separation inside a
single dispatch already gives.

Reasons:

  * Fusion forecloses two things we want: handing LDPC to a PCIe accelerator for the heavy
    jobs, and splitting inner-RX and LDPC across CDSP0/1. Neither is possible once a
    context owns a segment's whole chain.
  * There are only 4 HVX contexts. Sequential stages each get all four; concurrent stages
    split them 2+2 and halve both.
  * Granularity mismatches. inner-RX is per-symbol and its largest win, the slot-invariant
    hoist, is per chFext LAYOUT (94 us once against 591 us of per-symbol MRC). LDPC is
    per-segment, and at 273 PRB segment boundaries fall mid-symbol, so fusing forces
    partial-symbol RE ranges and duplicated boundary work.
  * inner-RX is fixed cost per RE; LDPC varies with CRC early termination. Fusing puts the
    fixed work behind the variable queue.

### The pooling-overhead objection, measured and rejected

The counter-argument was that one large job per context amortises pool overhead better than
many short inner-RX jobs. Measured on target (single layer, 273 PRB, MCS 20, 30 batches,
450 codewords):

    DSP compute        202 us/codeword   (was 288 before the prefetch removal,
                                          see nrLDPC_decoder_hexagon/README.md)
    codewords/batch     15        -> sum(busy) 4320 us/batch
    balanced ideal    1080 us
    steady batch wall 1505 us     (min; avg 1569 incl. first-batch outlier 3024)
    gap                425 us     -- 28% of worker-time idle
    claims             117/105/107/121

There are only **15 claims per batch**, ~3.75 per worker. For the 425 us gap to be pooling
overhead each atomic claim would have to cost 28 us, which is absurd for a
__sync_fetch_and_add. Even at a generous 1 us/claim the whole pooling cost is ~15 us: 3% of
the gap, ~1% of the batch. Splitting inner-RX into 12 more claims therefore costs ~12 us.

Where the 425 us actually goes: claim imbalance (105 vs 121) explains only ~82 us. The rest
is per-codeword decode variance and the ragged tail -- the gap is about 1.5 codewords, which
is what a ragged finish looks like when one worker draws a long codeword last.

That INVERTS the objection. The dominant cost is tail granularity, and fusion makes work
units coarser, so its tail is longer. It also points at the real optimisation, which only
separation permits: 28% of worker-time is idle while the batch drains, so **fill the tail
with the next stage's work**. inner-RX is fixed-cost and perfectly splittable, making it
ideal filler. A fused kernel cannot do this -- each context is locked into its own segment.

### Consequences for implementation

  * **inner-RX must parallelise across HVX contexts. This is a prerequisite, not an
    optimisation.** Serial DSP work today is ~940 (inner-RX, 1 context) + ~1845 (LDPC, 4
    contexts) = ~2785 us against a 2500 us DDDSU budget. With inner-RX on 4 contexts the
    invariant pass does not parallelise but the 12 per-symbol MRCs do, so expect roughly
    94 + 591/4 = ~240 us and a total near 2100 us.
  * **Emit the LLRs as int8, not int16.** LDPC's batch input is already `const int8_t *`
    (see ldpc_batch_job_t), and inner_rx_demap_descramble_s8 exists in the scalar header.
    Writing int8 straight into VTCM removes a conversion pass and halves the buffer: a
    full slot worst case (273 PRB, 12 sym, 2 layers, 256QAM) is 629 kB as int8 against
    1.26 MB as int16.
  * VTCM has room: 8 MB total, 7 MB usable, 4 MB largest single page. Current use is ~919 kB
    and 4-way LDPC is ~2 MB, so 629 kB more is comfortable. The single-page limit is the
    constraint to watch, not capacity.
  * Expect to save one wake latency (~205 us) by keeping it to a single dispatch, plus the
    DDR round trip: today the descramble writes VTCM -> shared DDR (216 us/slot) and LDPC
    reads it back through the RPC.

### Superseded in part: the dual-CDSP split comes FIRST (2026-08-26, later same day)

The section above recommends the single-dispatch merge as the next step and leans on keeping
the LLRs in VTCM. Measuring the two-DSP end state changes that ordering. Both points below
correct it; the decision to keep the stages SEPARATE still stands.

**inner-RX is nowhere near LDPC, and it gets worse with MIMO.** Measured DSP wall, 273 PRB,
MCS 20, four HVX contexts each:

    layers   inner-RX   LDPC     ratio
      1       228 us    1561 us  1 : 6.8
      2       667 us    5105 us  1 : 7.7

(2-layer LDPC: 611 us/codeword x 30 codewords/batch = 18,330 us of busy against a 5105 us
steady wall. Its tail is only ~10% idle, against 28% at single layer -- 30 codewords balance
across 4 workers far better than 15 do.)

So a FUNCTIONAL split across the two CDSPs -- inner-RX on one, LDPC on the other -- is a
non-starter: it would leave one DSP ~87% idle. The second CDSP has to take LDPC segments,
i.e. a DATA split of the batch, which the existing pull queue already suits.

**That removes most of the merge's value.** VTCM is DSP-local, so once LDPC segments are
split across CDSP0 and CDSP1, the second DSP physically cannot read LLRs sitting in the
first's VTCM -- its share has to come through DDR exactly as it does today. Only the
segments decoded on the same DSP as inner-RX benefit. The merge's honest remaining worth is
the ~208-260 us of one FastRPC round trip, not the ~380 us quoted above, and it stops being
a prerequisite for anything.

Order of work, revised: **data-split the LDPC batch across both CDSPs first** (5105 -> ~2900
us at 2 layers, the single biggest lever), then treat the merge as a ~200 us follow-on.

**2-layer at 100 MHz does not fit, even with both CDSPs.**

    LDPC 2-layer, one DSP        5105 us
    split across two            ~2900 us   (2x less tail inefficiency)
    + inner-RX                   ~667 us
                                 --------
    critical path               ~3000 us   against a 2500 us DDDSU budget

Roughly 20% over before any margin. Extrapolating linearly in PRB from that measured point
(ESTIMATES, not measurements):

    2 layers, one CDSP    fits to ~118 PRB  (~44 MHz)
    2 layers, two CDSPs   fits to ~191 PRB  (~70 MHz)
    2 layers, 106 PRB (40 MHz), two CDSPs   ~1390 us -- comfortable
    2 layers, 133 PRB (50 MHz), two CDSPs   ~1745 us -- comfortable

So 2-layer MIMO is a 40-50 MHz feature on this hardware unless the heaviest cases go to a
PCIe accelerator. Single layer at 100 MHz fits comfortably either way (1789 us today, ~1030
with the LDPC split). Improving the decoder itself moves these thresholds and is the other
lever worth pulling.

### CORRECTED: 2-layer reaches ~90 MHz, not 40-50 (2026-08-27)

Both earlier estimates in this file are wrong and are superseded here. The thresholds, the
inner-RX : LDPC ratio, and the conclusion that 2-layer is a 40-50 MHz feature were all built
on two bad measurements.

**What was wrong.** The LDPC figures (5105 us at 273 PRB) were taken at BLER 1.0, where the
CRC never terminates early and every codeword runs to numMaxIter -- worst case, not the
operating point. And the inner-RX figures came from a path the HVX symbol pool had silently
broken, because those 2-layer runs were only ever grepped for TIMINGS. A run printing
plausible microseconds while producing a wrong codeword looks perfectly healthy. ALWAYS read
BLER or the shadow diff in a measurement sweep, never the phase lines alone.

**Measured, dual CDSP, both stages on 4 HVX contexts, 2 layers, MCS 20, BLER 0 at every
point:**

    PRB   BW       inner-RX   LDPC   total   vs 2500 us
    273   100 MHz    884      1874   2758    10% over
    217    80 MHz    813      1424   2237    fits
    162    60 MHz    805      1259   2064    fits
    133    50 MHz    748      1089   1837    fits
    106    40 MHz    641       934   1575    fits
     51    20 MHz    378       524    902    fits

(78 PRB is absent because OAI refuses it: "N_RB 78 not yet supported for numerology 1".)

Interpolating between the 217 and 273 points, 9.3 us/PRB, the budget is met at **~245 PRB,
about 90 MHz**. So 2-layer at 100 MHz misses by 258 us -- close, not a different league.

**The ratio was wrong too.** inner-RX to LDPC is **1 : 2.1** at 273 PRB (884 vs 1874), not
the 1 : 7.7 recorded above. The conclusion built on it survives anyway -- a functional split
across the two CDSPs would still leave the inner-RX device ~2/3 idle, so splitting LDPC
segments is still the right use of the second device -- but the margin is much narrower than
that section claims, and the claim itself should not be quoted.

**This puts the single-dispatch merge back on the table.** It is worth ~200-260 us, and the
gap at 100 MHz is 258 us. What was demoted to a minor follow-on is now the specific thing
that would bring 2-layer 100 MHz inside the slot budget.
