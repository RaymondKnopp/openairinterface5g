# Hexagon (HVX) offload of the PUSCH inner receiver

Design note for moving `inner_rx` — the per-symbol PUSCH receive kernel — onto the Hexagon
CDSP of the Qualcomm DragonWing IQ-9075 (SA8775P). Companion to
[`nr_mimo_lbest_detector.md`](nr_mimo_lbest_detector.md), which specifies the detector itself.

## 1. Measured baseline — and what it says about *whether* to offload

DragonWing A78C @ 2.36 GHz, `performance` governor, deep idle disabled, `nr_ulsim`,
273 PRB, mu=1, MCS 20, 4 Rx, **single thread**, per slot (12 PUSCH symbols):

| | 1 layer | 2 layers |
|---|---|---|
| Total PHY proc rx | 4349 | **12048** |
| ULSCH channel estimation | 308 | 529 |
| **inner_rx (symbol processing)** | **663 (15%)** | **4840 (40%)** |
| — LLR within it | 543 | 4651 |
| **LDPC segment decoding** | **2685 (62%)** | **5375 (45%)** |

Best config in both columns is the in-tree opt-in path
(`OAI_LBEST=1 OAI_FUSE=1 OAI_LBEST_PAT=2`); see the ulsim numbers in §1a. Threaded (`-C3`,
wall): 2-layer total 4488 µs with inner_rx 1734 µs; 1-layer total 1708 µs with inner_rx 260 µs.

**The offload case is a 2-layer case.** At 1 layer, inner_rx is 15% of RX and LDPC is 62% —
moving inner_rx to the DSP would buy almost nothing, and the lever there is the *existing*
LDPC Hexagon offload (`openair1/PHY/CODING/nrLDPC_decoder/nrLDPC_decoder_hexagon`, measured
604 µs on-device for BG1 Z=384, 8 iterations). At 2 layers the joint ML LLR dominates inner_rx
(4651 of 4840 µs) and the offload is worth ~40% of RX.

Plan accordingly: **inner_rx on HVX is the 2-layer play; LDPC on HVX is the 1-layer play.**
Both can coexist — they are different DSP entry points over the same FastRPC session.

### 1a. First, turn on what already exists

The L-best reduced search and the fused inner RX are both in-tree and both **opt-in**:

| 2-layer config | Total PHY rx | inner_rx | LLR |
|---|---|---|---|
| default (full-ML) | 22387 | 15148 | 13260 |
| `OAI_LBEST=1` | 12480 | 5279 | 3387 |
| `OAI_LBEST=1 OAI_FUSE=1` | 12175 | 4998 | 4807\* |
| `+ OAI_LBEST_PAT=2` | **12048** | **4840** | 4651\* |

\* with `OAI_FUSE` the ch-comp / demap / unscramble lines fold **into** the LLR line — compare
sums, never individual lines. Under `-C3` the LLR line is a CPU **sum** across threads
(`merge_meas`); only "Symbol Processing time" is wall.

That is **1.86× on total RX and 3.13× on inner_rx before any DSP work.** Do this first, so the
DSP is measured against real work rather than against an avoidable full-ML search.

## 1b. What to offload at all: partitioning options

Before choosing *how* to offload inner RX, decide *whether* it is the right thing to move. TX is
also a candidate, and TX is the platform's throughput constraint. Measured on the same box and
operating point (273 PRB, MCS 20, 2 layers, 4 Tx/4 Rx, single thread, per 500 us slot):

| TX (`nr_dlsim -X n`) | us | | RX (`nr_ulsim -C1`) | us |
|---|---|---|---|---|
| DLSCH encoding | 173 | | ULSCH channel estimation | 529 |
| PDSCH generation | 308 | | **inner RX** | **4840** |
| -- scrambling | 12 | | rate matching | 574 |
| -- mod/lm | 47 | | segment deinterleaving | 379 |
| -- RE mapping | 38 | | **LDPC segment decoding** | **5375** |
| -- **precoding** | **206** | | | |
| **TX total** | **482** | | **RX total** | **12048** |
| (fronthaul BFP compression, RU pool) | ~115 | | (UL data chain subtotal) | 11168 |

**TX is 4% of the platform's compute; the UL data chain is 89% of RX.** That 25x asymmetry is the
dominant fact. A vector engine is worth spending on the big block.

### The options

| | moves off ARM | leaves on ARM |
|---|---|---|
| **A** whole TX on DSP, whole RX on ARM | 482 us (+115 if BFP goes too) | RX 12048 |
| **B** FEC on ARM; TX mod/precoding + inner RX on DSP | 291 + 4840 = 5131 us | encoding 173, LDPC 5375 |
| **C** whole UL data chain on DSP, whole TX on ARM | 11168 us | TX 482, chest 529 |

### Four discriminators

**1. Compute mass.** A moves 482 us, C moves 11168 us. C is 23x more offload for the same
interface effort.

**2. Deadline risk.** TX has a hard fronthaul deadline every slot -- the IQ must be on the wire
at the right time. RX has slots of slack before the HARQ deadline. Putting TX behind a FastRPC
round trip puts DSP scheduling jitter directly onto a hard deadline, and this platform is known
to punish exactly that: the 25% DL BLER episode was PSCI wake latency delivering *stale content
on time*. RX offload has somewhere to absorb jitter; TX does not. **This is the strongest
argument against A.**

**3. Which side needs ARM cores.** TX is the throughput constraint, so the goal is to give TX
more ARM cores. Moving TX *off* ARM does not do that -- it removes TX and leaves RX occupying the
cores. Moving RX off is what hands TX the machine.

**4. Boundary traffic** (per slot):

| | in | out |
|---|---|---|
| A: TX on DSP | TB bits ~33 kB | compressed IQ ~418 kB -- but it goes straight to the wire, copy-free if the DSP writes the DPDK mbuf region |
| B: inner RX on DSP, LDPC on ARM | rxdataF ~630 kB | **LLRs int8 ~472 kB** |
| C: UL chain on DSP | rxdataF ~630 kB (already arriving from the NIC; copy-free if `ru_thread` writes DSP-visible memory) | decoded bits ~31 kB |

**B is the weakest**: it reintroduces the 472 kB LLR return path -- the exact transfer the fused
design exists to eliminate -- and forfeits the ~45% scatter saving, while moving only 291 us of
TX. It splits the UL chain at the worst possible place.

### Recommendation

**Option C: the whole UL data chain on Hexagon, the whole TX on ARM.** Biggest compute moved,
frees cores for the constrained *and* deadline-critical side, keeps the hard deadline off IPC,
best boundary in both directions, and it reuses the LDPC HVX kernel that already exists (nothing
of TX exists on the DSP today).

**Keep A as the fallback.** Its real virtues are that it is a smaller self-contained port -- no
segment-to-RE mapping -- and that with BFP compression moved too, the DSP emits exactly what the
NIC sends. If HVX inner RX disappoints, A is the retreat.

### This decision does not block the work

Both leading options need **HVX inner RX**; only A does not, and A is the weakest on the
discriminators above. Within C, "does LDPC stay on the DSP" *is* the scatter measurement of
section 2a. So build HVX inner RX next, and the partition resolves once its number and the
scatter number exist.

Note also that the two CDSPs are **separate FastRPC domains**, so this need not be a permanent
either/or -- UL chain on CDSP0 and, later, TX precoding on CDSP1 is available. Pick one for the
demo, not forever.

**Caveat on the framing above:** TX at 482 us single-thread nearly fills a 500 us slot on one
core, so TX is not cheap in *wall* terms -- it is cheap in *total compute* relative to RX. If the
target were DL-only peak rate rather than balanced DL+UL capacity, the weighting changes and A
becomes more attractive.

## 2. Offload boundary

`nr_pusch_symbol_processing()` (`nr_ulsch_demodulation.c`) is already a self-contained
thread-pool task, and with `OAI_FUSE=1` its `inner_rx()` call is a clean function of its
inputs:

    inputs   rxdataF[nb_rx_ant]          (frequency-domain samples, per Rx antenna)
             ul_ch_estimates[layer][rx]  (one DMRS symbol's worth when chest_time==1)
             scrambling sequence          (int16 +-1, per codeword bit)
             rel15_ul params, output_shift, nvar
    output   llr_cw                       final codeword LLRs — layer demap and
                                           descramble already folded into the store

That is the FastRPC call. Nothing else in the slot pipeline needs to move: channel estimation
stays on ARM (529 µs, and it feeds the estimate set the DSP reads), LDPC stays on ARM.

## 2a. Partition by LDPC segment, not by symbol (preferred design)

Rather than shipping LLRs back to ARM for decoding, **give each HVX thread one LDPC code
segment: it runs the inner RX for exactly that segment's LLRs, then decodes it.** The LLRs are
produced and consumed on the same thread, in VTCM, and never cross the DSP boundary at all --
only decoded bits return.

Measured operating point (273 PRB, MCS 20, 2 layers, 64QAM): TBS 250056 bits, G = 452088 coded
bits, **C = 30 segments** (BG1, Kcb 8424, Z = 384), so ~15070 LLRs per segment.

    per slot, DSP -> ARM
      LLRs int8, symbol-partitioned design ....... 472 kB
      decoded bits, segment-partitioned design ....  31 kB   (TBS 250056 bits)

That is a 15x reduction in the return path, and it removes the int8-vs-int16 LLR question
entirely. It also lets rate dematching and deinterleaving move to the DSP with the segment
(they are per-segment and today cost 574 + 379 us on ARM), which would put the whole UL data
chain -- 11168 of the 12048 us -- behind one interface.

**Segments do not align with OFDM symbols**, and that is the one thing the interface must get
right. A segment is a contiguous range of *codeword bits*; the mapping to REs is deterministic
from what the ARM side already computes:

    llr_offset[symbol]        = sum over previous symbols of nb_re[prev] * mod_order
    ul_valid_re_per_slot[sym] = get_nb_re_pusch(...)

so segment k's bit range [b0,b1) maps to an RE range that generally starts and ends mid-symbol
and spans several symbols. inner_rx is per-RE independent given chFext, so a thread simply
loops over the symbols its RE range touches. Pass the (symbol, first_re, n_re) triples per
segment, or recompute them DSP-side from the PDU -- either way it is arithmetic, not a redesign.

Shared state is small and read-only: chFext is one 105 kB set for the whole slot when
`chest_time == 1`, so all threads read the same estimates.

**LDPC cost, with the comparison actually matched.** Measured per codeword:

| | rate 1/3 | rate ~0.554 (MCS 20) | rate 2/3 |
|---|---|---|---|
| A78C, `ldpctest` | **355 us** | ~179 us (ulsim-derived) | **160 us** |
| Hexagon HVX, BG1 Z=384, 8 iters | **604 us** | ~305 us (rate-scaled) | -- |

The Hexagon figure is at **rate 1/3** (`dp.R = 13` in the sim harness), so it compares against
355 us, not 160: **1.7x slower than one A78C core, both vectorized.** (The Hexagon kernel IS
HVX -- `cnProc_group()` uses 128B intrinsics with a pure-HVX path at Z=384. The "HVX upgrade
path" section in `nrLDPC_decoder_hexagon/README.md` predates that work and is stale.)

**Now apply the fused design's own premise.** Of those 604 us, the `scatter` phase is 113 us
and is nothing but LLR rearrangement -- `nrLDPC_llr2llrProcBuf` + `nrLDPC_llr2CnProcBuf_BG1`:

    scatter   113 us   LLR -> llrProcBuf + cnProcBuf layout   <- pure format conversion
    cnProc    197 us   |
    bnProcPc   64 us   |  8 belief-propagation iterations
    bnProc    192 us   |  = 483 us, 60.4 us/iteration
    cnProcPc   30 us   |
    gather      8 us
    total     604 us

If inner RX writes its LLRs **directly in cnProcBuf layout in VTCM** -- which is exactly what
partitioning by segment makes possible, since the producer and consumer are the same thread --
most of that 113 us disappears, giving ~491 us, i.e. **1.38x an A78C core**. And the
per-iteration cost is 60.4 us, so at the 1-2 iterations that high-SNR traffic actually needs
(ulsim reports "Avg round 1.00"), a codeword is ~130-190 us rather than 604.

**Retracting the earlier claim that this "does not fit on the CDSPs".** That was wrong on two
counts: it compared an 8-iteration rate-1/3 DSP number against a ~1-iteration rate-0.554 ARM
number, and it implied ARM fits when it does not. Per segment at the MCS 20 point ARM costs
161 us inner RX + 179 us LDPC = 340 us; 30 segments is 10.2 ms single-threaded, ~3.4 ms across
3 cores -- also far outside a 500 us slot. **Full-rate 2-layer 273 PRB UL is beyond this whole
SoC, not beyond the CDSPs specifically.** The DSPs' value is that they add roughly two more
vector engines' worth of capacity alongside the 8 A78C cores, and the fused per-segment design
is what makes that capacity usable without paying for LLR transport.

### Measured sweep -- SIMULATOR numbers (us @1459 MHz)

The harness now takes `-DSIM_R` and `-DN_ITER`. **Read the provenance carefully:** the
scatter/BP/TOTAL columns are `hexagon-sim` cycle counts divided by 1459 MHz; the ARM column is
`ldpctest` measured **on device**. These are not directly comparable -- see the caveat below.

| rate | iters | **scatter** (sim) | BP iters (sim) | gather (sim) | TOTAL (sim) | ARM (DEVICE) |
|---|---|---|---|---|---|---|
| 1/3 | 8 | 112.6 | 655.8 | 0.3 | 768.7 | **355** |
| 1/3 | 2 | 112.6 | 136.8 | 0.3 | **249.8** | 355 |
| 2/3 | 8 | 54.6 | 320.9 | 0.3 | 375.7 | **160** |
| 2/3 | 2 | 54.6 | 66.6 | 0.3 | **121.5** | 160 |

Per-iteration BP cost is 40.1 us at rate 2/3, 82.0 us at rate 1/3. The device's measured 604 us
is *below* the 768.7 us sim figure for the same nominal config because the device terminates
early at SNR 3 dB, so it ran fewer than 8 effective iterations.

**Scatter is 45% of the total at 2 iterations** -- and at the 1-2 iterations high-SNR traffic
actually needs (ulsim reports "Avg round 1.00"), that is where the LDPC time goes. Removing it:

| rate 2/3, 2 iters | us | source |
|---|---|---|
| ARM A78C | 160 | device (`ldpctest`) |
| DSP as-is | 121.5 | **simulator** |
| DSP minus scatter | 66.9 | **simulator** |

**Do not quote that as "2.4x faster than ARM".** It compares a simulator figure against a device
figure. The harness's own `dev/sim` ratios show the simulator diverging from hardware by up to
3.4x per phase at matched config (rate 1/3, 8 iters: cnProc 0.68x, bnProc 0.76x, cnProcPc
3.37x), and its own comment notes `dev > sim -> cache miss penalty` -- the simulator
underestimates memory stalls, which is exactly what a scatter/permute phase is dominated by. The
honest statement is: **the simulator says the LLR-format phase is ~45% of LDPC at realistic
iteration counts, which is large enough to be worth attacking. The size of the win must be
measured on hardware.**

Two further limits on the sweep: the `DEV_*_US` constants baked into the harness are rate 1/3 at
8 iterations, so the printed `dev us` column and `dev/sim` ratios are meaningless for any other
configuration; and the harness has **no correctness check** at all (`fill_llr` uses deliberately
weak LLRs so that every iteration runs), so it is a profiler only -- the rate-2/3 timings were
never validated against a real decode.

**Caveat on "minus scatter": it is a ceiling, not a free lunch.** `nrLDPC_llr2CnProcBuf_BG1`
applies a base-graph-dependent permutation. For inner RX to emit LLRs already in cnProcBuf
order, its store becomes a *permuted* store instead of a contiguous one, and HVX has no cheap
scatter. So the 54.6 us is the maximum recoverable, and how much is actually recovered has to be
measured on the fused kernel. Rate dematching and deinterleaving sit in the same seam and should
be folded into the same analysis.

### The real payoff is the ARM core budget

Even where the DSP is only *comparable* per codeword, moving inner RX **and** LDPC off ARM buys
something the per-codeword comparison does not capture: **cores for TX.** TX is the established
constraint on this platform -- 400 Mbps DL is TX-bound, not RX-bound, with precoding and
fronthaul BFP compression dominating -- so ARM cores freed from the UL data chain go straight to
the side that actually limits throughput. The UL chain currently costs 11168 of the 12048 us of
RX (inner RX 4840 + rate matching 574 + deinterleaving 379 + LDPC 5375); moving all of it behind
one DSP interface is what frees the RX pool and the L1_rx thread for TX work.

That is the argument for the fused per-segment design even under pessimistic DSP throughput --
and it means the decision metric is **end-to-end DL+UL capacity with a given core map**, not
LDPC us/codeword.

### Still to measure, in order

1. **The scatter saving on a fused kernel** -- how much of the 54.6 us is really recoverable
   once inner RX has to store in cnProcBuf order. This is the number the design hinges on.
2. **Rate ~0.554** (the actual MCS 20 point) rather than interpolating 1/3 and 2/3.
3. **Effective iteration counts** at the SNRs we actually operate at, since the whole comparison
   is iteration-sensitive.
4. Only then the HVX inner RX itself.

Note also that realistic UL load is far below this operating point (1 layer, lower MCS, fewer
PRBs), where C drops proportionally and the fused design fits comfortably.

## 3. Data flow, transfer budget, VTCM

273 PRB → 3276 REs/symbol; `buffer_length = ceil_mod(3276,16) = 3280`. 2 layers, 4 Rx, 64QAM
(`mod_order = 6`), 12 PUSCH symbols/slot:

| buffer | per symbol | per slot |
|---|---|---|
| `rxFext` (4 ant × 3280 × 4 B) | 52.5 kB | 630 kB |
| `chFext` (2 × 4 × 3280 × 4 B) | 105 kB | **105 kB — once**, when `chest_time==1` |
| `llr_cw` out, int16 | 78.6 kB | 944 kB |
| `llr_cw` out, **int8** | 39.3 kB | **472 kB** |
| scramble as int16 ±1 | 78.6 kB | 944 kB |
| scramble as packed bits | 4.9 kB | 59 kB |

Three consequences:

1. **Emit int8 LLRs.** LDPC narrows int16→int8 (`packs`, saturating ±127) anyway, so the DSP
   should saturate on the DSP side and halve the return traffic. Only do this once the int16
   path is bit-exact — it changes the LDPC input, so it needs its own BLER check.
2. **Generate the scrambling sequence on the DSP.** It is a Gold sequence from
   (`data_scrambling_id`, `rnti`); shipping it as int16 ±1 costs more than `rxFext` does.
3. **Do not copy `rxdataF`.** At ~1.15 MB/slot and a 500 µs slot that is ~2.3 GB/s of pure
   memcpy. The fronthaul already writes `rxdataF` once; have the `ru_thread` write it directly
   into the ION/dma-buf region mapped into the DSP, so the DSP reads it in place and only cache
   maintenance crosses. This is the architecture to design for from the start — retrofitting it
   later means redoing the buffer ownership.

**VTCM (8 MB) is not a constraint.** Per-symbol working set is `rxFext` 52.5 kB + `llr_cw`
int8 39.3 kB + ~2.3 kB tile scratch ≈ 94 kB, plus the 105 kB `chFext` shared across the slot.
A whole slot resident is ~1.2 MB — room for double buffering symbol N+1's DMA against symbol
N's compute.

## 4. HVX mapping

Target: Hexagon **v73**, HVX 128-byte vectors, `hexagon-clang 19.0.04`,
`-mv73 -mhvx -mhvx-length=128B`. **4 HVX 128B units per CDSP**; two CDSP domains (HTP0/HTP1)
exist but are separate FastRPC domains — using both means explicitly splitting symbols across
two sessions, not free parallelism. TURBO clock 1459 MHz (signed PD, as measured for LDPC).

### 4a. It plugs into the existing width seam

The detector kernels are written **once** and instantiated per vector width through
`nr_lbest_simd_width.h` (`NRLB_W ∈ {128, 256, 512}`), which defines ~20 macros: the vector
type, the elementwise op prefix `NRLB_MM()`, name mangling, and cross-lane helpers. Crucially,
the **AVX-512 branch already abstracted predicate-based compares and blends**
(`NRLB_BLENDV`, `NRLB_CMPGT16`, `NRLB_CMPEQ16`) because k-masks broke the vector-mask model.
HVX vector predicates (`Q6_Q`) need exactly that abstraction. So `NRLB_W == 1024` is a new
branch in one header, not a new kernel.

The one structural difference: `NRLB_MM(op)` expands to an x86 intrinsic *name*
(`simde_mm256_##op`). HVX names look nothing like that, so the 1024 branch needs a thin
per-op wrapper layer (`nrlbw_add_epi16(a,b)` → `Q6_Vh_vadd_VhVh(a,b)`) rather than token
pasting. That is mechanical but it does touch the macro contract.

### 4b. Op table — all present on v73 (verified against `hvx_hexagon_protos.h`)

| kernel op | HVX intrinsic |
|---|---|
| `madd_epi16` (pairwise mult-add → i32) | `Q6_Vw_vdmpy_VhVh_sat` |
| widening vector×vector multiply | `Q6_Ww_vmpy_VhVh` |
| `mulhrs_epi16` | `Q6_Vh_vmpy_VhVh_s1_rnd_sat` |
| `packs_epi32` (i32→i16 sat) | `Q6_Vh_vpack_VwVw_sat` |
| `add_epi16` / `adds_epi16` | `Q6_Vh_vadd_VhVh` / `..._sat` |
| `sub_epi16` / `abs_epi16` | `Q6_Vh_vsub_VhVh` / `Q6_Vh_vabs_Vh` |
| `slli_epi16` / `srai_epi32` | `Q6_Vh_vasl_VhR` / `Q6_Vw_vasr_VwR` |
| `cmpgt_epi16` | `Q6_Q_vcmp_gt_VhVh` (predicate) |
| `blendv_epi8` | `Q6_V_vmux_QVV` |
| `set1_epi16` | `Q6_Vh_vsplat_R` |

Fixed-point semantics to preserve exactly (from `sse_intrin.h`):

    smadd(a,b,sh)         = srai32(madd16(a,b), sh)
    cpx_mult_conj(a,b,sh) = sat16( conj(a)*b >> sh )
      re = (a.r*b.r + a.i*b.i) >> sh
      im = (a.r*b.i - a.i*b.r) >> sh

**Note the asymmetry in the accumulation loop:** `rxC0/rxC1` accumulate with *non-saturating*
`add_epi16`, while `rho01/rho10` use *saturating* `adds_epi16`, and `mag0/mag1` use
non-saturating `add_epi16`. Getting this wrong is bit-inexact but not obviously wrong, so the
harness (§6) must catch it.

### 4c. The register-resident 2-layer form — an HVX-only opportunity

`OAI_FUSE=2` selects `nr_inner_rx_1layer_reg`, which keeps the tile state in registers instead
of scratch. It exists **only for 1 layer, and only on the UE DL path** — the gNB PUSCH path
tests `OAI_FUSE` for truthiness only, so on the gNB `=2` is identical to `=1` (measured: 4995
vs 4998 µs at 2 layers, 664 vs 663 at 1 layer). There is no 2-layer reg variant anywhere.

The arithmetic says why, and why HVX is different. The 2-layer tile state is six `c16_t`
arrays (`rxC0/1`, `mag0/1`, `rho01/10`) of `TILE` REs:

| | vector | c16/vec | TILE=96 → vec/array | 6 arrays |
|---|---|---|---|---|
| NEON | 16 B | 4 | 24 | **144** — impossible in 32 regs |
| AVX2 | 32 B | 8 | 12 | 72 — impossible |
| **HVX** | **128 B** | **32** | **3** | **18 — fits, 14 to spare** |

At `TILE=64` it is 12 vectors, very comfortable. So a **register-resident 2-layer inner_rx is
reachable on HVX and on no ARM or x86 target we build for**, which is exactly the case where
the tile round-trip through L1 is the overhead. This is the main reason to expect HVX to beat a
naive lane-count scaling — and the reason an RK3588 measurement of `FUSE=2` predicts nothing
here.

## 5. The float seed — resolved: no float, no division needed

**HVX v73's float surface is rich; the ONE missing operation is divide.** (An earlier revision of
this note claimed there was no float compare, min/max or round either. That was wrong — it came
from a truncated grep. Corrected list:)

| operation | HVX v73 |
|---|---|
| compare | `Q6_Q_vcmp_gt_VsfVsf`, `Q6_Q_vcmp_eq_VsfVsf` (+ `and`/`or`/`xacc` accumulating forms) |
| min / max | `Q6_Vsf_vmin_VsfVsf`, `Q6_Vsf_vmax_VsfVsf`, `vfmin`/`vfmax` |
| add / sub / mpy | `Q6_Vsf_vadd_VsfVsf`, `Q6_Vsf_vsub_VsfVsf`, `Q6_Vsf_vmpy_VsfVsf` |
| int32 <-> float | `Q6_Vsf_equals_Vw`, `Q6_Vw_equals_Vsf` |
| abs / neg / ilog2 | `Q6_Vsf_vabs_Vsf`, `Q6_Vsf_vfneg_Vsf`, `Q6_Vw_vilog2_Vsf` |
| qf32 / fp16 | full parallel sets, incl. `Q6_Vh_equals_Vhf_rnd` |
| **divide / reciprocal** | **ABSENT — the only real gap** |

**But the seed does not need division, or float, at all.** For pattern 0 (the default 3x3 grid)
`dirImask`/`dirQmask` are explicitly unused, so the seed's only output is `centerI`/`centerQ` — an
integer level in {-7,-5,...,7}. That level is a staircase with breakpoints at even integers, and

    est = num*sqrt42 / det   and   est > T   <=>   num*sqrt42 > T*det      (det >= 1, guarded)

so each breakpoint is a **comparison against a multiple of `det`** — structurally the same as the
kernel's own integer `nrlbw_level()`. Count how many of {2,4,6} `|num|*sqrt42` exceeds, take the
sign from `num`, done.

### Measured: the staircase is exact, but it needs >32 bits

Host experiment (`hexagon_inner_rx`-adjacent, reads the vector file's stage-1 golden block, which
*is* the seed's input set) comparing the float seed against the integer staircase, 6552 axes per
run:

| output_shift | full-precision staircase | 32-bit-lane variant | observed `det` range | max `\|num\|` |
|---|---|---|---|---|
| 4 | **100%** | 99.542% (5 off-1, 25 off->1) | 1 .. 6.2e8 | 2.81e9 |
| 6 | **100%** | **100%** | 1 .. 1.78e9 | 2.98e9 |
| 8 | 99.985% (1 off-1) | 99.557% (5 off-1, 24 off->1) | 1 .. 2.60e9 | 3.09e9 |
| 10 | **100%** | **100%** | 3.7e6 .. 3.5e8 | 1.77e8 |
| 12 | 99.985% (1 off-1) | 99.985% (1 off-1) | 2.3e5 .. 2.2e7 | 1.11e7 |

The rare full-precision disagreements are float rounding ties: the center moves one level, and the
3x3 window still spans the true point.

The scaling is provably safe — `num` carries one power of mag and one of z, `det` two powers of
mag, so shifting mag, rho **and** z right by a common `a` scales both by 2^-2a and preserves the
comparison exactly. The 32-bit failures are **truncation** of small operands in deep fades, not a
scaling error: exactly the regime the original comment cites for choosing float.

### RESOLVED: float det/num + division-free staircase, compared as integers

Measured 100.0000% exact agreement with the ARM float seed at output_shift 4/6/8/10/12 (6552
axes each). This is the design:

    det, num   computed in FLOAT -- mul/sub/add only, the identical ops the ARM kernel uses,
               so det and num are bit-identical to ARM
    level      from  |num|*sqrt42 > T*det   for T in {2,4,6}   (no divide, no round)
    compare    as int32 on the IEEE bit patterns: both operands are NON-NEGATIVE, and for
               non-negative IEEE floats integer ordering == float ordering, so
               Q6_Q_vcmp_gt_VwVw is a valid float compare

HVX has everything this needs: `Q6_Vsf_equals_Vw` (int32->float), `Q6_Vqf32_vmpy_VsfVsf`,
`Q6_Vqf32_vsub_VsfVsf`, `Q6_Vqf32_vadd_VsfVsf`, `Q6_Vsf_equals_Vqf32`, and integer word compare.
The only residual risk is whether qf32 arithmetic rounds identically to IEEE single; since the
output is a 15-level quantization, a 1-LSB rounding difference essentially never moves the level
(and the harness measures it).

For the record, the alternatives that were measured and rejected:

| approach | result |
|---|---|
| int32 lanes, no pre-shift | 100% exact but **188-691 int32 overflows** per symbol |
| int32 lanes, pre-shift a=1 | no overflow, but 99.54% (25 axes off by >1 level) at shift 4 |
| int32 lanes, pre-shift a=2/3 | 99.19% |
| int64 intermediates | exact, but needs 32x32->64 composed from partial products |
| **float det/num + int-pattern compare** | **100% at every shift, ~15 float ops per RE** |

(Also note the kernel's constant is `NR_LBEST_Q_SQRT42_OVER4_Q14 = 26545`, not 26546.)

### Superseded recommendation

An earlier revision said "do the seed with 64-bit intermediates** (32x32 products composed from `Q6_Vw_vmpye`/`vmpyo`), not
32-bit-with-normalization. Two reasons:

1. `det` and `|num|` demonstrably reach 2.6e9 and 3.1e9 — past int32 — and the failures land in
   deep fades, which is exactly where BLER is decided.
2. **The seed is computed once per RE, then amortized over 9 candidate evaluations.** Precision is
   cheap here; the per-candidate metric loop is where the cycles are. Spending ops on the seed to
   keep it exact is the right trade.

Since the staircase is exact at full precision, a 64-bit seed makes the **whole ML LLR bit-exact**
apart from the handful of float rounding ties — so the memcmp oracle survives after all, just via
integer arithmetic rather than float.

**The remaining untested regime is real TDL fades.** These vectors are uniform PRNG inputs. The
tracer can capture real `rxFext`/`chFext` (section 6), and the seed check should be re-run on
captured data before trusting the 100% figures.

## 5a. Scope: L-best for BOTH 64QAM and 256QAM; drop full-ML for both

**Drop full-ML (`nr_qam64_llr_2layer`, and the 256QAM full search) -- we do not run it.**
With `OAI_LBEST=1` the reduced-search kernels execute; the full-ML branches are
default-but-unused in our configuration.

**Keep L-best for both 64QAM and 256QAM.** Two kernels:

| kernel | lines | seed needs |
|---|---|---|
| `nr_lbest_qam64_simd.c.inc` | 244 | **integer level only** -> comparison reformulation, no divide, 100% exact |
| `nr_lbest_qam256_simd.c.inc` | 337 | **the SOFT estimate `est`** -> needs a reciprocal |

The 256QAM difference matters. Its graded-MSB fallback `nrlbw_axis_llr(est, g, out[4])` takes the
soft float estimate and computes squared distances from it in closed form -- `NR_DSQ(clamp(o,...),
est)` -- precisely because a 3x3 window never spans a PAM-16 axis's MSB. So 256QAM cannot use the
divide-free staircase alone; it needs `est = num/det * sqrt(170)` as a real quotient.

**That is the one place a reciprocal is required.** Plan: Newton-Raphson in float -- seed from the
exponent (`Q6_Vw_vilog2_Vsf`, or the classic bit-pattern estimate), then 2-3 iterations of
`y <- y*(2 - det*y)` using `Q6_Vsf_vmpy/vsub`. Converges to ~1 ulp. Not bit-exact, but `est` feeds
squared distances that are then scaled and quantized to int16 LLRs, so a 1-ulp reciprocal error is
far below the quantization. Validate by exact-match rate against golden rather than strict memcmp,
and treat any residual as a BLER question.

Everything else 256QAM needs -- float compare, min/max, round, abs -- exists (see the table in
section 5), so the reciprocal is the whole of the extra work.

## 6. Validation strategy

The CDSP FastRPC failure on our own kernel (see `~/qcom-cdsp-fastrpc-issue.md`) does **not**
block this work, because the Hexagon SDK ships an instruction-set simulator:

    hexagon-clang -O3 -mv73 -mhvx -mhvx-length=128B ...
    hexagon-sim -mv73 --statsfile sim_stats.txt ./inner_rx_sim_test

The LDPC offload already uses exactly this (`nrLDPC_decoder_hexagon/sim/`), reporting simulator
cycles and µs at 1459 MHz against on-device reference numbers. So kernels can be written,
made bit-exact, and cycle-counted with **no DSP, no FastRPC, and no fixed kernel**.

**Status: the harness exists and works.** `hexagon_inner_rx/` (see its README) generates
vectors whose golden output comes from `nr_inner_rx_2layer_ml()` itself, and the portable scalar
stage-1 model is **verified bit-exact against it** over 8 configurations (nb_rx_ant 1/2/4,
mod_order 2/4/6/8, shift 5/6/8, length 1200/3276, and all three L-best gate settings). The
Hexagon side builds with `hexagon-clang -mv73 -mhvx -mhvx-length=128B` and runs under
`hexagon-sim`, reading the same vector file and checking all six stage-1 arrays:

    stage-1 vs golden: rxC0 rxC1 mag0 mag1 rho01 rho10 -- all OK (3276 REs)
    cycles/symbol = 1543024  ->  1057.6 us @ 1459 MHz
    per-slot estimate (12 PUSCH symbols) = 12691 us      RESULT: PASS

That is the **scalar** baseline on Hexagon — ~8x slower than the A78C at the same stage
(ARM's standalone-compensation line is ~1501 µs/slot), which is what to expect before
vectorizing. HVX has 32 int16 lanes per 128-byte vector against NEON's 8, so this is the number
the HVX kernel is measured against, on the same vectors, with the same pass/fail oracle.

Two things that cost time and are worth knowing before touching this: do **not** build
`gen_vectors` with `-march=native` (simde/AVX-512 immediate bug under GCC 13 — use `-mavx2`),
and all buffers must be **at least 64-byte aligned** because the kernels do aligned vector
loads; `calloc`'s 16 bytes segfaults inside `nr_inner_rx_2layer_ml_w256`. HVX wants 128, so the
harness allocates 128 throughout.

Oracle: the production ARM kernel. `hexagon_inner_rx/` (§7) contains

1. `gen_vectors` — runs on host or ARM, fills `rxFext`/`chFext` from a deterministic PRNG,
   calls the real `nr_inner_rx_2layer_ml()`, and dumps `{params, rxFext, chFext, scramble,
   golden llr_cw}` to a versioned binary file. It additionally recomputes the same result via
   an untiled scalar stage-1 plus the public `nr_compute_ML_llr()` and asserts it equals the
   fused golden — which proves the portable scalar reference is bit-exact before any Hexagon
   code exists. (The kernel comment guarantees this: the LLR kernels are RE-sub-range
   composable with RE-exact stores, so tiled and untiled must agree.)
2. `sim/inner_rx_sim_main.c` — loads the vector file, runs the candidate kernel under
   `hexagon-sim`, `memcmp`s against golden, and reports cycles and µs at 1459 MHz.

Real-signal vectors are also available without new code: the tracer already records exactly
these buffers — `T_GNB_PHY_UL_FD_PUSCH_IQ` (`rxFext`) and
`T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL` (`chFext`) — so a captured slot can be replayed
through the same harness. Note the tracer paths are 1-layer/1-antenna only today.

## 6a. HVX stage 1: DONE, bit-exact

`hexagon_inner_rx/src/inner_rx_stage1_hvx.c`. Bit-exact against golden from the production ARM
kernel on the first run, and verified over 8 configurations (nb_rx_ant 1/2/3/4, mod_order
2/4/6/8, output_shift 5-8, lengths 3276/1200/1000 -- the latter two leave a partial vector so the
scalar tail path is exercised).

| | cycles/symbol | us/symbol | us/slot (12 sym) |
|---|---|---|---|
| scalar (v73) | 1,543,024 | 1057.6 | 12691 |
| **HVX (v73)** | **38,376** | **26.3** | **315.6** |
| ARM NEON, `ch comp` line | -- | -- | ~1501 |

**40x over scalar; ~4.8x faster than ARM NEON for the same stage.** Cost scales as ~9.1k cycles
per Rx antenna + ~2k fixed; dropping the magnitudes (mod_order 2) saves 8.5k.

Structure, all of it verified by probing the hardware model rather than read from the manual
(the probe is worth repeating for any new op -- guessing lane order wastes more time than
measuring it):

- `Q6_Vw_vdmpy_VhVh_sat` is `madd_epi16`: `Vu.h[2i]*Vv.h[2i] + Vu.h[2i+1]*Vv.h[2i+1]`.
  It saturates where x86 `pmaddwd` wraps, reachable only when both components are exactly
  -32768.
- `Q6_Vh_vshuffe_VhVh(im_words, re_words)` builds the interleaved complex result in **one
  instruction**, taking the low 16 bits of each word. `Q6_Vh_vpack_VwVw_sat` does NOT interleave
  -- it concatenates (low half = Vv, high half = Vu).
- swap+conjugate, `(lo=r,hi=i) -> (lo=-i,hi=r)`, in 4 cheap ops and no constants:
  `vasl(a,16)` | `vlsr(a,16)` -> `vsub(0,·)` -> `vor`. The logical shift zeroes the high half so
  the halfword negate leaves it alone.
- Rows are only 64-B aligned in general (`buffer_length` 3280 -> 13120 B = 102.5 vectors), so
  **unaligned loads are required**. Do not "fix" this to aligned loads.
- `mulhrs_epi16` is exactly `Q6_Vh_vmpy_VhVh_s1_rnd_sat` (`:<<1:rnd:sat`).

### 6b. Slot-invariant hoisting: DONE, 167.6 us/slot

Implemented as a split pair in the same file, with the combined wrapper routed through both so
the harness's memcmp oracle validates the code that actually ships:

    inner_rx_stage1_slot_inv_hvx()   rho01/rho10/mag0/mag1 + swapconj(chFext) -- ONCE per slot
    inner_rx_stage1_sym_hvx()        rxC0/rxC1 (MRC only), reading precomputed swapconj -- per symbol

Measured (273 PRB, 4 Rx, 2 layers, 64QAM, shift 6):

    invariant pass    40,152 cyc    27.5 us   x1
    per-symbol MRC    17,030 cyc    11.7 us   x12
    => per slot      244,515 cyc   167.6 us

| | us/slot | vs ARM |
|---|---|---|
| ARM NEON, `ch comp` line | ~1501 | 1.0x |
| HVX monolithic | 315.6 | 4.8x |
| **HVX hoisted** | **167.6** | **~9.0x** |

**1.88x over the monolithic HVX kernel, ~9x over ARM NEON.** Bit-exact across the same 8
configurations. Per-config slot totals (inv + 12x sym):

| config | inv | sym | slot |
|---|---|---|---|
| 4 Rx, 64QAM | 27.5 | 11.7 | **167.9** |
| 2 Rx | 14.3 | 7.3 | 101.9 |
| 1 Rx | 7.5 | 4.0 | 55.5 |
| 4 Rx, QPSK (no mag) | 20.0 | 11.7 | 160.4 |
| 1200 RE, 4 Rx | 12.9 | 5.6 | 80.1 |

Two notes for whoever touches this next:

- The **combined wrapper is now slower** than the old monolithic kernel (60,453 vs 38,376
  cyc/symbol) because it loads `chFext` twice. That is fine and expected -- the wrapper exists
  only as the correctness oracle. Do not "optimize" it by re-merging the passes; the slot model
  is what ships.
- Don't read the invariant pass's cost as 6/10 of the monolithic kernel (23k predicted vs 40k
  measured). It also writes `scFext` -- two extra vector stores per inner iteration -- and carries
  its own loop overhead. The per-symbol pass came in at 17,030 against a 15,350 prediction, so the
  4/10 half of the estimate held up well.

### Remaining instruction-level headroom

At 38,376 cycles the kernel is ~19x off its own multiply-bound floor (10 `vdmpy` per inner
iteration, 2 VX slots per packet, 408 inner iterations => ~2040 packets), so the ancillary
saturate/shuffle/swapconj work dominates. But the bigger opportunity is above the kernel:

The rationale, now implemented (see 6b): **with `chest_time == 1`, `rho01`, `rho10`, `mag0` and
`mag1` are slot-invariant.** They are functions of `chFext` alone, and `chFext` is extracted at a
fixed `dmrs_symbol` offset for every symbol in the slot, so all four are identical across all 12
PUSCH symbols -- as is `swapconj(chFext)`. Only `rxC0`/`rxC1` depend on `y`.

**Gate it on `chest_time`**: with `chest_time == 0` the DMRS symbol varies per data symbol and the
invariance does not hold. The caller must not use the split pair in that case.

## 6c. 64QAM L-best ML LLR (pattern 0): DONE, bit-exact

`hexagon_inner_rx/src/inner_rx_llr64_hvx.c`. 64 REs per block. **Bit-exact against the codeword
golden** (which comes from the production ARM kernel) at lengths 3264 / 2048 / 640 -- 39168 /
24576 / 7680 LLRs, both layers, full chain: divide-free float seed -> 3x3 metric grid -> per-axis
max -> 6-bit blend -> LLR with +-SAT overrides -> transposed store.

Needs `-mhvx-ieee-fp`: the `Q6_Vsf_*` IEEE ops are declared in the header but not selectable on
v73 without it (`Cannot select: intrinsic llvm.hexagon.V6.vadd.sf.sf.128B`). With the flag they
work correctly under `hexagon-sim`.

### Timing

| | cyc/symbol (both layers) | us/slot | vs ARM |
|---|---|---|---|
| ARM NEON, `RX PUSCH LLR` line | -- | 4651 | 1.0x |
| HVX, scalar transposed store | 286,703 | 2358 | 2.0x |
| **HVX, vectorized store** | **170,429** | **1401.7** | **3.3x** |
| (store removed entirely -- timing A/B, wrong output) | 171,035 | 1407 | -- |

**The store is now free.** The scalar version cost 115,668 of 286,703 cycles (40%); the
vectorized version lands at 170,429, marginally *below* the no-store A/B, i.e. the transpose has
disappeared into the shadow of the surrounding work.

Cost scales linearly with RE count -- 52.2 / 52.3 / 52.6 cycles per RE at 3264 / 2048 / 640 --
so there is no remaining per-block overhead worth chasing. The next suspect, if more is wanted,
is register spilling: `met[3][3]` + `bI[3][3]` + `bQ[3][3]` plus ten more 3-element vector arrays
is ~40 live vectors against 32 registers.

#### The vectorized store

`store_t8()`: a 12-`vshuff` network doing an 8-way interleave of 8 vectors
(`out[j*8+p] = res[p]` lane `j`), then 8 vector stores -- replacing 384 scalar stores per block
per layer. `vshuff(B, A, stride)` interleaves groups of `|stride|/2` halfwords (probed), so the
network is stride -2 / -4 / -8 across three levels. Verified exact, 512/512, against a scalar
transpose under `hexagon-sim` before being wired in.

**Output stride is 8, not Qm = 6.** Qm does not divide the vector, and padding to 8 keeps the
store a pure vector write; the two spare lanes per RE are ignored by
`inner_rx_demap_descramble_s8()`. Consequence for callers: `out` must hold
`ceil(length/64)*64*8` int16, because full 64-RE blocks are always written.

### The tail is not bit-exact, and that is ARM's doing

At a length that is not a multiple of 64, 0.366% of LLRs differ -- exactly the `length % 64`
REs. **ARM handles its own tail with a different function**
(`nr_qam64_llr_2layer_lbest_q15_layer`, L=9) rather than its SIMD path, so ARM's body and tail
are not bit-identical to each other either. Our padded-vector tail is a valid detector but not
that one. To be bit-exact at arbitrary lengths, port that scalar function too; otherwise prefer
RE counts that are multiples of 64, or accept a different (not wrong) result on up to 63 REs.

### Bugs found, both by probing rather than inspection

1. **`Q6_Vw_vmpyi_VwRh` applies the scalar register's LOW halfword to EVEN lanes and its HIGH
   halfword to ODD lanes.** Passing a bare 16-bit constant multiplies every odd lane by zero.
   This produced 11.6% wrong LLRs. Fix: `dup16(x) = x | (x << 16)`. There is now a `dup16()`
   helper in the kernel with a comment; use it for every `_VwRh` / `_VhRh` scalar operand.
2. `HVX_Q` is not the predicate type name -- it is `HVX_VectorPred`.

Confirmed correct by probe (so they can be relied on): `Q6_V_vmux_QVV(q, Vtrue, Vfalse)`;
`Q6_Vsf_equals_Vw` is a numeric int32->float convert, not a reinterpretation; IEEE float
mul/sub/max and `Q6_Q_vcmp_gt_VsfVsf` all behave correctly on v73 under the simulator.

## 6d. Which OAI_FUSE shape is right for Hexagon?

Short answer: **none of the three as-is.** The three ARM options are

| | shape |
|---|---|
| `OAI_FUSE=0` | standalone compensation writes rxComp/mag/rho to memory; LLR reads them; demap and unscramble are separate passes |
| `OAI_FUSE=1` | fused inner RX, **tiled at TILE=96**, keeps rxC/mag/rho in L1 tile scratch, and folds layer demap + descramble into the LLR store |
| `OAI_FUSE=2` | register-resident, 1-layer only, UE-DL only (identical to `=1` on the gNB) |

Hexagon wants a fourth shape, and the two halves of `FUSE=1` pull in opposite directions here.

**Reject FUSE=1's per-symbol tiling.** Tiling exists on ARM because the L1/L2 round-trip of
rxComp/mag/rho costs more than recomputing them per symbol. On Hexagon that trade inverts:
VTCM is 8 MB against a ~1.2 MB slot working set, so staging intermediates is scratchpad-cheap,
while recomputing rho/mag per symbol is not. Hoisting them to once per slot measured **1.88x**
(315.6 -> 167.6 us/slot) -- and hoisting is *impossible* under per-symbol tiling, because a
slot-invariant quantity cannot live in a per-symbol tile. So: slot-scoped staging in VTCM, not
tiles.

**The other half of FUSE=1 -- folding demap + descramble into the LLR store -- is worth revisiting,
but read the number below carefully.** Measured, 3264 RE, 4 Rx, 2 layers, 64QAM:

| | us/slot |
|---|---|
| stage 1 (hoisted) | 167.6 |
| 64QAM L-best LLR, both layers | 1401.7 |
| **demap + descramble, separate SCALAR pass** | **1933.0** |
| **total inner RX on HVX** | **3502.4** |
| ARM fused inner RX (`OAI_FUSE=1`) | 4840 |

So the whole HVX chain is currently only **1.38x** ARM -- and 55% of it is a pass that is **still
the scalar reference implementation**. `inner_rx_demap_descramble_s8()` was written as the
bit-exact model for the harness and then left in the production path; no HVX version was ever
written. ARM's equivalent *is* vectorized (`nr_layer_demapping` plus a `mullo_epi16` unscrambling
loop), which is why fusing it there was worth only ~4%.

**Do not read the 1933 us as evidence that store-fusion matters more on Hexagon.** It is mostly
the cost of an unvectorized pass. The correct order of work is:

1. **Vectorize demap + descramble on its own.** The descramble is elementwise `s * (+-1)` --
   `Q6_Vh_vmpyi_VhVh`, or a `vmux` sign flip. The demap is a stride-8 -> stride-6 compaction plus
   a two-layer interleave: a permute, same class as `store_t8`, and the only part needing thought
   because Qm = 6 does not divide the vector (so `vlut`/`vdelta`, or fold it into the store
   network).
2. **Then** measure whether folding it into the store buys anything further. ARM's 4% suggests
   that increment is small once both sides are SIMD.

**Therefore, for Hexagon:**

1. slot-invariant hoisting (a FUSE=1 impossibility) -- **done**, 1.88x on stage 1;
2. intermediates staged in VTCM rather than tiled -- **done**, and cheap by construction;
3. demap + descramble **vectorized** -- the biggest remaining win, 1933 us/slot, and it is an
   unfinished-work item rather than a design question. Folding it into the store afterwards is a
   separate, probably small, increment.

For (3) the store network already does the hard part. `store_t8()` interleaves 8 vectors; the
codeword wants layer 0's 6 bits then layer 1's 6 per RE, and the descramble is a multiply by
+-1. Either widen the network to consume both layers' `res[6]` at once and apply the scramble
vector on the way out, or -- simpler first step -- vectorize the existing stride-8 -> stride-6
compaction, which alone should take 1933 us down to roughly 200.

**Correction to an earlier revision:** this section previously concluded "FUSE=1 is the option to
carry over, because its store-fusion is worth 55% here". That conflated an unvectorized pass of
ours with a property of the target. FUSE=1's *tiling* is still the wrong shape for Hexagon
(see above, VTCM vs L1), and its store-fusion is still probably worth having -- but the 55%
belongs to vectorizing the pass, not to fusing it.

**Correction to an earlier revision of this note:** it reported the HVX inner RX total as
~1569 us/slot for a 3.1x speedup. That excluded the demap pass while the ARM 4840 us figure
includes it. The correct like-for-like figure is 3502.4 us and 1.38x.

## 6e. Rate matching: puncturing and repetition are different problems

**Raymond's observation, 2026-08-22, not exploited in the existing CPU implementations.**

On the receive side NR rate matching (38.212 5.4.2) splits on the sign of `E - N`:

| regime | condition | dematch operation |
|---|---|---|
| **puncturing** | `E < N` (high rate -- the throughput case) | each received LLR maps to exactly ONE circular-buffer position; untransmitted positions are zero. **Pure injective scatter** |
| repetition | `E > N` (low rate) | several received LLRs land on the same position and must be **summed**. Read-modify-write |

Two consequences.

**1. Both regimes fuse -- the hardware has an accumulating scatter.** The composite
demap -> descramble -> dematch -> `llr2CnProcBuf` is a single index map when the dematch is
injective (puncturing), and HVX's `Q6_vscatteracc_RMVhV` handles the repetition case directly:
verified under the simulator, 64 values summing correctly onto 8 slots. So the regime selects the
*instruction* (`vscatter` vs `vscatteracc`), not the structure.

*(An earlier revision of this section said repetition "no longer composes into one store, so a
fused path must detect the regime and fall back". That was written before the scatter primitives
were probed. The regime distinction still matters for point 2 below.)*

**2. High rate touches far less of the buffer.** With BG1, Z = 384: `K = 22Z = 8448`,
`N = 66Z = 25344`, `E = K/R`:

| R | E | E/N |
|---|---|---|
| 1/3 | 25344 | 1.00 |
| 2/3 | 12672 | **0.50** |
| 8/9 | 9504 | **0.375** |

So at rate 2/3 the scatter needs to write half the circular buffer, and at 8/9 three eighths --
against a generic implementation that zero-fills and scatters over all of it. The `scatter` phase
measured **45% of LDPC time** at realistic iteration counts (section 2a), so halving its footprint
is worth roughly a fifth of the whole decode.

This is the rate-matching analogue of what the decoder already does: it specialises on
R in {1/3, 2/3, 8/9} to shrink the graph it walks. The same rate knowledge shrinks the *scatter*,
and that has not been exploited on the CPU side either -- so it is a win available to both
targets, not just Hexagon.

**Implication for the demap work below:** do not over-commit to a stride-6 packed codeword as the
detector's output layout. If the fused path targets cnProcBuf directly, the packed codeword is an
intermediate that need not exist. Build the permutation machinery so the *index map* is a
parameter.

## 6f. VTCM and the scatter/gather primitives (working under hexagon-sim)

`vscatter` / `vgather` are the right primitives for every permutation in this pipeline -- demap,
rate dematch, `llr2CnProcBuf` -- because they make the **index map a parameter** rather than a
hand-built shuffle network. They are VTCM-only, and VTCM now works in the harness.

**Getting VTCM in a standalone/simulator program** (`hexagon_standalone.h`):

    #include <hexagon_standalone.h>
    void *vtcm = (void *)(uintptr_t)(__rdcfg(__vtcm_base) << 16);   /* 0xD9000000 */
    uint32_t kb = __rdcfg(__tcm_size);                              /* 8192 KB = 8 MB */

Three traps, each of which cost a crash or a wrong answer:

1. **`__rdcfg(__vtcm_base)` returns an address STRAP, not an address.** It reads `0x0000d900`;
   the base is that `<< 16`. Same convention as the sim's `--l2tcm_base` default of `0xd800`.
   Using it unshifted gives `Coprocessor VMEM address error`.
2. **Scatter/gather only work on VTCM.** A `.bss` or stack destination raises the same
   `Coprocessor VMEM address error`. There is no `--vtcm` sim option; the config-space read above
   is the way.
3. **`vgather`'s DESTINATION must also be in VTCM**, not just its source. Pointing it at a stack
   union silently returns zeros -- no fault, just wrong data.

`__tcm_size` reporting 8192 KB matches the 8388608 bytes `dspcaps` reports on real hardware, so
the simulator is modelling the right VTCM size.

Note also, from the LDPC kernel's own source: **scalar VTCM writes cost ~6-20 cycles**, so
anything touching VTCM should go through vector stores or the scatter/gather units.

On device VTCM comes from `HAP_compute_res_acquire` (`HAP_compute_res.h`) rather than config
space -- the LDPC offload already does this behind `-DLDPC_HEX_VTCM=ON`, and its sim harness does
*not*, which is why this had not been needed before.

## 6g. Demap + descramble on HVX: DONE, 16.4x

`hexagon_inner_rx/src/inner_rx_demap_hvx.c`. **Bit-exact** vs the codeword golden at 3264 / 2048 /
640 REs.

| | cyc/symbol | us/slot |
|---|---|---|
| scalar reference | 235,023 | 1933.0 |
| **HVX (`vscatter` + elementwise descramble)** | **14,354** | **118.1** |
| | | **16.4x** |

Split deliberately into two stages:

- **demap = a permutation**, done with `Q6_vscatter_QRMVhV`, so the index map is a *parameter*.
  Retargeting to cnProcBuf for the fused detector->LDPC path means changing offsets, not the
  kernel.
- **descramble = elementwise**, applied *after* the scatter in codeword order where both operands
  are contiguous: one `vmpyi` per vector. Doing it before the scatter would need the scramble
  sequence gathered into per-layer stride-8 order -- a second permutation for no benefit.

The index map collapses very neatly. For lane `k` of input vector `v` in a block starting at RE
`b`:

    p = k % 8              (constant across v -- 64 is a multiple of 8)
    j = b + v*8 + k/8
    target byte = [ b*24 + v*192 + l*12 ] + [ (k/8)*24 + (k%8)*2 ]
                    scalar base              ONE constant offset vector

so the whole demap is 8 predicated scatters per layer per 64-RE block, with one constant offset
vector and one constant predicate (`k%8 < 6`) that drops the stride-8 pad lanes. Keeping the block
advance in the *scalar base* matters: it holds the offsets at a peak of 182 bytes, well inside the
unsigned-16-bit range the `Vh` scatter form allows.

### inner_rx on HVX, complete

At 3264 RE, 4 Rx, 2 layers, 64QAM:

| stage | us/slot |
|---|---|
| stage 1 (hoisted invariants + per-symbol MRC) | 167.6 |
| 64QAM L-best ML LLR, both layers | 1401.7 |
| demap + descramble | 118.1 |
| **total** | **1687.4** |
| ARM fused inner RX (`OAI_FUSE=1`) | 4840 |
| | **2.87x** |

The LLR kernel is now 83% of the total, so that is where any further work goes -- the register
spill noted in 6c is the remaining lead.

**A caveat the harness now enforces.** The 4840 us ARM figure and the 167.6 us stage-1 term are
both full-273-PRB numbers. Comparing them against a short test vector shrinks only the DSP side
of the ratio and flatters it -- a 640-RE vector "shows" 10.3x. The harness therefore refuses to
print an ARM ratio below 3264 REs and says why.

## 6h. 256QAM L-best: the reciprocal is validated (kernel not yet written)

256QAM needs the **soft** estimate, not just a level, because its graded-MSB fallback
`nrlbw_axis_llr(est, g, out[4])` computes closed-form squared distances from `est` -- a 5x5 window
never spans a PAM-16 axis's MSB. So the divide-free staircase used for 64QAM is not sufficient
here and a reciprocal is required. HVX has no divide, so: Newton-Raphson from an integer
bit-trick seed, using only the mul/sub it does have.

    union { float f; uint32_t u; } y;
    y.u = 0x7EF311C3u - det_bits;        /* integer estimate of 1/det */
    for (k = 0; k < 3; k++)
        y.f = y.f * (2.0f - det * y.f);  /* Q6_Vsf_vmpy / Q6_Vsf_vsub */
    est = num * y * sqrt(170);

Validated host-side against exact float division on real stage-1 vectors, 6528 axes per shift:

| N-R iters = 3 | level mismatches | max rel err in `est` | axisLLR mismatches (of 19584) | max diff |
|---|---|---|---|---|
| shift 4 | **0** | 1.86e-7 | 2 | **1 LSB** |
| shift 6 | **0** | 2.11e-7 | 0 | 0 |
| shift 8 | **0** | 2.41e-7 | 2 | 1 LSB |
| shift 10 | **0** | 2.30e-7 | 3 | 1 LSB |

**Two iterations suffice for the level** (one iteration slips 9 of 6528 at shift 8); three for the
graded fallback. The level never differs at >= 2 iterations, and the fallback differs by at most
1 LSB on ~0.015% of values -- and only where a bit is unspanned, so only a fraction of those are
ever read.

**A methodology note worth keeping.** A first pass compared the *raw float* axisLLR values and
reported a max difference of 6.6e11, which looked alarming. It was meaningless: the kernel does
`cvtps_epi32` then a **saturating** pack to int16, so values that large saturate to the same rail
in both paths. Always compare after the kernel's own quantisation, not before.

### Scope and remaining risk

Port **pattern 0 (5x5, 25 candidates)**; drop pattern 3 (full 256-point ML), consistent with
dropping full-ML for 64QAM. Pattern 0 does not use `dirImask`/`dirQmask`, so those drop out.

One thing to probe before trusting the port: **x86 `cvtps_epi32` yields `INT_MIN` for
out-of-range inputs, which then packs to -32768.** If `Q6_Vw_equals_Vsf` instead clamps to
`INT_MAX`, a huge positive `est` would produce +32767 where ARM produces -32768 -- a sign flip on
the fallback LLR. The host check above deliberately mimics the x86 behaviour; the HVX side needs
verifying.

## 6i. 256QAM L-best: DONE — bit-exact on the default pattern

`hexagon_inner_rx/src/inner_rx_llr256_hvx.c`. Pattern 1 (3x3, 9 candidates -- **the production
default**) and pattern 0 (5x5).

| pattern 1, 3264 RE, both layers | |
|---|---|
| correctness | **BIT-EXACT** vs codeword golden (52224 LLRs) at output_shift 10 and 12 |
| | 1-LSB differences on 0.011-0.015% of values at shift 4/6/8 |
| cost | 343,151 cyc/symbol -> **2822.4 us/slot** |

The residual is exactly what the reciprocal validation predicted (<= 1 LSB on ~0.015% of values,
section 6h) and is irreducible without a divide instruction. It appears only at the small shifts,
where these synthetic vectors drive magnitudes into wraparound -- `mag1` goes negative, `det`
clamps to its floor and `est` becomes astronomical. One value at shift 4 flips a saturated rail
(max|d| 65535); the rest are +-1.

### FIVE bugs, and what each one teaches

1. **`pat256` defaults to 1 (3x3), not 0.** "3x3/9-candidate L-best is the ML default". Building
   5x5 and comparing against a 3x3 golden gave 42% mismatch that looked structural and was purely
   the wrong reference. *Check the reference's default before assuming pattern 0.*
2. **`Q_SQRT170_Q12 = 53405 does not fit in a signed halfword.** `Q6_Vw_vmpyi_VwRh` takes a
   halfword scalar, so it silently became **-12131** -- wrong sign and magnitude. This was the
   dominant bug. The 64QAM equivalent is 26545, which fits, which is exactly why the same code
   shape was correct there. Fixed by decomposing `x*53405 = (x<<16) - x*12131`, which is modular
   in int32 and so reproduces `mullo_epi32`'s wrapping exactly.
   *Check every scalar constant against the operand width of the intrinsic taking it.*
3. **x86 `abs_epi16(-32768)` WRAPS to -32768; `Q6_Vh_vabs_Vh_sat` SATURATES to +32767.** Reachable
   once the degenerate path makes intermediates huge. Fixed with a non-saturating negate
   (`abs_x86()`) in **both** kernels. A/B on the 64QAM kernel showed the change is neutral on the
   current vectors (identical results before and after at shift 8/10/12), so it removes a latent
   divergence rather than fixing an observed one -- `subs_epi16` can saturate to -32768 at any
   shift, so it was reachable in principle.
4. **Float bit patterns must be generated, never hand-computed.** I derived `sqrt(170)` as
   `0x41506279` (13.024041, 0.11% low) and `0.5/170` as `0x3b1758e2` (**21% low**). Correct:
   `0x41509d4e`, `0x3b40c0c1`. Every integer-valued constant I wrote by hand was right; both
   irrational ones were wrong.
5. **PAM-16 thresholds must be built structurally**, not as `t*2m`: non-saturating shifts for
   `t2/t4/t8`, then **saturating** adds for `t6/t10/t12/t14`, with `t14` from the already-saturated
   `t6`. Latent on these vectors but wrong at higher magnitudes.

### Debugging note

The per-bit mismatch histogram was the single most useful diagnostic -- but it also misled once.
At shift 6 it showed 97.5% of errors on b3, which looked like a b3-specific bug; in fact `est` was
astronomical there so every level pinned to +-15 and the other bits agreed *by accident*. Testing
across `output_shift` separated the artifact from the real fault immediately. **Sweep the shift
before trusting a per-bit histogram.**

### Harness limitation

`hexagon-sim` does not propagate host environment variables into the simulated program, so
`getenv("OAI_LBEST_PAT256")` inside the kernel always sees the default. Pattern 0 therefore cannot
be selected from the shell -- it needs a `-D` or an argv path. Pattern 1 is the production default,
so this is not currently blocking.

## 6j. Stage-1 offload plumbing: written, both sides compile

Files, mirroring `nrLDPC_decoder_hexagon/`:

    inc/inner_rx_hexagon.idl          FastRPC surface: worker_start / worker_stop only
    inc/inner_rx_hexagon_queue.h      the dspqueue wire contract
    src/inner_rx_hexagon_imp.c        DSP: spinning worker + per-slot pipeline
    src/inner_rx_hexagon_arm.c        ARM: rpcmem, queue, submit/poll
    src/inner_rx_hexagon_arm.h        the ONLY header OAI sees

`qaic` generates the stub/skel/header from the IDL cleanly. The DSP side compiles with
`hexagon-clang -mv73 -mhvx -mhvx-length=128B -mhvx-ieee-fp`; the ARM side with the aarch64 cross
compiler.

### Why the FastRPC surface is two calls

Per-slot work does **not** go through FastRPC. `worker_start` blocks on the DSP, which imports the
dspqueue once and then polls `dspqueue_read_noblock()`, so a slot submission costs no syscall and
fires no doorbell. A synchronous RPC per slot would spend a meaningful slice of a 500 us budget in
call overhead. `worker_stop` exists only for symmetry -- ARM actually terminates the worker with an
`INNER_RX_QMSG_STOP` packet, as the LDPC offload does.

### No copies

Every buffer is rpcmem/ION and mapped into both address spaces. `inner_rx_hex_buffers()` hands the
caller the pointers so `nr_ulsch_extract_rbs()` can extract *straight into* them. At ~1.68 MB in
and ~944 kB out per slot, a copy-based interface would need >5 GB/s.

### Two constraints that fell out of the SDK, not the design

1. **This skel requires SIGNED PD.** VTCM is mandatory, not an optimisation -- `Q6_vscatter` (the
   demap) only works on VTCM, so unlike the LDPC skel there is no malloc fallback. And including
   `HAP_compute_res.h` puts weak `compute_resource_*` symbols in the skel's dynsym, which the
   IQ-9075 RTLD rejects at dlopen time in unsigned PD. The LDPC skel guards that include behind
   `-DLDPC_HEX_VTCM`; we cannot, so unsigned PD is simply unavailable for inner RX.
2. **VTCM is acquired via `HAP_compute_res_acquire`**, not a `HAP_request_VTCM`-style call. ~394 kB
   of the 8 MB is enough for the worst case (273 PRB): rho/mag 52.5 kB, scFext 105 kB, rxC 26 kB,
   per-layer LLR staging 105 kB, codeword staging 105 kB.

### What stage 1 deliberately leaves on ARM

Channel estimation (~529 us/slot); `nr_ulsch_extract_rbs()` (~143 us/slot -- ARM hands over
already-extracted rxFext/chFext so no new kernel is needed); and the scrambling sequence, passed as
int16 +-1. That last one is the ugly part of this interface at ~944 kB/slot -- generating the Gold
sequence DSP-side, or passing it packed at 1 bit per LLR (~59 kB), is a stage-2 item.

### Not done yet

- **CMake integration.** The LDPC offload's `CMakeLists.txt` is the template (it drives `qaic`,
  builds the ARM `.so` and the DSP skel, and handles signing).
- **The OAI plug point.** `inner_rx()` is `static` inside `nr_ulsch_demodulation.c`, so unlike LDPC
  there is no existing shared-library seam. Stage 1 needs a gated branch in
  `nr_pusch_symbol_processing()`/`nr_rx_pusch_group_tp()` that, when the offload is enabled,
  extracts into the shared buffers, calls `inner_rx_hex_slot()` once per slot, and skips the ARM
  symbol-processing loop.
- **On-device test.** Blocked on CDSP FastRPC (`~/qcom-cdsp-fastrpc-issue.md`) unless run on the
  shipped `-dirty` kernel.

## 7. Staging

| stage | deliverable | oracle |
|---|---|---|
| 0 | `gen_vectors` + scalar reference proven == fused golden on host | memcmp |
| 1 | scalar kernel compiled for v73, running under `hexagon-sim` | memcmp vs golden |
| 2 | **DONE** -- HVX compensation/Gram/mag, bit-exact, 315.6 us/slot | memcmp |
| 3 | HVX ML LLR (float seed, per §5a) | memcmp |
| 4 | register-resident 2-layer tile (§4c), `TILE` swept 64/96 | memcmp + cycles |
| 5 | FastRPC/dspqueue wiring, `rxdataF` in shared memory (§3) | ulsim BLER + wall |
| 6 | int8 LLR output, DSP-side scramble generation | BLER |

Stages 2, 3 and the demap are done and bit-exact; see 6b, 6c, 6g.

Stages 0-4 need no DSP hardware. Stage 5 is where the CDSP kernel issue bites; it can be done
on the shipped `-dirty` kernel meanwhile.

## 8. Open questions

- **Where does the 4651 µs actually go** inside the L-best 64QAM kernel — seed solve, candidate
  metrics, or the LLR reduction? Stage 1 under `hexagon-sim` gives a per-phase cycle breakdown
  cheaply; do that before optimizing anything.
- **Is 4 HVX units of parallelism usable per slot**, or does per-symbol dependency on the shared
  `chFext` serialize it? The symbols are independent given the estimates, so it should scale —
  needs confirming.
- **Does the 2-layer case even occur** in the traffic we care about? The measured prize assumes
  MCS 20 / 273 PRB / 2 layers. If real UL stays at 1 layer, the LDPC offload matters far more
  than this does (§1).
- **`nvar`/`log2_maxh` handling** — currently computed on ARM in `rx_pusch_init` per symbol
  group. Cheap, but it is an ARM→DSP dependency per slot that the interface must carry.

---

## §8 First hardware bring-up on the CDSP (2026-08-23)

Run on the SHIPPED vendor kernel (`6.18.21-g7368c42b9cca-dirty`, UKI
`/efi/EFI/Linux/linux-iq-9075-evk.efi`), because CDSP FastRPC does not work on
our own builds — see the separate CDSP writeup. Confirmed working there:
`/dev/fastrpc-cdsp` exists and the two compute domains announce 12 and 10
`compute-cb` channels, against zero on our kernel.

Control experiment first, and it is worth always doing: the known-good LDPC
offload still runs on this board (BLER 0/5, 559 us DSP compute, **1459 MHz**).
That proved the environment — signed PD, VTCM, dspqueue, TURBO — before any
inner-RX debugging, so every failure below was ours.

### Five real defects, in the order they surfaced

1. **URI missing `&_dom=cdsp`** -> `remote_handle64_open` fails `0xe`.
   fastrpc >= 1.0.4 on Linux HLOS needs the domain in the URI and qaic does not
   emit it. The LDPC stub documents this; the inner-RX stub had not copied it.

2. **Buffers never registered with the DSP** -> `dspqueue_write_noblock` fails
   `0x48` = `AEE_ENOSUCHMAP`. `rpcmem_alloc` + `rpcmem_to_fd` is not enough; a
   packet may only reference buffers that have been `fastrpc_mmap`'d. The
   omission surfaces at the WRITE, far from its cause.

3. **Unbounded response spin.** `for(;;)` with `continue` on `AEE_EWOULDBLOCK`
   and no deadline. When the DSP died, a real-time DU thread span forever.
   Now bounded, with a host-side dspqueue error callback — previously NULL, which
   made a DSP PD fault completely invisible.

4. **Per-symbol RE counts read before they exist.** The gate read
   `pv->ul_valid_re_per_slot[]` / `llr_offset[]`, but those are filled by the
   native dispatch it replaces — so they were zero on the first slot and stale
   after. Every slot declined silently (no valid REs => nothing to extract). The
   gate now computes them with the same recurrence and writes them back.

5. **`chest_time == 0` was accepted and would have been wrong.** The interface
   carries ONE symbol's worth of chFext; with `chest_time == 0` each symbol uses
   a different DMRS symbol, the extraction overwrites the same slot per symbol,
   and the DSP would apply the last symbol's channel to the whole slot. Now
   refused. `nr_ulsim -i 0,1` selects `chest_time = 1`.

### The remaining blocker: kernel stack vs the FastRPC thread

Measured frames (`hexagon-clang -fstack-usage`, `-O3 -mv73 -mhvx`):

| kernel | stack |
|---|---|
| `inner_rx_llr64_lbest_hvx` | **15,616 B** |
| `inner_rx_llr256_lbest_hvx` | **27,264 B** |
| `inner_rx_demap_hvx` | 256 B |
| stage-1 kernels | <= 64 B |

The FastRPC invocation thread gets **16 kB**. The 64QAM kernel overflows once
caller frames are added; 256QAM overflows outright. `hexagon-sim` never caught
this because the simulator hands out a large stack — a whole class of bug the
harness structurally cannot see.

The symptom is maximally misleading: the PD dies mid-kernel, no response is
queued, and the blocking `worker_start` returns `AEE_EBADSTATE`, which reads as a
dspqueue problem. It cost most of a session. What finally localised it was a
**progress marker in an UNCACHED shared page** (`bufs[4]`), stamped per phase by
the DSP and read by ARM after the failure — the only channel that survives a PD
fault, since FARF is not readable here and the kernel log stays silent. It
reported `phase 4 (llr) at symbol 0, len=1638` immediately. The page must be
uncached: cache maintenance is driven by packet flags, so with no response packet
ARM reads a stale line and the marker falsely reads as "never started".

**Both standard ways to get a bigger stack break queue delivery**, verified
separately — the DSP imports the queue and the READY handshake succeeds, but slot
packets never arrive:

| approach | import + READY | slot packets |
|---|---|---|
| default FastRPC thread, 16 kB | ok | **delivered** (then dies in kernel) |
| `remote_session_control(FASTRPC_THREAD_PARAMS)`, `domain=CDSP_DOMAIN_ID` | ok | never arrive |
| same, `domain=-1` | ok | never arrive |
| own `qurt_thread_create`, 256 kB stack | ok | never arrive |

Priority is excluded: the created thread inherits **192**, the FastRPC default,
and reporting it back through READY confirmed that. The own-thread path is kept
but gated OFF by default, since a worker that cannot see packets is worse than
one with a small stack.

So the fix is to **fit the kernels into 16 kB**, not to enlarge the stack. The
frame is dominated by declared vector arrays — `max0[6]`/`max1[6]` 1536 B,
`met[3][3]` 1152 B, `pz1..pr` 1280 B, `tmpout` 1024 B, `r[8]` in `store_t8`
1024 B — plus vshuff spills. Moving the scratch arrays into VTCM (which is
L1-fast, so this is close to free) should recover ~5-6 kB; the rest needs the
L-best candidate set restructured to keep fewer vectors live. Every change must
be re-validated bit-exact against the ARM kernels in the harness.

Until then the offload latches itself off after one failed slot rather than
paying the bounded timeout every slot, and `nr_ulsim` still reports `PUSCH test
OK` with the native path unchanged (25205 us / 15966 symbol / 13295 LLR).

### Also needed, and NOT yet ported

Only the **2-layer 64QAM and 256QAM** L-best detectors exist. The gate refuses
everything else, so these fall back to native rather than computing a wrong
answer, but they are real gaps:

- **single-layer** (all modulation orders) — the 1-layer path is where LDPC
  decode dominates and inner RX is ~1% of RX, so this matters least for
  throughput but is needed for coverage
- **2-layer QPSK (Qm=2)** and **2-layer 16QAM (Qm=4)** — needed for low-MCS and
  for any BLER sweep that walks MCS from 0

---

## §9 The offload runs on hardware (2026-08-23, later)

`nr_ulsim -n10 -R 273 -m 20 -W 2 -y 2 -z 4 -i 0,1` on the shipped kernel:

```
inner RX offload ACTIVE: backend v2, 452088 LLRs,
                         phases inv=126 mrc=675 llr=1197 demap=4922 us
```

452,088 LLRs is exactly G. `RX PUSCH LLR` drops to 0 (the native kernel is not
called), the CRC passes on every trial, and `errors_scrambling` (1221/4520880)
sits in the same band as the native runs (880-1073/4520880), so the DSP's LLRs
are right.

| 10 slots, 273 PRB, MCS 20, 2 layers, 4 Rx | total RX | symbol proc | LLR |
|---|---|---|---|
| native, default full-ML | 24,791 us | 15,738 | 13,281 |
| **CDSP offload** | **18,943 us** | 10,233 | 0 |
| native, L-best (`OAI_LBEST=1 OAI_FUSE=1 OAI_LBEST_PAT=2`) | **14,583 us** | 5,533 | 4,652 |

So the offload beats the default CPU path by 1.31x and is still 1.30x SLOWER
than the L-best CPU path, which is the honest baseline to beat.

### What made it work

1. **Kernel stack off the stack.** The working sets moved into file-static
   scratch (`inc/inner_rx_llr_scratch.h`), taking the frames from 15,616 ->
   9,856 B (64QAM) and 27,264 -> 11,648 B (256QAM), both now under the 16 kB
   FastRPC thread. Verified neutral in the harness: identical mismatch counts,
   identical instruction count, same speed -- because those arrays were already
   being spilled. This is the same shape as the LDPC skel, whose cnProcBuf /
   bnProcBuf were never on the stack either.

   File-static rather than a caller-passed pointer: one worker thread, one call
   at a time, and it keeps the signature unchanged so the skel, the plumbing and
   the simulator harness need no edits.

2. **`REF | DEREF` on the response packet.** The DSP's response referenced its
   output buffer with `REF | DEREF | FLUSH_SENDER | INVALIDATE_RECIPIENT`. REF
   adds a reference and DEREF removes one; passing both is self-cancelling, and
   the write never completed. Our buffers are `fastrpc_mmap`'d for the session
   lifetime, so there is no reference count to maintain -- cache flags only, as
   the LDPC skel does. The request path had the mirror-image bug: ARM sent REF on
   every slot with no matching DEREF, which would have climbed without bound.

   This code had never executed before, because every earlier run died in the LLR
   kernel first. Fixing the stack simply exposed the next untested layer.

### CORRECTION to §8: the diag page is unreliable, and two conclusions were wrong

§8 reported that enlarging the DSP thread stack "breaks queue delivery", based on
`FASTRPC_THREAD_PARAMS` and `qurt_thread_create` runs where the diag page said
the DSP never entered the slot. **That was an instrumentation artifact.** The
uncached diag page does not reliably reflect DSP writes -- with the working build
it read as "never started" for slots that had in fact completed. Both of those
experiments most likely completed the slot and then hung in the same broken
response write fixed above.

So: the claim that a larger stack breaks delivery is NOT established, and neither
is "the queue must be read by the FastRPC invocation thread". Both were
misdiagnoses. They no longer matter -- the frames now fit 16 kB, which is a
better answer than enlarging the stack -- but the record should not stand.

**The reliable channel is a queue packet, not shared memory.** `irx_progress()`
(compiled out via `IRX_PROGRESS_PACKETS`) writes one small response per phase.
That is what actually localised the state: it showed `slot_inv` then
`sym_loop -> llr -> demap -> descramble` marching through symbols to `DONE`,
proving the pipeline ran when the diag page claimed it never started. Packets
already in the queue arrive even when the PD dies. Leave the diag page for the
crash case only, and do not trust its silence.

### Next, in order

1. **The demap phase is 4,922 us against 120 us simulated -- 41x.** It is the
   whole gap to the L-best CPU path. Almost certainly the `memcpy` of the staged
   codeword out of VTCM into the shared LLR buffer (904 kB/slot) plus the
   response's cache maintenance, neither of which the simulator models. Options:
   scatter straight into the shared buffer (needs a non-VTCM scatter path), a
   vector copy instead of scalar `memcpy`, or DMA. Fix this before anything else.
2. `llr` at 1,197 us/slot vs 1,437 simulated is close enough to trust; `inv` and
   `mrc` (126 + 675) are also in line. Only the demap is anomalous.
3. The harness still reports the PRE-EXISTING mismatches (144/39312 LLRs in the
   final partial block, 656/39312 in the HVX demap) -- identical at HEAD, so not
   caused by any of this work, but real and still unfixed. They are small enough
   that the CRC passes at SNR 30; they should not be left.
4. Single-layer, 2-layer QPSK and 2-layer 16QAM detectors remain unported.

---

## §10 The LLR/demap mismatches, root-caused (2026-08-23)

§8/§9 recorded "144/39312 LLRs differ, 656 in the demap" as a pre-existing
unexplained failure. Two separate bugs; one is fixed, one is characterised.

First, a trap: the harness golden must be generated with the SAME gates the HVX
kernel implements. `gen_vectors` with `OAI_LBEST` unset emits a FULL-ML golden,
against which the L-best HVX kernel differs in 99.98% of LLRs -- a number that
looks catastrophic and means nothing. Always:

    OAI_LBEST=1 OAI_LBEST_PAT=0 ./gen_vectors vec.bin <length> 4 6 6 1

`stub.c`, which `gen_vectors` needs, was missing from the tree and is now
committed -- the generator could not be rebuilt at all.

### Attribution, by choosing lengths that separate the block boundaries

The HVX kernels block at 64 REs, the ARM reference tiles at 96 and vectorises 16
REs at a time. Picking lengths that make each boundary partial independently:

| length | buffer_len | HVX 64-tail | ARM 96-tile | ARM 16-group | LLR | demap |
|---|---|---|---|---|---|---|
| 3264 = 51x64 = 34x96 | 3264 | - | - | - | exact | exact |
| 3328 = 52x64 | 3328 | - | partial | - | exact | exact |
| 3360 = 35x96 | 3360 | 32 | - | - | **exact** | 320 wrong |
| 3280 = 205x16 | 3280 | 16 | partial | - | **exact** | exact |
| 3272 | 3280 | 8 | partial | partial | 96 wrong | 96 wrong |
| 3276 | 3280 | 12 | partial | partial | 144 wrong | 144 wrong |

Two conclusions fall straight out:

**The LLR kernel's 64-RE tail is CORRECT.** Length 3360 has a 32-RE tail and is
bit-exact; 3280 has a 16-RE tail and is bit-exact. The tail path was the obvious
suspect and it is not guilty.

**BUG 1, FIXED: the demap scattered a full 64 REs for the final partial block**,
writing up to 52 REs past the codeword. `Q6_vscatter`'s `range` did not save us.
It is a VTCM overrun, and in the harness it landed on the adjacent scramble
buffer, so the descramble then corrupted the codeword from index 0 -- which is
exactly why the failure presented as "the demap is wrong everywhere" (first
mismatch at 0) rather than "the demap is wrong at the end". Fixed with a
per-vector predicate (`rem - first < 8` masks the partial vector, `first >= rem`
skips whole ones). Costs 120.2 -> 123.9 us/slot, 3%. This mattered in production:
every symbol is partial (3276 % 64 = 12, DMRS 1638 % 64 = 38). On hardware
errors_scrambling dropped 1221 -> 931 per 4520880, back into the native band
(880-1073).

**BUG 2, characterised but NOT root-caused: mismatches = (length % 16) * 12
LLRs**, always in the final partial 16-RE group, deterministic, and identical in
value run to run (RE 3264 bit 0: HVX 8192, reference 29165). Equivalently it
appears exactly when `buffer_length != length` -- the same condition, since
`buffer_length = ceil_mod(length, 16)`, so the two cannot be separated by
experiment. 8192 is `NR_LBEST_LLR_SAT`, the documented fallback the kernel emits
when a bit-subset is empty, so the HVX kernel is deciding "no candidate" where
the reference finds one.

There is a contradiction still to resolve, and it is the thread to pull:

  - RE 3264's HVX result DEPENDS on the tail size: with `length` 3280 (n=16) it
    matches the reference; with 3276 (n=12) it emits the fallback. Same input
    data, same stage-1 outputs (verified bit-exact for all six arrays), same
    store path (n=16 takes the tmpout+memcpy branch too).
  - Yet it does NOT depend on the pad VALUE: replacing the zero padding with a
    replication of the last valid RE reproduced the failure byte for byte, same
    max|diff| and mean, which rules out cross-lane contamination.

Something in the block depends on `n` without depending on what the pad lanes
contain. Resolve that and bug 2 falls. Impact meanwhile is small and bounded:
12 of 3276 REs on a data symbol, 6 of 1638 on a DMRS symbol -- ~0.4% of LLRs,
which the code absorbs at SNR 30 (CRC passes, BLER 0).

---

## §11 Bug 2 root cause: the CPU kernel's tail uses a DIFFERENT detector

Not a Hexagon bug. `nr_lbest_qam64_simd.c.inc`:

```c
  for (; re + NRLB_N <= length; re += NRLB_N) {   /* full vectors: 3x3 GRID */
      ...
  }
  if (re < length)                                 /* leftover: LIST L-best */
    nr_qam64_llr_2layer_lbest_q15_layer(..., length - re, 9);
```

The vector body implements the **grid** given by `pattern`: 3 I-levels x 3 Q-levels
around the seed, per-axis maxima, per-bit max-log over that grid. The tail calls
`nr_qam64_llr_2layer_lbest_q15_layer(..., L = 9)`, which is the **candidate-list**
L-best: it builds the 9 constellation points NEAREST to x_hat1 by sorting
`cand_d = dI*dI + dQ*dQ` and reduces over that list.

Nine grid points are not the nine nearest points. The two produce different LLRs,
so the last `length % NRLB_N` REs of every symbol are detected by a different
algorithm from the other 99.6%.

Everything measured follows exactly. NRLB_N = 16 for w256, so the divergence is
`(length % 16)` REs x 2 layers x 6 bits:

    length 3276  ->  12 * 12 = 144 LLRs    (measured: 144)
    length 3272  ->   8 * 12 =  96 LLRs    (measured:  96)
    length 3264, 3280, 3328, 3360 (all % 16 == 0) -> 0   (measured: bit-exact)

Proof that the reference is the one that moves, not us:

  1. An n-dependence probe in the harness runs the HVX kernel twice on the SAME
     input arrays with `length` 3276 and 3280 and compares REs [3264, 3276).
     IDENTICAL -- the HVX kernel's output for an RE does not depend on the tail
     size. It applies the grid uniformly, so it is self-consistent.
  2. Diffing the two golden files for those same REs shows 144 differing LLRs
     starting exactly at RE 3264. The ARM reference gives a DIFFERENT answer for
     the same RE depending only on `length`:

         RE 3264 layer 0, len 3276:  29165  -7438   8192   8192 -10957 -10958
         RE 3264 layer 0, len 3280:   8192  -8192  -8192  -8192  15808  -4888

     Note `-32768` appears in the len-3276 golden (RE 3264 layer 1 bit 5): that is
     the raw SENT sentinel reaching the output, which cannot happen in the grid
     path -- it substitutes +-NR_LBEST_Q_LLR_SAT wherever max0/max1 is still SENT.
     The list path's own sentinel handling does not cover the same cases.

So the HVX port is correct and the golden is wrong. THE HEXAGON SIDE NEEDS NO
CHANGE for bug 2.

### This is a live CPU bug, and 256QAM has it too

`OAI_LBEST=1` is the configuration we recommend for the CPU path (1.86x total RX),
so this is in production today: the last 12 REs of every 273-PRB data symbol and
the last 6 of every DMRS symbol get LLRs from the wrong detector, sometimes an
unsubstituted sentinel. ~0.4% of LLRs -- absorbed at high SNR, but it is real
degradation at the margin and it is silent.

`nr_lbest_qam256_simd.c.inc` is built the same way:

```c
  nr_qam256_llr_2layer_lbest_q15_layer(..., length - re, (pattern == 3) ? 256 : 25);
```

a 5x5 grid body against a 25-nearest list tail. Same bug, same shape.

### FIXED (commit "NR PHY: L-best SIMD tail used a different detector")

Option 1 below was implemented in both kernels: run the grid over one more
vector with zero-padded staging and store only the valid REs. Results:

| check | before | after |
|---|---|---|
| ARM self-consistency (len 3276 vs 3280, shared REs) | 144 differ | **0** |
| harness 64QAM, length 3276 | 144 wrong | **bit-exact, PASS** |
| harness 256QAM, length 3276 | 193 wrong | **1** (see below) |
| lengths % 16 == 0 (3264/3280/3328/3360) | exact | exact |

The 256QAM residual is ONE LLR at RE 1316 -- mid-array, not the tail -- differing
by 1 (-32768 vs -32767), an axisLLR saturation edge that is present with the
unpatched kernel too. 193 - 1 = 192 = 12 REs x 16 LLRs, exactly the tail, so the
fix removed precisely what it was meant to.

On-board (A78C, 10 slots, 273 PRB, 2 layers, 4 Rx): 64QAM MCS 20 L-best
14,583 -> 14,288 us total RX (LLR 4,652 -> 4,484), 256QAM MCS 24 passes. Slightly
FASTER, since a vector iteration replaces a scalar per-RE loop.

Two implementation notes worth keeping:

  - Zero-pad into staging, do NOT over-read the caller's buffers. For
    NRLB_W == 512 the loads would run up to 31 REs past `length`, past the
    ceil_mod(rb*12,16) padding callers provide.
  - Keep exactly ONE call to nrlbw_store_llr. Its w512 variant must be unrolled
    for its lane-extract immediates to stay compile-time constants; a first
    version of the fix used a store_llr_partial() helper and thereby added two
    more "last argument must be a 2-bit immediate" errors to the pre-existing
    GCC 13 + simde w512 failure. Retargeting the single call at a temp avoids it.

Also correcting §11 above: the `-32768` seen in the pre-fix golden is NOT proof
of a leaked sentinel. 81 of them remain after the fix, so -32768 is a legitimate
saturated LLR from the grid path. Only 4 of the 144 were sentinel-related. The
evidence for the bug is the algorithm difference plus the self-consistency test,
not that value.

### Fix options as originally written (option 1 is what was done)

1. **Masked final vector.** Run the grid body over one more vector and store only
   `length - re` REs, exactly as the HVX kernel does. Bit-exact with the body by
   construction, and the cheapest correct answer. Needs the loads to tolerate
   reading up to NRLB_N-1 REs past `length`; the caller's buffers are
   `ceil_mod(rb*12, 16)` so for w256 that padding already exists, but w512 would
   need checking.
2. **A scalar grid tail** mirroring the body's candidate construction, replacing
   the list call. Slower per RE but no over-read.

Option 1 is preferred and matches what the HVX kernel already does. Left for a
decision because it changes LLR values on the CPU path that everyone runs -- for
the better, but it should be a deliberate change rather than a side effect of
Hexagon work.

---

## §12 The offload beats the CPU L-best path (2026-08-23)

50 slots, 273 PRB, MCS 20, 2 layers, 4 Rx, `-i 0,1`, shipped kernel:

| | total RX | symbol proc | decode |
|---|---|---|---|
| native, default full-ML | 24,791 us | 15,738 | 5,430 |
| native, L-best (`OAI_LBEST=1 OAI_FUSE=1 OAI_LBEST_PAT=2`) | 14,312 us | 5,312 | 5,373 |
| **CDSP offload** | **12,474 us** | **3,413** | 5,364 |

1.15x against L-best, 1.99x against the default. 50/50 CRCs pass.

### MEASUREMENT TRAP: amortise the FastRPC init

At `-n10` the same build reported 15,1xx us total and 6,3xx us symbol
processing, i.e. LOSING to L-best. That was the FIRST SLOT's one-time setup --
FastRPC session open, rpcmem allocation, 5x fastrpc_mmap, VTCM acquire, worker
start, ~35 ms -- averaged into ten trials. It inflated symbol processing by
~2.9 ms/slot and hid a win as a loss. Use `-n50` or more for any offload
measurement, and treat a first-slot-inclusive average as meaningless. The lazy
init also sits INSIDE the measured region because it happens on first use in
nr_rx_pusch_group_tp; moving it to configuration time would remove the trap.

### Where the time now goes

DSP, per slot (2,442 us total):

    invariant 125   MRC 678   LLR 1,205   scatter 40   descramble 410   copy-out 0

ARM, per slot (~2,868 us of the 3,413 symbol-processing):

    extract 153   submit+wait 2,642   llr copy-out 73

The wait is 2,642 us against 2,442 us of DSP compute, so FastRPC/dspqueue
round-trip overhead is only ~200 us. The ARM busy-polls for the whole DSP
duration, which is right for a latency benchmark but wrong for a DU: that core
is doing nothing for 2.4 ms. Overlapping it (submit, go do other work, collect)
is the next structural win, worth more than any remaining kernel tuning.

### Two things that were NOT worth what I assumed

  - **The scramble copy.** Predicted milliseconds; measured ~90 us. The sequence
    is slot-invariant (nr_codeword_unscrambling_init takes rnti / q /
    data_scrambling_id and a length, no slot or frame, and gold_cache already
    caches the packed sequence), so it is now filled ONCE, keyed on c_init, and
    the buffer's cache flush is skipped when unchanged. Correct, kept, but worth
    ~0.1% not the 25% I guessed. Packing it 1 bit/LLR would buy nothing on top.
  - **The llr copy-out.** 73 us for 904 kB. Also not worth chasing; it
    disappears anyway when the decoder reads the shared buffer under stage-2
    fusion.

Remaining DSP-side headroom is the LLR kernel (1,205 us of 2,442). Everything
else is already under 700 us.

---

## §13 VTCM budget for the fused stage-2 fan-out (measured, not assumed)

Queried on the part via `HAP_compute_res_query_VTCM()`, reported in the skel's
READY packet:

    VTCM total     8,388,608 B (8.00 MB)   one 8 MB page
    VTCM available 7,340,032 B (7.00 MB)   largest contiguous page 4 MB

Two things that matter more than the headline number:

  - **Allocation is granular at ~1 MB.** We hold 394,624 B and 1 MB of the 8 MB
    is gone. So do ONE acquire for the whole fused working set and carve it by
    hand (as irx_vtcm_setup already does), never one acquire per worker thread --
    N separate acquires could cost ~1 MB each and would blow the budget at a
    width VTCM can otherwise absorb easily.
  - **Largest contiguous page is 4 MB, not 7.** A single-page request is bounded
    by 4 MB. The code already retries with single_page = 0, so >4 MB is possible,
    but a design that needs one contiguous block should stay under 4 MB.

### The budget

LDPC per decoder is cn_msg + bn_msg only = 2 x NR_LDPC_NUM_EDGE_BG1(316) x
NR_LDPC_ZMAX(384) = **237.0 kB**. llrRes and llrProcBuf (27 kB each) deliberately
stay in heap: the LDPC skel documents that they are read by scalar memcpy in the
gather, and scalar reads of VTCM bypass L1/L2 -- the same lesson the 4,486 us
copy-out taught us here, already written down there.

    shared     : invariant 153.8 kB + slot codeword 883.0 kB   = 1036.7 kB
    per thread : rxC 25.6 + tl 102.5 + LLR scratch 18.8 + LDPC 237.0 = 383.9 kB

| N threads | total | vs 4 MB single page | vs 7 MB available |
|---|---|---|---|
| 1 | 1.39 MB | fits | fits |
| 2 | 1.76 MB | fits | fits |
| **4** | **2.51 MB** | **fits** | fits |
| 6 | 3.26 MB | fits | fits |
| 8 | 4.01 MB | needs >1 page | fits |

**VTCM is NOT the binding constraint.** At 4 threads we use 2.51 MB, 63% of even
the conservative single-page limit. The fan-out width will be set by HVX contexts
(4 per CDSP), not by memory.

Note the per-thread `cw` staging buffer (102.5 kB) is gone from that table: fused,
the demap scatters straight into the shared slot codeword in VTCM, so there is no
per-thread staging and no DDR round trip at all. That also removes the
descramble's DDR store -- it becomes an in-VTCM pass again, which is what the
LDPC decode wants.

---

## §14 Not busy-waiting: measured, and it is a trade not a win

The ARM side blocked in a `dspqueue_read_noblock` spin for the DSP's whole
~2.5 ms. Replaced with `dspqueue_read(..., timeout_us)` (sleeps in the kernel)
plus `dspqueue_write_early_wakeup_noblock()` from the skel, and A/B'd from one
binary via `OAI_INNERRX_SPIN`:

| wait policy | symbol proc | total RX | early-wakeup WAIT_TIME | MISSES |
|---|---|---|---|---|
| spin | **3,336 us** | **12,307 us** | 120 us | 0 |
| sleep, hint 190 us (1 symbol out) | 4,166 us | 13,191 us | 0 us | 0 |
| sleep, hint 570 us (3 symbols out) | 4,016 us | 13,206 us | 422 us | 0 |

So **sleeping costs ~830 us/slot** of added latency, and the early-wakeup
mechanism claws back only ~150 us of it -- by spinning 422 us in the wakeup loop,
which is the core time we were trying to release. The counters say the tuning is
right, not broken: MISSES is 0 at both settings (never fired too early), and
WAIT_TIME moves 0 -> 422 us exactly as the hint moves earlier. The trade is
roughly 1:1 -- every microsecond of latency you reclaim costs a microsecond of
core occupancy.

### So what does the ARM actually do with the time?

Nothing, in `nr_ulsim`: with `-C1` there is no other thread wanting the core, so
the simulator can only ever measure the COST of sleeping and never the benefit.
That makes it the wrong instrument for this decision, and the numbers above
should not be read as "spinning is better".

On a DU the freed core has an obvious consumer: **DL TX**, which is the known ARM
bottleneck here (the DL work found the platform TX-bound, not RX-bound). Handing
L1_rx_thread's core back for 2.4 ms per UL slot is worth far more than 0.8 ms of
UL slot latency, provided the slot budget has that 0.8 ms of slack.

Default is therefore SLEEP with the 570 us hint; `OAI_INNERRX_SPIN=1` restores
the busy-poll for latency work and for A/B-ing on the real DU.

### What a fuller overlap would need, and why it is not done here

OAI's `nrLDPC_coding_interface_t` is SYNCHRONOUS -- `decoder` and `encoder`, no
enqueue/collect split -- and even the hardware-accelerator path spins inside the
call (`nrLDPC_coding_aal.c` enqueues to BBDEV then dequeues in a loop). So there
is no existing async plumbing to inherit; blocking inside the call is the house
pattern, and sleeping instead of spinning is the whole of what can be done
without restructuring.

A real submit/collect split would mean: submit inner-RX + decode for slot N,
return from `rx_func`, and collect at a defined later point before the UL
indication deadline. The mechanism exists -- `dspqueue_create()` takes a host
packet callback we currently pass NULL for, and the framework invokes it on its
own thread when the response lands. Two cautions if anyone builds it:

  - that callback runs on a framework thread, so calling OAI's `NR_UL_indication`
    (and therefore MAC) from it is not safe. It should only signal; a collector
    (or L1_rx_thread at a later point) does the indication.
  - CRC/rx indications must still reach MAC in slot order, so the collect point
    has to be ordered even though completions need not be.

Worth doing only if the 0.8 ms proves too expensive on the real DU, or once the
stage-2 fan-out shrinks the DSP time to ~0.6 ms and the wait stops dominating.

---

## §15 The 70% throughput operating point, and why the LDPC comparison is blocked

`ldpctest` numbers are per code block at a chosen SNR; the number that matters is
the end-to-end slot cost where a real system operates. Found by sweeping
`nr_ulsim` (273 PRB, MCS 20, 2 layers, 4 Rx, HARQ enabled):

| SNR | round-0 BLER | avg rounds | eff. throughput |
|---|---|---|---|
| 12.0 | 1.00 | 2.00 | 50% |
| **12.6** | **0.55** | **1.55** | **72.5%** |
| 13.2 | 0.00 | 1.00 | 100% |

So the ~70% point is **SNR 12.6 dB**, and the waterfall is sharp -- barely 1 dB
from 50% to 100%. ARM ULSCH decode there is **10,230 us/slot** against
8,760 us at 100% throughput: the operating point costs ~17% more decode than the
high-SNR case, because 55% of first transmissions fail and those code blocks run
to the iteration limit. Measuring the decoder at SNR 30 understates it.

### The Hexagon LDPC cannot be measured end to end yet

`--loader.ldpc.shlibversion _hexagon` fails with
`undefined symbol: nrLDPC_coding_init`. This is not a bug, it is documented in
nrLDPC_decoder_hexagon/CMakeLists.txt: the non-SDK cross-compile path
deliberately omits `ldpc_segment` and `ldpc_gen_HEADERS`, because they need
host-native generator executables (`ldpc_generators`, `generate_T` -> `_check_vcd`)
that cannot run in a cross build. The consequence, stated there: the resulting
library exports only the four legacy symbols (`LDPCinit`, `LDPCshutdown`,
`LDPCdecoder`, `LDPCencoder`) used by ldpctest and nrLDPC_load.c, and NOT the
TB-level `nrLDPC_coding_*` the production softmodem loads.

Prerequisite for the measurement, per that file:

    cmake -B build-native . && cmake --build build-native --target ldpc_generators generate_T
    cmake -B build-dragonwing ... -DNATIVE_DIR=../build-native && cmake --build build-dragonwing

Until that two-step build exists, the LDPC offload is reachable only from
`ldpctest`, i.e. per code block, never in a slot context. Worth doing before any
more LDPC optimisation, because per-CB numbers cannot show the HARQ-weighted cost
that actually sizes the design.

### What the per-CB numbers do say

At matched rate 1/3 (the configuration our MCS 20 case selects -- verified:
BG=1 Z=384 C=30 E=15060 E2=15072 first_rE2=6, decoder R=13):

| SNR | ARM iters / us | Hexagon iters / us | ratio |
|---|---|---|---|
| 3 | 4.00 / 358.8 | 4.00 / 554 | 1.54 |
| 5 | 2.95 / 324.8 | 2.90 / 501 | 1.54 |
| 8 | 1.20 / 221.4 | 1.55 / 403 | 1.82 |
| 12 | 0.10 / 159.5 | 0.05 / 283 | 1.77 |

Early termination is NOT the gap -- iterations track ARM closely. The gap is a
fixed per-CB cost, and the phase breakdown at SNR 12 (0.1 iterations) locates it:

    scatter 126 us (44%)  cnProc 67 (24%)  bnProc 34 (12%)
    cnProcPc 27 (9%)  bnProcPc 22 (8%)  gather 9 (3%)   total 287

The rate-dematch **scatter into cnProcBuf is 44% of the decode** and independent
of iterations. For scale: our HVX vscatter demap moves 452,088 LLRs in 40 us
(0.088 ns/LLR); this scatter moves ~15,060 LLRs in 126 us (8.4 ns/LLR) -- about
**95x less efficient per LLR**, the same class of mistake as the 4,486 us VTCM
memcpy fixed in §9.

Two ways out, and the second is free: vectorise it, or fuse -- in stage 2 the
inner-RX demap scatters straight into cnProcBuf and the LDPC scatter disappears
entirely. At 126 us x 30 CBs = 3.8 ms/slot, that single term is worth more than
everything else on the LDPC side put together.

### §15a The LDPC integration blocker was stale documentation

The "needs a two-step NATIVE_DIR build" conclusion in §15 was wrong, and the
CMakeLists comment it came from is out of date:

  - `ldpc_generators` and `ldpc_gen_HEADERS` NO LONGER EXIST. In the current tree
    they appear only inside nrLDPC_decoder_hexagon/CMakeLists.txt itself -- as a
    stale Step-1 instruction and a permanently-false `if(TARGET ldpc_gen_HEADERS)`
    guard. `libldpc.so` links only `ldpc_segment` now.
  - The remaining host-native dependency is just the T tracer
    (`generate_T` -> `_check_vcd`) via `log_headers`, and the ordinary build
    already satisfies it -- `T_IDs.h` is generated in dragonwing_build.

So linking `ldpc_segment` into ldpc_hexagon just works, and with it the library
exports `nrLDPC_coding_init/decoder/encoder` as well as the legacy four. No
native build needed.

Second fix on top: nothing was calling `LDPCinit()`. It is invoked by the LEGACY
loader (nrLDPC_load.c, ldpctest); under the TB-level ABI the entry point is
`nrLDPC_coding_init()`, which comes from ldpc_segment and knows nothing about this
backend, so every decode failed with "pre-allocated buffers not ready". Now
initialised lazily on first decode, which works under both ABIs.

With both fixes `--loader.ldpc.shlibversion _hexagon` runs in nr_ulsim: the
FastRPC session opens, the spinning worker spawns, the DSP reports 1459 MHz.

**But the decode is WRONG under this path.** At SNR 13.4, where ARM decodes
cleanly, the Hexagon backend gives `n_errors 3/3` with ~5.8% residual bit errors
(79170/1356264) -- a failed decode, not a marginal one. The same decoder is
correct under ldpctest (BLER 0/20). So this is a parameter-marshalling difference
between the TB-level path and ldpctest, not a kernel bug. First things to check:
`numLLR=26112` is reported here, and 26112 = 68*384 while Ncb for BG1 Z=384 is
66*384 = 25344 -- the LLR count exceeds the circular buffer, so the rate-dematch
inputs the segment path supplies are probably not shaped the way this backend
assumes. Also worth checking Z/BG/R/rv and `abort_decode` handling.

Net: the end-to-end LDPC measurement at the 70% point is now one bug away rather
than blocked on a build process that no longer exists.

### §15b Why the Hexagon LDPC decodes correctly in ldpctest and fails in nr_ulsim

Not concurrency (single- and multi-threaded fail identically, and the residual
error count is stable at ~5.9% rather than scattering), and not `numLLR` -- both
paths report 26112, so the "exceeds Ncb" lead in §15a was wrong.

Dumping `t_nrLDPC_dec_params` from inside the backend on both paths:

| field | ldpctest (works) | nr_ulsim (fails) |
|---|---|---|
| BG / Z / R / numMaxIter | 1 / 384 / 13 / 5 | same |
| **Kprime** | **8448** | **8360** |
| outMode | 0 | 0 |
| **crc_type** | **0** | **1** |
| **check_crc** | **NULL** | **set** |
| numLLR | 26112 | 26112 |

**`Kprime` is never used by the Hexagon backend.** It appears nowhere in
ldpc_hexagon_arm.c, the IDL, the wire struct or the skel. With Kprime == K it does
not matter, and ldpctest always has Kprime = K = 22*Z = 8448 -- so ldpctest cannot
exercise this at all. Real PUSCH has Kprime = 8360 against K = 8448, i.e. **88
FILLER BITS**, which per 38.212 must be

  - fed to the decoder as known zeros (saturated LLR), not as unknown data, and
  - excluded from the decoded output.

The backend does neither, so 88 systematic positions are decoded as unknowns.
That is precisely a *systematic* failure with mostly-correct output: ~5.9%
residual BER, CRC fail, every trial, non-racy.

Fix: carry `Kprime` (and `crc_type`) in ldpc_hex_params_t, and on the DSP set the
filler LLRs to maximum confidence before the first iteration and truncate the
output to Kprime. Nothing in the kernels changes.

Worth noting how this hid: ldpctest is the only harness the backend had, and its
parameter space happens to exclude the one field that was unimplemented. A
backend can be "verified" at BLER 0/20 and still be unusable in the system.

### §15c The ulsim failure was the CONVERGENCE SIGNAL, not filler bits -- and there is a real coding loss underneath

§15b was wrong. Filler bits are handled by the CALLER, identically for both
decoders (nrLDPC_coding_segment_decoder.c):

    memset(z + Kprime, 127, rdata->F * sizeof(*z));   /* filler = known zero */

so the Hexagon backend never sees them differently. `Kprime` reaches the
reference decoder only inside `check_crc()`.

The actual integration bug is the success signal. The same caller does:

    int decodeIterations = LDPCdecoder(...);
    if (decodeIterations < p_decoderParms->numMaxIter) { accept }
    else { memset(rdata->c, 0, K >> 3); FAIL }

The reference satisfies that by breaking its iteration loop as soon as
`check_crc()` passes, returning a count below the maximum. This backend could
not: `check_crc` is a function pointer and cannot cross FastRPC, so the DSP
terminates on its own PARITY check, which is satisfied strictly later than the
CRC -- late enough that it routinely used the final iteration and returned
numMaxIter. OAI then discarded codewords whose bits were CORRECT.

Proven, not inferred: forcing the return below numMaxIter took nr_ulsim from
`n_errors 3/3` to `n_errors 0/5` on the same data, same bits.

FIXED by applying the reference's own criterion on the ARM side of the boundary,
where check_crc is callable: CRC pass -> return min(numIter, numMaxIter-1),
CRC fail -> return numMaxIter. Costs one CRC over Kprime bits per segment (a few
us against a ~300 us decode) and restores genuine failure detection. No wire
change, so it works with the skel already deployed -- which matters, because that
skel reports `skel v0` while the source is at v5 and the build-dsp tree no longer
configures (stale ASM compiler path). Rebuilding the skel needs the SDK cmake
path re-established.

### The remaining problem is a ~2.4 dB implementation loss

With the signal fixed, nr_ulsim still needs far more SNR through the Hexagon
decoder (273 PRB, MCS 20, 2 layers, 4 Rx, 10 trials):

| SNR | ARM r0 BLER / throughput | Hexagon r0 BLER / throughput |
|---|---|---|
| 13.0 | 0.00 / **100%** | 1.00 / 0% |
| 13.8 | - | 1.00 / 20% |
| 14.6 | - | 0.50 / 64% |
| 15.4 | - | 0.40 / 72.5% |

ARM is clean at 13.0 dB; Hexagon has not reached 100% by 15.4. That is a real
coding loss of 2.4 dB or more, and it is consistent with the earlier hint at
threshold (ldpctest BLER 0.15 vs ARM 0.05 at SNR 3, which 20 trials could not
resolve). It dwarfs the speed question: a decoder 1.5x slower is worth having, a
decoder 2.4 dB worse is not.

Prime suspects, in order: the min-sum scaling/normalisation, int8 saturation in
cnProc/bnProc, and the parity-check threshold. The harness to use is ldpctest
BLER-vs-SNR with enough trials to resolve tenths of a dB (thousands, not 20),
ARM against Hexagon at matched BG/Z/R/iterations.

CAVEAT on one of my own measurements: an instrumented run reported "6720
segments: crc ok 6720, bad 0", which cannot be reconciled with r0 BLER = 1.0.
The likely reason is `rdata->abort_decode` -- once a segment fails, OAI aborts the
remaining decodes for that TB, so failing segments may never reach the counter and
the tally is biased toward successes. Do not read that line as "every segment
decodes".

### §15d There was no 2.4 dB coding loss. It was a TB-wide abort flag.

§15c claimed a ~2.4 dB implementation loss in the Hexagon LDPC decoder. That was
WRONG, and the question that broke it open was "isn't the arithmetic the same as
the CPU?" -- it is.

A shadow comparison settles it: dlopen libldpc.so, run the reference decoder on
the SAME int8 LLR buffer, diff the outputs. On real receiver LLRs at SNR 13.0:

    shadow seg 1..30: 0/1056 bytes differ, iters dsp=5 ref=3

**Bit-identical**, over the full K>>3 bytes the caller copies, on every segment.
Only the iteration counts differ (dsp 4-5 on parity, ref 2-3 on CRC).

The real cause was one line in the ARM stub:

    if (ret >= (int32_t)p_decParams->numMaxIter)
        set_abort(ab, true);

placed BEFORE the output conversion, so `ret` was still the raw DSP iteration
count and the CRC had not been consulted -- p_out did not even exist yet.
`set_abort()` sets `ab->failed`, which is TB-WIDE: OAI checks it to abandon the
remaining code blocks of the transport block. So a DSP that merely used its last
iteration poisoned all 30 segments. That is exactly how every segment could
decode bit-identically to the reference, every segment CRC could pass, and the
transport block still fail -- the contradiction flagged at the end of §15c.

Fixed by deciding both the return value and the abort from the CRC, after the
output exists (with the iteration-count fallback kept for the legacy ldpctest
path, which passes check_crc = NULL). At SNR 13.0 that took the Hexagon path from
BLER 1.00 / 0% throughput to BLER 0.067 / 96.7%.

### What actually remains: ~0.3 dB from parity-vs-CRC termination

| SNR | ARM r0 BLER / thr | Hexagon r0 BLER / thr |
|---|---|---|
| 12.6 | 0.400 / 80.0% | 0.467 / 76.7% |
| 12.8 | 0.033 / 98.3% | 0.267 / 86.7% |
| 13.0 | **0.000 / 100%** | 0.067 / 96.7% |
| 13.4 | - | 0.033 / 98.3% |

Roughly 0.3-0.4 dB, and there is a clean explanation. The reference stops as soon
as the CRC passes; this decoder stops when the PARITY check is satisfied. Those
are not equivalent: hard decisions can be correct at iteration 2 -- CRC passes,
reference stops, success -- while parity is not yet fully satisfied, so this
decoder keeps going and BP settles on a DIFFERENT valid codeword by iteration 5.
A parity-satisfying codeword is a legitimate codeword; it just is not the
transmitted one. Once parity is satisfied further iterations cannot help, so the
loss is structural to the criterion, not to the arithmetic.

That makes DSP-side CRC-24 the right next step, and now for a measured reason
rather than a guessed one: it should recover the ~0.3 dB AND cut iterations
(4-5 -> 2-3), i.e. correctness and speed from one change. Note this reverses the
§11-era retraction: CRC termination does matter, just not for the reason first
given.

Also of note, since it was a red herring: 22.3% of the real LLR input is
saturated at +-127 and 42.3% is zero (the punctured positions, 26112 - 15060 =
11052). Scaling the input down (OAI_LDPC_LLR_SHIFT) changed throughput 0% -> 50%
before the abort fix, which looked like evidence for a saturation problem. After
the abort fix it is irrelevant. Probes left behind env vars: OAI_LDPC_SHADOW,
OAI_LDPC_LLR_STATS, OAI_LDPC_LLR_SHIFT, OAI_LDPC_CRCSTATS.

### §15e Parity with the CPU decoder reached; the residual 0.3 dB was a STALE SKEL

Two corrections to §15d. The ~0.3-0.4 dB it attributed to parity-vs-CRC
termination was not that either: the skel on the device was ancient. It reported
`skel v0` while the source was at v5, and `build-dsp/` no longer configured, so
nobody could have rebuilt it.

Rebuilt via a new hand-rolled `dsp/Makefile` (mirroring
hexagon_inner_rx/dsp/Makefile, whose flag set is known to load on this device --
-G0 with the G0/pic libs, -Bsymbolic, --wrap on the allocators, -lc, soname).
The fresh skel reports v5, and the gap disappears.

ARM vs Hexagon, 30 trials, 273 PRB / MCS 20 / 2 layers / 4 Rx:

| SNR | ARM r0BLER / thr | Hexagon r0BLER / thr |
|---|---|---|
| 12.4 | 0.933 / 53.3% | 0.867 / 56.7% |
| 12.6 | 0.667 / 66.7% | 0.633 / 68.3% |
| 12.8 | 0.100 / 95.0% | 0.100 / 95.0% |
| 13.0 | 0.100 / 95.0% | 0.133 / 93.3% |
| 13.2 | **0.000 / 100%** | **0.000 / 100%** |

Statistically indistinguishable (30 trials => +-3.3% per TB), and Hexagon is
marginally ahead at 12.4/12.6. **There is no coding loss** -- which is what the
bit-identical shadow comparison already implied, and what the arithmetic being a
faithful port predicts.

So the whole "2.4 dB then 0.3 dB loss" story was two separate integration faults,
neither in the decoder: a TB-wide abort flag set from the raw iteration count
(§15d), and a stale skel that could not be rebuilt.

### The remaining gap is COST, and CRC termination is the fix

SNR 13.2, 30 segments, single-threaded:

    ARM       ULSCH decode  8,338 us    total RX 27,832 us
    Hexagon   ULSCH decode 15,264 us    total RX 34,708 us

~1.8x slower, and the ratio is exactly the ITERATION ratio: ARM converges in ~2
(CRC), the DSP runs 4-5 (parity). Nothing else differs -- same bits, same graph.

DSP-side CRC-24 therefore buys the whole 1.8x, and the parity check becomes
unnecessary for termination, which also removes cnProcPc (2-9% of the decode).
Projected: ~7.6-9.2 us per code block equivalent, i.e. per-core parity with ARM,
and then 4 HVX contexts multiply from there.

Implementation note: OAI's CRC uses the Intel/PMULL carry-less-multiply path on
both x86 and aarch64. That does NOT port -- Hexagon has no PMULL. Options there
are `Q6_P_pmpyw_RR` (Hexagon's polynomial multiply) or a plain byte-wise table.
Either is ample: 1045 bytes per check, at most 5 checks per code block, against a
~300 us decode. Do not try to reuse the host implementation.

Requires Kprime and crc_type on the wire (ldpc_hex_params_t carries neither), so
it needs the skel rebuild that `dsp/Makefile` now makes possible.
