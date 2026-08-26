<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# The DL TX path on DragonWing: parallelisation, and what did not work

Companion to [dragonwing-build.md](dragonwing-build.md), which covers *configuration* —
cross-build, DPDK/libxran/armral, SR-IOV, hugepages, and the mandatory RT tuning. This
document covers the *TX datapath* on that platform: how the stages are split across threads,
which optimisations landed, and — at least as important — which plausible ideas were tried
and measured worse. The reverted experiments are written down deliberately, because nothing
in the tree records a change that was backed out, and each one looks like an obvious win
until you measure it.

Read [radio/fhi_72/README.md](../radio/fhi_72/README.md) first for the generic xran driver
map (`oaioran.c`, `oran-config.c`, `oran-init.c`, `oran_isolate.c`). It is upstream and
predates everything here.

Platform for every number below: DragonWing IQ-9075 EVK (SA8775P, 8× Cortex-A78C @ 2361.6
MHz), 273 PRB, mu=1, 4T4R, 2 layers, O-RAN 7.2 fronthaul to a Benetel RAN550.

> **All measurements assume the RT tuning is applied.** `performance` governor and PSCI deep
> idle disabled, per dragonwing-build.md § 3.8.6. With deep idle left on, `cpu-sleep-1` exit
> latency is 1763 µs against 50–200 µs of actual per-task work, so *every* thread-pool
> dispatch can pay it and pool numbers inverted completely: `nr_dlsim -X 4,5,6 -Y1` measured
> PHY proc tx 2755 µs with deep idle on versus 460 µs off — the pool went from 4.2× *worse*
> than single-core to 1.44× better. Any parallelisation result taken without this is noise.

## 1 Stage breakdown

The DL slot, as instrumented. `nr-gnb.c` prints this on a TX overrun:

    L1 TX overrun: <total> us > <budget> us (gen <g>, ru <r> = prec <p> + fhaul <f>)

- **gen** — DLSCH encoding plus PDSCH generation (resource mapping, modulation, precoding).
  Spreads over the gNB pool via `L1_num_tx_sym_per_thread`.
- **ru** — the RU half, which splits further with no extra instrumentation because
  `precoding_stats` and `tx_fhaul` both carry `p_time` from this slot's call:
  - **prec** — precoding, the largest single stage (§ 2).
  - **fhaul** — 7.2 U-plane BFP compression and the write into xran's IQ buffers (§ 3).

Precoding is reported under the RU half but is invoked from PDSCH generation; the split
above is where the time is, not a claim about call structure.

## 2 Precoding: the fused 2×4 cross-polar kernel

At 273 PRB / 2 layers / 4 ports, precoding was **304.6 µs of a 403 µs PDSCH generation**,
against 38.5 µs for resource mapping. The generic kernel runs once per antenna port, so each
port redoes the full complex MAC over both layers.

For 4 CSI ports with XP=2 (two polarisations of N1·N2=2 co-polar elements), the rank-2
Type-I codebook satisfies, for the port pair (p, p+2) of one co-polar element:

    W[0][p+2] = +phi * W[0][p]     W[1][p+2] = -phi * W[1][p]     phi in {1, j}

so with `a = W[0][p]*x0` and `b = W[1][p]*x1` the two polarisations are a butterfly:

    y_p = a + b        y_{p+2} = phi * (a - b)

Four complex multiplies per RE instead of eight, and `phi` is a lane swap plus a negate.

| | generic | fused |
|---|---|---|
| DLSCH Precoding | 304.6 µs | 203.4 µs |
| PDSCH Generation | 403.2 µs | 304.7 µs |
| PHY proc tx | 643.0 µs | 545.6 µs |

33%, short of the 50% the halved multiply count suggests, because the loads and stores do
not halve.

Code: `NR_PDSCH_2X4_FASTPATH` in `openair1/PHY/NR_TRANSPORT/nr_dlsch.c`;
`nr_prec2x4_classify()`, `nr_pdsch_2x4_usable()`, `do_txdataF_2x4()`, with the NEON kernel
`nr_layer_precoder_2x4_simd()` in `nr_modulation.c`.

Three things worth knowing before touching it:

- **The codebook relation was verified against the weights this tree actually generates**,
  not taken from the spec, and it is re-checked at runtime. `nr_pdsch_2x4_usable()`
  classifies the PMI once per symbol — the scheduler sets `prg_size = rbSize`, so one PMI
  covers the whole allocation — and anything that does not classify (rank 1, other port
  counts, an unrecognised codebook) falls through to the untouched generic kernel. The
  decision is made *before anything is written*, so there is no partial-write path.
- **It is NOT bit-exact.** Reassociating the fixed-point arithmetic (a−b then rotate, versus
  two rounded MACs summed) costs up to 2 LSB. That is an absolute quantisation-order
  difference — it does not scale with signal level — and sits about −73 dB of full scale,
  far inside the 3.5% EVM budget for 256QAM. Validated by direct output comparison over 7
  rank-2 PMIs (worst 2 LSB) and end-to-end in `nr_dlsim`: raw channel BER matches the
  generic build to four significant figures over three runs each at 24.0–24.8 dB.
- **The argument does not carry over from the 2×2 fast path.** That one replaces multiplies
  with sign/swap and therefore *loses* to the fused rounding MAC on ARMv8.1+. Here the
  multiplies that remain are still QRDMX MACs, there are simply half as many.

## 3 Fronthaul: per-antenna BFP compression over the RU thread pool

`xran_fh_tx_send_slot()` compressed all four antennas serially on `L1_tx_thread`. That was
the last unparallelised stage of the DL path, and it cost **a flat ~192 µs regardless of
load**, because the 7.2 U-plane carries the full band whatever the scheduler allocated.

The per-antenna body is now `oran_tx_compress_ant()` in `radio/fhi_72/oaioran.c`, dispatched
one task per TX antenna through `ru->threadPool`, following `nr_feptx_tp()`.

**Antenna is the right granularity, not symbol.** Every buffer touched is indexed by
`ant_id`, so antennas are independent — whereas two symbols of the same antenna both write
`p_prbMapElm->nBeamIndex` in the shared PRB map and would race. `ptr`/`pos`/`idx` are
task-local for the same reason. A NULL pool runs every antenna inline, so behaviour is
unchanged where no pool is configured.

| RU pool of 2 threads sharing cores 1,2 | before | after |
|---|---|---|
| tx_fhaul avg | 191.55 µs | 115.20 µs |
| tx_fhaul max | 226.71 µs | 138.01 µs |
| L1 Tx processing | 275.51 µs | 187.23 µs |
| L1 Tx job | 229.36 µs | 157.86 µs |

115 µs is close to the floor for two workers: four antennas is two serial rounds of ~48 µs
plus dispatch and join. **A single round needs four executors.**

Under load this lifted the sustained DL ceiling from ~165 to 200 Mbps; at 170 Mbps the worst
full-band slot went from ~700 to 619 µs.

### 3.1 The RU pool has to be created for 7.2

`init_NR_RU()` previously skipped `REMOTE_IF4p5` because it has neither `feprx` nor
`feptx_ofdm` to parallelise. It has work now, so the pool is created there too
(`executables/nr-ru.c`). Size and pinning come from the `RUs` section:

```
RUs = ( {
  num_tpcores = 2;
  tp_cores    = [1, 2];
  ...
} );
```

Without `tp_cores`, `ru->threadPool` is NULL and compression runs inline — correct, but you
get none of the above and no warning that you are measuring the serial path.

## 4 Thread topology

- **gNB pool** — PDSCH generation, sized by `L1_num_tx_sym_per_thread`.
- **RU pool** — `num_tpcores`/`tp_cores`, now also the 7.2 compression (§ 3).
- **`L1_rx_pool_cores`** (`openair2/GNB_APP/L1_nr_paramdef.h`) — when set, UL work goes to
  its own pool (`gNB->threadPoolRxOwn`) instead of sharing the TX one. Unset, the behaviour
  is exactly as before. The point is to stop UL bursts from delaying TX on the shared pool.
- **`OAI_L1_RX_DEFER=1`** (off by default) — runs the PUSCH back half, LDPC decode and its
  rx_data/CRC indications, one slot behind on a dedicated thread, so slot N's decode overlaps
  slot N+1's front end. Relevant to TX because it decides whether RX needs one ARM core or
  two, and the second is the one we want to give to TX. See `nr-gnb.c` and commit
  `5c76015d49`; deferring on the *same* thread gains nothing, since front(N+1) then
  wait-for-DSP(N) is the same sum reordered.

## 5 Instrumentation, and two bugs in it that produced confident wrong answers

`nr-gnb.c` keeps per-slot tables, `tx_slot_stats[]` and `rx_slot_stats[]`, dumped
periodically. Maxima are **windowed** — zeroed at each dump — because cumulative maxima
never recover and make a transient look permanent.

Two measurement bugs, both of which produced a clean, plausible, wrong story about slot 0
being special. Neither was hinted at by the data; both were found only by adding an unbiased
per-slot table:

1. **Slot parsing.** The log format `"%4d.%2d"` meant single-digit slots were binned as slot
   0, inventing a slot-0 concentration out of slots 1–9.
2. **Limiter aliasing.** The overrun log fires on `count <= 10 || (count % N) == 0`. With N
   a factor sharing structure with the 16 TX slots per frame, the sampler phase-locks to a
   subset of slots and reports them exclusively. **N is now the prime 101** — a prime cannot
   share a factor with the frame structure. If you change it, keep it prime.

Both had already driven real work — the split-pool implementation and a ring-depth change —
before being found. Treat any per-slot asymmetry as an instrumentation artefact until an
independent, unbiased counter reproduces it.

## 6 Things that were tried and are worse — do not redo these

### 6.1 `RU_RX_SLOT_DEPTH = 8`

`rxdataF` is a ring of `RU_RX_SLOT_DEPTH` slots (`openair1/PHY/defs_RU.h`). Deepening it
from 4 to 8 (4 ms) is the obvious fix for overwrite counts, and it is **wrong**:

| | depth 4 | depth 8 |
|---|---|---|
| overwrites | 707 | 505 |
| slot-4 RX tail | 746 µs | **2274 µs** |
| goodput | 412 Mbps | **200 Mbps** |
| MCS | — | collapsed to 5 |

Overwrites barely fell, which shows L1_rx lags by more than 4 ms and the lag *accumulates*
rather than being a per-slot excursion. Meanwhile the tails grew, because a deeper ring lets
L1_rx run later before anything forces the issue. HARQ feedback has its own MAC deadline, and
late feedback is as fatal as corrupted feedback.

**Buffering cannot fix a receiver that does not keep up; it only changes how it fails.**

### 6.2 The `(slot & 3)` sites

Every indexer derives its offset from `RU_RX_SLOT_DEPTH` — except three that hardcoded
`(slot & 3)`. At depth 4 they are numerically identical, so it was latent, not live. The
worst was `openair1/PHY/NR_TRANSPORT/pucch_rx.c:487`, in the PUCCH format 0 receiver — *the thing that reports
`pucch0_DTX`*. Changing the depth to investigate DTX would have broken exactly the
measurement being taken and produced a convincing false confirmation.

These are fixed, so depth is a one-line experiment again. But note the trap when auditing:
**a grep for `& 3` misses `3 & (*slot)`.** One of the three was written with the operands
reversed, and it was the `rxdataF` *write* offset in `oaioran.c` — the only writer for
`REMOTE_IF4p5`, since `feprx` is NULL there. Missing it broke PUSCH on 3 of 8 UL slots at
depth 8, with every UE failing at `RA failed at state WAIT_Msg3`. Search for the constant,
not the expression.

### 6.3 Pinning a pool worker with `taskset -c 2`

Inflated Antenna Processing from 315 to 3716 µs by starving the pool, which is easy to
misread as memory-bus contention from the Hexagon DSP. Unpinning gave 381 µs.

## 7 Where the remaining TX time is

At the ~200 Mbps ceiling the fronthaul stage is at its two-worker floor (§ 3): four antennas
in two rounds. The next step is four executors, so compression is one round of ~48 µs rather
than two. That competes directly for cores with the UL side, which is what `L1_rx_pool_cores`
and `OAI_L1_RX_DEFER` exist to make tractable — the UL work is being moved onto the Hexagon
CDSP precisely to free ARM cores for TX. See
[hexagon_inner_rx/README.md](../openair1/PHY/nr_phy_common/hexagon_inner_rx/README.md) and
[nrLDPC_decoder_hexagon/README.md](../openair1/PHY/CODING/nrLDPC_decoder/nrLDPC_decoder_hexagon/README.md).

Note that the fronthaul and the CDSP currently cannot both run: the 7.2 fronthaul needs the
SR-IOV kernel, and CDSP0/1 only work on the Qualcomm reference kernel. Pending guidance from
Qualcomm on building a kernel with both.
