/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_hexagon_imp.c — DSP side of the PUSCH inner-RX offload (stage 1).
 *
 * Structure mirrors nrLDPC_decoder_hexagon/src/ldpc_hexagon_imp.c: a spinning
 * worker imports the dspqueue once and then polls with dspqueue_read_noblock(),
 * so a slot submission costs no syscall and fires no doorbell. At a 500 us slot
 * that matters -- a plain synchronous FastRPC call per slot would spend a
 * meaningful fraction of the budget in call overhead alone.
 *
 * The compute is entirely the kernels validated under hexagon-sim; this file
 * only sequences them and owns the VTCM scratch. Nothing here touches OAI
 * headers: the whole point of the ABI in inner_rx_hexagon_queue.h is that
 * nr_ulsch_demodulation.c (21 headers, PHY_VARS_gNB with 127 fields,
 * nfapi_nr_pusch_pdu_t with 233) stays on ARM.
 */

#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include "AEEStdErr.h"
#include "HAP_farf.h"
#include "HAP_perf.h"
#include "dspqueue.h"
/*
 * VTCM is MANDATORY here, not an optimisation: the demap uses Q6_vscatter, which
 * only works on VTCM. There is therefore no malloc fallback -- unlike the LDPC
 * skel, which degrades gracefully. Two consequences:
 *
 *  1. This skel REQUIRES SIGNED PD. Including HAP_compute_res.h puts weak
 *     compute_resource_* symbols in the skel's dynsym, and the IQ-9075 RTLD
 *     rejects unresolvable weak symbols at dlopen time in unsigned PD (the LDPC
 *     skel guards the include behind -DLDPC_HEX_VTCM for exactly that reason).
 *     We cannot guard it, so unsigned PD is simply not an option for inner RX.
 *  2. If the acquire fails, the offload must fail loudly rather than silently
 *     running a path that would fault on the first scatter.
 */
#include "HAP_compute_res.h"
#include "HAP_power.h"
#include "qurt.h"

#include "inner_rx_hexagon.h"
#include "../inc/inner_rx_hexagon_queue.h"
#include "../inner_rx_stage1_scalar.h"
#include "../inc/inner_rx_llr_scratch.h"

/* ---- kernels (validated bit-exact under hexagon-sim) ---- */
void inner_rx_stage1_slot_inv_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                  const INNER_RX_C16 *chFext, int mod_order, int output_shift,
                                  INNER_RX_C16 *mag0, INNER_RX_C16 *mag1,
                                  INNER_RX_C16 *rho01, INNER_RX_C16 *rho10, INNER_RX_C16 *scFext);
void inner_rx_stage1_sym_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                             const INNER_RX_C16 *rxFext, const INNER_RX_C16 *chFext,
                             const INNER_RX_C16 *scFext, int output_shift,
                             INNER_RX_C16 *rxC0, INNER_RX_C16 *rxC1);
void inner_rx_stage1_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                         const INNER_RX_C16 *rxFext, const INNER_RX_C16 *chFext,
                         int mod_order, int output_shift,
                         INNER_RX_C16 *rxC0, INNER_RX_C16 *rxC1, INNER_RX_C16 *mag0,
                         INNER_RX_C16 *mag1, INNER_RX_C16 *rho01, INNER_RX_C16 *rho10);
void inner_rx_llr64_lbest_hvx(const INNER_RX_C16 *z1, const INNER_RX_C16 *z2,
                              const INNER_RX_C16 *cm0, const INNER_RX_C16 *cm1,
                              int16_t *out, const INNER_RX_C16 *rho, uint32_t length,
                              void *scratch);
void inner_rx_llr256_lbest_hvx(const INNER_RX_C16 *z1, const INNER_RX_C16 *z2,
                               const INNER_RX_C16 *cm0, const INNER_RX_C16 *cm1,
                               int16_t *out, const INNER_RX_C16 *rho, uint32_t length, int pattern,
                               void *scratch);
void inner_rx_stage1_slot_1layer_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                     const INNER_RX_C16 *chFext, int mod_order, int output_shift,
                                     INNER_RX_C16 *maga, INNER_RX_C16 *magb, INNER_RX_C16 *magc,
                                     INNER_RX_C16 *scFext);
void inner_rx_stage1_sym_1layer_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                    const INNER_RX_C16 *rxFext, const INNER_RX_C16 *chFext,
                                    const INNER_RX_C16 *scFext, int output_shift,
                                    INNER_RX_C16 *rxC0);
void inner_rx_llr_qpsk_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0, int16_t *llr);
void inner_rx_llr_16qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga, int16_t *llr);
void inner_rx_llr_64qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga, const INNER_RX_C16 *magb,
                                   int16_t *llr);
void inner_rx_llr_256qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                    const INNER_RX_C16 *maga, const INNER_RX_C16 *magb,
                                    const INNER_RX_C16 *magc, int16_t *llr);
void inner_rx_demap_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw);
void inner_rx_descramble_hvx(uint32_t n, int16_t *cw, const int16_t *scramble);
void inner_rx_descramble_out_hvx(uint32_t n, const int16_t *cw, const int16_t *scramble, int16_t *out);
void inner_rx_copy_out_hvx(uint32_t n, const int16_t *cw, int16_t *out);

/* ---- VTCM scratch ----
 * Q6_vscatter* (used by the demap) only works on VTCM, so the codeword staging
 * buffer must live there. rho/mag/scFext are slot-invariant and read every
 * symbol, so they belong there too.
 *
 * Sized for the worst case we support: 273 PRB -> buffer_length 3280.
 *   rho01+rho10+mag0+mag1   4 * 3280 * 4  =  52.5 kB
 *   scFext (2 layers x 4 rx) 8 * 3280 * 4 = 105.0 kB
 *   rxC0+rxC1                2 * 3280 * 4 =  26.2 kB
 *   tl0+tl1 (stride 8)       2 * 3280 * 8 * 2 = 105.0 kB
 *   cw staging               3280 * 2 * 8 * 2 = 105.0 kB
 *                                     total ~394 kB, against 8 MB of VTCM.
 */
#define IRX_MAX_BL 3280u
#define IRX_MAX_RX 4u
#define IRX_MAX_LAYER 2u
/* HVX contexts the per-symbol loop spreads over. 4 is what the hardware gives in 128B
 * mode and what the LDPC pool already uses; raising it costs VTCM linearly (see
 * irx_vtcm_setup) and buys nothing beyond the context count. */
#define IRX_MAX_WORKERS 4u

typedef struct {
  dspqueue_t dq;
  void *vtcm;
  uint32_t vtcm_ctx;
  uint32_t vtcm_size;
  /* carved out of vtcm */
  /* One set of hoisted invariants PER chFext LAYOUT (data, DMRS). A DMRS symbol's
   * estimate is a different vector, so its rho/mag/swapconj are different too --
   * sharing one set is what made the DMRS symbol decode against the wrong
   * subcarriers. Costs ~158 kB more VTCM and one extra invariant pass. */
  INNER_RX_C16 *rho01[IRX_CHF_LAYOUTS], *rho10[IRX_CHF_LAYOUTS];
  INNER_RX_C16 *mag0[IRX_CHF_LAYOUTS], *mag1[IRX_CHF_LAYOUTS], *scF[IRX_CHF_LAYOUTS];
  /* Per-symbol scratch is PER WORKER: the symbol loop runs on IRX_MAX_WORKERS HVX
   * contexts and each needs its own rxC0/rxC1/tl0/tl1/cw. The hoisted invariants above
   * stay shared -- they are read-only once the invariant pass has finished. */
  INNER_RX_C16 *rxC0[IRX_MAX_WORKERS], *rxC1[IRX_MAX_WORKERS];
  int16_t *tl0[IRX_MAX_WORKERS], *tl1[IRX_MAX_WORKERS], *cw[IRX_MAX_WORKERS];
  /* caller-owned working set for the 2-layer L-best kernels; see inner_rx_llr_scratch.h */
  void *llrsc[IRX_MAX_WORKERS];
} irx_ctx_t;

static irx_ctx_t g_ctx;

#define VTCM_TAKE(p, bytes)                     \
  do {                                          \
    (p) = (void *)((uint8_t *)cur);             \
    cur = (uint8_t *)cur + (((bytes) + 127u) & ~127u); \
  } while (0)

static uint32_t irx_dsp_clk_hz(void); /* defined next to the power votes, below */

static int irx_vtcm_setup(irx_ctx_t *c)
{
  const uint32_t bl = IRX_MAX_BL;
  const uint32_t c16 = 4u;
  /* shared invariants + IRX_MAX_WORKERS copies of the per-symbol scratch.
   * Per worker: rxC0+rxC1 26 kB, tl0+tl1 105 kB, cw 105 kB = ~231 kB; four of them
   * ~944 kB, against ~308 kB of shared invariants. ~1.23 MB total, and the LDPC batch
   * alongside is ~2 MB of the 7 MB available. Capacity is not the constraint here; the
   * 4 MB single-page limit is, which is why the acquire below falls back to fragmented. */
  const uint32_t llrsc_sz = (INNER_RX_LLR256_SCRATCH_BYTES > INNER_RX_LLR64_SCRATCH_BYTES)
                                ? INNER_RX_LLR256_SCRATCH_BYTES
                                : INNER_RX_LLR64_SCRATCH_BYTES;
  const uint32_t per_worker = (2u * bl * c16) + (2u * bl * 8u * 2u) + (bl * 2u * 8u * 2u)
                              + llrsc_sz;
  const uint32_t need = (IRX_CHF_LAYOUTS * ((4u * bl * c16) + (IRX_MAX_LAYER * IRX_MAX_RX * bl * c16))
                         + IRX_MAX_WORKERS * per_worker
                         + (IRX_CHF_LAYOUTS + IRX_MAX_WORKERS * 6u) * 128u);
  compute_res_attr_t attr;
  HAP_compute_res_attr_init(&attr);
  HAP_compute_res_attr_set_vtcm_param(&attr, need, 1 /* single_page */);
  c->vtcm_ctx = HAP_compute_res_acquire(&attr, 0 /* no timeout */);
  if (c->vtcm_ctx == 0) {
    /* retry without the single-page requirement: fragmented VTCM still works */
    HAP_compute_res_attr_init(&attr);
    HAP_compute_res_attr_set_vtcm_param(&attr, need, 0);
    c->vtcm_ctx = HAP_compute_res_acquire(&attr, 0);
  }
  if (c->vtcm_ctx == 0) {
    FARF(ERROR, "inner_rx: VTCM acquire of %u bytes failed -- no fallback, vscatter needs VTCM",
         (unsigned)need);
    return AEE_ENOMEMORY;
  }
  c->vtcm = HAP_compute_res_attr_get_vtcm_ptr(&attr);
  if (!c->vtcm) {
    HAP_compute_res_release(c->vtcm_ctx);
    c->vtcm_ctx = 0;
    return AEE_ENOMEMORY;
  }
  c->vtcm_size = need;
  void *cur = c->vtcm;
  for (unsigned L = 0; L < IRX_CHF_LAYOUTS; L++) {
    VTCM_TAKE(c->rho01[L], bl * c16);
    VTCM_TAKE(c->rho10[L], bl * c16);
    VTCM_TAKE(c->mag0[L], bl * c16);
    VTCM_TAKE(c->mag1[L], bl * c16);
    VTCM_TAKE(c->scF[L], IRX_MAX_LAYER * IRX_MAX_RX * bl * c16);
  }
  for (unsigned w = 0; w < IRX_MAX_WORKERS; w++) {
    VTCM_TAKE(c->rxC0[w], bl * c16);
    VTCM_TAKE(c->rxC1[w], bl * c16);
    VTCM_TAKE(c->tl0[w], bl * 8u * 2u);
    VTCM_TAKE(c->tl1[w], bl * 8u * 2u);
    VTCM_TAKE(c->cw[w], bl * 2u * 8u * 2u);
    VTCM_TAKE(c->llrsc[w], llrsc_sz);
  }
  return AEE_SUCCESS;
}

#define IRX_IDLE_TIMEOUT_US (180u * 1000u * 1000u) /* 3 min; see the watchdog note */
#define IRX_IDLE_SPIN_CHECK 200000u
#define IRX_EARLY_WAKEUP_SYMS 3u /* symbols of work left when the hint is sent */
#define IRX_EARLY_WAKEUP_US (190u * IRX_EARLY_WAKEUP_SYMS)
#define IRX_WORKER_STACK_BYTES (256u * 1024u)
static void irx_progress(irx_ctx_t *c, int phase, int sym);

/* ---- per-symbol work, spread over HVX contexts -----------------------------------
 *
 * The symbol loop is the parallel part of inner-RX: with chest_time == 1 the invariants
 * are hoisted out of it, so what remains is 12 independent equal-cost symbols. The
 * invariant pass itself does NOT parallelise (one pass per chFext layout, ~94 us) and runs
 * on the dispatching thread before this starts.
 *
 * This is a prerequisite rather than an optimisation: serial inner-RX (~940 us) plus the
 * LDPC batch (~1845 us) is ~2785 us against a 2500 us DDDSU budget. See the "Fusing
 * inner-RX with LDPC" section of the README.
 *
 * Scratch is per worker (c->rxC0[wi] and friends); the hoisted invariants are shared and
 * read-only by the time any worker runs.
 */
typedef struct {
  irx_ctx_t *c;
  /* ONE UE's descriptor. UEs are iterated, not parallelised: the hoisted
   * invariants (c->mag0/rho/scF) are per-UE and share one VTCM scratch, so a
   * second UE's invariant pass would clobber the first's mid-flight. The pool
   * parallelises SYMBOLS within a UE, which is where the work is. */
  const inner_rx_ue_desc_t *d;
  uint32_t nb_rx_ant; /* gNB-wide, from the slot request */
  const INNER_RX_C16 *rxFext, *chFext;
  const int16_t *scramble;
  int16_t *llr_out;
  int16_t *dg;
  uint32_t chf_stride, per_sym_rxf, bl;
  int hoist;
  volatile int next_sym;
  volatile uint32_t mrc, llr, dem, descr, written;
} irx_sym_job_t;

static irx_sym_job_t g_symjob;
static qurt_sem_t g_sym_go[IRX_MAX_WORKERS];
static qurt_sem_t g_sym_done;
static qurt_thread_t g_sym_tid[IRX_MAX_WORKERS];
static void *g_sym_stack[IRX_MAX_WORKERS];
static int g_sym_pool_up;

static void irx_symbol_work(unsigned wi)
{
  irx_sym_job_t *j = &g_symjob;
  irx_ctx_t *c = j->c;
  const inner_rx_ue_desc_t *r = j->d;
  const uint32_t nb_rx_ant = j->nb_rx_ant;
  const INNER_RX_C16 *rxFext = j->rxFext, *chFext = j->chFext;
  const int16_t *scramble = j->scramble;
  int16_t *llr_out = j->llr_out;
  int16_t *dg = j->dg;
  const uint32_t chf_stride = j->chf_stride, per_sym_rxf = j->per_sym_rxf, bl = j->bl;
  const int hoist = j->hoist;
  uint32_t mrc = 0, llr = 0, dem = 0, descr = 0, cpy = 0, written = 0;
  uint64_t t0, t1;
  (void)hoist;
  (void)cpy;

  for (;;) {
    /* Pull, do not push: symbols are equal-cost so a static split would also work, but
     * pulling costs one atomic per symbol (~12 of them a slot, measured negligible against
     * the batch) and degrades gracefully if a worker is descheduled. */
    const int si = __sync_fetch_and_add((int *)&j->next_sym, 1);
    if (si >= (int)r->nsym)
      break;
    const uint32_t s = (uint32_t)si;
    /* Data REs per symbol are NOT uniform: a DMRS symbol carries fewer. Using
     * r->length here instead of re_per_sym[] would write past each symbol's slice
     * and corrupt the codeword. */
    const uint32_t len = r->re_per_sym[s];
    if (len == 0)
      continue;
    if (wi == 0) irx_progress(c, IRX_PHASE_SYM_LOOP, (int)s);
    if (wi == 0) dg[1] = IRX_PHASE_SYM_LOOP;
    if (wi == 0) dg[2] = (int16_t)s;
    if (wi == 0) dg[3] = (int16_t)len;
    const uint32_t per_sym_llr = len * r->nb_layer * r->mod_order;
    const INNER_RX_C16 *rxf = rxFext + (size_t)s * per_sym_rxf;
    int16_t *out = llr_out + r->llr_off_per_sym[s];

    /* This symbol's chFext layout, and with it the matching hoisted invariants.
     * A DMRS symbol's data REs come from different subcarriers, so it needs its
     * own estimate -- using the data layout here cost ~48% of that symbol's
     * LLRs. */
    const unsigned L = ((r->dmrs_sym_mask >> s) & 1u) ? IRX_CHF_DMRS : IRX_CHF_DATA;
    const INNER_RX_C16 *chf = chFext + (size_t)L * chf_stride;

    t0 = HAP_perf_get_time_us();
    if (r->nb_layer == 1u)
      /* Not guarded by `hoist`: one layer has no monolithic fallback kernel, so the
       * param check above refuses chest_time != 1 outright and hoist is necessarily
       * true here. Reading c->scF[L] unconditionally is safe only because of that. */
      inner_rx_stage1_sym_1layer_hvx(len, bl, nb_rx_ant, rxf, chf, c->scF[L], r->output_shift,
                                     c->rxC0[wi]);
    else if (hoist)
      inner_rx_stage1_sym_hvx(len, bl, nb_rx_ant, rxf, chf, c->scF[L], r->output_shift,
                              c->rxC0[wi], c->rxC1[wi]);
    else /* no invariance: recompute everything per symbol */
      inner_rx_stage1_hvx(len, bl, nb_rx_ant, rxf, chf, r->mod_order, r->output_shift,
                          c->rxC0[wi], c->rxC1[wi], c->mag0[L], c->mag1[L], c->rho01[L], c->rho10[L]);
    t1 = HAP_perf_get_time_us();
    mrc += (uint32_t)(t1 - t0);

    if (wi == 0) irx_progress(c, IRX_PHASE_LLR, (int)s);
    if (wi == 0) dg[1] = IRX_PHASE_LLR;
    t0 = t1;
    if (r->nb_layer == 1u) {
      /* One layer: the LLR is the classic threshold demap, and with no second
       * layer to interleave with, its natural output order IS codeword order.
       * The whole demap stage disappears -- nothing to permute -- so this writes
       * c->cw directly and only the descramble follows.
       *
       * c->cw is VTCM, which 64QAM REQUIRES (it scatters, and Q6_vscatter is
       * VTCM-only); the other three write vectors, for which VTCM is simply fast.
       * Sizing is safe: cw is dimensioned for 2 layers, and one layer needs half. */
      switch (r->mod_order) {
        case 2: inner_rx_llr_qpsk_1layer_hvx(len, c->rxC0[wi], c->cw[wi]); break;
        case 4: inner_rx_llr_16qam_1layer_hvx(len, c->rxC0[wi], c->mag0[L], c->cw[wi]); break;
        case 6: inner_rx_llr_64qam_1layer_hvx(len, c->rxC0[wi], c->mag0[L], c->mag1[L], c->cw[wi]); break;
        default: inner_rx_llr_256qam_1layer_hvx(len, c->rxC0[wi], c->mag0[L], c->mag1[L], c->rho01[L],
                                                c->cw[wi]); break;
      }
    } else if (r->mod_order == 8) {
      inner_rx_llr256_lbest_hvx(c->rxC0[wi], c->rxC1[wi], c->mag0[L], c->mag1[L], c->tl0[wi], c->rho01[L], len,
                                r->pattern, c->llrsc[wi]);
      inner_rx_llr256_lbest_hvx(c->rxC1[wi], c->rxC0[wi], c->mag1[L], c->mag0[L], c->tl1[wi], c->rho10[L], len,
                                r->pattern, c->llrsc[wi]);
    } else {
      inner_rx_llr64_lbest_hvx(c->rxC0[wi], c->rxC1[wi], c->mag0[L], c->mag1[L], c->tl0[wi], c->rho01[L], len, c->llrsc[wi]);
      inner_rx_llr64_lbest_hvx(c->rxC1[wi], c->rxC0[wi], c->mag1[L], c->mag0[L], c->tl1[wi], c->rho10[L], len, c->llrsc[wi]);
    }
    t1 = HAP_perf_get_time_us();
    llr += (uint32_t)(t1 - t0);

    /* demap scatters into VTCM (vscatter is VTCM-only), then the descramble is a
     * contiguous elementwise pass, then one linear copy out to the shared buffer. */
    t0 = t1;
    if (wi == 0) irx_progress(c, IRX_PHASE_DEMAP, (int)s);
    /* Early wakeup: tell ARM we are nearly done so it can come out of its wait
     * before the real packet lands, instead of paying the wake latency after it.
     * Fired once, when the CLAIM that leaves IRX_EARLY_WAKEUP_SYMS symbols is taken --
     * claims are monotonic so exactly one worker sees it.
     *
     * The hint MUST be divided by the worker count. IRX_EARLY_WAKEUP_US was tuned when
     * the symbol loop was serial, so it describes serial wall time; with the loop spread
     * over the pool the remaining symbols finish in roughly a quarter of that, and
     * over-stating the delay makes ARM wait longer than it needs to -- which shows up as
     * FastRPC overhead, exactly what the hint exists to remove.
     *
     * Tune with DSPQUEUE_STAT_EARLY_WAKEUP_WAIT_TIME (want ~0) and
     * DSPQUEUE_STAT_EARLY_WAKEUP_MISSES (>0 means fired too early). */
    if (si + (int)IRX_EARLY_WAKEUP_SYMS == (int)r->nsym) {
      const unsigned nw = g_sym_pool_up ? IRX_MAX_WORKERS : 1u;
      dspqueue_write_early_wakeup_noblock(c->dq, IRX_EARLY_WAKEUP_US / nw, 0);
    }

    if (wi == 0) dg[1] = IRX_PHASE_DEMAP;
    if (r->nb_layer != 1u) /* one layer produced codeword order directly */
      inner_rx_demap_hvx(len, c->tl0[wi], c->tl1[wi], c->cw[wi]);
    uint64_t t2 = HAP_perf_get_time_us();
    dem += (uint32_t)(t2 - t0);

    /* Descramble VTCM -> shared DDR in ONE vector pass. This used to be an
     * in-place VTCM descramble followed by memcpy(out, cw): the memcpy alone was
     * 4486 us/slot (904 kB at ~200 MB/s) because scalar reads of VTCM are
     * pathologically slow, against 399 us for the vector descramble over the same
     * data. Fusing removes the scalar traffic and one whole pass. */
    if (wi == 0) irx_progress(c, IRX_PHASE_DESCRAMBLE, (int)s);
    if (wi == 0) dg[1] = IRX_PHASE_DESCRAMBLE;
    if (r->has_scramble)
      inner_rx_descramble_out_hvx(per_sym_llr, c->cw[wi], scramble + r->llr_off_per_sym[s], out);
    else
      inner_rx_copy_out_hvx(per_sym_llr, c->cw[wi], out);
    t1 = HAP_perf_get_time_us();
    descr += (uint32_t)(t1 - t2);
    cpy = 0; /* the separate copy is gone */

    written += per_sym_llr;
  }

  __sync_fetch_and_add((int *)&j->mrc, (int)mrc);
  __sync_fetch_and_add((int *)&j->llr, (int)llr);
  __sync_fetch_and_add((int *)&j->dem, (int)dem);
  __sync_fetch_and_add((int *)&j->descr, (int)descr);
  __sync_fetch_and_add((int *)&j->written, (int)written);
}

static void irx_sym_pool_body(void *arg)
{
  const unsigned wi = (unsigned)(long)arg;
  /* Lock a context up front: v65+ context-switches HVX anyway, so this is about the
   * switch cost, not correctness. Same reasoning as the LDPC pool. */
  (void)qurt_hvx_lock(QURT_HVX_MODE_128B);
  for (;;) {
    qurt_sem_down(&g_sym_go[wi]);
    if (!g_symjob.d) /* shutdown */
      break;
    irx_symbol_work(wi);
    qurt_sem_up(&g_sym_done);
  }
  qurt_hvx_unlock();
}

static void irx_sym_pool_start(void)
{
  if (g_sym_pool_up)
    return;
  qurt_sem_init_val(&g_sym_done, 0);
  for (unsigned w = 0; w < IRX_MAX_WORKERS; w++) {
    qurt_sem_init_val(&g_sym_go[w], 0);
    if (w == 0)
      continue; /* worker 0 is the dispatching thread itself -- see irx_run_symbols */
    qurt_thread_attr_t attr;
    qurt_thread_attr_init(&attr);
    g_sym_stack[w] = malloc(IRX_WORKER_STACK_BYTES);
    if (!g_sym_stack[w]) {
      FARF(ERROR, "inner_rx: worker %u stack alloc failed", w);
      return;
    }
    qurt_thread_attr_set_stack_addr(&attr, g_sym_stack[w]);
    qurt_thread_attr_set_stack_size(&attr, IRX_WORKER_STACK_BYTES);
    /* inherit the caller's priority, same rule as the queue thread */
    const int inh = qurt_thread_get_priority(qurt_thread_get_id());
    qurt_thread_attr_set_priority(&attr, (inh > 0 && inh < 256) ? (unsigned short)inh : 128);
    if (qurt_thread_create(&g_sym_tid[w], &attr, irx_sym_pool_body, (void *)(long)w) != QURT_EOK) {
      FARF(ERROR, "inner_rx: worker %u create failed", w);
      return;
    }
  }
  g_sym_pool_up = 1;
}

/* Runs the symbol loop across the pool and returns when every symbol is done.
 *
 * The DISPATCHING thread participates as worker 0 rather than blocking: it already holds
 * an HVX context and there are only four, so parking it would waste a quarter of the
 * machine. It therefore posts to workers 1..N-1, does a share itself, then collects. */
static void irx_run_symbols(void)
{
  /* All layers use the pool now. It was gated to 1 layer while the 2-layer L-best kernels
   * kept a single file-scope scratch and were not re-entrant; they take caller-owned
   * per-worker scratch since, so the gate is gone. Do not reinstate it without also
   * reverting that. */
  const unsigned n = g_sym_pool_up ? IRX_MAX_WORKERS : 1u;
  for (unsigned w = 1; w < n; w++)
    qurt_sem_up(&g_sym_go[w]);
  irx_symbol_work(0);
  for (unsigned w = 1; w < n; w++)
    qurt_sem_down(&g_sym_done);
}

/*
 * One slot. Returns the number of int16 LLRs written to llr_out.
 *
 * Layout note: the ML LLR kernels emit per-layer LLRs at STRIDE 8 regardless of
 * Qm (Qm=6 does not divide the vector, so padding to 8 keeps the store a pure
 * vector write). inner_rx_demap_hvx consumes that stride and writes the packed
 * codeword. For Qm=8 the stride happens to equal Qm, but the code path is the
 * same either way.
 */
/* Progress over the QUEUE, not shared memory. A dying PD does not reliably make
 * its shared-memory writes visible to ARM -- the uncached diag page read as
 * "never started" for a slot that had in fact run -- but packets already written
 * to the queue do arrive. Compiled in only for bring-up. */
#define IRX_PROGRESS_PACKETS 0

/* Work remaining when the early wakeup fires: one symbol of LLR + demap +
 * descramble, ~190 us at 1171 MHz for a 273-PRB 2-layer 64QAM slot. */
static void irx_progress(irx_ctx_t *c, int phase, int sym)
{
#if IRX_PROGRESS_PACKETS
  inner_rx_q_resp_t p;
  memset(&p, 0, sizeof p);
  p.msg_type = INNER_RX_QMSG_DONE;
  p.skel_version = INNER_RX_SKEL_VERSION;
  p.status = 0xD0 | (uint32_t)(phase & 0xF);
  p.n_llr = (uint32_t)sym;
  dspqueue_write(c->dq, 0, 0, NULL, sizeof p, (const uint8_t *)&p, DSPQUEUE_TIMEOUT_NONE);
#else
  (void)c; (void)phase; (void)sym;
#endif
}

/* One UE's PUSCH. Returns the number of int16 LLRs it wrote.
 *
 * Buffer arguments are the SHARED bases; this applies the descriptor's offsets.
 * With disjoint PRB allocations no two UEs' regions overlap, so the whole slot
 * fits the buffers that already sized one full-band UE. */
static uint32_t irx_run_ue(irx_ctx_t *c,
                           const inner_rx_q_req_t *sl,
                           const inner_rx_ue_desc_t *r,
                           const INNER_RX_C16 *rxFext_base,
                           const INNER_RX_C16 *chFext_base,
                           const int16_t *scramble_base,
                           int16_t *llr_out_base,
                           int16_t *dg,
                           uint32_t phase_us[INNER_RX_NUM_PHASES])
{
  const uint32_t maxlen = r->length, bl = r->buffer_length;
  const uint32_t per_sym_rxf = (uint32_t)sl->nb_rx_ant * bl;
  const int hoist = (sl->chest_time == 1);
  const INNER_RX_C16 *rxFext = rxFext_base + r->rxf_off;
  const INNER_RX_C16 *chFext = chFext_base + r->chf_off;
  /* Pre-offset both, so the per-symbol code below keeps indexing with the
   * descriptor's RELATIVE llr_off_per_sym[] and needs no per-UE arithmetic in
   * the inner loop. The scramble sequence is indexed by the same per-symbol LLR
   * offsets as the output, from this UE's own base. */
  const int16_t *scramble = scramble_base + r->scr_off;
  int16_t *llr_out = llr_out_base + r->llr_off;
  uint64_t t0, t1;

  /* Progress markers in the uncached diag page; see INNER_RX_DIAG_BYTES. */
  dg[0] = (int16_t)INNER_RX_DIAG_MAGIC;
  dg[1] = IRX_PHASE_ENTER;
  dg[2] = -1;
  dg[3] = 0;
  dg[4] = (int16_t)bl;
  dg[5] = (int16_t)maxlen;
  dg[6] = (int16_t)r->nsym;
  dg[7] = (int16_t)sl->nb_rx_ant;

  /* --- slot-invariant pass: rho, mag, swapconj(chFext), ONCE PER LAYOUT. Within
   *     a layout the estimate is the same for every symbol using it, which is
   *     what chest_time == 1 buys; ACROSS layouts it is not, because a DMRS
   *     symbol's estimate is packed from different subcarriers. Run only the
   *     layouts this slot actually uses, so a slot with no DMRS data symbol pays
   *     exactly what it did before. --- */
  const uint32_t chf_stride = inner_rx_chf_layout_stride(r->nb_layer, sl->nb_rx_ant, bl);
  uint32_t layout_len[IRX_CHF_LAYOUTS] = {0};
  for (uint32_t s = 0; s < r->nsym; s++) {
    const unsigned L = (r->dmrs_sym_mask >> s) & 1u ? IRX_CHF_DMRS : IRX_CHF_DATA;
    if (r->re_per_sym[s] > layout_len[L])
      layout_len[L] = r->re_per_sym[s];
  }
  dg[1] = IRX_PHASE_SLOT_INV;
  irx_progress(c, IRX_PHASE_SLOT_INV, -1);
  t0 = HAP_perf_get_time_us();
  if (hoist) {
    for (unsigned L = 0; L < IRX_CHF_LAYOUTS; L++) {
      if (!layout_len[L])
        continue;
      if (r->nb_layer == 1u)
        /* No interferer, so no rho at all: the invariants are just the n1-scaled
         * magnitudes. mag0/mag1/rho01 carry maga/magb/magc -- same VTCM, one
         * fewer array, and rho10 goes unused. */
        inner_rx_stage1_slot_1layer_hvx(layout_len[L], bl, sl->nb_rx_ant,
                                        chFext + (size_t)L * chf_stride, r->mod_order,
                                        r->output_shift, c->mag0[L], c->mag1[L], c->rho01[L],
                                        c->scF[L]);
      else
        inner_rx_stage1_slot_inv_hvx(layout_len[L], bl, sl->nb_rx_ant,
                                     chFext + (size_t)L * chf_stride, r->mod_order,
                                     r->output_shift, c->mag0[L], c->mag1[L], c->rho01[L],
                                     c->rho10[L], c->scF[L]);
    }
  }
  t1 = HAP_perf_get_time_us();
  phase_us[0] += (uint32_t)(t1 - t0);

  g_symjob = (irx_sym_job_t){.c = c,
                             .d = r,
                             .nb_rx_ant = sl->nb_rx_ant,
                             .rxFext = rxFext,
                             .chFext = chFext,
                             .scramble = scramble,
                             .llr_out = llr_out,
                             .dg = dg,
                             .chf_stride = chf_stride,
                             .per_sym_rxf = per_sym_rxf,
                             .bl = bl,
                             .hoist = hoist,
                             .next_sym = 0};
  irx_run_symbols();
  phase_us[1] += g_symjob.mrc;
  phase_us[2] += g_symjob.llr;
  phase_us[3] += g_symjob.dem;
  phase_us[4] += g_symjob.descr;
  /* phase_us[5] was the separate VTCM copy-out; fused into the descramble. */
  irx_progress(c, IRX_PHASE_DONE, -1);
  dg[1] = IRX_PHASE_DONE;
  return g_symjob.written;
}

/*
 * One slot: every scheduled UE in it. Returns the END of the written llr_out
 * region in int16 elements, which is what the response has to flush.
 *
 * UEs run one after another. The compute barely notices -- disjoint PRBs
 * partition one band's worth of REs between them, so N UEs is close to the same
 * total work as one full-band UE -- and what batching actually saves is the
 * per-dispatch FastRPC overhead, which per-PDU dispatch would pay N times. That
 * overhead is ~40 us of signalling plus DSP-side invalidation proportional to
 * rxFext (~155 us at 4 Rx / 254 PRB) -- see inner_rx_hexagon_queue.h.
 */
static uint32_t irx_run_slot(irx_ctx_t *c,
                             const inner_rx_q_req_t *sl,
                             const inner_rx_ue_desc_t *desc,
                             const INNER_RX_C16 *rxFext,
                             const INNER_RX_C16 *chFext,
                             const int16_t *scramble,
                             int16_t *llr_out,
                             int16_t *dg,
                             uint32_t phase_us[INNER_RX_NUM_PHASES])
{
  uint32_t end = 0;
  for (uint32_t u = 0; u < sl->n_ue; u++) {
    const inner_rx_ue_desc_t *d = &desc[u];
    const uint32_t w = irx_run_ue(c, sl, d, rxFext, chFext, scramble, llr_out, dg, phase_us);
    if (d->llr_off + w > end)
      end = d->llr_off + w;
  }
  return end;
}

/*
 * Blocking FastRPC call: import the queue, then spin. Terminated by an
 * INNER_RX_QMSG_STOP packet from ARM, not by worker_stop().
 */
/*
 * WHY THIS RUNS ON OUR OWN QuRT THREAD.
 *
 * Measured kernel frames (hexagon-clang -fstack-usage, -O3 -mv73 -mhvx):
 *     inner_rx_llr64_lbest_hvx    15,616 B
 *     inner_rx_llr256_lbest_hvx   27,264 B
 * The FastRPC invocation thread gets 16 kB by default, so both overflow. The
 * symptom is silent and misleading: the PD dies mid-kernel, no response packet
 * is ever queued, and the blocking worker_start call comes back AEE_EBADSTATE --
 * which reads as a dspqueue problem and is nothing of the kind. hexagon-sim
 * never caught it because the simulator hands out a large stack.
 *
 * The obvious fix, remote_session_control(FASTRPC_THREAD_PARAMS) on the ARM
 * side, is NOT usable here: with it the DSP stops receiving queue packets
 * altogether (verified with domain=CDSP_DOMAIN_ID and domain=-1; without it the
 * DSP receives packets and dies in the kernel as above). So instead the worker
 * runs on a QuRT thread we create, whose stack we size ourselves, and the
 * FastRPC thread does nothing but wait for it.
 *
 * Shrinking the frames is the better long-term answer -- the L-best kernels keep
 * whole candidate sets live and spill heavily -- but that is an optimisation,
 * not a prerequisite.
 */

typedef struct {
  uint64 queue_id;
  int result;
} irx_worker_arg_t;

/* Opt-in only; see inner_rx_hexagon_worker_start. The flag is set by ARM through
 * the skel's environment, which on this target means a build-time default plus
 * this weak override hook -- deliberately dumb, since it exists for bring-up. */
static int g_own_thread_opt_in = 0;
static inline int irx_use_own_thread(void)
{
  return g_own_thread_opt_in;
}

static void irx_worker_body(void *argp);

AEEResult inner_rx_hexagon_worker_start(remote_handle64 handle, uint64 queue_id)
{
  /* DEFAULT: run the loop directly on the FastRPC invocation thread.
   *
   * That thread is the ONLY one observed to receive queue packets. Running the
   * loop on a QuRT thread we create (below) does give us a stack we control, and
   * the import and READY handshake both succeed on it -- but slot packets then
   * never arrive, exactly as with remote_session_control(FASTRPC_THREAD_PARAMS).
   * Priority was excluded: the thread inherits 192, the FastRPC default.
   *
   * So the deep-stack path is kept, gated, for whoever picks this up -- but it is
   * NOT the default, because a worker that cannot see packets is worse than one
   * with a small stack. */
  if (!irx_use_own_thread()) {
    irx_worker_arg_t direct;
    direct.queue_id = queue_id;
    direct.result = AEE_EFAILED;
    irx_worker_body(&direct);
    return (AEEResult)direct.result;
  }

  /* QuRT wants the stack from the heap; it must outlive the thread. */
  void *stack = memalign(128, IRX_WORKER_STACK_BYTES);
  if (!stack) {
    FARF(ERROR, "inner_rx: worker stack alloc (%u B) failed", (unsigned)IRX_WORKER_STACK_BYTES);
    return AEE_ENOMEMORY;
  }

  irx_worker_arg_t wa;
  wa.queue_id = queue_id;
  wa.result = AEE_EFAILED;

  qurt_thread_attr_t attr;
  qurt_thread_attr_init(&attr);
  qurt_thread_attr_set_name(&attr, "inner_rx");
  qurt_thread_attr_set_stack_addr(&attr, stack);
  qurt_thread_attr_set_stack_size(&attr, IRX_WORKER_STACK_BYTES);
  /* INHERIT the FastRPC thread's priority rather than picking one. A tight,
   * non-yielding spin at the wrong priority can starve whatever services the
   * queue transport, which looks exactly like "packets never arrive". */
  const int inherited = qurt_thread_get_priority(qurt_thread_get_id());
  const unsigned short prio = (inherited > 0 && inherited < 256) ? (unsigned short)inherited : 128;
  qurt_thread_attr_set_priority(&attr, prio);
  FARF(ALWAYS, "inner_rx: worker thread prio %u (inherited %d), stack %u B", (unsigned)prio,
       inherited, (unsigned)IRX_WORKER_STACK_BYTES);

  qurt_thread_t tid = 0;
  const int cerr = qurt_thread_create(&tid, &attr, irx_worker_body, &wa);
  if (cerr != QURT_EOK) {
    FARF(ERROR, "inner_rx: qurt_thread_create failed %d", cerr);
    free(stack);
    return AEE_EFAILED;
  }

  int status = 0;
  qurt_thread_join(tid, &status);
  free(stack);
  return (AEEResult)wa.result;
}

static void irx_worker_body(void *argp)
{
  irx_worker_arg_t *wa = (irx_worker_arg_t *)argp;
  const uint64 queue_id = wa->queue_id;
  irx_ctx_t *c = &g_ctx;
  int err = dspqueue_import(queue_id, NULL, NULL, NULL, &c->dq);
  if (err) {
    FARF(ERROR, "inner_rx: dspqueue_import failed 0x%08x", (unsigned)err);
    wa->result = err;
    return;
  }
  if ((err = irx_vtcm_setup(c)) != AEE_SUCCESS) {
    dspqueue_close(c->dq);
    wa->result = err;
    return;
  }
  /* After VTCM, because each worker's scratch is carved from it. If this fails the pool
   * stays down and irx_run_symbols() falls back to running every symbol on this thread --
   * slower, but correct, which is the right way for it to degrade. */
  irx_sym_pool_start();
  FARF(ALWAYS, "inner_rx: worker up, VTCM %u B, skel v%u, symbol pool %s (%u contexts)",
       (unsigned)c->vtcm_size, (unsigned)INNER_RX_SKEL_VERSION,
       g_sym_pool_up ? "up" : "DOWN (serial fallback)",
       g_sym_pool_up ? (unsigned)IRX_MAX_WORKERS : 1u);

  /* Tell ARM we are actually listening before it submits anything. */
  {
    inner_rx_q_resp_t ready;
    memset(&ready, 0, sizeof ready);
    ready.msg_type = INNER_RX_QMSG_READY;
    ready.skel_version = INNER_RX_SKEL_VERSION;
    ready.dsp_clk_hz = irx_dsp_clk_hz();
    /* Report the REAL VTCM geometry, rather than trusting "8 MB". The fused
     * stage-2 fan-out width is bounded by whichever runs out first, HVX contexts
     * or VTCM, and that has to be measured on the part. */
    {
      unsigned total = 0, avail = 0;
      compute_res_vtcm_page_t tl, al;
      memset(&tl, 0, sizeof tl);
      memset(&al, 0, sizeof al);
      if (HAP_compute_res_query_VTCM(0, &total, &tl, &avail, &al) == 0) {
        ready.phase_us[0] = total;
        ready.phase_us[1] = avail;
        ready.phase_us[2] = tl.page_list_len ? tl.page_list[0].page_size : 0;
        ready.phase_us[3] = tl.page_list_len ? tl.page_list[0].num_pages : 0;
        ready.phase_us[4] = al.page_list_len ? al.page_list[0].page_size : 0;
        ready.phase_us[5] = al.page_list_len ? al.page_list[0].num_pages : 0;
      }
    }
    ready.status = (uint32_t)qurt_thread_get_priority(qurt_thread_get_id());
    const int werr =
        dspqueue_write(c->dq, 0, 0, NULL, sizeof ready, (const uint8_t *)&ready, DSPQUEUE_TIMEOUT_NONE);
    if (werr)
      FARF(ERROR, "inner_rx: READY write failed 0x%08x", (unsigned)werr);
  }

  struct dspqueue_buffer bufs[INNER_RX_NUM_BUFS];
  uint32_t flags = 0, num_bufs = 0, msg_len = 0;
  uint64_t wd_last = HAP_perf_get_time_us();
  uint32_t wd_spins = 0;
  uint8_t msg[sizeof(inner_rx_q_req_t)];

  while (1) {
    err = dspqueue_read_noblock(c->dq, &flags, INNER_RX_NUM_BUFS, &num_bufs, bufs, sizeof msg,
                                &msg_len, msg);
    if (err == AEE_EWOULDBLOCK) {
      /* Idle watchdog -- see the note in ldpc_hexagon_imp.c. Without it an ARM-side death
       * that skips STOP leaves this spinning forever and leaks the PD. */
      /* Liveness, in the uncached diag page: a PD that has died silently and a
       * PD that is alive but never sees the packet look identical from ARM
       * otherwise -- both are just "no response". dg[8] separates them. */
      if (num_bufs > 4 && bufs[4].ptr && (wd_spins & 0x3FFu) == 0)
        ((volatile int16_t *)bufs[4].ptr)[8]++;
      if (++wd_spins >= IRX_IDLE_SPIN_CHECK) {
        wd_spins = 0;
        if (HAP_perf_get_time_us() - wd_last > IRX_IDLE_TIMEOUT_US) {
          FARF(ALWAYS, "inner_rx: idle watchdog fired, releasing the PD");
          break;
        }
      }
      continue; /* spin: no syscall, no futex */
    }
    wd_spins = 0;
    wd_last = HAP_perf_get_time_us();
    if (err) {
      FARF(ERROR, "inner_rx: read_noblock 0x%08x", (unsigned)err);
      break;
    }
    const inner_rx_q_req_t *r = (const inner_rx_q_req_t *)msg;
    if (r->msg_type == INNER_RX_QMSG_STOP)
      break;

    /* Stamp the diag page BEFORE touching anything the packet points at, so a
     * fault in validation or in the run is distinguishable from a packet that
     * never arrived. ARM reads this page uncached when no response comes back. */
    if (num_bufs > 4 && bufs[4].ptr) {
      int16_t *dgp = (int16_t *)bufs[4].ptr;
      dgp[0] = (int16_t)INNER_RX_DIAG_MAGIC;
      dgp[1] = IRX_PHASE_ENTER;
      dgp[2] = (int16_t)r->n_ue;
      dgp[3] = (int16_t)num_bufs;
    }

    inner_rx_q_resp_t resp;
    memset(&resp, 0, sizeof resp);
    resp.msg_type = INNER_RX_QMSG_DONE;
    resp.skel_version = INNER_RX_SKEL_VERSION;

    /* Per-UE parameters moved into the descriptor buffer at v3, so validation
     * splits: what is gNB-wide is checked once, the rest once per descriptor.
     * The bounds are checked against the buffers ARM actually mapped rather than
     * against compile-time maxima -- a descriptor with a bad offset would
     * otherwise read or write outside them, which is exactly the class of bug
     * the LDPC prep_e overrun was. */
    int bad = (r->msg_type != INNER_RX_QMSG_SLOT) || num_bufs < INNER_RX_NUM_BUFS
              || r->nb_rx_ant > IRX_MAX_RX || r->n_ue < 1u || r->n_ue > INNER_RX_MAX_UE;
    /* Only after num_bufs is known good: below that count the entry is uninitialised. */
    const inner_rx_ue_desc_t *desc = bad ? NULL : (const inner_rx_ue_desc_t *)bufs[INNER_RX_BUF_UEDESC].ptr;
    if (!bad && bufs[INNER_RX_BUF_UEDESC].size < (uint32_t)r->n_ue * sizeof(inner_rx_ue_desc_t))
      bad = 1;
    for (uint32_t u = 0; !bad && u < r->n_ue; u++) {
      const inner_rx_ue_desc_t *d = &desc[u];
      const uint32_t nsym = d->nsym;
      if (d->buffer_length > IRX_MAX_BL || d->nb_layer < 1u || d->nb_layer > IRX_MAX_LAYER
          || nsym > INNER_RX_MAX_SYM || d->length > d->buffer_length
          /* One layer has only the hoisted split kernels -- there is no monolithic
           * 1-layer stage-1 to fall back on when the estimate is not slot-invariant.
           * The ARM gate already demands chest_time == 1; refuse rather than apply
           * one symbol's channel to the whole slot. */
          || (d->nb_layer == 1u && r->chest_time != 1)) {
        bad = 1;
        break;
      }
      const uint64_t rxf_end = (uint64_t)d->rxf_off + (uint64_t)nsym * r->nb_rx_ant * d->buffer_length;
      const uint64_t chf_end = (uint64_t)d->chf_off
                               + (uint64_t)IRX_CHF_LAYOUTS
                                     * inner_rx_chf_layout_stride(d->nb_layer, r->nb_rx_ant, d->buffer_length);
      if (rxf_end * sizeof(INNER_RX_C16) > bufs[0].size || chf_end * sizeof(INNER_RX_C16) > bufs[1].size) {
        bad = 1;
        break;
      }
      for (uint32_t sy = 0; sy < nsym; sy++) {
        const uint64_t n = (uint64_t)d->re_per_sym[sy] * d->nb_layer * d->mod_order;
        const uint64_t off = (uint64_t)d->llr_off + d->llr_off_per_sym[sy];
        if (d->re_per_sym[sy] > d->length || (off + n) * sizeof(int16_t) > bufs[3].size
            || (d->has_scramble && (off + n) * sizeof(int16_t) > bufs[2].size)) {
          bad = 1;
          break;
        }
      }
    }

    if (bad) {
      resp.status = AEE_EBADPARM;
    } else {
      const uint64_t t_slot0 = HAP_perf_get_time_us();
      resp.n_llr = irx_run_slot(c, r, desc, (const INNER_RX_C16 *)bufs[0].ptr,
                                (const INNER_RX_C16 *)bufs[1].ptr,
                                (const int16_t *)bufs[2].ptr, (int16_t *)bufs[3].ptr,
                                (int16_t *)bufs[4].ptr, resp.phase_us);
      resp.wall_us = (uint32_t)(HAP_perf_get_time_us() - t_slot0);
    }

    struct dspqueue_buffer rb;
    memset(&rb, 0, sizeof rb);
    rb.fd = bufs[3].fd;
    rb.ptr = bufs[3].ptr;
    /* Only the bytes actually written, so the flush/invalidate does not walk the
     * whole 1.4 MB worst-case allocation every slot. */
    rb.size = resp.n_llr * sizeof(int16_t);
    /* Cache flags ONLY -- no REF/DEREF. Those maintain a reference count for
     * buffers mapped through the queue; ours are fastrpc_mmap'd for the session
     * lifetime, so there is no count to maintain. Passing REF|DEREF together is
     * self-cancelling nonsense and this write never completed with them set.
     * Matches the LDPC skel's response, which works on this hardware. */
    rb.flags = DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT;
    err = dspqueue_write(c->dq, 0, 1, &rb, sizeof resp, (const uint8_t *)&resp, DSPQUEUE_TIMEOUT_NONE);
    if (err)
      FARF(ERROR, "inner_rx: write (response) 0x%08x", (unsigned)err);
  }

  if (c->vtcm_ctx)
    HAP_compute_res_release(c->vtcm_ctx);
  dspqueue_close(c->dq);
  memset(c, 0, sizeof *c);
  wa->result = AEE_SUCCESS;
}

AEEResult inner_rx_hexagon_worker_stop(remote_handle64 handle, uint32 *status)
{
  /* Unused: ARM terminates the spinning worker with an INNER_RX_QMSG_STOP
   * packet, matching the LDPC offload. Kept so the IDL surface is symmetric. */
  if (status)
    *status = 0;
  return AEE_SUCCESS;
}

/*
 * Power/clock setup, mirroring the LDPC skel. Three separate things, none
 * optional:
 *
 *  1. apptype = COMPUTE_CLIENT_CLASS. Without it the PD is treated as a
 *     default (audio/voice-shaped) client. This is done FIRST because it
 *     changes how the framework provisions the session.
 *  2. HVX power-up. Our kernels are pure HVX; running them on unpowered HVX
 *     units is not a slow path, it is a fault.
 *  3. DCVS pinned to TURBO with sleep disabled. Without a vote the CDSP sits at
 *     the 19.2 MHz XO, which is ~76x slower than the 1459 MHz the kernels were
 *     measured at -- enough to look like a hang rather than a slowdown.
 *
 * Done in open() rather than worker_start() so the session is fully provisioned
 * before anything touches the queue.
 */
static uint32_t irx_dsp_clk_hz(void)
{
  HAP_power_response_t resp;
  memset(&resp, 0, sizeof resp);
  resp.type = HAP_power_get_clk_Freq;
  if (HAP_power_get(NULL, &resp) != 0)
    return 0;
  return (uint32_t)resp.clkFreqHz;
}

static void irx_power_setup(void)
{
  HAP_power_request_t req;

  memset(&req, 0, sizeof req);
  req.type = HAP_power_set_apptype;
  req.apptype = HAP_POWER_COMPUTE_CLIENT_CLASS;
  int rc = HAP_power_set(NULL, &req);
  FARF(ALWAYS, "inner_rx: set_apptype(COMPUTE) rc=%d", rc);

  memset(&req, 0, sizeof req);
  req.type = HAP_power_set_HVX;
  req.hvx.power_up = TRUE;
  rc = HAP_power_set(NULL, &req);
  FARF(ALWAYS, "inner_rx: set_HVX(power_up) rc=%d", rc);

  memset(&req, 0, sizeof req);
  req.type = HAP_power_set_DCVS_v3;
  req.dcvs_v3.set_dcvs_enable = TRUE;
  req.dcvs_v3.dcvs_enable = FALSE; /* pin the clock, no DCVS scaling */
  req.dcvs_v3.set_latency = TRUE;
  req.dcvs_v3.latency = 1;
  req.dcvs_v3.set_core_params = TRUE;
  req.dcvs_v3.core_params.min_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.core_params.max_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.core_params.target_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.set_bus_params = TRUE;
  req.dcvs_v3.bus_params.min_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.bus_params.max_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.bus_params.target_corner = HAP_DCVS_VCORNER_TURBO;
  req.dcvs_v3.set_sleep_disable = TRUE;
  req.dcvs_v3.sleep_disable = HAP_DCVS_LPM_LEVEL1;
  rc = HAP_power_set(NULL, &req);
  FARF(ALWAYS, "inner_rx: HAP_power_set(DCVS_v3/TURBO) rc=%d", rc);
}

AEEResult inner_rx_hexagon_open(const char *uri, remote_handle64 *h)
{
  irx_power_setup();
  *h = (remote_handle64)(void *)&g_ctx;
  return AEE_SUCCESS;
}

AEEResult inner_rx_hexagon_close(remote_handle64 h)
{
  return AEE_SUCCESS;
}
