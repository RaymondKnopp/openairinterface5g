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
                              int16_t *out, const INNER_RX_C16 *rho, uint32_t length);
void inner_rx_llr256_lbest_hvx(const INNER_RX_C16 *z1, const INNER_RX_C16 *z2,
                               const INNER_RX_C16 *cm0, const INNER_RX_C16 *cm1,
                               int16_t *out, const INNER_RX_C16 *rho, uint32_t length, int pattern);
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
  INNER_RX_C16 *rxC0, *rxC1;
  int16_t *tl0, *tl1, *cw;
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
  const uint32_t need = (IRX_CHF_LAYOUTS * ((4u * bl * c16) + (IRX_MAX_LAYER * IRX_MAX_RX * bl * c16))
                         + (2u * bl * c16) + (2u * bl * 8u * 2u) + (bl * 2u * 8u * 2u)
                         + (IRX_CHF_LAYOUTS + 1u) * 8u * 128u);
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
  VTCM_TAKE(c->rxC0, bl * c16);
  VTCM_TAKE(c->rxC1, bl * c16);
  VTCM_TAKE(c->tl0, bl * 8u * 2u);
  VTCM_TAKE(c->tl1, bl * 8u * 2u);
  VTCM_TAKE(c->cw, bl * 2u * 8u * 2u);
  return AEE_SUCCESS;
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
#define IRX_EARLY_WAKEUP_SYMS 3u /* symbols of work left when the hint is sent */
#define IRX_EARLY_WAKEUP_US (190u * IRX_EARLY_WAKEUP_SYMS)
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

static uint32_t irx_run_slot(irx_ctx_t *c,
                             const inner_rx_q_req_t *r,
                             const INNER_RX_C16 *rxFext,
                             const INNER_RX_C16 *chFext,
                             const int16_t *scramble,
                             int16_t *llr_out,
                             int16_t *dg,
                             uint32_t phase_us[INNER_RX_NUM_PHASES])
{
  const uint32_t maxlen = r->length, bl = r->buffer_length;
  const uint32_t per_sym_rxf = (uint32_t)r->nb_rx_ant * bl;
  const int hoist = (r->chest_time == 1);
  uint64_t t0, t1;

  /* Progress markers in the uncached diag page; see INNER_RX_DIAG_BYTES. */
  dg[0] = (int16_t)INNER_RX_DIAG_MAGIC;
  dg[1] = IRX_PHASE_ENTER;
  dg[2] = -1;
  dg[3] = 0;
  dg[4] = (int16_t)bl;
  dg[5] = (int16_t)maxlen;
  dg[6] = (int16_t)r->nsym;
  dg[7] = (int16_t)r->nb_rx_ant;

  /* --- slot-invariant pass: rho, mag, swapconj(chFext), ONCE PER LAYOUT. Within
   *     a layout the estimate is the same for every symbol using it, which is
   *     what chest_time == 1 buys; ACROSS layouts it is not, because a DMRS
   *     symbol's estimate is packed from different subcarriers. Run only the
   *     layouts this slot actually uses, so a slot with no DMRS data symbol pays
   *     exactly what it did before. --- */
  const uint32_t chf_stride = inner_rx_chf_layout_stride(r->nb_layer, r->nb_rx_ant, bl);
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
        inner_rx_stage1_slot_1layer_hvx(layout_len[L], bl, r->nb_rx_ant,
                                        chFext + (size_t)L * chf_stride, r->mod_order,
                                        r->output_shift, c->mag0[L], c->mag1[L], c->rho01[L],
                                        c->scF[L]);
      else
        inner_rx_stage1_slot_inv_hvx(layout_len[L], bl, r->nb_rx_ant,
                                     chFext + (size_t)L * chf_stride, r->mod_order,
                                     r->output_shift, c->mag0[L], c->mag1[L], c->rho01[L],
                                     c->rho10[L], c->scF[L]);
    }
  }
  t1 = HAP_perf_get_time_us();
  phase_us[0] = (uint32_t)(t1 - t0);

  uint32_t mrc = 0, llr = 0, dem = 0, descr = 0, cpy = 0, written = 0;
  for (uint32_t s = 0; s < r->nsym; s++) {
    /* Data REs per symbol are NOT uniform: a DMRS symbol carries fewer. Using
     * r->length here instead of re_per_sym[] would write past each symbol's slice
     * and corrupt the codeword. */
    const uint32_t len = r->re_per_sym[s];
    if (len == 0)
      continue;
    irx_progress(c, IRX_PHASE_SYM_LOOP, (int)s);
    dg[1] = IRX_PHASE_SYM_LOOP;
    dg[2] = (int16_t)s;
    dg[3] = (int16_t)len;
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
      inner_rx_stage1_sym_1layer_hvx(len, bl, r->nb_rx_ant, rxf, chf, c->scF[L], r->output_shift,
                                     c->rxC0);
    else if (hoist)
      inner_rx_stage1_sym_hvx(len, bl, r->nb_rx_ant, rxf, chf, c->scF[L], r->output_shift,
                              c->rxC0, c->rxC1);
    else /* no invariance: recompute everything per symbol */
      inner_rx_stage1_hvx(len, bl, r->nb_rx_ant, rxf, chf, r->mod_order, r->output_shift,
                          c->rxC0, c->rxC1, c->mag0[L], c->mag1[L], c->rho01[L], c->rho10[L]);
    t1 = HAP_perf_get_time_us();
    mrc += (uint32_t)(t1 - t0);

    irx_progress(c, IRX_PHASE_LLR, (int)s);
    dg[1] = IRX_PHASE_LLR;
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
        case 2: inner_rx_llr_qpsk_1layer_hvx(len, c->rxC0, c->cw); break;
        case 4: inner_rx_llr_16qam_1layer_hvx(len, c->rxC0, c->mag0[L], c->cw); break;
        case 6: inner_rx_llr_64qam_1layer_hvx(len, c->rxC0, c->mag0[L], c->mag1[L], c->cw); break;
        default: inner_rx_llr_256qam_1layer_hvx(len, c->rxC0, c->mag0[L], c->mag1[L], c->rho01[L],
                                                c->cw); break;
      }
    } else if (r->mod_order == 8) {
      inner_rx_llr256_lbest_hvx(c->rxC0, c->rxC1, c->mag0[L], c->mag1[L], c->tl0, c->rho01[L], len,
                                r->pattern);
      inner_rx_llr256_lbest_hvx(c->rxC1, c->rxC0, c->mag1[L], c->mag0[L], c->tl1, c->rho10[L], len,
                                r->pattern);
    } else {
      inner_rx_llr64_lbest_hvx(c->rxC0, c->rxC1, c->mag0[L], c->mag1[L], c->tl0, c->rho01[L], len);
      inner_rx_llr64_lbest_hvx(c->rxC1, c->rxC0, c->mag1[L], c->mag0[L], c->tl1, c->rho10[L], len);
    }
    t1 = HAP_perf_get_time_us();
    llr += (uint32_t)(t1 - t0);

    /* demap scatters into VTCM (vscatter is VTCM-only), then the descramble is a
     * contiguous elementwise pass, then one linear copy out to the shared buffer. */
    t0 = t1;
    irx_progress(c, IRX_PHASE_DEMAP, (int)s);
    /* Early wakeup: tell ARM we are nearly done so it can come out of its wait
     * before the real packet lands, instead of paying the wake latency after it.
     * Fired once, entering the LAST symbol, with wakeup_delay set to roughly the
     * work left. Tune with DSPQUEUE_STAT_EARLY_WAKEUP_WAIT_TIME (want ~0) and
     * DSPQUEUE_STAT_EARLY_WAKEUP_MISSES (>0 means fired too early). */
    if (s + IRX_EARLY_WAKEUP_SYMS == r->nsym)
      dspqueue_write_early_wakeup_noblock(c->dq, IRX_EARLY_WAKEUP_US, 0);

    dg[1] = IRX_PHASE_DEMAP;
    if (r->nb_layer != 1u) /* one layer produced codeword order directly */
      inner_rx_demap_hvx(len, c->tl0, c->tl1, c->cw);
    uint64_t t2 = HAP_perf_get_time_us();
    dem += (uint32_t)(t2 - t0);

    /* Descramble VTCM -> shared DDR in ONE vector pass. This used to be an
     * in-place VTCM descramble followed by memcpy(out, cw): the memcpy alone was
     * 4486 us/slot (904 kB at ~200 MB/s) because scalar reads of VTCM are
     * pathologically slow, against 399 us for the vector descramble over the same
     * data. Fusing removes the scalar traffic and one whole pass. */
    irx_progress(c, IRX_PHASE_DESCRAMBLE, (int)s);
    dg[1] = IRX_PHASE_DESCRAMBLE;
    if (r->has_scramble)
      inner_rx_descramble_out_hvx(per_sym_llr, c->cw, scramble + r->llr_off_per_sym[s], out);
    else
      inner_rx_copy_out_hvx(per_sym_llr, c->cw, out);
    t1 = HAP_perf_get_time_us();
    descr += (uint32_t)(t1 - t2);
    cpy = 0; /* the separate copy is gone */

    written += per_sym_llr;
  }
  phase_us[1] = mrc;
  phase_us[2] = llr;
  phase_us[3] = dem;
  phase_us[4] = descr;
  phase_us[5] = cpy;
  irx_progress(c, IRX_PHASE_DONE, -1);
  dg[1] = IRX_PHASE_DONE;
  return written;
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
#define IRX_WORKER_STACK_BYTES (256u * 1024u)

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
  FARF(ALWAYS, "inner_rx: worker up, VTCM %u B, skel v%u", (unsigned)c->vtcm_size,
       (unsigned)INNER_RX_SKEL_VERSION);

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
  uint8_t msg[sizeof(inner_rx_q_req_t)];

  while (1) {
    err = dspqueue_read_noblock(c->dq, &flags, INNER_RX_NUM_BUFS, &num_bufs, bufs, sizeof msg,
                                &msg_len, msg);
    if (err == AEE_EWOULDBLOCK)
      continue; /* spin: no syscall, no futex */
    if (err) {
      FARF(ERROR, "inner_rx: read_noblock 0x%08x", (unsigned)err);
      break;
    }
    const inner_rx_q_req_t *r = (const inner_rx_q_req_t *)msg;
    if (r->msg_type == INNER_RX_QMSG_STOP)
      break;

    inner_rx_q_resp_t resp;
    memset(&resp, 0, sizeof resp);
    resp.msg_type = INNER_RX_QMSG_DONE;
    resp.skel_version = INNER_RX_SKEL_VERSION;

    if (r->msg_type != INNER_RX_QMSG_SLOT || num_bufs < INNER_RX_NUM_BUFS || r->buffer_length > IRX_MAX_BL
        || r->nb_rx_ant > IRX_MAX_RX || r->nb_layer < 1u || r->nb_layer > IRX_MAX_LAYER
        /* One layer has only the hoisted split kernels -- there is no monolithic
         * 1-layer stage-1 to fall back on when the estimate is not slot-invariant.
         * The ARM gate already demands chest_time == 1; refuse rather than apply
         * one symbol's channel to the whole slot. */
        || (r->nb_layer == 1u && r->chest_time != 1)) {
      resp.status = AEE_EBADPARM;
    } else {
      resp.n_llr = irx_run_slot(c, r, (const INNER_RX_C16 *)bufs[0].ptr,
                                (const INNER_RX_C16 *)bufs[1].ptr,
                                (const int16_t *)bufs[2].ptr, (int16_t *)bufs[3].ptr,
                                (int16_t *)bufs[4].ptr, resp.phase_us);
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
