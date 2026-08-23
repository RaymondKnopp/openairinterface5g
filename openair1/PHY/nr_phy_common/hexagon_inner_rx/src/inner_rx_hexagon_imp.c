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
void inner_rx_demap_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw);
void inner_rx_descramble_hvx(uint32_t n, int16_t *cw, const int16_t *scramble);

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
  INNER_RX_C16 *rho01, *rho10, *mag0, *mag1, *scF, *rxC0, *rxC1;
  int16_t *tl0, *tl1, *cw;
} irx_ctx_t;

static irx_ctx_t g_ctx;

#define VTCM_TAKE(p, bytes)                     \
  do {                                          \
    (p) = (void *)((uint8_t *)cur);             \
    cur = (uint8_t *)cur + (((bytes) + 127u) & ~127u); \
  } while (0)

static int irx_vtcm_setup(irx_ctx_t *c)
{
  const uint32_t bl = IRX_MAX_BL;
  const uint32_t c16 = 4u;
  const uint32_t need = ((4u * bl * c16) + (IRX_MAX_LAYER * IRX_MAX_RX * bl * c16) + (2u * bl * c16)
                         + (2u * bl * 8u * 2u) + (bl * 2u * 8u * 2u) + 8u * 128u);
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
  VTCM_TAKE(c->rho01, bl * c16);
  VTCM_TAKE(c->rho10, bl * c16);
  VTCM_TAKE(c->mag0, bl * c16);
  VTCM_TAKE(c->mag1, bl * c16);
  VTCM_TAKE(c->scF, IRX_MAX_LAYER * IRX_MAX_RX * bl * c16);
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
static uint32_t irx_run_slot(irx_ctx_t *c,
                             const inner_rx_q_req_t *r,
                             const INNER_RX_C16 *rxFext,
                             const INNER_RX_C16 *chFext,
                             const int16_t *scramble,
                             int16_t *llr_out,
                             uint32_t phase_us[INNER_RX_NUM_PHASES])
{
  const uint32_t maxlen = r->length, bl = r->buffer_length;
  const uint32_t per_sym_rxf = (uint32_t)r->nb_rx_ant * bl;
  const int hoist = (r->chest_time == 1);
  uint64_t t0, t1;

  /* --- slot-invariant pass: rho, mag, swapconj(chFext). Only valid when the
   *     channel estimates are the same for every symbol (chest_time == 1). --- */
  t0 = HAP_perf_get_time_us();
  if (hoist)
    inner_rx_stage1_slot_inv_hvx(maxlen, bl, r->nb_rx_ant, chFext, r->mod_order, r->output_shift,
                                 c->mag0, c->mag1, c->rho01, c->rho10, c->scF);
  t1 = HAP_perf_get_time_us();
  phase_us[0] = (uint32_t)(t1 - t0);

  uint32_t mrc = 0, llr = 0, dem = 0, written = 0;
  for (uint32_t s = 0; s < r->nsym; s++) {
    /* Data REs per symbol are NOT uniform: a DMRS symbol carries fewer. Using
     * r->length here instead of re_per_sym[] would write past each symbol's slice
     * and corrupt the codeword. */
    const uint32_t len = r->re_per_sym[s];
    if (len == 0)
      continue;
    const uint32_t per_sym_llr = len * r->nb_layer * r->mod_order;
    const INNER_RX_C16 *rxf = rxFext + (size_t)s * per_sym_rxf;
    int16_t *out = llr_out + r->llr_off_per_sym[s];

    t0 = HAP_perf_get_time_us();
    if (hoist)
      inner_rx_stage1_sym_hvx(len, bl, r->nb_rx_ant, rxf, chFext, c->scF, r->output_shift,
                              c->rxC0, c->rxC1);
    else /* no invariance: recompute everything per symbol */
      inner_rx_stage1_hvx(len, bl, r->nb_rx_ant, rxf, chFext, r->mod_order, r->output_shift,
                          c->rxC0, c->rxC1, c->mag0, c->mag1, c->rho01, c->rho10);
    t1 = HAP_perf_get_time_us();
    mrc += (uint32_t)(t1 - t0);

    t0 = t1;
    if (r->mod_order == 8) {
      inner_rx_llr256_lbest_hvx(c->rxC0, c->rxC1, c->mag0, c->mag1, c->tl0, c->rho01, len, r->pattern);
      inner_rx_llr256_lbest_hvx(c->rxC1, c->rxC0, c->mag1, c->mag0, c->tl1, c->rho10, len, r->pattern);
    } else {
      inner_rx_llr64_lbest_hvx(c->rxC0, c->rxC1, c->mag0, c->mag1, c->tl0, c->rho01, len);
      inner_rx_llr64_lbest_hvx(c->rxC1, c->rxC0, c->mag1, c->mag0, c->tl1, c->rho10, len);
    }
    t1 = HAP_perf_get_time_us();
    llr += (uint32_t)(t1 - t0);

    /* demap scatters into VTCM (vscatter is VTCM-only), then the descramble is a
     * contiguous elementwise pass, then one linear copy out to the shared buffer. */
    t0 = t1;
    inner_rx_demap_hvx(len, c->tl0, c->tl1, c->cw);
    if (r->has_scramble)
      inner_rx_descramble_hvx(per_sym_llr, c->cw, scramble + r->llr_off_per_sym[s]);
    memcpy(out, c->cw, per_sym_llr * sizeof(int16_t));
    t1 = HAP_perf_get_time_us();
    dem += (uint32_t)(t1 - t0);

    written += per_sym_llr;
  }
  phase_us[1] = mrc;
  phase_us[2] = llr;
  phase_us[3] = dem;
  return written;
}

/*
 * Blocking FastRPC call: import the queue, then spin. Terminated by an
 * INNER_RX_QMSG_STOP packet from ARM, not by worker_stop().
 */
AEEResult inner_rx_hexagon_worker_start(remote_handle64 handle, uint64 queue_id)
{
  irx_ctx_t *c = &g_ctx;
  int err = dspqueue_import(queue_id, NULL, NULL, NULL, &c->dq);
  if (err) {
    FARF(ERROR, "inner_rx: dspqueue_import failed 0x%08x", (unsigned)err);
    return err;
  }
  if ((err = irx_vtcm_setup(c)) != AEE_SUCCESS) {
    dspqueue_close(c->dq);
    return err;
  }
  FARF(ALWAYS, "inner_rx: worker up, VTCM %u B, skel v%u", (unsigned)c->vtcm_size,
       (unsigned)INNER_RX_SKEL_VERSION);

  struct dspqueue_buffer bufs[4];
  uint32_t flags = 0, num_bufs = 0, msg_len = 0;
  uint8_t msg[sizeof(inner_rx_q_req_t)];

  while (1) {
    err = dspqueue_read_noblock(c->dq, &flags, 4, &num_bufs, bufs, sizeof msg, &msg_len, msg);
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

    if (r->msg_type != INNER_RX_QMSG_SLOT || num_bufs < 4 || r->buffer_length > IRX_MAX_BL
        || r->nb_rx_ant > IRX_MAX_RX || r->nb_layer != IRX_MAX_LAYER) {
      resp.status = AEE_EBADPARM;
    } else {
      resp.n_llr = irx_run_slot(c, r, (const INNER_RX_C16 *)bufs[0].ptr,
                                (const INNER_RX_C16 *)bufs[1].ptr,
                                (const int16_t *)bufs[2].ptr, (int16_t *)bufs[3].ptr,
                                resp.phase_us);
    }

    struct dspqueue_buffer rb;
    memset(&rb, 0, sizeof rb);
    rb.fd = bufs[3].fd;
    rb.ptr = bufs[3].ptr;
    rb.size = bufs[3].size;
    rb.flags = DSPQUEUE_BUFFER_FLAG_REF | DSPQUEUE_BUFFER_FLAG_DEREF
               | DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT;
    err = dspqueue_write(c->dq, 0, 1, &rb, sizeof resp, (const uint8_t *)&resp, DSPQUEUE_TIMEOUT_NONE);
    if (err)
      FARF(ERROR, "inner_rx: write (response) 0x%08x", (unsigned)err);
  }

  if (c->vtcm_ctx)
    HAP_compute_res_release(c->vtcm_ctx);
  dspqueue_close(c->dq);
  memset(c, 0, sizeof *c);
  return AEE_SUCCESS;
}

AEEResult inner_rx_hexagon_worker_stop(remote_handle64 handle, uint32 *status)
{
  /* Unused: ARM terminates the spinning worker with an INNER_RX_QMSG_STOP
   * packet, matching the LDPC offload. Kept so the IDL surface is symmetric. */
  if (status)
    *status = 0;
  return AEE_SUCCESS;
}

AEEResult inner_rx_hexagon_open(const char *uri, remote_handle64 *h)
{
  *h = (remote_handle64)(void *)&g_ctx;
  return AEE_SUCCESS;
}

AEEResult inner_rx_hexagon_close(remote_handle64 h)
{
  return AEE_SUCCESS;
}
