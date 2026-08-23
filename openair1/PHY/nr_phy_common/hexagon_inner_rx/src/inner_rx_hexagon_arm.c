/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_hexagon_arm.c — ARM side of the PUSCH inner-RX offload (stage 1).
 *
 * Mirrors nrLDPC_decoder_hexagon/src/ldpc_hexagon_arm.c: rpcmem for the shared
 * buffers, a pthread parked in the blocking worker_start FastRPC call, and
 * per-slot traffic over a dspqueue so submission costs no syscall.
 *
 * The buffers are exposed to the caller (inner_rx_hex_buffers) so OAI can run
 * nr_ulsch_extract_rbs() straight into them. Nothing is copied across the
 * boundary: at ~1.68 MB in and ~944 kB out per slot, a copy-based interface
 * would need >5 GB/s.
 *
 * Usage from the gNB:
 *     inner_rx_hex_init(...)                      once
 *     b = inner_rx_hex_buffers()                  once
 *     ... extract into b->rxFext / b->chFext, fill b->scramble ...
 *     inner_rx_hex_slot(&params)                  per slot, blocks until done
 *     ... read b->llr ...
 *     inner_rx_hex_shutdown()                     at teardown
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>

#include "rpcmem.h"
#include "dspqueue.h"
#include "inner_rx_hexagon.h"
#include "../inc/inner_rx_hexagon_queue.h"
#include "inner_rx_hexagon_arm.h"

/* worst case we allocate for: 273 PRB, 4 Rx, 2 layers, 256QAM, 14 symbols */
#define IRX_A_BL 3280u
#define IRX_A_RX 4u
#define IRX_A_LAYER 2u
#define IRX_A_QM 8u
#define IRX_A_NSYM 14u

static remote_handle64 g_hdl = (remote_handle64)-1;
static dspqueue_t g_queue = NULL;
static pthread_t g_worker;
static int g_worker_up = 0, g_rpcmem_up = 0;
static inner_rx_hex_bufs_t g_bufs;
static int g_fd_rxf = -1, g_fd_chf = -1, g_fd_scr = -1, g_fd_llr = -1;
static uint32_t g_sz_rxf, g_sz_chf, g_sz_scr, g_sz_llr;

static void *worker_thread_func(void *arg)
{
  const uint64_t qid = *(const uint64_t *)arg;
  /* blocks on the DSP until it receives INNER_RX_QMSG_STOP */
  const int rc = inner_rx_hexagon_worker_start(g_hdl, qid);
  if (rc)
    fprintf(stderr, "inner_rx_hexagon: worker_start returned %d\n", rc);
  return NULL;
}

const inner_rx_hex_bufs_t *inner_rx_hex_buffers(void)
{
  return g_worker_up ? &g_bufs : NULL;
}

int inner_rx_hex_init(const char *uri)
{
  if (g_worker_up)
    return 0;

  /* rpcmem_init opens /dev/dma_heap/system so libcdsprpc can DMA the fastrpc
   * shell during remote_handle64_open. Must precede the open. */
  rpcmem_init();
  g_rpcmem_up = 1;

  int err = inner_rx_hexagon_open(uri ? uri : "file:///libinner_rx_hexagon_skel.so?inner_rx_hexagon_skel_handle_invoke&_modver=1.0",
                                  &g_hdl);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: open failed 0x%x\n", err);
    goto fail_rpcmem;
  }

  g_sz_rxf = inner_rx_rxf_bytes(IRX_A_NSYM, IRX_A_RX, IRX_A_BL);
  g_sz_chf = inner_rx_chf_bytes(IRX_A_LAYER, IRX_A_RX, IRX_A_BL);
  g_sz_scr = inner_rx_llr_count(IRX_A_NSYM, IRX_A_BL, IRX_A_LAYER, IRX_A_QM) * sizeof(int16_t);
  g_sz_llr = g_sz_scr;

  g_bufs.rxFext = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_rxf);
  g_bufs.chFext = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_chf);
  g_bufs.scramble = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_scr);
  g_bufs.llr = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_llr);
  if (!g_bufs.rxFext || !g_bufs.chFext || !g_bufs.scramble || !g_bufs.llr) {
    fprintf(stderr, "inner_rx_hexagon: rpcmem_alloc failed\n");
    goto fail_bufs;
  }
  g_fd_rxf = rpcmem_to_fd(g_bufs.rxFext);
  g_fd_chf = rpcmem_to_fd(g_bufs.chFext);
  g_fd_scr = rpcmem_to_fd(g_bufs.scramble);
  g_fd_llr = rpcmem_to_fd(g_bufs.llr);

  /* No ARM-side packet callback: we busy-poll the response, matching the LDPC
   * stub. 0/0 for the queue sizes takes the defaults. */
  err = dspqueue_create(CDSP_DOMAIN_ID, 0, 0, 0, NULL, NULL, NULL, &g_queue);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: dspqueue_create 0x%x\n", err);
    goto fail_bufs;
  }
  uint64_t qid = 0;
  if ((err = dspqueue_export(g_queue, &qid)) != 0) {
    fprintf(stderr, "inner_rx_hexagon: dspqueue_export 0x%x\n", err);
    goto fail_queue;
  }

  static uint64_t qid_store;
  qid_store = qid;
  if (pthread_create(&g_worker, NULL, worker_thread_func, &qid_store) != 0) {
    fprintf(stderr, "inner_rx_hexagon: pthread_create failed\n");
    goto fail_queue;
  }
  g_worker_up = 1;
  return 0;

fail_queue:
  dspqueue_close(g_queue);
  g_queue = NULL;
fail_bufs:
  if (g_bufs.rxFext) rpcmem_free(g_bufs.rxFext);
  if (g_bufs.chFext) rpcmem_free(g_bufs.chFext);
  if (g_bufs.scramble) rpcmem_free(g_bufs.scramble);
  if (g_bufs.llr) rpcmem_free(g_bufs.llr);
  memset(&g_bufs, 0, sizeof g_bufs);
  inner_rx_hexagon_close(g_hdl);
  g_hdl = (remote_handle64)-1;
fail_rpcmem:
  rpcmem_deinit();
  g_rpcmem_up = 0;
  return -1;
}

int inner_rx_hex_slot(const inner_rx_hex_params_t *pp, inner_rx_hex_stats_t *st)
{
  if (!g_worker_up)
    return -1;

  inner_rx_q_req_t req;
  memset(&req, 0, sizeof req);
  req.msg_type = INNER_RX_QMSG_SLOT;
  req.length = pp->length;
  req.buffer_length = pp->buffer_length;
  req.nb_rx_ant = pp->nb_rx_ant;
  req.nb_layer = pp->nb_layer;
  req.mod_order = pp->mod_order;
  req.nsym = pp->nsym;
  req.output_shift = pp->output_shift;
  req.chest_time = pp->chest_time;
  req.pattern = pp->pattern;
  req.has_scramble = pp->has_scramble;
  req.nvar = pp->nvar;
  req.frame_slot = pp->frame_slot;
  if (pp->nsym > INNER_RX_MAX_SYM)
    return -1;
  memcpy(req.re_per_sym, pp->re_per_sym, pp->nsym * sizeof(req.re_per_sym[0]));
  memcpy(req.llr_off_per_sym, pp->llr_off_per_sym, pp->nsym * sizeof(req.llr_off_per_sym[0]));

  const uint32_t rxf = inner_rx_rxf_bytes(pp->nsym, pp->nb_rx_ant, pp->buffer_length);
  const uint32_t chf = inner_rx_chf_bytes(pp->nb_layer, pp->nb_rx_ant, pp->buffer_length);
  /* total LLRs = last symbol's offset + its own count */
  uint32_t nll = 0;
  for (unsigned i = 0; i < pp->nsym; i++) {
    const uint32_t end = pp->llr_off_per_sym[i] + pp->re_per_sym[i] * pp->nb_layer * pp->mod_order;
    if (end > nll)
      nll = end;
  }

  struct dspqueue_buffer bufs[4];
  memset(bufs, 0, sizeof bufs);
  /* inputs: flush our writes so the DSP sees them; it does not write them back */
  bufs[0].fd = g_fd_rxf; bufs[0].ptr = g_bufs.rxFext; bufs[0].size = rxf;
  bufs[0].flags = DSPQUEUE_BUFFER_FLAG_REF | DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER;
  bufs[1].fd = g_fd_chf; bufs[1].ptr = g_bufs.chFext; bufs[1].size = chf;
  bufs[1].flags = DSPQUEUE_BUFFER_FLAG_REF | DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER;
  bufs[2].fd = g_fd_scr; bufs[2].ptr = g_bufs.scramble;
  bufs[2].size = pp->has_scramble ? nll * sizeof(int16_t) : 0;
  bufs[2].flags = DSPQUEUE_BUFFER_FLAG_REF | DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER;
  /* output: no flush needed on the way in, the DSP overwrites it */
  bufs[3].fd = g_fd_llr; bufs[3].ptr = g_bufs.llr; bufs[3].size = nll * sizeof(int16_t);
  bufs[3].flags = DSPQUEUE_BUFFER_FLAG_REF;

  int err = dspqueue_write_noblock(g_queue, 0, 4, bufs, sizeof req, (const uint8_t *)&req);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: write_noblock 0x%x\n", err);
    return -1;
  }

  /* Poll for the response. The DSP spins, so this is a short busy wait rather
   * than a futex sleep -- appropriate inside a slot deadline, but it means the
   * caller's core is occupied for the duration. */
  inner_rx_q_resp_t resp;
  uint32_t flags = 0, nb = 0, mlen = 0;
  struct dspqueue_buffer rb[1];
  for (;;) {
    err = dspqueue_read_noblock(g_queue, &flags, 1, &nb, rb, sizeof resp, &mlen, (uint8_t *)&resp);
    if (err == AEE_EWOULDBLOCK)
      continue;
    if (err) {
      fprintf(stderr, "inner_rx_hexagon: read_noblock 0x%x\n", err);
      return -1;
    }
    break;
  }
  if (resp.msg_type != INNER_RX_QMSG_DONE || resp.status != 0) {
    fprintf(stderr, "inner_rx_hexagon: slot failed, status 0x%x\n", resp.status);
    return -1;
  }
  if (st) {
    st->n_llr = resp.n_llr;
    st->skel_version = resp.skel_version;
    for (int i = 0; i < INNER_RX_NUM_PHASES; i++)
      st->phase_us[i] = resp.phase_us[i];
  }
  return 0;
}

void inner_rx_hex_shutdown(void)
{
  if (!g_worker_up)
    return;
  inner_rx_q_req_t stop;
  memset(&stop, 0, sizeof stop);
  stop.msg_type = INNER_RX_QMSG_STOP;
  dspqueue_write(g_queue, 0, 0, NULL, sizeof stop, (const uint8_t *)&stop, DSPQUEUE_TIMEOUT_NONE);
  pthread_join(g_worker, NULL);
  g_worker_up = 0;

  dspqueue_close(g_queue);
  g_queue = NULL;
  rpcmem_free(g_bufs.rxFext);
  rpcmem_free(g_bufs.chFext);
  rpcmem_free(g_bufs.scramble);
  rpcmem_free(g_bufs.llr);
  memset(&g_bufs, 0, sizeof g_bufs);
  inner_rx_hexagon_close(g_hdl);
  g_hdl = (remote_handle64)-1;
  if (g_rpcmem_up) {
    rpcmem_deinit();
    g_rpcmem_up = 0;
  }
}
