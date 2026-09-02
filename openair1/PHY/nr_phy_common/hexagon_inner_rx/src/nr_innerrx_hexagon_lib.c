/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * nr_innerrx_hexagon_lib.c — libinnerrx_hexagon.so: adapts OAI's pluggable
 * inner-receiver interface (nr_innerrx_if.h) onto the CDSP offload
 * (inner_rx_hexagon_arm.h).
 *
 * This file is the entire reason the offload is a shared library: everything it
 * pulls in transitively -- libcdsprpc, rpcmem, dspqueue -- is Qualcomm-only.
 * Keeping it here means nr-softmodem links none of it and still builds on x86.
 *
 * Selected at runtime with:
 *     --loader.innerrx.shlibversion _hexagon
 */

#include <stdio.h>
#include <string.h>

#include "PHY/NR_TRANSPORT/nr_innerrx_if.h"
#include "inner_rx_hexagon_arm.h"

/* Geometry the DSP-side buffers were allocated for; see inner_rx_hexagon_arm.c. */
#define LIB_MAX_BL 3280u
#define LIB_MAX_RX 4u
#define LIB_MAX_LAYER 2u
#define LIB_MAX_QM 8u
#define LIB_MAX_NSYM 14u

int nr_innerrx_init(void)
{
  return inner_rx_hex_init(NULL);
}

int nr_innerrx_shutdown(void)
{
  inner_rx_hex_shutdown();
  return 0;
}

int nr_innerrx_buffers(const nr_innerrx_geom_t *g, nr_innerrx_bufs_t *out)
{
  const inner_rx_hex_bufs_t *b = inner_rx_hex_buffers();
  if (!b || !g || !out)
    return -1;

  /* The shared buffers are allocated once for the worst case. Refuse rather than
   * silently overrun if the caller asks for a bigger slot than we sized for --
   * the caller falls back to the native path. */
  if (g->buffer_length > LIB_MAX_BL || g->nb_rx_ant > LIB_MAX_RX || g->nb_layer > LIB_MAX_LAYER
      || g->qam_mod_order > LIB_MAX_QM || g->nsym > LIB_MAX_NSYM) {
    fprintf(stderr,
            "innerrx_hexagon: geometry bl=%u rx=%u lay=%u qm=%u nsym=%u exceeds the allocated"
            " maximum (%u/%u/%u/%u/%u)\n",
            g->buffer_length, g->nb_rx_ant, g->nb_layer, g->qam_mod_order, g->nsym, LIB_MAX_BL,
            LIB_MAX_RX, LIB_MAX_LAYER, LIB_MAX_QM, LIB_MAX_NSYM);
    return -1;
  }
  /* What is ported, and it differs by layer count -- keep the two cases apart:
   *   1 layer  all four orders (per-layer MRC + threshold demap)
   *   2 layers 64/256QAM only; 2-layer QPSK/16QAM are full-ML on the CPU and
   *            have no Hexagon kernel, so they must fall through to native. */
  const int qm = g->qam_mod_order;
  const int ok = (g->nb_layer == 1 && (qm == 2 || qm == 4 || qm == 6 || qm == 8))
                 || (g->nb_layer == 2 && (qm == 6 || qm == 8));
  if (!ok)
    return -1;

  out->rxFext = (c16_t *)b->rxFext;
  out->chFext = (c16_t *)b->chFext;
  out->scramble = b->scramble;
  out->llr = b->llr;
  return 0;
}

int nr_innerrx_slot(const nr_innerrx_slot_t *r, nr_innerrx_stats_t *st)
{
  if (!r)
    return -1;

  inner_rx_hex_params_t p;
  memset(&p, 0, sizeof p);
  p.re_per_sym = r->re_per_sym;
  p.llr_off_per_sym = r->llr_off_per_sym;
  p.length = r->geom.length;
  p.buffer_length = r->geom.buffer_length;
  p.nb_rx_ant = r->geom.nb_rx_ant;
  p.nb_layer = r->geom.nb_layer;
  p.mod_order = r->geom.qam_mod_order;
  p.nsym = r->geom.nsym;
  p.output_shift = r->log2_maxh;
  p.chest_time = r->chest_time;
  p.pattern = r->lbest_pattern;
  p.has_scramble = r->has_scramble;
  p.dmrs_sym_mask = r->dmrs_sym_mask;
  p.scramble_refilled = r->scramble_refilled;
  p.nvar = r->nvar;
  p.frame_slot = r->frame_slot;

  inner_rx_hex_stats_t s;
  memset(&s, 0, sizeof s);
  if (inner_rx_hex_slot(&p, &s) != 0)
    return -1;

  if (st) {
    for (int i = 0; i < NR_INNERRX_NUM_PHASES && i < INNER_RX_HEX_NUM_PHASES; i++)
      st->phase_us[i] = s.phase_us[i];
    st->backend_version = s.skel_version;
    st->submit_us = s.submit_us;
    st->wait_us = s.wait_us;
    st->dsp_wall_us = s.dsp_wall_us;
  }
  return 0;
}
