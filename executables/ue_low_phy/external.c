/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include "external.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"
#include "common/utils/threadPool/pthread_utils.h"

typedef struct {
  ue_low_phy_host_t host; ///< first: the host handle is the object
  NR_DL_FRAME_PARMS fp;
  ue_low_phy_frontend_t *fe;
  ue_low_phy_port_t *port;
  pthread_mutex_t mutex; ///< guards running
  bool running;
  bool started;
  pthread_t rx_thread;
  pthread_t tx_thread;

  // RX thread
  uint64_t next_sym; ///< next symbol to publish
  uint64_t rx_lost; ///< symbols that never came, published as zeros
  uint64_t rx_old; ///< symbols that came after their place was published

  // TX thread
  bool member;
  uint64_t next_slot; ///< next slot to hand to the front end
  uint32_t ta; ///< of the last slot
  c16_t *row[UE_LOW_PHY_MAX_ANT];
  uint64_t tx_symbols;
  uint64_t tx_prach;
} external_t;

static bool is_running(external_t *x)
{
  mutexlock(x->mutex);
  const bool running = x->running;
  mutexunlock(x->mutex);
  return running;
}

/* ------------------------------------------------------------------------- */
/* RX                                                                        */
/* ------------------------------------------------------------------------- */

// Writes one symbol into the port's ring (rows NULL: lost, zeros) and publishes it.
static void publish_symbol(external_t *x, const c16_t **rows)
{
  const NR_DL_FRAME_PARMS *fp = &x->fp;
  ue_low_phy_port_mem_t *s = x->port->mem;
  const uint64_t k = x->next_sym;
  const int sps = fp->symbols_per_slot;
  const int n_re = fp->N_RB_DL * NR_NB_SC_PER_RB;
  c16_t rot = fp->symbol_rotation[link_type_dl][(k / sps % fp->slots_per_subframe) * sps + k % sps];
  rot.i = -rot.i;
  for (int a = 0; a < fp->nb_antennas_rx; a++) {
    c16_t *dst = ue_low_phy_port_rx_ring(x->port, a) + (k % s->geo.ring_symbols) * s->geo.fft_size;
    if (!rows) {
      memset(dst, 0, n_re * sizeof(*dst));
      continue;
    }
    // As apply_nr_rotation_symbol_fftshifted_RX(), copying in the same pass.
    rotate_cpx_vector(rows[a], rot, dst, n_re, 15);
    mult_cpx_vector(dst, fp->timeshift_symbol_rotation, dst, n_re, 15);
  }
  x->next_sym = k + 1;
  ue_low_phy_progress_raise(&s->rx_published, k + 1);
  if ((k + 1) % sps)
    return;
  ue_low_phy_progress_add(&s->host_work, 1);
  const int32_t shift = ue_low_phy_port_take_timing_shift(x->port);
  if (shift)
    x->fe->adjust_timing(x->fe, shift);
}

static void *rx_thread(void *arg)
{
  external_t *x = arg;
  const int sps = x->fp.symbols_per_slot;
  const uint32_t ring = x->port->mem->geo.ring_symbols;
  uint32_t req = 0;
  int pci = -1;
  uint32_t timeout_ms = 0;
  ue_low_phy_cell_t cell = {0};
  bool searching = false, found = false, anchored = false;

  while (is_running(x)) {
    if (!searching && ue_low_phy_port_take_sync_request(x->port, &req, &pci, &timeout_ms)) {
      if (anchored)
        ue_low_phy_port_answer_sync(x->port, req, 0);
      else
        searching = true;
    }
    if (!found) {
      if (!searching) {
        usleep(1000);
        continue;
      }
      const int rc = x->fe->find_cell(x->fe, pci, timeout_ms, &cell);
      if (rc < 0) {
        ue_low_phy_port_answer_sync(x->port, req, rc);
        searching = false;
      }
      found = rc > 0;
      continue;
    }

    uint64_t k;
    const c16_t *rows[UE_LOW_PHY_MAX_ANT];
    if (x->fe->dl_get(x->fe, &k, rows, 10000) <= 0)
      continue;
    if (!anchored) {
      if (k % sps)
        continue; // the timeline starts with a whole slot
      x->next_sym = k;
      cell.first_slot = k / sps;
      ue_low_phy_port_anchor(x->port, &cell, k);
      ue_low_phy_port_answer_sync(x->port, req, 0);
      anchored = true;
      searching = false;
      LOG_I(PHY,
            "[ue-low-phy] external Low-PHY: PCI %d, first slot %lu (frame %lu.%lu)\n",
            cell.pci,
            cell.first_slot,
            cell.first_slot / x->fp.slots_per_frame,
            cell.first_slot % x->fp.slots_per_frame);
    }
    if (k < x->next_sym) {
      x->rx_old++;
      continue;
    }
    x->rx_lost += k - x->next_sym;
    if (k - x->next_sym > ring)
      x->next_sym = k - ring; // a long interruption: no use in filling the ring more than once
    while (x->next_sym < k)
      publish_symbol(x, NULL);
    publish_symbol(x, rows);
  }
  return NULL;
}

/* ------------------------------------------------------------------------- */
/* TX                                                                        */
/* ------------------------------------------------------------------------- */

// Frees the PRACH entries of slots before slot. Holding the client's monitor.
static void release_prach(external_t *x, uint64_t slot)
{
  for (int i = 0; i < UE_LOW_PHY_MAX_PRACH; i++) {
    ue_low_phy_entry_hdr_t *e = ue_low_phy_port_prach_entry(x->port, 0, i);
    if (e->tag && e->tag - 1 < slot)
      e->tag = 0;
  }
}

// Joining, leaving and closing. Holding the client's monitor.
static void update_member(external_t *x, ue_low_phy_client_info_t *cs)
{
  const bool was_member = x->member;
  if (cs->state == UE_LOW_PHY_CLIENT_JOINING) {
    ue_low_phy_port_mem_t *s = x->port->mem;
    const uint64_t now = ue_low_phy_progress_get(&s->rx_published) / s->geo.symbols_per_slot;
    if (cs->join_slot <= now)
      cs->join_slot = now + 1;
    cs->host_slot = x->next_slot = cs->join_slot;
    x->ta = cs->join_ta;
    cs->state = UE_LOW_PHY_CLIENT_MEMBER;
    x->member = true;
  } else if (cs->state == UE_LOW_PHY_CLIENT_CLOSING) {
    cs->state = UE_LOW_PHY_CLIENT_FREE;
    x->member = false;
  } else if (cs->state == UE_LOW_PHY_CLIENT_LEAVING && (!x->member || x->next_slot > cs->leave_slot)) {
    cs->state = UE_LOW_PHY_CLIENT_OPEN;
    x->member = false;
  } else {
    return;
  }
  if (!x->member)
    release_prach(x, UINT64_MAX);
  ue_low_phy_monitor_notify(&cs->monitor);
  if (x->member != was_member)
    ue_low_phy_port_set_timing_master(x->port, x->member ? 0 : -1);
}

static void send_slot(external_t *x, uint64_t slot, const ue_low_phy_slot_record_t *r)
{
  const NR_DL_FRAME_PARMS *fp = &x->fp;
  const int sps = fp->symbols_per_slot;
  const int n_re = fp->N_RB_UL * NR_NB_SC_PER_RB;
  uint32_t used = 0;
  for (int sym = 0; sym < sps; sym++) {
    if (!(r->used_symbols & (1u << sym)))
      continue;
    const uint64_t k = slot * sps + sym;
    ue_low_phy_entry_hdr_t *e = ue_low_phy_port_tx_entry(x->port, 0, k);
    if (e->tag != k + 1) {
      LOG_E(PHY, "[ue-low-phy] slot record lists symbol %lu, but it was not posted\n", k);
      continue;
    }
    const c16_t rot = fp->symbol_rotation[link_type_ul][(slot % fp->slots_per_subframe) * sps + sym];
    for (int a = 0; a < fp->nb_antennas_tx; a++)
      rotate_cpx_vector(ue_low_phy_entry_tx_data(x->port, e, a), rot, x->row[a], n_re, 15);
    x->fe->ul_symbol(x->fe, slot, sym, x->row);
    used |= 1u << sym;
    x->tx_symbols++;
  }
  ue_low_phy_prach_t prach;
  const ue_low_phy_entry_hdr_t *e = r->prach >= 0 ? ue_low_phy_port_prach_entry(x->port, 0, r->prach) : NULL;
  if (e && e->tag != slot + 1)
    e = NULL;
  if (e) {
    prach = (ue_low_phy_prach_t){.time_offset = e->time_offset, .ncp = e->ncp, .dftlen = e->dftlen, .reps = e->reps};
    x->fe->ul_prach(x->fe, slot, &prach, (const c16_t *)(e + 1));
    x->tx_prach++;
  }
  x->fe->ul_slot(x->fe, slot, used, e ? &prach : NULL, r->ta_samples);
}

static void *tx_thread(void *arg)
{
  external_t *x = arg;
  ue_low_phy_port_mem_t *s = x->port->mem;
  ue_low_phy_client_info_t *cs = &s->clients[0];
  while (is_running(x)) {
    // Anything posted from here on ends the wait at the end of the pass.
    const uint64_t seen = ue_low_phy_progress_get(&s->host_work);
    ue_low_phy_monitor_lock(&cs->monitor);
    update_member(x, cs);
    while (x->member) {
      const uint64_t slot = x->next_slot;
      // The record is read, like the symbols it covers, after its tag under the monitor.
      ue_low_phy_slot_record_t r = *ue_low_phy_port_record(x->port, 0, slot);
      if (r.tag != slot + 1) {
        if (slot >= cs->skip_through)
          break;
        r = (ue_low_phy_slot_record_t){.prach = -1, .ta_samples = x->ta};
      }
      x->ta = r.ta_samples;
      ue_low_phy_monitor_unlock(&cs->monitor);
      send_slot(x, slot, &r);
      ue_low_phy_monitor_lock(&cs->monitor);
      x->next_slot = cs->host_slot = slot + 1;
      release_prach(x, slot + 1);
      ue_low_phy_monitor_notify(&cs->monitor);
      update_member(x, cs);
    }
    ue_low_phy_monitor_unlock(&cs->monitor);
    ue_low_phy_progress_wait(&s->host_work, seen + 1, 1000);
  }
  return NULL;
}

/* ------------------------------------------------------------------------- */
/* Host                                                                      */
/* ------------------------------------------------------------------------- */

static int external_start(ue_low_phy_host_t *host)
{
  external_t *x = (external_t *)host;
  if (x->fe->start(x->fe) < 0)
    return -1;
  x->running = x->started = true;
  threadCreate(&x->rx_thread, rx_thread, x, "ue_low_phy_rx", -1, OAI_PRIORITY_RT_MAX);
  threadCreate(&x->tx_thread, tx_thread, x, "ue_low_phy_tx", -1, OAI_PRIORITY_RT_MAX);
  return 0;
}

static int64_t external_rx_time(ue_low_phy_host_t *host)
{
  external_t *x = (external_t *)host;
  return x->fe->rx_time(x->fe);
}

static void external_destroy(ue_low_phy_host_t *host)
{
  external_t *x = (external_t *)host;
  mutexlock(x->mutex);
  x->running = false;
  mutexunlock(x->mutex);
  ue_low_phy_port_stop(x->port);
  if (x->started) {
    pthread_join(x->tx_thread, NULL);
    pthread_join(x->rx_thread, NULL);
  }
  LOG_I(PHY,
        "[ue-low-phy] external host: %lu symbols lost, %lu after their time; uplink symbols %lu, prach %lu\n",
        x->rx_lost,
        x->rx_old,
        x->tx_symbols,
        x->tx_prach);
  x->fe->destroy(x->fe);
  ue_low_phy_port_destroy(x->port);
  for (int a = 0; a < x->fp.nb_antennas_tx; a++)
    free(x->row[a]);
  mutexdestroy(x->mutex);
  free(x);
}

ue_low_phy_host_t *ue_low_phy_external_create(const NR_DL_FRAME_PARMS *fp, ue_low_phy_frontend_t *fe)
{
  external_t *x = malloc16_clear_or_fail(sizeof(*x));
  AssertFatal(fp->nb_antennas_rx <= UE_LOW_PHY_MAX_ANT && fp->nb_antennas_tx <= UE_LOW_PHY_MAX_ANT, "too many antennas\n");
  x->fp = *fp;
  x->fe = fe;
  mutexinit(x->mutex);
  for (int a = 0; a < fp->nb_antennas_tx; a++)
    x->row[a] = malloc16_clear_or_fail(fp->ofdm_symbol_size * sizeof(c16_t));
  const ue_low_phy_geometry_t geo = {
      .fft_size = fp->ofdm_symbol_size,
      .n_rb_dl = fp->N_RB_DL,
      .n_rb_ul = fp->N_RB_UL,
      .nb_rx = fp->nb_antennas_rx,
      .nb_tx = fp->nb_antennas_tx,
      .symbols_per_slot = fp->symbols_per_slot,
      .slots_per_frame = fp->slots_per_frame,
      .ring_symbols = 2 * fp->slots_per_frame * fp->symbols_per_slot,
      .prach_max_samples = fp->samples_per_subframe * 1000 / 1250, // long preamble, as device.c
      .max_clients = 1,
  };
  x->port = ue_low_phy_port_create(&geo);
  x->host = (ue_low_phy_host_t){.port = x->port, .start = external_start, .rx_time = external_rx_time, .destroy = external_destroy};
  return &x->host;
}
