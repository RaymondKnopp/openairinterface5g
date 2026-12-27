/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "serve.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"
#include "common/utils/threadPool/pthread_utils.h"
#include "link.h"

#define STAGED_SLOTS 16 ///< uplink slots collected at a time: far more than a UE is ahead
#define MAX_SYMBOLS 14
#define STATS_PERIOD_SLOTS 20000

// An uplink slot being received.
typedef struct {
  uint64_t slot;
  bool valid; ///< slot is set
  bool posted; ///< handed to the port
  uint32_t bytes[MAX_SYMBOLS]; ///< received of each symbol, all antennas
  uint32_t prach_bytes;
  bool has_record;
  ue_low_phy_pkt_ul_slot_t record;
  c16_t *row[MAX_SYMBOLS][UE_LOW_PHY_MAX_ANT];
  c16_t *prach;
} staged_t;

struct ue_low_phy_serve {
  ue_low_phy_host_t *host;
  ue_low_phy_client_t client;
  NR_DL_FRAME_PARMS fp;
  int margin_symbols;
  uint32_t ul_bytes; ///< of one row
  uint32_t prach_max_bytes;
  ue_low_phy_link_t *link;
  pthread_t dl_thread, ul_thread;

  pthread_mutex_t mutex; ///< guards the next block
  bool running;
  bool streaming; ///< downlink goes to ue
  ue_low_phy_addr_t ue;
  uint32_t dl_iq_width; ///< asked for by ue
  uint32_t session;
  ue_low_phy_serve_stats_t stats;

  // UL thread
  uint32_t request; ///< last search asked for
  uint32_t port_request;
  bool searching;
  ue_low_phy_pkt_cell_t answer;
  bool joined;
  bool ul_seen; ///< the UE of this session has completed a slot
  uint64_t first_ul_slot; ///< that slot
  uint64_t missed; ///< slots closed since the last one the UE completed: misses only if it goes on
  uint64_t next_close; ///< next slot to close
  uint32_t ta;
  int64_t shift_total;
  staged_t staged[STAGED_SLOTS];
};

void ue_low_phy_serve_neutral_rotation(NR_DL_FRAME_PARMS *fp)
{
  const c16_t one = {.r = INT16_MAX, .i = 0};
  for (int l = 0; l < (int)sizeofArray(fp->symbol_rotation); l++)
    for (int i = 0; i < (int)sizeofArray(fp->symbol_rotation[l]); i++)
      fp->symbol_rotation[l][i] = one;
  for (int i = 0; i < (int)sizeofArray(fp->timeshift_symbol_rotation); i++)
    fp->timeshift_symbol_rotation[i] = one;
}

static bool is_running(ue_low_phy_serve_t *s)
{
  mutexlock(s->mutex);
  const bool running = s->running;
  mutexunlock(s->mutex);
  return running;
}

ue_low_phy_serve_stats_t ue_low_phy_serve_stats(ue_low_phy_serve_t *s)
{
  mutexlock(s->mutex);
  const ue_low_phy_serve_stats_t stats = s->stats;
  mutexunlock(s->mutex);
  return stats;
}

static void log_stats(ue_low_phy_serve_t *s)
{
  const ue_low_phy_serve_stats_t t = ue_low_phy_serve_stats(s);
  LOG_I(PHY,
        "[ue-low-phy] serving: DL symbols %lu (%lu failed); UL slots in time %lu, missed %lu, late %lu, margin avg %.1f min %ld "
        "symbols; UL symbols %lu, lost %lu, PRACH %lu\n",
        t.dl_symbols,
        t.dl_errors,
        t.ul_slots,
        t.ul_slots_missed,
        t.ul_slots_late,
        t.ul_slots ? (double)t.margin_sum / t.ul_slots : 0.0,
        t.margin_min,
        t.ul_symbols,
        t.ul_symbols_lost,
        t.prach);
}

/* ------------------------------------------------------------------------- */
/* Downlink                                                                  */
/* ------------------------------------------------------------------------- */

static void *dl_thread(void *arg)
{
  ue_low_phy_serve_t *s = arg;
  const NR_DL_FRAME_PARMS *fp = &s->fp;
  const int sps = fp->symbols_per_slot;
  c16_t *row[UE_LOW_PHY_MAX_ANT];
  for (int a = 0; a < fp->nb_antennas_rx; a++)
    row[a] = malloc16_clear_or_fail(fp->ofdm_symbol_size * sizeof(c16_t));
  int8_t *packed = malloc16_clear_or_fail(ue_low_phy_link_row_bytes(fp->N_RB_DL, 16));
  uint32_t session = 0;
  uint64_t k = 0;
  for (;;) {
    mutexlock(s->mutex);
    const bool running = s->running, streaming = s->streaming;
    const ue_low_phy_addr_t ue = s->ue;
    const uint32_t iq_width = s->dl_iq_width;
    const bool fresh = session != s->session;
    session = s->session;
    mutexunlock(s->mutex);
    if (!running)
      break;
    if (!streaming) {
      session = 0;
      usleep(1000);
      continue;
    }
    if (fresh) // with the start of a slot, after what is there already
      k = (ue_low_phy_client_published_symbols(&s->client) / sps + 1) * sps;
    const int wait = ue_low_phy_client_wait_symbol(&s->client, k, 10000);
    if (wait == 1)
      continue;
    if (wait == -2)
      break; // the host stopped
    bool ok = !wait && ue_low_phy_client_rx_symbol(&s->client, k, row, fp->nb_antennas_rx);
    const ue_low_phy_pkt_hdr_t hdr = {.session = session,
                                      .type = UE_LOW_PHY_PKT_DL,
                                      .symbol = k % sps,
                                      .slot = k / sps,
                                      .time = s->host->rx_time(s->host)};
    if (ok) {
      for (int a = 0; a < fp->nb_antennas_rx; a++) {
        ue_low_phy_pkt_hdr_t h = hdr;
        h.ant = a;
        const void *data = row[a];
        if (iq_width != 16) {
          fh_compress_prbs(FH_COMP_BFP, iq_width, fp->N_RB_DL, (int16_t *)row[a], packed);
          data = packed;
        }
        ok &= s->link->send(s->link, &ue, h, data, ue_low_phy_link_row_bytes(fp->N_RB_DL, iq_width));
      }
      k++;
    } else {
      k = (ue_low_phy_client_published_symbols(&s->client) / sps + 1) * sps; // fell behind: go on with new ones
    }
    mutexlock(s->mutex);
    s->stats.dl_symbols++;
    s->stats.dl_errors += !ok;
    mutexunlock(s->mutex);
  }
  for (int a = 0; a < fp->nb_antennas_rx; a++)
    free(row[a]);
  free(packed);
  return NULL;
}

/* ------------------------------------------------------------------------- */
/* Uplink and control                                                        */
/* ------------------------------------------------------------------------- */

// Hands a slot to the port with the symbols received completely; r NULL: the UE did not
// complete the slot. Returns the number of symbols the UE listed that are missing.
static int post_slot(ue_low_phy_serve_t *s, uint64_t slot, const ue_low_phy_pkt_ul_slot_t *r)
{
  const NR_DL_FRAME_PARMS *fp = &s->fp;
  staged_t *g = &s->staged[slot % STAGED_SLOTS];
  const bool data = g->valid && g->slot == slot;
  uint32_t used = 0;
  int missing = 0;
  for (int sym = 0; sym < fp->symbols_per_slot; sym++) {
    if (r && !(r->used_symbols & (1u << sym)))
      continue;
    if (!data || g->bytes[sym] != s->ul_bytes * fp->nb_antennas_tx) {
      missing += r != NULL;
      continue;
    }
    ue_low_phy_client_tx_symbol(&s->client, slot * fp->symbols_per_slot + sym, g->row[sym], fp->nb_antennas_tx);
    used |= 1u << sym;
  }
  int prach = -1;
  if (r && r->has_prach) {
    const ue_low_phy_prach_t *p = &r->prach;
    const bool valid = p->dftlen > 0 && p->dftlen * sizeof(c16_t) <= s->prach_max_bytes && p->ncp >= 0 && p->ncp * sizeof(c16_t) <= s->prach_max_bytes
                       && p->reps >= 1 && p->reps <= UE_LOW_PHY_PRACH_MAX_REPS && p->time_offset >= 0
                       && p->time_offset < fp->samples_per_frame;
    if (data && valid && g->prach_bytes == p->dftlen * sizeof(c16_t))
      prach = ue_low_phy_client_tx_prach(&s->client, slot, p->time_offset, p->ncp, p->dftlen, p->reps, g->prach);
    if (prach < 0)
      LOG_W(PHY, "[ue-low-phy] PRACH of slot %lu not received correctly\n", slot);
  }
  if (r)
    s->ta = r->ta_samples;
  ue_low_phy_client_slot_done(&s->client, slot, used, prach, s->ta);
  if (!data) {
    g->valid = true;
    g->slot = slot;
  }
  g->posted = true;
  mutexlock(s->mutex);
  s->stats.ul_symbols += __builtin_popcount(used);
  s->stats.prach += prach >= 0;
  mutexunlock(s->mutex);
  return missing;
}

// The staging place of slot, NULL when it is closed or too far ahead.
static staged_t *stage(ue_low_phy_serve_t *s, uint64_t slot)
{
  if (!s->joined || slot < s->next_close || slot >= s->next_close + STAGED_SLOTS)
    return NULL;
  staged_t *g = &s->staged[slot % STAGED_SLOTS];
  if (!g->valid || g->slot != slot) {
    g->valid = true;
    g->posted = false;
    g->slot = slot;
    g->prach_bytes = 0;
    g->has_record = false;
    memset(g->bytes, 0, sizeof(g->bytes));
  }
  return g->posted ? NULL : g;
}

// Everything the slot's record lists has arrived.
static bool complete(const ue_low_phy_serve_t *s, const staged_t *g)
{
  if (!g->has_record)
    return false;
  for (int sym = 0; sym < s->fp.symbols_per_slot; sym++)
    if ((g->record.used_symbols & (1u << sym)) && g->bytes[sym] < s->ul_bytes * s->fp.nb_antennas_tx)
      return false;
  return !g->record.has_prach || g->prach_bytes >= g->record.prach.dftlen * sizeof(c16_t);
}

// Hands a slot with a record to the port: complete, or at its deadline with what there is.
static void finish_slot(ue_low_phy_serve_t *s, staged_t *g)
{
  const int64_t deadline = (int64_t)(g->slot * s->fp.symbols_per_slot) - s->margin_symbols;
  const int64_t margin = deadline - (int64_t)ue_low_phy_client_published_symbols(&s->client);
  const int missing = post_slot(s, g->slot, &g->record);
  mutexlock(s->mutex);
  ue_low_phy_serve_stats_t *t = &s->stats;
  if (!t->ul_slots || margin < t->margin_min)
    t->margin_min = margin;
  t->margin_sum += margin;
  t->ul_slots++;
  t->ul_symbols_lost += missing;
  mutexunlock(s->mutex);
}

static void take_ul_slot(ue_low_phy_serve_t *s, uint64_t slot, const ue_low_phy_pkt_ul_slot_t *r)
{
  // Also of a late slot. The host moves the boundary earlier or later by the difference.
  if (r->shift_total != s->shift_total) {
    ue_low_phy_client_adjust_timing(&s->client, r->shift_total - s->shift_total);
    s->shift_total = r->shift_total;
  }
  staged_t *g = stage(s, slot);
  if (g) {
    g->record = *r;
    g->has_record = true;
  }
  mutexlock(s->mutex);
  s->stats.ul_slots_missed += s->missed;
  s->stats.ul_slots_late += !g;
  mutexunlock(s->mutex);
  s->missed = 0;
  if (!s->ul_seen)
    s->first_ul_slot = slot;
  s->ul_seen = true;
}

static void send_answer(ue_low_phy_serve_t *s, const ue_low_phy_addr_t *to, uint32_t session)
{
  const ue_low_phy_pkt_hdr_t hdr = {.session = session, .type = UE_LOW_PHY_PKT_CELL, .time = s->host->rx_time(s->host)};
  s->link->send(s->link, to, hdr, &s->answer, sizeof(s->answer));
}

static void find_cell(ue_low_phy_serve_t *s, const ue_low_phy_addr_t *from, uint32_t session, ue_low_phy_pkt_find_cell_t f)
{
  mutexlock(s->mutex);
  const bool fresh = session != s->session;
  if (fresh) {
    s->session = session;
    s->streaming = false;
    s->ue = *from;
    s->dl_iq_width = f.dl_iq_width;
    for (int i = 0; i < STAGED_SLOTS; i++) // what the UE before had sent
      s->staged[i].valid &= s->staged[i].posted;
  }
  mutexunlock(s->mutex);
  if (fresh || f.request != s->request) {
    if (fresh) {
      char name[64];
      s->link->name(from, name, sizeof(name));
      LOG_I(PHY, "[ue-low-phy] serving the UE at %s, %u-bit downlink samples\n", name, s->dl_iq_width);
      s->shift_total = 0;
      s->missed = 0;
      s->ul_seen = false;
    }
    s->request = f.request;
    s->answer = (ue_low_phy_pkt_cell_t){.request = f.request};
    const int pci = f.expected_pci;
    const uint32_t timeout_ms = f.timeout_ms;
    f.request = f.expected_pci = f.timeout_ms = f.dl_iq_width = 0;
    const ue_low_phy_pkt_find_cell_t own = ue_low_phy_link_params(&s->fp);
    s->searching = !memcmp(&f, &own, sizeof(own)) && ue_low_phy_link_iq_width_valid(s->dl_iq_width);
    if (s->searching) {
      s->port_request = ue_low_phy_client_request_sync(&s->client, pci, timeout_ms);
    } else {
      LOG_E(PHY, "[ue-low-phy] UE refused: its carrier, bandwidth, antennas or DFT window differ from the Low-PHY's, or its sample width is unknown\n");
      s->answer.status = -1;
    }
  }
  if (s->searching) {
    s->answer.status = ue_low_phy_client_sync_result(&s->client, s->port_request, &s->answer.cell, 0);
    s->searching = !s->answer.status;
  }
  send_answer(s, from, session);
  if (s->answer.status <= 0)
    return;
  if (!s->joined) {
    s->next_close = ue_low_phy_client_next_published_slot(&s->client) + 2;
    s->joined = ue_low_phy_client_join(&s->client, s->next_close, 0);
  }
  mutexlock(s->mutex);
  s->streaming = true;
  mutexunlock(s->mutex);
}

static void take_packet(ue_low_phy_serve_t *s, const ue_low_phy_pkt_t *pkt, const ue_low_phy_addr_t *from)
{
  const ue_low_phy_pkt_hdr_t *h = &pkt->hdr;
  if (h->type == UE_LOW_PHY_PKT_FIND_CELL) {
    ue_low_phy_pkt_find_cell_t f;
    if (h->len != sizeof(f))
      return;
    memcpy(&f, pkt->data, sizeof(f));
    find_cell(s, from, h->session, f);
    return;
  }
  // session is written by this thread only
  if (h->session != s->session)
    return;
  staged_t *g;
  switch (h->type) {
    case UE_LOW_PHY_PKT_UL:
      if (h->symbol >= s->fp.symbols_per_slot || h->ant >= s->fp.nb_antennas_tx || h->total != s->ul_bytes || !(g = stage(s, h->slot)))
        return;
      memcpy((uint8_t *)g->row[h->symbol][h->ant] + h->offset, pkt->data, h->len);
      g->bytes[h->symbol] += h->len;
      break;
    case UE_LOW_PHY_PKT_PRACH:
      if (h->total > s->prach_max_bytes || !(g = stage(s, h->slot)))
        return;
      memcpy((uint8_t *)g->prach + h->offset, pkt->data, h->len);
      g->prach_bytes += h->len;
      break;
    case UE_LOW_PHY_PKT_UL_SLOT: {
      ue_low_phy_pkt_ul_slot_t r;
      if (h->len != sizeof(r))
        return;
      memcpy(&r, pkt->data, sizeof(r));
      take_ul_slot(s, h->slot, &r);
      g = stage(s, h->slot);
      break;
    }
    case UE_LOW_PHY_PKT_BYE:
      LOG_I(PHY, "[ue-low-phy] the UE has left\n");
      s->missed = 0;
      s->ul_seen = false;
      mutexlock(s->mutex);
      s->streaming = false;
      s->session = 0;
      mutexunlock(s->mutex);
      return;
    default:
      return;
  }
  // The network may deliver a slot's packets in any order.
  if (g && complete(s, g))
    finish_slot(s, g);
}

static void *ul_thread(void *arg)
{
  ue_low_phy_serve_t *s = arg;
  const int sps = s->fp.symbols_per_slot;
  ue_low_phy_addr_t from;
  while (is_running(s)) {
    const ue_low_phy_pkt_t *pkt = s->link->recv(s->link, &from, 50);
    if (pkt)
      take_packet(s, pkt, &from);
    // The deadline follows the radio: symbols received so far.
    while (s->joined && s->next_close * sps <= ue_low_phy_client_published_symbols(&s->client) + s->margin_symbols) {
      const uint64_t slot = s->next_close;
      staged_t *g = &s->staged[slot % STAGED_SLOTS];
      const bool here = g->valid && g->slot == slot;
      if (here && !g->posted && g->has_record) {
        finish_slot(s, g);
      } else if (!here || !g->posted) {
        post_slot(s, slot, NULL);
        s->missed += s->ul_seen && slot > s->first_ul_slot;
      }
      s->next_close++;
      if (s->ul_seen && slot % STATS_PERIOD_SLOTS == 0)
        log_stats(s);
    }
  }
  return NULL;
}

ue_low_phy_serve_t *ue_low_phy_serve_start(ue_low_phy_host_t *host, const NR_DL_FRAME_PARMS *fp, const char *listen, int margin_symbols)
{
  ue_low_phy_link_t *link = ue_low_phy_link_open(listen, NULL);
  if (!link)
    return NULL;
  ue_low_phy_serve_t *s = malloc16_clear_or_fail(sizeof(*s));
  AssertFatal(ue_low_phy_client_open(host->port, &s->client) == 0, "[ue-low-phy] the port has no free client slot\n");
  AssertFatal(fp->symbols_per_slot <= MAX_SYMBOLS, "%d symbols per slot\n", fp->symbols_per_slot);
  s->link = link;
  s->host = host;
  s->fp = *fp;
  s->margin_symbols = margin_symbols;
  s->ul_bytes = fp->N_RB_UL * NR_NB_SC_PER_RB * sizeof(c16_t);
  s->prach_max_bytes = host->port->mem->geo.prach_max_samples * sizeof(c16_t);
  for (int i = 0; i < STAGED_SLOTS; i++) {
    s->staged[i].prach = malloc16_clear_or_fail(s->prach_max_bytes);
    for (int sym = 0; sym < fp->symbols_per_slot; sym++)
      for (int a = 0; a < fp->nb_antennas_tx; a++)
        s->staged[i].row[sym][a] = malloc16_clear_or_fail(s->ul_bytes);
  }
  mutexinit(s->mutex);
  s->running = true;
  threadCreate(&s->dl_thread, dl_thread, s, "ue_low_phy_sdl", -1, OAI_PRIORITY_RT_MAX);
  threadCreate(&s->ul_thread, ul_thread, s, "ue_low_phy_sul", -1, OAI_PRIORITY_RT_MAX);
  LOG_I(PHY, "[ue-low-phy] waiting for a UE on %s, uplink deadline %d symbols\n", listen, margin_symbols);
  return s;
}

void ue_low_phy_serve_stop(ue_low_phy_serve_t *s)
{
  mutexlock(s->mutex);
  s->running = false;
  mutexunlock(s->mutex);
  pthread_join(s->dl_thread, NULL);
  pthread_join(s->ul_thread, NULL);
  log_stats(s);
  if (s->joined)
    ue_low_phy_client_leave(&s->client, s->next_close - 1, 200000);
  ue_low_phy_port_stop(s->host->port); // a host without a cell does not let go of its clients
  ue_low_phy_client_close(&s->client);
  s->link->close(s->link);
  for (int i = 0; i < STAGED_SLOTS; i++) {
    free(s->staged[i].prach);
    for (int sym = 0; sym < MAX_SYMBOLS; sym++)
      for (int a = 0; a < UE_LOW_PHY_MAX_ANT; a++)
        free(s->staged[i].row[sym][a]);
  }
  mutexdestroy(s->mutex);
  free(s);
}
