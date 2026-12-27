/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "remote.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"
#include "common/utils/threadPool/pthread_utils.h"
#include "link.h"
#include "wait.h"

#define FIND_CELL_PERIOD_MS 20
#define NO_SYMBOL UINT64_MAX
#define RAW_SYMBOLS 56 ///< received, not yet unpacked: 2 ms with 30 kHz

// A downlink symbol as received.
typedef struct {
  uint64_t abs_sym;
  uint8_t *row[UE_LOW_PHY_MAX_ANT];
} raw_symbol_t;

typedef struct {
  ue_low_phy_frontend_t fe; ///< first: the front end handle is the object
  ue_low_phy_link_t *link;
  ue_low_phy_addr_t server;
  uint32_t session;
  int nb_rx, nb_tx;
  int symbols_per_slot;
  uint32_t dl_bytes, ul_bytes; ///< of one row on the link
  int n_rb_dl;
  ue_low_phy_progress_t rx_time;
  // Search
  ue_low_phy_pkt_find_cell_t find;
  bool finding;
  int64_t find_start_ms, find_sent_ms;
  uint64_t answers_seen;
  // Written by the link thread, which only takes the packets from the link: with 4 antennas on 100 MHz
  // unpacking them as well is too much for one core.
  pthread_t link_thread;
  bool stop;
  int64_t last_time;
  uint64_t cur_sym; ///< the symbol being received
  uint32_t cur_bytes;
  uint64_t rx_incomplete, rx_overrun;
  pthread_mutex_t answer_mutex; ///< guards answer
  ue_low_phy_pkt_cell_t answer;
  ue_low_phy_progress_t answers; ///< number of answers received
  raw_symbol_t raw[RAW_SYMBOLS];
  ue_low_phy_progress_t raw_wr; ///< number of symbols received
  // Written by the thread that calls find_cell and dl_get
  uint64_t raw_rd; ///< number of symbols given back to the link thread
  bool raw_held; ///< the rows of raw_rd are in use
  c16_t *row[UE_LOW_PHY_MAX_ANT]; ///< decompressed
  // Uplink. shift_total is written by the RX thread and read by the TX thread.
  int64_t shift_total;
  uint64_t tx_errors;
} remote_t;

static int64_t now_ms(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec * 1000LL + t.tv_nsec / 1000000;
}

static void receive_dl(remote_t *r, const ue_low_phy_pkt_t *pkt)
{
  const ue_low_phy_pkt_hdr_t *h = &pkt->hdr;
  if (h->ant >= r->nb_rx || h->total != r->dl_bytes || h->symbol >= r->symbols_per_slot)
    return;
  const uint64_t k = h->slot * r->symbols_per_slot + h->symbol;
  if (k != r->cur_sym) {
    // The link keeps the order: what is missing of the previous symbol will not come.
    if (r->cur_sym != NO_SYMBOL && r->cur_bytes != UINT32_MAX)
      r->rx_incomplete++;
    r->cur_sym = k;
    r->cur_bytes = 0;
  }
  const uint64_t wr = r->raw_wr.value; // only this thread changes it
  const bool full = wr - __atomic_load_n(&r->raw_rd, __ATOMIC_ACQUIRE) >= RAW_SYMBOLS;
  raw_symbol_t *raw = &r->raw[wr % RAW_SYMBOLS];
  if (!full)
    memcpy(raw->row[h->ant] + h->offset, pkt->data, h->len);
  else if (r->cur_bytes != UINT32_MAX) {
    r->cur_bytes = UINT32_MAX; // the rest of the symbol is dropped too
    r->rx_overrun++;
  }
  if (r->cur_bytes == UINT32_MAX)
    return;
  r->cur_bytes += h->len;
  if (r->cur_bytes < r->nb_rx * r->dl_bytes)
    return;
  r->cur_sym = NO_SYMBOL;
  raw->abs_sym = k;
  ue_low_phy_progress_raise(&r->raw_wr, wr + 1);
}

static void *link_thread(void *arg)
{
  remote_t *r = arg;
  while (!__atomic_load_n(&r->stop, __ATOMIC_ACQUIRE)) {
    ue_low_phy_addr_t from;
    const ue_low_phy_pkt_t *pkt = r->link->recv(r->link, &from, 10000);
    if (!pkt || pkt->hdr.session != r->session)
      continue;
    if (pkt->hdr.time != r->last_time) { // the same in all packets of a symbol
      r->last_time = pkt->hdr.time;
      ue_low_phy_progress_raise(&r->rx_time, pkt->hdr.time);
    }
    if (pkt->hdr.type == UE_LOW_PHY_PKT_DL) {
      receive_dl(r, pkt);
    } else if (pkt->hdr.type == UE_LOW_PHY_PKT_CELL && pkt->hdr.len == sizeof(r->answer)) {
      mutexlock(r->answer_mutex);
      memcpy(&r->answer, pkt->data, sizeof(r->answer));
      mutexunlock(r->answer_mutex);
      ue_low_phy_progress_add(&r->answers, 1);
    }
  }
  return NULL;
}

static int remote_start(ue_low_phy_frontend_t *fe)
{
  return 0; // the server starts with the first search
}

static int remote_find_cell(ue_low_phy_frontend_t *fe, int expected_pci, uint32_t timeout_ms, ue_low_phy_cell_t *cell)
{
  remote_t *r = (remote_t *)fe;
  const int64_t now = now_ms();
  if (!r->finding) {
    r->finding = true;
    r->find.request++;
    r->find.expected_pci = expected_pci;
    r->find.timeout_ms = timeout_ms;
    r->find_start_ms = now;
    r->find_sent_ms = 0;
  }
  // The server gives up by itself; this is for one that does not answer.
  if (timeout_ms && now - r->find_start_ms > (int64_t)timeout_ms + 1000) {
    LOG_W(PHY, "[ue-low-phy] no answer from the remote Low-PHY\n");
    r->finding = false;
    return -1;
  }
  if (now - r->find_sent_ms >= FIND_CELL_PERIOD_MS) {
    r->find_sent_ms = now;
    const ue_low_phy_pkt_hdr_t hdr = {.session = r->session, .type = UE_LOW_PHY_PKT_FIND_CELL};
    r->link->send(r->link, &r->server, hdr, &r->find, sizeof(r->find));
  }
  if (ue_low_phy_progress_wait(&r->answers, r->answers_seen + 1, 5000) != UE_LOW_PHY_REACHED)
    return 0;
  r->answers_seen = ue_low_phy_progress_get(&r->answers);
  mutexlock(r->answer_mutex);
  const ue_low_phy_pkt_cell_t answer = r->answer;
  mutexunlock(r->answer_mutex);
  if (answer.request != r->find.request || !answer.status)
    return 0;
  r->finding = false;
  // what came before is of no use
  r->raw_held = false;
  __atomic_store_n(&r->raw_rd, ue_low_phy_progress_get(&r->raw_wr), __ATOMIC_RELEASE);
  *cell = answer.cell;
  return answer.status;
}

static int remote_dl_get(ue_low_phy_frontend_t *fe, uint64_t *abs_sym, const c16_t **rows, int timeout_us)
{
  remote_t *r = (remote_t *)fe;
  if (r->raw_held) {
    r->raw_held = false;
    __atomic_store_n(&r->raw_rd, r->raw_rd + 1, __ATOMIC_RELEASE);
  }
  if (ue_low_phy_progress_wait(&r->raw_wr, r->raw_rd + 1, timeout_us) != UE_LOW_PHY_REACHED)
    return 0;
  const raw_symbol_t *raw = &r->raw[r->raw_rd % RAW_SYMBOLS];
  r->raw_held = true;
  *abs_sym = raw->abs_sym;
  for (int a = 0; a < r->nb_rx; a++) {
    if (r->find.dl_iq_width == 16) {
      rows[a] = (const c16_t *)raw->row[a];
      continue;
    }
    fh_decompress_prbs(FH_COMP_BFP, r->find.dl_iq_width, r->n_rb_dl, (int8_t *)raw->row[a], (int16_t *)r->row[a]);
    rows[a] = r->row[a];
  }
  return 1;
}

static int64_t remote_rx_time(ue_low_phy_frontend_t *fe)
{
  return ue_low_phy_progress_get(&((remote_t *)fe)->rx_time);
}

static void remote_adjust_timing(ue_low_phy_frontend_t *fe, int32_t shift_samples)
{
  __atomic_fetch_add(&((remote_t *)fe)->shift_total, shift_samples, __ATOMIC_RELAXED);
}

static void ul_send(remote_t *r, ue_low_phy_pkt_hdr_t hdr, const void *data, uint32_t bytes)
{
  hdr.session = r->session;
  if (!r->link->send(r->link, &r->server, hdr, data, bytes))
    r->tx_errors++;
}

static void remote_ul_symbol(ue_low_phy_frontend_t *fe, uint64_t abs_slot, int symbol, c16_t *const *rows)
{
  remote_t *r = (remote_t *)fe;
  for (int a = 0; a < r->nb_tx; a++)
    ul_send(r, (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_UL, .ant = a, .symbol = symbol, .slot = abs_slot}, rows[a], r->ul_bytes);
}

static void remote_ul_prach(ue_low_phy_frontend_t *fe, uint64_t abs_slot, const ue_low_phy_prach_t *prach, const c16_t *bins)
{
  ul_send((remote_t *)fe, (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_PRACH, .slot = abs_slot}, bins, prach->dftlen * sizeof(*bins));
}

static void remote_ul_slot(ue_low_phy_frontend_t *fe, uint64_t abs_slot, uint32_t used_symbols, const ue_low_phy_prach_t *prach, uint32_t ta_samples)
{
  remote_t *r = (remote_t *)fe;
  ue_low_phy_pkt_ul_slot_t s = {.used_symbols = used_symbols,
                                .ta_samples = ta_samples,
                                .shift_total = __atomic_load_n(&r->shift_total, __ATOMIC_RELAXED),
                                .has_prach = prach != NULL};
  if (prach)
    s.prach = *prach;
  ul_send(r, (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_UL_SLOT, .slot = abs_slot}, &s, sizeof(s));
}

static void remote_destroy(ue_low_phy_frontend_t *fe)
{
  remote_t *r = (remote_t *)fe;
  __atomic_store_n(&r->stop, true, __ATOMIC_RELEASE);
  pthread_join(r->link_thread, NULL);
  ul_send(r, (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_BYE}, NULL, 0);
  LOG_I(PHY,
        "[ue-low-phy] remote link: %lu incomplete downlink symbols, %lu not unpacked in time, %lu uplink sends failed\n",
        r->rx_incomplete,
        r->rx_overrun,
        r->tx_errors);
  r->link->close(r->link);
  ue_low_phy_progress_destroy(&r->rx_time);
  ue_low_phy_progress_destroy(&r->answers);
  ue_low_phy_progress_destroy(&r->raw_wr);
  mutexdestroy(r->answer_mutex);
  for (int a = 0; a < r->nb_rx; a++) {
    for (int i = 0; i < RAW_SYMBOLS; i++)
      free(r->raw[i].row[a]);
    free(r->row[a]);
  }
  free(r);
}

ue_low_phy_frontend_t *ue_low_phy_remote_create(const NR_DL_FRAME_PARMS *fp, const char *server, int dl_iq_width)
{
  if (!ue_low_phy_link_iq_width_valid(dl_iq_width)) {
    LOG_E(PHY, "[ue-low-phy] no %d-bit downlink samples: 8 to 16\n", dl_iq_width);
    return NULL;
  }
  ue_low_phy_addr_t addr;
  ue_low_phy_link_t *link = ue_low_phy_link_open(server, &addr);
  if (!link)
    return NULL;
  remote_t *r = calloc_or_fail(1, sizeof(*r));
  r->link = link;
  r->server = addr;
  struct timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  r->session = (uint32_t)(t.tv_nsec ^ (t.tv_sec << 10) ^ getpid());
  r->nb_rx = fp->nb_antennas_rx;
  r->nb_tx = fp->nb_antennas_tx;
  r->symbols_per_slot = fp->symbols_per_slot;
  r->n_rb_dl = fp->N_RB_DL;
  r->dl_bytes = ue_low_phy_link_row_bytes(fp->N_RB_DL, dl_iq_width);
  r->ul_bytes = fp->N_RB_UL * NR_NB_SC_PER_RB * sizeof(c16_t);
  ue_low_phy_progress_init(&r->rx_time, 0);
  ue_low_phy_progress_init(&r->answers, 0);
  ue_low_phy_progress_init(&r->raw_wr, 0);
  mutexinit(r->answer_mutex);
  r->find = ue_low_phy_link_params(fp);
  r->find.dl_iq_width = dl_iq_width;
  r->cur_sym = NO_SYMBOL;
  for (int a = 0; a < r->nb_rx; a++) {
    r->row[a] = malloc16_clear_or_fail(fp->ofdm_symbol_size * sizeof(c16_t));
    for (int i = 0; i < RAW_SYMBOLS; i++)
      r->raw[i].row[a] = malloc16_clear_or_fail(r->dl_bytes);
  }
  r->fe = (ue_low_phy_frontend_t){.start = remote_start,
                                  .find_cell = remote_find_cell,
                                  .dl_get = remote_dl_get,
                                  .rx_time = remote_rx_time,
                                  .adjust_timing = remote_adjust_timing,
                                  .ul_symbol = remote_ul_symbol,
                                  .ul_prach = remote_ul_prach,
                                  .ul_slot = remote_ul_slot,
                                  .destroy = remote_destroy};
  threadCreate(&r->link_thread, link_thread, r, "ue_low_phy_link", -1, OAI_PRIORITY_RT_MAX);
  return &r->fe;
}
