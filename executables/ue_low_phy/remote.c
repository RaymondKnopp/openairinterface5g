/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "remote.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"
#include "link.h"
#include "wait.h"

#define FIND_CELL_PERIOD_MS 20
#define NO_SYMBOL UINT64_MAX

typedef struct {
  ue_low_phy_frontend_t fe; ///< first: the front end handle is the object
  ue_low_phy_link_t link;
  struct sockaddr_in server;
  uint32_t session;
  int nb_rx, nb_tx;
  int symbols_per_slot;
  uint32_t dl_bytes, ul_bytes; ///< of one row
  ue_low_phy_progress_t rx_time;
  // Search
  ue_low_phy_pkt_find_cell_t find;
  bool finding;
  int64_t find_start_ms, find_sent_ms;
  // Downlink: the symbol being received
  ue_low_phy_pkt_t *pkt;
  uint64_t cur_sym;
  uint32_t cur_bytes;
  c16_t *row[UE_LOW_PHY_MAX_ANT];
  uint64_t rx_incomplete;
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

static bool remote_recv(remote_t *r, int timeout_us)
{
  struct sockaddr_in from;
  if (!ue_low_phy_link_recv(&r->link, r->pkt, &from, timeout_us) || r->pkt->hdr.session != r->session)
    return false;
  ue_low_phy_progress_raise(&r->rx_time, r->pkt->hdr.time);
  return true;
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
    ue_low_phy_link_send(&r->link, &r->server, hdr, &r->find, sizeof(r->find));
  }
  ue_low_phy_pkt_cell_t answer;
  if (!remote_recv(r, 5000) || r->pkt->hdr.type != UE_LOW_PHY_PKT_CELL || r->pkt->hdr.len != sizeof(answer))
    return 0;
  memcpy(&answer, r->pkt->data, sizeof(answer));
  if (answer.request != r->find.request || !answer.status)
    return 0;
  r->finding = false;
  *cell = answer.cell;
  return answer.status;
}

static int remote_dl_get(ue_low_phy_frontend_t *fe, uint64_t *abs_sym, const c16_t **rows, int timeout_us)
{
  remote_t *r = (remote_t *)fe;
  const uint32_t all = r->nb_rx * r->dl_bytes;
  for (;;) {
    if (!remote_recv(r, timeout_us))
      return 0;
    const ue_low_phy_pkt_hdr_t *h = &r->pkt->hdr;
    if (h->type != UE_LOW_PHY_PKT_DL || h->ant >= r->nb_rx || h->total != r->dl_bytes || h->symbol >= r->symbols_per_slot)
      continue;
    const uint64_t k = h->slot * r->symbols_per_slot + h->symbol;
    if (k != r->cur_sym) {
      // The link keeps the order: what is missing of the previous symbol will not come.
      if (r->cur_sym != NO_SYMBOL)
        r->rx_incomplete++;
      r->cur_sym = k;
      r->cur_bytes = 0;
    }
    memcpy((uint8_t *)r->row[h->ant] + h->offset, r->pkt->data, h->len);
    r->cur_bytes += h->len;
    if (r->cur_bytes < all)
      continue;
    r->cur_sym = NO_SYMBOL;
    *abs_sym = k;
    for (int a = 0; a < r->nb_rx; a++)
      rows[a] = r->row[a];
    return 1;
  }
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
  if (!ue_low_phy_link_send(&r->link, &r->server, hdr, data, bytes))
    r->tx_errors++;
}

static void remote_ul_symbol(ue_low_phy_frontend_t *fe, uint64_t abs_slot, int symbol, c16_t *const *rows)
{
  remote_t *r = (remote_t *)fe;
  for (int a = 0; a < r->nb_tx; a++)
    ul_send(r,
            (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_UL, .ant = a, .symbol = symbol, .slot = abs_slot},
            rows[a],
            r->ul_bytes);
}

static void remote_ul_prach(ue_low_phy_frontend_t *fe, uint64_t abs_slot, const ue_low_phy_prach_t *prach, const c16_t *bins)
{
  ul_send((remote_t *)fe,
          (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_PRACH, .slot = abs_slot},
          bins,
          prach->dftlen * sizeof(*bins));
}

static void remote_ul_slot(ue_low_phy_frontend_t *fe,
                           uint64_t abs_slot,
                           uint32_t used_symbols,
                           const ue_low_phy_prach_t *prach,
                           uint32_t ta_samples)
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
  ul_send(r, (ue_low_phy_pkt_hdr_t){.type = UE_LOW_PHY_PKT_BYE}, NULL, 0);
  LOG_I(PHY,
        "[ue-low-phy] remote link: %lu incomplete downlink symbols, %lu uplink sends failed\n",
        r->rx_incomplete,
        r->tx_errors);
  ue_low_phy_link_close(&r->link);
  ue_low_phy_progress_destroy(&r->rx_time);
  for (int a = 0; a < r->nb_rx; a++)
    free(r->row[a]);
  free(r->pkt);
  free(r);
}

ue_low_phy_frontend_t *ue_low_phy_remote_create(const NR_DL_FRAME_PARMS *fp, const char *server)
{
  struct sockaddr_in addr;
  ue_low_phy_link_t link;
  if (!ue_low_phy_link_parse(server, &addr)) {
    LOG_E(PHY, "[ue-low-phy] \"%s\" is not an IPv4 address:port\n", server);
    return NULL;
  }
  if (ue_low_phy_link_open(&link, NULL) < 0)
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
  r->dl_bytes = fp->N_RB_DL * NR_NB_SC_PER_RB * sizeof(c16_t);
  r->ul_bytes = fp->N_RB_UL * NR_NB_SC_PER_RB * sizeof(c16_t);
  ue_low_phy_progress_init(&r->rx_time, 0);
  r->find = ue_low_phy_link_params(fp);
  r->cur_sym = NO_SYMBOL;
  r->pkt = malloc16_clear_or_fail(sizeof(*r->pkt));
  for (int a = 0; a < r->nb_rx; a++)
    r->row[a] = malloc16_clear_or_fail(fp->ofdm_symbol_size * sizeof(c16_t));
  r->fe = (ue_low_phy_frontend_t){.start = remote_start,
                                  .find_cell = remote_find_cell,
                                  .dl_get = remote_dl_get,
                                  .rx_time = remote_rx_time,
                                  .adjust_timing = remote_adjust_timing,
                                  .ul_symbol = remote_ul_symbol,
                                  .ul_prach = remote_ul_prach,
                                  .ul_slot = remote_ul_slot,
                                  .destroy = remote_destroy};
  return &r->fe;
}
