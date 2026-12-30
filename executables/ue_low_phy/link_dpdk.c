/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Link over one DPDK port, normally a VF of a port the kernel keeps. Each packet is an
 * untagged Ethernet frame: Ethernet header, 2 bytes of padding (the packet is 16-byte
 * aligned), packet. The receiving thread polls: it needs a core of its own.
 */

#define _GNU_SOURCE
#include "link.h"
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <rte_cycles.h>
#include <rte_eal.h>
#include <rte_errno.h>
#include <rte_ethdev.h>
#include <rte_ether.h>
#include <rte_mbuf.h>
#include "common/utils/LOG/log.h"
#include "common/utils/threadPool/pthread_utils.h"

#define LINK_ETHER_TYPE 0x88b5 // IEEE 802 local experimental
#define FRAME_PKT 16 // offset of the packet in the frame
#define RX_DESC 2048
#define TX_DESC 1024
#define POOL_MBUFS 8191
#define BURST 32
#define TX_RETRY_US 100

typedef struct {
  ue_low_phy_link_t link; ///< first: the link handle is the object
  uint16_t port;
  struct rte_mempool *pool;
  uint8_t mac[6];
  int core; ///< of the receiving thread, -1: not bound
  bool bound;
  pthread_mutex_t tx_mutex;
  uint64_t tx_dropped;
  // Received and not yet returned
  struct rte_mbuf *rx[BURST];
  int rx_n, rx_i;
  struct rte_mbuf *cur; ///< returned last
} link_dpdk_t;

static bool dpdk_send(ue_low_phy_link_t *link, const ue_low_phy_addr_t *to, ue_low_phy_pkt_hdr_t hdr, const void *data, uint32_t total)
{
  link_dpdk_t *l = (link_dpdk_t *)link;
  hdr.magic = UE_LOW_PHY_LINK_MAGIC;
  hdr.total = total;
  uint32_t offset = 0;
  bool ok = true;
  do {
    struct rte_mbuf *m[BURST];
    const uint32_t parts = (total - offset + UE_LOW_PHY_LINK_PART - 1) / UE_LOW_PHY_LINK_PART;
    const int n = parts == 0 ? 1 : parts < BURST ? parts : BURST;
    if (rte_pktmbuf_alloc_bulk(l->pool, m, n))
      return false;
    for (int i = 0; i < n; i++) {
      hdr.offset = offset;
      hdr.len = total - offset < UE_LOW_PHY_LINK_PART ? total - offset : UE_LOW_PHY_LINK_PART;
      uint8_t *frame = rte_pktmbuf_mtod(m[i], uint8_t *);
      memcpy(frame, to->mac, 6);
      memcpy(frame + 6, l->mac, 6);
      frame[12] = LINK_ETHER_TYPE >> 8;
      frame[13] = LINK_ETHER_TYPE & 0xff;
      frame[14] = frame[15] = 0;
      memcpy(frame + FRAME_PKT, &hdr, sizeof(hdr));
      if (hdr.len)
        memcpy(frame + FRAME_PKT + sizeof(hdr), (const uint8_t *)data + offset, hdr.len);
      m[i]->data_len = m[i]->pkt_len = FRAME_PKT + sizeof(hdr) + hdr.len;
      offset += hdr.len;
    }
    mutexlock(l->tx_mutex);
    int sent = rte_eth_tx_burst(l->port, 0, m, n);
    if (sent < n) {
      const uint64_t end = rte_get_timer_cycles() + rte_get_timer_hz() / 1000000 * TX_RETRY_US;
      while (sent < n && rte_get_timer_cycles() < end)
        sent += rte_eth_tx_burst(l->port, 0, m + sent, n - sent);
      l->tx_dropped += n - sent;
    }
    mutexunlock(l->tx_mutex);
    if (sent < n) {
      for (int i = sent; i < n; i++)
        rte_pktmbuf_free(m[i]);
      ok = false;
    }
  } while (offset < total);
  return ok;
}

static void bind_receiver(link_dpdk_t *l)
{
  l->bound = true;
  if (l->core < 0)
    return;
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(l->core, &set);
  if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set))
    LOG_W(PHY, "[ue-low-phy] cannot bind the receiving thread to core %d\n", l->core);
}

static const ue_low_phy_pkt_t *dpdk_recv(ue_low_phy_link_t *link, ue_low_phy_addr_t *from, int timeout_us)
{
  link_dpdk_t *l = (link_dpdk_t *)link;
  if (!l->bound)
    bind_receiver(l);
  rte_pktmbuf_free(l->cur);
  l->cur = NULL;
  const uint64_t end = rte_get_timer_cycles() + rte_get_timer_hz() / 1000000 * timeout_us;
  for (;;) {
    while (l->rx_i < l->rx_n) {
      struct rte_mbuf *m = l->rx[l->rx_i++];
      const uint8_t *frame = rte_pktmbuf_mtod(m, const uint8_t *);
      const ue_low_phy_pkt_t *pkt = (const ue_low_phy_pkt_t *)(frame + FRAME_PKT);
      // The frame may be longer than the packet: the shortest ones are padded.
      if (m->nb_segs == 1 && m->data_len >= FRAME_PKT + sizeof(pkt->hdr) && (frame[12] << 8 | frame[13]) == LINK_ETHER_TYPE
          && !memcmp(frame, l->mac, 6) && pkt->hdr.len <= m->data_len - FRAME_PKT - sizeof(pkt->hdr)
          && ue_low_phy_link_valid(pkt, sizeof(pkt->hdr) + pkt->hdr.len)) {
        memcpy(from->mac, frame + 6, 6);
        l->cur = m;
        return pkt;
      }
      rte_pktmbuf_free(m);
    }
    l->rx_i = 0;
    l->rx_n = rte_eth_rx_burst(l->port, 0, l->rx, BURST);
    if (!l->rx_n && rte_get_timer_cycles() >= end)
      return NULL;
  }
}

static void dpdk_name(const ue_low_phy_addr_t *a, char *s, size_t len)
{
  snprintf(s, len, "%02x:%02x:%02x:%02x:%02x:%02x", a->mac[0], a->mac[1], a->mac[2], a->mac[3], a->mac[4], a->mac[5]);
}

static void dpdk_close(ue_low_phy_link_t *link)
{
  link_dpdk_t *l = (link_dpdk_t *)link;
  usleep(10000); // the last packets leave
  struct rte_eth_stats st;
  if (rte_eth_stats_get(l->port, &st) == 0)
    LOG_I(PHY,
          "[ue-low-phy] DPDK port: rx %lu, missed %lu, no buffer %lu, errors %lu; tx %lu, dropped %lu, errors %lu\n",
          st.ipackets,
          st.imissed,
          st.rx_nombuf,
          st.ierrors,
          st.opackets,
          l->tx_dropped,
          st.oerrors);
  rte_pktmbuf_free(l->cur);
  while (l->rx_i < l->rx_n)
    rte_pktmbuf_free(l->rx[l->rx_i++]);
  rte_eth_dev_stop(l->port);
  rte_eth_dev_close(l->port);
  rte_mempool_free(l->pool);
  rte_eal_cleanup();
  mutexdestroy(l->tx_mutex);
  free(l);
}

static bool parse_mac(const char *s, uint8_t *mac)
{
  int n = 0;
  return sscanf(s, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx%n", &mac[0], &mac[1], &mac[2], &mac[3], &mac[4], &mac[5], &n) == 6 && !s[n];
}

// EAL with one port, in the pages of the mounted hugetlbfs. Not --in-memory: it reserves addresses
// for all page sizes, more than the IOMMU of small boards maps.
static bool init_eal(char *device, char *drivers, int core)
{
  cpu_set_t before;
  pthread_getaffinity_np(pthread_self(), sizeof(before), &before);
  if (core < 0)
    for (core = 0; !CPU_ISSET(core, &before); core++)
      ;
  char lcore[16];
  snprintf(lcore, sizeof(lcore), "%d", core);
  char *argv[16] = {"ue_low_phy", "-l", lcore, "-a", device, "-m", "128", "--file-prefix", "ue_low_phy", "--huge-unlink", "--no-telemetry"};
  int argc = 11;
  if (drivers) {
    argv[argc++] = "-d";
    argv[argc++] = drivers;
  }
  const int rc = rte_eal_init(argc, argv);
  if (rc < 0)
    LOG_E(PHY, "[ue-low-phy] rte_eal_init: %s\n", rte_strerror(rte_errno));
  // EAL has bound this thread to its core.
  pthread_setaffinity_np(pthread_self(), sizeof(before), &before);
  return rc >= 0;
}

static bool init_port(link_dpdk_t *l)
{
  if (rte_eth_dev_count_avail() != 1) {
    LOG_E(PHY, "[ue-low-phy] %d DPDK ports instead of one: is the device bound to vfio-pci?\n", rte_eth_dev_count_avail());
    return false;
  }
  l->port = rte_eth_find_next(0);
  const int socket = rte_eth_dev_socket_id(l->port);
  l->pool = rte_pktmbuf_pool_create("ue_low_phy", POOL_MBUFS, 0, 0, RTE_MBUF_DEFAULT_BUF_SIZE, socket);
  if (!l->pool) {
    LOG_E(PHY, "[ue-low-phy] DPDK buffers: %s\n", rte_strerror(rte_errno));
    return false;
  }
  const struct rte_eth_conf conf = {0};
  uint16_t nb_rx = RX_DESC, nb_tx = TX_DESC;
  struct rte_ether_addr mac;
  int rc = rte_eth_dev_configure(l->port, 1, 1, &conf);
  if (!rc)
    rc = rte_eth_dev_adjust_nb_rx_tx_desc(l->port, &nb_rx, &nb_tx);
  if (!rc)
    rc = rte_eth_rx_queue_setup(l->port, 0, nb_rx, socket, NULL, l->pool);
  if (!rc)
    rc = rte_eth_tx_queue_setup(l->port, 0, nb_tx, socket, NULL);
  if (!rc)
    rc = rte_eth_dev_start(l->port);
  if (!rc)
    rc = rte_eth_macaddr_get(l->port, &mac);
  // mlx5 shares the port with its kernel driver, whose rule for the MAC address of the port gets the frames otherwise.
  struct rte_eth_dev_info info;
  if (!rc)
    rc = rte_eth_dev_info_get(l->port, &info);
  if (!rc && !strncmp(info.driver_name, "mlx5", 4))
    rc = rte_eth_promiscuous_enable(l->port);
  if (rc) {
    LOG_E(PHY, "[ue-low-phy] DPDK port: %s\n", rte_strerror(-rc));
    return false;
  }
  memcpy(l->mac, &mac, 6);
  struct rte_eth_link state = {0};
  for (int i = 0; i < 50 && !state.link_status; i++) {
    usleep(100000);
    rc = rte_eth_link_get_nowait(l->port, &state);
  }
  if (rc < 0 || !state.link_status) {
    LOG_E(PHY, "[ue-low-phy] DPDK port: link down\n");
    return false;
  }
  ue_low_phy_addr_t own;
  memcpy(own.mac, l->mac, 6);
  char name[32];
  dpdk_name(&own, name, sizeof(name));
  LOG_I(PHY, "[ue-low-phy] DPDK port %s, %u Mbit/s, %d + %d descriptors\n", name, state.link_speed, nb_rx, nb_tx);
  return true;
}

ue_low_phy_link_t *ue_low_phy_link_open_dpdk(const char *where, ue_low_phy_addr_t *peer)
{
  char *copy = strdup(where), *save = NULL, *device = NULL, *drivers = NULL;
  int core = -1;
  bool ok = true, have_peer = false;
  for (char *t = strtok_r(copy, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
    if (!device)
      device = t;
    else if (!strncmp(t, "core=", 5))
      core = atoi(t + 5);
    else if (!strncmp(t, "drivers=", 8))
      drivers = t + 8;
    else if (!strncmp(t, "peer=", 5) && peer)
      ok &= have_peer = parse_mac(t + 5, peer->mac);
    else
      ok = false;
  }
  link_dpdk_t *l = NULL;
  if (!ok || !device || (peer && !have_peer)) {
    LOG_E(PHY, "[ue-low-phy] DPDK link \"%s\" is not <device>%s[,core=<n>][,drivers=<path>]\n", where, peer ? ",peer=<MAC>" : "");
  } else if (init_eal(device, drivers, core)) {
    l = calloc_or_fail(1, sizeof(*l));
    l->core = core;
    l->link = (ue_low_phy_link_t){.send = dpdk_send, .recv = dpdk_recv, .name = dpdk_name, .close = dpdk_close};
    mutexinit(l->tx_mutex);
    if (!init_port(l)) {
      rte_eal_cleanup();
      free(l);
      l = NULL;
    }
  }
  free(copy);
  return l ? &l->link : NULL;
}
