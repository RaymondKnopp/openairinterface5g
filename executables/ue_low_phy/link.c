/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include "link.h"
#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"

#define LINK_BUFFER_BYTES (16 << 20) // several slots of every antenna

bool ue_low_phy_link_parse(const char *s, struct sockaddr_in *addr)
{
  char ip[INET_ADDRSTRLEN];
  const char *colon = strrchr(s, ':');
  if (!colon || colon - s >= (long)sizeof(ip))
    return false;
  memcpy(ip, s, colon - s);
  ip[colon - s] = 0;
  char *end;
  const long port = strtol(colon + 1, &end, 10);
  *addr = (struct sockaddr_in){.sin_family = AF_INET, .sin_port = htons(port)};
  return *end == 0 && port > 0 && port < 65536 && inet_pton(AF_INET, ip, &addr->sin_addr) == 1;
}

int ue_low_phy_link_open(ue_low_phy_link_t *l, const struct sockaddr_in *local)
{
  l->fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (l->fd < 0) {
    LOG_E(PHY, "[ue-low-phy] socket: %s\n", strerror(errno));
    return -1;
  }
  const int options[2][2] = {{SO_RCVBUFFORCE, SO_RCVBUF}, {SO_SNDBUFFORCE, SO_SNDBUF}};
  for (int i = 0; i < 2; i++) {
    const int want = LINK_BUFFER_BYTES;
    // Beyond the system's limit only with CAP_NET_ADMIN, else up to the limit.
    if (setsockopt(l->fd, SOL_SOCKET, options[i][0], &want, sizeof(want)) < 0)
      setsockopt(l->fd, SOL_SOCKET, options[i][1], &want, sizeof(want));
  }
  int got = 0;
  socklen_t len = sizeof(got);
  getsockopt(l->fd, SOL_SOCKET, SO_RCVBUF, &got, &len);
  if (got < LINK_BUFFER_BYTES / 4)
    LOG_W(PHY, "[ue-low-phy] socket receive buffer is only %d kB (net.core.rmem_max): packets may be lost\n", got >> 10);
  if (local && bind(l->fd, (const struct sockaddr *)local, sizeof(*local)) < 0) {
    LOG_E(PHY, "[ue-low-phy] bind: %s\n", strerror(errno));
    close(l->fd);
    return -1;
  }
  return 0;
}

void ue_low_phy_link_close(ue_low_phy_link_t *l)
{
  close(l->fd);
}

bool ue_low_phy_link_send(ue_low_phy_link_t *l,
                          const struct sockaddr_in *to,
                          ue_low_phy_pkt_hdr_t hdr,
                          const void *data,
                          uint32_t total)
{
  bool ok = true;
  hdr.magic = UE_LOW_PHY_LINK_MAGIC;
  hdr.total = total;
  hdr.offset = 0;
  do {
    hdr.len = total - hdr.offset < UE_LOW_PHY_LINK_PART ? total - hdr.offset : UE_LOW_PHY_LINK_PART;
    struct iovec iov[2] = {{&hdr, sizeof(hdr)}, {(uint8_t *)data + hdr.offset, hdr.len}};
    const struct msghdr msg = {.msg_name = (void *)to, .msg_namelen = sizeof(*to), .msg_iov = iov, .msg_iovlen = 2};
    ok &= sendmsg(l->fd, &msg, MSG_DONTWAIT) >= 0;
    hdr.offset += hdr.len;
  } while (hdr.offset < total);
  return ok;
}

bool ue_low_phy_link_recv(ue_low_phy_link_t *l, ue_low_phy_pkt_t *pkt, struct sockaddr_in *from, int timeout_us)
{
  for (bool waited = false;;) {
    socklen_t from_len = sizeof(*from);
    const ssize_t n = recvfrom(l->fd, pkt, sizeof(*pkt), MSG_DONTWAIT, (struct sockaddr *)from, &from_len);
    if (n < 0) {
      if (waited)
        return false;
      struct pollfd p = {.fd = l->fd, .events = POLLIN};
      const struct timespec t = {.tv_sec = timeout_us / 1000000, .tv_nsec = timeout_us % 1000000 * 1000L};
      if (ppoll(&p, 1, &t, NULL) <= 0)
        return false;
      waited = true;
      continue;
    }
    const ue_low_phy_pkt_hdr_t *h = &pkt->hdr;
    if (n >= (ssize_t)sizeof(ue_low_phy_pkt_hdr_t) && h->magic == UE_LOW_PHY_LINK_MAGIC
        && h->len == n - sizeof(ue_low_phy_pkt_hdr_t) && h->offset <= h->total && h->len <= h->total - h->offset)
      return true;
  }
}

ue_low_phy_pkt_find_cell_t ue_low_phy_link_params(const NR_DL_FRAME_PARMS *fp)
{
  // Compared as bytes: padding is zero.
  ue_low_phy_pkt_find_cell_t p;
  memset(&p, 0, sizeof(p));
  p.fft_size = fp->ofdm_symbol_size;
  p.n_rb_dl = fp->N_RB_DL;
  p.n_rb_ul = fp->N_RB_UL;
  p.nb_rx = fp->nb_antennas_rx;
  p.nb_tx = fp->nb_antennas_tx;
  p.slots_per_frame = fp->slots_per_frame;
  p.offset_divisor = fp->ofdm_offset_divisor;
  p.dl_freq = fp->dl_CarrierFreq;
  p.ul_freq = fp->ul_CarrierFreq;
  return p;
}
