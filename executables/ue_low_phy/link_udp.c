/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include "link.h"
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/udp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "common/utils/LOG/log.h"

#define LINK_BUFFER_BYTES (16 << 20) // several slots of every antenna
#define RX_BUF_BYTES (64 << 10) // the largest UDP message
#define MSG_PARTS 40 // parts sent as one message, below that size

typedef struct {
  ue_low_phy_link_t link; ///< first: the link handle is the object
  int fd;
  // Received and not yet returned: packets of seg bytes, the last one maybe shorter.
  uint8_t *rx_buf;
  uint32_t rx_len, rx_pos, rx_seg;
  struct sockaddr_in rx_from;
} link_udp_t;

static bool parse(const char *s, struct sockaddr_in *addr)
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

static int udp_open(link_udp_t *l, const struct sockaddr_in *local)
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
  const int on = 1;
  if (setsockopt(l->fd, SOL_UDP, UDP_GRO, &on, sizeof(on)) < 0)
    LOG_W(PHY, "[ue-low-phy] no UDP GRO: %s\n", strerror(errno));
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
  l->rx_buf = malloc16_clear_or_fail(RX_BUF_BYTES);
  l->rx_len = l->rx_pos = 0;
  return 0;
}

static void udp_close(ue_low_phy_link_t *link)
{
  link_udp_t *l = (link_udp_t *)link;
  close(l->fd);
  free(l->rx_buf);
  free(l);
}

static bool udp_send(ue_low_phy_link_t *link,
                     const ue_low_phy_addr_t *to,
                     ue_low_phy_pkt_hdr_t hdr,
                     const void *data,
                     uint32_t total)
{
  const link_udp_t *l = (link_udp_t *)link;
  bool ok = true;
  hdr.magic = UE_LOW_PHY_LINK_MAGIC;
  hdr.total = total;
  uint32_t offset = 0;
  do {
    // One message: the kernel cuts it into packets of a header and a part each.
    ue_low_phy_pkt_hdr_t h[MSG_PARTS];
    struct iovec iov[2 * MSG_PARTS];
    int n = 0;
    do {
      h[n] = hdr;
      h[n].offset = offset;
      h[n].len = total - offset < UE_LOW_PHY_LINK_PART ? total - offset : UE_LOW_PHY_LINK_PART;
      iov[2 * n] = (struct iovec){&h[n], sizeof(h[n])};
      iov[2 * n + 1] = (struct iovec){(uint8_t *)data + offset, h[n].len};
      offset += h[n++].len;
    } while (offset < total && n < MSG_PARTS);
    union {
      struct cmsghdr align;
      char buf[CMSG_SPACE(sizeof(uint16_t))];
    } control = {0};
    struct msghdr msg = {.msg_name = (void *)&to->in, .msg_namelen = sizeof(to->in), .msg_iov = iov, .msg_iovlen = 2 * n};
    if (n > 1) {
      msg.msg_control = control.buf;
      msg.msg_controllen = sizeof(control.buf);
      struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
      c->cmsg_level = SOL_UDP;
      c->cmsg_type = UDP_SEGMENT;
      c->cmsg_len = CMSG_LEN(sizeof(uint16_t));
      const uint16_t segment = sizeof(ue_low_phy_pkt_t);
      memcpy(CMSG_DATA(c), &segment, sizeof(segment));
    }
    ok &= sendmsg(l->fd, &msg, MSG_DONTWAIT) >= 0;
  } while (offset < total);
  return ok;
}

// Fills the buffer with one message: a packet, or several ones of the same size merged by the kernel.
static bool receive(link_udp_t *l)
{
  struct iovec iov = {l->rx_buf, RX_BUF_BYTES};
  union {
    struct cmsghdr align;
    char buf[CMSG_SPACE(sizeof(int))];
  } control;
  struct msghdr msg = {.msg_name = &l->rx_from,
                       .msg_namelen = sizeof(l->rx_from),
                       .msg_iov = &iov,
                       .msg_iovlen = 1,
                       .msg_control = control.buf,
                       .msg_controllen = sizeof(control.buf)};
  const ssize_t n = recvmsg(l->fd, &msg, MSG_DONTWAIT);
  if (n < 0)
    return false;
  l->rx_pos = 0;
  l->rx_len = l->rx_seg = n;
  for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
    int segment;
    if (c->cmsg_level != SOL_UDP || c->cmsg_type != UDP_GRO)
      continue;
    memcpy(&segment, CMSG_DATA(c), sizeof(segment));
    if (segment > 0)
      l->rx_seg = segment;
  }
  return true;
}

static const ue_low_phy_pkt_t *udp_recv(ue_low_phy_link_t *link, ue_low_phy_addr_t *from, int timeout_us)
{
  link_udp_t *l = (link_udp_t *)link;
  for (bool waited = false;;) {
    while (l->rx_pos < l->rx_len) {
      const ue_low_phy_pkt_t *pkt = (const ue_low_phy_pkt_t *)(l->rx_buf + l->rx_pos);
      const uint32_t n = l->rx_len - l->rx_pos < l->rx_seg ? l->rx_len - l->rx_pos : l->rx_seg;
      l->rx_pos += n;
      if ((uintptr_t)pkt % _Alignof(ue_low_phy_pkt_t) || !ue_low_phy_link_valid(pkt, n))
        continue;
      from->in = l->rx_from;
      return pkt;
    }
    if (receive(l))
      continue;
    if (waited)
      return NULL;
    struct pollfd p = {.fd = l->fd, .events = POLLIN};
    const struct timespec t = {.tv_sec = timeout_us / 1000000, .tv_nsec = timeout_us % 1000000 * 1000L};
    if (ppoll(&p, 1, &t, NULL) <= 0)
      return NULL;
    waited = true;
  }
}

static void udp_name(const ue_low_phy_addr_t *a, char *s, size_t len)
{
  char ip[INET_ADDRSTRLEN];
  inet_ntop(AF_INET, &a->in.sin_addr, ip, sizeof(ip));
  snprintf(s, len, "%s:%d", ip, ntohs(a->in.sin_port));
}

ue_low_phy_link_t *ue_low_phy_link_open_udp(const char *where, ue_low_phy_addr_t *peer)
{
  struct sockaddr_in addr;
  if (!parse(where, &addr)) {
    LOG_E(PHY, "[ue-low-phy] \"%s\" is not an IPv4 address:port\n", where);
    return NULL;
  }
  link_udp_t *l = calloc_or_fail(1, sizeof(*l));
  l->link = (ue_low_phy_link_t){.send = udp_send, .recv = udp_recv, .name = udp_name, .close = udp_close};
  if (udp_open(l, peer ? NULL : &addr) < 0) {
    free(l);
    return NULL;
  }
  if (peer)
    peer->in = addr;
  return &l->link;
}
