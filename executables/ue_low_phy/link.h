/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Packets between a UE host (remote.h) and the Low-PHY serving it (serve.h), and their
 * transport, UDP or DPDK. Both ends have the same byte order. A row or PRACH is sent
 * in parts of at most UE_LOW_PHY_LINK_PART bytes, so that a packet fits an Ethernet
 * frame: IP fragments are costly to reassemble and may overtake other packets. With
 * UDP the kernel handles the parts of a row at once (GSO and GRO).
 *
 * Downlink rows are sent as they are, or compressed with block floating point per PRB
 * (fh_compression.h) to the width the UE asks for: 4 RX antennas on 100 MHz are 11.7
 * Gbit/s in 16 bits and 6.8 in 9. Uplink rows and PRACH are not compressed.
 */

#ifndef UE_LOW_PHY_LINK_H
#define UE_LOW_PHY_LINK_H

#include <assert.h>
#include <netinet/in.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "PHY/defs_nr_common.h"
#include "frontend.h"
#include "port.h"
#include "fronthaul/common/fh_compression.h"

#define UE_LOW_PHY_LINK_MAGIC 0x4c505932u // changes with the format
#define UE_LOW_PHY_LINK_PART 1408

typedef enum {
  UE_LOW_PHY_PKT_FIND_CELL = 1, ///< UE -> server, repeated until answered: ue_low_phy_pkt_find_cell_t
  UE_LOW_PHY_PKT_CELL, ///< server -> UE: ue_low_phy_pkt_cell_t
  UE_LOW_PHY_PKT_DL, ///< server -> UE: part of a row
  UE_LOW_PHY_PKT_UL, ///< UE -> server: part of a row
  UE_LOW_PHY_PKT_PRACH, ///< UE -> server: part of the preamble's bins
  UE_LOW_PHY_PKT_UL_SLOT, ///< UE -> server, once per slot, lists the rest: ue_low_phy_pkt_ul_slot_t
  UE_LOW_PHY_PKT_BYE, ///< UE -> server
} ue_low_phy_pkt_type_t;

typedef struct {
  uint32_t magic;
  uint32_t session; ///< chosen by the UE when it starts
  uint8_t type;
  uint8_t ant;
  uint8_t symbol;
  uint8_t reserved;
  uint32_t offset; ///< of this part, bytes
  uint32_t total; ///< of all parts, bytes
  uint32_t len; ///< of this part
  uint64_t slot; ///< absolute
  int64_t time; ///< server -> UE: sample time received so far
  uint64_t reserved2; ///< the payload is 16-byte aligned
} ue_low_phy_pkt_hdr_t;

typedef struct {
  uint32_t request; ///< counts the searches asked for
  int32_t expected_pci;
  uint32_t timeout_ms;
  uint32_t dl_iq_width; ///< bits of I and of Q in the downlink rows, 16: not compressed. The first request of the session decides.
  // The server refuses a UE whose parameters differ from its own.
  uint32_t fft_size, n_rb_dl, n_rb_ul, nb_rx, nb_tx, slots_per_frame, offset_divisor;
  uint64_t dl_freq, ul_freq;
} ue_low_phy_pkt_find_cell_t;

typedef struct {
  uint32_t request;
  int32_t status; ///< 1 found, 0 searching, < 0 failed or refused
  ue_low_phy_cell_t cell;
} ue_low_phy_pkt_cell_t;

typedef struct {
  uint32_t used_symbols;
  uint32_t ta_samples;
  int64_t shift_total; ///< sum of the timing shifts of the session: a lost packet loses none
  uint32_t has_prach;
  ue_low_phy_prach_t prach;
} ue_low_phy_pkt_ul_slot_t;

typedef struct {
  ue_low_phy_pkt_hdr_t hdr;
  uint8_t data[UE_LOW_PHY_LINK_PART] __attribute__((aligned(16)));
} ue_low_phy_pkt_t;
static_assert(offsetof(ue_low_phy_pkt_t, data) == sizeof(ue_low_phy_pkt_hdr_t), "padding between header and payload");

typedef union {
  struct sockaddr_in in; ///< UDP
  uint8_t mac[6]; ///< DPDK
} ue_low_phy_addr_t;

typedef struct ue_low_phy_link_s ue_low_phy_link_t;
struct ue_low_phy_link_s {
  /// Sends hdr and data in parts (offset, total and len are filled in). False if one was
  /// not sent. Any thread.
  bool (*send)(ue_low_phy_link_t *l, const ue_low_phy_addr_t *to, ue_low_phy_pkt_hdr_t hdr, const void *data, uint32_t total);
  /// Receives a well-formed packet, valid until the next call. NULL after timeout_us
  /// without one. Always the same thread.
  const ue_low_phy_pkt_t *(*recv)(ue_low_phy_link_t *l, ue_low_phy_addr_t *from, int timeout_us);
  void (*name)(const ue_low_phy_addr_t *a, char *s, size_t len);
  void (*close)(ue_low_phy_link_t *l);
};

/// Opens a link: "address:port" (UDP, IPv4) or "dpdk,<device>[,peer=<MAC>][,core=<n>][,drivers=<path>]",
/// core being for the receiving thread. peer: filled with the other end's address, which
/// where gives; NULL for the server, whose own address where gives. NULL on failure.
ue_low_phy_link_t *ue_low_phy_link_open(const char *where, ue_low_phy_addr_t *peer);
ue_low_phy_link_t *ue_low_phy_link_open_udp(const char *where, ue_low_phy_addr_t *peer);
/// where: what follows "dpdk,".
ue_low_phy_link_t *ue_low_phy_link_open_dpdk(const char *where, ue_low_phy_addr_t *peer);
/// pkt, of n bytes, is one of ours and in one piece.
static inline bool ue_low_phy_link_valid(const ue_low_phy_pkt_t *pkt, size_t n)
{
  const ue_low_phy_pkt_hdr_t *h = &pkt->hdr;
  return n >= sizeof(*h) && n <= sizeof(*pkt) && h->magic == UE_LOW_PHY_LINK_MAGIC && h->len == n - sizeof(*h)
         && h->offset <= h->total && h->len <= h->total - h->offset;
}
/// The parameters both ends must agree on; the fields before them are 0.
ue_low_phy_pkt_find_cell_t ue_low_phy_link_params(const NR_DL_FRAME_PARMS *fp);


static inline bool ue_low_phy_link_iq_width_valid(uint32_t iq_width)
{
  return iq_width >= 8 && iq_width <= 16;
}
/// Bytes of a row of n_rb PRBs on the link.
static inline uint32_t ue_low_phy_link_row_bytes(uint32_t n_rb, uint32_t iq_width)
{
  return n_rb * (iq_width == 16 ? NR_NB_SC_PER_RB * sizeof(c16_t) : FH_COMP_PRB_BYTES(iq_width));
}

#endif
