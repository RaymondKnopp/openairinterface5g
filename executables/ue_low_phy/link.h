/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Packets between a UE host (remote.h) and the Low-PHY serving it (serve.h), and their
 * transport, UDP for now. Both ends have the same byte order. A row or PRACH is sent
 * in parts of at most UE_LOW_PHY_LINK_PART bytes, so that a packet fits an Ethernet
 * frame: IP fragments are costly to reassemble and may overtake other packets. The
 * kernel handles the parts of a row at once (UDP GSO and GRO).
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

#define UE_LOW_PHY_LINK_MAGIC 0x4c505931u // changes with the format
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

typedef struct {
  int fd;
  // Received and not yet returned: packets of seg bytes, the last one maybe shorter.
  uint8_t *rx_buf;
  uint32_t rx_len, rx_pos, rx_seg;
  struct sockaddr_in rx_from;
} ue_low_phy_link_t;

/// Parses "address:port" (IPv4). False if malformed.
bool ue_low_phy_link_parse(const char *s, struct sockaddr_in *addr);
/// Opens a socket bound to local (NULL: any). Returns 0, or < 0 on failure.
int ue_low_phy_link_open(ue_low_phy_link_t *l, const struct sockaddr_in *local);
void ue_low_phy_link_close(ue_low_phy_link_t *l);
/// Sends hdr and data in parts (offset, total and len are filled in). False if one was not
/// sent. Any thread.
bool ue_low_phy_link_send(ue_low_phy_link_t *l,
                          const struct sockaddr_in *to,
                          ue_low_phy_pkt_hdr_t hdr,
                          const void *data,
                          uint32_t total);
/// Receives a well-formed packet, valid until the next call. NULL after timeout_us without one.
const ue_low_phy_pkt_t *ue_low_phy_link_recv(ue_low_phy_link_t *l, struct sockaddr_in *from, int timeout_us);
/// The parameters both ends must agree on; request, expected_pci and timeout_ms are 0.
ue_low_phy_pkt_find_cell_t ue_low_phy_link_params(const NR_DL_FRAME_PARMS *fp);

#endif
