/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "link.h"
#include <string.h>
#include "common/utils/LOG/log.h"

ue_low_phy_link_t *ue_low_phy_link_open(const char *where, ue_low_phy_addr_t *peer)
{
  if (strncmp(where, "dpdk,", 5))
    return ue_low_phy_link_open_udp(where, peer);
#ifdef UE_LOW_PHY_DPDK
  return ue_low_phy_link_open_dpdk(where + 5, peer);
#else
  LOG_E(PHY, "[ue-low-phy] built without DPDK (cmake -DENABLE_UE_LOW_PHY_DPDK=ON)\n");
  return NULL;
#endif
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
