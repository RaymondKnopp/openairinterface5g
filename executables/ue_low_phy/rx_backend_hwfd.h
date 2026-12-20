/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * UE Low-PHY RX back end for radios that demodulate DL symbols themselves
 * (radio/COMMON/hw_fd_rx.h, e.g. the LimeSDR-Micro's LA9310 VSPA): the device's
 * timeline is forwarded to the radio, demod() takes the symbols it posted.
 * RX antennas: the radio's RX channels 0 .. nb_antennas_rx - 1 (as many as it demodulates).
 */

#ifndef UE_LOW_PHY_RX_BACKEND_HWFD_H
#define UE_LOW_PHY_RX_BACKEND_HWFD_H

#include <stdbool.h>
#include "rx_backend.h"
#include "device.h"
#include "radio/COMMON/hw_fd_rx.h"

typedef struct {
  ue_low_phy_device_t *dev; ///< set before ue_low_phy_device_start()
  /// Optional: the receiver to use (tests). NULL: the device's radio's (get_internal_parameter()).
  hw_fd_rx_t *hw;
  // state
  bool anchored;
  uint64_t first_symbol; ///< the radio's anchor symbol: it never posts an earlier one
  ue_low_phy_timebase_t tb; ///< the timeline the radio follows
  c16_t *bins;
  int bin_offset; ///< the DL band's first bin in bins: the radio posts a window widened by |bin_shift| each side
  uint64_t symbols, lost, not_yet, ts_mismatches;
} ue_low_phy_hwfd_backend_t;

ue_low_phy_rx_backend_t ue_low_phy_hwfd_backend(ue_low_phy_hwfd_backend_t *ctx);

#endif
