/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Front end: a Low-PHY outside of the UE host, reached over some link. It exchanges
 * frequency-domain rows with the external host (external.h), which serves the port.
 *
 * A row is one symbol of one antenna: N_RB * 12 subcarriers, FFT shifted, scaled as
 * OAI's dft()/idft(), without the phase rotation of TS 38.211 5.4 and without
 * compensation of the DFT window's position (the host does both). Slots are absolute,
 * numbered so that (slot / slots_per_frame) % 1024 is the SFN.
 *
 * find_cell(), dl_get() and adjust_timing() are called from one thread, the ul_*()
 * functions from another one. Uplink calls come in slot order and never wait.
 */

#ifndef UE_LOW_PHY_FRONTEND_H
#define UE_LOW_PHY_FRONTEND_H

#include <stdint.h>
#include "PHY/TOOLS/tools_defs.h"
#include "port.h"

typedef struct {
  int time_offset; ///< samples from the start of the slot
  int ncp;
  int dftlen;
  int reps;
} ue_low_phy_prach_t;

typedef struct ue_low_phy_frontend_s ue_low_phy_frontend_t;
struct ue_low_phy_frontend_s {
  /// Returns 0, or < 0 on failure.
  int (*start)(ue_low_phy_frontend_t *fe);
  /// Called again and again until it finds a cell (1, cell filled except first_slot) or
  /// fails (< 0). 0: not yet, after some ms at most. Downlink rows follow a found cell.
  int (*find_cell)(ue_low_phy_frontend_t *fe, int expected_pci, uint32_t timeout_ms, ue_low_phy_cell_t *cell);
  /// Next downlink symbol: 1 with one row per antenna, valid until the next call; 0 after
  /// timeout_us. Symbols come in order, a lost one is left out.
  int (*dl_get)(ue_low_phy_frontend_t *fe, uint64_t *abs_sym, const c16_t **rows, int timeout_us);
  /// Sample time received so far, never decreasing. Any thread.
  int64_t (*rx_time)(ue_low_phy_frontend_t *fe);
  /// Moves the RX/TX boundary, positive: earlier.
  void (*adjust_timing)(ue_low_phy_frontend_t *fe, int32_t shift_samples);
  void (*ul_symbol)(ue_low_phy_frontend_t *fe, uint64_t abs_slot, int symbol, c16_t *const *rows);
  void (*ul_prach)(ue_low_phy_frontend_t *fe, uint64_t abs_slot, const ue_low_phy_prach_t *prach, const c16_t *bins);
  /// Ends every uplink slot, after its symbols (bit mask) and PRACH (NULL: none).
  void (*ul_slot)(ue_low_phy_frontend_t *fe,
                  uint64_t abs_slot,
                  uint32_t used_symbols,
                  const ue_low_phy_prach_t *prach,
                  uint32_t ta_samples);
  void (*destroy)(ue_low_phy_frontend_t *fe);
};

#endif
