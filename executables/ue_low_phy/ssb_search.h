/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * SSB search on a buffer of time-domain samples: PSS/SSS over the band's GSCNs (or
 * one SSB position) and PBCH decode. Independent of where the samples come from.
 */

#ifndef UE_LOW_PHY_SSB_SEARCH_H
#define UE_LOW_PHY_SSB_SEARCH_H

#include <stdbool.h>
#include <stdint.h>
#include "PHY/defs_nr_common.h"
#include "port.h"

typedef struct ue_low_phy_ssb_search ue_low_phy_ssb_search_t;

typedef struct {
  ue_low_phy_cell_t cell; ///< first_slot is not set; mib_abs_frame is the SFN of the SSB's frame
  int64_t frame_start; ///< start of the SSB's frame, in samples from the buffer's start (may be < 0)
} ue_low_phy_ssb_found_t;

/// Searches the GSCNs of nr_band within the carrier if nr_band > 0, else ssb_first_sc
/// only. fp must outlive the search.
ue_low_phy_ssb_search_t *ue_low_phy_ssb_search_create(const NR_DL_FRAME_PARMS *fp, int nr_band, int ssb_first_sc);
void ue_low_phy_ssb_search_destroy(ue_low_phy_ssb_search_t *s);
/// Samples per antenna ue_low_phy_ssb_search_run() reads.
int ue_low_phy_ssb_search_samples(const NR_DL_FRAME_PARMS *fp);
/// One pass over rx[antenna][ue_low_phy_ssb_search_samples()]. True when an SSB with a
/// decoded MIB was found (expected_pci -1: any cell).
bool ue_low_phy_ssb_search_run(ue_low_phy_ssb_search_t *s, int expected_pci, c16_t **rx, ue_low_phy_ssb_found_t *found);

#endif
