/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/* Front end whose Low-PHY runs on another machine (serve.h), reached over a network link. */

#ifndef UE_LOW_PHY_REMOTE_H
#define UE_LOW_PHY_REMOTE_H

#include "PHY/defs_nr_common.h"
#include "frontend.h"

/// server: as ue_low_phy_link_open() with a peer. dl_iq_width: 16, or 8 to 15 for compressed
/// downlink rows. NULL on failure.
ue_low_phy_frontend_t *ue_low_phy_remote_create(const NR_DL_FRAME_PARMS *fp, const char *server, int dl_iq_width);

#endif
