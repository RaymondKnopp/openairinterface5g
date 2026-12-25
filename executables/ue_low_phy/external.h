/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * External host: serves a port from a Low-PHY outside of the UE host (frontend.h), to
 * one client. RX thread: cell search requests, downlink rows into the port's ring.
 * TX thread: the client's slot records into uplink rows, in slot order, as soon as a
 * slot is complete. It never waits for air time: what comes too late is up to the front end.
 */

#ifndef UE_LOW_PHY_EXTERNAL_H
#define UE_LOW_PHY_EXTERNAL_H

#include "PHY/defs_nr_common.h"
#include "frontend.h"
#include "host.h"

/// fp is copied; its rotation tables must be initialized. The host owns fe from here on.
ue_low_phy_host_t *ue_low_phy_external_create(const NR_DL_FRAME_PARMS *fp, ue_low_phy_frontend_t *fe);

#endif
