/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Serves a software Low-PHY (device.h) to a UE on another machine (remote.h), in the
 * place of an external Low-PHY: downlink symbols are sent as soon as they are
 * demodulated, uplink slots are closed at a deadline before their air time with what
 * has arrived until then. What arrives later is dropped and counted.
 */

#ifndef UE_LOW_PHY_SERVE_H
#define UE_LOW_PHY_SERVE_H

#include "PHY/defs_nr_common.h"
#include "host.h"

typedef struct ue_low_phy_serve ue_low_phy_serve_t;

/// Makes a Low-PHY exchange rows as a front end does (frontend.h), without the phase
/// rotation and window compensation: to be applied to the parameters it is created with.
void ue_low_phy_serve_neutral_rotation(NR_DL_FRAME_PARMS *fp);

/// host: started, with a free client slot. fp: the parameters the UE must have too.
/// listen: as ue_low_phy_link_open() without a peer. An uplink slot is closed margin_symbols before it starts. NULL on failure.
ue_low_phy_serve_t *ue_low_phy_serve_start(ue_low_phy_host_t *host,
                                           const NR_DL_FRAME_PARMS *fp,
                                           const char *listen,
                                           int margin_symbols);
/// Also stops the host's port: the host can only be destroyed then.
void ue_low_phy_serve_stop(ue_low_phy_serve_t *s);

typedef struct {
  uint64_t dl_symbols;
  uint64_t dl_errors; ///< symbols not sent completely, or gone from the ring before
  uint64_t ul_slots; ///< whose record came in time
  uint64_t ul_slots_missed; ///< closed without a record, since the UE's first one
  uint64_t ul_slots_late; ///< whose record came after they were closed
  uint64_t ul_symbols;
  uint64_t ul_symbols_lost; ///< listed in a slot in time, but not received completely
  uint64_t prach;
  int64_t margin_sum; ///< symbols from a slot's completion, or closing, to its deadline, over ul_slots
  int64_t margin_min;
} ue_low_phy_serve_stats_t;
ue_low_phy_serve_stats_t ue_low_phy_serve_stats(ue_low_phy_serve_t *s);

#endif
