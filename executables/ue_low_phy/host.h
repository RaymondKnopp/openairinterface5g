/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * UE Low-PHY host: whatever serves a port (port.h) to the High-PHY clients. The UE
 * threads (nr-ue-fd.c) see a Low-PHY only through this interface and the port, so
 * the OFDM processing may run in this process (device.h) or outside of it.
 */

#ifndef UE_LOW_PHY_HOST_H
#define UE_LOW_PHY_HOST_H

#include <stdint.h>
#include "port.h"

typedef struct ue_low_phy_host_s ue_low_phy_host_t;
struct ue_low_phy_host_s {
  /// The port served, valid from the host's creation to destroy().
  ue_low_phy_port_t *port;
  /// Starts receiving and serving the port. Returns 0, or < 0 on failure.
  int (*start)(ue_low_phy_host_t *host);
  /// Sample time received so far, never decreasing, also before a cell is found.
  int64_t (*rx_time)(ue_low_phy_host_t *host);
  /// Stops and frees the host and its port. Clients must be closed.
  void (*destroy)(ue_low_phy_host_t *host);
};

#endif
