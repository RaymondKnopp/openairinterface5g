/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * UE anchor service: SSB search (ssb_search.h) on captures of the device's RX ring,
 * retried on fresh captures until success, timeout or cancellation. The anchor
 * numbers frames so that abs_frame % 1024 is the SFN carried by the MIB.
 */

#include <string.h>
#include <time.h>
#include "device.h"
#include "device_internal.h"
#include "ssb_search.h"
#include "common/utils/LOG/log.h"

typedef struct {
  int nr_band;
  int ssb_first_sc;
} cell_search_ctx_t;

static uint64_t elapsed_ms(const struct timespec *start)
{
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  return (now.tv_sec - start->tv_sec) * 1000 + (now.tv_nsec - start->tv_nsec) / 1000000;
}

static int cell_search(ue_low_phy_device_t *dev, void *ctx_v, int expected_pci, uint32_t timeout_ms)
{
  cell_search_ctx_t *ctx = ctx_v;
  const NR_DL_FRAME_PARMS *fp = ue_low_phy_device_fp(dev);
  const int num_rx = fp->nb_antennas_rx;
  const int capture_samples = ue_low_phy_ssb_search_samples(fp);
  c16_t *rx[UE_LOW_PHY_MAX_ANT];
  for (int a = 0; a < num_rx; a++)
    rx[a] = malloc16_clear_or_fail(capture_samples * sizeof(c16_t));
  ue_low_phy_ssb_search_t *search = ue_low_phy_ssb_search_create(fp, ctx->nr_band, ctx->ssb_first_sc);

  struct timespec start;
  clock_gettime(CLOCK_MONOTONIC, &start);
  int rc = -1;
  while (!ue_low_phy_device_service_cancelled(dev)) {
    if (timeout_ms > 0 && elapsed_ms(&start) >= timeout_ms) {
      LOG_W(PHY, "[ue-low-phy] cell search timed out after %u ms\n", timeout_ms);
      break;
    }
    const int64_t live = ue_low_phy_device_rx_time(dev);
    const int64_t capture_ts = live - capture_samples;
    bool captured = capture_ts >= 0;
    for (int a = 0; a < num_rx && captured; a++)
      captured = ue_low_phy_device_rx_copy(dev, a, capture_ts, capture_samples, rx[a]);
    if (!captured) {
      usleep(1000);
      continue;
    }

    ue_low_phy_ssb_found_t found;
    if (!ue_low_phy_ssb_search_run(search, expected_pci, rx, &found))
      continue;
    const int64_t frame_ts = capture_ts + found.frame_start;
    const int sfn = found.cell.mib_abs_frame;
    LOG_A(PHY,
          "[ue-low-phy] cell found: PCI %d, SSB index %d, SFN %d at sample %ld (search took %lu ms)\n",
          found.cell.pci,
          found.cell.ssb_index,
          sfn,
          frame_ts,
          elapsed_ms(&start));
    ue_low_phy_device_set_anchor(dev, frame_ts, sfn, &found.cell);
    rc = 0;
    break;
  }

  for (int a = 0; a < num_rx; a++)
    free(rx[a]);
  ue_low_phy_ssb_search_destroy(search);
  return rc;
}

void ue_low_phy_device_enable_cell_search(ue_low_phy_device_t *dev, int nr_band, int ssb_first_sc)
{
  static cell_search_ctx_t ctx;
  ctx.nr_band = nr_band;
  ctx.ssb_first_sc = ssb_first_sc;
  ue_low_phy_device_set_anchor_service(dev, cell_search, &ctx);
}
