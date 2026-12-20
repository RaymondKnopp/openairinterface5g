/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include <stdlib.h>
#include "rx_backend_hwfd.h"

#include <inttypes.h>
#include "device_internal.h"
#include "common/utils/LOG/log.h"

// The radio's ring of demodulated symbols: how far demod() can be behind the radio (4.6 ms at 15 kHz)
#define HWFD_RING_SYMBOLS 64
// A timing shift must reach the radio before it demodulates the first moved symbol: it publishes the next symbol it
// will post, may be working on that one and its window may complete meanwhile
#define HWFD_SHIFT_MARGIN_SYMBOLS 3

static int nbins_of(const ue_low_phy_device_t *dev)
{
  const NR_DL_FRAME_PARMS *fp = &dev->fp;
  return (dev->rx_link == link_type_sl ? fp->N_RB_SL : fp->N_RB_DL) * NR_NB_SC_PER_RB;
}

static int hwfd_start(void *ctx)
{
  ue_low_phy_hwfd_backend_t *c = ctx;
  AssertFatal(c->dev, "[ue-low-phy] hw-fd back end: set .dev before starting the device\n");
  const NR_DL_FRAME_PARMS *fp = &c->dev->fp;
  if (!c->hw) {
    openair0_device_t *radio = c->dev->radio;
    c->hw = radio->get_internal_parameter ? radio->get_internal_parameter(HW_FD_RX_PARAMETER) : NULL;
  }
  if (!c->hw) {
    LOG_E(PHY,
          "[ue-low-phy] hw-fd back end: the radio has no frequency-domain receiver (LimeSDR-Micro: load the VSPA "
          "firmware limesdr-micro-iqplayer-ofdm, -ofdm-rx2 for 2 RX antennas)\n");
    return -1;
  }
  c->bins = malloc16_clear(fp->ofdm_symbol_size * sizeof(c16_t));
  c->anchored = false;
  LOG_I(PHY, "[ue-low-phy] hw-fd back end: %s, %d RX antenna(s)\n", c->hw->name, fp->nb_antennas_rx);
  return 0;
}

static void hwfd_stop(void *ctx)
{
  ue_low_phy_hwfd_backend_t *c = ctx;
  if (c->hw && c->anchored)
    c->hw->stop(c->hw);
  c->anchored = false;
  LOG_I(PHY,
        "[ue-low-phy] hw-fd back end: %" PRIu64 " symbols, %" PRIu64 " lost, %" PRIu64 " timestamp mismatches\n",
        c->symbols,
        c->lost,
        c->ts_mismatches);
  free(c->bins);
  c->bins = NULL;
}

static void hwfd_timebase_changed(void *ctx, const ue_low_phy_timebase_t *tb, uint64_t first_symbol)
{
  ue_low_phy_hwfd_backend_t *c = ctx;
  const NR_DL_FRAME_PARMS *fp = &c->dev->fp;
  const int64_t ts = ue_low_phy_symbol_ts(tb, fp, first_symbol);
  // A timing shift leaves the symbols before first_symbol where they were, also when the timebase folds its oldest
  // shift into the anchor (its anchor_ts then changes): only a new anchor moves them
  if (c->anchored && first_symbol > c->first_symbol && tb->bin_shift == c->tb.bin_shift
      && ue_low_phy_symbol_ts(tb, fp, first_symbol - 1) == ue_low_phy_symbol_ts(&c->tb, fp, first_symbol - 1)) {
    // every symbol from first_symbol on moves by the same amount
    const int64_t delta = ts - ue_low_phy_symbol_ts(&c->tb, fp, first_symbol);
    if (!delta || c->hw->shift(c->hw, first_symbol, (int32_t)delta) == 0) {
      c->tb = *tb;
      return;
    }
    LOG_W(PHY,
          "[ue-low-phy] hw-fd back end: shift of %" PRId64 " samples from symbol %" PRIu64 " refused, restarting the radio's timeline\n",
          delta,
          first_symbol);
  }
  // A new anchor (or a refused shift): restart the radio's timeline at first_symbol
  const hw_fd_rx_config_t cfg = {
      .fft_size = fp->ofdm_symbol_size,
      // the radio posts bins centred on the LO: widen them to hold the band moved by bin_shift
      .active_bins = nbins_of(c->dev) + 2 * abs(tb->bin_shift),
      .cp_short = fp->nb_prefix_samples,
      .cp_long = fp->nb_prefix_samples0,
      .long_cp_period = 7 << fp->numerology_index,
      // as nr_slot_fep() (rx_backend.h): the window starts 1/ofdm_offset_divisor of a normal CP before the CP's end
      .window_backoff = fp->nb_prefix_samples / fp->ofdm_offset_divisor,
      .ring_symbols = HWFD_RING_SYMBOLS,
      .anchor_ts = ts,
      .anchor_symbol = first_symbol,
      .channels = fp->nb_antennas_rx,
  };
  c->bin_offset = abs(tb->bin_shift) + tb->bin_shift;
  c->anchored = c->hw->start(c->hw, &cfg) == 0;
  c->first_symbol = first_symbol;
  // The radio's timeline starts with the shift in force at first_symbol (in anchor_ts): the timebase's later shifts
  // (scheduled ahead, as hardware needs) follow as shifts. Else, after a re-anchor that kept them (a band move),
  // every symbol from the first of them on was off by it.
  const uint64_t first_slot = first_symbol / fp->symbols_per_slot;
  int64_t in_force = 0;
  for (int i = 0; c->anchored && i < tb->num_shifts; i++) {
    if (tb->shift[i].from_slot <= first_slot) {
      in_force = tb->shift[i].samples;
      continue;
    }
    // timestamps are anchor-based minus the accumulated shift: a shift growing by d moves CP starts d earlier
    const int32_t delta = (int32_t)(in_force - tb->shift[i].samples);
    if (delta && c->hw->shift(c->hw, tb->shift[i].from_slot * fp->symbols_per_slot, delta) != 0) {
      LOG_E(PHY, "[ue-low-phy] hw-fd back end: the radio refused a shift of the new timeline\n");
      c->anchored = false;
    }
    in_force = tb->shift[i].samples;
  }
  if (!c->anchored)
    LOG_E(PHY,
          "[ue-low-phy] hw-fd back end: the radio refused the timeline (symbol %" PRIu64 " at %" PRId64 ", %d RX antenna(s))\n",
          first_symbol,
          ts,
          fp->nb_antennas_rx);
  c->tb = *tb;
}

static uint64_t hwfd_earliest_shift_slot(void *ctx, uint64_t next_symbol)
{
  ue_low_phy_hwfd_backend_t *c = ctx;
  const int sps = c->dev->fp.symbols_per_slot;
  uint64_t radio = next_symbol;
  if (!c->anchored || c->hw->next_symbol(c->hw, &radio) != 0)
    radio = next_symbol;
  const uint64_t first = (radio > next_symbol ? radio : next_symbol) + HWFD_SHIFT_MARGIN_SYMBOLS;
  return (first + sps - 1) / sps;
}

static ue_low_phy_demod_status_t hwfd_demod(void *ctx, uint64_t k, int slot, int symbol, int64_t ts, int len, c16_t *const *dst)
{
  (void)slot;
  (void)symbol;
  (void)len;
  ue_low_phy_hwfd_backend_t *c = ctx;
  if (!c->anchored || k < c->first_symbol) {
    // before a restart's anchor: the radio dropped it with its old timeline
    c->lost++;
    return UE_LOW_PHY_DEMOD_LOST;
  }
  // The antennas' records come from separate pipelines of the radio: a symbol is ready once every antenna's is (one not
  // there yet is asked for again, the ones read already are still in the radio's ring)
  for (int a = 0; a < c->dev->fp.nb_antennas_rx; a++) {
    int64_t hw_ts = 0;
    switch (c->hw->read(c->hw, k, a, c->bins, &hw_ts)) {
      case HW_FD_RX_NOT_YET:
        c->not_yet++;
        return UE_LOW_PHY_DEMOD_NOT_YET;
      case HW_FD_RX_LOST:
        c->lost++;
        return UE_LOW_PHY_DEMOD_LOST;
      case HW_FD_RX_READY:
        break;
    }
    if (hw_ts != ts) {
      // The radio's timeline and the device's disagree: never hand over a symbol from the wrong window
      if (c->ts_mismatches++ < 10)
        LOG_E(PHY,
              "[ue-low-phy] hw-fd back end: symbol %" PRIu64 " antenna %d at %" PRId64 " from the radio, %" PRId64 " expected\n",
              k,
              a,
              hw_ts,
              ts);
      c->lost++;
      return UE_LOW_PHY_DEMOD_LOST;
    }
    // the radio's bins are at the RX samples' scale (hw_fd_rx.h), as the software back end's (rx_backend.h)
    memcpy(dst[a], c->bins + c->bin_offset, nbins_of(c->dev) * sizeof(c16_t));
  }
  c->symbols++;
  return UE_LOW_PHY_DEMOD_OK;
}

ue_low_phy_rx_backend_t ue_low_phy_hwfd_backend(ue_low_phy_hwfd_backend_t *ctx)
{
  return (ue_low_phy_rx_backend_t){.name = "hw-fd",
                                   .start = hwfd_start,
                                   .stop = hwfd_stop,
                                   .timebase_changed = hwfd_timebase_changed,
                                   .earliest_shift_slot = hwfd_earliest_shift_slot,
                                   .demod = hwfd_demod,
                                   .ctx = ctx};
}
