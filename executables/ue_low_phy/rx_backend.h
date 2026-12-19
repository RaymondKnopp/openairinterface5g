/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * UE Low-PHY RX back end: where demodulated DL symbols come from.
 *
 * The device owns the timeline (anchor, timing shifts) and the port; the back end
 * only turns "absolute symbol k" into its frequency-domain bins. Two kinds exist:
 *  - software (device.c, the default when none is configured): reads the device's time-domain RX ring
 *    and runs the DFT on the host;
 *  - hardware (e.g. an FPGA or the LA9310 VSPA): the radio front end demodulates in
 *    its own pipeline, and the back end hands over the symbols it has received. The
 *    timeline changes are forwarded to it so its symbol windows follow the host's.
 *
 * Output contract of demod(), per RX antenna, identical for every back end:
 *  - the DL band only: nbins = N_RB * 12 bins, in the "packed" fftshifted layout of
 *    dft_pruned(DFT_PRUNE_PACKED): index j holds bin (N - nbins/2 + s + j) % N, s being
 *    the timebase's bin_shift (0 unless the carrier grid was moved to the cell's).
 *    Entries nbins .. N-1 are don't care;
 *  - the DFT window starts len - N - nb_prefix_samples / ofdm_offset_divisor samples
 *    after the start of the symbol's CP (ts), as nr_slot_fep();
 *  - unitary scaling (DFT / sqrt(N)), int16 I/Q, as OAI's dft(). Note for VSPA/FPGA
 *    FFT cores that scale by 1/N (NXP's hfx kernels): that is log2(sqrt(N)) bits
 *    (5 at N = 1024) below this, and those bits are lost to quantization if the
 *    output is 16-bit fixed point. Scale inside the transform (block floating
 *    point, half-float kernels) and convert at the end, not afterwards;
 *  - BEFORE phase compensation: the device applies
 *    apply_nr_rotation_symbol_fftshifted_RX() (carrier and window rotations) itself,
 *    so a hardware back end does not need to know the carrier frequency.
 * For the software back end, demod() + rotation is bit-identical to nr_symbol_fep().
 */

#ifndef UE_LOW_PHY_RX_BACKEND_H
#define UE_LOW_PHY_RX_BACKEND_H

#include <stdint.h>
#include "common/platform_types.h"
#include "timebase.h"

typedef enum {
  UE_LOW_PHY_DEMOD_OK = 0, ///< dst filled
  UE_LOW_PHY_DEMOD_NOT_YET, ///< the symbol has not been received yet: try again later
  UE_LOW_PHY_DEMOD_LOST, ///< the symbol is gone (overrun, hardware drop): the device zeroes dst
} ue_low_phy_demod_status_t;

typedef struct ue_low_phy_rx_backend_s {
  const char *name;
  /// Called once, from ue_low_phy_device_start(), before any other call. May be NULL.
  int (*start)(void *ctx);
  /// Called from ue_low_phy_device_destroy(). May be NULL.
  void (*stop)(void *ctx);
  /// The timeline changed: tb is in force for every symbol from first_symbol on (an
  /// anchor, or a timing shift from slot first_symbol / symbols_per_slot). A hardware
  /// back end reprograms its symbol windows here. May be NULL.
  void (*timebase_changed)(void *ctx, const ue_low_phy_timebase_t *tb, uint64_t first_symbol);
  /// First slot a timing shift could still take effect at, given that the device is
  /// about to ask for symbol next_symbol: a hardware pipeline runs ahead of the host by
  /// its own latency. May be NULL (no constraint, as the software back end).
  uint64_t (*earliest_shift_slot)(void *ctx, uint64_t next_symbol);
  /// Demodulates absolute symbol k (slot/symbol: its position in the frame) whose CP
  /// starts at radio time ts and lasts len samples (CP included), into dst[antenna].
  /// Only asked for symbols the radio has delivered (ts + len <= device RX time), in
  /// order; a hardware back end whose pipeline lags returns NOT_YET.
  ue_low_phy_demod_status_t (*demod)(void *ctx, uint64_t k, int slot, int symbol, int64_t ts, int len, c16_t *const *dst);
  void *ctx;
} ue_low_phy_rx_backend_t;

#endif
