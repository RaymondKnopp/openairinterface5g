/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * Hardware frequency-domain receiver of a radio: CP removal + FFT of its first RX channels in the
 * radio's own pipeline (e.g. the LimeSDR-Micro's LA9310 VSPA), next to its time-domain
 * stream, which keeps running. A radio library that has one returns it from
 * openair0_device.get_internal_parameter(HW_FD_RX_PARAMETER), NULL otherwise.
 *
 * The caller anchors a symbol timeline on the radio's RX timestamps: symbol
 * anchor_symbol's CP starts at anchor_ts, the following ones follow back to back with
 * the CP pattern of the configuration. For every symbol whose FFT window (fft_size
 * samples from window_backoff before the end of its CP) the radio received, it keeps
 * the active bins of each channel until read() takes them (ring_symbols of them at most).
 * The channels share the timeline (and the shifts).
 *
 * Bins: unitary FFT (DFT / sqrt(N)) of the RX samples, at their scale, before any
 * phase compensation, in the packed fftshifted layout: bins[j] is FFT bin
 * (fft_size - active_bins / 2 + j) % fft_size.
 */

#ifndef HW_FD_RX_H
#define HW_FD_RX_H

#include <stdint.h>
#include "common/platform_types.h"

#define HW_FD_RX_PARAMETER "hw_fd_rx"

typedef struct {
  uint32_t fft_size;
  uint32_t active_bins; ///< even
  uint32_t cp_short; ///< CP length of normal symbols, in RX samples
  uint32_t cp_long; ///< CP length of the first symbol of every long_cp_period symbols
  uint32_t long_cp_period; ///< symbol k has the long CP when k % long_cp_period == 0
  uint32_t window_backoff; ///< the FFT window starts this many samples before the end of the CP
  uint32_t ring_symbols; ///< power of 2: how far behind read() can be
  int64_t anchor_ts; ///< radio RX timestamp of the CP start of anchor_symbol
  uint64_t anchor_symbol; ///< absolute symbol index
  uint32_t channels; ///< RX channels demodulated: the radio's 0 .. channels - 1 (0: channel 0 only)
} hw_fd_rx_config_t;

typedef enum {
  HW_FD_RX_READY = 0, ///< bins hold the symbol
  HW_FD_RX_NOT_YET, ///< not demodulated yet
  HW_FD_RX_LOST, ///< the radio could not demodulate it, or it is no longer kept
} hw_fd_rx_result_t;

typedef struct hw_fd_rx_s hw_fd_rx_t;
struct hw_fd_rx_s {
  const char *name;
  /// Starts (or restarts) with a new configuration and anchor; the RX stream must run. 0 on success.
  int (*start)(hw_fd_rx_t *h, const hw_fd_rx_config_t *cfg);
  /// From symbol from_symbol on, every CP start is delta samples later. Must arrive before the radio
  /// demodulated from_symbol (see next_symbol()). 0 on success.
  int (*shift)(hw_fd_rx_t *h, uint64_t from_symbol, int32_t delta);
  void (*stop)(hw_fd_rx_t *h);
  /// Takes symbol's bins (active_bins of them) of RX channel channel; ts (optional) receives its CP start timestamp.
  hw_fd_rx_result_t (*read)(hw_fd_rx_t *h, uint64_t symbol, int channel, c16_t *bins, int64_t *ts);
  /// The next symbol the radio will demodulate (every earlier one is done). 0 on success.
  int (*next_symbol)(hw_fd_rx_t *h, uint64_t *symbol);
  void *priv;
};

#endif
