/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_hexagon_arm.h — the ARM-side API of the PUSCH inner-RX offload.
 *
 * This is the ONLY header OAI needs to see. It deliberately exposes no FastRPC,
 * no dspqueue and no HAP types, so nr_ulsch_demodulation.c does not acquire a
 * dependency on the Hexagon SDK; and nothing here mentions PHY_VARS_gNB or
 * nfapi types, so the DSP side never acquires a dependency on OAI.
 *
 * The caller extracts straight into the buffers returned by
 * inner_rx_hex_buffers(), so nothing is copied across the boundary.
 */

#ifndef INNER_RX_HEXAGON_ARM_H
#define INNER_RX_HEXAGON_ARM_H

#include <stdint.h>

#define INNER_RX_HEX_NUM_PHASES 6 /* invariant, MRC, LLR, scatter, descramble, copy-out */

/* Shared (rpcmem/ION) buffers, mapped into both address spaces.
 *
 *   rxFext   [nsym][nb_rx_ant][buffer_length] complex int16
 *   chFext   [2][nb_layer][nb_rx_ant][buffer_length] complex int16 -- TWO
 *            layouts: [0] the data-symbol packing, [1] the DMRS-symbol packing.
 *            A DMRS symbol carries data on a subset of the subcarriers, and
 *            different ones, so its estimate is a different vector rather than a
 *            prefix. dmrs_sym_mask says which layout each symbol uses. Within a
 *            layout the estimate is reused across the slot when chest_time == 1.
 *   scramble [nsym][length*nb_layer*mod_order] int16, each +-1
 *   llr      [nsym][length*nb_layer*mod_order] int16, codeword order (output)
 */
typedef struct {
  int16_t *rxFext;
  int16_t *chFext;
  int16_t *scramble;
  int16_t *llr;
} inner_rx_hex_bufs_t;

typedef struct {
  /* Per-symbol data-RE counts and LLR offsets, [nsym] each. NOT uniform across a
   * slot -- DMRS symbols carry fewer data REs -- so `length` below is only the
   * maximum, used for sizing. */
  const uint16_t *re_per_sym;
  const uint32_t *llr_off_per_sym;
  uint16_t length; /* MAX valid REs over the slot */
  uint16_t buffer_length; /* padded RE stride */
  uint8_t nb_rx_ant;
  uint8_t nb_layer; /* 2 */
  uint8_t mod_order; /* 6 or 8 */
  uint8_t nsym;
  int8_t output_shift; /* log2_maxh */
  uint8_t chest_time; /* 1 enables the slot-invariant hoist (1.88x) */
  uint8_t pattern; /* L-best candidate pattern: 64QAM 0, 256QAM 1 */
  uint8_t has_scramble;
  uint8_t scramble_refilled; /* 0 => buffer unchanged, skip its cache flush */
  uint16_t dmrs_sym_mask; /* bit s set => symbol s uses the DMRS chFext layout */
  uint32_t nvar;
  uint32_t frame_slot; /* (frame << 8) | slot, tracing only */
} inner_rx_hex_params_t;

typedef struct {
  uint32_t n_llr;
  uint32_t skel_version;
  uint32_t phase_us[INNER_RX_HEX_NUM_PHASES];
} inner_rx_hex_stats_t;

/* Opens the DSP session, allocates the shared buffers and starts the worker.
 * Pass NULL for the default skel URI. Returns 0 on success. */
int inner_rx_hex_init(const char *uri);

/* Valid only after a successful init; NULL otherwise. */
const inner_rx_hex_bufs_t *inner_rx_hex_buffers(void);

/* Submits one slot and blocks until the DSP has written the LLRs.
 * Returns 0 on success. `st` may be NULL. */
int inner_rx_hex_slot(const inner_rx_hex_params_t *params, inner_rx_hex_stats_t *st);

void inner_rx_hex_shutdown(void);

#endif /* INNER_RX_HEXAGON_ARM_H */
