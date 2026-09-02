/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * nr_innerrx_if.h — pluggable PUSCH inner-receiver interface.
 *
 * WHY THIS EXISTS: the Hexagon offload needs libcdsprpc / rpcmem / dspqueue,
 * which are Qualcomm-only. Linked into nr-softmodem they would break every
 * non-DragonWing build; behind a runtime-loaded shared library they cost the
 * softmodem nothing. Same reasoning as the LDPC offload (libldpc_hexagon.so).
 *
 * The native path stays COMPILED IN as the default -- unlike LDPC, which has two
 * loadable libraries -- because the ARM implementation is already here and does
 * not need to be relocatable. Selecting `_hexagon` swaps it out:
 *
 *     --loader.innerrx.shlibversion _hexagon
 *
 * which still gives an A/B on one binary: run a slot through ARM, then the DSP,
 * and diff the LLRs or the BLER.
 *
 * GRANULARITY IS PER SLOT, NOT PER SYMBOL. Two reasons: submitting 12-13 packets
 * per slot would be dominated by per-call overhead, and the slot-invariant hoist
 * (rho/mag/swapconj computed once instead of per symbol -- worth 1.88x) only
 * exists if the implementation can see the whole slot.
 *
 * NO CALLBACKS. Everything here is data. The LDPC offload learned this the hard
 * way: check_crc is a function pointer and cannot cross FastRPC, so convergence
 * there is decided by the parity check alone. Anything function-pointer-shaped
 * added below will hit the same wall.
 */

#ifndef NR_INNERRX_IF_H
#define NR_INNERRX_IF_H

#include <stdint.h>
#include "common/platform_types.h"

/*
 * The interface carries ALREADY-EXTRACTED samples, not rxdataF.
 *
 * nr_ulsch_extract_rbs() is static inside nr_ulsch_demodulation.c and takes the
 * nfapi PDU plus NR_DL_FRAME_PARMS. Exporting it would give every backend an
 * nfapi dependency; reimplementing the DMRS-aware gather in each backend would
 * invite divergence. So extraction stays with the caller, next to the function
 * that already does it, and backends receive contiguous rxFext/chFext.
 *
 * Buffers come FROM the backend (see `buffers` below) so an offload backend can
 * hand back shared memory and the caller extracts straight into it -- no copy
 * across the boundary. The native backend just returns its own aligned
 * allocations.
 */
typedef struct {
  c16_t *rxFext; /* [nsym][nb_rx_ant][buffer_length] */
  c16_t *chFext; /* [nb_layer][nb_rx_ant][buffer_length], ONE symbol's worth
                  * when chest_time == 1 (see below) */
  int16_t *scramble; /* codeword order, +-1 */
  int16_t *llr; /* codeword order (output) */
} nr_innerrx_bufs_t;

/* Shape needed to size the buffers.
 *
 * `length` is the MAXIMUM valid REs in any symbol of the slot and sizes the
 * buffers. The per-symbol counts differ -- a DMRS symbol carries fewer data REs
 * than a pure-data symbol -- so the actual counts travel in `re_per_sym` below.
 * Treating `length` as uniform silently corrupts the LLR stream on DMRS symbols.
 */
typedef struct {
  uint16_t length; /* MAX valid REs over the slot's symbols */
  uint16_t buffer_length; /* padded RE stride */
  uint8_t nb_rx_ant;
  uint8_t nb_layer;
  uint8_t qam_mod_order;
  uint8_t nsym;
} nr_innerrx_geom_t;

/* chFext carries two channel-estimate layouts, selected per symbol via
 * nr_innerrx_slot_t::dmrs_sym_mask: [layout][nb_layer][nb_rx_ant][buffer_length].
 * A DMRS symbol's data REs sit on a subset of the subcarriers, and different
 * ones, so its extracted estimate is a different vector rather than a prefix of a
 * data symbol's. Backends must use the same numbering. */
#define NR_INNERRX_CHF_LAYOUTS 2u
#define NR_INNERRX_CHF_DATA 0u
#define NR_INNERRX_CHF_DMRS 1u

typedef struct {
  nr_innerrx_geom_t geom;
  nr_innerrx_bufs_t bufs; /* as returned by `buffers` and filled by the caller */
  /* Per-symbol shape, [geom.nsym] each. re_per_sym[i] <= geom.length; a zero
   * entry means "skip this symbol". llr_off_per_sym is the offset into bufs.llr
   * in int16 units, so a backend never has to re-derive the packing. */
  const uint16_t *re_per_sym;
  const uint32_t *llr_off_per_sym;
  uint8_t has_scramble;
  /* The PUSCH scrambling sequence is SLOT-INVARIANT: nr_codeword_unscrambling_init()
   * derives it from (rnti, q, data_scrambling_id) and a length only -- no slot, no
   * frame (38.211 6.3.1.1). So the caller fills bufs.scramble once and leaves it
   * there, rather than re-copying ~904 kB every slot for a 273-PRB MCS-20 slot.
   *
   * scramble_tag identifies the sequence currently in the buffer: same c_init and
   * a length that still covers this slot means the buffer is already correct.
   * scramble_refilled tells the backend whether the caller wrote it THIS slot, so
   * it can skip the cache flush for the buffer when nothing changed -- flushing
   * 904 kB per slot is itself the kind of cost this is meant to remove. */
  uint64_t scramble_tag;
  uint8_t scramble_refilled;
  /* chest_time == 1 means the channel estimates are extracted at a fixed DMRS
   * symbol and are therefore constant across the slot. That is what lets a
   * backend hoist rho/mag/swapconj out of the symbol loop (1.88x). With 0 the
   * backend must recompute per symbol. */
  uint8_t chest_time;
  /* Which symbols use the DMRS chFext layout: bit s set => symbol s, counting
   * from start_symbol_index. chFext carries two layouts because a DMRS symbol's
   * data REs sit on a subset of the subcarriers, and different ones, so its
   * extracted estimate is a different vector rather than a prefix of a data
   * symbol's. */
  uint16_t dmrs_sym_mask;
  int8_t log2_maxh;
  uint8_t lbest_pattern; /* candidate set; 64QAM 0, 256QAM 1 */
  uint32_t nvar;
  uint32_t frame_slot; /* (frame << 8) | slot, tracing only */
} nr_innerrx_slot_t;

/* Per-slot timing, in microseconds. Purely informational. */
#define NR_INNERRX_NUM_PHASES 6
typedef struct {
  uint32_t phase_us[NR_INNERRX_NUM_PHASES];
  uint32_t backend_version;
  /* Dispatch cost split in two, because they have different causes and different
   * fixes: `submit_us` is ARM-side work in the submit call itself (dominated by
   * cache maintenance on the input buffers, so it scales with the ALLOCATION),
   * while `wait_us` is the DSP's own time plus wake latency. A backend with no
   * device leaves both zero. */
  uint32_t submit_us;
  uint32_t wait_us;
  uint32_t dsp_wall_us;
} nr_innerrx_stats_t;

typedef int(nr_innerrx_initfunc_t)(void);
typedef int(nr_innerrx_shutdownfunc_t)(void);
/* Hands back buffers sized for `geom`, owned by the backend and valid until
 * shutdown. The caller extracts into them. */
typedef int(nr_innerrx_bufsfunc_t)(const nr_innerrx_geom_t *geom, nr_innerrx_bufs_t *out);
/* Returns 0 on success. A non-zero return means the caller must fall back to the
 * native path for this slot -- implementations must not leave `llr` partially
 * written in that case. */
typedef int(nr_innerrx_slotfunc_t)(const nr_innerrx_slot_t *req, nr_innerrx_stats_t *stats);

typedef struct {
  nr_innerrx_initfunc_t *init;
  nr_innerrx_shutdownfunc_t *shutdown;
  nr_innerrx_bufsfunc_t *buffers;
  nr_innerrx_slotfunc_t *slot;
} nr_innerrx_interface_t;

/* Loads libinnerrx<version>.so and binds the interface. version may be NULL or
 * "" for "stay on the compiled-in native path". Returns 0 on success. */
int load_nr_innerrx_lib(const char *version, nr_innerrx_interface_t *itf);

/* One-shot, idempotent. Call at L1 init; see the comment on the definition for
 * why this must not be reached first from the slot path. */
void nr_innerrx_init_once(void);
int free_nr_innerrx_lib(nr_innerrx_interface_t *itf);

/* The active backend. NULL `slot` means the native path. */
extern nr_innerrx_interface_t nr_innerrx_itf;

#endif /* NR_INNERRX_IF_H */
