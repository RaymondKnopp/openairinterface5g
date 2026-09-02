/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_hexagon_queue.h — dspqueue packet format for the PUSCH inner-RX
 * offload. Shared verbatim between the ARM stub and the DSP skel; included by
 * inner_rx_hexagon_arm.c and inner_rx_hexagon_imp.c.
 *
 * ---------------------------------------------------------------------------
 * STAGE 1: unfused. The DSP runs extraction-free inner RX -- MRC, ML LLR, layer
 * demap and descramble -- and returns codeword LLRs. LDPC stays behind the
 * existing libldpc_hexagon.so offload, so the LLRs make a round trip.
 *
 * That round trip is the thing stage 2 removes (scatter straight into cnProcBuf
 * and decode on the same HVX context), but keeping it here means every piece is
 * checkable against the ARM path, and the parameter marshalling / buffer
 * placement / queue plumbing get proven against a known-good reference first.
 *
 * DELIBERATELY LEFT ON ARM FOR STAGE 1:
 *   - channel estimation (feeds chFext; ~529 us/slot on ARM)
 *   - nr_ulsch_extract_rbs() -- the DMRS-aware gather from rxdataF. ARM hands
 *     over already-extracted rxFext/chFext, so no new kernel is needed. ~143
 *     us/slot, and a stage-2 port candidate.
 *   - the scrambling sequence. Passed as int16 +-1, which is the ugly part of
 *     this interface: ~944 kB/slot. Generating the Gold sequence DSP-side (or
 *     passing it packed, 1 bit per LLR = ~59 kB) is a stage-2 item.
 *
 * BUFFER OWNERSHIP: every buffer is rpcmem/ION and mapped into both address
 * spaces, so nothing is copied -- ARM writes in place, the DSP reads in place,
 * and only cache maintenance crosses. At ~1.68 MB in and ~944 kB out per slot a
 * copy-based interface would need >5 GB/s and is a non-starter.
 * ---------------------------------------------------------------------------
 */

#ifndef INNER_RX_HEXAGON_QUEUE_H
#define INNER_RX_HEXAGON_QUEUE_H

#include <stdint.h>

#define INNER_RX_QMSG_SLOT 1u /* ARM -> DSP: process one slot */
#define INNER_RX_QMSG_DONE 2u /* DSP -> ARM: LLRs ready */
#define INNER_RX_QMSG_STOP 3u /* ARM -> DSP: terminate the spinning worker */
/* DSP -> ARM, once, after the queue is imported and VTCM acquired. Without it
 * inner_rx_hex_init() returns as soon as pthread_create() succeeds, which only
 * means "we asked the DSP to start" -- the first slot can then race the DSP's
 * dspqueue_import(). The handshake also carries the granted clock, which is the
 * only way ARM can tell TURBO from the 19.2 MHz XO. */
#define INNER_RX_QMSG_READY 4u
#define INNER_RX_NUM_BUFS 6u /* rxFext, chFext, scramble, llr_out, diag, ue_desc */
#define INNER_RX_BUF_UEDESC 5u /* index of the per-UE descriptor array */
#define INNER_RX_MAX_UE 8u     /* scheduled PUSCH PDUs per slot the batch accepts */

/* Crash-surviving progress markers -- bufs[4], a dedicated UNCACHED page.
 *
 * A DSP exception kills the PD: the response packet never arrives, FARF is not
 * readable on this target, and the kernel log says nothing. The only channel
 * that outlives the fault is shared memory.
 *
 * It must be UNCACHED. Cache maintenance on a dspqueue buffer is driven by the
 * packet flags, so with no response packet there is no invalidate and ARM reads
 * a stale cached line -- reporting "the DSP never started" for a slot that in
 * fact ran. An uncached page removes that failure mode, and is free because it
 * is one line written a handful of times per slot. */
#define INNER_RX_DIAG_INT16 16u
#define INNER_RX_DIAG_BYTES 128u
#define INNER_RX_DIAG_MAGIC 0x5A17u
enum {
  IRX_PHASE_ENTER = 1,
  IRX_PHASE_SLOT_INV = 2,
  IRX_PHASE_SYM_LOOP = 3,
  IRX_PHASE_LLR = 4,
  IRX_PHASE_DEMAP = 5,
  IRX_PHASE_DESCRAMBLE = 6,
  IRX_PHASE_DONE = 7,
};
/* diag[0]=magic diag[1]=phase diag[2]=symbol index diag[3]=re count
 * diag[4]=bl diag[5]=maxlen diag[6]=nsym diag[7]=nb_rx_ant */

#define INNER_RX_SKEL_VERSION 3u /* v3: per-slot batch of N UEs (inner_rx_ue_desc_t) */
/* invariant, MRC, LLR, demap-scatter, descramble, copy-out.
 * The last three were one "demap" bucket; splitting them was needed because that
 * bucket measured 4,922 us/slot on hardware against 120 us in the simulator, and
 * the three do very different things: a VTCM-resident scatter, a VTCM-resident
 * elementwise pass, and a VTCM->DDR staging copy. */
#define INNER_RX_NUM_PHASES 6
#define INNER_RX_MAX_SYM 14u

/*
 * Request, ARM -> DSP. One packet per slot.
 *
 * Buffers:
 *   bufs[0] rxFext    [nsym][nb_rx_ant][buffer_length] c16   FLUSH_SENDER
 *   bufs[1] chFext    [nb_layer][nb_rx_ant][buffer_length] c16   FLUSH_SENDER
 *   bufs[2] scramble  int16 (+-1), packed by llr_off_per_sym   FLUSH_SENDER
 *   bufs[3] llr_out   int16, packed by llr_off_per_sym
 *
 * chFext carries ONE symbol's worth: with chest_time == 1 the estimates are
 * extracted at a fixed DMRS-symbol offset, so rho/mag/swapconj(chFext) are
 * slot-invariant and the DSP hoists them out of the symbol loop (worth 1.88x).
 * With chest_time == 0 that invariance does not hold and the DSP must fall back
 * to recomputing per symbol -- hence the flag, which is not decoration.
 */
/* One scheduled UE's PUSCH within a slot.
 *
 * UEs on this path have DISJOINT PRB allocations -- MU-MIMO is refused by the
 * caller's gate (group_size > 1 goes native) -- so their regions in the shared
 * buffers never overlap, and the sum of their allocations cannot exceed a full
 * band. The existing worst-case allocations, sized for ONE full-band UE,
 * therefore hold all of them and nothing has to grow: each UE just gets an
 * offset into buffers that already exist.
 *
 * Batching matters because the DSP round trip is per-DISPATCH overhead the
 * allocation size. Dispatching per PDU pays it once per scheduled UE while the
 * compute stays essentially invariant (disjoint PRBs partition one band's worth
 * of REs), so N UEs cost compute + N * overhead instead of compute + overhead.
 *
 * MEASURED, and it is NOT a constant (an earlier comment here claimed a fixed
 * ~185 us; that was wrong). It is roughly a 40 us signalling floor plus a term
 * proportional to rxFext, which the DSP must invalidate before reading:
 *
 *     4 Rx, 254 PRB   rxFext 587 kB   round trip ~155 us
 *     2 Rx, 254 PRB   rxFext 293 kB   round trip  ~88 us
 *     1 Rx, 254 PRB   rxFext 147 kB   round trip  ~68 us
 *
 * It scales with ANTENNAS AND ALLOCATION, not with layers or LLR count. Batching
 * still wins -- co-scheduled UEs share one band, so one dispatch invalidates
 * roughly what N dispatches would have between them -- but size the benefit from
 * the real curve, not from a constant. */
typedef struct __attribute__((packed)) {
  uint32_t rxf_off; /* c16 offset into rxFext:  this UE's [nsym][ant][bl] block */
  uint32_t chf_off; /* c16 offset into chFext:  [layout][layer][ant][bl]        */
  uint32_t scr_off; /* int16 offset into scramble; unused when !has_scramble    */
  uint32_t llr_off; /* int16 offset into llr_out; base for llr_off_per_sym      */
  uint32_t nvar;
  uint16_t length; /* valid REs per symbol (nb_re_pusch) */
  uint16_t buffer_length; /* padded RE stride, ceil_mod(rb*12,16) */
  /* Which symbols use the DMRS chFext layout: bit s set => symbol s.
   *
   * A DMRS symbol carries data on only a SUBSET of the subcarriers (6 of 12 per
   * PRB for config type 1 with one CDM group), and on DIFFERENT subcarriers, so
   * its extracted channel estimate is a different vector from a data symbol's --
   * not a prefix of it. chFext therefore carries both layouts and this says
   * which to use per symbol. Getting this wrong is not subtle: with one shared
   * layout the DMRS symbol was decoded against a data symbol's subcarriers and
   * ~48% of its LLRs were wrong, carrying every sign error in the slot. */
  uint16_t dmrs_sym_mask;
  uint8_t nb_layer; /* 2 for the near-ML path */
  uint8_t mod_order; /* 2, 4, 6 or 8 */
  uint8_t nsym; /* PER UE: TDAs differ between co-scheduled UEs */
  int8_t output_shift; /* log2_maxh, computed on ARM */
  uint8_t pattern; /* L-best candidate pattern (64QAM: 0; 256QAM: 1) */
  uint8_t has_scramble; /* 0 => skip the descramble pass */
  /* Per-symbol shape. The count of data REs is NOT uniform across a slot -- a
   * DMRS symbol carries fewer -- so it cannot be derived from `length`, which is
   * only the maximum. */
  uint16_t re_per_sym[INNER_RX_MAX_SYM];
  uint32_t llr_off_per_sym[INNER_RX_MAX_SYM]; /* int16 units, RELATIVE to llr_off */
} inner_rx_ue_desc_t;

/* Slot request. Only what is genuinely common to every UE lives here; the rest
 * is per-UE in the descriptor array, which rides in its own buffer rather than
 * in this message -- at ~120 bytes each, eight UEs would not fit a dspqueue
 * message, and the LDPC batch already established the separate-meta-buffer
 * pattern. */
typedef struct __attribute__((packed)) {
  uint32_t msg_type; /* INNER_RX_QMSG_SLOT */
  uint16_t n_ue; /* descriptors in INNER_RX_BUF_UEDESC, 1..INNER_RX_MAX_UE */
  uint8_t nb_rx_ant; /* gNB-wide, identical for every UE */
  uint8_t chest_time; /* gNB-wide: 1 => slot-invariant hoist is valid */
  uint32_t frame_slot; /* (frame << 8) | slot, for tracing only */
} inner_rx_q_req_t;

/*
 * Response, DSP -> ARM.
 *
 * Buffers:
 *   bufs[0] llr_out   FLUSH_SENDER + INVALIDATE_RECIPIENT + DEREF
 */
typedef struct __attribute__((packed)) {
  uint32_t msg_type; /* INNER_RX_QMSG_DONE */
  uint32_t n_llr; /* int16 LLRs written across the slot */
  uint32_t dsp_clk_hz;
  uint32_t skel_version; /* visible to ARM without FARF/logcat */
  uint32_t status; /* 0 = ok */
  uint32_t phase_us[INNER_RX_NUM_PHASES];
  /* WALL time on the DSP for the whole slot, as opposed to phase_us, which the
   * symbol workers ACCUMULATE and which is therefore a CPU sum across them. The
   * two are only equal when the pool is serial; comparing a CPU sum against the
   * ARM's wait made the pool look far more effective than it is. With this,
   * ARM-side wait minus wall is the true round-trip and wake cost. */
  uint32_t wall_us;
} inner_rx_q_resp_t;

/* Per-slot buffer sizes, so both sides agree on allocation. */
static inline uint32_t inner_rx_rxf_bytes(uint32_t nsym, uint32_t nb_rx_ant, uint32_t buffer_length)
{
  return nsym * nb_rx_ant * buffer_length * 4u;
}
/* chFext holds IRX_CHF_LAYOUTS layouts: [layout][nb_layer][nb_rx_ant][bl], where
 * layout 0 is the data-symbol packing and layout 1 the DMRS-symbol packing.
 * These MUST match NR_INNERRX_CHF_* in nr_innerrx_if.h, which is what the caller
 * indexes with; this header cannot include it (the DSP side must not acquire an
 * OAI dependency), so the agreement is by convention. */
#define IRX_CHF_LAYOUTS 2u
#define IRX_CHF_DATA 0u
#define IRX_CHF_DMRS 1u
static inline uint32_t inner_rx_chf_bytes(uint32_t nb_layer, uint32_t nb_rx_ant, uint32_t buffer_length)
{
  return IRX_CHF_LAYOUTS * nb_layer * nb_rx_ant * buffer_length * 4u;
}
/* int16 pairs per layout, i.e. the stride from layout 0 to layout 1 in c16 units */
static inline uint32_t inner_rx_chf_layout_stride(uint32_t nb_layer, uint32_t nb_rx_ant,
                                                 uint32_t buffer_length)
{
  return nb_layer * nb_rx_ant * buffer_length;
}
static inline uint32_t inner_rx_llr_count(uint32_t nsym, uint32_t length, uint32_t nb_layer, uint32_t mod_order)
{
  return nsym * length * nb_layer * mod_order;
}

#endif /* INNER_RX_HEXAGON_QUEUE_H */
