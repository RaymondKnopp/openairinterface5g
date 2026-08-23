/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_llr_scratch.h — caller-owned scratch for the L-best LLR kernels.
 *
 * WHY THIS EXISTS
 *
 * The FastRPC invocation thread on the IQ-9075 gets a 16 kB stack, and the
 * kernels' vector working sets did not fit:
 *
 *     inner_rx_llr64_lbest_hvx    15,616 B    (hexagon-clang -fstack-usage)
 *     inner_rx_llr256_lbest_hvx   27,264 B
 *
 * The overflow is silent and the symptom points nowhere near it: the PD dies
 * mid-kernel, no dspqueue response is ever written, and the blocking
 * worker_start call returns AEE_EBADSTATE, which reads as a queue fault.
 * hexagon-sim never reproduced it because the simulator hands out a large stack.
 *
 * Enlarging the thread stack is NOT available: every way of doing it
 * (remote_session_control(FASTRPC_THREAD_PARAMS) on either domain, or our own
 * qurt_thread_create) leaves the DSP unable to receive queue packets at all.
 * See nr_inner_rx_hexagon.md §8.
 *
 * So the kernels take their working set from memory the caller allocated once,
 * exactly as the LDPC skel does with cnProcBuf/bnProcBuf -- hundreds of kB that
 * were never on the stack either. Put it in VTCM: it is L1-fast, so the arrays
 * that were being spilled to stack anyway cost nothing to move, and the kernels
 * are already VTCM-resident for their inputs.
 *
 * CONTRACT
 *   - the buffer must be at least INNER_RX_LLR*_SCRATCH_BYTES
 *   - it must be 128-byte aligned (HVX vector width)
 *   - it is private to one call and may be reused across calls; the kernels do
 *     not read anything from it that they did not write in the same call
 *   - it must NOT alias any kernel input or output
 *
 * Sizes are given in bytes rather than as structs so this header stays free of
 * HVX types and can be included by the plumbing (imp.c) as well as the kernels.
 * Each kernel defines its own private layout and static_asserts it fits.
 */

#ifndef INNER_RX_LLR_SCRATCH_H
#define INNER_RX_LLR_SCRATCH_H

#define INNER_RX_LLR_ALIGN 128u
#define INNER_RX_LLR_RE_PER_BLK 64u /* int16 lanes per HVX vector */
#define INNER_RX_HVX_BYTES 128u

/*
 * 64QAM, 3 levels per axis. Moved off the stack:
 *   pz1,pz2,pc0,pc1,pr   5 * 64 c16                 = 1280 B
 *   tmpout               64 REs * 8 int16            = 1024 B
 *   bI,bQ                2 * 3 * 3 vectors           = 2304 B
 *   met                  3 * 3 vectors               = 1152 B
 * Rounded up to a vector multiple, plus one vector of slack.
 */
#define INNER_RX_LLR64_SCRATCH_BYTES (1280u + 1024u + 2304u + 1152u + INNER_RX_HVX_BYTES)

/*
 * 256QAM, 5 levels per axis and a 4-bit-per-axis mask set. Everything the 64QAM
 * kernel moves, scaled up, plus the level/correlation arrays -- the frame is
 * 27 kB and needs a deeper cut to reach the same headroom:
 *   pz1..pr              1280 B      tmpout (64*8)         1024 B
 *   bI,bQ    2*5*4 = 40 vectors  5120 B
 *   met      5*5    = 25 vectors  3200 B
 *   Iv,Qv,c0I,c0Q,eI,eQ  6*5 = 30 vectors  3840 B
 *   rrI,riI,rrQ,riQ      4*5 = 20 vectors  2560 B
 *   aL       2*8    = 16 vectors  2048 B
 */
#define INNER_RX_LLR256_SCRATCH_BYTES \
  (1280u + 1024u + 5120u + 3200u + 3840u + 2560u + 2048u + INNER_RX_HVX_BYTES)

#endif /* INNER_RX_LLR_SCRATCH_H */
