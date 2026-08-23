/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_demap_hvx.c — HVX layer demap + descramble, replacing the scalar
 * reference (inner_rx_demap_descramble_s8) that was left in the production path.
 *
 * Two stages, deliberately separate:
 *
 *   demap      a PERMUTATION: per-layer stride-8 LLRs -> codeword order.
 *              Done with Q6_vscatter, so the index map is a parameter rather
 *              than a hand-built shuffle network. Retargeting this to cnProcBuf
 *              (the fused detector->LDPC path) means changing the offsets, not
 *              the kernel.
 *   descramble ELEMENTWISE +-1 multiply, applied afterwards in codeword order
 *              where it is contiguous and needs no permutation at all.
 *
 * Applying the descramble after the scatter rather than before is what keeps it
 * free: in codeword order both operands are contiguous, so it is one vmpyi per
 * vector. Before the scatter it would need the scramble sequence gathered into
 * per-layer stride-8 order, i.e. a second permutation.
 *
 * ---------------------------------------------------------------------------
 * The index map. For lane k of input vector v, in a block starting at RE b:
 *
 *     p = k % 8            (constant across v: 64 is a multiple of 8)
 *     j = b + v*8 + k/8
 *     target byte = ((j*2 + l)*6 + p) * 2
 *                 = [ b*24 + v*192 + l*12 ]  +  [ (k/8)*24 + (k%8)*2 ]
 *                     scalar base               one constant offset vector
 *
 * so the whole demap is 8 predicated scatters per layer per 64-RE block, with a
 * single constant offset vector and a single constant predicate (k%8 < 6) that
 * drops the two pad lanes the stride-8 layout carries.
 *
 * Offsets are unsigned 16-bit (the Vh scatter form), max 65535. Ours peak at
 * 7*24 + 7*2 = 182 because the block advance lives in the scalar base -- keep it
 * that way if the block size changes.
 *
 * VTCM: Q6_vscatter* only works on VTCM. `cw` MUST point into it, or the store
 * raises "Coprocessor VMEM address error". See section 6f of the design note.
 * ---------------------------------------------------------------------------
 */

#include <stdint.h>
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#include "../inner_rx_stage1_scalar.h"

#define RE_PER_BLK 64
#define QM 6
#define SRC_STRIDE 8 /* per-layer LLR stride from the 64QAM kernel */

static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}

/*
 * Layer demap: per-layer stride-8 LLRs -> codeword order, via vscatter.
 *
 *   tl0, tl1   [ceil(length/64)*64 * 8] int16, as emitted by inner_rx_llr64_lbest_hvx
 *   cw         [length * 2 * QM] int16, MUST BE IN VTCM
 *
 * Does not descramble -- call inner_rx_descramble_hvx() afterwards.
 */
void inner_rx_demap_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw)
{
  /* constant offset vector: O[k] = (k/8)*24 + (k%8)*2 */
  union {
    HVX_Vector v;
    uint16_t u[64];
  } off;
  /* constant predicate: keep lanes with k%8 < 6 */
  union {
    HVX_Vector v;
    int16_t h[64];
  } keep;
  for (int k = 0; k < 64; k++) {
    off.u[k] = (uint16_t)((k / 8) * 24 + (k % 8) * 2);
    keep.h[k] = ((k % 8) < QM) ? -1 : 0;
  }
  const HVX_VectorPred Q = Q6_Q_vcmp_gt_VhVh(Q6_V_vzero(), keep.v); /* true where keep == -1 */
  /* lane -> which RE of the 8 this vector covers: rei[k] = k / 8 */
  union {
    HVX_Vector v;
    int16_t h[64];
  } rei;
  for (int k = 0; k < 64; k++)
    rei.h[k] = (int16_t)(k / 8);

  const uint32_t range = length * 2u * QM * 2u - 1u; /* byte bound for the scatter */

  for (uint32_t b = 0; b < length; b += RE_PER_BLK) {
    /* REs actually present in this block. The final block is partial whenever
     * length % 64 != 0, which for PUSCH is EVERY symbol: 273 PRB gives 3276 data
     * REs (%64 = 12) and a DMRS symbol 1638 (%64 = 38).
     *
     * Without the mask below this loop scattered a full 64 REs regardless, so the
     * last block wrote up to 52 REs PAST the codeword. It is a VTCM overrun: in
     * the harness it landed on the adjacent scramble buffer, so the descramble
     * then corrupted the codeword from index 0 -- which is why the failure looked
     * like a demap that had gone wrong everywhere rather than only at the end. */
    const uint32_t rem = length - b;
    const int full = (rem >= RE_PER_BLK);
    const int16_t *s[2] = {tl0 + (size_t)b * SRC_STRIDE, tl1 + (size_t)b * SRC_STRIDE};
    for (int l = 0; l < 2; l++) {
      const uint32_t base_l = (uint32_t)(uintptr_t)cw + b * 24u + (uint32_t)l * 12u;
      for (int v = 0; v < 8; v++) {
        const uint32_t first = (uint32_t)v * 8u; /* first RE this vector covers */
        if (!full && first >= rem)
          break; /* wholly past the end */
        HVX_VectorPred Qv = Q;
        if (!full && (rem - first) < 8u) {
          /* partial vector: keep lanes whose RE index is still inside the block */
          Qv = Q6_Q_and_QQ(Q, Q6_Q_vcmp_gt_VhVh(Q6_Vh_vsplat_R((int)(rem - first)), rei.v));
        }
        Q6_vscatter_QRMVhV(Qv, base_l + first * 24u, range, off.v, vldu(s[l] + v * 64));
      }
    }
  }
}

/*
 * Descramble in codeword order: cw[k] *= scramble[k]. Contiguous, so this is a
 * plain elementwise multiply -- no permutation, and cheap enough that keeping it
 * separate from the scatter costs nothing.
 *
 * `n` is the codeword length in int16 (length * 2 * QM).
 */
void inner_rx_descramble_hvx(uint32_t n, int16_t *cw, const int16_t *scramble)
{
  uint32_t i = 0;
  for (; i + 64 <= n; i += 64) {
    const HVX_Vector a = vldu(cw + i);
    const HVX_Vector q = vldu(scramble + i);
    *(HVX_UVector *)(cw + i) = Q6_Vh_vmpyi_VhVh(a, q);
  }
  for (; i < n; i++)
    cw[i] = (int16_t)(cw[i] * scramble[i]);
}

/*
 * Descramble OUT OF PLACE: out[i] = cw[i] * scramble[i], with `cw` in VTCM and
 * `out` the shared DDR buffer.
 *
 * WHY THIS EXISTS. The staged codeword used to be descrambled in place in VTCM
 * and then memcpy'd to DDR. On hardware that memcpy cost 4486 us/slot -- 904 kB
 * at ~200 MB/s, and 66% of the entire slot -- while the HVX descramble touching
 * the same VTCM data cost 399 us. VTCM is built for vector access; a scalar
 * memcpy reading it is pathologically slow. Folding the copy into the descramble
 * removes both the scalar traffic and a whole pass: the vector store simply
 * targets DDR instead of VTCM.
 *
 * `out` need not be aligned (vstu), and cw/out must not overlap.
 */
void inner_rx_descramble_out_hvx(uint32_t n, const int16_t *cw, const int16_t *scramble, int16_t *out)
{
  uint32_t i = 0;
  for (; i + 64 <= n; i += 64) {
    const HVX_Vector a = vldu(cw + i);
    const HVX_Vector q = vldu(scramble + i);
    *(HVX_UVector *)(out + i) = Q6_Vh_vmpyi_VhVh(a, q);
  }
  for (; i < n; i++)
    out[i] = (int16_t)(cw[i] * scramble[i]);
}

/* Same VTCM -> DDR move with no descramble, for has_scramble == 0. Vector loads
 * for the same reason: scalar reads of VTCM are the thing being avoided. */
void inner_rx_copy_out_hvx(uint32_t n, const int16_t *cw, int16_t *out)
{
  uint32_t i = 0;
  for (; i + 64 <= n; i += 64)
    *(HVX_UVector *)(out + i) = vldu(cw + i);
  for (; i < n; i++)
    out[i] = cw[i];
}
