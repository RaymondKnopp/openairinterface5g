/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_stage1_hvx.c — HVX (Hexagon v73, 128-byte vectors) implementation of
 * stage 1 of the fused 2-layer inner RX: MRC compensation, Gram off-diagonals
 * and the n1-scaled per-layer magnitudes.
 *
 * Bit-exact with inner_rx_stage1_scalar() — and therefore with the production ARM
 * kernel nr_inner_rx_2layer_ml(), which is where the harness's golden comes from.
 *
 * One HVX vector = 128 B = 64 int16 = 32 complex REs, against NEON's 4 and AVX2's 8.
 *
 * ---------------------------------------------------------------------------
 * Lane semantics below were established by probing the hardware model under
 * hexagon-sim, not read off the manual. Do not "correct" them from memory:
 *
 *   Q6_Vh_vpack_VwVw_sat(Vu,Vv)  CONCATENATES: low half = Vv packed,
 *                                high half = Vu packed. NOT an interleave.
 *   Q6_Vh_vshuffe_VhVh(Vu,Vv)    out.h[2k]   = Vv.h[2k]
 *                                out.h[2k+1] = Vu.h[2k]
 *                                -> applied to two WORD vectors this is exactly
 *                                   the complex (re,im) interleave, taking the
 *                                   low 16 bits of each word.
 *   Q6_Vw_vdmpy_VhVh_sat(Vu,Vv)  word[i] = Vu.h[2i]*Vv.h[2i] + Vu.h[2i+1]*Vv.h[2i+1]
 *                                -> madd_epi16. Differs from x86 pmaddwd only in
 *                                   that it saturates; reachable only when both
 *                                   components are exactly -32768.
 * ---------------------------------------------------------------------------
 */

#include <stdint.h>
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#include "../inner_rx_stage1_scalar.h"

#define RE_PER_VEC 32 /* complex c16 per 128-byte HVX vector */

/* Rows of rxFext/chFext are buffer_length*4 bytes apart, and buffer_length is only
 * a multiple of 16 REs (64 B), so row starts are NOT guaranteed 128-B aligned
 * (e.g. buffer_length 3280 -> 13120 B = 102.5 vectors). Use unaligned loads. */
static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}
static inline void vstu(void *p, HVX_Vector v)
{
  *(HVX_UVector *)p = v;
}

/* (lo=r, hi=i) -> (lo=-i, hi=r) : the swap+conjugate needed for Im{conj(a)*b}.
 * 4 cheap ops, no constants. Verified by probe: (10,-500) -> (500,10). */
static inline HVX_Vector swapconj(HVX_Vector a)
{
  const HVX_Vector hi = Q6_Vw_vasl_VwR(a, 16); /* (0, a.r) */
  const HVX_Vector lo = Q6_Vuw_vlsr_VuwR(a, 16); /* (a.i, 0) -- logical, hi becomes 0 */
  const HVX_Vector ng = Q6_Vh_vsub_VhVh(Q6_V_vzero(), lo); /* (-a.i, 0) */
  return Q6_V_vor_VV(hi, ng);
}

/* clamp a word vector into int16 range, mirroring packs_epi32 */
static inline HVX_Vector sat16w(HVX_Vector w, HVX_Vector mx, HVX_Vector mn)
{
  return Q6_Vw_vmax_VwVw(Q6_Vw_vmin_VwVw(w, mx), mn);
}

/* two word vectors -> one interleaved complex halfword vector, saturating */
static inline HVX_Vector packc(HVX_Vector re, HVX_Vector im, HVX_Vector mx, HVX_Vector mn)
{
  return Q6_Vh_vshuffe_VhVh(sat16w(im, mx, mn), sat16w(re, mx, mn));
}

/* ===========================================================================
 * Slot-invariant / per-symbol split.
 *
 * With chest_time == 1 the channel estimates are extracted at a FIXED
 * dmrs_symbol offset for every symbol in the slot, so chFext is identical across
 * all PUSCH symbols. Therefore rho01, rho10, mag0, mag1 -- functions of chFext
 * alone -- are slot-invariant, and so is swapconj(chFext). Only rxC0/rxC1 depend
 * on the received samples.
 *
 * That moves 6 of the 10 vdmpy per inner iteration (rho 4, mag 2) out of the
 * per-symbol loop, and lets the per-symbol pass load a precomputed
 * swap-conjugated channel instead of rebuilding it (8 ops per inner iteration).
 *
 * MUST be gated on chest_time == 1 by the caller: with chest_time == 0 the DMRS
 * symbol varies per data symbol and the invariance does not hold.
 * =========================================================================== */

/* Once per slot. scFext (optional, [2][nb_rx_ant][buffer_length]) receives
 * swapconj(chFext) for the per-symbol pass; pass NULL to skip. */
/* Single-layer QPSK LLR: the LLR is just the compensated symbol scaled down, so this is a
 * shift and a store with no repacking -- the output is two int16 per RE, exactly the input
 * layout. Reference: nr_qpsk_llr() in nr_phy_common.c, llr = rxF >> 4.
 *
 * Deliberately first: it is the one modulation whose kernel cannot be wrong, so it exercises
 * the dispatch, the buffers and the descramble fold without also testing a shuffle. 16/64/
 * 256QAM emit 4/6/8 int16 per RE and need a word-granularity interleave, which per this
 * project's own README must be checked under hexagon-sim rather than argued about. */
void inner_rx_llr_qpsk_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0, int16_t *llr)
{
  const uint32_t nvec = length / RE_PER_VEC;
  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    vstu(&llr[2u * base], Q6_Vh_vasr_VhR(vldu(&rxC0[base]), 4));
  }
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    llr[2u * i + 0] = (int16_t)(rxC0[i].r >> 4);
    llr[2u * i + 1] = (int16_t)(rxC0[i].i >> 4);
  }
}

/* Single-layer 16QAM / 256QAM LLR.
 *
 * All three higher orders are the same recursion on the compensated symbol:
 *   t0 = rxC0
 *   t1 = maga - |t0|      (saturating sub; |.| is the x86 "protected" abs)
 *   t2 = magb - |t1|
 *   t3 = magc - |t2|
 * and emit the first qm/2 of them as words (one word = one RE's r,i pair), interleaved
 * per RE. 16QAM emits t0,t1; 64QAM t0,t1,t2; 256QAM t0,t1,t2,t3.
 *
 * protected_abs256() in tools_defs.h clamps -32768 to -32767 before abs, so its result for
 * -32768 is +32767 -- which is precisely what Q6_Vh_vabs_Vh_sat() returns, and it agrees on
 * every other input too. No open-coded helper is needed; the saturating Q6 abs IS the x86
 * protected abs. (Plain Q6_Vh_vabs_Vh would differ only at -32768.)
 *
 * The interleave is a word-granularity shuffle. Q6_W_vshuff_VVR(Vu, Vv, -4) interleaves at
 * 4-byte granularity with Vv supplying the even output lane; chaining a second shuffle at
 * -8 (doubleword) merges two such pairs into the 4-way pattern 256QAM needs. Both operand
 * orders were checked under hexagon-sim against the CPU golden rather than reasoned about.
 *
 * 64QAM is NOT here: 3 words per RE is not a power of two, so it is not reachable by
 * chained 2-way shuffles and needs its own treatment. */
static inline HVX_Vector llr_next(HVX_Vector prev, HVX_Vector mag)
{
  return Q6_Vh_vsub_VhVh_sat(mag, Q6_Vh_vabs_Vh_sat(prev));
}

void inner_rx_llr_16qam_1layer_hvx(uint32_t length,
                                   const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga,
                                   int16_t *llr)
{
  const uint32_t nvec = length / RE_PER_VEC;
  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    const HVX_Vector t0 = vldu(&rxC0[base]);
    const HVX_Vector t1 = llr_next(t0, vldu(&maga[base]));
    const HVX_VectorPair p = Q6_W_vshuff_VVR(t1, t0, -4);
    vstu(&llr[4u * base + 0], Q6_V_lo_W(p));
    vstu(&llr[4u * base + 64], Q6_V_hi_W(p));
  }
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    const int16_t r = rxC0[i].r, im = rxC0[i].i;
    llr[4u * i + 0] = r;
    llr[4u * i + 1] = im;
    llr[4u * i + 2] = inner_rx_subs16(maga[i].r, inner_rx_abs16(r));
    llr[4u * i + 3] = inner_rx_subs16(maga[i].i, inner_rx_abs16(im));
  }
}

/* Single-layer 64QAM LLR: 6 int16 per RE, i.e. THREE words. Not a power of two, so unlike
 * 16/256QAM it is not reachable by chaining 2-way shuffles -- a word-granularity 3-way
 * interleave is not a radix-2 permutation. Same situation inner_rx_demap_hvx faced, and the
 * same answer: Q6_vscatter with the index map as a parameter.
 *
 * The three planes share ONE offset vector. For source lane j (RE j/2, component j%2) of
 * plane m the destination halfword is 6*(b + j/2) + 2*m + (j%2), so m only displaces the
 * BASE by 2*2*m bytes -- the offsets themselves are independent of m. Three scatters, one
 * offset vector, no per-plane index arithmetic.
 *
 * VTCM: Q6_vscatter* only works on VTCM, so `llr` MUST point into it or the stores are
 * silently dropped. This matches how the codeword is already staged for the 2-layer path.
 *
 * The tail is masked rather than run scalar, because length % 32 != 0 on EVERY PUSCH symbol
 * (3276 REs -> 12 left over). Scattering a full vector there would write up to 20 REs past
 * the codeword -- the exact VTCM overrun documented in inner_rx_demap_hvx. */
void inner_rx_llr_64qam_1layer_hvx(uint32_t length,
                                   const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga,
                                   const INNER_RX_C16 *magb,
                                   int16_t *llr)
{
  union {
    HVX_Vector v;
    int16_t h[64];
  } off, rei;
  for (int j = 0; j < 64; j++) {
    off.h[j] = (int16_t)(2 * (6 * (j / 2) + (j % 2))); /* byte offset, plane 0 */
    rei.h[j] = (int16_t)(j / 2); /* RE index within the vector, for the tail mask */
  }
  const uint32_t range = length * 6u * 2u - 1u; /* byte bound for the scatter */
  const HVX_Vector VZ = Q6_V_vzero();
  const HVX_VectorPred QALL = Q6_Q_vcmp_eq_VhVh(VZ, VZ);

  for (uint32_t b = 0; b < length; b += RE_PER_VEC) {
    const uint32_t rem = length - b;
    const HVX_Vector t0 = vldu(&rxC0[b]);
    const HVX_Vector t1 = llr_next(t0, vldu(&maga[b]));
    const HVX_Vector t2 = llr_next(t1, vldu(&magb[b]));
    const HVX_Vector src[3] = {t0, t1, t2};
    HVX_VectorPred Q = QALL;
    if (rem < RE_PER_VEC)
      Q = Q6_Q_vcmp_gt_VhVh(Q6_Vh_vsplat_R((int)rem), rei.v);
    const uint32_t base = (uint32_t)(uintptr_t)llr + b * 12u;
    for (int m = 0; m < 3; m++)
      Q6_vscatter_QRMVhV(Q, base + (uint32_t)m * 4u, range, off.v, src[m]);
  }
}

void inner_rx_llr_256qam_1layer_hvx(uint32_t length,
                                    const INNER_RX_C16 *rxC0,
                                    const INNER_RX_C16 *maga,
                                    const INNER_RX_C16 *magb,
                                    const INNER_RX_C16 *magc,
                                    int16_t *llr)
{
  const uint32_t nvec = length / RE_PER_VEC;
  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    const HVX_Vector t0 = vldu(&rxC0[base]);
    const HVX_Vector t1 = llr_next(t0, vldu(&maga[base]));
    const HVX_Vector t2 = llr_next(t1, vldu(&magb[base]));
    const HVX_Vector t3 = llr_next(t2, vldu(&magc[base]));
    /* (t0,t1) and (t2,t3) interleaved by word, then those two merged by doubleword:
     * t0[k],t1[k],t2[k],t3[k] consecutive for each RE k. */
    const HVX_VectorPair A = Q6_W_vshuff_VVR(t1, t0, -4);
    const HVX_VectorPair B = Q6_W_vshuff_VVR(t3, t2, -4);
    const HVX_VectorPair C = Q6_W_vshuff_VVR(Q6_V_lo_W(B), Q6_V_lo_W(A), -8);
    const HVX_VectorPair D = Q6_W_vshuff_VVR(Q6_V_hi_W(B), Q6_V_hi_W(A), -8);
    vstu(&llr[8u * base + 0], Q6_V_lo_W(C));
    vstu(&llr[8u * base + 64], Q6_V_hi_W(C));
    vstu(&llr[8u * base + 128], Q6_V_lo_W(D));
    vstu(&llr[8u * base + 192], Q6_V_hi_W(D));
  }
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    const int16_t v0[2] = {rxC0[i].r, rxC0[i].i};
    const int16_t ma[2] = {maga[i].r, maga[i].i};
    const int16_t mb[2] = {magb[i].r, magb[i].i};
    const int16_t mc[2] = {magc[i].r, magc[i].i};
    for (int c = 0; c < 2; c++) {
      const int16_t a1 = inner_rx_subs16(ma[c], inner_rx_abs16(v0[c]));
      const int16_t a2 = inner_rx_subs16(mb[c], inner_rx_abs16(a1));
      const int16_t a3 = inner_rx_subs16(mc[c], inner_rx_abs16(a2));
      llr[8u * i + 0 + c] = v0[c];
      llr[8u * i + 2 + c] = a1;
      llr[8u * i + 4 + c] = a2;
      llr[8u * i + 6 + c] = a3;
    }
  }
}

/* ---- single layer -------------------------------------------------------------------
 *
 * Same arithmetic as the 2-layer pair, with layer 1 and every cross term deleted: with one
 * layer there is no interferer, so no rho at all, and the LLR downstream is the classic
 * threshold demap rather than a candidate search.
 *
 * Kept split slot/symbol like the 2-layer path, and NOT fused the way the ARM reference
 * (nr_inner_rx_1layer) is.  ARM recomputes |h|^2 per tile per symbol because it must; this
 * interface requires chest_time == 1 and is handed ONE symbol's worth of chFext for the
 * whole slot, so the magnitudes are genuinely slot-invariant and are computed once for all
 * nsym symbols.  Roughly half of ARM's compensation cost is that smadd, so hoisting 11 of
 * 12 symbols out of the inner loop is a saving the ARM version cannot take.
 *
 * maga/magb/magc follow the modulation: QPSK needs none, 16QAM only maga, 64QAM maga+magb,
 * 256QAM all three.  Pass NULL for the ones the mod_order does not use.  Scaling is applied
 * PER ANTENNA before accumulation, matching the 2-layer kernel, so the saturation behaviour
 * is identical -- mag wraps, it does not saturate. */
void inner_rx_stage1_slot_1layer_hvx(uint32_t length,
                                     uint32_t buffer_length,
                                     int nb_rx_ant,
                                     const INNER_RX_C16 *chFext,
                                     int mod_order,
                                     int output_shift,
                                     INNER_RX_C16 *maga,
                                     INNER_RX_C16 *magb,
                                     INNER_RX_C16 *magc,
                                     INNER_RX_C16 *scFext)
{
  const HVX_Vector VMX = Q6_V_vsplat_R(32767);
  const HVX_Vector VMN = Q6_V_vsplat_R((uint32_t)(-32768));
  const HVX_Vector VZERO = Q6_V_vzero();
  const HVX_Vector VAMPA = Q6_Vh_vsplat_R((uint32_t)(uint16_t)inner_rx_qam_ampa(mod_order));
  const HVX_Vector VAMPB = Q6_Vh_vsplat_R((uint32_t)(uint16_t)inner_rx_qam_ampb(mod_order));
  const HVX_Vector VAMPC = Q6_Vh_vsplat_R((uint32_t)(uint16_t)inner_rx_qam_ampc(mod_order));
  const int do_a = (mod_order > 2) && maga;
  const int do_b = (mod_order >= 6) && magb;
  const int do_c = (mod_order == 8) && magc;
  const uint32_t nvec = length / RE_PER_VEC;

  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    HVX_Vector a_a = VZERO, a_b = VZERO, a_c = VZERO;

    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const size_t o0 = (size_t)aarx * buffer_length + base; /* nb_layer == 1 */
      const HVX_Vector Vc0 = vldu(&chFext[o0]);
      if (scFext)
        vstu(&scFext[o0], swapconj(Vc0));
      if (!do_a)
        continue; /* QPSK: no magnitude term at all */

      /* |h|^2 per RE, duplicated across the c16 pair, then scaled per threshold */
      const HVX_Vector s0 = sat16w(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc0, Vc0), output_shift), VMX, VMN);
      const HVX_Vector sq = Q6_Vh_vshuffe_VhVh(s0, s0);
      const HVX_Vector ma = Q6_Vh_vmpy_VhVh_s1_rnd_sat(sq, VAMPA);
      const HVX_Vector mb = do_b ? Q6_Vh_vmpy_VhVh_s1_rnd_sat(sq, VAMPB) : VZERO;
      const HVX_Vector mc = do_c ? Q6_Vh_vmpy_VhVh_s1_rnd_sat(sq, VAMPC) : VZERO;
      if (aarx == 0) {
        a_a = ma;
        a_b = mb;
        a_c = mc;
      } else { /* mag WRAPS, as in the 2-layer kernel */
        a_a = Q6_Vh_vadd_VhVh(a_a, ma);
        a_b = Q6_Vh_vadd_VhVh(a_b, mb);
        a_c = Q6_Vh_vadd_VhVh(a_c, mc);
      }
    }
    if (do_a)
      vstu(&maga[base], a_a);
    if (do_b)
      vstu(&magb[base], a_b);
    if (do_c)
      vstu(&magc[base], a_c);
  }

  /* scalar tail */
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    /* int16 wrapping accumulation, to match Q6_Vh_vadd_VhVh in the body above */
    int16_t aa = 0, bb = 0, cc = 0;
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const INNER_RX_C16 c0 = chFext[(size_t)aarx * buffer_length + i];
      if (scFext) {
        INNER_RX_C16 sc;
        sc.r = c0.i;
        sc.i = (int16_t)-c0.r;
        scFext[(size_t)aarx * buffer_length + i] = sc;
      }
      if (!do_a)
        continue;
      const int16_t sq = inner_rx_sat16(((int32_t)c0.r * c0.r + (int32_t)c0.i * c0.i) >> output_shift);
      aa = inner_rx_addw(aa, inner_rx_mulhrs(sq, inner_rx_qam_ampa(mod_order)));
      if (do_b)
        bb = inner_rx_addw(bb, inner_rx_mulhrs(sq, inner_rx_qam_ampb(mod_order)));
      if (do_c)
        cc = inner_rx_addw(cc, inner_rx_mulhrs(sq, inner_rx_qam_ampc(mod_order)));
    }
    if (do_a) {
      maga[i].r = maga[i].i = aa;
    }
    if (do_b) {
      magb[i].r = magb[i].i = bb;
    }
    if (do_c) {
      magc[i].r = magc[i].i = cc;
    }
  }
}

/* Per-symbol MRC for one layer: rxC0 = sum_aarx conj(h_aarx) * y_aarx, accumulated with a
 * WRAPPING add exactly as the 2-layer kernel does. scFext, when supplied, is the swapconj
 * the slot pass already stored, so the per-symbol pass does not rebuild it. */
void inner_rx_stage1_sym_1layer_hvx(uint32_t length,
                                    uint32_t buffer_length,
                                    int nb_rx_ant,
                                    const INNER_RX_C16 *rxFext,
                                    const INNER_RX_C16 *chFext,
                                    const INNER_RX_C16 *scFext,
                                    int output_shift,
                                    INNER_RX_C16 *rxC0)
{
  const HVX_Vector VMX = Q6_V_vsplat_R(32767);
  const HVX_Vector VMN = Q6_V_vsplat_R((uint32_t)(-32768));
  const HVX_Vector VZERO = Q6_V_vzero();
  const uint32_t nvec = length / RE_PER_VEC;

  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    HVX_Vector a_rxC0 = VZERO;

    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const size_t o0 = (size_t)aarx * buffer_length + base; /* nb_layer == 1 */
      const HVX_Vector Vy = vldu(&rxFext[(size_t)aarx * buffer_length + base]);
      const HVX_Vector Vc0 = vldu(&chFext[o0]);
      const HVX_Vector sc0 = scFext ? vldu(&scFext[o0]) : swapconj(Vc0);
      const HVX_Vector t0 = packc(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc0, Vy), output_shift),
                                  Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(sc0, Vy), output_shift),
                                  VMX, VMN);
      a_rxC0 = (aarx == 0) ? t0 : Q6_Vh_vadd_VhVh(a_rxC0, t0); /* rxC WRAPS */
    }
    vstu(&rxC0[base], a_rxC0);
  }

  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const INNER_RX_C16 y = rxFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 c0 = chFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 t0 = inner_rx_cmc(c0, y, output_shift);
      if (aarx == 0) {
        rxC0[i] = t0;
      } else {
        rxC0[i].r = inner_rx_addw(rxC0[i].r, t0.r);
        rxC0[i].i = inner_rx_addw(rxC0[i].i, t0.i);
      }
    }
  }
}

void inner_rx_stage1_slot_inv_hvx(uint32_t length,
                                  uint32_t buffer_length,
                                  int nb_rx_ant,
                                  const INNER_RX_C16 *chFext,
                                  int mod_order,
                                  int output_shift,
                                  INNER_RX_C16 *mag0,
                                  INNER_RX_C16 *mag1,
                                  INNER_RX_C16 *rho01,
                                  INNER_RX_C16 *rho10,
                                  INNER_RX_C16 *scFext)
{
  const int16_t ampa = inner_rx_qam_ampa(mod_order);
  const HVX_Vector VMX = Q6_V_vsplat_R(32767);
  const HVX_Vector VMN = Q6_V_vsplat_R((uint32_t)(-32768));
  const HVX_Vector VAMPA = Q6_Vh_vsplat_R((uint32_t)(uint16_t)ampa);
  const HVX_Vector VZERO = Q6_V_vzero();
  const int do_mag = (mod_order > 2);
  const uint32_t nvec = length / RE_PER_VEC;

  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    HVX_Vector a_rho01 = VZERO, a_rho10 = VZERO, a_mag0 = VZERO, a_mag1 = VZERO;

    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const size_t o0 = ((size_t)0 * nb_rx_ant + aarx) * buffer_length + base;
      const size_t o1 = ((size_t)1 * nb_rx_ant + aarx) * buffer_length + base;
      const HVX_Vector Vc0 = vldu(&chFext[o0]);
      const HVX_Vector Vc1 = vldu(&chFext[o1]);
      const HVX_Vector sc0 = swapconj(Vc0);
      const HVX_Vector sc1 = swapconj(Vc1);
      if (scFext) {
        vstu(&scFext[o0], sc0);
        vstu(&scFext[o1], sc1);
      }

      const HVX_Vector r01 = packc(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc0, Vc1), output_shift),
                                   Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(sc0, Vc1), output_shift),
                                   VMX, VMN);
      const HVX_Vector r10 = packc(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc1, Vc0), output_shift),
                                   Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(sc1, Vc0), output_shift),
                                   VMX, VMN);
      HVX_Vector m0 = VZERO, m1 = VZERO;
      if (do_mag) {
        const HVX_Vector s0 = sat16w(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc0, Vc0), output_shift), VMX, VMN);
        const HVX_Vector s1 = sat16w(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc1, Vc1), output_shift), VMX, VMN);
        m0 = Q6_Vh_vmpy_VhVh_s1_rnd_sat(Q6_Vh_vshuffe_VhVh(s0, s0), VAMPA);
        m1 = Q6_Vh_vmpy_VhVh_s1_rnd_sat(Q6_Vh_vshuffe_VhVh(s1, s1), VAMPA);
      }

      if (aarx == 0) {
        a_rho01 = r01;
        a_rho10 = r10;
        a_mag0 = m0;
        a_mag1 = m1;
      } else {
        a_rho01 = Q6_Vh_vadd_VhVh_sat(a_rho01, r01); /* rho SATURATES */
        a_rho10 = Q6_Vh_vadd_VhVh_sat(a_rho10, r10);
        a_mag0 = Q6_Vh_vadd_VhVh(a_mag0, m0); /* mag WRAPS */
        a_mag1 = Q6_Vh_vadd_VhVh(a_mag1, m1);
      }
    }
    vstu(&mag0[base], a_mag0);
    vstu(&mag1[base], a_mag1);
    vstu(&rho01[base], a_rho01);
    vstu(&rho10[base], a_rho10);
  }

  /* scalar tail */
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const size_t o0 = ((size_t)0 * nb_rx_ant + aarx) * buffer_length + i;
      const size_t o1 = ((size_t)1 * nb_rx_ant + aarx) * buffer_length + i;
      const INNER_RX_C16 c0 = chFext[o0], c1 = chFext[o1];
      if (scFext) {
        INNER_RX_C16 s;
        s.r = (int16_t)-c0.i; s.i = c0.r; scFext[o0] = s;
        s.r = (int16_t)-c1.i; s.i = c1.r; scFext[o1] = s;
      }
      const INNER_RX_C16 r01 = inner_rx_cmc(c0, c1, output_shift);
      const INNER_RX_C16 r10 = inner_rx_cmc(c1, c0, output_shift);
      int16_t m0 = 0, m1 = 0;
      if (do_mag) {
        const int32_t s0 = ((int32_t)c0.r * c0.r + (int32_t)c0.i * c0.i) >> output_shift;
        const int32_t s1 = ((int32_t)c1.r * c1.r + (int32_t)c1.i * c1.i) >> output_shift;
        m0 = inner_rx_mulhrs(inner_rx_sat16(s0), ampa);
        m1 = inner_rx_mulhrs(inner_rx_sat16(s1), ampa);
      }
      if (aarx == 0) {
        rho01[i] = r01; rho10[i] = r10;
        mag0[i].r = mag0[i].i = m0;
        mag1[i].r = mag1[i].i = m1;
      } else {
        rho01[i].r = inner_rx_adds(rho01[i].r, r01.r);
        rho01[i].i = inner_rx_adds(rho01[i].i, r01.i);
        rho10[i].r = inner_rx_adds(rho10[i].r, r10.r);
        rho10[i].i = inner_rx_adds(rho10[i].i, r10.i);
        mag0[i].r = mag0[i].i = inner_rx_addw(mag0[i].r, m0);
        mag1[i].r = mag1[i].i = inner_rx_addw(mag1[i].r, m1);
      }
    }
  }
}

/* Per symbol: MRC only. scFext may be NULL, in which case swapconj is rebuilt. */
void inner_rx_stage1_sym_hvx(uint32_t length,
                             uint32_t buffer_length,
                             int nb_rx_ant,
                             const INNER_RX_C16 *rxFext,
                             const INNER_RX_C16 *chFext,
                             const INNER_RX_C16 *scFext,
                             int output_shift,
                             INNER_RX_C16 *rxC0,
                             INNER_RX_C16 *rxC1)
{
  const HVX_Vector VMX = Q6_V_vsplat_R(32767);
  const HVX_Vector VMN = Q6_V_vsplat_R((uint32_t)(-32768));
  const HVX_Vector VZERO = Q6_V_vzero();
  const uint32_t nvec = length / RE_PER_VEC;

  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    HVX_Vector a_rxC0 = VZERO, a_rxC1 = VZERO;

    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const size_t o0 = ((size_t)0 * nb_rx_ant + aarx) * buffer_length + base;
      const size_t o1 = ((size_t)1 * nb_rx_ant + aarx) * buffer_length + base;
      const HVX_Vector Vy = vldu(&rxFext[(size_t)aarx * buffer_length + base]);
      const HVX_Vector Vc0 = vldu(&chFext[o0]);
      const HVX_Vector Vc1 = vldu(&chFext[o1]);
      const HVX_Vector sc0 = scFext ? vldu(&scFext[o0]) : swapconj(Vc0);
      const HVX_Vector sc1 = scFext ? vldu(&scFext[o1]) : swapconj(Vc1);

      const HVX_Vector t0 = packc(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc0, Vy), output_shift),
                                  Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(sc0, Vy), output_shift),
                                  VMX, VMN);
      const HVX_Vector t1 = packc(Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(Vc1, Vy), output_shift),
                                  Q6_Vw_vasr_VwR(Q6_Vw_vdmpy_VhVh_sat(sc1, Vy), output_shift),
                                  VMX, VMN);
      if (aarx == 0) {
        a_rxC0 = t0;
        a_rxC1 = t1;
      } else { /* rxC WRAPS */
        a_rxC0 = Q6_Vh_vadd_VhVh(a_rxC0, t0);
        a_rxC1 = Q6_Vh_vadd_VhVh(a_rxC1, t1);
      }
    }
    vstu(&rxC0[base], a_rxC0);
    vstu(&rxC1[base], a_rxC1);
  }

  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const INNER_RX_C16 y = rxFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 c0 = chFext[((size_t)0 * nb_rx_ant + aarx) * buffer_length + i];
      const INNER_RX_C16 c1 = chFext[((size_t)1 * nb_rx_ant + aarx) * buffer_length + i];
      const INNER_RX_C16 t0 = inner_rx_cmc(c0, y, output_shift);
      const INNER_RX_C16 t1 = inner_rx_cmc(c1, y, output_shift);
      if (aarx == 0) {
        rxC0[i] = t0;
        rxC1[i] = t1;
      } else {
        rxC0[i].r = inner_rx_addw(rxC0[i].r, t0.r);
        rxC0[i].i = inner_rx_addw(rxC0[i].i, t0.i);
        rxC1[i].r = inner_rx_addw(rxC1[i].r, t1.r);
        rxC1[i].i = inner_rx_addw(rxC1[i].i, t1.i);
      }
    }
  }
}

/* Combined wrapper -- same signature and result as the scalar model, so the
 * harness's memcmp oracle still applies unchanged. */
void inner_rx_stage1_hvx(uint32_t length,
                         uint32_t buffer_length,
                         int nb_rx_ant,
                         const INNER_RX_C16 *rxFext,
                         const INNER_RX_C16 *chFext,
                         int mod_order,
                         int output_shift,
                         INNER_RX_C16 *rxC0,
                         INNER_RX_C16 *rxC1,
                         INNER_RX_C16 *mag0,
                         INNER_RX_C16 *mag1,
                         INNER_RX_C16 *rho01,
                         INNER_RX_C16 *rho10)
{
  /* Deliberately routed through the split pair so the harness's memcmp oracle
   * validates the code that actually runs per slot. Passing scFext = NULL means
   * the per-symbol pass rebuilds swapconj; the slot-level caller should supply a
   * buffer instead (see inner_rx_stage1_sym_hvx). */
  inner_rx_stage1_slot_inv_hvx(length, buffer_length, nb_rx_ant, chFext, mod_order, output_shift,
                               mag0, mag1, rho01, rho10, NULL);
  inner_rx_stage1_sym_hvx(length, buffer_length, nb_rx_ant, rxFext, chFext, NULL, output_shift, rxC0, rxC1);
}
