/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_llr64_hvx.c — HVX port of nr_qam64_llr_2layer_lbest_q15_simd, pattern 0
 * (the 3x3 candidate grid: the full-BLER pattern and the default).
 *
 * Scope, per the design note: full-ML is not ported (we run L-best). Patterns 1/2
 * are not ported either — they are the only consumers of dirImask/dirQmask, so
 * omitting them also removes any need to turn a float compare into a mask.
 *
 * 64 REs per iteration: one HVX vector holds 64 int16 after deinterleaving, so a
 * block consumes two c16 vectors per input stream.
 *
 * ---------------------------------------------------------------------------
 * The seed. The ARM kernel divides (num/det) then rounds to the nearest odd
 * level. HVX has no divide — but it has everything else, and the division is
 * removable: the level is a staircase whose breakpoints are at even integers, so
 *
 *     est > T   <=>   |num|*sqrt42 > T*det        (det >= 1, guarded)
 *
 * which is a comparison against multiples of det. det and num are computed in
 * float with exactly the ops the ARM kernel uses (mul/sub/add), so they are
 * bit-identical; only the divide+round is replaced. Measured 100.0000% identical
 * level selection vs the ARM float seed at output_shift 4/6/8/10/12.
 *
 * (256QAM is different and does need a reciprocal — its graded-MSB fallback
 * consumes the SOFT estimate. See section 5a of the design note.)
 * ---------------------------------------------------------------------------
 *
 * Lane-order facts below were probed under hexagon-sim, not read from the manual:
 *   Q6_W_vdeal_VVR(B, A, -2)   -> v0 = 64 re in order, v1 = 64 im. The c16
 *                                 deinterleave, one instruction.
 *   Q6_Ww_vsxt_Vh(v)           -> DEALS even/odd lanes into v0/v1 (not lo/hi).
 *   Q6_Vh_vshuffe_VhVh(o, e)   -> re-interleaves two word vectors by taking the
 *                                 low 16 bits of each: the inverse of vsxt.
 *   mulhi_epi16                -> Q6_Ww_vmpy_VhVh then Q6_Vh_vshuffo_VhVh.
 */

#include <stdint.h>
#include <string.h>
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#include "../inner_rx_stage1_scalar.h"

#include "../inc/inner_rx_llr_scratch.h"

#define RE_PER_BLK 64 /* int16 lanes per HVX vector */

/* Working set held in caller-provided memory rather than on the stack; see
 * inc/inner_rx_llr_scratch.h for why (16 kB FastRPC thread stack vs a 15,616 B
 * frame). Kept as ARRAY MEMBERS, not pointers, so sizeof() inside the kernel
 * still measures the array -- the padding memsets below rely on that. */
typedef struct {
  INNER_RX_C16 pz1[RE_PER_BLK], pz2[RE_PER_BLK], pc0[RE_PER_BLK], pc1[RE_PER_BLK], pr[RE_PER_BLK];
  int16_t tmpout[RE_PER_BLK * 8];
  HVX_Vector bI[3][3], bQ[3][3];
  HVX_Vector met[3][3];
} llr64_scratch_t;

/* ONE instance, file-static. The kernel is called from a single worker thread and
 * one call at a time, so there is nothing to share. A static keeps the calling
 * convention unchanged -- no scratch argument to thread through the skel, the
 * plumbing, and the simulator harness. */
/* SINGLE-CALLER scratch -- this kernel is NOT re-entrant.
 *
 * inner_rx spreads its symbol loop over four HVX contexts, and that is gated to 1 layer
 * precisely because of this buffer: four workers through here corrupted ~57%% of the
 * 2-layer codeword. See irx_run_symbols() in inner_rx_hexagon_imp.c.
 *
 * Making it __thread is NOT the fix, and was tried: it cut the corruption to 0.42%% but
 * made the SERIAL case worse (0.02%% -> 0.42%%), because worker 0 is the dispatching FastRPC
 * thread rather than a qurt_thread we created, and TLS is not reliable there. Whoever makes
 * this re-entrant should pass per-worker scratch in as a parameter instead. */
static llr64_scratch_t g_llr64_sc __attribute__((aligned(INNER_RX_LLR_ALIGN)));
_Static_assert(sizeof(llr64_scratch_t) <= INNER_RX_LLR64_SCRATCH_BYTES,
               "INNER_RX_LLR64_SCRATCH_BYTES too small");

/* constants, from nr_compute_llr.c */
#define Q_SQRT42_Q12 26545 /* round(sqrt(42) * 2^12); same value serves /4 in Q14 */
#define Q_PP1_OVER32_Q16 3318
#define SENT_I16 (-32768)
#define LLR_SAT 8192
#define C13 1264
#define CE 158
#define CX 195
#define FLOORM (-32000)

static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}

/* ---- small op shims ---- */
/* Q6_Vw_vmpyi_VwRh applies the scalar register's LOW halfword to EVEN lanes and
 * its HIGH halfword to ODD lanes. Passing a bare 16-bit constant therefore
 * multiplies every odd lane by zero -- caught by probe, not by inspection. */
static inline uint32_t dup16(int16_t x)
{
  const uint32_t u = (uint32_t)(uint16_t)x;
  return u | (u << 16);
}
static inline HVX_Vector vsplath(int16_t x)
{
  return Q6_Vh_vsplat_R((uint32_t)(uint16_t)x);
}
static inline HVX_Vector mullo(HVX_Vector a, HVX_Vector b)
{
  return Q6_Vh_vmpyi_VhVh(a, b);
}
static inline HVX_Vector mulhi(HVX_Vector a, HVX_Vector b)
{
  const HVX_VectorPair p = Q6_Ww_vmpy_VhVh(a, b);
  return Q6_Vh_vshuffo_VhVh(Q6_V_hi_W(p), Q6_V_lo_W(p));
}
/* saturating int32 pair -> int16, order preserved (inverse of vsxt) */
static inline HVX_Vector packs32(HVX_Vector even_w, HVX_Vector odd_w)
{
  const HVX_Vector MX = Q6_V_vsplat_R(32767), MN = Q6_V_vsplat_R((uint32_t)(-32768));
  const HVX_Vector e = Q6_Vw_vmax_VwVw(Q6_Vw_vmin_VwVw(even_w, MX), MN);
  const HVX_Vector o = Q6_Vw_vmax_VwVw(Q6_Vw_vmin_VwVw(odd_w, MX), MN);
  return Q6_Vh_vshuffe_VhVh(o, e);
}

/*
 * x86 abs_epi16(-32768) WRAPS to -32768; Q6_Vh_vabs_Vh_sat SATURATES to +32767.
 * Use a non-saturating negate to match the reference. Latent here -- the vectors
 * this kernel was validated on never reach -32768 -- but it is a real divergence,
 * and it DID bite in the 256QAM kernel where degenerate magnitudes make the
 * intermediates large enough.
 */
static inline HVX_Vector abs_x86(HVX_Vector x)
{
  const HVX_Vector z = Q6_V_vzero();
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(z, x), Q6_Vh_vsub_VhVh(z, x), x);
}

/* nrlbw_level: signed nearest-odd level of `num` in units of `thunit`,
 * magnitude 1/3/5/7 from |num| vs 2t/4t/6t. */
static inline HVX_Vector lvl16(HVX_Vector num, HVX_Vector thunit)
{
  const HVX_Vector z = Q6_V_vzero(), one = vsplath(1);
  const HVX_Vector a = abs_x86(num);
  const HVX_Vector t2 = Q6_Vh_vasl_VhR(thunit, 1);
  const HVX_Vector t4 = Q6_Vh_vasl_VhR(thunit, 2);
  const HVX_Vector t6 = Q6_Vh_vadd_VhVh_sat(t2, t4);
  const HVX_Vector g2 = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(a, t2), one, z);
  const HVX_Vector g4 = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(a, t4), one, z);
  const HVX_Vector g6 = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(a, t6), one, z);
  const HVX_Vector sum = Q6_Vh_vadd_VhVh_sat(Q6_Vh_vadd_VhVh_sat(g2, g4), g6);
  const HVX_Vector mag = Q6_Vh_vadd_VhVh_sat(one, Q6_Vh_vasl_VhR(sum, 1));
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(z, num), Q6_Vh_vsub_VhVh(z, mag), mag);
}

/* z * sqrt42 / 32, matching nrlbw_z42d32: (widen(z)*Q_SQRT42_Q12) >> 17 */
static inline HVX_Vector z42d32(HVX_Vector z16)
{
  const HVX_VectorPair w = Q6_Ww_vsxt_Vh(z16);
  const HVX_Vector e = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(Q6_V_lo_W(w), dup16(Q_SQRT42_Q12)), 17);
  const HVX_Vector o = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(Q6_V_hi_W(w), dup16(Q_SQRT42_Q12)), 17);
  return packs32(e, o);
}

/*
 * 8-way interleave of 8 vectors: out[j*8 + p] = r[p] lane j, j = 0..63.
 * 12 vshuff + 8 vector stores, replacing 384 scalar stores per block.
 * vshuff(B, A, stride) interleaves groups of |stride|/2 halfwords (probed).
 * Verified exact (512/512) against a scalar transpose under hexagon-sim.
 *
 * Output stride is 8, not Qm=6: Qm does not divide the vector, and padding to 8
 * keeps the store a pure vector write. The two spare lanes per RE are ignored by
 * the stride-8 demap (inner_rx_demap_descramble_s8).
 */
static inline void store_t8(int16_t *out, const HVX_Vector *res, int qm)
{
  HVX_Vector r[8];
  for (int p = 0; p < 8; p++)
    r[p] = (p < qm) ? res[p] : Q6_V_vzero();
  const HVX_VectorPair A = Q6_W_vshuff_VVR(r[1], r[0], -2);
  const HVX_VectorPair B = Q6_W_vshuff_VVR(r[3], r[2], -2);
  const HVX_VectorPair C = Q6_W_vshuff_VVR(r[5], r[4], -2);
  const HVX_VectorPair D = Q6_W_vshuff_VVR(r[7], r[6], -2);
  const HVX_VectorPair E0 = Q6_W_vshuff_VVR(Q6_V_lo_W(B), Q6_V_lo_W(A), -4);
  const HVX_VectorPair E1 = Q6_W_vshuff_VVR(Q6_V_hi_W(B), Q6_V_hi_W(A), -4);
  const HVX_VectorPair F0 = Q6_W_vshuff_VVR(Q6_V_lo_W(D), Q6_V_lo_W(C), -4);
  const HVX_VectorPair F1 = Q6_W_vshuff_VVR(Q6_V_hi_W(D), Q6_V_hi_W(C), -4);
  const HVX_VectorPair G0 = Q6_W_vshuff_VVR(Q6_V_lo_W(F0), Q6_V_lo_W(E0), -8);
  const HVX_VectorPair G1 = Q6_W_vshuff_VVR(Q6_V_hi_W(F0), Q6_V_hi_W(E0), -8);
  const HVX_VectorPair G2 = Q6_W_vshuff_VVR(Q6_V_lo_W(F1), Q6_V_lo_W(E1), -8);
  const HVX_VectorPair G3 = Q6_W_vshuff_VVR(Q6_V_hi_W(F1), Q6_V_hi_W(E1), -8);
  HVX_UVector *o = (HVX_UVector *)out;
  o[0] = Q6_V_lo_W(G0); o[1] = Q6_V_hi_W(G0);
  o[2] = Q6_V_lo_W(G1); o[3] = Q6_V_hi_W(G1);
  o[4] = Q6_V_lo_W(G2); o[5] = Q6_V_hi_W(G2);
  o[6] = Q6_V_lo_W(G3); o[7] = Q6_V_hi_W(G3);
}

/* deinterleave 64 c16 (two vectors) into re / im */
static inline void deint(const INNER_RX_C16 *p, HVX_Vector *re, HVX_Vector *im)
{
  const HVX_Vector A = vldu(p), B = vldu(p + 32);
  const HVX_VectorPair d = Q6_W_vdeal_VVR(B, A, -2);
  *re = Q6_V_lo_W(d);
  *im = Q6_V_hi_W(d);
}

/*
 * Seed: centerI / centerQ as int16 odd levels in [-7,7].
 * det/num in float (bit-identical ops to ARM); level by comparison, no divide.
 */
static inline void seed64(HVX_Vector z1r, HVX_Vector z1i, HVX_Vector z2r, HVX_Vector z2i,
                          HVX_Vector rr, HVX_Vector ri, HVX_Vector cm0, HVX_Vector cm1,
                          HVX_Vector *centerI, HVX_Vector *centerQ)
{
  HVX_Vector cI[2], cQ[2];
  const HVX_VectorPair Wz1r = Q6_Ww_vsxt_Vh(z1r), Wz1i = Q6_Ww_vsxt_Vh(z1i);
  const HVX_VectorPair Wz2r = Q6_Ww_vsxt_Vh(z2r), Wz2i = Q6_Ww_vsxt_Vh(z2i);
  const HVX_VectorPair Wrr = Q6_Ww_vsxt_Vh(rr), Wri = Q6_Ww_vsxt_Vh(ri);
  const HVX_VectorPair Wc0 = Q6_Ww_vsxt_Vh(cm0), Wc1 = Q6_Ww_vsxt_Vh(cm1);

  for (int h = 0; h < 2; h++) {
    const HVX_Vector iz1r = h ? Q6_V_hi_W(Wz1r) : Q6_V_lo_W(Wz1r);
    const HVX_Vector iz1i = h ? Q6_V_hi_W(Wz1i) : Q6_V_lo_W(Wz1i);
    const HVX_Vector iz2r = h ? Q6_V_hi_W(Wz2r) : Q6_V_lo_W(Wz2r);
    const HVX_Vector iz2i = h ? Q6_V_hi_W(Wz2i) : Q6_V_lo_W(Wz2i);
    const HVX_Vector irr = h ? Q6_V_hi_W(Wrr) : Q6_V_lo_W(Wrr);
    const HVX_Vector iri = h ? Q6_V_hi_W(Wri) : Q6_V_lo_W(Wri);
    const HVX_Vector ic0 = h ? Q6_V_hi_W(Wc0) : Q6_V_lo_W(Wc0);
    const HVX_Vector ic1 = h ? Q6_V_hi_W(Wc1) : Q6_V_lo_W(Wc1);

    /* Pp = (cm * sqrt42/4 in Q14) >> 14, exact in int32 */
    const HVX_Vector iPp0 = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(ic0, dup16(Q_SQRT42_Q12)), 14);
    const HVX_Vector iPp1 = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(ic1, dup16(Q_SQRT42_Q12)), 14);

    const HVX_Vector Pp0 = Q6_Vsf_equals_Vw(iPp0), Pp1 = Q6_Vsf_equals_Vw(iPp1);
    const HVX_Vector z1rf = Q6_Vsf_equals_Vw(iz1r), z1if = Q6_Vsf_equals_Vw(iz1i);
    const HVX_Vector z2rf = Q6_Vsf_equals_Vw(iz2r), z2if = Q6_Vsf_equals_Vw(iz2i);
    const HVX_Vector rrf = Q6_Vsf_equals_Vw(irr), rif = Q6_Vsf_equals_Vw(iri);

    /* det = Pp0*Pp1 - (rr^2 + ri^2), floored at 1 */
    HVX_Vector det = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp0, Pp1),
                                        Q6_Vsf_vadd_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, rrf),
                                                           Q6_Vsf_vmpy_VsfVsf(rif, rif)));
    det = Q6_Vsf_vmax_VsfVsf(det, Q6_V_vsplat_R(0x3f800000u)); /* 1.0f */

    /* numr = Pp1*z1r - (rr*z2r - ri*z2i);  numi = Pp1*z1i - (rr*z2i + ri*z2r) */
    const HVX_Vector numr = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp1, z1rf),
                                               Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, z2rf),
                                                                  Q6_Vsf_vmpy_VsfVsf(rif, z2if)));
    const HVX_Vector numi = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp1, z1if),
                                               Q6_Vsf_vadd_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, z2if),
                                                                  Q6_Vsf_vmpy_VsfVsf(rif, z2rf)));
    const HVX_Vector SQ42 = Q6_V_vsplat_R(0x40cf5aa0u); /* 6.48074069840786f */
    const HVX_Vector one_w = Q6_V_vsplat_R(1), zero_w = Q6_V_vzero();
    const HVX_Vector two_f = Q6_V_vsplat_R(0x40000000u); /* 2.0f */

    HVX_Vector *dst[2] = {&cI[h], &cQ[h]};
    const HVX_Vector num[2] = {numr, numi};
    for (int k = 0; k < 2; k++) {
      const HVX_Vector A = Q6_Vsf_vmpy_VsfVsf(Q6_Vsf_vabs_Vsf(num[k]), SQ42); /* >= 0 */
      HVX_Vector cnt = zero_w;
      HVX_Vector tf = two_f;
      for (int t = 0; t < 3; t++) { /* T = 2, 4, 6 */
        const HVX_Vector thr = Q6_Vsf_vmpy_VsfVsf(tf, det);
        cnt = Q6_Vw_vadd_VwVw(cnt, Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VsfVsf(A, thr), one_w, zero_w));
        tf = Q6_Vsf_vadd_VsfVsf(tf, two_f); /* 2 -> 4 -> 6, exact in float */
      }
      /* level = 1 + 2*cnt, negated where num < 0 */
      HVX_Vector lv = Q6_Vw_vadd_VwVw(one_w, Q6_Vw_vasl_VwR(cnt, 1));
      const HVX_Vector isneg = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VsfVsf(Q6_V_vzero(), num[k]),
                                             Q6_V_vsplat_R(0xffffffffu), zero_w);
      lv = Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VwVw(isneg, Q6_V_vsplat_R(0xffffffffu)),
                         Q6_Vw_vsub_VwVw(zero_w, lv), lv);
      *dst[k] = lv;
    }
  }
  *centerI = packs32(cI[0], cI[1]);
  *centerQ = packs32(cQ[0], cQ[1]);
}

/*
 * 64QAM 2-layer L-best LLR, pattern 0.
 *
 * Writes 6 LLRs per RE at **STRIDE 8**: out[re*8 + p], p = 0..5, with out[re*8+6]
 * and out[re*8+7] zero. `out` must therefore hold length*8 int16 (and it is
 * written in 64-RE blocks, so allocate ceil(length/64)*64*8 to be safe).
 * Consume it with inner_rx_demap_descramble_s8().
 *
 * `length` REs; processed 64 at a time with a padded final block.
 */
void inner_rx_llr64_lbest_hvx(const INNER_RX_C16 *z1in,
                              const INNER_RX_C16 *z2in,
                              const INNER_RX_C16 *cm0in,
                              const INNER_RX_C16 *cm1in,
                              int16_t *out,
                              const INNER_RX_C16 *rho01,
                              uint32_t length)
{
  llr64_scratch_t *const sc = &g_llr64_sc;
  const HVX_Vector SENT = vsplath(SENT_I16);
  const HVX_Vector VFLOOR = vsplath(FLOORM);
  const HVX_Vector V1 = vsplath(1), V4 = vsplath(4), V7 = vsplath(7), Vm7 = vsplath(-7);
  const HVX_Vector VC13 = vsplath(C13), VCE = vsplath(CE), VCX = vsplath(CX);
  const HVX_Vector Z = Q6_V_vzero();

  for (uint32_t base = 0; base < length; base += RE_PER_BLK) {
    const uint32_t n = (length - base < RE_PER_BLK) ? (length - base) : RE_PER_BLK;
    /* pad the final partial block so the vector body is uniform */
    const INNER_RX_C16 *sz1 = z1in + base, *sz2 = z2in + base;
    const INNER_RX_C16 *sc0 = cm0in + base, *sc1 = cm1in + base, *sr = rho01 + base;
    if (n != RE_PER_BLK) {
      memset(sc->pz1, 0, sizeof sc->pz1); memset(sc->pz2, 0, sizeof sc->pz2);
      memset(sc->pc0, 0, sizeof sc->pc0); memset(sc->pc1, 0, sizeof sc->pc1);
      memset(sc->pr, 0, sizeof sc->pr);
      memcpy(sc->pz1, sz1, n * sizeof(INNER_RX_C16)); memcpy(sc->pz2, sz2, n * sizeof(INNER_RX_C16));
      memcpy(sc->pc0, sc0, n * sizeof(INNER_RX_C16)); memcpy(sc->pc1, sc1, n * sizeof(INNER_RX_C16));
      memcpy(sc->pr, sr, n * sizeof(INNER_RX_C16));
      sz1 = sc->pz1; sz2 = sc->pz2; sc0 = sc->pc0; sc1 = sc->pc1; sr = sc->pr;
    }

    HVX_Vector z1r, z1i, z2r, z2i, rr, ri, cm0, cm1, dummy;
    deint(sz1, &z1r, &z1i);
    deint(sz2, &z2r, &z2i);
    deint(sr, &rr, &ri);
    deint(sc0, &cm0, &dummy);
    deint(sc1, &cm1, &dummy);

    HVX_Vector centerI, centerQ;
    seed64(z1r, z1i, z2r, z2i, rr, ri, cm0, cm1, &centerI, &centerQ);

    /* per-RE precompute */
    const HVX_Vector z2r42 = z42d32(z2r), z2i42 = z42d32(z2i);
    const HVX_Vector rr5 = Q6_Vh_vasr_VhR(rr, 5), ri5 = Q6_Vh_vasr_VhR(ri, 5);
    const HVX_Vector Pp1_5 = mulhi(cm1, vsplath(Q_PP1_OVER32_Q16));

    /* three levels per axis, with per-level bit masks and corr0/energy0 parts */
    HVX_Vector Iv[3], Qv[3], c0I[3], c0Q[3], eI[3], eQ[3];
    HVX_Vector rrI[3], riI[3], rrQ[3], riQ[3];
    static const int16_t offs3[3] = {-2, 0, 2};
    for (int k = 0; k < 3; k++) {
      const HVX_Vector off = vsplath(offs3[k]);
      const HVX_Vector I1 = Q6_Vh_vmin_VhVh(Q6_Vh_vmax_VhVh(Q6_Vh_vadd_VhVh_sat(centerI, off), Vm7), V7);
      const HVX_Vector Q1 = Q6_Vh_vmin_VhVh(Q6_Vh_vmax_VhVh(Q6_Vh_vadd_VhVh_sat(centerQ, off), Vm7), V7);
      Iv[k] = I1;
      Qv[k] = Q1;
      const HVX_Vector aI = abs_x86(I1), aQ = abs_x86(Q1);
      const HVX_Vector ones = vsplath(-1);
      sc->bI[k][0] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(Z, I1), ones, Z);
      sc->bI[k][1] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(aI, V4), ones, Z);
      sc->bI[k][2] = Q6_V_vor_VV(Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(aI, V1), ones, Z),
                             Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(aI, V7), ones, Z));
      sc->bQ[k][0] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(Z, Q1), ones, Z);
      sc->bQ[k][1] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(aQ, V4), ones, Z);
      sc->bQ[k][2] = Q6_V_vor_VV(Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(aQ, V1), ones, Z),
                             Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(aQ, V7), ones, Z));
      c0I[k] = mulhi(z1r, mullo(I1, VC13));
      c0Q[k] = mulhi(z1i, mullo(Q1, VC13));
      eI[k] = mulhi(cm0, mullo(mullo(I1, I1), VCE));
      eQ[k] = mulhi(cm0, mullo(mullo(Q1, Q1), VCE));
      rrI[k] = mullo(rr5, I1);
      riI[k] = mullo(ri5, I1);
      rrQ[k] = mullo(rr5, Q1);
      riQ[k] = mullo(ri5, Q1);
    }

    /* 3x3 metric grid */
    for (int a = 0; a < 3; a++) {
      for (int b = 0; b < 3; b++) {
        const HVX_Vector A2I = Q6_Vh_vsub_VhVh_sat(z2r42, Q6_Vh_vadd_VhVh_sat(rrI[a], riQ[b]));
        const HVX_Vector A2Q = Q6_Vh_vsub_VhVh_sat(z2i42, Q6_Vh_vsub_VhVh_sat(rrQ[b], riI[a]));
        const HVX_Vector I2 = lvl16(A2I, Pp1_5);
        const HVX_Vector Q2 = lvl16(A2Q, Pp1_5);
        const HVX_Vector corr0 = Q6_Vh_vadd_VhVh_sat(c0I[a], c0Q[b]);
        const HVX_Vector energy0 = Q6_Vh_vadd_VhVh_sat(eI[a], eQ[b]);
        const HVX_Vector corr1 = Q6_Vh_vadd_VhVh_sat(mulhi(z2r, mullo(I2, VC13)), mulhi(z2i, mullo(Q2, VC13)));
        const HVX_Vector energy1 =
            mulhi(cm1, mullo(Q6_Vh_vadd_VhVh_sat(mullo(I2, I2), mullo(Q2, Q2)), VCE));
        const HVX_Vector aa = Q6_Vh_vadd_VhVh_sat(mullo(Iv[a], I2), mullo(Qv[b], Q2));
        const HVX_Vector bb = Q6_Vh_vsub_VhVh_sat(mullo(Qv[b], I2), mullo(Iv[a], Q2));
        const HVX_Vector cross = Q6_Vh_vadd_VhVh_sat(mulhi(rr, mullo(aa, VCX)), mulhi(ri, mullo(bb, VCX)));
        const HVX_Vector sum = Q6_Vh_vsub_VhVh_sat(
            Q6_Vh_vadd_VhVh_sat(Q6_Vh_vsub_VhVh_sat(corr0, energy0), Q6_Vh_vsub_VhVh_sat(corr1, energy1)), cross);
        sc->met[a][b] = Q6_Vh_vmax_VhVh(sum, VFLOOR);
      }
    }

    /* per-axis max: the bit subsets factorise, so reduce per axis first */
    HVX_Vector maxI[3], maxQ[3];
    for (int i = 0; i < 3; i++)
      maxI[i] = Q6_Vh_vmax_VhVh(sc->met[i][0], Q6_Vh_vmax_VhVh(sc->met[i][1], sc->met[i][2]));
    for (int q = 0; q < 3; q++)
      maxQ[q] = Q6_Vh_vmax_VhVh(sc->met[0][q], Q6_Vh_vmax_VhVh(sc->met[1][q], sc->met[2][q]));

    HVX_Vector max0[6], max1[6];
    for (int p = 0; p < 6; p++) { max0[p] = SENT; max1[p] = SENT; }
    for (int k = 0; k < 3; k++)
      for (int i = 0; i < 3; i++) {
        const HVX_VectorPred qi = Q6_Q_vcmp_eq_VhVh(sc->bI[i][k], vsplath(-1));
        const HVX_VectorPred qq = Q6_Q_vcmp_eq_VhVh(sc->bQ[i][k], vsplath(-1));
        max0[2 * k] = Q6_Vh_vmax_VhVh(max0[2 * k], Q6_V_vmux_QVV(qi, SENT, maxI[i]));
        max1[2 * k] = Q6_Vh_vmax_VhVh(max1[2 * k], Q6_V_vmux_QVV(qi, maxI[i], SENT));
        max0[2 * k + 1] = Q6_Vh_vmax_VhVh(max0[2 * k + 1], Q6_V_vmux_QVV(qq, SENT, maxQ[i]));
        max1[2 * k + 1] = Q6_Vh_vmax_VhVh(max1[2 * k + 1], Q6_V_vmux_QVV(qq, maxQ[i], SENT));
      }

    /* LLR = (max0-max1)*8, int32-saturated, with +-SAT where a subset was empty */
    HVX_Vector res[6];
    for (int p = 0; p < 6; p++) {
      const HVX_Vector diff = Q6_Vh_vsub_VhVh_sat(max0[p], max1[p]);
      const HVX_VectorPair w = Q6_Ww_vsxt_Vh(diff);
      HVX_Vector r = packs32(Q6_Vw_vasl_VwR(Q6_V_lo_W(w), 3), Q6_Vw_vasl_VwR(Q6_V_hi_W(w), 3));
      r = Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(max0[p], SENT), vsplath(-LLR_SAT), r);
      r = Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VhVh(max1[p], SENT), vsplath(LLR_SAT), r);
      res[p] = r;
    }

    /* Transposed store, stride 8: out[(base+r)*8 + p] */
    if (n == RE_PER_BLK) {
      store_t8(&out[(size_t)base * 8], res, 6);
    } else {
      store_t8(sc->tmpout, res, 6);
      memcpy(&out[(size_t)base * 8], sc->tmpout, (size_t)n * 8 * sizeof(int16_t));
    }
  }
}
