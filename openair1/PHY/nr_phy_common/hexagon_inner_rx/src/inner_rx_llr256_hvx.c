/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_llr256_hvx.c — HVX port of nr_qam256_llr_2layer_lbest_q15_simd.
 *
 * Supports pattern 1 (3x3, 9 candidates -- **the production default**, per
 * nr_compute_ML_llr: "3x3/9-candidate L-best is the ML default", pat256 = 1 when
 * OAI_LBEST_PAT256 is unset) and pattern 0 (5x5, 25 candidates). Patterns 2
 * (5-plus) and 3 (full 16x16 ML) are not ported.
 *
 * Both are full grids, so the per-axis reduction below is exact for either: the
 * bit predicates are per-axis, so max over a bit subset factorises. The
 * reference uses that factorisation for pattern 1 and the streaming form for
 * pattern 0; the results are identical.
 *
 * Differences from the 64QAM kernel that matter:
 *
 *  - PAM-16 axis: levels +-1..+-15, 4 bits per axis, Qm = 8. Qm = 8 means the
 *    store needs no padding, unlike 64QAM's stride-8-for-Qm-6.
 *  - **The seed needs the SOFT estimate**, not just a level, because the
 *    graded-MSB fallback computes closed-form squared distances from `est`: a
 *    5x5 window never spans a PAM-16 axis's MSB, so emitting a hard +-SAT for an
 *    unspanned bit would be systematically wrong. That forces a real quotient,
 *    and HVX has no divide -> Newton-Raphson (below).
 *  - Gray bit labelling per axis: b0 = sign, b1 = |L|>8, b2 = ||L|-8|>4,
 *    b3 = |||L|-8|-4|>2.
 *
 * ---------------------------------------------------------------------------
 * Two numeric facts established by probing before this was written. Both are
 * places where HVX differs from x86 in ways that do not show up as a crash:
 *
 * 1. **Q6_Vw_equals_Vsf TRUNCATES toward zero and saturates positive overflow
 *    to INT_MAX.** x86 cvtps_epi32 rounds half-to-EVEN and yields INT_MIN for
 *    any out-of-range input or NaN. Using the HVX op directly gives +32767
 *    where ARM gives -32768 after the saturating pack -- a sign flip on the
 *    fallback LLR. cvt_x86() below reproduces x86 exactly; verified on 16 cases
 *    including both overflow directions, both infinities and NaN.
 *
 * 2. **Newton-Raphson reciprocal, 3 iterations, is enough.** Validated host-side
 *    against exact float division on real stage-1 vectors: level selection never
 *    differs (2 iterations already suffice for that), and the graded fallback
 *    differs by at most 1 LSB on ~0.015% of values -- and only where a bit is
 *    unspanned, so only a fraction of those are read at all.
 * ---------------------------------------------------------------------------
 *
 * NOTE: the small op shims below are duplicated from inner_rx_llr64_hvx.c. They
 * should move to a shared header; kept local here to avoid touching a kernel
 * that is already bit-exact.
 */

#include <stdint.h>
#include <string.h>
#ifdef LLR256_TRACE
#include <stdio.h>
#endif
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#include "../inner_rx_stage1_scalar.h"

#include "../inc/inner_rx_llr_scratch.h"

#define RE_PER_BLK 64
#define QM256 8

/* Working set in caller-provided memory rather than on the stack; see
 * inc/inner_rx_llr_scratch.h (16 kB FastRPC thread stack vs a 27,264 B frame --
 * the deepest of the two kernels, so more has to move than for 64QAM).
 * ARRAY MEMBERS, not pointers, so the padding memsets' sizeof() still works. */
typedef struct {
  INNER_RX_C16 pz1[RE_PER_BLK], pz2[RE_PER_BLK], pc0[RE_PER_BLK], pc1[RE_PER_BLK], pr[RE_PER_BLK];
  int16_t tmpout[RE_PER_BLK * QM256];
  HVX_Vector Iv[5], Qv[5], c0I[5], c0Q[5], eI[5], eQ[5];
  HVX_Vector rrI[5], riI[5], rrQ[5], riQ[5];
  HVX_Vector bI[5][4], bQ[5][4];
  HVX_Vector met[5][5];
} llr256_scratch_t;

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
static llr256_scratch_t g_llr256_sc __attribute__((aligned(INNER_RX_LLR_ALIGN)));
_Static_assert(sizeof(llr256_scratch_t) <= INNER_RX_LLR256_SCRATCH_BYTES,
               "INNER_RX_LLR256_SCRATCH_BYTES too small");

/* constants from nr_compute_llr.c */
#define Q_SQRT170_Q12 53405        /* round(sqrt(170) * 2^12) */
#define Q_SQRT170_OVER8_Q14 26705  /* NR_LBEST_Q_SQRT170_OVER8_Q14_SIMD */
#define Q_PP1_OVER32_Q16_256 3338
#define C13_256 628
#define CE_256 39
#define CX_256 48
#define SENT_I16 (-32768)
#define FLOORM (-32000)

#define SPLAT(x) Q6_V_vsplat_R(x)

static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}
static inline HVX_Vector vsplath(int16_t x)
{
  return Q6_Vh_vsplat_R((uint32_t)(uint16_t)x);
}
/* Q6_Vw_vmpyi_VwRh applies the scalar's LOW halfword to EVEN lanes and HIGH to
 * ODD -- a bare 16-bit constant zeroes every odd lane. See the 64QAM kernel. */
static inline uint32_t dup16(int32_t x)
{
  const uint32_t u = (uint32_t)(x & 0xffff);
  return u | (u << 16);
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
static inline HVX_Vector packs32(HVX_Vector even_w, HVX_Vector odd_w)
{
  const HVX_Vector MX = SPLAT(32767), MN = SPLAT((uint32_t)(-32768));
  const HVX_Vector e = Q6_Vw_vmax_VwVw(Q6_Vw_vmin_VwVw(even_w, MX), MN);
  const HVX_Vector o = Q6_Vw_vmax_VwVw(Q6_Vw_vmin_VwVw(odd_w, MX), MN);
  return Q6_Vh_vshuffe_VhVh(o, e);
}
static inline void deint(const INNER_RX_C16 *p, HVX_Vector *re, HVX_Vector *im)
{
  const HVX_VectorPair d = Q6_W_vdeal_VVR(vldu(p + 32), vldu(p), -2);
  *re = Q6_V_lo_W(d);
  *im = Q6_V_hi_W(d);
}
/* 8-way interleave -> out[j*8+p]; for Qm=8 this is the exact codeword stride */
static inline void store_t8(int16_t *out, const HVX_Vector *res)
{
  const HVX_VectorPair A = Q6_W_vshuff_VVR(res[1], res[0], -2);
  const HVX_VectorPair B = Q6_W_vshuff_VVR(res[3], res[2], -2);
  const HVX_VectorPair C = Q6_W_vshuff_VVR(res[5], res[4], -2);
  const HVX_VectorPair D = Q6_W_vshuff_VVR(res[7], res[6], -2);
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

/* ---- float helpers (need -mhvx-ieee-fp) ---- */

/* round to nearest, ties to EVEN -- via the float adder's own RNE mode */
static inline HVX_Vector roundeven_sf(HVX_Vector x)
{
  const HVX_Vector BIG = SPLAT(0x4b000000u); /* 2^23 */
  const HVX_Vector ax = Q6_V_vand_VV(x, SPLAT(0x7fffffffu));
  const HVX_Vector ms = Q6_V_vor_VV(BIG, Q6_V_vand_VV(x, SPLAT(0x80000000u)));
  const HVX_Vector r = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vadd_VsfVsf(x, ms), ms);
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VsfVsf(BIG, ax), r, x); /* |x|>=2^23 already integral */
}
/* exact x86 cvtps_epi32: RNE, INT_MIN on out-of-range or NaN */
static inline HVX_Vector cvt_x86(HVX_Vector x)
{
  const HVX_Vector LIM = SPLAT(0x4f000000u); /* 2^31 */
  const HVX_Vector ax = Q6_V_vand_VV(x, SPLAT(0x7fffffffu));
  const HVX_Vector i = Q6_Vw_equals_Vsf(roundeven_sf(x));
  /* NaN compares false -> takes the INT_MIN branch, matching x86 */
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VsfVsf(LIM, ax), i, SPLAT(0x80000000u));
}
/* 1/x by Newton-Raphson from an integer bit-trick seed; 3 iterations */
static inline HVX_Vector recip_sf(HVX_Vector x)
{
  const HVX_Vector TWO = SPLAT(0x40000000u);
  HVX_Vector y = Q6_Vw_vsub_VwVw(SPLAT(0x7EF311C3u), x);
  for (int k = 0; k < 3; k++)
    y = Q6_Vsf_vmpy_VsfVsf(y, Q6_Vsf_vsub_VsfVsf(TWO, Q6_Vsf_vmpy_VsfVsf(x, y)));
  return y;
}
static inline HVX_Vector fabs_sf(HVX_Vector x)
{
  return Q6_V_vand_VV(x, SPLAT(0x7fffffffu));
}
static inline HVX_Vector clamp_sf(HVX_Vector x, uint32_t lo, uint32_t hi)
{
  return Q6_Vsf_vmin_VsfVsf(Q6_Vsf_vmax_VsfVsf(x, SPLAT(lo)), SPLAT(hi));
}
static inline HVX_Vector dsq_sf(HVX_Vector lvl, HVX_Vector ref)
{
  const HVX_Vector d = Q6_Vsf_vsub_VsfVsf(lvl, ref);
  return Q6_Vsf_vmpy_VsfVsf(d, d);
}
/* nearest odd to x: 2*rint((x-1)/2)+1 */
static inline HVX_Vector rodd_sf(HVX_Vector x)
{
  const HVX_Vector ONE = SPLAT(0x3f800000u), TWO = SPLAT(0x40000000u), HALF = SPLAT(0x3f000000u);
  const HVX_Vector t = roundeven_sf(Q6_Vsf_vmpy_VsfVsf(Q6_Vsf_vsub_VsfVsf(x, ONE), HALF));
  return Q6_Vsf_vadd_VsfVsf(Q6_Vsf_vmpy_VsfVsf(t, TWO), ONE);
}

/* float bit patterns used as clamp bounds */
#define F1 0x3f800000u
#define F3 0x40400000u
#define F5 0x40a00000u
#define F7 0x40e00000u
#define F9 0x41100000u
#define F11 0x41300000u
#define F13 0x41500000u
#define F15 0x41700000u
#define FM1 0xbf800000u
#define FM15 0xc1700000u

/* graded per-axis PAM-16 LLRs from the soft estimate (nrlbw_axis_llr) */
static inline void axis_llr(HVX_Vector est, HVX_Vector g, HVX_Vector out[4])
{
  const HVX_Vector a = fabs_sf(est);
  const HVX_Vector o = rodd_sf(est), oa = rodd_sf(a);
  out[0] = Q6_Vsf_vmpy_VsfVsf(g, Q6_Vsf_vsub_VsfVsf(dsq_sf(clamp_sf(o, FM15, FM1), est),
                                                    dsq_sf(clamp_sf(o, F1, F15), est)));
  out[1] = Q6_Vsf_vmpy_VsfVsf(g, Q6_Vsf_vsub_VsfVsf(dsq_sf(clamp_sf(oa, F9, F15), a),
                                                    dsq_sf(clamp_sf(oa, F1, F7), a)));
  const HVX_Vector d2_0 = dsq_sf(clamp_sf(oa, F5, F11), a);
  const HVX_Vector d2_1 = Q6_Vsf_vmin_VsfVsf(dsq_sf(clamp_sf(oa, F1, F3), a),
                                             dsq_sf(clamp_sf(oa, F13, F15), a));
  out[2] = Q6_Vsf_vmpy_VsfVsf(g, Q6_Vsf_vsub_VsfVsf(d2_1, d2_0));
  out[3] = Q6_V_vzero(); /* b3 is always spanned -> fallback never read */
}

/*
 * PAM-16 slicer: signed nearest-odd level of num in units of thunit, |mag| 1..15.
 *
 * The threshold derivation must be reproduced EXACTLY, not computed as t*2m.
 * The reference builds t2/t4/t8 with non-saturating SHIFTS and then t6/t10/t12/t14
 * with SATURATING adds -- and t14 is built from the already-saturated t6. thunit
 * reaches ~32767 here, so 14*t overflows routinely and a wrapping `mullo(t, 2m)`
 * gives different thresholds. That cost 15% wrong LLRs on the first attempt.
 */
/*
 * x86 abs_epi16(-32768) WRAPS to -32768; Q6_Vh_vabs_Vh_sat SATURATES to +32767.
 * With degenerate inputs (negative accumulated magnitudes -> det clamped to its
 * floor -> huge intermediates) -32768 is reachable here, so reproduce the x86
 * behaviour with a non-saturating negate.
 */
static inline HVX_Vector abs_x86(HVX_Vector x)
{
  const HVX_Vector z = Q6_V_vzero();
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(z, x), Q6_Vh_vsub_VhVh(z, x), x);
}

static inline HVX_Vector lvl_pam16(HVX_Vector num, HVX_Vector t)
{
  const HVX_Vector z = Q6_V_vzero(), one = vsplath(1);
  const HVX_Vector a = abs_x86(num);
  const HVX_Vector t2 = Q6_Vh_vasl_VhR(t, 1);
  const HVX_Vector t4 = Q6_Vh_vasl_VhR(t, 2);
  const HVX_Vector t8 = Q6_Vh_vasl_VhR(t, 3);
  const HVX_Vector t6 = Q6_Vh_vadd_VhVh_sat(t2, t4);
  const HVX_Vector t10 = Q6_Vh_vadd_VhVh_sat(t2, t8);
  const HVX_Vector t12 = Q6_Vh_vadd_VhVh_sat(t4, t8);
  const HVX_Vector t14 = Q6_Vh_vadd_VhVh_sat(t6, t8);
  const HVX_Vector th[7] = {t2, t4, t6, t8, t10, t12, t14};
  HVX_Vector sum = z;
  for (int m = 0; m < 7; m++)
    sum = Q6_Vh_vadd_VhVh_sat(sum, Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(a, th[m]), one, z));
  const HVX_Vector mag = Q6_Vh_vadd_VhVh_sat(one, Q6_Vh_vasl_VhR(sum, 1));
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(z, num), Q6_Vh_vsub_VhVh(z, mag), mag);
}

/*
 * x * 53405, for int32 x.
 *
 * Q_SQRT170_Q12 = 53405 does NOT fit in a signed halfword, so Q6_Vw_vmpyi_VwRh
 * (which takes a halfword scalar) reinterprets it as -12131 -- wrong sign AND
 * magnitude. The 64QAM kernel's equivalent constant is 26545, which does fit,
 * which is why the same code shape was correct there. THIS was the 256QAM bug.
 *
 * Decompose instead: x*53405 = (x << 16) - x*12131, both terms expressible, and
 * modular in int32 so it reproduces mullo_epi32's wrapping exactly.
 */
static inline HVX_Vector mul53405(HVX_Vector x)
{
  return Q6_Vw_vsub_VwVw(Q6_Vw_vasl_VwR(x, 16), Q6_Vw_vmpyi_VwRh(x, dup16(12131)));
}

/* z * sqrt(170) / 32 */
static inline HVX_Vector z170d32(HVX_Vector z16)
{
  const HVX_VectorPair w = Q6_Ww_vsxt_Vh(z16);
  const HVX_Vector e = Q6_Vw_vasr_VwR(mul53405(Q6_V_lo_W(w)), 17);
  const HVX_Vector o = Q6_Vw_vasr_VwR(mul53405(Q6_V_hi_W(w)), 17);
  return packs32(e, o);
}

/*
 * 256QAM 2-layer L-best LLR, pattern 0 (5x5). 8 LLRs per RE at out[re*8 + p].
 * `out` must hold ceil(length/64)*64*8 int16 (full blocks are always written).
 */
void inner_rx_llr256_lbest_hvx(const INNER_RX_C16 *z1in,
                               const INNER_RX_C16 *z2in,
                               const INNER_RX_C16 *cm0in,
                               const INNER_RX_C16 *cm1in,
                               int16_t *out,
                               const INNER_RX_C16 *rho01,
                               uint32_t length,
                               int pattern)
{
  llr256_scratch_t *const sc = &g_llr256_sc;
  /* pattern 1 = 3x3 (default), pattern 0 = 5x5 */
  static const int16_t offs5[5] = {-4, -2, 0, 2, 4};
  static const int16_t offs3[5] = {-2, 0, 2, 0, 0};
  const int nlev = (pattern == 0) ? 5 : 3;
  const int16_t *offs = (pattern == 0) ? offs5 : offs3;
  const HVX_Vector SENT = vsplath(SENT_I16);
  const HVX_Vector VFLOOR = vsplath(FLOORM);
  const HVX_Vector V2 = vsplath(2), V4 = vsplath(4), V8 = vsplath(8);
  const HVX_Vector V15 = vsplath(15), Vm15 = vsplath(-15);
  const HVX_Vector VC13 = vsplath(C13_256), VCE = vsplath(CE_256), VCX = vsplath(CX_256);
  const HVX_Vector Z = Q6_V_vzero(), ONES = vsplath(-1);
  /* Float bit patterns: ALWAYS generate these, never hand-compute them. Both of
   * these were wrong on the first attempt -- sqrt(170) by 0.11% and 0.5/170 by
   * 21% -- which cost 15% wrong LLRs and looked like a structural bug. */
  const HVX_Vector SQ170 = SPLAT(0x41509d4eu);   /* 13.038404810405298f */
  const HVX_Vector GK = SPLAT(0x3b40c0c1u);      /* 0.5f/170.0f */
  const HVX_Vector F1V = SPLAT(F1);

  for (uint32_t base = 0; base < length; base += RE_PER_BLK) {
    const uint32_t n = (length - base < RE_PER_BLK) ? (length - base) : RE_PER_BLK;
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

    /* ---- seed: soft estimate via N-R reciprocal, level, graded fallback ---- */
    HVX_Vector centerI, centerQ, axisLLR[8];
    {
      HVX_Vector cI[2], cQ[2], aL[2][8];
      const HVX_VectorPair Wz1r = Q6_Ww_vsxt_Vh(z1r), Wz1i = Q6_Ww_vsxt_Vh(z1i);
      const HVX_VectorPair Wz2r = Q6_Ww_vsxt_Vh(z2r), Wz2i = Q6_Ww_vsxt_Vh(z2i);
      const HVX_VectorPair Wrr = Q6_Ww_vsxt_Vh(rr), Wri = Q6_Ww_vsxt_Vh(ri);
      const HVX_VectorPair Wc0 = Q6_Ww_vsxt_Vh(cm0), Wc1 = Q6_Ww_vsxt_Vh(cm1);
      for (int h = 0; h < 2; h++) {
#define HALF_OF(W) (h ? Q6_V_hi_W(W) : Q6_V_lo_W(W))
        const HVX_Vector iPp0 = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(HALF_OF(Wc0), dup16(Q_SQRT170_OVER8_Q14)), 14);
        const HVX_Vector iPp1 = Q6_Vw_vasr_VwR(Q6_Vw_vmpyi_VwRh(HALF_OF(Wc1), dup16(Q_SQRT170_OVER8_Q14)), 14);
        const HVX_Vector Pp0 = Q6_Vsf_equals_Vw(iPp0), Pp1 = Q6_Vsf_equals_Vw(iPp1);
        const HVX_Vector z1rf = Q6_Vsf_equals_Vw(HALF_OF(Wz1r)), z1if = Q6_Vsf_equals_Vw(HALF_OF(Wz1i));
        const HVX_Vector z2rf = Q6_Vsf_equals_Vw(HALF_OF(Wz2r)), z2if = Q6_Vsf_equals_Vw(HALF_OF(Wz2i));
        const HVX_Vector rrf = Q6_Vsf_equals_Vw(HALF_OF(Wrr)), rif = Q6_Vsf_equals_Vw(HALF_OF(Wri));
#undef HALF_OF
        HVX_Vector det = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp0, Pp1),
                                            Q6_Vsf_vadd_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, rrf),
                                                               Q6_Vsf_vmpy_VsfVsf(rif, rif)));
        det = Q6_Vsf_vmax_VsfVsf(det, F1V);
        const HVX_Vector rcp = recip_sf(det);
        const HVX_Vector numr = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp1, z1rf),
                                                   Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, z2rf),
                                                                      Q6_Vsf_vmpy_VsfVsf(rif, z2if)));
        const HVX_Vector numi = Q6_Vsf_vsub_VsfVsf(Q6_Vsf_vmpy_VsfVsf(Pp1, z1if),
                                                   Q6_Vsf_vadd_VsfVsf(Q6_Vsf_vmpy_VsfVsf(rrf, z2if),
                                                                      Q6_Vsf_vmpy_VsfVsf(rif, z2rf)));
        const HVX_Vector estI = Q6_Vsf_vmpy_VsfVsf(Q6_Vsf_vmpy_VsfVsf(numr, rcp), SQ170);
        const HVX_Vector estQ = Q6_Vsf_vmpy_VsfVsf(Q6_Vsf_vmpy_VsfVsf(numi, rcp), SQ170);
        const HVX_Vector glin = Q6_Vsf_vmpy_VsfVsf(GK, Pp0);
        HVX_Vector aI4[4], aQ4[4];
        axis_llr(estI, glin, aI4);
        axis_llr(estQ, glin, aQ4);
        for (int b = 0; b < 4; b++) { aL[h][2 * b] = aI4[b]; aL[h][2 * b + 1] = aQ4[b]; }
        /* nearest odd level, clamped to [-15,15] */
        cI[h] = cvt_x86(clamp_sf(rodd_sf(estI), FM15, F15));
        cQ[h] = cvt_x86(clamp_sf(rodd_sf(estQ), FM15, F15));
#ifdef LLR256_TRACE
        if (base == 0 && h == 0) {
          union { HVX_Vector v; float f[32]; int32_t w[32]; } u;
          printf("HVX  lane0:");
          u.v = Pp0;  printf(" Pp0=%.6g", u.f[0]);
          u.v = Pp1;  printf(" Pp1=%.6g", u.f[0]);
          u.v = det;  printf(" det=%.9g", u.f[0]);
          u.v = rcp;  printf(" rcp=%.9g", u.f[0]);
          u.v = numr; printf(" numr=%.9g", u.f[0]);
          u.v = estI; printf(" estI=%.9g", u.f[0]);
          u.v = rodd_sf(estI); printf(" rodd=%.6g", u.f[0]);
          u.v = cI[h]; printf(" centerI=%ld", (long)u.w[0]);
          u.v = estQ; printf(" | estQ=%.9g", u.f[0]);
          u.v = cQ[h]; printf(" centerQ=%ld", (long)u.w[0]);
          printf("\n");
        }
#endif
      }
      centerI = packs32(cI[0], cI[1]);
      centerQ = packs32(cQ[0], cQ[1]);
      for (int p = 0; p < 8; p++)
        axisLLR[p] = packs32(cvt_x86(aL[0][p]), cvt_x86(aL[1][p]));
    }

    /* ---- per-RE precompute ---- */
    const HVX_Vector z2r170 = z170d32(z2r), z2i170 = z170d32(z2i);
    const HVX_Vector rr5 = Q6_Vh_vasr_VhR(rr, 5), ri5 = Q6_Vh_vasr_VhR(ri, 5);
    const HVX_Vector Pp1_5 = mulhi(cm1, vsplath(Q_PP1_OVER32_Q16_256));

    /* ---- five levels per axis, with 4-bit Gray masks ---- */
    for (int k = 0; k < nlev; k++) {
      const HVX_Vector off = vsplath(offs[k]);
      const HVX_Vector I1 = Q6_Vh_vmin_VhVh(Q6_Vh_vmax_VhVh(Q6_Vh_vadd_VhVh_sat(centerI, off), Vm15), V15);
      const HVX_Vector Q1 = Q6_Vh_vmin_VhVh(Q6_Vh_vmax_VhVh(Q6_Vh_vadd_VhVh_sat(centerQ, off), Vm15), V15);
      sc->Iv[k] = I1;
      sc->Qv[k] = Q1;
      const HVX_Vector aI = abs_x86(I1);
      const HVX_Vector m2I = abs_x86(Q6_Vh_vsub_VhVh(aI, V8));
      const HVX_Vector m3I = abs_x86(Q6_Vh_vsub_VhVh(m2I, V4));
      sc->bI[k][0] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(Z, I1), ONES, Z);
      sc->bI[k][1] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(aI, V8), ONES, Z);
      sc->bI[k][2] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(m2I, V4), ONES, Z);
      sc->bI[k][3] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(m3I, V2), ONES, Z);
      const HVX_Vector aQ = abs_x86(Q1);
      const HVX_Vector m2Q = abs_x86(Q6_Vh_vsub_VhVh(aQ, V8));
      const HVX_Vector m3Q = abs_x86(Q6_Vh_vsub_VhVh(m2Q, V4));
      sc->bQ[k][0] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(Z, Q1), ONES, Z);
      sc->bQ[k][1] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(aQ, V8), ONES, Z);
      sc->bQ[k][2] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(m2Q, V4), ONES, Z);
      sc->bQ[k][3] = Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(m3Q, V2), ONES, Z);
      sc->c0I[k] = mulhi(z1r, mullo(I1, VC13));
      sc->c0Q[k] = mulhi(z1i, mullo(Q1, VC13));
      sc->eI[k] = mulhi(cm0, mullo(mullo(I1, I1), VCE));
      sc->eQ[k] = mulhi(cm0, mullo(mullo(Q1, Q1), VCE));
      sc->rrI[k] = mullo(rr5, I1);
      sc->riI[k] = mullo(ri5, I1);
      sc->rrQ[k] = mullo(rr5, Q1);
      sc->riQ[k] = mullo(ri5, Q1);
    }

    /* ---- 5x5 metric grid ---- */
    for (int a = 0; a < nlev; a++)
      for (int b = 0; b < nlev; b++) {
        const HVX_Vector A2I = Q6_Vh_vsub_VhVh_sat(z2r170, Q6_Vh_vadd_VhVh_sat(sc->rrI[a], sc->riQ[b]));
        const HVX_Vector A2Q = Q6_Vh_vsub_VhVh_sat(z2i170, Q6_Vh_vsub_VhVh_sat(sc->rrQ[b], sc->riI[a]));
        const HVX_Vector I2 = lvl_pam16(A2I, Pp1_5);
        const HVX_Vector Q2 = lvl_pam16(A2Q, Pp1_5);
        const HVX_Vector corr0 = Q6_Vh_vadd_VhVh_sat(sc->c0I[a], sc->c0Q[b]);
        const HVX_Vector energy0 = Q6_Vh_vadd_VhVh_sat(sc->eI[a], sc->eQ[b]);
        const HVX_Vector corr1 = Q6_Vh_vadd_VhVh_sat(mulhi(z2r, mullo(I2, VC13)), mulhi(z2i, mullo(Q2, VC13)));
        const HVX_Vector energy1 = mulhi(cm1, mullo(Q6_Vh_vadd_VhVh_sat(mullo(I2, I2), mullo(Q2, Q2)), VCE));
        const HVX_Vector aa = Q6_Vh_vadd_VhVh_sat(mullo(sc->Iv[a], I2), mullo(sc->Qv[b], Q2));
        const HVX_Vector bb = Q6_Vh_vsub_VhVh_sat(mullo(sc->Qv[b], I2), mullo(sc->Iv[a], Q2));
        const HVX_Vector cross = Q6_Vh_vadd_VhVh_sat(mulhi(rr, mullo(aa, VCX)), mulhi(ri, mullo(bb, VCX)));
        const HVX_Vector sum = Q6_Vh_vsub_VhVh_sat(
            Q6_Vh_vadd_VhVh_sat(Q6_Vh_vsub_VhVh_sat(corr0, energy0), Q6_Vh_vsub_VhVh_sat(corr1, energy1)), cross);
        sc->met[a][b] = Q6_Vh_vmax_VhVh(sum, VFLOOR);
      }

    /* ---- per-axis reduction, then the 8-bit blend.
     * The bit predicates are per-axis, so max over a bit subset factorises:
     * max over candidates with I-bit=b == max over I-levels-with-b of (max over Q).
     * Same argument the 64QAM pattern-0 path uses. ---- */
    HVX_Vector maxI[5], maxQ[5];
    for (int i = 0; i < nlev; i++) {
      HVX_Vector m = sc->met[i][0];
      for (int q = 1; q < nlev; q++)
        m = Q6_Vh_vmax_VhVh(m, sc->met[i][q]);
      maxI[i] = m;
    }
    for (int q = 0; q < nlev; q++) {
      HVX_Vector m = sc->met[0][q];
      for (int i = 1; i < nlev; i++)
        m = Q6_Vh_vmax_VhVh(m, sc->met[i][q]);
      maxQ[q] = m;
    }

    HVX_Vector max0[8], max1[8];
    for (int p = 0; p < 8; p++) { max0[p] = SENT; max1[p] = SENT; }
    for (int k = 0; k < 4; k++)
      for (int i = 0; i < nlev; i++) {
        const HVX_VectorPred qi = Q6_Q_vcmp_eq_VhVh(sc->bI[i][k], ONES);
        const HVX_VectorPred qq = Q6_Q_vcmp_eq_VhVh(sc->bQ[i][k], ONES);
        max0[2 * k] = Q6_Vh_vmax_VhVh(max0[2 * k], Q6_V_vmux_QVV(qi, SENT, maxI[i]));
        max1[2 * k] = Q6_Vh_vmax_VhVh(max1[2 * k], Q6_V_vmux_QVV(qi, maxI[i], SENT));
        max0[2 * k + 1] = Q6_Vh_vmax_VhVh(max0[2 * k + 1], Q6_V_vmux_QVV(qq, SENT, maxQ[i]));
        max1[2 * k + 1] = Q6_Vh_vmax_VhVh(max1[2 * k + 1], Q6_V_vmux_QVV(qq, maxQ[i], SENT));
      }

    /* ---- LLR: diff*8, with the graded fallback where a bit is unspanned ---- */
    HVX_Vector res[8];
    for (int p = 0; p < 8; p++) {
      const HVX_Vector diff = Q6_Vh_vsub_VhVh_sat(max0[p], max1[p]);
      const HVX_VectorPair w = Q6_Ww_vsxt_Vh(diff);
      const HVX_Vector r = packs32(Q6_Vw_vasl_VwR(Q6_V_lo_W(w), 3), Q6_Vw_vasl_VwR(Q6_V_hi_W(w), 3));
      const HVX_VectorPred uns = Q6_Q_or_QQ(Q6_Q_vcmp_eq_VhVh(max0[p], SENT),
                                            Q6_Q_vcmp_eq_VhVh(max1[p], SENT));
      res[p] = Q6_V_vmux_QVV(uns, axisLLR[p], r);
    }

    if (n == RE_PER_BLK) {
      store_t8(&out[(size_t)base * QM256], res);
    } else {
      store_t8(sc->tmpout, res);
      memcpy(&out[(size_t)base * QM256], sc->tmpout, (size_t)n * QM256 * sizeof(int16_t));
    }
  }
}
