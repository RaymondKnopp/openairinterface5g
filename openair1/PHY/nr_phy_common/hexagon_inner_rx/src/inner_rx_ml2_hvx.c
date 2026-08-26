/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_ml2_hvx.c — HVX port of the 2-layer FULL-ML detectors for QPSK and 16QAM,
 * i.e. nr_qpsk_llr_2layer() and nr_qam16_llr_2layer() in nr_compute_llr.c.
 *
 * These are the two orders the L-best machinery does NOT cover. 64QAM and 256QAM use a
 * reduced candidate search (inner_rx_llr64_hvx.c / inner_rx_llr256_hvx.c); at QPSK and
 * 16QAM the constellation is small enough that the CPU does an exact max-log search over
 * the interferer, so this is a straight port of that search rather than a new algorithm.
 *
 * ABS SEMANTICS -- the trap in this file. The CPU kernels here use simde_mm_abs_epi16,
 * which WRAPS at -32768 (abs(-32768) = -32768, still negative). That is NOT the
 * protected_abs256() used by the single-layer threshold demaps, which clamps first and
 * returns +32767. Hexagon has both:
 *
 *     Q6_Vh_vabs_Vh       wraps to -32768   <- matches simde_mm_abs_epi16, USE THIS
 *     Q6_Vh_vabs_Vh_sat   saturates to +32767
 *
 * Verified under hexagon-sim: the two differ on exactly one input, -32768. Using the
 * saturating form here would be bit-exact everywhere the test vectors reach and wrong only
 * at the corner -- the kind of difference that survives the simulator and shows up on real
 * signal. (In practice the argument cannot reach -32768: rho_p is mulhi(x, 23170) so
 * |rho_p| <= 11585, and |y1r_over2| <= 16384, giving |psi| <= 27969. The plain form is used
 * anyway, because matching the reference costs nothing and the range argument is an
 * invariant of the current scaling, not of the interface.)
 *
 * Every accumulation below is SATURATING and the association order is copied from the
 * reference exactly. Do not algebraically rearrange them: saturating add is not
 * associative, so (a+b)+c and a+(b+c) differ once anything clips.
 */

#include <stdint.h>
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#include "../inner_rx_stage1_scalar.h"

#define RE_PER_VEC 32 /* complex c16 per 128-byte HVX vector */
#define ML2_RE_PER_ITER 64 /* two vectors of input per iteration */

/* round(2^16 / (2*sqrt(2))), the reference's ONE_OVER_2_SQRT_2 */
#define ML2_INV_2SQRT2 23170

static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}
static inline void vstu(void *p, HVX_Vector v)
{
  *(HVX_UVector *)p = v;
}
static inline HVX_Vector splath(int16_t x)
{
  const uint32_t u = (uint32_t)(uint16_t)x;
  return Q6_V_vsplat_R(u | (u << 16));
}

/* mulhi_epi16: (a*b) >> 16, truncating. NOT mulhrs (which rounds and shifts by 15). */
static inline HVX_Vector ml2_mulhi(HVX_Vector a, HVX_Vector b)
{
  const HVX_VectorPair p = Q6_Ww_vmpy_VhVh(a, b);
  return Q6_Vh_vshuffo_VhVh(Q6_V_hi_W(p), Q6_V_lo_W(p));
}

/* oai_mm_separate_real_imag_parts over 64 REs: two interleaved vectors -> (re, im). */
static inline void ml2_deint(const INNER_RX_C16 *p, HVX_Vector *re, HVX_Vector *im)
{
  const HVX_VectorPair d = Q6_W_vdeal_VVR(vldu(p + RE_PER_VEC), vldu(p), -2);
  *re = Q6_V_lo_W(d);
  *im = Q6_V_hi_W(d);
}

#define ADDS(a, b) Q6_Vh_vadd_VhVh_sat((a), (b))
#define SUBS(a, b) Q6_Vh_vsub_VhVh_sat((a), (b))
#define VABS(a) Q6_Vh_vabs_Vh((a)) /* wrapping, matches simde_mm_abs_epi16 -- see header */
#define VMAX(a, b) Q6_Vh_vmax_VhVh((a), (b))

/*
 * 2-layer QPSK, exact max-log over the 4 QPSK points of the interferer.
 *
 * The reference computes EIGHT bit metrics, but only four are distinct:
 *
 *   num_im_p == num_re_p (A)    num_im_m == den_re_p (C)
 *   den_im_p == num_re_m (B)    den_im_m == den_re_m (D)
 *
 * so the two bits are the same four metrics paired differently:
 *
 *   LLR_re = max(A,B) - max(C,D)
 *   LLR_im = max(A,C) - max(B,D)
 *
 * Half the metric arithmetic of a literal transcription, and bit-identical -- the dropped
 * four are recomputations of the same expressions, not merely equal in value.
 *
 * `shift` is the post-scale nr_compute_ML_llr applies through nr_ml_llr_shift() (4 for
 * QPSK, which is why it is a parameter rather than a constant). Folding it into the store
 * here is exactly equivalent: nr_ml_llr_shift is an elementwise arithmetic right shift over
 * both layers, and its alignment prologue uses c16Shift, which is the same shift.
 *
 * Output is this layer's LLRs, 2 int16 per RE, [bit0, bit1] -- NOT codeword order. Call
 * twice with (0,1) and (1,0) swapped, then interleave with inner_rx_demap2_qm2_hvx().
 */
void inner_rx_llr_qpsk_2layer_hvx(uint32_t length,
                                  const INNER_RX_C16 *stream0,
                                  const INNER_RX_C16 *stream1,
                                  const INNER_RX_C16 *rho01,
                                  int16_t *llr,
                                  int shift)
{
  const HVX_Vector VINV = splath(ML2_INV_2SQRT2);
  const uint32_t nit = length / ML2_RE_PER_ITER;

  for (uint32_t it = 0; it < nit; it++) {
    const uint32_t base = it * ML2_RE_PER_ITER;
    HVX_Vector y0r, y0i, y1r, y1i, rhor, rhoi;
    ml2_deint(stream0 + base, &y0r, &y0i);
    ml2_deint(stream1 + base, &y1r, &y1i);
    ml2_deint(rho01 + base, &rhor, &rhoi);

    /* y0 over sqrt(2): mulhi by 1/(2*sqrt(2)) then double. Left shift wraps, as slli does. */
    const HVX_Vector y0r2 = Q6_Vh_vasl_VhR(ml2_mulhi(y0r, VINV), 1);
    const HVX_Vector y0i2 = Q6_Vh_vasl_VhR(ml2_mulhi(y0i, VINV), 1);
    /* y1 over 2: arithmetic, matches srai_epi16 */
    const HVX_Vector y1r2 = Q6_Vh_vasr_VhR(y1r, 1);
    const HVX_Vector y1i2 = Q6_Vh_vasr_VhR(y1i, 1);

    const HVX_Vector rho_p = ml2_mulhi(ADDS(rhor, rhoi), VINV);
    const HVX_Vector rho_m = ml2_mulhi(SUBS(rhor, rhoi), VINV);

    const HVX_Vector a_rpm = VABS(SUBS(rho_p, y1r2));
    const HVX_Vector a_imm = VABS(SUBS(rho_m, y1i2));
    const HVX_Vector a_rmm = VABS(SUBS(rho_m, y1r2));
    const HVX_Vector a_ipm = VABS(SUBS(rho_p, y1i2));
    const HVX_Vector a_rpp = VABS(ADDS(rho_p, y1r2));
    const HVX_Vector a_imp = VABS(ADDS(rho_m, y1i2));
    const HVX_Vector a_rmp = VABS(ADDS(rho_m, y1r2));
    const HVX_Vector a_ipp = VABS(ADDS(rho_p, y1i2));

    /* association copied from the reference, see file header */
    const HVX_Vector A = ADDS(ADDS(ADDS(a_rpm, a_imm), y0r2), y0i2);
    const HVX_Vector B = SUBS(ADDS(ADDS(a_rmm, a_ipp), y0r2), y0i2);
    const HVX_Vector C = ADDS(SUBS(ADDS(a_rmp, a_ipm), y0r2), y0i2);
    const HVX_Vector D = SUBS(SUBS(ADDS(a_rpp, a_imp), y0r2), y0i2);

    HVX_Vector lre = SUBS(VMAX(A, B), VMAX(C, D));
    HVX_Vector lim = SUBS(VMAX(A, C), VMAX(B, D));
    if (shift) {
      lre = Q6_Vh_vasr_VhR(lre, shift);
      lim = Q6_Vh_vasr_VhR(lim, shift);
    }

    /* [bit0, bit1] per RE: halfword interleave, even lane from lre */
    const HVX_VectorPair o = Q6_W_vshuff_VVR(lim, lre, -2);
    vstu(&llr[2u * base], Q6_V_lo_W(o));
    vstu(&llr[2u * base + 64], Q6_V_hi_W(o));
  }

  /* scalar tail, same arithmetic per RE */
  for (uint32_t i = nit * ML2_RE_PER_ITER; i < length; i++) {
    const int16_t y0r = stream0[i].r, y0i = stream0[i].i;
    const int16_t y1r = stream1[i].r, y1i = stream1[i].i;
    const int16_t rr = rho01[i].r, ri = rho01[i].i;
    const int16_t y0r2 = (int16_t)((int16_t)(((int32_t)y0r * ML2_INV_2SQRT2) >> 16) << 1);
    const int16_t y0i2 = (int16_t)((int16_t)(((int32_t)y0i * ML2_INV_2SQRT2) >> 16) << 1);
    const int16_t y1r2 = (int16_t)(y1r >> 1);
    const int16_t y1i2 = (int16_t)(y1i >> 1);
    const int16_t rho_p = (int16_t)(((int32_t)inner_rx_adds(rr, ri) * ML2_INV_2SQRT2) >> 16);
    const int16_t rho_m = (int16_t)(((int32_t)inner_rx_subs16(rr, ri) * ML2_INV_2SQRT2) >> 16);
#define SABS(x) ((int16_t)((x) < 0 ? -(int32_t)(x) : (x))) /* wraps at -32768 like the vector body */
    const int16_t a_rpm = SABS(inner_rx_subs16(rho_p, y1r2));
    const int16_t a_imm = SABS(inner_rx_subs16(rho_m, y1i2));
    const int16_t a_rmm = SABS(inner_rx_subs16(rho_m, y1r2));
    const int16_t a_ipm = SABS(inner_rx_subs16(rho_p, y1i2));
    const int16_t a_rpp = SABS(inner_rx_adds(rho_p, y1r2));
    const int16_t a_imp = SABS(inner_rx_adds(rho_m, y1i2));
    const int16_t a_rmp = SABS(inner_rx_adds(rho_m, y1r2));
    const int16_t a_ipp = SABS(inner_rx_adds(rho_p, y1i2));
#undef SABS
    const int16_t A = inner_rx_adds(inner_rx_adds(inner_rx_adds(a_rpm, a_imm), y0r2), y0i2);
    const int16_t B = inner_rx_subs16(inner_rx_adds(inner_rx_adds(a_rmm, a_ipp), y0r2), y0i2);
    const int16_t C = inner_rx_adds(inner_rx_subs16(inner_rx_adds(a_rmp, a_ipm), y0r2), y0i2);
    const int16_t D = inner_rx_subs16(inner_rx_subs16(inner_rx_adds(a_rpp, a_imp), y0r2), y0i2);
    const int16_t mab = A > B ? A : B, mcd = C > D ? C : D;
    const int16_t mac = A > C ? A : C, mbd = B > D ? B : D;
    int16_t lre = inner_rx_subs16(mab, mcd);
    int16_t lim = inner_rx_subs16(mac, mbd);
    if (shift) {
      lre = (int16_t)(lre >> shift);
      lim = (int16_t)(lim >> shift);
    }
    llr[2u * i + 0] = lre;
    llr[2u * i + 1] = lim;
  }
}

/*
 * Layer demap for the full-ML orders. Unlike inner_rx_demap_hvx (QM=6, vscatter, VTCM-only)
 * these are plain shuffles, because with both layers at the same modulation the codeword
 * stride per layer is a power of two:
 *
 *   QM=2: 2 int16 per layer per RE -> one WORD each      -> word interleave
 *   QM=4: 4 int16 per layer per RE -> one DOUBLEWORD each -> doubleword interleave
 *
 * No scatter, so no VTCM requirement and `cw` may live anywhere.
 */
void inner_rx_demap2_qm2_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw)
{
  const uint32_t nvec = length / RE_PER_VEC;
  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * RE_PER_VEC;
    const HVX_VectorPair o = Q6_W_vshuff_VVR(vldu(&tl1[2u * base]), vldu(&tl0[2u * base]), -4);
    vstu(&cw[4u * base], Q6_V_lo_W(o));
    vstu(&cw[4u * base + 64], Q6_V_hi_W(o));
  }
  for (uint32_t i = nvec * RE_PER_VEC; i < length; i++) {
    cw[4u * i + 0] = tl0[2u * i + 0];
    cw[4u * i + 1] = tl0[2u * i + 1];
    cw[4u * i + 2] = tl1[2u * i + 0];
    cw[4u * i + 3] = tl1[2u * i + 1];
  }
}

void inner_rx_demap2_qm4_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw)
{
  const uint32_t nvec = length / 16u; /* 16 REs = 64 int16 = one vector per layer */
  for (uint32_t v = 0; v < nvec; v++) {
    const uint32_t base = v * 16u;
    const HVX_VectorPair o = Q6_W_vshuff_VVR(vldu(&tl1[4u * base]), vldu(&tl0[4u * base]), -8);
    vstu(&cw[8u * base], Q6_V_lo_W(o));
    vstu(&cw[8u * base + 64], Q6_V_hi_W(o));
  }
  for (uint32_t i = nvec * 16u; i < length; i++) {
    for (int b = 0; b < 4; b++) {
      cw[8u * i + b] = tl0[4u * i + b];
      cw[8u * i + 4 + b] = tl1[4u * i + b];
    }
  }
}

/* ---- 2-layer 16QAM full ML ------------------------------------------------------------
 *
 * Port of nr_qam16_llr_2layer(): exact max-log over the interferer's 16 points. Same
 * saturating-arithmetic and wrapping-abs rules as the QPSK kernel above.
 *
 * Structure follows the reference, with one deliberate difference: the reference keeps
 * psi_rs[16], psi_is[16], psi_as[16] and a_sqs[16] live at once, which is 64 vectors and
 * would spill badly on HVX's 32. Here psi/a/psi_a/a_sq are computed INSIDE the metric loop
 * and only bit_mets[16] (plus rho_rs[8] and y0_s[8]) stay live. Same values, same order.
 */
#define Q16_1_SQRT10 20724 /* round(1/sqrt(10) * 2^16) */
#define Q16_1_SQRT10_Q15 10362 /* round(1/sqrt(10) * 2^15) */
#define Q16_3_SQRT10 31086 /* round(3/sqrt(10) * 2^15) */
#define Q16_SQRT10_4 25905 /* round(sqrt(10)/4 * 2^15) */
#define Q16_1_2SQRT10 10362 /* round(1/(2 sqrt(10)) * 2^16) */
#define Q16_9_2SQRT10 23315 /* round(9/(2 sqrt(10)) * 2^14) */

#define SHL1(a) Q6_Vh_vasl_VhR((a), 1)

/* interference_abs_epi16: select(psi < int_ch_mag, c1, c2) */
static inline HVX_Vector ml2_iabs(HVX_Vector psi, HVX_Vector mag_int, HVX_Vector c1, HVX_Vector c2)
{
  return Q6_V_vmux_QVV(Q6_Q_vcmp_gt_VhVh(mag_int, psi), c1, c2);
}
/* prodsum_psi_a_epi16 */
static inline HVX_Vector ml2_prodsum(HVX_Vector pr, HVX_Vector ar, HVX_Vector pi, HVX_Vector ai)
{
  return ADDS(SHL1(ml2_mulhi(pr, ar)), SHL1(ml2_mulhi(pi, ai)));
}
/* square_a_epi16 */
static inline HVX_Vector ml2_square_a(HVX_Vector ar, HVX_Vector ai, HVX_Vector mag_int, HVX_Vector sc)
{
  HVX_Vector t = SHL1(ml2_mulhi(ar, ar));
  t = SHL1(ml2_mulhi(t, sc));
  t = SHL1(ml2_mulhi(t, mag_int));
  HVX_Vector u = SHL1(ml2_mulhi(ai, ai));
  u = SHL1(ml2_mulhi(u, sc));
  u = SHL1(ml2_mulhi(u, mag_int));
  return ADDS(t, u);
}
/* max over 8; exact max is associative and commutative, so the tree shape is free */
static inline HVX_Vector ml2_max8(HVX_Vector a, HVX_Vector b, HVX_Vector c, HVX_Vector d,
                                  HVX_Vector e, HVX_Vector f, HVX_Vector g, HVX_Vector h)
{
  return VMAX(VMAX(VMAX(a, b), VMAX(c, d)), VMAX(VMAX(e, f), VMAX(g, h)));
}

/* one 64-RE block; every pointer must have 64 valid REs (the tail uses a padded copy) */
static void ml2_qam16_block(const INNER_RX_C16 *s0, const INNER_RX_C16 *s1,
                            const INNER_RX_C16 *rho, const INNER_RX_C16 *mag,
                            const INNER_RX_C16 *mag_i, int16_t *out)
{
  const HVX_Vector C1S10 = splath(Q16_1_SQRT10), C1S10Q15 = splath(Q16_1_SQRT10_Q15);
  const HVX_Vector C3S10 = splath(Q16_3_SQRT10), CS104 = splath(Q16_SQRT10_4);
  const HVX_Vector C12S10 = splath(Q16_1_2SQRT10), C92S10 = splath(Q16_9_2SQRT10);

  HVX_Vector rhor, rhoi, y0r, y0i, y1r, y1i, magd, magi, dummy;
  ml2_deint(rho, &rhor, &rhoi);
  ml2_deint(s0, &y0r, &y0i);
  ml2_deint(s1, &y1r, &y1i);
  ml2_deint(mag, &magd, &dummy);
  ml2_deint(mag_i, &magi, &dummy);

  const HVX_Vector rpi = ADDS(rhor, rhoi), rmi = SUBS(rhor, rhoi);
  HVX_Vector rr[8];
  rr[0] = ml2_mulhi(rpi, C1S10);
  rr[4] = ml2_mulhi(rmi, C1S10);
  rr[3] = SHL1(ml2_mulhi(rpi, C3S10));
  rr[7] = SHL1(ml2_mulhi(rmi, C3S10));
  const HVX_Vector x4 = ml2_mulhi(rhor, C1S10), x5 = SHL1(ml2_mulhi(rhoi, C3S10));
  rr[1] = ADDS(x4, x5);
  rr[5] = SUBS(x4, x5);
  const HVX_Vector x6 = SHL1(ml2_mulhi(rhor, C3S10)), x7 = ml2_mulhi(rhoi, C1S10);
  rr[2] = ADDS(x6, x7);
  rr[6] = SUBS(x6, x7);

  const HVX_Vector y0ro = ml2_mulhi(y0r, C1S10), y0io = ml2_mulhi(y0i, C1S10);
  const HVX_Vector y0r3 = SHL1(ml2_mulhi(y0r, C3S10)), y0i3 = SHL1(ml2_mulhi(y0i, C3S10));
  HVX_Vector ys[8];
  ys[0] = ADDS(y0ro, y0io);
  ys[4] = SUBS(y0ro, y0io);
  ys[1] = ADDS(y0ro, y0i3);
  ys[5] = SUBS(y0ro, y0i3);
  ys[2] = ADDS(y0r3, y0io);
  ys[6] = SUBS(y0r3, y0io);
  ys[3] = ADDS(y0r3, y0i3);
  ys[7] = SUBS(y0r3, y0i3);

  const HVX_Vector m10 = ml2_mulhi(magd, C12S10);
  const HVX_Vector m2 = SHL1(ml2_mulhi(magd, CS104));
  const HVX_Vector m910 = Q6_Vh_vasl_VhR(ml2_mulhi(magd, C92S10), 2);
  /* which ch_mag multiple each metric in a group of four subtracts */
  const HVX_Vector *msub[4] = {&m10, &m2, &m2, &m910};
  static const uint8_t ridx[16] = {4, 6, 5, 7, 0, 2, 1, 3, 0, 2, 1, 3, 4, 6, 5, 7};

  /* bit_mets[16] all live, then eight 8-way maxes -- the reference's shape.
   *
   * TRIED AND SLOWER, do not redo: collapsing these into eight RUNNING max accumulators
   * updated inside the j loop. Each metric feeds exactly four accumulators and membership
   * is just the bits of j (bit 3 -> nre0/dre0, bit 2 -> nre1/dre1, bit 1 -> nim0/dim0,
   * bit 0 -> nim1/dim1), so acc[2*b + ((j >> b) & 1)] collects everything and drops 16
   * vectors of live state. It measured 1810 us/slot against 1510 for the form below: the
   * dynamically indexed acc[] defeats register allocation and lands in memory, which costs
   * more than the 16 live vectors it was meant to save. Bit-exact either way.
   */
  HVX_Vector bm[16];
#pragma clang loop unroll(full)
  for (int j = 0; j < 16; j++) {
    /* psi_rs: j<8 subtracts y1r from rho_rs[j]; j>=8 adds to rho_rs[(j-4)&7] */
    const HVX_Vector pr = (j < 8) ? VABS(SUBS(rr[j], y1r)) : VABS(ADDS(rr[(j - 4) & 7], y1r));
    /* psi_is: within each group of 8, the first four subtract y1i and the last four add */
    const HVX_Vector pi = ((j & 7) < 4) ? VABS(SUBS(rr[ridx[j]], y1i)) : VABS(ADDS(rr[ridx[j]], y1i));
    const HVX_Vector ar = ml2_iabs(pr, magi, C1S10Q15, C3S10);
    const HVX_Vector ai = ml2_iabs(pi, magi, C1S10Q15, C3S10);
    HVX_Vector m = SUBS(ml2_prodsum(pr, ar, pi, ai), ml2_square_a(ar, ai, magi, CS104));
    /* j<8 adds y0_s[j]; j>=8 subtracts y0_s[(j-4)&7] */
    m = (j < 8) ? ADDS(m, ys[j]) : SUBS(m, ys[(j - 4) & 7]);
    bm[j] = SUBS(m, *msub[j & 3]);
  }

  const HVX_Vector nre0 = ml2_max8(bm[8], bm[9], bm[10], bm[11], bm[12], bm[13], bm[14], bm[15]);
  const HVX_Vector dre0 = ml2_max8(bm[0], bm[1], bm[2], bm[3], bm[4], bm[5], bm[6], bm[7]);
  const HVX_Vector nre1 = ml2_max8(bm[4], bm[5], bm[6], bm[7], bm[12], bm[13], bm[14], bm[15]);
  const HVX_Vector dre1 = ml2_max8(bm[0], bm[1], bm[3], bm[2], bm[8], bm[9], bm[10], bm[11]);
  const HVX_Vector nim0 = ml2_max8(bm[2], bm[3], bm[6], bm[7], bm[10], bm[11], bm[14], bm[15]);
  const HVX_Vector dim0 = ml2_max8(bm[0], bm[1], bm[4], bm[5], bm[8], bm[9], bm[12], bm[13]);
  const HVX_Vector nim1 = ml2_max8(bm[1], bm[3], bm[5], bm[7], bm[9], bm[11], bm[13], bm[15]);
  const HVX_Vector dim1 = ml2_max8(bm[0], bm[2], bm[4], bm[6], bm[8], bm[10], bm[12], bm[14]);

  /* NOTE the sign convention: den - num here, the OPPOSITE of the QPSK kernel's num - den */
  const HVX_Vector b0 = SUBS(dre0, nre0), b1 = SUBS(dre1, nre1);
  const HVX_Vector b2 = SUBS(dim0, nim0), b3 = SUBS(dim1, nim1);

  /* [b0,b1] and [b2,b3] by halfword, then those pairs by word -> [b0,b1,b2,b3] per RE */
  const HVX_VectorPair P = Q6_W_vshuff_VVR(b1, b0, -2);
  const HVX_VectorPair Q = Q6_W_vshuff_VVR(b3, b2, -2);
  const HVX_VectorPair R0 = Q6_W_vshuff_VVR(Q6_V_lo_W(Q), Q6_V_lo_W(P), -4);
  const HVX_VectorPair R1 = Q6_W_vshuff_VVR(Q6_V_hi_W(Q), Q6_V_hi_W(P), -4);
  vstu(&out[0], Q6_V_lo_W(R0));
  vstu(&out[64], Q6_V_hi_W(R0));
  vstu(&out[128], Q6_V_lo_W(R1));
  vstu(&out[192], Q6_V_hi_W(R1));
}

/*
 * Output is this layer's LLRs, 4 int16 per RE, NOT codeword order -- call twice with the
 * streams/mags/rho swapped, then interleave with inner_rx_demap2_qm4_hvx().
 *
 * The tail runs the SAME vector body over a zero-padded copy rather than a scalar
 * transcription. 3276 REs leaves 12, and a scalar 16QAM tail would be ~100 lines of
 * arithmetic that has to stay bit-identical to the body forever; copying instead makes that
 * impossible to get wrong. Reading past `length` directly is not an option: buffer_length is
 * only padded to a multiple of 16 REs (3280), so a 64-RE block would overrun it.
 */
void inner_rx_llr_16qam_2layer_hvx(uint32_t length,
                                   const INNER_RX_C16 *stream0,
                                   const INNER_RX_C16 *stream1,
                                   const INNER_RX_C16 *mag,
                                   const INNER_RX_C16 *mag_i,
                                   const INNER_RX_C16 *rho01,
                                   int16_t *llr)
{
  const uint32_t nit = length / ML2_RE_PER_ITER;
  for (uint32_t it = 0; it < nit; it++) {
    const uint32_t b = it * ML2_RE_PER_ITER;
    ml2_qam16_block(stream0 + b, stream1 + b, rho01 + b, mag + b, mag_i + b, &llr[4u * b]);
  }
  const uint32_t done = nit * ML2_RE_PER_ITER;
  if (done < length) {
    const uint32_t rem = length - done;
    INNER_RX_C16 p0[ML2_RE_PER_ITER], p1[ML2_RE_PER_ITER], pr[ML2_RE_PER_ITER];
    INNER_RX_C16 pm[ML2_RE_PER_ITER], pmi[ML2_RE_PER_ITER];
    int16_t po[ML2_RE_PER_ITER * 4];
    for (uint32_t k = 0; k < ML2_RE_PER_ITER; k++) {
      const uint32_t src = done + k;
      const int in = (k < rem);
      p0[k] = in ? stream0[src] : (INNER_RX_C16){0, 0};
      p1[k] = in ? stream1[src] : (INNER_RX_C16){0, 0};
      pr[k] = in ? rho01[src] : (INNER_RX_C16){0, 0};
      pm[k] = in ? mag[src] : (INNER_RX_C16){0, 0};
      pmi[k] = in ? mag_i[src] : (INNER_RX_C16){0, 0};
    }
    ml2_qam16_block(p0, p1, pr, pm, pmi, po);
    for (uint32_t k = 0; k < rem * 4u; k++)
      llr[4u * done + k] = po[k];
  }
}
