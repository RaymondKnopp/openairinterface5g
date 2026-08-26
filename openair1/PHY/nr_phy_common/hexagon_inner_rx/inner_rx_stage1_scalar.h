/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_stage1_scalar.h — portable, bit-exact scalar model of stage 1 of the
 * fused 2-layer inner RX: MRC compensation, Gram off-diagonals (rho) and the
 * n1-scaled per-layer magnitudes.
 *
 * This is the reference the HVX port must reproduce. It is deliberately
 * header-only and dependency-free (c16_t + stdint) so the same source compiles
 * for the host, for aarch64, and for Hexagon v73 under hexagon-sim.
 *
 * Bit-exactness contract, lifted from openair1/PHY/sse_intrin.h:
 *
 *   smadd(a,b,sh)          = srai32(madd16(a,b), sh)          -- no saturation
 *   cpx_mult_conj(a,b,sh)  = pack_sat16( conj(a)*b >> sh )
 *                            re = (a.r*b.r + a.i*b.i) >> sh
 *                            im = (a.r*b.i - a.i*b.r) >> sh
 *   mulhrs(a,b)            = (((a*b) >> 14) + 1) >> 1
 *
 * And note the accumulation asymmetry in nr_inner_rx_2layer_ml_simd.c.inc --
 * getting this wrong is bit-inexact but not obviously wrong:
 *
 *   rxC0/rxC1  accumulate with add_epi16    (WRAPPING, not saturating)
 *   rho01/rho10 accumulate with adds_epi16  (SATURATING)
 *   mag0/mag1  accumulate with add_epi16    (WRAPPING)
 *
 * The first Rx antenna is a direct store in the SIMD kernel, so it must not be
 * treated as "accumulate onto zero" for the saturating paths -- for rho that is
 * equivalent, but keeping the structure identical avoids a class of bug.
 */

#ifndef INNER_RX_STAGE1_SCALAR_H
#define INNER_RX_STAGE1_SCALAR_H

#include <stddef.h>
#include <stdint.h>

#ifndef INNER_RX_HAVE_C16
typedef struct inner_rx_c16 {
  int16_t r;
  int16_t i;
} inner_rx_c16_t;
#define INNER_RX_C16 inner_rx_c16_t
#else
#define INNER_RX_C16 c16_t
#endif

/* n1 scale factors (openair1/PHY/impl_defs_top.h) */
#define INNER_RX_QAM16_N1  20724
#define INNER_RX_QAM64_N1  20225
#define INNER_RX_QAM256_N1 20106
/* n2/n3 exist only for the SINGLE-layer path.  The 2-layer kernels are near-ML/L-best:
 * their magnitude feeds a candidate metric, not a threshold, so they never needed these.
 * The 1-layer LLR is the classic threshold demap (cf. nr_64qam_llr), which compares against
 * |h|^2 scaled by n1, n2 and n3.  Values must match impl_defs_top.h exactly -- they are not
 * simply n1>>1 and n1>>2, the rounding differs. */
#define INNER_RX_QAM64_N2  10112
#define INNER_RX_QAM256_N2 10053
#define INNER_RX_QAM256_N3 5026

static inline int16_t inner_rx_sat16(int32_t v)
{
  if (v > 32767)
    return (int16_t)32767;
  if (v < -32768)
    return (int16_t)-32768;
  return (int16_t)v;
}

/* add_epi16: wrapping 16-bit add */
static inline int16_t inner_rx_addw(int16_t a, int16_t b)
{
  return (int16_t)((uint16_t)a + (uint16_t)b);
}

/* adds_epi16: saturating 16-bit add */
static inline int16_t inner_rx_adds(int16_t a, int16_t b)
{
  return inner_rx_sat16((int32_t)a + (int32_t)b);
}

/* subs_epi16: saturating 16-bit subtract */
static inline int16_t inner_rx_subs16(int16_t a, int16_t b)
{
  return inner_rx_sat16((int32_t)a - (int32_t)b);
}

/* protected_abs (tools_defs.h): clamps -32768 to -32767 first, so abs(-32768) is +32767
 * rather than wrapping back to -32768 the way a bare abs_epi16 would. Matches the
 * saturating Q6_Vh_vabs_Vh_sat used by the vector bodies. */
static inline int16_t inner_rx_abs16(int16_t a)
{
  return a < 0 ? inner_rx_sat16(-(int32_t)a) : a;
}

/* mulhrs_epi16 */
static inline int16_t inner_rx_mulhrs(int16_t a, int16_t b)
{
  int32_t p = ((int32_t)a * (int32_t)b) >> 14;
  return inner_rx_sat16((p + 1) >> 1);
}

/* cpx_mult_conj(a, b, shift) = sat16(conj(a) * b >> shift) */
static inline INNER_RX_C16 inner_rx_cmc(INNER_RX_C16 a, INNER_RX_C16 b, int shift)
{
  const int32_t re = ((int32_t)a.r * b.r + (int32_t)a.i * b.i) >> shift;
  const int32_t im = ((int32_t)a.r * b.i - (int32_t)a.i * b.r) >> shift;
  INNER_RX_C16 o;
  o.r = inner_rx_sat16(re);
  o.i = inner_rx_sat16(im);
  return o;
}

/* Second and third magnitude scales; 0 where the modulation has no such threshold
 * (QPSK needs none at all, 16QAM only ampa). */
static inline int16_t inner_rx_qam_ampb(int mod_order)
{
  switch (mod_order) {
    case 6:
      return (int16_t)INNER_RX_QAM64_N2;
    case 8:
      return (int16_t)INNER_RX_QAM256_N2;
    default:
      return 0;
  }
}

static inline int16_t inner_rx_qam_ampc(int mod_order)
{
  return (mod_order == 8) ? (int16_t)INNER_RX_QAM256_N3 : (int16_t)0;
}

static inline int16_t inner_rx_qam_ampa(int mod_order)
{
  switch (mod_order) {
    case 4:
      return (int16_t)INNER_RX_QAM16_N1;
    case 6:
      return (int16_t)INNER_RX_QAM64_N1;
    case 8:
      return (int16_t)INNER_RX_QAM256_N1;
    default:
      return 0; /* QPSK: mag unused */
  }
}

/*
 * Stage 1, untiled over [0, length).
 *
 * rxFext  : [nb_rx_ant][buffer_length]
 * chFext  : [nb_layer=2][nb_rx_ant][buffer_length]  (flattened: layer*nb_rx_ant + aarx)
 * outputs : rxC0, rxC1, mag0, mag1, rho01, rho10 -- each [length]
 *
 * The production kernel is tiled (TILE=96) but its LLR stage is documented as
 * RE-sub-range composable with RE-exact stores, so untiled must agree exactly.
 */
/* Scalar single-layer stage 1, the oracle the HVX kernels are diffed against. Mirrors
 * inner_rx_stage1_{slot,sym}_1layer_hvx exactly, including the wrapping accumulations --
 * mag and rxC wrap, they do not saturate. Pass NULL for magnitudes the mod_order does not
 * use (QPSK uses none, 16QAM only maga). */
static inline void inner_rx_stage1_1layer_scalar(uint32_t length,
                                                 uint32_t buffer_length,
                                                 int nb_rx_ant,
                                                 const INNER_RX_C16 *rxFext,
                                                 const INNER_RX_C16 *chFext,
                                                 int mod_order,
                                                 int output_shift,
                                                 INNER_RX_C16 *rxC0,
                                                 INNER_RX_C16 *maga,
                                                 INNER_RX_C16 *magb,
                                                 INNER_RX_C16 *magc)
{
  const int do_a = (mod_order > 2) && maga;
  const int do_b = (mod_order >= 6) && magb;
  const int do_c = (mod_order == 8) && magc;
  const int16_t ampa = inner_rx_qam_ampa(mod_order);
  const int16_t ampb = inner_rx_qam_ampb(mod_order);
  const int16_t ampc = inner_rx_qam_ampc(mod_order);

  for (uint32_t i = 0; i < length; i++) {
    INNER_RX_C16 acc = {0, 0};
    int16_t aa = 0, bb = 0, cc = 0;
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const INNER_RX_C16 y = rxFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 c0 = chFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 t0 = inner_rx_cmc(c0, y, output_shift);
      if (aarx == 0) {
        acc = t0;
      } else {
        acc.r = inner_rx_addw(acc.r, t0.r);
        acc.i = inner_rx_addw(acc.i, t0.i);
      }
      if (do_a) {
        const int16_t sq = inner_rx_sat16(((int32_t)c0.r * c0.r + (int32_t)c0.i * c0.i) >> output_shift);
        aa = inner_rx_addw(aa, inner_rx_mulhrs(sq, ampa));
        if (do_b)
          bb = inner_rx_addw(bb, inner_rx_mulhrs(sq, ampb));
        if (do_c)
          cc = inner_rx_addw(cc, inner_rx_mulhrs(sq, ampc));
      }
    }
    rxC0[i] = acc;
    if (do_a)
      maga[i].r = maga[i].i = aa;
    if (do_b)
      magb[i].r = magb[i].i = bb;
    if (do_c)
      magc[i].r = magc[i].i = cc;
  }
}

static inline void inner_rx_stage1_scalar(uint32_t length,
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
  const int16_t ampa = inner_rx_qam_ampa(mod_order);

  for (uint32_t i = 0; i < length; i++) {
    for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
      const INNER_RX_C16 y = rxFext[(size_t)aarx * buffer_length + i];
      const INNER_RX_C16 c0 = chFext[((size_t)0 * nb_rx_ant + aarx) * buffer_length + i];
      const INNER_RX_C16 c1 = chFext[((size_t)1 * nb_rx_ant + aarx) * buffer_length + i];

      const INNER_RX_C16 t0 = inner_rx_cmc(c0, y, output_shift);
      const INNER_RX_C16 t1 = inner_rx_cmc(c1, y, output_shift);
      const INNER_RX_C16 r01 = inner_rx_cmc(c0, c1, output_shift);
      const INNER_RX_C16 r10 = inner_rx_cmc(c1, c0, output_shift);

      /* |h|^2 -> sat16 -> n1 scale. Both lanes of the complex slot carry it,
         mirroring packs_epi32 + unpacklo_epi16 in the SIMD kernel. */
      int16_t m0 = 0, m1 = 0;
      if (mod_order > 2) {
        const int32_t s0 = ((int32_t)c0.r * c0.r + (int32_t)c0.i * c0.i) >> output_shift;
        const int32_t s1 = ((int32_t)c1.r * c1.r + (int32_t)c1.i * c1.i) >> output_shift;
        m0 = inner_rx_mulhrs(inner_rx_sat16(s0), ampa);
        m1 = inner_rx_mulhrs(inner_rx_sat16(s1), ampa);
      }

      if (aarx == 0) { /* direct store */
        rxC0[i] = t0;
        rxC1[i] = t1;
        rho01[i] = r01;
        rho10[i] = r10;
        mag0[i].r = mag0[i].i = m0;
        mag1[i].r = mag1[i].i = m1;
      } else {
        rxC0[i].r = inner_rx_addw(rxC0[i].r, t0.r);
        rxC0[i].i = inner_rx_addw(rxC0[i].i, t0.i);
        rxC1[i].r = inner_rx_addw(rxC1[i].r, t1.r);
        rxC1[i].i = inner_rx_addw(rxC1[i].i, t1.i);
        /* rho saturates */
        rho01[i].r = inner_rx_adds(rho01[i].r, r01.r);
        rho01[i].i = inner_rx_adds(rho01[i].i, r01.i);
        rho10[i].r = inner_rx_adds(rho10[i].r, r10.r);
        rho10[i].i = inner_rx_adds(rho10[i].i, r10.i);
        /* mag wraps */
        mag0[i].r = mag0[i].i = inner_rx_addw(mag0[i].r, m0);
        mag1[i].r = mag1[i].i = inner_rx_addw(mag1[i].r, m1);
      }
    }
  }
}

/*
 * Fused layer demap + optional descramble, matching the codeword-output branch
 * of nr_inner_rx_2layer_ml: per RE, layer 0's mod_order LLRs then layer 1's.
 */
static inline void inner_rx_demap_descramble_scalar(uint32_t length,
                                                    int mod_order,
                                                    const int16_t *tl0,
                                                    const int16_t *tl1,
                                                    const int16_t *scramble,
                                                    int16_t *llr_cw)
{
  for (uint32_t i = 0; i < length; i++) {
    const int16_t *s0 = tl0 + (size_t)i * mod_order;
    const int16_t *s1 = tl1 + (size_t)i * mod_order;
    int16_t *d0 = llr_cw + (size_t)(i * 2 + 0) * mod_order;
    int16_t *d1 = llr_cw + (size_t)(i * 2 + 1) * mod_order;
    if (scramble) {
      const int16_t *q0 = scramble + (size_t)(i * 2 + 0) * mod_order;
      const int16_t *q1 = scramble + (size_t)(i * 2 + 1) * mod_order;
      for (int b = 0; b < mod_order; b++) {
        d0[b] = (int16_t)(s0[b] * q0[b]);
        d1[b] = (int16_t)(s1[b] * q1[b]);
      }
    } else {
      for (int b = 0; b < mod_order; b++) {
        d0[b] = s0[b];
        d1[b] = s1[b];
      }
    }
  }
}

/*
 * As above, but the per-layer LLR inputs are at STRIDE 8 per RE (what the HVX
 * 64QAM kernel emits -- see store_t8). Codeword output is unchanged: stride
 * mod_order, layer 0 then layer 1 per RE.
 */
static inline void inner_rx_demap_descramble_s8(uint32_t length,
                                                int mod_order,
                                                const int16_t *tl0,
                                                const int16_t *tl1,
                                                const int16_t *scramble,
                                                int16_t *llr_cw)
{
  for (uint32_t i = 0; i < length; i++) {
    const int16_t *s0 = tl0 + (size_t)i * 8;
    const int16_t *s1 = tl1 + (size_t)i * 8;
    int16_t *d0 = llr_cw + (size_t)(i * 2 + 0) * mod_order;
    int16_t *d1 = llr_cw + (size_t)(i * 2 + 1) * mod_order;
    if (scramble) {
      const int16_t *q0 = scramble + (size_t)(i * 2 + 0) * mod_order;
      const int16_t *q1 = scramble + (size_t)(i * 2 + 1) * mod_order;
      for (int b = 0; b < mod_order; b++) {
        d0[b] = (int16_t)(s0[b] * q0[b]);
        d1[b] = (int16_t)(s1[b] * q1[b]);
      }
    } else {
      for (int b = 0; b < mod_order; b++) {
        d0[b] = s0[b];
        d1[b] = s1[b];
      }
    }
  }
}

#endif /* INNER_RX_STAGE1_SCALAR_H */
