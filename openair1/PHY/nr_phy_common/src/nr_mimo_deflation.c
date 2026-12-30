/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Deflation of the 3/4-layer MIMO detection problem to 2 layers (nr_mimo_deflation.h) in fp32, written once against the
 * width abstraction of nr_lbest_simd_width.h and compiled once per vector width like nr_lbest_simd.c.
 */
#include "nr_lbest_simd.h"
#include "nr_compute_llr.h"
#include "PHY/impl_defs_top.h"
#include "common/utils/assertions.h"

#ifndef NRLB_W
#error "NRLB_W must be defined (128, 256 or 512)"
#endif

#if NRLB_W != 512 || (defined(__AVX512BW__) && defined(__AVX512VL__) && defined(__AVX512F__))
#if NRLB_W == 512
#include <simde/x86/avx512.h>
#endif
#include "nr_lbest_simd_width.h"

#define DV NRLB_VF
#define DM NRLB_VI
#define DV_SET1(x) NRLB_MM(set1_ps)(x)
#define DV_ADD(a, b) NRLB_MM(add_ps)(a, b)
#define DV_SUB(a, b) NRLB_MM(sub_ps)(a, b)
#define DV_MUL(a, b) NRLB_MM(mul_ps)(a, b)
#define DV_DIV(a, b) NRLB_MM(div_ps)(a, b)
#define DV_MAX(a, b) NRLB_MM(max_ps)(a, b)
#define DV_MIN(a, b) NRLB_MM(min_ps)(a, b)
#define DV_LT(a, b) NRLB_CMPPS_SI(a, b, SIMDE_CMP_LT_OQ)
#define DV_SEL(m, a, b) NRLB_CASTSI_PS(NRLB_BLENDV(NRLB_CASTPS_SI(b), NRLB_CASTPS_SI(a), m))
#define DM_ANDNOT(a, b) NRLB_ANDNOT(b, a)
#define DV_PIVOT_MIN 1e-3f
#include "nr_mimo_deflation_core.h"

// float -> int32 in the int16 range (clamped first: out-of-range conversions differ between x86 and NEON)
static inline NRLB_VI cvt_sat(NRLB_VF x)
{
  return NRLB_MM(cvtps_epi32)(DV_MIN(DV_MAX(x, DV_SET1(-32768.0f)), DV_SET1(32767.0f)));
}

static inline NRLB_VI pack_c(NRLB_VF r, NRLB_VF i)
{
  return NRLB_OR(NRLB_AND(cvt_sat(r), NRLB_MM(set1_epi32)(0xffff)), NRLB_MM(slli_epi32)(cvt_sat(i), 16));
}

// (im, -re) of packed complex int16: madd(a, x) = Re{conj(a) x}, madd(a, rot(x)) = Im{conj(a) x}
static inline NRLB_VI rot(NRLB_VI x)
{
  const NRLB_VI neg = NRLB_MM(subs_epi16)(NRLB_SETZERO(), x);
  return NRLB_OR(NRLB_MM(srli_epi32)(x, 16), NRLB_MM(slli_epi32)(neg, 16));
}

static inline NRLB_VF dotf(NRLB_VI a, NRLB_VI b)
{
  return NRLB_MM(cvtepi32_ps)(NRLB_MM(madd_epi16)(a, b));
}

// matched filter and Gram matrix: exact 32-bit products per antenna, summed in fp32. rx NULL: Gram matrix alone
static inline __attribute__((always_inline)) void mrc_block(int nl,
                                                            int nb_rx,
                                                            uint32_t bl,
                                                            uint32_t re,
                                                            const c16_t *rx,
                                                            const c16_t *ch,
                                                            const c16_t *cpe,
                                                            NRLB_VF scale,
                                                            dmimo_t *m)
{
  const NRLB_VF zero = NRLB_MM(setzero_ps)();
  for (int l = 0; l < nl; l++) {
    m->z[l] = (dcv_t){zero, zero};
    m->p[l] = zero;
    for (int k = l + 1; k < nl; k++)
      m->g[l][k] = (dcv_t){zero, zero};
  }
  for (int a = 0; a < nb_rx; a++) {
    const NRLB_VI y = rx ? NRLB_LOADU(&rx[a * bl + re]) : NRLB_SETZERO(), yr = rot(y);
    NRLB_VI h[4], hr[4];
    for (int l = 0; l < nl; l++) {
      h[l] = NRLB_LOADU(&ch[(l * nb_rx + a) * bl + re]);
      hr[l] = rot(h[l]);
    }
    for (int l = 0; l < nl; l++) {
      if (rx) {
        m->z[l].r = DV_ADD(m->z[l].r, dotf(h[l], y));
        m->z[l].i = DV_ADD(m->z[l].i, dotf(h[l], yr));
      }
      m->p[l] = DV_ADD(m->p[l], dotf(h[l], h[l]));
      for (int k = l + 1; k < nl; k++) {
        m->g[l][k].r = DV_ADD(m->g[l][k].r, dotf(h[l], h[k]));
        m->g[l][k].i = DV_ADD(m->g[l][k].i, dotf(h[l], hr[k]));
      }
    }
  }
  for (int l = 0; l < nl; l++) {
    if (cpe) { // PTRS phase error, on the channel: conj(h cpe) y
      const NRLB_VF cr = DV_SET1(cpe->r / 32768.0f), ci = DV_SET1(cpe->i / 32768.0f);
      const dcv_t z = m->z[l];
      m->z[l] = (dcv_t){DV_ADD(DV_MUL(z.r, cr), DV_MUL(z.i, ci)), DV_SUB(DV_MUL(z.i, cr), DV_MUL(z.r, ci))};
    }
    m->z[l] = dc_scale(m->z[l], scale);
    m->p[l] = DV_MUL(m->p[l], scale);
    for (int k = l + 1; k < nl; k++)
      m->g[l][k] = dc_scale(m->g[l][k], scale);
  }
}

static inline __attribute__((always_inline)) void
store_target(int nl, int t, const dmimo_t *m, NRLB_VF lame, const int16_t n1[4], const nr_deflated_2layer_t out[], uint32_t re)
{
  const dpair_t s = ddeflate(nl, t, m, lame);
  const nr_deflated_2layer_t *o = &out[t];
  const NRLB_VI gt = pack_c(s.pt, s.pt), gd = pack_c(s.pd, s.pd), n = NRLB_MM(set1_epi16)(n1[t]);
  NRLB_STOREU(&o->z[0][re], pack_c(s.zt.r, s.zt.i));
  NRLB_STOREU(&o->z[1][re], pack_c(s.zd.r, s.zd.i));
  NRLB_STOREU(&o->rho[re], pack_c(s.rtd.r, s.rtd.i));
  NRLB_STOREU(&o->g[0][re], gt);
  NRLB_STOREU(&o->g[1][re], gd);
  NRLB_STOREU(&o->mag[0][re], NRLB_MM(mulhrs_epi16)(gt, n));
  NRLB_STOREU(&o->mag[1][re], NRLB_MM(mulhrs_epi16)(gd, n));
}

static inline __attribute__((always_inline)) void deflate_block(int nl,
                                                                int nb_rx,
                                                                uint32_t bl,
                                                                uint32_t re,
                                                                const c16_t *rx,
                                                                const c16_t *ch,
                                                                const c16_t *cpe,
                                                                NRLB_VF scale,
                                                                NRLB_VF lambda,
                                                                const int16_t n1[4],
                                                                const nr_deflated_2layer_t out[],
                                                                uint32_t re_out)
{
  dmimo_t m;
  mrc_block(nl, nb_rx, bl, re, rx, ch, cpe, scale, &m);
  NRLB_VF sum = DV_ADD(DV_ADD(m.p[0], m.p[1]), m.p[2]);
  if (nl == 4)
    sum = DV_ADD(sum, m.p[3]);
  const NRLB_VF lame = DV_ADD(lambda, DV_MUL(sum, DV_SET1(NR_DEFLATION_CSI_EPS / nl)));
  store_target(nl, 0, &m, lame, n1, out, re_out);
  store_target(nl, 1, &m, lame, n1, out, re_out);
  store_target(nl, 2, &m, lame, n1, out, re_out);
  if (nl == 4)
    store_target(nl, 3, &m, lame, n1, out, re_out);
}

void NRLB_NAME(nr_mimo_deflate)(int nl,
                                int nb_rx,
                                uint32_t length,
                                uint32_t buffer_length,
                                const c16_t *rx,
                                const c16_t *ch,
                                c16_t cpe,
                                int output_shift,
                                const uint8_t mod_orders[],
                                float lambda,
                                const nr_deflated_2layer_t out[])
{
  AssertFatal(nl == 3 || nl == 4, "deflation of %d layers not supported\n", nl);
  int16_t n1[4] = {0};
  for (int l = 0; l < nl; l++)
    n1[l] = nr_deflation_mag(mod_orders[l]);
  const c16_t *rotation = cpe.r == INT16_MAX && cpe.i == 0 ? NULL : &cpe;
  const NRLB_VF scale = DV_SET1(1.0f / (float)(1 << output_shift)), lam = DV_SET1(lambda);
  uint32_t re = 0;
  // constant nl: the layer selection and the loops are resolved at compile time
  if (nl == 3)
    for (; re + NRLB_N_RE <= length; re += NRLB_N_RE)
      deflate_block(3, nb_rx, buffer_length, re, rx, ch, rotation, scale, lam, n1, out, re);
  else
    for (; re + NRLB_N_RE <= length; re += NRLB_N_RE)
      deflate_block(4, nb_rx, buffer_length, re, rx, ch, rotation, scale, lam, n1, out, re);
  if (re < length) {
    c16_t in[(1 + nl) * nb_rx][NRLB_N_RE];
    nr_deflation_tail(nl, nb_rx, length - re, buffer_length, &rx[re], &ch[re], NRLB_N_RE, in[0]);
    if (nl == 3)
      deflate_block(3, nb_rx, NRLB_N_RE, 0, in[0], in[nb_rx], rotation, scale, lam, n1, out, re);
    else
      deflate_block(4, nb_rx, NRLB_N_RE, 0, in[0], in[nb_rx], rotation, scale, lam, n1, out, re);
  }
}

// low and high int16 of the 32-bit lanes
static inline NRLB_VF lo16_ps(NRLB_VI v)
{
  return NRLB_MM(cvtepi32_ps)(NRLB_MM(srai_epi32)(NRLB_MM(slli_epi32)(v, 16), 16));
}

static inline NRLB_VF hi16_ps(NRLB_VI v)
{
  return NRLB_MM(cvtepi32_ps)(NRLB_MM(srai_epi32)(v, 16));
}

// Filters of one vector of REs, w: per target layer (re, im) of each antenna, then the LLR slope. The deflation is linear
// in the received symbols: its response to each antenna, combined as the 2-layer MMSE (nr_llr_2layer_mmse_simd) does
static inline __attribute__((always_inline)) void
mmse_filters_block(int nl, int nb_rx, uint32_t bl, const c16_t *ch, NRLB_VF scale, NRLB_VF lambda, float *w)
{
  dmimo_t m;
  mrc_block(nl, nb_rx, bl, 0, NULL, ch, NULL, scale, &m);
  NRLB_VF sum = DV_ADD(DV_ADD(m.p[0], m.p[1]), m.p[2]);
  if (nl == 4)
    sum = DV_ADD(sum, m.p[3]);
  const NRLB_VF lame = DV_ADD(lambda, DV_MUL(sum, DV_SET1(NR_DEFLATION_CSI_EPS / nl))), one = DV_SET1(1.0f);
#pragma GCC unroll 4
  for (int t = 0; t < nl; t++, w += (2 * nb_rx + 1) * NRLB_N_RE) {
    dpair_t s[nb_rx];
#pragma GCC unroll 4
    for (int a = 0; a < nb_rx; a++) {
      for (int l = 0; l < nl; l++) { // the matched filters of a 1 at antenna a
        const NRLB_VI h = NRLB_LOADU(&ch[(l * nb_rx + a) * bl]);
        m.z[l] = dc_scale(dc_conj((dcv_t){lo16_ps(h), hi16_ps(h)}), scale);
      }
      s[a] = ddeflate(nl, t, &m, lame);
    }
    const NRLB_VF pt = s[0].pt, pd = s[0].pd;
    const NRLB_VF pds = DV_ADD(DV_ADD(pd, lambda), DV_MUL(DV_SET1(0.5f * NR_2LAYER_CSI_EPS), DV_ADD(pt, pd)));
    const NRLB_VF det = DV_MAX(DV_SUB(DV_MUL(pt, pds), dc_abs2(s[0].rtd)), one);
    const NRLB_VF q = DV_DIV(one, det);
    for (int a = 0; a < nb_rx; a++) {
      const dcv_t f = dc_scale(dc_submul(dc_scale(s[a].zt, pds), s[0].rtd, s[a].zd), q);
      NRLB_MM(storeu_ps)(&w[2 * a * NRLB_N_RE], f.r);
      NRLB_MM(storeu_ps)(&w[(2 * a + 1) * NRLB_N_RE], f.i);
    }
    NRLB_MM(storeu_ps)(&w[2 * nb_rx * NRLB_N_RE], DV_DIV(det, DV_MAX(pds, one)));
  }
}

static inline __attribute__((always_inline)) void mmse_filters(int nl,
                                                               int nb_rx,
                                                               uint32_t length,
                                                               uint32_t buffer_length,
                                                               const c16_t *ch,
                                                               int output_shift,
                                                               float lambda,
                                                               float *w)
{
  const NRLB_VF scale = DV_SET1(1.0f / (float)(1 << output_shift)), lam = DV_SET1(lambda);
  const size_t step = nl * (2 * nb_rx + 1) * NRLB_N_RE;
  uint32_t re = 0;
  for (; re + NRLB_N_RE <= length; re += NRLB_N_RE, w += step)
    mmse_filters_block(nl, nb_rx, buffer_length, &ch[re], scale, lam, w);
  if (re < length) {
    c16_t in[nl * nb_rx][NRLB_N_RE];
    memset(in, 0, sizeof(in));
    for (int a = 0; a < nl * nb_rx; a++)
      memcpy(in[a], &ch[a * buffer_length + re], (length - re) * sizeof(*ch));
    mmse_filters_block(nl, nb_rx, NRLB_N_RE, in[0], scale, lam, w);
  }
}

void NRLB_NAME(nr_mimo_mmse_filters)(int nl,
                                     int nb_rx,
                                     uint32_t length,
                                     uint32_t buffer_length,
                                     const c16_t *ch,
                                     int output_shift,
                                     float lambda,
                                     float *w)
{
  AssertFatal(nl == 3 || nl == 4, "filters of %d layers not supported\n", nl);
  // constant nl, and nb_rx for the usual 4 antennas: the loops are resolved at compile time
  if (nl == 3 && nb_rx == 4)
    mmse_filters(3, 4, length, buffer_length, ch, output_shift, lambda, w);
  else if (nl == 3)
    mmse_filters(3, nb_rx, length, buffer_length, ch, output_shift, lambda, w);
  else if (nb_rx == 4)
    mmse_filters(4, 4, length, buffer_length, ch, output_shift, lambda, w);
  else
    mmse_filters(4, nb_rx, length, buffer_length, ch, output_shift, lambda, w);
}

// LLRs of one layer, NRLB_N REs: the two halves of y [antenna][half][re, im] and w. Scale and shift of nr_lbest1_llr_layer
static inline __attribute__((always_inline)) void
mmse_llr_layer(int nb_rx, int nb, const NRLB_VF y[][2][2], const float *w, size_t step, const dcv_t *cpe, int16_t *out)
{
  static const float sqK[5] = {0, 1.4142135623730951f, 3.1622776601683795f, 6.48074069840786f, 13.038404810405298f};
  static const float K[5] = {0, 2.0f, 10.0f, 42.0f, 170.0f};
  const int shift = nb == 1 ? 4 : (nb == 3 ? 1 : 0);
  NRLB_VI v[8][2], res[8];
#pragma GCC unroll 2
  for (int h = 0; h < 2; h++, w += step) {
    dcv_t e = {DV_SET1(0.0f), DV_SET1(0.0f)};
#pragma GCC unroll 4
    for (int a = 0; a < nb_rx; a++) {
      const NRLB_VF wr = NRLB_MM(loadu_ps)(&w[2 * a * NRLB_N_RE]), wi = NRLB_MM(loadu_ps)(&w[(2 * a + 1) * NRLB_N_RE]);
      e.r = DV_SUB(DV_ADD(e.r, DV_MUL(wr, y[a][h][0])), DV_MUL(wi, y[a][h][1]));
      e.i = DV_ADD(DV_ADD(e.i, DV_MUL(wr, y[a][h][1])), DV_MUL(wi, y[a][h][0]));
    }
    if (cpe) // PTRS phase error: conj(cpe) e
      e = (dcv_t){DV_ADD(DV_MUL(e.r, cpe->r), DV_MUL(e.i, cpe->i)), DV_SUB(DV_MUL(e.i, cpe->r), DV_MUL(e.r, cpe->i))};
    e = dc_scale(e, DV_SET1(sqK[nb]));
    const NRLB_VF g = DV_MUL(NRLB_MM(loadu_ps)(&w[2 * nb_rx * NRLB_N_RE]), DV_SET1(2.0f / K[nb]));
    NRLB_VF l[2][4];
    NRLB_NAME(nrlbw_pam_llr)(e.r, g, nb, l[0]);
    NRLB_NAME(nrlbw_pam_llr)(e.i, g, nb, l[1]);
    for (int b = 0; b < 2 * nb; b++)
      v[b][h] = NRLB_NAME(nrlbw_cvt_sat)(l[b & 1][b >> 1]);
  }
  for (int b = 0; b < 2 * nb; b++)
    res[b] = NRLB_MM(srai_epi16)(NRLB_NAME(nrlbw_pack32)(v[b][0], v[b][1]), shift);
  if (nb >= 3) {
    NRLB_NAME(nrlbw_store_llr)(out, 0, res, 2 * nb);
  } else {
    __attribute__((aligned(64))) int16_t tmp[4][NRLB_N];
    for (int b = 0; b < 2 * nb; b++)
      NRLB_STOREU(tmp[b], res[b]);
    for (int i = 0; i < NRLB_N; i++)
      for (int b = 0; b < 2 * nb; b++)
        out[i * 2 * nb + b] = tmp[b][i];
  }
}

static inline __attribute__((always_inline)) void mmse_llr_block(int nl,
                                                                 int nb_rx,
                                                                 uint32_t bl,
                                                                 const c16_t *rx,
                                                                 const float *w,
                                                                 const dcv_t *cpe,
                                                                 const uint8_t mod_orders[],
                                                                 int16_t *const out[])
{
  NRLB_VF y[nb_rx][2][2];
  for (int a = 0; a < nb_rx; a++)
    for (int h = 0; h < 2; h++) {
      const NRLB_VI v = NRLB_LOADU(&rx[a * bl + h * NRLB_N_RE]);
      y[a][h][0] = lo16_ps(v);
      y[a][h][1] = hi16_ps(v);
    }
  const size_t row = (2 * nb_rx + 1) * NRLB_N_RE;
  for (int t = 0; t < nl; t++, w += row)
    switch (mod_orders[t]) {
      case 2:
        mmse_llr_layer(nb_rx, 1, y, w, nl * row, cpe, out[t]);
        break;
      case 4:
        mmse_llr_layer(nb_rx, 2, y, w, nl * row, cpe, out[t]);
        break;
      case 6:
        mmse_llr_layer(nb_rx, 3, y, w, nl * row, cpe, out[t]);
        break;
      default:
        mmse_llr_layer(nb_rx, 4, y, w, nl * row, cpe, out[t]);
        break;
    }
}

void NRLB_NAME(nr_mimo_mmse_llr)(int nl,
                                 int nb_rx,
                                 uint32_t length,
                                 uint32_t buffer_length,
                                 const c16_t *rx,
                                 const float *w,
                                 c16_t cpe,
                                 const uint8_t mod_orders[],
                                 int16_t *const llr[])
{
  const dcv_t c = {DV_SET1(cpe.r / 32768.0f), DV_SET1(cpe.i / 32768.0f)};
  const dcv_t *rotation = cpe.r == INT16_MAX && cpe.i == 0 ? NULL : &c;
  const size_t step = nl * (2 * nb_rx + 1) * NRLB_N;
  int16_t *out[4];
  uint32_t re = 0;
  for (; re + NRLB_N <= length; re += NRLB_N, w += step) {
    for (int t = 0; t < nl; t++)
      out[t] = llr[t] + re * mod_orders[t];
    if (nb_rx == 4)
      mmse_llr_block(nl, 4, buffer_length, &rx[re], w, rotation, mod_orders, out);
    else
      mmse_llr_block(nl, nb_rx, buffer_length, &rx[re], w, rotation, mod_orders, out);
  }
  if (re < length) {
    const uint32_t n = length - re;
    c16_t in[nb_rx][NRLB_N];
    int16_t tail[4][NRLB_N * 8];
    memset(in, 0, sizeof(in));
    for (int a = 0; a < nb_rx; a++)
      memcpy(in[a], &rx[a * buffer_length + re], n * sizeof(*rx));
    for (int t = 0; t < nl; t++)
      out[t] = tail[t];
    mmse_llr_block(nl, nb_rx, NRLB_N, in[0], w, rotation, mod_orders, out);
    for (int t = 0; t < nl; t++)
      memcpy(llr[t] + re * mod_orders[t], tail[t], n * mod_orders[t] * sizeof(**tail));
  }
}
#endif
