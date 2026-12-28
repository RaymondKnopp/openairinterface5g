/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * The FP16 vector layer of nr_lbest_f16.c for Hexagon HVX (v73, 128-byte vectors): 64 REs per vector. The detector core
 * (nr_lbest_f16_core.h) and the deflation core (nr_mimo_deflation_core.h) are those of the CPU and of the OpenCL module.
 * Differences from the CPU layer: the division is a product with a Newton reciprocal (about 1 ulp), and the conversion of
 * the LLRs to int16 rounds instead of truncating.
 */

#ifndef NRH_HVX_LAYER_H
#define NRH_HVX_LAYER_H

#include <math.h>
#include <stdint.h>
#include <hexagon_types.h>
#include <hvx_hexagon_protos.h>

#define NRH_N 64

// constants of nr_compute_llr.h
#define NR_2LAYER_CSI_EPS 0.003f
#define NR_DEFLATION_CSI_EPS 0.0003f
#define NR_LBEST_WIDE_SINR64 10.0f
#define NR_LBEST_WIDE_SINR256 20.0f

typedef HVX_Vector hv;
typedef HVX_Vector hi;
typedef HVX_VectorPred hm;

// FP16 bits of x, to nearest, ties to even; subnormals to 0. Folded by the compiler for a constant x
static inline __attribute__((always_inline)) uint32_t hf_bits(float x)
{
  const union {
    float f;
    uint32_t u;
  } v = {x};
  const uint32_t s = (v.u >> 16) & 0x8000, m = v.u & 0x7fffff;
  const int e = (int)((v.u >> 23) & 0xff) - 112;
  if (e <= 0)
    return s;
  if (e >= 31)
    return s | 0x7c00;
  const uint32_t h = ((uint32_t)e << 10) | (m >> 13), r = m & 0x1fff;
  return s | (h + (r > 0x1000 || (r == 0x1000 && (h & 1))));
}

// clang-format off
static inline hv hv_set1(float x) { return Q6_Vh_vsplat_R(hf_bits(x)); }
static inline hv hv_add(hv a, hv b) { return Q6_Vhf_vadd_VhfVhf(a, b); }
static inline hv hv_sub(hv a, hv b) { return Q6_Vhf_vsub_VhfVhf(a, b); }
static inline hv hv_mul(hv a, hv b) { return Q6_Vhf_vmpy_VhfVhf(a, b); }
static inline hv hv_neg(hv a) { return Q6_V_vxor_VV(a, Q6_Vh_vsplat_R(0x8000)); }
static inline hv hv_abs(hv a) { return Q6_V_vand_VV(a, Q6_Vh_vsplat_R(0x7fff)); }
static inline hv hv_fma(hv a, hv b, hv c) { return Q6_Vhf_vmpyacc_VhfVhfVhf(a, b, c); } // a + b c
static inline hv hv_fms(hv a, hv b, hv c) { return Q6_Vhf_vmpyacc_VhfVhfVhf(a, hv_neg(b), c); } // a - b c
static inline hv hv_max(hv a, hv b) { return Q6_Vhf_vmax_VhfVhf(a, b); }
static inline hv hv_min(hv a, hv b) { return Q6_Vhf_vmin_VhfVhf(a, b); }
// to nearest, ties to even, for |a| < 512; beyond, a value of at least 512 in magnitude (the callers clamp it)
static inline hv hv_rndn(hv a) { const hv m = hv_set1(1536.0f); return hv_sub(hv_add(a, m), m); }
static inline hm hv_lt(hv a, hv b) { return Q6_Q_vcmp_gt_VhfVhf(b, a); }
static inline hm hv_gt(hv a, hv b) { return Q6_Q_vcmp_gt_VhfVhf(a, b); }
static inline hm hv_eq(hv a, hv b) { return Q6_Q_vcmp_eq_VhVh(a, b); } // the callers compare with +0 and -inf
static inline hm hm_or(hm a, hm b) { return Q6_Q_or_QQ(a, b); }
static inline hm hm_andnot(hm a, hm w) { return Q6_Q_and_QQn(a, w); } // a & ~w
static inline hv hv_sel(hm m, hv a, hv b) { return Q6_V_vmux_QVV(m, a, b); }
static inline hi hi_sel(hm m, hi a, hi b) { return Q6_V_vmux_QVV(m, a, b); }
static inline hi hi_set1(int x) { return Q6_Vh_vsplat_R(x); }
static inline hi hi_add(hi a, hi b) { return Q6_Vh_vadd_VhVh(a, b); }
static inline hi hi_sub(hi a, hi b) { return Q6_Vh_vsub_VhVh(a, b); }
static inline hi hi_min(hi a, hi b) { return Q6_Vh_vmin_VhVh(a, b); }
static inline hi hi_max(hi a, hi b) { return Q6_Vh_vmax_VhVh(a, b); }
static inline hi hi_shr1(hi a) { return Q6_Vh_vasr_VhR(a, 1); }
static inline hi hi_shl1(hi a) { return Q6_Vh_vadd_VhVh(a, a); }
static inline hv hv_cvt(hi a) { return Q6_Vhf_vcvt_Vh(a); }
static inline hi hv_expo(hv a) { return Q6_Vuh_vlsr_VuhR(a, 10); } // exponent field (a >= 0)
// clang-format on

static inline hv hv_pow2(hi k) // 2^k, normal FP16 range
{
  const hi e = hi_max(hi_min(hi_add(k, hi_set1(15)), hi_set1(30)), hi_set1(1));
  return Q6_Vh_vasl_VhR(e, 10);
}

static inline hi hv_trunc16(hv a) // rounds, see above
{
  return Q6_Vh_vcvt_Vhf(a);
}

static inline hv hv_recip(hv b) // 1 / b, b > 0: 12% -> 1.5% -> 0.02%
{
  const hv one = hv_set1(1.0f);
  hv r = Q6_Vh_vsub_VhVh(Q6_Vh_vsplat_R(0x7799), b);
  r = hv_fma(r, r, hv_fms(one, b, r));
  return hv_fma(r, r, hv_fms(one, b, r));
}

static inline hv hv_div(hv a, hv b)
{
  return hv_mul(a, hv_recip(b));
}

static inline int hm_any(hm a) // folded in registers: a scalar load of a stored vector stalls for ~2000 cycles
{
  HVX_Vector v = Q6_V_vand_QR(a, -1);
  for (int s = 64; s >= 4; s >>= 1)
    v = Q6_V_vor_VV(v, Q6_V_vror_VR(v, s));
  return Q6_R_vextract_VR(v, 0) != 0;
}

// lambda 2^k, below the FP16 overflow: lambda split into 2^e and its significand
typedef struct {
  hv m;
  int e;
} hlam_t;
static inline hlam_t hv_lam_prep(float lam)
{
  int e = 0;
  const float m = lam > 0.0f ? frexpf(lam, &e) : 0.0f;
  return (hlam_t){hv_set1(m), e};
}
static inline hv hv_lam(const hlam_t *l, hi k)
{
  return hv_min(hv_mul(l->m, hv_pow2(hi_add(k, hi_set1(l->e)))), hv_set1(30000.0f));
}

#endif
