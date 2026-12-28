/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * 3 and 4 layers: the deflation of a target layer to a 2-layer problem as filters of the received samples, as in the OpenCL
 * module (gpu/opencl/nr_deflation.cl). The Gram matrix from exact 32-bit products, the elimination
 * (nr_mimo_deflation_core.h) in fp32, 32 REs per vector.
 */

#ifndef IRX_DEFL_H
#define IRX_DEFL_H

#include "nrh_hvx_layer.h"

// clang-format off
static inline HVX_Vector sf_set1(float x) { const union { float f; uint32_t u; } v = {x}; return Q6_V_vsplat_R(v.u); }
static inline HVX_Vector sf_add(HVX_Vector a, HVX_Vector b) { return Q6_Vsf_vadd_VsfVsf(a, b); }
static inline HVX_Vector sf_sub(HVX_Vector a, HVX_Vector b) { return Q6_Vsf_vsub_VsfVsf(a, b); }
static inline HVX_Vector sf_mul(HVX_Vector a, HVX_Vector b) { return Q6_Vsf_vmpy_VsfVsf(a, b); }
static inline HVX_Vector sf_max(HVX_Vector a, HVX_Vector b) { return Q6_Vsf_vmax_VsfVsf(a, b); }
static inline HVX_Vector sf_min(HVX_Vector a, HVX_Vector b) { return Q6_Vsf_vmin_VsfVsf(a, b); }
// clang-format on

static inline HVX_Vector sf_recip(HVX_Vector b) // 1 / b, b > 0: 12% -> 1.5% -> 0.02% -> fp32 rounding
{
  const HVX_Vector two = sf_set1(2.0f);
  HVX_Vector r = Q6_Vw_vsub_VwVw(Q6_V_vsplat_R(0x7ef311c7), b);
  for (int i = 0; i < 3; i++)
    r = sf_mul(r, sf_sub(two, sf_mul(b, r)));
  return r;
}

static inline HVX_Vector sf_from_w(HVX_Vector w) // v73 has no such conversion: both halves through 1.5 * 2^23
{
  const HVX_Vector m = Q6_V_vsplat_R(0x4b400000);
  const HVX_Vector h = sf_sub(Q6_Vw_vadd_VwVw(Q6_Vw_vasr_VwR(w, 16), m), m);
  const HVX_Vector l = sf_sub(Q6_Vw_vadd_VwVw(Q6_V_vand_VV(w, Q6_V_vsplat_R(0xffff)), m), m);
  return sf_add(sf_mul(h, sf_set1(65536.0f)), l);
}

#define DV HVX_Vector
#define DM HVX_VectorPred
#define DV_SET1 sf_set1
#define DV_ADD sf_add
#define DV_SUB sf_sub
#define DV_MUL sf_mul
#define DV_DIV(a, b) sf_mul(a, sf_recip(b))
#define DV_MAX sf_max
#define DV_MIN sf_min
#define DV_LT(a, b) Q6_Q_vcmp_gt_VsfVsf(b, a)
#define DV_SEL(m, a, b) Q6_V_vmux_QVV(m, a, b)
#define DM_ANDNOT(a, b) Q6_Q_and_QQn(a, b)
#define DV_PIVOT_MIN 1e-3f
#define __OPENCL_VERSION__ 0 // the arithmetic only, not the helpers of the CPU
#include "nr_mimo_deflation_core.h"
#undef __OPENCL_VERSION__

#endif
