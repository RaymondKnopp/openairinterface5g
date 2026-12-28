/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * 2- to 4-layer 64/256QAM inner RX on HVX, 64 REs at a time. irx_hvx_prep: what depends on the channel estimate alone
 * (matched filter or deflation filters, Gram, the divisions of the detector), once per estimate. The kernels: filters
 * applied to a symbol, 2-layer detector (nr_lbest_f16_core.h) for each layer, layer demap and descrambling.
 */

#include <string.h>
#include "nrh_hvx_layer.h"
#include "nr_lbest_f16_core.h"
#include "irx_defl.h"
#include "irx_hvx.h"

#define AINL static inline __attribute__((always_inline))

static inline HVX_Vector vldu(const void *p)
{
  return *(const HVX_UVector *)p;
}

// 64 complex values, deinterleaved
AINL void load_c16(const irx_c16_t *p, hi *re, hi *im)
{
  const HVX_VectorPair d = Q6_W_vdeal_VVR(vldu(p + 32), vldu(p), -2);
  *re = Q6_V_lo_W(d);
  *im = Q6_V_hi_W(d);
}

// 2-layer problem of a target layer t, o the other layer, rho = h_t^H h_o: what the detector needs of the channel.
// Units: 2^k of the int16 compensation units per RE, max(P_t, P_o) in [8, 16)
typedef struct {
  hv hPt, hPo; // P / 2
  hv rr, ri; // rho
  hv a, br, bi; // unbiased MMSE estimate of the levels: a z_t - b z_o
  hv sl; // sqrt(K) / P_o
  hv ga; // Peff / (2 K), times the first factor of the LLR scale for the MMSE LLRs
  hsc inv; // back to the int16 units
  HVX_Vector wide; // lanes of the REs that take the full grid
} target_t;

// one block of REs of a channel estimate, 2 layers
typedef struct {
  hv S; // scale of the received samples
  hv f[2][8][2]; // conj(h) scaled, [layer][antenna]
  target_t t[2];
} prep2_t;

// target layer of 3 or 4: z_t = sum f[a][0] y_a, z_o = sum f[a][1] y_a, the other layers projected out
typedef struct {
  hv f[IRX_HVX_MAX_RX_DEFL][2][2];
  target_t t;
} deflated_t;

size_t irx_hvx_prep_size(int nb_layers)
{
  return nb_layers == 2 ? sizeof(prep2_t) : nb_layers * sizeof(deflated_t);
}

// the channel's part of nrh_seed; lam: lambda in the units of k. True if some REs take the full grid
AINL int prep_target(hv Pt, hv Po, hv rr, hv ri, hi k, const hlam_t *lp, int nb, int mode, target_t *o)
{
  const float sqK = nb == 3 ? 6.48074069840786f : 13.038404810405298f, K = nb == 3 ? 42.0f : 170.0f;
  const hv FLOOR = hv_set1(1.0f / 256.0f), ZERO = hv_set1(0.0f), SK = hv_set1(sqK), HALF = hv_set1(0.5f);
  o->inv = nrh_llr_scale(nb == 3 ? hi_add(k, hi_set1(1)) : k); // 64QAM: with the one-bit cooling of nr_compute_ML_llr
  const hv lame = hv_fma(hv_lam(lp, k), hv_set1(0.5f * NR_2LAYER_CSI_EPS), hv_add(Pt, Po));
  const hv P1s = hv_add(Po, lame);
  const hv rho2 = hv_fma(hv_mul(rr, rr), ri, ri);
  const hv det = hv_max(hv_sub(hv_mul(Pt, P1s), rho2), FLOOR);
  const hv idet = hv_div(SK, det);
  o->hPt = hv_mul(HALF, Pt);
  o->hPo = hv_mul(HALF, Po);
  o->rr = rr;
  o->ri = ri;
  o->a = hv_mul(P1s, idet);
  o->br = hv_mul(rr, idet);
  o->bi = hv_mul(ri, idet);
  o->sl = hv_sel(hv_eq(Po, ZERO), ZERO, hv_div(SK, Po));
  const hv g = hv_mul(hv_set1((mode == NRH_L1 ? 2.0f : 0.5f) / K), hv_div(det, hv_max(P1s, FLOOR)));
  o->ga = mode == NRH_L1 ? hv_mul(g, o->inv.a) : g;
  const hm w = hv_lt(det, hv_mul(hv_set1(nb == 4 ? NR_LBEST_WIDE_SINR256 : NR_LBEST_WIDE_SINR64), hv_mul(lame, P1s)));
  o->wide = Q6_V_vand_QR(w, -1);
  return mode == NRH_WINDOW && hm_any(w);
}

AINL int prep_block(const irx_hvx_prep_job_t *j, uint32_t re, int nb, const hlam_t *lp, prep2_t *o)
{
  const int nb_rx = j->nb_rx;
  hi h[2][8][2];
  hi m = hi_set1(1);
  for (int l = 0; l < 2; l++)
    for (int a = 0; a < nb_rx; a++) {
      load_c16(j->ch + (size_t)(l * nb_rx + a) * j->ch_stride + re, &h[l][a][0], &h[l][a][1]);
      m = hi_max(m, hi_max(Q6_Vh_vabs_Vh_sat(h[l][a][0]), Q6_Vh_vabs_Vh_sat(h[l][a][1])));
    }
  const hi ls = hi_sub(Q6_Vuh_vcl0_Vuh(m), hi_set1(15)); // 1 - bit length: |h| < 2
  const hv S = hv_pow2(ls);
  hv P[2], rr = Q6_V_vzero(), ri = Q6_V_vzero();
  P[0] = P[1] = rr;
  for (int a = 0; a < nb_rx; a++) {
    hv c[2][2];
    for (int l = 0; l < 2; l++) {
      for (int q = 0; q < 2; q++)
        o->f[l][a][q] = c[l][q] = hv_mul(hv_cvt(h[l][a][q]), S);
      P[l] = hv_fma(hv_fma(P[l], c[l][0], c[l][0]), c[l][1], c[l][1]);
    }
    rr = hv_fma(hv_fma(rr, c[0][0], c[1][0]), c[0][1], c[1][1]);
    ri = hv_fms(hv_fma(ri, c[0][0], c[1][1]), c[0][1], c[1][0]);
  }
  const hi lt = nrh_rescale_exp(P[0], P[1]);
  const hv T = hv_pow2(lt);
  const hi k = hi_add(hi_add(hi_shl1(ls), lt), hi_set1(j->output_shift));
  for (int l = 0; l < 2; l++) {
    P[l] = hv_mul(P[l], T);
    for (int a = 0; a < nb_rx; a++)
      for (int q = 0; q < 2; q++)
        o->f[l][a][q] = hv_mul(o->f[l][a][q], T);
  }
  rr = hv_mul(rr, T);
  ri = hv_mul(ri, T);
  o->S = S;
  int any = prep_target(P[0], P[1], rr, ri, k, lp, nb, j->mode, &o->t[0]);
  return any | prep_target(P[1], P[0], rr, hv_neg(ri), k, lp, nb, j->mode, &o->t[1]) << 1;
}

// the even and the odd REs of a block apart: the conversion to FP16 interleaves them again
typedef struct {
  dmimo_t m;
  dcv_t f[4][IRX_HVX_MAX_RX_DEFL]; // conj(h)
  DV lame;
} gram_t;

AINL void gram(const irx_hvx_prep_job_t *j, uint32_t re, int nl, gram_t g[2])
{
  const int nb_rx = j->nb_rx;
  const HVX_Vector zero = Q6_V_vzero(), scale = sf_set1(1.0f / (float)(1 << j->output_shift));
  const HVX_VectorPred qi = Q6_Q_vand_VR(Q6_V_vsplat_R(0xffff0000), -1); // the imaginary parts
  for (int h = 0; h < 2; h++)
    for (int l = 0; l < nl; l++) {
      g[h].m.p[l] = zero;
      for (int i = l + 1; i < nl; i++)
        g[h].m.g[l][i] = (dcv_t){zero, zero};
    }
  for (int a = 0; a < nb_rx; a++) {
    HVX_Vector c[4][2];
    for (int l = 0; l < nl; l++) {
      const irx_c16_t *p = j->ch + (size_t)(l * nb_rx + a) * j->ch_stride + re;
      const HVX_VectorPair d = Q6_W_vdeal_VVR(vldu(p + 32), vldu(p), -4);
      c[l][0] = Q6_V_lo_W(d);
      c[l][1] = Q6_V_hi_W(d);
    }
    for (int h = 0; h < 2; h++)
      for (int l = 0; l < nl; l++) {
        const HVX_Vector x = c[l][h];
        g[h].m.p[l] = sf_add(g[h].m.p[l], sf_from_w(Q6_Vw_vdmpy_VhVh_sat(x, x)));
        for (int i = l + 1; i < nl; i++) { // conj(x) y: Re = xr yr + xi yi, Im = xr yi - xi yr
          const HVX_Vector y = c[i][h], s = Q6_V_vor_VV(Q6_Vuw_vlsr_VuwR(y, 16), Q6_Vw_vasl_VwR(y, 16));
          const HVX_Vector ys = Q6_V_vmux_QVV(qi, Q6_Vh_vsub_VhVh_sat(zero, s), s); // yi, -yr
          g[h].m.g[l][i].r = sf_add(g[h].m.g[l][i].r, sf_from_w(Q6_Vw_vdmpy_VhVh_sat(x, y)));
          g[h].m.g[l][i].i = sf_add(g[h].m.g[l][i].i, sf_from_w(Q6_Vw_vdmpy_VhVh_sat(x, ys)));
        }
        g[h].f[l][a].r = sf_mul(sf_from_w(Q6_Vw_vasr_VwR(Q6_Vw_vasl_VwR(x, 16), 16)), scale);
        g[h].f[l][a].i = sf_mul(sf_sub(zero, sf_from_w(Q6_Vw_vasr_VwR(x, 16))), scale);
      }
  }
  for (int h = 0; h < 2; h++) {
    DV sum = zero;
    for (int l = 0; l < nl; l++) {
      g[h].m.p[l] = sf_mul(g[h].m.p[l], scale);
      sum = sf_add(sum, g[h].m.p[l]);
      for (int i = l + 1; i < nl; i++)
        g[h].m.g[l][i] = dc_scale(g[h].m.g[l][i], scale);
    }
    g[h].lame = sf_add(sf_set1(j->lambda), sf_mul(sum, sf_set1(NR_DEFLATION_CSI_EPS / nl)));
  }
}

AINL int deflate_target(const irx_hvx_prep_job_t *j, const gram_t g[2], int nl, int t, int nb, const hlam_t *lp, deflated_t *o)
{
  const int nb_rx = j->nb_rx;
  DV f[2][IRX_HVX_MAX_RX_DEFL][4], v[2][4], T[2], lt[2];
  for (int h = 0; h < 2; h++) {
    dpair_t s = {0};
    dmimo_t m = g[h].m;
    for (int a = 0; a < nb_rx; a++) { // the matched filters of the unit vector of antenna a
      for (int l = 0; l < nl; l++)
        m.z[l] = g[h].f[l][a];
      s = ddeflate(nl, t, &m, g[h].lame);
      f[h][a][0] = s.zt.r;
      f[h][a][1] = s.zt.i;
      f[h][a][2] = s.zd.r;
      f[h][a][3] = s.zd.i;
    }
    // 2^lt: max(pt, pd) in [8, 16)
    const HVX_Vector e = Q6_Vuw_vlsr_VuwR(sf_max(sf_max(s.pt, s.pd), sf_set1(1.0f / 4096.0f)), 23);
    lt[h] = Q6_Vw_vsub_VwVw(Q6_V_vsplat_R(127 + 3), e);
    T[h] = Q6_Vw_vasl_VwR(Q6_Vw_vadd_VwVw(lt[h], Q6_V_vsplat_R(127)), 23);
    v[h][0] = s.pt;
    v[h][1] = s.pd;
    v[h][2] = s.rtd.r;
    v[h][3] = s.rtd.i;
  }
  hv c[4]; // this conversion takes the even lanes from its first argument
  for (int i = 0; i < 4; i++)
    c[i] = Q6_Vhf_vcvt_VsfVsf(sf_mul(v[0][i], T[0]), sf_mul(v[1][i], T[1]));
  for (int a = 0; a < nb_rx; a++)
    for (int i = 0; i < 4; i++)
      o->f[a][i / 2][i % 2] = Q6_Vhf_vcvt_VsfVsf(sf_mul(f[0][a][i], T[0]), sf_mul(f[1][a][i], T[1]));
  return prep_target(c[0], c[1], c[2], c[3], Q6_Vh_vshuffe_VhVh(lt[1], lt[0]), lp, nb, j->mode, &o->t);
}

// MMSE is linear: the estimate as one filter of the antennas, a times the filter of the target less br + j bi times the other
// one, instead of two filters and their combination in every symbol
typedef struct {
  hv w[IRX_HVX_MAX_RX_DEFL][2];
  hv ga, inv;
} linear_t;

AINL void linear_filter(const deflated_t *d, int nb_rx, linear_t *o)
{
  const target_t *c = &d->t;
  for (int a = 0; a < nb_rx; a++) {
    const hv *t = d->f[a][0], *i = d->f[a][1];
    o->w[a][0] = hv_fma(hv_fms(hv_mul(c->a, t[0]), c->br, i[0]), c->bi, i[1]);
    o->w[a][1] = hv_fms(hv_fms(hv_mul(c->a, t[1]), c->br, i[1]), c->bi, i[0]);
  }
  o->ga = c->ga;
  o->inv = c->inv.b;
}

AINL void prep_linear(const irx_hvx_prep_job_t *j, int nl, int nb, const hlam_t *lp)
{
  for (uint32_t re = j->re0; re < j->re1; re += NRH_N) {
    linear_t *o = (linear_t *)j->prep + re / NRH_N * nl;
    gram_t g[2];
    gram(j, re, nl, g);
    // one by one: the elimination is specialized for the target
    deflated_t d;
    deflate_target(j, g, nl, 0, nb, lp, &d);
    linear_filter(&d, j->nb_rx, &o[0]);
    deflate_target(j, g, nl, 1, nb, lp, &d);
    linear_filter(&d, j->nb_rx, &o[1]);
    deflate_target(j, g, nl, 2, nb, lp, &d);
    linear_filter(&d, j->nb_rx, &o[2]);
    if (nl == 4) {
      deflate_target(j, g, nl, 3, nb, lp, &d);
      linear_filter(&d, j->nb_rx, &o[3]);
    }
    j->wide[re / NRH_N] = 0;
  }
}

AINL void prep_deflated(const irx_hvx_prep_job_t *j, int nl, int nb, const hlam_t *lp)
{
  if (j->mode == NRH_L1) {
    prep_linear(j, nl, nb, lp);
    return;
  }
  for (uint32_t re = j->re0; re < j->re1; re += NRH_N) {
    deflated_t *o = (deflated_t *)j->prep + re / NRH_N * nl;
    gram_t g[2];
    gram(j, re, nl, g);
    int any = deflate_target(j, g, nl, 0, nb, lp, &o[0]);
    any |= deflate_target(j, g, nl, 1, nb, lp, &o[1]) << 1;
    any |= deflate_target(j, g, nl, 2, nb, lp, &o[2]) << 2;
    if (nl == 4)
      any |= deflate_target(j, g, nl, 3, nb, lp, &o[3]) << 3;
    j->wide[re / NRH_N] = any;
  }
}

void irx_hvx_prep(const irx_hvx_prep_job_t *j)
{
  const hlam_t lp = hv_lam_prep(j->lambda);
  if (j->nb_layers == 3)
    return j->mod_order == 6 ? prep_deflated(j, 3, 3, &lp) : prep_deflated(j, 3, 4, &lp);
  if (j->nb_layers == 4)
    return j->mod_order == 6 ? prep_deflated(j, 4, 3, &lp) : prep_deflated(j, 4, 4, &lp);
  prep2_t *o = j->prep;
  if (j->mod_order == 6)
    for (uint32_t re = j->re0; re < j->re1; re += NRH_N)
      j->wide[re / NRH_N] = prep_block(j, re, 3, &lp, &o[re / NRH_N]);
  else
    for (uint32_t re = j->re0; re < j->re1; re += NRH_N)
      j->wide[re / NRH_N] = prep_block(j, re, 4, &lp, &o[re / NRH_N]);
}

// control of the vrdelta that packs the first v of every g halfwords: 12 of 16 (2 layers, 64QAM)
static HVX_Vector pack;
static HVX_Vector lane_bit; // 1 << (lane % 16)
static HVX_Vector spread; // vdelta: halfword h % 4 of the first 8 bytes to the 16 lanes of quarter h

// Interleaving of n = 3 or 9 vectors of n-th elements (16 or 4 bytes), M elements each, n odd: element i of vector s goes to
// element n i + s of the output. Within a vector this is a permutation of the lanes, n i + s mod M, and lane x of output q
// then comes from vector (q M + x) mod n: a rotation of the n vectors by x mod n, bit by bit.
typedef struct {
  HVX_Vector perm[9];
  HVX_Vector rot[4]; // bytes of the lanes with bit b of x mod n
} ilv_t;
static ilv_t ilv3, ilv9;

typedef union {
  HVX_Vector v;
  uint8_t b[128];
} bytes_t;

static int ilv_init(ilv_t *t, int n, int size)
{
  const int M = 128 / size;
  int bad = 0;
  for (int s = 0; s < n; s++) {
    bytes_t c = {Q6_V_vzero()}, in, out;
    for (int src = 0; src < 128; src++) {
      const int dst = (n * (src / size) + s) % M * size + src % size;
      int pos = src;
      for (int k = 0; k < 7; k++)
        if ((pos ^ dst) & (1 << k)) {
          pos ^= 1 << k;
          c.b[pos] |= 1 << k;
        }
      in.b[src] = src;
    }
    t->perm[s] = c.v;
    out.v = Q6_V_vrdelta_VV(in.v, c.v);
    for (int src = 0; src < 128; src++)
      bad |= out.b[(n * (src / size) + s) % M * size + src % size] != src;
  }
  for (int b = 0; b < 4; b++) {
    bytes_t m;
    for (int i = 0; i < 128; i++)
      m.b[i] = (i / size % n >> b & 1) ? 0xff : 0;
    t->rot[b] = m.v;
  }
  return bad;
}

static int spread_init(void)
{
  bytes_t c = {Q6_V_vzero()}, in, out;
  int bad = 0;
  for (int dst = 0; dst < 128; dst++) {
    int pos = (dst >> 5) * 2 + (dst & 1); // forward from the source, the high bits first
    for (int k = 6; k >= 0; k--)
      if ((pos ^ dst) & (1 << k)) {
        pos ^= 1 << k;
        c.b[pos] |= 1 << k;
      }
    in.b[dst] = dst;
  }
  spread = c.v;
  out.v = Q6_V_vdelta_VV(in.v, c.v);
  for (int dst = 0; dst < 128; dst++)
    bad |= out.b[dst] != (dst >> 5) * 2 + (dst & 1);
  return bad;
}

static int pack_init(HVX_Vector *ctl, int g, int v)
{
  union {
    HVX_Vector v;
    uint8_t b[128];
  } c = {Q6_V_vzero()}, in, out;
  // butterfly of offsets 1 .. 64: each stage moves a byte if the bit of its position differs from the destination's
  for (int src = 0; src < 128; src++) {
    if (src % g >= v)
      continue;
    const int dst = src / g * v + src % g;
    int pos = src;
    for (int k = 0; k < 7; k++) {
      if ((pos ^ dst) & (1 << k)) {
        pos ^= 1 << k;
        c.b[pos] |= 1 << k; // the output of the stage takes the other input
      }
    }
  }
  *ctl = c.v;
  for (int i = 0; i < 128; i++)
    in.b[i] = i;
  out.v = Q6_V_vrdelta_VV(in.v, *ctl);
  for (int i = 0; i < 128 / g * v; i++)
    if (out.b[i] != i / v * g + i % v)
      return -1;
  return 0;
}

int irx_hvx_init(void)
{
  union {
    HVX_Vector v;
    uint16_t h[64];
  } in;
  for (int i = 0; i < 64; i++)
    in.h[i] = 1 << (i % 16);
  lane_bit = in.v;
  return pack_init(&pack, 32, 24) || ilv_init(&ilv3, 3, 16) || ilv_init(&ilv9, 9, 4) || spread_init() ? -1 : 0;
}

// negates the lanes whose descrambling bit is set
// 1024 bits of the sequence, from any bit. Reads 132 bytes, maybe behind its end: the control buffer has 256 spare ones
AINL HVX_Vector scr_load(const uint32_t *scr, uint32_t bit)
{
  const uint32_t *p = scr + (bit >> 5), sh = bit & 31;
  const HVX_Vector a = vldu(p);
  return sh ? Q6_V_vor_VV(Q6_Vuw_vlsr_VuwR(a, sh), Q6_Vw_vasl_VwR(vldu(p + 1), 32 - sh)) : a;
}

// vector i % 16 of the 1024 LLRs of b
AINL HVX_Vector descramble(HVX_Vector v, HVX_Vector b, int i)
{
  const HVX_Vector h = Q6_V_vand_VV(Q6_V_vdelta_VV(Q6_V_vror_VR(b, 8 * (i & 15)), spread), lane_bit);
  const HVX_VectorPred pos = Q6_Q_vcmp_eq_VhVh(h, Q6_V_vzero());
  return Q6_V_vmux_QVV(pos, v, Q6_Vh_vsub_VhVh(Q6_V_vzero(), v));
}

// interleaves two sequences of n vectors, by groups of `step` bytes
AINL void merge(const HVX_Vector *a, const HVX_Vector *b, int n, int step, HVX_Vector *o)
{
  for (int k = 0; k < n; k++) {
    const HVX_VectorPair p = Q6_W_vshuff_VVR(b[k], a[k], -step);
    o[2 * k] = Q6_V_lo_W(p);
    o[2 * k + 1] = Q6_V_hi_W(p);
  }
}

// v[s]: see ilv_t
AINL void interleave(const ilv_t *t, int n, const HVX_Vector *in, HVX_Vector *out)
{
  HVX_Vector p[9], q[9];
  for (int s = 0; s < n; s++)
    p[s] = Q6_V_vrdelta_VV(in[s], t->perm[s]);
  for (int b = 0; 1 << b < n; b++) {
    const HVX_VectorPred m = Q6_Q_vand_VR(t->rot[b], -1);
    for (int s = 0; s < n; s++)
      q[s] = Q6_V_vmux_QVV(m, p[(s + (1 << b)) % n], p[s]);
    for (int s = 0; s < n; s++)
      p[s] = q[s];
  }
  const int M = n == 3 ? 8 : 32;
  for (int s = 0; s < n; s++)
    out[s] = p[s * M % n];
}

// 3 layers, 64QAM: 9 streams of (I, Q) pairs
AINL void order_18(const hi res[][8], HVX_Vector out[18])
{
  HVX_Vector lo[9], hi_[9];
  for (int s = 0; s < 9; s++) {
    const HVX_VectorPair p = Q6_W_vshuff_VVR(res[s / 3][s % 3 * 2 + 1], res[s / 3][s % 3 * 2], -2);
    lo[s] = Q6_V_lo_W(p);
    hi_[s] = Q6_V_hi_W(p);
  }
  interleave(&ilv9, 9, lo, out);
  interleave(&ilv9, 9, hi_, out + 9);
}

// 8 sequences of LLRs to 8 vectors of 8 REs
AINL void order_8(const HVX_Vector v[8], HVX_Vector o[8])
{
  HVX_Vector a[8], b[8];
  for (int i = 0; i < 4; i++)
    merge(&v[2 * i], &v[2 * i + 1], 1, 2, &a[2 * i]);
  for (int i = 0; i < 2; i++)
    merge(&a[4 * i], &a[4 * i + 2], 2, 4, &b[4 * i]);
  merge(&b[0], &b[4], 4, 8, o);
}

// 24 LLRs per RE: 3 groups of 8
AINL void order_24(const hi res[][8], int Qm, HVX_Vector out[24])
{
  HVX_Vector g[3][8];
  for (int k = 0; k < 3; k++) {
    HVX_Vector v[8];
    for (int i = 0; i < 8; i++)
      v[i] = res[(8 * k + i) / Qm][(8 * k + i) % Qm];
    order_8(v, g[k]);
  }
  for (int i = 0; i < 8; i++) {
    const HVX_Vector in[3] = {g[0][i], g[1][i], g[2][i]};
    interleave(&ilv3, 3, in, out + 3 * i);
  }
}

// 64 REs, the layers of each one after the other: codeword order, descrambled; n: LLRs to write
AINL void store_cw(const hi res[][8], int nl, int nb, int16_t *out, uint32_t n, const uint32_t *scr, uint32_t bit)
{
  const int Qm = 2 * nb, nq = nl * Qm, g = nl == 2 ? 16 : 32; // LLRs per RE, and with the padding
  HVX_Vector b0[32], b1[32], *v = b0, *o = b1;
  if (nq == 18)
    order_18(res, v);
  else if (nq == 24)
    order_24(res, Qm, v);
  const int merged = nq == 18 || nq == 24;
  for (int p = 0; p < g && !merged; p++)
    v[p] = p < nq ? res[p / Qm][p % Qm] : Q6_V_vzero();
  for (int w = 1; w < g && !merged; w *= 2) {
    for (int i = 0; i < g; i += 2 * w)
      merge(&v[i], &v[i + w], w, 2 * w, &o[i]);
    HVX_Vector *x = v;
    v = o;
    o = x;
  }
  if (nq == 12) { // without the padding: m bytes of each vector appended to the p bytes of acc
    const HVX_Vector ctl = pack;
    const int m = 128 / g * nq;
    HVX_Vector acc = Q6_V_vzero();
    int p = 0, k = 0;
    for (int i = 0; i < g; i++) {
      const HVX_Vector r = Q6_V_vror_VR(Q6_V_vrdelta_VV(v[i], ctl), 128 - p);
      const HVX_Vector c = Q6_V_vmux_QVV(Q6_Q_vsetq_R(p), acc, r);
      p += m;
      if (p >= 128) {
        o[k++] = c;
        acc = r;
        p -= 128;
      } else {
        acc = c;
      }
    }
    v = o;
  }
  HVX_Vector sb[2];
  sb[0] = scr ? scr_load(scr, bit) : Q6_V_vzero();
  sb[1] = scr && nq > 16 ? scr_load(scr, bit + 1024) : Q6_V_vzero();
  if (n == (uint32_t)nq * 64 && ((uintptr_t)out & 127)) {
    HVX_UVector *d = (HVX_UVector *)out;
    for (int i = 0; i < nq; i++)
      d[i] = scr ? descramble(v[i], sb[i >> 4], i) : v[i];
  } else if (n == (uint32_t)nq * 64) {
    HVX_Vector *d = (HVX_Vector *)out;
    for (int i = 0; i < nq; i++)
      d[i] = scr ? descramble(v[i], sb[i >> 4], i) : v[i];
  } else {
    HVX_Vector t[32];
    for (int i = 0; i < nq && (uint32_t)i * 64 < n; i++)
      t[i] = scr ? descramble(v[i], sb[i >> 4], i) : v[i];
    memcpy(out, t, n * sizeof(*out));
  }
}

// estimates and residuals of target layer t (nrh_seed with the channel's part precomputed)
AINL void seed(const target_t *c, hv ztr, hv zti, hv zor, hv zoi, int nb, nrh_seed_t *s)
{
  const int M = 1 << nb;
  const hv NA = hv_set1(nb == 3 ? 1.0f / 6.48074069840786f : 1.0f / 13.038404810405298f), LMAX = hv_set1((float)(M - 1));
  const hv rr = c->rr, ri = c->ri, hPt = c->hPt, hPo = c->hPo, sl = c->sl;
  s->estI = hv_fma(hv_fms(hv_mul(c->a, ztr), c->br, zor), c->bi, zoi);
  s->estQ = hv_fms(hv_fms(hv_mul(c->a, zti), c->br, zoi), c->bi, zor);
  nrh_re_t *e = &s->e;
  e->rr = rr;
  e->ri = ri;
  e->hP0 = hPt;
  e->hP1 = hPo;
  e->sl = sl;
  e->cI = nrh_clamp(nrh_round_odd(s->estI), LMAX);
  e->cQ = nrh_clamp(nrh_round_odd(s->estQ), LMAX);
  const hv x1r = hv_mul(e->cI, NA), x1i = hv_mul(e->cQ, NA);
  const hv dr = hv_sub(zor, hv_fma(hv_mul(rr, x1r), ri, x1i)), di = hv_sub(zoi, hv_fms(hv_mul(rr, x1i), ri, x1r));
  e->c2I = nrh_clamp(nrh_round_odd(hv_mul(dr, sl)), LMAX);
  e->c2Q = nrh_clamp(nrh_round_odd(hv_mul(di, sl)), LMAX);
  const hv x2r = hv_mul(e->c2I, NA), x2i = hv_mul(e->c2Q, NA);
  const hv Pt = hv_add(hPt, hPt), Po = hv_add(hPo, hPo);
  e->r1r = hv_sub(hv_fms(ztr, Pt, x1r), hv_fms(hv_mul(rr, x2r), ri, x2i));
  e->r1i = hv_sub(hv_fms(zti, Pt, x1i), hv_fma(hv_mul(rr, x2i), ri, x2r));
  e->r2r = hv_fms(dr, Po, x2r);
  e->r2i = hv_fms(di, Po, x2i);
}

// nrh_layer_window: 3x3 window, full grid on the wide REs, graded fallback of the bits the window does not span
AINL void window(const target_t *c, int any_wide, const nrh_seed_t *s, int nb, hi res[8])
{
  const int Qm = 2 * nb;
  hv l[8];
  hm u[8];
  nrh_grid(&s->e, 0, nb, l, u);
  if (any_wide) {
    const hm wide = Q6_Q_vand_VR(c->wide, -1);
    hv lf[8];
    hm uf[8];
    nrh_grid(&s->e, 1, nb, lf, uf);
    for (int p = 0; p < Qm; p++) {
      l[p] = hv_sel(wide, lf[p], l[p]);
      u[p] = hm_andnot(u[p], wide);
    }
  }
  hv aI[4], aQ[4];
  nrh_axis_llr(s->estI, c->ga, nb, aI);
  nrh_axis_llr(s->estQ, c->ga, nb, aQ);
  for (int p = 0; p < Qm; p++)
    res[p] = nrh_llr16(hv_sel(u[p], p & 1 ? aQ[p / 2] : aI[p / 2], l[p]), &c->inv);
}

// nrh_layer_l1: piecewise-linear LLRs of the MMSE estimate
AINL void linear_llr(hv estI, hv estQ, hv ga, hv inv, int nb, hi res[8])
{
  hv v[2] = {estI, estQ};
  for (int b = 0; b < nb; b++)
    for (int q = 0; q < 2; q++) {
      if (b > 0)
        v[q] = hv_sub(hv_set1((float)(1 << (nb - b))), hv_abs(v[q]));
      res[2 * b + q] = hv_trunc16(nrh_clamp(hv_mul(hv_mul(v[q], ga), inv), hv_set1(32752.0f)));
    }
}

AINL void linear(const target_t *c, hv ztr, hv zti, hv zor, hv zoi, int nb, hi res[8])
{
  linear_llr(hv_fma(hv_fms(hv_mul(c->a, ztr), c->br, zor), c->bi, zoi),
             hv_fms(hv_fms(hv_mul(c->a, zti), c->br, zoi), c->bi, zor),
             c->ga,
             c->inv.b,
             nb,
             res);
}

AINL void detect(const target_t *c, int any_wide, hv ztr, hv zti, hv zor, hv zoi, int nb, int mode, hi res[8])
{
  if (mode == NRH_L1) {
    linear(c, ztr, zti, zor, zoi, nb, res);
    return;
  }
  nrh_seed_t s;
  seed(c, ztr, zti, zor, zoi, nb, &s);
  if (mode == NRH_FULL)
    nrh_layer_full(&s, nb, &c->inv, res);
  else
    window(c, any_wide, &s, nb, res);
}

AINL void rotate(hv z[2], hv cr, hv ci) // z conj(cpe)
{
  const hv r = hv_fma(hv_mul(z[0], cr), z[1], ci);
  z[1] = hv_fms(hv_mul(z[1], cr), z[0], ci);
  z[0] = r;
}

AINL void run_2layer(const irx_hvx_job_t *j, int nb, int mode)
{
  const int Qm = 2 * nb, nb_rx = j->nb_rx;
  const int rot = !(j->cpe_r == 32767 && j->cpe_i == 0);
  const hv cr = hv_set1(j->cpe_r / 32768.0f), ci = hv_set1(j->cpe_i / 32768.0f);
  for (uint32_t re = j->re0; re < j->re1; re += NRH_N) {
    const prep2_t *c = (const prep2_t *)j->prep + re / NRH_N;
    hv z[2][2];
    z[0][0] = z[0][1] = z[1][0] = z[1][1] = Q6_V_vzero();
    for (int a = 0; a < nb_rx; a++) {
      hi y0, y1;
      load_c16(j->rx + (size_t)a * j->stride + re, &y0, &y1);
      const hv yr = hv_mul(hv_cvt(y0), c->S), yi = hv_mul(hv_cvt(y1), c->S);
      for (int l = 0; l < 2; l++) {
        z[l][0] = hv_fma(hv_fma(z[l][0], c->f[l][a][0], yr), c->f[l][a][1], yi);
        z[l][1] = hv_fms(hv_fma(z[l][1], c->f[l][a][0], yi), c->f[l][a][1], yr);
      }
    }
    if (rot)
      for (int l = 0; l < 2; l++)
        rotate(z[l], cr, ci);
    hi res[2][8];
    for (int t = 0; t < 2; t++)
      detect(&c->t[t], j->wide[re / NRH_N] >> t & 1, z[t][0], z[t][1], z[1 - t][0], z[1 - t][1], nb, mode, res[t]);
    const uint32_t left = j->length - re, n = left < NRH_N ? left : NRH_N;
    store_cw((const hi(*)[8])res, 2, nb, j->llr + (size_t)re * 2 * Qm, n * 2 * Qm, j->scramble, j->scr_bit + re * 2 * Qm);
  }
}

AINL void run_deflated(const irx_hvx_job_t *j, int nl, int nb, int mode)
{
  const int Qm = 2 * nb, nb_rx = j->nb_rx;
  const int rot = !(j->cpe_r == 32767 && j->cpe_i == 0);
  const hv cr = hv_set1(j->cpe_r / 32768.0f), ci = hv_set1(j->cpe_i / 32768.0f);
  for (uint32_t re = j->re0; re < j->re1; re += NRH_N) {
    const deflated_t *c = (const deflated_t *)j->prep + re / NRH_N * nl;
    hv y[IRX_HVX_MAX_RX_DEFL][2];
    for (int a = 0; a < nb_rx; a++) {
      hi y0, y1;
      load_c16(j->rx + (size_t)a * j->stride + re, &y0, &y1);
      y[a][0] = hv_cvt(y0);
      y[a][1] = hv_cvt(y1);
    }
    hi res[4][8];
    for (int t = 0; t < nl && mode == NRH_L1; t++) {
      const linear_t *w = (const linear_t *)j->prep + re / NRH_N * nl + t;
      hv z[2] = {Q6_V_vzero(), Q6_V_vzero()};
      for (int a = 0; a < nb_rx; a++) {
        z[0] = hv_fms(hv_fma(z[0], w->w[a][0], y[a][0]), w->w[a][1], y[a][1]);
        z[1] = hv_fma(hv_fma(z[1], w->w[a][0], y[a][1]), w->w[a][1], y[a][0]);
      }
      if (rot)
        rotate(z, cr, ci);
      linear_llr(z[0], z[1], w->ga, w->inv, nb, res[t]);
    }
    for (int t = 0; t < nl && mode != NRH_L1; t++) {
      hv z[2][2];
      z[0][0] = z[0][1] = z[1][0] = z[1][1] = Q6_V_vzero();
      for (int a = 0; a < nb_rx; a++)
        for (int l = 0; l < 2; l++) {
          z[l][0] = hv_fms(hv_fma(z[l][0], c[t].f[a][l][0], y[a][0]), c[t].f[a][l][1], y[a][1]);
          z[l][1] = hv_fma(hv_fma(z[l][1], c[t].f[a][l][0], y[a][1]), c[t].f[a][l][1], y[a][0]);
        }
      if (rot)
        for (int l = 0; l < 2; l++)
          rotate(z[l], cr, ci);
      detect(&c[t].t, j->wide[re / NRH_N] >> t & 1, z[0][0], z[0][1], z[1][0], z[1][1], nb, mode, res[t]);
    }
    const uint32_t left = j->length - re, n = left < NRH_N ? left : NRH_N, nq = nl * Qm;
    store_cw((const hi(*)[8])res, nl, nb, j->llr + (size_t)re * nq, n * nq, j->scramble, j->scr_bit + re * nq);
  }
}

#define SPEC(NB, MODE)                                    \
  static void run_2_##NB##_##MODE(const irx_hvx_job_t *j) \
  {                                                       \
    run_2layer(j, NB, MODE);                              \
  }                                                       \
  static void run_3_##NB##_##MODE(const irx_hvx_job_t *j) \
  {                                                       \
    run_deflated(j, 3, NB, MODE);                         \
  }                                                       \
  static void run_4_##NB##_##MODE(const irx_hvx_job_t *j) \
  {                                                       \
    run_deflated(j, 4, NB, MODE);                         \
  }
SPEC(3, 0)
SPEC(3, 1)
SPEC(3, 2)
SPEC(4, 0)
SPEC(4, 1)
SPEC(4, 2)

int irx_hvx_mode(int detector)
{
  // NR_IRX_DET_MMSE 0, NR_IRX_DET_LBEST 1, NR_IRX_DET_ML 3
  return detector == 0 ? NRH_L1 : detector == 1 ? NRH_WINDOW : detector == 3 ? NRH_FULL : -1;
}

irx_hvx_kernel_t irx_hvx_kernel(int nb_layers, int mod_order, int detector)
{
#define MODES(NL, NB) {run_##NL##_##NB##_0, run_##NL##_##NB##_1, run_##NL##_##NB##_2}
  static const irx_hvx_kernel_t f[3][2][3] = {{MODES(2, 3), MODES(2, 4)}, {MODES(3, 3), MODES(3, 4)}, {MODES(4, 3), MODES(4, 4)}};
  const int mode = irx_hvx_mode(detector);
  if (nb_layers < 2 || nb_layers > 4 || (mod_order != 6 && mod_order != 8) || mode < 0)
    return NULL;
  return f[nb_layers - 2][mod_order / 2 - 3][mode];
}
