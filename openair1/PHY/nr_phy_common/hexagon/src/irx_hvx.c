/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * 2-layer 64/256QAM inner RX on HVX, 64 REs at a time. irx_hvx_prep: what depends on the channel estimate alone (matched
 * filter, Gram, the divisions of the detector), once per estimate. The kernels: matched filter of a symbol, detector
 * (nr_lbest_f16_core.h), layer demap and
 * descrambling. No VTCM, which the LDPC decoder may hold.
 */

#include <string.h>
#include "nrh_hvx_layer.h"
#include "nr_lbest_f16_core.h"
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

// one block of REs of a channel estimate. Units: 2^k of the int16 compensation units per RE, max(P0, P1) in [8, 16)
struct irx_hvx_prep {
  hv S; // scale of the received samples
  hv f[2][8][2]; // conj(h) scaled, [layer][antenna]
  // per target layer t, o the other one, rho = h_t^H h_o
  struct {
    hv hPt; // P_t / 2
    hv ri; // Im rho (Re rho: rr)
    hv a, br, bi; // unbiased MMSE estimate of the levels: a z_t - b z_o
    hv sl; // sqrt(K) / P_o
    hv ga; // Peff / (2 K), times the first factor of the LLR scale for the MMSE LLRs
    HVX_Vector wide; // lanes of the REs that take the full grid
  } t[2];
  hv rr;
  hsc inv; // back to the int16 units
};

size_t irx_hvx_prep_size(void)
{
  return sizeof(struct irx_hvx_prep);
}

AINL int prep_block(const irx_hvx_prep_job_t *j, uint32_t re, int nb, const hlam_t *lp, struct irx_hvx_prep *o)
{
  const int nb_rx = j->nb_rx;
  const float sqK = nb == 3 ? 6.48074069840786f : 13.038404810405298f, K = nb == 3 ? 42.0f : 170.0f;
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
  o->rr = rr;
  o->inv = nrh_llr_scale(nb == 3 ? hi_add(k, hi_set1(1)) : k); // 64QAM: with the one-bit cooling of nr_compute_ML_llr
  int any = 0;
  // as nrh_seed
  const hv FLOOR = hv_set1(1.0f / 256.0f), ZERO = hv_set1(0.0f), SK = hv_set1(sqK), HALF = hv_set1(0.5f);
  const hv lame = hv_fma(hv_lam(lp, k), hv_set1(0.5f * NR_2LAYER_CSI_EPS), hv_add(P[0], P[1]));
  const hv rho2 = hv_fma(hv_mul(rr, rr), ri, ri);
  for (int t = 0; t < 2; t++) {
    const hv Pt = P[t], Po = P[1 - t];
    const hv P1s = hv_add(Po, lame);
    const hv det = hv_max(hv_sub(hv_mul(Pt, P1s), rho2), FLOOR);
    const hv idet = hv_div(SK, det);
    o->t[t].hPt = hv_mul(HALF, Pt);
    o->t[t].ri = t ? hv_neg(ri) : ri;
    o->t[t].a = hv_mul(P1s, idet);
    o->t[t].br = hv_mul(rr, idet);
    o->t[t].bi = hv_mul(o->t[t].ri, idet);
    o->t[t].sl = hv_sel(hv_eq(Po, ZERO), ZERO, hv_div(SK, Po));
    const hv g = hv_mul(hv_set1((j->mode == NRH_L1 ? 2.0f : 0.5f) / K), hv_div(det, hv_max(P1s, FLOOR)));
    o->t[t].ga = j->mode == NRH_L1 ? hv_mul(g, o->inv.a) : g;
    const hm w = hv_lt(det, hv_mul(hv_set1(nb == 4 ? NR_LBEST_WIDE_SINR256 : NR_LBEST_WIDE_SINR64), hv_mul(lame, P1s)));
    o->t[t].wide = Q6_V_vand_QR(w, -1);
    if (j->mode == NRH_WINDOW && hm_any(w))
      any |= 1 << t;
  }
  return any;
}

void irx_hvx_prep(const irx_hvx_prep_job_t *j)
{
  const hlam_t lp = hv_lam_prep(j->lambda);
  if (j->mod_order == 6)
    for (uint32_t re = j->re0; re < j->re1; re += NRH_N)
      j->wide[re / NRH_N] = prep_block(j, re, 3, &lp, &j->prep[re / NRH_N]);
  else
    for (uint32_t re = j->re0; re < j->re1; re += NRH_N)
      j->wide[re / NRH_N] = prep_block(j, re, 4, &lp, &j->prep[re / NRH_N]);
}

// control of the vrdelta that packs the first 12 of every 16 halfwords
static HVX_Vector pack12;
static HVX_Vector lane_bit; // 1 << (lane % 16)

int irx_hvx_init(void)
{
  union {
    HVX_Vector v;
    uint8_t b[128];
    uint16_t h[64];
  } c = {Q6_V_vzero()}, in, out;
  // butterfly of offsets 1 .. 64: each stage moves a byte if the bit of its position differs from the destination's
  for (int src = 0; src < 128; src++) {
    if (src % 32 >= 24)
      continue;
    const int dst = src / 32 * 24 + src % 32;
    int pos = src;
    for (int k = 0; k < 7; k++) {
      if ((pos ^ dst) & (1 << k)) {
        pos ^= 1 << k;
        c.b[pos] |= 1 << k; // the output of the stage takes the other input
      }
    }
  }
  pack12 = c.v;
  for (int i = 0; i < 128; i++)
    in.b[i] = i;
  out.v = Q6_V_vrdelta_VV(in.v, pack12);
  for (int i = 0; i < 96; i++)
    if (out.b[i] != i / 24 * 32 + i % 24)
      return -1;
  for (int i = 0; i < 64; i++)
    in.h[i] = 1 << (i % 16);
  lane_bit = in.v;
  return 0;
}

// negates the lanes whose descrambling bit is set
AINL HVX_Vector descramble(HVX_Vector v, const uint32_t *scr, uint32_t bit)
{
  const uint32_t w = bit >> 5, sh = bit & 31;
  uint64_t b = (scr[w] | (uint64_t)scr[w + 1] << 32) >> sh;
  if (sh)
    b |= (uint64_t)scr[w + 2] << (64 - sh);
  const HVX_Vector lo = Q6_Vh_vdeal_Vh(Q6_V_vsplat_R((uint32_t)b)), hi_ = Q6_Vh_vdeal_Vh(Q6_V_vsplat_R((uint32_t)(b >> 32)));
  const HVX_Vector h = Q6_V_vand_VV(Q6_Vh_vpacke_VwVw(hi_, lo), lane_bit); // 16 lanes per halfword of b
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

// 64 REs, layer 0 then layer 1 of each: codeword order, descrambled; n: LLRs to write
AINL void store_cw(const hi res[2][8], int nb, int16_t *out, uint32_t n, const uint32_t *scr, uint32_t bit)
{
  const int Qm = 2 * nb;
  HVX_Vector v[16], s1[16], s2[16], s3[16], o[16];
  for (int p = 0; p < 16; p++)
    v[p] = p < Qm ? res[0][p] : p < 2 * Qm ? res[1][p - Qm] : Q6_V_vzero();
  for (int i = 0; i < 8; i++)
    merge(&v[2 * i], &v[2 * i + 1], 1, 2, &s1[2 * i]);
  for (int i = 0; i < 4; i++)
    merge(&s1[4 * i], &s1[4 * i + 2], 2, 4, &s2[4 * i]);
  for (int i = 0; i < 2; i++)
    merge(&s2[8 * i], &s2[8 * i + 4], 4, 8, &s3[8 * i]);
  merge(&s3[0], &s3[8], 8, 16, o);
  int nv = 16;
  if (nb == 3) { // 12 of 16 lanes per RE: 48 per vector, then 4 vectors to 3
    nv = 12;
    const HVX_VectorPred q96 = Q6_Q_vsetq_R(96), q64 = Q6_Q_vsetq_R(64), q32 = Q6_Q_vsetq_R(32);
    for (int i = 0; i < 4; i++) {
      const HVX_Vector a = Q6_V_vrdelta_VV(o[4 * i], pack12);
      const HVX_Vector b = Q6_V_vror_VR(Q6_V_vrdelta_VV(o[4 * i + 1], pack12), 32);
      const HVX_Vector c = Q6_V_vror_VR(Q6_V_vrdelta_VV(o[4 * i + 2], pack12), 64);
      const HVX_Vector d = Q6_V_vror_VR(Q6_V_vrdelta_VV(o[4 * i + 3], pack12), 96);
      v[3 * i] = Q6_V_vmux_QVV(q96, a, b);
      v[3 * i + 1] = Q6_V_vmux_QVV(q64, b, c);
      v[3 * i + 2] = Q6_V_vmux_QVV(q32, c, d);
    }
  }
  const HVX_Vector *w = nb == 3 ? v : o;
  if (n == (uint32_t)nv * 64) {
    HVX_Vector *d = (HVX_Vector *)out;
    for (int i = 0; i < nv; i++)
      d[i] = scr ? descramble(w[i], scr, bit + 64 * i) : w[i];
  } else {
    HVX_Vector t[16];
    for (int i = 0; i < nv && (uint32_t)i * 64 < n; i++)
      t[i] = scr ? descramble(w[i], scr, bit + 64 * i) : w[i];
    memcpy(out, t, n * sizeof(*out));
  }
}

// estimates and residuals of target layer t (nrh_seed with the channel's part precomputed)
AINL void seed(const struct irx_hvx_prep *c, int t, hv ztr, hv zti, hv zor, hv zoi, int nb, nrh_seed_t *s)
{
  const int M = 1 << nb;
  const hv NA = hv_set1(nb == 3 ? 1.0f / 6.48074069840786f : 1.0f / 13.038404810405298f), LMAX = hv_set1((float)(M - 1));
  const hv rr = c->rr, ri = c->t[t].ri, hPt = c->t[t].hPt, hPo = c->t[1 - t].hPt, sl = c->t[t].sl;
  s->estI = hv_fma(hv_fms(hv_mul(c->t[t].a, ztr), c->t[t].br, zor), c->t[t].bi, zoi);
  s->estQ = hv_fms(hv_fms(hv_mul(c->t[t].a, zti), c->t[t].br, zoi), c->t[t].bi, zor);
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
AINL void window(const struct irx_hvx_prep *c, int t, int any_wide, const nrh_seed_t *s, int nb, hi res[8])
{
  const int Qm = 2 * nb;
  hv l[8];
  hm u[8];
  nrh_grid(&s->e, 0, nb, l, u);
  if (any_wide) {
    const hm wide = Q6_Q_vand_VR(c->t[t].wide, -1);
    hv lf[8];
    hm uf[8];
    nrh_grid(&s->e, 1, nb, lf, uf);
    for (int p = 0; p < Qm; p++) {
      l[p] = hv_sel(wide, lf[p], l[p]);
      u[p] = hm_andnot(u[p], wide);
    }
  }
  hv aI[4], aQ[4];
  nrh_axis_llr(s->estI, c->t[t].ga, nb, aI);
  nrh_axis_llr(s->estQ, c->t[t].ga, nb, aQ);
  for (int p = 0; p < Qm; p++)
    res[p] = nrh_llr16(hv_sel(u[p], p & 1 ? aQ[p / 2] : aI[p / 2], l[p]), &c->inv);
}

// nrh_layer_l1: piecewise-linear LLRs of the MMSE estimate
AINL void linear(const struct irx_hvx_prep *c, int t, hv ztr, hv zti, hv zor, hv zoi, int nb, hi res[8])
{
  hv v[2] = {hv_fma(hv_fms(hv_mul(c->t[t].a, ztr), c->t[t].br, zor), c->t[t].bi, zoi),
             hv_fms(hv_fms(hv_mul(c->t[t].a, zti), c->t[t].br, zoi), c->t[t].bi, zor)};
  for (int b = 0; b < nb; b++)
    for (int q = 0; q < 2; q++) {
      if (b > 0)
        v[q] = hv_sub(hv_set1((float)(1 << (nb - b))), hv_abs(v[q]));
      res[2 * b + q] = hv_trunc16(nrh_clamp(hv_mul(hv_mul(v[q], c->t[t].ga), c->inv.b), hv_set1(32752.0f)));
    }
}

AINL void run_2layer(const irx_hvx_job_t *j, int nb, int mode)
{
  const int Qm = 2 * nb, nb_rx = j->nb_rx;
  const int rot = !(j->cpe_r == 32767 && j->cpe_i == 0);
  const hv cr = hv_set1(j->cpe_r / 32768.0f), ci = hv_set1(j->cpe_i / 32768.0f);
  for (uint32_t re = j->re0; re < j->re1; re += NRH_N) {
    const struct irx_hvx_prep *c = &j->prep[re / NRH_N];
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
    if (rot) // y conj(cpe)
      for (int l = 0; l < 2; l++) {
        const hv r = hv_fma(hv_mul(z[l][0], cr), z[l][1], ci);
        z[l][1] = hv_fms(hv_mul(z[l][1], cr), z[l][0], ci);
        z[l][0] = r;
      }
    hi res[2][8];
    for (int t = 0; t < 2; t++) {
      if (mode == NRH_L1) {
        linear(c, t, z[t][0], z[t][1], z[1 - t][0], z[1 - t][1], nb, res[t]);
      } else {
        nrh_seed_t s;
        seed(c, t, z[t][0], z[t][1], z[1 - t][0], z[1 - t][1], nb, &s);
        if (mode == NRH_FULL)
          nrh_layer_full(&s, nb, &c->inv, res[t]);
        else
          window(c, t, j->wide[re / NRH_N] >> t & 1, &s, nb, res[t]);
      }
    }
    const uint32_t left = j->length - re, n = left < NRH_N ? left : NRH_N;
    store_cw((const hi(*)[8])res, nb, j->llr + (size_t)re * 2 * Qm, n * 2 * Qm, j->scramble, j->scr_bit + re * 2 * Qm);
  }
}

#define SPEC(NB, MODE)                                  \
  static void run_##NB##_##MODE(const irx_hvx_job_t *j) \
  {                                                     \
    run_2layer(j, NB, MODE);                            \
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
  static const irx_hvx_kernel_t f[2][3] = {{run_3_0, run_3_1, run_3_2}, {run_4_0, run_4_1, run_4_2}};
  const int mode = irx_hvx_mode(detector);
  return nb_layers == 2 && (mod_order == 6 || mod_order == 8) && mode >= 0 ? f[mod_order / 2 - 3][mode] : NULL;
}
