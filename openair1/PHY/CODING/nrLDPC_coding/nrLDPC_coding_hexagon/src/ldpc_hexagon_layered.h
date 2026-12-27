/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \brief Layered (row by row) normalized min-sum decoder for HVX, Zc >= 128.
 *
 * Same arithmetic as the aarch64 decoder in nrLDPC_layered_neon.h, bit for bit: saturating int8 posteriors, input scaled
 * down to a target mean magnitude, check-node messages x3/4 and capped, rows whose parity bits were not received dropped.
 *
 * The posteriors of a column stay rotated the way the last row that used them left them, so an edge costs one rotation
 * by the difference of two shifts instead of a rotation and its inverse. The differences are the same in every iteration
 * but the first, where all columns still have rotation 0. Both sets are computed once and kept per worker (ldpc_lay_prog_t).
 *
 * Buffers: the posteriors L are in bn_msg, the check-node messages R in cn_msg, both in VTCM.
 * Included by ldpc_hexagon_imp.c. */

#define LDPC_LAY_MIN_Z HVX_VLEN /* below, a rotated chunk can wrap more than once: the flooding decoder takes those */
#define LDPC_LAY_MAX_ROWS 46
#define LDPC_LAY_MAX_COLS 68
#define LDPC_LAY_MAX_MSG 40 /* cap of the check-node messages */
#define LDPC_LAY_MEAN 22 /* largest mean |LLR| after the input scaling */
#define LDPC_LAY_MEAN_LOW_RATE 14 /* the same for 40 rows and more */

typedef struct {
  uint32_t L; /* byte offset of the column */
  uint16_t o[4]; /* byte offset in the column of each rotated chunk; o[NV] = o[0] */
  uint32_t r; /* valign amount, only for Z a multiple of HVX_VLEN */
} ldpc_lay_edge_t;

typedef struct {
  uint8_t valid, BG, R;
  uint16_t Z;
  int nRows; /* of the graph for this rate */
  uint16_t rowStart[LDPC_LAY_MAX_ROWS + 1];
  uint8_t col[NR_LDPC_NUM_EDGE_BG1];
  uint16_t shift[NR_LDPC_NUM_EDGE_BG1];
  int8_t ext[LDPC_LAY_MAX_ROWS]; /* column that only this row uses, -1: none */
  /* what remains after dropping the rows that were not received */
  uint64_t live;
  int nLive;
  uint8_t deg[LDPC_LAY_MAX_ROWS];
  uint16_t rot[LDPC_LAY_MAX_COLS]; /* rotation of each column after an iteration */
  ldpc_lay_edge_t e[2][NR_LDPC_NUM_EDGE_BG1]; /* first iteration, later ones */
} ldpc_lay_prog_t;

static ldpc_lay_prog_t g_lay_prog[LDPC_MAX_WORKERS];

static inline uint32_t ldpc_lay_nv(uint32_t Z)
{
  return (Z + HVX_VLEN - 1u) / HVX_VLEN;
}
/* Column distance in L. The extra vector holds a copy of the column's start when Z is not a multiple of HVX_VLEN. */
static inline uint32_t ldpc_lay_stride(uint32_t Z)
{
  return (ldpc_lay_nv(Z) + 1u) * HVX_VLEN;
}

static void ldpc_lay_graph(ldpc_lay_prog_t *p, const t_nrLDPC_lut *lut, uint8_t BG, uint16_t Z, uint8_t R)
{
  static const uint8_t deg1[NR_LDPC_NUM_CN_GROUPS_BG1] = {3, 4, 5, 6, 7, 8, 9, 10, 19};
  static const uint8_t deg2[NR_LDPC_NUM_CN_GROUPS_BG2] = {3, 4, 5, 6, 8, 10};
  const uint8_t *deg = BG == 1 ? deg1 : deg2;
  uint8_t used[LDPC_LAY_MAX_COLS] = {0};
  int e = 0, r = 0;
  /* high-degree rows first: they carry the punctured columns */
  for (int g = (BG == 1 ? NR_LDPC_NUM_CN_GROUPS_BG1 : NR_LDPC_NUM_CN_GROUPS_BG2) - 1; g >= 0; g--)
    for (int i = 0; i < lut->numCnInCnGroups[g]; i++) {
      p->rowStart[r++] = e;
      for (int j = 0; j < deg[g]; j++, e++) {
        p->col[e] = (arrPos(lut->posBnInCnProcBuf[g], j))[i];
        p->shift[e] = (arrPos(lut->circShift[g], j))[i];
        used[p->col[e]]++;
      }
    }
  p->rowStart[r] = e;
  p->nRows = r;
  for (int i = 0; i < r; i++) {
    p->ext[i] = -1;
    for (int j = p->rowStart[i]; j < p->rowStart[i + 1]; j++)
      if (used[p->col[j]] == 1)
        p->ext[i] = p->col[j];
  }
  p->BG = BG;
  p->Z = Z;
  p->R = R;
  p->live = 0; /* never a valid set of rows */
  p->valid = 1;
}

static void ldpc_lay_program(ldpc_lay_prog_t *p, uint64_t live)
{
  const uint32_t Z = p->Z, NV = ldpc_lay_nv(Z);
  memset(p->rot, 0, sizeof p->rot);
  for (int pass = 0; pass < 2; pass++) {
    ldpc_lay_edge_t *e = p->e[pass];
    int n = 0;
    for (int i = 0; i < p->nRows; i++) {
      if (!(live >> i & 1))
        continue;
      p->deg[n++] = p->rowStart[i + 1] - p->rowStart[i];
      for (int j = p->rowStart[i]; j < p->rowStart[i + 1]; j++, e++) {
        const uint32_t c = p->col[j], d = p->shift[j] >= p->rot[c] ? p->shift[j] - p->rot[c] : p->shift[j] + Z - p->rot[c];
        p->rot[c] = p->shift[j];
        e->L = c * ldpc_lay_stride(Z);
        e->r = d % HVX_VLEN;
        for (uint32_t m = 0; m < 4; m++) {
          if (Z % HVX_VLEN)
            e->o[m] = (m * HVX_VLEN + d) % Z;
          else
            e->o[m] = (d / HVX_VLEN + m) % NV * HVX_VLEN;
        }
      }
    }
    p->nLive = n;
  }
  p->live = live;
}

/* The NV vectors of an edge are unrolled by hand and in named variables: the compiler keeps arrays of them in memory. */
#define LDPC_LAY_V(X) \
  X(0);               \
  if (NV > 1) {       \
    X(1);             \
  }                   \
  if (NV > 2) {       \
    X(2);             \
  }

/* One iteration. AL: Z is a multiple of HVX_VLEN. FIRST: the check-node messages are still zero. Returns the or of the
 * parity checks in the sign bits of fail[], as seen by each row before it updates the posteriors. */
__attribute__((always_inline)) static inline void ldpc_lay_iter_body(const ldpc_lay_prog_t *restrict p,
                                                                     int8_t *restrict L,
                                                                     int8_t *restrict R,
                                                                     HVX_Vector *restrict fail,
                                                                     const int NV,
                                                                     const int AL,
                                                                     const int FIRST)
{
  const HVX_Vector zero = Q6_V_vzero(), v127 = Q6_Vb_vsplat_R(127), cap = Q6_Vb_vsplat_R(LDPC_LAY_MAX_MSG);
  const uint32_t Z = p->Z;
  const ldpc_lay_edge_t *restrict e = p->e[!FIRST];
  HVX_Vector bad0 = zero, bad1 = zero, bad2 = zero;
  for (int i = 0; i < p->nLive; i++) {
    const int d = p->deg[i];
    HVX_Vector min1_0 = v127, min1_1 = v127, min1_2 = v127, min2_0 = v127, min2_1 = v127, min2_2 = v127;
    HVX_Vector sx0 = zero, sx1 = zero, sx2 = zero, px0 = zero, px1 = zero, px2 = zero;
    const HVX_Vector *restrict Rr = (const HVX_Vector *)R;
    for (int j = 0; j < d; j++) {
      HVX_Vector *restrict Lj = (HVX_Vector *)(L + e[j].L);
      HVX_Vector q0 = zero, q1 = zero, q2 = zero;
      if (AL) {
        const uint32_t r = e[j].r;
        const HVX_Vector v0 = *(const HVX_Vector *)((int8_t *)Lj + e[j].o[0]);
        const HVX_Vector v1 = NV > 1 ? *(const HVX_Vector *)((int8_t *)Lj + e[j].o[1]) : v0;
        const HVX_Vector v2 = NV > 2 ? *(const HVX_Vector *)((int8_t *)Lj + e[j].o[2]) : v0;
        q0 = Q6_V_valign_VVR(v1, v0, r);
        if (NV > 1)
          q1 = Q6_V_valign_VVR(v2, v1, r);
        if (NV > 2)
          q2 = Q6_V_valign_VVR(v0, v2, r);
      } else {
#define X(m) q##m = *(const HVX_UVector *)((int8_t *)Lj + e[j].o[m])
        LDPC_LAY_V(X)
#undef X
      }
#define X(m)                                                             \
  px##m = Q6_V_vxor_VV(px##m, q##m);                                     \
  const HVX_Vector t##m = FIRST ? q##m : Q6_Vb_vsub_VbVb_sat(q##m, *Rr); \
  Rr++;                                                                  \
  Lj[m] = t##m; /* in place: pass 2 finishes it */                       \
  sx##m = Q6_V_vxor_VV(sx##m, t##m);                                     \
  const HVX_Vector a##m = Q6_Vb_vabs_Vb_sat(t##m);                       \
  min2_##m = Q6_Vub_vmin_VubVub(min2_##m, Q6_Vub_vmax_VubVub(min1_##m, a##m)); \
  min1_##m = Q6_Vub_vmin_VubVub(min1_##m, a##m)
      LDPC_LAY_V(X)
#undef X
    }
    HVX_Vector m1_0 = zero, m1_1 = zero, m1_2 = zero, m2_0 = zero, m2_1 = zero, m2_2 = zero;
#define X(m)                                                                                               \
  bad##m = Q6_V_vor_VV(bad##m, px##m);                                                                     \
  m1_##m = Q6_Vub_vmin_VubVub(Q6_Vb_vsub_VbVb(min1_##m, Q6_Vub_vlsr_VubR(min1_##m, 2)), cap); \
  m2_##m = Q6_Vub_vmin_VubVub(Q6_Vb_vsub_VbVb(min2_##m, Q6_Vub_vlsr_VubR(min2_##m, 2)), cap)
    LDPC_LAY_V(X)
#undef X
    HVX_Vector *restrict Rw = (HVX_Vector *)R;
    for (int j = 0; j < d; j++) {
      HVX_Vector *restrict Lj = (HVX_Vector *)(L + e[j].L);
      HVX_Vector first = zero;
#define X(m)                                                                                               \
  const HVX_Vector t##m = Lj[m];                                                                           \
  const HVX_Vector g##m = Q6_V_vmux_QVV(Q6_Q_vcmp_eq_VbVb(Q6_Vb_vabs_Vb_sat(t##m), min1_##m), m2_##m, m1_##m); \
  const HVX_VectorPred n##m = Q6_Q_vcmp_gt_VbVb(zero, Q6_V_vxor_VV(sx##m, t##m));                          \
  const HVX_Vector rn##m = Q6_V_vmux_QVV(n##m, Q6_Vb_vsub_VbVb(zero, g##m), g##m);                         \
  const HVX_Vector l##m = Q6_Vb_vadd_VbVb_sat(t##m, rn##m);                                                \
  *Rw++ = rn##m;                                                                                           \
  Lj[m] = l##m;                                                                                            \
  if (m == 0)                                                                                              \
  first = l##m
      LDPC_LAY_V(X)
#undef X
      if (!AL)
        *(HVX_UVector *)((int8_t *)Lj + Z) = first;
    }
    e += d;
    R = (int8_t *)Rw;
  }
#define X(m) fail[m] = bad##m
  LDPC_LAY_V(X)
#undef X
}

LDPC_KERNEL static void ldpc_lay_iter(const ldpc_lay_prog_t *p, int8_t *L, int8_t *R, HVX_Vector *fail, int first)
{
  switch (p->Z) {
    case 384:
      first ? ldpc_lay_iter_body(p, L, R, fail, 3, 1, 1) : ldpc_lay_iter_body(p, L, R, fail, 3, 1, 0);
      break;
    case 256:
      first ? ldpc_lay_iter_body(p, L, R, fail, 2, 1, 1) : ldpc_lay_iter_body(p, L, R, fail, 2, 1, 0);
      break;
    case 128:
      first ? ldpc_lay_iter_body(p, L, R, fail, 1, 1, 1) : ldpc_lay_iter_body(p, L, R, fail, 1, 1, 0);
      break;
    default:
      if (p->Z > 256)
        first ? ldpc_lay_iter_body(p, L, R, fail, 3, 0, 1) : ldpc_lay_iter_body(p, L, R, fail, 3, 0, 0);
      else
        first ? ldpc_lay_iter_body(p, L, R, fail, 2, 0, 1) : ldpc_lay_iter_body(p, L, R, fail, 2, 0, 0);
  }
}

static inline int ldpc_lay_any(HVX_Vector v)
{
  for (int s = 64; s >= 4; s >>= 1)
    v = Q6_V_vor_VV(v, Q6_V_vror_VR(v, s));
  return Q6_R_vextract_VR(v, 0) != 0;
}

/* Columns with at least one non-zero LLR among the extension columns, as the set of rows to keep. */
static uint64_t ldpc_lay_live(const ldpc_lay_prog_t *p, const int8_t *llr)
{
  const uint32_t Z = p->Z, NV = ldpc_lay_nv(Z);
  const HVX_VectorPred qt = Q6_Q_vsetq2_R(Z - (NV - 1) * HVX_VLEN);
  uint64_t live = 0;
  for (int i = 0; i < p->nRows; i++) {
    int any = 1;
    const int8_t *s = llr + (p->ext[i] < 0 ? 0 : p->ext[i]) * Z;
    uint32_t w = 1;
    if (p->ext[i] >= 0)
      memcpy(&w, s, sizeof w); /* nearly always enough for a received column */
    if (!w) {
      HVX_Vector o = Q6_V_vand_QV(qt, *(const HVX_UVector *)(s + (NV - 1) * HVX_VLEN));
      for (uint32_t m = 0; m + 1 < NV; m++)
        o = Q6_V_vor_VV(o, *(const HVX_UVector *)(s + m * HVX_VLEN));
      any = ldpc_lay_any(o);
    }
    live |= (uint64_t)any << i;
  }
  return live;
}

static uint32_t ldpc_lay_sum(HVX_Vector v)
{
  uint32_t w[HVX_VLEN / 4] __attribute__((aligned(HVX_VLEN))), s = 0;
  *(HVX_Vector *)w = v;
  for (int i = 0; i < HVX_VLEN / 4; i++)
    s += w[i];
  return s;
}

/* Channel LLRs to the columns of L, scaled down to the target mean magnitude over the received (non-zero) ones. Reads up
 * to one vector past numLLR when Z is not a multiple of HVX_VLEN. */
LDPC_KERNEL static void ldpc_lay_input(int8_t *L, const int8_t *llr, uint32_t numLLR, uint32_t Z, uint32_t target)
{
  const HVX_Vector zero = Q6_V_vzero();
  HVX_Vector acc = zero, nz = zero;
  for (uint32_t i = 0; i < numLLR; i += HVX_VLEN) {
    HVX_Vector x = *(const HVX_UVector *)(llr + i);
    if (numLLR - i < HVX_VLEN)
      x = Q6_V_vand_QV(Q6_Q_vsetq2_R(numLLR - i), x);
    acc = Q6_Vuw_vrmpyacc_VuwVubRub(acc, Q6_Vb_vabs_Vb_sat(x), 0x01010101);
    nz = Q6_Vuw_vrmpyacc_VuwVubRub(nz, Q6_V_vand_QnR(Q6_Q_vcmp_eq_VbVb(x, zero), 0x01010101), 0x01010101);
  }
  const uint32_t sum = ldpc_lay_sum(acc), n = ldpc_lay_sum(nz);
  const int scale = sum > target * n;
  const HVX_Vector f = Q6_Vb_vsplat_R(scale ? 256u * target * n / sum : 0); /* <= 255 */
  const HVX_Vector half = Q6_Vh_vsplat_R(128);
  const uint32_t stride = ldpc_lay_stride(Z);
  for (uint32_t c = 0; c < numLLR / Z; c++, L += stride, llr += Z) {
    for (uint32_t m = 0; m * HVX_VLEN < Z; m++) {
      HVX_Vector x = *(const HVX_UVector *)(llr + m * HVX_VLEN);
      if (scale) {
        const HVX_VectorPair w = Q6_Wh_vmpy_VubVb(f, x);
        /* (f * x + 128) >> 8: the high bytes (the narrowing vasr only shifts by up to 7) */
        x = Q6_Vb_vshuffo_VbVb(Q6_Vh_vadd_VhVh(Q6_V_hi_W(w), half), Q6_Vh_vadd_VhVh(Q6_V_lo_W(w), half));
      }
      ((HVX_Vector *)L)[m] = x;
    }
    if (Z % HVX_VLEN)
      *(HVX_UVector *)(L + Z) = *(HVX_Vector *)L;
  }
}

/* The first ncol columns, rotated back, packed Z bytes apart. out needs HVX_VLEN bytes of slack. */
LDPC_KERNEL static void ldpc_lay_output(int8_t *out, const int8_t *L, const ldpc_lay_prog_t *p, uint32_t ncol)
{
  const uint32_t Z = p->Z, NV = ldpc_lay_nv(Z), stride = ldpc_lay_stride(Z);
  for (uint32_t c = 0; c < ncol; c++, L += stride, out += Z) {
    const uint32_t d = p->rot[c] ? Z - p->rot[c] : 0;
    if (Z % HVX_VLEN) {
      for (uint32_t m = 0; m < NV; m++)
        hvx_store_partial(out + m * HVX_VLEN, *(const HVX_UVector *)(L + (m * HVX_VLEN + d) % Z), Z - m * HVX_VLEN);
    } else {
      const HVX_Vector *v = (const HVX_Vector *)L;
      uint32_t b = d / HVX_VLEN;
      for (uint32_t m = 0; m < NV; m++) {
        const uint32_t b1 = b + 1 == NV ? 0 : b + 1;
        ((HVX_UVector *)out)[m] = Q6_V_valign_VVR(v[b1], v[b], d);
        b = b1;
      }
    }
  }
}

/* Decode one code block. Stops on the CRC when there is one the DSP can check, else when all rows' parity holds.
 * Only the first ncol columns of the posteriors go to out. Returns the number of iterations; with a CRC, numMaxIter means
 * that it failed, and a block that passes in the last iteration reports one less. The bits checked stay in w->crc_bits. */
static int32_t ldpc_layered_core(const int8_t *p_llr,
                                 int8_t *out,
                                 uint32_t numLLR,
                                 uint32_t ncol,
                                 const t_nrLDPC_lut *p_lut,
                                 uint8_t BG,
                                 uint16_t Z,
                                 uint8_t R,
                                 uint8_t numMaxIter,
                                 ldpc_worker_t *w,
                                 uint16_t Kprime,
                                 uint8_t crc_type,
                                 uint32_t *phase_us)
{
  /* the heap fallback buffers are not aligned, but have HVX_VLEN bytes of slack */
  int8_t *L = (int8_t *)(((uintptr_t)w->bn_msg + HVX_VLEN - 1u) & ~(uintptr_t)(HVX_VLEN - 1u));
  int8_t *msg = (int8_t *)(((uintptr_t)w->cn_msg + HVX_VLEN - 1u) & ~(uintptr_t)(HVX_VLEN - 1u));
  ldpc_lay_prog_t *p = &g_lay_prog[w - g_workers];

  uint64_t t0 = HAP_perf_get_time_us();
  if (Z % HVX_VLEN && p_llr != w->cn_msg) { /* the vector loads run past the end: not on the caller's buffer */
    hvx_memcpy(w->llrRes, p_llr, numLLR);
    p_llr = w->llrRes;
  }
  if (!p->valid || p->BG != BG || p->Z != Z || p->R != R)
    ldpc_lay_graph(p, p_lut, BG, Z, R);
  const uint64_t live = ldpc_lay_live(p, p_llr);
  if (p->live != live)
    ldpc_lay_program(p, live);
  ldpc_lay_input(L, p_llr, numLLR, Z, p->nLive >= 40 ? LDPC_LAY_MEAN_LOW_RATE : LDPC_LAY_MEAN);
  uint64_t t1 = HAP_perf_get_time_us();
  phase_us[LDPC_PHASE_SCATTER] += (uint32_t)(t1 - t0);

  const int use_crc = Kprime > 0u && Kprime <= numLLR && crc_type <= 1u;
  if (use_crc)
    ldpc_crc_tabs_init();
  int32_t it = 0;
  int done = 0, have_out = 0;
  while (it < (int32_t)numMaxIter && !done) {
    HVX_Vector fail[3];
    t0 = HAP_perf_get_time_us();
    ldpc_lay_iter(p, L, msg, fail, it == 0);
    t1 = HAP_perf_get_time_us();
    phase_us[LDPC_PHASE_CNPROC] += (uint32_t)(t1 - t0);
    it++;
    if (use_crc) {
      if (it < LDPC_CRC_FIRST_ITER && it < (int32_t)numMaxIter)
        continue;
      ldpc_lay_output(out, L, p, ncol);
      have_out = 1;
      t0 = HAP_perf_get_time_us();
      phase_us[LDPC_PHASE_GATHER] += (uint32_t)(t0 - t1);
      ldpc_llr2bits(w->crc_bits, out, Kprime);
      done = ldpc_check_crc24(w->crc_bits, Kprime, crc_type);
      phase_us[LDPC_PHASE_TERMTEST] += (uint32_t)(HAP_perf_get_time_us() - t0);
    } else {
      const uint32_t NV = ldpc_lay_nv(Z);
      HVX_Vector o = Q6_V_vand_QV(Q6_Q_vsetq2_R(Z - (NV - 1) * HVX_VLEN), fail[NV - 1]);
      for (uint32_t m = 0; m + 1 < NV; m++)
        o = Q6_V_vor_VV(o, fail[m]);
      done = !ldpc_lay_any(Q6_V_vand_VV(o, Q6_Vb_vsplat_R(0x80)));
    }
  }
  if (!have_out) {
    t0 = HAP_perf_get_time_us();
    ldpc_lay_output(out, L, p, ncol);
    phase_us[LDPC_PHASE_GATHER] += (uint32_t)(HAP_perf_get_time_us() - t0);
  }
  if (use_crc)
    return done ? (it < numMaxIter ? it : numMaxIter - 1) : numMaxIter;
  return it;
}
