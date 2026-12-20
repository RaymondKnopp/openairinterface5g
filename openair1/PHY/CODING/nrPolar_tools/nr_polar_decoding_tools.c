/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */
#include <assert.h>
#include "PHY/CODING/nrPolar_tools/nr_polar_defs.h"
#include "PHY/sse_intrin.h"

// #define DEBUG_NEW_IMPL 1

static inline void updateBit(uint8_t listSize,
                             uint16_t row,
                             uint16_t col,
                             uint16_t xlen,
                             uint8_t ylen,
                             int zlen,
                             uint8_t bit[xlen][ylen][zlen],
                             uint8_t bitU[xlen][ylen])
{
  const uint offset = (xlen / (pow(2, (ylen - col))));

  for (uint i = 0; i < listSize; i++) {
    if (((row) % (2 * offset)) >= offset) {
      if (bitU[row][col - 1] == 0)
        updateBit(listSize, row, (col - 1), xlen, ylen, zlen, bit, bitU);
      bit[row][col][i] = bit[row][col - 1][i];
    } else {
      if (bitU[row][col - 1] == 0)
        updateBit(listSize, row, (col - 1), xlen, ylen, zlen, bit, bitU);
      if (bitU[row + offset][col - 1] == 0)
        updateBit(listSize, (row + offset), (col - 1), xlen, ylen, zlen, bit, bitU);
      bit[row][col][i] = ((bit[row][col - 1][i] + bit[row + offset][col - 1][i]) % 2);
    }
  }

  bitU[row][col] = 1;
}

static inline void
computeLLR(uint16_t row, uint16_t col, uint8_t i, uint16_t offset, int xlen, int ylen, int zlen, double llr[xlen][ylen][zlen])
{
  double a = llr[row][col + 1][i];
  double b = llr[row + offset][col + 1][i];
  llr[row][col][i] = log((exp(a + b) + 1) / (exp(a) + exp(b))); // eq. (8a)
}

void updateLLR(uint8_t listSize,
               uint16_t row,
               uint16_t col,
               uint16_t xlen,
               uint8_t ylen,
               int zlen,
               double llr[xlen][ylen][zlen],
               uint8_t llrU[xlen][ylen],
               uint8_t bit[xlen][ylen][zlen],
               uint8_t bitU[xlen][ylen])
{
  const uint offset = (xlen / (pow(2, (ylen - col - 1))));
  for (uint i = 0; i < listSize; i++) {
    if ((row % (2 * offset)) >= offset) {
      if (bitU[row - offset][col] == 0)
        updateBit(listSize, (row - offset), col, xlen, ylen, zlen, bit, bitU);
      if (llrU[row - offset][col + 1] == 0)
        updateLLR(listSize, (row - offset), (col + 1), xlen, ylen, zlen, llr, llrU, bit, bitU);
      if (llrU[row][col + 1] == 0)
        updateLLR(listSize, row, (col + 1), xlen, ylen, zlen, llr, llrU, bit, bitU);
      llr[row][col][i] = (pow((-1), bit[row - offset][col][i]) * llr[row - offset][col + 1][i]) + llr[row][col + 1][i];
    } else {
      if (llrU[row][col + 1] == 0)
        updateLLR(listSize, row, (col + 1), xlen, ylen, zlen, llr, llrU, bit, bitU);
      if (llrU[row + offset][col + 1] == 0)
        updateLLR(listSize, (row + offset), (col + 1), xlen, ylen, zlen, llr, llrU, bit, bitU);
      computeLLR(row, col, i, offset, xlen, ylen, zlen, llr);
    }
  }
  llrU[row][col] = 1;

  //	printf("LLR (a %f, b %f): llr[%d][%d] %f\n",32*a,32*b,col,row,32*llr[col][row]);
}

void updatePathMetric(double *pathMetric,
                      uint8_t listSize,
                      uint8_t bitValue,
                      uint16_t row,
                      int xlen,
                      int ylen,
                      int zlen,
                      double llr[xlen][ylen][zlen])
{
  const int multiplier = (2 * bitValue) - 1;
  for (uint i = 0; i < listSize; i++)
    pathMetric[i] += log(1 + exp(multiplier * llr[row][0][i])); // eq. (11b)
}

void updatePathMetric2(double *pathMetric,
                       uint8_t listSize,
                       uint16_t row,
                       int xlen,
                       int ylen,
                       int zlen,
                       double llr[xlen][ylen][zlen])
{
  double tempPM[listSize];
  memcpy(tempPM, pathMetric, (sizeof(double) * listSize));

  uint bitValue = 0;
  int multiplier = (2 * bitValue) - 1;
  for (uint i = 0; i < listSize; i++)
    pathMetric[i] += log(1 + exp(multiplier * llr[row][0][i])); // eq. (11b)

  bitValue = 1;
  multiplier = (2 * bitValue) - 1;
  for (uint i = listSize; i < 2 * listSize; i++)
    pathMetric[i] = tempPM[(i - listSize)] + log(1 + exp(multiplier * llr[row][0][(i - listSize)])); // eq. (11b)
}

// SC decoder of polar_decoder_int16, in its Fast-SSC form: subtrees that are rate 0, rate 1, repetition or single
// parity check are decoded at their root instead of bit by bit, and the tree walk is unrolled once, when the tree is
// built, into a list of operations on the node buffers (only the operations that do something, with their sizes and
// buffers resolved). The rate-0 and repetition nodes give the SC decisions; rate 1 gives them too unless an LLR is 0;
// the single parity check node is decoded ML (SC is not).
// LLRs (alpha) are int16, positive for bit 0. Bits (beta) are int8, +1 for bit 1, -1 for bit 0.

static decoder_node_t *new_decoder_node(simde__m256i **buffer, const int level, const int first_leaf_index, const int type)
{
  int leaf_sz = 1 << level;
  // we will use SIMD128 minimum
  leaf_sz = (leaf_sz + 7) & ~7;
  if (leaf_sz > 15) // we will use SIMD256
    leaf_sz = (leaf_sz + 15) & ~15;
  const int tree_sz = (sizeof(decoder_node_t) + 31) & ~31;
  uintptr_t tmp = (uintptr_t)*buffer;
  tmp = (tmp + sizeof(**buffer) - 1) & ~(sizeof(**buffer) - 1);
  decoder_node_t *node = (decoder_node_t *)tmp;
  *buffer = (simde__m256i *)(tmp + tree_sz + leaf_sz * sizeof(int16_t) + leaf_sz);
  *node = (decoder_node_t){.first_leaf_index = first_leaf_index,
                           .level = level,
                           .leaf = type != POLAR_NODE_INTERNAL,
                           .all_frozen = type == POLAR_NODE_RATE0,
                           .type = type,
                           .alpha = tree_sz,
                           .beta = tree_sz + leaf_sz * sizeof(int16_t)};
  if (type == POLAR_NODE_RATE0) // its bits are 0, read by the parent's COMBINE when it is a right child
    memset(treeBeta(node), -1, leaf_sz);
  return node;
}

static int polar_node_class(const uint8_t *information_bit_pattern, int first_leaf_index, int level)
{
  const int n = 1 << level;
  const uint8_t *ibp = information_bit_pattern + first_leaf_index;
  int info = 0;
  for (int i = 0; i < n; i++)
    info += ibp[i] != 0;
  if (info == 0)
    return POLAR_NODE_RATE0;
  if (info == n)
    return POLAR_NODE_RATE1;
  if (info == 1 && ibp[n - 1])
    return POLAR_NODE_REP;
  if (n >= 4 && info == n - 1 && !ibp[0])
    return POLAR_NODE_SPC;
  return POLAR_NODE_INTERNAL;
}

static decoder_node_t *add_nodes(int level, int first_leaf_index, const uint8_t *information_bit_pattern, simde__m256i **buffer)
{
  const int type = polar_node_class(information_bit_pattern, first_leaf_index, level);
  decoder_node_t *node = new_decoder_node(buffer, level, first_leaf_index, type);
  if (type == POLAR_NODE_INTERNAL) {
    node->left = add_nodes(level - 1, first_leaf_index, information_bit_pattern, buffer);
    node->right = add_nodes(level - 1, first_leaf_index + (1 << (level - 1)), information_bit_pattern, buffer);
  }
  return node;
}

static void add_op(polar_dec_op_t *ops, int *n, polar_dec_op_t op)
{
  if (ops)
    ops[*n] = op;
  (*n)++;
}

// the operations of the subtree at node; need_beta: someone reads the node's bits (its parent's G or COMBINE)
static void schedule_node(decoder_node_t *node, bool need_beta, polar_dec_op_t *ops, int *n)
{
  switch (node->type) {
    case POLAR_NODE_RATE0:
      return;
    case POLAR_NODE_RATE1:
    case POLAR_NODE_REP:
    case POLAR_NODE_SPC: {
      const int code = node->type == POLAR_NODE_RATE1 ? POLAR_OP_RATE1 : node->type == POLAR_NODE_REP ? POLAR_OP_REP : POLAR_OP_SPC;
      add_op(ops,
             n,
             (polar_dec_op_t){.code = code,
                              .level = node->level,
                              .first = node->first_leaf_index,
                              .alpha = treeAlpha(node),
                              .beta = need_beta ? treeBeta(node) : NULL});
      return;
    }
  }
  decoder_node_t *l = node->left, *r = node->right;
  const bool l0 = l->type == POLAR_NODE_RATE0, r0 = r->type == POLAR_NODE_RATE0;
  if (!l0) {
    add_op(ops, n, (polar_dec_op_t){.code = POLAR_OP_F, .level = node->level, .alpha = treeAlpha(node), .alpha_out = treeAlpha(l)});
    // the left child's bits feed this node's G, and its COMBINE if this node's bits are read
    schedule_node(l, !r0 || need_beta, ops, n);
  }
  if (!r0) {
    add_op(ops,
           n,
           (polar_dec_op_t){.code = l0 ? POLAR_OP_G0 : POLAR_OP_G,
                            .level = node->level,
                            .alpha = treeAlpha(node),
                            .alpha_out = treeAlpha(r),
                            .beta_l = l0 ? NULL : treeBeta(l)});
    schedule_node(r, need_beta, ops, n);
  }
  if (need_beta)
    add_op(ops,
           n,
           (polar_dec_op_t){.code = l0 ? POLAR_OP_COMBINE0 : POLAR_OP_COMBINE,
                            .level = node->level,
                            .beta = treeBeta(node),
                            .beta_l = treeBeta(l),
                            .beta_r = treeBeta(r)});
}

void build_decoder_tree(t_nrPolar_params *pp)
{
  uintptr_t tmp = (uintptr_t)pp->decoder.buffer;
  tmp = (tmp + sizeof(*pp->decoder.buffer) - 1) & ~(sizeof(*pp->decoder.buffer) - 1);
  simde__m256i *buffer = (simde__m256i *)tmp;
  pp->decoder.root = add_nodes(pp->n, 0, pp->information_bit_pattern, &buffer);
  AssertFatal(buffer < pp->decoder.buffer + sizeofArray(pp->decoder.buffer),
              "Arbitrary size too small (also check arbitrary max size of the entire polar decoder) %ld instead of max %ld\n",
              buffer - pp->decoder.buffer,
              sizeofArray(pp->decoder.buffer));
  int n = 0;
  schedule_node(pp->decoder.root, true, NULL, &n);
  pp->dec_ops = malloc_or_fail(sizeof(*pp->dec_ops) * max(n, 1));
  pp->n_dec_ops = 0;
  schedule_node(pp->decoder.root, true, pp->dec_ops, &pp->n_dec_ops);

  const int N = pp->N, E = pp->encoderLength, K = pp->K;
  // Rate recovery for E < N (puncturing or shortening): one gather from the received LLRs.
  // With E >= N (repetition), the decoder folds the repetitions and moves the sub-blocks, no table.
  if (E < N) {
    pp->rm_fill = (K / (double)E) <= (7.0 / 16) ? 0 : INT16_MAX;
    pp->rm_gather = malloc_or_fail(sizeof(*pp->rm_gather) * N);
    for (int j = 0; j < N; j++)
      pp->rm_gather[j] = RM_GATHER_FILL;
    for (int i = 0; i < E; i++)
      pp->rm_gather[pp->rate_matching_pattern[i]] = pp->i_bil ? pp->i_bil_pattern[i] : i;
  }
  // Information bits: the k-th information bit of u (in order, parity-check bits skipped) is bit K-1-interleaving_pattern[k]
  pp->info_src = malloc_or_fail(sizeof(*pp->info_src) * K);
  int k = 0;
  for (int i = 0; i < N; i++)
    if (pp->information_bit_pattern[i] == 1 && (pp->n_pc == 0 || pp->parity_check_bit_pattern[i] == 0)) {
      AssertFatal(k < K, "more than K = %d information bits\n", K);
      pp->info_src[K - 1 - pp->interleaving_pattern[k++]] = i;
    }
  AssertFatal(k == K, "%d information bits found, %d expected\n", k, K);
}

// f(a, b) = sign(a) sign(b) min(|a|, |b|), 0 when a or b is 0
static inline void polar_f(const int16_t *restrict av, int16_t *restrict out, const int sz)
{
  if (sz >= 8) {
    for (int i = 0; i < sz; i += 8) {
      const simde__m128i a = simde_mm_load_si128((const simde__m128i *)(av + i));
      const simde__m128i b = simde_mm_load_si128((const simde__m128i *)(av + sz + i));
      const simde__m128i m = simde_mm_min_epi16(simde_mm_abs_epi16(a), simde_mm_abs_epi16(b));
      const simde__m128i s = simde_mm_srai_epi16(simde_mm_xor_si128(a, b), 15);
      simde_mm_store_si128((simde__m128i *)(out + i), simde_mm_sub_epi16(simde_mm_xor_si128(m, s), s));
    }
  } else {
    for (int i = 0; i < sz; i++) {
      const int16_t a = av[i], b = av[i + sz];
      const int16_t maska = a >> 15, maskb = b >> 15;
      const int16_t absa = (a + maska) ^ maska, absb = (b + maskb) ^ maskb;
      const int16_t minabs = absa < absb ? absa : absb;
      out[i] = (maska ^ maskb) == 0 ? minabs : -minabs;
    }
  }
}

// g(a, b, u) = b + a (u = 0) or b - a (u = 1), saturated
static inline void polar_g(const int16_t *restrict av, const int8_t *restrict beta, int16_t *restrict out, const int sz)
{
  if (sz >= 8) {
    for (int i = 0; i < sz; i += 8) {
      const simde__m128i a = simde_mm_load_si128((const simde__m128i *)(av + i));
      const simde__m128i b = simde_mm_load_si128((const simde__m128i *)(av + sz + i));
      const simde__m128i m =
          simde_mm_srai_epi16(simde_mm_cvtepi8_epi16(simde_mm_loadl_epi64((const simde__m128i *)(beta + i))), 15);
      const simde__m128i t = simde_mm_sub_epi16(simde_mm_xor_si128(a, m), m); // a for bit 1, -a for bit 0
      simde_mm_store_si128((simde__m128i *)(out + i), simde_mm_subs_epi16(b, t));
    }
  } else {
    for (int i = 0; i < sz; i++) {
      const int16_t a = av[i];
      const int t = beta[i] > 0 ? a : (int16_t)-a;
      const int r = av[i + sz] - t;
      out[i] = r > INT16_MAX ? INT16_MAX : r < INT16_MIN ? INT16_MIN : r;
    }
  }
}

// g with the left bits 0: b + a, saturated (to +-INT16_MAX on the scalar path, as the SC decoder always did); out may be av
static inline void polar_g0(const int16_t *av, int16_t *out, const int sz)
{
  if (sz >= 8) {
    for (int i = 0; i < sz; i += 8)
      simde_mm_store_si128((simde__m128i *)(out + i),
                           simde_mm_adds_epi16(simde_mm_load_si128((const simde__m128i *)(av + sz + i)),
                                               simde_mm_load_si128((const simde__m128i *)(av + i))));
  } else {
    for (int i = 0; i < sz; i++) {
      const int r = av[i + sz] + av[i];
      out[i] = r > INT16_MAX ? INT16_MAX : r < -INT16_MAX ? -INT16_MAX : r;
    }
  }
}

// node bits: left half l xor r, right half r (in +-1: -1 when equal, +1 when different)
static inline void polar_combine(const int8_t *restrict bl, const int8_t *restrict br, int8_t *restrict bv, const int sz)
{
  if (sz >= 8) {
    for (int i = 0; i < sz; i += 8) {
      uint64_t l, r;
      memcpy(&l, bl + i, 8);
      memcpy(&r, br + i, 8);
      const uint64_t v = ~(l ^ r);
      memcpy(bv + i, &v, 8);
    }
  } else {
    for (int i = 0; i < sz; i++)
      bv[i] = ~(bl[i] ^ br[i]);
  }
  memcpy(bv + sz, br, sz);
}

// u of a node from its bits x (in place, x in u): u = x G (G is its own inverse)
static inline void polar_x_to_u(uint8_t *u, const int n)
{
  for (int s = 1; s < n; s <<= 1)
    for (int j = 0; j < n; j += 2 * s)
      for (int i = j; i < j + s; i++)
        u[i] ^= u[i + s];
}

static inline void polar_bits_to_beta(const uint8_t *x, int8_t *beta, const int n)
{
  for (int i = 0; i < n; i++)
    beta[i] = 2 * x[i] - 1;
}

static inline void polar_rate1(const polar_dec_op_t *op, uint8_t *U)
{
  const int n = 1 << op->level;
  const int16_t *a = op->alpha;
  uint8_t *u = U + op->first;
  for (int i = 0; i < n; i++)
    u[i] = a[i] <= 0;
  if (op->beta)
    polar_bits_to_beta(u, op->beta, n);
  polar_x_to_u(u, n);
}

static inline void polar_rep(const polar_dec_op_t *op, uint8_t *U)
{
  const int n = 1 << op->level;
  int16_t *a = op->alpha; // reduced in place: the node's LLRs are not used after this
  for (int h = n >> 1; h > 0; h >>= 1)
    polar_g0(a, a, h);
  const uint8_t bit = a[0] <= 0;
  U[op->first + n - 1] = bit;
  if (op->beta)
    memset(op->beta, bit ? 1 : -1, n);
}

static inline void polar_spc(const polar_dec_op_t *op, uint8_t *U)
{
  const int n = 1 << op->level;
  const int16_t *a = op->alpha;
  uint8_t *u = U + op->first;
  int parity = 0, imin = 0, amin = INT32_MAX;
  for (int i = 0; i < n; i++) {
    u[i] = a[i] <= 0;
    parity ^= u[i];
    const int abs_a = a[i] < 0 ? -a[i] : a[i];
    if (abs_a < amin) {
      amin = abs_a;
      imin = i;
    }
  }
  u[imin] ^= parity;
  if (op->beta)
    polar_bits_to_beta(u, op->beta, n);
  polar_x_to_u(u, n);
}

void generic_polar_decoder(const t_nrPolar_params *pp, uint8_t *nr_polar_U)
{
  const polar_dec_op_t *op = pp->dec_ops;
  for (const polar_dec_op_t *end = op + pp->n_dec_ops; op < end; op++) {
    const int sz = (1 << op->level) >> 1; // F, G, COMBINE: half the node (their level is >= 1)
    switch (op->code) {
      case POLAR_OP_F:
        polar_f(op->alpha, op->alpha_out, sz);
        break;
      case POLAR_OP_G:
        polar_g(op->alpha, op->beta_l, op->alpha_out, sz);
        break;
      case POLAR_OP_G0:
        polar_g0(op->alpha, op->alpha_out, sz);
        break;
      case POLAR_OP_COMBINE:
        polar_combine(op->beta_l, op->beta_r, op->beta, sz);
        break;
      case POLAR_OP_COMBINE0:
        memcpy(op->beta, op->beta_r, sz);
        memcpy(op->beta + sz, op->beta_r, sz);
        break;
      case POLAR_OP_RATE1:
        polar_rate1(op, nr_polar_U);
        break;
      case POLAR_OP_REP:
        polar_rep(op, nr_polar_U);
        break;
      case POLAR_OP_SPC:
        polar_spc(op, nr_polar_U);
        break;
    }
  }
}
