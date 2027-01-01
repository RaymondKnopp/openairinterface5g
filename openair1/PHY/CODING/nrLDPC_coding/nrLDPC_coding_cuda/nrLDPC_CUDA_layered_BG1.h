/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Layered (row by row) normalized min-sum decoder, base graph 1, rate 1/3 graph
 *
 * One block of threads decodes one code block from the soft bits to the hard decision, in a single launch: every row of
 * the base graph uses the posteriors updated by the rows before it, and the CRC is checked after each iteration.
 * Thread t handles the 4 check nodes 4t .. 4t+3 of a row.
 *
 * The posteriors of the first 26 columns are in shared memory. Each remaining column is used by a single row, so it is the
 * channel value itself and is read from the input. A column stays rotated the way the last row that used it left it: an edge
 * then costs one rotation, by the difference of two shifts. The differences are the same in every iteration but the first.
 *
 * With HIP, the messages of a row are kept as the two magnitudes they can have, the edge that has the second one, and the
 * signs: 5 words instead of 19 for 4 check nodes of the largest rows, and those of the first rows stay in shared memory. The
 * memory bandwidth limits the integrated Radeon GPUs. It does not on a DGX Spark, where this is up to 13% slower.
 *
 * Arithmetic: saturating int8 posteriors, input scaled down to a target mean magnitude, check-node messages x3/4, capped.
 */

#pragma once

#include "PHY/gpu_compat.h"
#include <stdint.h>
#include "nrLDPC_CUDA_shared_param.h"
#include "nrLDPC_CUDA_lut.h"

#define LAY_CORE_COLS 26 // columns used by more than one row
#define LAY_EDGES 316
#define LAY_MAX_MSG 40 // cap of the check-node messages
#define LAY_MEAN 22 // largest mean |LLR| after the input scaling
#define LAY_MEAN_LOW_RATE 14 // the same for 40 rows and more
#ifdef GPU_USE_HIP
#define LAY_COMPACT true // messages kept as magnitudes, edge and signs
#define LAY_SHARED_ROWS 12 // rows with their messages in shared memory
#define LAY_SHARED_WORDS 44 // lay_words() of these rows
#else
#define LAY_COMPACT false
#define LAY_SHARED_ROWS 0
#define LAY_SHARED_WORDS 1
#endif

// Messages of 4 check nodes with `core` edges to the first LAY_CORE_COLS columns, in words of 4 bytes, one per check node:
// - up to 3 edges, or without LAY_COMPACT: the messages
// - otherwise: word 0: first magnitude (6 bits), word 1: second magnitude (6 bits), word 2: the edge that has the second
//   magnitude, and the signs in the free bits and in up to 2 more words, see lay_sign_word() and lay_sign_bit()
__host__ __device__ constexpr int lay_words(int core)
{
  return !LAY_COMPACT || core <= 3 ? core : (core <= 8 ? 3 : (core == 9 ? 4 : 5));
}

__host__ __device__ constexpr int lay_sign_word(int core, int i)
{
  return core <= 8 ? (i < 4 ? i / 2 : 2) : (core == 9 ? (i < 8 ? 3 : 0) : (i < 16 ? 3 + i / 8 : 2));
}

__host__ __device__ constexpr int lay_sign_bit(int core, int i)
{
  return core <= 8 ? (i < 4 ? 6 + i % 2 : i - 1) : (core == 9 ? (i < 8 ? i : 6) : (i < 16 ? i % 8 : i - 11));
}

// 4 x int8 in a register. h: 0x80 in the bytes to select, to 0xff
__device__ __forceinline__ uint32_t lay_mask(uint32_t h)
{
  return (h << 1) - (h >> 7);
}

__device__ __forceinline__ uint32_t lay_sel(uint32_t m, uint32_t a, uint32_t b)
{
  return (a & m) | (b & ~m);
}

// a + b, saturating; ov: 0x80 in the bytes that overflowed
__device__ __forceinline__ uint32_t lay_sat(uint32_t a, uint32_t s, uint32_t ov)
{
  return lay_sel(lay_mask(ov), 0x7f7f7f7fu + ((a >> 7) & 0x01010101u), s);
}

__device__ __forceinline__ uint32_t lay_adds(uint32_t a, uint32_t b)
{
  const uint32_t s = ((a & 0x7f7f7f7fu) + (b & 0x7f7f7f7fu)) ^ ((a ^ b) & 0x80808080u);
  return lay_sat(a, s, ~(a ^ b) & (a ^ s) & 0x80808080u);
}

__device__ __forceinline__ uint32_t lay_subs(uint32_t a, uint32_t b)
{
  const uint32_t s = ((a | 0x80808080u) - (b & 0x7f7f7f7fu)) ^ (~(a ^ b) & 0x80808080u);
  return lay_sat(a, s, (a ^ b) & (a ^ s) & 0x80808080u);
}

// |a|, 127 for -128
__device__ __forceinline__ uint32_t lay_abs(uint32_t a)
{
  const uint32_t n = a & 0x80808080u;
  const uint32_t v = (a ^ lay_mask(n)) + (n >> 7);
  return v - ((v >> 7) & 0x01010101u);
}

// 0xff where a >= b, bytes within 0..127
__device__ __forceinline__ uint32_t lay_ge(uint32_t a, uint32_t b)
{
  return lay_mask(((a | 0x80808080u) - b) & 0x80808080u);
}

// -a where the sign bits n (0x80) are set, a within 0..127
__device__ __forceinline__ uint32_t lay_neg(uint32_t a, uint32_t n)
{
  const uint32_t c = a ^ lay_mask(n);
  return ((c & 0x7f7f7f7fu) + (n >> 7)) ^ (c & 0x80808080u);
}

// min(3/4 a, LAY_MAX_MSG)
__device__ __forceinline__ uint32_t lay_norm(uint32_t a)
{
  const uint32_t v = a - ((a >> 2) & 0x3f3f3f3fu), cap = LAY_MAX_MSG * 0x01010101u;
  return lay_sel(lay_ge(v, cap), cap, v);
}

// (f x + 128) >> 8 per byte, f within 0..256
__device__ __forceinline__ uint32_t lay_scale(uint32_t x, int f)
{
  uint32_t o = 0;
#pragma unroll
  for (int i = 0; i < 4; i++)
    o |= (uint32_t)(((f * (int8_t)(x >> (8 * i)) + 128) >> 8) & 0xff) << (8 * i);
  return o;
}

// 4 values from position pos (< Z) of a column of Zw words, wrapping around
__device__ __forceinline__ uint32_t lay_load(const uint32_t *col, uint32_t pos, uint32_t Zw)
{
  const uint32_t w = pos >> 2, n = w + 1 == Zw ? 0 : w + 1;
  return (uint32_t)((((uint64_t)col[n] << 32) | col[w]) >> (8 * (pos & 3)));
}

// Edges of the first `rows` rows for this Z: column << 16 | rotation; the column that only this row uses comes last
__global__ void ldpc_lay_setup_kernel(ldpc_cuda_lay_t *p, uint32_t rows, uint32_t Z, uint32_t ZcIdx)
{
  if (threadIdx.x)
    return;
  uint32_t rot[LAY_CORE_COLS];
  for (int c = 0; c < LAY_CORE_COLS; c++)
    rot[c] = 0;
  for (int pass = 0; pass < 2; pass++) {
    uint32_t e = 0;
    for (uint32_t r = 0; r < rows; r++) {
      const uint32_t begin = e, end = lut_firstMsgOfRow_BG1_R13[r + 1];
      p->row[r] = begin;
      uint32_t ext = 0;
      for (uint32_t i = begin; i < end; i++) {
        const uint32_t m = lut_CnMsgByRow_BG1_R13[i];
        const uint32_t col = llr_cn_preProc_map_BG1_Z_R13[m][0], s = llr_cn_preProc_map_BG1_Z_R13[m][ZcIdx] % Z;
        if (col >= LAY_CORE_COLS) {
          ext = (col << 16) | s;
          continue;
        }
        p->edge[pass][e++] = (col << 16) | (s >= rot[col] ? s - rot[col] : s + Z - rot[col]);
        rot[col] = s;
      }
      if (ext)
        p->edge[pass][e++] = ext;
    }
    p->row[rows] = e;
  }
  for (int c = 0; c < 22; c++)
    p->rot[c] = rot[c];
}

// Message of edge i from the words w of its row
template <int CORE>
__device__ __forceinline__ uint32_t lay_message(const uint32_t *w, int i)
{
  if (lay_words(CORE) == CORE)
    return w[i];
  const uint32_t idx = w[2] & (CORE <= 8 ? 0x07070707u : 0x1f1f1f1fu);
  const uint32_t other = lay_mask(((idx ^ (i * 0x01010101u)) + 0x7f7f7f7fu) & 0x80808080u);
  const uint32_t mag = lay_sel(other, w[0], w[1]) & 0x3f3f3f3fu;
  return lay_neg(mag, (w[lay_sign_word(CORE, i)] << (7 - lay_sign_bit(CORE, i))) & 0x80808080u);
}

// One row with DEG edges. The first 4 rows (19 edges) have no column of their own
template <int DEG>
__device__ __forceinline__ void lay_row(uint32_t *L,
                                        const uint32_t *__restrict__ ch,
                                        uint32_t *__restrict__ R,
                                        const uint32_t *__restrict__ e,
                                        uint32_t t,
                                        uint32_t Zw,
                                        int f,
                                        bool first)
{
  constexpr int core = DEG == 19 ? DEG : DEG - 1, words = lay_words(core);
  constexpr bool compact = words != core;
  const uint32_t Z = Zw * 4;
  const bool active = t < Zw;
  uint32_t v[DEG], w[words];
  uint32_t min1 = 0x7f7f7f7fu, min2 = 0x7f7f7f7fu, sgn = 0, idx = 0;
  if (active) {
    if (!first) {
#pragma unroll
      for (int i = 0; i < words; i++)
        w[i] = R[i * Zw + t];
    }
#pragma unroll
    for (int i = 0; i < DEG; i++) {
      const uint32_t x = e[i], col = x >> 16;
      uint32_t pos = 4 * t + (x & 0xffff);
      pos = pos >= Z ? pos - Z : pos;
      const uint32_t q = i < core ? lay_load(L + col * Zw, pos, Zw) : lay_scale(lay_load(ch + col * Zw, pos, Zw), f);
      v[i] = first || i >= core ? q : lay_subs(q, lay_message<core>(w, i)); // the channel value has no message in it
      const uint32_t a = lay_abs(v[i]), m = lay_ge(a, min1);
      min2 = lay_sel(m, lay_sel(lay_ge(a, min2), min2, a), min1);
      min1 = lay_sel(m, min1, a);
      idx = lay_sel(m, idx, i * 0x01010101u);
      sgn ^= v[i];
    }
  }
  __syncthreads(); // all have read the row before its columns change
  if (active) {
    // several edges with the smallest magnitude: both are equal
    const uint32_t m1 = lay_norm(min1), m2 = lay_norm(min2);
    if (compact) {
      // edge `core`, if there is one, has no message to keep: no edge has the second magnitude if it has the smallest one
      const uint32_t own = lay_mask((idx + (0x80 - core) * 0x01010101u) & 0x80808080u);
      w[0] = m1;
      w[1] = lay_sel(own, m1, m2);
      w[2] = lay_sel(own, 0, idx);
#pragma unroll
      for (int i = 3; i < words; i++)
        w[i] = 0;
    }
#pragma unroll
    for (int i = 0; i < core; i++) {
      const uint32_t n = (sgn ^ v[i]) & 0x80808080u;
      const uint32_t other = lay_mask(((idx ^ (i * 0x01010101u)) + 0x7f7f7f7fu) & 0x80808080u);
      const uint32_t msg = lay_neg(lay_sel(other, m1, m2), n);
      if (compact)
        w[lay_sign_word(core, i)] |= n >> (7 - lay_sign_bit(core, i));
      else
        w[i] = msg;
      L[(e[i] >> 16) * Zw + t] = lay_adds(v[i], msg);
    }
#pragma unroll
    for (int i = 0; i < words; i++)
      R[i * Zw + t] = w[i];
  }
  __syncthreads();
}

// Decode code block blockIdx.x. Output (out, pass_it) as ldpc_et_crc_kernel(); xpow: CRC factors for LDPC_LAY_THREADS
__global__ void ldpc_lay_kernel(const int8_t *__restrict__ llr,
                                int8_t *__restrict__ msgs,
                                const ldpc_cuda_lay_t *__restrict__ p,
                                uint32_t rows,
                                uint32_t Z,
                                int budget,
                                uint32_t nbytes,
                                uint32_t deg,
                                uint32_t low,
                                const uint32_t *__restrict__ xpow,
                                uint8_t *__restrict__ out,
                                int32_t *__restrict__ pass_it)
{
  __shared__ uint32_t L[LAY_CORE_COLS * NR_LDPC_ZMAX / 4];
  __shared__ uint32_t Rs[LAY_SHARED_WORDS * NR_LDPC_ZMAX / 4];
  __shared__ uint32_t edge[LAY_EDGES];
  __shared__ uint32_t warp[2][LDPC_LAY_THREADS / 32];
  __shared__ uint8_t hd[LDPC_ET_MAX_KB];
  const uint32_t r = blockIdx.x, t = threadIdx.x, Zw = Z >> 2, Kb = 22 * Z / 8;
  const uint32_t *ch = (const uint32_t *)(llr + (size_t)r * 68 * NR_LDPC_ZMAX);
  uint32_t *R = (uint32_t *)(msgs + (size_t)r * NR_LDPC_SIZE_CN_PROC_BUF);
  const uint32_t nb_edges = p->row[rows];

  // mean magnitude of the received soft bits
  uint32_t sum = 0, nz = 0;
  if (t < Zw) {
    for (uint32_t c = 2; c < 22 + rows; c++) {
      const uint32_t a = lay_abs(ch[c * Zw + t]);
      const uint32_t s = (a & 0x00ff00ffu) + ((a >> 8) & 0x00ff00ffu);
      const uint32_t b = ((a + 0x7f7f7f7fu) >> 7) & 0x01010101u;
      sum += (s & 0xffff) + (s >> 16);
      nz += (b * 0x01010101u) >> 24;
    }
  }
  for (int o = 16; o > 0; o >>= 1) {
    sum += __shfl_xor_sync(GPU_SHFL_ALL_LANES, sum, o);
    nz += __shfl_xor_sync(GPU_SHFL_ALL_LANES, nz, o);
  }
  if ((t & 31) == 0) {
    warp[0][t >> 5] = sum;
    warp[1][t >> 5] = nz;
  }
  for (uint32_t i = t; i < nb_edges; i += LDPC_LAY_THREADS)
    edge[i] = p->edge[0][i];
  __syncthreads();
  sum = nz = 0;
  for (int w = 0; w < LDPC_LAY_THREADS / 32; w++) {
    sum += warp[0][w];
    nz += warp[1][w];
  }
  const uint32_t target = rows >= 40 ? LAY_MEAN_LOW_RATE : LAY_MEAN;
  const int f = sum > target * nz ? 256u * target * nz / sum : 256;
  if (t < Zw)
    for (uint32_t c = 0; c < LAY_CORE_COLS; c++)
      L[c * Zw + t] = lay_scale(ch[c * Zw + t], f);
  __syncthreads();

  const uint32_t top = 1u << deg, xp = xpow[t];
  const int nb = (nbytes + LDPC_LAY_THREADS - 1) / LDPC_LAY_THREADS, pad = nb * LDPC_LAY_THREADS - nbytes;
  bool passed = false;
  int it = 0;
  while (!passed && it < budget) {
    uint32_t o = 0; // first message word of the row, in Rs, then in R
    for (int row = 0; row < (int)rows; row++) {
      const uint32_t b = p->row[row], deg_row = p->row[row + 1] - b;
      if (row == LAY_SHARED_ROWS)
        o = 0;
#define LAY_ROW(d, buf)                                           \
  case d:                                                         \
    lay_row<d>(L, ch, buf + o * Zw, edge + b, t, Zw, f, it == 0); \
    o += lay_words(d == 19 ? d : d - 1);                          \
    break
      if (row < LAY_SHARED_ROWS) {
        switch (deg_row) {
          LAY_ROW(3, Rs);
          LAY_ROW(7, Rs);
          LAY_ROW(8, Rs);
          LAY_ROW(9, Rs);
          LAY_ROW(10, Rs);
          LAY_ROW(19, Rs);
        }
      } else {
        switch (deg_row) {
          LAY_ROW(4, R);
          LAY_ROW(5, R);
          LAY_ROW(6, R);
          LAY_ROW(7, R);
#if LAY_SHARED_ROWS == 0 // the later rows have none of these sizes, and with them the kernel is slower on Radeon
          LAY_ROW(3, R);
          LAY_ROW(8, R);
          LAY_ROW(9, R);
          LAY_ROW(10, R);
          LAY_ROW(19, R);
#endif
        }
      }
#undef LAY_ROW
    }
    if (it++ == 0) // nobody reads the edges until the barrier below
      for (uint32_t i = t; i < nb_edges; i += LDPC_LAY_THREADS)
        edge[i] = p->edge[1][i];
    // hard decision, MSB first, then its CRC (see ldpc_et_crc_kernel())
    for (uint32_t i = t; i < Kb; i += LDPC_LAY_THREADS) {
      const uint32_t c = i / (Z >> 3), rot = p->rot[c];
      uint32_t pos = (i - c * (Z >> 3)) * 8 + Z - rot, b = 0;
      for (int h = 0; h < 2; h++, pos += 4) {
        const uint32_t s = (lay_load(L + c * Zw, pos >= Z ? pos - Z : pos, Zw) >> 7) & 0x01010101u;
        b = (b << 4) | ((s * 0x08040201u) >> 24);
      }
      hd[i] = b;
    }
    __syncthreads();
    uint32_t rr = 0;
    for (int j = t * nb; j < (int)(t + 1) * nb; j++) {
      if (j < pad)
        continue;
      const uint32_t b = hd[j - pad];
      for (int k = 7; k >= 0; k--) {
        rr = (rr << 1) | ((b >> k) & 1);
        if (rr & top)
          rr ^= top | low;
      }
    }
    rr = gf2_mulmod(rr, xp, low, deg);
    for (int o = 16; o > 0; o >>= 1)
      rr ^= __shfl_xor_sync(GPU_SHFL_ALL_LANES, rr, o);
    if ((t & 31) == 0)
      warp[0][t >> 5] = rr;
    __syncthreads();
    rr = 0;
    for (int w = 0; w < LDPC_LAY_THREADS / 32; w++)
      rr ^= warp[0][w];
    passed = rr == 0;
    __syncthreads(); // before the next iteration writes warp again
  }
  for (uint32_t i = t; i < Kb; i += LDPC_LAY_THREADS)
    out[(size_t)r * Kb + i] = hd[i];
  if (t == 0)
    pass_it[r] = passed ? it : 0;
}
