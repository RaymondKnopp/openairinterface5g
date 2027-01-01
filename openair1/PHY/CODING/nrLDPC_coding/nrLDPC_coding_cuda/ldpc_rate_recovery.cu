/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Rate recovery of the CUDA LDPC decoder: from the soft bits of a TB to the decoder input, in one launch
 *
 * Deinterleaving (TS 38.212 5.4.2.2), combining with the previous transmissions in the soft buffer (5.4.2.1), filler bits
 * and punctured columns. The soft bits are in host memory that integrated GPUs do not cache: read them once and in order,
 * and write each one to its place, unless there is repetition. Only the columns of the base graph in use are read and written: the
 * memory bandwidth limits integrated GPUs.
 */

#include "PHY/gpu_compat.h"
#include <stdint.h>
#include <stdio.h>
#include "nrLDPC_CUDA_rate_recovery.h"

#define RR_THREADS 256
#define RR_STRIDE (68 * 384) // of a code block in d and llr

typedef struct {
  int Z2; // the punctured columns
  int Ncb, Foffset, F;
  int len, pos0; // without the filler bits: length of the circular buffer and position of the first soft bit in it
  int E[2], first_E2, Qm;
  int old_end, d_end; // end of the soft bits in d: before, after
  int words; // of llr per code block
  bool scatter; // no repetition
} rr_params_t;

__device__ __forceinline__ int rr_sat(int x, int lim)
{
  return x < -lim - 1 ? -lim - 1 : (x > lim ? lim : x);
}

// One symbol of the interleaver: QM soft bits that go to different places. They are read at once, each access to uncached
// memory would read the same lines again.
template <int QM>
__device__ __forceinline__ void rr_scatter(const rr_params_t &p, int g, int Eq, const uint32_t *f, int16_t *d, int8_t *llr)
{
  typedef struct {
    uint32_t w[QM / 2];
  } symbol_t;
  const symbol_t sym = ((const symbol_t *)f)[g];
  int pos = p.pos0 + g;
  if (pos >= p.len)
    pos -= p.len;
#pragma unroll
  for (int i = 0; i < QM; i++) {
    const uint32_t in = sym.w[i >> 1] >> (16 * (i & 1));
    const int x = pos < p.Foffset ? pos : pos + p.F;
    const int v = rr_sat((x < p.old_end ? d[x] : 0) + (int16_t)in, 32767);
    d[x] = v;
    llr[x] = rr_sat(v, 127);
    pos += Eq;
    if (pos >= p.len)
      pos -= p.len;
  }
}

// 4 positions of llr: all soft bits for them (gather), or only what rr_scatter() does not write
__device__ __forceinline__ void rr_fill(const rr_params_t &p, int w, int E, int Eq, const int16_t *f, int16_t *d, int8_t *llr)
{
  uint32_t out = 0, mask = 0;
#pragma unroll
  for (int i = 0; i < 4; i++) {
    const int x = 4 * w - p.Z2 + i;
    int v = 0;
    if (x >= p.Foffset && x < p.Foffset + p.F) {
      v = 127; // filler bit
    } else if (x >= 0 && x < p.Ncb) {
      const int pos = (x < p.Foffset ? x : x - p.F) - p.pos0;
      int k = pos >= 0 ? pos : pos + p.len;
      if (p.scatter && k < E)
        continue;
      if (x < p.old_end)
        v = d[x];
      for (; k < E; k += p.len)
        v = rr_sat(v + f[k % Eq * p.Qm + k / Eq], 32767);
      if (x < p.d_end)
        d[x] = v;
    }
    out |= (uint32_t)(rr_sat(v, 127) & 0xff) << (8 * i);
    mask |= 1 << i;
  }
  if (mask == 15) {
    *(uint32_t *)(llr + 4 * w - p.Z2) = out;
    return;
  }
#pragma unroll
  for (int i = 0; i < 4; i++)
    if (mask & (1 << i))
      llr[4 * w - p.Z2 + i] = out >> (8 * i);
}

__global__ void ldpc_rate_recovery_kernel(const rr_params_t p,
                                          const int16_t *__restrict__ f,
                                          int16_t *__restrict__ d,
                                          int8_t *__restrict__ llr)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x, r = blockIdx.y;
  const bool second = r >= p.first_E2;
  const int E = p.E[second], Eq = E / p.Qm;
  f += second ? p.first_E2 * p.E[0] + (r - p.first_E2) * p.E[1] : r * p.E[0];
  d += r * RR_STRIDE;
  llr += r * RR_STRIDE + p.Z2;
  if (i < p.words)
    rr_fill(p, i, E, Eq, f, d, llr);
  else if (p.scatter && i - p.words < Eq)
    switch (p.Qm) {
      case 2:
        return rr_scatter<2>(p, i - p.words, Eq, (const uint32_t *)f, d, llr);
      case 4:
        return rr_scatter<4>(p, i - p.words, Eq, (const uint32_t *)f, d, llr);
      case 6:
        return rr_scatter<6>(p, i - p.words, Eq, (const uint32_t *)f, d, llr);
      case 8:
        return rr_scatter<8>(p, i - p.words, Eq, (const uint32_t *)f, d, llr);
    }
}

extern "C" gpuError_t ldpc_rate_recovery_cuda(const ldpc_rate_recovery_t *tb,
                                              const int16_t *f,
                                              int16_t *d,
                                              int8_t *llr,
                                              gpuStream_t stream)
{
  static const uint8_t k0[2][4] = {{0, 17, 33, 56}, {0, 13, 25, 43}};
  const int Z = tb->Z, N = (tb->BG == 1 ? 66 : 50) * Z;
  const int Ncb = tb->tbslbrm ? min(N, (int)(3 * tb->tbslbrm / (2 * tb->C))) : N; // R_LBRM = 2/3
  const int start = k0[tb->BG - 1][tb->rv_index] * Ncb / N * Z;
  const int Fend = tb->Foffset + tb->F;
  rr_params_t p = {.Z2 = 2 * Z,
                   .Ncb = Ncb,
                   .Foffset = tb->Foffset,
                   .F = tb->F,
                   .len = Ncb >= Fend ? Ncb - tb->F : min(Ncb, tb->Foffset),
                   .pos0 = start < tb->Foffset ? start : (start < Fend ? tb->Foffset : start - tb->F),
                   .E = {tb->E, tb->E2},
                   .first_E2 = tb->first_rE2,
                   .Qm = tb->Qm,
                   .old_end = (tb->old_columns - 2) * Z,
                   .d_end = (tb->columns - 2) * Z};
  p.words = tb->llr_columns * Z / 4;
  const int Emax = max(tb->E, tb->E2);
  p.scatter = Emax <= p.len;
  const int threads = p.words + (p.scatter ? Emax / tb->Qm : 0);
  const dim3 blocks((threads + RR_THREADS - 1) / RR_THREADS, tb->C);
  ldpc_rate_recovery_kernel<<<blocks, RR_THREADS, 0, stream>>>(p, f, d, llr);
  return gpuPeekAtLastError();
}
