/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

// Rate recovery of the CUDA LDPC decoder (deinterleaving and combining) against the one of the CPU decoder, over the redundancy
// versions of a HARQ process, with and without limited buffer rate matching (where the circular buffer has any length)

#include "gtest/gtest.h"
#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>
#include "PHY/gpu_compat.h"

#include "../nrLDPC_CUDA_rate_recovery.h"

extern "C" {
#include "openair1/PHY/CODING/nrLDPC_coding/nrLDPC_coding_segment/nr_rate_matching.h"
}

namespace {

constexpr int STRIDE = 68 * 384; // of a code block in the buffers of the CUDA decoder

struct rm_case {
  uint32_t tbslbrm;
  int Z, C, F;
  uint32_t E1, E2;
  int first_E2;
  int Qm;
};

void compare(const rm_case &c)
{
  const int N = 66 * c.Z, K = 22 * c.Z, Foffset = K - c.F - 2 * c.Z;
  const uint32_t G = c.first_E2 * c.E1 + (c.C - c.first_E2) * c.E2;
  int16_t *d = nullptr, *e = nullptr;
  int8_t *llr = nullptr;
  gpuStream_t s;
  ASSERT_EQ(gpuMalloc((void **)&d, c.C * STRIDE * sizeof(*d)), gpuSuccess);
  ASSERT_EQ(gpuMalloc((void **)&e, G * sizeof(*e)), gpuSuccess);
  ASSERT_EQ(gpuMalloc((void **)&llr, c.C * STRIDE), gpuSuccess);
  ASSERT_EQ(gpuStreamCreate(&s), gpuSuccess);

  std::mt19937 rng(c.E1 + c.tbslbrm);
  std::uniform_int_distribution<int> value(-300, 300);
  std::vector<int16_t> soft(G), ref(c.C * STRIDE);
  std::vector<int8_t> out(c.C * STRIDE);
  std::vector<int16_t> deint(G);
  const int Ncb = c.tbslbrm ? std::min<int>(N, 3 * c.tbslbrm / (2 * c.C)) : N;
  static const int k0[] = {0, 17, 33, 56};
  ASSERT_EQ(gpuMemset(d, 0x55, c.C * STRIDE * sizeof(*d)), gpuSuccess); // what a previous TB left
  bool clear = true;
  int columns = 2;
  for (int rv : {0, 2, 3, 1}) {
    for (auto &x : soft)
      x = value(rng);
    ASSERT_EQ(gpuMemcpy(e, soft.data(), G * sizeof(*e), gpuMemcpyHostToDevice), gpuSuccess);
    ASSERT_EQ(gpuMemset(llr, 0x55, c.C * STRIDE), gpuSuccess);
    ldpc_rate_recovery_t tb = {1, c.Z, c.C, c.Qm, rv, c.tbslbrm, (int)c.E1, (int)c.E2, c.first_E2, Foffset, c.F};
    const int end = std::min<int>(k0[rv] * Ncb / N * c.Z + std::max(c.E1, c.E2) + c.F, Ncb);
    tb.old_columns = columns;
    tb.columns = columns = std::max(columns, 2 + (end + c.Z - 1) / c.Z);
    tb.llr_columns = std::min(std::max(columns, 26) + 3, 68);
    ASSERT_EQ(ldpc_rate_recovery_cuda(&tb, e, d, llr, s), gpuSuccess);
    ASSERT_EQ(gpuStreamSynchronize(s), gpuSuccess);
    ASSERT_EQ(gpuMemcpy(out.data(), llr, out.size(), gpuMemcpyDeviceToHost), gpuSuccess);

    int off = 0, wrong = 0;
    for (int r = 0; r < c.C; r++) {
      const int E = r < c.first_E2 ? c.E1 : c.E2;
      int16_t *dr = &ref[r * STRIDE];
      nr_deinterleaving_ldpc(E, c.Qm, &deint[off], &soft[off]);
      ASSERT_EQ(nr_rate_matching_ldpc_rx(c.tbslbrm, 1, c.Z, dr, &deint[off], c.C, rv, clear, E, c.F, Foffset), 0);
      off += E;
      for (int i = -2 * c.Z; i < STRIDE - 2 * c.Z; i++) {
        int expected = i >= 0 && i < Ncb ? std::clamp((int)dr[i], -128, 127) : 0;
        if (i >= Foffset && i < Foffset + c.F)
          expected = 127;
        if (i >= (tb.llr_columns - 2) * c.Z)
          expected = 0x55; // not written
        wrong += out[r * STRIDE + 2 * c.Z + i] != expected;
      }
    }
    EXPECT_EQ(wrong, 0) << "tbslbrm " << c.tbslbrm << " Z " << c.Z << " C " << c.C << " F " << c.F << " E " << c.E1 << "/" << c.E2
                        << " Qm " << c.Qm << " rv " << rv;
    clear = false;
  }
  gpuStreamDestroy(s);
  gpuFree(d);
  gpuFree(e);
  gpuFree(llr);
}

} // namespace

TEST(ldpc_rate_recovery_cuda, full_buffer)
{
  compare({0, 384, 4, 72, 9072, 9072, 4, 8});
  compare({0, 384, 5, 0, 9072, 9096, 2, 6});
  compare({0, 384, 3, 72, 30000, 30000, 3, 4}); // repetition
  compare({0, 176, 3, 8, 5002, 5004, 1, 2});
}

TEST(ldpc_rate_recovery_cuda, limited_buffer)
{
  compare({475584, 384, 52, 72, 9072, 9072, 52, 8}); // Ncb = 13719
  compare({475584, 384, 52, 72, 15000, 15024, 7, 6}); // repetition
  compare({475584, 384, 48, 72, 9072, 9096, 30, 8}); // Ncb = 14862
  compare({475584, 384, 50, 72, 9074, 9076, 30, 2});
  compare({480000, 384, 50, 72, 9072, 9096, 30, 4}); // Ncb = 14400
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
