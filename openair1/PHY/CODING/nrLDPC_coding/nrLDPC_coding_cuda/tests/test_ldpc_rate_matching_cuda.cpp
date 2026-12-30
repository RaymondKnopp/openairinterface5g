/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

// Rate recovery of the CUDA LDPC decoder against the one of the CPU decoder, over the redundancy versions of a HARQ
// process, with and without limited buffer rate matching (where the circular buffer has any length)

#include "gtest/gtest.h"
#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>
#include "PHY/gpu_compat.h"

extern "C" {
#include "openair1/PHY/CODING/nrLDPC_coding/nrLDPC_coding_segment/nr_rate_matching.h"
int nr_rate_matching_ldpc_rx_cuda(uint32_t Tbslbrm,
                                  uint8_t BG,
                                  uint16_t Z,
                                  int16_t *d,
                                  int16_t *soft_input,
                                  int8_t *llr_buffer,
                                  uint32_t K,
                                  uint8_t C,
                                  uint8_t rvidx,
                                  uint8_t clear,
                                  uint32_t E1,
                                  uint32_t E2,
                                  uint32_t r_firstE2,
                                  uint32_t F,
                                  uint32_t Foffset,
                                  int llr_shift,
                                  gpuStream_t *s,
                                  int8_t sidx);
}

namespace {

constexpr int STRIDE = 68 * 384; // of a code block in the buffers of the CUDA decoder

struct rm_case {
  uint32_t tbslbrm;
  int Z, C, F;
  uint32_t E1, E2;
  int first_E2;
};

void compare(const rm_case &c)
{
  const int N = 66 * c.Z, K = 22 * c.Z, Foffset = K - c.F - 2 * c.Z, shift = 1;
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
  bool clear = true;
  for (int rv : {0, 2, 3, 1}) {
    for (auto &x : soft)
      x = value(rng);
    ASSERT_EQ(gpuMemcpy(e, soft.data(), G * sizeof(*e), gpuMemcpyHostToDevice), gpuSuccess);
    nr_rate_matching_ldpc_rx_cuda(
        c.tbslbrm, 1, c.Z, d, e, llr, K, c.C, rv, clear, c.E1, c.E2, c.first_E2, c.F, Foffset, shift, &s, 0);
    ASSERT_EQ(gpuStreamSynchronize(s), gpuSuccess);
    ASSERT_EQ(gpuMemcpy(out.data(), llr, out.size(), gpuMemcpyDeviceToHost), gpuSuccess);

    const int Ncb = c.tbslbrm ? std::min<int>(N, 3 * c.tbslbrm / (2 * c.C)) : N;
    int off = 0, wrong = 0;
    for (int r = 0; r < c.C; r++) {
      const int E = r < c.first_E2 ? c.E1 : c.E2;
      int16_t *dr = &ref[r * STRIDE];
      ASSERT_EQ(nr_rate_matching_ldpc_rx(c.tbslbrm, 1, c.Z, dr, &soft[off], c.C, rv, clear, E, c.F, Foffset), 0);
      off += E;
      for (int i = 0; i < N; i++) {
        int expected = i < Ncb ? std::clamp(dr[i] >> shift, -128, 127) : 0;
        if (i >= Foffset && i < Foffset + c.F)
          expected = 127;
        wrong += out[r * STRIDE + 2 * c.Z + i] != expected;
      }
    }
    EXPECT_EQ(wrong, 0) << "tbslbrm " << c.tbslbrm << " Z " << c.Z << " C " << c.C << " F " << c.F << " E " << c.E1 << "/" << c.E2
                        << " rv " << rv;
    clear = false;
  }
  gpuStreamDestroy(s);
  gpuFree(d);
  gpuFree(e);
  gpuFree(llr);
}

} // namespace

TEST(ldpc_rate_matching_cuda, full_buffer)
{
  compare({0, 384, 4, 72, 9072, 9072, 4});
  compare({0, 384, 5, 0, 9072, 9096, 2});
  compare({0, 384, 3, 72, 30000, 30000, 3}); // repetition
  compare({0, 176, 3, 8, 5002, 5004, 1});
}

TEST(ldpc_rate_matching_cuda, limited_buffer)
{
  compare({475584, 384, 52, 72, 9072, 9072, 52}); // Ncb = 13719
  compare({475584, 384, 52, 72, 15000, 15024, 7}); // repetition
  compare({475584, 384, 48, 72, 9072, 9096, 30}); // Ncb = 14862
  compare({475584, 384, 50, 72, 9074, 9076, 30});
  compare({480000, 384, 50, 72, 9072, 9096, 30}); // Ncb = 14400
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
