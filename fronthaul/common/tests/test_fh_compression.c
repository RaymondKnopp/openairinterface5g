/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include <stdio.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdlib.h>
#include "fh_compression.h"

static void test_bfp_roundtrip(void)
{
  printf("Testing BFP compress/decompress round-trip...\n");
  const int n_prb = 1;
  const int iq_bits = 9;
  int16_t src[FH_VALS_PER_PRB];
  for (int i = 0; i < FH_VALS_PER_PRB; i += 2) {
    src[i] = 100;
    src[i + 1] = -200;
  }
  int8_t compressed[FH_COMP_PRB_BYTES(iq_bits)];
  memset(compressed, 0, sizeof(compressed));
  int16_t recovered[FH_VALS_PER_PRB];

  fh_compress_prbs(FH_COMP_BFP, iq_bits, n_prb, src, compressed);
  /* I=100, Q=-200: max_abs=200, lzc=8, exponent=16-9+1-8=0 -> exact round-trip */
  assert((uint8_t)compressed[0] == 0);
  fh_decompress_prbs(FH_COMP_BFP, iq_bits, n_prb, compressed, recovered);

  for (int i = 0; i < FH_VALS_PER_PRB; i++)
    assert(recovered[i] == src[i]);
  printf("BFP round-trip passed!\n");
}

static void test_bfp_known_vector(void)
{
  printf("Testing BFP decompression of hand-constructed vector...\n");
  /* For iq_bits=8, packed values land on byte boundaries so the compressed
   * bytes can be written by hand without bit-arithmetic.
   * exponent=0, I=4 (0x04), Q=-4 (0xFC) for all 12 subcarriers. */
  const int iq_bits = 8;
  const int n_prb = 1;
  int8_t known[FH_COMP_PRB_BYTES(iq_bits)]; /* 1 + 3*8 = 25 bytes */
  memset(known, 0, sizeof(known));
  known[0] = 0; /* exponent */
  for (int i = 0; i < FH_VALS_PER_PRB; i += 2) {
    known[1 + i] = 0x04;          /* I = 4 */
    known[1 + i + 1] = (int8_t)0xFC; /* Q = -4 in 8-bit two's complement */
  }
  int16_t recovered[FH_VALS_PER_PRB];
  fh_decompress_prbs(FH_COMP_BFP, iq_bits, n_prb, known, recovered);
  for (int i = 0; i < FH_VALS_PER_PRB; i += 2) {
    assert(recovered[i] == 4);
    assert(recovered[i + 1] == -4);
  }
  printf("BFP known-vector check passed!\n");
}

/* The kernels of every width against a bit-by-bit decompression, whatever the bytes and the number of PRBs. */
static void test_bfp_decompress_reference(void)
{
  enum { MAX_PRB = 9 };
  srand(1);
  for (int width = 1; width <= 16; width++) {
    for (int n_prb = 1; n_prb <= MAX_PRB; n_prb++) {
      const int stride = FH_COMP_PRB_BYTES(width);
      int8_t *src = malloc(n_prb * stride); /* no byte more, for the address sanitizer */
      assert(src);
      for (int i = 0; i < n_prb * stride; i++)
        src[i] = rand();
      for (int p = 0; p < n_prb; p++)
        src[p * stride] = rand() % (17 - width);
      int16_t dst[MAX_PRB * FH_VALS_PER_PRB];
      fh_decompress_prbs(FH_COMP_BFP, width, n_prb, src, dst);
      for (int i = 0; i < n_prb * FH_VALS_PER_PRB; i++) {
        const int8_t *prb = src + i / FH_VALS_PER_PRB * stride;
        const int32_t v = unpack_bits((const uint8_t *)prb + 1, i % FH_VALS_PER_PRB * width, width);
        assert(dst[i] == (int16_t)(v * (1 << prb[0])));
      }
      free(src);
    }
  }
}

int main(void)
{
  test_bfp_roundtrip();
  test_bfp_known_vector();
  test_bfp_decompress_reference();
  printf("All compression tests passed!\n");
  return 0;
}
