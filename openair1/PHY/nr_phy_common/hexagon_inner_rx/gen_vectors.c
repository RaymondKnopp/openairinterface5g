/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * gen_vectors.c — produce inner-RX test vectors with golden output taken from the
 * PRODUCTION ARM kernel, and prove the portable scalar reference reproduces it
 * bit-exactly before any Hexagon code exists.
 *
 * Two things happen here:
 *
 *  1. golden = nr_inner_rx_2layer_ml(...)          <- the real gNB path (tiled, SIMD)
 *  2. ref    = scalar stage1 -> nr_compute_ML_llr -> demap/descramble (untiled)
 *     assert(ref == golden)
 *
 * (2) passing is what makes inner_rx_stage1_scalar.h trustworthy as the model the
 * HVX port is written against. It is valid because the 2-layer LLR kernels are
 * documented RE-sub-range composable with RE-exact stores, so tiled and untiled
 * must agree.
 *
 * NOTE: nr_compute_ML_llr reads OAI_LBEST / OAI_LBEST_PAT from the environment.
 * Both paths here run in one process, so they always agree — but the emitted
 * vector file is only valid for the gate settings it was generated under. The
 * header records nothing about them, so name your files accordingly.
 *
 * Build (from the OAI build dir, after a normal ran_build):
 *   see hexagon_inner_rx/README.md
 *
 * Usage: gen_vectors [out.bin] [length] [nb_rx_ant] [mod_order] [output_shift] [seed] [nb_layer]
 *
 * nb_layer 1 takes golden from nr_inner_rx_1layer() instead, and the stage-1 payload
 * becomes rxC0/maga/magb/magc rather than the 2-layer rxC0/rxC1/mag0/mag1/rho01/rho10 --
 * one layer has no interferer, so there is no rho, and the classic threshold LLR needs
 * three magnitude scales where the near-ML kernel needed one.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "common/platform_types.h"
#include "nr_channel_compensation.h"
#include "nr_compute_llr.h"
#include "nr_phy_common.h"   /* nr_{qpsk,16qam,64qam,256qam}_llr for the 1-layer oracle */

#define INNER_RX_HAVE_C16 1
#include "inner_rx_stage1_scalar.h"
#include "inner_rx_vec.h"

#define CEIL_MOD(x, m) ((((x) + (m) - 1) / (m)) * (m))

/*
 * The SIMD kernels do ALIGNED vector loads -- inner_rx() declares rxFext/chFext
 * __attribute__((aligned(64))). calloc() only guarantees 16, which segfaults on
 * AVX2. Allocate everything 64-byte aligned; HVX wants 128, so use 128 here and
 * the same buffers serve both.
 */
#define INNER_RX_ALIGN 128
static void *xalloc(size_t bytes)
{
  const size_t n = CEIL_MOD(bytes, (size_t)INNER_RX_ALIGN);
  void *p = aligned_alloc(INNER_RX_ALIGN, n);
  if (p)
    memset(p, 0, n);
  return p;
}

static uint64_t rng_state;
static void rng_seed(uint32_t s)
{
  rng_state = 0x9E3779B97F4A7C15ull ^ s;
}
static uint32_t rng_next(void)
{
  rng_state ^= rng_state >> 12;
  rng_state ^= rng_state << 25;
  rng_state ^= rng_state >> 27;
  return (uint32_t)((rng_state * 0x2545F4914F6CDD1Dull) >> 32);
}
/* symmetric int16 in [-amp, amp] */
static int16_t rng_i16(int amp)
{
  return (int16_t)((int32_t)(rng_next() % (uint32_t)(2 * amp + 1)) - amp);
}

int main(int argc, char **argv)
{
  const char *out = argc > 1 ? argv[1] : "inner_rx_vec.bin";
  const uint32_t length = argc > 2 ? (uint32_t)atoi(argv[2]) : 3276u; /* 273 PRB */
  const int nb_rx_ant = argc > 3 ? atoi(argv[3]) : 4;
  const int mod_order = argc > 4 ? atoi(argv[4]) : 6; /* 64QAM */
  const int output_shift = argc > 5 ? atoi(argv[5]) : 6;
  const uint32_t seed = argc > 6 ? (uint32_t)strtoul(argv[6], NULL, 0) : 1u;
  const int nb_layer = argc > 7 ? atoi(argv[7]) : 2;
  const uint32_t buffer_length = (uint32_t)CEIL_MOD(length, 16);

  printf("length=%u buffer_length=%u nb_rx_ant=%d nb_layer=%d mod_order=%d shift=%d seed=%u\n",
         length, buffer_length, nb_rx_ant, nb_layer, mod_order, output_shift, seed);
  printf("OAI_LBEST=%s OAI_LBEST_PAT=%s\n",
         getenv("OAI_LBEST") ? getenv("OAI_LBEST") : "(unset)",
         getenv("OAI_LBEST_PAT") ? getenv("OAI_LBEST_PAT") : "(unset)");

  const size_t n_rxf = (size_t)nb_rx_ant * buffer_length;
  const size_t n_chf = (size_t)nb_layer * nb_rx_ant * buffer_length;
  const uint32_t n_llr = length * (uint32_t)nb_layer * (uint32_t)mod_order;

  c16_t *rxFext = xalloc(n_rxf * sizeof(c16_t));
  c16_t *chFext = xalloc(n_chf * sizeof(c16_t));
  int16_t *scramble = xalloc(n_llr * sizeof(int16_t));
  int16_t *golden = xalloc(n_llr * sizeof(int16_t));
  int16_t *ref = xalloc(n_llr * sizeof(int16_t));
  /* stage-1 intermediates, untiled */
  c16_t *rxC0 = xalloc(buffer_length * sizeof(c16_t));
  c16_t *rxC1 = xalloc(buffer_length * sizeof(c16_t));
  c16_t *mag0 = xalloc(buffer_length * sizeof(c16_t));
  c16_t *mag1 = xalloc(buffer_length * sizeof(c16_t));
  c16_t *rho01 = xalloc(buffer_length * sizeof(c16_t));
  c16_t *rho10 = xalloc(buffer_length * sizeof(c16_t));
  int16_t *tl0 = xalloc(((size_t)length * mod_order + 64) * sizeof(int16_t));
  int16_t *tl1 = xalloc(((size_t)length * mod_order + 64) * sizeof(int16_t));

  if (!rxFext || !chFext || !scramble || !golden || !ref || !rxC0 || !rxC1 || !mag0 || !mag1 || !rho01 || !rho10 || !tl0
      || !tl1) {
    fprintf(stderr, "allocation failed\n");
    return 2;
  }

  rng_seed(seed);
  for (size_t k = 0; k < n_rxf; k++) {
    rxFext[k].r = rng_i16(2048);
    rxFext[k].i = rng_i16(2048);
  }
  for (size_t k = 0; k < n_chf; k++) {
    chFext[k].r = rng_i16(2048);
    chFext[k].i = rng_i16(2048);
  }
  for (uint32_t k = 0; k < n_llr; k++)
    scramble[k] = (rng_next() & 1u) ? 1 : -1;

  /* ---- 1. golden: the production kernel, codeword-output mode ---- */
  if (nb_layer == 1) {
    /* Single layer: the fused production kernel emits codeword-order LLRs directly and
     * folds the descramble into the store -- no demap, because with one layer the per-layer
     * LLR order already IS the codeword bit order. */
    nr_inner_rx_1layer(length,
                       buffer_length,
                       nb_rx_ant,
                       (c16_t(*)[buffer_length])rxFext,
                       (c16_t(*)[buffer_length])chFext,
                       mod_order,
                       output_shift,
                       golden,
                       scramble);

    /* reference: scalar stage 1, then the same classic LLR the gNB uses, then descramble */
    inner_rx_stage1_1layer_scalar(length, buffer_length, nb_rx_ant, rxFext, chFext, mod_order,
                                  output_shift, rxC0, mag0, mag1, rho01);
    switch (mod_order) {
      case 2:
        nr_qpsk_llr(rxC0, ref, length);
        break;
      case 4:
        nr_16qam_llr(rxC0, mag0, ref, length);
        break;
      case 6:
        nr_64qam_llr(rxC0, mag0, mag1, ref, length);
        break;
      default:
        nr_256qam_llr(rxC0, mag0, mag1, rho01, ref, length);
        break;
    }
    for (uint32_t k = 0; k < n_llr; k++)
      ref[k] = (int16_t)(ref[k] * scramble[k]);
  } else
  nr_inner_rx_2layer_ml(length,
                        buffer_length,
                        nb_rx_ant,
                        (c16_t(*)[buffer_length])rxFext,
                        (c16_t(*)[nb_rx_ant][buffer_length])chFext,
                        mod_order,
                        output_shift,
                        NULL, /* llr0 unused in codeword mode */
                        NULL, /* llr1 unused in codeword mode */
                        golden,
                        scramble);

  /* ---- 2. reference: scalar stage 1, untiled, then the same ML LLR ---- */
  if (nb_layer == 2) {
  inner_rx_stage1_scalar(length,
                         buffer_length,
                         nb_rx_ant,
                         rxFext,
                         chFext,
                         mod_order,
                         output_shift,
                         rxC0,
                         rxC1,
                         mag0,
                         mag1,
                         rho01,
                         rho10);
  nr_compute_ML_llr(rxC0, rxC1, mag0, mag1, tl0, tl1, rho01, rho10, length, (uint8_t)mod_order);
  inner_rx_demap_descramble_scalar(length, mod_order, tl0, tl1, scramble, ref);
  }

  /* ---- 3. compare ---- */
  uint32_t bad = 0, first_bad = 0;
  for (uint32_t k = 0; k < n_llr; k++) {
    if (ref[k] != golden[k]) {
      if (!bad)
        first_bad = k;
      bad++;
    }
  }
  if (bad) {
    fprintf(stderr,
            "MISMATCH scalar-ref vs %s: %u/%u LLRs differ, first at %u (ref %d, golden %d)\n",
            nb_layer == 1 ? "nr_inner_rx_1layer" : "nr_inner_rx_2layer_ml",
            bad,
            n_llr,
            first_bad,
            ref[first_bad],
            golden[first_bad]);
    fprintf(stderr, "the scalar stage-1 model is NOT bit-exact -- fix it before porting to HVX\n");
  } else {
    printf("OK: scalar reference is bit-exact vs %s over %u LLRs\n",
           nb_layer == 1 ? "nr_inner_rx_1layer" : "nr_inner_rx_2layer_ml", n_llr);
  }

  /* ---- 4. emit the vector file regardless, so a mismatch can be debugged on-DSP ---- */
  inner_rx_vec_hdr_t h = {.magic = INNER_RX_VEC_MAGIC,
                          .version = INNER_RX_VEC_VERSION,
                          .length = length,
                          .buffer_length = buffer_length,
                          .nb_rx_ant = (uint32_t)nb_rx_ant,
                          .nb_layer = (uint32_t)nb_layer,
                          .mod_order = (uint32_t)mod_order,
                          .output_shift = output_shift,
                          .has_scramble = 1u,
                          .seed = seed};
  FILE *f = fopen(out, "wb");
  if (!f) {
    perror("fopen");
    return 2;
  }
  fwrite(&h, sizeof(h), 1, f);
  fwrite(rxFext, 1, inner_rx_vec_rxf_bytes(&h), f);
  fwrite(chFext, 1, inner_rx_vec_chf_bytes(&h), f);
  fwrite(scramble, sizeof(int16_t), n_llr, f);
  fwrite(golden, sizeof(int16_t), n_llr, f);
  /* stage-1 golden, same order as documented in inner_rx_vec.h.  One layer has no cross
   * terms, so it emits 4 arrays; the single-layer path above computed maga/magb/magc into
   * the mag0/mag1/rho01 buffers. */
  fwrite(rxC0, sizeof(c16_t), buffer_length, f);
  if (nb_layer == 1) {
    fwrite(mag0, sizeof(c16_t), buffer_length, f);  /* maga */
    fwrite(mag1, sizeof(c16_t), buffer_length, f);  /* magb */
    fwrite(rho01, sizeof(c16_t), buffer_length, f); /* magc */
  } else {
    fwrite(rxC1, sizeof(c16_t), buffer_length, f);
    fwrite(mag0, sizeof(c16_t), buffer_length, f);
    fwrite(mag1, sizeof(c16_t), buffer_length, f);
    fwrite(rho01, sizeof(c16_t), buffer_length, f);
    fwrite(rho10, sizeof(c16_t), buffer_length, f);
  }
  fclose(f);
  printf("wrote %s (%zu bytes payload + %zu header)\n",
         out,
         (size_t)inner_rx_vec_rxf_bytes(&h) + inner_rx_vec_chf_bytes(&h) + 2u * n_llr * sizeof(int16_t),
         sizeof(h));

  return bad ? 1 : 0;
}
