/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_sim_main.c — Hexagon simulator harness for the inner-RX stage-1 kernel
 * (MRC compensation + Gram off-diagonals + n1-scaled magnitudes).
 *
 * Runs entirely under hexagon-sim: no DSP, no FastRPC, no working CDSP driver.
 * That is deliberate — the CDSP FastRPC path is broken on our own kernel builds
 * (see ~/qcom-cdsp-fastrpc-issue.md), and this work must not wait on it.
 *
 * Reads a vector file produced by ../gen_vectors (whose golden output comes from
 * the production ARM kernel), runs the candidate kernel, memcmps against the
 * stage-1 golden block, and reports simulator cycles plus estimated µs at the
 * IQ-9075 TURBO clock.
 *
 * Build / run:  cd sim && make && make sim VEC=../../../../../vec_lbest2.bin
 *
 * Kernel selection:
 *   default            portable scalar (staging step 1) — establishes the cycle
 *                      baseline the HVX kernel has to beat
 *   -DINNER_RX_KERNEL_HVX   the HVX kernel, once it exists (staging step 2)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "../inner_rx_vec.h"
#include "../inner_rx_stage1_scalar.h"
#include "../inc/inner_rx_llr_scratch.h"

#if defined(__hexagon__)
#include <hexagon_standalone.h>
/* Q6_vscatter* only works on VTCM. Base is an address STRAP -- shift by 16. */
static inline void *vtcm_base(void)
{
  return (void *)(uintptr_t)(__rdcfg(__vtcm_base) << 16);
}
#else
static inline void *vtcm_base(void)
{
  return 0;
}
#endif

#if defined(__hexagon__)
#include <hexagon_sim_timer.h>
#define READ_PCYCLES() hexagon_sim_read_pcycles()
#else
#define READ_PCYCLES() 0ull
#endif

#define CLK_MHZ 1459.0 /* IQ-9075 CDSP TURBO, signed PD (same figure the LDPC harness uses) */
#define N_WARMUP 2
#define N_ITER 8

#if defined(INNER_RX_KERNEL_HVX)
/* Provided by the HVX implementation; same signature as the scalar model. */
void inner_rx_stage1_hvx(uint32_t length,
                         uint32_t buffer_length,
                         int nb_rx_ant,
                         const INNER_RX_C16 *rxFext,
                         const INNER_RX_C16 *chFext,
                         int mod_order,
                         int output_shift,
                         INNER_RX_C16 *rxC0,
                         INNER_RX_C16 *rxC1,
                         INNER_RX_C16 *mag0,
                         INNER_RX_C16 *mag1,
                         INNER_RX_C16 *rho01,
                         INNER_RX_C16 *rho10);
void inner_rx_stage1_slot_inv_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                  const INNER_RX_C16 *chFext, int mod_order, int output_shift,
                                  INNER_RX_C16 *mag0, INNER_RX_C16 *mag1,
                                  INNER_RX_C16 *rho01, INNER_RX_C16 *rho10,
                                  INNER_RX_C16 *scFext);
void inner_rx_stage1_sym_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                             const INNER_RX_C16 *rxFext, const INNER_RX_C16 *chFext,
                             const INNER_RX_C16 *scFext, int output_shift,
                             INNER_RX_C16 *rxC0, INNER_RX_C16 *rxC1);
void inner_rx_llr64_lbest_hvx(const INNER_RX_C16 *z1in, const INNER_RX_C16 *z2in,
                              const INNER_RX_C16 *cm0in, const INNER_RX_C16 *cm1in,
                              int16_t *out, const INNER_RX_C16 *rho01, uint32_t length,
                              void *scratch);
/* Single-layer split kernels (nb_layer == 1): no cross terms, so the invariant pass
 * emits maga/magb/magc only and the per-symbol pass emits rxC0 only. */
void inner_rx_stage1_slot_1layer_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                     const INNER_RX_C16 *chFext, int mod_order, int output_shift,
                                     INNER_RX_C16 *maga, INNER_RX_C16 *magb, INNER_RX_C16 *magc,
                                     INNER_RX_C16 *scFext);
void inner_rx_stage1_sym_1layer_hvx(uint32_t length, uint32_t buffer_length, int nb_rx_ant,
                                    const INNER_RX_C16 *rxFext, const INNER_RX_C16 *chFext,
                                    const INNER_RX_C16 *scFext, int output_shift,
                                    INNER_RX_C16 *rxC0);
void inner_rx_llr_qpsk_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0, int16_t *llr);
void inner_rx_llr_16qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga, int16_t *llr);
void inner_rx_llr_256qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                    const INNER_RX_C16 *maga, const INNER_RX_C16 *magb,
                                    const INNER_RX_C16 *magc, int16_t *llr);
void inner_rx_llr_64qam_1layer_hvx(uint32_t length, const INNER_RX_C16 *rxC0,
                                   const INNER_RX_C16 *maga, const INNER_RX_C16 *magb,
                                   int16_t *llr);
#define HAVE_1LAYER 1
#define KERNEL inner_rx_stage1_hvx
#define KERNEL_NAME "hvx"
#define HAVE_SPLIT 1
#define HAVE_LLR64 1
void inner_rx_descramble_out_hvx(uint32_t n, const int16_t *cw, const int16_t *scramble, int16_t *out);
void inner_rx_copy_out_hvx(uint32_t n, const int16_t *cw, int16_t *out);
void inner_rx_demap_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw);
void inner_rx_llr_qpsk_2layer_hvx(uint32_t length, const INNER_RX_C16 *stream0,
                                  const INNER_RX_C16 *stream1, const INNER_RX_C16 *rho01,
                                  int16_t *llr, int shift);
void inner_rx_demap2_qm2_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw);
void inner_rx_demap2_qm4_hvx(uint32_t length, const int16_t *tl0, const int16_t *tl1, int16_t *cw);
void inner_rx_llr_16qam_2layer_hvx(uint32_t length, const INNER_RX_C16 *stream0,
                                   const INNER_RX_C16 *stream1, const INNER_RX_C16 *mag,
                                   const INNER_RX_C16 *mag_i, const INNER_RX_C16 *rho01,
                                   int16_t *llr);
void inner_rx_llr256_lbest_hvx(const INNER_RX_C16 *z1in, const INNER_RX_C16 *z2in,
                               const INNER_RX_C16 *cm0in, const INNER_RX_C16 *cm1in,
                               int16_t *out, const INNER_RX_C16 *rho01, uint32_t length, int pattern,
                               void *scratch);
void inner_rx_descramble_hvx(uint32_t n, int16_t *cw, const int16_t *scramble);
#else
#define KERNEL inner_rx_stage1_scalar
#define KERNEL_NAME "scalar"
#endif

/* single-threaded harness, so one buffer suffices -- the DSP allocates one per worker */
static uint8_t g_sim_llrsc[INNER_RX_LLR256_SCRATCH_BYTES > INNER_RX_LLR64_SCRATCH_BYTES
                               ? INNER_RX_LLR256_SCRATCH_BYTES
                               : INNER_RX_LLR64_SCRATCH_BYTES]
    __attribute__((aligned(INNER_RX_LLR_ALIGN)));

#define ALIGN 128
static void *xalloc(size_t bytes)
{
  const size_t n = ((bytes + ALIGN - 1) / ALIGN) * ALIGN;
  void *p = memalign(ALIGN, n);
  if (p)
    memset(p, 0, n);
  return p;
}

static int cmp_c16(const char *name,
                   const INNER_RX_C16 *got,
                   const INNER_RX_C16 *want,
                   uint32_t n,
                   uint32_t *total_bad)
{
  uint32_t bad = 0, first = 0;
  for (uint32_t i = 0; i < n; i++) {
    if (got[i].r != want[i].r || got[i].i != want[i].i) {
      if (!bad)
        first = i;
      bad++;
    }
  }
  if (bad) {
    printf("  %-6s MISMATCH %u/%u  first RE %u: got (%d,%d) want (%d,%d)\n",
           name,
           bad,
           n,
           first,
           got[first].r,
           got[first].i,
           want[first].r,
           want[first].i);
  } else {
    printf("  %-6s OK (%u REs)\n", name, n);
  }
  *total_bad += bad;
  return bad == 0;
}

int main(int argc, char **argv)
{
  const char *path = argc > 1 ? argv[1] : "inner_rx_vec.bin";
  FILE *f = fopen(path, "rb");
  if (!f) {
    fprintf(stderr, "cannot open vector file '%s'\n", path);
    return 2;
  }

  inner_rx_vec_hdr_t h;
  if (fread(&h, sizeof(h), 1, f) != 1) {
    fprintf(stderr, "short read on header\n");
    return 2;
  }
  if (h.magic != INNER_RX_VEC_MAGIC) {
    fprintf(stderr, "bad magic 0x%08x\n", h.magic);
    return 2;
  }
  if (h.version != INNER_RX_VEC_VERSION) {
    fprintf(stderr, "vector file version %u, harness expects %u\n", h.version, INNER_RX_VEC_VERSION);
    return 2;
  }

  printf("kernel=%s  length=%u buffer_length=%u nb_rx_ant=%u nb_layer=%u mod_order=%u shift=%d\n",
         KERNEL_NAME,
         h.length,
         h.buffer_length,
         h.nb_rx_ant,
         h.nb_layer,
         h.mod_order,
         (int)h.output_shift);

  const uint32_t n_llr = inner_rx_vec_llr_count(&h);
  INNER_RX_C16 *rxFext = xalloc(inner_rx_vec_rxf_bytes(&h));
  INNER_RX_C16 *chFext = xalloc(inner_rx_vec_chf_bytes(&h));
  int16_t *scramble = xalloc(n_llr * sizeof(int16_t));
  int16_t *golden = xalloc(n_llr * sizeof(int16_t));
  INNER_RX_C16 *g1 = xalloc(inner_rx_vec_stage1_bytes(&h));
  /* candidate outputs */
  INNER_RX_C16 *o[INNER_RX_VEC_N_STAGE1_MAX];
  for (unsigned k = 0; k < INNER_RX_VEC_N_STAGE1_MAX; k++)
    o[k] = xalloc(h.buffer_length * sizeof(INNER_RX_C16));

  if (!rxFext || !chFext || !scramble || !golden || !g1) {
    fprintf(stderr, "allocation failed\n");
    return 2;
  }
  if (fread(rxFext, 1, inner_rx_vec_rxf_bytes(&h), f) != inner_rx_vec_rxf_bytes(&h)
      || fread(chFext, 1, inner_rx_vec_chf_bytes(&h), f) != inner_rx_vec_chf_bytes(&h)
      || fread(scramble, sizeof(int16_t), n_llr, f) != n_llr
      || fread(golden, sizeof(int16_t), n_llr, f) != n_llr
      || fread(g1, 1, inner_rx_vec_stage1_bytes(&h), f) != inner_rx_vec_stage1_bytes(&h)) {
    fprintf(stderr, "short read on payload\n");
    return 2;
  }
  fclose(f);

  if (h.nb_layer == 1u) {
    /* ---- single layer: stage-1 is MRC + the n1-scaled magnitudes, no Gram off-diagonals ---- */
    const unsigned n1 = inner_rx_vec_n_stage1(&h); /* rxC0, maga, magb, magc */
    static const char *nm1[4] = {"rxC0", "maga", "magb", "magc"};
    uint32_t bad1 = 0;
#if defined(HAVE_1LAYER)
    INNER_RX_C16 *scF1 = xalloc(inner_rx_vec_chf_bytes(&h));
    if (!scF1) {
      fprintf(stderr, "allocation failed\n");
      return 2;
    }
    const int NSYM1 = 12;
    for (int it = 0; it < N_WARMUP; it++) {
      inner_rx_stage1_slot_1layer_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, chFext,
                                      (int)h.mod_order, (int)h.output_shift, o[1], o[2], o[3], scF1);
      inner_rx_stage1_sym_1layer_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext,
                                     scF1, (int)h.output_shift, o[0]);
    }
    const unsigned long long a0 = READ_PCYCLES();
    for (int it = 0; it < N_ITER; it++)
      inner_rx_stage1_slot_1layer_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, chFext,
                                      (int)h.mod_order, (int)h.output_shift, o[1], o[2], o[3], scF1);
    const unsigned long long a1 = READ_PCYCLES();
    const unsigned long long b0 = READ_PCYCLES();
    for (int it = 0; it < N_ITER; it++)
      inner_rx_stage1_sym_1layer_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext,
                                     scF1, (int)h.output_shift, o[0]);
    const unsigned long long b1 = READ_PCYCLES();
#else
    for (int it = 0; it < N_WARMUP + 1; it++)
      inner_rx_stage1_1layer_scalar(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext,
                                    (int)h.mod_order, (int)h.output_shift, o[0], o[1], o[2], o[3]);
    const unsigned long long a0 = READ_PCYCLES();
    for (int it = 0; it < N_ITER; it++)
      inner_rx_stage1_1layer_scalar(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext,
                                    (int)h.mod_order, (int)h.output_shift, o[0], o[1], o[2], o[3]);
    const unsigned long long a1 = READ_PCYCLES(), b0 = 0, b1 = 0;
    const int NSYM1 = 12;
#endif
    printf("stage-1 (1 layer, qm=%u) vs golden:\n", h.mod_order);
    /* maga/magb/magc are only produced for qm > 2 / >= 6 / == 8.  Both the kernel and the
     * model leave the others untouched, so comparing them would pass on zeros and prove
     * nothing -- say so rather than printing a green line. */
    const unsigned used1[4] = {1u, h.mod_order > 2u, h.mod_order >= 6u, h.mod_order == 8u};
    for (unsigned k = 0; k < n1; k++) {
      if (used1[k])
        cmp_c16(nm1[k], o[k], g1 + (size_t)k * h.buffer_length, h.length, &bad1);
      else
        printf("  %-6s -- not used at qm=%u (not checked)\n", nm1[k], h.mod_order);
    }

#if defined(HAVE_1LAYER)
    const double inv_c = (double)(a1 - a0) / N_ITER;
    const double sym_c = (double)(b1 - b0) / N_ITER;
    const double slot_c = inv_c + NSYM1 * sym_c;
    printf("\nslot model (1 layer, chest_time==1):\n");
    printf("  invariant pass  %9.0f cyc  %7.1f us   (x1 per slot)\n", inv_c, inv_c / CLK_MHZ);
    printf("  per-symbol MRC  %9.0f cyc  %7.1f us   (x%d)\n", sym_c, sym_c / CLK_MHZ, NSYM1);
    printf("  => stage1/slot  %9.0f cyc  %7.1f us\n", slot_c, slot_c / CLK_MHZ);

    {
      /* The kernels emit un-descrambled LLRs; the golden is descrambled. */
      static const char *qnm[9] = {0, 0, "qpsk", 0, "16qam", 0, "64qam", 0, "256qam"};
      /* 64QAM scatters, and Q6_vscatter only lands in VTCM -- anywhere else the stores
       * are silently dropped and the compare would fail on an untouched buffer. */
      int16_t *llr = (h.mod_order == 6u) ? (int16_t *)vtcm_base() : xalloc((size_t)n_llr * sizeof(int16_t));
      if (llr) {
        for (uint32_t i = 0; i < n_llr; i++)
          llr[i] = 0;
        for (int it = 0; it < N_WARMUP; it++) {
          if (h.mod_order == 2u)
            inner_rx_llr_qpsk_1layer_hvx(h.length, o[0], llr);
          else if (h.mod_order == 4u)
            inner_rx_llr_16qam_1layer_hvx(h.length, o[0], o[1], llr);
          else if (h.mod_order == 6u)
            inner_rx_llr_64qam_1layer_hvx(h.length, o[0], o[1], o[2], llr);
          else
            inner_rx_llr_256qam_1layer_hvx(h.length, o[0], o[1], o[2], o[3], llr);
        }
        const unsigned long long l0 = READ_PCYCLES();
        for (int it = 0; it < N_ITER; it++) {
          if (h.mod_order == 2u)
            inner_rx_llr_qpsk_1layer_hvx(h.length, o[0], llr);
          else if (h.mod_order == 4u)
            inner_rx_llr_16qam_1layer_hvx(h.length, o[0], o[1], llr);
          else if (h.mod_order == 6u)
            inner_rx_llr_64qam_1layer_hvx(h.length, o[0], o[1], o[2], llr);
          else
            inner_rx_llr_256qam_1layer_hvx(h.length, o[0], o[1], o[2], o[3], llr);
        }
        const unsigned long long l1 = READ_PCYCLES();
        uint32_t lbad = 0, lfirst = 0;
        for (uint32_t i = 0; i < n_llr; i++) {
          const int16_t got = (int16_t)(llr[i] * scramble[i]);
          if (got != golden[i]) {
            if (!lbad)
              lfirst = i;
            lbad++;
          }
        }
        const double llr_c = (double)(l1 - l0) / N_ITER;
        if (lbad)
          printf("  LLR %-6s MISMATCH %u/%u, first %u: got %d want %d\n",
                 qnm[h.mod_order], lbad, n_llr, lfirst,
                 (int16_t)(llr[lfirst] * scramble[lfirst]), golden[lfirst]);
        else
          printf("  LLR %-6s OK (%u LLRs)  %.0f cyc  %.1f us x%d = %.1f us/slot\n",
                 qnm[h.mod_order], n_llr, llr_c, llr_c / CLK_MHZ, NSYM1, NSYM1 * llr_c / CLK_MHZ);
        bad1 += lbad;
      }
    }
#else
    printf("\nscalar 1-layer stage1: %.0f cyc/symbol\n", (double)(a1 - a0) / N_ITER);
    (void)b0; (void)b1;
#endif
    printf("\n%s: 1-layer qm=%u %s\n", KERNEL_NAME, h.mod_order, bad1 ? "FAILED" : "PASSED");
    return bad1 ? 1 : 0;
  }

  /* warm-up (prime caches / VTCM), then timed */
  for (int it = 0; it < N_WARMUP; it++)
    KERNEL(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext, (int)h.mod_order, (int)h.output_shift,
           o[0], o[1], o[2], o[3], o[4], o[5]);

  const unsigned long long t0 = READ_PCYCLES();
  for (int it = 0; it < N_ITER; it++)
    KERNEL(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext, (int)h.mod_order, (int)h.output_shift,
           o[0], o[1], o[2], o[3], o[4], o[5]);
  const unsigned long long t1 = READ_PCYCLES();

  /* correctness against the stage-1 golden block */
  static const char *nm2[6] = {"rxC0", "rxC1", "mag0", "mag1", "rho01", "rho10"};
  static const char *nm1[4] = {"rxC0", "maga", "magb", "magc"};
  const char **nm = (h.nb_layer == 1u) ? nm1 : nm2;
  const unsigned n_stage1 = inner_rx_vec_n_stage1(&h);
  uint32_t bad = 0;
  printf("stage-1 vs golden:\n");
  for (unsigned k = 0; k < n_stage1; k++)
    cmp_c16(nm[k], o[k], g1 + (size_t)k * h.buffer_length, h.length, &bad);

  const unsigned long long cyc = (t1 - t0) / (unsigned long long)N_ITER;
  printf("\ncycles/symbol = %llu   -> %.1f us @ %.0f MHz\n", cyc, (double)cyc / CLK_MHZ, CLK_MHZ);
  printf("per-slot estimate (12 PUSCH symbols) = %.1f us\n", 12.0 * (double)cyc / CLK_MHZ);
#if defined(HAVE_SPLIT)
  /*
   * Slot model. With chest_time == 1, rho/mag/swapconj(chFext) are slot-invariant,
   * so the real per-slot cost is ONE invariant pass plus NSYM per-symbol MRC passes
   * (the latter reading a precomputed swap-conjugated channel).
   */
  {
    const int NSYM = 12;
    INNER_RX_C16 *scF = xalloc(inner_rx_vec_chf_bytes(&h));
    if (scF) {
      for (int it = 0; it < N_WARMUP; it++) {
        inner_rx_stage1_slot_inv_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, chFext,
                                     (int)h.mod_order, (int)h.output_shift, o[2], o[3], o[4], o[5], scF);
        inner_rx_stage1_sym_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext, scF,
                                (int)h.output_shift, o[0], o[1]);
      }
      const unsigned long long i0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++)
        inner_rx_stage1_slot_inv_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, chFext,
                                     (int)h.mod_order, (int)h.output_shift, o[2], o[3], o[4], o[5], scF);
      const unsigned long long i1 = READ_PCYCLES();
      const unsigned long long s0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++)
        inner_rx_stage1_sym_hvx(h.length, h.buffer_length, (int)h.nb_rx_ant, rxFext, chFext, scF,
                                (int)h.output_shift, o[0], o[1]);
      const unsigned long long s1 = READ_PCYCLES();

      const double inv_c = (double)(i1 - i0) / N_ITER;
      const double sym_c = (double)(s1 - s0) / N_ITER;
      const double slot_c = inv_c + NSYM * sym_c;
      printf("\nslot model (chest_time==1: rho/mag/swapconj hoisted):\n");
      printf("  invariant pass  %9.0f cyc  %7.1f us   (x1 per slot)\n", inv_c, inv_c / CLK_MHZ);
      printf("  per-symbol MRC  %9.0f cyc  %7.1f us   (x%d)\n", sym_c, sym_c / CLK_MHZ, NSYM);
      printf("  => per slot     %9.0f cyc  %7.1f us\n", slot_c, slot_c / CLK_MHZ);
      /* NB: do NOT use `cyc` as the unhoisted baseline -- that is the split
       * wrapper (which loads chFext twice) run NSYM times, a config nobody ships.
       * The real unhoisted reference is the monolithic kernel, 38376 cyc/symbol. */
      printf("  reference: monolithic HVX %.1f us/slot, ARM NEON ch-comp ~1501 us/slot\n",
             NSYM * 38376.0 / CLK_MHZ);
    }
  }
#endif
#if defined(HAVE_LLR64)
  /*
   * End-to-end: stage 1 (already checked above) -> 64QAM L-best ML LLR for both
   * layers -> fused demap+descramble -> compare against the CODEWORD golden.
   * Golden must come from a vector file generated with OAI_LBEST=1 and
   * OAI_LBEST_PAT unset/0 (pattern 0 is what this kernel implements).
   */
  /* ---- 256QAM L-best, pattern 0 (5x5). Qm = 8, so the store stride IS the
   * codeword stride and the demap is a pure 2-layer interleave. ---- */
  if (h.mod_order == 8 && h.nb_layer == 2) {
    const uint32_t nre = h.length;
    /* nr_compute_ML_llr defaults pat256 to 1 (3x3), NOT 0 */
    const char *ep = getenv("OAI_LBEST_PAT256");
    const int pat256 = ep ? atoi(ep) : 1;
    int16_t *t0 = xalloc(((size_t)nre + 64) * 8 * sizeof(int16_t));
    int16_t *t1 = xalloc(((size_t)nre + 64) * 8 * sizeof(int16_t));
    int16_t *cw = xalloc(n_llr * sizeof(int16_t));
    if (t0 && t1 && cw) {
      const INNER_RX_C16 *A = g1 + 0 * h.buffer_length, *B = g1 + 1 * h.buffer_length;
      const INNER_RX_C16 *M0 = g1 + 2 * h.buffer_length, *M1 = g1 + 3 * h.buffer_length;
      const INNER_RX_C16 *R01 = g1 + 4 * h.buffer_length, *R10 = g1 + 5 * h.buffer_length;
      for (int it = 0; it < N_WARMUP; it++) {
        inner_rx_llr256_lbest_hvx(A, B, M0, M1, t0, R01, nre, pat256, g_sim_llrsc);
        inner_rx_llr256_lbest_hvx(B, A, M1, M0, t1, R10, nre, pat256, g_sim_llrsc);
      }
      const unsigned long long c0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++) {
        inner_rx_llr256_lbest_hvx(A, B, M0, M1, t0, R01, nre, pat256, g_sim_llrsc);
        inner_rx_llr256_lbest_hvx(B, A, M1, M0, t1, R10, nre, pat256, g_sim_llrsc);
      }
      const unsigned long long c1 = READ_PCYCLES();
      /* Qm=8: stride-8 source IS the per-layer codeword stride */
      inner_rx_demap_descramble_s8(nre, 8, t0, t1, scramble, cw);
      uint32_t nb = 0, first = 0; long amax = 0, asum = 0;
      uint32_t perbit[8] = {0}, perlayer[2] = {0};
      for (uint32_t k = 0; k < n_llr; k++) {
        const long d = (long)cw[k] - golden[k];
        if (d) { if (!nb) first = k; nb++; const long a = d < 0 ? -d : d;
                 if (a > amax) amax = a; asum += a;
                 perbit[k & 7]++; perlayer[(k / 8) & 1]++; }
      }
      const double cc = (double)(c1 - c0) / N_ITER;
      printf("\n256QAM L-best pattern %d (%s), both layers:\n", pat256, pat256 == 0 ? "5x5" : "3x3");
      if (!nb)
        printf("  BIT-EXACT vs codeword golden over %u LLRs\n", n_llr);
      else
        printf("  %u/%u differ (%.4f%%), first at %u: got %d want %d; max|d| %ld mean|d| %.2f\n",
               nb, n_llr, 100.0 * nb / n_llr, first, cw[first], golden[first], amax, (double)asum / nb);
      if (nb) {
        printf("  per-bit {I0 Q0 I1 Q1 I2 Q2 I3 Q3} =");
        for (int q = 0; q < 8; q++) printf(" %u", perbit[q]);
        printf("\n  per-layer {L0 L1} = %u %u   (of %u each)\n", perlayer[0], perlayer[1], n_llr / 2);
      }
      printf("  %9.0f cyc/symbol (both layers) -> %.1f us; x12 = %.1f us/slot\n",
             cc, cc / CLK_MHZ, 12.0 * cc / CLK_MHZ);
      bad += nb;
    }
  }

  if (h.mod_order == 2 && h.nb_layer == 2) {
    /* 2-layer QPSK is FULL ML, not L-best: exact max-log over the interferer's 4 points.
     * Chain is llr(layer0) + llr(layer1) -> word interleave -> descramble, and the demap
     * here is a plain shuffle rather than the QM=6 scatter, so no VTCM is needed. */
    const uint32_t nre = h.length;
    int16_t *tl0 = xalloc(((size_t)nre + 64) * 2 * sizeof(int16_t));
    int16_t *tl1 = xalloc(((size_t)nre + 64) * 2 * sizeof(int16_t));
    int16_t *cw = xalloc(((size_t)n_llr + 256) * sizeof(int16_t));
    int16_t *out = xalloc(((size_t)n_llr + 256) * sizeof(int16_t));
    if (tl0 && tl1 && cw && out) {
      const INNER_RX_C16 *g_rxC0 = g1 + 0 * h.buffer_length, *g_rxC1 = g1 + 1 * h.buffer_length;
      const INNER_RX_C16 *g_rho01 = g1 + 4 * h.buffer_length, *g_rho10 = g1 + 5 * h.buffer_length;
      /* shift 4 = nr_ml_llr_shift(), which nr_compute_ML_llr applies for QPSK only */
      for (int it = 0; it < N_WARMUP; it++) {
        inner_rx_llr_qpsk_2layer_hvx(nre, g_rxC0, g_rxC1, g_rho01, tl0, 4);
        inner_rx_llr_qpsk_2layer_hvx(nre, g_rxC1, g_rxC0, g_rho10, tl1, 4);
      }
      const unsigned long long q0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++) {
        inner_rx_llr_qpsk_2layer_hvx(nre, g_rxC0, g_rxC1, g_rho01, tl0, 4);
        inner_rx_llr_qpsk_2layer_hvx(nre, g_rxC1, g_rxC0, g_rho10, tl1, 4);
      }
      const unsigned long long q1 = READ_PCYCLES();
      const unsigned long long d0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++)
        inner_rx_demap2_qm2_hvx(nre, tl0, tl1, cw);
      const unsigned long long d1 = READ_PCYCLES();
      inner_rx_descramble_out_hvx(n_llr, cw, scramble, out);

      uint32_t nb = 0, first = 0;
      long amax = 0;
      for (uint32_t k = 0; k < n_llr; k++) {
        const long d = (long)out[k] - (long)golden[k];
        if (d) { if (!nb) first = k; nb++; const long a = d < 0 ? -d : d; if (a > amax) amax = a; }
      }
      const double qc = (double)(q1 - q0) / N_ITER, dc = (double)(d1 - d0) / N_ITER;
      printf("\n2-layer QPSK full-ML (both layers):\n");
      if (!nb)
        printf("  BIT-EXACT vs codeword golden over %u LLRs\n", n_llr);
      else
        printf("  %u/%u differ (%.4f%%), first at %u: got %d want %d; max|d| %ld\n",
               nb, n_llr, 100.0 * nb / n_llr, first, out[first], golden[first], amax);
      printf("  LLR   %9.0f cyc/symbol -> %6.1f us; x12 = %6.1f us/slot\n",
             qc, qc / CLK_MHZ, 12.0 * qc / CLK_MHZ);
      printf("  demap %9.0f cyc/symbol -> %6.1f us; x12 = %6.1f us/slot\n",
             dc, dc / CLK_MHZ, 12.0 * dc / CLK_MHZ);
      bad += nb;
    }
  }

  if (h.mod_order == 4 && h.nb_layer == 2) {
    /* 2-layer 16QAM is FULL ML: exact max-log over the interferer's 16 points. Unlike QPSK
     * there is no post-shift (nr_compute_ML_llr applies nr_ml_llr_shift for qm=2 only). */
    const uint32_t nre = h.length;
    int16_t *tl0 = xalloc(((size_t)nre + 64) * 4 * sizeof(int16_t));
    int16_t *tl1 = xalloc(((size_t)nre + 64) * 4 * sizeof(int16_t));
    int16_t *cw = xalloc(((size_t)n_llr + 256) * sizeof(int16_t));
    int16_t *out = xalloc(((size_t)n_llr + 256) * sizeof(int16_t));
    if (tl0 && tl1 && cw && out) {
      const INNER_RX_C16 *g_rxC0 = g1 + 0 * h.buffer_length, *g_rxC1 = g1 + 1 * h.buffer_length;
      const INNER_RX_C16 *g_mag0 = g1 + 2 * h.buffer_length, *g_mag1 = g1 + 3 * h.buffer_length;
      const INNER_RX_C16 *g_rho01 = g1 + 4 * h.buffer_length, *g_rho10 = g1 + 5 * h.buffer_length;
      for (int it = 0; it < N_WARMUP; it++) {
        inner_rx_llr_16qam_2layer_hvx(nre, g_rxC0, g_rxC1, g_mag0, g_mag1, g_rho01, tl0);
        inner_rx_llr_16qam_2layer_hvx(nre, g_rxC1, g_rxC0, g_mag1, g_mag0, g_rho10, tl1);
      }
      const unsigned long long q0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++) {
        inner_rx_llr_16qam_2layer_hvx(nre, g_rxC0, g_rxC1, g_mag0, g_mag1, g_rho01, tl0);
        inner_rx_llr_16qam_2layer_hvx(nre, g_rxC1, g_rxC0, g_mag1, g_mag0, g_rho10, tl1);
      }
      const unsigned long long q1 = READ_PCYCLES();
      const unsigned long long d0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++)
        inner_rx_demap2_qm4_hvx(nre, tl0, tl1, cw);
      const unsigned long long d1 = READ_PCYCLES();
      inner_rx_descramble_out_hvx(n_llr, cw, scramble, out);

      uint32_t nb = 0, first = 0;
      long amax = 0;
      unsigned perbit[8] = {0};
      for (uint32_t k = 0; k < n_llr; k++) {
        const long d = (long)out[k] - (long)golden[k];
        if (d) { if (!nb) first = k; nb++; const long a = d < 0 ? -d : d; if (a > amax) amax = a;
                 perbit[k & 7]++; }
      }
      const double qc = (double)(q1 - q0) / N_ITER, dc = (double)(d1 - d0) / N_ITER;
      printf("\n2-layer 16QAM full-ML (both layers):\n");
      if (!nb)
        printf("  BIT-EXACT vs codeword golden over %u LLRs\n", n_llr);
      else {
        printf("  %u/%u differ (%.4f%%), first at %u: got %d want %d; max|d| %ld\n",
               nb, n_llr, 100.0 * nb / n_llr, first, out[first], golden[first], amax);
        printf("  per-bit {L0b0..L0b3 L1b0..L1b3} =");
        for (int q = 0; q < 8; q++) printf(" %u", perbit[q]);
        printf("\n");
      }
      printf("  LLR   %9.0f cyc/symbol -> %6.1f us; x12 = %6.1f us/slot\n",
             qc, qc / CLK_MHZ, 12.0 * qc / CLK_MHZ);
      printf("  demap %9.0f cyc/symbol -> %6.1f us; x12 = %6.1f us/slot\n",
             dc, dc / CLK_MHZ, 12.0 * dc / CLK_MHZ);
      bad += nb;
    }
  }

  if (h.mod_order == 6 && h.nb_layer == 2) {
    const uint32_t nre = h.length;
    int16_t *tl0 = xalloc(((size_t)nre + 64) * 8 * sizeof(int16_t));
    int16_t *tl1 = xalloc(((size_t)nre + 64) * 8 * sizeof(int16_t));
    int16_t *cw = xalloc(n_llr * sizeof(int16_t));
    if (tl0 && tl1 && cw) {
      const INNER_RX_C16 *g_rxC0 = g1 + 0 * h.buffer_length, *g_rxC1 = g1 + 1 * h.buffer_length;
      const INNER_RX_C16 *g_mag0 = g1 + 2 * h.buffer_length, *g_mag1 = g1 + 3 * h.buffer_length;
      const INNER_RX_C16 *g_rho01 = g1 + 4 * h.buffer_length, *g_rho10 = g1 + 5 * h.buffer_length;

      for (int it = 0; it < N_WARMUP; it++) {
        inner_rx_llr64_lbest_hvx(g_rxC0, g_rxC1, g_mag0, g_mag1, tl0, g_rho01, nre, g_sim_llrsc);
        inner_rx_llr64_lbest_hvx(g_rxC1, g_rxC0, g_mag1, g_mag0, tl1, g_rho10, nre, g_sim_llrsc);
      }
      const unsigned long long l0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++) {
        inner_rx_llr64_lbest_hvx(g_rxC0, g_rxC1, g_mag0, g_mag1, tl0, g_rho01, nre, g_sim_llrsc);
        inner_rx_llr64_lbest_hvx(g_rxC1, g_rxC0, g_mag1, g_mag0, tl1, g_rho10, nre, g_sim_llrsc);
      }
      const unsigned long long l1 = READ_PCYCLES();
      /* time the demap+descramble pass separately: is the FUSE=1 store-fusion
       * idea worth carrying over to Hexagon? */
      for (int it = 0; it < N_WARMUP; it++)
        inner_rx_demap_descramble_s8(nre, 6, tl0, tl1, scramble, cw);
      const unsigned long long d0 = READ_PCYCLES();
      for (int it = 0; it < N_ITER; it++)
        inner_rx_demap_descramble_s8(nre, 6, tl0, tl1, scramble, cw);
      const unsigned long long d1 = READ_PCYCLES();
      const double dc = (double)(d1 - d0) / N_ITER;

      /* ------------------------------------------------------------------
       * n-DEPENDENCE PROBE. Same input arrays, two different `length` values,
       * so the ONLY difference is how many REs the final 64-RE block holds.
       * Compares the kernel against ITSELF -- no golden, no demap involved.
       *   run A: length = nre            (partial tail, e.g. 12)
       *   run B: length = nre rounded UP to a multiple of 16
       * If RE `nre & ~15` differs between them, the kernel's output for a given
       * RE depends on the tail size, with identical inputs.
       * ------------------------------------------------------------------ */
      {
        const uint32_t nre_up = (nre + 15u) & ~15u;
        if (nre_up != nre && nre_up <= h.buffer_length) {
          int16_t *tA = xalloc(((size_t)nre_up + 64) * 8 * sizeof(int16_t));
          int16_t *tB = xalloc(((size_t)nre_up + 64) * 8 * sizeof(int16_t));
          if (tA && tB) {
            memset(tA, 0, ((size_t)nre_up + 64) * 8 * sizeof(int16_t));
            memset(tB, 0, ((size_t)nre_up + 64) * 8 * sizeof(int16_t));
            inner_rx_llr64_lbest_hvx(g_rxC0, g_rxC1, g_mag0, g_mag1, tA, g_rho01, nre, g_sim_llrsc);
            inner_rx_llr64_lbest_hvx(g_rxC0, g_rxC1, g_mag0, g_mag1, tB, g_rho01, nre_up, g_sim_llrsc);
            const uint32_t blk = nre & ~63u; /* first RE of the final 64-block */
            uint32_t nd = 0, fd = 0;
            for (uint32_t re = blk; re < nre; re++)
              for (int b = 0; b < 6; b++) {
                const uint32_t k = re * 8u + (uint32_t)b;
                if (tA[k] != tB[k]) { if (!nd) fd = re; nd++; }
              }
            printf("\nn-dependence probe: length %u (tail %u) vs %u (tail %u), REs [%u,%u)\n",
                   nre, nre - blk, nre_up, nre_up - blk, blk, nre);
            if (nd == 0) {
              printf("  IDENTICAL -- the kernel's output does NOT depend on the tail size,\n"
                     "  so the divergence is in the REFERENCE's partial 16-RE group\n");
            } else {
              printf("  %u LLRs differ, first at RE %u: tailA=%d tailB=%d\n", nd, fd,
                     tA[fd * 8], tB[fd * 8]);
              printf("  => the kernel IS n-dependent with identical inputs\n");
            }
          }
        }
      }

      uint32_t lbad = 0, first = 0; long absmax = 0, abssum = 0;
      for (uint32_t k = 0; k < n_llr; k++) {
        const long d = (long)cw[k] - golden[k];
        if (d) { if (!lbad) first = k; lbad++; const long a = d < 0 ? -d : d;
                 if (a > absmax) absmax = a; abssum += a; }
      }
      const double lc = (double)(l1 - l0) / N_ITER;
      printf("\nML LLR (64QAM L-best pattern 0), both layers:\n");
      if (lbad == 0) {
        printf("  BIT-EXACT vs codeword golden over %u LLRs\n", n_llr);
      } else {
        printf("  %u/%u LLRs differ (%.4f%%), first at %u: got %d want %d\n",
               lbad, n_llr, 100.0 * lbad / n_llr, first, cw[first], golden[first]);
        printf("  max|diff| %ld, mean|diff| over mismatches %.2f\n", absmax, (double)abssum / lbad);
      }
      printf("  %9.0f cyc/symbol (both layers) -> %.1f us; x12 = %.1f us/slot\n",
             lc, lc / CLK_MHZ, 12.0 * lc / CLK_MHZ);
      printf("  demap+descramble (SCALAR reference):      %9.0f cyc -> %.1f us; x12 = %.1f us/slot\n",
             dc, dc / CLK_MHZ, 12.0 * dc / CLK_MHZ);

      /* HVX demap (vscatter into VTCM) + elementwise descramble */
      {
        int16_t *cwv = (int16_t *)vtcm_base();          /* codeword must live in VTCM */
        int16_t *scr = cwv + ((n_llr + 63) & ~63u) + 64; /* scramble copy, also VTCM-resident */
        if (cwv) {
          for (uint32_t k = 0; k < n_llr; k++) scr[k] = scramble[k];
          for (int it = 0; it < N_WARMUP; it++) {
            inner_rx_demap_hvx(nre, tl0, tl1, cwv);
            inner_rx_descramble_hvx(n_llr, cwv, scr);
          }
          const unsigned long long h0 = READ_PCYCLES();
          for (int it = 0; it < N_ITER; it++) {
            inner_rx_demap_hvx(nre, tl0, tl1, cwv);
            inner_rx_descramble_hvx(n_llr, cwv, scr);
          }
          const unsigned long long h1 = READ_PCYCLES();
          const double hc = (double)(h1 - h0) / N_ITER;
          /* The production path no longer descrambles in place and memcpy's out of
           * VTCM -- it descrambles VTCM -> DDR in one pass, because that memcpy
           * cost 4486 us/slot on hardware. Prove the fused kernel is identical to
           * the in-place one it replaced. */
          {
            int16_t *fused = xalloc(n_llr * sizeof(int16_t));
            int16_t *plain = xalloc(n_llr * sizeof(int16_t));
            if (fused && plain) {
              inner_rx_demap_hvx(nre, tl0, tl1, cwv);
              inner_rx_descramble_out_hvx(n_llr, cwv, scr, fused);
              inner_rx_demap_hvx(nre, tl0, tl1, cwv);
              inner_rx_descramble_hvx(n_llr, cwv, scr);
              memcpy(plain, cwv, n_llr * sizeof(int16_t));
              uint32_t fbad = 0, ffirst = 0;
              for (uint32_t k = 0; k < n_llr; k++)
                if (fused[k] != plain[k]) { if (!fbad) ffirst = k; fbad++; }
              printf("  fused descramble->DDR vs in-place+copy: %s",
                     fbad ? "" : "IDENTICAL\n");
              if (fbad)
                printf("%u/%u differ, first at %u (%d vs %d)\n", fbad, n_llr, ffirst,
                       fused[ffirst], plain[ffirst]);
              /* leave cwv holding the in-place result for the check below */
            }
          }

          uint32_t hbad = 0, hfirst = 0;
          for (uint32_t k = 0; k < n_llr; k++)
            if (cwv[k] != golden[k]) { if (!hbad) hfirst = k; hbad++; }
          printf("  demap+descramble (HVX vscatter):          %9.0f cyc -> %.1f us; x12 = %.1f us/slot  (%.2fx)\n",
                 hc, hc / CLK_MHZ, 12.0 * hc / CLK_MHZ, dc / hc);
          if (hbad)
            printf("    HVX demap MISMATCH %u/%u, first at %u: got %d want %d\n",
                   hbad, n_llr, hfirst, cwv[hfirst], golden[hfirst]);
          else
            printf("    HVX demap BIT-EXACT vs codeword golden\n");
          bad += hbad;
          printf("\n  inner_rx TOTAL on HVX = %.1f us/slot  (stage1 %.1f + LLR %.1f + demap %.1f)\n",
                 167.6 + 12.0 * (lc + hc) / CLK_MHZ, 167.6, 12.0 * lc / CLK_MHZ, 12.0 * hc / CLK_MHZ);
          /* The ARM 4840 us and the hardcoded 167.6 us stage-1 figure are both for a FULL
           * 273-PRB symbol (3276 REs). Comparing a short test vector against them would
           * flatter the DSP by shrinking only its side of the ratio. */
          if (nre >= 3264)
            printf("  ARM fused inner_rx = 4840 us/slot  -> %.2fx\n",
                   4840.0 / (167.6 + 12.0 * (lc + hc) / CLK_MHZ));
          else
            printf("  (no ARM ratio: 4840 us and the 167.6 us stage-1 term are full-273-PRB\n"
                   "   figures; this vector is %u REs, so the comparison would be bogus)\n", nre);
        }
      }

      bad += lbad;
    }
  }
#endif
  printf("%s\n", bad ? "RESULT: FAIL" : "RESULT: PASS");
  return bad ? 1 : 0;
}
