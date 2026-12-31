/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * The Hexagon inner-RX module through its offload interface against the CPU's receiver (nr_inner_rx_2layer_f16,
 * nr_compute_deflated_llr): slots of 12 symbols of 273 PRB with two channel estimates, RE maps on some symbols, a PTRS phase error
 * and descrambling. The LLRs are not the CPU's to the bit (division, rounding): passes if the first-bit decisions against the sent
 * symbols are within 2% + 5 of the CPU's. Arguments: number of runs for the times, correlated (1: the channel is constant over 12
 * REs, 0: independent REs), layers
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "nr_inner_rx_offload.h"
#include "nr_compute_llr.h"
#include "openair1/PHY/nr_phy_common/src/nr_lbest_f16.h"

int nr_irx_init(uint32_t, int, int);
int nr_irx_shutdown(void);
void *nr_irx_alloc_host(size_t);
int nr_irx_free_host(void *);
int nr_irx_register_host(const void *, size_t);
nr_irx_ctx_t *nr_irx_acquire(void);
void nr_irx_release(nr_irx_ctx_t *);
void *nr_irx_staging(nr_irx_ctx_t *, int, int);
int nr_irx_run(nr_irx_ctx_t *, const nr_irx_sym_t *, int, const nr_irx_params_t *);

static uint64_t rs = 0x5c4;
static double urand(void)
{
  rs = rs * 6364136223846793005ull + 1442695040888963407ull;
  return ((double)(rs >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(void)
{
  return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand());
}
static double now(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + 1e-9 * t.tv_nsec;
}

#define NSYM 12
#define NRE (273 * 12)
#define STRIDE 3280

// the batch again with the RX in rows of rxdataF and the LLRs one symbol after the other, both in alloc_host memory;
// full: without the symbols that have an RE map, the RX is read in place. The LLRs have to be those of cw
#define FFT 4096
static int in_place(nr_irx_ctx_t *x, const nr_irx_sym_t *sym, const nr_irx_params_t *p, const int16_t *cw, size_t cw_step, bool full)
{
  const int llr_re = p->nb_layers * p->mod_order;
  c16_t *rxd = nr_irx_alloc_host(sizeof(c16_t) * p->nb_rx * NSYM * FFT);
  int16_t *llr = nr_irx_alloc_host(sizeof(int16_t) * (NSYM + 1) * NRE * llr_re);
  c16_t *src = malloc(sizeof(c16_t) * NSYM * p->nb_rx * STRIDE); // the module gathers into the staging
  for (int k = 0; k < NSYM; k++)
    memcpy(src + k * p->nb_rx * STRIDE, sym[k].rxF, sizeof(c16_t) * p->nb_rx * STRIDE);
  int bad = !rxd || !llr || nr_irx_register_host(rxd, sizeof(c16_t) * p->nb_rx * NSYM * FFT) != 0;
  for (int run = 0; run < 20 && !bad; run++) {
    nr_irx_sym_t s2[NSYM];
    int n = 0, of[NSYM];
    int16_t *out = llr;
    memset(rxd, run, sizeof(c16_t) * p->nb_rx * NSYM * FFT);
    memset(llr, 0x55, sizeof(int16_t) * NSYM * NRE * llr_re);
    for (int k = run % 5; k < NSYM; k++) { // the split between the DSPs at different places
      if (full && sym[k].re_map)
        continue;
      s2[n] = sym[k];
      for (int a = 0; a < p->nb_rx; a++) {
        c16_t *row = rxd + (a * NSYM + k) * FFT + run % 3 * 12;
        for (uint32_t i = 0; i < sym[k].length; i++)
          row[sym[k].re_map ? sym[k].re_map[i] : i] = src[(k * p->nb_rx + a) * STRIDE + i];
        s2[n].rx_ant[a] = row;
      }
      s2[n].rxF = NULL;
      s2[n].llr_cw = out;
      out += sym[k].length * llr_re;
      of[n++] = k;
    }
    bad = nr_irx_run(x, s2, n, p) != 0;
    for (int i = 0; i < n && !bad; i++)
      bad = memcmp(s2[i].llr_cw, cw + of[i] * cw_step, sizeof(int16_t) * s2[i].length * llr_re) != 0;
  }
  free(src);
  nr_irx_free_host(rxd);
  nr_irx_free_host(llr);
  return bad;
}

int main(int argc, char **argv)
{
  const int runs = argc > 1 ? atoi(argv[1]) : 100, corr = argc > 2 ? atoi(argv[2]) : 1, nl = argc > 3 ? atoi(argv[3]) : 2;
  if (nr_irx_init(NRE, 4, 2)) {
    fprintf(stderr, "no DSP: skipped\n");
    return 77;
  }
  const size_t llr_max = (size_t)NRE * 4 * 8;
  int16_t *cw = calloc(NSYM * llr_max, 2), *cw1 = malloc(NSYM * llr_max * 2), *ref = malloc(NSYM * llr_max * 2),
          *scr16 = malloc(llr_max * 2 + 64);
  c16_t *chx = aligned_alloc(64, sizeof(c16_t) * 16 * STRIDE), *rxc = aligned_alloc(64, sizeof(c16_t) * 4 * STRIDE);
  int8_t *sgn = malloc(NSYM * 4 * NRE);
  uint32_t *bits = malloc(NSYM * llr_max / 8 + 64);
  for (size_t i = 0; i < NSYM * llr_max / 32 + 16; i++)
    bits[i] = (uint32_t)(urand() * 4294967296.0);
  int16_t *lay[4];
  for (int l = 0; l < 4; l++)
    lay[l] = aligned_alloc(64, STRIDE * 8 * sizeof(int16_t));
  int fails = 0;
  for (int qm = 6; qm <= 8; qm += 2)
    for (int id = 0; id < 3; id++)
      for (int nb_rx = nl == 2 ? 2 : 4; nb_rx <= 4; nb_rx += 2) {
        const int det = (const int[]){NR_IRX_DET_MMSE, NR_IRX_DET_LBEST, NR_IRX_DET_ML}[id];
        const int shift = nb_rx == 2 ? 8 : 9, M = 1 << (qm / 2);
        const double amp = 800, sk = qm == 6 ? 6.48 : 13.04, sig = amp * (qm == 6 ? 0.03 : 0.015);
        const float lambda = 1.0f;
        nr_irx_ctx_t *x = nr_irx_acquire();
        for (int c = 0; c < 2; c++) {
          c16_t *ch = nr_irx_staging(x, c, NR_IRX_STAGING_CH);
          for (int r = 0; r < nl * nb_rx; r++)
            for (int i = 0; i < NRE; i++)
              ch[r * STRIDE + i] = corr && i % 12 ? ch[r * STRIDE + i - 1] : (c16_t){lrint(gauss() * amp), lrint(gauss() * amp)};
        }
        memcpy(nr_irx_staging(x, 0, NR_IRX_STAGING_SCRAMBLE), bits, NSYM * llr_max / 8 + 64);
        nr_irx_sym_t sym[NSYM] = {0};
        uint32_t bit = 0;
        double tc = 0;
        for (int k = 0; k < NSYM; k++) {
          const c16_t *ch = nr_irx_staging(x, k / 6, NR_IRX_STAGING_CH);
          c16_t *rx = nr_irx_staging(x, k, NR_IRX_STAGING_RX);
          uint16_t *map = nr_irx_staging(x, k, NR_IRX_STAGING_REMAP);
          uint32_t len = 0;
          for (int i = 0; i < NRE; i++)
            if (k % 6 != 2 || i % 24 != 7)
              map[len++] = i;
          for (uint32_t i = 0; i < len; i++) {
            double xs[4][2];
            for (int l = 0; l < nl; l++) {
              for (int q = 0; q < 2; q++)
                xs[l][q] = (2 * (int)(urand() * M) - M + 1) / sk;
              sgn[(k * NRE + i) * nl + l] = xs[l][0] < 0 ? -1 : 1;
            }
            for (int a = 0; a < nb_rx; a++) {
              double yr = gauss() * sig, yi = gauss() * sig;
              for (int l = 0; l < nl; l++) {
                const c16_t h = ch[(l * nb_rx + a) * STRIDE + map[i]];
                yr += h.r * xs[l][0] - h.i * xs[l][1];
                yi += h.r * xs[l][1] + h.i * xs[l][0];
              }
              rx[a * STRIDE + i] = (c16_t){lrint(yr), lrint(yi)};
            }
          }
          const c16_t cpe = k == 3 ? (c16_t){32610, 3200} : (c16_t){32767, 0};
          sym[k] = (nr_irx_sym_t){.rxF = rx,
                                  .chF = ch,
                                  .re_map = len == NRE ? NULL : map,
                                  .scramble = nr_irx_staging(x, 0, NR_IRX_STAGING_SCRAMBLE),
                                  .scramble_offset = bit,
                                  .llr_cw = cw + k * llr_max,
                                  .length = len,
                                  .stride = STRIDE,
                                  .ch_stride = STRIDE,
                                  .cpe = cpe};
          for (int r = 0; r < nl * nb_rx; r++)
            for (uint32_t i = 0; i < len; i++)
              chx[r * STRIDE + i] = ch[r * STRIDE + map[i]];
          memcpy(rxc, rx, sizeof(c16_t) * nb_rx * STRIDE);
          for (uint32_t i = 0; i < len * nl * qm; i++)
            scr16[i] = (bits[(bit + i) >> 5] >> ((bit + i) & 31)) & 1 ? -1 : 1;
          const double t0 = now();
          const int lbest = det == NR_IRX_DET_MMSE ? NR_LBEST_L1 : det == NR_IRX_DET_ML ? NR_LBEST_ML : NR_LBEST_WINDOW;
          int16_t *rk = ref + k * llr_max;
          if (nl == 2) {
            nr_inner_rx_2layer_f16(len, STRIDE, nb_rx, rxc, chx, cpe, qm, lbest, lambda, shift, NULL, NULL, rk, scr16);
          } else {
            const uint8_t qms[4] = {qm, qm, qm, qm};
            nr_compute_deflated_llr(nl, nb_rx, len, STRIDE, rxc, chx, cpe, shift, qms, lbest, lambda, lay);
          }
          tc += now() - t0;
          for (uint32_t i = 0; nl > 2 && i < len * nl * qm; i++)
            rk[i] = lay[i / qm % nl][i / (nl * qm) * qm + i % qm] * scr16[i];
          bit += len * nl * qm;
        }
        const nr_irx_params_t p =
            {.nb_layers = nl, .nb_rx = nb_rx, .mod_order = qm, .detector = det, .output_shift = shift, .lambda = lambda};
        double tmin = 1e9, tsum = 0;
        int r = 0;
        for (int i = 0; i < runs + 1 && !r; i++) {
          const double t0 = now();
          r = nr_irx_run(x, sym, NSYM, &p);
          const double t = now() - t0;
          if (i == 0) // fresh data: the runs after it would hide a cache that is not written back or invalidated
            memcpy(cw1, cw, NSYM * llr_max * 2);
          else {
            tsum += t;
            tmin = t < tmin ? t : tmin;
          }
        }
        memset(cw, 0, NSYM * llr_max * 2);
        for (int k = 0; k < NSYM && !r; k++) // one symbol per call: only one DSP has something to do
          r = nr_irx_run(x, sym + k, 1, &p);
        const bool direct = !r && !in_place(x, sym, &p, cw1, llr_max, true) && !in_place(x, sym, &p, cw1, llr_max, false);
        nr_irx_release(x);
        long d1 = 0, big = 0, maxd = 0, flips = 0, ec = 0, ed = 0;
        double sr = 0;
        for (int k = 0; k < NSYM; k++) {
          const int16_t *g = cw1 + k * llr_max, *f = ref + k * llr_max;
          for (uint32_t i = 0; i < sym[k].length * nl * qm; i++) {
            const long e = labs((long)g[i] - f[i]);
            sr += abs(f[i]);
            d1 += e > 1;
            big += e > 2 + labs(f[i]) / 32;
            maxd = e > maxd ? e : maxd;
            flips += (long)g[i] * f[i] < 0;
          }
          for (uint32_t i = 0; i < sym[k].length * nl; i++) {
            const uint32_t b = sym[k].scramble_offset + i * qm;
            const int s = ((bits[b >> 5] >> (b & 31)) & 1 ? -1 : 1) * sgn[k * NRE * nl + i];
            ec += f[i * qm] * s <= 0;
            ed += g[i * qm] * s <= 0;
          }
        }
        const bool same = !memcmp(cw, cw1, NSYM * llr_max * 2);
        const int bad = r || !same || !direct || ed > ec + ec / 50 + 5;
        fails += bad;
        printf(
            "%s %dL %3dQAM %-5s %d Rx: %u LLRs, mean |LLR| %.0f, off by > 1: %.2f%%, by > 3%%: %ld, max %ld, sign flips %ld; "
            "MSB errors CPU %ld DSP %ld | DSP %.0f us (min %.0f), CPU 1 thread %.0f\n",
            !same    ? "FAIL (runs differ)"
            : !direct ? "FAIL (in place)"
            : bad ? "FAIL"
                  : "ok  ",
            nl,
            1 << qm,
            det == NR_IRX_DET_MMSE ? "MMSE"
            : det == NR_IRX_DET_ML ? "ML"
                                   : "Lbest",
            nb_rx,
            bit,
            sr / bit,
            100.0 * d1 / bit,
            big,
            maxd,
            flips,
            ec,
            ed,
            tsum / runs * 1e6,
            tmin * 1e6,
            tc * 1e6);
        fflush(stdout);
      }
  nr_irx_shutdown();
  printf("%s\n", fails ? "FAILED" : "passed");
  return fails != 0;
}
