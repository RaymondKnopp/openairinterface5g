/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Implements PDCCH physical channel TX/RX procedures (36.211) and DCI encoding/decoding (36.212/36.213). Current LTE
 * compliance V8.6 2009-03.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>


#include "executables/softmodem-common.h"
#include "nr_transport_proto_ue.h"
#include "PHY/CODING/nrPolar_tools/nr_polar_dci_defs.h"
#include "PHY/phy_extern.h"
#include "PHY/CODING/coding_extern.h"
#include "PHY/nr_phy_common/inc/nr_phy_common.h"
#include "PHY/NR_REFSIG/nr_refsig.h"
#include "PHY/sse_intrin.h"
#include "common/utils/nr/nr_common.h"
#include <openair1/PHY/TOOLS/phy_scope_interface.h>
#include "PHY/NR_UE_ESTIMATION/nr_estimation.h"

#include "assertions.h"
#include "T.h"

// #define NR_PDCCH_DCI_DEBUG // activates NR_PDCCH_DCI_DEBUG logs
#ifdef NR_PDCCH_DCI_DEBUG
#define LOG_DDD(a, ...) printf("<-NR_PDCCH_DCI_DEBUG (%s)-> " a, __func__, ##__VA_ARGS__ )
#define LOG_DSYMB(b)                                                               \
  LOG_DDD("RB[c_rb %d] \t RE[re %d] => rxF_ext[%d]=(%d,%d)\t rxF[%d]=(%d,%d)\n" b, \
          c_rb,                                                                    \
          i,                                                                       \
          j,                                                                       \
          rxF_ext[j].r,                                                            \
          rxF_ext[j].i,                                                            \
          i,                                                                       \
          rxF[i].r,                                                                \
          rxF[i].i)
#else
#define LOG_DDD(a...)
#define LOG_DSYMB(a...)
#endif

#define NR_NBR_CORESET_ACT_BWP 3 // The number of CoreSets per BWP is limited to 3 (including initial CORESET: ControlResourceId 0)

#define RE_PER_RB 12
// after removing the 3 DMRS RE, the RB contains 9 RE with PDCCH
#define RE_PER_RB_OUT_DMRS 9

/* REG bundle interleaver of a CORESET (38.211 7.3.2.2): bundle j (CCE j / bundles_per_cce) is at position f[j], in
 * units of REG bundles of the first CORESET symbol. Returns the number of bundles. */
static int nr_pdcch_bundle_interleaver(int coreset_nbr_rb,
                                       int coreset_time_dur,
                                       int reg_bundle_size_L_in,
                                       int coreset_interleaver_size_R,
                                       int n_shift,
                                       int *B_rb,
                                       int *bundles_per_cce,
                                       int f[])
{
  const int N_regs = coreset_nbr_rb * coreset_time_dur;
  /* interleaving will be done only if reg_bundle_size_L != 0 */
  const int interleaved = reg_bundle_size_L_in != 0;
  const int reg_bundle_size_L = interleaved ? reg_bundle_size_L_in : 6;
  const int coreset_C = interleaved ? N_regs / (coreset_interleaver_size_R * reg_bundle_size_L) : 0;
  *B_rb = reg_bundle_size_L / coreset_time_dur; // nb of RBs occupied by each REG bundle
  *bundles_per_cce = NR_NB_REG_PER_CCE / reg_bundle_size_L;
  const int n_bundles = N_regs / NR_NB_REG_PER_CCE * *bundles_per_cce;
  for (int j = 0, r = 0, c = 0; j < n_bundles; j++) {
    if (!interleaved) {
      f[j] = j;
    } else {
      if (r == coreset_interleaver_size_R) {
        r = 0;
        c++;
      }
      f[j] = (r * coreset_C + c + n_shift) % (N_regs / reg_bundle_size_L);
      r++;
    }
  }
  return n_bundles;
}

/* The E = L * 108 rate-matched LLRs of one PDCCH candidate, in one pass over its REs: demapping (the candidate's REG
 * bundles in increasing frequency, one CORESET symbol after the other, 38.211 7.3.2.5), clipping to [-32, 31] and
 * unscrambling (38.211 7.3.2.3, seq = the candidate's scrambling sequence).
 * llr: the compensated REs of the CORESET (9 per RB), llr_stride REs per symbol. */
static void nr_pdcch_candidate_llr(const c16_t *llr,
                                   int llr_stride,
                                   int coreset_time_dur,
                                   int B_rb,
                                   int bundles_per_cce,
                                   const int f[],
                                   int cce,
                                   int L,
                                   const uint32_t *seq,
                                   int16_t *z)
{
  const int nb = L * bundles_per_cce;
  int pos[nb];
  for (int b = 0; b < nb; b++) { // the candidate's bundle positions in increasing order
    const int v = f[cce * bundles_per_cce + b];
    int i = b;
    for (; i > 0 && pos[i - 1] > v; i--)
      pos[i] = pos[i - 1];
    pos[i] = v;
  }
  const int chunk = B_rb * RE_PER_RB_OUT_DMRS;
  c16_t *e = (c16_t *)z;
  for (int s = 0; s < coreset_time_dur; s++) {
    for (int b = 0; b < nb; b++) {
      memcpy(e, llr + pos[b] * chunk + s * llr_stride, chunk * sizeof(*e));
      e += chunk;
    }
  }
  const int E = L * 108;
  const simde__m128i bits = simde_mm_setr_epi16(1, 2, 4, 8, 16, 32, 64, 128);
  const simde__m128i lo = simde_mm_set1_epi16(-32), hi = simde_mm_set1_epi16(31);
  int i = 0;
  for (; i + 8 <= E; i += 8) {
    const simde__m128i m =
        simde_mm_cmpeq_epi16(simde_mm_and_si128(simde_mm_set1_epi16((seq[i >> 5] >> (i & 31)) & 0xff), bits), bits);
    simde__m128i x = simde_mm_loadu_si128((simde__m128i *)(z + i));
    x = simde_mm_min_epi16(simde_mm_max_epi16(x, lo), hi);
    simde_mm_storeu_si128((simde__m128i *)(z + i), simde_mm_sub_epi16(simde_mm_xor_si128(x, m), m));
  }
  for (; i < E; i++) {
    const int16_t x = max(-32, min(z[i], 31));
    z[i] = (seq[i >> 5] >> (i & 31)) & 1 ? -x : x;
  }
}

static void nr_pdcch_llr(uint32_t sz, c16_t *rxF, c16_t *llr)
{
  for (int i = 0; i < sz; i++) {
    // We clip the signal
    c16_t res;
    res.r = min(rxF->r, 31);
    res.r = max(-32, res.r);
    res.i = min(rxF->i, 31);
    res.i = max(-32, res.i);
    *llr++ = res;
    LOG_DDD("llr logs: rb=%d i=%d rxF:%d,%d => pdcch_llr:%d,%d\n", i / 18, i, rxF->r, rxF->i, llr->r, llr->i);
    rxF++;
  }
}

// This function will extract the mapped DM-RS PDCCH REs as per 38.211 Section 7.4.1.3.2 (Mapping to physical resources)
static void nr_pdcch_extract_rbs_single(uint32_t rxdataF_sz,
                                        c16_t rxdataF[][rxdataF_sz],
                                        int32_t est_size,
                                        c16_t dl_ch_estimates[][est_size],
                                        int arraySz,
                                        c16_t rxdataF_ext[][arraySz],
                                        c16_t dl_ch_estimates_ext[][arraySz],
                                        NR_DL_FRAME_PARMS *frame_parms,
                                        uint8_t *coreset_freq_dom,
                                        uint32_t rb_offset,
                                        uint32_t coreset_nbr_rb,
                                        uint32_t n_BWP_start,
                                        bool apply_coreset_bitmap)
{
  /*
   * This function is demapping DM-RS PDCCH RE
   * Implementing 38.211 Section 7.4.1.3.2 Mapping to physical resources
   * PDCCH DM-RS signals are mapped on RE a_k_l where:
   * k = 12*n + 4*kprime + 1
   * n=0,1,..
   * kprime=0,1,2
   * According to this equations, DM-RS PDCCH are mapped on k where k%12==1 || k%12==5 || k%12==9
   *
   */

  for (int aarx = 0; aarx < frame_parms->nb_antennas_rx; aarx++) {
    c16_t *dl_ch0 = dl_ch_estimates[aarx];
    c16_t *rxFbase = rxdataF[aarx];
    LOG_DDD("dl_ch0 = &dl_ch_estimates[aarx = (%d)][0]\n", aarx);

    c16_t *dl_ch0_ext = dl_ch_estimates_ext[aarx];
    c16_t *rxF_ext = rxdataF_ext[aarx];

    /*
     * The following for loop handles treatment of PDCCH contained in table rxdataF (in frequency domain).
     * rxdataF is FFT shifted: the first negative frequency of the carrier is at index 0 and the REs of the
     * whole carrier are contiguous, so the REs of a CORESET RB are found at RE_PER_RB * (c_rb + n_BWP_start).
     */

    /* DL CORESET allocation uses six-RB groups. The internal PSCCH
     * descriptor uses an SL-grid-relative start RB and contiguous RB count. */
    const int start = apply_coreset_bitmap ? rb_offset / 6 : rb_offset;
    const int size = apply_coreset_bitmap ? coreset_nbr_rb / 6 : coreset_nbr_rb;
    for (int rb_group = start; rb_group < start + size; rb_group++) {
      /* A DL CORESET uses the 45-bit frequencyDomainResources bitmap from
       * TS 38.331.  PSCCH currently reaches this shared extractor through a
       * compatibility structure whose first two bytes carry start-RB and
       * number-of-RBs directly, so bitmap filtering applies only to PDCCH. */
      if (apply_coreset_bitmap && (coreset_freq_dom[rb_group / 8] & (1 << (7 - (rb_group & 7)))) == 0) {
        continue;
      }
      const int rbs_per_group = apply_coreset_bitmap ? 6 : 1;
      for (int rb = 0; rb < rbs_per_group; rb++) {
        int c_rb = rb_group * rbs_per_group + rb;
        const c16_t *rxF = rxFbase + RE_PER_RB * (c_rb + n_BWP_start);

        const int valid_re[RE_PER_RB_OUT_DMRS] = {0, 2, 3, 4, 6, 7, 8, 10, 11};
        for (int i = 0; i < sizeofArray(valid_re); i++) {
          *rxF_ext++ = rxF[valid_re[i]];
          *dl_ch0_ext++ = dl_ch0[valid_re[i]];
        }
        dl_ch0 += RE_PER_RB;
      }
    }
  }
}

static void nr_pdcch_channel_compensation(int arraySz,
                                          int sz2,
                                          c16_t rxdataF_ext[][sz2],
                                          c16_t dl_ch_estimates_ext[][sz2],
                                          c16_t rxdataF_comp[][arraySz],
                                          int antRx,
                                          uint8_t output_shift)
{
  for (int aarx = 0; aarx < antRx; aarx++) {
    // multiply by conjugated channel, this function require size in _m128i, else it doesn't process all samples
    mult_cpx_conj_vector(dl_ch_estimates_ext[aarx], rxdataF_ext[aarx], rxdataF_comp[aarx], arraySz, output_shift);
  }
}

static void nr_pdcch_detection_mrc(int nb_ant, int sz, c16_t rxdataF_comp[][sz])
{
  c16_t *rx0 = rxdataF_comp[0];
  // MRC on each re of rb
  // input always aligned and accepting tail padding to process all actual samples
  for (int a = 1; a < nb_ant; a++) {
    c16_t *rx = rxdataF_comp[a];
    for (int i = 0; i < sz; i += 4) {
      *(simde__m128i *)(rx0 + i) = simde_mm_adds_epi16(simde_mm_srai_epi16(*(simde__m128i *)(rx0 + i), 1),
                                                       simde_mm_srai_epi16(*(simde__m128i *)(rx + i), 1));
    }
  }
}

/* One CORESET symbol of PDCCH, from the received REs to the compensated REs (9 per RB, increasing frequency), in two
 * passes over the CORESET RBs. The channel estimate is constant over an RB: the average of its 3 DMRS (38.211
 * 7.4.1.3.2), as in nr_pdcch_channel_estimation() without CH_INTERP. Pass 1 estimates and measures the channel level,
 * pass 2 compensates the RB's REs with the conjugate estimate, combines the RX antennas and keeps the data REs.
 * The RBs are those of the CORESET bitmap: bit g is RB rb_offset + 6 g of the BWP (38.331 frequencyDomainResources).
 * Returns the number of REs written. */
static int nr_pdcch_symbol_comp(int nb_rx,
                                int symb_sz,
                                const c16_t rxdataF[][symb_sz],
                                const uint32_t *gold,
                                const uint8_t *freq_dom,
                                int rb_offset,
                                int bwp_start,
                                int dmrs_ref,
                                c16_t *out)
{
  int rbs[45 * 6]; // 45 groups of 6 RBs at most
  int n = 0;
  for (int g = 0; g < 45; g++)
    if (freq_dom[g / 8] & (1 << (7 - (g & 7))))
      for (int rb = 0; rb < 6; rb++)
        rbs[n++] = rb_offset + 6 * g + rb;
  if (n == 0)
    return 0;

  // pass 1: per RB, its 3 DMRS (subcarriers 1, 5, 9; the conjugate QPSK of 38.211 7.4.1.3.1, as get_modulated()),
  // then per antenna the average of the 3 least-squares estimates (c16mulShift() by 15)
  c16_t h[nb_rx][n];
  uint64_t energy[nb_rx];
  memset(energy, 0, sizeof(energy));
  const uint8_t *g8 = (const uint8_t *)gold;
  for (int k = 0; k < n; k++) {
    int pr[3], pi[3];
    for (int m = 0; m < 3; m++) {
      const int idx = (dmrs_ref + rbs[k]) * 3 + m;
      const int b = g8[idx >> 2] >> ((idx * 2) & 7);
      pr[m] = b & 1 ? -23170 : 23170;
      pi[m] = b & 2 ? 23170 : -23170;
    }
    for (int a = 0; a < nb_rx; a++) {
      const c16_t *y = rxdataF[a] + (bwp_start + rbs[k]) * NR_NB_SC_PER_RB;
      int sr = 0, si = 0;
      for (int m = 0; m < 3; m++) {
        const c16_t ym = y[1 + 4 * m];
        sr += (int16_t)((pr[m] * ym.r - pi[m] * ym.i) >> 15);
        si += (int16_t)((pr[m] * ym.i + pi[m] * ym.r) >> 15);
      }
      const c16_t hk = {.r = sr / 3, .i = si / 3};
      h[a][k] = hk;
      energy[a] += (uint64_t)RE_PER_RB_OUT_DMRS * ((int32_t)hk.r * hk.r + (int32_t)hk.i * hk.i);
    }
  }
  int log2_maxh = 0;
  uint64_t max_energy = 0;
  for (int a = 0; a < nb_rx; a++)
    max_energy = max(max_energy, energy[a]);
  // the mean squared estimate over the data REs, the largest over the antennas (nr_channel_level())
  const uint32_t avg = (max_energy + n * RE_PER_RB_OUT_DMRS / 2) / (n * RE_PER_RB_OUT_DMRS);
  log2_maxh = log2_approx(avg) / 2 + 5;

  // pass 2: compensation of all the RB's REs, MRC, then the 9 data REs kept (all but 1, 5, 9)
  for (int k = 0; k < n; k++) {
    simde__m128i c[3];
    for (int a = 0; a < nb_rx; a++) {
      const simde__m128i hv = simde_mm_set1_epi32(*(const int32_t *)&h[a][k]);
      const c16_t *y = rxdataF[a] + (bwp_start + rbs[k]) * NR_NB_SC_PER_RB;
      for (int j = 0; j < 3; j++) {
        const simde__m128i p = oai_mm_cpx_mult_conj(hv, simde_mm_loadu_si128((const simde__m128i *)(y + 4 * j)), log2_maxh);
        c[j] = a == 0 ? p : simde_mm_adds_epi16(simde_mm_srai_epi16(c[j], 1), simde_mm_srai_epi16(p, 1));
      }
    }
    // REs 0 2 3 4 | 6 7 8 10 | 11
    c16_t *o = out + k * RE_PER_RB_OUT_DMRS;
    const simde__m128i o0 = simde_mm_insert_epi32(simde_mm_shuffle_epi32(c[0], SIMDE_MM_SHUFFLE(0, 3, 2, 0)), simde_mm_cvtsi128_si32(c[1]), 3);
    const simde__m128i o1 = simde_mm_unpacklo_epi64(simde_mm_unpackhi_epi64(c[1], c[1]), simde_mm_shuffle_epi32(c[2], SIMDE_MM_SHUFFLE(0, 0, 2, 0)));
    simde_mm_storeu_si128((simde__m128i *)o, o0);
    simde_mm_storeu_si128((simde__m128i *)(o + 4), o1);
    const int32_t o2 = simde_mm_extract_epi32(c[2], 3);
    memcpy(o + 8, &o2, sizeof(o2));
  }
  return n * RE_PER_RB_OUT_DMRS;
}

/* Produce LLRs from received PDCCH signal */
static void nr_rx_pdcch_symbol(PHY_VARS_NR_UE *ue,
                               const UE_nr_rxtx_proc_t *proc,
                               int symbol,
                               int ss_idx,
                               nr_phy_data_t *phy_data,
                               int llr_size_symbol,
                               c16_t rxdataF[ue->frame_parms.nb_antennas_rx][ue->frame_parms.ofdm_symbol_size],
                               c16_t llr[llr_size_symbol],
			       int pscch_processing)
{
  // PSCCH lives on the SL carrier, so chest + RE extraction must use the SL frame params.
  NR_DL_FRAME_PARMS *fp = pscch_processing ? &ue->SL_UE_PHY_PARAMS.sl_frame_params : &ue->frame_parms;
  NR_UE_PDCCH_CONFIG *phy_pdcch_config = &phy_data->phy_pdcch_config;
  fapi_nr_coreset_t *coreset = &phy_pdcch_config->pdcch_config[ss_idx].coreset;
  int32_t pdcch_est_size = ceil_mod(fp->ofdm_symbol_size + LTE_CE_FILTER_LENGTH, 16);
  __attribute__((aligned(16))) c16_t pdcch_dl_ch_estimates[fp->nb_antennas_rx][pdcch_est_size];
  int n_rb, cset_start;
  if (pscch_processing == 0) get_coreset_rballoc(coreset->frequency_domain_resource,&n_rb,&cset_start);
  else {
   cset_start = coreset->frequency_domain_resource[0];
   n_rb = coreset->frequency_domain_resource[1];
  }
  int rb_offset = cset_start + coreset->rb_offset;
  unsigned short scrambling_id = coreset->pdcch_dmrs_scrambling_id;
  int dmrs_ref = 0;
  if (coreset->CoreSetType == NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG)
    dmrs_ref = phy_pdcch_config->pdcch_config[ss_idx].BWPStart;
  const uint32_t *gold = nr_gold_pdcch(fp->N_RB_DL, fp->symbols_per_slot, scrambling_id, proc->nr_slot_rx, symbol);
  if (!pscch_processing) {
    const int n_re = nr_pdcch_symbol_comp(fp->nb_antennas_rx,
                                          fp->ofdm_symbol_size,
                                          rxdataF,
                                          gold,
                                          coreset->frequency_domain_resource,
                                          coreset->rb_offset,
                                          phy_pdcch_config->pdcch_config[ss_idx].BWPStart,
                                          dmrs_ref,
                                          llr);
    UEscopeCopy(ue, pdcchRxdataF_comp, llr, sizeof(c16_t), 1, n_re, 0);
    return;
  }
  // generate pilot
  c16_t pilot[(n_rb + rb_offset + dmrs_ref) * 3] __attribute__((aligned(16)));
  // Note: pilot returned by the following function is already the complex conjugate of the transmitted DMRS
  const int pilot_rb_offset = pscch_processing ? rb_offset + dmrs_ref : 0;
  const int pilot_n_rb = pscch_processing ? n_rb : n_rb + rb_offset + dmrs_ref;
  nr_pdcch_dmrs_ref(gold, pilot + pilot_rb_offset * 3, pilot_n_rb);
  nr_pdcch_channel_estimation(fp,
                              n_rb,
                              rb_offset,
                              dmrs_ref,
                              phy_pdcch_config->pdcch_config[ss_idx].BWPStart,
                              pdcch_est_size,
                              pdcch_dl_ch_estimates,
                              rxdataF,
                              pilot);

  const int32_t rx_size = ceil_mod(fp->N_RB_DL * 12, 32);
  __attribute__((aligned(32))) c16_t rxdataF_ext[fp->nb_antennas_rx][rx_size];
  __attribute__((aligned(32))) c16_t pdcch_dl_ch_estimates_ext[fp->nb_antennas_rx][rx_size];

  nr_pdcch_extract_rbs_single(fp->ofdm_symbol_size,
                              rxdataF,
                              pdcch_est_size,
                              pdcch_dl_ch_estimates,
                              rx_size,
                              rxdataF_ext,
                              pdcch_dl_ch_estimates_ext,
                              fp,
                              coreset->frequency_domain_resource,
                              rb_offset, // coreset->rb_offset?
                              n_rb,
                              phy_pdcch_config->pdcch_config[ss_idx].BWPStart,
                              !pscch_processing);

  LOG_D(NR_PHY_DCI, "in channel level function (dl_ch_estimates_ext -> dl_ch_estimates_ext)\n");
  int avg[fp->nb_antennas_rx];
  nr_channel_level(0, rx_size, pdcch_dl_ch_estimates_ext, fp->nb_antennas_rx, avg, n_rb * RE_PER_RB_OUT_DMRS);
  int avgs = avg[0];
  for (int i = 1; i < fp->nb_antennas_rx; i++)
      avgs = cmax(avgs, avg[i]);
  const int log2_maxh = (log2_approx(avgs) / 2) + 5; //+frame_parms->nb_antennas_rx;
  int rx_comp_sz = ceil_mod(llr_size_symbol, 4);
  __attribute__((aligned(32))) c16_t rxdataF_comp[fp->nb_antennas_rx][rx_comp_sz];
  memset(rxdataF_comp, 0, sizeof(rxdataF_comp));
  nr_pdcch_channel_compensation(rx_comp_sz,
                                rx_size,
                                rxdataF_ext,
                                pdcch_dl_ch_estimates_ext,
                                rxdataF_comp,
                                fp->nb_antennas_rx,
                                log2_maxh); // log2_maxh+I0_shift

  if (fp->nb_antennas_rx > 1) {
    nr_pdcch_detection_mrc(fp->nb_antennas_rx, rx_comp_sz, rxdataF_comp);
  }
  UEscopeCopy(ue, pdcchRxdataF_comp, rxdataF_comp[0], sizeof(c16_t), 1, llr_size_symbol, 0);
  nr_pdcch_llr(llr_size_symbol, rxdataF_comp[0], llr);
}

static bool is_start_symbol_in_ss(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss, const int symbol, const int nb_symb_slot)
{
  return ((ss->coreset.StartSymbolBitmap >> (nb_symb_slot - 1 - symbol)) & 1);
}

static int get_pdcch_mon_occasions_slot(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss,
                                        int nb_symb_slot,
                                        uint8_t start_symb[nb_symb_slot])
{
  int sum = 0;
  for (int s = 0; s < nb_symb_slot; s++) {
    if (is_start_symbol_in_ss(ss, s, nb_symb_slot)) {
      if (start_symb != NULL)
        start_symb[sum] = s;
      sum++;
    }
  }

  return sum;
}

int get_max_pdcch_monOcc(const NR_UE_PDCCH_CONFIG *phy_pdcch_config, int nb_symb_slot)
{
  int monOcc = 0;
  for (int ss = 0; ss < phy_pdcch_config->nb_search_space; ss++) {
    monOcc = max(monOcc, get_pdcch_mon_occasions_slot(&phy_pdcch_config->pdcch_config[ss], nb_symb_slot, NULL));
  }
  return monOcc;
}

void set_first_last_pdcch_symb(const NR_UE_PDCCH_CONFIG *phy_pdcch_config, int nb_symb_slot, int *first_symb, int *last_symb)
{
  *first_symb = nb_symb_slot; // max first pdcch symbol
  *last_symb = 0; // min last pdcch symbol
  for (int ss = 0; ss < phy_pdcch_config->nb_search_space; ss++) {
    for (int symb = 0; symb < nb_symb_slot; symb++) {
      if (is_start_symbol_in_ss(&phy_pdcch_config->pdcch_config[ss], symb, nb_symb_slot)) {
        const int duration = phy_pdcch_config->pdcch_config[ss].coreset.duration;
        *first_symb = min(*first_symb, symb);
        *last_symb = max(*last_symb, symb + duration - 1);
      }
    }
  }
}

/* The REs of a CORESET symbol depend only on the CORESET (RBs, DMRS) and the BWP: copies them from an earlier search
 * space of the slot that has them, if any. */
static bool nr_pdcch_copy_coreset_symbol(const NR_UE_PDCCH_CONFIG *cfg,
                                         int ss_idx,
                                         int symbol,
                                         int nb_symb_slot,
                                         int num_monitoring_occ,
                                         int max_symb,
                                         int llr_size_symbol,
                                         c16_t pdcch_llr[cfg->nb_search_space][num_monitoring_occ][max_symb * llr_size_symbol],
                                         c16_t *llr)
{
  const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss = &cfg->pdcch_config[ss_idx];
  for (int s = 0; s < ss_idx; s++) {
    const fapi_nr_dl_config_dci_dl_pdu_rel15_t *o = &cfg->pdcch_config[s];
    if (memcmp(o->coreset.frequency_domain_resource, ss->coreset.frequency_domain_resource, sizeof(ss->coreset.frequency_domain_resource))
        || o->coreset.rb_offset != ss->coreset.rb_offset || o->coreset.pdcch_dmrs_scrambling_id != ss->coreset.pdcch_dmrs_scrambling_id
        || o->coreset.CoreSetType != ss->coreset.CoreSetType || o->BWPStart != ss->BWPStart)
      continue;
    uint8_t start_symb[NR_SYMBOLS_PER_SLOT] = {0};
    const int num_occ = get_pdcch_mon_occasions_slot(o, nb_symb_slot, start_symb);
    for (int occ = 0; occ < num_occ; occ++) {
      if (symbol >= start_symb[occ] && symbol < start_symb[occ] + o->coreset.duration) {
        int n_rb, cset_start;
        get_coreset_rballoc(ss->coreset.frequency_domain_resource, &n_rb, &cset_start);
        memcpy(llr, &pdcch_llr[s][occ][(symbol - start_symb[occ]) * llr_size_symbol], n_rb * RE_PER_RB_OUT_DMRS * sizeof(*llr));
        return true;
      }
    }
  }
  return false;
}

/* Generates PDCCH LLRs from received symbol for each Search-Space */
void nr_pdcch_generate_llr(PHY_VARS_NR_UE *ue,
                           const UE_nr_rxtx_proc_t *proc,
                           int symbol,
                           nr_phy_data_t *phy_data,
                           int llr_size_symbol,
                           int num_monitoring_occ,
                           int max_symb,
                           c16_t rxdataF[ue->frame_parms.nb_antennas_rx][ue->frame_parms.ofdm_symbol_size],
                           c16_t pdcch_llr[phy_data->phy_pdcch_config.nb_search_space][num_monitoring_occ][max_symb * llr_size_symbol],
	                   int pscch_processing)
{
  const NR_UE_PDCCH_CONFIG *phy_pdcch_config = &phy_data->phy_pdcch_config;

  // Loop over search spaces
  for (int ss_idx = 0; ss_idx < phy_pdcch_config->nb_search_space; ss_idx++) {
    uint8_t start_symb[NR_SYMBOLS_PER_SLOT] = {0};
    const int num_monOcc = get_pdcch_mon_occasions_slot(&phy_pdcch_config->pdcch_config[ss_idx],
                                                        ue->frame_parms.symbols_per_slot,
                                                        start_symb);
    // Loop over monitoring occations within the slot in this ss
    for (int occ = 0; occ < num_monOcc; occ++) {
      const int first_symb = start_symb[occ];
      const int last_symb = first_symb + phy_pdcch_config->pdcch_config[ss_idx].coreset.duration;
      // Decode PDCCH and generate LLR for each ss in this OFDM symbol
      if ((symbol >= first_symb) && (symbol < last_symb)) {
        const int rel_symb_monOcc = symbol - first_symb;
        c16_t *llr = &pdcch_llr[ss_idx][occ][rel_symb_monOcc * llr_size_symbol];
        // a search space on a CORESET symbol already processed reuses its REs
        if (!pscch_processing && nr_pdcch_copy_coreset_symbol(phy_pdcch_config, ss_idx, symbol, ue->frame_parms.symbols_per_slot, num_monitoring_occ, max_symb, llr_size_symbol, pdcch_llr, llr))
          continue;
        nr_rx_pdcch_symbol(ue,
                           proc,
                           symbol,
                           ss_idx,
                           phy_data,
                           llr_size_symbol,
                           rxdataF,
                           llr,
			   pscch_processing);
      }
    }
  }
}

void nr_pdcch_unscrambling(c16_t *e_rx,
                           uint16_t scrambling_RNTI,
                           uint32_t length,
                           uint16_t pdcch_DMRS_scrambling_id,
                           int16_t *z2)
{
  uint32_t rnti = (uint32_t) scrambling_RNTI;
  uint16_t n_id = pdcch_DMRS_scrambling_id;
  uint32_t *seq = gold_cache(((rnti << 16) + n_id) % (1U << 31), length / 32); // this is c_init in 38.211 v15.1.0 Section 7.3.2.3
  LOG_D(NR_PHY_DCI, "PDCCH Unscrambling: scrambling_RNTI %x\n", rnti);
  int16_t *ptr = &e_rx[0].r;
  for (int i = 0; i < length; i++) {
    if (seq[i / 32] & (1UL << (i % 32)))
      z2[i] = -ptr[i];
    else
      z2[i] = ptr[i];
  }
}

/** @brief Unscramble and polar-decode one PDCCH/PSCCH candidate
 * @param e_size rate matching output length E: L*108 for PDCCH, L*18 for PSCCH
 * @param polar_msg_type NR_POLAR_DCI_MESSAGE_TYPE or NR_POLAR_SCI_MESSAGE_TYPE
 * @return the decoded CRC, to be compared against the expected RNTI */
static uint32_t nr_pdcch_decode_candidate(c16_t *e_rx,
                                          fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15,
                                          int L,
                                          int payload_size,
                                          int e_size,
                                          int8_t polar_msg_type,
                                          uint64_t payload[2])
{
  int16_t tmp_e[16 * 108];
  nr_pdcch_unscrambling(e_rx, rel15->coreset.scrambling_rnti, e_size, rel15->coreset.pdcch_dmrs_scrambling_id, tmp_e);
  return polar_decoder_int16(tmp_e, payload, 1, polar_msg_type, payload_size, L);
}

static void nr_dci_decoding_procedure(const UE_nr_rxtx_proc_t *proc,
                                      const c16_t *llr,
                                      int llr_stride,
                                      int n_rb,
                                      fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15,
                                      fapi_nr_dci_indication_t *dci_ind)
{
  const int dur = rel15->coreset.duration;
  int f[n_rb * dur / NR_NB_REG_PER_CCE * NR_NB_REG_PER_CCE];
  int B_rb, bundles_per_cce;
  nr_pdcch_bundle_interleaver(n_rb,
                              dur,
                              rel15->coreset.RegBundleSize,
                              rel15->coreset.InterleaverSize,
                              rel15->coreset.ShiftIndex,
                              &B_rb,
                              &bundles_per_cce,
                              f);
  // c_init in 38.211 7.3.2.3, the same for all the candidates
  const uint32_t *seq = gold_cache((((uint32_t)rel15->coreset.scrambling_rnti << 16) + rel15->coreset.pdcch_dmrs_scrambling_id) % (1U << 31),
                                   (16 * 108 + 31) / 32);
  // if DCI for SIB we don't break after finding 1st DCI with that RNTI
  // there might be SIB1 and otherSIB in the same slot with the same length
  bool is_SI = rel15->rnti == SI_RNTI;

  for (int j = 0; j < rel15->number_of_candidates; j++) {
    int CCEind = rel15->CCE[j];
    int L = rel15->L[j];
    __attribute__((aligned(16))) int16_t e[16 * 108];
    bool have_e = false;

    // Loop over possible DCI lengths
    for (int k = 0; k < rel15->num_dci_options; k++) {
      // skip this candidate if we've already found one with the
      // same rnti and size at a different aggregation level
      int dci_length = rel15->dci_length_options[k];
      int ind;
      for (ind = 0; ind < dci_ind->number_of_dcis; ind++) {
        if (!is_SI && rel15->rnti == dci_ind->dci_list[ind].rnti && dci_length == dci_ind->dci_list[ind].payloadSize) {
          break;
        }
      }
      if (ind < dci_ind->number_of_dcis)
        continue;
      uint64_t dci_estimation[2] = {0};
      LOG_D(NR_PHY_DCI,
            "%4i.%2i Trying DCI candidate %d of %d number of candidates, CCE %d, L %d, length %d, format %d\n",
            proc->frame_rx,
            proc->nr_slot_rx,
            j,
            rel15->number_of_candidates,
            CCEind,
            L,
            dci_length,
            rel15->dci_format_options[k]);

      if (!have_e) {
        nr_pdcch_candidate_llr(llr, llr_stride, dur, B_rb, bundles_per_cce, f, CCEind, L, seq, e);
        have_e = true;
      }
      const uint32_t crc = polar_decoder_int16(e, dci_estimation, 1, NR_POLAR_DCI_MESSAGE_TYPE, dci_length, L);

      rnti_t n_rnti = rel15->rnti;
      if (crc == n_rnti) {
        LOG_D(NR_PHY_DCI,
              "(%i.%i) Received DCI indication (rnti %x,dci format %d,n_CCE %d,payloadSize %d,payload %llx)\n",
              proc->frame_rx,
              proc->nr_slot_rx,
              n_rnti,
              rel15->dci_format_options[k],
              CCEind,
              dci_length,
              *(unsigned long long *)dci_estimation);
        AssertFatal(dci_ind->number_of_dcis < sizeofArray(dci_ind->dci_list), "Fix allocation\n");
        fapi_nr_dci_indication_pdu_t *dci = dci_ind->dci_list + dci_ind->number_of_dcis;
        int n_rb, cset_start;
        get_coreset_rballoc(rel15->coreset.frequency_domain_resource, &n_rb, &cset_start);
        *dci = (fapi_nr_dci_indication_pdu_t){
            .rnti = n_rnti,
            .n_CCE = CCEind,
            // TS 38.213 9.2.1: number of CCEs in the CORESET of the PDCCH reception (not the aggregation level),
            // used for the PUCCH resource index r_PUCCH = floor(2 n_CCE,0 / N_CCE) + 2 delta_PRI
            .N_CCE = n_rb * rel15->coreset.duration / NR_NB_REG_PER_CCE,
            .dci_format = rel15->dci_format_options[k],
            .ss_type = rel15->ss_type_options[k],
            .coreset_type = rel15->coreset.CoreSetType,
        };

        dci->cset_start = rel15->BWPStart + cset_start + rel15->coreset.rb_offset;
        dci->payloadSize = dci_length;
        memcpy(dci->payloadBits, dci_estimation, (dci_length + 7) / 8);
        dci_ind->number_of_dcis++;
        break;    // If DCI is found, no need to check for remaining DCI lengths
      } else {
        LOG_D(NR_PHY_DCI,
              "(%i.%i) Decoded crc %x does not match rnti %x for DCI format %d\n",
              proc->frame_rx,
              proc->nr_slot_rx,
              crc,
              n_rnti,
              rel15->dci_format_options[k]);
      }
    }
  }
}

static void nr_sci_decoding_procedure(const UE_nr_rxtx_proc_t *proc,
                                      c16_t *pdcch_e_rx,
                                      fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15,
                                      sl_nr_sci_indication_t *sci_ind,
                                      uint16_t sl_subch_index)
{
  int e_rx_cand_idx = 0;

  for (int j = 0; j < rel15->number_of_candidates; j++) {
    int CCEind = rel15->CCE[j];
    int L = rel15->L[j];

    // Loop over possible SCI lengths
    for (int k = 0; k < rel15->num_dci_options; k++) {
      int dci_length = rel15->dci_length_options[k];
      uint64_t dci_estimation[2] = {0};
      LOG_D(NR_PHY_DCI,
            "%4i.%2i Trying SCI candidate %d of %d number of candidates, CCE %d (%d), L %d, length %d, format %d\n",
            proc->frame_rx,
            proc->nr_slot_rx,
            j,
            rel15->number_of_candidates,
            CCEind,
            e_rx_cand_idx,
            L,
            dci_length,
            rel15->dci_format_options[k]);

      const uint32_t crc = nr_pdcch_decode_candidate(&pdcch_e_rx[e_rx_cand_idx],
                                                     rel15,
                                                     L,
                                                     dci_length,
                                                     L * 18,
                                                     NR_POLAR_SCI_MESSAGE_TYPE,
                                                     dci_estimation);

      rnti_t n_rnti = rel15->rnti;
      if (crc == n_rnti) {
        LOG_D(NR_PHY_DCI,
              "(%i.%i) Received SCI indication (rnti %x,dci format %d,n_CCE %d,payloadSize %d,payload %llx)\n",
              proc->frame_rx,
              proc->nr_slot_rx,
              n_rnti,
              rel15->dci_format_options[k],
              CCEind,
              dci_length,
              *(unsigned long long *)dci_estimation);
        sl_nr_sci_indication_pdu_t *sci = &sci_ind->sci_pdu[sci_ind->number_of_SCIs];
        *sci = (sl_nr_sci_indication_pdu_t){
            .sci_format_type = SL_SCI_FORMAT_1A_ON_PSCCH,
            .subch_index = sl_subch_index,
            .pscch_rsrp = 0,
            .sci_payloadlen =  dci_length,
            .Nid = nr_sl_sci1_nid(dci_estimation[0], dci_length)
        };
        memcpy(sci->sci_payloadBits,&dci_estimation,8);
        sci_ind->number_of_SCIs++;
        break;    // If SCI is found, no need to check for remaining DCI lengths
      } else {
        LOG_D(NR_PHY_DCI,
              "(%i.%i) Decoded crc %x does not match rnti %x for DCI format %d\n",
              proc->frame_rx,
              proc->nr_slot_rx,
              crc,
              n_rnti,
              rel15->dci_format_options[k]);
      }
    }
    e_rx_cand_idx += RE_PER_RB_OUT_DMRS * L * 6; // e_rx index for next candidate (L CCEs, 6 REGs per CCE and 9 REs per REG )
  }
}

/* Decode DCI from LLRs for each Search-Space and send to MAC */
void nr_pdcch_dci_indication(const UE_nr_rxtx_proc_t *proc,
                             int llr_size,
                             int max_monOcc,
                             PHY_VARS_NR_UE *ue,
                             nr_phy_data_t *phy_data,
                             c16_t llr[phy_data->phy_pdcch_config.nb_search_space][max_monOcc][llr_size],
                             int sci_indication)
{
  NR_UE_PDCCH_CONFIG *phy_pdcch_config = &phy_data->phy_pdcch_config;

  fapi_nr_dci_indication_t dci_ind = {.SFN = proc->frame_rx, .slot = proc->nr_slot_rx};
  sl_nr_sci_indication_t sci_ind = {.sfn = proc->frame_rx, .slot = proc->nr_slot_rx};
  

  for (int ss_idx = 0; ss_idx < phy_pdcch_config->nb_search_space; ss_idx++) {
    fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15 = &phy_pdcch_config->pdcch_config[ss_idx];
    uint8_t unused_start_symb[NR_SYMBOLS_PER_SLOT] = {0};
    const int num_monitoring_occ = get_pdcch_mon_occasions_slot(rel15, ue->frame_parms.symbols_per_slot, unused_start_symb);
    const int llr_stride = llr_size / rel15->coreset.duration;
    int n_rb, cset_start;
    if (!sci_indication) {
      get_coreset_rballoc(rel15->coreset.frequency_domain_resource, &n_rb, &cset_start);
    } else {
      cset_start = rel15->coreset.frequency_domain_resource[0]; // DIAG: was swapped (n_rb<-[0])
      n_rb = rel15->coreset.frequency_domain_resource[1];
    }
    for (int m = 0; m < num_monitoring_occ; m++) {
      if (sci_indication) { // the whole CORESET, one PSCCH candidate for now
        c16_t pdcch_e_rx[NR_MAX_PDCCH_SIZE];
        memcpy(pdcch_e_rx, llr[ss_idx][m], n_rb * rel15->coreset.duration * RE_PER_RB_OUT_DMRS * sizeof(*pdcch_e_rx));
        nr_sci_decoding_procedure(proc, pdcch_e_rx, rel15, &sci_ind, ss_idx);
      } else {
        nr_dci_decoding_procedure(proc, llr[ss_idx][m], llr_stride, n_rb, rel15, &dci_ind);
      }
    }
  }


  for (int i = 0; i < (sci_indication? sci_ind.number_of_SCIs : dci_ind.number_of_dcis); i++) {
    LOG_D(PHY,
          "Frame.slot: %d.%d: DCI %i of %d total DCIs found --> %s %x : format %d\n",
          proc->frame_rx,
          proc->nr_slot_rx,
          i + 1,
          sci_indication ? sci_ind.number_of_SCIs : dci_ind.number_of_dcis,
          sci_indication ? "Nid" : "RNTI",
          sci_indication ? sci_ind.sci_pdu[i].Nid : dci_ind.dci_list[i].rnti,
          sci_indication ? sci_ind.sci_pdu[i].sci_format_type : dci_ind.dci_list[i].dci_format);
  }

  /* Send to MAC */
  if (sci_indication) {
    nr_sidelink_indication_t sl_indication = {.module_id = ue->Mod_id,
                                              .hfn_rx = proc->hfn_rx,
                                              .frame_rx = proc->frame_rx,
                                              .slot_rx = proc->nr_slot_rx,
                                              .hfn_tx = proc->hfn_tx,
                                              .frame_tx = proc->frame_tx,
                                              .slot_tx = proc->nr_slot_tx,
                                              .slot_type = SIDELINK_SLOT_TYPE_RX,
                                              .sci_ind = &sci_ind,
                                              .phy_data = phy_data};
    ue->if_inst->sl_indication(&sl_indication);
  }
  else {
    nr_downlink_indication_t dl_indication = (nr_downlink_indication_t){.gNB_index = proc->gNB_id,
                                                                        .module_id = ue->Mod_id,
                                                                        .cc_id = ue->CC_id,
                                                                        .hfn = proc->hfn_rx,
                                                                        .frame = proc->frame_rx,
                                                                        .slot = proc->nr_slot_rx,
                                                                        .phy_data = phy_data,
                                                                        .dci_ind = &dci_ind};
    ue->if_inst->dl_indication(&dl_indication);
  }
  phy_pdcch_config->nb_search_space = 0;
  
}
