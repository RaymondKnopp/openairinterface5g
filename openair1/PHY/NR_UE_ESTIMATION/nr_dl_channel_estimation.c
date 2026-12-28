/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "assertions.h"
#include "nr_common.h"
#include "platform_types.h"
#include <stdint.h>
#include <string.h>
#include "nr_estimation.h"
#include "PHY/NR_REFSIG/nr_refsig.h"
#include "PHY/NR_REFSIG/nr_mod_table.h"
#include "PHY/nr_phy_common/inc/nr_sch_dmrs.h"
#include "nr_phy_common.h"
#include "PHY/nr_phy_common/inc/filt16a_32.h"
#include "T.h"
#include <openair1/PHY/TOOLS/phy_scope_interface.h>
#include "nfapi/open-nFAPI/nfapi/public_inc/nfapi_nr_interface.h"
#include "instrumentation.h"
// #define DEBUG_PDSCH
// #define DEBUG_PDCCH
// #define DEBUG_PBCH(a...) printf(a)
#define DEBUG_PBCH(a...)
//#define DEBUG_PRS_CHEST   // To enable PRS Matlab dumps
//#define DEBUG_PRS_PRINTS  // To enable PRS channel estimation debug logs

#define CH_INTERP 0
#define NO_INTERP 1

/* Generic function to find the peak of channel estimation buffer */
void peak_estimator(c16_t *buffer, int32_t buf_len, int32_t *peak_idx, int32_t *peak_val, int32_t mean_val)
{
  int32_t max_val = 0, max_idx = 0, abs_val = 0;
  for(int k = 0; k < buf_len; k++)
  {
    abs_val = squaredMod(buffer[k]);
    if(abs_val > max_val)
    {
      max_val = abs_val;
      max_idx = k;
    }
  }

  // Check for detection threshold
  LOG_D(PHY, "PRS ToA estimator: max_val %d, mean_val %d, max_idx %d\n", max_val, mean_val, max_idx);
  if ((mean_val != 0) && (max_val / mean_val > 10)) {
    *peak_val = max_val;
    *peak_idx = max_idx;
  } else {
    *peak_val = 0;
    *peak_idx = 0;
  }
}

void set_prs_dl_toa(prs_meas_t *prs_meas, float dl_toa)
{
  int rc = pthread_mutex_lock(&prs_meas->dl_toa_mtx);
  AssertFatal(rc == 0, "pthread_mutex_lock() failed: errno %d, %s\n", errno, strerror(errno));
  *prs_meas->next_dl_toa++ = dl_toa;
  if (prs_meas->next_dl_toa >= prs_meas->dl_toa + sizeofArray(prs_meas->dl_toa))
    prs_meas->next_dl_toa = prs_meas->dl_toa;
  LOG_D(NR_PHY, "next_dl_toa %p\n", prs_meas->next_dl_toa);
  rc = pthread_mutex_unlock(&prs_meas->dl_toa_mtx);
  AssertFatal(rc == 0, "pthread_mutex_unlock() failed: errno %d, %s\n", errno, strerror(errno));
}

float get_prs_max_dl_toa(prs_meas_t *prs_meas)
{
  float max = 0.0f;
  int rc = pthread_mutex_lock(&prs_meas->dl_toa_mtx);
  AssertFatal(rc == 0, "pthread_mutex_lock() failed: errno %d, %s\n", errno, strerror(errno));
  for (int i = 0; i < sizeofArray(prs_meas->dl_toa); ++i) {
    max = cmax(max, prs_meas->dl_toa[i]);
    LOG_I(NR_PHY, "i %d dl_toa %.3f max %.3f\n", i, prs_meas->dl_toa[i], max);
  }
  rc = pthread_mutex_unlock(&prs_meas->dl_toa_mtx);
  AssertFatal(rc == 0, "pthread_mutex_unlock() failed: errno %d, %s\n", errno, strerror(errno));
  return max;
}

int nr_prs_channel_estimation(uint8_t gNB_id,
                              uint8_t rsc_id,
                              int slot_prs,
                              const fapi_nr_dl_config_prs_pdu_rel16_t *prs_pdu,
                              PHY_VARS_NR_UE *ue,
                              const UE_nr_rxtx_proc_t *proc,
                              c16_t rxdataF[][ue->frame_parms.samples_per_slot_wCP])
{
  const NR_DL_FRAME_PARMS *frame_parms = &ue->frame_parms;
  const int symb_sz = frame_parms->ofdm_symbol_size;
  const int CombSize = prs_pdu->comb_size;
  prs_meas_t **prs_meas = ue->prs_vars[gNB_id]->prs_resource[rsc_id].prs_meas;

  const int16_t *fl, *fm, *fmm, *fml, *fmr, *fr;
#ifdef DEBUG_PRS_CHEST
  char filename[64] = {0}, varname[64] = {0};
#endif
  const int scale_factor = (1.0f / (float)(prs_pdu->num_symbols)) * (1 << 15);
  const int num_pilots = (NR_NB_SC_PER_RB / CombSize) * prs_pdu->num_rbs;

  for (int rxAnt = 0; rxAnt < frame_parms->nb_antennas_rx; rxAnt++) {
    c16_t ch_tmp_buf[symb_sz] __attribute__((aligned(32)));
    memset(ch_tmp_buf, 0, sizeof(ch_tmp_buf));
    double rsrp = 0;

    for (int l = prs_pdu->first_symbol; l < prs_pdu->first_symbol + prs_pdu->num_symbols; l++) {
      c16_t *ch_tmp = ch_tmp_buf;
      uint32_t *gold_prs = nr_gold_prs(prs_pdu->nid_prs, frame_parms->symbols_per_slot, slot_prs, l);
      int symInd = l - prs_pdu->first_symbol;
      int16_t k_prime = 0;
      switch (prs_pdu->comb_size) {
        case 2:
          k_prime = k_prime_table[0][symInd];
          break;
        case 4:
          k_prime = k_prime_table[1][symInd];
          break;
        case 6:
          k_prime = k_prime_table[2][symInd];
          break;
        case 12:
          k_prime = k_prime_table[3][symInd];
          break;
        default:
          AssertFatal(false, "prs_pdu->comb_size = %d\n", CombSize);
      }

#ifdef DEBUG_PRS_PRINTS
      printf(
          "[gNB %d][rsc %d] PRS config l %d k_prime %d:\nprs_pdu->first_symbol %d\nprs_pdu->num_symbols %d\nprs_pdu->num_rbs "
          "%d\nprs_pdu->comb_size %d\n",
          gNB_id,
          rsc_id,
          l,
          k_prime,
          prs_pdu->first_symbol,
          prs_pdu->num_symbols,
          prs_pdu->num_rbs,
          CombSize);
#endif
      // Pilots generation and modulation

      AssertFatal(num_pilots > 0, "num_pilots needs to be gt 0 or mod_prs[0] UB");
      c16_t mod_prs[NR_MAX_PRS_LENGTH];
      for (int m = 0; m < num_pilots; m++) {
        int idx = (((gold_prs[(m << 1) >> 5]) >> ((m << 1) & 0x1f)) & 3);
        mod_prs[m] = nr_qpsk_mod_table[idx];
      }

      int snr = 0;

      // calculate RE offset
      int k = (prs_pdu->comb_offset + k_prime) % CombSize + prs_pdu->start_rb * NR_NB_SC_PER_RB;

      // Channel estimation and interpolation
      c16_t *pil = (c16_t *)mod_prs;
      c16_t *rxF = rxdataF[rxAnt] + l * symb_sz;

      if (prs_pdu->comb_size == 2) {
        // Choose the interpolation filters
        switch (k_prime) {
          case 0:
            fl  = filt8_l0;
            fml = filt8_m0;
            fmm = filt8_mm0;
            fmr = filt8_mr0;
            fm  = filt8_m0;
            fr  = filt8_r0;
            break;

          case 1:
            fl  = filt8_l1;
            fmm = filt8_mm1;
            fml = filt8_ml1;
            fmr = fmm;
            fm  = filt8_m1;
            fr  = filt8_r1;
            break;

          default:
            LOG_I(PHY, "%s: ERROR!! Invalid k_prime=%d for PRS comb_size %d, symbol %d\n", __FUNCTION__, k_prime, CombSize, l);
            return(-1);
            break;
        }

        //Start pilot
        c16_t ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fl, ch, ch_tmp, 8);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        c16_t noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
#ifdef DEBUG_PRS_PRINTS
        printf("[Rx %d] pilot %3d, SNR %+2d dB: rxF - > (%+3d, %+3d) addr %p  ch -> (%+3d, %+3d), pil -> (%+d, %+d) \n", rxAnt, 0, snr, rxF[0],rxF[1],&rxF[0],ch[0],ch[1],pil[0],pil[1]);
#endif
        pil++;
        k += CombSize;
        //Middle pilots
        for (int pIdx = 1; pIdx < num_pilots - 1; pIdx += 2) {
          c16_t ch = c16MulConjShift(*pil, rxF[k], 15);
          multadd_real_vector_complex_scalar(pIdx == 1 ? fml : fm, ch, ch_tmp, 8);

          // SNR & RSRP estimation
          rsrp += squaredMod(rxF[k]);
          c16_t noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
          snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
          pil++;
          k += CombSize;
          ch = c16MulConjShift(*pil, rxF[k], 15);
          multadd_real_vector_complex_scalar(pIdx == (num_pilots - 3) ? fmr : fmm, ch, ch_tmp, 8);

          // SNR & RSRP estimation
          rsrp += squaredMod(rxF[k]);
          noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
          snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
          pil++;
          k += CombSize;
          ch_tmp += 4;
        }

        //End pilot
        ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fr, ch, ch_tmp, 8);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
      } else if (prs_pdu->comb_size == 4) {
        // Choose the interpolation filters
        switch (k_prime) {
          case 0:
            fl = filt16a_l0;
            fml = filt16a_mm0;
            fmm = filt16a_mm0;
            fmr = filt16a_m0;
            fm = filt16a_m0;
            fr = filt16a_r0;
            break;

          case 1:
            fl = filt16a_l1;
            fml = filt16a_ml1;
            fmm = filt16a_mm1;
            fmr = filt16a_mr1;
            fm = filt16a_m1;
            fr = filt16a_r1;
            break;

          case 2:
            fl = filt16a_l2;
            fml = filt16a_ml2;
            fmm = filt16a_mm2;
            fmr = filt16a_mr2;
            fm = filt16a_m2;
            fr = filt16a_r2;
            break;

          case 3:
            fl = filt16a_l3;
            fml = filt16a_ml3;
            fmm = filt16a_mm3;
            fmr = filt16a_mm3;
            fm = filt16a_m3;
            fr = filt16a_r3;
            break;

          default:
            LOG_I(PHY, "%s: ERROR!! Invalid k_prime=%d for PRS comb_size %d, symbol %d\n", __FUNCTION__, k_prime, CombSize, l);
            return(-1);
            break;
        }

        //Start pilot
        c16_t ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fl, ch, ch_tmp, 16);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        c16_t noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
        pil++;
        k += CombSize;
        ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fml, ch, ch_tmp, 16);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
        pil++;
        k += CombSize;
        ch_tmp += 4;

        //Middle pilots
        for (int pIdx = 2; pIdx < num_pilots - 2; pIdx++) {
          c16_t ch = c16MulConjShift(*pil, rxF[k], 15);
          multadd_real_vector_complex_scalar(fmm, ch, ch_tmp, 16);

          // SNR & RSRP estimation
          rsrp += squaredMod(rxF[k]);
          c16_t noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
          snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
          pil++;
          k += CombSize;
          ch_tmp += 4;
        }

        //End pilot
        ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fmr, ch, ch_tmp, 16);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
        pil++;
        k += CombSize;
        ch = c16MulConjShift(*pil, rxF[k], 15);
        multadd_real_vector_complex_scalar(fr, ch, ch_tmp, 16);

        // SNR & RSRP estimation
        rsrp += squaredMod(rxF[k]);
        noiseFig = c16sub(rxF[k], c16mulShift(ch, *pil, 15));
        snr += 10 * log10(squaredMod(rxF[k]) - squaredMod(noiseFig)) - 10 * log10(squaredMod(noiseFig));
      } else {
        AssertFatal((prs_pdu->comb_size == 2) || (prs_pdu->comb_size == 4),
                    "[%s] DL PRS CombSize other than 2 and 4 are NOT supported currently. Exiting!!!",
                    __FUNCTION__);
      }

      // average out the SNR computed
      prs_meas[rxAnt]->snr = snr / (float)num_pilots;
    } // for l

    // averaged over all pilots and symbols
    prs_meas[rxAnt]->rsrp = rsrp / ((double)num_pilots * prs_pdu->num_symbols);

    // scale by averaging factor 1/NumPrsSymbols
    mult_complex_vector_real_scalar(ch_tmp_buf, scale_factor, ch_tmp_buf, symb_sz);

#ifdef DEBUG_PRS_PRINTS
    for (int rb = 0; rb < prs_pdu->num_rbs; rb++) {
      printf("================================================================\n");
      printf("\t\t\t[gNB %d][Rx %d][RB %d]\n", gNB_id, rxAnt, rb);
      printf("================================================================\n");
      idx = (12*rb)<<1;
      printf("%4d %4d  %4d %4d  %4d %4d  %4d %4d  %4d %4d  %4d %4d\n", ch_tmp[idx], ch_tmp[idx+1], ch_tmp[idx+2], ch_tmp[idx+3], ch_tmp[idx+4], ch_tmp[idx+5], ch_tmp[idx+6], ch_tmp[idx+7], ch_tmp[idx+8], ch_tmp[idx+9], ch_tmp[idx+10], ch_tmp[idx+11]);
      printf("%4d %4d  %4d %4d  %4d %4d  %4d %4d  %4d %4d  %4d %4d\n", ch_tmp[idx+12], ch_tmp[idx+13], ch_tmp[idx+14], ch_tmp[idx+15], ch_tmp[idx+16], ch_tmp[idx+17], ch_tmp[idx+18], ch_tmp[idx+19], ch_tmp[idx+20], ch_tmp[idx+21], ch_tmp[idx+22], ch_tmp[idx+23]);
      printf("\n");
    }
#endif

    const int dft_sz = NR_PRS_IDFT_OVERSAMP_FACTOR * symb_sz;
    c16_t chT_interpol[dft_sz] __attribute__((aligned(32)));
    c16_t chF_interpol[dft_sz] __attribute__((aligned(32)));
    {
      memset(chF_interpol, 0, sizeof(chF_interpol));
      // Place PRS channel estimates in FFT shifted format
      const int first_half = symb_sz - frame_parms->first_carrier_offset;
      const int second_half = prs_pdu->num_rbs * NR_NB_SC_PER_RB - first_half;
      const int start_offset = NR_PRS_IDFT_OVERSAMP_FACTOR * symb_sz - first_half;
      LOG_D(PHY, "start_offset %d, first_half %d, second_half %d\n", start_offset, first_half, second_half);
      if (first_half > 0)
        memcpy(&chF_interpol[start_offset], ch_tmp_buf, first_half * sizeof(c16_t));
      if (second_half > 0)
        memcpy(chF_interpol, &ch_tmp_buf[first_half], second_half * sizeof(c16_t));

      // Convert to time domain
      freq2time(NR_PRS_IDFT_OVERSAMP_FACTOR * symb_sz, (int16_t *)chF_interpol, (int16_t *)chT_interpol);
    }
    // peak estimator
    int mean_val = squaredMod(ch_tmp_buf[(prs_pdu->num_rbs * NR_NB_SC_PER_RB) >> 1]);
    int prs_toa, ch_pwr;
    peak_estimator(chT_interpol, NR_PRS_IDFT_OVERSAMP_FACTOR * symb_sz, &prs_toa, &ch_pwr, mean_val);
    openair0_config_t *cfg = &openair0_cfg_g[ue->rf_map.card];
    // adjusting the rx_gains for channel peak power
    double ch_pwr_dbm = 10 * log10(ch_pwr) + 30 - SQ15_SQUARED_NORM_FACTOR_DB - ((int)cfg->rx_gain[0] - (int)cfg->rx_gain_offset[0])
                        - dB_fixed(symb_sz);

    prs_meas[rxAnt]->rsrp_dBm = 10 * log10(prs_meas[rxAnt]->rsrp) + 30 - SQ15_SQUARED_NORM_FACTOR_DB
                                - ((int)cfg->rx_gain[0] - (int)cfg->rx_gain_offset[0]) - dB_fixed(symb_sz);

    // prs measurements
    prs_meas[rxAnt]->gNB_id     = gNB_id;
    prs_meas[rxAnt]->sfn        = proc->frame_rx;
    prs_meas[rxAnt]->slot       = proc->nr_slot_rx;
    prs_meas[rxAnt]->rxAnt_idx  = rxAnt;
    prs_meas[rxAnt]->dl_aoa     = rsc_id;
    float dl_toa = prs_toa / (float)NR_PRS_IDFT_OVERSAMP_FACTOR;
    if ((symb_sz - dl_toa) < symb_sz / 2)
      dl_toa -= (symb_sz);
    LOG_I(PHY,
          "[gNB %d][rsc %d][Rx %d][sfn %d][slot %d] DL PRS ToA ==> %.1f / %d samples, peak channel power %.1f dBm, SNR %+.1f dB, "
          "rsrp %+.1f dBm\n",
          gNB_id,
          rsc_id,
          rxAnt,
          proc->frame_rx,
          proc->nr_slot_rx,
          dl_toa,
          symb_sz,
          ch_pwr_dbm,
          prs_meas[rxAnt]->snr,
          prs_meas[rxAnt]->rsrp_dBm);

    set_prs_dl_toa(prs_meas[rxAnt], dl_toa);

#ifdef DEBUG_PRS_CHEST
    sprintf(filename, "%s%i%s", "PRSpilot_", rxAnt, ".m");
    LOG_M(filename, "prs_loc", mod_prs, num_pilots, 1, 1);
    sprintf(filename, "%s%i%s", "rxSigF_", rxAnt, ".m");
    sprintf(varname, "%s%i", "rxF_", rxAnt);
    LOG_M(filename, varname, &rxdataF[rxAnt][0], prs_pdu->num_symbols * symb_sz, 1, 1);
    sprintf(filename, "%s%i%s", "prsChestF_", rxAnt, ".m");
    sprintf(varname, "%s%i", "prsChF_", rxAnt);
    LOG_M(filename, varname, chF_interpol, symb_sz, 1, 1);
    sprintf(filename, "%s%i%s", "prsChestT_", rxAnt, ".m");
    sprintf(varname, "%s%i", "prsChT_", rxAnt);
    LOG_M(filename, varname, chT_interpol, symb_sz, 1, 1);
#endif

    // T tracer dump
    T(T_UE_PHY_INPUT_SIGNAL,
      T_INT(gNB_id),
      T_INT(proc->frame_rx),
      T_INT(proc->nr_slot_rx),
      T_INT(rxAnt),
      T_BUFFER(rxdataF[rxAnt], frame_parms->samples_per_slot_wCP * sizeof(c16_t)));

    T(T_UE_PHY_PRS_CHANNEL_ESTIMATE,
      T_INT(gNB_id),
      T_INT(rsc_id),
      T_INT(proc->frame_rx),
      T_INT(proc->nr_slot_rx),
      T_INT(rxAnt),
      T_BUFFER(chF_interpol, dft_sz * sizeof(c16_t)),
      T_BUFFER(chT_interpol, dft_sz * sizeof(c16_t)));
  }

  return(0);
}

c32_t nr_pbch_dmrs_correlation(const NR_DL_FRAME_PARMS *frame_parms,
                               const int symbol,
                               const int dmrss,
                               const int Nid_cell,
                               const int ssb_start_subcarrier,
                               const uint32_t nr_gold_pbch[NR_PBCH_DMRS_LENGTH_DWORD],
                               const c16_t rxdataF[frame_parms->nb_antennas_rx][frame_parms->ofdm_symbol_size])
{
  AssertFatal(dmrss >= 0 && dmrss < 3, "symbol %d is illegal for PBCH DM-RS \n", dmrss);
  unsigned int k = Nid_cell % 4;

  DEBUG_PBCH("PBCH DMRS Correlation : OFDM size %d, Ncp=%d, k=%u symbol %d\n",
             frame_parms->ofdm_symbol_size,
             frame_parms->Ncp,
             k,
             symbol);

  // generate pilot
  // Note: pilot returned by the following function is already the complex conjugate of the transmitted DMRS
  c16_t pilot[200] __attribute__((aligned(16)));
  nr_pbch_dmrs_rx(dmrss, (uint32_t *)nr_gold_pbch, pilot, false);
  c32_t computed_val = {0};
  for (int aarx = 0; aarx < frame_parms->nb_antennas_rx; aarx++) {
    int re_offset = ssb_start_subcarrier + k;
    c16_t *pil = pilot;
    const c16_t *rxF = rxdataF[aarx];

    DEBUG_PBCH("pbch ch est pilot RB_DL %d\n", frame_parms->N_RB_DL);
    DEBUG_PBCH("k %u\n", k);

    // Treat first 2 pilots specially (left edge)
    computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
    DEBUG_PBCH("ch 0 %d\n", pil->r * rxF[re_offset].r - pil->i * rxF[re_offset].i);
    DEBUG_PBCH("pilot 0 : rxF - > (%d,%d)  pil -> (%d,%d) \n", rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

    pil++;
    re_offset += 4;
    computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
    DEBUG_PBCH("pilot 1 : rxF - > (%d,%d)  pil -> (%d,%d) \n", rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

    pil++;
    re_offset += 4;
    computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
    DEBUG_PBCH("pilot 2 : rxF - > (%d,%d), pil -> (%d,%d) \n", rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

    pil++;
    re_offset += 4;

    for (int pilot_cnt = 3; pilot_cnt < (3 * 20); pilot_cnt += 3) {
      // in 2nd symbol, skip middle  REs (48 with DMRS,  144 for SSS, and another 48 with DMRS)
      if (dmrss == 1 && pilot_cnt == 12) {
	pilot_cnt=48;
        re_offset += 144;
      }
      computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
      DEBUG_PBCH("pilot %u : rxF= (%d,%d) pil= (%d,%d) \n", pilot_cnt, rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

      pil++;
      re_offset += 4;
      computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
      DEBUG_PBCH("pilot %u : rxF= (%d,%d) pil= (%d,%d) \n", pilot_cnt + 1, rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

      pil++;
      re_offset += 4;
      computed_val = c32x16maddShift(*pil, rxF[re_offset], computed_val, 15);
      DEBUG_PBCH("pilot %u : rxF= (%d,%d)  pil= (%d,%d) \n", pilot_cnt + 2, rxF[re_offset].r, rxF[re_offset].i, pil->r, pil->i);

      pil++;
      re_offset += 4;
    }
  }
  return computed_val;
}

int nr_pbch_channel_estimation(const NR_DL_FRAME_PARMS *frame_parms,
                               const sl_nr_ue_phy_params_t *sl_phy_params,
                               c16_t dl_ch_estimates[frame_parms->ofdm_symbol_size],
                               const UE_nr_rxtx_proc_t *proc,
                               int dmrss,
                               uint ssb_index,
                               uint n_hf,
                               int ssb_start_subcarrier,
                               const c16_t rxdataF[frame_parms->ofdm_symbol_size],
                               bool sidelink,
                               uint Nid)
{
  TracyCZone(ctx, true);
  const int symb_sz = frame_parms->ofdm_symbol_size;

  c16_t pilot[200] __attribute__((aligned(16)));
  uint nushift, num_rbs;
  const uint *gold_seq;
  if (sidelink) {
    nushift = 0;
    AssertFatal(dmrss == 0 || (dmrss >= 5 && dmrss <= 12), "symbol %d is illegal for PSBCH DM-RS \n", dmrss);
    LOG_D(PHY, "PSBCH Channel Estimation SLSSID:%d\n", Nid);
    gold_seq = sl_phy_params->init_params.psbch_dmrs_gold_sequences[Nid];
    num_rbs = SL_NR_NUM_PSBCH_RBS_IN_ONE_SYMBOL;
  } else {
    nushift = Nid % 4;
    AssertFatal(dmrss >= 0 && dmrss < 3, "symbol %d is illegal for PBCH DM-RS \n", dmrss);
    gold_seq = nr_gold_pbch(frame_parms->Lmax, Nid, n_hf, ssb_index);
    num_rbs = 20;
  }

  const int k = nushift;

  DEBUG_PBCH("PBCH Channel Estimation : gNB_id %d, OFDM size %d, Ncp=%d, Ns=%d, k=%d\n",
             proc->gNB_id,
             symb_sz,
             frame_parms->Ncp,
             proc->nr_slot_rx,
             k);

  const int16_t *fl, *fm, *fr;
  switch (k) {
  case 0:
    fl = filt16a_l0;
    fm = filt16a_m0;
    fr = filt16a_r0;
    break;

  case 1:
    fl = filt16a_l1;
    fm = filt16a_m1;
    fr = filt16a_r1;
    break;

  case 2:
    fl = filt16a_l2;
    fm = filt16a_m2;
    fr = filt16a_r2;
    break;

  case 3:
    fl = filt16a_l3;
    fm = filt16a_m3;
    fr = filt16a_r3;
    break;

  default:
    msg("pbch_channel_estimation: k=%d -> ERROR\n",k);
    return(-1);
    break;
  }

  // generate pilot
  // Note: pilot returned by the following function is already the complex conjugate of the transmitted DMRS
  nr_pbch_dmrs_rx(dmrss, gold_seq, pilot, sidelink);

  int re_offset = ssb_start_subcarrier + k;
  const c16_t *pil = pilot;
  const c16_t *rxF = rxdataF;
  c16_t *dl_ch = dl_ch_estimates;
  memset(dl_ch, 0, sizeof(c16_t) * symb_sz);

  DEBUG_PBCH("pbch ch est pilot RB_DL %d\n", frame_parms->N_RB_DL);
  DEBUG_PBCH("k %d\n", k);

  // Treat first 2 pilots specially (left edge)
  c16_t ch;
  ch = c16mulShift(*pil, rxF[re_offset], 15);
  DEBUG_PBCH("pilot 0: rxF= (%d,%d), ch= (%d,%d), pil=(%d,%d)\n", rxF[re_offset].r, rxF[re_offset].i, ch.r, ch.i, pil->r, pil->i);

  multadd_real_vector_complex_scalar(fl, ch, dl_ch, 16);
  pil++;
  re_offset += 4;
  ch = c16mulShift(*pil, rxF[re_offset], 15);
  DEBUG_PBCH("pilot 1: rxF= (%d,%d), ch= (%d,%d), pil=(%d,%d)\n", rxF[re_offset].r, rxF[re_offset].i, ch.r, ch.i, pil->r, pil->i);

  multadd_real_vector_complex_scalar(fm, ch, dl_ch, 16);
  pil++;
  re_offset += 4;
  ch = c16mulShift(*pil, rxF[re_offset], 15);
  DEBUG_PBCH("pilot 2: rxF= (%d,%d), ch= (%d,%d), pil=(%d,%d)\n", rxF[re_offset].r, rxF[re_offset].i, ch.r, ch.i, pil->r, pil->i);

  multadd_real_vector_complex_scalar(fr, ch, dl_ch, 16);
  pil++;
  re_offset += 4;
  dl_ch += 12;

  for (int pilot_cnt = 3; pilot_cnt < (3 * num_rbs); pilot_cnt += 3) {
    // in 2nd symbol, skip middle  REs (48 with DMRS,  144 for SSS, and another 48 with DMRS)
    if (dmrss == 1 && pilot_cnt == 12) {
      pilot_cnt = 48;
      re_offset += 144;
      dl_ch += 144;
    }
    ch = c16mulShift(*pil, rxF[re_offset], 15);
    DEBUG_PBCH("pilot %u: rxF=(%d,%d) ch=(%d,%d) pil=(%d,%d)\n",
               pilot_cnt,
               rxF[re_offset].r,
               rxF[re_offset].i,
               ch.r,
               ch.i,
               pil->r,
               pil->i);

    multadd_real_vector_complex_scalar(fl, ch, dl_ch, 16);
    pil++;
    re_offset += 4;
    ch = c16mulShift(*pil, rxF[re_offset], 15);
    DEBUG_PBCH("pilot %u: rxF=(%d,%d) ch=(%d,%d) pil=(%d,%d)\n",
               pilot_cnt + 1,
               rxF[re_offset].r,
               rxF[re_offset].i,
               ch.r,
               ch.i,
               pil->r,
               pil->i);

    multadd_real_vector_complex_scalar(fm, ch, dl_ch, 16);
    pil++;
    re_offset += 4;
    ch = c16mulShift(*pil, rxF[re_offset], 15);
    DEBUG_PBCH("pilot %u: rxF=(%d,%d) ch=(%d,%d) pil=(%d,%d)\n",
               pilot_cnt + 2,
               rxF[re_offset].r,
               rxF[re_offset].i,
               ch.r,
               ch.i,
               pil->r,
               pil->i);

    multadd_real_vector_complex_scalar(fr, ch, dl_ch, 16);
    pil++;
    re_offset += 4;
    dl_ch += 12;
  }

  TracyCZoneEnd(ctx);
  return(0);
}

void nr_pdcch_channel_estimation(const NR_DL_FRAME_PARMS *frame_parms,
                                 int nb_rb_coreset,
                                 int coreset_start_rb,
                                 int dmrs_ref,
                                 uint16_t BWPStart,
                                 int32_t pdcch_est_size,
                                 c16_t pdcch_dl_ch_estimates[][pdcch_est_size],
                                 c16_t rxdataF[frame_parms->nb_antennas_rx][frame_parms->ofdm_symbol_size],
                                 c16_t *pilot)
{
  const int symb_sz = frame_parms->ofdm_symbol_size;

#ifdef DEBUG_PDCCH
  printf("pdcch_channel_estimation: BWPStart %d, coreset_start_rb %d, coreset_nb_rb %d\n",
         BWPStart, coreset_start_rb, nb_rb_coreset);
#endif

  const unsigned short coreset_start_subcarrier = (BWPStart + coreset_start_rb) * NR_NB_SC_PER_RB;

#if CH_INTERP
  int16_t *fl = filt16a_l1;
  int16_t *fm = filt16a_m1;
  int16_t *fr = filt16a_r1;
#endif

  for (int aarx = 0; aarx < frame_parms->nb_antennas_rx; aarx++) {
    int k = coreset_start_subcarrier + 1;
    c16_t *pil = &pilot[(dmrs_ref + coreset_start_rb) * 3];
    c16_t *rxF = rxdataF[aarx];
    c16_t *dl_ch = pdcch_dl_ch_estimates[aarx];

    memset(dl_ch, 0, sizeof(c16_t) * symb_sz);

#ifdef DEBUG_PDCCH
    printf("pdcch ch est pilot addr %p RB_DL %d\n", &pilot[dmrs_ref * 3], frame_parms->N_RB_DL);
    printf("k %d\n", k);
    printf("rxF addr %p\n", rxF);

    printf("dl_ch addr %p\n",dl_ch);
#endif
  #if CH_INTERP
    //    if ((frame_parms->N_RB_DL&1)==0) {
    // Treat first 2 pilots specially (left edge)
    multadd_real_vector_complex_scalar(fl, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
    k += 2;

    multadd_real_vector_complex_scalar(fm, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
    k += 4;

    multadd_real_vector_complex_scalar(fr, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
    dl_ch += 12;
    k += 4;

    for (int pilot_cnt = 3; pilot_cnt < (3 * nb_rb_coreset); pilot_cnt += 3) {
      multadd_real_vector_complex_scalar(fl, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
      k += 4;

      multadd_real_vector_complex_scalar(fm, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
      k += 4;

      multadd_real_vector_complex_scalar(fr, c16mulShift(*pil++, rxF[k], 15), dl_ch, 16);
      dl_ch += 12;
      k += 4;
    }
#else //ELSE CH_INTERP
    c32_t ch_sum = {0, 0};

    for (int pilot_cnt = 0; pilot_cnt < 3 * nb_rb_coreset; pilot_cnt++) {
      c16_t ch = c16mulShift(*pil++, rxF[k], 15);
      ch_sum.r += ch.r;
      ch_sum.i += ch.i;
      k += 4;

      if (pilot_cnt % 3 == 2) {
        ch.r = ch_sum.r / 3;
        ch.i = ch_sum.i / 3;
        // Replicate the RB average exactly, without the unity filter's fixed-point truncation.
        for (int re = 0; re < NR_NB_SC_PER_RB; re++)
          dl_ch[re] = ch;
        dl_ch += 12;
        ch_sum = (c32_t){0};
      }
    }
#endif // END CH_INTERP
  }
}

// (a b) >> shift, 4 complex values, in 32 bits
static inline __attribute__((always_inline)) void cmul_epi32(simde__m128i a,
                                                             simde__m128i b,
                                                             int shift,
                                                             simde__m128i *re,
                                                             simde__m128i *im)
{
#ifdef __aarch64__
  const int16x8_t a16 = vreinterpretq_s16_s64(a), b16 = vreinterpretq_s16_s64(b);
  const int16x4_t ar = vget_low_s16(vuzp1q_s16(a16, a16)), ai = vget_low_s16(vuzp2q_s16(a16, a16));
  const int16x4_t br = vget_low_s16(vuzp1q_s16(b16, b16)), bi = vget_low_s16(vuzp2q_s16(b16, b16));
  const int32x4_t sh = vdupq_n_s32(-shift);
  *re = vreinterpretq_s64_s32(vshlq_s32(vmlsl_s16(vmull_s16(ar, br), ai, bi), sh));
  *im = vreinterpretq_s64_s32(vshlq_s32(vmlal_s16(vmull_s16(ar, bi), ai, br), sh));
#else
  // b.i is never -32768
  const simde__m128i imag = simde_mm_set1_epi32(0xffff0000);
  const simde__m128i b_conj = simde_mm_sub_epi16(simde_mm_xor_si128(b, imag), imag);
  const simde__m128i b_swap = simde_mm_shufflehi_epi16(simde_mm_shufflelo_epi16(b, 0xB1), 0xB1);
  *re = simde_mm_srai_epi32(simde_mm_madd_epi16(a, b_conj), shift);
  *im = simde_mm_srai_epi32(simde_mm_madd_epi16(a, b_swap), shift);
#endif
}

static inline simde__m128i pack_c16(simde__m128i re, simde__m128i im)
{
  const simde__m128i p = simde_mm_packs_epi32(re, im);
  return simde_mm_unpacklo_epi16(p, simde_mm_unpackhi_epi64(p, p));
}

// the first elements (odd = false), or the second ones, of 4 pairs of complex values
static inline __attribute__((always_inline)) simde__m128i c16_of_pairs(const c16_t *p, bool odd)
{
#ifdef __aarch64__
  const int32x4_t a = vld1q_s32((const int32_t *)p), b = vld1q_s32((const int32_t *)p + 4);
  return vreinterpretq_s64_s32(odd ? vuzp2q_s32(a, b) : vuzp1q_s32(a, b));
#else
  const simde__m128 a = simde_mm_castsi128_ps(simde_mm_loadu_si128((const simde__m128i *)p));
  const simde__m128 b = simde_mm_castsi128_ps(simde_mm_loadu_si128((const simde__m128i *)p + 1));
  return simde_mm_castps_si128(odd ? simde_mm_shuffle_ps(a, b, 0xDD) : simde_mm_shuffle_ps(a, b, 0x88));
#endif
}

// One group of 4 REs of the interpolation, at or near an edge of the allocation. ch: the n (even) values at every second RE.
// Value k weighs 2048 / 2^14 in the 4 groups from (k - 3) / 2 on, except for the first three and the last one.
static c16_t interp_group(const c16_t *ch, int n, int g)
{
  int32_t re = 0, im = 0;
  for (int k = max(0, 2 * g - 3); k <= min(n - 1, 2 * g + 4); k++) {
    int w;
    if (k == 0)
      w = g < 2 ? 4096 : 0;
    else if (k <= 2)
      w = g == 0 ? 4096 : g <= 2 ? 2048 : 0;
    else if (k == n - 1)
      w = g == n / 2 - 2 ? 4096 : g == n / 2 - 1 ? 8192 : 0;
    else
      w = 2048;
    re += 2 * ((ch[k].r * w + 0x4000) >> 15);
    im += 2 * ((ch[k].i * w + 0x4000) >> 15);
  }
  return (c16_t){.r = min(max(re, INT16_MIN), INT16_MAX), .i = min(max(im, INT16_MIN), INT16_MAX)};
}

/* Channel estimate from the least-squares one of len REs (a multiple of 12; zeros up to the symbol size): the delay is
 * compensated, the estimate smoothed over 16 REs in steps of 4, and the delay put back. Adds the noise variance to nvar.
 * ls_repetition: ls holds each value that many times in a row */
static void smooth_ls_estimate(const NR_DL_FRAME_PARMS *frame_parms,
                               const c16_t *ls,
                               int ls_repetition,
                               int len,
                               c16_t *dl_ch,
                               uint32_t *nvar)
{
  if (len == 0) {
    LOG_E(NR_PHY, "Couldn't estimate PDSCH N_0\n");
    return;
  }
  const int symb_sz = frame_parms->ofdm_symbol_size;
  c16_t ch_estimates_time[symb_sz] __attribute__((aligned(32)));
  delay_t delay = {0};
  // the shorter IDFT is less accurate at low SNR for narrow allocations
  if (ls_repetition == 4 && symb_sz % 1024 == 0 && len >= 24 * NR_NB_SC_PER_RB) {
    c16_t ls_once[symb_sz / 4] __attribute__((aligned(32)));
    for (int k = 0; k < symb_sz / 4; k++)
      ls_once[k] = ls[4 * k];
    nr_est_delay_repeated(symb_sz / 4, 4, ls_once, ch_estimates_time, &delay);
  } else {
    nr_est_delay(symb_sz, ls, ch_estimates_time, &delay);
  }
  const c16_t *comp = frame_parms->delay_table[get_delay_idx(delay.est_delay, MAX_DELAY_COMP)];
  const c16_t *revert = frame_parms->delay_table[get_delay_idx(-delay.est_delay, MAX_DELAY_COMP)];

  // every second RE without the delay, and its contribution to a group
  const int n = len / 2, groups = len / 4;
  c16_t ch[n + 4] __attribute__((aligned(16)));
  c16_t part[n + 8] __attribute__((aligned(16)));
  const simde__m128i w = simde_mm_set1_epi16(2048);
  for (int k = 0; k < n; k += 4) {
    simde__m128i re, im;
    cmul_epi32(c16_of_pairs(ls + 2 * k, false), c16_of_pairs(comp + 2 * k, false), 8, &re, &im);
    const simde__m128i c = pack_c16(re, im);
    simde_mm_store_si128((simde__m128i *)(ch + k), c);
    const simde__m128i p = simde_mm_mulhrs_epi16(c, w);
    simde_mm_store_si128((simde__m128i *)(part + k), simde_mm_add_epi16(p, p));
  }

  // group g, away from the edges: the sum of part[2g - 3 .. 2g + 4]
  c16_t smooth[groups + 4] __attribute__((aligned(16)));
  c16_t pairs[groups + 4] __attribute__((aligned(16))); // pairs[g] = part[2g + 1] + part[2g + 2]
  memset(part + n, 0, 8 * sizeof(*part));
  for (int g = 0; g < groups; g += 4)
    simde_mm_store_si128((simde__m128i *)(pairs + g),
                         simde_mm_add_epi16(c16_of_pairs(part + 2 * g + 1, false), c16_of_pairs(part + 2 * g + 1, true)));
  for (int g = 3; g < groups - 2; g += 4) {
    const simde__m128i a = simde_mm_add_epi16(simde_mm_loadu_si128((simde__m128i *)(pairs + g - 2)),
                                              simde_mm_loadu_si128((simde__m128i *)(pairs + g - 1)));
    const simde__m128i b = simde_mm_add_epi16(simde_mm_loadu_si128((simde__m128i *)(pairs + g)),
                                              simde_mm_loadu_si128((simde__m128i *)(pairs + g + 1)));
    simde_mm_storeu_si128((simde__m128i *)(smooth + g), simde_mm_adds_epi16(a, b));
  }
  for (int g = 0; g < min(3, groups); g++)
    smooth[g] = interp_group(ch, n, g);
  for (int g = max(3, groups - 2); g < groups; g++)
    smooth[g] = interp_group(ch, n, g);

  simde__m128i noise = simde_mm_setzero_si128();
  const simde__m128i zero = simde_mm_setzero_si128();
  for (int g = 0; g < groups; g++) {
    simde__m128i re, im;
    cmul_epi32(simde_mm_set1_epi32(*(int32_t *)&smooth[g]), simde_mm_loadu_si128((simde__m128i *)(revert + 4 * g)), 8, &re, &im);
    const simde__m128i c = pack_c16(re, im);
    simde_mm_storeu_si128((simde__m128i *)(dl_ch + 4 * g), c);
    const simde__m128i d = simde_mm_sub_epi16(simde_mm_loadu_si128((simde__m128i *)(ls + 4 * g)), c);
    const simde__m128i d2 = simde_mm_madd_epi16(d, d);
    noise = simde_mm_add_epi64(noise, simde_mm_add_epi64(simde_mm_unpacklo_epi32(d2, zero), simde_mm_unpackhi_epi32(d2, zero)));
  }
  if (nvar) {
    uint64_t sum[2];
    simde_mm_storeu_si128((simde__m128i *)sum, noise);
    *nvar += (uint32_t)((sum[0] + sum[1]) / len);
  }
}

static void NFAPI_NR_DMRS_TYPE1_linear_interp(const NR_DL_FRAME_PARMS *frame_parms,
                                              c16_t *rxF,
                                              int delta,
                                              c16_t *pil,
                                              c16_t *dl_ch0,
                                              unsigned short bwp_start_subcarrier,
                                              const freq_alloc_bitmap_t *freq_alloc,
                                              int bwpsize,
                                              uint32_t *nvar)
{
  const int symb_sz = frame_parms->ofdm_symbol_size;
  int re_offset = delta + bwp_start_subcarrier;
  c16_t dl_ls_est[symb_sz] __attribute__((aligned(32)));
  memset(dl_ls_est, 0, sizeof(dl_ls_est));
  int idx = 0;
  int pos = freq_alloc->first_rb;
  int last_processed_rb = freq_alloc->first_rb;
  int block_start, block_end;
  while (find_next_rb_block(freq_alloc->bitmap, bwpsize, &pos, &block_start, &block_end)) {
    int skipped_rbs = block_start - last_processed_rb;
    pil += skipped_rbs * 6;
    re_offset += skipped_rbs * NR_NB_SC_PER_RB;
    // the average of two neighbouring pilots (the CDM group) for the 4 REs that they span
    const int nb_pilots = (block_end - block_start + 1) * 6;
    int p = 0;
    for (; p + 4 <= nb_pilots; p += 4, pil += 4, re_offset += 8, idx += 8) {
      simde__m128i re, im;
      cmul_epi32(c16_of_pairs(rxF + re_offset, false), simde_mm_loadu_si128((simde__m128i *)pil), 15, &re, &im);
      const simde__m128i avg = simde_mm_srai_epi32(simde_mm_hadd_epi32(re, im), 1);
      const simde__m128i ch = pack_c16(avg, simde_mm_unpackhi_epi64(avg, avg)); // c0 c1
      simde_mm_storeu_si128((simde__m128i *)(dl_ls_est + idx), simde_mm_shuffle_epi32(ch, 0x00));
      simde_mm_storeu_si128((simde__m128i *)(dl_ls_est + idx + 4), simde_mm_shuffle_epi32(ch, 0x55));
    }
    for (; p < nb_pilots; p += 2, pil += 2, re_offset += 4) {
      const c16_t ch = c16addShift(c16mulShift(pil[0], rxF[re_offset], 15), c16mulShift(pil[1], rxF[re_offset + 2], 15), 1);
      for (int k = 0; k < 4; k++)
        dl_ls_est[idx++] = ch;
    }
    last_processed_rb = block_end + 1;
  }
  smooth_ls_estimate(frame_parms, dl_ls_est, 4, idx, dl_ch0, nvar);
}

static void NFAPI_NR_DMRS_TYPE1_average_prb(const int symb_sz,
                                            c16_t *rxF,
                                            int delta,
                                            c16_t *pil,
                                            c16_t *dl_ch,
                                            unsigned short bwp_start_subcarrier,
                                            unsigned short nb_rb_pdsch)
{
  int re_offset = delta + bwp_start_subcarrier;
  const int P_average = 6;

  c32_t ch32 = {0};
  for (int p_av = 0; p_av < P_average; p_av++) {
    ch32 = c32x16maddShift(*pil, rxF[re_offset], ch32, 15);
    pil++;
    re_offset += 2;
  }
  c16_t ch = c16x32div(ch32, P_average);

#if NO_INTERP
  for (int i = 0; i < 2 * P_average; i++) {
    dl_ch[i] = ch;
  }
  dl_ch += 2 * P_average;
#else
  c16multaddVectRealComplex(filt8_avlip0, &ch, dl_ch, 8);
  dl_ch += 16;
  c16multaddVectRealComplex(filt8_avlip1, &ch, dl_ch, 8);
  dl_ch += 16;
  c16multaddVectRealComplex(filt8_avlip2, &ch, dl_ch, 8);
  dl_ch -= 24;
#endif

  for (int pilot_cnt = P_average; pilot_cnt < 6 * (nb_rb_pdsch - 1); pilot_cnt += P_average) {
    c32_t val = {};
    for (int p_av = 0; p_av < P_average; p_av++) {
      val = c32x16maddShift(*pil, rxF[re_offset], val, 15);
      pil++;
      re_offset += 2;
    }
    ch = c16x32div(val, P_average);

#if NO_INTERP
    for (int i = 0; i < 2 * P_average; i++) {
      dl_ch[i] = ch;
    }
    dl_ch += 2 * P_average;
#else
    dl_ch[3].r += (ch.r * 1365) >> 15; // 1/12*16384
    dl_ch[3].i += (ch.i * 1365) >> 15; // 1/12*16384
    dl_ch += 4;
    c16multaddVectRealComplex(filt8_avlip3, &ch, dl_ch, 8);
    dl_ch += 8;
    c16multaddVectRealComplex(filt8_avlip4, &ch, dl_ch, 8);
    dl_ch += 8;
    c16multaddVectRealComplex(filt8_avlip5, &ch, dl_ch, 8);
    dl_ch -= 8;
#endif
  }

  c32_t tmp = {0};
  for (int p_av = 0; p_av < P_average; p_av++) {
    tmp = c32x16maddShift(*pil, rxF[re_offset], tmp, 15);
    pil++;
    re_offset += 2;
  }
  ch = c16x32div(tmp, P_average);

#if NO_INTERP
  for (int i = 0; i < 2 * P_average; i++) {
    dl_ch[i] = ch;
  }
#else
  dl_ch[3].r += (ch.r * 1365) >> 15; // 1/12*16384
  dl_ch[3].i += (ch.i * 1365) >> 15; // 1/12*16384
  dl_ch += 4;
  c16multaddVectRealComplex(filt8_avlip3, &ch, dl_ch, 8);
  dl_ch += 8;
  c16multaddVectRealComplex(filt8_avlip6, &ch, dl_ch, 8);
#endif
}

static void NFAPI_NR_DMRS_TYPE2_linear_interp(const NR_DL_FRAME_PARMS *frame_parms,
                                              c16_t *rxF,
                                              int delta,
                                              c16_t *pil,
                                              c16_t *dl_ch0,
                                              unsigned short bwp_start_subcarrier,
                                              const freq_alloc_bitmap_t *freq_alloc,
                                              int bwpsize,
                                              uint32_t *nvar)
{
  const int symb_sz = frame_parms->ofdm_symbol_size;
  int re_offset = delta + bwp_start_subcarrier;
  c16_t dl_ls_est[symb_sz] __attribute__((aligned(32)));
  memset(dl_ls_est, 0, sizeof(dl_ls_est));
  int idx = 0;
  int pos = freq_alloc->first_rb;
  int last_processed_rb = freq_alloc->first_rb;
  int block_start, block_end;
  while (find_next_rb_block(freq_alloc->bitmap, bwpsize, &pos, &block_start, &block_end)) {
    int skipped_rbs = block_start - last_processed_rb;
    pil += skipped_rbs * 4;
    re_offset += skipped_rbs * NR_NB_SC_PER_RB;
    for (int rb = block_start; rb <= block_end; rb++) {
      for (int pilot_cnt = 0; pilot_cnt < 4; pilot_cnt += 2) {
        c16_t ch_l = c16mulShift(*pil, rxF[re_offset], 15);
#ifdef DEBUG_PDSCH
        printf("pilot %3d: pil -> (%6d,%6d), rxF -> (%4d,%4d), ch -> (%4d,%4d) \n", pilot_cnt, pil->r, pil->i, rxF[re_offset].r, rxF[re_offset].i, ch_l.r, ch_l.i);
#endif
        pil++;
        re_offset++;
        c16_t ch_r = c16mulShift(*pil, rxF[re_offset], 15);
#ifdef DEBUG_PDSCH
        printf("pilot %3d: pil -> (%6d,%6d), rxF -> (%4d,%4d), ch -> (%4d,%4d) \n", pilot_cnt + 1, pil->r, pil->i, rxF[re_offset].r, rxF[re_offset].i, ch_r.r, ch_r.i);
#endif
        c16_t ch = c16addShift(ch_l, ch_r, 1);
        pil++;
        re_offset += 5;
        for (int k = 0; k < 6; k++) {
          dl_ls_est[idx] = ch;
          idx++;
        }
      }
    }
    last_processed_rb = block_end + 1;
  }

  smooth_ls_estimate(frame_parms, dl_ls_est, 6, idx, dl_ch0, nvar);
}

static void NFAPI_NR_DMRS_TYPE2_average_prb(const int symb_sz,
                                            c16_t *rxF,
                                            int delta,
                                            c16_t *pil,
                                            c16_t *dl_ch,
                                            unsigned short bwp_start_subcarrier,
                                            unsigned short nb_rb_pdsch)
{
  int re_offset = delta + bwp_start_subcarrier;
  const int P_average = 4;

  c32_t ch32 = {0};
  for (int p_av = 0; p_av < P_average; p_av++) {
    ch32 = c32x16maddShift(*pil, rxF[re_offset], ch32, 15);
    pil++;
    re_offset++;
  }
  c16_t ch = c16x32div(ch32, P_average);

#if NO_INTERP
  for (int i = 0; i < 3 * P_average; i++) {
    dl_ch[i] = ch;
  }
  dl_ch += 3 * P_average;
#else
  c16multaddVectRealComplex(filt8_avlip0, &ch, dl_ch, 8);
  dl_ch += 8;
  c16multaddVectRealComplex(filt8_avlip1, &ch, dl_ch, 8);
  dl_ch += 8;
  c16multaddVectRealComplex(filt8_avlip2, &ch, dl_ch, 8);
  dl_ch -= 12;
#endif

  for (int pilot_cnt = P_average; pilot_cnt < 4 * (nb_rb_pdsch - 1); pilot_cnt += P_average) {
    c32_t val = {};
    for (int p_av = 0; p_av < P_average; p_av++) {
      val = c32x16maddShift(*pil, rxF[re_offset], val, 15);
      pil++;
      re_offset += 5;
    }
    ch = c16x32div(val, P_average);

#if NO_INTERP
    for (int i = 0; i < 3 * P_average; i++) {
      dl_ch[i] = ch;
    }
    dl_ch += 3 * P_average;
#else
    dl_ch[3].r += (ch.r * 1365) >> 15; // 1/12*16384
    dl_ch[3].i += (ch.i * 1365) >> 15; // 1/12*16384
    dl_ch += 4;
    c16multaddVectRealComplex(filt8_avlip3, &ch, dl_ch, 8);
    dl_ch += 8;
    c16multaddVectRealComplex(filt8_avlip4, &ch, dl_ch, 8);
    dl_ch += 8;
    c16multaddVectRealComplex(filt8_avlip5, &ch, dl_ch, 8);
    dl_ch -= 8;
#endif
  }

  c32_t tmp = {};
  for (int p_av = 0; p_av < P_average; p_av++) {
    tmp = c32x16maddShift(*pil, rxF[re_offset], tmp, 15);
    pil++;
    re_offset += 5;
  }
  ch = c16x32div(tmp, P_average);

#if NO_INTERP
  for (int i = 0; i < 3 * P_average; i++) {
    dl_ch[i] = ch;
  }
#else
  dl_ch[3].r += (ch.r * 1365) >> 15; // 1/12*16384
  dl_ch[3].i += (ch.i * 1365) >> 15; // 1/12*16384
  dl_ch += 4;
  c16multaddVectRealComplex(filt8_avlip3, &ch, dl_ch, 8);
  dl_ch += 8;
  c16multaddVectRealComplex(filt8_avlip6, &ch, dl_ch, 8);
#endif
}

void nr_pdsch_channel_estimation(PHY_VARS_NR_UE *ue,
                                 const UE_nr_rxtx_proc_t *proc,
                                 const fapi_nr_dl_config_dlsch_pdu_rel15_t *dlsch,
                                 const freq_alloc_bitmap_t *freq_alloc,
                                 int nl,
                                 unsigned short p,
                                 unsigned char symbol,
                                 uint32_t pdsch_est_size,
                                 int32_t dl_ch_estimates[][pdsch_est_size],
                                 int rxdataFsize,
                                 c16_t rxdataF[][rxdataFsize],
                                 uint32_t *nvar)
{
  const int symb_sz = ue->frame_parms.ofdm_symbol_size;
  const int slot = proc->nr_slot_rx;
  const NR_DL_FRAME_PARMS *frame_parms = &ue->frame_parms;
  const int ch_offset = symb_sz * symbol;
  const int symbol_offset = symb_sz * symbol;
  const int bwp_start_subcarrier = (dlsch->BWPStart + freq_alloc->first_rb) * NR_NB_SC_PER_RB;

#ifdef DEBUG_PDSCH
  printf(
      "PDSCH Channel Estimation : ch_offset %d, symbol_offset %d OFDM size %d, Ncp=%d, Ns=%d, bwp_start_subcarrier=%d "
      "symbol %d\n",
      ch_offset,
      symbol_offset,
      symb_sz,
      frame_parms->Ncp,
      slot,
      bwp_start_subcarrier,
      symbol);
#endif

  // generate pilot for gNB port number 1000+p
  int config_type = dlsch->dmrsConfigType;
  int rb_offset = freq_alloc->first_rb + (dlsch->refPoint ? 0 : dlsch->BWPStart);
  int nb_rb_pdsch = freq_alloc->last_rb - freq_alloc->first_rb + 1;
  int8_t delta = get_delta(p, config_type);
  c16_t pilot[3280] __attribute__((aligned(16)));
  // Note: pilot returned by the following function is already the complex conjugate of the transmitted DMRS
  float beta_dmrs_pdsch = get_beta_dmrs(dlsch->n_dmrs_cdm_groups, config_type == NFAPI_NR_DMRS_TYPE2);
  int16_t dmrs_scaling = (int16_t)((1 / beta_dmrs_pdsch) * (1 << 14));
  const uint32_t *gold =
      nr_gold_pdsch(frame_parms->N_RB_DL, frame_parms->symbols_per_slot, dlsch->dlDmrsScramblingId, dlsch->nscid, slot, symbol);
  nr_pdsch_dmrs_rx(frame_parms->Ncp, gold, pilot, 1000 + p, 0, nb_rb_pdsch + rb_offset, config_type, dmrs_scaling);

  for (int aarx = 0; aarx < frame_parms->nb_antennas_rx; aarx++) {
#ifdef DEBUG_PDSCH
    printf("\n============================================\n");
    printf("==== Tx port %i, Rx antenna %i, Symbol %i ====\n", p, aarx, symbol);
    printf("============================================\n");
#endif

    c16_t *rxF = rxdataF[aarx] + symbol_offset;
    c16_t *dl_ch = (c16_t *)&dl_ch_estimates[nl * frame_parms->nb_antennas_rx + aarx][ch_offset];
    memset(dl_ch, 0, sizeof(*dl_ch) * symb_sz);

    if (config_type == NFAPI_NR_DMRS_TYPE1 && ue->chest_freq == 0) {
      NFAPI_NR_DMRS_TYPE1_linear_interp(frame_parms,
                                        rxF,
                                        delta,
                                        &pilot[6 * rb_offset],
                                        dl_ch,
                                        bwp_start_subcarrier,
                                        freq_alloc,
                                        dlsch->BWPSize,
                                        nvar);

    } else if (config_type == NFAPI_NR_DMRS_TYPE2 && ue->chest_freq == 0) {
      NFAPI_NR_DMRS_TYPE2_linear_interp(frame_parms,
                                        rxF,
                                        delta,
                                        &pilot[4 * rb_offset],
                                        dl_ch,
                                        bwp_start_subcarrier,
                                        freq_alloc,
                                        dlsch->BWPSize,
                                        nvar);

    } else if (config_type == NFAPI_NR_DMRS_TYPE1) {
      AssertFatal(dlsch->resource_alloc == 1, "PRB average in channel estimation not supported for type0 DLSCH\n");
      NFAPI_NR_DMRS_TYPE1_average_prb(symb_sz, rxF, delta, &pilot[6 * rb_offset], dl_ch, bwp_start_subcarrier, nb_rb_pdsch);

    } else {
      AssertFatal(dlsch->resource_alloc == 1, "PRB average in channel estimation not supported for type0 DLSCH\n");
      NFAPI_NR_DMRS_TYPE2_average_prb(symb_sz, rxF, delta, &pilot[4 * rb_offset], dl_ch, bwp_start_subcarrier, nb_rb_pdsch);
    }

#ifdef DEBUG_PDSCH
    dl_ch = &dl_ch_estimates[nl * frame_parms->nb_antennas_rx + aarx][ch_offset];
    for (uint16_t idxP = 0; idxP < ceil((float)nb_rb_pdsch * 12 / 8); idxP++) {
      for (uint8_t idxI = 0; idxI < 8; idxI++) {
        printf("%4d\t%4d\t", dl_ch[idxP * 8 + idxI].r, dl_ch[idxP * 8 + idxI].i);
      }
      printf("%2d\n", idxP);
    }
#endif
  }
}
