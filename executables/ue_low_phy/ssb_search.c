/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include <string.h>
#include "ssb_search.h"
#include "PHY/defs_nr_UE.h"
#include "PHY/NR_REFSIG/pss_nr.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "common/utils/LOG/log.h"
#include "common/utils/nr/nr_common.h"

struct ue_low_phy_ssb_search {
  const NR_DL_FRAME_PARMS *fp;
  nr_gscn_info_t gscn_list[MAX_GSCN_BAND];
  int num_gscn;
  c16_t *rxdataF; ///< the SSB's 4 symbols, per antenna
  c16_t *pssTime; ///< the 3 PSS sequences in time domain
};

// SFN of the frame carrying the SSB: 6 MSBs from the MIB (after the BCCH-BCH
// message-type bit), 4 LSBs from the PBCH payload's extra bits, bit-reversed
// exactly as nr_ue_decode_mib() reads them.
static int mib_sfn(const fapiPbch_t *pbch)
{
  const int msb = (pbch->decoded_output[0] >> 1) & 0x3f;
  int lsb = 0;
  for (int i = 0; i < 4; i++)
    lsb |= ((pbch->xtra_byte >> i) & 1) << (3 - i);
  return (msb << 4) | lsb;
}

// 20 ms (SSB period, TS 38.213 §4.1) + 1 slot: the capture starts at an arbitrary phase.
static int searched_samples(const NR_DL_FRAME_PARMS *fp)
{
  return 2 * fp->samples_per_frame + get_samples_per_slot(0, fp);
}

int ue_low_phy_ssb_search_samples(const NR_DL_FRAME_PARMS *fp)
{
  // pss_search_time_nr() correlates up to ofdm_symbol_size samples past rxdata_size.
  return searched_samples(fp) + fp->ofdm_symbol_size;
}

ue_low_phy_ssb_search_t *ue_low_phy_ssb_search_create(const NR_DL_FRAME_PARMS *fp, int nr_band, int ssb_first_sc)
{
  ue_low_phy_ssb_search_t *s = calloc_or_fail(1, sizeof(*s));
  s->fp = fp;
  s->rxdataF = malloc16_clear_or_fail(4 * fp->nb_antennas_rx * fp->ofdm_symbol_size * sizeof(c16_t));
  s->pssTime = malloc16_clear_or_fail(3 * fp->ofdm_symbol_size * sizeof(c16_t));
  if (nr_band > 0)
    s->num_gscn = get_scan_ssb_first_sc((double)fp->dl_CarrierFreq, fp->N_RB_DL, nr_band, fp->numerology_index, s->gscn_list);
  if (s->num_gscn <= 0) {
    s->gscn_list[0] = (nr_gscn_info_t){.ssbFirstSC = ssb_first_sc};
    s->num_gscn = 1;
  }
  return s;
}

void ue_low_phy_ssb_search_destroy(ue_low_phy_ssb_search_t *s)
{
  free(s->rxdataF);
  free(s->pssTime);
  free(s);
}

bool ue_low_phy_ssb_search_run(ue_low_phy_ssb_search_t *s, int expected_pci, c16_t **rx, ue_low_phy_ssb_found_t *result)
{
  const NR_DL_FRAME_PARMS *fp = s->fp;
  const int fft_size = fp->ofdm_symbol_size;
  const int mu = fp->numerology_index;
  const int num_rx = fp->nb_antennas_rx;
  nr_ssb_search_params_t sp = {
      .dl_CarrierFreq = fp->dl_CarrierFreq,
      .sampling_rate = fp->samples_per_subframe * 1000,
      .slots_per_frame = fp->slots_per_frame,
      .slots_per_subframe = fp->slots_per_subframe,
      .numerology_index = mu,
      .ofdm_symbol_size = fft_size,
      .ofdm_offset_divisor = fp->ofdm_offset_divisor,
      .nb_antennas_rx = num_rx,
      .symbols_per_slot = fp->symbols_per_slot,
      .N_RB_DL = fp->N_RB_DL,
      .nb_prefix_samples = fp->nb_prefix_samples,
      .nb_prefix_samples0 = fp->nb_prefix_samples0,
      .subcarrier_spacing = fp->subcarrier_spacing,
      .samples_per_slot_wCP = fp->samples_per_slot_wCP,
      .target_nid_cell = expected_pci,
      .rxdataF = s->rxdataF,
      .pssTime = s->pssTime,
      .rxdata = rx,
      .rxdata_size = searched_samples(fp),
  };
  c16_t(*pssTime)[fft_size] = (c16_t(*)[fft_size])s->pssTime;
  c16_t(*rxdataF_4sym)[num_rx][fft_size] = (c16_t(*)[num_rx][fft_size])s->rxdataF;

  fapiPbch_t pbch = {0};
  int half_frame_bit = 0, ssb_index = 0, symbol_offset = 0, ssb_start_subcarrier = 0;
  bool found = false;
  for (int g = 0; g < s->num_gscn && !found; g++) {
    ssb_start_subcarrier = s->gscn_list[g].ssbFirstSC;
    for (int nid2 = 0; nid2 < 3; nid2++)
      generate_pss_nr_time(fft_size, fp->first_carrier_offset, nid2, ssb_start_subcarrier, pssTime[nid2]);
    memset(s->rxdataF, 0, 4 * num_rx * fft_size * sizeof(c16_t));
    sp.ssb_start_subcarrier = ssb_start_subcarrier;
    found = nr_search_ssb_common(&sp);
    LOG_I(PHY,
          "[ue-low-phy] SSB search (GSCN %d ssbFirstSC %d): found %d pss %d nid2 %d pos %d\n",
          s->gscn_list[g].gscn,
          ssb_start_subcarrier,
          found,
          sp.pss_res.success,
          sp.pss_res.nid2,
          sp.pss_res.pos);
    // PSS/SSS alone gives no SFN: require the MIB, as nr_scan_ssb() does.
    if (found) {
      const UE_nr_rxtx_proc_t proc = {0};
      found = nr_pbch_detection(&proc,
                                fp,
                                sp.sss_res.nid_cell,
                                1, // symbol 0 is the PSS
                                ssb_start_subcarrier,
                                &half_frame_bit,
                                &ssb_index,
                                &symbol_offset,
                                &pbch,
                                rxdataF_4sym);
    }
  }
  if (!found)
    return false;

  // pss_res.pos is the correlation peak, one CP past the start of the PSS symbol.
  const int64_t pss_ts = sp.pss_res.pos - sp.nb_prefix_samples;
  // PSS symbol position inside its frame (38.211 §5.3.1: one long CP per half subframe).
  const int n_symb_prefix0 = symbol_offset / (7 * (1 << mu)) + 1;
  const int64_t pss_in_frame = (int64_t)n_symb_prefix0 * (fft_size + fp->nb_prefix_samples0)
                               + (int64_t)(symbol_offset - n_symb_prefix0) * (fft_size + fp->nb_prefix_samples);
  result->frame_start = pss_ts - pss_in_frame;
  result->cell = (ue_low_phy_cell_t){
      .pci = sp.sss_res.nid_cell,
      .ssb_start_subcarrier = ssb_start_subcarrier,
      .ssb_index = ssb_index,
      .mib_xtra = pbch.xtra_byte,
      .half_frame_bit = half_frame_bit,
      .symbol_offset = symbol_offset,
      .mib_abs_frame = mib_sfn(&pbch),
  };
  memcpy(result->cell.mib, pbch.decoded_output, sizeof(result->cell.mib));
  return true;
}
