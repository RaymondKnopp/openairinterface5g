/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "PHY/defs_gNB.h"
#include "PHY/phy_extern.h"
#include "nr_transport_proto.h"
#include "PHY/NR_TRANSPORT/nr_sch_dmrs.h"
#include "PHY/NR_REFSIG/dmrs_nr.h"
#include "PHY/NR_REFSIG/ptrs_nr.h"
#include "PHY/NR_ESTIMATION/nr_ul_estimation.h"
#include "PHY/defs_nr_common.h"
#include "PHY/nr_phy_common/inc/nr_phy_common.h"
#include "nr_layer_demapping.h"
#include "nr_innerrx_if.h"
#include "common/utils/nr/nr_common.h"
#include <openair1/PHY/TOOLS/phy_scope_interface.h>
#include "PHY/sse_intrin.h"
#include "T.h"
#include "T_messages_creator.h"
#include <sys/time.h>
#include "openair1/SCHED_NR/sched_nr.h"

#define NR_MAX_PUSCH_SCRAMBLING_STACK_BYTES (2 * 1024 * 1024) // 2MB

#if T_TRACER
static void copy_c16_data_to_slot_memory(c16_t *src, c16_t *dst_slot, int nb_re_pusch, int symbol)
{
  memcpy(&dst_slot[nb_re_pusch * symbol], src, nb_re_pusch * sizeof(c16_t));
}
#endif

#if defined(__aarch64__)

void nr_idft(int32_t *z, uint32_t Msc_PUSCH)
{
  simde__m128i idft_in128[1][3240];
  simde__m128i idft_out128[1][3240];
  simde__m128i norm128;

  int16_t *idft_in0 = (int16_t *)idft_in128[0];
  int16_t *idft_out0 = (int16_t *)idft_out128[0];

  int i;
  int ip;

  LOG_T(PHY, "Doing nr_idft for Msc_PUSCH %d\n", Msc_PUSCH);

  if ((Msc_PUSCH % 1536) > 0) {
    /* Conjugate input. */
    for (i = 0; i < (Msc_PUSCH >> 2); i++) {
      ((simde__m128i *)z)[i] = oai_mm_conj(((simde__m128i *)z)[i]);
    }

    /* Pack input into lane zero of the legacy four-lane layout. */
    for (i = 0, ip = 0; i < Msc_PUSCH; i++, ip += 4) {
      ((uint32_t *)idft_in0)[ip] = z[i];
    }
  }

  const dft_size_idx_t dftsize = get_dft(Msc_PUSCH);

  switch (Msc_PUSCH) {
    case 12:
      dft(dftsize, idft_in0, idft_out0, 0);

      norm128 = simde_mm_set1_epi16(9459);

      for (i = 0; i < 12; i++) {
        ((simde__m128i *)idft_out0)[i] = simde_mm_slli_epi16(simde_mm_mulhi_epi16(((simde__m128i *)idft_out0)[i], norm128), 1);
      }
      break;

    default:
      dft(dftsize, idft_in0, idft_out0, 1);
      break;
  }

  if ((Msc_PUSCH % 1536) > 0) {
    /* Extract lane zero. */
    for (i = 0, ip = 0; i < Msc_PUSCH; i++, ip += 4) {
      z[i] = ((uint32_t *)idft_out0)[ip];
    }

    /* Conjugate output. */
    for (i = 0; i < (Msc_PUSCH >> 2); i++) {
      ((simde__m128i *)z)[i] = oai_mm_conj(((simde__m128i *)z)[i]);
    }
  }
}

#else

void nr_idft(int32_t *z, uint32_t Msc_PUSCH)
{
  const dft_size_idx_t dftsize = get_dft(Msc_PUSCH);

  c16_t idft_input[Msc_PUSCH] __attribute__((aligned(64)));

  c16_t idft_output[Msc_PUSCH] __attribute__((aligned(64)));

  const size_t bytes = (size_t)Msc_PUSCH * sizeof(c16_t);

  memcpy(idft_input, z, bytes);

  idft(dftsize, (int16_t *)idft_input, (int16_t *)idft_output, 1);

  memcpy(z, idft_output, bytes);
}

#endif

static void nr_ulsch_extract_rbs(c16_t* const rxdataF,
                                 c16_t* const chF,
                                 c16_t *rxFext,
                                 c16_t *chFext,
                                 int rxoffset,
                                 int choffset,
                                 int is_dmrs_symbol,
                                 const nfapi_nr_pusch_pdu_t *pusch_pdu,
                                 NR_DL_FRAME_PARMS *frame_parms)
{
  uint8_t delta = 0;
  if (is_dmrs_symbol) {
    uint8_t max_cdm = (pusch_pdu->dmrs_config_type == pusch_dmrs_type1 ? 2 : 3);
    AssertFatal(pusch_pdu->num_dmrs_cdm_grps_no_data <= max_cdm,
                "cdm group no data %d cannot be greater than %d\n",
                pusch_pdu->num_dmrs_cdm_grps_no_data,
                max_cdm);
    int first_port = get_dmrs_port(0, pusch_pdu->dmrs_ports);
    delta = get_delta(first_port, pusch_pdu->dmrs_config_type);
  }
  int start_re = (frame_parms->first_carrier_offset + (pusch_pdu->rb_start + pusch_pdu->bwp_start) * NR_NB_SC_PER_RB)%frame_parms->ofdm_symbol_size;
  int nb_re_pusch = NR_NB_SC_PER_RB * pusch_pdu->rb_size;
  c16_t *rxF = &rxdataF[rxoffset];
  c16_t *rxF_ext = &rxFext[0];
  c16_t *ul_ch0 = &chF[choffset];
  c16_t *ul_ch0_ext = &chFext[0];

  if (is_dmrs_symbol == 0) {
    if (start_re + nb_re_pusch <= frame_parms->ofdm_symbol_size)
      memcpy(rxF_ext, &rxF[start_re], nb_re_pusch * sizeof(c16_t));
    else {
      int neg_length = frame_parms->ofdm_symbol_size - start_re;
      int pos_length = nb_re_pusch - neg_length;
      memcpy(rxF_ext, &rxF[start_re], neg_length * sizeof(c16_t));
      memcpy(&rxF_ext[neg_length], rxF, pos_length * sizeof(c16_t));
    }
    memcpy(ul_ch0_ext, ul_ch0, nb_re_pusch * sizeof(c16_t));
  }
  else if (pusch_pdu->dmrs_config_type == pusch_dmrs_type1) { // 6 REs / PRB
    AssertFatal(delta == 0 || delta == 1, "Illegal delta %d\n",delta);
    c16_t *rxF32 = &rxF[start_re];
    if (start_re + nb_re_pusch < frame_parms->ofdm_symbol_size) {
      for (int idx = 1 - delta; idx < nb_re_pusch; idx += 2) {
        *rxF_ext++ = rxF32[idx];
        *ul_ch0_ext++ = ul_ch0[idx];
      }
    }
    else { // handle the two pieces around DC
      int neg_length = frame_parms->ofdm_symbol_size - start_re;
      int pos_length = nb_re_pusch - neg_length;
      int idx, idx2;
      for (idx = 1 - delta; idx < neg_length; idx += 2) {
        *rxF_ext++ = rxF32[idx];
        *ul_ch0_ext++= ul_ch0[idx];
      }
      rxF32 = rxF;
      idx2 = idx;
      for (idx = 1 - delta; idx < pos_length; idx += 2, idx2 += 2) {
        *rxF_ext++ = rxF32[idx];
        *ul_ch0_ext++ = ul_ch0[idx2];
      }
    }
  }
  else if (pusch_pdu->dmrs_config_type == pusch_dmrs_type2) { // 8 REs / PRB
    AssertFatal(delta==0||delta==2||delta==4,"Illegal delta %d\n",delta);
    if (start_re + nb_re_pusch < frame_parms->ofdm_symbol_size) {
      for (int idx = 0; idx < nb_re_pusch; idx ++) {
        if (idx % 6 == 2 * delta || idx % 6 == 2 * delta + 1)
          continue;
        *rxF_ext++ = rxF[idx];
        *ul_ch0_ext++ = ul_ch0[idx];
      }
    }
    else {
      int neg_length = frame_parms->ofdm_symbol_size - start_re;
      int pos_length = nb_re_pusch - neg_length;
      c16_t *rxF64 = &rxF[start_re];
      int idx, idx2;
      for (idx = 0; idx < neg_length; idx ++) {
        if (idx % 6 == 2 * delta || idx % 6 == 2 * delta + 1)
          continue;
        *rxF_ext++ = rxF64[idx];
        *ul_ch0_ext++ = ul_ch0[idx];
      }
      rxF64 = rxF;
      idx2 = idx;
      for (idx = 0; idx < pos_length; idx++, idx2++) {
        if (idx % 6 == 2 * delta || idx % 6 == 2 * delta + 1)
          continue;
        *rxF_ext++ = rxF64[idx];
        *ul_ch0_ext++ = ul_ch0[idx2];
      }
    }
  }
}

static int get_nb_re_pusch (NR_DL_FRAME_PARMS *frame_parms, const nfapi_nr_pusch_pdu_t *rel15_ul, int symbol)
{
  uint8_t dmrs_symbol_flag = (rel15_ul->ul_dmrs_symb_pos >> symbol) & 0x01;
  if (dmrs_symbol_flag == 1) {
    if (rel15_ul->dmrs_config_type == 0) {
      // if no data in dmrs cdm group is 1 only even REs have no data
      // if no data in dmrs cdm group is 2 both odd and even REs have no data
      return(rel15_ul->rb_size *(12 - (rel15_ul->num_dmrs_cdm_grps_no_data*6)));
    }
    else return(rel15_ul->rb_size *(12 - (rel15_ul->num_dmrs_cdm_grps_no_data*4)));
  } else
    return (rel15_ul->rb_size * NR_NB_SC_PER_RB);
}

// Returns true iff it wrote the final layer-demapped (+ optionally descrambled) codeword LLR
// straight into llr_cw at the store; the caller then skips the demap+unscramble pass. llr_cw is the
// per-symbol codeword-buffer slice (or NULL to keep the raw per-layer path via llr[]); scramble is
// the matching descrambling-sequence slice (or NULL to leave the codeword un-descrambled).
static bool inner_rx(PHY_VARS_gNB *gNB,
                     int slot,
                     NR_DL_FRAME_PARMS *frame_parms,
                     NR_gNB_PUSCH *pusch_vars,
                     const nfapi_nr_pusch_pdu_t *rel15_ul,
                     c16_t **rxF,
                     int16_t **llr,
                     int soffset,
                     int symbol,
                     int output_shift,
                     uint32_t nvar,
                     c16_t *rxFext_slot,
                     c16_t *chFext_slot,
                     time_stats_t *pusch_extr,
                     time_stats_t *pusch_ch_comp,
                     time_stats_t *ulsch_llr,
                     int16_t *llr_cw,
                     const int16_t *scramble)
{
  int nb_layer = rel15_ul->nrOfLayers;
  int nb_rx_ant = rel15_ul->param_v4.numSpatialStreamIndices;
  int dmrs_symbol_flag = (rel15_ul->ul_dmrs_symb_pos >> symbol) & 0x01;
  int buffer_length = ceil_mod(rel15_ul->rb_size * NR_NB_SC_PER_RB, 16);
  c16_t rxFext[nb_rx_ant][buffer_length] __attribute__((aligned(64)));
  c16_t chFext[nb_layer][nb_rx_ant][buffer_length] __attribute__((aligned(64)));

  memset(rxFext, 0, sizeof(rxFext));
  memset(chFext, 0, sizeof(chFext));
  int dmrs_symbol;
  if (gNB->chest_time == 0)
    dmrs_symbol = dmrs_symbol_flag ? symbol : get_valid_dmrs_idx_for_channel_est(rel15_ul->ul_dmrs_symb_pos, symbol);
  else { // average of channel estimates stored in first symbol
    int end_symbol = rel15_ul->start_symbol_index + rel15_ul->nr_of_symbols;
    dmrs_symbol = get_next_dmrs_symbol_in_slot(rel15_ul->ul_dmrs_symb_pos, rel15_ul->start_symbol_index, end_symbol);
  }

  for (int aarx = 0; aarx < nb_rx_ant; aarx++) {
    for (int aatx = 0; aatx < nb_layer; aatx++) {
      start_meas(pusch_extr);
      nr_ulsch_extract_rbs(rxF[aarx],
                           (c16_t *)pusch_vars->ul_ch_estimates[aatx * nb_rx_ant + aarx],
                           rxFext[aarx],
                           chFext[aatx][aarx],
                           soffset+(symbol * frame_parms->ofdm_symbol_size),
                           dmrs_symbol * frame_parms->ofdm_symbol_size,
                           dmrs_symbol_flag, 
                           rel15_ul,
                           frame_parms);
      stop_meas(pusch_extr);
#if T_TRACER
      // Data Recording application supports only 1 layer and 1 Tx antenna, so only record the first layer and first Tx antenna
      if (aatx == 0 && aarx == 0) {
        int nb_re_pusch = NR_NB_SC_PER_RB * rel15_ul->rb_size;
        // Assume assume Tx and Rx = 1
        if (T_ACTIVE(T_GNB_PHY_UL_FD_PUSCH_IQ)) {
          copy_c16_data_to_slot_memory(rxFext[aarx], rxFext_slot, nb_re_pusch, symbol);
        }
        if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL)) {
          copy_c16_data_to_slot_memory(chFext[aatx][aarx], chFext_slot, nb_re_pusch, symbol);
        }
      }
#endif
    }
  }
  start_meas(pusch_ch_comp);
  c16_t rho[nb_layer][nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_maga[nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_magb[nb_layer][buffer_length] __attribute__((aligned(64)));
  c16_t rxF_ch_magc[nb_layer][buffer_length] __attribute__((aligned(64)));

  // Fused single-layer inner RX (OAI_FUSE): skip the standalone MRC compensation; nr_inner_rx_1layer
  // in the LLR stage below does MRC+LLR tiled in L1 (no rxComp/mag round-trip). Same shared kernel as
  // the UE. CP-OFDM single-layer non-PTRS only: transform precoding's freq-eq/idft and PTRS both sit
  // between compensation and LLR.
  static int fuse_env = -1;
  if (fuse_env < 0) {
    const char *e = getenv("OAI_FUSE");
    fuse_env = e ? atoi(e) : 0;
  }
  static int gnb_lbest_fuse = -1;
  if (gnb_lbest_fuse < 0) {
    const char *e = getenv("OAI_LBEST");
    gnb_lbest_fuse = e ? atoi(e) : 0;
  }
  const bool ptrs_fuse = (rel15_ul->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS);
  const bool fuse_1layer = fuse_env && (nb_layer == 1)
                           && (rel15_ul->transform_precoding != transformPrecoder_enabled)
                           && !ptrs_fuse;
  // 2-layer near-ML path: QPSK/16QAM/64QAM, or 256QAM under the L-best gate (matches the LLR
  // dispatch below). The 256QAM-MMSE path is not fused here.
  const bool fuse_2layer_ml = fuse_env && (nb_layer == 2)
                              && (rel15_ul->qam_mod_order <= 6 || (rel15_ul->qam_mod_order == 8 && gnb_lbest_fuse))
                              && !ptrs_fuse;
  const bool fuse_skip_comp = fuse_1layer || fuse_2layer_ml;
  // Only the standalone-compensation path needs these buffers: nr_channel_compensation writes the
  // valid REs (and rho accumulates across Rx antennas), while the padding REs must be pre-zeroed for
  // the downstream LLR SIMD over-read. The fused kernels build rho in L1 tiles and write LLR
  // RE-exactly, never touching rho / rxdataF_comp — so skip the zeroing AND the compensation. (The
  // memsets were previously unconditional and showed up as the residual ~9 µs "channel compensation"
  // time in fused runs; PTRS and transform-precoding, which read rxdataF_comp, are excluded from the
  // fuse gates above so they always fall in this branch.)
  if (!fuse_skip_comp) {
    memset(rho, 0, sizeof(rho));
    for (int i = 0; i < nb_layer; i++)
      memset(&pusch_vars->rxdataF_comp[i][symbol * buffer_length], 0, sizeof(int32_t) * buffer_length);
    nr_channel_compensation(buffer_length,
                            buffer_length,
                            nb_rx_ant,
                            nb_layer,
                            rxFext,
                            chFext,
                            rxF_ch_maga,
                            rxF_ch_magb,
                            rxF_ch_magc,
                            pusch_vars->rxdataF_comp,
                            (nb_layer > 1) ? rho : NULL,
                            rel15_ul->qam_mod_order,
                            symbol,
                            output_shift);
  }
  stop_meas(pusch_ch_comp);

  if (nb_layer == 1 && rel15_ul->transform_precoding == transformPrecoder_enabled && rel15_ul->qam_mod_order <= 6) {
    if (rel15_ul->qam_mod_order > 2)
      nr_freq_equalization(frame_parms,
                           &pusch_vars->rxdataF_comp[0][symbol * buffer_length],
                           rxF_ch_maga[0],
                           rxF_ch_magb[0],
                           symbol,
                           pusch_vars->ul_valid_re_per_slot[symbol],
                           rel15_ul->qam_mod_order);
    nr_idft((int32_t *)&pusch_vars->rxdataF_comp[0][symbol * buffer_length], pusch_vars->ul_valid_re_per_slot[symbol]);
  }
  /* PTRS processing for multiple antenna ports is broken because the following
  function estimates phase offset from and applies compensation to rxdataF_comp
  for each antenna port but rxdataF_comp has MRCed data. */
  /* TODO: Move PTRS phase estimation before immediately after DMRS channels
  estimation and apply PTRS phase compensation in nr_channel_compensationi() */
  if (rel15_ul->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS) {
    // rxdataF_comp is MRCed so no point in processing all antenna ports. Fixme.
    nr_pusch_ptrs_processing(gNB, frame_parms, rel15_ul, pusch_vars, slot, symbol, 1, buffer_length);
    pusch_vars->ul_valid_re_per_slot[symbol] -= pusch_vars->ptrs_re_per_slot;
  }
  start_meas(ulsch_llr);
  static int gnb_lbest = -1;
  if (gnb_lbest < 0) { const char *e = getenv("OAI_LBEST"); gnb_lbest = e ? atoi(e) : 0; }
  const uint32_t valid_re = pusch_vars->ul_valid_re_per_slot[symbol];
  const int mod = rel15_ul->qam_mod_order;
  // Per-layer pointers into the compensated buffers (used by the shared dispatch's non-fused paths).
  c16_t *rxComp[nb_layer], *mag_a[nb_layer], *mag_b[nb_layer], *mag_c[nb_layer];
  int16_t *layer_scratch[nb_layer];
  for (int l = 0; l < nb_layer; l++) {
    rxComp[l] = &pusch_vars->rxdataF_comp[l][symbol * buffer_length];
    mag_a[l] = rxF_ch_maga[l];
    mag_b[l] = rxF_ch_magb[l];
    mag_c[l] = rxF_ch_magc[l];
    layer_scratch[l] = llr[l];
  }
  const int fuse_mode = (fuse_1layer || fuse_2layer_ml) ? 1 : 0;
  // Shared inner RX (comp already done above for the non-fused paths). gNB 2-layer uses ML for
  // qam<=6 always and 256QAM under the L-best gate (do_ml=true, lbest256=gnb_lbest); the else
  // (2-layer 256QAM without L-best) and >2 layers fall through to the caller-specific fallbacks.
  const bool handled = nr_inner_rx(valid_re, buffer_length, nb_rx_ant, nb_layer, mod, rxFext, chFext,
                                   rxComp, mag_a, mag_b, mag_c,
                                   (nb_layer == 2) ? rho[0][1] : NULL,
                                   (nb_layer == 2) ? rho[1][0] : NULL,
                                   output_shift, fuse_mode, /*do_ml=*/true, /*lbest256=*/gnb_lbest != 0,
                                   layer_scratch, llr_cw ? scramble : NULL, llr_cw);
  const bool did_fused = handled && (llr_cw != NULL); // codeword written directly => skip post-pass
  if (!handled) {
    if (nb_layer == 2) {
      // Fused Gram-fed 2-layer MMSE + scalar LLR (L=1), 256QAM without L-best. Writes per-layer.
      nr_compute_MMSE_llr(pusch_vars->rxdataF_comp, buffer_length, buffer_length, nb_rx_ant, nb_layer,
                          rxF_ch_maga, rxF_ch_magb, rxF_ch_magc, chFext, rel15_ul->rb_size, mod,
                          pusch_vars->log2_maxh, symbol, valid_re, nvar,
                          rho[0][0], rho[0][1], rho[1][0], rho[1][1], llr);
    } else {
      for (int aatx = 0; aatx < nb_layer; aatx++) // >2 layers: per-layer LLR on the MRC'd stream
        nr_compute_llr(&pusch_vars->rxdataF_comp[aatx][symbol * buffer_length],
                       rxF_ch_maga[aatx], rxF_ch_magb[aatx], rxF_ch_magc[aatx],
                       llr[aatx], valid_re, symbol, mod);
    }
  }
  stop_meas(ulsch_llr);
  return did_fused; // true iff the shared dispatch wrote the final codeword directly into llr_cw
}

typedef struct puschSymbolProc_s {
  PHY_VARS_gNB *gNB;
  NR_DL_FRAME_PARMS *frame_parms;
  const nfapi_nr_pusch_pdu_t *rel15_ul;
  NR_gNB_PUSCH *pusch_vars;
  int slot;
  int startSymbol;
  int numSymbols;
  int16_t *llr;
  uint32_t nvar;
  int beam_nb;
  time_stats_t pusch_extr;
  time_stats_t pusch_ch_comp;
  time_stats_t ulsch_llr;
  time_stats_t ul_demap;
  time_stats_t ul_unscram;
  // TODO: Remove assumption of contiguous ports after DAS is properly handled in beamforming
  uint16_t ant_port_start;
  task_ans_t *ans;
  c16_t *pusch_ch_est_dmrs_interpl_slot_mem;
  c16_t *rxFext_slot_mem;
  uint8_t group_size;
  const nfapi_nr_pusch_pdu_t **rel15_ul_group;
  NR_gNB_PUSCH **pusch_vars_group;
  int16_t **scrambling_sequences;
  int *layer_offsets;
} puschSymbolProc_t;

static void nr_pusch_symbol_processing(void *arg)
{
  puschSymbolProc_t *rdata=(puschSymbolProc_t*)arg;

  PHY_VARS_gNB *gNB = rdata->gNB;
  NR_DL_FRAME_PARMS *frame_parms = rdata->frame_parms;
  const nfapi_nr_pusch_pdu_t *rel15_ul = rdata->rel15_ul;
  int slot = rdata->slot;
  NR_gNB_PUSCH *pusch_vars = rdata->pusch_vars;
  for (int symbol = rdata->startSymbol; symbol < rdata->startSymbol + rdata->numSymbols; symbol++) {
    if (pusch_vars->ul_valid_re_per_slot[symbol] == 0)
      continue;
    int soffset = (slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * frame_parms->ofdm_symbol_size;
    int buffer_length = ceil_mod(pusch_vars->ul_valid_re_per_slot[symbol] * NR_NB_SC_PER_RB, 16);
    int16_t llrs[rel15_ul->nrOfLayers][ceil_mod(buffer_length * rel15_ul->qam_mod_order, 64)] __attribute__((aligned(32)));
    int16_t *llrss[rel15_ul->nrOfLayers];
    for (int l = 0; l < rel15_ul->nrOfLayers; l++)
      llrss[l] = llrs[l];

    // Fused layer-demap + descramble at store: for a single-UE, non-PTRS, non-transform-precoding
    // symbol, inner_rx can write the final layer-demapped (+ descrambled) codeword straight into the
    // final buffer, skipping the demap+unscramble pass below. group_size==1 => pusch_vars ==
    // pusch_vars_group[0] and pusch_vars->llr IS that UE's codeword buffer (see joint_pv). inner_rx
    // returns whether it actually fused (only its fused kernels do); otherwise it writes per-layer
    // into llrss and the post-pass runs (llr_cw passed but unused) -- always correct.
    static int fuse_env2 = -1;
    if (fuse_env2 < 0) { const char *e = getenv("OAI_FUSE"); fuse_env2 = e ? atoi(e) : 0; }
    int16_t *llr_cw = NULL;
    const int16_t *scramble = NULL;
    if (fuse_env2 && rdata->group_size == 1
        && !(rel15_ul->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS)
        && rel15_ul->transform_precoding != transformPrecoder_enabled) {
      const int sym_bit_off = pusch_vars->llr_offset[symbol] * rel15_ul->nrOfLayers;
      llr_cw = &nr_pusch_llr_buf(pusch_vars, slot)[sym_bit_off];
      scramble = &rdata->scrambling_sequences[0][sym_bit_off];
    }

    const bool descr_fused = inner_rx(gNB,
             slot,
             frame_parms,
             pusch_vars,
             rel15_ul,
             gNB->common_vars.rxdataF + rdata->ant_port_start,
             llrss,
             soffset,
             symbol,
             pusch_vars->log2_maxh,
             rdata->nvar,
             rdata->rxFext_slot_mem,
             rdata->pusch_ch_est_dmrs_interpl_slot_mem,
             &rdata->pusch_extr,
             &rdata->pusch_ch_comp,
             &rdata->ulsch_llr,
             llr_cw,
             scramble);
    if (descr_fused)
      continue; // layer demap + descramble already folded into the store

    int nb_re_pusch = pusch_vars->ul_valid_re_per_slot[symbol];
    for (int u = 0; u < rdata->group_size; u++) {
      NR_gNB_PUSCH *ue_pusch_vars = rdata->pusch_vars_group[u];
      const nfapi_nr_pusch_pdu_t *ue_pdu = rdata->rel15_ul_group[u];
      int16_t *ue_scrambling_seq = rdata->scrambling_sequences[u];

      const int ue_layers = ue_pdu->nrOfLayers;
      const int qam = ue_pdu->qam_mod_order;
      const int layer_off = rdata->layer_offsets[u];

      ue_pusch_vars->llr_offset[symbol] = pusch_vars->llr_offset[symbol];
      ue_pusch_vars->ul_valid_re_per_slot[symbol] = nb_re_pusch;

      const int sym_bit_offset = ue_pusch_vars->llr_offset[symbol] * ue_layers;
      int16_t *llr_dest = &nr_pusch_llr_buf(ue_pusch_vars, slot)[sym_bit_offset];
      int16_t *s_seq = &ue_scrambling_seq[sym_bit_offset];

      const int n = nb_re_pusch * ue_layers * qam;
      const int16_t *src;

      // demapping: bring elements into order such that unscrambling is a linear operation
      // e.g., from "RE0-l0, RE1-l0, ..., REn-l0, RE0-l1, ..." to "RE0-l0, Re0-l1, RE1-l0, ..."
      // Each REn-ln = q LLRs (q = QAM order {2,4,6,8}, one LLR/bit).
      start_meas(&rdata->ul_demap);
      if (ue_layers == 1) {
        // no demapping needed
        src = llrss[layer_off];
      } else {
        nr_layer_demapping(ue_layers, qam, nb_re_pusch, &llrss[layer_off], llr_dest);
        src = llr_dest;
      }
      stop_meas(&rdata->ul_demap);

      // unscrambling
      start_meas(&rdata->ul_unscram);
      int k = 0;
      for (; k + 16 <= n; k += 16) {
        simde__m256i a = simde_mm256_loadu_si256((const simde__m256i *)(src + k));
        simde__m256i b = simde_mm256_loadu_si256((const simde__m256i *)(s_seq + k));
        simde_mm256_storeu_si256((simde__m256i *)(llr_dest + k), simde_mm256_mullo_epi16(a, b));
      }
      for (; k < n; k++)
        llr_dest[k] = src[k] * s_seq[k];
      stop_meas(&rdata->ul_unscram);
    }
  }

  // Task running in // completed
  completed_task_ans(rdata->ans);
}

static uint32_t average_u32(const uint32_t *x, uint16_t size)
{
  AssertFatal(size > 0 && x != NULL, "x is NULL or size is 0\n");

  uint64_t sum_x = 0;
  simde__m256i vec_sum = simde_mm256_setzero_si256();

  int i = 0;
  for (; i + 8 <= size; i += 8) {
    simde__m256i vec_data = simde_mm256_loadu_si256((simde__m256i *)&x[i]);
    vec_sum = simde_mm256_add_epi32(vec_sum, vec_data);
  }
  uint32_t *vec_sum32 = (uint32_t *)&vec_sum;
  for (int k = 0; k < 8; k++) {
    sum_x += vec_sum32[k];
  }
  for (; i < size; i++) {
    sum_x += x[i];
  }

  return (uint32_t)(sum_x / size);
}


/*
 * Hand the whole slot's symbol processing to a loaded inner-RX backend
 * (see nr_innerrx_if.h). Returns 0 if the backend produced the LLRs, non-zero if
 * the caller must run the native path.
 *
 * The backend owns the buffers, so extraction goes straight into them -- for the
 * Hexagon backend those are rpcmem and the DSP reads them in place. Extraction
 * itself stays here because nr_ulsch_extract_rbs() is static and takes the nfapi
 * PDU; keeping it on this side spares every backend an nfapi dependency.
 */
/* ---- inner-RX shadow diff (OAI_INNERRX_SHADOW=1) ---------------------------
 *
 * Runs BOTH the offload and the native inner receiver on the same slot and diffs
 * the codeword LLRs. The NATIVE result is the one that goes downstream, so a
 * shadow run measures the offload without being affected by it -- BLER during a
 * shadow run is the native BLER, by design.
 *
 * This exists because the offload is nondeterministic on byte-identical input:
 * pin the channel with OAI_RNGSEED and the native path repeats bit-exactly while
 * the offload never does (3058549 / 3048505 / 3037425 uncoded errors on three
 * identical runs). Nothing observable from outside the LLRs localises that -- not
 * the ARM wait policy, not caller threading (-C1 / none / -C3), not the tail-RE
 * detector. Two things printed here cannot be got any other way:
 *
 *   - WHICH LLRs differ, decoded to (symbol, RE, layer, bit), so a tail or
 *     symbol-boundary pattern shows up directly. In particular it counts how many
 *     differences land in each symbol's final partial 64-RE block, since at 273
 *     PRB every symbol is partial (3276 = 51*64 + 12).
 *   - A hash of each slot's LLRs, so re-running the same seed shows whether the
 *     differing set is stable (a fixed kernel difference) or moves (the race).
 *
 * Diffs are also split into sign flips and magnitude-only, because the offload
 * has FEWER uncoded sign errors than native yet much worse BLER -- which points
 * at damaged magnitudes rather than wrong hard decisions.
 */
/* OAI_INNERRX_SHADOW=1 -- full diff: run both paths and compare.
 * OAI_INNERRX_SHADOW=2 -- hash only: print a per-slot hash of the offload's
 *   codeword and let the offload's own result stand.
 *
 * Mode 2 exists because mode 1 is only trustworthy on the FIRST slot. Running
 * the native path after the offload perturbs shared per-slot state, so from slot
 * 2 the offload sees inputs the production path would never give it. That is not
 * a hypothesis: mode 1 reported 2.8% of slot-2 LLR signs differing, which would
 * move the uncoded error count by ~1.27M over 200 slots, where the real
 * offload-vs-native difference is 8,793. Mode 2 touches nothing, so comparing
 * its hashes between two same-seed runs isolates the nondeterminism: the first
 * slot whose hash differs is where the race first shows. */
static int innerrx_shadow_mode(void)
{
  static int mode = -1;
  if (mode < 0) {
    const char *e = getenv("OAI_INNERRX_SHADOW");
    mode = (e && e[0]) ? atoi(e) : 0;
    if (mode < 0)
      mode = 0;
  }
  return mode;
}

static uint64_t innerrx_shadow_hash(const int16_t *v, uint32_t n)
{
  uint64_t h = 1469598103934665603ull; /* FNV-1a, only needs to be stable */
  for (uint32_t i = 0; i < n; i++) {
    h ^= (uint64_t)(uint16_t)v[i];
    h *= 1099511628211ull;
  }
  return h;
}

static void innerrx_shadow_report(const int16_t *offl,
                                  const int16_t *nat,
                                  uint32_t n,
                                  const NR_gNB_PUSCH *pv,
                                  const nfapi_nr_pusch_pdu_t *pdu,
                                  int nb_layer,
                                  int qm,
                                  int frame,
                                  int slot)
{
  const int bits_per_re = nb_layer * qm;
  const int start = pdu->start_symbol_index;
  const int end = start + pdu->nr_of_symbols;

  uint32_t ndiff = 0, nsign = 0, nmag = 0, ntail = 0;
  int maxabs = 0;
  uint32_t per_sym[14] = {0}, tail_per_sym[14] = {0};
  uint32_t first_idx[8];
  unsigned nfirst = 0;

  for (uint32_t i = 0; i < n; i++) {
    if (offl[i] == nat[i])
      continue;
    ndiff++;
    const int d = (int)offl[i] - (int)nat[i];
    const int ad = d < 0 ? -d : d;
    if (ad > maxabs)
      maxabs = ad;
    /* a sign flip changes the hard decision; anything else only changes how
     * strongly the decoder believes it */
    if ((offl[i] < 0) != (nat[i] < 0))
      nsign++;
    else
      nmag++;
    if (nfirst < 8)
      first_idx[nfirst++] = i;

    /* locate the LLR: which symbol owns it, and where in that symbol */
    for (int sym = start; sym < end; sym++) {
      const uint32_t s0 = (uint32_t)pv->llr_offset[sym] * nb_layer;
      const uint32_t len = (uint32_t)pv->ul_valid_re_per_slot[sym] * bits_per_re;
      if (i < s0 || i >= s0 + len)
        continue;
      per_sym[sym]++;
      /* is it inside this symbol's final partial 64-RE block? */
      const uint32_t re = (i - s0) / (uint32_t)bits_per_re;
      const uint32_t nre = pv->ul_valid_re_per_slot[sym];
      const uint32_t whole = nre & ~63u;
      if (nre != whole && re >= whole) {
        ntail++;
        tail_per_sym[sym]++;
      }
      break;
    }
  }

  fprintf(stderr,
          "innerrx shadow: %d.%d n_llr=%u diff=%u (%.4f%%) signflip=%u magonly=%u maxabs=%d"
          " in-final-block=%u  offload_hash=%016llx native_hash=%016llx\n",
          frame, slot, n, ndiff, n ? 100.0 * (double)ndiff / (double)n : 0.0, nsign, nmag, maxabs,
          ntail, (unsigned long long)innerrx_shadow_hash(offl, n),
          (unsigned long long)innerrx_shadow_hash(nat, n));

  if (!ndiff)
    return;

  /* Per-symbol spread, with each symbol's tail geometry, so "every symbol's last
   * 12 REs" is distinguishable from "one symbol is wrong" at a glance. */
  fprintf(stderr, "innerrx shadow:   per-symbol diffs (sym: total/in-final-block, nre=REs):");
  for (int sym = start; sym < end; sym++)
    if (per_sym[sym])
      fprintf(stderr, " %d:%u/%u(nre=%u,tail=%u)", sym, per_sym[sym], tail_per_sym[sym],
              pv->ul_valid_re_per_slot[sym], pv->ul_valid_re_per_slot[sym] & 63u);
  fprintf(stderr, "\n");

  fprintf(stderr, "innerrx shadow:   first %u:", nfirst);
  for (unsigned k = 0; k < nfirst; k++) {
    const uint32_t i = first_idx[k];
    int sym = -1;
    uint32_t re = 0, bit = 0;
    for (int s = start; s < end; s++) {
      const uint32_t s0 = (uint32_t)pv->llr_offset[s] * nb_layer;
      const uint32_t len = (uint32_t)pv->ul_valid_re_per_slot[s] * bits_per_re;
      if (i >= s0 && i < s0 + len) {
        sym = s;
        re = (i - s0) / (uint32_t)bits_per_re;
        bit = (i - s0) % (uint32_t)bits_per_re;
        break;
      }
    }
    fprintf(stderr, " [sym%d re%u b%u: %d vs %d]", sym, re, bit, offl[i], nat[i]);
  }
  fprintf(stderr, "\n");
}

static int nr_innerrx_try_offload(PHY_VARS_gNB *gNB,
                                  NR_DL_FRAME_PARMS *frame_parms,
                                  const nfapi_nr_pusch_pdu_t *pdu,
                                  NR_gNB_PUSCH *pv,
                                  uint32_t nvar,
                                  int ant_port_start,
                                  int slot,
                                  int frame,
                                  const int16_t *scrambling_seq,
                                  int group_size)
{
  const int nb_layer = pdu->nrOfLayers;
  const int nb_rx = pdu->param_v4.numSpatialStreamIndices;
  const int qm = pdu->qam_mod_order;

  /* Only the ported configuration. Anything else falls through to native.
   * One-shot diagnostic: a silent decline is indistinguishable from a backend
   * that is not loaded at all, which costs far more debugging time than the
   * single line costs to print. */
  /* chest_time == 1 is REQUIRED, not merely preferred: the interface passes ONE
   * symbol's worth of chFext. With chest_time == 0 each symbol uses a different
   * DMRS symbol's estimates, the extraction below would overwrite the same
   * chFext slot per symbol, and the DSP would silently apply the last symbol's
   * channel to the whole slot. Refuse instead of computing a wrong answer;
   * supporting it means an [nsym] chFext, which stage 2 can add if needed. */
  /* Which (layer, qm) pairs actually have kernels, and they differ by layer:
   *   1 layer  -- all four orders. Per-layer MRC then the classic threshold
   *               demap, ported from the CPU single-layer path.
   *   2 layers -- 64/256QAM only. These are the reduced-complexity L-best
   *               detectors; 2-layer QPSK/16QAM are FULL ML on the CPU and have
   *               no Hexagon counterpart yet, so they must keep falling through
   *               to native. Do not collapse this into one qm test.
   */
  const bool have_kernel = (nb_layer == 1 && (qm == 2 || qm == 4 || qm == 6 || qm == 8))
                           || (nb_layer == 2 && (qm == 6 || qm == 8));

  /* ONE LAYER IS REFUSED ON PERFORMANCE, NOT CORRECTNESS.
   *
   * The 1-layer kernels are bit-exact against native (shadow mode, diff=0 at
   * qm 2 and 4), but at one layer the offload COSTS wall-clock time: there is
   * barely any work to move, and the round trip (~155 us at 4 Rx / 254 PRB: ~40 us
   * of signalling plus DSP-side invalidation of rxFext) exceeds the saving.
   * Measured, nr_ulsim, RX PUSCH wall time:
   *
   *     layers  alloc     native    offload    delta
   *     1       30 PRB     234 us    332 us    +98
   *     1       60 PRB     295 us    362 us    +66
   *     1      128 PRB     419 us    491 us    +72
   *     1      254 PRB     678 us    804 us   +126
   *     2       30 PRB     870 us    656 us    -214
   *     2      254 PRB    4981 us   1752 us  -3228
   *
   * There is no crossover at one layer -- it loses at every allocation size and
   * every modulation order -- and no small-allocation regime where two layers
   * loses. So the split is exactly by layer count.
   *
   * The deficit is STRUCTURAL, not a tuning problem -- limiting MCS or PRB does
   * not recover it. At 254 PRB / 4 Rx the DSP does the symbol work in 219 us
   * against the ARM's ~346 us, so it is only ~1.6x ahead; one layer is
   * memory-bound streaming with little arithmetic per byte, which is exactly the
   * regime where HVX does not pull away. Against that ~127 us saving sits ~155 us
   * of round trip, and even overlapping the invalidation entirely (worth ~79 us,
   * priced with OAI_INNERRX_NOINV) would leave it roughly at parity.
   *
   * What one layer DOES buy is ARM CYCLES: the offloaded path costs the core
   * ~86 us (extract + submit + copyout, the wait being a sleep) against ~346 us
   * native, so ~260 us per UL slot comes back for TX. That is a latency-for-CPU
   * trade, and it is only worth taking where the RX path has latency headroom.
   * On the live DU it did not -- which is what the DTX was.
   *
   * A live UE sits at 1-layer QPSK for most of an attach, so the widened gate put
   * every real UE on the slower path while every 2-layer phy-test benchmark
   * showed a large win. That is reason enough to refuse it.
   *
   * It is NOT established that this explains the live UL BLER. rx_func returns
   * immediately unless the slot is UL or MIXED, so L1_rx_thread does real work in
   * 2 of 5 DDDSU slots and has the whole 2.5 ms period for roughly 1 ms of work.
   * ~126 us into ~1.5 ms of headroom cannot be a blockage, and the DTX-heavy log
   * once cited here was from an OAI_L1_RX_DEFER run, not from this path. Refuse
   * one layer because it costs more than it saves; do not claim it as the cure
   * for anything else until a run says so.
   *
   * OAI_INNERRX_1LAYER=1 forces it back on for A/B measurement. */
  static int allow_1layer = -1;
  if (allow_1layer < 0) {
    const char *e = getenv("OAI_INNERRX_1LAYER");
    allow_1layer = (e && e[0] && e[0] != '0') ? 1 : 0;
  }
  const bool ok_layer_qm = have_kernel && (nb_layer == 2 || allow_1layer);
  /* Intra-slot frequency hopping moves the allocation to a different set of PRBs
   * part-way through the slot. The backend is handed one contiguous rb_start/
   * rb_size and computes every symbol against it, so a hopped PDU would have its
   * second hop demodulated from the wrong subcarriers -- plausible-looking LLRs
   * that decode to nothing. Msg3 is the common case, which is why this only
   * showed up against a real UE: the phy simulators never hop, and the offload
   * was bit-exact there on the very same geometry (8 RB, start symbol 10,
   * length 3, QPSK, 1 layer). Refuse and let the native path take it. */
  const bool ok_cfg = group_size == 1 && ok_layer_qm
                      && !(pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS)
                      && pdu->transform_precoding != transformPrecoder_enabled
                      && pdu->frequency_hopping == 0
                      && gNB->chest_time == 1;
  static bool cfg_logged = false;
  if (!cfg_logged) {
    cfg_logged = true;
    LOG_W(PHY,
          "inner RX offload: %s (group_size=%d nb_layer=%d nb_rx=%d qm=%d ptrs=%d "
          "transform_precoding=%d freq_hopping=%d chest_time=%d)\n",
          ok_cfg ? "config accepted" : "config REFUSED, using native", group_size, nb_layer, nb_rx,
          qm, (pdu->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS) ? 1 : 0, pdu->transform_precoding,
          pdu->frequency_hopping, gNB->chest_time);
  }
  if (!ok_cfg)
    return -1;

  const int end_symbol = pdu->start_symbol_index + pdu->nr_of_symbols;
  const uint32_t bl = ceil_mod(pdu->rb_size * NR_NB_SC_PER_RB, 16);

  /* Per-symbol data-RE counts are NOT uniform (DMRS symbols carry fewer), so the
   * backend gets them explicitly along with each symbol's LLR offset.
   *
   * These must be COMPUTED here, not read from pv: the native dispatch below is
   * what normally fills ul_valid_re_per_slot[]/llr_offset[], so at this point
   * they are zero on the first slot and stale afterwards. Reading them made the
   * gate silently decline every slot (all counts zero => nothing to extract).
   * Same recurrence as the native path, and we write it back so the offloaded
   * branch's total_res and the scope copy see the same values. */
  uint16_t re_per_sym[14] = {0};
  uint32_t llr_off[14] = {0};
  uint16_t maxlen = 0;
  int nsym = 0;
  for (int sym = pdu->start_symbol_index; sym < end_symbol; sym++, nsym++) {
    const uint16_t n = get_nb_re_pusch(frame_parms, pdu, sym);
    pv->ul_valid_re_per_slot[sym] = n;
    pv->llr_offset[sym] = (sym == pdu->start_symbol_index)
                              ? 0
                              : pv->llr_offset[sym - 1] + pv->ul_valid_re_per_slot[sym - 1] * qm;
    re_per_sym[nsym] = n;
    llr_off[nsym] = (uint32_t)pv->llr_offset[sym] * nb_layer;
    if (n > maxlen)
      maxlen = n;
  }

  nr_innerrx_geom_t geom = {.length = maxlen,
                            .buffer_length = (uint16_t)bl,
                            .nb_rx_ant = (uint8_t)nb_rx,
                            .nb_layer = (uint8_t)nb_layer,
                            .qam_mod_order = (uint8_t)qm,
                            .nsym = (uint8_t)nsym};
  nr_innerrx_bufs_t bufs;
  if (!nr_innerrx_itf.buffers || nr_innerrx_itf.buffers(&geom, &bufs) != 0) {
    static bool buf_logged = false;
    if (!buf_logged) {
      buf_logged = true;
      LOG_W(PHY,
            "inner RX offload: backend refused geometry (len=%d bl=%d rx=%d lay=%d qm=%d nsym=%d),"
            " using native\n",
            geom.length, geom.buffer_length, geom.nb_rx_ant, geom.nb_layer, geom.qam_mod_order,
            geom.nsym);
    }
    return -1;
  }

  struct timespec ta, tb, tc, td;
  /* CLOCK_MONOTONIC gives the wall span; the thread clock gives what the ARM
   * actually burns. They differ by an order of magnitude here, because the wait
   * below blocks -- which is exactly what "PUSCH inner-receiver" alone hides. */
  struct timespec ca, cd;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ca);
  clock_gettime(CLOCK_MONOTONIC, &ta);

  /* extract into the backend's buffers */
  const int soffset = (slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * frame_parms->ofdm_symbol_size;
  int chest_done = 0;
  int si = 0;
  uint16_t dmrs_sym_mask = 0;
  for (int sym = pdu->start_symbol_index; sym < end_symbol; sym++, si++) {
    if (re_per_sym[si] == 0)
      continue;
    const int dmrs_flag = (pdu->ul_dmrs_symb_pos >> sym) & 0x01;
    int dmrs_symbol;
    if (gNB->chest_time == 0)
      dmrs_symbol = dmrs_flag ? sym : get_valid_dmrs_idx_for_channel_est(pdu->ul_dmrs_symb_pos, sym);
    else
      dmrs_symbol = get_next_dmrs_symbol_in_slot(pdu->ul_dmrs_symb_pos, pdu->start_symbol_index, end_symbol);

    /* Two chFext layouts, selected per symbol. A DMRS symbol carries data on a
     * SUBSET of the subcarriers -- 6 of 12 per PRB for config type 1 with one CDM
     * group -- and on DIFFERENT subcarriers, so nr_ulsch_extract_rbs() packs a
     * different vector for it, not a prefix of a data symbol's. Writing both
     * layouts to one destination therefore does not merely waste work as the
     * previous comment here claimed: whichever symbol ran last won, the DSP
     * decoded the DMRS symbol against a data symbol's subcarriers, and ~48% of
     * that symbol's LLRs came out wrong -- 9,513 of the slot's 9,534 LLR
     * differences against the native path, and every one of its 521 sign errors.
     * Sign errors are the expensive kind: they are large-magnitude and confident,
     * and HARQ accumulates them into `d`, so no retransmission could recover.
     *
     * Within one layout the estimate really is slot-invariant when
     * chest_time == 1, which is what keeps the DSP's hoist valid. */
    const unsigned chf_layout = dmrs_flag ? NR_INNERRX_CHF_DMRS : NR_INNERRX_CHF_DATA;
    dmrs_sym_mask |= dmrs_flag ? (uint16_t)(1u << si) : 0u;
    for (int aarx = 0; aarx < nb_rx; aarx++) {
      for (int aatx = 0; aatx < nb_layer; aatx++) {
        c16_t *rxdst = bufs.rxFext + ((size_t)si * nb_rx + aarx) * bl;
        c16_t *chdst = bufs.chFext
                       + ((size_t)chf_layout * nb_layer * nb_rx + (size_t)aatx * nb_rx + aarx) * bl;
        nr_ulsch_extract_rbs(gNB->common_vars.rxdataF[ant_port_start + aarx],
                             (c16_t *)pv->ul_ch_estimates[aatx * nb_rx + aarx],
                             rxdst,
                             chdst,
                             soffset + (sym * frame_parms->ofdm_symbol_size),
                             dmrs_symbol * frame_parms->ofdm_symbol_size,
                             dmrs_flag,
                             pdu,
                             frame_parms);
      }
    }
    chest_done = 1;
  }
  if (!chest_done) {
    static bool nore_logged = false;
    if (!nore_logged) {
      nore_logged = true;
      LOG_W(PHY, "inner RX offload: no valid REs in the slot, using native\n");
    }
    return -1;
  }

  clock_gettime(CLOCK_MONOTONIC, &tb);

  const uint32_t n_llr = llr_off[nsym - 1] + (uint32_t)re_per_sym[nsym - 1] * nb_layer * qm;

  /* Fill the scramble buffer ONCE, not every slot.
   *
   * nr_codeword_unscrambling_init() derives the sequence from
   * (rnti, q, data_scrambling_id) and a length -- no slot, no frame (38.211
   * 6.3.1.1) -- and the underlying gold sequence is already cached by
   * gold_cache(). So for a stable UE the bytes never change, and copying them
   * again each slot was ~904 kB memcpy plus a ~904 kB cache flush per slot at
   * 273 PRB / MCS 20, for nothing.
   *
   * The tag is c_init exactly as gold_cache keys it, so a different UE or
   * scrambling identity refills. A longer slot refills too; a shorter one does
   * not need to, because the sequence for length G is the PREFIX of the same
   * PRBS -- the buffer already holds a valid superset. */
  static uint64_t scr_tag = 0;
  static uint32_t scr_len = 0;
  uint8_t scr_refilled = 0;
  const uint64_t tag = ((uint64_t)pdu->rnti << 15) + (0ull << 14) + (uint64_t)pdu->data_scrambling_id;
  if (scrambling_seq && (tag != scr_tag || n_llr > scr_len)) {
    memcpy(bufs.scramble, scrambling_seq, n_llr * sizeof(int16_t));
    scr_tag = tag;
    scr_len = n_llr;
    scr_refilled = 1;
  }

  nr_innerrx_slot_t req = {.geom = geom,
                           .bufs = bufs,
                           .re_per_sym = re_per_sym,
                           .llr_off_per_sym = llr_off,
                           .has_scramble = scrambling_seq ? 1 : 0,
                           .scramble_tag = tag,
                           .scramble_refilled = scr_refilled,
                           .chest_time = (uint8_t)gNB->chest_time,
                           .dmrs_sym_mask = dmrs_sym_mask,
                           .log2_maxh = (int8_t)pv->log2_maxh,
                           .lbest_pattern = (qm == 8) ? 1 : 0,
                           .nvar = nvar,
                           .frame_slot = ((uint32_t)frame << 8) | (uint32_t)slot};
  nr_innerrx_stats_t st = {0};
  if (nr_innerrx_itf.slot(&req, &st) != 0) {
    /* LATCH IT OFF. A failing backend can cost a full timeout per slot (the
     * bounded wait is 2 s), so retrying every slot would be far worse than the
     * native path it is meant to accelerate. One failure is enough: drop to
     * native for the rest of the run and say so once. */
    LOG_W(PHY, "inner RX offload: backend slot call failed -- disabling the offload,"
               " native path for the rest of this run\n");
    nr_innerrx_itf.slot = NULL;
    return -1;
  }
  static bool ok_logged = false;
  if (!ok_logged) {
    ok_logged = true;
    LOG_W(PHY,
          "inner RX offload ACTIVE: backend v%u, %u LLRs, phases inv=%u mrc=%u llr=%u"
          " scatter=%u descr=%u copyout=%u us\n",
          st.backend_version, n_llr, st.phase_us[0], st.phase_us[1], st.phase_us[2],
          st.phase_us[3], st.phase_us[4], st.phase_us[5]);
  }

  clock_gettime(CLOCK_MONOTONIC, &tc);
  memcpy(nr_pusch_llr_buf(pv, slot), bufs.llr, n_llr * sizeof(int16_t));
  clock_gettime(CLOCK_MONOTONIC, &td);
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cd);

  {
#define IRX_US(a, b) \
  ((unsigned)((uint64_t)((b).tv_sec - (a).tv_sec) * 1000000u + ((b).tv_nsec - (a).tv_nsec) / 1000))
#define IRX_USF(a, b) \
  (((double)((b).tv_sec - (a).tv_sec) * 1000000.0) + ((double)((b).tv_nsec - (a).tv_nsec) / 1000.0))
    /* Running breakdown, printed under "PUSCH inner-receiver" in nrL1_stats.log.
     * The one-shot LOG_W below is the first call only -- it is dominated by
     * FastRPC bring-up and is not representative of steady state. */
    add_meas_us(&gNB->rx_pusch_offl_cpu, IRX_USF(ca, cd));
    add_meas_us(&gNB->rx_pusch_offl_extract, IRX_USF(ta, tb));
    add_meas_us(&gNB->rx_pusch_offl_wait, IRX_USF(tb, tc));
    add_meas_us(&gNB->rx_pusch_offl_copyout, IRX_USF(tc, td));
    add_meas_us(&gNB->rx_pusch_offl_dsp,
                (double)(st.phase_us[0] + st.phase_us[1] + st.phase_us[2] + st.phase_us[3]
                         + st.phase_us[4] + st.phase_us[5]));
    /* First few slots, not just the first: one sample cannot show slot-to-slot
     * variance, and the first call has historically been the unrepresentative
     * one. Submit and wait are reported apart -- submit is ARM-side cache
     * maintenance that scales with the allocation, wait is the DSP plus its wake
     * latency, and lumping them hides which one to attack. */
    static int t_logged = 0;
    if (t_logged < 8) {
      t_logged++;
      LOG_W(PHY,
            "inner RX offload ARM side: extract=%u submit=%u wait=%u copyout=%u us"
            " | DSP wall=%u us, round trip=%d us (compute sum %u us over its workers)\n",
            IRX_US(ta, tb), st.submit_us, st.wait_us, IRX_US(tc, td), st.dsp_wall_us,
            (int)st.wait_us - (int)st.dsp_wall_us,
            st.phase_us[0] + st.phase_us[1] + st.phase_us[2] + st.phase_us[3] + st.phase_us[4]
                + st.phase_us[5]);
    }
#undef IRX_US
#undef IRX_USF
  }
  return 0;
}

int nr_rx_pusch_group_tp(PHY_VARS_gNB *gNB,
                         NR_gNB_PUSCH **pusch_vars_group,
                         const nfapi_nr_pusch_pdu_t **rel15_ul_group,
                         uint32_t **ret_unav_res_group,
                         uint8_t group_size,
                         uint32_t frame,
                         uint8_t slot)
{
  // This is a reference pdu since all the UEs in the group have same resource related parameters.
  const nfapi_nr_pusch_pdu_t *rel15_ul_ref = rel15_ul_group[0];
  NR_DL_FRAME_PARMS *frame_parms = &gNB->frame_parms;
  const nfapi_nr_spatial_stream_index_t *p = &rel15_ul_ref->param_v4;
  uint16_t ant_port_start = get_first_ant_idx(gNB->enable_analog_das,
                                              frame_parms->nb_antennas_tx / gNB->common_vars.num_beams_period,
                                              rel15_ul_ref->beamforming.prgs_list[0].dig_bf_interface_list[0].beam_idx,
                                              p->numSpatialStreamIndices > 0 ? p->spatialStreamIndices[0] : 0);

  uint32_t bwp_start_subcarrier =
      ((rel15_ul_ref->rb_start + rel15_ul_ref->bwp_start) * NR_NB_SC_PER_RB + frame_parms->first_carrier_offset)
      % frame_parms->ofdm_symbol_size;
  LOG_D(PHY,
        "pusch %d.%d : bwp_start_subcarrier %d, rb_start %d, first_carrier_offset %d\n",
        frame,
        slot,
        bwp_start_subcarrier,
        rel15_ul_ref->rb_start,
        frame_parms->first_carrier_offset);
  LOG_D(PHY, "pusch %d.%d : ul_dmrs_symb_pos %x\n", frame, slot, rel15_ul_ref->ul_dmrs_symb_pos);

  // Memories to store data for data recording
  int buffer_length_slot = rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * NR_SYMBOLS_PER_SLOT;
  // data recording application supports only a single layer.
  // nb_rx_ant (= frame_parms->nb_antennas_rx) is limited to 1 for data recording application.
  // int nb_layer (= rel15_ul->nrOfLayers) is limited to 1 for data recording application.

  // Initialize memory for DMRS signals
  c16_t pusch_dmrs_slot_mem[1 * buffer_length_slot] __attribute__((aligned(64)));
  // Initialize memory for channel estimates based on DMRS positions
  c16_t pusch_ch_est_dmrs_pos_slot_mem[buffer_length_slot * 1 * 1] __attribute__((aligned(64)));
  // memory to store slot grid with channel coefficients based on DMRS positions after interpolation
  c16_t pusch_ch_est_dmrs_interpl_slot_mem[buffer_length_slot * 1 * 1] __attribute__((aligned(64)));
  // memory to store extracted data including PUSCH + DMRS
  c16_t rxFext_slot_mem[1 * buffer_length_slot] __attribute__((aligned(64)));

#if T_TRACER
  // Initialize memory for DMRS signals
  if (T_ACTIVE(T_GNB_PHY_UL_FD_DMRS))
    memset(pusch_dmrs_slot_mem, 0, sizeof(c16_t) * 1 * buffer_length_slot);

  // Initialize memory for channel estimates based on DMRS positions
  if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_POS))
    memset(pusch_ch_est_dmrs_pos_slot_mem, 0, sizeof(c16_t) * buffer_length_slot * 1 * 1);

  // memory to store slot grid with channel coefficients based on DMRS positions after interpolation
  if (T_ACTIVE(T_GNB_PHY_UL_FD_CHAN_EST_DMRS_INTERPL))
    memset(pusch_ch_est_dmrs_interpl_slot_mem, 0, sizeof(c16_t) * buffer_length_slot * 1 * 1);

  // memory to store extracted data including PUSCH + DMRS
  if (T_ACTIVE(T_GNB_PHY_UL_FD_PUSCH_IQ))
    memset(rxFext_slot_mem, 0, sizeof(c16_t) * buffer_length_slot * 1 * 1);
#endif

  // Create a virtual multi layer pdu by accumulating the layers over UEs in the group and storing dmrs ports for joint processing
  uint32_t combined_dmrs_ports = 0;
  int total_layers = 0;
  int layer_offset[group_size];
  for (int u = 0; u < group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rel15_ul_group[u];
    combined_dmrs_ports |= p->dmrs_ports;
    layer_offset[u] = total_layers;
    total_layers += rel15_ul_group[u]->nrOfLayers;
  }
  AssertFatal(total_layers <= NR_MAX_NB_LAYERS,
              "MU-MIMO group total_layers=%d > NR_MAX_NB_LAYERS=%d\n",
              total_layers,
              NR_MAX_NB_LAYERS);

  nfapi_nr_pusch_pdu_t joint_pdu = *rel15_ul_ref;
  joint_pdu.nrOfLayers = total_layers;
  joint_pdu.dmrs_ports = combined_dmrs_ports;

  NR_gNB_PUSCH *joint_pv = pusch_vars_group[0];
  LOG_D(PHY,
        "%4u.%u MU-MIMO joint RX: %d UEs, %d total layers, rb_start=%u rb_size=%u qam=%u\n",
        frame,
        slot,
        group_size,
        total_layers,
        rel15_ul_ref->rb_start,
        rel15_ul_ref->rb_size,
        rel15_ul_ref->qam_mod_order);

  //----------------------------------------------------------
  //------------------- Channel estimation -------------------
  //----------------------------------------------------------
  start_meas(&gNB->ulsch_channel_estimation_stats);
  int max_ch = 0;
  uint32_t nvar = 0;
  int end_symbol = rel15_ul_ref->start_symbol_index + rel15_ul_ref->nr_of_symbols;
  uint8_t dmrs_symb_idx = 0;
  for (uint8_t symbol = rel15_ul_ref->start_symbol_index; symbol < end_symbol; symbol++) {
    uint8_t dmrs_symbol_flag = (rel15_ul_ref->ul_dmrs_symb_pos >> symbol) & 0x01;
    LOG_D(PHY, "symbol %d, dmrs_symbol_flag :%d\n", symbol, dmrs_symbol_flag);
    if (dmrs_symbol_flag == 1) {
      for (int u = 0; u < group_size; u++) {
        const nfapi_nr_pusch_pdu_t *p = rel15_ul_group[u];
        for (int nl = 0; nl < p->nrOfLayers; nl++) {
          int global_layer = layer_offset[u] + nl;
          uint32_t nvar_tmp = 0;
          nr_pusch_channel_estimation(gNB,
                                      slot,
                                      global_layer,
                                      get_dmrs_port(nl, p->dmrs_ports),
                                      dmrs_symb_idx,
                                      symbol,
                                      joint_pv,
                                      ant_port_start,
                                      bwp_start_subcarrier,
                                      &joint_pdu,
                                      &max_ch,
                                      &nvar_tmp,
                                      pusch_dmrs_slot_mem,
                                      pusch_ch_est_dmrs_pos_slot_mem);
          nvar += nvar_tmp;
        }
      }
      dmrs_symb_idx++;
    }
  }

  if (dmrs_symb_idx > 0)
    nvar /= (dmrs_symb_idx * total_layers);

  // averaging time domain channel estimates
  // Change to joint processing
  const uint8_t num_sp_streams = rel15_ul_ref->param_v4.numSpatialStreamIndices;
  if (gNB->chest_time == 1)
    nr_chest_time_domain_avg(frame_parms,
                             joint_pv->ul_ch_estimates,
                             rel15_ul_ref->nr_of_symbols,
                             rel15_ul_ref->start_symbol_index,
                             rel15_ul_ref->ul_dmrs_symb_pos, // change needed ?
                             rel15_ul_ref->rb_size,
                             total_layers,
                             num_sp_streams);

  // ULSCH signal and noise power measurements
  // This is same for all the UEs in the group
  allocCast2D(n0_subband_power,
              unsigned int,
              gNB->measurements.n0_subband_power,
              frame_parms->nb_antennas_rx,
              frame_parms->N_RB_UL,
              false);

  int start_sc = (rel15_ul_ref->bwp_start + rel15_ul_ref->rb_start) * NR_NB_SC_PER_RB;
  int middle_sc = frame_parms->ofdm_symbol_size - frame_parms->first_carrier_offset;
  int end_sc = (start_sc + rel15_ul_ref->rb_size * NR_NB_SC_PER_RB - 1) % frame_parms->ofdm_symbol_size;
  for (int aa_pusch = 0; aa_pusch < num_sp_streams; aa_pusch++) {
    const int aarx = ant_port_start + aa_pusch;
    DevAssert(aarx < sizeofArray(joint_pv->ulsch_power));
    joint_pv->ulsch_power[aa_pusch] = 0;
    joint_pv->ulsch_noise_power[aa_pusch] = 0;
    int64_t symb_energy = 0;

    for (uint8_t symbol = rel15_ul_ref->start_symbol_index; symbol < end_symbol; symbol++) {
      int offset0 = ((slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot + symbol) * frame_parms->ofdm_symbol_size;
      int offset = offset0 + (frame_parms->first_carrier_offset + start_sc) % frame_parms->ofdm_symbol_size;
      c16_t *ul_ch = &gNB->common_vars.rxdataF[aarx][offset];
      if (end_sc < start_sc) {
        int64_t symb_energy_aux = signal_energy_nodc(ul_ch, middle_sc - start_sc) * (middle_sc - start_sc);
        ul_ch = &gNB->common_vars.rxdataF[aarx][offset0];
        symb_energy_aux += (signal_energy_nodc(ul_ch, end_sc + 1) * (end_sc + 1));
        symb_energy += symb_energy_aux / (rel15_ul_ref->rb_size * NR_NB_SC_PER_RB);
      } else {
        symb_energy += signal_energy_nodc(ul_ch, rel15_ul_ref->rb_size * NR_NB_SC_PER_RB);
      }
    }
    joint_pv->ulsch_power[aa_pusch] += (symb_energy / rel15_ul_ref->nr_of_symbols);

    joint_pv->ulsch_noise_power[aa_pusch] +=
        average_u32(&n0_subband_power[aarx][rel15_ul_ref->bwp_start + rel15_ul_ref->rb_start], rel15_ul_ref->rb_size);

    LOG_D(NR_PHY,
          "aa %d, bwp_start%d, rb_start %d, rb_size %d: ulsch_power %d, ulsch_noise_power %d\n",
          aarx,
          rel15_ul_ref->bwp_start,
          rel15_ul_ref->rb_start,
          rel15_ul_ref->rb_size,
          joint_pv->ulsch_power[aa_pusch],
          joint_pv->ulsch_noise_power[aa_pusch]);
  }
  stop_meas(&gNB->ulsch_channel_estimation_stats);

  start_meas(&gNB->rx_pusch_init_stats);

  // Calculate number of unavailable resources due to PTRS
  // This is assumed to be same for all the UEs (same PTRS configuration for all UEs)
  uint32_t unav_res = 0;
  if (rel15_ul_ref->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS) {
    uint16_t ptrsSymbPos = 0;
    set_ptrs_symb_idx(&ptrsSymbPos,
                      rel15_ul_ref->nr_of_symbols,
                      rel15_ul_ref->start_symbol_index,
                      1 << rel15_ul_ref->pusch_ptrs.ptrs_time_density,
                      rel15_ul_ref->ul_dmrs_symb_pos);
    int ptrsSymbPerSlot = get_ptrs_symbols_in_slot(ptrsSymbPos, rel15_ul_ref->start_symbol_index, rel15_ul_ref->nr_of_symbols);
    int n_ptrs =
        (rel15_ul_ref->rb_size + rel15_ul_ref->pusch_ptrs.ptrs_freq_density - 1) / rel15_ul_ref->pusch_ptrs.ptrs_freq_density;
    unav_res = n_ptrs * ptrsSymbPerSlot;
  }

  // Scrambling initialization
  int number_dmrs_symbols =
      count_bits64_with_mask(rel15_ul_ref->ul_dmrs_symb_pos, rel15_ul_ref->start_symbol_index, rel15_ul_ref->nr_of_symbols);
  int factor = rel15_ul_ref->dmrs_config_type == pusch_dmrs_type1 ? 6 : 4;
  int nb_re_dmrs = factor * rel15_ul_ref->num_dmrs_cdm_grps_no_data;

  int max_G = 0;
  for (int u = 0; u < group_size; u++) {
    const nfapi_nr_pusch_pdu_t *p = rel15_ul_group[u];
    int G_u = nr_get_G(p->rb_size, p->nr_of_symbols, nb_re_dmrs, number_dmrs_symbols, unav_res, p->qam_mod_order, p->nrOfLayers);
    if (G_u > max_G)
      max_G = G_u;
  }

  const uint64_t num_scrambling_bytes = group_size * (max_G + 96) * sizeof(int16_t);
  AssertFatal(num_scrambling_bytes <= NR_MAX_PUSCH_SCRAMBLING_STACK_BYTES,
              "scrambling_sequences stack buffer %" PRIu64 " bytes exceeds %d MB limit : group_size %d, max_G %d\n",
              num_scrambling_bytes,
              NR_MAX_PUSCH_SCRAMBLING_STACK_BYTES >> 20,
              group_size,
              max_G);

  int16_t scrambling_sequences[group_size][max_G + 96] __attribute__((aligned(32)));
  int16_t *scrambling_sequences_arr[group_size];

  for (int u = 0; u < group_size; u++) {
    scrambling_sequences_arr[u] = scrambling_sequences[u];
    const nfapi_nr_pusch_pdu_t *p = rel15_ul_group[u];
    int G_u = nr_get_G(p->rb_size, p->nr_of_symbols, nb_re_dmrs, number_dmrs_symbols, unav_res, p->qam_mod_order, p->nrOfLayers);
    nr_codeword_unscrambling_init(scrambling_sequences_arr[u], G_u, 0, p->data_scrambling_id, p->rnti);
  }

  // Computation of channel levels
  int nb_re_pusch = 0, meas_symbol = -1;
  for (meas_symbol = rel15_ul_ref->start_symbol_index; meas_symbol < end_symbol; meas_symbol++)
    if ((nb_re_pusch = get_nb_re_pusch(frame_parms, &joint_pdu, meas_symbol)) > 0)
      break;

  AssertFatal(nb_re_pusch > 0 && meas_symbol >= 0,
              "nb_re_pusch %d cannot be 0 or meas_symbol %d cannot be negative here\n",
              nb_re_pusch,
              meas_symbol);

  // extract the first dmrs for the channel level computation
  // extract the data in the OFDM frame, to the start of the array
  int soffset = (slot % RU_RX_SLOT_DEPTH) * frame_parms->symbols_per_slot * frame_parms->ofdm_symbol_size;

  nb_re_pusch = ceil_mod(nb_re_pusch, 16);
  int dmrs_symbol;
  if (gNB->chest_time == 0)
    dmrs_symbol = get_valid_dmrs_idx_for_channel_est(rel15_ul_ref->ul_dmrs_symb_pos, meas_symbol);
  else // average of channel estimates stored in first symbol
    dmrs_symbol = get_next_dmrs_symbol_in_slot(rel15_ul_ref->ul_dmrs_symb_pos, rel15_ul_ref->start_symbol_index, end_symbol);
  int size_est = nb_re_pusch * frame_parms->symbols_per_slot;
  __attribute__((aligned(32))) int ul_ch_estimates_ext[total_layers * num_sp_streams][size_est];
  memset(ul_ch_estimates_ext, 0, sizeof(ul_ch_estimates_ext));
  int buffer_length = rel15_ul_ref->rb_size * NR_NB_SC_PER_RB;
  c16_t temp_rxFext[num_sp_streams][buffer_length] __attribute__((aligned(32)));
  for (int aarx = 0; aarx < num_sp_streams; aarx++)
    for (int nl = 0; nl < total_layers; nl++) {
      start_meas(&gNB->pusch_extraction_stats);
      nr_ulsch_extract_rbs(gNB->common_vars.rxdataF[ant_port_start + aarx],
                           (c16_t *)joint_pv->ul_ch_estimates[nl * num_sp_streams + aarx],
                           temp_rxFext[aarx],
                           (c16_t *)&ul_ch_estimates_ext[nl * num_sp_streams + aarx][meas_symbol * nb_re_pusch],
                           soffset + meas_symbol * frame_parms->ofdm_symbol_size,
                           dmrs_symbol * frame_parms->ofdm_symbol_size,
                           (rel15_ul_ref->ul_dmrs_symb_pos >> meas_symbol) & 0x01,
                           &joint_pdu,
                           frame_parms);
      stop_meas(&gNB->pusch_extraction_stats);
    }

  uint8_t shift_ch_ext = total_layers > 1 ? log2_approx(max_ch >> 11) : 0;

  //----------------------------------------------------------
  //--------------------- Channel Scaling --------------------
  //----------------------------------------------------------
  nr_scale_channel(size_est, ul_ch_estimates_ext, meas_symbol, nb_re_pusch, total_layers, num_sp_streams, shift_ch_ext);

  int avg[num_sp_streams * total_layers];
  nr_channel_level(meas_symbol, size_est, (c16_t(*)[size_est])ul_ch_estimates_ext, num_sp_streams, total_layers, avg, nb_re_pusch);

  int avgs = 0;
  for (int nl = 0; nl < total_layers; nl++)
    for (int aarx = 0; aarx < num_sp_streams; aarx++)
      avgs = cmax(avgs, avg[nl * num_sp_streams + aarx]);

  if (total_layers == 2 && rel15_ul_ref->qam_mod_order > 6) {
    // 256QAM 2-layer: the full-ML detector wants a cooler LLR scale (-2) than the
    // linear MMSE receiver (-3); -3 saturates the ML metric and loses ~1 dB, while
    // -2 recovers the full ML gain over MMSE (verified on TDL-A). Selected by OAI_LBEST.
    static int ml256 = -1;
    if (ml256 < 0) { const char *e = getenv("OAI_LBEST"); ml256 = e ? atoi(e) : 0; }
    // ML (ml256): same mod-order correction + antenna term as the qam<=6 2-layer branch below
    // (nr_ml_llr_maxh_off(8) + log2_approx(num_sp_streams>>1)); at nb=4 that is -3+1 = -2, matching
    // the prior fixed -2, but it now tracks the antenna count and matches the UE. MMSE (!ml256) -3.
    joint_pv->log2_maxh = (log2_approx(avgs) >> 1)
        + (ml256 ? nr_ml_llr_maxh_off(rel15_ul_ref->qam_mod_order) + log2_approx(num_sp_streams >> 1) : -3);
  } else if (total_layers == 2)
    // 2-layer QPSK/16QAM/64QAM near-ML: mod-order-dependent LLR-hotness offset (a uniform -2 tuned
    // for 256QAM over-heats the lower orders and loses the ML gain). Same table as the UE.
    joint_pv->log2_maxh =
        (log2_approx(avgs) >> 1) + nr_ml_llr_maxh_off(rel15_ul_ref->qam_mod_order) + log2_approx(num_sp_streams >> 1);
  else
    joint_pv->log2_maxh = (log2_approx(avgs) >> 1) + 1 + log2_approx(num_sp_streams >> 1);

  if (joint_pv->log2_maxh < 0)
    joint_pv->log2_maxh = 0;

  stop_meas(&gNB->rx_pusch_init_stats);

  start_meas(&gNB->rx_pusch_symbol_processing_stats);

  /* A loaded inner-RX backend takes the whole slot at once; the slot-invariant
   * hoist it relies on only exists at slot scope. A non-zero return means we run
   * the native path below, so a backend refusing an unsupported configuration
   * degrades rather than fails. */
  /* Backend selection normally happened in phy_init_nr_gNB(); this is only a
   * safety net for callers that never run it. Idempotent, so it is a predictable
   * branch here rather than the multi-millisecond FastRPC bring-up it used to be
   * -- which landed on whichever slot carried the first PUSCH, i.e. Msg3. */
  nr_innerrx_init_once();

  /* used by the scope copy after the gate, so it must outlive it */
  int total_res = 0;
  bool offloaded = nr_innerrx_itf.slot
                   && nr_innerrx_try_offload(gNB, frame_parms, &joint_pdu, joint_pv, nvar,
                                             ant_port_start, slot, frame,
                                             group_size == 1 ? scrambling_sequences_arr[0] : NULL,
                                             group_size)
                          == 0;

  /* OAI_INNERRX_SHADOW=1: keep the offload's codeword, then let the native path
   * run and overwrite it, and diff the two. Clearing `offloaded` is what makes
   * the native path run; the native result is the one that goes downstream. */
  int16_t *shadow_llr = NULL;
  uint32_t shadow_n = 0;
  if (offloaded && innerrx_shadow_mode() > 0) {
    uint32_t re = 0;
    for (uint8_t sym = rel15_ul_ref->start_symbol_index; sym < end_symbol; sym++)
      re += joint_pv->ul_valid_re_per_slot[sym];
    shadow_n = re * rel15_ul_ref->nrOfLayers * rel15_ul_ref->qam_mod_order;

    if (innerrx_shadow_mode() == 2) {
      /* Hash only -- do not disturb the run. Per symbol as well as whole-slot:
       * comparing two same-seed runs then shows WHICH symbols diverge, which is
       * what separates "one symbol reads stale state" from "the whole slot
       * shifts". */
      fprintf(stderr, "innerrx hash: %d.%d n_llr=%u offload_hash=%016llx  per-sym:", frame, slot,
              shadow_n, (unsigned long long)innerrx_shadow_hash(joint_pv->llr, shadow_n));
      for (uint8_t sym = rel15_ul_ref->start_symbol_index; sym < end_symbol; sym++) {
        const uint32_t s0 = (uint32_t)joint_pv->llr_offset[sym] * rel15_ul_ref->nrOfLayers;
        const uint32_t len = (uint32_t)joint_pv->ul_valid_re_per_slot[sym]
                             * rel15_ul_ref->nrOfLayers * rel15_ul_ref->qam_mod_order;
        if (!len)
          continue;
        fprintf(stderr, " %d:%08x", sym,
                (unsigned)(innerrx_shadow_hash(joint_pv->llr + s0, len) & 0xffffffffu));
      }
      fprintf(stderr, "\n");
    } else {
      shadow_llr = malloc(shadow_n * sizeof(int16_t));
      if (shadow_llr) {
        memcpy(shadow_llr, joint_pv->llr, shadow_n * sizeof(int16_t));
        offloaded = false;
      } else {
        LOG_W(PHY, "inner RX shadow: malloc of %u LLRs failed, skipping the diff\n", shadow_n);
      }
    }
  }

  if (offloaded) {
    for (uint8_t sym = rel15_ul_ref->start_symbol_index; sym < end_symbol; sym++)
      total_res += joint_pv->ul_valid_re_per_slot[sym];
  }

  if (!offloaded) {
  int numSymbols = gNB->num_pusch_symbols_per_thread;
  int const loop_iter = CEILIDIV(rel15_ul_ref->nr_of_symbols, numSymbols);
  puschSymbolProc_t arr[loop_iter];
  task_ans_t ans;
  init_task_ans(&ans, loop_iter);

  int sz_arr = 0;
  for (uint8_t task_index = 0; task_index < loop_iter; task_index++) {
    int symbol = task_index * numSymbols + rel15_ul_ref->start_symbol_index;
    int res_per_task = 0;
    for (int s = 0; s < numSymbols && s + symbol < end_symbol; s++) {
      int curr_sym = symbol + s;
      joint_pv->ul_valid_re_per_slot[curr_sym] = get_nb_re_pusch(frame_parms, &joint_pdu, curr_sym);
      if (curr_sym == rel15_ul_ref->start_symbol_index) {
        joint_pv->llr_offset[curr_sym] = 0;
      } else {
        int prev_sym = curr_sym - 1;
        int prev_offset = joint_pv->llr_offset[prev_sym];
        int prev_re = joint_pv->ul_valid_re_per_slot[prev_sym];
        int mod_order = rel15_ul_ref->qam_mod_order;
        joint_pv->llr_offset[curr_sym] = prev_offset + (prev_re * mod_order);
      }
      res_per_task += joint_pv->ul_valid_re_per_slot[curr_sym];
    }
    total_res += res_per_task;
    if (res_per_task > 0) {
      puschSymbolProc_t *rdata = &arr[sz_arr];
      rdata->ans = &ans;
      ++sz_arr;

      rdata->gNB = gNB;
      rdata->frame_parms = frame_parms;
      rdata->rel15_ul = &joint_pdu;
      rdata->slot = slot;
      rdata->startSymbol = symbol;
      // Last task processes remainder symbols
      rdata->numSymbols = task_index == loop_iter - 1 ? rel15_ul_ref->nr_of_symbols - (loop_iter - 1) * numSymbols : numSymbols;
      rdata->pusch_vars = joint_pv;
      rdata->llr = nr_pusch_llr_buf(joint_pv, slot);
      rdata->nvar = nvar;
      rdata->ant_port_start = ant_port_start;
      rdata->rxFext_slot_mem = rxFext_slot_mem;
      rdata->pusch_ch_est_dmrs_interpl_slot_mem = pusch_ch_est_dmrs_interpl_slot_mem;
      reset_meas(&rdata->pusch_extr);
      reset_meas(&rdata->pusch_ch_comp);
      reset_meas(&rdata->ulsch_llr);
      reset_meas(&rdata->ul_demap);
      reset_meas(&rdata->ul_unscram);
      rdata->group_size = group_size;
      rdata->rel15_ul_group = rel15_ul_group;
      rdata->pusch_vars_group = pusch_vars_group;
      rdata->scrambling_sequences = scrambling_sequences_arr;
      rdata->layer_offsets = layer_offset;

      if (rel15_ul_ref->pdu_bit_map & PUSCH_PDU_BITMAP_PUSCH_PTRS) {
        nr_pusch_symbol_processing(rdata);
      } else {
        task_t t = {.func = &nr_pusch_symbol_processing, .args = rdata};
        pushTpool(gNB->threadPoolRx, t);
      }

      LOG_D(PHY, "%d.%d Added symbol %d to process, in pipe\n", frame, slot, symbol);
    } else {
      completed_task_ans(&ans);
    }
  } // symbol loop

#if T_TRACER
  int dmrs_port = get_dmrs_port(0, rel15_ul_ref->dmrs_ports);

  log_ul_fd_dmrs(frame,
                 slot,
                 frame_parms,
                 rel15_ul_ref,
                 number_dmrs_symbols,
                 dmrs_port,
                 (const c16_t *)(&(pusch_dmrs_slot_mem[0])),
                 rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * 4);

  log_ul_fd_chan_est_dmrs_pos(frame,
                              slot,
                              frame_parms,
                              rel15_ul_ref,
                              number_dmrs_symbols,
                              dmrs_port,
                              (const c16_t *)(&(pusch_ch_est_dmrs_pos_slot_mem[0])),
                              rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * 4);

  log_ul_fd_pusch_iq(frame,
                     slot,
                     frame_parms,
                     rel15_ul_ref,
                     number_dmrs_symbols,
                     dmrs_port,
                     (const c16_t *)(&(rxFext_slot_mem[0])),
                     rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * num_sp_streams * 4);

  log_ul_fd_chan_est_dmrs_interpl(
      frame,
      slot,
      frame_parms,
      rel15_ul_ref,
      number_dmrs_symbols,
      dmrs_port,
      (const c16_t *)pusch_ch_est_dmrs_interpl_slot_mem,
      rel15_ul_ref->rb_size * NR_NB_SC_PER_RB * rel15_ul_ref->nr_of_symbols * num_sp_streams * total_layers * 4);
#endif

  join_task_ans(&ans);
  for (int i = 0; i < sz_arr; ++i) {
    // retrieve measurements
    puschSymbolProc_t *rdata = &arr[i];
    merge_meas(&gNB->pusch_extraction_stats, &rdata->pusch_extr);
    merge_meas(&gNB->pusch_channel_compensation_stats, &rdata->pusch_ch_comp);
    merge_meas(&gNB->ulsch_llr_stats, &rdata->ulsch_llr);
    merge_meas(&gNB->ulsch_layer_demapping_stats, &rdata->ul_demap);
    merge_meas(&gNB->ulsch_unscrambling_stats, &rdata->ul_unscram);
  }
  } /* !offloaded */

  if (shadow_llr) {
    /* joint_pv->llr now holds the NATIVE codeword; shadow_llr holds the offload's */
    innerrx_shadow_report(shadow_llr, joint_pv->llr, shadow_n, joint_pv, &joint_pdu,
                          rel15_ul_ref->nrOfLayers, rel15_ul_ref->qam_mod_order, frame, slot);
    free(shadow_llr);
    shadow_llr = NULL;
  }

  for (int u = 0; u < group_size; u++) {
    NR_gNB_PUSCH *pv = pusch_vars_group[u];
    // Copy unavailable resources per UE
    *ret_unav_res_group[u] = unav_res;
    // Copy power measurements per UE
    pv->ulsch_power_tot = 0;
    pv->ulsch_noise_power_tot = 0;
    for (int aarx = 0; aarx < num_sp_streams; aarx++) {
      pv->ulsch_power[aarx] = joint_pv->ulsch_power[aarx];
      pv->ulsch_noise_power[aarx] = joint_pv->ulsch_noise_power[aarx];
      pv->ulsch_power_tot += pv->ulsch_power[aarx];
      pv->ulsch_noise_power_tot += pv->ulsch_noise_power[aarx];
    }
    /* Snapshot into this slot's parity slot as well. The back half turns these
     * into ul_cqi and RSSI for the MAC, and with the back half deferred the next
     * slot's front end would otherwise have overwritten them first. */
    if (nr_l1_rx_defer_enabled()) {
      const int par = slot & 1;
      for (int aarx = 0; aarx < num_sp_streams; aarx++) {
        pv->ulsch_power_d[par][aarx] = pv->ulsch_power[aarx];
        pv->ulsch_noise_power_d[par][aarx] = pv->ulsch_noise_power[aarx];
      }
      pv->ulsch_power_tot_d[par] = pv->ulsch_power_tot;
      pv->ulsch_noise_power_tot_d[par] = pv->ulsch_noise_power_tot;
      pv->pwr_d_valid = true;
    }
  }
  stop_meas(&gNB->rx_pusch_symbol_processing_stats);

  // Copy the data to the scope. This cannot be performed in one call to gNBscopeCopy because the data is not contiguous in the
  // buffer due to reference symbol extraction and padding. The gNBscopeCopy call is broken up into steps: trylock, copy, unlock.
  metadata mt = {.slot = slot, .frame = frame};
  if (gNBTryLockScopeData(gNB, gNBPuschRxIq, sizeof(c16_t), 1, total_res, &mt)) {
    int buffer_length = ceil_mod(rel15_ul_ref->rb_size * NR_NB_SC_PER_RB, 16);
    size_t offset = 0;
    for (uint8_t symbol = rel15_ul_ref->start_symbol_index;
         symbol < (rel15_ul_ref->start_symbol_index + rel15_ul_ref->nr_of_symbols);
         symbol++) {
      gNBscopeCopyUnsafe(gNB,
                         gNBPuschRxIq,
                         &pusch_vars_group[0]->rxdataF_comp[0][symbol * buffer_length],
                         sizeof(c16_t) * pusch_vars_group[0]->ul_valid_re_per_slot[symbol],
                         offset,
                         symbol - rel15_ul_ref->start_symbol_index);
      offset += sizeof(c16_t) * pusch_vars_group[0]->ul_valid_re_per_slot[symbol];
    }
    gNBunlockScopeData(gNB, gNBPuschRxIq)
  }
  uint32_t total_llrs = total_res * rel15_ul_ref->qam_mod_order * rel15_ul_ref->nrOfLayers;
  gNBscopeCopyWithMetadata(gNB, gNBPuschLlr, pusch_vars_group[0]->llr, sizeof(c16_t), 1, total_llrs, 0, &mt);
  return 0;
}
