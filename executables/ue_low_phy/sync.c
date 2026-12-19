/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * UE anchor service: PSS/SSS search (the band's GSCNs or one SSB position) plus PBCH decode
 * on captures of the device's RX ring, retried on fresh captures until success,
 * timeout or cancellation. The anchor numbers frames so that abs_frame % 1024 is
 * the SFN carried by the MIB.
 */

#include <string.h>
#include <time.h>
#include "device.h"
#include "device_internal.h"
#include "PHY/defs_nr_UE.h"
#include "PHY/NR_REFSIG/pss_nr.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "common/utils/LOG/log.h"
#include "common/utils/nr/nr_common.h"

// Barred cells (MIB cellBarred) are left out of the search for 300 s (TS 38.304 §5.3.1)
#define MAX_BARRED_CELLS 8
#define BARRED_MS 300000

typedef struct {
  int nr_band;
  int ssb_first_sc;
  int num_barred;
  uint16_t barred_pci[MAX_BARRED_CELLS];
  struct timespec barred_at[MAX_BARRED_CELLS];
} cell_search_ctx_t;

static uint64_t elapsed_ms(const struct timespec *start)
{
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  return (now.tv_sec - start->tv_sec) * 1000 + (now.tv_nsec - start->tv_nsec) / 1000000;
}

// MIB bit, counted from the BCCH-BCH message-type bit (bit 0), MSB first as nr_ue_decode_mib() reads it:
// SFN 1-6, subCarrierSpacingCommon 7, ssb-SubcarrierOffset 8-11, dmrs-TypeA-Position 12,
// controlResourceSetZero 13-16, searchSpaceZero 17-20, cellBarred 21 (0: barred), intraFreqReselection 22
static int mib_bits(const uint8_t *mib, int first, int n)
{
  int v = 0;
  for (int b = first; b < first + n; b++)
    v = (v << 1) | ((mib[b >> 3] >> (7 - (b & 7))) & 1);
  return v;
}

static bool mib_barred(const fapiPbch_t *pbch)
{
  return mib_bits(pbch->decoded_output, 21, 1) == 0;
}

// k_SSB (TS 38.211 §7.4.3.1): 4 bits of the MIB, in FR1 a fifth (MSB) from the PBCH payload's extra bits
static int mib_kssb(const fapiPbch_t *pbch, frequency_range_t fr)
{
  return mib_bits(pbch->decoded_output, 8, 4) | (fr == FR1 ? ((pbch->xtra_byte >> 5) & 1) << 4 : 0);
}

// Whole subcarriers to move the UE's carrier by so that its resource blocks are the cell's common resource blocks
// (FR1: k_SSB counts 15 kHz subcarriers from the common RB grid to the SSB): the smaller of the two moves. The
// cell's carrier (SIB1) may still start elsewhere on that grid.
static int carrier_grid_shift(int ssb_start_subcarrier, int kssb, int mu, frequency_range_t fr)
{
  if (fr != FR1 || kssb >= 24 || (kssb & ((1 << mu) - 1)))
    return 0; // FR2 / no CORESET#0 (TS 38.213 §13) / a 15 kHz offset a 30 kHz grid cannot take
  const int r = ((ssb_start_subcarrier - (kssb >> mu)) % NR_NB_SC_PER_RB + NR_NB_SC_PER_RB) % NR_NB_SC_PER_RB;
  return r <= NR_NB_SC_PER_RB / 2 ? r : r - NR_NB_SC_PER_RB;
}

// The barred cells still left out of the search, expired ones dropped
static int barred_cells(cell_search_ctx_t *ctx, uint16_t *pcis)
{
  int n = 0;
  for (int i = 0; i < ctx->num_barred; i++) {
    if (elapsed_ms(&ctx->barred_at[i]) >= BARRED_MS)
      continue;
    ctx->barred_pci[n] = ctx->barred_pci[i];
    ctx->barred_at[n] = ctx->barred_at[i];
    pcis[n] = ctx->barred_pci[n];
    n++;
  }
  ctx->num_barred = n;
  return n;
}

static void add_barred_cell(cell_search_ctx_t *ctx, int pci)
{
  int i = 0;
  while (i < ctx->num_barred && ctx->barred_pci[i] != pci)
    i++;
  if (i == MAX_BARRED_CELLS)
    i = 0; // full: the oldest goes
  else if (i == ctx->num_barred)
    ctx->num_barred++;
  ctx->barred_pci[i] = pci;
  clock_gettime(CLOCK_MONOTONIC, &ctx->barred_at[i]);
}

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

static int cell_search(ue_low_phy_device_t *dev, void *ctx_v, int expected_pci, uint32_t timeout_ms)
{
  cell_search_ctx_t *ctx = ctx_v;
  const NR_DL_FRAME_PARMS *fp = ue_low_phy_device_fp(dev);
  const int fft_size = fp->ofdm_symbol_size;
  const int mu = fp->numerology_index;
  const int num_rx = fp->nb_antennas_rx;
  // 20 ms (SSB period, TS 38.213 §4.1) + 1 slot: the capture starts at an arbitrary phase.
  const int capture_samples = 2 * fp->samples_per_frame + get_samples_per_slot(0, fp);
  // pss_search_time_nr() correlates up to fft_size samples past rxdata_size.
  const int alloc_samples = capture_samples + fft_size;

  c16_t *rx[UE_LOW_PHY_MAX_ANT];
  for (int a = 0; a < num_rx; a++)
    rx[a] = malloc16_clear_or_fail(alloc_samples * sizeof(c16_t));
  c16_t *rxdataF_buf = malloc16_clear_or_fail(4 * num_rx * fft_size * sizeof(c16_t));
  c16_t *pssTime_buf = malloc16_clear_or_fail(3 * fft_size * sizeof(c16_t));
  AssertFatal(rxdataF_buf && pssTime_buf, "OOM\n");

  nr_gscn_info_t gscn_list[MAX_GSCN_BAND];
  int num_gscn = 0;
  if (ctx->nr_band > 0)
    num_gscn = get_scan_ssb_first_sc((double)fp->dl_CarrierFreq, fp->N_RB_DL, ctx->nr_band, mu, gscn_list);
  if (num_gscn <= 0) {
    gscn_list[0] = (nr_gscn_info_t){.ssbFirstSC = ctx->ssb_first_sc};
    num_gscn = 1;
  }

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
      .rxdataF = rxdataF_buf,
      .pssTime = pssTime_buf,
      .rxdata = rx,
      .rxdata_size = capture_samples,
  };
  c16_t(*pssTime)[fft_size] = (c16_t(*)[fft_size])pssTime_buf;
  c16_t(*rxdataF_4sym)[num_rx][fft_size] = (c16_t(*)[num_rx][fft_size])rxdataF_buf;

  uint16_t excluded[MAX_BARRED_CELLS];
  bool target_barred_logged = false;
  struct timespec start;
  clock_gettime(CLOCK_MONOTONIC, &start);
  int rc = -1;
  while (!ue_low_phy_device_service_cancelled(dev)) {
    if (timeout_ms > 0 && elapsed_ms(&start) >= timeout_ms) {
      LOG_W(PHY, "[ue-low-phy] cell search timed out after %u ms\n", timeout_ms);
      break;
    }
    const int64_t live = ue_low_phy_device_rx_time(dev);
    const int64_t capture_ts = live - alloc_samples;
    bool captured = capture_ts >= 0;
    for (int a = 0; a < num_rx && captured; a++)
      captured = ue_low_phy_device_rx_copy(dev, a, capture_ts, alloc_samples, rx[a]);
    if (!captured) {
      usleep(1000);
      continue;
    }

    sp.num_exclude_nid_cells = barred_cells(ctx, excluded);
    sp.exclude_nid_cells = sp.num_exclude_nid_cells ? excluded : NULL;
    fapiPbch_t pbch = {0};
    int half_frame_bit = 0, ssb_index = 0, symbol_offset = 0, ssb_start_subcarrier = 0;
    bool found = false;
    for (int g = 0; g < num_gscn && !found; g++) {
      ssb_start_subcarrier = gscn_list[g].ssbFirstSC;
      for (int nid2 = 0; nid2 < 3; nid2++)
        generate_pss_nr_time(fft_size, fp->first_carrier_offset, nid2, ssb_start_subcarrier, pssTime[nid2]);
      memset(rxdataF_buf, 0, 4 * num_rx * fft_size * sizeof(c16_t));
      sp.ssb_start_subcarrier = ssb_start_subcarrier;
      found = nr_search_ssb_common(&sp);
      LOG_I(PHY,
            "[ue-low-phy] SSB search (GSCN %d ssbFirstSC %d): found %d pss %d nid2 %d pos %d\n",
            gscn_list[g].gscn,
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
      // A barred cell is not camped on (TS 38.304 §5.3.1); searched for anyway, it is only left out of later searches
      if (found && mib_barred(&pbch)) {
        found = false;
        const int pci = sp.sss_res.nid_cell;
        if (pci != expected_pci) {
          add_barred_cell(ctx, pci);
          LOG_W(PHY, "[ue-low-phy] PCI %d is barred (MIB): left out of the search for %d s\n", pci, BARRED_MS / 1000);
        } else if (!target_barred_logged) {
          target_barred_logged = true;
          LOG_W(PHY, "[ue-low-phy] PCI %d, searched for, is barred (MIB): not camping on it\n", pci);
        }
      }
    }
    if (!found)
      continue;

    const int kssb = mib_kssb(&pbch, fp->freq_range);
    const int grid_shift = carrier_grid_shift(ssb_start_subcarrier, kssb, mu, fp->freq_range);

    // pss_res.pos is the correlation peak, one CP past the start of the PSS symbol.
    const int64_t pss_ts = capture_ts + sp.pss_res.pos - sp.nb_prefix_samples;
    // PSS symbol position inside its frame (38.211 §5.3.1: one long CP per half subframe).
    const int n_symb_prefix0 = symbol_offset / (7 * (1 << mu)) + 1;
    const int64_t pss_in_frame = (int64_t)n_symb_prefix0 * (fft_size + fp->nb_prefix_samples0)
                                 + (int64_t)(symbol_offset - n_symb_prefix0) * (fft_size + fp->nb_prefix_samples);
    const int64_t frame_ts = pss_ts - pss_in_frame;
    const int sfn = mib_sfn(&pbch);

    ue_low_phy_cell_t cell = {
        .pci = sp.sss_res.nid_cell,
        .ssb_start_subcarrier = ssb_start_subcarrier - grid_shift,
        .grid_shift = grid_shift,
        .ssb_index = ssb_index,
        .mib_xtra = pbch.xtra_byte,
        .half_frame_bit = half_frame_bit,
        .symbol_offset = symbol_offset,
        .mib_abs_frame = sfn,
    };
    memcpy(cell.mib, pbch.decoded_output, sizeof(cell.mib));
    LOG_A(PHY,
          "[ue-low-phy] cell found: PCI %d, SSB index %d, SFN %d at sample %ld (search took %lu ms), kSSB %d, CORESET#0 %d, "
          "SS#0 %d\n",
          cell.pci,
          ssb_index,
          sfn,
          frame_ts,
          elapsed_ms(&start),
          kssb,
          mib_bits(pbch.decoded_output, 13, 4),
          mib_bits(pbch.decoded_output, 17, 4));
    if (grid_shift)
      LOG_A(PHY,
            "[ue-low-phy] carrier moved by %+d subcarriers (%+d kHz) onto the cell's RB grid: SSB at subcarrier %d\n",
            grid_shift,
            grid_shift * (15 << mu),
            cell.ssb_start_subcarrier);
    ue_low_phy_device_set_anchor(dev, frame_ts, sfn, &cell);
    rc = 0;
    break;
  }

  for (int a = 0; a < num_rx; a++)
    free(rx[a]);
  free(rxdataF_buf);
  free(pssTime_buf);
  return rc;
}

void ue_low_phy_device_enable_cell_search(ue_low_phy_device_t *dev, int nr_band, int ssb_first_sc)
{
  static cell_search_ctx_t ctx;
  ctx.nr_band = nr_band;
  ctx.ssb_first_sc = ssb_first_sc;
  ue_low_phy_device_set_anchor_service(dev, cell_search, &ctx);
}
