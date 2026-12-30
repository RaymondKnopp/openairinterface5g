/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!\file nr_mimo_deflation.h
 * \brief Reduction of a 3- or 4-layer MIMO detection problem to one 2-layer problem per target layer, the input of the
 * 2-layer L-best kernels (nr_mimo_lbest_detector.md, section 4).
 */

#ifndef NR_MIMO_DEFLATION_H
#define NR_MIMO_DEFLATION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "PHY/TOOLS/tools_defs.h"

/// 2-layer problem of one target layer. Index 0: target layer, index 1: the layer kept discrete, chosen per RE.
typedef struct {
  c16_t *z[2]; ///< matched-filter outputs
  c16_t *g[2]; ///< Gram diagonal, in both the real and the imaginary part
  c16_t *mag[2]; ///< g scaled by the first QAM threshold of the target layer, as the magnitudes of nr_mrc_1layer
  c16_t *rho; ///< h_0^H h_1
} nr_deflated_2layer_t;

/// The outputs are written in whole vectors, of up to this many REs
#define NR_DEFLATION_MAX_VEC 32

/**
 * @brief Matched filter, Gram matrix and projection of nl - 2 of the interfering layers, per RE and for every target layer.
 *
 * The projected layers are treated as Gaussian interference (MMSE-regularized Schur complement), so the 2-layer problem
 * keeps the noise level and the LLR units of nr_inner_rx at the same output_shift: the 2-layer kernels take
 * the same lambda, and at L = 1 they give the nl-layer linear MMSE. The set S of projected layers is the one with the
 * least det(G_SS + lambda I), i.e. the weakest interferer for 3 layers: it leaves the 2-layer problem with the largest
 * determinant.
 *
 * Only the outputs are rounded to int16. The projection removes most of the energy of the matched filter when the layers
 * are correlated: int16 rounding before it gives an error floor with 4 layers (nr_ulsim, 64QAM MCS 24, 4 Rx, TDL-A).
 *
 * @param nl number of layers, 3 or 4
 * @param nb_rx number of RX antennas
 * @param length number of REs
 * @param buffer_length REs per row of rx and ch
 * @param rx received symbols [nb_rx][buffer_length]
 * @param ch channel estimates [nl][nb_rx][buffer_length]
 * @param cpe common phase error applied to the channel (INT16_MAX, 0: none)
 * @param output_shift right shift of the matched filter and Gram products
 * @param mod_orders modulation order per layer, for out[].mag
 * @param lambda noise variance in the units of the Gram matrix, nr_2layer_seed_lambda()
 * @param out 2-layer problem per target layer
 */
void nr_mimo_deflate(int nl,
                     int nb_rx,
                     uint32_t length,
                     uint32_t buffer_length,
                     const c16_t *rx,
                     const c16_t *ch,
                     c16_t cpe,
                     int output_shift,
                     const uint8_t mod_orders[],
                     float lambda,
                     const nr_deflated_2layer_t out[]);

/**
 * @brief Whether nr_mimo_deflate runs in FP16 (half the cost of fp32 on the CPUs that have it).
 *
 * Not for 4 layers with 64 or 256QAM: with two layers to project, the FP16 rounding error of the Gram matrix is of the order of
 * NR_DEFLATION_CSI_EPS: it gives an error floor (nr_ulsim, 256QAM MCS 20, 4 Rx, TDL-A, 40 dB: 13% BLER, fp32 2%).
 */
bool nr_mimo_deflate_in_f16(int nl, const uint8_t mod_orders[]);

/// Data symbols that must share a channel estimate for the filters below to pay off: computing them costs as much as the
/// deflation of about two symbols
#define NR_MMSE_FILTERS_MIN_SYMBOLS 3

/// Number of floats of the filters of length REs. The filters of an allocation may be computed in parts that start at
/// multiples of NR_DEFLATION_MAX_VEC REs: those of RE n are at w + nr_mimo_mmse_filters_size(nl, nb_rx, n)
size_t nr_mimo_mmse_filters_size(int nl, int nb_rx, uint32_t length);

/**
 * @brief Linear MMSE receiver of 3 and 4 layers as one filter of the antennas per target layer and RE.
 *
 * The deflation and the 2-layer MMSE behind it are linear in the received symbols and depend on the channel estimate alone:
 * the symbols that share an estimate share the filters, and each one costs their application only (nr_mimo_mmse_llr).
 *
 * @param nl number of layers, 3 or 4
 * @param nb_rx number of RX antennas
 * @param length number of REs
 * @param buffer_length REs per row of ch
 * @param ch channel estimates [nl][nb_rx][buffer_length]
 * @param output_shift log2_maxh
 * @param lambda nr_2layer_seed_lambda()
 * @param w filters, nr_mimo_mmse_filters_size() floats
 */
void nr_mimo_mmse_filters(int nl,
                          int nb_rx,
                          uint32_t length,
                          uint32_t buffer_length,
                          const c16_t *ch,
                          int output_shift,
                          float lambda,
                          float *w);

/**
 * @brief LLRs of one symbol with the filters of its channel estimate. As nr_compute_deflated_llr() with NR_LBEST_L1, but for
 * its rounding of the 2-layer problem to int16.
 *
 * @param nl number of layers, 3 or 4
 * @param nb_rx number of RX antennas
 * @param length number of REs
 * @param buffer_length REs per row of rx
 * @param rx received symbols [nb_rx][buffer_length]
 * @param w filters of these REs, nr_mimo_mmse_filters()
 * @param cpe common phase error of the symbol (INT16_MAX, 0: none)
 * @param mod_orders modulation order per layer
 * @param llr per-layer LLRs
 */
void nr_mimo_mmse_llr(int nl,
                      int nb_rx,
                      uint32_t length,
                      uint32_t buffer_length,
                      const c16_t *rx,
                      const float *w,
                      c16_t cpe,
                      const uint8_t mod_orders[],
                      int16_t *const llr[]);

#endif
