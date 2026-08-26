/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_vec.h — test-vector file format shared by the host generator
 * (gen_vectors.c) and the Hexagon simulator harness (sim/inner_rx_sim_main.c).
 *
 * The file is a flat little-endian dump: header, then the payload arrays back to
 * back in the order listed in the struct comment. No padding beyond what the
 * header's explicit sizes imply, so both sides agree by construction.
 *
 * Golden output comes from the production ARM kernel nr_inner_rx_2layer_ml(),
 * so "correct" means bit-identical to what the gNB actually computes today.
 */

#ifndef INNER_RX_VEC_H
#define INNER_RX_VEC_H

#include <stdint.h>

#define INNER_RX_VEC_MAGIC   0x58527849u /* "IxRX" */
#define INNER_RX_VEC_VERSION 2u

/*
 * Payload order after this header:
 *   c16_t   rxFext [nb_rx_ant][buffer_length]
 *   c16_t   chFext [nb_layer][nb_rx_ant][buffer_length]
 *   int16_t scramble[length * nb_layer * mod_order]     (all +-1; absent if has_scramble==0)
 *   int16_t golden  [length * nb_layer * mod_order]     codeword LLRs, layer-demapped
 *   c16_t   g1[6][buffer_length]                        stage-1 golden, in the order
 *                                                       rxC0, rxC1, mag0, mag1, rho01, rho10
 *
 * The stage-1 block lets the HVX compensation/Gram/mag kernel be validated on its
 * own -- staging step 2 in nr_inner_rx_hexagon.md -- before the ML LLR is ported.
 * Only [0, length) is meaningful; the pad REs up to buffer_length are zero.
 */
typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint32_t version;
  uint32_t length;        /* valid REs this symbol (e.g. 3276 for 273 PRB) */
  uint32_t buffer_length; /* padded stride, ceil_mod(rb*12,16) (e.g. 3280)  */
  uint32_t nb_rx_ant;
  uint32_t nb_layer;      /* 1 (per-layer MRC) or 2 (near-ML); sets the stage-1 array count */
  uint32_t mod_order;     /* 2 / 4 / 6 / 8 */
  int32_t output_shift;
  uint32_t has_scramble;
  uint32_t seed;          /* PRNG seed used to fill the inputs, for reproducibility */
} inner_rx_vec_hdr_t;

/* Byte sizes of each payload section, given a header. */
static inline uint32_t inner_rx_vec_rxf_bytes(const inner_rx_vec_hdr_t *h)
{
  return h->nb_rx_ant * h->buffer_length * 4u;
}
static inline uint32_t inner_rx_vec_chf_bytes(const inner_rx_vec_hdr_t *h)
{
  return h->nb_layer * h->nb_rx_ant * h->buffer_length * 4u;
}
static inline uint32_t inner_rx_vec_llr_count(const inner_rx_vec_hdr_t *h)
{
  return h->length * h->nb_layer * h->mod_order;
}
/* Stage-1 output arrays, in file order.  The count depends on nb_layer:
 *   2 layers: rxC0, rxC1, mag0, mag1, rho01, rho10   (near-ML needs the Gram off-diagonals)
 *   1 layer:  rxC0, maga, magb, magc                 (no cross terms; magb/magc used by 64/256QAM)
 * nb_layer has been in the header since version 2, so this stays backward compatible with
 * the 2-layer files already on disk -- do NOT bump INNER_RX_VEC_VERSION for this.
 */
#define INNER_RX_VEC_N_STAGE1_MAX 6u
static inline uint32_t inner_rx_vec_n_stage1(const inner_rx_vec_hdr_t *h)
{
  return h->nb_layer == 1u ? 4u : 6u;
}
static inline uint32_t inner_rx_vec_stage1_bytes(const inner_rx_vec_hdr_t *h)
{
  return inner_rx_vec_n_stage1(h) * h->buffer_length * 4u;
}

#endif /* INNER_RX_VEC_H */
