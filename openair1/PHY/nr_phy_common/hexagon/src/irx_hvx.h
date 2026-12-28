/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef IRX_HVX_H
#define IRX_HVX_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
  int16_t r, i;
} irx_c16_t;

#define IRX_HVX_BLOCK 64 // REs per vector: the granularity of a job

#define IRX_HVX_MAX_RX_DEFL 4 // 3 and 4 layers; 2 layers: 8

size_t irx_hvx_prep_size(int nb_layers); // the detector's constants of one block of a channel estimate, vector aligned

// a range of REs of a channel estimate
typedef struct {
  const irx_c16_t *ch; // [nb_layers][nb_rx][ch_stride]
  uint32_t ch_stride;
  uint32_t re0, re1; // re0: a multiple of IRX_HVX_BLOCK
  int nb_layers, nb_rx, mod_order, mode, output_shift;
  float lambda;
  void *prep; // of RE 0
  uint8_t *wide; // per block: bit t, some REs of target layer t take the full grid (not in VTCM: read by scalar loads)
} irx_hvx_prep_job_t;
void irx_hvx_prep(const irx_hvx_prep_job_t *);

// a range of REs of one symbol
typedef struct {
  const irx_c16_t *rx; // [nb_rx][stride]
  const void *prep; // of RE 0
  const uint8_t *wide;
  uint32_t stride;
  uint32_t re0, re1; // re0: a multiple of IRX_HVX_BLOCK
  uint32_t length; // of the symbol
  int nb_rx;
  int16_t cpe_r, cpe_i;
  const uint32_t *scramble; // or NULL
  uint32_t scr_bit;
  int16_t *llr; // of RE 0 of the symbol, vector aligned
} irx_hvx_job_t;

typedef void (*irx_hvx_kernel_t)(const irx_hvx_job_t *);
int irx_hvx_mode(int detector); // of irx_hvx_prep_job_t, -1 if unknown
// NULL if not implemented
irx_hvx_kernel_t irx_hvx_kernel(int nb_layers, int mod_order, int detector);
// call once before the kernels
int irx_hvx_init(void);

#endif
