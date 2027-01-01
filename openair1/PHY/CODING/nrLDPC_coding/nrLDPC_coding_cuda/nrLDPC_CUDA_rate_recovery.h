/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef NRLDPC_CUDA_RATE_RECOVERY_H_
#define NRLDPC_CUDA_RATE_RECOVERY_H_

#include <stdint.h>
#include "PHY/gpu_compat.h"

typedef struct {
  int BG, Z, C;
  int Qm, rv_index;
  uint32_t tbslbrm; // 0: no limited buffer rate matching
  int E, E2, first_rE2; // soft bits per code block: E up to code block first_rE2 - 1, E2 from it on
  int Foffset, F; // filler bits: position after the punctured columns, number
  // columns of the base graph, the 2 punctured ones included
  int old_columns; // with soft bits from the previous transmissions, 2 for a new TB
  int columns; // with soft bits after this transmission
  int llr_columns; // to write to llr, at least `columns`
} ldpc_rate_recovery_t;

#ifdef __cplusplus
extern "C"
#endif
    /// @brief Rate recovery of a TB, enqueued on stream
    /// @param f soft bits of the TB
    /// @param d soft buffer of the HARQ process, code block r at r * 68 * 384
    /// @param llr decoder input, code block r at r * 68 * 384. Not written from column llr_columns on
    gpuError_t
    ldpc_rate_recovery_cuda(const ldpc_rate_recovery_t *tb, const int16_t *f, int16_t *d, int8_t *llr, gpuStream_t stream);

#endif
