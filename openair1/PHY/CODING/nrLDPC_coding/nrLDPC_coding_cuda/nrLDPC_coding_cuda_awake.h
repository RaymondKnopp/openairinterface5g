/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef NRLDPC_CODING_CUDA_AWAKE_H_
#define NRLDPC_CODING_CUDA_AWAKE_H_

/// @brief Apply the options cpu_latency_us and gpu_warm_us, until ldpc_cuda_awake_stop()
void ldpc_cuda_awake_start(void);
void ldpc_cuda_awake_stop(void);

#endif
