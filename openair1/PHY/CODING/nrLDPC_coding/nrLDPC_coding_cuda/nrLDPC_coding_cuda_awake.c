/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief Keeps the CPU and the GPU ready between transport blocks, for a short decoding time at the slot rate
 *
 * Between two slots, the CPU enters sleep states that take up to several hundred microseconds to leave, and the GPU lowers
 * its clock. Both can take longer than the decoding itself. Off by default: it increases the idle power.
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include "PHY/gpu_compat.h"
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"
#include "nrLDPC_coding_cuda_awake.h"
#include "nrLDPC_coding_cuda_config.h"

#define CPU_LATENCY_FILE "/dev/cpu_dma_latency"
#define WARM_BYTES 4096

static int latency_fd = -1;
static pthread_t warm_thread;
static bool warm_running;
static volatile bool warm_stop;

static void *warm_loop(void *arg)
{
  const int period = ldpc_cuda_get_config()->gpu_warm_us;
  gpuStream_t stream;
  void *mem = NULL;
  if (gpuStreamCreate(&stream) != gpuSuccess) {
    LOG_W(NR_PHY, "CUDA LDPC: no stream to keep the GPU ready\n");
    return NULL;
  }
  if (gpuMalloc(&mem, WARM_BYTES) == gpuSuccess) {
    while (!warm_stop) {
      // never more than one job in the queue: a busy GPU is awake anyway
      if (gpuStreamQuery(stream) == gpuSuccess && gpuMemsetAsync(mem, 0, WARM_BYTES, stream) != gpuSuccess) {
        LOG_W(NR_PHY, "CUDA LDPC: cannot keep the GPU ready\n");
        break;
      }
      usleep(period);
    }
    gpuStreamSynchronize(stream);
    gpuFree(mem);
  }
  gpuStreamDestroy(stream);
  return NULL;
}

void ldpc_cuda_awake_start(void)
{
  const ldpc_cuda_config_t *cfg = ldpc_cuda_get_config();
  if (cfg->cpu_latency_us >= 0 && latency_fd < 0) {
    // the kernel keeps to this limit as long as the file is open
    const int32_t us = cfg->cpu_latency_us;
    latency_fd = open(CPU_LATENCY_FILE, O_WRONLY | O_CLOEXEC);
    if (latency_fd < 0 || write(latency_fd, &us, sizeof(us)) != sizeof(us)) {
      LOG_W(NR_PHY, "CUDA LDPC: cannot limit the wake-up time of the CPU (%s): %s\n", CPU_LATENCY_FILE, strerror(errno));
      if (latency_fd >= 0)
        close(latency_fd);
      latency_fd = -1;
    } else {
      LOG_I(NR_PHY, "CUDA LDPC: wake-up time of the CPU limited to %d us\n", us);
    }
  }
  if (cfg->gpu_warm_us > 0 && !warm_running) {
    warm_stop = false;
    threadCreate(&warm_thread, warm_loop, NULL, "ldpc_gpu_warm", -1, OAI_PRIORITY_RT_LOW);
    warm_running = true;
    LOG_I(NR_PHY, "CUDA LDPC: GPU kept ready with a job every %d us\n", cfg->gpu_warm_us);
  }
}

void ldpc_cuda_awake_stop(void)
{
  if (warm_running) {
    warm_stop = true;
    pthread_join(warm_thread, NULL);
    warm_running = false;
  }
  if (latency_fd >= 0) {
    close(latency_fd);
    latency_fd = -1;
  }
}
