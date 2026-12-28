/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * DSP side of the Hexagon inner-RX module: reads batches of symbols from the dspqueue and shares them between
 * IRX_HEX_NUM_THREADS threads, in ranges of REs. The queue is polled: the reader takes a hardware thread, not an HVX
 * context.
 */

#include <stdlib.h>
#include <string.h>
#include <hexagon_protos.h>
#include "HAP_compute_res.h"
#include "HAP_farf.h"
#include "HAP_perf.h"
#include "HAP_power.h"
#include "dspqueue.h"
#include "qurt.h"
#include "irx_hexagon.h"
#include "irx_hexagon_msg.h"
#include "irx_hvx.h"

#define STACK_BYTES (128 * 1024) // the full 256QAM grid keeps some 200 vectors
#define VTCM_BYTES (2 * 1024 * 1024) // of the 8 MB of the DSP; the LDPC decoder takes 4
#define JOB_RE (8 * IRX_HVX_BLOCK)
// a host that died without a stop message must not leave the reader spinning
#define IDLE_TIMEOUT_US (180ull * 1000 * 1000)

#define MAX_EST IRX_HEX_MAX_SYM
#define MAX_CHUNK 8 // 4096 REs
static struct {
  irx_hvx_kernel_t kernel;
  irx_hvx_prep_job_t est[MAX_EST];
  volatile uint8_t ready[MAX_EST][MAX_CHUNK];
  uint8_t wide[MAX_EST][MAX_CHUNK * JOB_RE / IRX_HVX_BLOCK];
  int nest, nprep, chunks; // estimates, preparation jobs, jobs per estimate
  irx_hvx_job_t sym[IRX_HEX_MAX_SYM];
  uint8_t of[IRX_HEX_MAX_SYM]; // estimate of the symbol
  uint16_t first[IRX_HEX_MAX_SYM + 1]; // index of the first job of each symbol
  int nsym;
  int nl;
  volatile int next, busy_us;
} g_batch;
// [estimates][chunks * JOB_RE / IRX_HVX_BLOCK]: in VTCM if the estimates of the batch fit (HVX loads have no L1)
static uint8_t *g_prep_vtcm, *g_prep_ddr;
static uint32_t g_prep_vtcm_size, g_prep_ddr_size;
static unsigned int g_vtcm;

static struct {
  qurt_thread_t tid[IRX_HEX_NUM_THREADS];
  void *stack[IRX_HEX_NUM_THREADS];
  qurt_sem_t go[IRX_HEX_NUM_THREADS], done;
  volatile int stop;
  int nb;
} g_pool;

// Prefetch of the input of job n into L2. The caches are maintained by the dspqueue, for the whole buffers: the cache
// operations a thread of this protection domain can do on its own range do not reach the memory.
static void prefetch_job(int n)
{
  const irx_c16_t *p;
  uint32_t stride, rows, re, end;
  if (n < g_batch.nprep) {
    const irx_hvx_prep_job_t *j = &g_batch.est[n / g_batch.chunks];
    p = j->ch;
    stride = j->ch_stride;
    rows = g_batch.nl * j->nb_rx;
    re = n % g_batch.chunks * JOB_RE;
    end = j->re1;
  } else {
    n -= g_batch.nprep;
    if (n >= g_batch.first[g_batch.nsym])
      return;
    int s = 0;
    while (n >= g_batch.first[s + 1])
      s++;
    const irx_hvx_job_t *j = &g_batch.sym[s];
    p = j->rx;
    stride = j->stride;
    rows = j->nb_rx;
    re = (n - g_batch.first[s]) * JOB_RE;
    end = j->length;
  }
  if (re >= end)
    return;
  const uint64_t w = (end - re < JOB_RE ? end - re : JOB_RE) * sizeof(*p);
  if (stride * sizeof(*p) < 1 << 16) {
    Q6_l2fetch_AP((void *)(p + re), (uint64_t)(stride * sizeof(*p)) << 32 | w << 16 | rows);
    return;
  }
  for (uint32_t r = 0; r < rows; r++) // the stride has 16 bits: rows of rxdataF one by one
    Q6_l2fetch_AP((void *)(p + (size_t)r * stride + re), w << 32 | w << 16 | 1);
}

static void pool_body(void *arg)
{
  const int id = (int)(intptr_t)arg;
  while (1) {
    qurt_sem_down(&g_pool.go[id]);
    if (g_pool.stop)
      break;
    const uint64_t t0 = HAP_perf_get_time_us();
    const int nprep = g_batch.nprep, nb_jobs = nprep + g_batch.first[g_batch.nsym];
    int s = 0, n;
    while ((n = __sync_fetch_and_add(&g_batch.next, 1)) < nb_jobs) {
      if (n < IRX_HEX_NUM_THREADS)
        prefetch_job(n);
      prefetch_job(n + IRX_HEX_NUM_THREADS); // about what this thread does next
      if (n < nprep) {
        const int e = n / g_batch.chunks, k = n % g_batch.chunks;
        irx_hvx_prep_job_t j = g_batch.est[e];
        j.re0 = k * JOB_RE;
        if (j.re0 < j.re1) {
          j.re1 = j.re0 + JOB_RE < j.re1 ? j.re0 + JOB_RE : j.re1;
          irx_hvx_prep(&j);
        }
        __sync_synchronize();
        g_batch.ready[e][k] = 1;
        continue;
      }
      n -= nprep;
      while (n >= g_batch.first[s + 1])
        s++;
      irx_hvx_job_t j = g_batch.sym[s];
      j.re0 = (n - g_batch.first[s]) * JOB_RE;
      j.re1 = j.re0 + JOB_RE < j.length ? j.re0 + JOB_RE : j.length;

      while (!g_batch.ready[g_batch.of[s]][j.re0 / JOB_RE])
        ; // prepared by another thread right now

      g_batch.kernel(&j);
    }
    __sync_fetch_and_add(&g_batch.busy_us, (int)(HAP_perf_get_time_us() - t0));
    qurt_sem_up(&g_pool.done);
  }
  qurt_thread_exit(0);
}

static void vtcm_get(void)
{
  compute_res_attr_t a;
  HAP_compute_res_attr_init(&a);
  HAP_compute_res_attr_set_vtcm_param(&a, VTCM_BYTES, 0);
  g_vtcm = HAP_compute_res_acquire(&a, 1000);
  uint8_t *p = g_vtcm ? HAP_compute_res_attr_get_vtcm_ptr(&a) : NULL;
  g_prep_vtcm = p;
  g_prep_vtcm_size = p ? VTCM_BYTES : 0;
}

static void vtcm_put(void)
{
  if (g_vtcm)
    HAP_compute_res_release(g_vtcm);
  g_vtcm = 0;
}

static void pool_stop(void)
{
  g_pool.stop = 1;
  for (int i = 0; i < g_pool.nb; i++)
    qurt_sem_up(&g_pool.go[i]);
  for (int i = 0; i < g_pool.nb; i++) {
    int st;
    qurt_thread_join(g_pool.tid[i], &st);
    free(g_pool.stack[i]);
    qurt_sem_destroy(&g_pool.go[i]);
  }
  qurt_sem_destroy(&g_pool.done);
  memset(&g_pool, 0, sizeof(g_pool));
}

static int pool_start(void)
{
  memset(&g_pool, 0, sizeof(g_pool));
  qurt_sem_init_val(&g_pool.done, 0);
  for (int i = 0; i < IRX_HEX_NUM_THREADS; i++) {
    qurt_thread_attr_t a;
    qurt_thread_attr_init(&a);
    if (!(g_pool.stack[i] = memalign(128, STACK_BYTES)))
      break;
    qurt_sem_init_val(&g_pool.go[i], 0);
    qurt_thread_attr_set_name(&a, "irx");
    qurt_thread_attr_set_stack_addr(&a, g_pool.stack[i]);
    qurt_thread_attr_set_stack_size(&a, STACK_BYTES);
    qurt_thread_attr_set_priority(&a, qurt_thread_get_priority(qurt_thread_get_id()));
    if (qurt_thread_create(&g_pool.tid[i], &a, pool_body, (void *)(intptr_t)i) != QURT_EOK) {
      free(g_pool.stack[i]);
      break;
    }
    g_pool.nb++;
  }
  if (g_pool.nb == IRX_HEX_NUM_THREADS)
    return 0;
  pool_stop();
  return -1;
}

static void *start_of(const struct dspqueue_buffer *b) // of the whole buffer
{
  return (uint8_t *)b->ptr - b->offset;
}

// base: IRX_HEX_BUF_* buffers
static int run_batch(const irx_hex_req_t *r, void *const *base)
{
  const irx_hex_ctl_t *ctl = base[IRX_HEX_BUF_CTL];
  g_batch.kernel = irx_hvx_kernel(r->nb_layers, r->mod_order, r->detector);
  if (!g_batch.kernel || r->nb_rx < 1 || r->nb_rx > (r->nb_layers == 2 ? 8 : IRX_HVX_MAX_RX_DEFL)
      || r->sym0 + r->nsym > IRX_HEX_MAX_SYM)
    return AEE_EBADPARM;
  g_batch.nsym = r->nsym;
  g_batch.nl = r->nb_layers;
  g_batch.first[0] = 0;
  g_batch.nest = 0;
  uint32_t max_len = 0;
  uint32_t key[MAX_EST];
  for (int s = 0; s < r->nsym; s++) {
    const irx_hex_sym_t *m = &ctl->sym[r->sym0 + s];
    if (m->length > MAX_CHUNK * JOB_RE)
      return AEE_EBADPARM;
    int e = 0;
    while (e < g_batch.nest && key[e] != m->ch)
      e++;
    irx_hvx_prep_job_t *p = &g_batch.est[e];
    if (e == g_batch.nest) {
      key[g_batch.nest++] = m->ch;
      *p = (irx_hvx_prep_job_t){.ch = (const irx_c16_t *)base[IRX_HEX_BUF_CH] + m->ch,
                                .ch_stride = m->ch_stride,
                                .nb_layers = r->nb_layers,
                                .nb_rx = r->nb_rx,
                                .mod_order = r->mod_order,
                                .mode = irx_hvx_mode(r->detector),
                                .output_shift = r->output_shift,
                                .lambda = r->lambda,
                                .prep = NULL};
    }
    p->re1 = m->length > p->re1 ? m->length : p->re1; // the end of the estimate, here
    max_len = m->length > max_len ? m->length : max_len;
    g_batch.of[s] = e;
    g_batch.sym[s] = (irx_hvx_job_t){.rx = (const irx_c16_t *)base[m->in_place ? IRX_HEX_BUF_RXDATAF : IRX_HEX_BUF_RX] + m->rx,

                                     .stride = m->stride,
                                     .length = m->length,
                                     .nb_rx = r->nb_rx,
                                     .cpe_r = m->cpe_r,
                                     .cpe_i = m->cpe_i,
                                     .scramble = r->has_scramble ? ctl->scramble : NULL,
                                     .scr_bit = m->scr_bit,
                                     .llr = (int16_t *)base[IRX_HEX_BUF_LLR] + m->llr};
    g_batch.first[s + 1] = g_batch.first[s] + (m->length + JOB_RE - 1) / JOB_RE;
  }
  g_batch.chunks = (max_len + JOB_RE - 1) / JOB_RE;
  g_batch.nprep = g_batch.nest * g_batch.chunks;
  const size_t est_size = g_batch.chunks * JOB_RE / IRX_HVX_BLOCK * irx_hvx_prep_size(r->nb_layers);
  const size_t prep_size = g_batch.nest * est_size;
  if (prep_size > g_prep_vtcm_size && prep_size > g_prep_ddr_size) {
    free(g_prep_ddr);
    g_prep_ddr = memalign(128, prep_size);
    g_prep_ddr_size = g_prep_ddr ? prep_size : 0;
    if (!g_prep_ddr)
      return AEE_ENOMEMORY;
  }
  uint8_t *prep = prep_size <= g_prep_vtcm_size ? g_prep_vtcm : g_prep_ddr;
  for (int e = 0; e < g_batch.nest; e++) {
    g_batch.est[e].prep = prep + e * est_size;
    g_batch.est[e].wide = g_batch.wide[e];
  }
  for (int s = 0; s < r->nsym; s++) {
    g_batch.sym[s].prep = g_batch.est[g_batch.of[s]].prep;
    g_batch.sym[s].wide = g_batch.wide[g_batch.of[s]];
  }
  memset((void *)g_batch.ready, 0, sizeof(g_batch.ready));
  g_batch.next = 0;
  g_batch.busy_us = 0;
  __sync_synchronize();
  for (int i = 0; i < g_pool.nb; i++)
    qurt_sem_up(&g_pool.go[i]);
  for (int i = 0; i < g_pool.nb; i++)
    qurt_sem_down(&g_pool.done);
  return 0;
}

AEEResult irx_hexagon_worker(remote_handle64 h, uint64 queue_id)
{
  dspqueue_t q;
  int err = dspqueue_import(queue_id, NULL, NULL, NULL, &q);
  if (err)
    return err;
  vtcm_get();
  if (irx_hvx_init() || pool_start()) {
    vtcm_put();
    dspqueue_close(q);
    return AEE_EFAILED;
  }
  uint64_t last = HAP_perf_get_time_us();
  uint32_t spins = 0;
  while (1) {
    irx_hex_req_t r;
    struct dspqueue_buffer b[IRX_HEX_MAX_PART];
    uint32_t flags, nb = 0, len = 0;
    err = dspqueue_read_noblock(q, &flags, IRX_HEX_MAX_PART, &nb, b, sizeof(r), &len, (uint8_t *)&r);
    if (err == AEE_EWOULDBLOCK) {
      if (++spins >= 200000) {
        spins = 0;
        if (HAP_perf_get_time_us() - last > IDLE_TIMEOUT_US)
          break;
      }
      continue;
    }
    last = HAP_perf_get_time_us();
    if (err || r.type == IRX_HEX_MSG_STOP)
      break;
    irx_hex_resp_t resp = {.type = IRX_HEX_MSG_DONE, .seq = r.seq, .version = IRX_HEX_VERSION};
    struct dspqueue_buffer o[IRX_HEX_MAX_LLR_PART];
    uint32_t nb_o = 0;
    if (r.type != IRX_HEX_MSG_BATCH || !r.nb_llr || !(r.nb_rx_staged + r.nb_rxdataF)
        || r.nb_llr > IRX_HEX_MAX_LLR_PART || nb != 2u + r.nb_llr + r.nb_rx_staged + r.nb_rxdataF) {
      resp.status = AEE_EBADPARM;
    } else {
      const uint32_t rx = 2 + r.nb_llr, rxdataF = rx + r.nb_rx_staged;
      void *const base[IRX_HEX_NUM_BUFS + 1] = {[IRX_HEX_BUF_CH] = start_of(&b[0]),
                                            [IRX_HEX_BUF_CTL] = start_of(&b[1]),
                                            [IRX_HEX_BUF_LLR] = start_of(&b[2]),
                                            [IRX_HEX_BUF_RX] = r.nb_rx_staged ? start_of(&b[rx]) : NULL,
                                                [IRX_HEX_BUF_RXDATAF] = r.nb_rxdataF ? start_of(&b[rxdataF]) : NULL};
      resp.status = run_batch(&r, base);
      for (; nb_o < r.nb_llr; nb_o++) {
        o[nb_o] = b[2 + nb_o];
        o[nb_o].flags = DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT;
      }
    }
    resp.busy_us = g_batch.busy_us;
    resp.vtcm = g_vtcm != 0;
    resp.wall_us = (uint32_t)(HAP_perf_get_time_us() - last);
    err = dspqueue_write(q, 0, nb_o, o, sizeof(resp), (const uint8_t *)&resp, DSPQUEUE_TIMEOUT_NONE);
    if (err)
      break;
  }
  pool_stop();
  free(g_prep_ddr);
  g_prep_ddr = NULL;
  g_prep_ddr_size = 0;
  vtcm_put();
  dspqueue_close(q);
  return err == AEE_EWOULDBLOCK ? 0 : err;
}

// compute client, HVX on, core and bus at the highest corner without scaling or sleep, for the session
static void power_up(void)
{
  HAP_power_request_t r;
  memset(&r, 0, sizeof(r));
  r.type = HAP_power_set_apptype;
  r.apptype = HAP_POWER_COMPUTE_CLIENT_CLASS;
  HAP_power_set(NULL, &r);
  memset(&r, 0, sizeof(r));
  r.type = HAP_power_set_HVX;
  r.hvx.power_up = TRUE;
  HAP_power_set(NULL, &r);
  memset(&r, 0, sizeof(r));
  r.type = HAP_power_set_DCVS_v3;
  r.dcvs_v3.set_dcvs_enable = TRUE;
  r.dcvs_v3.dcvs_enable = FALSE;
  r.dcvs_v3.set_latency = TRUE;
  r.dcvs_v3.latency = 1;
  r.dcvs_v3.set_core_params = TRUE;
  r.dcvs_v3.core_params.min_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.core_params.max_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.core_params.target_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.set_bus_params = TRUE;
  r.dcvs_v3.bus_params.min_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.bus_params.max_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.bus_params.target_corner = HAP_DCVS_VCORNER_TURBO;
  r.dcvs_v3.set_sleep_disable = TRUE;
  r.dcvs_v3.sleep_disable = HAP_DCVS_LPM_LEVEL1;
  HAP_power_set(NULL, &r);
}

int irx_hexagon_open(const char *uri, remote_handle64 *h)
{
  power_up();
  *h = 1;
  return 0;
}

int irx_hexagon_close(remote_handle64 h)
{
  return 0;
}
