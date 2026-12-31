/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Inner-RX offload module (nr_inner_rx_offload.h, --loader.inner_rx.shlibversion _hexagon) on the compute DSPs of
 * Qualcomm SoCs: 2-layer 64/256QAM (MMSE, L-best, full ML). Everything else stays on the CPU.
 * The batches go to the DSP over a dspqueue, without a FastRPC call per slot.
 * NR_IRX_HEXAGON_DSPS: 1 (first DSP, default), 2 (both: see take_dsps()), or -2 (second DSP only)
 */

#define _GNU_SOURCE // CPU_SET
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "AEEStdErr.h"
#include "remote.h"
#include "rpcmem.h"
#include "dspqueue.h"
#include "irx_hexagon.h"
#include "irx_hexagon_msg.h"
#include "nr_inner_rx_offload.h"

#define MAX_LAYERS 4
#define MAX_CTX 8
#define MAX_DSP 2
#define NB_CH_BUF (NR_IRX_MAX_CH + NR_IRX_MAX_SYM) // the estimates, and one per symbol for the ones reordered by re_map
#define TIMEOUT_US 200000
#define MAX_REGIONS 64

#define LOG(...) fprintf(stderr, "inner_rx_hexagon: " __VA_ARGS__)

typedef struct {
  void *p;
  int fd;
  uint32_t size;
} shm_t;

struct nr_irx_ctx {
  shm_t buf[IRX_HEX_NUM_BUFS];
  uint16_t *remap;
  int busy;
};

typedef struct {
  int domain;
  remote_handle64 h;
  dspqueue_t q;
  uint64_t qid;
  pthread_t th;
  bool up;
  bool warned;
  uint32_t ns_per_re; // of the last batch
} dsp_t;

// alloc_host memory: rxdataF and codeword LLRs, read and written by the DSPs in place; stays across shutdown
static shm_t region[MAX_REGIONS];
static dsp_t dsp[MAX_DSP];
static int nb_dsp;
static struct nr_irx_ctx ctx[MAX_CTX];
static int nb_ctx, max_rx;
static uint32_t stride;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t seq;
static struct {
  pthread_mutex_t lock;
  pthread_cond_t cond;
  unsigned int next, serving; // tickets
  int busy; // mask of DSPs
} sched = {.lock = PTHREAD_MUTEX_INITIALIZER, .cond = PTHREAD_COND_INITIALIZER};
// statistics, under sched.lock; times in us
static struct {
  uint64_t n, shared, rx_direct, llr_direct, wall, queue, submit, copy, dsp_n[MAX_DSP], dsp[MAX_DSP], busy[MAX_DSP];
} st;

static uint64_t now_us(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec * 1000000ull + t.tv_nsec / 1000;
}

static int shm_map(const shm_t *b)
{
  for (int d = 0; d < nb_dsp; d++) {
    const int e = fastrpc_mmap(dsp[d].domain, b->fd, b->p, 0, b->size, FASTRPC_MAP_FD);
    if (e && e != AEE_EALREADY) // the LDPC module maps the LLRs too
      return -1;
  }
  return 0;
}

static int shm_alloc(shm_t *b, uint32_t size)
{
  b->size = (size + 4095) & ~4095u;
  b->p = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, b->size);
  if (!b->p)
    return -1;
  b->fd = rpcmem_to_fd(b->p);
  if (b->fd < 0 || shm_map(b))
    return -1;
  memset(b->p, 0, b->size);
  return 0;
}

static void shm_free(shm_t *b)
{
  if (!b->p)
    return;
  for (int d = 0; d < nb_dsp; d++)
    fastrpc_munmap(dsp[d].domain, b->fd, NULL, 0);
  rpcmem_free(b->p);
  b->p = NULL;
}

// the region with all of [p, p + bytes), or NULL
static const shm_t *region_of(const void *p, size_t bytes)
{
  for (int i = 0; i < MAX_REGIONS; i++)
    if (region[i].p && (const uint8_t *)p >= (uint8_t *)region[i].p
        && (const uint8_t *)p + bytes <= (uint8_t *)region[i].p + region[i].size)
      return &region[i];
  return NULL;
}

static void *worker(void *arg) // blocks in the DSP until the stop message
{
  dsp_t *d = arg;
  const int e = irx_hexagon_worker(d->h, d->qid);
  if (e)
    LOG("worker of domain %d returned 0x%x\n", d->domain, (unsigned)e);
  return NULL;
}

static int dsp_open(dsp_t *d, int domain)
{
  d->domain = domain;
  int e = irx_hexagon_open(domain == CDSP1_DOMAIN_ID ? irx_hexagon_URI CDSP1_DOMAIN : irx_hexagon_URI CDSP_DOMAIN, &d->h);
  if (e) {
    LOG("open of domain %d failed: 0x%x\n", domain, (unsigned)e);
    return -1;
  }
  if ((e = dspqueue_create(domain, 0, 0, 0, NULL, NULL, NULL, &d->q)) || (e = dspqueue_export(d->q, &d->qid))
      || (e = pthread_create(&d->th, NULL, worker, d))) {
    LOG("queue of domain %d failed: 0x%x\n", domain, (unsigned)e);
    irx_hexagon_close(d->h);
    return -1;
  }
  d->up = true;
  return 0;
}

int nr_irx_shutdown(void)
{
  if (st.n) {
    LOG("%lu batches, %lu on both DSPs, RX in place %lu, LLRs in place %lu: %lu us, of which waiting for a DSP %lu, "
        "submit %lu, copy of the LLRs %lu\n",
        st.n,
        st.shared,
        st.rx_direct,
        st.llr_direct,
        st.wall / st.n,
        st.queue / st.n,
        st.submit / st.n,
        st.copy / st.n);
    for (int d = 0; d < nb_dsp; d++)
      if (st.dsp_n[d])
        LOG("domain %d: %lu batches, %lu us, %.1f threads\n",
            dsp[d].domain,
            st.dsp_n[d],
            st.dsp[d] / st.dsp_n[d],
            st.dsp[d] ? (double)st.busy[d] / st.dsp[d] : 0);
  }
  memset(&st, 0, sizeof(st));
  for (int d = 0; d < nb_dsp; d++) {
    if (!dsp[d].up)
      continue;
    const irx_hex_req_t r = {.type = IRX_HEX_MSG_STOP};
    dspqueue_write(dsp[d].q, 0, 0, NULL, sizeof(r), (const uint8_t *)&r, 1000000);
    pthread_join(dsp[d].th, NULL);
  }
  for (int c = 0; c < MAX_CTX; c++) {
    for (int b = 0; b < IRX_HEX_NUM_BUFS; b++)
      shm_free(&ctx[c].buf[b]);
    free(ctx[c].remap);
  }
  for (int i = 0; i < MAX_REGIONS; i++)
    for (int d = 0; d < nb_dsp && region[i].p; d++)
      fastrpc_munmap(dsp[d].domain, region[i].fd, NULL, 0);
  memset(ctx, 0, sizeof(ctx));
  for (int d = 0; d < nb_dsp; d++)
    if (dsp[d].up) {
      dspqueue_close(dsp[d].q);
      irx_hexagon_close(dsp[d].h);
    }
  memset(dsp, 0, sizeof(dsp));
  nb_dsp = nb_ctx = 0;
  return 0;
}

static struct {
  uint32_t re;
  int rx, ctx, ret;
} init_arg;

static void *init_body(void *arg)
{
  (void)arg;
  init_arg.ret = -1;
  // exported by libcdsprpc.so of the target, not by the one the SDK links with
  void (*rpc_init)(void) = (void (*)(void))dlsym(RTLD_DEFAULT, "rpcmem_init");
  if (rpc_init)
    rpc_init();
  const char *e = getenv("NR_IRX_HEXAGON_DSPS");
  const int want = e ? atoi(e) : 1;
  if (dsp_open(&dsp[0], want == -2 ? CDSP1_DOMAIN_ID : CDSP_DOMAIN_ID))
    return NULL;
  nb_dsp = 1;
  if (want == 2 && dsp_open(&dsp[1], CDSP1_DOMAIN_ID) == 0)
    nb_dsp = 2;
  for (int i = 0; i < MAX_REGIONS; i++)
    if (region[i].p && shm_map(&region[i])) {
      LOG("mapping of the PHY buffers failed\n");
      nr_irx_shutdown();
      return NULL;
    }
  stride = (init_arg.re + 63) & ~63u; // vector-aligned rows
  max_rx = init_arg.rx > 8 ? 8 : init_arg.rx;
  nb_ctx = init_arg.ctx > MAX_CTX ? MAX_CTX : init_arg.ctx;
  const uint32_t llr = stride * MAX_LAYERS * 8 * sizeof(int16_t);
  for (int c = 0; c < nb_ctx; c++) {
    shm_t *b = ctx[c].buf;
    ctx[c].remap = malloc(NR_IRX_MAX_SYM * stride * sizeof(uint16_t));
    // 128 bytes past the end: the unaligned vector loads of the last REs
    if (!ctx[c].remap || shm_alloc(&b[IRX_HEX_BUF_RX], NR_IRX_MAX_SYM * max_rx * stride * sizeof(c16_t) + 256)
        || shm_alloc(&b[IRX_HEX_BUF_CH], NB_CH_BUF * MAX_LAYERS * max_rx * stride * sizeof(c16_t) + 256)
        || shm_alloc(&b[IRX_HEX_BUF_CTL], sizeof(irx_hex_ctl_t) + NR_IRX_MAX_SYM * stride * MAX_LAYERS + 256)
        || shm_alloc(&b[IRX_HEX_BUF_LLR], NR_IRX_MAX_SYM * llr)) {
      LOG("shared memory of context %d failed\n", c);
      nr_irx_shutdown();
      return NULL;
    }
  }
  LOG("%d DSP(s), %d contexts, %u REs x %d Rx\n", nb_dsp, nb_ctx, stride, max_rx);
  init_arg.ret = 0;
  return NULL;
}

int nr_irx_init(uint32_t max_re_per_symbol, int max_nb_rx, int contexts)
{
  // the helper threads of FastRPC inherit the scheduling of their creator: not the real-time priority and the core of a
  // PHY thread
  init_arg.re = max_re_per_symbol;
  init_arg.rx = max_nb_rx;
  init_arg.ctx = contexts;
  pthread_attr_t a;
  pthread_attr_init(&a);
  pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
  pthread_attr_setschedpolicy(&a, SCHED_OTHER);
  cpu_set_t all;
  CPU_ZERO(&all);
  for (long i = 0; i < sysconf(_SC_NPROCESSORS_ONLN); i++)
    CPU_SET(i, &all);
  pthread_attr_setaffinity_np(&a, sizeof(all), &all);
  pthread_t t;
  if (pthread_create(&t, &a, init_body, NULL))
    init_body(NULL);
  else
    pthread_join(t, NULL);
  pthread_attr_destroy(&a);
  return init_arg.ret;
}

bool nr_irx_supported(int nb_layers, int nb_rx, int mod_order, int detector)
{
  return nb_layers >= 2 && nb_layers <= 4 && nb_rx <= max_rx && (nb_layers == 2 || nb_rx <= 4) && (mod_order == 6 || mod_order == 8)
         && (detector == NR_IRX_DET_MMSE || detector == NR_IRX_DET_LBEST || detector == NR_IRX_DET_ML);
}

nr_irx_ctx_t *nr_irx_acquire(void)
{
  nr_irx_ctx_t *r = NULL;
  pthread_mutex_lock(&lock);
  for (int c = 0; c < nb_ctx && !r; c++)
    if (!ctx[c].busy) {
      r = &ctx[c];
      r->busy = 1;
    }
  pthread_mutex_unlock(&lock);
  return r;
}

void nr_irx_release(nr_irx_ctx_t *x)
{
  pthread_mutex_lock(&lock);
  x->busy = 0;
  pthread_mutex_unlock(&lock);
}

void *nr_irx_staging(nr_irx_ctx_t *x, int k, int which)
{
  switch (which) {
    case NR_IRX_STAGING_RX:
      return (c16_t *)x->buf[IRX_HEX_BUF_RX].p + (size_t)k * max_rx * stride;
    case NR_IRX_STAGING_CH:
      return (c16_t *)x->buf[IRX_HEX_BUF_CH].p + (size_t)k * MAX_LAYERS * max_rx * stride;
    case NR_IRX_STAGING_REMAP:
      return x->remap + (size_t)k * stride;
    case NR_IRX_STAGING_SCRAMBLE:
      return ((irx_hex_ctl_t *)x->buf[IRX_HEX_BUF_CTL].p)->scramble;
    default:
      return NULL;
  }
}

/* The DSPs for one slot, in the order of arrival. Both, with the symbols shared, if both are idle and no other slot is waiting:
 * the shortest time, unless there is nothing to share (split false). Otherwise the one that is free, so that slots run side by side
 * when they come in faster than they are processed. Returns a mask. */
static int take_dsps(bool split)
{
  pthread_mutex_lock(&sched.lock);
  const unsigned int ticket = sched.next++;
  const int all = (1 << nb_dsp) - 1;
  while (sched.serving != ticket || sched.busy == all)
    pthread_cond_wait(&sched.cond, &sched.lock);
  sched.serving++;
  const int idle = all & ~sched.busy;
  const int mask = split && idle == all && sched.next == sched.serving ? all : idle & -idle;
  sched.busy |= mask;
  pthread_cond_broadcast(&sched.cond);
  pthread_mutex_unlock(&sched.lock);
  return mask;
}

static void give_dsps(int mask)
{
  pthread_mutex_lock(&sched.lock);
  sched.busy &= ~mask;
  pthread_cond_broadcast(&sched.cond);
  pthread_mutex_unlock(&sched.lock);
}

// re: the REs given to each DSP
static int wait_batch(int mask, uint32_t want, uint64_t t0, const uint32_t *re, uint32_t *wall, uint32_t *busy)
{
  int ret = 0;
  // asleep for most of the time that the DSPs took for the last REs, then polling
  uint32_t nap = 0;
  for (int d = 0; d < nb_dsp; d++)
    if (mask & (1 << d)) {
      const uint32_t n = (uint64_t)dsp[d].ns_per_re * re[d] * 3 / 4000;
      nap = n > nap ? n : nap;
    }
  if (nap > 100) {
    const struct timespec ts = {0, nap * 1000};
    clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, NULL);
  }
  for (int d = 0; d < nb_dsp; d++) {
    while (mask & (1 << d)) {
      irx_hex_resp_t r = {0};
      struct dspqueue_buffer b[IRX_HEX_NUM_BUFS];
      uint32_t flags, nb = 0, len = 0;
      const int e = dspqueue_read_noblock(dsp[d].q, &flags, IRX_HEX_NUM_BUFS, &nb, b, sizeof(r), &len, (uint8_t *)&r);
      if (e == AEE_EWOULDBLOCK) {
        if (now_us() - t0 > TIMEOUT_US) {
          LOG("no answer from domain %d\n", dsp[d].domain);
          dsp[d].ns_per_re = 0;
          ret = -1;
          break;
        }
        for (int i = 0; i < 50; i++)
          __asm__ __volatile__("yield");
        continue;
      }
      if (e) {
        LOG("queue of domain %d: 0x%x\n", dsp[d].domain, (unsigned)e);
        ret = -1;
        break;
      }
      if (r.seq != want) // the answer to a batch given up before
        continue;
      if (r.status || r.version != IRX_HEX_VERSION) {
        LOG("domain %d: status 0x%x, version %u\n", dsp[d].domain, (unsigned)r.status, r.version);
        ret = -1;
      }
      dsp[d].ns_per_re = re[d] && !ret ? (uint64_t)r.wall_us * 1000 / re[d] : 0;
      wall[d] = r.wall_us;
      busy[d] = r.busy_us;
      if (!r.vtcm && !dsp[d].warned) {
        dsp[d].warned = true;
        LOG("domain %d: no VTCM, slower\n", dsp[d].domain);
      }
      break;
    }
  }
  return ret;
}

// rxdataF the DSPs can read: one region with equally spaced antennas. The symbols with REs left out are gathered all the same
static const shm_t *rx_in_place(const nr_irx_sym_t *sym, int nsym, int nb_rx, uint32_t *row)
{
  const shm_t *g = NULL;
  ptrdiff_t d = 0;
  for (int s = 0; s < nsym; s++) {
    const nr_irx_sym_t *m = &sym[s];
    if (m->re_map || !m->rx_ant[0])
      continue;
    if (!g)
      d = nb_rx > 1 ? m->rx_ant[1] - m->rx_ant[0] : m->length;
    if (d <= 0 || d > UINT32_MAX / 8 / sizeof(c16_t))
      return NULL;
    for (int a = 1; a < nb_rx; a++)
      if (m->rx_ant[a] != m->rx_ant[0] + a * d)
        return NULL;
    // 128 bytes past the end: the unaligned vector loads of the last REs
    const shm_t *h = region_of(m->rx_ant[0], sizeof(c16_t) * ((nb_rx - 1) * d + m->length) + 128);
    if (!h || (g && h != g))
      return NULL;
    g = h;
  }
  *row = d;
  return g;
}

// LLRs written in place: codeword slices one after the other in a region, with room for one more symbol behind them
static const shm_t *llr_in_place(const nr_irx_sym_t *sym, int nsym, int llr_re, uint32_t *spare)
{
  const shm_t *g = region_of(sym[0].llr_cw, 1);
  if (!g)
    return NULL;
  uint32_t longest = 0;
  const int16_t *p = sym[0].llr_cw;
  for (int s = 0; s < nsym; s++) {
    if (sym[s].llr_cw != p)
      return NULL;
    p += (size_t)sym[s].length * llr_re;
    longest = sym[s].length > longest ? sym[s].length : longest;
  }
  *spare = (p - (int16_t *)g->p + IRX_HEX_ALIGN / 2 - 1) & ~(IRX_HEX_ALIGN / 2 - 1);
  return ((size_t)*spare + (size_t)longest * llr_re) * sizeof(int16_t) <= g->size ? g : NULL;
}

// bytes [from, to) of a buffer, whole cache lines
static void part(struct dspqueue_buffer *b, const shm_t *m, uint32_t from, uint32_t to, uint32_t flags)
{
  from &= ~(IRX_HEX_ALIGN - 1);
  to = (to + IRX_HEX_ALIGN - 1) & ~(IRX_HEX_ALIGN - 1);
  to = to < m->size ? to : m->size;
  *b = (struct dspqueue_buffer){.fd = m->fd, .size = to - from, .offset = from, .flags = flags, .ptr = (uint8_t *)m->p + from};
}

// the part of the RX buffer (in_place: of rxdataF) with the first nb_rows antennas of symbols s0 .. s1 - 1; 0 if there is none
static int rx_range(const irx_hex_ctl_t *ctl, int s0, int s1, bool in_place, int nb_rows, uint32_t *from, uint32_t *to)
{
  *from = UINT32_MAX;
  *to = 0;
  for (int s = s0; s < s1; s++) {
    const irx_hex_sym_t *m = &ctl->sym[s];
    if ((bool)m->in_place != in_place)
      continue;
    const uint32_t e = m->rx + (nb_rows - 1) * m->stride + m->length;
    *from = m->rx < *from ? m->rx : *from;
    *to = e > *to ? e : *to;
  }
  return *to > 0;
}

int nr_irx_run(nr_irx_ctx_t *x, const nr_irx_sym_t *sym, int nsym, const nr_irx_params_t *p)
{
  if (nsym < 1 || nsym > NR_IRX_MAX_SYM || !nr_irx_supported(p->nb_layers, p->nb_rx, p->mod_order, p->detector))
    return -1;
  shm_t buf[IRX_HEX_NUM_BUFS];
  memcpy(buf, x->buf, sizeof(buf));
  const int llr_re = p->nb_layers * p->mod_order;
  uint32_t row = 0, spare = 0;
  const shm_t *rxd = rx_in_place(sym, nsym, p->nb_rx, &row), *llrd = llr_in_place(sym, nsym, llr_re, &spare);
  if (llrd)
    buf[IRX_HEX_BUF_LLR] = *llrd;
  irx_hex_ctl_t *ctl = buf[IRX_HEX_BUF_CTL].p;
  const int nr = p->nb_layers * p->nb_rx;
  uint32_t re = 0, total = 0, bits = 0, ch_end = 0;
  int extra = 0, of[NR_IRX_MAX_SYM]; // the symbol an entry of the reordered estimates was made for
  for (int s = 0; s < nsym; s++) {
    const nr_irx_sym_t *m = &sym[s];
    irx_hex_sym_t *o = &ctl->sym[s];
    if (m->length > stride)
      return -1;
    uint32_t rx, rs;
    const bool direct = rxd && m->rx_ant[0] && !m->re_map;
    if (direct) {
      rx = m->rx_ant[0] - (c16_t *)rxd->p;
      rs = row;
    } else if (m->rx_ant[0]) { // gathered here
      rx = s * max_rx * stride;
      rs = stride;
      for (int a = 0; a < p->nb_rx; a++) {
        c16_t *dst = (c16_t *)buf[IRX_HEX_BUF_RX].p + rx + (size_t)a * rs;
        if (!m->re_map)
          memcpy(dst, m->rx_ant[a], sizeof(*dst) * m->length);
        else
          for (uint32_t i = 0; i < m->length; i++)
            dst[i] = m->rx_ant[a][m->re_map[i]];
      }
    } else {
      rx = m->rxF - (c16_t *)buf[IRX_HEX_BUF_RX].p;
      rs = m->stride;
    }
    c16_t *base = buf[IRX_HEX_BUF_CH].p;
    uint32_t ch = m->chF - base, cs = m->ch_stride;
    if (m->re_map) { // the estimates in the order of the extracted REs, shared by the symbols with the same map
      int e = 0;
      while (e < extra
             && !(sym[of[e]].chF == m->chF && sym[of[e]].length == m->length
                  && !memcmp(sym[of[e]].re_map, m->re_map, m->length * sizeof(uint16_t))))
        e++;
      ch = (size_t)(NR_IRX_MAX_CH + e) * MAX_LAYERS * max_rx * stride;
      cs = stride;
      if (e == extra) {
        of[extra++] = s;
        for (int r = 0; r < nr; r++)
          for (uint32_t i = 0; i < m->length; i++)
            base[ch + (size_t)r * stride + i] = m->chF[(size_t)r * m->ch_stride + m->re_map[i]];
      }
    }
    *o = (irx_hex_sym_t){.rx = rx,
                         .in_place = direct,
                         .ch = ch,
                         .llr = llrd ? m->llr_cw - (int16_t *)llrd->p : total,
                         .scr_bit = m->scramble_offset,
                         .length = m->length,
                         .stride = rs,
                         .ch_stride = cs,
                         .cpe_r = m->cpe.r,
                         .cpe_i = m->cpe.i};
    const uint32_t n = m->length * p->nb_layers * p->mod_order;
    total += (n + IRX_HEX_ALIGN / 2 - 1) & ~(IRX_HEX_ALIGN / 2 - 1);
    bits = m->scramble_offset + n > bits ? m->scramble_offset + n : bits;
    const uint32_t ce = ch + nr * cs;
    ch_end = ce > ch_end ? ce : ch_end;
    re += m->length;
  }
  if (sym[0].scramble && sym[0].scramble != ctl->scramble)
    memcpy(ctl->scramble, sym[0].scramble, (bits + 31) / 32 * 4);

  const uint32_t ch_bytes = ch_end * sizeof(c16_t), ctl_bytes = sizeof(irx_hex_ctl_t) + (bits + 31) / 32 * 4 + 8;
  const uint64_t t0 = now_us();
  const int mask = take_dsps(nsym > 1);
  const uint64_t t1 = now_us();
  const uint32_t my_seq = __sync_add_and_fetch(&seq, 1);

  // two DSPs: the symbols split where half of the REs are done
  int moved = -1;
  int first[MAX_DSP + 1] = {0, mask & 1 ? nsym : 0, nsym};
  uint32_t dsp_re[MAX_DSP] = {mask & 1 ? re : 0, mask & 2 ? re : 0};
  if (mask == 3) {
    uint32_t acc = 0;
    int s = 0;
    while (s < nsym - 1 && acc + sym[s].length / 2 < re / 2)
      acc += sym[s++].length;
    first[1] = s;
    dsp_re[0] = acc;
    dsp_re[1] = re - acc;
    if (llrd && s > 0 && (ctl->sym[s].llr & (IRX_HEX_ALIGN / 2 - 1))) {
      // the DSPs would share a cache line: the last symbol of the first one goes behind the codeword, and is copied below
      moved = s - 1;
      ctl->sym[moved].llr = spare;
    }
  }
  int ret = 0;
  bool flushed = false;
  int sent = 0;
  for (int d = 0; d < nb_dsp && ret == 0; d++) {
    if (!(mask & (1 << d)))
      continue;
    const int s0 = first[d], s1 = first[d + 1];
    // the caches of the CPU are written back; the DSP only writes the LLRs
    const uint32_t in = DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT;
    struct dspqueue_buffer b[IRX_HEX_MAX_PART] = {0};
    int nb = 0;
    part(&b[nb++], &buf[IRX_HEX_BUF_CH], 0, ch_bytes, flushed ? DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT : in);
    part(&b[nb++], &buf[IRX_HEX_BUF_CTL], 0, ctl_bytes, flushed ? DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT : in);
    const int l1 = moved >= 0 && moved == s1 - 1 ? s1 - 1 : s1; // the symbols before the moved one
    if (l1 > s0)
      part(&b[nb++],
           &buf[IRX_HEX_BUF_LLR],
           ctl->sym[s0].llr * sizeof(int16_t),
           (ctl->sym[l1 - 1].llr + sym[l1 - 1].length * llr_re) * sizeof(int16_t),
           0);
    if (l1 < s1)
      part(&b[nb++], &buf[IRX_HEX_BUF_LLR], spare * sizeof(int16_t), (spare + sym[moved].length * llr_re) * sizeof(int16_t), 0);
    const int nb_llr = nb - 2;
    uint32_t from, to;
    // gathered or staged: all antennas of the symbols, one symbol after the other
    const int nb_staged = rx_range(ctl, s0, s1, false, p->nb_rx, &from, &to);
    if (nb_staged)
      part(&b[nb++], &buf[IRX_HEX_BUF_RX], from * sizeof(c16_t), to * sizeof(c16_t), in);
    // in place: the symbols of each antenna
    const int nb_rxdataF = rx_range(ctl, s0, s1, true, 1, &from, &to) ? p->nb_rx : 0;
    for (int a = 0; a < nb_rxdataF; a++)
      part(&b[nb++], rxd, (from + a * row) * sizeof(c16_t), (to + a * row) * sizeof(c16_t), in);
    flushed = true;
    const irx_hex_req_t r = {.type = IRX_HEX_MSG_BATCH,
                             .seq = my_seq,
                             .sym0 = first[d],
                             .nsym = first[d + 1] - first[d],
                             .nb_layers = p->nb_layers,
                             .nb_rx = p->nb_rx,
                             .mod_order = p->mod_order,
                             .detector = p->detector,
                             .has_scramble = sym[0].scramble != NULL,
                             .nb_llr = nb_llr,
                             .nb_rx_staged = nb_staged,
                             .nb_rxdataF = nb_rxdataF,
                             .output_shift = p->output_shift,
                             .lambda = p->lambda};
    const int e = dspqueue_write_noblock(dsp[d].q, 0, nb, b, sizeof(r), (const uint8_t *)&r);
    if (e) {
      LOG("submission to domain %d: 0x%x\n", dsp[d].domain, (unsigned)e);
      ret = -1;
    } else {
      sent |= 1 << d;
    }
  }
  uint32_t wall[MAX_DSP] = {0}, busy[MAX_DSP] = {0};
  const uint64_t t2 = now_us();
  if (sent && wait_batch(sent, my_seq, t2, dsp_re, wall, busy))
    ret = -1;
  give_dsps(mask);
  const uint64_t t3 = now_us();
  if (ret == 0)
    for (int s = llrd ? moved : 0; s >= 0 && s < (llrd ? moved + 1 : nsym); s++)
      memcpy(sym[s].llr_cw, (int16_t *)buf[IRX_HEX_BUF_LLR].p + ctl->sym[s].llr, sym[s].length * llr_re * sizeof(int16_t));
  const uint64_t t4 = now_us();
  pthread_mutex_lock(&sched.lock);
  st.n++;
  st.shared += mask == 3;
  st.rx_direct += rxd != NULL;
  st.llr_direct += llrd != NULL;
  st.wall += t4 - t0;
  st.queue += t1 - t0;
  st.submit += t2 - t1;
  st.copy += t4 - t3;
  for (int d = 0; d < nb_dsp; d++) {
    st.dsp_n[d] += (mask >> d) & 1;
    st.dsp[d] += wall[d];
    st.busy[d] += busy[d];
  }
  pthread_mutex_unlock(&sched.lock);
  return ret;
}

int nr_irx_register_host(const void *p, size_t size)
{
  return region_of(p, size) ? 0 : 1;
}

// slots of different contexts run side by side (take_dsps())
bool nr_irx_parallel(void)
{
  return true;
}

void *nr_irx_alloc_host(size_t size)
{
  pthread_mutex_lock(&lock);
  void *p = NULL;
  for (int i = 0; i < MAX_REGIONS && !p; i++)
    if (!region[i].p) {
      if (shm_alloc(&region[i], size + 256))
        shm_free(&region[i]);
      p = region[i].p;
      break;
    }
  pthread_mutex_unlock(&lock);
  return p;
}

int nr_irx_free_host(void *p)
{
  pthread_mutex_lock(&lock);
  int ret = -1;
  for (int i = 0; i < MAX_REGIONS && ret; i++)
    if (p && region[i].p == p) {
      shm_free(&region[i]);
      ret = 0;
    }
  pthread_mutex_unlock(&lock);
  return ret;
}
