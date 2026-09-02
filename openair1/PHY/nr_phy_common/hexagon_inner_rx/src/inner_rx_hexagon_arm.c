/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * inner_rx_hexagon_arm.c — ARM side of the PUSCH inner-RX offload (stage 1).
 *
 * Mirrors nrLDPC_decoder_hexagon/src/ldpc_hexagon_arm.c: rpcmem for the shared
 * buffers, a pthread parked in the blocking worker_start FastRPC call, and
 * per-slot traffic over a dspqueue so submission costs no syscall.
 *
 * The buffers are exposed to the caller (inner_rx_hex_buffers) so OAI can run
 * nr_ulsch_extract_rbs() straight into them. Nothing is copied across the
 * boundary: at ~1.68 MB in and ~944 kB out per slot, a copy-based interface
 * would need >5 GB/s.
 *
 * Usage from the gNB:
 *     inner_rx_hex_init(...)                      once
 *     b = inner_rx_hex_buffers()                  once
 *     ... extract into b->rxFext / b->chFext, fill b->scramble ...
 *     inner_rx_hex_slot(&params)                  per slot, blocks until done
 *     ... read b->llr ...
 *     inner_rx_hex_shutdown()                     at teardown
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <time.h>

#include "rpcmem.h"
#include "dspqueue.h"
#include "inner_rx_hexagon.h"
#include "../inc/inner_rx_hexagon_queue.h"
#include "inner_rx_hexagon_arm.h"

/* worst case we allocate for: 273 PRB, 4 Rx, 2 layers, 256QAM, 14 symbols */
#define IRX_A_BL 3280u
#define IRX_A_RX 4u
#define IRX_A_LAYER 2u
#define IRX_A_QM 8u
#define IRX_A_NSYM 14u

static remote_handle64 g_hdl = (remote_handle64)-1;
static dspqueue_t g_queue = NULL;
static pthread_t g_worker;
static int g_worker_up = 0, g_rpcmem_up = 0, g_mapped = 0;
static volatile uint32_t g_dsp_error = 0;
/* Wait policy. Sleeping is the default: on a DU the calling core is L1_rx_thread's
 * and is wanted for DL TX, which is the known ARM bottleneck, so giving it back
 * for the DSP's ~2.4 ms beats shaving latency off one slot. OAI_INNERRX_SPIN=1
 * restores the busy-poll for latency measurements. */
static int g_spin_wait = 0;

/* Generous against a ~500 us slot budget, but bounded. Sized for bring-up: the
 * CDSP may be at the 19.2 MHz XO if clocks are not voted, which slows the
 * kernels by ~76x. */
#define IRX_SLOT_TIMEOUT_US 2000000u
#define IRX_START_TIMEOUT_MS 3000u
/* 256 kB: ~9x the deepest measured kernel frame (27,264 B), leaving room for the
 * skel dispatch and worker frames above it. */
#define IRX_DSP_STACK_BYTES (64u * 1024u)
/* mirrors IRX_EARLY_WAKEUP_US in the skel, for the tuning printout only */
#define IRX_EARLY_WAKEUP_HINT_US 570u

/* Without this the host passes NULL and a DSP-side fault is INVISIBLE -- the PD
 * dies and the only symptom is a response that never arrives. */
static void irx_error_cb(dspqueue_t q, AEEResult error, void *ctx)
{
  (void)q;
  (void)ctx;
  g_dsp_error = (uint32_t)error;
  fprintf(stderr, "inner_rx_hexagon: dspqueue error callback 0x%x (DSP PD fault?)\n",
          (unsigned)error);
}
static inner_rx_hex_bufs_t g_bufs;
static int g_fd_rxf = -1, g_fd_chf = -1, g_fd_scr = -1, g_fd_llr = -1, g_fd_dg = -1, g_fd_ud = -1;
static int16_t *g_diag;
/* Per-UE descriptors, one shared page for the whole batch. Sized for the maximum
 * a slot may carry; ~1 kB, so there is no reason to size it per call. */
static inner_rx_ue_desc_t *g_udesc;
#define IRX_UDESC_BYTES ((uint32_t)(INNER_RX_MAX_UE * sizeof(inner_rx_ue_desc_t)))
static uint32_t g_sz_rxf, g_sz_chf, g_sz_scr, g_sz_llr;

/* Read back the DSP's progress markers. Valid even after the PD has died,
 * because they live in the shared buffer rather than in the DSP's state. */
static void irx_dump_diag(void)
{
  if (!g_diag)
    return;
  const volatile int16_t *dg = g_diag;
  if ((uint16_t)dg[0] != INNER_RX_DIAG_MAGIC) {
    fprintf(stderr, "inner_rx_hexagon: no DSP progress marker (magic 0x%04x) -- the DSP never"
                    " entered the slot (idle spins %d: nonzero and rising means the PD is"
                    " alive and the packet never arrived; 0 means the PD is gone)\n",
            (uint16_t)dg[0], dg[8]);
    return;
  }
  static const char *pn[] = {"?", "enter", "slot_inv", "sym_loop", "llr", "demap", "descramble", "done"};
  const int ph = dg[1];
  fprintf(stderr,
          "inner_rx_hexagon: DSP reached phase %d (%s) at symbol %d, len=%d"
          " [bl=%d maxlen=%d nsym=%d nrx=%d]\n",
          ph, (ph >= 0 && ph <= 7) ? pn[ph] : "?", dg[2], dg[3], dg[4], dg[5], dg[6], dg[7]);
}

static void irx_unmap_all(void)
{
  if (!g_mapped)
    return;
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_rxf, NULL, 0);
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_chf, NULL, 0);
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_scr, NULL, 0);
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_llr, NULL, 0);
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_dg, NULL, 0);
  fastrpc_munmap(CDSP_DOMAIN_ID, g_fd_ud, NULL, 0);
  g_mapped = 0;
}

static void *worker_thread_func(void *arg)
{
  const uint64_t qid = *(const uint64_t *)arg;
  /* blocks on the DSP until it receives INNER_RX_QMSG_STOP */
  const int rc = inner_rx_hexagon_worker_start(g_hdl, qid);
  if (rc)
    fprintf(stderr, "inner_rx_hexagon: worker_start returned %d\n", rc);
  return NULL;
}

const inner_rx_hex_bufs_t *inner_rx_hex_buffers(void)
{
  return g_worker_up ? &g_bufs : NULL;
}

static int inner_rx_hex_init_body(const char *uri)
{
  if (g_worker_up)
    return 0;

  /* DO NOT ENABLE THIS. Kept as a record of a fix that does not work.
   *
   * The LLR kernels need more than the 16 kB the FastRPC invocation thread gets
   * (measured: llr64 15,616 B, llr256 27,264 B, hexagon-clang -fstack-usage), so
   * raising the thread stack is the obvious answer. It is not usable: with this
   * request the DSP still imports the queue and still completes the READY
   * handshake, but slot packets NEVER ARRIVE. Verified with
   * domain=CDSP_DOMAIN_ID and domain=-1, and separately with our own
   * qurt_thread_create() at 256 kB, which fails the same way. Priority is not
   * the cause -- the created thread inherits 192, the FastRPC default.
   *
   * The kernels have to fit 16 kB instead; see nr_inner_rx_hexagon.md §8.
   *
   * This is not tuning, it is a hard requirement. Measured frames (hexagon-clang
   * -fstack-usage, -O3 -mv73 -mhvx):
   *     inner_rx_llr64_lbest_hvx    15,616 B
   *     inner_rx_llr256_lbest_hvx   27,264 B
   * against a DEFAULT FastRPC thread stack of 16 KB. The 64QAM kernel overflows
   * once caller frames are added and the 256QAM kernel overflows outright. The
   * symptom is not a diagnostic: the PD dies, the queue response never arrives,
   * and the blocking worker_start call returns AEE_EBADSTATE -- which reads like
   * a queue problem and sent this hunt to entirely the wrong place. hexagon-sim
   * never caught it because the simulator hands out a large stack.
   *
   * The kernels keep whole L-best candidate sets live in HVX registers and spill;
   * shrinking the frames is a separate optimisation, so give the thread room. */
  {
    struct remote_rpc_thread_params tp;
    tp.domain = CDSP_DOMAIN_ID;
    tp.prio = -1;
    tp.stack_size = IRX_DSP_STACK_BYTES;
    (void)tp; /* NOT CALLED -- see the comment above */
  }

  /* rpcmem_init opens /dev/dma_heap/system so libcdsprpc can DMA the fastrpc
   * shell during remote_handle64_open. Must precede the open. */
  g_spin_wait = getenv("OAI_INNERRX_SPIN") != NULL;

  rpcmem_init();
  g_rpcmem_up = 1;

  /* "&_dom=cdsp" is REQUIRED: fastrpc >= 1.0.4 on Linux HLOS uses it to pick the
   * target domain, and the qaic-generated URI does not carry it. Without it
   * remote_handle64_open fails 0xe (AEE_ENOSUCH) even with a valid testsig --
   * the same trap the LDPC stub documents. */
  int err = inner_rx_hexagon_open(uri ? uri : inner_rx_hexagon_URI "&_dom=cdsp", &g_hdl);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: open failed 0x%x\n", err);
    goto fail_rpcmem;
  }

  g_sz_rxf = inner_rx_rxf_bytes(IRX_A_NSYM, IRX_A_RX, IRX_A_BL);
  g_sz_chf = inner_rx_chf_bytes(IRX_A_LAYER, IRX_A_RX, IRX_A_BL);
  g_sz_scr = inner_rx_llr_count(IRX_A_NSYM, IRX_A_BL, IRX_A_LAYER, IRX_A_QM) * sizeof(int16_t);
  g_sz_llr = g_sz_scr;

  g_bufs.rxFext = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_rxf);
  g_bufs.chFext = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_chf);
  g_bufs.scramble = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_scr);
  g_bufs.llr = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, g_sz_llr);
  if (!g_bufs.rxFext || !g_bufs.chFext || !g_bufs.scramble || !g_bufs.llr) {
    fprintf(stderr, "inner_rx_hexagon: rpcmem_alloc failed\n");
    goto fail_bufs;
  }
  /* UNCACHED: the diag page must be readable by ARM with no packet-driven cache
   * maintenance, because its whole purpose is to be read when no response
   * arrives. See INNER_RX_DIAG_BYTES. */
  g_diag = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_FLAG_UNCACHED, INNER_RX_DIAG_BYTES);
  if (!g_diag) {
    fprintf(stderr, "inner_rx_hexagon: diag page alloc failed\n");
    goto fail_bufs;
  }
  memset(g_diag, 0, INNER_RX_DIAG_BYTES);
  g_fd_dg = rpcmem_to_fd(g_diag);

  g_udesc = rpcmem_alloc(RPCMEM_HEAP_ID_SYSTEM, RPCMEM_DEFAULT_FLAGS, IRX_UDESC_BYTES);
  if (!g_udesc) {
    fprintf(stderr, "inner_rx_hexagon: descriptor page alloc failed\n");
    goto fail_bufs;
  }
  memset(g_udesc, 0, IRX_UDESC_BYTES);
  g_fd_ud = rpcmem_to_fd(g_udesc);

  g_fd_rxf = rpcmem_to_fd(g_bufs.rxFext);
  g_fd_chf = rpcmem_to_fd(g_bufs.chFext);
  g_fd_scr = rpcmem_to_fd(g_bufs.scramble);
  g_fd_llr = rpcmem_to_fd(g_bufs.llr);

  /* Register every buffer with the DSP. rpcmem_alloc alone is NOT enough: a
   * dspqueue packet may only reference buffers that have been fastrpc_mmap'd,
   * and referencing an unmapped one fails the WRITE with AEE_ENOSUCHMAP (0x48)
   * rather than failing here -- so the omission surfaces far from its cause. */
  const struct {
    int fd;
    void *va;
    uint32_t len;
  } maps[INNER_RX_NUM_BUFS] = {{g_fd_rxf, g_bufs.rxFext, g_sz_rxf},
                               {g_fd_chf, g_bufs.chFext, g_sz_chf},
                               {g_fd_scr, g_bufs.scramble, g_sz_scr},
                               {g_fd_llr, g_bufs.llr, g_sz_llr},
                               {g_fd_dg, g_diag, INNER_RX_DIAG_BYTES},
                               {g_fd_ud, g_udesc, IRX_UDESC_BYTES}};
  for (int i = 0; i < (int)INNER_RX_NUM_BUFS; i++) {
    err = fastrpc_mmap(CDSP_DOMAIN_ID, maps[i].fd, maps[i].va, 0, maps[i].len, FASTRPC_MAP_FD);
    if (err) {
      fprintf(stderr, "inner_rx_hexagon: fastrpc_mmap buffer %d (%u bytes) failed 0x%x\n", i,
              maps[i].len, err);
      /* unwind only what mapped, so the unwind cannot unmap what never mapped */
      for (int j = 0; j < i; j++)
        fastrpc_munmap(CDSP_DOMAIN_ID, maps[j].fd, NULL, 0);
      goto fail_bufs;
    }
  }
  g_mapped = 1;

  /* No ARM-side packet callback: we busy-poll the response, matching the LDPC
   * stub. 0/0 for the queue sizes takes the defaults. */
  err = dspqueue_create(CDSP_DOMAIN_ID, 0, 0, 0, NULL, irx_error_cb, NULL, &g_queue);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: dspqueue_create 0x%x\n", err);
    goto fail_bufs;
  }
  uint64_t qid = 0;
  if ((err = dspqueue_export(g_queue, &qid)) != 0) {
    fprintf(stderr, "inner_rx_hexagon: dspqueue_export 0x%x\n", err);
    goto fail_queue;
  }

  static uint64_t qid_store;
  qid_store = qid;
  if (pthread_create(&g_worker, NULL, worker_thread_func, &qid_store) != 0) {
    fprintf(stderr, "inner_rx_hexagon: pthread_create failed\n");
    goto fail_queue;
  }
  /* Wait for the DSP's READY packet. Until it arrives the worker has not
   * imported the queue, and submitting a slot would race the import. */
  {
    inner_rx_q_resp_t ready;
    uint32_t rflags = 0, rnb = 0, rlen = 0;
    struct timespec s0, snow;
    clock_gettime(CLOCK_MONOTONIC, &s0);
    for (;;) {
      const int rerr = dspqueue_read_noblock(g_queue, &rflags, 0, &rnb, NULL, sizeof ready, &rlen,
                                             (uint8_t *)&ready);
      if (rerr == 0) {
        if (ready.msg_type != INNER_RX_QMSG_READY) {
          fprintf(stderr, "inner_rx_hexagon: unexpected startup packet type %u\n",
                  (unsigned)ready.msg_type);
          goto fail_worker;
        }
        fprintf(stderr,
                "inner_rx_hexagon: DSP worker ready, skel v%u, clock %u Hz (%u MHz), worker prio %u\n",
                (unsigned)ready.skel_version, (unsigned)ready.dsp_clk_hz,
                (unsigned)(ready.dsp_clk_hz / 1000000u), (unsigned)ready.status);
        /* Our own VTCM is ALREADY ACQUIRED at this point -- irx_vtcm_setup() runs before
         * READY is sent, and the worker refuses to come up without it. So "free" here is
         * what is left AFTER us, and zero is NORMAL, not a failure: the query reports the
         * largest contiguous free PAGE, and LDPC on the same domain asks ~1.43 MB with
         * single_page=1 and is handed a whole 4 MB page. We still fit, because
         * irx_vtcm_setup() retries with single_page=0. Do not read a 0 here as "no VTCM"
         * and go split the two offloads across CDSP domains -- that measured 37% WORSE
         * and costs the second CDSP that 2-layer needs. */
        fprintf(stderr,
                "inner_rx_hexagon: VTCM acquired ok; domain total %u B (%.2f MB, %u pages of %u B),"
                " largest free page after us %u B (%.2f MB, %u pages of %u B)\n",
                (unsigned)ready.phase_us[0], ready.phase_us[0] / 1048576.0,
                (unsigned)ready.phase_us[3], (unsigned)ready.phase_us[2],
                (unsigned)ready.phase_us[1], ready.phase_us[1] / 1048576.0,
                (unsigned)ready.phase_us[5], (unsigned)ready.phase_us[4]);
        break;
      }
      if (rerr != AEE_EWOULDBLOCK) {
        fprintf(stderr, "inner_rx_hexagon: startup read failed 0x%x\n", (unsigned)rerr);
        goto fail_worker;
      }
      if (g_dsp_error) {
        fprintf(stderr, "inner_rx_hexagon: DSP error 0x%x during startup\n", g_dsp_error);
        goto fail_worker;
      }
      clock_gettime(CLOCK_MONOTONIC, &snow);
      const uint64_t ms = (uint64_t)(snow.tv_sec - s0.tv_sec) * 1000u
                          + (snow.tv_nsec - s0.tv_nsec) / 1000000u;
      if (ms > IRX_START_TIMEOUT_MS) {
        fprintf(stderr, "inner_rx_hexagon: DSP worker did not become ready in %u ms\n",
                (unsigned)IRX_START_TIMEOUT_MS);
        goto fail_worker;
      }
    }
  }

  g_worker_up = 1;
  return 0;

fail_worker:
  pthread_join(g_worker, NULL);

fail_queue:
  dspqueue_close(g_queue);
  g_queue = NULL;
fail_bufs:
  irx_unmap_all();
  if (g_bufs.rxFext) rpcmem_free(g_bufs.rxFext);
  if (g_bufs.chFext) rpcmem_free(g_bufs.chFext);
  if (g_bufs.scramble) rpcmem_free(g_bufs.scramble);
  if (g_bufs.llr) rpcmem_free(g_bufs.llr);
  if (g_diag) { rpcmem_free(g_diag); g_diag = NULL; }
  if (g_udesc) { rpcmem_free(g_udesc); g_udesc = NULL; }
  memset(&g_bufs, 0, sizeof g_bufs);
  inner_rx_hexagon_close(g_hdl);
  g_hdl = (remote_handle64)-1;
fail_rpcmem:
  rpcmem_deinit();
  g_rpcmem_up = 0;
  return -1;
}

/* FastRPC's helper threads inherit whatever created them. OAI reaches this
 * initialiser lazily from inside the first PUSCH slot -- that is, on
 * L1_rx_thread, which is SCHED_RR 97 pinned to a single core. pthreads default
 * to PTHREAD_INHERIT_SCHED and the CPU affinity mask is inherited
 * unconditionally, so every thread libcdsprpc creates underneath used to land at
 * RT 97 on that one core. Five of them did, and one of the five burned 63% of
 * the core in the kernel. An equal-priority wakeup does not preempt under
 * SCHED_RR, so the RX thread then had to wait out an RR peer on every DSP
 * response: measured PUSCH inner-receiver mean 11,252 us against 1,114 us when
 * spinning, with 85% of UL slots dropped (5,604 calls against 32,628).
 *
 * Running the init on a bootstrap thread with default scheduling and an
 * unrestricted affinity mask is the fix -- the helpers, and our own g_worker,
 * inherit from this thread instead. It also takes the one-shot FastRPC bring-up
 * (~11 ms) off the real-time thread. Do not inline this back into the caller,
 * and do not "simplify" it by dropping PTHREAD_EXPLICIT_SCHED: without that the
 * attr's policy is ignored and the creator's RT parameters are inherited anyway.
 *
 * Demoting the helpers after the fact with chrt/taskset reproduces the same win
 * (1,344 us, 32,423 calls), which is what confirmed the mechanism. */
struct irx_boot_arg {
  const char *uri;
  int rc;
};

static void *irx_bootstrap(void *p)
{
  struct irx_boot_arg *a = (struct irx_boot_arg *)p;
  a->rc = inner_rx_hex_init_body(a->uri);
  return NULL;
}

int inner_rx_hex_init(const char *uri)
{
  if (g_worker_up)
    return 0;

  pthread_attr_t attr;
  if (pthread_attr_init(&attr) != 0)
    return inner_rx_hex_init_body(uri);
  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
  pthread_attr_setschedpolicy(&attr, SCHED_OTHER);
  const struct sched_param sp = {.sched_priority = 0};
  pthread_attr_setschedparam(&attr, &sp);

  cpu_set_t all;
  CPU_ZERO(&all);
  const long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
  for (long i = 0; i < (ncpu > 0 ? ncpu : 1); i++)
    CPU_SET((int)i, &all);
  pthread_attr_setaffinity_np(&attr, sizeof all, &all);

  struct irx_boot_arg arg = {.uri = uri, .rc = -1};
  pthread_t boot;
  const int cerr = pthread_create(&boot, &attr, irx_bootstrap, &arg);
  pthread_attr_destroy(&attr);
  if (cerr != 0) {
    /* Non-fatal: initialising on the caller's thread is what we did before, and
     * a working offload with bad thread placement still beats no offload. */
    fprintf(stderr,
            "inner_rx_hexagon: bootstrap pthread_create failed (%d), initialising on the"
            " calling thread -- expect degraded RX timing\n",
            cerr);
    return inner_rx_hex_init_body(uri);
  }
  pthread_join(boot, NULL);
  return arg.rc;
}


int inner_rx_hex_slot_batch(const inner_rx_hex_params_t *ue, unsigned n_ue, inner_rx_hex_stats_t *st);

/* OAI_INNERRX_DUP=1 -- self-test for the multi-UE batch.
 *
 * OAI still dispatches one PUSCH PDU at a time (batching across co-scheduled UEs
 * needs the caller split into prepare/dispatch halves), so without this the
 * n_ue > 1 path would ship untested. This submits the SAME UE twice in one
 * batch, the second copy placed at offsets past the first, and checks the two
 * LLR regions come back identical -- which exercises exactly what is new: the
 * descriptor offsets and the DSP's per-UE loop.
 *
 * Needs room for two copies, so run it with a HALF-BAND allocation or smaller
 * (nr_ulsim -r 106); at full band one UE already fills the buffers, which is the
 * design point and not a failure. */
static int irx_dup_selftest(const inner_rx_hex_params_t *pp, inner_rx_hex_stats_t *st)
{
  uint32_t n_llr = 0;
  for (unsigned i = 0; i < pp->nsym; i++) {
    const uint32_t end = pp->llr_off_per_sym[i] + pp->re_per_sym[i] * pp->nb_layer * pp->mod_order;
    if (end > n_llr)
      n_llr = end;
  }
  const uint32_t rxf_el = inner_rx_rxf_bytes(pp->nsym, pp->nb_rx_ant, pp->buffer_length) / 4u;
  const uint32_t chf_el = inner_rx_chf_bytes(pp->nb_layer, pp->nb_rx_ant, pp->buffer_length) / 4u;
  static int warned = 0;
  if (2u * rxf_el * 4u > g_sz_rxf || 2u * chf_el * 4u > g_sz_chf
      || 2u * n_llr * sizeof(int16_t) > g_sz_llr) {
    if (!warned) {
      warned = 1;
      fprintf(stderr, "inner_rx_hexagon: OAI_INNERRX_DUP needs room for two copies;"
                      " this allocation fills the buffers -- use a smaller one (e.g. -r 106)."
                      " Running single-UE.\n");
    }
    return inner_rx_hex_slot_batch(pp, 1, st);
  }

  memcpy(g_bufs.rxFext + 2u * rxf_el, g_bufs.rxFext, rxf_el * 4u);
  memcpy(g_bufs.chFext + 2u * chf_el, g_bufs.chFext, chf_el * 4u);
  if (pp->has_scramble)
    memcpy(g_bufs.scramble + n_llr, g_bufs.scramble, n_llr * sizeof(int16_t));

  inner_rx_hex_params_t ue[2] = {*pp, *pp};
  ue[1].rxf_off = rxf_el;
  ue[1].chf_off = chf_el;
  ue[1].scr_off = pp->has_scramble ? n_llr : 0;
  ue[1].llr_off = n_llr;
  /* The second copy's sequence was just written, so it must be flushed even when
   * the caller left the first copy alone. */
  ue[1].scramble_refilled = pp->has_scramble;

  const int rc = inner_rx_hex_slot_batch(ue, 2, st);
  if (rc != 0)
    return rc;

  static int reported = 0;
  if (!reported) {
    reported = 1;
    const int same = memcmp(g_bufs.llr, g_bufs.llr + n_llr, n_llr * sizeof(int16_t)) == 0;
    fprintf(stderr, "inner_rx_hexagon: DUP self-test, 2 UEs x %u LLRs: %s\n", n_llr,
            same ? "IDENTICAL (multi-UE batch ok)" : "*** MISMATCH ***");
  }
  return 0;
}

int inner_rx_hex_slot(const inner_rx_hex_params_t *pp, inner_rx_hex_stats_t *st)
{
  static int dup = -1;
  if (dup < 0) {
    const char *e = getenv("OAI_INNERRX_DUP");
    dup = (e && e[0] && e[0] != '0') ? 1 : 0;
  }
  if (dup && g_worker_up)
    return irx_dup_selftest(pp, st);
  return inner_rx_hex_slot_batch(pp, 1, st);
}

int inner_rx_hex_slot_batch(const inner_rx_hex_params_t *ue, unsigned n_ue, inner_rx_hex_stats_t *st)
{
  if (!g_worker_up)
    return -1;
  if (n_ue < 1u || n_ue > INNER_RX_MAX_UE)
    return -1;

  const inner_rx_hex_params_t *pp0 = &ue[0];

  inner_rx_q_req_t req;
  memset(&req, 0, sizeof req);
  req.msg_type = INNER_RX_QMSG_SLOT;
  req.n_ue = (uint16_t)n_ue;
  /* gNB-wide, identical for every co-scheduled UE. */
  req.nb_rx_ant = pp0->nb_rx_ant;
  /* OAI_INNERRX_NOHOIST=1 tells the DSP to recompute rho/mag/swapconj per symbol
   * instead of hoisting them out of the symbol loop. Slower, same arithmetic --
   * a bisection for the slot-2 nondeterminism: if determinism returns, the fault
   * is in the shared hoisted invariants rather than the per-symbol path. */
  {
    static int nohoist = -1;
    if (nohoist < 0) {
      const char *e = getenv("OAI_INNERRX_NOHOIST");
      nohoist = (e && e[0] && e[0] != '0') ? 1 : 0;
    }
    req.chest_time = nohoist ? 0 : pp0->chest_time;
  }
  req.frame_slot = pp0->frame_slot;

  /* Fill the descriptor page and, along the way, work out how much of each
   * shared buffer this slot actually touches -- the sizes below drive the cache
   * maintenance, so over-stating them costs real time every slot. */
  uint32_t rxf = 0, chf = 0, nll = 0;
  int scramble_refilled = 0, has_scramble = 0;
  for (unsigned u = 0; u < n_ue; u++) {
    const inner_rx_hex_params_t *pp = &ue[u];
    if (pp->nsym > INNER_RX_MAX_SYM)
      return -1;
    /* Every UE must agree on what the request declares gNB-wide; a mismatch
     * would silently decode one of them against the wrong antenna count. */
    if (pp->nb_rx_ant != pp0->nb_rx_ant || pp->chest_time != pp0->chest_time)
      return -1;

    inner_rx_ue_desc_t *d = &g_udesc[u];
    memset(d, 0, sizeof *d);
    d->rxf_off = pp->rxf_off;
    d->chf_off = pp->chf_off;
    d->scr_off = pp->scr_off;
    d->llr_off = pp->llr_off;
    d->nvar = pp->nvar;
    d->length = pp->length;
    d->buffer_length = pp->buffer_length;
    d->dmrs_sym_mask = pp->dmrs_sym_mask;
    d->nb_layer = pp->nb_layer;
    d->mod_order = pp->mod_order;
    d->nsym = pp->nsym;
    d->output_shift = pp->output_shift;
    d->pattern = pp->pattern;
    d->has_scramble = pp->has_scramble;
    memcpy(d->re_per_sym, pp->re_per_sym, pp->nsym * sizeof(d->re_per_sym[0]));
    memcpy(d->llr_off_per_sym, pp->llr_off_per_sym, pp->nsym * sizeof(d->llr_off_per_sym[0]));

    const uint32_t u_rxf = pp->rxf_off * (uint32_t)sizeof(int16_t) * 2u
                           + inner_rx_rxf_bytes(pp->nsym, pp->nb_rx_ant, pp->buffer_length);
    const uint32_t u_chf = pp->chf_off * (uint32_t)sizeof(int16_t) * 2u
                           + inner_rx_chf_bytes(pp->nb_layer, pp->nb_rx_ant, pp->buffer_length);
    if (u_rxf > rxf)
      rxf = u_rxf;
    if (u_chf > chf)
      chf = u_chf;
    /* total LLRs = last symbol's offset + its own count */
    for (unsigned i = 0; i < pp->nsym; i++) {
      const uint32_t end = pp->llr_off + pp->llr_off_per_sym[i]
                           + pp->re_per_sym[i] * pp->nb_layer * pp->mod_order;
      if (end > nll)
        nll = end;
    }
    scramble_refilled |= pp->scramble_refilled;
    has_scramble |= pp->has_scramble;
  }
  if (rxf > g_sz_rxf || chf > g_sz_chf || nll * sizeof(int16_t) > g_sz_llr)
    return -1;

  struct dspqueue_buffer bufs[INNER_RX_NUM_BUFS];
  memset(bufs, 0, sizeof bufs);
  /* inputs: flush our writes so the DSP sees them; it does not write them back */
  /* FLUSH_SENDER *and* INVALIDATE_RECIPIENT. Flushing alone pushes our writes to
   * DDR but leaves the DSP holding whatever it cached for these buffers on the
   * previous slot, so it reads a MIX of stale cached lines and fresh DDR -- and
   * which lines are stale depends on eviction, i.e. on timing. That was the
   * offload's nondeterminism: the first slot after init was always reproducible
   * (nothing cached yet) and every slot after it differed run to run, in all
   * symbols at once, with magnitudes damaged more than signs. Zeroing these
   * buffers on the ARM side did not help, because the DSP was not reading them.
   * The LDPC skel, which is deterministic, has always passed both flags on its
   * input -- that was the control that pointed here. */
  /* OAI_INNERRX_NOINV=1 -- MEASUREMENT ONLY, PRODUCES WRONG LLRs.
   *
   * Drops INVALIDATE_RECIPIENT from the input buffers so the DSP reads whatever
   * it still has cached. That is precisely the bug that caused the offload's
   * original nondeterminism, so this must never be set in a real run; it exists
   * to price the invalidation, which is the dominant term in the round trip and
   * scales with rxFext (i.e. with antennas and allocation, NOT with layers).
   * Compare round-trip figures with and without, then put it back. */
  static int noinv = -1;
  if (noinv < 0) {
    const char *e = getenv("OAI_INNERRX_NOINV");
    noinv = (e && e[0] && e[0] != '0') ? 1 : 0;
    if (noinv)
      fprintf(stderr, "inner_rx_hexagon: *** OAI_INNERRX_NOINV set -- input buffers are NOT"
                      " invalidated on the DSP. LLRs WILL BE WRONG. Timing measurement only.\n");
  }
  const uint32_t in_flags = DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER
                            | (noinv ? 0u : DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT);
  bufs[0].fd = g_fd_rxf; bufs[0].ptr = g_bufs.rxFext; bufs[0].size = rxf;
  bufs[0].flags = in_flags;
  bufs[1].fd = g_fd_chf; bufs[1].ptr = g_bufs.chFext; bufs[1].size = chf;
  bufs[1].flags = in_flags;
  bufs[2].fd = g_fd_scr; bufs[2].ptr = g_bufs.scramble;
  bufs[2].size = has_scramble ? nll * sizeof(int16_t) : 0;
  /* Flush only when the caller actually rewrote the sequence. It is slot-
   * invariant, so in steady state this is a ~904 kB cache flush per slot that
   * buys nothing. */
  bufs[2].flags = scramble_refilled ? (DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER
                                           | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT)
                                        : 0;
  /* output: no flush needed on the way in, the DSP overwrites it */
  /* Declare the FULL allocation, not just nll: the DSP stamps progress markers
   * into the tail (see inner_rx_diag) and referencing memory outside the
   * declared range would fault on the DSP instead of reporting anything. */
  bufs[3].fd = g_fd_llr; bufs[3].ptr = g_bufs.llr; bufs[3].size = g_sz_llr;
  /* No flags: the DSP overwrites it, and cache maintenance for the result comes
   * back on the response packet. No REF either -- see the DSP side; a REF per
   * slot with no matching DEREF would climb without bound over a real run. */
  bufs[3].flags = 0;
  bufs[4].fd = g_fd_dg; bufs[4].ptr = g_diag; bufs[4].size = INNER_RX_DIAG_BYTES;
  bufs[4].flags = 0; /* uncached diag page: no cache maintenance, no refcount */
  /* Descriptors: rewritten every slot, so they always need flushing out and
   * invalidating on the DSP -- same reasoning as rxFext, and the same failure if
   * omitted (the DSP would decode this slot against the previous slot's
   * descriptors, which is how the offload's nondeterminism looked). */
  bufs[5].fd = g_fd_ud; bufs[5].ptr = g_udesc;
  bufs[5].size = (uint32_t)(n_ue * sizeof(inner_rx_ue_desc_t));
  bufs[5].flags = DSPQUEUE_BUFFER_FLAG_FLUSH_SENDER | DSPQUEUE_BUFFER_FLAG_INVALIDATE_RECIPIENT;

  struct timespec t_sub0, t_sub1, t_done;
  clock_gettime(CLOCK_MONOTONIC, &t_sub0);
  int err = dspqueue_write_noblock(g_queue, 0, INNER_RX_NUM_BUFS, bufs, sizeof req,
                                   (const uint8_t *)&req);
  clock_gettime(CLOCK_MONOTONIC, &t_sub1);
  if (err) {
    fprintf(stderr, "inner_rx_hexagon: write_noblock 0x%x\n", err);
    return -1;
  }

  /* Poll for the response. The DSP spins, so this is a short busy wait rather
   * than a futex sleep -- appropriate inside a slot deadline, but it means the
   * caller's core is occupied for the duration. */
  inner_rx_q_resp_t resp;
  uint32_t flags = 0, nb = 0, mlen = 0;
  struct dspqueue_buffer rb[1];
  /* SLEEP, do not spin.
   *
   * This runs on OAI's L1_rx_thread. Busy-polling here burned a whole ARM core
   * for the DSP's entire ~2.4 ms, which on a DU is the most expensive thing in
   * the slot: that core is wanted for DL TX, which is the known ARM bottleneck.
   * dspqueue_read() blocks in the kernel instead, so the scheduler can run
   * something useful, and the DSP's early wakeup (see IRX_EARLY_WAKEUP_US) hides
   * most of the wake latency.
   *
   * Still BOUNDED: if the DSP faults inside a kernel the PD dies silently and no
   * response is ever queued. The timeout turns that into a fallback to the native
   * path -- merely slow, instead of a real-time thread blocked forever. */
  if (g_spin_wait) {
    /* Spin policy: lowest latency, but occupies the calling core for the DSP's
     * entire compute. Measured ~0.7 ms/slot better than sleeping in nr_ulsim --
     * which has no other thread wanting the core, so it sees only the benefit of
     * spinning and none of its cost. Keep for latency experiments and for
     * A/B-ing on a real DU. */
    struct timespec t0, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
      err = dspqueue_read_noblock(g_queue, &flags, 1, &nb, rb, sizeof resp, &mlen, (uint8_t *)&resp);
      if (err == 0)
        break;
      if (err != AEE_EWOULDBLOCK)
        break;
      clock_gettime(CLOCK_MONOTONIC, &now);
      const uint64_t us = (uint64_t)(now.tv_sec - t0.tv_sec) * 1000000u
                          + (now.tv_nsec - t0.tv_nsec) / 1000;
      if (us > IRX_SLOT_TIMEOUT_US) {
        err = AEE_EEXPIRED;
        break;
      }
    }
  } else {
    err = dspqueue_read(g_queue, &flags, 1, &nb, rb, sizeof resp, &mlen, (uint8_t *)&resp,
                        IRX_SLOT_TIMEOUT_US);
  }
  if (err) {
    if (err == AEE_EEXPIRED)
      fprintf(stderr, "inner_rx_hexagon: no response in %u us (DSP wedged or faulted)\n",
              (unsigned)IRX_SLOT_TIMEOUT_US);
    else
      fprintf(stderr, "inner_rx_hexagon: dspqueue_read 0x%x\n", (unsigned)err);
    if (g_dsp_error)
      fprintf(stderr, "inner_rx_hexagon: DSP reported error 0x%x\n", g_dsp_error);
    irx_dump_diag();
    return -1;
  }
  /* Drain any progress packets (status 0xD0|phase) that precede the real
   * response. They only exist when the skel is built with
   * IRX_PROGRESS_PACKETS = 1, which is off by default, so this normally does not
   * loop at all -- but it must stay, or enabling them on the DSP would make ARM
   * mistake the first progress packet for the result. */
  while (resp.msg_type == INNER_RX_QMSG_DONE && (resp.status & 0xF0) == 0xD0) {
    fprintf(stderr, "inner_rx_hexagon: DSP progress phase %u sym %d\n", resp.status & 0xF,
            (int)resp.n_llr);
    err = dspqueue_read(g_queue, &flags, 1, &nb, rb, sizeof resp, &mlen, (uint8_t *)&resp,
                        IRX_SLOT_TIMEOUT_US);
    if (err) {
      fprintf(stderr, "inner_rx_hexagon: stalled after progress phase %u (0x%x)\n",
              resp.status & 0xF, (unsigned)err);
      return -1;
    }
  }

  if (resp.msg_type != INNER_RX_QMSG_DONE || resp.status != 0) {
    fprintf(stderr, "inner_rx_hexagon: slot failed, status 0x%x\n", resp.status);
    return -1;
  }
  {
    static int stat_logged = 0;
    if (!stat_logged) {
      stat_logged = 1;
      uint64_t wait_us = 0, misses = 0;
      dspqueue_get_stat(g_queue, DSPQUEUE_STAT_EARLY_WAKEUP_WAIT_TIME, &wait_us);
      dspqueue_get_stat(g_queue, DSPQUEUE_STAT_EARLY_WAKEUP_MISSES, &misses);
      fprintf(stderr, "inner_rx_hexagon: wait=%s, early wakeup hint %u us -> wait %llu us,"
                      " misses %llu\n",
              g_spin_wait ? "spin" : "sleep", (unsigned)IRX_EARLY_WAKEUP_HINT_US,
              (unsigned long long)wait_us, (unsigned long long)misses);
    }
  }

  clock_gettime(CLOCK_MONOTONIC, &t_done);
  if (st) {
#define IRX_DUS(a, b) \
  ((uint32_t)((uint64_t)((b).tv_sec - (a).tv_sec) * 1000000u + ((b).tv_nsec - (a).tv_nsec) / 1000))
    st->submit_us = IRX_DUS(t_sub0, t_sub1);
    st->wait_us = IRX_DUS(t_sub1, t_done);
#undef IRX_DUS
    st->dsp_wall_us = resp.wall_us;
    st->n_llr = resp.n_llr;
    st->skel_version = resp.skel_version;
    for (int i = 0; i < INNER_RX_NUM_PHASES; i++)
      st->phase_us[i] = resp.phase_us[i];
  }
  return 0;
}

void inner_rx_hex_shutdown(void)
{
  if (!g_worker_up)
    return;

  inner_rx_q_req_t stop;
  memset(&stop, 0, sizeof stop);
  stop.msg_type = INNER_RX_QMSG_STOP;
  dspqueue_write(g_queue, 0, 0, NULL, sizeof stop, (const uint8_t *)&stop, DSPQUEUE_TIMEOUT_NONE);
  pthread_join(g_worker, NULL);
  g_worker_up = 0;

  dspqueue_close(g_queue);
  g_queue = NULL;
  /* unmap before free: the DSP mapping must go before the ION buffer does */
  irx_unmap_all();
  rpcmem_free(g_bufs.rxFext);
  rpcmem_free(g_bufs.chFext);
  rpcmem_free(g_bufs.scramble);
  rpcmem_free(g_bufs.llr);
  if (g_diag) { rpcmem_free(g_diag); g_diag = NULL; }
  if (g_udesc) { rpcmem_free(g_udesc); g_udesc = NULL; }
  memset(&g_bufs, 0, sizeof g_bufs);
  inner_rx_hexagon_close(g_hdl);
  g_hdl = (remote_handle64)-1;
  if (g_rpcmem_up) {
    rpcmem_deinit();
    g_rpcmem_up = 0;
  }
}
