/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "tpool_for.h"
#include <stdatomic.h>
#include <stdlib.h>
#include "assertions.h"
#include "task_ans.h"

// Tasks of the pool may start after all calls are done and the caller has left: whoever is last frees it.
typedef struct tpool_loop_s {
  task_ans_t ans;
  tpool_t *tpool;
  atomic_int next;
  atomic_int ready; ///< calls below this one may run
  atomic_int users;
  int n;
  void (*func)(void *arg, int i);
  void *arg;
} loop_t;

static void run(void *arg)
{
  loop_t *l = arg;
  int i = atomic_load_explicit(&l->next, memory_order_relaxed);
  while (i < atomic_load_explicit(&l->ready, memory_order_acquire)) {
    if (!atomic_compare_exchange_weak_explicit(&l->next, &i, i + 1, memory_order_relaxed, memory_order_relaxed))
      continue; // i: the current value
    l->func(l->arg, i);
    completed_task_ans(&l->ans);
    i = atomic_load_explicit(&l->next, memory_order_relaxed);
  }
}

static void leave(loop_t *l)
{
  if (atomic_fetch_sub_explicit(&l->users, 1, memory_order_acq_rel) == 1)
    free(l);
}

static void worker(void *arg)
{
  run(arg);
  leave(arg);
}

static loop_t *new_loop(tpool_t *tpool, int n, void (*func)(void *arg, int i), void *arg)
{
  loop_t *l = aligned_alloc(_Alignof(loop_t), sizeof(*l));
  AssertFatal(l, "out of memory\n");
  init_task_ans(&l->ans, n);
  l->tpool = tpool;
  atomic_init(&l->next, 0);
  atomic_init(&l->ready, 0);
  atomic_init(&l->users, 1);
  l->n = n;
  l->func = func;
  l->arg = arg;
  return l;
}

// Releases the calls below ready, with helpers more tasks for the pool
static void release(loop_t *l, int ready, int helpers)
{
  atomic_fetch_add_explicit(&l->users, helpers, memory_order_relaxed);
  atomic_store_explicit(&l->ready, ready, memory_order_release);
  for (int i = 0; i < helpers; i++)
    pushTpool(l->tpool, (task_t){.func = worker, .args = l});
}

static void finish(loop_t *l)
{
  run(l);
  if (l->n > 0) // else nobody signals the end
    join_task_ans(&l->ans);
  leave(l);
}

tpool_loop_t *tpool_loop_start(tpool_t *tpool, int n, void (*func)(void *arg, int i), void *arg)
{
  return new_loop(tpool, n, func, arg);
}

void tpool_loop_release(tpool_loop_t *l, int ready)
{
  const int threads = l->tpool ? l->tpool->len_thr : 0;
  const int calls = ready - atomic_load_explicit(&l->ready, memory_order_relaxed);
  if (threads == 0) { // now, not at the end: the caller may be waiting for something in between
    atomic_store_explicit(&l->ready, ready, memory_order_relaxed);
    run(l);
  } else if (calls > 0) {
    release(l, ready, threads < calls ? threads : calls);
  }
}

void tpool_loop_finish(tpool_loop_t *l)
{
  atomic_store_explicit(&l->ready, l->n, memory_order_release);
  finish(l);
}

void tpool_for(tpool_t *tpool, int n, void (*func)(void *arg, int i), void *arg)
{
  const int threads = tpool ? tpool->len_thr : 0;
  const int helpers = threads < n - 1 ? threads : n - 1;
  if (helpers <= 0) {
    for (int i = 0; i < n; i++)
      func(arg, i);
    return;
  }
  loop_t *l = new_loop(tpool, n, func, arg);
  release(l, n, helpers);
  finish(l);
}
