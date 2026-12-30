/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "tpool_for.h"
#include <stdatomic.h>
#include <stdlib.h>
#include "assertions.h"
#include "task_ans.h"

// Tasks of the pool may start after all calls are done and the caller has left: whoever is last frees it.
typedef struct {
  task_ans_t ans;
  atomic_int next;
  atomic_int users;
  int n;
  void (*func)(void *arg, int i);
  void *arg;
} loop_t;

static void run(void *arg)
{
  loop_t *l = arg;
  int i;
  while ((i = atomic_fetch_add_explicit(&l->next, 1, memory_order_relaxed)) < l->n) {
    l->func(l->arg, i);
    completed_task_ans(&l->ans);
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

void tpool_for(tpool_t *tpool, int n, void (*func)(void *arg, int i), void *arg)
{
  const int threads = tpool ? tpool->len_thr : 0;
  const int helpers = threads < n - 1 ? threads : n - 1;
  if (helpers <= 0) {
    for (int i = 0; i < n; i++)
      func(arg, i);
    return;
  }
  loop_t *l = aligned_alloc(_Alignof(loop_t), sizeof(*l));
  AssertFatal(l, "out of memory\n");
  init_task_ans(&l->ans, n);
  atomic_init(&l->next, 0);
  atomic_init(&l->users, helpers + 1);
  l->n = n;
  l->func = func;
  l->arg = arg;
  for (int i = 0; i < helpers; i++)
    pushTpool(tpool, (task_t){.func = worker, .args = l});
  run(l);
  join_task_ans(&l->ans);
  leave(l);
}
