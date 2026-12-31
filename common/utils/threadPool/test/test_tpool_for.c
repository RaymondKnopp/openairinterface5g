/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

// tpool_for(): every index once, all done on return, also when the pool is busy or missing

#include <stdatomic.h>
#include <stdio.h>
#include <unistd.h>
#include "assertions.h"
#include "log.h"
#include "task_ans.h"
#include "tpool_for.h"

#define MAX_N 40

static void count(void *arg, int i)
{
  atomic_int *calls = arg;
  if (i % 7 == 0)
    usleep(20);
  atomic_fetch_add(&calls[i], 1);
}

static void check(tpool_t *pool, int n)
{
  atomic_int calls[MAX_N] = {0};
  tpool_for(pool, n, count, calls);
  for (int i = 0; i < MAX_N; i++)
    AssertFatal(calls[i] == (i < n), "n %d: index %d called %d times\n", n, i, calls[i]);
}

// calls released step by step, each only after what the caller wrote for it
typedef struct {
  int input[MAX_N];
  atomic_int calls[MAX_N];
} steps_t;

static void step(void *arg, int i)
{
  steps_t *s = arg;
  AssertFatal(s->input[i] == i + 1, "index %d called before its release\n", i);
  count(s->calls, i);
}

static void check_loop(tpool_t *pool, int n, int inc)
{
  steps_t s = {0};
  tpool_loop_t *l = tpool_loop_start(pool, n, step, &s);
  for (int i = 0; i < n; i++) {
    s.input[i] = i + 1;
    if (i % inc == inc - 1)
      tpool_loop_release(l, i + 1);
  }
  tpool_loop_finish(l);
  for (int i = 0; i < MAX_N; i++)
    AssertFatal(s.calls[i] == (i < n), "loop n %d step %d: index %d called %d times\n", n, inc, i, s.calls[i]);
}

typedef struct {
  atomic_bool release;
  task_ans_t ans;
} block_t;

static void block(void *arg)
{
  block_t *b = arg;
  while (!b->release)
    usleep(100);
  completed_task_ans(&b->ans);
}

int main(void)
{
  logInit();
  tpool_t none, pool;
  initNamedTpool("n", &none, false, "none");
  initFloatingCoresTpool(3, &pool, false, "pool");
  for (int k = 0; k < 500; k++)
    for (int n = 0; n <= MAX_N; n += 1 + n / 4)
      check(&pool, n);
  for (int k = 0; k < 500; k++)
    for (int n = 0; n <= MAX_N; n += 1 + n / 4)
      check_loop(&pool, n, 1 + k % 5);
  check_loop(NULL, MAX_N, 3);
  check_loop(&none, MAX_N, 1);
  check(NULL, MAX_N);
  check(&none, MAX_N);

  // all threads of the pool busy: the caller does the work
  block_t b = {.release = false};
  init_task_ans(&b.ans, 3);
  for (int i = 0; i < 3; i++)
    pushTpool(&pool, (task_t){.func = block, .args = &b});
  for (int k = 0; k < 10; k++)
    check(&pool, MAX_N);
  b.release = true;
  join_task_ans(&b.ans);

  check(&pool, MAX_N);
  abortTpool(&pool);
  abortTpool(&none);
  printf("passed\n");
  return 0;
}
