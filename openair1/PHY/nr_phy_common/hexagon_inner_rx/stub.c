/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * stub.c — the handful of OAI symbols gen_vectors links against but never calls.
 *
 * gen_vectors pulls in the REAL production kernels (nr_channel_compensation.c,
 * nr_compute_llr.c, ...) so its golden output is exactly what the gNB computes.
 * Those objects reference OAI's logging and DFT machinery, none of which is
 * reachable from the code paths gen_vectors exercises. Stubbing beats linking
 * the whole PHY.
 *
 * These abort rather than return quietly: if a future kernel change makes one
 * of them reachable, the golden would be silently wrong, and a crash in the
 * generator is far cheaper than chasing a bogus reference vector.
 *
 * Was missing from the tree (README documents building against it), so
 * gen_vectors could not be rebuilt. Committed now.
 */

#include <stdio.h>
#include <stdlib.h>

int g_log; /* OAI's log config; referenced by the LOG_* macros, never read here */

void exit_function(const char *file, const char *function, const int line, const char *s, const int a)
{
  fprintf(stderr, "gen_vectors: exit_function from %s:%d (%s): %s\n", file ? file : "?", line,
          function ? function : "?", s ? s : "");
  abort();
}

void logRecord_mt(const char *file, const char *func, int line, int comp, int level, const char *format, ...)
{
  (void)file; (void)func; (void)line; (void)comp; (void)level; (void)format;
}

void get_sin_cos(void)
{
  fprintf(stderr, "gen_vectors: get_sin_cos reached -- unexpected, the golden would be wrong\n");
  abort();
}

void idft(void)
{
  fprintf(stderr, "gen_vectors: idft reached -- unexpected, the golden would be wrong\n");
  abort();
}
