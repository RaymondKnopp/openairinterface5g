/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef TPOOL_FOR_H
#define TPOOL_FOR_H

#include "thread-pool.h"

#ifdef __cplusplus
extern "C" {
#endif

/// @brief Calls func(arg, i) for i = 0 ... n - 1, in the calling thread and the threads of the pool, and returns when all are done.
///
/// Every thread takes the next index when it is done with one: the calls may take different times, and no index waits for a
/// thread of the pool that is busy with something else. The calling thread does all of them if there is no other one.
///
/// @param tpool threadpool to use, NULL: the calling thread only
/// @param n number of calls
/// @param func function to call, from several threads at the same time
/// @param arg its first argument
void tpool_for(tpool_t *tpool, int n, void (*func)(void *arg, int i), void *arg);

#ifdef __cplusplus
}
#endif

#endif
