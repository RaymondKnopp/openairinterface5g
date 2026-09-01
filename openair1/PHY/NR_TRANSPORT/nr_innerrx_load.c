/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * nr_innerrx_load.c — loader for the pluggable PUSCH inner receiver.
 * Mirrors nrLDPC_load.c.
 *
 * Unlike LDPC there is no "native" shared library: the ARM path is compiled in
 * and is the default, so a NULL/empty version is success-with-no-library rather
 * than an error. Only the offload backends are loadable.
 */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include "assertions.h"
#include "common/utils/LOG/log.h"
#include "common/utils/load_module_shlib.h"
#include "PHY/NR_TRANSPORT/nr_innerrx_if.h"

/* NULL slot => native. Set by load_nr_innerrx_lib(). */
nr_innerrx_interface_t nr_innerrx_itf = {0};

/* One-shot backend selection, safe to call from anywhere and as often as you
 * like. OAI_INNERRX names the library version suffix, e.g. OAI_INNERRX=_hexagon
 * loads libinnerrx_hexagon.so; unset means the compiled-in native path.
 *
 * CALL THIS AT STARTUP, NOT FROM THE SLOT PATH. It ends in the backend's init(),
 * which for the Hexagon backend is a full FastRPC session bring-up -- opening
 * the remote handle, DMA-ing the ~1.26 MB fastrpc shell, creating the dspqueue
 * and blocking on the DSP's READY handshake. That is tens of milliseconds, and
 * it used to run inline on L1_rx_thread during whichever slot happened to carry
 * the first PUSCH. On a live UE that slot is Msg3, so the stall consumed the
 * random-access HARQ budget and attach failed. Doing it during L1 init costs
 * the same time somewhere harmless. */
void nr_innerrx_init_once(void)
{
  static int loaded = 0;
  if (loaded)
    return;
  loaded = 1;
  const char *v = getenv("OAI_INNERRX");
  if (v && v[0])
    load_nr_innerrx_lib(v, &nr_innerrx_itf);
}

int load_nr_innerrx_lib(const char *version, nr_innerrx_interface_t *itf)
{
  if (version == NULL || version[0] == '\0') {
    memset(itf, 0, sizeof(*itf));
    LOG_I(PHY, "inner RX: native (compiled-in) backend\n");
    return 0;
  }

  loader_shlibfunc_t fdesc[] = {{.fname = "nr_innerrx_init"},
                                {.fname = "nr_innerrx_shutdown"},
                                {.fname = "nr_innerrx_buffers"},
                                {.fname = "nr_innerrx_slot"}};

  const int ret = load_module_version_shlib("innerrx", version, fdesc, sizeofArray(fdesc), NULL);
  if (ret < 0) {
    LOG_E(PHY, "inner RX: failed to load libinnerrx%s.so, staying on the native path\n", version);
    memset(itf, 0, sizeof(*itf));
    return -1;
  }
  itf->init = (nr_innerrx_initfunc_t *)fdesc[0].fptr;
  itf->shutdown = (nr_innerrx_shutdownfunc_t *)fdesc[1].fptr;
  itf->buffers = (nr_innerrx_bufsfunc_t *)fdesc[2].fptr;
  itf->slot = (nr_innerrx_slotfunc_t *)fdesc[3].fptr;

  if (itf->init() != 0) {
    LOG_E(PHY, "inner RX: libinnerrx%s.so init failed, staying on the native path\n", version);
    memset(itf, 0, sizeof(*itf));
    return -1;
  }
  LOG_I(PHY, "inner RX: backend libinnerrx%s.so active\n", version);
  return 0;
}

int free_nr_innerrx_lib(nr_innerrx_interface_t *itf)
{
  if (itf->shutdown)
    itf->shutdown();
  memset(itf, 0, sizeof(*itf));
  return 0;
}
