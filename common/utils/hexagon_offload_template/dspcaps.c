/*
 * dspcaps - query FastRPC DSP capabilities per domain.
 *
 * Needs no DSP-side skel and no signing: DSPRPC_GET_DSP_INFO is answered by the
 * FastRPC driver/library, not by code running on the DSP.  Use it to find out which
 * domains are actually reachable and what they can do before building anything.
 *
 * GDSP0/GDSP1 have no numeric *_DOMAIN_ID in remote.h -- only a name -- so their
 * numeric id has to be looked up with FASTRPC_GET_EFFECTIVE_DOMAIN_ID first.
 */
#include <stdio.h>
#include <string.h>
#include "remote.h"

static const struct {
  int id;
  const char *name;
} attrs[] = {
    {DOMAIN_SUPPORT, "DOMAIN_SUPPORT"},
    {UNSIGNED_PD_SUPPORT, "UNSIGNED_PD_SUPPORT"},
    {HVX_SUPPORT_64B, "HVX_64B_units"},
    {HVX_SUPPORT_128B, "HVX_128B_units"},
    {VTCM_PAGE, "VTCM_max_page_bytes"},
    {VTCM_COUNT, "VTCM_page_count"},
    {ARCH_VER, "ARCH_VER"},
    {HMX_SUPPORT_DEPTH, "HMX_depth"},
    {HMX_SUPPORT_SPATIAL, "HMX_spatial"},
    {ASYNC_FASTRPC_SUPPORT, "ASYNC_FASTRPC"},
    {STATUS_NOTIFICATION_SUPPORT, "STATUS_NOTIFY"},
    {DSPQUEUE_SUPPORT, "DSPQUEUE"},
};

static void probe(const char *label, uint32_t dom)
{
  printf("\n=== %s (domain id %u) ===\n", label, dom);
  for (unsigned i = 0; i < sizeof(attrs) / sizeof(attrs[0]); i++) {
    fastrpc_capability cap = {.domain = dom, .attribute_ID = (uint32_t)attrs[i].id, .capability = 0};
    int rc = remote_handle_control(DSPRPC_GET_DSP_INFO, &cap, sizeof(cap));
    if (rc == 0)
      printf("  %-22s = %u\n", attrs[i].name, cap.capability);
    else
      printf("  %-22s : query failed (0x%x)\n", attrs[i].name, rc);
  }
}

static int effective_id(const char *name, uint32_t *out)
{
  remote_rpc_effective_domain_id_t e = {0};
  e.domain_name = (char *)name;
  e.domain_name_len = (uint32_t)strlen(name);
  e.session_id = 0;
  int rc = remote_session_control(FASTRPC_GET_EFFECTIVE_DOMAIN_ID, &e, sizeof(e));
  if (rc == 0)
    *out = e.effective_domain_id;
  return rc;
}

int main(void)
{
  /* numeric domains straight out of remote.h */
  probe("ADSP", ADSP_DOMAIN_ID);
  probe("CDSP (HTP0)", CDSP_DOMAIN_ID);
  probe("CDSP1 (HTP1)", CDSP1_DOMAIN_ID);

  /* GDSP has to be resolved by name */
  const char *gd[] = {GDSP0_DOMAIN_NAME, GDSP1_DOMAIN_NAME};
  for (int i = 0; i < 2; i++) {
    uint32_t id = 0;
    int rc = effective_id(gd[i], &id);
    if (rc != 0) {
      printf("\n=== %s ===\n  FASTRPC_GET_EFFECTIVE_DOMAIN_ID failed (0x%x)\n", gd[i], rc);
      continue;
    }
    char label[32];
    snprintf(label, sizeof(label), "%s", gd[i]);
    probe(label, id);
  }
  return 0;
}
