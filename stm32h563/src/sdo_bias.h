#pragma once
#include "blob_store.h"

#ifdef ADC_SDO_TRIAL
#ifdef BENCHPOD_RELEASE
#error "Qualify R194 on physical hardware before enabling it in a release"
#endif
/* Worker only. Returns BLOB_SLOT_COUNT on a failed derivation. */
blob_id_t sdo_select(blob_id_t source, bool external);
#include "boot_policy.h"
bool sdo_boot_ready(const gw_ident_t *ident);
#endif
