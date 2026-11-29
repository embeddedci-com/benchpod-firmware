/*
 * sig_lock_apply.h: the boot log's signature policy (boot_log.h BL_K_POLICY, BL_K_REVOKE) into
 * fw_sign. The loader (loader/loader.c) and the app (fw_boot.c) both run this right after their
 * replay at boot, so an install, a restore and an OTA check all see the same policy.
 */
#ifndef SIG_LOCK_APPLY_H
#define SIG_LOCK_APPLY_H

#include "boot_log.h"
#include "fw_sign.h"

_Static_assert(BL_KEY_ED25519 == FW_SIGN_KEY_ED25519 && BL_KEY_LMS == FW_SIGN_KEY_LMS &&
               BL_KEY_LMS_L1 == FW_SIGN_KEY_LMS_RELEASE, "key kinds");
_Static_assert(BL_KEY_ID_LEN == FW_SIGN_KEY_ID_LEN, "key id length");

/* Only ever adds: a policy already set in fw_sign stays. */
static inline void sig_lock_apply(const bl_state_t *st)
{
    if (st->policy & BL_POLICY_PQ) fw_sign_set_require_pq(true);
    for (unsigned i = 0; i < st->n_revoked; i++) fw_sign_revoke(st->revoked[i].kind, st->revoked[i].id);
}

#endif /* SIG_LOCK_APPLY_H */
