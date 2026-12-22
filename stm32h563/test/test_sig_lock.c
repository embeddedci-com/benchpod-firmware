/*
 * test_sig_lock.c: the signature policy from the boot log to the manifest check
 * (src/boot_log.c BL_K_POLICY / BL_K_REVOKE, src/sig_lock_apply.h, src/fw_sign.c).
 *
 * Each "boot" is what the loader's main() and the app's fw_boot_init() do: a fresh fw_sign, a
 * replay of the log, sig_lock_apply. Then the checks an install, a restore (loader slot_check)
 * and an OTA (fw_sign_check) make, on the format 2 vectors. Built with keys2/fw_sign_keys_gen.h:
 * two Ed25519 and two LMS keys (the first of each signed the vectors), so "never the last key of
 * a kind" can be tested both ways.
 */
#include "boot_log.h"
#include "fw_sign.h"
#include "fw_sign_lms.h"
#include "sig_lock_apply.h"

#include <stdio.h>
#include <string.h>

#include "vectors/fwsign2_vectors.h"

static int failures;
#define CHECK(cond, ...)                                        \
    do {                                                        \
        if (!(cond)) {                                           \
            printf("FAIL %s:%d: ", __func__, __LINE__);          \
            printf(__VA_ARGS__);                                 \
            printf("\n");                                        \
            failures++;                                          \
        }                                                        \
    } while (0)

/* ---- a boot log in RAM ---- */
static bl_rec_t s_log[BL_MAX_RECS];
static int rd(void *c, uint16_t i, bl_rec_t *o) { (void)c; *o = s_log[i]; return 0; }
static int prog(void *c, uint16_t i, const bl_rec_t *r) { (void)c; s_log[i] = *r; return 0; }
static int erase(void *c) { (void)c; memset(s_log, 0xFF, sizeof(s_log)); return 0; }
static const bl_io_t IO = { NULL, rd, prog, erase, NULL, NULL, NULL };

static bl_state_t boot(void)
{
    fw_sign_set_require_pq(false);
    fw_sign_revoked_clear();
    bl_state_t st;
    bl_replay(rd, NULL, &st);
    sig_lock_apply(&st);
    return st;
}

#define NCASES (sizeof(vec_cases) / sizeof(vec_cases[0]))
static int find(const char *name)
{
    for (size_t i = 0; i < NCASES; i++)
        if (strcmp(vec_cases[i].name, name) == 0) return (int)i;
    printf("FAIL: no vector \"%s\"\n", name);
    failures++;
    return 0;
}

static fw_sig_result_t check_as(int c, uint8_t target)
{
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[c].image];
    return fw_sign_check(vec_cases[c].sig, vec_cases[c].sig_len, target, (uint32_t)img->len, img->sha256, NULL);
}
static fw_sig_result_t check(int c) { return check_as(c, vec_cases[c].target); }
static fw_sig_result_t head(int c)
{
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[c].image];
    return fw_sign_check_head(vec_cases[c].sig, FW_SIGN_MANIFEST_LEN, vec_cases[c].target, (uint32_t)img->len,
                              img->sha256, NULL);
}

static void key_ids(uint8_t ed[2][8], uint8_t lms[2][8])
{
    for (size_t i = 0; i < 2; i++) {
        CHECK(fw_sign_key_id_at(FW_SIGN_KEY_ED25519, i, ed[i]) == 0, "ed id %zu", i);
        CHECK(fw_sign_key_id_at(FW_SIGN_KEY_LMS, i, lms[i]) == 0, "lms id %zu", i);
    }
}

static void test_latch(void)
{
    int f1 = find("format 1 still accepted"), f2 = find("format 2 good firmware");
    erase(NULL);
    bl_state_t st = boot();
    CHECK(check(f1) == FW_SIG_OK, "format 1 before the latch");
    CHECK(check(f2) == FW_SIG_OK, "format 2 before the latch");
    CHECK(bl_app_require_pq(&IO, &st) == 0, "latch");
    st = boot();
    CHECK(fw_sign_require_pq(), "latched after a boot");
    /* the loader (install, restore) and the app (OTA begin and end) */
    CHECK(check(f1) == FW_SIG_FORMAT, "format 1 install: %s", fw_sign_result_name(check(f1)));
    CHECK(head(f1) == FW_SIG_FORMAT, "format 1 OTA begin");
    CHECK(check(f2) == FW_SIG_OK, "format 2 still installs");
    CHECK(head(f2) == FW_SIG_OK, "format 2 OTA begin");
    /* the bridge has no format 2: its images and identity certificates stay format 1 (the target
       check is what fails here, not the format) */
    CHECK(check_as(f1, 6) == FW_SIG_TARGET, "bridge: %s", fw_sign_result_name(check_as(f1, 6)));
    CHECK(check_as(f1, 8) == FW_SIG_TARGET, "bridge identity");
    /* compaction must leave it untouched */
    CHECK(bl_compact(&IO, &st) != 0, "refuse locked compaction");
    boot();
    CHECK(fw_sign_require_pq(), "after refused compaction");
    CHECK(check(f1) == FW_SIG_FORMAT, "format 1 after refused compaction");
}

static void test_revoke(void)
{
    uint8_t ed[2][8], lms[2][8];
    int f1 = find("format 1 still accepted"), f2 = find("format 2 good firmware");
    erase(NULL);
    bl_state_t st = boot();
    key_ids(ed, lms);
    uint8_t other[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_ED25519, other) == FW_REVOKE_UNKNOWN, "unknown key");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_LMS, ed[0]) == FW_REVOKE_UNKNOWN, "an Ed25519 id as LMS");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_ED25519, ed[1]) == FW_REVOKE_OK, "second Ed25519 key");

    /* revoke the key that did not sign the vectors: they still pass, the other is the last now */
    CHECK(bl_app_revoke(&IO, &st, FW_SIGN_KEY_ED25519, ed[1]) == 0, "revoke ed[1]");
    CHECK(bl_app_revoke(&IO, &st, FW_SIGN_KEY_LMS, lms[1]) == 0, "revoke lms[1]");
    boot();
    CHECK(fw_sign_is_revoked(FW_SIGN_KEY_ED25519, ed[1]) && fw_sign_is_revoked(FW_SIGN_KEY_LMS, lms[1]), "loaded");
    CHECK(check(f1) == FW_SIG_OK && check(f2) == FW_SIG_OK, "vectors pass");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_ED25519, ed[1]) == FW_REVOKE_ALREADY, "already");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_ED25519, ed[0]) == FW_REVOKE_LAST, "last Ed25519");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_LMS, lms[0]) == FW_REVOKE_LAST, "last LMS");

    /* the signing keys revoked (the log takes it; only the command refuses the last key) */
    st = boot();
    CHECK(bl_app_revoke(&IO, &st, FW_SIGN_KEY_LMS, lms[0]) == 0, "revoke lms[0]");
    boot();
    CHECK(check(f2) == FW_SIG_REVOKED, "format 2, LMS key revoked: %s", fw_sign_result_name(check(f2)));
    CHECK(head(f2) == FW_SIG_OK, "the head has no LMS part: the end refuses it");
    CHECK(check(f1) == FW_SIG_OK, "format 1 has no LMS signature");
    st = boot();
    CHECK(bl_app_revoke(&IO, &st, FW_SIGN_KEY_ED25519, ed[0]) == 0, "revoke ed[0]");
    boot();
    CHECK(check(f1) == FW_SIG_REVOKED, "format 1, Ed25519 key revoked");
    CHECK(head(f1) == FW_SIG_REVOKED, "OTA begin");
    CHECK(strcmp(fw_sign_result_name(FW_SIG_REVOKED), "revoked-key") == 0, "word");
    /* a bridge identity certificate signed in the factory still verifies its key */
    CHECK(check_as(f1, 8) == FW_SIG_TARGET, "identity certificates are not revoked");
    fw_sign_revoked_clear();
    /* and through compaction attempts */
    st = boot();
    for (int i = 0; i < 3; i++) CHECK(bl_compact(&IO, &st) != 0, "refuse locked compaction");
    boot();
    CHECK(check(f1) == FW_SIG_REVOKED && check(f2) == FW_SIG_REVOKED, "after compaction attempts");
}

/* An HSS release (level-1) key: revoked by its id, though it is not built in; the root stays. */
static void test_revoke_release_key(void)
{
    int f1 = find("format 1 still accepted"), f2 = find("format 2 good firmware");
    uint8_t l1[8], other[8] = { 9, 9, 9, 9, 9, 9, 9, 9 };
    CHECK(fw_sign_lms_key_id(vec_cases[f2].sig + FW_SIGN_MANIFEST_LEN + FW_SIGN_LMS_KEY_ID_LEN +
                             FW_SIGN_HSS_L1_PUB_OFF, l1) == 0, "release key id");
    erase(NULL);
    bl_state_t st = boot();
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_LMS_RELEASE, other) == FW_REVOKE_OK, "any release key id");
    CHECK(bl_app_revoke(&IO, &st, FW_SIGN_KEY_LMS_RELEASE, l1) == 0, "revoke the release key");
    boot();
    CHECK(check(f2) == FW_SIG_REVOKED, "format 2 by a revoked release key: %s", fw_sign_result_name(check(f2)));
    CHECK(check(find("format 2 good gateware blob")) == FW_SIG_REVOKED, "the blob too");
    CHECK(check(f1) == FW_SIG_OK, "format 1 has no release key");
    CHECK(fw_sign_revoke_check(FW_SIGN_KEY_LMS_RELEASE, l1) == FW_REVOKE_ALREADY, "already");
    uint8_t root[8];
    CHECK(fw_sign_key_id_at(FW_SIGN_KEY_LMS, 0, root) == 0 && !fw_sign_is_revoked(FW_SIGN_KEY_LMS, root),
          "the root stays");
    CHECK(bl_compact(&IO, &st) != 0, "refuse locked compaction");
    boot();
    CHECK(check(f2) == FW_SIG_REVOKED, "after refused compaction");
}

int main(void)
{
    test_latch();
    test_revoke();
    test_revoke_release_key();
    if (failures) { printf("test_sig_lock: %d FAILED\n", failures); return 1; }
    printf("test_sig_lock: all passed\n");
    return 0;
}
