/*
 * test_cmd_gate.c — host tests for the checks dispatch_line() runs before a command reaches its
 * handler (src/cmd_gate.c): the locked-LAN tier gate, the cloud-job lease gate, the tunnel max
 * tier, safe mode and the digital-only board, their order, and the exact refusal texts (clients
 * and the CLI match on their first word).
 */
#include "cmd_gate.h"

/* A test build with the minimum raised, as a release would set it in features.toml. */
#define BP_MIN_CLIENT_API_OVERRIDE 2u
#include "bp_features.h"
#include "bp_errors.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

/* An open pod on a full board, nothing in force: everything passes. */
static cmd_gate_ctx_t open_ctx(policy_src_t src) {
    cmd_gate_ctx_t c = {
        .src = src, .lan_policy = POD_LAN_OPEN, .lease_active = false, .lease_left_s = 0,
        .lease_holder = "", .tunnel_max_tier = -1, .skip_hw = false, .has_analog = true,
    };
    return c;
}

static char s_why[112];

static const char *gate(const char *json, const cmd_gate_ctx_t *c) {
    /* the same two steps dispatch_line takes: the verb, then its tier with the arguments */
    char cmd[32] = {0};
    const char *p = strstr(json, "\"cmd\":\"");
    if (p) {
        p += 7;
        size_t n = strcspn(p, "\"");
        if (n >= sizeof(cmd)) n = sizeof(cmd) - 1;
        memcpy(cmd, p, n);
    }
    memset(s_why, 0, sizeof(s_why));
    return cmd_gate_check(cmd_find(cmd), cmd, json, cmd_tier(cmd, json), c, s_why, sizeof(s_why));
}

/* r was noted with code (bp_err_noted, what send_error sends) and its first arg is arg0. */
static const bp_err_arg_t *g_args;
static bool coded(const char *r, bp_errcode_t want, const char *arg0) {
    bp_errcode_t code = BP_E_NONE;
    size_t n = 0;
    g_args = r ? bp_err_noted(r, &code, &n) : NULL;
    return g_args && code == want && n > 0 && g_args[0].is_str && strcmp(g_args[0].s, arg0) == 0;
}
static bool code_is(const char *r, bp_errcode_t want) {
    bp_errcode_t code = BP_E_NONE;
    return r && bp_err_noted(r, &code, NULL) && code == want;
}
static const char *arg_s(size_t i) { return g_args && g_args[i].is_str ? g_args[i].s : NULL; }

static int starts(const char *s, const char *prefix) {
    return s && strncmp(s, prefix, strlen(prefix)) == 0;
}

static void test_open_pod_passes(void) {
    static const policy_src_t srcs[] = { POLICY_SRC_USB, POLICY_SRC_CLOUD, POLICY_SRC_LAN };
    static const char *const lines[] = {
        "{\"cmd\":\"ping\"}", "{\"cmd\":\"generate\",\"wave\":\"sine\"}",
        "{\"cmd\":\"cloud_set\",\"host\":\"x\"}", "{\"cmd\":\"ota_begin\",\"size\":1}",
        "{\"cmd\":\"capture_dual\",\"adc_samples\":100}", "{\"cmd\":\"no_such_verb\"}",
    };
    for (size_t s = 0; s < 3; s++) {
        cmd_gate_ctx_t c = open_ctx(srcs[s]);
        for (size_t i = 0; i < sizeof(lines) / sizeof(lines[0]); i++)
            CHECK(gate(lines[i], &c) == NULL, "src %d refused %s: %s", (int)srcs[s], lines[i], s_why);
    }
}

static void test_locked_lan(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.lan_policy = POD_LAN_LOCKED;
    CHECK(gate("{\"cmd\":\"ping\"}", &c) == NULL, "T0 refused");
    CHECK(gate("{\"cmd\":\"generate\"}", &c) == NULL, "T1 refused");
    const char *r = gate("{\"cmd\":\"cloud_set\",\"host\":\"x\"}", &c);
    CHECK(coded(r, BP_E_LAN_LOCKED, "cloud_set"), "T2: %s", r);
    CHECK(coded(gate("{\"cmd\":\"ota_begin\"}", &c), BP_E_LAN_LOCKED, "ota_begin"), "T3: %s", s_why);
    /* an unknown verb is T3, so it is locked too (not "unknown cmd" first) */
    CHECK(code_is(gate("{\"cmd\":\"no_such_verb\"}", &c), BP_E_LAN_LOCKED), "unknown verb: %s", s_why);
    /* argument-dependent tiers: a dac_limits read is fine, a write is T2 */
    CHECK(gate("{\"cmd\":\"dac_limits\"}", &c) == NULL, "dac_limits read refused: %s", s_why);
    CHECK(code_is(gate("{\"cmd\":\"dac_limits\",\"path\":\"dac\",\"max_mv\":100}", &c), BP_E_LAN_LOCKED),
          "dac_limits write: %s", s_why);
    /* "off" refuses the same set (a LAN command can only arrive while the listener is down
       mid-switch, but the gate must not treat it as open) */
    c.lan_policy = POD_LAN_OFF;
    CHECK(code_is(gate("{\"cmd\":\"cloud_set\"}", &c), BP_E_LAN_LOCKED), "off: %s", s_why);
    /* the lock is for the LAN only */
    cmd_gate_ctx_t u = open_ctx(POLICY_SRC_USB);
    u.lan_policy = POD_LAN_LOCKED;
    CHECK(gate("{\"cmd\":\"ota_begin\"}", &u) == NULL, "USB locked out");
    cmd_gate_ctx_t cl = open_ctx(POLICY_SRC_CLOUD);
    cl.lan_policy = POD_LAN_LOCKED;
    CHECK(gate("{\"cmd\":\"ota_begin\"}", &cl) == NULL, "cloud locked out");
    /* the policy is for the external LAN: a connection on the USB network adapter stays open */
    cmd_gate_ctx_t un = open_ctx(POLICY_SRC_LAN);
    un.usb_link = true;
    for (int p = POD_LAN_LOCKED; p <= POD_LAN_OFF; p++) {
        un.lan_policy = (pod_lan_policy_t)p;
        CHECK(gate("{\"cmd\":\"cloud_set\"}", &un) == NULL, "USB network locked by policy %d: %s", p, s_why);
    }
}

/* LAN pairing: an unpaired LAN computer gets only the CMD_F_UNPAIRED reads; a paired one gets
   what the LAN policy gives; USB, the USB link and the cloud never need pairing. */
static void test_pairing(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.lan_pairing = true;
    static const char *const allowed[] = {
        "{\"cmd\":\"ping\"}", "{\"cmd\":\"status\"}", "{\"cmd\":\"diag\"}",
        "{\"cmd\":\"identity_public\"}", "{\"cmd\":\"lan_tls\"}", "{\"cmd\":\"cloud_status\"}",
    };
    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); i++)
        CHECK(gate(allowed[i], &c) == NULL, "unpaired %s refused: %s", allowed[i], s_why);
    static const char *const refused[] = {
        "{\"cmd\":\"generate\",\"wave\":\"sine\"}", "{\"cmd\":\"la_capture\"}",
        "{\"cmd\":\"identity_pop\",\"nonce\":\"x\"}", "{\"cmd\":\"wiring_get\",\"name\":\"x\"}",
        "{\"cmd\":\"ota_begin\"}", "{\"cmd\":\"lan_clients\"}", "{\"cmd\":\"gpio_read\"}",
        "{\"cmd\":\"no_such_verb\"}", "{\"cmd\":\"lease_acquire\"}",
    };
    for (size_t i = 0; i < sizeof(refused) / sizeof(refused[0]); i++)
        CHECK(code_is(gate(refused[i], &c), BP_E_LAN_NOT_PAIRED), "unpaired %s: %s", refused[i], s_why);
    CHECK(coded(gate("{\"cmd\":\"generate\"}", &c), BP_E_LAN_NOT_PAIRED, "generate"), "names the verb");

    /* paired: the LAN policy decides (open: everything; locked: no T2/T3) */
    c.lan_paired = true;
    CHECK(gate("{\"cmd\":\"generate\"}", &c) == NULL, "paired T1: %s", s_why);
    CHECK(gate("{\"cmd\":\"cloud_set\",\"host\":\"x\"}", &c) == NULL, "paired T2 on an open LAN: %s", s_why);
    CHECK(gate("{\"cmd\":\"ota_begin\"}", &c) == NULL, "paired T3 on an open LAN: %s", s_why);
    c.lan_policy = POD_LAN_LOCKED;
    CHECK(code_is(gate("{\"cmd\":\"ota_begin\"}", &c), BP_E_LAN_LOCKED), "paired, locked LAN: %s", s_why);

    /* pairing off: the old behavior */
    cmd_gate_ctx_t o = open_ctx(POLICY_SRC_LAN);
    CHECK(gate("{\"cmd\":\"generate\"}", &o) == NULL, "pairing off refused: %s", s_why);

    /* never for USB, the USB link or the cloud */
    static const policy_src_t srcs[] = { POLICY_SRC_USB, POLICY_SRC_CLOUD };
    for (size_t i = 0; i < 2; i++) {
        cmd_gate_ctx_t x = open_ctx(srcs[i]);
        x.lan_pairing = true;
        CHECK(gate("{\"cmd\":\"ota_begin\"}", &x) == NULL, "src %d needs pairing: %s", (int)srcs[i], s_why);
    }
    cmd_gate_ctx_t u = open_ctx(POLICY_SRC_LAN);
    u.lan_pairing = true;
    u.usb_link = true;
    CHECK(gate("{\"cmd\":\"lan_clients\",\"add\":\"x\"}", &u) == NULL, "USB link needs pairing: %s", s_why);

    /* pairing comes before the lease: an unpaired computer hears how to pair, not who holds it */
    c.lan_paired = false;
    c.lan_policy = POD_LAN_OPEN;
    c.lease_active = true;
    CHECK(code_is(gate("{\"cmd\":\"generate\"}", &c), BP_E_LAN_NOT_PAIRED), "order: %s", s_why);
}

static void test_lease(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.lease_active = true;
    c.lease_left_s = 42;
    c.lease_holder = "CI: org/repo";
    CHECK(gate("{\"cmd\":\"status\"}", &c) == NULL, "light read refused: %s", s_why);
    const char *r = gate("{\"cmd\":\"generate\"}", &c);
    CHECK(coded(r, BP_E_LEASE_BUSY, CMD_GATE_CLOUD_LEASE_HOLDER), "T1: %s", r);
    CHECK(arg_s(1) && strcmp(arg_s(1), "CI: org/repo") == 0, "lease purpose: %s", arg_s(1));
    /* dispatch_line sends this one refusal as lease_busy (BP0025) by its start */
    CHECK(coded(r, BP_E_LEASE_BUSY, CMD_GATE_CLOUD_LEASE_HOLDER), "cloud lease: %s", r);
    /* a T0 read that takes the capture hardware is not light */
    CHECK(code_is(gate("{\"cmd\":\"capture\",\"samples\":10}", &c), BP_E_LEASE_BUSY), "capture: %s", s_why);
    /* no holder label: "cloud" */
    c.lease_holder = "";
    CHECK(strstr(gate("{\"cmd\":\"generate\"}", &c), "purpose=cloud left_s=42") != NULL, "label: %s", s_why);
    c.lease_holder = NULL;
    CHECK(strstr(gate("{\"cmd\":\"generate\"}", &c), "purpose=cloud left_s=42") != NULL, "NULL label: %s", s_why);
    /* the lease verbs reach their handler, which answers busy with the cloud holder */
    CHECK(gate("{\"cmd\":\"lease_acquire\",\"id\":\"L-1\"}", &c) == NULL, "lease_acquire: %s", s_why);
    CHECK(gate("{\"cmd\":\"lease_release\",\"id\":\"L-1\"}", &c) == NULL, "lease_release: %s", s_why);
    /* the lease does not touch USB or the cloud */
    cmd_gate_ctx_t u = open_ctx(POLICY_SRC_USB);
    u.lease_active = true;
    CHECK(gate("{\"cmd\":\"generate\"}", &u) == NULL, "USB blocked by the lease");
    cmd_gate_ctx_t cl = open_ctx(POLICY_SRC_CLOUD);
    cl.lease_active = true;
    CHECK(gate("{\"cmd\":\"generate\"}", &cl) == NULL, "cloud blocked by the lease");
    /* order: on a locked LAN a T2 command says "locked", not "busy" */
    c.lan_policy = POD_LAN_LOCKED;
    CHECK(code_is(gate("{\"cmd\":\"cloud_set\"}", &c), BP_E_LAN_LOCKED), "order: %s", s_why);
}

/* Pod administration (CMD_F_ADMIN: lan_clients, lan_policy, lan_tls) passes a cloud job's lease;
   pairing, the LAN policy tier gate and the tunnel max tier still apply. */
static void test_admin_lease(void) {
    static const char rm[] = "{\"cmd\":\"lan_clients\",\"remove\":\"3fa2c19e\"}";
    static const char add[] = "{\"cmd\":\"lan_clients\",\"add\":\"x\",\"spki_sha256\":\"00\"}";
    /* the USB link while a cloud job runs: unpair and pair, but not drive the hardware */
    cmd_gate_ctx_t u = open_ctx(POLICY_SRC_LAN);
    u.usb_link = true;
    u.lan_pairing = true;
    u.lease_active = true;
    u.lease_left_s = 30;
    CHECK(gate(rm, &u) == NULL, "USB link remove: %s", s_why);
    CHECK(gate(add, &u) == NULL, "USB link add: %s", s_why);
    CHECK(gate("{\"cmd\":\"lan_policy\",\"pairing\":false}", &u) == NULL, "USB link pairing: %s", s_why);
    CHECK(gate("{\"cmd\":\"lan_tls\",\"https_only\":true}", &u) == NULL, "USB link lan_tls: %s", s_why);
    CHECK(code_is(gate("{\"cmd\":\"generate\"}", &u), BP_E_LEASE_BUSY), "USB link generate: %s", s_why);
    CHECK(code_is(gate("{\"cmd\":\"sig_policy\",\"clear_floor\":true}", &u), BP_E_LEASE_BUSY),
          "USB link sig_policy: %s", s_why);
    CHECK(code_is(gate("{\"cmd\":\"wifi_set\"}", &u), BP_E_LEASE_BUSY), "USB link wifi_set: %s", s_why);
    /* an unpaired LAN computer still has to pair first */
    cmd_gate_ctx_t n = open_ctx(POLICY_SRC_LAN);
    n.lan_pairing = true;
    n.lease_active = true;
    CHECK(code_is(gate(add, &n), BP_E_LAN_NOT_PAIRED), "unpaired add: %s", s_why);
    CHECK(code_is(gate(rm, &n), BP_E_LAN_NOT_PAIRED), "unpaired remove: %s", s_why);
    n.lease_active = false;
    CHECK(code_is(gate(add, &n), BP_E_LAN_NOT_PAIRED), "unpaired add, no lease: %s", s_why);
    /* a paired computer on a locked LAN still gets no T2 */
    cmd_gate_ctx_t l = open_ctx(POLICY_SRC_LAN);
    l.lan_pairing = true;
    l.lan_paired = true;
    l.lan_policy = POD_LAN_LOCKED;
    l.lease_active = true;
    CHECK(code_is(gate("{\"cmd\":\"lan_policy\",\"set\":\"open\"}", &l), BP_E_LAN_LOCKED),
          "locked LAN lan_policy: %s", s_why);
    CHECK(code_is(gate(rm, &l), BP_E_LAN_LOCKED), "locked LAN remove: %s", s_why);
    /* the read forms stay light reads, as before */
    CHECK(gate("{\"cmd\":\"lan_clients\"}", &l) == NULL, "locked LAN list: %s", s_why);
    /* a cloud tunnel never goes above its user's tier */
    cmd_gate_ctx_t t = open_ctx(POLICY_SRC_CLOUD);
    t.tunnel_max_tier = 1;
    CHECK(code_is(gate(rm, &t), BP_E_ROLE_REQUIRED), "T1 tunnel remove: %s", s_why);
    t.tunnel_max_tier = 2;
    CHECK(gate(rm, &t) == NULL, "T2 tunnel remove: %s", s_why);
}

static void test_tunnel_max_tier(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_CLOUD);
    c.tunnel_max_tier = 1;                        /* an org member: T0 + T1 */
    CHECK(gate("{\"cmd\":\"generate\"}", &c) == NULL, "T1 refused");
    const char *r = gate("{\"cmd\":\"cloud_proxy\",\"set\":\"x\"}", &c);
    CHECK(coded(r, BP_E_ROLE_REQUIRED, "cloud_proxy"), "T2: %s", r);
    CHECK(code_is(gate("{\"cmd\":\"ota_begin\"}", &c), BP_E_ROLE_REQUIRED), "T3: %s", s_why);
    c.tunnel_max_tier = 0;
    CHECK(code_is(gate("{\"cmd\":\"generate\"}", &c), BP_E_ROLE_REQUIRED), "T1 at max 0: %s", s_why);
    CHECK(gate("{\"cmd\":\"status\"}", &c) == NULL, "T0 at max 0: %s", s_why);
    c.tunnel_max_tier = 3;
    CHECK(gate("{\"cmd\":\"ota_begin\"}", &c) == NULL, "T3 at max 3: %s", s_why);
    /* not a tunnel (-1): no tier cap at all */
    c.tunnel_max_tier = -1;
    CHECK(gate("{\"cmd\":\"no_such_verb\"}", &c) == NULL, "non-tunnel capped");
}

static void test_safe_mode(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_USB);
    c.skip_hw = true;
    static const char *const ok[] = { "ping", "status", "cloud_set", "wifi_set", "eth",
                                      "target_power", "identity_wipe", "can_write", "dac_limits" };
    for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) {
        char line[64];
        snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", ok[i]);
        CHECK(gate(line, &c) == NULL, "%s refused in safe mode: %s", ok[i], s_why);
    }
    const char *r = gate("{\"cmd\":\"la_capture\"}", &c);
    CHECK(r && strcmp(r, "safe mode: iCE40/PSRAM are off. Unplug and replug the pod") == 0, "la: %s", r);
    CHECK(gate("{\"cmd\":\"ota_begin\"}", &c) != NULL, "OTA in safe mode");
    CHECK(gate("{\"cmd\":\"dap_start\"}", &c) != NULL, "SWD in safe mode");
    /* order: a tunnel tier refusal comes before safe mode */
    cmd_gate_ctx_t t = open_ctx(POLICY_SRC_CLOUD);
    t.skip_hw = true;
    t.tunnel_max_tier = 0;
    CHECK(starts(gate("{\"cmd\":\"la_capture\",\"samples\":1}", &t), "safe mode:"), "T0 la_capture: %s", s_why);
    CHECK(code_is(gate("{\"cmd\":\"generate\"}", &t), BP_E_ROLE_REQUIRED), "order: %s", s_why);
}

static void test_digital_board(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.has_analog = false;
    static const char *const analog[] = { "generate", "capture", "replay", "dac_out",
                                          "current_out", "adc_read", "calibrate", "dac_control_loop" };
    for (size_t i = 0; i < sizeof(analog) / sizeof(analog[0]); i++) {
        char line[64];
        snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", analog[i]);
        const char *r = gate(line, &c);
        CHECK(starts(r, "this BenchPod has no analog front end (digital board)"), "%s: %s", analog[i], r);
        CHECK(coded(r, BP_E_NO_ANALOG_FRONT_END, analog[i]), "%s: BP0046", analog[i]);
    }
    CHECK(gate("{\"cmd\":\"dac_stop\"}", &c) == NULL, "dac_stop refused (cleanup must work)");
    CHECK(gate("{\"cmd\":\"la_capture\"}", &c) == NULL, "LA refused on the digital board");
    const char *stage = "{\"cmd\":\"load_bin\",\"psram\":true,\"total\":256}";
    CHECK(gate(stage, &c) == NULL, "digital USB staging");
    CHECK(gate("{\"cmd\":\"load_bin\",\"psram\":1}", &c) == NULL, "numeric PSRAM");
    CHECK(gate("{\"cmd\":\"load_bin\"}", &c) != NULL, "digital RAM");
    CHECK(gate("{\"cmd\":\"load_bin\",\"psram\":false}", &c) != NULL, "false PSRAM");
    CHECK(gate("{\"cmd\":\"load_bin\",\"nested\":{\"psram\":true}}", &c) != NULL, "nested PSRAM");
    CHECK(gate("{\"cmd\":\"replay\",\"psram\":true}", &c) != NULL, "digital replay");
    c.skip_hw = true;
    CHECK(starts(gate(stage, &c), "safe mode:"), "safe mode staging");
    c.has_analog = true;
    c.module_off = true;
    c.skip_hw = false;
    CHECK(gate(stage, &c) == NULL, "module off staging");
    CHECK(gate("{\"cmd\":\"load_bin\"}", &c) != NULL, "module off RAM");
    c.has_analog = false;
    c.module_off = false;
    /* capture_dual: LA-only is fine, any ADC samples is not */
    CHECK(gate("{\"cmd\":\"capture_dual\",\"la_samples\":1000}", &c) == NULL, "LA-only capture_dual");
    CHECK(gate("{\"cmd\":\"capture_dual\",\"adc_samples\":0,\"la_samples\":10}", &c) == NULL, "adc_samples 0");
    CHECK(gate("{\"cmd\":\"capture_dual\",\"adc_samples\":5}", &c) != NULL, "ADC capture_dual allowed");
    /* order: safe mode wins over the board check */
    c.skip_hw = true;
    CHECK(starts(gate("{\"cmd\":\"generate\"}", &c), "safe mode:"), "order: %s", s_why);
    /* dac_limits needs analog even though it runs in safe mode */
    c.skip_hw = false;
    CHECK(gate("{\"cmd\":\"dac_limits\"}", &c) != NULL, "dac_limits on a digital board");
}

/* The analog module is switched off (module_power): the same commands are refused, with a text that
   says what to do; everything else works. */
static void test_module_off(void) {
    static const char want[] = "the analog module's power is off: turn it on with module_power first";
    static const policy_src_t srcs[] = { POLICY_SRC_USB, POLICY_SRC_LAN, POLICY_SRC_CLOUD };
    for (size_t s = 0; s < sizeof(srcs) / sizeof(srcs[0]); s++) {
        cmd_gate_ctx_t c = open_ctx(srcs[s]);
        c.module_off = true;
        static const char *const analog[] = { "generate", "capture", "replay", "dac_out", "dac_set",
                                              "current_out", "adc_read", "calibrate", "analog_path",
                                              "cal_switch", "measure", "dac_control_loop", "dac_limits" };
        for (size_t i = 0; i < sizeof(analog) / sizeof(analog[0]); i++) {
            char line[64];
            snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", analog[i]);
            const char *r = gate(line, &c);
            CHECK(r && strcmp(r, want) == 0, "%s: %s", analog[i], r ? r : "allowed");
        }
        static const char *const ok[] = { "module_power", "module", "dac_stop", "la_capture", "status",
                                          "target_power", "psram_ping", "fpga_image" };
        for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) {
            char line[64];
            snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", ok[i]);
            CHECK(gate(line, &c) == NULL, "%s refused: %s", ok[i], s_why);
        }
        CHECK(gate("{\"cmd\":\"capture_dual\",\"la_samples\":1000}", &c) == NULL, "LA-only capture_dual");
        const char *r = gate("{\"cmd\":\"capture_dual\",\"adc_samples\":5}", &c);
        CHECK(r && strcmp(r, want) == 0, "ADC capture_dual");
        c.skip_hw = true;
        CHECK(starts(gate("{\"cmd\":\"generate\"}", &c), "safe mode:"), "order: safe mode first");
        /* a board without an analog part says that, not that a module is off */
        c.skip_hw = false;
        c.has_analog = false;
        CHECK(coded(gate("{\"cmd\":\"generate\"}", &c), BP_E_NO_ANALOG_FRONT_END, "generate"), "BP0046");
    }
    /* SCPI */
    const char *r = cmd_gate_device("measure", NULL, false, true, true);
    CHECK(r && strcmp(r, want) == 0, "SCPI measure");
    CHECK(cmd_gate_device("la_pull", NULL, false, true, true) == NULL, "SCPI la_pull");
}

/* Shut down for heat (heat_off.h): reads, every stop form and administration run, the rest is BP0128. */
static void test_heat(void) {
    static const char *const ok[] = {
        "{\"cmd\":\"ping\"}", "{\"cmd\":\"status\"}", "{\"cmd\":\"diag\"}", "{\"cmd\":\"target_status\"}",
        "{\"cmd\":\"power_status\"}", "{\"cmd\":\"la_pins\"}", "{\"cmd\":\"capture_read\"}", "{\"cmd\":\"can_read\"}",
        "{\"cmd\":\"dac_stop\"}", "{\"cmd\":\"reboot\"}", "{\"cmd\":\"reboot\",\"mode\":\"hard\"}",
        "{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":false}", "{\"cmd\":\"target_power\",\"efuse\":2,\"enabled\":false,\"delay_ms\":5}",
        "{\"cmd\":\"module_power\"}", "{\"cmd\":\"module_power\",\"module\":false}", "{\"cmd\":\"module_power\",\"bridge\":true}",
        "{\"cmd\":\"gpio\"}", "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"off\"}", "{\"cmd\":\"gpio\",\"la\":\"all\",\"mode\":\"input\"}",
        "{\"cmd\":\"la_pull\"}", "{\"cmd\":\"la_pull\",\"la\":2,\"pull\":\"off\"}", "{\"cmd\":\"la_voltage\"}",
        "{\"cmd\":\"nrst\"}", "{\"cmd\":\"nrst\",\"assert\":false}", "{\"cmd\":\"analog_path\",\"path\":\"off\"}",
        "{\"cmd\":\"current_out\"}", "{\"cmd\":\"can_term\",\"on\":false}", "{\"cmd\":\"can_stop\"}", "{\"cmd\":\"fpga_image\"}",
        "{\"cmd\":\"usb_host\"}", "{\"cmd\":\"usb_host\",\"enabled\":false}", "{\"cmd\":\"usb_flash\",\"abort\":true}", "{\"cmd\":\"usb_check\"}",
        "{\"cmd\":\"prog_flash\",\"op\":\"abort\"}", "{\"cmd\":\"esp_flash\",\"op\":\"status\"}",
        "{\"cmd\":\"sequence\",\"op\":\"abort\"}", "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":1}",
        "{\"cmd\":\"lan_policy\",\"set\":\"open\"}", "{\"cmd\":\"lan_clients\",\"clear\":true}", "{\"cmd\":\"wifi_set\",\"ssid\":\"x\"}",
        "{\"cmd\":\"cloud_set\",\"host\":\"x\"}", "{\"cmd\":\"ota_begin\",\"size\":1}", "{\"cmd\":\"lease_acquire\"}",
        "{\"cmd\":\"calibrate\"}", "{\"cmd\":\"no_such_verb\"}",
    };
    static const char *const no[] = {
        "{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":true}", "{\"cmd\":\"target_power\",\"supply\":\"1v8\",\"enabled\":true,\"delay_ms\":9000}",
        "{\"cmd\":\"module_power\",\"module\":true}", "{\"cmd\":\"generate\"}", "{\"cmd\":\"replay\"}", "{\"cmd\":\"measure\"}",
        "{\"cmd\":\"dac_out\",\"path\":\"5v\",\"v\":1}", "{\"cmd\":\"dac_set\"}", "{\"cmd\":\"dac_control_loop\"}", "{\"cmd\":\"analog_path\",\"path\":\"5v\"}",
        "{\"cmd\":\"current_out\",\"ua\":4000}", "{\"cmd\":\"calibrate\",\"dac\":true}", "{\"cmd\":\"cal_switch\"}",
        "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}", "{\"cmd\":\"gpio\",\"la\":3,\"level\":1}", "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"out\"}",
        "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"off\",\"level\":1}", "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"a mode longer than the buffer\"}",
        "{\"cmd\":\"la_pull\",\"la\":2,\"pull\":\"up\"}", "{\"cmd\":\"la_step\"}", "{\"cmd\":\"la_voltage\",\"mv\":3300}", "{\"cmd\":\"nrst\",\"pulse_ms\":5}",
        "{\"cmd\":\"nrst\",\"assert\":true}", "{\"cmd\":\"spi_start\"}", "{\"cmd\":\"i2c_xfer\"}", "{\"cmd\":\"dap_start\"}", "{\"cmd\":\"uart_proxy_start\"}",
        "{\"cmd\":\"sensor_start\"}", "{\"cmd\":\"can_start\"}", "{\"cmd\":\"can_write\"}", "{\"cmd\":\"can_term\",\"on\":true}", "{\"cmd\":\"usb_host\",\"enabled\":true}",
        "{\"cmd\":\"usb_flash\",\"mode\":\"uf2\"}", "{\"cmd\":\"prog_flash\",\"op\":\"start\"}", "{\"cmd\":\"sequence\",\"op\":\"run\"}",
        "{\"cmd\":\"capture\"}", "{\"cmd\":\"capture_dual\"}", "{\"cmd\":\"la_capture\"}", "{\"cmd\":\"test\"}", "{\"cmd\":\"speedtest\"}",
        "{\"cmd\":\"wiring_default\",\"name\":\"x\"}", "{\"cmd\":\"fpga_image\",\"image\":1}",
    };
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_USB);
    for (size_t i = 0; i < sizeof(no) / sizeof(no[0]); i++) CHECK(gate(no[i], &c) == NULL, "cool: %s refused", no[i]);
    c.hot = true; c.temp_c = 97; c.resume_c = 70;
    for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) CHECK(gate(ok[i], &c) == NULL, "%s refused: %s", ok[i], s_why);
    for (size_t i = 0; i < sizeof(no) / sizeof(no[0]); i++) CHECK(code_is(gate(no[i], &c), BP_E_POD_TOO_HOT), "%s ran", no[i]);
    bp_errcode_t code = BP_E_NONE;
    size_t n = 0;
    const char *r = gate("{\"cmd\":\"generate\"}", &c);
    const bp_err_arg_t *a = r ? bp_err_noted(r, &code, &n) : NULL;
    CHECK(a && n == 2 && a[0].i == 97 && a[1].i == 70, "args: %s", r ? r : "-");
    /* a sequence's steps are checked too, and the policy gates still come first */
    c.seq_step = true;
    CHECK(code_is(gate("{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":true}", &c), BP_E_POD_TOO_HOT), "step");
    CHECK(gate("{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":false}", &c) == NULL, "off step");
    c = open_ctx(POLICY_SRC_LAN);
    c.hot = true; c.lan_policy = POD_LAN_LOCKED;
    CHECK(code_is(gate("{\"cmd\":\"calibrate\",\"dac\":true}", &c), BP_E_LAN_LOCKED), "policy first");
    /* SCPI asks without a JSON line: the form that drives */
    CHECK(!cmd_cool_of(cmd_find("gpio"), NULL) && !cmd_cool_of(cmd_find("target_power"), NULL) &&
          cmd_cool_of(cmd_find("dac_stop"), NULL), "no json");
}

static void test_lists_name_real_verbs(void) {
    /* A typo in either list would silently fail open (analog) or closed (safe mode). Every verb
       there must be one dispatch_line handles, which test_cmd_tier pins to cmd_tier's table. */
    static const char *const probe[] = {
        "ping", "status", "cloud_set", "cloud_status", "cloud_clear", "wifi_set", "wifi_status",
        "wifi_clear", "eth", "speedtest", "la_voltage", "usb_cc", "nrst", "target_power",
        "target_status", "power_status", "power_profile", "identity_public", "identity_pop",
        "identity_wipe", "dac_limits", "can_start", "can_write", "can_read", "can_status",
        "can_term", "can_respond", "can_stop", "generate", "capture", "measure", "load",
        "load_bin", "replay", "dac_set", "dac_mux", "cal_switch", "analog_path", "dac_out",
        "current_out", "adc_read", "calibrate", "dac_control_loop", "dac_loop_probe",
        "dac_loop_input",
    };
    int hw_ok = 0, analog = 0;
    for (size_t i = 0; i < sizeof(probe) / sizeof(probe[0]); i++) {
        CHECK(cmd_tier_known(probe[i]), "%s is not a known verb", probe[i]);
        hw_ok += cmd_gate_ok_without_hw(probe[i]);
        analog += cmd_gate_needs_analog(probe[i]);
    }
    CHECK(hw_ok == 28 && analog == 18, "list sizes changed: %d without hw, %d analog (update this test)",
          hw_ok, analog);
    CHECK(!cmd_gate_ok_without_hw("ota_begin") && !cmd_gate_needs_analog("la_capture"), "spot");
}

/* cmd_gate_device: the safe-mode and digital-board checks alone, as SCPI asks them with the JSON
   verb its command stands for. Same refusal texts as through cmd_gate_check, no tier or lease. */
static void test_device_gate(void) {
    CHECK(cmd_gate_device("capture", NULL, false, true, false) == NULL, "full board, no safe mode");
    const char *r = cmd_gate_device("capture", NULL, true, true, false);
    CHECK(r && strcmp(r, "safe mode: iCE40/PSRAM are off. Unplug and replug the pod") == 0, "safe: %s", r);
    CHECK(cmd_gate_device("target_power", NULL, true, true, false) == NULL, "power in safe mode");
    CHECK(starts(cmd_gate_device("measure", NULL, false, false, false), "this BenchPod has no analog front end"),
          "digital measure");
    CHECK(cmd_gate_device("la_pull", NULL, false, false, false) == NULL, "digital la_pull");
    CHECK(cmd_gate_device("capture_dual", "{\"adc_samples\":0}", false, false, false) == NULL, "LA-only dual");
    CHECK(cmd_gate_device("capture_dual", "{\"adc_samples\":16}", false, false, false) != NULL, "ADC dual");
    CHECK(cmd_gate_device("capture_dual", NULL, false, false, false) == NULL, "dual without json");
    CHECK(starts(cmd_gate_device("generate", NULL, true, false, false), "safe mode:"), "order");
    /* the same answer cmd_gate_check gives once the policy gates pass */
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.skip_hw = true;
    CHECK(gate("{\"cmd\":\"capture\"}", &c) == cmd_gate_device("capture", "{\"cmd\":\"capture\"}", true, true, false),
          "check vs device");
}

static void test_scpi_line_writes(void) {
    CHECK(!cmd_gate_scpi_line_writes("*IDN?"), "query");
    CHECK(!cmd_gate_scpi_line_writes("MEAS:VOLT?;:SYST:ERR?"), "two queries");
    CHECK(cmd_gate_scpi_line_writes("SOUR:VOLT 1.0"), "write");
    CHECK(cmd_gate_scpi_line_writes("MEAS:VOLT?;SOUR:VOLT 1"), "query then write");
    CHECK(cmd_gate_scpi_line_writes("SOUR:VOLT 1;MEAS:VOLT?"), "write then query");
    CHECK(cmd_gate_scpi_line_writes(""), "empty line");
    CHECK(cmd_gate_scpi_line_writes("*IDN?;"), "trailing empty part");
}

/* The client API check (features.toml min_client_api, BP0030 client_too_old). */
static int client_ok(const char *json, uint32_t min_api, int32_t *sent) {
    char cmd[32] = {0};
    const char *p = strstr(json, "\"cmd\":\"");
    if (p) {
        p += 7;
        size_t n = strcspn(p, "\"");
        if (n >= sizeof(cmd)) n = sizeof(cmd) - 1;
        memcpy(cmd, p, n);
    }
    return cmd_gate_client_api(cmd_find(cmd), json, min_api, sent);
}

static void test_client_api(void) {
    int32_t sent = -1;
    CHECK(BP_MIN_CLIENT_API == 2u, "the override did not take: %u", (unsigned)BP_MIN_CLIENT_API);

    /* min_client_api 0 (today): nothing is refused, a client that sends nothing included. */
    CHECK(client_ok("{\"cmd\":\"generate\",\"wave\":\"sine\"}", 0, &sent) && sent == 0, "min 0 refused");
    CHECK(client_ok("{\"cmd\":\"no_such_verb\"}", 0, &sent), "min 0 refused an unknown verb");

    /* Raised: below it is refused, at or above it runs. */
    const uint32_t min = BP_MIN_CLIENT_API;
    CHECK(!client_ok("{\"cmd\":\"generate\",\"wave\":\"sine\"}", min, &sent) && sent == 0, "no client_api ran");
    CHECK(!client_ok("{\"cmd\":\"generate\",\"client_api\":1}", min, &sent) && sent == 1, "client_api 1 ran (sent %d)", (int)sent);
    CHECK(client_ok("{\"cmd\":\"generate\",\"client_api\":2}", min, &sent) && sent == 2, "client_api 2 refused");
    CHECK(client_ok("{\"client_api\":7,\"cmd\":\"uart_open\"}", min, &sent) && sent == 7, "client_api 7 refused");
    CHECK(!client_ok("{\"cmd\":\"no_such_verb\",\"client_api\":1}", min, &sent), "an unknown verb ran");
    /* Not a number, negative, or only nested (a carried profile or definition): 0. */
    CHECK(!client_ok("{\"cmd\":\"generate\",\"client_api\":\"abc\"}", min, &sent) && sent == 0, "text counted");
    CHECK(!client_ok("{\"cmd\":\"generate\",\"client_api\":-3}", min, &sent) && sent == 0, "negative counted");
    CHECK(!client_ok("{\"cmd\":\"generate\",\"client_api\":2x}", min, &sent) && sent == 0, "2x counted");
    CHECK(!client_ok("{\"cmd\":\"wiring_put\",\"profile\":{\"client_api\":9}}", min, &sent) && sent == 0,
          "a nested client_api counted (sent %d)", (int)sent);
    CHECK(client_ok("{\"cmd\":\"generate\",\"client_api\":99999999999}", min, &sent) && sent == INT32_MAX,
          "a huge client_api: sent %d", (int)sent);

    /* What a client needs to find out and say so, and to let go of the pod: always. */
    static const char *const any[] = { "status", "diag", "ping", "lease_release",
                                       /* an old client can still update or roll back the pod */
                                       "ota_status", "ota_begin", "ota_data", "ota_end", "ota_commit",
                                       "ota_abort", "ota_selftest", "blob_status", "identity_public" };
    for (size_t i = 0; i < sizeof(any) / sizeof(any[0]); i++) {
        char line[64];
        snprintf(line, sizeof(line), "{\"cmd\":\"%s\"}", any[i]);
        CHECK(client_ok(line, min, &sent), "%s refused for an old client", any[i]);
        CHECK(client_ok(line, UINT32_MAX, &sent), "%s refused at the highest minimum", any[i]);
    }
    /* And nothing else: the list stays short. */
    size_t n = 0, flagged = 0;
    const cmd_desc_t *rows = cmd_table_rows(&n);
    for (size_t i = 0; i < n; i++) {
        if (!cmd_has(&rows[i], CMD_F_ANY_CLIENT)) continue;
        flagged++;
        int known = 0;
        for (size_t j = 0; j < sizeof(any) / sizeof(any[0]); j++)
            known |= strcmp(rows[i].key.name, any[j]) == 0;
        CHECK(known, "%s runs for any client: add it to the docs and this list", rows[i].key.name);
    }
    CHECK(flagged == sizeof(any) / sizeof(any[0]), "%zu rows run for any client", flagged);
    CHECK(!client_ok("{\"cmd\":\"lease_acquire\",\"ttl_s\":60}", min, &sent), "lease_acquire ran");
}

/* A running sequence's step (seq_step) was checked as its origin at prepare: its origin's connection may be gone
   (unpaired-looking), a lease or a new tunnel's lower tier may be in force, and it still runs. The device gates stay. */
static void test_seq_step(void) {
    cmd_gate_ctx_t c = open_ctx(POLICY_SRC_LAN);
    c.lan_pairing = true; c.lan_paired = false; c.usb_link = false;   /* the origin's link is gone */
    c.lan_policy = POD_LAN_LOCKED; c.lease_active = true; c.lease_left_s = 60;
    const char *wr = "{\"cmd\":\"gpio_write\",\"la\":13,\"value\":0}";
    CHECK(gate(wr, &c) != NULL, "not a step: refused");
    c.seq_step = true;
    CHECK(gate(wr, &c) == NULL, "a step runs: %s", s_why);
    cmd_gate_ctx_t t = open_ctx(POLICY_SRC_CLOUD);
    t.tunnel_max_tier = 0; t.seq_step = true;
    CHECK(gate(wr, &t) == NULL, "a step past a tunnel's new tier runs: %s", s_why);
    c.skip_hw = true;
    CHECK(gate(wr, &c) != NULL, "safe mode still refuses a step");
    c.skip_hw = false; c.has_analog = false;
    CHECK(gate("{\"cmd\":\"dac_out\",\"value\":1}", &c) != NULL, "the digital board still refuses an analog step");
}

int main(void) {
    test_open_pod_passes();
    test_locked_lan();
    test_pairing();
    test_lease();
    test_admin_lease();
    test_tunnel_max_tier();
    test_device_gate();
    test_safe_mode();
    test_digital_board();
    test_module_off();
    test_heat();
    test_lists_name_real_verbs();
    test_scpi_line_writes();
    test_client_api();
    test_seq_step();
    if (failures) { printf("test_cmd_gate: %d FAILED\n", failures); return 1; }
    printf("test_cmd_gate: all passed\n");
    return 0;
}
