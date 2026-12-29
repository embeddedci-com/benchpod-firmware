// The bridge's mode: paired with one pod ("BenchPod"), or for everything on its port ("Generic").
//
// The first start with a cable decides by itself: a pod on a direct cable pairs, a switch or another device
// makes the bridge generic. After that only a person changes the mode: from the pod, from a paired computer,
// or with the buttons. The Wi-Fi settings, the identity and its certificate stay.
//
// Nothing changes on the fly: what is asked for is stored, and the next start acts on it
// (components/bridge_core/mode_plan.c). So a phone, a pod or the power can disappear at any point.
//
// NVS "uplink": mode, saved (settings of the generic mode), trial (new
// settings), and for one start only: open (phone setup), lost (the network that did not work), any (a PAIR
// press), try (pod mode on trial). The
// settings of the pod mode are in creds.c.
#include <string.h>

#include "mode.h"
#include "uplink.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#define SETUP_US 300000000LL         // phone setup, when there are settings to go back to
#define FAILED_IDLE_US 60000000LL    // ... after settings that failed, when no phone comes
#define TRIAL_US 60000000LL
#define TRIAL_HOLD_US 5000000LL      // pod mode has no IP address to wait for: joined for this long is good
#define TRY_POD_US 60000000LL
#define ANSWER_US 12000000LL         // a pod on a direct cable has asked to pair by then

static const char *TAG = "mode";
// The control, HTTP server, uplink, button and mode tasks all come here. One of them at a time decides and writes.
// Never held while something waits for another of these tasks (portal_close waits for the HTTP server's).
static SemaphoreHandle_t lock;
#define LOCK() xSemaphoreTakeRecursive(lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGiveRecursive(lock)

static nvs_handle_t store;
static bool labelled;
static char label[31];
static mode_plan_t plan;
static uplink_config_t settings;     // on trial or saved, for the generic bridge and for try_pod
static volatile bool submitted;      // the phone's settings are stored, the restart follows
static volatile bool leaving;        // mode_restart_soon
static volatile bool erased;         // a restart follows, and nothing may be stored again before it
static volatile bool closing;        // the pod sent settings: phone setup ends, then the bridge joins
static int64_t opened, phone_seen;   // phone setup
static int64_t trial_from, joined_from, direct_from, try_from;
static uint8_t trouble;              // the last bridge state on trial that says what is wrong
static char lost[33];                // the network that did not work, for the setup page

static bool put_u8(const char *key, uint8_t v) { return nvs_set_u8(store, key, v) == ESP_OK; }
static bool drop(const char *key)
{
    esp_err_t err = nvs_erase_key(store, key);
    return err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND;
}
static bool commit(void) { return nvs_commit(store) == ESP_OK; }
static bool load(const char *key, uplink_config_t *c)
{
    size_t n = sizeof(*c);
    return nvs_get_blob(store, key, c, &n) == ESP_OK && n == sizeof(*c) && c->ssid[0] && !c->ssid[32] &&
           !c->pass[64] && (!c->pass[0] || strlen(c->pass) >= 8);
}
static uint8_t take_u8(const char *key)  // for this start only: a crash must not repeat it
{
    uint8_t v = 0;
    if (nvs_get_u8(store, key, &v) == ESP_OK && !(drop(key) && commit()))
        ESP_LOGE(TAG, "could not clear %s", key);
    return v;
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    board_reboot();
}
void mode_restart_soon(void)
{
    if (leaving)
        return;
    leaving = true;
    if (xTaskCreate(restart_task, "restart", 2048, NULL, 10, NULL) != pdPASS)
        board_reboot();
}

bool mode_labelled(void) { return labelled; }
const char *mode_label(void) { return label; }
uint8_t mode_current(void) { return plan.mode; }
bool mode_setup_open(void) { return plan.setup; }
bool mode_on_trial(void) { return plan.trial; }
bool mode_wifi(uplink_config_t *c)
{
    *c = settings;
    return settings.ssid[0] != 0;
}

bool mode_boot(void)
{
    lock = xSemaphoreCreateRecursiveMutex();
    ESP_ERROR_CHECK(lock ? ESP_OK : ESP_ERR_NO_MEM);
    // An app update cannot add a setup partition or issue a per-device QR label.
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "setup");
    if (!part || esp_partition_read(part, 0, label, 30) != ESP_OK || memcmp(label, "BPS1", 4) ||
        strspn(label + 4, "0123456789abcdef") != 26)
        return false;
    ESP_ERROR_CHECK(nvs_open("uplink", NVS_READWRITE, &store));
    labelled = true;

    uint8_t key[BWP_KEY_LEN], pub[32];
    uplink_config_t saved = {0}, trial = {0};
    mode_state_t s = {.paired = pairkey_load(key, pub), .pod_wifi = creds_present()};
    memset(key, 0, sizeof(key));
    nvs_get_u8(store, "mode", &s.mode);
    s.saved = load("saved", &saved);
    s.trial = load("trial", &trial);
    s.open = take_u8("open");
    s.try_pod = take_u8("try");
    bool any = take_u8("any");
    size_t lost_len = sizeof(lost);
    if (nvs_get_blob(store, "lost", lost, &lost_len) == ESP_OK) {
        lost[sizeof(lost) - 1] = 0;
        drop("lost");
        commit();
    }
    plan = mode_plan(&s);

    // The settings first, then the mode, then what is left over: a power loss in between repeats this.
    bool ok = true;
    if (plan.saved_to_pod)
        ok = creds_store(saved.ssid, strlen(saved.ssid), saved.pass) == ESP_OK;
    if (plan.pod_to_saved) {
        size_t n;
        memset(&saved, 0, sizeof(saved));
        ok = creds_load(saved.ssid, &n, saved.pass) &&
             nvs_set_blob(store, "saved", &saved, sizeof(saved)) == ESP_OK && commit();
    }
    if (ok && plan.store_mode)
        ok = put_u8("mode", plan.mode) && commit();
    if (ok && plan.drop_saved)
        ok = drop("saved") && commit();
    if (ok && plan.drop_pod_wifi)
        ok = creds_clear() == ESP_OK;
    if (!ok)
        ESP_LOGE(TAG, "could not store the mode or its settings");

    if (plan.trial)
        settings = trial;
    else if (plan.mode != MODE_POD)
        settings = saved;
    if ((plan.trial && !plan.uplink) || plan.try_pod)
        creds_override(settings.ssid, settings.pass);
    memset(&saved, 0, sizeof(saved));
    memset(&trial, 0, sizeof(trial));

    if (!s.paired) {
        if (plan.mode == MODE_UNDECIDED || plan.try_pod)
            autopair_start(any || plan.try_pod);
        else
            autopair_deny();
    }
    static const char *names[] = {"", "BenchPod", "Generic", "not decided yet"};
    ESP_LOGI(TAG, "mode %s%s%s%s", names[plan.mode], plan.setup ? ", phone setup" : "",
             plan.trial ? ", new Wi-Fi settings on trial" : "", plan.try_pod ? ", BenchPod mode on trial" : "");
    return plan.uplink;
}

// ---- requests

static bwp_result_t locked_set(uint8_t mode, const char **msg)
{
    if (mode != MODE_POD && mode != MODE_GENERIC)
        return BWP_E_BAD_REQUEST;
    if (!labelled) {
        *msg = "this bridge has no setup label: it only works with a BenchPod";
        return BWP_E_UNSUPPORTED;
    }
    if (mode == plan.mode && !plan.trial)
        return BWP_OK;
    if (leaving || erased || submitted || plan.trial || ota_active() || ota_pending_verify()) {
        *msg = "an update or new Wi-Fi settings are in progress";
        return BWP_E_BUSY;
    }
    // The pod that asks is on the cable, so there is nothing to try out.
    if (!put_u8("mode", mode) || !commit())
        return BWP_E_STORAGE;
    ESP_LOGW(TAG, "the pod asked for mode %u", mode);
    mode_restart_soon();
    return BWP_OK;
}
bwp_result_t mode_set(uint8_t mode, const char **msg)
{
    LOCK();
    bwp_result_t r = locked_set(mode, msg);
    UNLOCK();
    return r;
}

static bool locked_try_pod(void)
{
    if (!put_u8("try", 1) || !commit())
        return false;
    ESP_LOGW(TAG, "a paired computer asked for the BenchPod mode");
    return true;
}
bool mode_try_pod(void)
{
    LOCK();
    bool r = locked_try_pod();
    UNLOCK();
    return r;
}

static bool decide_generic(void)
{
    if (!put_u8("mode", MODE_GENERIC) || !commit())
        return false;
    plan.mode = MODE_GENERIC;
    if (!control_paired())
        autopair_deny();
    return true;
}
bool mode_stay_generic(void)
{
    LOCK();
    bool ok = plan.mode == MODE_GENERIC || (!leaving && !erased && decide_generic());
    UNLOCK();
    return ok;
}

static void locked_pod_seen(void)
{
    if (!labelled || leaving || erased)
        return;
    if (plan.try_pod) {
        // Settings, mode, leftovers: as in mode_boot.
        if (creds_store(settings.ssid, strlen(settings.ssid), settings.pass) == ESP_OK &&
            put_u8("mode", MODE_POD) && commit()) {
            drop("saved");
            commit();
            plan.try_pod = false;
            plan.mode = MODE_POD;
            ESP_LOGI(TAG, "a pod answered: mode BenchPod");
        }
    } else if (plan.mode == MODE_UNDECIDED && control_paired()) {
        if (plan.uplink) {
            ESP_LOGI(TAG, "paired with a pod on a direct cable: restarting in mode BenchPod");
            mode_restart_soon();  // the next start stores the mode and moves the settings
        } else if (put_u8("mode", MODE_POD) && commit()) {
            plan.mode = MODE_POD;
            ESP_LOGI(TAG, "paired with a pod: mode BenchPod");
        }
    }
}
void mode_pod_seen(void)
{
    LOCK();
    locked_pod_seen();
    UNLOCK();
}

static bool store_trial(const uplink_config_t *c)
{
    return nvs_set_blob(store, "trial", c, sizeof(*c)) == ESP_OK && commit();
}

static bool locked_phone_save(const uplink_config_t *c)
{
    if (leaving || erased)
        return false;
    submitted = true;
    if ((autopair_pressed() && !put_u8("any", 1)) || !store_trial(c)) {
        submitted = false;
        return false;
    }
    return true;
}
bool mode_phone_save(const uplink_config_t *c)
{
    LOCK();
    bool r = locked_phone_save(c);
    UNLOCK();
    return r;
}

static bwp_result_t locked_set_wifi(const char *ssid, size_t ssid_len, const char *pass)
{
    if (leaving || erased || submitted)
        return BWP_E_BUSY;
    if (labelled && plan.mode == MODE_GENERIC) {
        uplink_config_t c = {0};
        if (ssid_len >= sizeof(c.ssid) || strlen(pass) >= sizeof(c.pass))
            return BWP_E_BAD_REQUEST;
        memcpy(c.ssid, ssid, ssid_len);
        strcpy(c.pass, pass);
        if (!store_trial(&c))
            return BWP_E_STORAGE;
        mode_restart_soon();
        return BWP_OK;
    }
    if (creds_store(ssid, ssid_len, pass) != ESP_OK)
        return BWP_E_STORAGE;
    plan.trial = false;
    if (labelled) {  // the phone's, on trial or waiting behind phone setup: this is newer
        drop("trial");
        commit();
    }
    plan.settings = true;
    if (plan.setup)
        closing = true;  // not here: it can take longer than the pod waits for its answer
    else
        wifi_creds_changed();
    return BWP_OK;
}
bwp_result_t mode_set_wifi(const char *ssid, size_t ssid_len, const char *pass)
{
    LOCK();
    bwp_result_t r = locked_set_wifi(ssid, ssid_len, pass);
    UNLOCK();
    return r;
}

static esp_err_t locked_clear_wifi(void)
{
    esp_err_t err = creds_clear();
    if (!labelled)
        return err;
    if (!drop("saved") || !drop("trial") || !commit())
        err = ESP_FAIL;
    erased = err == ESP_OK;
    return err;
}
esp_err_t mode_clear_wifi(void)
{
    LOCK();
    esp_err_t r = locked_clear_wifi();
    UNLOCK();
    return r;
}

void mode_erasing(bool on)
{
    LOCK();
    erased = on;
    UNLOCK();
}

bool mode_erase(void)
{
    LOCK();
    erased = true;
    bool ok = !labelled || (nvs_erase_all(store) == ESP_OK && commit());
    if (!ok)
        erased = false;
    UNLOCK();
    return ok;
}

// True: a pod other than the known one may pair.
static bool locked_button(void)
{
    if (!labelled || leaving || erased || submitted || ota_active() || ota_pending_verify())
        return false;
    if (plan.try_pod) {
        autopair_start(true);
        try_from = esp_timer_get_time();
        return true;
    }
    if (plan.setup) {  // no restart: a phone may be busy on the page
        opened = phone_seen = esp_timer_get_time();
        if (!control_paired())
            autopair_button();
        return false;
    }
    if (put_u8("open", SETUP_ASKED) && commit())
        board_reboot();
    return false;
}
void mode_button(void)
{
    LOCK();
    bool other = locked_button();
    UNLOCK();
    if (other)
        control_allow_other_pod();
}

static void trial_failed(void)
{
    ESP_LOGW(TAG, "could not join with the new Wi-Fi settings: back to phone setup");
    uint8_t why = plan.uplink && uplink_online() ? SETUP_NO_ADDRESS
                  : trouble == BWP_ST_NO_AP          ? SETUP_NOT_FOUND
                  : trouble == BWP_ST_AUTH_FAILED    ? SETUP_PASSWORD
                                                     : SETUP_FAILED;
    nvs_set_blob(store, "lost", settings.ssid, sizeof(settings.ssid));
    drop("trial");
    put_u8("open", why);
    commit();
    board_reboot();
}

static void locked_trial_result(bool ok)
{
    if (!plan.trial || leaving || erased)
        return;
    if (!ok) {
        trial_failed();
        return;
    }
    if (nvs_set_blob(store, "saved", &settings, sizeof(settings)) != ESP_OK || !put_u8("mode", plan.mode) ||
        !drop("trial") || !commit())
        return;  // tried again at the next call
    plan.trial = false;
    ESP_LOGI(TAG, "new Wi-Fi settings kept");
}
void mode_trial_result(bool ok)
{
    LOCK();
    locked_trial_result(ok);
    UNLOCK();
}

// ---- the task

static void poll_setup(int64_t now)
{
    if (portal_phones() > 0)
        phone_seen = now;
    if (!plan.settings || submitted || ota_active())
        return;  // nothing to go back to: open until there are settings
    if (now - opened >= SETUP_US || (plan.failed && now - phone_seen >= FAILED_IDLE_US)) {
        ESP_LOGI(TAG, "phone setup is over: back to the stored settings");
        board_reboot();
    }
}

static void poll_pod_trial(int64_t now)
{
    uint8_t st = wifi_state();
    if (st == BWP_ST_CONNECTED) {
        if (!joined_from)
            joined_from = now;
        if (now - joined_from >= TRIAL_HOLD_US &&
            creds_store(settings.ssid, strlen(settings.ssid), settings.pass) == ESP_OK && drop("trial") && commit()) {
            plan.trial = false;
            ESP_LOGI(TAG, "new Wi-Fi settings kept");
            return;
        }
    } else {
        joined_from = 0;
    }
    // The bridge joins with the pod's MAC, so the time starts when there is a pod.
    if (!trial_from && st != BWP_ST_WAIT_POD && st != BWP_ST_UNCONFIGURED)
        trial_from = now;
    if (trial_from && !joined_from && now - trial_from >= TRIAL_US)
        trial_failed();
}

// Set up by phone, and no pod has paired: the cable decides once the bridge is on the network. The first
// cable, when there was none yet.
static void poll_undecided(int64_t now)
{
    if (plan.trial || control_paired())
        return;
    bool shared = autopair_shared();
    if (!shared && autopair_allowed() && autopair_heard()) {
        if (!direct_from)
            direct_from = now;
    } else {
        direct_from = 0;
    }
    if (!shared && !(direct_from && now - direct_from >= ANSWER_US))
        return;
    if (decide_generic())
        ESP_LOGI(TAG, "%s: mode Generic", shared ? "several devices or a switch" : "not a pod on the cable");
}

void mode_poll(int64_t now)
{
    autopair_tick();
    if (closing && !leaving && !erased) {
        ESP_LOGI(TAG, "the pod sent Wi-Fi settings: phone setup is over");
        portal_close();  // without the lock: a page that is being saved needs it
        plan.setup = closing = false;
        wifi_creds_changed();
    }
    LOCK();
    if (plan.trial) {
        uint8_t st = wifi_state();
        if (st == BWP_ST_AUTH_FAILED || st == BWP_ST_NO_AP)
            trouble = st;
    }
    if (leaving || erased)
        ;  // the restart follows
    else if (plan.setup)
        poll_setup(now);
    else if (plan.trial && !plan.uplink)
        poll_pod_trial(now);
    else if (plan.try_pod && now - try_from >= TRY_POD_US) {
        ESP_LOGW(TAG, "no pod answered: back to mode Generic");
        board_reboot();
    } else if (plan.uplink && plan.mode == MODE_UNDECIDED)
        poll_undecided(now);
    UNLOCK();
}

static void mode_task(void *arg)
{
    for (;;) {
        mode_poll(esp_timer_get_time());
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void mode_start(void)
{
    if (!labelled)
        return;
    if (plan.setup) {
        opened = phone_seen = esp_timer_get_time();
        portal_start(plan.failed, lost);
    }
    if (xTaskCreate(mode_task, "mode", 4096, NULL, 3, NULL) != pdPASS)
        ESP_LOGE(TAG, "no memory for the mode task");
}
