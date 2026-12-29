// Host test of the buttons: the real button task of main/board.c, with a simulated pin and clock.
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "bridge.h"
#include "mode.h"
#include "uplink.h"
#include "driver/gpio.h"
#include "freertos/task.h"

static int checks, failures;
#define CHECK(c) \
    do { \
        checks++; \
        if (!(c)) { \
            failures++; \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #c); \
        } \
    } while (0)

// When the pin goes down and up, in ms, in turns. The last one stays.
static const int *edges;
static int pin, now, end;
static jmp_buf over;
static char events[200];
static bool online, computer_asks, erase_works;
static void (*task)(void *);

static void event(const char *what) { snprintf(events + strlen(events), sizeof(events) - strlen(events), "%s@%d ", what, now / 100); }
int64_t esp_timer_get_time(void) { return (int64_t)now * 1000; }
int gpio_get_level(int p)
{
    int level = 1;
    for (int i = 0; edges[i] >= 0 && now >= edges[i]; i++)
        level = !level;
    return p == pin ? level : 1;
}
esp_err_t gpio_set_level(int p, uint32_t v) { return ESP_OK; }
esp_err_t gpio_config(const gpio_config_t *c) { return ESP_OK; }
void vTaskDelay(unsigned ms)
{
    now += (int)ms;
    if (now >= end)
        longjmp(over, 1);
}
void esp_restart(void) { event("restart"); longjmp(over, 1); }
int xTaskCreate(void (*fn)(void *), const char *n, unsigned s, void *a, int p, void *h) { task = fn; return pdPASS; }
bool bridge_factory_reset(void) { event("erase"); return erase_works; }
void mode_button(void) { event("press"); }
bool management_press(int64_t start) { CHECK(online); event(computer_asks ? "approve" : "nobody"); return computer_asks; }
bool uplink_active(void) { return online; }
bool control_paired(void) { return true; }
bool ota_active(void) { return false; }
uint8_t wifi_state(void) { return BWP_ST_CONNECTED; }

static const char *run(int button, int ms, const int *when)
{
    pin = button, edges = when, now = 0, end = ms, events[0] = 0;
    if (!setjmp(over))
        task(NULL);
    return events;
}
#define RUN(button, ms, ...) run(button, ms, (const int[]){__VA_ARGS__, -1})
#define IS(got, want) CHECK(!strcmp(got, want) || (printf("  got \"%s\"\n", events), false))

int main(void)
{
    board_start_tasks();
    erase_works = true;

    // Short: once, when it is let go, however long below the ten seconds
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 1200), "press@12 ");
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 4500), "press@45 ");
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 10800), "press@108 ");
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 1200, 3000, 3200), "press@12 press@32 ");
    // Two presses never add up to a long one.
    IS(RUN(PIN_BTN_PAIR, 30000, 1000, 8000, 8100, 15000), "press@80 press@150 ");
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 1020), "");  // a glitch: seen once

    // Long: once, while it is still down, and no press when it is let go
    IS(RUN(PIN_BTN_PAIR, 60000, 1000), "erase@110 restart@110 ");
    IS(RUN(PIN_BTN_PAIR, 60000, 1000, 11500), "erase@110 restart@110 ");
    erase_works = false;  // the storage fails: no restart, and nothing else until the next hold
    IS(RUN(PIN_BTN_PAIR, 60000, 1000, 30000), "erase@110 ");
    IS(RUN(PIN_BTN_PAIR, 60000, 1000, 30000, 31000, 31200), "erase@110 press@312 ");
    erase_works = true;

    // Down since the start: still held after the erase, or a broken pull-up. Nothing, until it was up once.
    IS(RUN(PIN_BTN_PAIR, 600000, 0), "");
    IS(RUN(PIN_BTN_PAIR, 60000, 0, 5000), "");
    IS(RUN(PIN_BTN_PAIR, 60000, 0, 5000, 7000, 7200), "press@72 ");

    // On its network a press is for a computer that asks, else for phone setup. Long is the same.
    online = true;
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 1200), "nobody@12 press@12 ");
    computer_asks = true;
    IS(RUN(PIN_BTN_PAIR, 20000, 1000, 1200), "approve@12 ");
    IS(RUN(PIN_BTN_PAIR, 20000, 1000), "erase@110 restart@110 ");

    // FACTORY does nothing while the bridge runs.
    IS(RUN(PIN_BTN_FACTORY, 60000, 1000, 1200, 3000), "");
    printf("board: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
