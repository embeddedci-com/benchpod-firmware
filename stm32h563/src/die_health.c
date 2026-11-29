/*
 * die_health.c — see die_health.h.
 */
#include "die_health.h"
#include "mcu_adc.h"
#include "stm32h5xx_hal.h"
#include "bp_log.h"

#define DIE_TEMP_WARN_C   95     /* one log line when the die reaches this */
#define DIE_ADC_SAMPLES   4u

static int      s_temp_c = DIE_HEALTH_UNKNOWN;
static int      s_vdda_mv;
static volatile bool     s_pvd_low;
static volatile uint32_t s_pvd_trips;
static bool     s_pvd_on;
static bool     s_hot_said;
static uint32_t s_last_ms;
static bool     s_have_last;

static void pvd_start(void)
{
    PWR_PVDTypeDef cfg = { .PVDLevel = PWR_PVDLEVEL_6, .Mode = PWR_PVD_MODE_NORMAL };   /* ~2.85 V, polled */
    HAL_PWR_ConfigPVD(&cfg);
    HAL_PWR_EnablePVD();
    s_pvd_on = true;
}

void die_health_poll(uint32_t now_ms)
{
    if (!mcu_adc_ready()) return;
    if (!s_pvd_on) pvd_start();

    bool low = __HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) != 0U;
    if (low && !s_pvd_low) {
        s_pvd_trips++;
        LOG_W("[power] VDD under 2.85 V (trip %lu)\n", (unsigned long)s_pvd_trips);
    }
    s_pvd_low = low;

    if (s_have_last && (uint32_t)(now_ms - s_last_ms) < DIE_HEALTH_PERIOD_MS) return;
    s_have_last = true;
    s_last_ms = now_ms;

    /* VREFINT first: the real VDDA scales both the temperature and, for the record, the supply. */
    uint32_t raw;
    if (mcu_adc_read_raw_avg(ADC_CHANNEL_VREFINT, DIE_ADC_SAMPLES, &raw) == 0 && raw != 0U)
        s_vdda_mv = (int)__LL_ADC_CALC_VREFANALOG_VOLTAGE(raw, LL_ADC_RESOLUTION_12B);
    if (s_vdda_mv > 0 && mcu_adc_read_raw_avg(ADC_CHANNEL_TEMPSENSOR, DIE_ADC_SAMPLES, &raw) == 0) {
        int32_t t = __LL_ADC_CALC_TEMPERATURE((uint32_t)s_vdda_mv, raw, LL_ADC_RESOLUTION_12B);
        if (t > -60 && t < 160) s_temp_c = (int)t;   /* the macro's error value is far outside */
    }
    if (s_temp_c != DIE_HEALTH_UNKNOWN && s_temp_c >= DIE_TEMP_WARN_C && !s_hot_said) {
        s_hot_said = true;
        LOG_W("[power] die temperature %d C\n", s_temp_c);
    }
}

int      die_health_temp_c(void)     { return s_temp_c; }
int      die_health_vdda_mv(void)    { return s_vdda_mv; }
bool     die_health_pvd_low(void)    { return s_pvd_low; }
uint32_t die_health_pvd_trips(void)  { return s_pvd_trips; }
