/*
 * die_health.c — see die_health.h.
 */
#include "die_health.h"
#include "mcu_adc.h"
#include "stm32h5xx_hal.h"
#include "ina238.h"
#include "i2c_bus.h"
#include "bp_log.h"
#include "heat_off.h"       /* HEAT_OFF_C */
#include "fault_inject.h"

#define DIE_TEMP_HOT_C    (HEAT_OFF_C + 5)   /* what an injected `hot` reads */
#define DIE_ADC_SAMPLES   4u
#define SAG_REPORT_MS     1000u  /* a chattering supply: one log line and one INA read a second */
#define SAG_VIN_FRESH_MS  20u    /* the 5 V input is "at the sag" only when read this soon after it */
/* Above FreeRTOS's syscall priority, so a critical section cannot hold it back while VDD falls.
   The handler calls no FreeRTOS function. */
#define PVD_IRQ_PRIO      1u

static int      s_temp_c = DIE_HEALTH_UNKNOWN;
static int      s_vdda_mv;
static volatile bool s_pvd_low;
static bool     s_pvd_on;
static uint32_t s_temp_reads;
static uint32_t s_last_ms;
static bool     s_have_last;

static uint32_t s_sag_read_ms, s_sag_report_ms;
static uint32_t s_sags_reported;

/* Written by the PVD interrupt and by the worker with interrupts off. */
static vdd_sag_t s_sag __attribute__((section(".noinit")));
static vdd_sag_t s_sag_prev;
static bool      s_brownout;

bool die_health_boot(bool power_lost)
{
    s_brownout = vdd_sag_boot(&s_sag, power_lost, &s_sag_prev);
    return s_brownout;
}

/* EXTI line 16 (PVD and AVD share it; the AVD stays off). Its rising edge is VDD falling under the
   threshold (RM0481, 10.6.3). */
void PVD_AVD_IRQHandler(void)
{
    __HAL_PWR_PVD_EXTI_CLEAR_RISING_FLAG();
    vdd_sag_note_pvd(&s_sag, HAL_GetTick());
    __DSB();   /* the flag is clear before the return, so the interrupt does not run twice */
}

void die_health_start(void)
{
    if (s_pvd_on) return;
    PWR_PVDTypeDef cfg = { .PVDLevel = PWR_PVDLEVEL_6, .Mode = PWR_PVD_MODE_NORMAL };
    HAL_PWR_ConfigPVD(&cfg);
    HAL_PWR_EnablePVD();
    /* Let the detector settle, so turning it on is not counted as a sag. VDD that is low all along
       has no edge left: the poll sees that one. */
    HAL_Delay(1);
    __HAL_PWR_PVD_EXTI_ENABLE_RISING_EDGE();
    __HAL_PWR_PVD_EXTI_CLEAR_RISING_FLAG();
    __HAL_PWR_PVD_EXTI_ENABLE_IT();
    HAL_NVIC_ClearPendingIRQ(PVD_AVD_IRQn);
    HAL_NVIC_SetPriority(PVD_AVD_IRQn, PVD_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(PVD_AVD_IRQn);
    s_pvd_on = true;
}

/* VDDA from VREFINT, 0 when it could not be read. Also the last value for the readers. */
static uint32_t read_vdda(void)
{
    uint32_t raw = 0;
    if (mcu_adc_read_raw_avg(ADC_CHANNEL_VREFINT, DIE_ADC_SAMPLES, &raw) != 0) return 0u;
    uint32_t mv = vdd_sag_mv(*VREFINT_CAL_ADDR, raw);
    if (mv) s_vdda_mv = (int)mv;
    return mv;
}

/* One poll of the sag record with a fresh reading (0: none). */
static void sag_step(uint32_t mv, uint32_t now_ms)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* Read here: a trip right before must not be ended by an older "not low". */
    s_pvd_low = s_pvd_on && __HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) != 0U;
    vdd_sag_step(&s_sag, s_pvd_low, mv, now_ms);
    if (primask == 0U) __enable_irq();
}

/* A sag that has not been reported yet: the 5 V input beside it and one log line. */
static void sag_report(uint32_t now_ms)
{
    vdd_sag_t r;
    die_health_sag(&r);
    if (r.sags == s_sags_reported) return;
    if (s_sags_reported && (uint32_t)(now_ms - s_sag_report_ms) < SAG_REPORT_MS) return;
    s_sags_reported = r.sags;
    s_sag_report_ms = now_ms;
    uint16_t vin = 0;
    if ((uint32_t)(HAL_GetTick() - r.last_ms) <= SAG_VIN_FRESH_MS && ina_pod_present() &&
        ina238_read_bus_mv(I2C_ADDR_INA_POD, &vin) == 0) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        vdd_sag_note_vin(&s_sag, r.sags, vin);
        if (primask == 0U) __enable_irq();
    } else {
        vin = 0;
    }
    /* 0 mV: not measured (the sag was over before the reading, or the 5 V was not read in time). */
    LOG_W("[power] 3.3 V sag %lu at %lu ms: %s, lowest reading %u mV, 5 V input %u mV (0: not measured)\n",
          (unsigned long)r.sags, (unsigned long)r.last_ms,
          r.pvd ? "VDD detector tripped (2.76 V)" : "reading under 3.0 V", r.sag_mv, vin);
}

void die_health_poll(uint32_t now_ms)
{
    uint32_t mv = 0;
    const bool adc = mcu_adc_ready();
    const bool due = !s_have_last || (uint32_t)(now_ms - s_last_ms) >= DIE_HEALTH_PERIOD_MS;
    if (adc && (due || (s_sag.low && (uint32_t)(now_ms - s_sag_read_ms) >= DIE_HEALTH_SAG_MS))) {
        s_sag_read_ms = now_ms;
        mv = read_vdda();
    }
    /* The interrupt can be newer than the caller's time: take the time again. */
    sag_step(mv, HAL_GetTick());
    sag_report(now_ms);

    if (!adc || !due) return;
    s_have_last = true;
    s_last_ms = now_ms;

    /* The VDDA read above scales the temperature. */
    uint32_t raw;
    if (mv > 0 && mcu_adc_read_raw_avg(ADC_CHANNEL_TEMPSENSOR, DIE_ADC_SAMPLES, &raw) == 0) {
        int32_t t = __LL_ADC_CALC_TEMPERATURE(mv, raw, LL_ADC_RESOLUTION_12B);
        if (fi_hit(FI_HOT)) t = DIE_TEMP_HOT_C;
        if (t > -60 && t < 160) {   /* the macro's error value is far outside */
            s_temp_c = (int)t;
            s_temp_reads++;
        }
    }
}

int      die_health_temp_c(void)     { return s_temp_c; }
uint32_t die_health_temp_reads(void) { return s_temp_reads; }
int      die_health_vdda_mv(void)    { return s_vdda_mv; }
bool     die_health_pvd_low(void)    { return s_pvd_low; }
uint32_t die_health_pvd_trips(void)  { return s_sag.pvd_trips; }

void die_health_sag(vdd_sag_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_sag;
    if (primask == 0U) __enable_irq();
}

const vdd_sag_t *die_health_sag_prev(void) { return &s_sag_prev; }
bool             die_health_brownout(void) { return s_brownout; }
