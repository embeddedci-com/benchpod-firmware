/*
 * fault_inject_hw.c — the injected faults' actions on the chip (fault_inject.h).
 */
#include "fault_inject.h"

#if defined(BENCHPOD_FAULT_INJECTION)

#include "bp_log.h"
#include "ice40_flash.h"
#include "stm32h5xx_hal.h"

/* A real CPU fault, recorded like any other (fault.c). */
static void crash(fi_id_t id) {
    log_printf("[fault] %s: crashing on purpose\n", fi_name(id));
    __builtin_trap();
}

static void spin(fi_id_t id) {
    log_printf("[fault] %s: hanging on purpose\n", fi_name(id));
    for (;;) { __NOP(); }
}

void fi_worker_poll(void) {
    if (fi_begins(FI_CRASH)) crash(FI_CRASH);
    if (fi_begins(FI_HANG_HW)) spin(FI_HANG_HW);
    if (fi_begins(FI_IRQ_OFF)) {
        log_printf("[fault] irq-off: interrupts off for good\n");
        HAL_Delay(20);           /* the line out: nothing runs after this */
        __disable_irq();
        for (;;) { __NOP(); }
    }
    if (fi_begins(FI_ICE40_HOLD)) {
        log_printf("[fault] ice40-hold: holding the iCE40 in reset\n");
        (void)ice40_is_configured();   /* turns the GPIO port's clock on: this may be early in boot */
        ice40_hold_off_bus();
    }
}

void fi_net_poll(void) {
    if (fi_begins(FI_HANG_NET)) spin(FI_HANG_NET);
}

void fi_boot_point(fi_id_t id) {
    if (fi_begins(id)) crash(id);
}

#endif /* BENCHPOD_FAULT_INJECTION */
