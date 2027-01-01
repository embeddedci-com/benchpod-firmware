/*
 * fault_inject_hw.c — the injected faults' actions on the chip (fault_inject.h).
 */
#include "fault_inject.h"

#if defined(BENCHPOD_FAULT_INJECTION)

#include "bp_log.h"
#include "fault.h"
#include "ice40_flash.h"
#include "stm32h5xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

/* A real CPU fault, recorded like any other (fault.c). */
static void crash(fi_id_t id) {
    log_printf("[fault] %s: crashing on purpose\n", fi_name(id));
    __builtin_trap();
}

static void spin(fi_id_t id) {
    log_printf("[fault] %s: hanging on purpose\n", fi_name(id));
    for (;;) { __NOP(); }
}

/* With the clock stopped a hang can last for good: the pod would then need a person. This is the
   test's own way out, not a recovery, so it says so and counts as a failure. Net task, FreeRTOS's
   clock. */
#define CLOCK_STOP_WAY_OUT_MS 120000u
static volatile bool       s_clock_stopped;
static volatile TickType_t s_clock_stopped_at;

void fi_worker_poll(void) {
    if (fi_begins(FI_CLOCK_STOP)) {   /* first: a hang armed with it starts right after it */
        log_printf("[fault] clock-stop: the microsecond timer stops\n");
        s_clock_stopped_at = xTaskGetTickCount();
        s_clock_stopped = true;
        TIM2->CR1 &= ~TIM_CR1_CEN;
        fi_no_delay();
    }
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
    if (fi_begins(FI_I2C_STUCK)) {
        log_printf("[fault] i2c-stuck: SDA held low\n");
        i2c_bus_fault_hold_sda(true);
    }
    if (fi_ends(FI_I2C_STUCK)) i2c_bus_fault_hold_sda(false);
    if (fi_begins(FI_I2C_SCL)) {
        log_printf("[fault] i2c-scl: SCL held low\n");
        i2c_bus_fault_hold_scl(true);
    }
    if (fi_ends(FI_I2C_SCL)) i2c_bus_fault_hold_scl(false);
}

void fi_net_poll(void) {
    if (fi_begins(FI_HANG_NET)) spin(FI_HANG_NET);
    /* Once: until the driver sets the MAC up again. For a time: also after that. */
    const bool mute = fi_begins(FI_ETH_MUTE);
    if (mute) log_printf("[fault] eth-mute: the MAC stops sending and receiving\n");
    if (mute || fi_on(FI_ETH_MUTE)) ETH->MACCR &= ~(ETH_MACCR_TE | ETH_MACCR_RE);
    else if (fi_ends(FI_ETH_MUTE)) ETH->MACCR |= ETH_MACCR_TE | ETH_MACCR_RE;
    if (s_clock_stopped && xTaskGetTickCount() - s_clock_stopped_at > pdMS_TO_TICKS(CLOCK_STOP_WAY_OUT_MS)) {
        log_printf("[fault] clock-stop: no recovery in 120 s, the test resets the pod\n");
        fault_sw_panic(FAULT_SW_ASSERT, "clock-stop");
    }
}

/* The console's data endpoints (usb_desc.c: 0x02 and 0x82). */
#define CONSOLE_EP 2u
#define N_CHEP     8u

/* NAK in both directions: the computer keeps asking and gets nothing, as from an endpoint whose
   state an ESD hit changed. STAT bits toggle when written 1, CTR bits stay when written 1. */
static void console_ep_stat(uint32_t from_tx, uint32_t from_rx, uint32_t to_tx, uint32_t to_rx) {
    volatile uint32_t *chep = &USB_DRD_FS->CHEP0R;
    NVIC_DisableIRQ(USB_DRD_FS_IRQn);
    for (unsigned i = 0; i < N_CHEP; i++) {
        const uint32_t r = chep[i];
        if ((r & USB_CHEP_ADDR) != CONSOLE_EP) continue;
        uint32_t w = (r & USB_CHEP_REG_MASK) | USB_CHEP_VTRX | USB_CHEP_VTTX;
        if ((r & USB_CHEP_TX_STTX) == from_tx) w |= from_tx ^ to_tx;
        if ((r & USB_CHEP_RX_STRX) == from_rx) w |= from_rx ^ to_rx;
        chep[i] = w;
    }
    NVIC_EnableIRQ(USB_DRD_FS_IRQn);
}

static bool s_usb_frozen;   /* `once`: until the pod enumerates again */

void fi_usb_poll(void) {
    static bool timed;
    if (fi_hit(FI_USB_FREEZE)) {
        s_usb_frozen = true;
        timed = fi_on(FI_USB_FREEZE);          /* a `once` is used up by now */
    } else if (timed) {
        timed = s_usb_frozen = false;          /* the transfers that waited go on */
        console_ep_stat(USB_EP_TX_NAK, USB_EP_RX_NAK, USB_EP_TX_VALID, USB_EP_RX_VALID);
    }
    if (s_usb_frozen) console_ep_stat(USB_EP_TX_VALID, USB_EP_RX_VALID, USB_EP_TX_NAK, USB_EP_RX_NAK);
}

void fi_usb_enumerated(void) { s_usb_frozen = false; }

void fi_boot_point(fi_id_t id) {
    if (fi_begins(id)) crash(id);
}

#endif /* BENCHPOD_FAULT_INJECTION */
