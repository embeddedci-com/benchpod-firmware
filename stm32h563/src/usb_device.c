/*
 * usb_device.c — TinyUSB on USB_DRD_FS: the CDC-ACM console + the CDC-NCM network
 * adapter, all driven from one usb task.
 *
 * Only the usb task (and the USB interrupt) call into TinyUSB. The rest of the
 * firmware meets it through two buffers:
 *  - the console TX ring: any task, an ISR or early boot code writes it
 *    (console_io.c), the usb task drains it into the CDC FIFO;
 *  - the network frame slots: the usb task copies received frames in and the net
 *    task (which owns lwIP, NO_SYS) takes them out; the net task copies outgoing
 *    frames in and the usb task hands them to the NCM driver.
 * Each is single-producer / single-consumer per direction, so indexes need only
 * a barrier, except the console ring, whose producers are serialized by a critical
 * section (an ISR may log).
 *
 * USB host mode (usb_host.h, USB_HOST=1 builds only) borrows the same port: the usb task tears the device stack
 * down, moves the USB clock onto the crystal, and runs TinyUSB's host stack until the host
 * request ends, then brings the device back (role_to_host / role_to_device below). While it
 * hosts, nothing outside the usb task may touch the device stack: s_role_host gates the two
 * calls other tasks make into it (the NCM link state and the wake-up kick).
 *
 * The ICACHE is on for the code region only (main.c icache_init); the UID area stays
 * uncached. See the UID read note in board_uid.h.
 */
#include "pod_policy.h"
#include "clk_sel.h"
#include "usb_device.h"
#include "fault_inject.h"
#include "usb_guard.h"
#include "bp_log.h"
#include "net_server.h"
#if defined(BENCHPOD_USB_HOST)
#include "usb_host.h"
#include "usb_msc.h"
#include "usb_serial.h"
#include "usb_bus.h"
#include "usb_hid.h"
#include "board_caps.h"
#endif
#include "console_io.h"
#include "board_uid.h"

#include "tusb.h"
#include "device/usbd_pvt.h"   /* usbd_defer_func: wake the usb task */
#include "stm32h5xx_hal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/* ---- clocks, pins, interrupt ----------------------------------------------------------- */
static void usb_hw_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};
    RCC_OscInitTypeDef osc = {0};
    RCC_CRSInitTypeDef crs = {0};

    /* HSI48 on (USB 48 MHz reference). */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
    osc.HSI48State = RCC_HSI48_ON;
    osc.PLL.PLLState = RCC_PLL_NONE;
    HAL_RCC_OscConfig(&osc);

    /* USB kernel clock = HSI48. */
    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    pclk.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    clk_sel(&pclk);

    /* Trim HSI48 to USB SOF via the clock-recovery system. */
    __HAL_RCC_CRS_CLK_ENABLE();
    crs.Prescaler = RCC_CRS_SYNC_DIV1;
    crs.Source = RCC_CRS_SYNC_SOURCE_USB;
    crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue = RCC_CRS_RELOADVALUE_DEFAULT;
    crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);

    /* USB transceiver supply. */
    HAL_PWREx_EnableVddUSB();

    /* PA11 = USB DM, PA12 = USB DP (AF10). */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF10_USB;
    HAL_GPIO_Init(GPIOA, &gpio);

    __HAL_RCC_USB_CLK_ENABLE();

    /* At or below configMAX_SYSCALL_INTERRUPT_PRIORITY (5): the handler posts to a
       FreeRTOS queue. TinyUSB enables the IRQ itself. */
    HAL_NVIC_SetPriority(USB_DRD_FS_IRQn, 6, 0);
}

#if defined(BENCHPOD_USB_HOST)
/* USB kernel clock for host mode: PLL3Q = 48 MHz from the 25 MHz crystal (25 / 5 x 96 / 10).
   A host times the bus itself, so it needs the crystal's accuracy (full speed: 0.25 %); HSI48
   is only good enough as a device, where the CRS trims it to the host's SOF. Nothing else
   uses PLL3. False when the crystal is not running or the PLL does not lock. */
static bool usb_clock_host(void)
{
    if (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY)) return false;
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    pclk.UsbClockSelection    = RCC_USBCLKSOURCE_PLL3Q;
    pclk.PLL3.PLL3Source      = RCC_PLL3_SOURCE_HSE;
    pclk.PLL3.PLL3M           = 5;
    pclk.PLL3.PLL3N           = 96;
    pclk.PLL3.PLL3P           = 2;
    pclk.PLL3.PLL3Q           = 10;
    pclk.PLL3.PLL3R           = 2;
    pclk.PLL3.PLL3RGE         = RCC_PLL3_VCIRANGE_2;      /* 4..8 MHz input */
    pclk.PLL3.PLL3VCOSEL      = RCC_PLL3_VCORANGE_WIDE;   /* 192..836 MHz (480) */
    pclk.PLL3.PLL3FRACN       = 0;
    pclk.PLL3.PLL3ClockOut    = RCC_PLL3_DIVQ;
    return clk_sel(&pclk) == HAL_OK;
}

/* Back to HSI48 (the CRS kept its settings and trims again once the host's SOF arrives),
   then PLL3 off. */
static void usb_clock_device(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    pclk.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;
    clk_sel(&pclk);
    __HAL_RCC_PLL3_DISABLE();
}

/* PC9 USB_SEL (board_caps.usb_sel): high moves the MCU's USB to USB-A. Low, and then an input
   so the board's pull-down holds it, for USB-C. Untouched on boards without the switch. */
static void usb_sel_set(bool usb_a)
{
    if (!board_caps()->usb_sel) return;
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_9;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, usb_a ? GPIO_PIN_SET : GPIO_PIN_RESET);
    gpio.Mode  = usb_a ? GPIO_MODE_OUTPUT_PP : GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOC, &gpio);
}
#endif /* BENCHPOD_USB_HOST */

/* Device or host: TinyUSB dispatches on the role the port was started in. */
void USB_DRD_FS_IRQHandler(void)
{
    tusb_int_handler(BOARD_TUD_RHPORT, true);
}

/* ---- critical section usable from a task, an ISR or before the scheduler -------------- */
static inline uint32_t crit_enter(void)
{
    if (xPortIsInsideInterrupt()) return taskENTER_CRITICAL_FROM_ISR();
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) { taskENTER_CRITICAL(); return 0; }
    __disable_irq();
    return 0;
}

static inline void crit_exit(uint32_t saved)
{
    if (xPortIsInsideInterrupt()) { taskEXIT_CRITICAL_FROM_ISR(saved); return; }
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) { taskEXIT_CRITICAL(); return; }
    __enable_irq();
}

/* ---- console ---------------------------------------------------------------------------- */
#define TX_RING_SIZE  2048   /* power of two */
static uint8_t           s_con_ring[TX_RING_SIZE];
static volatile uint16_t s_con_head, s_con_tail;
static volatile bool     s_mounted;
/* The usb task runs the host stack (set before the device stack goes down, cleared once it is
   back): other tasks must not queue work for the device stack. */
static volatile bool     s_role_host;

int cdc_if_connected(void) { return s_mounted; }

int cdc_if_write(const uint8_t *buf, uint16_t len)
{
    if (!s_mounted) return 0;
    int accepted = 0;
    uint32_t saved = crit_enter();
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((s_con_head + 1) & (TX_RING_SIZE - 1));
        if (next == s_con_tail) break;   /* ring full: drop the rest */
        s_con_ring[s_con_head] = buf[i];
        s_con_head = next;
        accepted++;
    }
    crit_exit(saved);
    return accepted;
}

static void console_tx_pump(void)
{
    bool wrote = false;
    while (s_con_head != s_con_tail) {
        uint16_t tail = s_con_tail, head = s_con_head;
        uint32_t contig = (head > tail) ? (uint32_t)(head - tail) : (uint32_t)(TX_RING_SIZE - tail);
        uint32_t room = tud_cdc_write_available();
        if (room == 0) break;
        if (contig > room) contig = room;
        uint32_t n = tud_cdc_write(&s_con_ring[tail], contig);
        if (n == 0) break;
        __DMB();
        s_con_tail = (uint16_t)((tail + n) & (TX_RING_SIZE - 1));
        wrote = true;
    }
    if (wrote) tud_cdc_write_flush();
}

void tud_cdc_rx_cb(uint8_t itf)
{
    (void)itf;
    uint8_t buf[64];
    uint32_t n;
    while ((n = tud_cdc_read(buf, sizeof(buf))) > 0) {
        /* The USART2 RX interrupt pushes into the same ring. */
        taskENTER_CRITICAL();
        for (uint32_t i = 0; i < n; i++) console_io_rx_push(buf[i]);
        taskEXIT_CRITICAL();
    }
}

/* ---- network frame slots ---------------------------------------------------------------- */
#define RX_SLOTS 3
#define TX_SLOTS 3

typedef struct {
    uint16_t len;
    uint8_t  data[USB_NET_FRAME_MAX];
} __attribute__((aligned(4))) net_slot_t;

static net_slot_t        s_rx[RX_SLOTS], s_tx[TX_SLOTS];
static volatile uint8_t  s_rx_head, s_rx_tail;   /* usb task fills head, net task frees tail */
static volatile uint8_t  s_tx_head, s_tx_tail;   /* net task fills head, usb task sends tail */
static bool              s_rx_renew;             /* usb task: ask the driver for the next frame */
static bool              s_rx_stalled;           /* usb task: a frame waits for a free slot */
static volatile bool     s_net_enabled = true;   /* off while Wi-Fi is provisioned (usb_net_set_enabled) */
static volatile bool     s_net_setting = true;   /* the stored USB network setting (pod_policy) */
static usb_net_stats_t   s_stats;
static TaskHandle_t      s_usb_task;
static volatile bool     s_kick;                 /* a wake-up is queued for the usb task */
static TaskHandle_t volatile s_tx_waiter;        /* the net task waits for a free transmit slot */

#define NEXT(i, n) ((uint8_t)(((i) + 1) % (n)))

bool usb_net_link_up(void) { return s_net_enabled && s_net_setting && s_mounted && !tud_suspended(); }

bool usb_net_enabled(void) { return s_net_enabled; }

bool usb_net_setting_on(void) { return s_net_setting; }

bool usb_net_on(void) { return s_net_enabled && s_net_setting; }

/* The NCM function stays enumerated either way (the console shares the device); off
   tells the host the cable is out, so it drops the address and its route. */
void usb_net_set_enabled(bool on)
{
    if (s_net_enabled == on) return;
    s_net_enabled = on;
    /* Else there is no NCM function, or the device stack is down for host mode: the link
       state is read again at enumeration (tud_network_default_link_state_cb). */
    if (s_net_setting && !s_role_host)
        tud_network_link_state(BOARD_TUD_RHPORT, on);   /* deferred onto the usb task */
}

/* The NCM driver's link state at (re)enumeration. */
bool tud_network_default_link_state_cb(void) { return s_net_enabled; }

bool usb_net_rx_peek(const uint8_t **frame, uint16_t *len)
{
    if (s_rx_tail == s_rx_head) return false;
    __DMB();
    *frame = s_rx[s_rx_tail].data;
    *len   = s_rx[s_rx_tail].len;
    return true;
}

void usb_net_rx_release(void)
{
    if (s_rx_tail == s_rx_head) return;
    __DMB();
    s_rx_tail = NEXT(s_rx_tail, RX_SLOTS);
}

static void kick_cb(void *param) { (void)param; s_kick = false; }

/* Wake the usb task now rather than at its next 1 ms poll: an event in TinyUSB's queue
   ends its wait. One wake-up in flight is enough. */
static void usb_task_kick(void)
{
    if (s_kick || !s_usb_task || s_role_host) return;
    s_kick = true;
    usbd_defer_func(kick_cb, NULL, false);
}

uint8_t *usb_net_tx_slot(uint32_t wait_ms)
{
    if (NEXT(s_tx_head, TX_SLOTS) != s_tx_tail) return s_tx[s_tx_head].data;
    s_stats.tx_full++;
    if (wait_ms == 0) return NULL;
    /* The usb task notifies us as soon as it hands a slot to the NCM driver. */
    s_tx_waiter = xTaskGetCurrentTaskHandle();
    TickType_t t0 = xTaskGetTickCount(), limit = pdMS_TO_TICKS(wait_ms);
    while (NEXT(s_tx_head, TX_SLOTS) == s_tx_tail) {
        TickType_t gone = xTaskGetTickCount() - t0;
        if (gone >= limit) { s_tx_waiter = NULL; return NULL; }
        usb_task_kick();
        ulTaskNotifyTake(pdTRUE, limit - gone);
    }
    s_tx_waiter = NULL;
    return s_tx[s_tx_head].data;
}

void usb_net_tx_commit(uint16_t len)
{
    s_tx[s_tx_head].len = len;
    __DMB();
    s_tx_head = NEXT(s_tx_head, TX_SLOTS);
    usb_task_kick();
}

/* Runs inside the NCM driver (usb task). Returning false keeps the frame in the
   driver until tud_network_recv_renew() is called again. */
bool tud_network_recv_cb(const uint8_t *src, uint16_t size)
{
    if (size == 0 || size > USB_NET_FRAME_MAX || !s_net_enabled) {
        s_stats.rx_drops++;
        s_rx_renew = true;
        return true;   /* consumed (dropped) */
    }
    if (NEXT(s_rx_head, RX_SLOTS) == s_rx_tail) {
        s_rx_stalled = true;   /* the net task has not caught up: retry once a slot frees */
        return false;
    }
    net_slot_t *s = &s_rx[s_rx_head];
    memcpy(s->data, src, size);
    s->len = size;
    __DMB();
    s_rx_head = NEXT(s_rx_head, RX_SLOTS);
    s_stats.rx_frames++;
    s_rx_renew = true;
    net_wake();
    return true;
}

uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t arg)
{
    const net_slot_t *s = (const net_slot_t *)ref;
    (void)arg;
    memcpy(dst, s->data, s->len);
    return s->len;
}

void tud_network_init_cb(void)
{
    /* The host (re)selected the interface: drop frames queued for it. The receive
       slots belong half to the net task; any left there are delivered as usual. */
    s_tx_tail = s_tx_head;
    s_rx_renew = s_rx_stalled = false;
}

static void net_pump(void)
{
    /* host -> pod: keep pulling datagrams out of the NTB while slots are free */
    if (s_rx_stalled && NEXT(s_rx_head, RX_SLOTS) != s_rx_tail) {
        s_rx_stalled = false;
        s_rx_renew = true;
    }
    while (s_rx_renew) {
        s_rx_renew = false;
        tud_network_recv_renew();
    }
    /* pod -> host */
    while (s_tx_tail != s_tx_head) {
        net_slot_t *s = &s_tx[s_tx_tail];
        __DMB();
        if (!tud_network_can_xmit(s->len)) break;
        tud_network_xmit(s, 0);
        s_stats.tx_frames++;
        s_tx_tail = NEXT(s_tx_tail, TX_SLOTS);
        TaskHandle_t w = s_tx_waiter;
        if (w) xTaskNotifyGive(w);
    }
}

void usb_net_stats(usb_net_stats_t *out) { *out = s_stats; }

/* Locally administered MACs from the UID: 02:... for the pod, 06:... for the host. */
static void uid_mac(uint8_t first, uint8_t mac[6])
{
    uint32_t uid[3];
    board_uid_words(uid);
    uint32_t a = uid[0] ^ uid[2], b = uid[1];
    mac[0] = first;
    mac[1] = (uint8_t)(b >> 8);
    mac[2] = (uint8_t)(a >> 24);
    mac[3] = (uint8_t)(a >> 16);
    mac[4] = (uint8_t)(a >> 8);
    mac[5] = (uint8_t)a;
}

void usb_net_dev_mac(uint8_t mac[6])  { uid_mac(0x02, mac); }
void usb_net_host_mac(uint8_t mac[6]) { uid_mac(0x06, mac); }

/* ---- the usb task ----------------------------------------------------------------------- */
void tud_mount_cb(void)   { s_mounted = true; fi_usb_enumerated(); }
void tud_umount_cb(void)  { s_mounted = false; }

static volatile bool     s_reattach;
static volatile uint32_t s_reattach_at;   /* HAL tick when a delayed reattach is due, 0: none */
static volatile bool     s_net_setting_next = true;   /* applied at that reattach */

/* Delayed like a setting change, so the reply that asked for it (the JSON usb_reattach, maybe over
   the USB link itself) reaches the computer first; a setting change already pending keeps its value. */
void usb_reattach_request(void)
{
    if (!s_reattach_at) s_net_setting_next = s_net_setting;
    uint32_t at = HAL_GetTick() + 400u;
    s_reattach_at = at ? at : 1u;
}

/* The USB network setting changed (pod_policy): enumerate again with or without the NCM
   function. Delayed, so the reply that confirmed it (on the console or over the USB link
   itself) reaches the computer first. */
void pod_policy_on_usb_net_change(bool on)
{
    /* The live setting changes at the reattach: until then the link stays up, so a reply
       sent over it gets out. */
    s_net_setting_next = on;
    uint32_t at = HAL_GetTick() + 400u;
    s_reattach_at = at ? at : 1u;
}

/* Drop off the bus and come back: the host enumerates the device again, as after
   unplugging the cable. */
static void usb_reattach(void)
{
    s_reattach = false;
    for (int i = 0; i < 20 && s_con_head != s_con_tail; i++) {   /* the reply first */
        tud_task_ext(1, false);
        console_tx_pump();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(500));
    tud_connect();
}

/* An endpoint with a transfer armed that the hardware does not run (usb_guard.h), else 0. */
static uint8_t dead_endpoint(void)
{
    for (uint8_t n = 1; n < 8u; n++) {
        for (uint8_t in = 0; in < 2u; in++) {
            const uint8_t ep = (uint8_t)(n | (in ? TUSB_DIR_IN_MASK : 0u));
            if (!usbd_edpt_busy(BOARD_TUD_RHPORT, ep) || usbd_edpt_stalled(BOARD_TUD_RHPORT, ep)) continue;
            const uint32_t stat = in ? USB_CHEP_TX_STTX : USB_CHEP_RX_STRX;
            bool runs = false;
            const volatile uint32_t *chep = &USB_DRD_FS->CHEP0R;
            for (unsigned i = 0; i < 8u && !runs; i++) {
                const uint32_t r = chep[i];
                runs = (r & USB_CHEP_ADDR) == n && (r & stat) == stat;   /* both bits: VALID */
            }
            if (!runs) return ep;
        }
    }
    return 0;
}

static void guard_poll(void)
{
    static usb_guard_t g;
    static uint32_t last;
    const uint32_t now = HAL_GetTick();
    if (now == last) return;
    last = now;
    const bool up = s_mounted && !tud_suspended() && !s_reattach_at;
    const uint8_t ep = up ? dead_endpoint() : 0u;
    if (!usb_guard_poll(&g, now, !up ? USB_LOOK_OFF : ep ? USB_LOOK_DEAD : USB_LOOK_OK)) return;
    LOG_W("[usb] endpoint 0x%02x stopped answering: enumerating again (%lu of %u)\n", ep,
          (unsigned long)g.n, USB_GUARD_MAX);
    usb_reattach_request();
}

/* ---- host mode (usb_host.h) ---- */
#if defined(BENCHPOD_USB_HOST)
static usb_host_port_t s_host_port;   /* the role the usb task runs: NONE = device */

static void device_start(void)
{
    tusb_rhport_init_t dev_init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_AUTO };
    if (!tusb_init(BOARD_TUD_RHPORT, &dev_init)) return;
    /* A fresh attach: the computer enumerates the pod again (as after the bootloader). */
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(50));
    tud_connect();
}

static void role_to_device(void)
{
    if (s_host_port != USB_HOST_PORT_NONE) tuh_deinit(BOARD_TUH_RHPORT);
    s_host_port = USB_HOST_PORT_NONE;
    usb_sel_set(false);
    usb_clock_device();
    usb_host_role_changed(USB_HOST_PORT_NONE);
    device_start();
    s_role_host = false;
}

static void role_to_host(usb_host_port_t port)
{
    /* The reply that asked for it goes out over LAN/cloud; a console line still queued for
       the computer gets a last chance. */
    for (int i = 0; i < 20 && s_con_head != s_con_tail; i++) {
        tud_task_ext(1, false);
        console_tx_pump();
    }
    s_role_host = true;
    vTaskDelay(pdMS_TO_TICKS(20));   /* a task already inside a guarded call finishes it */
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(20));
    tud_deinit(BOARD_TUD_RHPORT);
    s_mounted = false;

    if (!usb_clock_host()) {
        usb_host_stop();
        role_to_device();
        return;
    }
    if (port == USB_HOST_PORT_USB_A) {
        usb_sel_set(true);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    tusb_rhport_init_t host_init = { .role = TUSB_ROLE_HOST, .speed = TUSB_SPEED_FULL };
    if (!tusb_init(BOARD_TUH_RHPORT, &host_init)) {
        usb_host_stop();
        role_to_device();
        return;
    }
    s_host_port = port;
    usb_host_role_changed(port);
}
#endif /* BENCHPOD_USB_HOST */

static void usb_task(void *arg)
{
    (void)arg;
    for (;;) {
#if defined(BENCHPOD_USB_HOST)
        usb_host_port_t want = usb_host_wanted();
        if (want != s_host_port) {
            if (s_host_port != USB_HOST_PORT_NONE) role_to_device();
            if (want != USB_HOST_PORT_NONE) role_to_host(want);
        }
        if (s_host_port != USB_HOST_PORT_NONE) {
            tuh_task_ext(1, false);
            usb_msc_pump();   /* a sector request from the hw worker (usb_msc.h) */
            usb_serial_pump(); /* the hosted board's serial port (usb_serial.h) */
            usb_bus_pump();    /* suspend, resume, port reset for usb_check (usb_bus.h) */
            usb_hid_pump();    /* the hosted board's HID reports (usb_hid.h) */
            continue;
        }
#endif
        if (s_reattach_at && (int32_t)(HAL_GetTick() - s_reattach_at) >= 0) {
            s_reattach_at = 0;
            s_net_setting = s_net_setting_next;
            s_reattach = true;
        }
        if (s_reattach) usb_reattach();
        /* Waits up to 1 ms for a USB event, so the console ring and the transmit slots,
           which other tasks fill without waking us, are drained at least every tick. */
        tud_task_ext(1, false);
        console_tx_pump();
        net_pump();
        fi_usb_poll();
        guard_poll();
    }
}

void MX_USB_DEVICE_Init(void)
{
    usb_hw_init();
    s_net_setting = s_net_setting_next = pod_policy_usb_net();   /* loaded before USB (main.c): off never shows NCM */

    tusb_rhport_init_t dev_init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_AUTO };
    if (!tusb_init(BOARD_TUD_RHPORT, &dev_init)) return;

    /* Force the host to re-enumerate after a bootloader (DFU) hand-off. The ROM USB
       bootloader leaves D+ pulled up / enumerated; when we jump to the app the host
       keeps that stale enumeration and the console never appears until a full power
       cycle. Pulsing the D+ pull-up off -> on makes the host see a disconnect +
       reconnect and enumerate the app cleanly. */
    tud_disconnect();
    HAL_Delay(50);
    tud_connect();

    /* Above the net task (+2): the console and the frame slots must keep moving while
       the net task runs a TLS handshake. Its work per wake-up is short. */
    xTaskCreate(usb_task, "usb", 768, NULL, tskIDLE_PRIORITY + 3, &s_usb_task);
}
