/*
 * console_io.c — USART2 + USB-CDC byte multiplexer and printf retarget.
 */
#include "console_io.h"
#include "console_prompt.h"
#include "usb_device.h"
#include "stm32h5xx_hal.h"
#include "board_pins.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart2;

#define RX_RING_SIZE  1024   /* power of two */
static volatile uint8_t  rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_drops;

/* TX ring, drained by the USART2 TXE interrupt.  console_io_write() used to
   call HAL_UART_Transmit(..., HAL_MAX_DELAY) — a blocking poll that stalls the
   calling task until every byte is clocked out, and hangs FOREVER on a wedged
   UART (no host reading, XOFF, floating pin).  Now writes enqueue here and
   return immediately; the ISR feeds TDR from the ring.  On a full ring bytes are
   dropped (counted) rather than blocking — same policy as the RX ring and the
   USB-CDC TX ring.  Single-producer (console_io_write, serialised by s_io_mtx) /
   single-consumer (the ISR), so head/tail need no extra locking. */
#define TX_RING_SIZE  2048   /* power of two */
static volatile uint8_t  tx_ring[TX_RING_SIZE];
static volatile uint16_t tx_head, tx_tail;
static volatile uint32_t tx_drops;
static bool              s_tx_irq_ready;   /* USART2 IRQ up: use the ring */

/* Serializes console_io_write() so two tasks' printf/output streams never
   interleave byte-for-byte on the UART/USB (and never race the HAL UART state).
   Taken only once the scheduler is running and not from an ISR — before that,
   output is single-threaded and locking would be unsafe/pointless. */
static SemaphoreHandle_t s_io_mtx;

static inline bool io_lock_active(void)
{
    return s_io_mtx != NULL &&
           xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
           !xPortIsInsideInterrupt();
}
static inline void io_lock(void)   { if (io_lock_active()) xSemaphoreTake(s_io_mtx, portMAX_DELAY); }
static inline void io_unlock(void) { if (io_lock_active()) xSemaphoreGive(s_io_mtx); }

void console_io_init(void)
{
    rx_head = rx_tail = 0;
    tx_head = tx_tail = 0;
    if (s_io_mtx == NULL) s_io_mtx = xSemaphoreCreateMutex();
    /* Enable USART2 RX interrupt (raw-register drain).  TX is now interrupt-
       driven (TXE) rather than HAL-blocking — enabled per-write below. */
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
    HAL_NVIC_SetPriority(CONSOLE_UART_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(CONSOLE_UART_IRQn);
    s_tx_irq_ready = true;   /* from here on, TX goes through the ring + ISR */
}

/* Enqueue into the TX ring and arm the TXE interrupt.  Drops on a full ring. */
static void uart_tx_enqueue(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((tx_head + 1) & (TX_RING_SIZE - 1));
        if (next == tx_tail) { tx_drops++; break; }   /* full — drop the rest */
        tx_ring[tx_head] = buf[i];
        tx_head = next;
    }
    if (tx_head != tx_tail) __HAL_UART_ENABLE_IT(&huart2, UART_IT_TXE);
}

uint32_t console_tx_dropped(void) { return tx_drops; }

static void console_io_write_unlocked(const uint8_t *buf, size_t len)
{
    if (huart2.Instance != NULL) {
        if (s_tx_irq_ready) {
            uart_tx_enqueue(buf, len);   /* non-blocking; ISR drains to TDR */
        } else {
            /* Pre-init (very early boot logs): the ISR isn't draining yet, so
               fall back to the blocking poll to avoid losing them. */
            HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 1000u);
        }
    }
    cdc_if_write(buf, (uint16_t)len);
}

/* The prompt and the line editor (console_prompt.h): every write goes through it, under the
   console lock, so background output never lands after a bare prompt or inside a typed line. */
static console_prompt_t s_prompt;

static void sink_raw(const char *s, size_t n)
{
    console_io_write_unlocked((const uint8_t *)s, n);
}

/* ONLCR: emit a CR before any bare LF, so device-log lines that end in "\n" (not "\r\n") don't
   stair-step across the terminal (each line starting at the column where the previous one
   ended).  Runs of non-LF bytes go out in one write; a lone "\n" becomes "\r\n"; an existing
   "\r\n" is untouched.  `last` (the previous byte, across calls) is only touched under the
   console lock. */
static uint8_t s_last;

static void sink_text(const char *ptr, size_t len)
{
    static const uint8_t crlf[2] = { '\r', '\n' };
    size_t start = 0;
    for (size_t i = 0; i < len; i++) {
        if (ptr[i] == '\n' && s_last != '\r') {
            if (i > start) console_io_write_unlocked((const uint8_t *)(ptr + start), i - start);
            console_io_write_unlocked(crlf, 2);
            start = i + 1;
        }
        s_last = (uint8_t)ptr[i];
    }
    if (len > start) console_io_write_unlocked((const uint8_t *)(ptr + start), len - start);
}

/* Raw bytes for the sinks that track the previous byte (sink_text) too. */
static void sink_raw_tracked(const char *s, size_t n)
{
    if (n) s_last = (uint8_t)s[n - 1];
    sink_raw(s, n);
}

void console_io_write(const uint8_t *buf, size_t len)
{
    io_lock();
    console_prompt_out(&s_prompt, sink_raw_tracked, (const char *)buf, len);
    io_unlock();
}

/* The whole message is written under one lock, so another task's output can't land inside it. */
void console_io_write_text(const char *ptr, size_t len)
{
    io_lock();
    console_prompt_out(&s_prompt, sink_text, ptr, len);
    io_unlock();
}

void console_io_prompt(void)
{
    io_lock();
    console_prompt_show(&s_prompt, sink_raw_tracked);
    io_unlock();
}

void console_io_hold_prompt(bool on)
{
    io_lock();
    console_prompt_hold(&s_prompt, sink_raw_tracked, on);
    io_unlock();
}

void console_io_edit_char(char c)
{
    io_lock();
    console_prompt_char(&s_prompt, sink_raw_tracked, c);
    io_unlock();
}

void console_io_edit_backspace(void)
{
    io_lock();
    console_prompt_backspace(&s_prompt, sink_raw_tracked);
    io_unlock();
}

size_t console_io_edit_enter(char *out, size_t cap)
{
    io_lock();
    size_t n = console_prompt_enter(&s_prompt, sink_raw_tracked, out, cap);
    io_unlock();
    return n;
}

void console_io_rx_push(uint8_t byte)
{
    uint16_t next = (uint16_t)((rx_head + 1) & (RX_RING_SIZE - 1));
    if (next == rx_tail) { rx_drops++; return; }   /* full — drop */
    rx_ring[rx_head] = byte;
    rx_head = next;
}

uint32_t console_rx_dropped(void) { return rx_drops; }

int console_io_getc(void)
{
    if (rx_head == rx_tail) return -1;
    uint8_t c = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1) & (RX_RING_SIZE - 1));
    return c;
}

bool console_io_rx_available(void) { return rx_head != rx_tail; }

/* printf, puts and putchar -> both console sinks, without newlib's FILE layer and its malloc (2.5 KB
   of flash; the link wraps them, LDFLAGS in the Makefile). Used by the fault hooks and the boot self-tests;
   everything else uses log_printf (bp_log.h). One message is cut at the buffer's size. The buffer
   is static because the stack-overflow hook has no stack to spare; two tasks printing at the same
   moment can garble each other's text, nothing more. Console command output and char echo call
   console_io_write() and already use "\r\n". */
int __wrap_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int __wrap_puts(const char *s);
int __wrap_putchar(int c);

int __wrap_printf(const char *fmt, ...)
{
    static char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > (int)sizeof(buf) - 1) n = (int)sizeof(buf) - 1;
    if (n > 0) console_io_write_text(buf, (size_t)n);
    return n;
}

int __wrap_puts(const char *s)
{
    console_io_write_text(s, strlen(s));
    console_io_write_text("\n", 1);
    return 0;
}

int __wrap_putchar(int c)
{
    const char ch = (char)c;
    console_io_write_text(&ch, 1);
    return c;
}

/* What newlib itself may still write (an assert). */
int _write(int file, char *ptr, int len)
{
    (void)file;
    if (len > 0) console_io_write_text(ptr, (size_t)len);
    return len;
}

/* USART2: drain RX into the ring (clears RXNE) and feed TX from the ring on TXE;
   clear overrun if set. */
void USART2_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        console_io_rx_push((uint8_t)(huart2.Instance->RDR & 0xFFU));
    }
    /* TXE fires whenever TDR is empty, so act only while the interrupt is armed
       (i.e. we still have queued bytes).  Write one byte per TXE; disarm when the
       ring drains so an idle-empty TDR can't storm the CPU. */
    if (__HAL_UART_GET_IT_SOURCE(&huart2, UART_IT_TXE) &&
        __HAL_UART_GET_FLAG(&huart2, UART_FLAG_TXE)) {
        if (tx_head != tx_tail) {
            huart2.Instance->TDR = tx_ring[tx_tail];
            tx_tail = (uint16_t)((tx_tail + 1) & (TX_RING_SIZE - 1));
        }
        if (tx_head == tx_tail) {
            __HAL_UART_DISABLE_IT(&huart2, UART_IT_TXE);
        }
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
}
