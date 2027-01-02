/* ============================================================================
 * signal_engine.c — SPI client for the iCE40 signal-engine FPGA.
 *
 * The iCE40 owns the DAC, the ADC capture, the logic analyzer and their PSRAM
 * datapaths.  Every call here turns into one or more SPI transactions to it.
 *
 * Link (STM32H563 SPI1 -> iCE40; see bsp/board_pins.h):
 *   SCK=PA5  MISO=PA6  MOSI=PB5 (AF5)  CS=PB10 (GPIO, active low)
 *   BUSY=PG1 (input + EXTI1).  The FPGA pulls BUSY LOW while LOAD_WAVE /
 *   capture is in progress; the rising edge signals async completion.
 *
 * SPI command set: docs/API.md; opcodes are generated from tools/gen_protocol.py
 * into cmd_opcodes.h.
 * ========================================================================== */

#include "link_stats.h"
#include "sensor_def_int.h"   /* sd_sin: libm's sinf is 3.5 KB */
#include "signal_engine.h"
#include "fault_inject.h"
#include "psram_alloc.h"
#include "capture_ramp.h"
#include "clk_sel.h"
#include "boot_policy.h"
#include "fpga_emu.h"     /* the emulation image's sensor blocks (sensor_mgr.c drives them) */

#include "stm32h5xx_hal.h"
#include "board_pins.h"
#include "pico_compat.h"
#include "FreeRTOSConfig.h"
#include "psram.h"
#include "cap_crc.h"         /* a capture's read-back against the FPGA's checksum */
#include "psram_regions.h"   /* capture arms make a resumable capture stale */
#include "ice40_flash.h"
#include "xfer.h"
#include "dma_wait.h"
#include "board_caps.h"
#include "gw_caps.h"
#include "la_io.h"     /* la_vccio_init: the LA bank pins at init */
#include "nrst_ctrl.h"  /* nRESET is a dedicated pin on v3, not an LA channel */
#include "dac_quad.h"   /* analog v3r2: the DAC8554 channel the DAC streams to */

#include <string.h>
#include "watchdog.h"
#include "fault.h"            /* fault_last_reset_str: a soft reset leaves the iCE40 running */
#include <math.h>
#include <stdio.h>

/* iCE40 gateware version (from CMD_VERSION at init).  >= 6 means the v2
   gateware that writes ADC captures into PSRAM (read back over XSPI).  >= 7 adds
   the P7 dedicated 48 MHz capture domain — ADC sample dividers then use
   FPGA_CAPTURE_HZ instead of the 24 MHz FPGA_HFOSC_HZ (see adc_capture_hz). */
static uint8_t s_fpga_version;   /* read + printed at boot; this firmware always
                                    runs the embedded v2 gateware, so there is no
                                    v1/v2 branching any more. */
/* FPGA_FEATURES (0x18): which optional block the RUNNING warmboot image carries —
   bit0=closed-loop DAC, bit1=deep-DAC-PSRAM-replay.  Re-read after every warmboot so
   capabilities track the live image, not the version. */
static uint8_t s_fpga_features;

/* ---- Hardware configuration (STM32H563: iCE40 operational link on SPI1) ----
 * SCK=PA5 MISO=PA6 MOSI=PB5 (AF5), CS=PB10 (GPIO, active low), BUSY=PG1 (input
 * + EXTI1 rising edge = async-op done).  See bsp/board_pins.h. */
static SPI_HandleTypeDef hspi_ice;
#define SPI_PORT          (&hspi_ice)
#define SPI_TIMEOUT_MS    100U

/* SPI1 kernel clock = PLL1Q = 250 MHz.  The usable SCK ceiling is set by the
   iCE40, NOT the STM32 master: spi_slave oversamples SCK on the 24 MHz control
   clock.  Gateware up to v51 moved MISO 3-4 clk after it saw SCK fall, so the master
   needed a ~170 ns half period.  Measured on the v2.0.0 PCB via the console spi-diag
   sweep:  /128 = 1.95 MHz → 100% clean (ping 900/900);  /64 = 3.9 MHz → marginal
   (ping ~5/100, MISO sampled before valid).
   v52 moves MISO on the SCK rise and samples MOSI aligned with SCK: clean at /64 in
   ice40/sim/tb_top_spilink.v with ~30% margin.  The boot rate stays /128 (any
   gateware answers there); spi_link_for_version() switches to /64 once VERSION
   reads >= SPI_FAST_LINK_MIN_GW. */
#define SPI_ICE_PRESCALER SPI_BAUDRATEPRESCALER_128
#define SPI_CLOCK_HZ      1953125U      /* 250 MHz / 128 */
#include "fpga_config.h"               /* FPGA_HFOSC_HZ — single source: tools/gen_protocol.py */
#include "la_rate.h"                    /* la_psram_plan — deep-LA rate/divider (host-tested) */
#include "dac_rearm.h"                  /* stop-before-rearm sequencing (host-tested) */
#include "bp_log.h"
#include "recovery_log.h"
#include "seq_clock.h"                   /* SEQ_PATH_TEXT: the strobe in the hard steps' block */

/* ---- SPI1 DMA transfer backend ------------------------------------------
   Big capture read-backs (fpga_read_capture, up to SIGNAL_BUF_SIZE) and waveform
   loads (fpga_load_wave) now move over GPDMA with the calling task blocked on a
   completion semaphore, instead of the old byte-at-a-time HAL loop that made one
   HAL_SPI_TransmitReceive call PER BYTE and spun the CPU the whole time.  Small
   command/status transfers stay blocking (below XFER dma_min) — the xfer policy
   picks per call.  Set ICE_SPI_USE_DMA=0 to force blocking block-transfers. */
#ifndef ICE_SPI_USE_DMA
#define ICE_SPI_USE_DMA   1
#endif
#define ICE_SPI_DMA_MIN   32u   /* transfers smaller than this go blocking */

static DMA_HandleTypeDef hdma_ice_tx, hdma_ice_rx;
static dma_waiter_t      s_ice_waiter;
static bool              s_ice_dma_ok;   /* DMA channels inited OK */

/* Reads clock 0x00 on MOSI while the FPGA shifts out its response. A DMA read sends one
   zero byte over and over (the TX channel's source address held fixed for that transfer);
   a blocking read sends this buffer in chunks. MOSI is byte-identical to the old per-byte
   loop. */
static const uint8_t s_ice_tx_zero[ICE_SPI_DMA_MIN];

static int  ice_start_txrx(void *c, const uint8_t *tx, uint8_t *rx, size_t n) {
    (void)c; dma_wait_arm(&s_ice_waiter);
    return HAL_SPI_TransmitReceive_DMA(&hspi_ice, (uint8_t *)tx, rx, (uint16_t)n) == HAL_OK ? 0 : -1;
}
static int  ice_start_tx(void *c, const uint8_t *tx, size_t n) {
    (void)c; dma_wait_arm(&s_ice_waiter);
    return HAL_SPI_Transmit_DMA(&hspi_ice, (uint8_t *)tx, (uint16_t)n) == HAL_OK ? 0 : -1;
}
static int  ice_wait(void *c, uint32_t to)  { (void)c; return dma_wait_block(&s_ice_waiter, to); }
static void ice_abort(void *c)              { (void)c; HAL_SPI_Abort(&hspi_ice); }
static int  ice_block_txrx(void *c, const uint8_t *tx, uint8_t *rx, size_t n, uint32_t to) {
    (void)c; return HAL_SPI_TransmitReceive(&hspi_ice, (uint8_t *)tx, rx, (uint16_t)n, to) == HAL_OK ? XFER_OK : XFER_ERR;
}
static int  ice_block_tx(void *c, const uint8_t *tx, size_t n, uint32_t to) {
    (void)c; return HAL_SPI_Transmit(&hspi_ice, (uint8_t *)tx, (uint16_t)n, to) == HAL_OK ? XFER_OK : XFER_ERR;
}
static bool ice_dma_ready(void *c)          { (void)c; return s_ice_dma_ok && dma_sched_ready(); }

static const xfer_backend_t s_ice_xfer = {
    .start_txrx = ice_start_txrx, .start_tx = ice_start_tx, .start_rx = NULL,
    .wait = ice_wait, .abort = ice_abort,
    .block_txrx = ice_block_txrx, .block_tx = ice_block_tx, .block_rx = NULL,
    .dma_ready = ice_dma_ready,
    .dma_min = ICE_SPI_DMA_MIN, .timeout_ms = SPI_TIMEOUT_MS,
};

/* True once the SPI1 GPDMA channels inited OK (big transfers then use DMA, not
   the blocking fallback).  Surfaced in console `status` for on-silicon proof. */
bool signal_engine_dma_active(void) { return s_ice_dma_ok; }

uint32_t g_fpga_spi_failed, g_dac_stop_retries;
static int spi_counted(int rc) { if (rc != 0) g_fpga_spi_failed++; return rc; }

/* Pico-API-compatible SPI shims so the command bodies below stay verbatim.
   Return the xfer status (XFER_OK==0, <0 on DMA/blocking failure) so a timed-out
   or errored transfer propagates up instead of silently returning stale data. */
static int spi_write_blocking(SPI_HandleTypeDef *p, const uint8_t *src, size_t n)
{
    (void)p;
    return spi_counted(xfer_tx(&s_ice_xfer, src, n));
}
static int spi_read_raw(SPI_HandleTypeDef *p, uint8_t tx, uint8_t *dst, size_t n)
{
    /* Every caller reads with tx==0x00: one DMA transfer from a fixed zero byte when
       worthwhile, else blocking transfers of the zero buffer. */
    if (tx == 0x00) {
#if ICE_SPI_USE_DMA
        if (n >= ICE_SPI_DMA_MIN && ice_dma_ready(NULL)) {
            CLEAR_BIT(hdma_ice_tx.Instance->CTR1, DMA_CTR1_SINC);   /* DMA_Init is the only other writer */
            const bool started = ice_start_txrx(NULL, s_ice_tx_zero, dst, n) == 0;
            int rc = XFER_ERR;
            if (started) { rc = ice_wait(NULL, SPI_TIMEOUT_MS); if (rc != XFER_OK) ice_abort(NULL); }
            SET_BIT(hdma_ice_tx.Instance->CTR1, DMA_CTR1_SINC);
            if (started) return rc;
        }
#endif
        for (size_t o = 0; o < n; o += sizeof(s_ice_tx_zero)) {
            const size_t k = n - o < sizeof(s_ice_tx_zero) ? n - o : sizeof(s_ice_tx_zero);
            const int rc = ice_block_txrx(NULL, s_ice_tx_zero, dst + o, k, SPI_TIMEOUT_MS);
            if (rc != XFER_OK) return rc;
        }
        return XFER_OK;
    }
    for (size_t i = 0; i < n; i++) {   /* non-zero fill / oversized: rare path */
        uint8_t out = tx, in = 0;
        if (HAL_SPI_TransmitReceive(p, &out, &in, 1, SPI_TIMEOUT_MS) != HAL_OK)
            return XFER_ERR;
        dst[i] = in;
    }
    return XFER_OK;
}
static int spi_read_blocking(SPI_HandleTypeDef *p, uint8_t tx, uint8_t *dst, size_t n)
{
    return spi_counted(spi_read_raw(p, tx, dst, n));
}

/* BUSY is multiplexed with the strobe edge latch. Sample the input
   directly in the edge poll path. Capture ownership uses STATUS below. */
static inline bool busy_read(void)
{
    return (ICE_BUSY_PORT->IDR & ICE_BUSY_PIN) != 0;
}
/* The BUSY line as it is (gateware v71: the edge latch while STROBE_EDGE bit 6 is set, high once it fired) */
bool signal_engine_busy_line(void) { return busy_read(); }

/* ---- SPI command opcodes (single source: tools/gen_protocol.py) ---- */
#include "cmd_opcodes.h"
#include "blob_store.h"
#include "dac_link.h"      /* the flat cable's DAC pinout: no DAC frames on a mismatched pair */
#include "module_link.h"
#include "sdo_bias.h"
#include "cloud_client.h"   /* caps resend after restoring an image */
#include "seq_pod.h"       /* fpga_seq_write: timed sequences */
#include "hw_worker.h"      /* hw_worker_is_current: SPI1 is the worker's */
#include "adc_idle.h"       /* the ADC's rate between captures */
#include "ice40_switch.h"   /* skip a switch to the running image; switch counters */

/* Boot, gateware update, the PSRAM self-test and the UART pin setup (per command): -Os, flash for the
   request ids (2026-12-10); arming a capture, a waveform, the loop or a bus master (per command: the SPI
   link takes longer), for gateware v79 (2026-12-27). The data paths stay -O2. */
#if defined(__arm__)
#define SE_COLD __attribute__((optimize("Os")))
#else
#define SE_COLD
#endif

/* spi_cmd_write refused a DAC command: the boards disagree on the DAC pinout (dac_link.h). */
#define SE_ERR_DAC_PINOUT (-20)
#define SE_ERR_MODULE_OFF (-21)   /* the analog module is off (module_is_off) */

#define PING_REPLY_MAGIC   0xA5

/* STATUS byte bit flags (returned by CMD_STATUS, must match gateware) */
#define STATUS_DAC_RUN     (1u << 0)
#define STATUS_CAP_BUSY    (1u << 1)
#define STATUS_CAP_DONE    (1u << 2)
#define STATUS_STEP_BUSY   (1u << 3)
#define STATUS_SWD_ARMED   (1u << 4)
/* v2 gateware >= 9: sticky "the last PSRAM-path capture dropped bytes (writer/
   ring overrun) or was armed over an in-flight capture" — the read-back region is
   truncated/corrupt.  Cleared by the next clean capture arm.  Older gateware
   always reports 0 here, so checking it is safe on any version. */
#define STATUS_CAP_OVF     (1u << 5)   /* gw >= 43: also a writer burst cut by bus_own */
/* v2 gateware >= 30: the control loop LATCHED its over-range trip — the input crossed
   in_trip, so the loop forced its output to vmin and holds it there until disarmed.  Older
   gateware reports 0, so reading it is safe on any version. */
#define STATUS_LOOP_TRIPPED (1u << 6)

/* ---- Internal state ---- */
/* One BRAM-sized waveform. Legacy generators put the clipped 8-bit code
   directly in the high byte. Native generators use all 16 bits. */
static uint16_t sample_buf16[SIGNAL_MAX_SAMPLES];
_Static_assert(sizeof(sample_buf16) == SIGNAL_BUF_SIZE, "waveform BRAM size");

/* Duration timer for DAC (RP-side, identical behaviour to old impl) */
static bool            dac_timed = false;
static absolute_time_t dac_stop_at;
static bool            s_dac_on;        /* the engine was started and not stopped: signal_engine_dac_on */
static bool            dac_stop_lost = false;   /* a dac_stop() did not reach the FPGA: the poll repeats it */
#define DAC_STOP_RETRY_MS 100u

/* ---- Low-level SPI helpers ----------------------------------------------- */

/* SPI1 is set up by signal_engine_init, which safe mode skips (boot_guard_skip_hw), while the
   console `status` and `ping` still ask for the gateware: they get "unreachable". Using the empty
   HAL handle was a HardFault, so in safe mode each `status` reset the pod. */
static bool spi_up(void) { return hspi_ice.Instance != NULL; }

static inline void cs_select(void)   { HAL_GPIO_WritePin(ICE_SPI_CS_PORT, ICE_SPI_CS_PIN, GPIO_PIN_RESET); }
static inline void cs_deselect(void) { HAL_GPIO_WritePin(ICE_SPI_CS_PORT, ICE_SPI_CS_PIN, GPIO_PIN_SET); }

/* Write CMD + optional args in a single CS-asserted burst.  Returns 0 on
   success, <0 if a transfer failed (CS is always released). */
static int spi_cmd_write_raw(uint8_t cmd, const void *args, size_t args_len);
static int spi_cmd_write(uint8_t cmd, const void *args, size_t args_len) {
    /* The last line of defense for a digital board and module that disagree on the flat cable's
       DAC pins (dac_link.h): no frame reaches the DAC, whichever path asked.  The commands are
       refused with BP0080 before they get here. */
    if (dac_link_opcode_drives_dac(cmd)) {
        if (module_dac_pinout_mismatch()) return SE_ERR_DAC_PINOUT;
        if (module_is_off()) return SE_ERR_MODULE_OFF;
    }
    return spi_cmd_write_raw(cmd, args, args_len);
}

/* What the free-running ADC does (adc_idle.h). */
static adc_idle_t s_adc_idle;
#if defined(BENCHPOD_EMI_TEST)
static bool s_adc_idle_off;   /* `emi adcidle off`: the rate stays as the last capture left it */
#endif
static void adc_idle_unknown(void) { s_adc_idle.div = 0; s_adc_idle.used_ms = HAL_GetTick(); }
void adc_idle_reconfigured(void) { adc_idle_unknown(); s_adc_idle.loop = false; s_adc_idle.loop_src = 0; s_adc_idle.skip = 0; }

/* The opcode and its (short) arguments, chip select already low.  One transfer: a HAL call costs more
   than the bytes do, and the gateware takes them back to back (fpga_seq_write sends whole frames so). */
#define SPI_SHORT_ARGS 15u
static int spi_send_cmd(uint8_t cmd, const void *args, size_t args_len) {
    if (!args) args_len = 0;
    if (args_len <= SPI_SHORT_ARGS) {
        uint8_t b[1u + SPI_SHORT_ARGS];
        b[0] = cmd;
        if (args_len) memcpy(b + 1, args, args_len);
        return spi_write_blocking(SPI_PORT, b, 1u + args_len);
    }
    int rc = spi_write_blocking(SPI_PORT, &cmd, 1);
    return rc ? rc : spi_write_blocking(SPI_PORT, (const uint8_t *)args, args_len);
}

/* Without that check: only for spi_cmd_write and fpga_module_lines_low. */
static int spi_cmd_write_raw(uint8_t cmd, const void *args, size_t args_len) {
    if (!spi_up()) return -1;
    cs_select();
    const int rc = spi_send_cmd(cmd, args, args_len);
    cs_deselect();
    adc_idle_note(&s_adc_idle, cmd, (const uint8_t *)args, args_len, rc == 0, HAL_GetTick());
    return rc;
}

/* For commands that may safely go out twice (a stop, a disarm, a pin level): again when the transfer
   failed.  Never for a queue or FIFO write or an arm: the FPGA may have taken part of the first one. */
static int spi_cmd_write_retry(uint8_t cmd, const void *args, size_t args_len) {
    int rc = -1;
    for (int i = 0; i < 3 && rc != 0; i++) rc = spi_cmd_write(cmd, args, args_len);
    if (rc != 0 && spi_up()) LOG_E("[sig] ERROR: FPGA command 0x%02x not sent (rc %d)\n", cmd, rc);
    return rc;
}

/* [hdr][data] in one chip select. */
static int spi_frame_write(const uint8_t *hdr, size_t hdr_len, const uint8_t *data, size_t len) {
    if (!spi_up()) return -1;
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, hdr, hdr_len);
    if (rc == 0 && len) rc = spi_write_blocking(SPI_PORT, data, len);
    cs_deselect();
    return rc;
}

/* Write CMD + args, then clock out resp_len bytes (master sends 0x00 padding,
   FPGA shifts out response on MISO).  Returns 0 on success, <0 on failure — in
   which case `resp` may be incomplete and must not be trusted. */
static int spi_cmd_read(uint8_t cmd, const void *args, size_t args_len,
                        void *resp, size_t resp_len) {
    if (!spi_up()) return -1;
    cs_select();
    int rc = spi_send_cmd(cmd, args, args_len);
    if (rc == 0 && resp && resp_len) {
        rc = spi_read_blocking(SPI_PORT, 0x00, (uint8_t *)resp, resp_len);
    }
    cs_deselect();
    return rc;
}

/* ---- SPI1 DMA IRQs -------------------------------------------------------
   The GPDMA channel IRQs finish the DMA block and arm the SPI EOT interrupt;
   SPI1_IRQHandler services that EOT and invokes the (shared, dma_wait.c)
   HAL_SPI_*CpltCallback that wakes the transfer.  All three route into the HAL. */
#if ICE_SPI_USE_DMA
void GPDMA1_Channel0_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_ice_rx); }
void GPDMA1_Channel1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_ice_tx); }
void SPI1_IRQHandler(void)            { HAL_SPI_IRQHandler(&hspi_ice); }
#endif

/* ---- Sample-rate / divider arithmetic ------------------------------------ */

/* DAC_SEQ_OVERHEAD_CLK, DAC_PSRAM_EXTRA_CLK and DAC_MIN_DIVIDER (the DAC8551 sequencer's per-sample
   cost) live in la_rate.h, next to the host-tested replay divider math (dac_replay_plan).  The
   overhead depends on the gateware (75 clk48 on v67+, 63 on v66, 51 before) and, from v68, on the
   SCLK mode of the next start: dac_overhead() is the one the next start runs with. */
/* v68: the DAC SCLK mode of the next DAC start (false = 16 MHz, the default; true = 24 MHz, only for an
   explicit rate above the 16 MHz maximum).  Each start path sets it before it computes a divider;
   dac_start_prep() sends it to the gateware with every start. */
static bool s_dac_sclk24;
static bool dac_fast_io(void) { return module_dac_io_5v(); }
static uint32_t dac_overhead(void) { return dac_seq_overhead_clk_mode(s_fpga_version, s_dac_sclk24); }

/* True DAC update rate (Hz) achieved by the sequencer for a given divider.  The
   DAC engine runs on DAC_CLK_HZ (48 MHz on gateware >= 13), not the 24 MHz HFOSC. */
static float dac_effective_rate_hz(uint32_t divider) {
    return (float)DAC_CLK_HZ / (float)(divider + dac_overhead());
}

/* Pick the DAC sample-clock divider and per-period sample count so the played
   OUTPUT frequency equals `freq`.  Key: the real sample rate is
   dac_effective_rate_hz(divider) = HFOSC/(divider+K), so
       output_freq = HFOSC / ((divider + K) * period)
   and we compute the period from that true rate (not HFOSC/divider).

   Constraint: period_samples ≤ SIGNAL_MAX_SAMPLES (the DAC waveform is 16-bit, so
   period*2 bytes must fit the SIGNAL_BUF_SIZE-byte BRAM).

   forced_sample_rate_hz:
     0    → auto-pick the smallest divider (fastest, smoothest waveform) whose
            per-period sample count still fits the buffer.
     > 0  → treat it as the desired EFFECTIVE (real) update rate and back out the
            divider that yields it (rate = HFOSC/(divider+K)).  A lower rate gives a
            coarser waveform but reduces clock feedthrough.  If the resulting period
            exceeds the buffer it is clamped and a warning is logged (the actual
            output frequency will then be higher than requested).

   divider floor is DAC_MIN_DIVIDER (DAC8551 frame timing, see above). */
static uint32_t compute_divider_and_period(float freq, float forced_sample_rate_hz,
                                           uint32_t *out_period) {
    if (freq <= 0.0f) {
        *out_period = 0;
        return 0;
    }

    uint32_t divider;
    /* v68: 16 MHz SCLK unless an explicit rate above its maximum asks for 24 MHz (la_rate.h). */
    s_dac_sclk24 = dac_sclk24_for_rate(DAC_CLK_HZ, forced_sample_rate_hz, false, s_fpga_version,
                                       dac_fast_io());
    if (forced_sample_rate_hz > 0.0f) {
        /* Effective rate = DAC_CLK/(divider+K) → divider = DAC_CLK/rate - K. */
        float d = (float)DAC_CLK_HZ / forced_sample_rate_hz - (float)dac_overhead();
        divider = (d < (float)DAC_MIN_DIVIDER) ? DAC_MIN_DIVIDER
                : (d > 65535.0f) ? 65535u : (uint32_t)(d + 0.5f);
    } else {
        /* Smallest divider whose per-period count fits: period = eff_rate/freq ≤ MAX
           ⇒ divider ≥ DAC_CLK/(MAX*freq) - K.  Take the ceiling, floored at DAC_MIN_DIVIDER. */
        float dmin = (float)DAC_CLK_HZ / ((float)SIGNAL_MAX_SAMPLES * freq)
                     - (float)dac_overhead();
        divider = (dmin < (float)DAC_MIN_DIVIDER) ? DAC_MIN_DIVIDER
                : (dmin >= 65535.0f) ? 65535u : (uint32_t)dmin + 1u;
    }

    float    eff_rate = dac_effective_rate_hz(divider);
    uint32_t period   = (uint32_t)(eff_rate / freq + 0.5f);
    if (period == 0) period = 1;
    if (period > SIGNAL_MAX_SAMPLES) {
        /* Integer units — newlib-nano printf has no %f. Waveform freq can be sub-Hz
           here (low freq -> long period), so report it in milli-Hz; the rate is
           always large, so integer S/s. */
        LOG_W("[sig] WARN: %lu mHz needs %lu samples/period at %lu S/s — exceeds "
              "%u-sample waveform buffer; clamping (actual freq will be higher)\n",
              (unsigned long)lroundf(freq * 1000.0f), (unsigned long)period,
              (unsigned long)lroundf(eff_rate), SIGNAL_MAX_SAMPLES);
        period = SIGNAL_MAX_SAMPLES;
    }
    *out_period = period;
    return divider;
}

/* Convert a desired LA sample rate (Hz) into an FPGA clock divider (the only caller is the
   LA side of a capture).  sample_rate = FPGA_HFOSC_HZ / divider, so divider = HFOSC / rate.
   0 (or negative) → divider 2, the LA's max rate (12 MS/s).  Clamped to 2..65535.  The DAC
   has its own conversion (dac_replay_plan in la_rate.c; it tops out near 716 kS/s from RAM, 706 kS/s from PSRAM
   on gateware v66, 608 / 600 kS/s on v67+, 873 / 857 kS/s before). */
static uint32_t divider_from_rate_hz(float sample_rate_hz) {
    if (sample_rate_hz <= 0.0f) return 2;
    uint32_t d = (uint32_t)((float)FPGA_HFOSC_HZ / sample_rate_hz + 0.5f);
    if (d < 2)     d = 2;
    if (d > 65535) d = 65535;
    return d;
}

/* Replay rate -> DAC divider (dac_replay_plan, host-tested), logging a request outside the
   achievable range.  The rate a replay really plays at, for the reply. */
static uint32_t s_dac_replay_rate_hz = 0;
uint32_t signal_engine_dac_replay_rate_hz(void) { return s_dac_replay_rate_hz; }

static uint32_t dac_replay_divider(float sample_rate_hz, bool from_psram) {
    dac_rate_plan_t p = dac_replay_plan_ex(DAC_CLK_HZ, sample_rate_hz, from_psram, s_fpga_version,
                                           dac_fast_io());
    s_dac_sclk24 = p.sclk24;
    if (p.clamped)
        LOG_W("[sig] WARN: replay rate %lu S/s is %s the DAC's %s; playing at %lu S/s\n",
              (unsigned long)lroundf(sample_rate_hz), p.clamped == 1 ? "above" : "below",
              p.clamped == 1 ? "maximum" : "minimum", (unsigned long)p.rate_hz);
    s_dac_replay_rate_hz = p.rate_hz;
    return p.divider;
}

/* ADC capture clock.  The serial-ADC engine (adc_mcp33131) runs on the 24 MHz
   FPGA_HFOSC_HZ clock — the same domain as the DAC/UART/I2C-LA — so ADC sample-rate
   dividers are computed against 24 MHz.  (The pre-P7 belief that >=v7 captured on a
   dedicated 48 MHz clock was the bug: the engine was demoted to 24 MHz to make the
   SDO read work, but this returned FPGA_CAPTURE_HZ, so every capture ran at HALF
   the requested rate and MEASURE's ADC/DAC correlation was 2x off.  Restored to
   FPGA_HFOSC_HZ; the gateware's CAP_DIV_SHIFT is now 0 to match — see top_v2.v.) */
static uint32_t adc_capture_hz(void) {
    return FPGA_HFOSC_HZ;   /* 24 MHz — the ADC engine's actual clock (v1 and v2) */
}

/* Old gateware counts one extra cycle and requires a wire divider >= 60.
 * v75 can use periods 54..59 when explicitly requested. */
static uint32_t adc_min_divider(void) {
    return gw_caps()->exact_cap_divider ? ADC_DEFAULT_DIV : ADC_DEFAULT_DIV + 1u;
}

/* (noinline here and below: several callers each, and the EMC test build has little flash left.)
   The divider a running control loop needs from the ADC, 0 = none reads it. */
__attribute__((noinline)) static uint32_t adc_loop_want(void) {
    return adc_loop_div(s_adc_idle.loop, s_adc_idle.loop_src == 0u, s_adc_idle.loop_tick, adc_min_divider());
}

/* divider_from_rate_hz against the ADC capture clock (see adc_capture_hz).  Returns
   the sample PERIOD in clocks; encode it with cap_divider_wire() when sending. */
static uint32_t adc_divider_from_rate_hz(float sample_rate_hz) {
    uint32_t min = adc_min_divider();
    if (sample_rate_hz <= 0.0f) return min;
    if (gw_caps()->adc_fast) min = ADC_FAST_DIV;
    uint32_t d = (uint32_t)((float)adc_capture_hz() / sample_rate_hz + 0.5f);
    if (d < min)   d = min;
    if (d > 65535) d = 65535;
    return d;
}

/* The same for a capture: during a loop that reads the ADC, at most 1 % off when the period cannot be
   split otherwise (adc_decim_period). Every capture reports the rate it really runs at. */
SE_COLD __attribute__((noinline)) static uint32_t adc_divider_reported(float sample_rate_hz) {
    const uint32_t d = adc_divider_from_rate_hz(sample_rate_hz);
    return gw_caps()->adc_decim ? adc_decim_period(d, adc_loop_want(), adc_min_divider()) : d;
}

/* Before an ADC capture command: `*period` split into the conversion period (returned in it, for the
   command) and the conversions to drop. Without a loop that reads the ADC nothing is dropped. Non-zero:
   the drop count did not reach the gateware, so the capture must not start (it would store the wrong
   conversions). */
SE_COLD __attribute__((noinline)) static int adc_decim_set(uint32_t *period) {
    if (!gw_caps()->adc_decim) return 0;
    const uint32_t n = adc_decim_for(*period, adc_loop_want(), adc_min_divider());
    const uint16_t skip = (uint16_t)(n - 1u);
    if (skip != s_adc_idle.skip) {
        const uint8_t a[2] = { (uint8_t)skip, (uint8_t)(skip >> 8) };
        const int rc = spi_cmd_write(CMD_ADC_DECIM, a, sizeof(a));
        if (rc != 0) return rc;
    }
    *period /= n;
    return 0;
}
/* The same for a capture command that a timed sequence sends itself: every conversion is stored. */
static int adc_decim_off(void) { uint32_t none = 0u; return adc_decim_set(&none); }

/* ---- Waveform fill (unchanged from the old PIO-based impl) --------------- */

static void fill_sine(uint32_t n, uint8_t amplitude, uint8_t offset) {
    for (uint32_t i = 0; i < n; i++) {
        float   angle = 2.0f * 3.14159265f * (float)i / (float)n;
        int32_t v     = (int32_t)((float)sd_sin(angle) * amplitude) + offset;
        if (v < 0)   v = 0;
        if (v > 255) v = 255;
        sample_buf16[i] = (uint16_t)((uint16_t)v << 8);
    }
}

static void fill_square(uint32_t n, uint8_t amplitude, uint8_t offset) {
    for (uint32_t i = 0; i < n; i++) {
        int32_t v = (i < n / 2) ? ((int32_t)offset + amplitude)
                                 : ((int32_t)offset - amplitude);
        if (v < 0)   v = 0;
        if (v > 255) v = 255;
        sample_buf16[i] = (uint16_t)((uint16_t)v << 8);
    }
}

static void fill_sawtooth(uint32_t n, uint8_t amplitude, uint8_t offset) {
    for (uint32_t i = 0; i < n; i++) {
        int32_t v = (int32_t)offset - amplitude
                    + (int32_t)(2u * amplitude * i / n);
        if (v < 0)   v = 0;
        if (v > 255) v = 255;
        sample_buf16[i] = (uint16_t)((uint16_t)v << 8);
    }
}

/* ---- Diagnostic: dump the first N samples being sent to the DAC ---------- */

/* How many samples to dump in the log when a waveform is loaded.  Set to 0
   to suppress entirely.  20 lines is concise enough not to bury the log. */
#define DAC_DUMP_SAMPLES  20

static void format_bin8(char *out10, uint8_t v) {
    for (int i = 0; i < 4; i++) out10[i]     = (v & (1u << (7 - i))) ? '1' : '0';
    out10[4] = '_';
    for (int i = 0; i < 4; i++) out10[5 + i] = (v & (1u << (3 - i))) ? '1' : '0';
    out10[9] = '\0';
}

static void log_dac_samples(uint32_t total) {
    uint32_t n = (total < DAC_DUMP_SAMPLES) ? total : DAC_DUMP_SAMPLES;
    if (n == 0) return;
    LOG_D("[sig] first %lu of %lu DAC samples loaded to FPGA (D7..D0):\n",
          (unsigned long)n, (unsigned long)total);
    char bin[16];
    for (uint32_t i = 0; i < n; i++) {
        uint8_t code = (uint8_t)(sample_buf16[i] >> 8);
        format_bin8(bin, code);
        LOG_D("[sig]   [%2lu] %s  (0x%02x = %3u)\n",
              (unsigned long)i, bin, code, code);
    }
}

/* ---- FPGA command wrappers ----------------------------------------------- */

/* LOAD_WAVE:  [CMD][len_lo][len_hi][N data bytes] */
static bool s_cotrig_pending;
static int fpga_stop_dac(void);
/* A DAC start did not go through.  Stop the DAC: a co-trigger staged for this start would otherwise
   hold back whatever starts next until some later capture. */
static int dac_start_failed(int rc) { (void)fpga_stop_dac(); return rc; }
static int dac_quiesce(bool force);
static int quad_stream_ctrl(void);
/* A waveform or loop was playing when a W25Q session (an XIP image load: a sequence's compile or prepare) or an image
   swap stopped it, and nothing set the DAC since: a stimulus on a DAC output is refused as for a playing one (the user
   did not stop it). Cleared by dac_stop, a DAC start and a held level. */
static bool s_dac_cut;
static int dac_start_prep(void);
#if defined(BENCHPOD_EMI_TEST)
/* The table dac_generate16 last loaded and started, for dac_restart_generated; 0 = none (any
   other load replaced it). */
static uint32_t s_gen_period, s_gen_divider;
#endif
/* A deep replay was started and not stopped since: s_dac_ps_active covers it on >=v18 gateware,
   this one on older gateware too (signal_engine_quiesce_psram_keep_dac). */
static bool s_dac_ps_playing;
/* The DAC plays the table generate loaded and started: any other start, a stop or a table load clears it. A W25Q
   session keeps only this playing (signal_engine_quiesce_psram_keep_dac): a held level's or a loop's stream would
   make a sequence's DAC frames wait for its sample slot. */
static bool s_gen_on;
SE_COLD static int fpga_load_wave(const uint8_t *data, size_t len) {
    if (len == 0 || len > SIGNAL_BUF_SIZE) return -1;
#if defined(BENCHPOD_EMI_TEST)
    s_gen_period = 0;
#endif
    s_dac_ps_playing = false;   /* a BRAM load replaces a deep replay */
    s_gen_on = false;
    /* The waveform BRAM is also the closed loop's curve, and the DAC engine / loop read it on
       clk48 while this writes it on clk: a running DAC played a half-rewritten table at the old
       period, with torn 16-bit samples (and a torn curve entry can step the loop output anywhere
       between vmin and vmax).  Stop it first; every caller starts it again after the load.
       Callers stage a co-trigger BEFORE the load, so dac_quiesce stages it again after the stop.
       Not confirmed idle: load nothing. */
    if (dac_quiesce(false) != 0) return -1;
    uint8_t header[3] = { CMD_LOAD_WAVE,
                          (uint8_t)(len & 0xFF),
                          (uint8_t)((len >> 8) & 0xFF) };
    const int rc = spi_frame_write(header, sizeof(header), data, len);
    return rc ? dac_start_failed(rc) : 0;
}

/* START_DAC: [CMD][period_lo][period_hi][div_lo][div_hi] */
SE_COLD static int fpga_start_dac(uint32_t period, uint32_t divider) {
    divider = dac_divider_wire(divider, s_fpga_version);   /* v40+: the reload, divider - 1 */
    uint8_t args[4] = {
        (uint8_t)(period  & 0xFF), (uint8_t)((period  >> 8) & 0xFF),
        (uint8_t)(divider & 0xFF), (uint8_t)((divider >> 8) & 0xFF),
    };
    s_gen_on = false;
    s_dac_on = true;
    int rc = dac_start_prep();
    if (rc == 0) rc = spi_cmd_write(CMD_START_DAC, args, sizeof(args));
    return rc ? dac_start_failed(rc) : 0;
}

/* A co-triggered DAC start (DAC_ARM_ON_CAPTURE) staged for the next capture arm, and whether the
   capture in flight took it — so a trigger-timeout abort (an untriggered t0) can cancel it first.
   (s_cotrig_pending is declared above fpga_load_wave.) */
static bool s_cotrig_in_capture;

static void cotrig_consume(void) {   /* at every capture arm */
    s_cotrig_in_capture = s_cotrig_pending;
    s_cotrig_pending    = false;
}

static int fpga_stop_dac(void) {
    s_gen_on = false;
    const int rc = spi_cmd_write_retry(CMD_STOP_DAC, NULL, 0);
    if (rc != 0) return rc;        /* it may still run, and a staged start may still be staged */
    dac_stop_lost = false;
    s_dac_on = false;
    s_cotrig_pending    = false;   /* STOP_DAC cancels a staged-but-uncaptured start */
    s_cotrig_in_capture = false;
    return 0;
}

/* Stop the DAC and wait for STATUS to report it idle before a new start (dac_rearm.h has why a
   start on top of a running deep replay or loop misplaces the stream).  force = stop even if
   STATUS reads idle.  Costs one STATUS read when idle, STOP_DAC + about one STATUS read when not. */
static const dac_rearm_ops_t s_rearm_ops = {
    .status_read = fpga_status_read, .stop = fpga_stop_dac, .arm_cotrig = fpga_dac_arm_on_capture,
};
static int dac_quiesce(bool force) {
    int rc = dac_rearm_quiesce(&s_rearm_ops, force, s_cotrig_pending);
    if (rc != 0) LOG_E("[sig] ERROR: the DAC could not be stopped (STATUS DAC_RUN stuck or unreadable)\n");
    return rc;
}

/* START_DAC_PSRAM (deep replay, gateware >= v17):
   [CMD][base(3,LE)][count(3,LE samples)][div(2,LE)].  The iCE40 streams the
   waveform straight out of PSRAM to the DAC8551, so replay depth is bounded by
   PSRAM (up to FPGA_DAC_REPLAY_MAX_SAMPLES), not the 4 KB LOAD_WAVE BRAM.  The
   waveform must already be staged in PSRAM at `base` and the STM32 must have
   released the shared bus (psram_bus_release) so the iCE40 can read it. */
static int fpga_start_dac_psram(uint32_t base, uint32_t count, uint32_t divider) {
    divider = dac_divider_wire(divider, s_fpga_version);   /* v40+: the reload, divider - 1 */
    uint8_t args[8] = {
        (uint8_t)(base    & 0xFF), (uint8_t)((base    >> 8) & 0xFF), (uint8_t)((base    >> 16) & 0xFF),
        (uint8_t)(count   & 0xFF), (uint8_t)((count   >> 8) & 0xFF), (uint8_t)((count   >> 16) & 0xFF),
        (uint8_t)(divider & 0xFF), (uint8_t)((divider >> 8) & 0xFF),
    };
    s_dac_on = true;
    int rc = dac_start_prep();
    if (rc == 0) rc = spi_cmd_write(CMD_START_DAC_PSRAM, args, sizeof(args));
    return rc ? dac_start_failed(rc) : 0;
}

/* SET_DAC_STOP_AFTER (capture-tied DAC auto-stop, gateware >= v21): [CMD][cycles(4,LE)].
   Latches a threshold in cmd_dispatch (24 MHz clk cycles); the top snapshots it at the next
   capture's t0 and cuts a concurrently-running DAC when the count expires.  0 = disarm. */
static int fpga_set_dac_stop_after(uint32_t cycles) {
    uint8_t args[4] = {
        (uint8_t)(cycles & 0xFF), (uint8_t)((cycles >> 8) & 0xFF),
        (uint8_t)((cycles >> 16) & 0xFF), (uint8_t)((cycles >> 24) & 0xFF),
    };
    return spi_cmd_write_retry(CMD_SET_DAC_STOP_AFTER, args, sizeof(args));
}

/* START_MEASURE (gateware >= 12): FPGA starts both the DAC sequencer (using the
   most recently loaded waveform) and the ADC capture in the same clock cycle, each
   with its OWN divider — [count(2)][dac_div(2)][cap_div(2)].  Separate dividers let
   firmware offset the DAC sequencer's per-sample overhead so the DAC and ADC step
   at the same real rate (the ADC then captures exactly one played period, aligned). */
/* The iCE40 is about to write `adc_n` / `la_n` samples into its capture regions: a capture that
   capture_read could still resume from there is no longer there (psram_regions.h). */
static void capture_regions_dirty(uint32_t adc_n, uint32_t la_n);

static int fpga_start_measure(uint32_t samples, uint32_t dac_div, uint32_t cap_div) {
    capture_regions_dirty(samples, 0u);
    cap_div = cap_divider_wire(cap_div, s_fpga_version);   /* period -> wire divider */
    uint8_t args[6] = {
        (uint8_t)(samples & 0xFF),  (uint8_t)((samples  >> 8) & 0xFF),
        (uint8_t)(dac_div & 0xFF),  (uint8_t)((dac_div  >> 8) & 0xFF),
        (uint8_t)(cap_div & 0xFF),  (uint8_t)((cap_div  >> 8) & 0xFF),
    };
    return spi_cmd_write(CMD_START_MEASURE, args, sizeof(args));
}

/* CAPTURE (0x31): [adc_cnt(3)][adc_div(2)][la_cnt(3)][la_div(2)], counts and PERIODS in, the
   wire encodings for the connected gateware out.  A producer with count 0 is not in the capture
   (v40+ gateware then also keeps its divider: the ADC one paces the free-running ADC). */
SE_COLD __attribute__((noinline)) static int fpga_capture_cmd(uint32_t adc_count, uint32_t adc_period,
                                                      uint32_t la_count, uint32_t la_period) {
    capture_regions_dirty(adc_count, la_count);
    if (adc_count) { const int rc = adc_decim_set(&adc_period); if (rc != 0) return rc; }
    uint16_t adc_wire = cap_divider_wire(adc_period, s_fpga_version);
    uint16_t la_wire  = la_divider_wire(la_period,   s_fpga_version);
    uint8_t args[10] = {
        (uint8_t)adc_count, (uint8_t)(adc_count >> 8), (uint8_t)(adc_count >> 16),
        (uint8_t)adc_wire,  (uint8_t)(adc_wire  >> 8),
        (uint8_t)la_count,  (uint8_t)(la_count  >> 8), (uint8_t)(la_count  >> 16),
        (uint8_t)la_wire,   (uint8_t)(la_wire   >> 8),
    };
    return spi_cmd_write(CMD_CAPTURE, args, sizeof(args));
}

/* The capture command was not sent, or not whole: stop whatever it may have started, drop a DAC start
   staged for its t0, and leave the shared bus with the iCE40 as after any capture. */
static int capture_arm_failed(void) {
    LOG_E("[sig] ERROR: the capture command was not sent, aborting\n");
    if (s_cotrig_pending) (void)dac_stop();
    fpga_capture_abort();
    return -1;
}

/* ---- Diagnostics --------------------------------------------------------- */

/* ---- SPI1 link rate follows the gateware ------------------------------------
   Every gateware answers at /128 (1.95 MHz); v52+ (SPI_FAST_LINK_MIN_GW) is clean at /64 (3.9 MHz,
   ~30% margin in ice40/sim/tb_top_spilink.v).  The rate is chosen from the version just read, and
   a version read always starts at /128, so a reflash to older gateware never leaves the link too
   fast to reach it. */
static uint32_t s_spi_div = 128u;

static uint32_t spi_link_set_div(uint32_t div) {
    if (!spi_up()) return 0;
    uint32_t presc;
    switch (div) {
    case 64:  presc = SPI_BAUDRATEPRESCALER_64;  break;
    case 128: presc = SPI_BAUDRATEPRESCALER_128; break;
    case 256: presc = SPI_BAUDRATEPRESCALER_256; break;
    default:  return 0;
    }
    if (div != s_spi_div || hspi_ice.Init.BaudRatePrescaler != presc) {
        hspi_ice.Init.BaudRatePrescaler = presc;
        if (HAL_SPI_Init(&hspi_ice) != HAL_OK) return 0;
        s_spi_div = div;
    }
    return 250000000u / div;   /* SPI1 kernel = PLL1Q = 250 MHz */
}

/* The rate last printed. Every version refresh (console `status` included) drops the link to
   /128 to ping and then raises it again, so print only when the settled rate changes: an
   unsolicited line on every `status` landed after the console prompt and broke clients that
   wait for the prompt to end the reply. */
static uint32_t s_spi_div_reported = 0u;

static void spi_link_for_version(uint8_t version) {
    uint32_t div = (version >= SPI_FAST_LINK_MIN_GW) ? 64u : 128u;
    if (div != s_spi_div && !spi_link_set_div(div)) return;
    if (div != s_spi_div_reported) {
        s_spi_div_reported = div;
        LOG_BOOT("[sig] SPI1 link at %lu Hz (/%lu) for gateware %u\n",
                 (unsigned long)(250000000u / div), (unsigned long)div, version);
    }
}

int fpga_ping(int attempts, uint8_t *out_version) {
    if (attempts < 1) attempts = 1;
    (void)spi_link_set_div(128u);   /* every gateware answers here; the version picks the rate */
    for (int i = 1; i <= attempts; i++) {
        uint8_t reply = 0;
        spi_cmd_read(CMD_PING, NULL, 0, &reply, 1);
        if (reply == PING_REPLY_MAGIC) {
            uint8_t version = 0;
            if (spi_cmd_read(CMD_VERSION, NULL, 0, &version, 1) != 0) continue;
            LOG_BOOT("[sig] FPGA OK on attempt %d/%d, gateware version %u\n",
                     i, attempts, version);
            spi_link_for_version(version);
            if (out_version) *out_version = version;
            return 0;
        }
        LOG_W("[sig] PING attempt %d/%d failed (got 0x%02x, expected 0x%02x)\n",
              i, attempts, reply, PING_REPLY_MAGIC);
        sleep_ms(50);
    }
    LOG_E("[sig] ERROR: FPGA unreachable after %d attempts\n", attempts);
    LOG_E("[sig]   - 0x00 → SCK or MOSI not reaching FPGA, or gateware not loaded\n");
    LOG_E("[sig]   - 0xFF → MISO disconnected (floats high with internal pull-up)\n");
    LOG_E("[sig]   - other → SPI mode mismatch (CPOL/CPHA) or bit-order issue\n");
    return -1;
}

int fpga_status_read(uint8_t *out_status) {
    uint8_t status = 0xFF;
    if (!spi_up()) { if (out_status) *out_status = status; return -1; }
    /* spi_slave shifts STATUS during the next byte. One full-duplex
       frame, including the original zero padding, takes < 9 us even
       at the boot divider. Keep millisecond margin for preemption. */
    uint8_t tx[2] = { CMD_STATUS, 0 }, rx[2];
    cs_select();
    HAL_StatusTypeDef rc = HAL_SPI_TransmitReceive(SPI_PORT, tx, rx, 2, 2u);
    cs_deselect();
    if (rc == HAL_OK) status = rx[1];
    if (out_status) *out_status = status;
    /* STATUS uses the bottom 7 bits (DAC_RUN, CAP_BUSY, CAP_DONE, STEP_BUSY, SWD_ARMED,
       CAP_OVF on gateware >= 9, LOOP_TRIPPED on >= 30).  Only bit 7 is reserved, so a
       stuck-high MISO is detected on it.  (This mask was 0xC0 until firmware for gw v43: a
       TRIPPED loop then failed every status read, so the trip could never be reported and
       every capture failed as "iCE40 not responding".  Before v9 it was 0xE0 and misread a
       legitimate CAP_OVF the same way.) */
    return (status & 0x80) ? -1 : 0;
}

/* v9+ gateware sets STATUS_CAP_OVF when the just-completed PSRAM capture dropped
   bytes or was armed over an in-flight capture — the read-back is then truncated/
   corrupt.  Log + return true so callers fail loudly instead of returning garbage.
   On < v9 gateware the bit is always 0, so this is a no-op there. */
static bool s_cap_overflowed;   /* the last capture that ended reported CAP_OVF (not a timeout) */
static uint32_t s_la_change_units;   /* the last change capture's duration in 256-tick units */
bool signal_engine_last_cap_overflowed(void) { return s_cap_overflowed; }
static bool s_cap_corrupted;    /* psram_read_settled: the last read-back did not match the FPGA's checksum */
bool signal_engine_last_cap_corrupted(void) { return s_cap_corrupted; }

static bool cap_overflowed(uint8_t st, const char *what) {
    s_cap_overflowed = false;
    /* A CONFIGURED iCE40 always drives STATUS bit 7 = 0 (cmd_dispatch hardwires it; bit 6 is
       LOOP_TRIPPED since gw v30).  If it is set the iCE40 isn't driving MISO at all — STATUS
       floated to 0xFF via the pull-ups because the FPGA is UNCONFIGURED/wedged (a power
       blip, an ESD hit).  bit5 (overflow) is then a false positive, so check this FIRST
       and tell the user the real fix instead of "lower the rate".  Every boot reloads the
       iCE40 now (psram_boot_selftest_with_recovery), so a reboot is that fix. */
    if ((st & 0x80) != 0) {
        LOG_E("[sig] ERROR: %s failed — iCE40 NOT RESPONDING (STATUS=0x%02x): the FPGA "
              "is unconfigured/wedged, not overflowing.  Reboot the pod (it reloads the "
              "iCE40 at boot); if that does not help, `flash-ice40` on the console.\n", what, st);
        return true;
    }
    if (st & STATUS_CAP_OVF) {
        s_cap_overflowed = true;
        LOG_E("[sig] ERROR: %s OVERFLOW (STATUS bit5): PSRAM capture dropped bytes, an "
              "overlapping arm, or (gw >= 43) the STM32 took the bus mid-capture; region "
              "truncated/corrupt. Lower the rate.\n", what);
        return true;
    }
    return false;
}

/* ---- SPI-clock diagnostics (console spi-clk / spi-diag) ------------------
   Change the SPI1 SCK live, and loop-test read reliability at that clock, so the
   real usable SPI frequency can be swept from one flash without reflashing. */
SE_COLD uint32_t signal_engine_spi_set_prescaler(uint32_t div) {
    /* Gateware before v52 samples MOSI 2-3 clk (24 MHz) after it sees SCK rise and moves MISO
       3-4 clk after it sees SCK fall, so an SCK half period under ~150 ns (/64 and faster)
       corrupts commands by design: those get /128 or /256 only.  v52+ (SPI_FAST_LINK_MIN_GW)
       also takes /64; /32 is out of reach for its synchroniser.  The next version read
       (fpga_ping, refresh) sets the rate back from the version. */
    if (div == 64u && !gw_caps()->spi_fast_link) return 0;
    return spi_link_set_div(div);
}

/* Loop n rounds of {PING, VERSION, STATUS} reads and report reliability: how
   many PINGs returned the magic, whether VERSION is stable/correct, and whether
   STATUS bits flap (OR vs AND across rounds).  Clean link → ping n/n, version
   stable & >=6, STATUS or==and.  A corrupting clock shows mismatches. */
void signal_engine_spi_diag(int n) {
    if (n < 1) n = 1;
    int ping_ok = 0;
    bool ver_stable = true;
    uint8_t first_ver = 0, st_or = 0x00, st_and = 0xFF;
    for (int i = 0; i < n; i++) {
        uint8_t reply = 0, ver = 0, st = 0;
        spi_cmd_read(CMD_PING, NULL, 0, &reply, 1);
        spi_cmd_read(CMD_VERSION, NULL, 0, &ver, 1);
        spi_cmd_read(CMD_STATUS, NULL, 0, &st, 1);
        if (reply == PING_REPLY_MAGIC) ping_ok++;
        if (i == 0) first_ver = ver;
        else if (ver != first_ver) ver_stable = false;
        st_or |= st; st_and &= st;
    }
    printf("[spi-diag] %d rounds: ping_ok=%d/%d  version=0x%02x(%s)  "
           "STATUS or=0x%02x and=0x%02x  => %s\n",
           n, ping_ok, n, first_ver, ver_stable ? "stable" : "VARIES",
           st_or, st_and,
           (ping_ok == n && ver_stable && st_or == st_and) ? "CLEAN" : "CORRUPT");
}

/* Direct-over-SPI ADC read (CMD_ADC_PROBE, gateware >= v8 w/ ADC_PROBE): returns
   the LIVE adc_mcp33131 sample straight off the free-running engine, bypassing
   the capture orchestrator, the 24->48 MHz CDC, AND the PSRAM datapath.  Lets us
   tell whether a bad ADC read (e.g. the 0x5555 family) is the engine/silicon or
   the streaming path.  Console only (hw worker task), like spi_diag. */
int signal_engine_adc_spi(uint16_t *out) {
    uint8_t resp[2] = { 0, 0 };
    int rc = spi_cmd_read(CMD_ADC_PROBE, NULL, 0, resp, sizeof(resp));
    if (rc != 0) return rc;
    if (out) *out = (uint16_t)resp[0] | ((uint16_t)resp[1] << 8);   /* LE */
    return 0;
}

/* Read n live samples directly over SPI and print them + a min/max/span summary
   (so a static 0x5555 vs a varying/driven value is obvious).  Diagnostic only. */
void signal_engine_adc_spi_diag(int n) {
    if (n < 1)  n = 1;
    if (n > 32) n = 32;
    uint16_t mn = 0xFFFF, mx = 0x0000;
    int fails = 0;
    printf("[adc-spi] %d direct reads (CMD_ADC_PROBE — no PSRAM/CDC): ", n);
    for (int i = 0; i < n; i++) {
        uint16_t v = 0;
        if (signal_engine_adc_spi(&v) != 0) { printf("FAIL "); fails++; continue; }
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        printf("0x%04x%s", v, (i == n - 1) ? "" : " ");
    }
    printf("\n[adc-spi] min=0x%04x max=0x%04x span=%u fails=%d => %s\n",
           mn, mx, (unsigned)(mx - mn), fails,
           (mx - mn) < 8 ? "STATIC" : "VARYING");
}

/* ---- ADC->PSRAM capture-path self-test (CAPTURE_TEST) ---------------------
   The FPGA replaces the ADC sample with a replicated byte counter. This
   exercises the capture writer, PSRAM and STM32 readback independently
   of the analog front end. */
/* An ADC capture never ends while the module is off (its engine is in reset), except the ramp
   self-test, which needs no module. */
static bool s_cap_test_on;
static bool s_in_selftest;
static bool adc_module_off(void) { return module_is_off() && !s_cap_test_on; }

int signal_engine_capture_test_mode(int mode) {
    uint8_t b = (uint8_t)(mode & 0x03);   /* 0=ADC 1=ramp@24MHz(CDC) 2=ramp@48MHz(writer) */
    s_cap_test_on = b != 0;
    return spi_cmd_write(CMD_CAPTURE_TEST, &b, 1);
}

/* Return the first bad index, -1 for a good ramp or -2 for transport failure. */
static int capture_selftest_one(int mode, int n, uint16_t *buf) {
    s_in_selftest = true;
    int rc = signal_engine_capture_test_mode(mode);
    if (rc == 0) rc = adc_capture_psram(buf, (size_t)n, 0.0f);
    signal_engine_capture_test_mode(0);                /* always restore real ADC */
    s_in_selftest = false;
    if (rc != 0) return -2;
    return capture_ramp_bad_index(buf, n);
}

/* The level of the self-test's lines: error (they always print: the console cap-selftest and the
   JSON test commands show them as their result), debug while an image swap runs it. */
static bp_log_level_t s_selftest_lv = BP_LOG_ERROR;
static int capture_selftest_print(int n, int *bad_idx);

int signal_engine_capture_selftest(int n, int *bad_idx) {
    return signal_engine_capture_selftest_at(BP_LOG_ERROR, n, bad_idx);
}

int signal_engine_capture_selftest_at(bp_log_level_t lv, int n, int *bad_idx) {
    bp_log_level_t prev = s_selftest_lv;
    s_selftest_lv = lv;
    int rc = capture_selftest_print(n, bad_idx);
    s_selftest_lv = prev;
    return rc;
}

SE_COLD static int capture_selftest_print(int n, int *bad_idx) {
    static uint16_t buf[256];
    if (n < 4)   n = 4;
    if (n > 256) n = 256;
    if (bad_idx) *bad_idx = -1;

    int bad = capture_selftest_one(1, n, buf);
    log_lprintf(s_selftest_lv, "[cap-selftest] %d samples  first8: ", n);
    for (int i = 0; i < 8 && i < n; i++) log_lprintf(s_selftest_lv, "0x%04x ", buf[i]);
    if (bad == -1) {
        log_lprintf(s_selftest_lv, "\n[cap-selftest]   => PASS: ADC->PSRAM capture path is HEALTHY.\n");
        return 0;
    }
    if (bad == -2) {
        log_lprintf(s_selftest_lv, "\n[cap-selftest]   => FAIL: capture transport error (SPI/PSRAM).\n");
        return -1;
    }
    log_lprintf(s_selftest_lv, "\n[cap-selftest]   => FAIL at sample %d (0x%04x, start 0x%04x): "
                "invalid capture ramp\n", bad, buf[bad], buf[0]);
    if (bad_idx) *bad_idx = bad;
    return -1;
}

/* Cached result of the last psram_boot_selftest, surfaced on the console 'status'
   line (see psram_selftest_str).  Runs at boot and on 'psram-selftest'. */
static int s_psram_selftest_rc = PSRAM_ST_NOT_RUN;

int psram_selftest_result(void) { return s_psram_selftest_rc; }

const char *psram_selftest_str(void) {
    switch (s_psram_selftest_rc) {
    case PSRAM_ST_OK:              return "ok";
    case PSRAM_ST_STM32_FAIL:      return "inoperable (STM32<->PSRAM)";
    case PSRAM_ST_ICE40_WRITE_FAIL:return "inoperable (iCE40 write)";

    default:                       return "not run";
    }
}

/* True while the PSRAM capture datapath is known-good (last selftest passed).  Surfaced as
   status.psram_ok so the server/UI can flag the fault and offer the reboot+reflash recovery. */
bool signal_engine_psram_operable(void) { return s_psram_selftest_rc == PSRAM_ST_OK; }

/* Mark the PSRAM datapath inoperable after a RUNTIME wedge (a capture/replay found the
   iCE40->PSRAM path dead).  Makes status.psram flip to "inoperable" without re-running the
   full selftest, so the UI sees the fault the moment it happens.  Only downgrades from
   OK/not-run; a more specific boot diagnosis is left intact.  Cleared by the next passing
   selftest (boot / psram-selftest / the boot auto-reflash). */
void signal_engine_psram_report_wedge(void) {
    if (s_psram_selftest_rc == PSRAM_ST_OK || s_psram_selftest_rc == PSRAM_ST_NOT_RUN)
        s_psram_selftest_rc = PSRAM_ST_ICE40_WRITE_FAIL;
}

/* Boot-time PSRAM selftest WITH automatic recovery: if the iCE40->PSRAM layer is faulted,
   reflash the iCE40 from its flash bitstream (the proven fix — a full CRESET reconfigure)
   and re-test.  A plain reboot therefore self-heals the iCE40 side, so the cloud
   `reboot` command (soft: it just restarts the processor) restores a wedged pod without a physical
   power-cycle.  STM32-side / pad-open faults aren't reflash-fixable, so those stay reported.
   An iCE40 that never configured (a new board's blank config flash) is the gateware update's
   job, below: it also runs when the gw0 blob arrives after boot. */
/* What the boot self-test did about the iCE40, for `status` (the early boot log is often gone
   by the time a host opens the console). */
static char s_ice40_boot_note[128] = "self-test passed";
const char *ice40_boot_note(void) { return s_ice40_boot_note; }

SE_COLD void psram_boot_selftest_with_recovery(void) {
    /* Runs on the hw worker task (boot_deferred_hw_init), after USB is up. */
    const bool configured = ice40_is_configured() != 0;
    /* Only a power-on resets the iCE40 with the STM32. After any other reset (`reboot`, an OTA,
       a watchdog, the reset pin) it keeps running with the registers the last session set: a
       capture_dual's packed capture base, a deep-DAC reservation, the control loop. The firmware
       restarts with power-on copies of those (signal_engine_on_gateware_reconfigured), so the
       first capture wrote where the firmware did not look and the self-test failed (measured: 2/2
       after a capture_dual, 2/2 mid-capture). Reload the iCE40 from its flash first (no write):
       both sides then start from power-on values. */
    if (configured && !fault_power_lost()) {
        const int rl = ice40_reload();
        if (rl == 0) {
            sleep_min_ms(5);
            signal_engine_refresh_version();
        }
        snprintf(s_ice40_boot_note, sizeof(s_ice40_boot_note), "%s reset: reload %s, ",
                 fault_last_reset_str(), rl == 0 ? "ok" : "failed");
    } else {
        s_ice40_boot_note[0] = '\0';
    }
    const size_t pre = strlen(s_ice40_boot_note);
    psram_boot_selftest();
    snprintf(s_ice40_boot_note + pre, sizeof(s_ice40_boot_note) - pre, "self-test %s",
             psram_selftest_result() == PSRAM_ST_ICE40_WRITE_FAIL ? "failed" : "passed");
    /* A soft reset (watchdog, a recovery, `reboot`, an OTA) does not reset the iCE40: one that was
       mid-capture fails the first self-test. Reloading it from its flash (no write) clears that.
       The flash is rewritten only when the image in it no longer matches a gateware slot, so a
       reset never wears the config flash. */
    if (configured && psram_selftest_result() == PSRAM_ST_ICE40_WRITE_FAIL) {
        printf("[psram-selftest] iCE40->PSRAM inoperable: reloading the iCE40 from its flash (no write)...\n");
        const int rl = ice40_reload();
        if (rl == 0) {
            sleep_min_ms(5);
            signal_engine_refresh_version();
            psram_boot_selftest();
        }
        snprintf(s_ice40_boot_note + pre, sizeof(s_ice40_boot_note) - pre, "self-test failed, reload %s, then %s",
                 rl == 0 ? "ok" : "failed",
                 psram_selftest_result() == PSRAM_ST_ICE40_WRITE_FAIL ? "still failing" : "passed");
    }
    if (configured && psram_selftest_result() == PSRAM_ST_ICE40_WRITE_FAIL) {
        const int intact = ice40_boot_image_intact();
        snprintf(s_ice40_boot_note + strlen(s_ice40_boot_note), sizeof(s_ice40_boot_note) - strlen(s_ice40_boot_note),
                 "; image %s at 0x%lx", intact == 1 ? "intact" : intact == 0 ? "differs: rewritten" : "unknown",
                 (unsigned long)ice40_flash_last_mismatch());
        if (intact == 0) {
            printf("[psram-selftest] the iCE40's flash image is damaged: writing gateware image 0 from the W25Q...\n");
            if (ice40_reflash_image(0) == 0) {
                sleep_min_ms(5);
                signal_engine_refresh_version();   /* re-ping the iCE40 + refresh cached version */
                psram_boot_selftest();   /* re-test after the reflash */
            } else {
                printf("[psram-selftest] gateware load failed, run flash-ice40 on the console\n");
            }
        } else {
            printf("[psram-selftest] still failing after a reload, the flash image is %s: not rewritten\n",
                   intact > 0 ? "intact" : "unknown (no gateware slot)");
        }
    }

    signal_engine_gateware_update();
}

/* A firmware update (flash-self, DFU, OTA) leaves the gateware the iCE40 boots from alone, so the
   pod keeps its old gateware and new gateware features stay missing until something reprograms
   it. Bring it in line with the gateware this firmware was built with, keeping the image kind
   that is running. Only from a slot holding exactly that gateware (blob_store.h), and only when
   the versions differ, so once per update. Runs at boot and after a gateware blob is installed.
   A new board's config flash is blank: the iCE40 never configured (CDONE low; boot holds it in
   reset) and answers v0. Load image 0 into it. Its blobs usually arrive after the firmware
   (flash-self installs them once the firmware boots), so the gw0 install brings it up without a
   reboot. */
SE_COLD void signal_engine_gateware_update(void) {
    /* Not configured at boot: first just reload it from its flash (no write). After an ESD hit or
       a recovery reset its image is usually fine; only a flash that does not configure it (a new
       board's blank flash, a damaged image) is written below. */
    if (!ice40_is_configured() && ice40_reload() == 0 && ice40_is_configured()) {
        sleep_min_ms(5);
        signal_engine_refresh_version();
        psram_boot_selftest();
        snprintf(s_ice40_boot_note, sizeof(s_ice40_boot_note), "not configured at boot, reload ok");
        LOG_W("[fpga] the iCE40 was not configured: reloaded from its flash, gateware v%u\n",
              (unsigned)signal_engine_fpga_version());
    }
    const int configured = ice40_is_configured();
    uint8_t running = signal_engine_fpga_version();
    uint8_t embedded = ice40_embedded_gw_version();
    int kind = signal_engine_image_kind();
    if (kind < 0) kind = 0;
    /* Offset 0 (what the iCE40 powers up with) always holds the loop image from 4.0.6 on: compare
       its record with slot gw0, whatever kind runs (boot_policy_gateware_plan). */
    blob_id_t boot = BLOB_GW0;
    if (module_external_sdo_bias()) {
        signal_engine_quiesce_psram_masters();
        boot = sdo_select(BLOB_GW0, true);
        if (boot == BLOB_SLOT_COUNT) {
            LOG_W("[fpga] R194 boot image unavailable, check v76 blobs\n");
            return;
        }
    }
    const blob_info_t *g0 = blob_store_info(boot);
    gw_ident_match_t ident = gw_ident_match(ice40_ident(), blob_state(BLOB_GW0) == BLOB_STATE_OK,
                                            (uint16_t)boot, g0->len, g0->sha256);
    gw_plan_t plan = boot_policy_gateware_plan(running, embedded, kind, configured, ident);
    /* A same-version deep/emu blob may just have arrived after gw0. */
    if (module_external_sdo_bias() && kind != 0) plan.load = kind;
    if (plan.boot == GW_ACT_COMPARE) {
        /* No record yet: read-compare once, record when equal. The compare reconfigures the iCE40
           from offset 0, so plan.load brings back a deep or emulation image. */
        const int same = ice40_image_matches_slot(0);
        sleep_min_ms(5);
        signal_engine_refresh_version();
        if (same == 1) {
            if (!ice40_is_configured())
                log_self_recovery("fpga", "failed");   /* an intact image: not rewritten */
            else
                LOG_I("[fpga] the iCE40 boots gateware v%u, image 0 from slot gw0: recorded\n",
                      (unsigned)signal_engine_fpga_version());
            if (!configured && ice40_is_configured()) psram_boot_selftest();
            plan.boot = GW_ACT_NONE;
        } else if (same < 0) {
            LOG_W("[fpga] could not compare the iCE40's boot image with slot gw0: left as it is\n");
            plan.boot = GW_ACT_NONE;
        } else {
            plan.boot = GW_ACT_WRITE;
        }
    }
    if (plan.boot == GW_ACT_WRITE) {
        if (blob_state(BLOB_GW0) != BLOB_STATE_OK) {
            if (!configured)
                LOG_W("[fpga] the iCE40 is not configured (blank config flash?) and slot gw0 does not "
                      "hold its gateware (%s): install the gateware blobs\n", blob_state_str(blob_state(BLOB_GW0)));
            else
                LOG_W("[fpga] slot gw0 does not hold this firmware's gateware v%u (%s): install the "
                      "gateware blobs\n", (unsigned)embedded, blob_state_str(blob_state(BLOB_GW0)));
            return;
        }
        if (!configured)
            LOG_W("[fpga] the iCE40 is not configured (blank config flash?): loading gateware image 0...\n");
        else
            LOG_I("[fpga] the iCE40's boot image is not slot gw0 (gateware v%u, this firmware is built "
                  "for v%u): writing image 0...\n", (unsigned)running, (unsigned)embedded);
        if (ice40_reflash_image(0) == 0) {
            sleep_min_ms(5);
            signal_engine_refresh_version();
            psram_boot_selftest();
            LOG_I("[fpga] now gateware v%u\n", (unsigned)signal_engine_fpga_version());
        } else {
            LOG_E("[fpga] gateware update failed, run flash-ice40 on the console\n");
            return;
        }
    }
    if (plan.load >= 0) {
        blob_id_t slot = (blob_id_t)ice40_image_slot(plan.load);
        if (blob_state(slot) != BLOB_STATE_OK) {
            LOG_W("[fpga] image %d: slot %s does not hold this firmware's gateware v%u (%s): install "
                  "the gateware blobs\n", plan.load, blob_name(slot), (unsigned)embedded,
                  blob_state_str(blob_state(slot)));
            return;
        }
        LOG_I("[fpga] loading image %d from slot %s (no flash write)\n", plan.load, blob_name(slot));
        const int rc = fpga_warmboot_ex((uint8_t)plan.load, true, NULL);
        LOG_I("[fpga] image %d: %s, gateware v%u\n", plan.load, rc == 0 ? "loaded" : "load failed",
              (unsigned)signal_engine_fpga_version());
    }
}

SE_COLD void psram_boot_selftest(void) {
    printf("[psram-selftest] === PSRAM datapath self-test ===\n");
    /* Test 1 needs the STM32 to own the bus (psram_test does raw psram_write/read).
       At idle the bus is released to the iCE40, so acquire around it. */
    psram_bus_acquire();
    int t1 = psram_test();
    psram_bus_release();
    if (t1 != 0) {
        printf("[psram-selftest] 1) STM32<->PSRAM        : FAIL — STM32 can't reach PSRAM "
               "(OCTOSPI/PE4/U7). Stop.\n");
        s_psram_selftest_rc = PSRAM_ST_STM32_FAIL;
        return;
    }
    printf("[psram-selftest] 1) STM32<->PSRAM        : PASS\n");
    int bad = -1;
    /* At boot its lines are info; run again later (psram-selftest), the lines below report it. */
    if (signal_engine_capture_selftest_at(log_boot_level(), 16, &bad) == 0) {
        printf("[psram-selftest] 2) iCE40->PSRAM write   : PASS\n"
               "[psram-selftest] === PASS: full PSRAM capture datapath OK ===\n");
        s_psram_selftest_rc = PSRAM_ST_OK;
        return;
    }
    printf("[psram-selftest] 2) iCE40->PSRAM write   : FAIL\n");
    /* A static low CE would starve PSRAM refresh. Report the failed ramp
       and let the normal bounded FPGA reload/retry path handle it. */
    s_psram_selftest_rc = PSRAM_ST_ICE40_WRITE_FAIL;
}

/* ---- Quad DAC8554, analog v3r2 (dac_quad.h) ------------------------------------------------- */

static int     s_quad_ch = DAC_QUAD_NONE;   /* the channel streams and held levels go to */
static uint8_t s_quad_live;                 /* voltage channels possibly off their park level */
static bool    s_quad_done;                 /* a client's dac_stop came after the last write */
static void quad_live(int ch) { s_quad_live |= (uint8_t)(1u << ch); s_quad_done = false; }
/* The +-12 V output's level, for the ADC low range (dac_quad.h): the last code written to C, and
   whether it still holds it (false from power-up until the boot park, and after a stream on C). */
static uint16_t s_quad_c_code;
static bool     s_quad_c_known;

static bool adc_low(void) { return adc_range_get() == ADC_RANGE_LOW; }

bool dac_quad_c_level(uint16_t *code) {
    if (code) *code = s_quad_c_code;
    return s_quad_c_known;
}

/* DAC_CTRL (0x38, gateware >= DAC_CTRL_MIN_GW): [flags][ctrl][code(2)].  flags bit0 = ctrl is the
   control byte of every later DAC start, bit1 = send {ctrl, code} once.  -2 = older gateware. */
static int fpga_dac_ctrl(uint8_t flags, uint8_t ctrl, uint16_t code) {
    if (!gw_caps()->dac_ctrl) return -2;
    uint8_t fr[DAC_QUAD_FRAME_LEN];
    dac_quad_ctrl_frame(flags, ctrl, code, fr);
    return spi_cmd_write(fr[0], fr + 1, DAC_QUAD_FRAME_LEN - 1u);
}

/* Called before every DAC start: on v3r2 send the stream's control byte again.  The register
   resets with the iCE40 (an image swap, a reload), and a start with 0x00 moves no output. */
static int quad_stream_ctrl(void) {
    if (!dac_quad_present()) return 0;
    /* The ADC low range: no stream on the +-12 V output (dac_quad.h). */
    const char *why = dac_quad_low_check_stream(adc_low(), s_quad_ch);
    if (why) { LOG_I("[sig] %s\n", why); return -4; }
    if (s_quad_ch == DAC_QUAD_C) s_quad_c_known = false;
    if (s_quad_ch >= DAC_QUAD_A && s_quad_ch <= DAC_QUAD_C) quad_live(s_quad_ch);
    const int rc = fpga_dac_ctrl(0x01u, dac_quad_ctrl(s_quad_ch), 0u);
    if (rc == -2)
        LOG_W("[sig] WARNING: gateware v%u has no DAC_CTRL (v%u+): the DAC8554 outputs will not move\n",
              s_fpga_version, (unsigned)DAC_CTRL_MIN_GW);
    else if (rc != 0) return rc;   /* the stream would play on the channel set before */
    return 0;
}

/* Called before every DAC start: the stream control byte (quad_stream_ctrl) and, on gateware
   >= DAC_SCLK_SWITCH_MIN_GW, the SCLK mode in s_dac_sclk24 (DAC_CTRL flags bit2, the mode in bit3),
   which the gateware takes at this start.  Older gateware has one fixed SCLK. */
SE_COLD static int dac_start_prep(void) {
    s_dac_cut = false;
    int rc = quad_stream_ctrl();
    if (rc != 0) return rc;
    if (s_fpga_version >= DAC_SCLK_SWITCH_MIN_GW)
        rc = fpga_dac_ctrl(s_dac_sclk24 ? 0x0Cu : 0x04u, 0u, 0u);   /* the divider is computed for this mode */
    return rc;
}

/* What a frame that went out to channel ch leaves: the +-12 V output's level, the live mask. */
static void quad_note(int ch, uint16_t code) {
    if (ch == DAC_QUAD_C) { s_quad_c_code = code; s_quad_c_known = true; }
    if (ch >= DAC_QUAD_A && ch <= DAC_QUAD_C) {
        if (code == dac_quad_park_code(ch)) s_quad_live &= (uint8_t)~(1u << ch);
        else                                quad_live(ch);
    }
}

int dac_quad_write(int ch, uint16_t code) {
    if (module_is_off()) return SE_ERR_MODULE_OFF;
    if (!dac_quad_present() || ch < DAC_QUAD_A || ch > DAC_QUAD_D) return -1;
    const char *why = dac_quad_low_check_hold(adc_low(), ch, code);   /* the ADC low range */
    if (why) { LOG_I("[sig] %s\n", why); return -4; }
    uint8_t st = 0;
    const bool idle = fpga_status_read(&st) == 0 && !(st & STATUS_DAC_RUN);   /* unreadable: take the longer wait */
    int rc = fpga_dac_ctrl(0x02u, dac_quad_ctrl(ch), code);
    if (rc != 0) {                /* the frame may have landed anyway: the level is unknown */
        if (ch == DAC_QUAD_C) s_quad_c_known = false;
        if (ch <= DAC_QUAD_C) quad_live(ch);
        return rc;
    }
    /* The frame waits for the next sample slot of a running stream (at most 65536 clk48 plus a
       frame, 1.4 ms) or goes out at once when the DAC is idle (about 1.2 us).  Another DAC_CTRL
       frame before then would replace it, so wait it out. */
    if (idle) busy_wait_us(5);
    else      sleep_min_ms(2);
    quad_note(ch, code);
    return 0;
}

int dac_quad_hold_ready(bool idle_known) {
    if (!dac_quad_present() || !gw_caps()->dac_ctrl) return 1;
    if (module_is_off() || module_dac_pinout_mismatch()) return 2;
    uint8_t st = 0;
    if (!idle_known && (fpga_status_read(&st) != 0 || (st & STATUS_DAC_RUN))) return 3;
    return 0;
}

SE_COLD void dac_quad_hold_note(int ch, uint16_t code) {
    dac_timed = false;
    quad_note(ch, code);
}

bool dac_quad_outputs_in_use(void) { return dac_quad_present() && s_quad_live != 0 && !s_quad_done; }
void dac_quad_outputs_done(void) { s_quad_done = true; }

void dac_quad_stream_note(int ch) {
    dac_timed = false;
    if (ch == DAC_QUAD_C) s_quad_c_known = false;
    if (ch >= DAC_QUAD_A && ch <= DAC_QUAD_C) quad_live(ch);
}

int dac_stim_plan(double *rate, uint16_t *div_wire, uint8_t *sclk) {
    const int r = dac_quad_hold_ready(false);
    if (r) return r == 3 ? -3 : -r;
    if (s_dac_cut) return -3;   /* the sequence's image load stopped a waveform the user left playing */
    const dac_rate_plan_t p = dac_replay_plan_ex(DAC_CLK_HZ, (float)*rate, false, s_fpga_version, dac_fast_io());
    *rate = (double)DAC_CLK_HZ / (double)dac_sample_clocks_mode(p.divider, false, s_fpga_version, p.sclk24);
    *div_wire = dac_divider_wire(p.divider, s_fpga_version);
    *sclk = s_fpga_version >= DAC_SCLK_SWITCH_MIN_GW ? (p.sclk24 ? 0x0Cu : 0x04u) : 0u;
    return 0;
}

int dac_stim_load(const uint16_t *codes, unsigned n) {
    return fpga_load_wave((const uint8_t *)codes, (size_t)n * 2u);
}

/* dac_set_constant16 on v3r2: one frame on the selected channel instead of a looped 1-sample
   stream, so the DAC engine stays free.  A stream plays to that same channel: stop it first. */
static int dac_quad_hold(uint16_t code) {
    s_dac_cut = false;
    if (dac_quiesce(false) != 0) return -1;
    dac_timed = false;
    if (s_quad_ch == DAC_QUAD_NONE) {
        LOG_D("[sig] DAC level 0x%04x not applied: no output selected (analog path off)\n", code);
        return 0;
    }
    int rc = dac_quad_write(s_quad_ch, code);
    LOG_D("[sig] DAC channel %s held at 0x%04x (%u)\n", dac_quad_name(s_quad_ch), code, code);
    return rc;
}

int dac_quad_current_out(uint16_t code) {
    if (!dac_quad_present()) return -1;
    if (s_quad_ch == DAC_QUAD_D) {           /* a 4-20 mA waveform plays there: stop it */
        if (dac_quiesce(false) != 0) return -1;
        dac_timed = false;
    }
    return dac_quad_write(DAC_QUAD_D, code);
}

int dac_quad_route(analog_path_t path) {
    if (!dac_quad_present()) return 0;
    dac_quad_plan_t p = dac_quad_plan(path, s_quad_ch, s_quad_live);
    if (!p.touch) return 0;
    if (p.stop && dac_stop() != 0) return -1;   /* it would keep playing, on the new channel */
    int rc = 0;
    for (int ch = DAC_QUAD_A; ch <= DAC_QUAD_C; ch++)
        if (p.park & (1u << ch)) rc |= dac_quad_write(ch, dac_quad_park_code(ch));
    s_quad_ch = p.ch;
    return rc;
}

int dac_quad_channel(void) { return s_quad_ch; }

void dac_quad_boot(void) {
    if (!dac_quad_present()) return;
    /* No DAC to park and no +-14 V to switch on: module_power_on does both (a gateware install or
       a recovery can get here while the module is off). */
    if (module_is_off()) return;
    if (!gw_caps()->dac_ctrl) {
        LOG_W("[sig] WARNING: analog v3r2 needs gateware v%u+ (DAC_CTRL); v%u cannot drive the DAC8554\n",
              (unsigned)DAC_CTRL_MIN_GW, s_fpga_version);
        return;
    }
    /* Power-up left every channel at code 0 (-12 V on the +-12 V output), and a reload of the
       iCE40 says nothing about them: park all three. */
    s_quad_ch   = DAC_QUAD_NONE;
    s_quad_live = DAC_QUAD_VOLTAGE_MASK;
    if (dac_quad_route(ANALOG_PATH_OFF) != 0) {
        LOG_W("[sig] WARNING: DAC8554 park failed; +-14 V left %s\n", ana14_is_on() ? "on" : "off");
        return;
    }
    LOG_I("[sig] DAC8554: voltage outputs parked (A 0x%04x, B 0x%04x, C 0x%04x)\n",
          dac_quad_park_code(DAC_QUAD_A), dac_quad_park_code(DAC_QUAD_B), dac_quad_park_code(DAC_QUAD_C));
    /* The +-14 V supply of the +-12 V and cal2 stages (U58 P4) is off from power-up, which holds
       the +-12 V output near 0 V whatever channel C does.  Only now that C sits at its 0 V code
       is it switched on; the TPS65131 soft-starts in about 1 ms, so give it 5 ms.  It stays on. */
    if (!ana14_is_on()) {
        if (ana14_set(true) != 0) { LOG_W("[sig] WARNING: +-14 V enable (U58 P4) failed\n"); return; }
        sleep_min_ms(5);
        LOG_I("[sig] +-14 V on\n");
    }
}

int dac_set_constant16(uint16_t code, uint32_t divider) {
    if (dac_quad_present()) return dac_quad_hold(code);
    if (divider < DAC_MIN_DIVIDER) divider = DAC_MIN_DIVIDER;
    if (divider > 65535) divider = 65535;
    /* One 16-bit sample, little-endian byte pair, the layout load/replay use. */
    uint8_t one16[2] = { (uint8_t)(code & 0xFFu), (uint8_t)(code >> 8) };
    if (fpga_load_wave(one16, 2) != 0) return -1;
    s_dac_sclk24 = dac_fast_io();   /* a held level: no rate to meet, 16 MHz unless the board is fast */
    if (fpga_start_dac(1, divider) != 0) return -1;
    dac_timed = false;
    LOG_D("[sig] DAC held at 0x%04x (%u), divider=%lu\n", code, code, (unsigned long)divider);
    return 0;
}

int adc_probe_one(uint8_t *out_value) {
    if (!out_value) return -1;

    /* MCP33131D 16-bit: read a short burst through the FPGA→PSRAM path and log the
       16-bit samples. */
    uint16_t s16[16] = {0};
    if (adc_capture_psram(s16, 16, 0.0f) != 0) {
        LOG_E("[sig] ERROR: ADC probe (PSRAM) failed\n");
        return -1;
    }
    *out_value = (uint8_t)(s16[15] >> 8);   /* high byte, for the 8-bit return */
    printf("[sig] ADC probe samples (16-bit): ");
    for (int i = 0; i < 16; i++) printf("%u%s", s16[i], i == 15 ? "\n" : ",");
    return 0;
}

/* The LA I/O bank (its voltage, 5 V I/O, pin 21 and the clamps' settle) is la_io.c. */

/* ---- Initialisation ------------------------------------------------------ */

/* BOOT ORDER / shared-bus handshake: the iCE40 auto-configures at power-up by
   reading its config flash over the SHARED OCTOSPI bus (~100-300 ms).  main()
   must NOT let psram_init() drive that bus until the iCE40 is done, or they
   collide and the iCE40 comes up unable to write captures to PSRAM.  The SPI1
   link to the iCE40 is a SEPARATE bus, so we WAIT here by pinging over SPI1 until
   the gateware answers (== configured, running, bus_own pad-gating active) —
   holding off the shared bus for free.  ~60 * 50 ms = up to ~3 s (only if slow;
   a ready iCE40 answers on attempt 1).  main() calls psram_init() only after
   signal_engine_init() returns. */
#define INIT_PING_ATTEMPTS  60

SE_COLD void signal_engine_init(void) {
    GPIO_InitTypeDef gp = {0};

    /* GPIO clocks for SPI1 (PA5/PA6/PB5), CS (PB10), BUSY (PG1). */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* LA I/O-bank voltage mux (PG3 select, PG4 status): configure the pins and
       start in the "unset" state so LA-bank ops require an explicit voltage. */
    la_vccio_init();
    /* Select SPI1's KERNEL clock (the one that generates SCK).  Only the APB
       register clock was enabled before, and every other peripheral sets its
       source but SPI1 didn't.  SPI1SEL defaults to PLL1Q, but nothing guarantees
       the PLL1Q *output* is enabled (SystemClock_Config sets PLLQ=2 but the
       output-enable is separate), so an unclocked SPI1 emits no SCK and the
       iCE40 oversampling slave returns 0x00.  Enable PLL1Q (=250 MHz, matches
       the /256 -> ~1 MHz SCK) and point SPI1 at it explicitly. */
    __HAL_RCC_PLL1_CLKOUT_ENABLE(RCC_PLL1_DIVQ);
    {
        RCC_PeriphCLKInitTypeDef pclk = {0};
        pclk.PeriphClockSelection = RCC_PERIPHCLK_SPI1;
        pclk.Spi1ClockSelection   = RCC_SPI1CLKSOURCE_PLL1Q;
        clk_sel(&pclk);
    }
    __HAL_RCC_SPI1_CLK_ENABLE();

    /* SCK/MISO/MOSI as SPI1 alternate function.  VERY_HIGH slew so SCK/MOSI edges
       stay clean as the SPI clock is raised (the FPGA slave samples those edges). */
    gp.Mode = GPIO_MODE_AF_PP;
    gp.Pull = GPIO_NOPULL;
    gp.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gp.Alternate = ICE_SPI_AF;
    gp.Pin = ICE_SPI_SCK_PIN;   HAL_GPIO_Init(ICE_SPI_SCK_PORT, &gp);
    gp.Pin = ICE_SPI_MISO_PIN;  HAL_GPIO_Init(ICE_SPI_MISO_PORT, &gp);
    gp.Pin = ICE_SPI_MOSI_PIN;  HAL_GPIO_Init(ICE_SPI_MOSI_PORT, &gp);

    /* CS as GPIO output, deasserted (high) during init. */
    HAL_GPIO_WritePin(ICE_SPI_CS_PORT, ICE_SPI_CS_PIN, GPIO_PIN_SET);
    gp.Mode = GPIO_MODE_OUTPUT_PP;
    gp.Pull = GPIO_NOPULL;
    gp.Alternate = 0;
    gp.Pin = ICE_SPI_CS_PIN;    HAL_GPIO_Init(ICE_SPI_CS_PORT, &gp);
    /* PF15 (/ICE_STM32_OTHER2, the hard-timing apply pulse, gateware v70) driven low from boot */
    (void)fpga_strobe_init();

    /* BUSY: input with rising-edge EXTI configured but the NVIC line left
       DISABLED at idle.  BUSY is not a guaranteed-stable level when idle (the
       FPGA drives it), so an always-armed edge IRQ would storm the CPU.  We
       arm the NVIC only for the duration of an async capture. */
    gp.Mode = GPIO_MODE_IT_RISING;
    gp.Pull = GPIO_PULLUP;
    gp.Pin = ICE_BUSY_PIN;      HAL_GPIO_Init(ICE_BUSY_PORT, &gp);
    HAL_NVIC_SetPriority(ICE_BUSY_EXTI_IRQn,
                         configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_DisableIRQ(ICE_BUSY_EXTI_IRQn);

    /* SPI1 master, mode 0 (CPOL=0/CPHA=0), 8-bit, MSB-first, software NSS,
       ~1.95 MHz (kernel /128) — the iCE40 24 MHz control-clock's reliable max. */
    hspi_ice.Instance = ICE_SPI;
    hspi_ice.Init.Mode = SPI_MODE_MASTER;
    hspi_ice.Init.Direction = SPI_DIRECTION_2LINES;
    hspi_ice.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi_ice.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi_ice.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi_ice.Init.NSS = SPI_NSS_SOFT;
    hspi_ice.Init.BaudRatePrescaler = SPI_ICE_PRESCALER;
    hspi_ice.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi_ice.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi_ice.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi_ice.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi_ice.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    if (HAL_SPI_Init(&hspi_ice) != HAL_OK) {
        LOG_E("[sig] ERROR: SPI1 init failed\n");
        return;
    }

    LOG_I("[sig] SPI1 ~%lu Hz  SCK=PA5 MOSI=PB5 MISO=PA6 CS=PB10  BUSY=PG1\n",
          (unsigned long)SPI_CLOCK_HZ);

#if ICE_SPI_USE_DMA
    /* GPDMA for the big capture read-backs / waveform loads.  SPI1 DMA completes
       through the SPI EOT interrupt (the GPDMA channel IRQ only arms it), so the
       SPI1 NVIC line must be enabled and routed to HAL_SPI_IRQHandler too. */
    s_ice_dma_ok = false;
    if (dma_wait_channel_init(&hdma_ice_rx, GPDMA1_Channel0, GPDMA1_REQUEST_SPI1_RX,
                              DMA_PERIPH_TO_MEMORY, GPDMA1_Channel0_IRQn) == 0 &&
        dma_wait_channel_init(&hdma_ice_tx, GPDMA1_Channel1, GPDMA1_REQUEST_SPI1_TX,
                              DMA_MEMORY_TO_PERIPH, GPDMA1_Channel1_IRQn) == 0 &&
        dma_wait_setup(&s_ice_waiter, ICE_SPI)) {
        __HAL_LINKDMA(&hspi_ice, hdmarx, hdma_ice_rx);
        __HAL_LINKDMA(&hspi_ice, hdmatx, hdma_ice_tx);
        HAL_NVIC_SetPriority(SPI1_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
        HAL_NVIC_EnableIRQ(SPI1_IRQn);
        s_ice_dma_ok = true;
        LOG_I("[sig] SPI1 DMA enabled (GPDMA1 ch0=rx ch1=tx)\n");
    } else {
        LOG_W("[sig] SPI1 DMA init failed — using blocking block transfers\n");
    }
#endif

    /* Probe the FPGA — does NOT halt on failure; DAC/ADC commands will fail
       later if the link is down, but the console/Ethernet paths still come up. */
    if (fpga_ping(INIT_PING_ATTEMPTS, &s_fpga_version) != 0) {
        LOG_W("[sig] continuing without FPGA — DAC/ADC commands will fail.\n");
        LOG_W("[sig] try 'spi-ping' on the console once you fix wiring.\n");
    } else {
        s_fpga_features = signal_engine_fpga_features();   /* which warmboot image booted */
        LOG_I("[sig] FPGA gateware v%u (v2/PSRAM capture path), features 0x%02x\n",
              s_fpga_version, s_fpga_features);
        signal_engine_fabric_to_idle();
    }
}

/* An MCU reset (crash, watchdog, OTA, flash-self, `reboot`) does not reset the iCE40: it keeps
   whatever the previous session left running (a DAC waveform or the control loop, an armed
   UART/SWD/I2C engine, LA pins driven high or low), while this fresh firmware's state (pin
   table, engine flags, heavy gate) says everything is idle.  Put the fabric in that state.
   Each is an idempotent opcode; nothing here touches PSRAM. */
SE_COLD void signal_engine_fabric_to_idle(void) {
    /* An MCU reset switches the module on again (its enable has a pull-up) but leaves the FPGA as
       it was. A newly configured parked image also needs an explicit release. */
    if (gw_caps()->module_lines_low) module_on_gateware_reconfigured();
    int bad = 0;
    bad |= spi_cmd_write_retry(CMD_STOP_DAC, NULL, 0);          /* also leaves loop + PSRAM-replay mode */
    if (gw_caps()->capture_opcode_only) {
        uint8_t zero[10] = {0};                    /* CAPTURE with both counts 0 = abort */
        bad |= spi_cmd_write_retry(CMD_CAPTURE, zero, sizeof(zero));
    }
    if (fpga_set_trigger(0u, 0u) == -1) bad = -1;   /* -2: this gateware has none */
    bad |= spi_cmd_write_retry(CMD_UART_DISABLE, NULL, 0);
    if (s_fpga_version >= 48u) {                   /* UART2_CONFIG (v48+) with enable 0 */
        uint8_t off[6] = { 0, 0, 2, 0, 0, 0 };
        bad |= spi_cmd_write_retry(CMD_UART2_CONFIG, off, sizeof(off));
    }
    bad |= spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    /* The emulation image's sensor blocks (other images ignore the opcodes; gateware <= v53 takes
       I2C_DISABLE without the target byte, and a byte too many is harmless): every target off, the
       SPI target off, no emulated pin driver. */
    for (uint8_t t = 0; t < FPGA_EMU_I2C_TARGETS; t++) bad |= spi_cmd_write_retry(CMD_I2C_DISABLE, &t, 1);
    if (gw_caps()->emulation) {
        uint8_t spit_off[7] = { 0 };
        bad |= spi_cmd_write_retry(CMD_SPIT_CONFIG, spit_off, sizeof(spit_off));
        uint8_t no_pins[7] = { 0 };
        bad |= spi_cmd_write_retry(CMD_EMU_PINMAP, no_pins, sizeof(no_pins));
    }
    for (uint8_t idx = 0; idx < 14u; idx++) {      /* every LA channel back to high-Z */
        uint8_t args[2] = { idx, 2u };
        bad |= spi_cmd_write_retry(CMD_GPIO_SET, args, sizeof(args));
    }
    s_cotrig_pending = s_cotrig_in_capture = false;
    if (bad) LOG_E("[sig] ERROR: the FPGA was not set idle: outputs from before the reset may still be driven\n");
    else     LOG_D("[sig] fabric set idle (DAC, capture, engines, LA pins)\n");
}

/* ---- Poll (main loop) ---------------------------------------------------- */

/* Runs on the hw worker task, the only task that drives SPI1 to the iCE40 (the net task
   reads cached state only, see cloud_caps_hw.c). */
bool signal_engine_dac_on(void) { return s_dac_on; }

static bool s_expiry_lost;   /* the stop at the end of a duration did not land */

void signal_engine_poll(void) {
    /* DAC duration expiry (RP-side timer, same as old impl). */
    if (dac_timed && time_reached(dac_stop_at)) {
        if (dac_stop_lost || s_expiry_lost) g_dac_stop_retries++;
        if (dac_stop_lost) (void)dac_stop();
        else if (fpga_stop_dac() != 0) {   /* until it lands */
            dac_stop_at = make_timeout_time_ms(DAC_STOP_RETRY_MS);
            s_expiry_lost = true;
        }
        else {
            dac_timed = false;
            s_expiry_lost = false;
            LOG_D("[sig] DAC stopped (duration expired)\n");
        }
    }
}

/* ---- DAC waveform generators --------------------------------------------- */

static void log_dac_start(const char *shape, float freq, uint8_t amplitude,
                          uint8_t offset, uint32_t duration_ms, uint32_t n_samples,
                          uint32_t divider) {
    /* Report the TRUE update rate (HFOSC/(divider+K)) and the frequency actually
       played (rate/period), so the log reflects what the DAC emits, not the naive
       HFOSC/divider that overstates it. */
    float eff_rate = dac_effective_rate_hz(divider);
    float actual_freq = (n_samples > 0) ? eff_rate / (float)n_samples : 0.0f;
    /* Integer units — newlib-nano printf has no %f. Waveform freq can be sub-Hz,
       so milli-Hz; the sample rate is always large, so integer S/s. */
    LOG_D("[sig] DAC %s  freq=%lu mHz (actual ~%lu mHz)  amp=%u  offset=%u  %s "
          "(%lu samples/period, divider=%lu, fs=%lu S/s)\n",
          shape, (unsigned long)lroundf(freq * 1000.0f),
          (unsigned long)lroundf(actual_freq * 1000.0f), amplitude, offset,
          duration_ms > 0 ? "timed" : "continuous",
          (unsigned long)n_samples, (unsigned long)divider,
          (unsigned long)lroundf(eff_rate));
}

SE_COLD static int dac_generate_common(const char *shape,
                               void (*fill)(uint32_t, uint8_t, uint8_t),
                               float freq, uint8_t amplitude, uint8_t offset,
                               uint32_t duration_ms, float sample_rate_hz) {
    if (freq <= 0.0f || amplitude == 0) {
        /* Integer milli-Hz — newlib-nano printf has no %f. Signed: freq is <= 0
           here (that's why it's invalid). */
        LOG_W("[sig] ERROR: %s invalid params (freq=%ld mHz amp=%u)\n",
              shape, (long)lroundf(freq * 1000.0f), amplitude);
        return -1;
    }
    uint32_t period  = 0;
    uint32_t divider = compute_divider_and_period(freq, sample_rate_hz, &period);
    if (divider == 0 || period == 0) return -1;

    fill(period, amplitude, offset);
    log_dac_samples(period);

    if (fpga_load_wave((const uint8_t *)sample_buf16, period * 2u) != 0) return -1;
    if (fpga_start_dac(period, divider) != 0) return -1;

    log_dac_start(shape, freq, amplitude, offset, duration_ms, period, divider);

    if (duration_ms > 0) {
        dac_stop_at = make_timeout_time_ms(duration_ms);
        dac_timed   = true;
    } else {
        dac_timed   = false;
    }
    return 0;
}

int dac_generate_sine(float freq, uint8_t amplitude, uint8_t offset,
                      uint32_t duration_ms, float sample_rate_hz) {
    return dac_generate_common("sine", fill_sine, freq, amplitude, offset,
                               duration_ms, sample_rate_hz);
}

int dac_generate_square(float freq, uint8_t amplitude, uint8_t offset,
                        uint32_t duration_ms, float sample_rate_hz) {
    return dac_generate_common("square", fill_square, freq, amplitude, offset,
                               duration_ms, sample_rate_hz);
}

int dac_generate_sawtooth(float freq, uint8_t amplitude, uint8_t offset,
                          uint32_t duration_ms, float sample_rate_hz) {
    return dac_generate_common("sawtooth", fill_sawtooth, freq, amplitude, offset,
                               duration_ms, sample_rate_hz);
}

int dac_generate16(int bipolar, wave16_shape_t shape, float freq, double amp, double mid,
                   uint32_t duration_ms, float sample_rate_hz) {
    if (freq <= 0.0f || !(fabs(amp) >= 0.5)) {
        LOG_W("[sig] ERROR: generate16 invalid params (freq=%ld mHz amp=%ld)\n",
              (long)lroundf(freq * 1000.0f), (long)lround(amp));
        return -1;
    }
    uint32_t period  = 0;
    uint32_t divider = compute_divider_and_period(freq, sample_rate_hz, &period);
    if (divider == 0 || period == 0) return -1;

    /* The table goes straight into the 16-bit buffer: no 8-bit step on the way. */
    wave16_fill_mapped(bipolar, shape, period, amp, mid, sample_buf16);
    if (fpga_load_wave((const uint8_t *)sample_buf16, period * 2u) != 0) return -1;
    if (fpga_start_dac(period, divider) != 0) return -1;
    s_gen_on = true;
#if defined(BENCHPOD_EMI_TEST)
    s_gen_period  = period;
    s_gen_divider = divider;
#endif

    float eff_rate = dac_effective_rate_hz(divider);
    LOG_D("[sig] DAC %s 16-bit  freq=%lu mHz  amp=%ld  mid=%ld codes  %s "
          "(%lu samples/period, divider=%lu, fs=%lu S/s)\n",
          shape == WAVE16_SQUARE ? "square" : shape == WAVE16_SAWTOOTH ? "sawtooth" : "sine",
          (unsigned long)lroundf(freq * 1000.0f), (long)lround(amp), (long)lround(mid),
          duration_ms > 0 ? "timed" : "continuous",
          (unsigned long)period, (unsigned long)divider, (unsigned long)lroundf(eff_rate));

    if (duration_ms > 0) {
        dac_stop_at = make_timeout_time_ms(duration_ms);
        dac_timed   = true;
    } else {
        dac_timed   = false;
    }
    return 0;
}

int dac_generate_arbitrary_rate(const uint8_t *data, size_t len, bool loop,
                                float sample_rate_hz) {
    if (!data || len == 0 || len > SIGNAL_BUF_SIZE) {
        LOG_W("[sig] ERROR: arbitrary invalid params (len=%u)\n", (unsigned)len);
        return -1;
    }
    /* loop=true is the normal mode for the FPGA sequencer; loop=false would
       require a one-shot variant which we don't expose yet.  For now, run
       continuously and rely on duration / dac_stop. */
    (void)loop;

    uint32_t divider = dac_replay_divider(sample_rate_hz, false);
    /* Integer S/s — newlib-nano printf has no %f (the old %.3f MS/s printed nothing). */
    LOG_D("[sig] DAC arbitrary  len=%u  loop=%s  %lu S/s (divider=%lu)\n",
          (unsigned)len, loop ? "yes" : "no",
          (unsigned long)s_dac_replay_rate_hz, (unsigned long)divider);

    if (fpga_load_wave(data, len)        != 0) return -1;
    /* DAC8551: `data` is 16-bit samples as byte pairs, so the sequencer period is
       len/2 samples. */
    uint32_t period = (uint32_t)(len / 2u);
    if (fpga_start_dac(period, divider)  != 0) return -1;
    dac_timed = false;
    return 0;
}

/* ---- deep-DAC PSRAM region bookkeeping (top-anchored, >=v18) ----------------
 * s_dac_ps_base is the byte base of the staged waveform (TOP - total_bytes on v18,
 * or 0 = legacy overlay on older gateware).  s_dac_ps_active marks the region as
 * OCCUPIED (a replay is armed/looping), which shrinks the concurrent LA/ADC caps so a
 * capture cannot overrun into the waveform.  Occupancy is only asserted on >=v18 (older
 * gateware has no arbiter, so capture and replay never run together anyway). */
static uint32_t s_dac_ps_base   = FPGA_PSRAM_DAC_TOP;   /* = TOP => zero-length region */
static bool     s_dac_ps_active = false;

/* Runtime PSRAM capture region bases for dynamic tri-capture zone allocation
 * (SET_CAPTURE_BASES 0x32, gateware >= v22).  Default to the legacy fixed map so an
 * un-set capture behaves exactly as before.  LA stays at 0 under flexible packing; only
 * the ADC base actually moves (see psram_alloc.c / docs/tri-capture-unified-psram.md). */
static uint32_t s_la_cap_base  = FPGA_PSRAM_LA_BASE;
static uint32_t s_adc_cap_base = FPGA_PSRAM_ADC_BASE;
static bool     s_cap_bases_sent = true;   /* false: the last SET_CAPTURE_BASES failed, the fabric's are not known */

/* Latch the runtime capture bases into the iCE40 (0x32) and mirror them for read-back.
 * Send BEFORE arming CAPTURE.  No-op (keeps the fixed map) on gateware < v22. */
int fpga_set_capture_bases(uint32_t la_base, uint32_t adc_base) {
    if (gw_caps()->capture_bases) {
        uint8_t p[6] = { (uint8_t)la_base, (uint8_t)(la_base >> 8), (uint8_t)(la_base >> 16),
                         (uint8_t)adc_base, (uint8_t)(adc_base >> 8), (uint8_t)(adc_base >> 16) };
        s_cap_bases_sent = spi_cmd_write(CMD_SET_CAPTURE_BASES, p, sizeof(p)) == 0;
        if (!s_cap_bases_sent) return -1;
    }
    s_la_cap_base  = la_base;
    s_adc_cap_base = adc_base;
    return 0;
}
uint32_t signal_engine_adc_cap_base(void) { return s_adc_cap_base; }
uint32_t signal_engine_la_cap_base(void)  { return s_la_cap_base; }

/* Before an ADC capture that plans no regions of its own (`capture`, `measure`, a sequence's ADC read):
   the base the last capture_dual left can be right below the end of the PSRAM (change capture puts the
   ADC there) or below a waveform of a deep replay.  Move it when `samples` do not fit. */
static int adc_cap_base_fit(size_t samples) {
    const uint32_t ceil = FPGA_PSRAM_TOTAL - signal_engine_dac_resident_bytes();
    uint32_t base;
    if (!psram_adc_base_fit(s_adc_cap_base, (uint32_t)samples * 2u, ceil, FPGA_PSRAM_ADC_BASE, &base)) return -1;
    if (base == s_adc_cap_base && s_cap_bases_sent) return 0;
    return fpga_set_capture_bases(s_la_cap_base, base);
}

static bool s_cap_never_finished;   /* the last capture passed its time limit */
static uint32_t s_caps_finished;    /* captures that did finish, the self-test's aside */
static bool s_cap_never_ends;   /* an injected fault holds this capture (fault_inject.h) */

/* An injected FI_PSRAM_FLIP: one wrong bit in the middle of a capture read-back. */
static void readback_fault(uint8_t *buf, uint32_t len) {
    if (len && fi_hit(FI_PSRAM_FLIP)) buf[len / 2u] ^= 0x10u;
}

/* Every capture's start goes through here. */
static void capture_regions_dirty(uint32_t adc_n, uint32_t la_n) {
    cap_crc_arm(adc_n != 0u, la_n != 0u);
    s_cap_corrupted = false;
    /* The self-test's ramp does not use the ADC, so it works with a dead one. */
    s_cap_never_ends = adc_n && !s_in_selftest && fi_hit(FI_ADC_FAIL);
    /* `once`: every capture, until the iCE40 is reloaded. For a time: only while that lasts. */
    if (fi_hit(FI_CAP_STUCK) && !fi_on(FI_CAP_STUCK)) fi_latch(FI_CAP_STUCK, true);
    if (adc_n && !s_in_selftest && fi_pattern()) (void)signal_engine_capture_test_mode(1);
    psram_regions_dirty(s_adc_cap_base, adc_n * 2u, "another capture");
    psram_regions_dirty(s_la_cap_base,  la_n  * 2u, "another capture");
}

/* Re-sync every FIRMWARE MIRROR of a gateware register to the values the fabric actually holds
 * after a RECONFIGURATION (image swap, console flash-ice40, boot/OTA reflash).  Call it from the
 * one place every reconfiguration goes through, ice40_reflash_image().
 *
 * Why this exists (2026-07-30).  Reconfiguring the iCE40 resets its registers to their power-on
 * values, but the firmware's mirrors survived — so firmware and fabric silently disagreed about
 * where a capture lives.  `capture_dual` calls fpga_set_capture_bases() with a PACKED base (ADC
 * right after LA, ~0x4000); the fabric resets that register to 0x400000.  Afterwards the STM32
 * stamped its no-write sentinel at the packed base and read back from the packed base, while the
 * iCE40 dutifully wrote at 0x400000 — the sentinel survived, and the sentinel check reports
 * exactly one thing: "iCE40 did NOT write the capture to PSRAM".  That surfaced as
 * `psram: "inoperable (iCE40 write)"` and an image swap refusing with "reboot the pod".
 *
 * So the recurring "PSRAM wedge after an image swap" was NEVER a wedge: the bus, the writer and
 * the chip were all healthy the whole time (STM32-side pattern + full 8 MB address tests pass
 * while "wedged"). It was a firmware/fabric state desync, which is why only a REBOOT cleared it
 * — that is what reset the mirror. It looked non-deterministic because it needed a capture_dual
 * (the only verb that moves the base) before the swap; a plain `capture` never triggered it. */
void signal_engine_on_gateware_reconfigured(void) {
    s_cap_never_finished = false;
    fi_latch(FI_CAP_STUCK, false);
    adc_idle_reconfigured();
    s_la_cap_base  = FPGA_PSRAM_LA_BASE;    /* fabric: adc_cap_base <= 24'h400000 on reset */
    s_adc_cap_base = FPGA_PSRAM_ADC_BASE;
    s_cap_bases_sent = true;
    /* A reconfiguration also destroys any deep-DAC replay, so its top-of-PSRAM reservation is
     * stale — leaving it claimed would shrink the next capture's budget for no reason. */
    s_dac_ps_active = false;
    s_dac_ps_base   = FPGA_PSRAM_DAC_TOP;
    /* The new fabric drives the module's lines.  With the module off they go low again here, before
       anything else (the self-test after an image load, the DAC park) runs. */
    module_on_gateware_reconfigured();
}

/* Bytes a resident deep-DAC replay currently occupies (top-anchored), else 0 — the
 * capacity term the tri-capture allocator must reserve for the DAC. */
uint32_t signal_engine_dac_resident_bytes(void) {
    return s_dac_ps_active ? (FPGA_PSRAM_TOTAL - s_dac_ps_base) : 0u;
}

/* Set the free-running ADC's rate (ADC_RATE, gateware v79; older gateware has no way to do it without
   a capture and keeps the last capture's rate). Only while no capture runs. */
static int adc_rate_set(uint32_t divider) {
    if (!gw_caps()->adc_rate) return 0;
    const uint8_t a[2] = { (uint8_t)divider, (uint8_t)(divider >> 8) };
    return spi_cmd_write(CMD_ADC_RATE, a, sizeof(a));
}

void adc_idle_poll(void) {
    if (!gw_caps()->adc_rate) return;
#if defined(BENCHPOD_EMI_TEST)
    if (s_adc_idle_off) return;
#endif
    const uint32_t want = adc_idle_want(s_adc_idle.div, adc_loop_want(), HAL_GetTick(), s_adc_idle.used_ms);
    if (want) (void)adc_rate_set(want);
}

#if defined(BENCHPOD_EMI_TEST)
void adc_idle_enable(bool on) {
    s_adc_idle_off = !on;
    if (!on) (void)adc_rate_set(adc_min_divider());   /* as from reset */
}
bool adc_idle_enabled(void) { return !s_adc_idle_off; }
#endif

/* Before the loop reads the ADC: the rate it needs, from its first tick. No capture runs here (the
   loop commands hold the heavy gate). */
SE_COLD static int adc_rate_for_loop(uint8_t src, uint16_t tick_div) {
    uint32_t d = adc_loop_div(true, src == 0u, tick_div, adc_min_divider());
#if defined(BENCHPOD_EMI_TEST)
    if (s_adc_idle_off) d = adc_min_divider();
#endif
    return d && d != s_adc_idle.div ? adc_rate_set(d) : 0;
}

/* Stop a running loop (or any DAC run) before a new loop's input, map and curve are written: the
   gateware takes those at once, so the old curve ran on the new input for a moment. */
int dac_control_loop_begin(void) {
    if (!gw_caps()->dac_control_loop) return -2;
    if (!signal_engine_has_control_loop()) return -3;
    return dac_quiesce(false) != 0 ? -1 : 0;
}

/* CLOSED-LOOP DAC (gateware >= v23): load the curve into the DAC BRAM (LOAD_WAVE, 16-bit
   LE — indexed in-fabric by adc>>5), then arm the loop.  See dac_loop.v / docs. */
SE_COLD int dac_control_loop_start(const uint8_t *curve, size_t curve_len,
                           uint16_t k_q15, uint16_t vmin, uint16_t vmax, uint16_t tick_div) {
    if (!gw_caps()->dac_control_loop) return -2;
    /* The running IMAGE must actually carry the loop engine — the deep-replay image reports
       the same gateware version but ties the loop off, so arming there would "succeed" and
       drive nothing.  Gated here (not just in the command handler) so every caller — cloud
       command, console, SDK — gets the same refusal. */
    if (!signal_engine_has_control_loop()) return -3;
    /* Re-arming a running loop must disarm it first: dac_loop realigns its byte pops only on
       disarm, and a re-arm without a new curve skips fpga_load_wave's stop. */
    if (dac_quiesce(false) != 0) return -1;
    if (curve && curve_len) { if (fpga_load_wave(curve, curve_len) != 0) return -1; }
    uint8_t args[8] = {
        (uint8_t)k_q15,    (uint8_t)(k_q15    >> 8),
        (uint8_t)vmin,     (uint8_t)(vmin     >> 8),
        (uint8_t)vmax,     (uint8_t)(vmax     >> 8),
        (uint8_t)tick_div, (uint8_t)(tick_div >> 8),
    };
    s_dac_sclk24 = dac_fast_io();   /* the loop has no rate request: 16 MHz unless the board is fast */
    int qrc = dac_start_prep();
    if (qrc == 0) qrc = adc_rate_for_loop(s_adc_idle.loop_src, tick_div);
    s_dac_on = true;
    if (qrc == 0) qrc = spi_cmd_write(CMD_START_DAC_LOOP, args, sizeof(args));
    if (qrc != 0) return dac_start_failed(qrc);
    dac_timed = false;
    return 0;
}

uint16_t fpga_dac_loop_probe(void) {
    uint8_t b[2] = { 0, 0 };
    spi_cmd_read(CMD_DAC_PROBE, NULL, 0, b, 2);
    return (uint16_t)(b[0] | (b[1] << 8));
}

/* LOOP INPUT SOURCE (gateware >= v29): pick the ADC (closed loop), a fixed host value or the
   internal sweep.  Same image gate as arming — on the deep-replay image the loop registers
   drive nothing, so a "source set" there would be a lie the caller could not detect. */
int dac_loop_set_source(uint8_t src, uint16_t in_fixed, uint16_t sweep_step) {
    if (!gw_caps()->dac_loop_source) return -2;
    if (!signal_engine_has_control_loop()) return -3;
    uint8_t args[5] = {
        (uint8_t)(src & 0x03u),
        (uint8_t)in_fixed,   (uint8_t)(in_fixed   >> 8),
        (uint8_t)sweep_step, (uint8_t)(sweep_step >> 8),
    };
    if (s_adc_idle.loop && adc_rate_for_loop(args[0], s_adc_idle.loop_tick) != 0) return -1;   /* a running loop */
    if (spi_cmd_write(CMD_DAC_LOOP_SRC, args, sizeof(args)) != 0) return -1;
    return 0;
}

/* LOOP INPUT MAP (gateware >= v30): the affine map from the raw input count onto the curve
   index, plus the over-range trip.  Same image gate as arming, for the same reason — the
   deep-replay image has no loop for the map to apply to.  The registers are derived from the
   bench description in dac_loop_params.c (which is where cal_data.h lives), so callers send
   engineering units and never carry a copy of this board's ADC calibration. */
SE_COLD int dac_loop_set_inmap(uint16_t in_zero, int16_t in_gain, uint16_t in_trip,
                       bool map_en, bool trip_en) {
    if (!gw_caps()->dac_loop_inmap) return -2;
    if (!signal_engine_has_control_loop()) return -3;
    uint16_t g = (uint16_t)in_gain;
    uint8_t args[7] = {
        (uint8_t)in_zero, (uint8_t)(in_zero >> 8),
        (uint8_t)g,       (uint8_t)(g >> 8),
        (uint8_t)in_trip, (uint8_t)(in_trip >> 8),
        (uint8_t)((map_en ? 0x01u : 0u) | (trip_en ? 0x02u : 0u)),
    };
    if (spi_cmd_write(CMD_DAC_LOOP_INMAP, args, sizeof(args)) != 0) return -1;
    return 0;
}

/* Has the control loop LATCHED its over-range trip?  STATUS bit 6 (gateware >= v30): the
   loop parks its output at vmin and stays there until disarmed, so a caller that does not
   read this sees a loop that is "running" and holding a rail for no visible reason. */
bool fpga_dac_loop_tripped(void) {
    if (!gw_caps()->dac_loop_inmap) return false;
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) return false;
    return (st & STATUS_LOOP_TRIPPED) != 0u;
}

/* The input the loop's last tick used (DAC_LOOP_IN_PROBE).  Pre-v29 gateware has no such
   opcode (it would answer with whatever the default state leaves on MISO), so don't ask. */
uint16_t fpga_dac_loop_input(void) {
    if (!gw_caps()->dac_loop_source) return 0;
    uint8_t b[2] = { 0, 0 };
    spi_cmd_read(CMD_DAC_LOOP_IN_PROBE, NULL, 0, b, 2);
    return (uint16_t)(b[0] | (b[1] << 8));
}

/* Does the RUNNING image carry the closed-loop engine?  See signal_engine.h: the loop and
   deep-replay images share a GATEWARE_VERSION, so only the FEATURES byte distinguishes them.
   A pre-v22 gateware has no FPGA_FEATURES opcode and no loop engine either, so the cached
   0 it falls back to is the right answer. */
bool signal_engine_has_control_loop(void) {
    return (signal_engine_fpga_features() & FPGA_FEATURE_CONTROL_LOOP) != 0;
}

/* Which runtime image runs: 0 loop, 1 deep replay, 2 sensor emulation, -1 unknown (the iCE40 does
   not answer, or gateware older than FPGA_FEATURES).  Reads FPGA_FEATURES live. */
int signal_engine_image_kind(void) {
    if (s_fpga_version == 0) return -1;
    uint8_t f = signal_engine_fpga_features();
    if (f & FPGA_FEATURE_EMULATION)    return 2;
    if (f & FPGA_FEATURE_DEEP_REPLAY)  return 1;
    if (f & FPGA_FEATURE_CONTROL_LOOP) return 0;
    return gw_caps()->capture_bases ? -1 : 0;
}

const char *signal_engine_image_name(int kind) {
    switch (kind) {
    case 0:  return "loop";
    case 1:  return "deep";
    case 2:  return "emulation";
    default: return "unknown";
    }
}

/* Which optional block the running warmboot image carries (FPGA_FEATURES 0x18). The _cached
   form never touches SPI1 and is safe on any task; signal_engine_fpga_features() below reads
   live on the hw worker and returns this cache elsewhere. */
uint8_t signal_engine_fpga_features_cached(void) { return s_fpga_features; }

uint8_t signal_engine_fpga_features(void) {
    /* SPI1 belongs to the hw worker (it toggles the iCE40 chip select mid-transfer, no lock).
       Any other task (the net task builds the cloud capabilities frame) gets the cache, which
       the worker refreshes at boot, in signal_engine_refresh_version() and after every image
       swap or recovery. */
    if (!hw_worker_is_current()) return s_fpga_features;
    if (gw_caps()->capture_bases) {   /* >=v22 has the opcode */
        uint8_t f = 0;
        if (spi_cmd_read(CMD_FPGA_FEATURES, NULL, 0, &f, 1) == 0) { s_fpga_features = f; return f; }
    }
    return s_fpga_features;
}

/* Gateware-derived feature flags — the SINGLE place these are computed.  Both the cloud
   `capabilities` announce (cloud_client.c) and the `status` reply's caps[] (command_handler.c)
   call this, so a direct LAN/serial client and a cloud client see the same feature set.
   See signal_engine_caps_t for why that used to be two divergent lists. */
void signal_engine_caps(signal_engine_caps_t *out) {
    if (!out) return;
    /* The image bits from a live FPGA_FEATURES read: this is what the pod announces. */
    const gw_caps_t g = gw_caps_for(signal_engine_fpga_version(), signal_engine_fpga_features());

    /* >=v23 carries per-image FEATURE bits (an image swap trades closed-loop for deep-replay),
       so advertise from the RUNNING image; older gateware is version-gated only. */
    out->deep_replay  = g.dac_control_loop ? g.img_deep_replay : g.dac_deep_replay;
    out->control_loop = g.dac_control_loop && g.img_control_loop;
    /* Hardware co-triggered DAC start (>=v27): the iCE40 fires the DAC on the capture's t0, so
       DAC sample 0 is phase-locked to the capture instead of free-running. */
    out->cotrig = g.dac_cotrig;
    /* loop_sources / loop_input_map are gated on the GATEWARE GENERATION, not the running
       image: both images are built from the same tree, so >=v29 / >=v30 means this pod has
       them — and a flag that survives an image swap must not blink off for the seconds between
       the swap and the pod's re-announce.  Whether the loop RUNS stays gated on control_loop. */
    out->loop_sources    = g.dac_loop_source;
    out->loop_input_map  = g.dac_loop_inmap;
    out->gpio_read       = g.gpio_get;
    out->capture_trigger = g.capture_trigger;
    out->emulation       = g.emulation && (g.img_emulation || blob_store_present(BLOB_GW2));
    out->spi_master      = g.spi_master;
    out->uart_frame      = g.uart_frame;
}

/* Switch the running gateware IMAGE (0 = closed-loop, 1 = deep-DAC-replay, 2 = emulation).
   SB_WARMBOOT cannot reconfigure at runtime on this board (its config-SPI pins are the shared
   PSRAM bus). Up to 4.0.5 a switch rewrote offset 0 of the config flash and CRESET the iCE40
   (27 sector erases, ~2.4 s); from 4.0.6 it loads the image from its slot in SPI slave mode
   (ice40_load_image, ~80 ms, no write) and keeps the flash write as the fallback. */
/* Bring the gateware's PSRAM masters to a safe, IDLE boundary BEFORE an image swap grabs the
   shared bus.  ice40_reflash_image() acquires the bus (psram_reset_to_spi -> psram_bus_acquire,
   PG0/bus_own high) and RESETS the PSRAM to re-enter QPI.  The gw v26/v28 reset-gating keeps the
   deep reader+arbiter clean across that yank ONLY IF they are already idle — top_v2.v states the
   invariant plainly: "The STM only takes the bus while these masters are idle ... never mid-burst".
   heavy_begin() blocks a concurrent CAPTURE, but a fire-and-forget DAC replay / closed loop is NOT
   tracked by the heavy gate, so under load (mid-suite, post-replay) a reader can be mid-burst when
   the swap arrives.  That violates the invariant and wedges the arbiter/PSRAM until a power cycle —
   the recurring "swap wedges in either direction under load".  Stopping the DAC and draining to
   idle here closes the window in FIRMWARE, independent of which image is running or switched to.
   Shared by the image swap, the console flash-ice40 reflash, and OTA commit (all grab the bus at
   runtime and can race a live master); declared in signal_engine.h. */
void signal_engine_quiesce_psram_masters(void) {
    /* 1. Halt the deep-replay reader AND the closed loop (STOP_DAC drops dac_psram_run / the DAC
          engine; also releases the resident top-of-PSRAM deep-DAC reservation). */
    uint8_t st0 = 0;
    const bool ran = fpga_status_read(&st0) == 0 && (st0 & STATUS_DAC_RUN);
    const bool cut = s_dac_cut;   /* one sequence loads several images: the first load's stop stays known */
    dac_stop();
    s_dac_cut = cut || ran;

    /* 2. Wait for the gateware to report no DAC running and no capture busy, and for the writer to
          have drained (BUSY high = idle) — i.e. every PSRAM master back in its CS-high S_IDLE state,
          the safe boundary the reset-gating assumes.  Bounded: a burst is ~1 us and a looping reader
          quiesces within a few sample periods of STOP_DAC, so a few ms is ample; if a genuinely stuck
          FPGA never idles we fall through to the reflash, which hard-resets it anyway. */
    uint32_t t0 = HAL_GetTick();
    for (;;) {
        uint8_t st = 0;
        bool idle = (fpga_status_read(&st) == 0) &&
                    !(st & (STATUS_DAC_RUN | STATUS_CAP_BUSY)) &&
                    busy_read();
        if (idle) break;
        if (HAL_GetTick() - t0 > 25u) {
            LOG_W("[sig] image swap: masters not idle after 25 ms (st=0x%02x), reflashing anyway\n", st);
            break;
        }
        sleep_ms(1);
    }
}

/* The running image from a LIVE FPGA_FEATURES read: -1 when the iCE40 does not answer it (the
   cached value could predate a reconfigure, so it never proves anything here). */
static int fpga_warmboot_load(uint8_t image);
/* The image the last switch loaded (RAM: a restart starts on loop, offset 0). */
static int s_wanted_image = 0;
static int running_image_live(void) {
    if (s_fpga_version == 0 || !gw_caps()->capture_bases) return -1;
    uint8_t f = 0;
    if (spi_cmd_read(CMD_FPGA_FEATURES, NULL, 0, &f, 1) != 0) return -1;
    s_fpga_features = f;
    return signal_engine_image_kind();
}

int fpga_warmboot(uint8_t image) { return fpga_warmboot_ex(image, false, NULL); }

SE_COLD int fpga_warmboot_ex(uint8_t image, bool force, bool *skipped) {
    if (skipped) *skipped = false;
    if (image >= ICE40_IMAGE_COUNT) return -1;
    /* Already on it: no erase, no reload, nothing the running gateware does is interrupted. */
    const uint8_t embedded = ice40_embedded_gw_version();
    if (!force && ice40_switch_plan((int)image, running_image_live(), ice40_is_configured() != 0,
                                    signal_engine_psram_operable(),
                                    embedded == 0 || s_fpga_version == embedded, false) == ICE40_SW_SKIP) {
        ice40_switch_note_skip();
        s_wanted_image = image;
        if (skipped) *skipped = true;
        LOG_D("[sig] image %u already runs: not reloaded\n", image);
        return 0;
    }
    if (!blob_store_present((blob_id_t)ice40_image_slot(image))) return -2;
    ice40_switch_note_switch();
    const uint64_t t0 = time_us_64();
    int rc = fpga_warmboot_load(image);
    ice40_switch_note_time_ms((uint32_t)((time_us_64() - t0) / 1000u));
    if (rc != 0) ice40_switch_note_failed();
    return rc;
}

int signal_engine_wanted_image(void) { return s_wanted_image; }

/* After a reload from the config flash (recovery: hw_worker), the iCE40 runs the loop image that
   offset 0 holds. Load the image the pod was switched to again (from its slot, no write). */
void signal_engine_restore_wanted_image(void) {
    if (s_wanted_image <= 0) return;
    int kind = running_image_live();
    if (kind == s_wanted_image) return;
    LOG_W("[sig] the iCE40 was reloaded: loading image %d again\n", s_wanted_image);
    if (fpga_warmboot((uint8_t)s_wanted_image) == 0) cloud_client_request_caps_resend();
}

/* Put the loop image back after a failed switch, so the pod keeps working: from its slot
   (no write) or, failing that, written to the config flash. */
static void recover_to_loop(void) {
    if (ice40_load_image(0) == 0) ice40_switch_note_slave(true);
    else { ice40_switch_note_slave(false); (void)ice40_reflash_image(0); }
    s_wanted_image = 0;
    sleep_min_ms(5);
    if (fpga_ping(INIT_PING_ATTEMPTS, &s_fpga_version) != 0) s_fpga_version = 0;
    adc_idle_reconfigured();
    s_fpga_features = signal_engine_fpga_features();
}

static int fpga_warmboot_load(uint8_t image) {
    /* Quiesce the running gateware so the swap takes the bus at a safe (masters-idle) boundary —
       this is what makes the swap robust under load instead of wedging the PSRAM (see the helper). */
    signal_engine_quiesce_psram_masters();
    /* SPI slave load straight from the slot: no erase, no write (ice40_flash.h). Retried once.
       Failing that, the old way: write the image to offset 0 of the config flash and let the iCE40
       boot it (27 sector erases), also retried once. The next restart puts the loop image back at
       offset 0 (signal_engine_gateware_update). */
    int rc = -1;
    for (int i = 0; i < 2 && rc != 0; i++) {
        rc = ice40_load_image((int)image);
        ice40_switch_note_slave(rc == 0);
        if (rc != 0) LOG_W("[sig] image %u: slave load failed (%d)%s\n", image, rc, i ? "" : ", retrying");
    }
    if (rc != 0) {
        LOG_W("[sig] image %u: writing it to the config flash instead\n", image);
        if (ice40_reflash_image((int)image) != 0) {
            /* A failed reflash leaves the iCE40 held in reset with no whole image in its config
               flash.  Retry once; failing that, put the loop image back so the pod keeps working. */
            LOG_E("[sig] image switch: reflash failed, retrying\n");
            if (ice40_reflash_image((int)image) != 0) {
                LOG_E("[sig] image switch: retry failed, restoring image 0\n");
                recover_to_loop();
                return -3;
            }
        }
    }
    sleep_min_ms(5);
    fpga_ping(INIT_PING_ATTEMPTS, &s_fpga_version);
    adc_idle_reconfigured();
    s_fpga_features = signal_engine_fpga_features();

    /* ★ fix 3: VERIFY the iCE40->PSRAM write path actually came up on the swapped-to image (a
       16-sample capture selftest: the STM32 pre-writes a sentinel, the iCE40 must overwrite it).
       With the gw v26 deep-master reset-gating this should always pass.  If it fails, recover
       the bench to the LOOP image and report it, so the pod is left usable.
       History: the "wedge that compounds across swaps until a power cycle" seen in July was NOT
       a hardware latch. A CRESET resets the fabric's ADC capture base while the firmware's
       mirror of it kept the packed base from capture_dual, so this selftest checked the wrong
       PSRAM address and its sentinel "survived". Fixed by the mirror re-sync in
       ice40_reflash_image (signal_engine/command_handler_on_gateware_reconfigured); a
       sentinel-survives failure is a stale-mirror bug first, silicon last. */
    int bad = -1;
    /* debug: the swap reports the outcome itself, below */
    if (signal_engine_capture_selftest_at(BP_LOG_DEBUG, 16, &bad) == 0) {
        LOG_I("[sig] image %u: gateware v%u, features 0x%02x (PSRAM write OK)\n",
              image, s_fpga_version, s_fpga_features);
        s_wanted_image = image;
        return 0;
    }
    LOG_W("[sig] image %u: iCE40->PSRAM write wedged after swap\n", image);
    if (image != 0) {
        LOG_W("[sig] recovering the bench to the loop image (image 0)\n");
        recover_to_loop();
    }
    return -5;
}

void signal_engine_dac_psram_stage(uint32_t total_bytes) {
    s_dac_ps_base = (gw_caps()->concurrent_psram)
                        ? FPGA_DAC_BASE_FOR(total_bytes)   /* top-anchored */
                        : FPGA_PSRAM_ADC_BASE;             /* legacy: overlay ADC region (0) */
}
uint32_t signal_engine_dac_psram_base(void) { return s_dac_ps_base; }
void     signal_engine_dac_psram_release(void) { s_dac_ps_active = false; }

/* LA ceiling = whichever comes first: the ADC region (dual ADC+LA), the resident DAC
   base, or the top of memory.  Samples are 2 bytes each. */
uint32_t signal_engine_la_max_samples(bool adc_in_capture) {
    uint32_t ceil = adc_in_capture ? FPGA_PSRAM_ADC_BASE : FPGA_PSRAM_TOTAL;
    if (s_dac_ps_active && s_dac_ps_base < ceil) ceil = s_dac_ps_base;
    if (ceil <= FPGA_PSRAM_LA_BASE) return 0;
    return (ceil - FPGA_PSRAM_LA_BASE) / 2u;
}
/* ADC ceiling = resident DAC base (if any) else top of memory; ADC starts at ADC_BASE. */
uint32_t signal_engine_adc_max_samples(void) {
    uint32_t ceil = FPGA_PSRAM_TOTAL;
    if (s_dac_ps_active && s_dac_ps_base < ceil) ceil = s_dac_ps_base;
    if (ceil <= FPGA_PSRAM_ADC_BASE) return 0;
    return (ceil - FPGA_PSRAM_ADC_BASE) / 2u;
}

/* Deep replay: play `count` 16-bit samples ALREADY STAGED in PSRAM at the top-anchored
   base straight out the DAC8551, looping until dac_stop.  Unlike
   dac_generate_arbitrary_rate (which loads the 4 KB FPGA BRAM, <=2048 samples),
   the iCE40 streams from PSRAM so `count` can span the whole 8 MB region.  The
   caller must have staged the bytes into PSRAM and released the shared bus
   (psram_bus_release) before calling this — the iCE40 needs to own the bus to read.
   Requires gateware >= v17 (CMD_START_DAC_PSRAM). */
SE_COLD int dac_replay_psram(uint32_t count, float sample_rate_hz) {
    if (count == 0 || count > FPGA_DAC_REPLAY_MAX_SAMPLES) {
        LOG_W("[sig] ERROR: psram replay count=%lu out of range (max %lu)\n",
              (unsigned long)count, (unsigned long)FPGA_DAC_REPLAY_MAX_SAMPLES);
        return -1;
    }
    uint32_t divider = dac_replay_divider(sample_rate_hz, true);
    /* Integer S/s — newlib-nano printf has no %f (the old %.3f MS/s printed nothing). */
    LOG_D("[sig] DAC psram replay  count=%lu  %lu S/s (divider=%lu)\n",
          (unsigned long)count, (unsigned long)s_dac_replay_rate_hz, (unsigned long)divider);
    /* START_DAC_PSRAM on top of a running (or co-trigger staged) replay keeps the reader's
       address and FIFO from the old one, so stop first, always: DAC_RUN alone misses a staged
       co-trigger, whose reader is already streaming.  A staged co-trigger is staged again. */
    if (dac_quiesce(true) != 0) return -1;
    psram_bus_handover();   /* the reader needs the bus; no STM32 hold may be left open */
    if (fpga_start_dac_psram(signal_engine_dac_psram_base(), count, divider) != 0) return -1;
    /* Mark the top region occupied so a concurrent LA/ADC capture is capped below it
       (>=v18 only; older gateware serialises replay and capture). */
    s_dac_ps_active = (gw_caps()->concurrent_psram);
    s_dac_ps_playing = true;
    dac_timed = false;
    return 0;
}

/* Connected iCE40 gateware version (from CMD_VERSION at init).  Deep DAC replay
   needs >= 17; callers gate capability advertisement / clamps on this. */
uint8_t signal_engine_fpga_version(void) { return s_fpga_version; }

/* Live-read the gateware version over SPI and refresh the cached value, so `status`
   (and a re-sent capabilities frame) reflect a runtime `flash-ice40` instead of the
   boot-time snapshot.  Quiet (no [sig] diagnostics, unlike fpga_ping) — returns true
   iff the FPGA answered PING; on failure the cache is left untouched. */
bool signal_engine_refresh_version(void) {
    /* hw worker task only (console `status`, boot and image-swap paths), like every SPI1 use. */
    (void)spi_link_set_div(128u);   /* the gateware may have been replaced: /128 reaches any */
    uint8_t ping = 0;
    spi_cmd_read(CMD_PING, NULL, 0, &ping, 1);
    bool ok = (ping == PING_REPLY_MAGIC);
    if (ok) {
        uint8_t v = 0;
        if (spi_cmd_read(CMD_VERSION, NULL, 0, &v, 1) != 0) return false;   /* not version 0 */
        s_fpga_version = v;
        spi_link_for_version(v);
        s_fpga_features = signal_engine_fpga_features();   /* a reloaded gateware may carry another image */
    }
    return ok;
}

#if defined(BENCHPOD_EMI_TEST)
int dac_restart_generated(void) {
    if (!s_gen_period || dac_timed) return -1;
    if (dac_quiesce(false) != 0) return -1;
    const int rc = fpga_start_dac(s_gen_period, s_gen_divider);
    s_gen_on = rc == 0;
    return rc;
}

uint32_t dac_generated_rate_hz(void) {
    return s_gen_period ? (uint32_t)lroundf(dac_effective_rate_hz(s_gen_divider)) : 0u;
}
#endif

/* The W25Q sessions' quiesce (XIP image loads, the EMI build's run log). Of the DAC's sources only the deep
   replay (dac_psram_reader.v) masters the shared PSRAM bus; a waveform played from the BRAM table
   (dac8551_engine.v, psram_mode=0) and the quad DAC's held channels drive their own pins and keep
   running while the STM32 owns the bus. So the DAC is stopped only for a deep replay (the full
   signal_engine_quiesce_psram_masters); otherwise this waits, bounded like it, for no capture
   busy and the writer drained. true = it stopped the DAC. */
bool signal_engine_quiesce_psram_keep_dac(void) {
    if (!s_gen_on || s_dac_ps_active || s_dac_ps_playing) {
        signal_engine_quiesce_psram_masters();
        return true;
    }
    uint32_t t0 = HAL_GetTick();
    for (;;) {
        uint8_t st = 0;
        if (fpga_status_read(&st) == 0 && !(st & STATUS_CAP_BUSY) && busy_read()) break;
        if (HAL_GetTick() - t0 > 25u) {
            LOG_W("[sig] W25Q session: capture writer not idle after 25 ms (st=0x%02x)\n", st);
            break;
        }
        sleep_ms(1);
    }
    return false;
}

#if defined(BENCHPOD_EMI_TEST)
bool signal_engine_dac_run_bit(void) {
    uint8_t st = 0;
    return fpga_status_read(&st) == 0 && (st & STATUS_DAC_RUN);
}
#endif

int dac_stop(void) {
    s_dac_cut = false;
    const int rc = fpga_stop_dac();
    if (rc != 0) {
        /* It may still play.  Keep its PSRAM region reserved, and let signal_engine_poll stop it again
           until the FPGA takes it (a new DAC start replaces that). */
        if (spi_up()) { dac_timed = true; dac_stop_at = make_timeout_time_ms(DAC_STOP_RETRY_MS); }
        if (!dac_stop_lost) LOG_E("[sig] ERROR: the DAC stop did not reach the FPGA; trying again\n");
        dac_stop_lost = true;
        return rc;
    }
    dac_stop_lost = false;
    dac_timed = false;
    s_dac_ps_playing = false;
    /* Free the top-of-PSRAM deep-DAC region so a subsequent LA/ADC capture reclaims
       the full depth (no-op if no deep replay was resident). */
    signal_engine_dac_psram_release();
    LOG_D("[sig] DAC stopped\n");
    return 0;
}

int fpga_set_dac_stop_after_us(uint32_t us) {
    /* Only the >=v21 gateware decodes CMD_SET_DAC_STOP_AFTER; on older gateware it would be an
       unknown opcode, so skip it entirely (the feature is simply unavailable there).  On capable
       gateware ALWAYS send it — 0 disarms — so a stale threshold from a previous capture can't
       fire on this one.  cycles = us * 24 MHz clk; clamp to the 32-bit counter width. */
    if (!gw_caps()->dac_capture_stop) return 0;
    uint64_t cycles = (uint64_t)us * (FPGA_HFOSC_HZ / 1000000u);
    if (cycles > 0xFFFFFFFFu) cycles = 0xFFFFFFFFu;
    return fpga_set_dac_stop_after((uint32_t)cycles);
}

bool fpga_dac_arm_on_capture(void) {
    /* Only >=v27 decodes CMD_DAC_ARM_ON_CAPTURE; on older gateware it's an unknown opcode, so
       report "can't co-trigger" and let the caller fall back to a plain sequential start.  0 args:
       the iCE40 sets dac_pend and defers the NEXT DAC start opcode to the next capture arm. */
    if (!gw_caps()->dac_cotrig) return false;
    if (spi_cmd_write(CMD_DAC_ARM_ON_CAPTURE, NULL, 0) != 0) {
        (void)fpga_stop_dac();   /* it may be staged all the same: the start that follows must not wait for it */
        return false;
    }
    s_cotrig_pending = true;
    return true;
}

/* ---- ADC capture / measure into PSRAM -----------------------------------
   The iCE40 captures `samples` 16-bit samples at `sample_rate_hz` straight into
   the shared PSRAM; the MCU then reads them back over its own XSPI.  The iCE40
   owns the quad bus while it captures (PG0 released); the MCU takes it back only
   to read out the result.  Because the capture is autonomous there is no reason
   to spin-wait — adc_capture_psram_start()/_poll() let the caller keep an event
   loop (and lwIP) alive; adc_capture_psram() is the blocking convenience wrapper
   for the console/SCPI paths. */

/* Deadline for the in-flight PSRAM capture, armed by *_start(). */
static absolute_time_t psram_cap_deadline;
/* CAP_DONE deadline for a capture of `samples` at `divider` capture clocks each: its window plus
   3 s.  A fixed 5 s cut every capture longer than that short (32768 samples at 1 kS/s is ~33 s)
   and reported it failed while the fabric kept writing into PSRAM. */
static void cap_deadline_for(size_t samples, uint32_t divider) {
    uint64_t window_ms = ((uint64_t)samples * divider) / (adc_capture_hz() / 1000u);
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(window_ms + 3000u));
}

/* Fill sample_buf16[0..n-1] with one period of `waveform`, 16-bit: the 8-bit
   shape goes into the high byte for the DAC8551.  Returns 0, or -1 on an
   unknown shape name. */
static int fill_wave16(const char *waveform, uint32_t n, uint8_t amplitude,
                       uint8_t offset) {
    if      (strcmp(waveform, "sine")     == 0) fill_sine(n, amplitude, offset);
    else if (strcmp(waveform, "square")   == 0) fill_square(n, amplitude, offset);
    else if (strcmp(waveform, "sawtooth") == 0) fill_sawtooth(n, amplitude, offset);
    else return -1;
    return 0;
}

/* No-write sentinel: a distinctive 4-sample marker stamped into the capture
   region before every capture.  If it survives the read-back, the iCE40 wrote
   NOTHING (the STM32 is reading stale PSRAM) — a capture-datapath/timing fault,
   not the analog ADC.  Real ADC data never matches DEAD BEEF CAFE F00D, and the
   iCE40 overwrites addr 0 first when the path is healthy. See docs/adc-capture-cdc-review.md. */
static const uint16_t CAP_NOWRITE_SENTINEL[4] = { 0xDEAD, 0xBEEF, 0xCAFE, 0xF00D };

/* An ADC-only capture of `samples` at `divider`: the command and its arguments (b[0] the opcode), for
   spi_cmd_write or a timed sequence's frame. Gateware v40 and later take CMD_CAPTURE with the LA count 0,
   older ones START_CAPTURE (count16, divider16). Returns the length. */
static unsigned adc_cap_cmd(uint8_t b[11], size_t samples, uint32_t divider) {
    const uint16_t wire = cap_divider_wire(divider, s_fpga_version);
    const bool op = gw_caps()->capture_opcode_only;
    memset(b, 0, 11);
    b[0] = op ? CMD_CAPTURE : CMD_START_CAPTURE;
    b[1] = (uint8_t)samples; b[2] = (uint8_t)(samples >> 8);
    if (op) { b[3] = (uint8_t)(samples >> 16); b[4] = (uint8_t)wire; b[5] = (uint8_t)(wire >> 8); return 11u; }
    b[3] = (uint8_t)wire; b[4] = (uint8_t)(wire >> 8);
    return 5u;
}

/* Everything before the capture command: the regions named, the no-write sentinel stamped at the ADC
   region base (bus owned), the bus handed to the iCE40; after it, cotrig_consume and the deadline. */
static void adc_cap_arm(size_t samples) {
    capture_regions_dirty((uint32_t)samples, 0u);   /* named before the sentinel write lands */
    psram_bus_acquire();
    psram_write(s_adc_cap_base, (const uint8_t *)CAP_NOWRITE_SENTINEL, sizeof(CAP_NOWRITE_SENTINEL));
    psram_bus_release();
    psram_bus_handover();  /* hand the shared bus to the iCE40 (no hold may survive this) */
}

unsigned adc_seq_frame(uint8_t out[12]) {
    if (adc_module_off()) return 0;
    const unsigned n = adc_cap_cmd(out + 1, ADC_SEQ_SAMPLES, adc_divider_from_rate_hz(0.0f));
    out[0] = (uint8_t)n;
    return 1u + n;
}

int adc_seq_arm(void) {
    const uint32_t divider = adc_divider_from_rate_hz(0.0f);
    if (adc_cap_base_fit(ADC_SEQ_SAMPLES) != 0) return -1;
    if (adc_decim_off() != 0) return -1;   /* the run's own command stores every conversion */
    adc_cap_arm(ADC_SEQ_SAMPLES);
    cotrig_consume();   /* before the command here: nothing runs between them */
    adc_idle_unknown();   /* the run writes the command itself */
    cap_deadline_for(ADC_SEQ_SAMPLES, divider);
    return 0;
}

static uint32_t s_adc_cap_rate_hz;
uint32_t adc_capture_psram_rate_hz(void) { return s_adc_cap_rate_hz; }

SE_COLD int adc_capture_psram_start(size_t samples, float sample_rate_hz) {
    /* ADC capture streams to PSRAM, so it can be much deeper than SIGNAL_BUF_SIZE
       (the FPGA-waveform/DAC bound). The MCU read-back buffer (adc_buf16) caps it. */
    if (samples == 0 || samples > ADC_CAP_MAX_SAMPLES) return -1;
    if (adc_module_off()) return SE_ERR_MODULE_OFF;
    const uint32_t divider = adc_divider_reported(sample_rate_hz);
    uint32_t conv = divider;
    if (adc_cap_base_fit(samples) != 0) return -1;
    if (adc_decim_set(&conv) != 0) return -1;
    /* The v2 gateware streams the samples into PSRAM instead of its capture BRAM; the command arms only
       the ADC producer (LA off), the dual writer streams it to the ADC region (FPGA_PSRAM_ADC_BASE). */
    adc_cap_arm(samples);
    uint8_t b[11];
    const unsigned n = adc_cap_cmd(b, samples, conv);
    capture_regions_dirty((uint32_t)samples, 0u);
    if (spi_cmd_write(b[0], b + 1, n - 1u) != 0) return capture_arm_failed();
    cotrig_consume();
    cap_deadline_for(samples, divider);
    float actual = (float)adc_capture_hz() / (float)divider;
    s_adc_cap_rate_hz = (uint32_t)lroundf(actual);
    /* Integer S/s — newlib-nano printf has no %f (the old %.3f MS/s printed nothing). */
    LOG_D("[sig] PSRAM capture armed (%u samples, divider=%lu, %lu S/s)\n",
          (unsigned)samples, (unsigned long)divider, (unsigned long)lroundf(actual));
    return 0;
}

SE_COLD int measure_psram_start(const char *waveform, float freq, uint8_t amplitude,
                        uint8_t offset, size_t samples, float sample_rate_hz) {
    /* period = samples below, and the DAC waveform is 16-bit, so the load is
       samples*2 bytes — bounded by SIGNAL_MAX_SAMPLES (= SIGNAL_BUF_SIZE/2). */
    if (samples == 0 || samples > SIGNAL_MAX_SAMPLES || freq <= 0.0f)
        return -1;

    /* The v2 gateware ties the DAC period to the capture count for MEASURE, so
       one waveform period spans the capture window: period = samples.  Choose
       the sample clock so that single period plays at `freq` (or honour an
       explicit forced sample rate). */
    uint32_t period  = (uint32_t)samples;
    float    fs      = (sample_rate_hz > 0.0f) ? sample_rate_hz
                                               : freq * (float)period;
    /* MEASURE (gateware >= 13) takes SEPARATE dividers for the DAC and the ADC.
       The DAC now runs on DAC_CLK_HZ (48 MHz) and the ADC on FPGA_HFOSC_HZ (24 MHz),
       so to make BOTH step at the same REAL rate:
         DAC_CLK/(dac_div+K) == HFOSC/cap_div,  and DAC_CLK = 2*HFOSC
         => dac_div = 2*cap_div - K.
       The ADC then captures exactly one played waveform period with no drift.
       Keep cap_div >= 60 for the DAC/ADC measurement, so dac_div stays >= DAC_MIN_DIVIDER. */
    uint32_t cap_div = adc_divider_from_rate_hz(fs);
    if (cap_div < ADC_DEFAULT_DIV) cap_div = ADC_DEFAULT_DIV;
    uint32_t two_cap = 2u * cap_div;
    s_dac_sclk24 = dac_fast_io();   /* measure's rates (<= the ADC's 400 kS/s) are 16 MHz rates */
    uint32_t dac_k   = dac_overhead();
    uint32_t dac_div = (two_cap >= dac_k + DAC_MIN_DIVIDER)
                           ? (two_cap - dac_k) : DAC_MIN_DIVIDER;

    if (adc_module_off()) return SE_ERR_MODULE_OFF;
    if (fill_wave16(waveform, period, amplitude, offset) != 0) {
        LOG_W("[sig] ERROR: measure unknown waveform \"%s\"\n", waveform);
        return -1;
    }
    log_dac_samples(period);

    /* Load the 16-bit DAC8551 waveform (2 bytes/sample), then start DAC+ADC in
       the same FPGA cycle (START_MEASURE).  Hand the bus to the iCE40 first so
       it can stream the ADC samples into PSRAM. */
    if (fpga_load_wave((const uint8_t *)sample_buf16, period * 2u) != 0) return -1;
    if (adc_cap_base_fit(samples) != 0) return -1;
    psram_bus_handover();
    if (gw_caps()->capture_opcode_only) {
        /* v40: START_MEASURE is gone.  Stage the DAC start on the co-trigger, then arm an
           ADC-only capture: the DAC starts on the capture's t0, the cycle MEASURE used. */
        if (!fpga_dac_arm_on_capture() || fpga_start_dac(period, dac_div) != 0) {
            (void)dac_stop();
            return -1;
        }
        if (fpga_capture_cmd((uint32_t)samples, cap_div, 0u, 0u) != 0) return capture_arm_failed();
        cotrig_consume();
    } else if (fpga_start_measure((uint32_t)samples, dac_div, cap_div) != 0) {
        (void)dac_stop();   /* it may have started */
        psram_bus_park();   /* take the bus back without leaving a hold open */
        return -1;
    }
    cap_deadline_for(samples, cap_div);
    /* Both step at the ADC rate now (dac_div = 2*cap_div - K matches the DAC's real
       48 MHz rate to the ADC's 24 MHz rate), so report that one rate + the played
       frequency. */
    float actual = (float)FPGA_HFOSC_HZ / (float)cap_div;
    /* Integer units — newlib-nano printf has no %f (the old %f fields printed
       nothing). Rate is always large (integer S/s); the played fundamental can be
       sub-Hz (milli-Hz). */
    LOG_D("[sig] measure(v2): %s period=%lu samples=%u dac_div=%lu cap_div=%lu "
          "(fs=%lu S/s, f=%lu mHz)\n",
          waveform, (unsigned long)period, (unsigned)samples,
          (unsigned long)dac_div, (unsigned long)cap_div,
          (unsigned long)lroundf(actual),
          (unsigned long)lroundf(actual / (float)period * 1000.0f));
    return 0;
}

/* Read a PSRAM region back with a short settle + a couple of retries.  Right after
   a capture the shared-bus hand-off from the iCE40 can make the FIRST QPI read
   transaction error even though the bus is fine a moment later; a settle + retry
   (each re-acquiring the bus) recovers it without failing the whole capture. */
/* Whether the settle and the retries still do anything is not known (the hand-off race was
   never measured): count them, so `status` on the console says whether a read ever needs one. */
static uint32_t s_rd_retried, s_rd_failed;
static int s_rd_last_rc;
void signal_engine_psram_read_stats(uint32_t *retried, uint32_t *failed, int *last_rc) {
    *retried = s_rd_retried; *failed = s_rd_failed; *last_rc = s_rd_last_rc;
}
/* The settle before each attempt: a tick's sleep (the other tasks run), or with seq 20 us spun on the sequence clock
   (a timed sequence's adc_read: the sleep was 0.6 ms of an ADC monitor's 0.6 ms reaction, bench 2026-12-09). */
#define SEQ_ADC_READ_SETTLE_TICKS 1250u   /* 5 us at 250 MHz (CAP_DONE comes after the writer's drain; a read that
                                             races the hand-off is retried, 3 attempts) */
static void seq_spin(uint32_t ticks);
static int psram_read_settled(cap_crc_region_t region, uint8_t *buf, uint32_t len, bool seq) {
    const uint32_t addr = region == CAP_CRC_ADC ? s_adc_cap_base : s_la_cap_base;
    bool bad = false;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (seq) seq_spin(SEQ_ADC_READ_SETTLE_TICKS);
        else sleep_min_ms(1);
        psram_bus_acquire();
        int rc = psram_read(addr, buf, len);
        psram_bus_release();
        if (rc == 0) {
            readback_fault(buf, len);
            cap_crc_feed(region, 0u, buf, len);
            bad = cap_crc_bad(region, len);
            if (!bad) {
                if (attempt) s_rd_retried++;
                return 0;
            }
            rc = -100;   /* read, but not what the FPGA stored: a read-back error goes away when read again */
        }
        s_rd_last_rc = rc;
        if (s_rd_retried + s_rd_failed < 8u)
            LOG_W("[sig] PSRAM read-back attempt %d failed (rc %d), retrying\n", attempt + 1, rc);
    }
    s_rd_failed++;
    if (bad) s_cap_corrupted = true;
    return -1;
}

/* STATUS snapshots CAP_BUSY (cap_active or writer not idle) with
   CAP_DONE. The GPIO can instead show a trigger latch or another engine.
   A busy writer stays pending under the existing capture deadline. Never
   take the PSRAM bus merely because a spin count expired. */
static bool capture_drained(uint8_t st) {
    if (s_cap_never_ends || fi_latched(FI_CAP_STUCK) || fi_on(FI_CAP_STUCK)) return false;
    if ((st & (STATUS_CAP_BUSY | STATUS_CAP_DONE)) != STATUS_CAP_DONE) return false;
    if (gw_caps()->capture_crc) {
        /* Not without the checksums: the next poll asks again, until the capture's time limit. */
        uint8_t a[2], l[2];
        if (spi_cmd_read(CMD_CAPTURE_CRC_ADC, NULL, 0, a, 2) != 0 || spi_cmd_read(CMD_CAPTURE_CRC_LA, NULL, 0, l, 2) != 0)
            return false;
        cap_crc_set((uint16_t)(a[0] | (a[1] << 8)), (uint16_t)(l[0] | (l[1] << 8)));
    }
    if (!s_in_selftest) { s_cap_never_finished = false; s_caps_finished++; }
    return true;
}

/* The capture's time limit passed. The idle check looks into it (hw_worker.c). */
static bool capture_too_late(void) {
    if (!time_reached(psram_cap_deadline)) return false;
    if (!s_in_selftest) s_cap_never_finished = true;
    return true;
}
uint32_t signal_engine_captures_finished(void) { return s_caps_finished; }
bool signal_engine_take_capture_stuck(void) {
    const bool stuck = s_cap_never_finished;
    s_cap_never_finished = false;
    return stuck;
}

static int adc_poll(uint16_t *out16, size_t samples, bool seq) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) { (void)cap_overflowed(st, "capture"); return -1; }
    if (capture_drained(st)) {
        if (cap_overflowed(st, "ADC PSRAM capture")) return -1;
        /* Take the bus back and read the samples out of PSRAM (QPI, GPIO-CS,
           settle + retry), then hand it back so the iCE40 owns it again at idle. */
        int rc = psram_read_settled(CAP_CRC_ADC, (uint8_t *)out16, (uint32_t)(samples * 2u), seq);
        if (rc != 0) { LOG_E("[sig] PSRAM read-back failed\n"); return -1; }
        /* No-write detector: if the sentinel survived, the iCE40 never wrote. */
        if (samples >= 4 &&
            out16[0] == CAP_NOWRITE_SENTINEL[0] && out16[1] == CAP_NOWRITE_SENTINEL[1] &&
            out16[2] == CAP_NOWRITE_SENTINEL[2] && out16[3] == CAP_NOWRITE_SENTINEL[3]) {
            LOG_E("[sig] ERROR: the iCE40 did not write the capture to the PSRAM; run cap-selftest\n");
            return -1;
        }
        return 1;
    }
    if (capture_too_late()) {
        LOG_E("[sig] ERROR: PSRAM capture timed out (capture did not drain)\n");
        return -1;
    }
    return 0;
}
int adc_capture_psram_poll(uint16_t *out16, size_t samples) { return adc_poll(out16, samples, false); }
int adc_capture_seq_poll(uint16_t *out16, size_t samples) { return adc_poll(out16, samples, true); }

int adc_capture_psram(uint16_t *out16, size_t samples, float sample_rate_hz) {
    if (!out16) return -1;
    if (adc_capture_psram_start(samples, sample_rate_hz) != 0) {
        return -1;
    }
    for (;;) {
        int r = adc_capture_psram_poll(out16, samples);
        if (r == 1) {
            LOG_D("[sig] PSRAM capture complete (%u samples)\n", (unsigned)samples);
            return 0;
        }
        if (r < 0) return -1;
        watchdog_progress("capture");   /* a slow rate takes 11 s; the poll has the deadline */
        tight_loop_contents();
    }
}

/* ---- v2: deep multi-channel LA capture into PSRAM (gateware >= 8) -----------
   The iCE40 (la_psram_capture) streams 12-channel LA samples — 2 LE bytes each,
   same layout as fpga_la_capture — into PSRAM, so the depth is bounded by PSRAM
   instead of the 4 KB on-FPGA trace buffer.  Same async bus-handoff dance as the
   ADC PSRAM capture: arm, poll for CAP_DONE, then read the region back over XSPI.
   The read-back is chunked by the caller (command_handler bulk sender), so unlike
   adc_capture_psram_poll this leaves the bus ACQUIRED on completion.

   Rate + burst budget: the deep-LA path now streams through spram_ring16 — a 32 KB
   16-bit-packed single-port SPRAM burst buffer (ice40 AW=14: 16K words) — before the
   (unchanged) PSRAM writer.  So the LA can sample FASTER than the writer drains for a
   bounded BURST (~32K samples fully at 12 MS/s); the ring
   batches the excess.  Two limits, both handled here:
     • peak rate  — LA_PSRAM_MIN_DIV=2 => 24 MHz / 2 = 12 MS/s, the ring's input rate
       (a real 12 MS/s since gateware v32 — older gateware sampled every divider + 1
       clocks; cap_divider_wire() compensates for it).
     • burst depth — above the writer's sustained drain the ring fills at the net
       rate, so a capture is only lossless while its PEAK occupancy fits the ring:
       samples*2*(1 - drain/rate) <= LA_RING_BYTES.  For a longer capture we LOWER
       the rate (raise the divider) so the whole count fits — a uniform, no-dropped-
       sample capture at the fastest rate that fits.  Captures up to LA_RING_BYTES/2
       samples always run at the full 12 MS/s.
   The (samples, rate) -> divider math lives in la_rate.c (pure, host-tested in
   test/test_la_rate.c) so this exact behaviour is regression-locked — including the
   "do NOT inherit the ADC's min-divider floor" rule that the shipped 0.3-MS/s bug
   violated.  Conservative drain estimate; HW-tuned on the bench. */

uint32_t signal_engine_la_change_divisor(float sample_rate_hz) {
    return la_change_divisor(sample_rate_hz, s_fpga_version);
}

SE_COLD int fpga_la_capture_psram_start(size_t samples, float sample_rate_hz, float *actual_hz) {
    /* Dynamic ceiling: LA can use everything from the front up to a resident deep-DAC
       waveform (or the whole chip if none).  LA-only here (adc_in_capture=false) — the
       unified ADC+LA path caps LA to the ADC region separately. */
    uint32_t la_max = signal_engine_la_max_samples(false);
    if (samples == 0 || samples > la_max) {
        LOG_W("[la] ERROR: LA samples=%u out of range (max %lu with %lu DAC bytes resident)\n",
              (unsigned)samples, (unsigned long)la_max,
              (unsigned long)(s_dac_ps_active ? (FPGA_PSRAM_TOTAL - s_dac_ps_base) : 0u));
        return -1;
    }

    la_plan_t plan = la_psram_plan(adc_capture_hz(), (uint32_t)samples, sample_rate_hz);
    uint32_t divider = plan.divider;
    /* The ACHIEVED rate: the divider is a whole number of 24 MHz clocks and a deep capture may
       be burst-capped, so it can sit well below the request (2.304 MHz -> 2.18, 4 MHz for 300K
       samples -> 3).  The caller reports it so the host labels the timebase correctly. */
    if (actual_hz) *actual_hz = (float)adc_capture_hz() / (float)divider;
    if (plan.capped)
        LOG_D("[la] PSRAM LA rate capped to %lu kS/s so %u samples fit the %u-byte "
              "burst buffer (no dropped samples)\n",
              (unsigned long)(plan.rate_hz / 1000u), (unsigned)samples,
              (unsigned)LA_RING_BYTES);
    if (plan.floored)
        LOG_D("[la] PSRAM LA rate clamped to the 12 MS/s sampler ceiling (divider=%lu)\n",
              (unsigned long)divider);

    /* LA_CAPTURE [count_lo][count_mid][count_hi][div_lo][div_hi]; the count is 24-bit
       so a single capture can span the full 8 MB PSRAM.  The v2 gateware streams the
       samples into PSRAM (the MCU reads them back over XSPI). */
    uint16_t wire = cap_divider_wire(divider, s_fpga_version);
    uint8_t args[5] = {
        (uint8_t)(samples & 0xFF), (uint8_t)((samples >> 8) & 0xFF), (uint8_t)((samples >> 16) & 0xFF),
        (uint8_t)(wire & 0xFF),    (uint8_t)((wire >> 8) & 0xFF),
    };
    psram_bus_handover();  /* hand the shared bus to the iCE40 */
    int rc;
    if (gw_caps()->capture_opcode_only)
        rc = fpga_capture_cmd(0u, 0u, (uint32_t)samples, divider);   /* LA only: ADC count 0 */
    else {
        capture_regions_dirty(0u, (uint32_t)samples);
        rc = spi_cmd_write(CMD_LA_CAPTURE, args, sizeof(args));
    }
    if (rc != 0) return capture_arm_failed();
    cotrig_consume();

    /* Deadline scales with the capture window (samples * divider / capture clk) so
       deep/slow captures are not cut short. */
    uint32_t cap_hz    = adc_capture_hz();
    uint64_t window_ms = ((uint64_t)samples * divider) / (cap_hz / 1000u);
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(window_ms + 3000u));
    /* integer kSPS (newlib-nano printf has no %f) */
    uint32_t ksps = (uint32_t)(((uint64_t)cap_hz / divider) / 1000u);
    LOG_D("[la] PSRAM capture armed (%u samples, divider=%lu, %lu.%03lu MS/s, ~%lu ms window)\n",
          (unsigned)samples, (unsigned long)divider,
          (unsigned long)(ksps / 1000u), (unsigned long)(ksps % 1000u),
          (unsigned long)window_ms);
    return 0;
}

/* LA change capture (gateware >= v50): `samples` at 48 MHz / k after t0 (the arm, or the trigger).
   The duration rounds up to whole 256-tick units; the read-back stops at `samples`.  The stream may
   fill all the free LA space: the gateware takes the end from the ADC base (latched at the arm; the
   ADC is not in this capture), so the base is set for the arm and put back right after.  With
   `pre`, SET_TRIGGER already asked for a pre-trigger window (fpga_set_trigger_pre): the ring keeps
   up to LA_CHANGE_PRE_BYTES of it, which the gateware does not count, so they come off the limit. */
SE_COLD int fpga_la_change_start(size_t samples, uint32_t k, bool pre) {
    if (!gw_caps()->la_change || k == 0) return -1;
    uint32_t la_max = signal_engine_la_max_samples(false);
    if (samples == 0 || samples > la_max) return -1;
    uint64_t ticks = (uint64_t)samples * k;
    uint32_t units = (uint32_t)((ticks + LA_CHANGE_UNIT_TICKS - 1u) / LA_CHANGE_UNIT_TICKS);
    if (units == 0 || units > 0xFFFFFFu) return -1;
    uint32_t region = la_max * 2u;                 /* bytes from the LA base up to the ceiling */
    if (pre) {
        if (region <= LA_CHANGE_PRE_BYTES + 4096u) return -1;
        region -= LA_CHANGE_PRE_BYTES;
    }
    s_cap_overflowed = false;
    s_la_change_units = units;
    uint32_t la_base = s_la_cap_base, adc_base = s_adc_cap_base;
    capture_regions_dirty(0u, la_max);             /* the stream may use all of it */
    psram_bus_handover();
    if (fpga_set_capture_bases(la_base, FPGA_PSRAM_LA_BASE + region) != 0) return -1;
    uint8_t args[10] = {
        0, 0, 0, 0, 0,
        (uint8_t)units, (uint8_t)(units >> 8), (uint8_t)(units >> 16),
        (uint8_t)LA_CHANGE_DIV, (uint8_t)(LA_CHANGE_DIV >> 8),
    };
    int rc = spi_cmd_write(CMD_CAPTURE, args, sizeof(args));   /* la_div goes on the wire as is */
    /* latched by the arm: restore the map, even when the arm failed */
    if (fpga_set_capture_bases(la_base, adc_base) != 0 || rc != 0) {
        return capture_arm_failed();
    }
    cotrig_consume();
    uint64_t window_ms = ticks / 48000u;
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(window_ms + 3000u));
    LOG_D("[la] change capture armed (%u samples at 48/%lu MS/s, %lu x 256 ticks, ~%lu ms%s)\n",
          (unsigned)samples, (unsigned long)k, (unsigned long)units, (unsigned long)window_ms,
          pre ? ", pre-trigger" : "");
    return 0;
}
uint32_t signal_engine_la_change_units(void) { return s_la_change_units; }

/* Wait for a change capture.  Unlike the raw wait, CAP_OVF is not a failure: the stream up to its
   END is exact and END says why it stopped (signal_engine_last_cap_overflowed() reports the flag).
   1 = done (the shared bus is now held), 0 = running, -1 = timeout or an unresponsive iCE40. */
int fpga_la_change_wait(void) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) { (void)cap_overflowed(st, "capture"); return -1; }
    if (capture_drained(st)) {
        s_cap_overflowed = (st & STATUS_CAP_OVF) != 0;
        psram_bus_acquire();
        return 1;
    }
    if (capture_too_late()) {
        LOG_E("[la] ERROR: change capture timed out (capture did not drain)\n");
        return -1;
    }
    return 0;
}

SE_COLD int fpga_la_capture_psram_wait(void) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) { (void)cap_overflowed(st, "capture"); return -1; }
    if (capture_drained(st)) {
        if (cap_overflowed(st, "LA PSRAM capture")) return -1;
        psram_bus_acquire();
        return 1;
    }
    if (capture_too_late()) {
        LOG_E("[la] ERROR: PSRAM LA capture timed out (capture did not drain)\n");
        return -1;
    }
    return 0;
}

int fpga_la_psram_read(uint32_t offset, uint8_t *buf, uint32_t n) {
    /* `offset` is relative to the LA region — the v2 dual writer streams the raw-LA
       capture to FPGA_PSRAM_LA_BASE, so read there (not addr 0, which is the ADC
       region). */
    const int rc = psram_read(s_la_cap_base + offset, buf, n);
    if (rc == 0) readback_fault(buf, n);
    return rc;
}

void fpga_la_psram_release(void) {
    psram_bus_release();
}

/* ---- v2 (>=16): DEEP unified capture, chunked PSRAM read-back --------------
   The dual writer streams the ADC capture to FPGA_PSRAM_ADC_BASE and the raw-LA
   capture to FPGA_PSRAM_LA_BASE (each up to a multi-MB region).  Rather than read
   whole regions into MCU SRAM (impossible at MB scale), the command_handler bulk
   sender streams them out chunk-by-chunk: the ADC region first (global sample
   indices [0, adc_samples)), then the LA region — matching the old combined
   "ADC then LA, all 16-bit" wire format the server splits at adc_samples.  Same
   async bus-handoff dance as the LA path: wait for CAP_DONE (grabs+HOLDS the bus),
   read chunks, release. */
SE_COLD int fpga_capture_psram_wait(void) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) { (void)cap_overflowed(st, "capture"); return -1; }
    if (capture_drained(st)) {
        if (cap_overflowed(st, "capture")) return -1;
        psram_bus_acquire();   /* hold the bus for the whole chunked read-back */
        return 1;
    }
    if (capture_too_late()) {
        LOG_E("[sig] ERROR: capture timed out (capture did not drain)\n");
        return -1;
    }
    return 0;
}

bool fpga_capture_adc_sentinel_survived(void) {
    /* Read the first 4 words of the ADC region (bus already held) and compare to the
       no-write sentinel stamped at arm time.  Survived => the iCE40 never wrote it. */
    uint16_t head[4] = {0};
    if (psram_read(s_adc_cap_base, (uint8_t *)head, sizeof(head)) != 0)
        return false;   /* read error is reported elsewhere; don't false-positive here */
    return head[0] == CAP_NOWRITE_SENTINEL[0] && head[1] == CAP_NOWRITE_SENTINEL[1] &&
           head[2] == CAP_NOWRITE_SENTINEL[2] && head[3] == CAP_NOWRITE_SENTINEL[3];
}

int fpga_capture_psram_read16(size_t sample_index, uint16_t *out16, size_t n,
                              size_t adc_samples) {
    /* The chunk must not straddle the ADC/LA boundary (the caller clamps it).  ADC
       samples read from the ADC region at byte offset index*2; LA words read from the
       LA region at (index - adc_samples)*2.  The STM32 is little-endian, matching the
       gateware's LE sample packing, so the raw bytes ARE the uint16 values. */
    uint32_t addr;
    if (sample_index < adc_samples)
        addr = s_adc_cap_base + (uint32_t)(sample_index * 2u);
    else
        addr = s_la_cap_base  + (uint32_t)((sample_index - adc_samples) * 2u);
    const int rc = psram_read(addr, (uint8_t *)out16, (uint32_t)(n * 2u));
    if (rc == 0) readback_fault((uint8_t *)out16, (uint32_t)(n * 2u));
    return rc;
}

void fpga_capture_psram_release(void) {
    psram_bus_release();
}

/* Unified capture (v2): arm the ADC and the raw 12-channel LA producers TOGETHER
 * (CMD_CAPTURE / one trigger, shared t0) and read both PSRAM regions back.  The
 * gateware writes each stream to its own contiguous region (ADC -> ADC_BASE, LA ->
 * LA_BASE) with NO tags/timestamps — sample i of each stream is at t0 + i*divider,
 * and both counters start at the arm, so the two are time-aligned by construction.
 *
 * adc_count==0 => ADC not captured; la_count==0 => LA not captured (so this one
 * call serves ADC-only, LA-only, and simultaneous).  out_adc receives adc_count
 * 16-bit ADC samples; out_la receives la_count 16-bit LA words (low 12 bits =
 * LA1..LA14).  Either out pointer may be NULL if its count is 0.  Both dividers are
 * sample PERIODS in 24 MHz clk ticks (encoded for the gateware here, see
 * cap_divider_wire).  Returns 0 on success, -1 on error/timeout/overflow. */
/* Async arm: send CMD_CAPTURE (0x31) and return immediately; poll with
   fpga_dual_capture_poll().  Lets the net task keep servicing lwIP while the
   capture + read-back runs (the server /capture path streams both regions). */
SE_COLD int fpga_dual_capture_start(uint32_t adc_count, uint16_t adc_div,
                            uint32_t la_count, uint16_t la_div) {
    if (adc_count == 0 && la_count == 0) return -1;
    if (adc_count && adc_module_off()) return SE_ERR_MODULE_OFF;
    if (adc_count > ADC_CAP_MAX_SAMPLES || la_count > LA_PSRAM_MAX_SAMPLES) return -1;
    /* v16 CMD_CAPTURE payload: adc_cnt(3) + adc_div(2) + la_cnt(3) + la_div(2) — both
       counts 24-bit so a single unified capture spans the multi-MB ADC AND LA regions. */
    capture_regions_dirty(adc_count, la_count);   /* named before the sentinel write lands */
    psram_bus_acquire();
    if (adc_count) psram_write(s_adc_cap_base, (const uint8_t *)CAP_NOWRITE_SENTINEL, sizeof(CAP_NOWRITE_SENTINEL));
    psram_bus_release();
    psram_bus_handover();
    if (fpga_capture_cmd(adc_count, adc_div, la_count, la_div) != 0) return capture_arm_failed();
    cotrig_consume();
    /* Deadline scales with the (deep) capture window so a multi-second capture is not
       cut short; ADC dominates (slower rate), so budget on max(adc,la) sample*divider. */
    uint32_t cap_hz = adc_capture_hz();
    uint64_t adc_win = (uint64_t)adc_count * (adc_div ? adc_div : 2u);
    uint64_t la_win  = (uint64_t)la_count  * (la_div  ? la_div  : 2u);
    uint64_t win     = adc_win > la_win ? adc_win : la_win;
    uint64_t win_ms  = win / (cap_hz / 1000u);
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(win_ms + 5000u));
    return 0;
}

/* A timed sequence's capture (seq_cap.h): the capture command is the run's own masked write at its time
   (seq_run.c), so this does what fpga_dual_capture_start does around it. Before: the regions named, the
   ADC sentinel, the bus to the iCE40. After: the co-triggered DAC start taken, the deadline. */
int fpga_seq_capture_arm(uint32_t adc_count, uint32_t la_count) {
    s_cap_overflowed = false;
    if (adc_count && adc_decim_off() != 0) return -1;   /* the run's own command stores every conversion */
    capture_regions_dirty(adc_count, la_count);
    psram_bus_acquire();
    if (adc_count) psram_write(s_adc_cap_base, (const uint8_t *)CAP_NOWRITE_SENTINEL, sizeof(CAP_NOWRITE_SENTINEL));
    psram_bus_release();
    psram_bus_handover();
    return 0;
}

void fpga_seq_capture_started(uint32_t adc_count, uint32_t adc_div, uint32_t la_count, uint32_t la_div) {
    cotrig_consume();
    if (adc_count) adc_idle_unknown();
    const uint64_t adc_win = (uint64_t)adc_count * adc_div, la_win = (uint64_t)la_count * la_div;
    const uint64_t win_ms = (adc_win > la_win ? adc_win : la_win) / (FPGA_HFOSC_HZ / 1000u);
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(win_ms + 5000u));
}

/* capture_dual with the LA as a change capture (gateware >= v50, LA above 12 MS/s): the ADC as
   usual, the LA at 48 MHz / k for `la_samples`.  The caller placed the ADC region at the top
   (fpga_set_capture_bases), so the LA stream may use everything below it: the gateware takes the
   ADC base as the LA region's end.  The read-back scans the stream like la_capture's. */
SE_COLD int fpga_dual_change_start(uint32_t adc_count, float adc_req_hz, size_t la_samples, uint32_t k,
                           float *adc_rate_hz) {
    if (!gw_caps()->la_change || k == 0 || la_samples == 0) return -1;
    if (adc_count > ADC_CAP_MAX_SAMPLES) return -1;
    if (adc_count && adc_module_off()) return SE_ERR_MODULE_OFF;
    uint32_t ad = adc_count ? adc_divider_reported(adc_req_hz) : 2u;
    if (ad < 2u) ad = 2u;
    if (ad > 65535u) ad = 65535u;
    if (adc_rate_hz) *adc_rate_hz = (float)adc_capture_hz() / (float)ad;
    uint64_t ticks = (uint64_t)la_samples * k;
    uint32_t units = (uint32_t)((ticks + LA_CHANGE_UNIT_TICKS - 1u) / LA_CHANGE_UNIT_TICKS);
    if (units == 0 || units > 0xFFFFFFu) return -1;
    s_cap_overflowed  = false;
    s_la_change_units = units;
    capture_regions_dirty(adc_count, (s_adc_cap_base - s_la_cap_base) / 2u);
    psram_bus_acquire();
    if (adc_count) psram_write(s_adc_cap_base, (const uint8_t *)CAP_NOWRITE_SENTINEL, sizeof(CAP_NOWRITE_SENTINEL));
    psram_bus_release();
    psram_bus_handover();
    uint32_t conv = ad;
    if (adc_count && adc_decim_set(&conv) != 0) return capture_arm_failed();
    uint16_t adc_wire = cap_divider_wire(conv, s_fpga_version);
    uint8_t args[10] = {
        (uint8_t)adc_count, (uint8_t)(adc_count >> 8), (uint8_t)(adc_count >> 16),
        (uint8_t)adc_wire,  (uint8_t)(adc_wire  >> 8),
        (uint8_t)units, (uint8_t)(units >> 8), (uint8_t)(units >> 16),
        (uint8_t)LA_CHANGE_DIV, (uint8_t)(LA_CHANGE_DIV >> 8),
    };
    if (spi_cmd_write(CMD_CAPTURE, args, sizeof(args)) != 0) return capture_arm_failed();
    cotrig_consume();
    uint64_t adc_ms = (uint64_t)adc_count * ad / (adc_capture_hz() / 1000u);
    uint64_t la_ms  = ticks / 48000u;
    uint64_t win_ms = adc_ms > la_ms ? adc_ms : la_ms;
    psram_cap_deadline = make_timeout_time_ms((uint32_t)(win_ms + 5000u));
    return 0;
}

/* Poll a started dual capture: 0 = still running, 1 = done (both regions read
   into out_adc/out_la), -1 = error/timeout/overflow. */
int fpga_dual_capture_poll(uint16_t *out_adc, uint16_t adc_count,
                           uint16_t *out_la,  uint16_t la_count) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) { (void)cap_overflowed(st, "capture"); return -1; }
    if (capture_drained(st)) {
        if (cap_overflowed(st, "capture")) return -1;
        int rc = 0;
        if (adc_count && out_adc)
            rc |= psram_read_settled(CAP_CRC_ADC, (uint8_t *)out_adc, (uint32_t)adc_count * 2u, false);
        if (la_count && out_la)
            rc |= psram_read_settled(CAP_CRC_LA, (uint8_t *)out_la,  (uint32_t)la_count  * 2u, false);
        if (rc != 0) { LOG_E("[sig] capture PSRAM read-back failed\n"); return -1; }
        return 1;
    }
    if (capture_too_late()) { LOG_E("[sig] capture timed out (capture did not drain)\n"); return -1; }
    return 0;
}

int fpga_dual_capture(uint16_t *out_adc, uint16_t adc_count, uint16_t adc_div,
                      uint16_t *out_la,  uint16_t la_count,  uint16_t la_div) {
    if (fpga_dual_capture_start(adc_count, adc_div, la_count, la_div) != 0) return -1;
    for (;;) {
        int r = fpga_dual_capture_poll(out_adc, adc_count, out_la, la_count);
        if (r == 1) return 0;
        if (r < 0)  return -1;
        tight_loop_contents();
    }
}

/* Rate-based async arm for the dual capture (server /capture path): converts the
   requested Hz to gateware dividers — ADC against the ADC capture clock, raw-LA
   against the 24 MHz control clock — and returns the ACHIEVED rates via
   *adc_rate_hz and *la_rate_hz so the timebase is exact.  Poll with
   fpga_dual_capture_poll(). */
int fpga_dual_capture_start_hz(uint32_t adc_samples, float adc_req_hz,
                               uint32_t la_samples, float la_req_hz,
                               float *adc_rate_hz, float *la_rate_hz) {
    uint32_t ad = adc_samples ? adc_divider_reported(adc_req_hz) : 2u;
    uint32_t ld = la_samples  ? divider_from_rate_hz(la_req_hz)      : 2u;
    if (ad < 2u) ad = 2u;
    if (ad > 65535u) ad = 65535u;
    if (ld < 2u) ld = 2u;
    if (ld > 65535u) ld = 65535u;
    if (adc_rate_hz) *adc_rate_hz = (float)adc_capture_hz() / (float)ad;
    if (la_rate_hz)  *la_rate_hz  = (float)FPGA_HFOSC_HZ     / (float)ld;
    return fpga_dual_capture_start(adc_samples, (uint16_t)ad, la_samples, (uint16_t)ld);
}

int measure_psram(uint16_t *out16, const char *waveform, float freq,
                  uint8_t amplitude, uint8_t offset, size_t samples,
                  float sample_rate_hz) {
    if (!out16) return -1;
    if (measure_psram_start(waveform, freq, amplitude, offset, samples,
                            sample_rate_hz) != 0) return -1;
    for (;;) {
        int r = adc_capture_psram_poll(out16, samples);
        if (r == 1) {
            (void)dac_stop();
            LOG_D("[sig] measure(v2) complete (%u samples)\n", (unsigned)samples);
            return 0;
        }
        if (r < 0) { (void)dac_stop(); return -1; }
        watchdog_progress("capture");
        tight_loop_contents();
    }
}


/* ===========================================================================
 * Logic-Analyzer GPIO bank + SWD — FPGA-backed (replaces the RP2350 PIO)
 *
 * Host-facing LA channels are 1-based (LA1..LA14); the gateware indexes its
 * la[] bus 0-based, so we send (channel - 1) on the wire.
 * ========================================================================== */

/* SWD inactivity backstop — auto-disarm a wedged session.  Long enough that a
   legitimate idle phase during a flash (OpenOCD running a flash-erase/loader on
   the target can pause SWD bit-banging for a while) never trips it; it only
   recovers a genuinely abandoned session. */
#define SWD_INACTIVITY_MS   300000u

static bool            swd_armed_local = false;
static absolute_time_t swd_deadline;   /* refreshed on each arm/feed */
#define SWD_ARMED_CHECK_US  50000u
static absolute_time_t swd_next_check;   /* next STATUS read that confirms the engine is armed */

/* Validate a host LA channel (1..14) and return its 0-based wire index, or -1. */
static int la_wire_index(unsigned channel) {
    if (channel < LA_CHANNEL_MIN || channel > LA_CHANNEL_MAX) return -1;
    return (int)(channel - 1u);
}

int fpga_la_set(unsigned channel, int mode) {
    int idx = la_wire_index(channel);
    if (idx < 0)            return -1;
    if (mode < 0 || mode > 2) return -1;
    uint8_t args[2] = { (uint8_t)idx, (uint8_t)mode };
    if (spi_cmd_write_retry(CMD_GPIO_SET, args, sizeof(args)) != 0) return FPGA_ERR_LINK;
    static const char *names[3] = { "low", "high", "high-Z" };
    LOG_D("[la] LA%u -> %s\n", channel, names[mode]);
    return 0;
}

/* Drive the iCE40 onboard status LEDs (SB_RGBA_DRV pads):
   bit0 = green, bit1 = yellow, bit2 = red.  Purely a visual indicator —
   safe to call any time SPI1 is up; if the iCE40 isn't configured the
   command is simply ignored on the wire. */
void fpga_set_led(uint8_t mask) {
    spi_cmd_write(CMD_SET_LED, &mask, 1);
}

/* ---- GPIO_GET + capture trigger (gateware >= v35) ------------------------ */

int fpga_gpio_get(uint16_t *levels) {
    if (!gw_caps()->gpio_get) return -2;
    uint8_t b[2] = {0};
    if (spi_cmd_read(CMD_GPIO_GET, NULL, 0, b, sizeof(b)) != 0) return -1;
    if (levels) *levels = (uint16_t)((b[0] | ((uint16_t)b[1] << 8)) & 0x3FFFu);
    return 0;
}

SE_COLD int fpga_set_trigger(unsigned la, uint8_t mode) { return fpga_set_trigger_pre(la, mode, false); }

/* SET_TRIGGER with flags bit0 = keep a pre-trigger window (change capture, gateware >= v50). */
int fpga_set_trigger_pre(unsigned la, uint8_t mode, bool pre) {
    if (!gw_caps()->capture_trigger) return -2;
    if (pre && !gw_caps()->la_change) return -2;
    if (mode > 4u) return -1;
    int idx = 0;
    if (mode != 0u) {
        idx = la_wire_index(la);
        if (idx < 0) return -1;
    }
    uint8_t args[3] = { (uint8_t)idx, mode, pre ? 1u : 0u };   /* [channel][mode][flags: bit0 pre-trigger] */
    return spi_cmd_write(CMD_SET_TRIGGER, args, sizeof(args)) == 0 ? 0 : -1;
}

int fpga_trigger_status(uint8_t *status) {
    if (!gw_caps()->capture_trigger) return -2;
    uint8_t b = 0;
    if (spi_cmd_read(CMD_TRIGGER_STATUS, NULL, 0, &b, 1) != 0) return -1;
    if (status) *status = b;
    return 0;
}

int fpga_module_lines_supported(void) {
    if (!signal_engine_refresh_version()) return -1;
    return gw_caps()->module_lines_low ? 0 : -2;
}

int fpga_module_lines_low(bool low) {
    /* A live version: after a load the cached one may be another image's. */
    const int can = fpga_module_lines_supported();
    if (can != 0) return can == -2 && !low ? 0 : can;
    const uint8_t args[4] = { low ? 0x30u : 0x10u, 0, 0, 0 };   /* DAC_CTRL: bit4 = set it from bit5 */
    const uint8_t want = low ? TRIGGER_STATUS_LINES_LOW : 0u;
    for (int i = 0; i < 3; i++) {
        uint8_t st = 0xFFu;
        /* The raw write: spi_cmd_write refuses DAC_CTRL while the module is off, and always on a
           pair of boards whose DAC pinouts differ. */
        if (spi_cmd_write_raw(CMD_DAC_CTRL, args, sizeof(args)) == 0 && fpga_trigger_status(&st) == 0 &&
            (st & (uint8_t)~(TRIGGER_STATUS_WAITING | TRIGGER_STATUS_FIRED)) == want) return 0;
    }
    return -1;
}

void fpga_capture_extend_deadline_ms(uint32_t ms) {
    psram_cap_deadline += (uint64_t)ms * 1000ull;   /* absolute_time_t is microseconds */
}

void fpga_capture_abort(void) {
    /* a DAC start staged for this capture: the arm below is a t0 and would fire it */
    if (s_cotrig_in_capture || s_cotrig_pending) (void)dac_stop();
    uint8_t args[10] = {0};   /* CAPTURE with both counts 0: stops a running producer, never waits */
    (void)spi_cmd_write_retry(CMD_CAPTURE, args, sizeof(args));
    s_cotrig_in_capture = false;
    (void)fpga_set_trigger(0u, 0u);
    /* The writer still drains what the producers had queued.  Wait for it (CAP_BUSY clear, BUSY
       high) so the next psram_bus_acquire() cannot take the bus mid-burst: the writer does not
       watch bus_own, and a burst cut there leaves the PSRAM mid-command.  Bounded: the rings drain
       in well under a millisecond. */
    uint32_t t0 = HAL_GetTick();
    uint8_t st = 0;
    while (!((fpga_status_read(&st) == 0) && !(st & STATUS_CAP_BUSY) && busy_read())) {
        if (HAL_GetTick() - t0 > 25u) {
            LOG_W("[sig] capture abort: writer not idle after 25 ms (st=0x%02x)\n", st);
            break;
        }
        sleep_ms(1);
    }
    LOG_D("[sig] capture aborted\n");
}

bool fpga_la_step_busy(void) {
    uint8_t st = 0;
    if (fpga_status_read(&st) != 0) return true;   /* not known: see signal_engine.h */
    return (st & STATUS_STEP_BUSY) != 0;
}

SE_COLD int fpga_la_step(unsigned channel, uint32_t steps, uint32_t delay_us) {
    int idx = la_wire_index(channel);
    if (idx < 0)                                  return -1;
    if (steps == 0 || steps > LA_STEP_MAX_STEPS)  return -3;
    if (delay_us < LA_STEP_MIN_DELAY_US || delay_us > LA_STEP_MAX_DELAY_US)
        return -4;
    if (fpga_la_step_busy()) return -2;

    /* [CMD][channel][steps(2, LE)][delay(2, LE)] — 16-bit gateware fields; v40+ takes the
       half-phase minus one (step_delay_wire). */
    uint16_t dwire = step_delay_wire(delay_us, s_fpga_version);
    uint8_t args[5] = {
        (uint8_t)idx,
        (uint8_t)(steps    & 0xFF), (uint8_t)((steps    >> 8) & 0xFF),
        (uint8_t)(dwire & 0xFF),    (uint8_t)((dwire >> 8) & 0xFF),
    };
    if (spi_cmd_write(CMD_GPIO_STEP, args, sizeof(args)) != 0) return FPGA_ERR_LINK;
    LOG_D("[la] LA%u step x%lu started (delay %luus)\n",
          channel, (unsigned long)steps, (unsigned long)delay_us);
    return 0;
}

/* ---- timed sequences: the bounded FPGA write (seq_pod.h) -------------------------------------
   The frames a split step prepared before t0, written with interrupts masked: no HAL, no DMA, no
   logging. The hw worker owns SPI1 and every HAL transfer on it has finished (SPE off) when the
   executor runs. Per frame: chip select low, the bytes into the TX FIFO (at most 7, the FIFO holds
   16), 200 ns for the fabric to see chip select, CSTART, wait for EOT (bounded on TIM5, which runs
   while a sequence does), clear the flags, SPI off, chip select high for 200 ns. Transmit only
   (CFG2.COMM), as HAL_SPI_Transmit sets it; every HAL transfer sets COMM again itself.
   At 3.906 MHz (gateware >= 52, /64): 6.14 us on the wire for 3 bytes, 8.46 us a GPIO_SET frame in all on
   the bench (0.8 us to CSTART, 1.1 us of the SPI master's start before the first clock, 0.4 us after EOT):
   the link model in seq_split.h. */
#define SEQ_W_SETUP_TICKS   50u      /* 200 ns at 250 MHz */
#define SEQ_W_GAP_TICKS     50u
/* The end-of-transfer wait: 4 us plus 4.4 us a byte (a byte takes 2.05 us at /64, 4.1 us at /128),
   so a 24-byte frame at /128 (98 us) still ends before the bound. */
#define SEQ_W_EOT_BASE_TICKS 1000u
#define SEQ_W_EOT_BYTE_TICKS 1100u

SEQ_PATH_TEXT static void seq_spin(uint32_t ticks) { const uint32_t t0 = TIM5->CNT; while (TIM5->CNT - t0 < ticks) { } }

#ifndef BENCHPOD_RELEASE
volatile uint32_t fpga_seq_w_stamp[3];
#define SEQ_W_STAMP(k, v) (fpga_seq_w_stamp[k] = (v))
#else
#define SEQ_W_STAMP(k, v) ((void)0)
#endif

int fpga_seq_write(const uint8_t *b, unsigned len) {
    SEQ_W_STAMP(0, TIM5->CNT);
    SPI_TypeDef *spi = ICE_SPI;
    if (spi->CR1 & SPI_CR1_SPE) return -1;
    spi->CFG2 = (spi->CFG2 & ~SPI_CFG2_COMM) | SPI_CFG2_COMM_0;   /* simplex transmit */
    for (unsigned o = 0; o < len;) {
        const unsigned n = b[o];
        const uint8_t *p = b + o + 1u;
        o += 1u + n;
        if (n == 0u || n > 24u || o > len) return -1;
        ICE_SPI_CS_PORT->BSRR = (uint32_t)ICE_SPI_CS_PIN << 16;     /* chip select low */
        spi->CR2 = (spi->CR2 & ~SPI_CR2_TSIZE) | n;
        spi->CR1 |= SPI_CR1_SPE;
        unsigned i = 0;
        for (; i < n && i < 7u; i++) *(volatile uint8_t *)&spi->TXDR = p[i];
        seq_spin(SEQ_W_SETUP_TICKS);
        spi->CR1 |= SPI_CR1_CSTART;
        const uint32_t t0 = TIM5->CNT;
        SEQ_W_STAMP(1, t0);
        const uint32_t eot_ticks = SEQ_W_EOT_BASE_TICKS + n * SEQ_W_EOT_BYTE_TICKS;
        for (; i < n; i++) {   /* a longer frame (an ADC capture, 11 bytes): the rest as the FIFO drains */
            while (!(spi->SR & SPI_SR_TXP) && TIM5->CNT - t0 < eot_ticks) { }
            if (TIM5->CNT - t0 >= eot_ticks) break;
            *(volatile uint8_t *)&spi->TXDR = p[i];
        }
        bool done = false;
        while (i == n && !(done = (spi->SR & SPI_SR_EOT) != 0u) && TIM5->CNT - t0 < eot_ticks) { }
        SEQ_W_STAMP(2, TIM5->CNT);
        spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
        spi->CR1 &= ~SPI_CR1_SPE;
        ICE_SPI_CS_PORT->BSRR = ICE_SPI_CS_PIN;                     /* chip select high */
        if (!done) return -1;
        seq_spin(SEQ_W_GAP_TICKS);
    }
    return 0;
}

unsigned fpga_link_div(void) { return (unsigned)s_spi_div; }

/* ---- timed sequences, hard timing (gateware v70, strobe_apply.v): the apply pulse on PF15 ----------
   /ICE_STM32_OTHER2 (PF15) reaches iCE40 pin 48 on every digital revision. PF15 has no timer output, so
   the deadline is a TIM5 compare (TIM5 runs at 250 MHz while a sequence holds it) whose DMA request makes
   GPDMA1 channel 5 write GPIOF->BSRR: no CPU at the deadline (phase 0: every edge landed, 42-49 ns peak to
   peak on the FPGA's timestamps, also under LAN load). The line goes low again from the CPU any time
   after the edge (the FPGA takes the rising edge only). */
#define STROBE_DMA_CH   GPDMA1_Channel5
static DMA_HandleTypeDef s_strobe_dma;
static const uint32_t s_strobe_set = GPIO_PIN_15;
static bool s_strobe_ready;

/* PF15 an output, low (also at boot, so pin 48 never floats: a floating line only gives the gateware
   unarmed edges, which change nothing). The DMA channel once. */
int fpga_strobe_init(void) {
    if (s_strobe_ready) return 0;
    __HAL_RCC_GPIOF_CLK_ENABLE();
    GPIOF->BSRR = (uint32_t)GPIO_PIN_15 << 16;
    GPIO_InitTypeDef g = { 0 };
    g.Pin = GPIO_PIN_15; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOF, &g);
    __HAL_RCC_GPDMA1_CLK_ENABLE();
    s_strobe_dma.Instance = STROBE_DMA_CH;
    s_strobe_dma.Init.Request = GPDMA1_REQUEST_TIM5_CH1;
    s_strobe_dma.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
    s_strobe_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_strobe_dma.Init.SrcInc = DMA_SINC_FIXED;
    s_strobe_dma.Init.DestInc = DMA_DINC_FIXED;
    s_strobe_dma.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
    s_strobe_dma.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
    s_strobe_dma.Init.Priority = DMA_HIGH_PRIORITY;
    s_strobe_dma.Init.SrcBurstLength = 1;
    s_strobe_dma.Init.DestBurstLength = 1;
    s_strobe_dma.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0;
    s_strobe_dma.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
    s_strobe_dma.Init.Mode = DMA_NORMAL;
    if (HAL_DMA_Init(&s_strobe_dma) != HAL_OK) return -1;
    (void)HAL_DMA_ConfigChannelAttributes(&s_strobe_dma, DMA_CHANNEL_NPRIV);
    s_strobe_ready = true;
    return 0;
}

/* The edge at TIM5 tick `at` (32 bits): the compare's DMA request writes BSRR. -1 when `at` is less than
   min_ahead ticks away (a compare in the past would fire only after the counter wraps, 17 s later). */
SEQ_PATH_TEXT int fpga_strobe_fire(uint32_t at, uint32_t min_ahead) {
    if (!s_strobe_ready) return -1;
    DMA_Channel_TypeDef *ch = STROBE_DMA_CH;
    TIM5->DIER &= ~TIM_DIER_CC1DE;
    ch->CCR &= ~DMA_CCR_EN;
    GPIOF->BSRR = (uint32_t)GPIO_PIN_15 << 16;
    ch->CFCR = DMA_CFCR_TCF | DMA_CFCR_HTF | DMA_CFCR_DTEF | DMA_CFCR_ULEF | DMA_CFCR_USEF | DMA_CFCR_SUSPF | DMA_CFCR_TOF;
    ch->CBR1 = (ch->CBR1 & ~DMA_CBR1_BNDT) | 4u;
    ch->CSAR = (uint32_t)&s_strobe_set;
    ch->CDAR = (uint32_t)&GPIOF->BSRR;
    TIM5->CCMR1 &= ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE | TIM_CCMR1_CC1S);   /* output compare, frozen, no pin */
    TIM5->CCR1 = at;
    TIM5->SR = ~TIM_SR_CC1IF;
    ch->CCR |= DMA_CCR_EN;
    if ((int32_t)(at - TIM5->CNT) < (int32_t)min_ahead) { ch->CCR &= ~DMA_CCR_EN; return -1; }
    TIM5->DIER |= TIM_DIER_CC1DE;
    if ((int32_t)(at - TIM5->CNT) < 0 && !(ch->CSR & DMA_CSR_TCF)) {   /* passed while it was set up */
        TIM5->DIER &= ~TIM_DIER_CC1DE; ch->CCR &= ~DMA_CCR_EN; return -1;
    }
    return 0;
}

/* After the edge's tick: 1 the DMA wrote the line (it is put low again), 0 not yet, -1 it did not and the tick
   is more than late_ticks ago (the channel is stopped). */
SEQ_PATH_TEXT int fpga_strobe_done(uint32_t at, uint32_t late_ticks) {
    DMA_Channel_TypeDef *ch = STROBE_DMA_CH;
    if (ch->CSR & DMA_CSR_TCF) {
        TIM5->DIER &= ~TIM_DIER_CC1DE;
        while ((uint32_t)(TIM5->CNT - at) < 50u) { }   /* >= 200 ns high: the gateware's 2-flop synchronizer */
        GPIOF->BSRR = (uint32_t)GPIO_PIN_15 << 16;
        ch->CFCR = DMA_CFCR_TCF;
        return 1;
    }
    if ((int32_t)(TIM5->CNT - at) <= (int32_t)late_ticks) return 0;
    TIM5->DIER &= ~TIM_DIER_CC1DE;
    ch->CCR &= ~DMA_CCR_EN;
    GPIOF->BSRR = (uint32_t)GPIO_PIN_15 << 16;
    return -1;
}

/* One full-duplex frame [op][tx...] with rx[i] = the byte the FPGA sent during tx[i] (the status bytes during
   STROBE_ARM's payload and STROBE_STATUS's padding). Direct register access like fpga_seq_write, interrupts
   on or off; every wait bounded on TIM5. 0, or -1 (SPI busy, or the frame did not finish). */
SEQ_PATH_TEXT int fpga_strobe_xfer(uint8_t op, const uint8_t *tx, unsigned n, uint8_t *rx) {
    SPI_TypeDef *spi = ICE_SPI;
    if ((spi->CR1 & SPI_CR1_SPE) || n > 80u) return -1;
    spi->CFG2 &= ~SPI_CFG2_COMM;                                  /* full duplex */
    ICE_SPI_CS_PORT->BSRR = (uint32_t)ICE_SPI_CS_PIN << 16;
    spi->CR2 = (spi->CR2 & ~SPI_CR2_TSIZE) | (n + 1u);
    spi->CR1 |= SPI_CR1_SPE;
    *(volatile uint8_t *)&spi->TXDR = op;
    seq_spin(SEQ_W_SETUP_TICKS);
    spi->CR1 |= SPI_CR1_CSTART;
    const uint32_t t0 = TIM5->CNT;
    const uint32_t eot_ticks = SEQ_W_EOT_BASE_TICKS + (n + 1u) * SEQ_W_EOT_BYTE_TICKS;
    unsigned ti = 0, ri = 0;
    bool ok = true;
    while (ri < n + 1u) {
        if (TIM5->CNT - t0 >= eot_ticks) { ok = false; break; }
        if (ti < n && (spi->SR & SPI_SR_TXP) && ti + 1u - ri < 8u) *(volatile uint8_t *)&spi->TXDR = tx ? tx[ti++] : (ti++, 0u);
        if (spi->SR & SPI_SR_RXP) {
            const uint8_t b = *(volatile uint8_t *)&spi->RXDR;
            if (ri > 0u && rx) rx[ri - 1u] = b;                   /* rx byte 0 answers the opcode */
            ri++;
        }
    }
    while (ok && !(spi->SR & SPI_SR_EOT)) if (TIM5->CNT - t0 >= eot_ticks) ok = false;
    spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
    spi->CR1 &= ~SPI_CR1_SPE;
    ICE_SPI_CS_PORT->BSRR = ICE_SPI_CS_PIN;
    seq_spin(SEQ_W_GAP_TICKS);
    return ok ? 0 : -1;
}

static bool spi_armed_local = false;   /* the same engine in SPI mode (below) */
static bool i2c_armed_local = false;   /* the engine runs the I2C master (gw v55) */
static bool jtag_armed_local = false;  /* the engine runs the JTAG master (gw v61) */

/* An arm that failed may have arrived: release the pins, so nobody drives them without a session. */
static int engine_arm_failed(void) {
    (void)spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    return FPGA_ERR_LINK;
}

int fpga_swd_arm(unsigned swclk, unsigned swdio) {
    if (!gw_caps()->bus_masters) return -3;   /* v65 emulation image: no engine (require_bus_masters) */
    if (swd_armed_local || spi_armed_local || i2c_armed_local || jtag_armed_local) return -2;
    int clk_idx = la_wire_index(swclk);
    int dio_idx = la_wire_index(swdio);
    if (clk_idx < 0 || dio_idx < 0 || clk_idx == dio_idx) return -1;

    /* 0xFF = the gateware drives no reset line.  nRESET is the pod's own
       /NRST_CONTROL pin now (nrst_ctrl.c), not a borrowed LA channel — the
       swd_engine.v 's'/'r' opcodes are simply never sent. */
    uint8_t args[3] = { (uint8_t)clk_idx, (uint8_t)dio_idx, 0xFF };
    if (spi_cmd_write(CMD_SWD_ARM, args, sizeof(args)) != 0) return engine_arm_failed();
    swd_armed_local = true;
    swd_deadline    = make_timeout_time_ms(SWD_INACTIVITY_MS);
    swd_next_check  = get_absolute_time();
    LOG_D("[swd] armed  SWCLK=LA%u SWDIO=LA%u nRESET=%s\n",
          swclk, swdio, nrst_ctrl_supported() ? "PF4 (J1 pin 22)" : "unavailable");
    return 0;
}

void fpga_swd_disarm(void) {
    if (!swd_armed_local) return;
    (void)spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    swd_armed_local = false;
    LOG_D("[swd] disarmed\n");
}

bool fpga_swd_armed(void) { return swd_armed_local; }

void fpga_swd_poll(void) {
    if (!swd_armed_local && !jtag_armed_local) return;
    if (time_reached(swd_deadline)) {
        LOG_D("[swd] inactivity timeout — disarming\n");
        fpga_swd_disarm();
        fpga_jtag_disarm();
    }
}

/* Send one SWD_FEED transaction: [CMD][len_lo][len_hi][N remote_bitbang bytes]. */
static int fpga_swd_feed_raw(const uint8_t *data, size_t len) {
    uint8_t hdr[3] = { CMD_SWD_FEED,
                       (uint8_t)(len & 0xFF), (uint8_t)((len >> 8) & 0xFF) };
    return spi_frame_write(hdr, sizeof(hdr), data, len);
}

/* Read `count` sample reply bytes back: [CMD][len_lo][len_hi] then clock N out. */
static int fpga_swd_read_raw(uint8_t *reply, size_t count) {
    uint8_t args[2] = { (uint8_t)(count & 0xFF), (uint8_t)((count >> 8) & 0xFF) };
    return spi_cmd_read(CMD_SWD_READ, args, sizeof(args), reply, count);
}

static size_t swd_feed(const uint8_t *in, size_t len,
                       char *reply, size_t reply_cap, size_t *reply_len,
                       bool *exit_to_json, bool *quit, bool exact) {
    *exit_to_json = false;
    *quit         = false;
    *reply_len    = 0;

    /* Per-feed wire buffer.  Bounded so it never exceeds the FPGA reply BRAM
       (512) and so each SPI burst stays modest. */
    uint8_t wire[256];
    size_t  i = 0;

    /* Not armed (it timed out, or was lost below): a feed would drive nothing and SWD_READ would
       return old reply bits. */
    if (!swd_armed_local) { *quit = true; return 0; }
    swd_deadline = make_timeout_time_ms(SWD_INACTIVITY_MS);

    /* The engine must still be armed (STATUS bit 4).  After a reconfig or reset it is not, and
       then a feed drives nothing while SWD_READ returns stale reply bits, which OpenOCD takes as
       real ACKs and data.  End the session loudly instead (the client sees the disconnect).
       Checked at most every SWD_ARMED_CHECK_US, not on every feed: a transfer is 2-3 feeds and
       the extra SPI transaction each was ~10% of the SWD time.  A reconfiguration through the
       firmware already disarms the session (command_handler_on_gateware_reconfigured); this
       only has to catch an iCE40 that reset on its own, within one check period. */
    if (time_reached(swd_next_check)) {
        swd_next_check = make_timeout_time_us(SWD_ARMED_CHECK_US);
        uint8_t st = 0;
        if (fpga_status_read(&st) != 0 || !(st & STATUS_SWD_ARMED)) {
            LOG_W("[swd] the iCE40 SWD engine is not armed (status 0x%02x): ending the session\n", st);
            swd_armed_local = false;
            *quit = true;
            return 0;
        }
    }

    while (i < len) {
        size_t wlen = 0;   /* wire-driving bytes in this chunk            */
        size_t cc   = 0;   /* 'c' (sample) bytes in this chunk            */
        bool   stop = false;

        while (i < len && wlen < sizeof(wire)) {
            uint8_t b = in[i];
            if (b == '{') { *exit_to_json = true;        stop = true; break; } /* don't consume */
            if (b == 'Q') { *quit = true; i++;           stop = true; break; } /* consume       */
            if (b == 'c') {
                /* Stop before a sample that would overflow the caller's reply
                   buffer, so it can flush and call us again (matches the old
                   swd_probe_feed semantics). */
                if (*reply_len + cc >= reply_cap) { stop = true; break; }
                cc++;
            }
            wire[wlen++] = b;
            i++;
        }

        if (wlen > 0) {
            int rc = fpga_swd_feed_raw(wire, wlen);
            if (rc != 0) {
                /* nothing to read: the reply memory holds an earlier feed's samples */
            } else if (cc > 0 && exact) {
                /* SWD_READ sends reply byte 0 twice: read one more and drop the first, as
                   fpga_swdq_read and fpga_spi_xfer do. */
                uint8_t tmp[sizeof(wire) + 1];
                rc = fpga_swd_read_raw(tmp, cc + 1);
                if (rc == 0) { memcpy(reply + *reply_len, tmp + 1, cc); *reply_len += cc; }
            } else if (cc > 0) {
                rc = fpga_swd_read_raw((uint8_t *)reply + *reply_len, cc);
                if (rc == 0) *reply_len += cc;
            }
            if (rc != 0) {
                /* The target may have seen part of it: feeding it again would clock it twice.  End the
                   session, as for an engine that is no longer armed. */
                LOG_E("[swd] ERROR: a transfer to the FPGA failed (rc %d): ending the session\n", rc);
                fpga_swd_disarm();
                *quit = true;
                return i;
            }
        }
        if (stop) break;
    }

    return i;
}

size_t fpga_swd_feed(const uint8_t *in, size_t len,
                     char *reply, size_t reply_cap, size_t *reply_len,
                     bool *exit_to_json, bool *quit) {
    return swd_feed(in, len, reply, reply_cap, reply_len, exit_to_json, quit, false);
}

size_t fpga_swd_feed_exact(const uint8_t *in, size_t len,
                           char *reply, size_t reply_cap, size_t *reply_len,
                           bool *exit_to_json, bool *quit) {
    return swd_feed(in, len, reply, reply_cap, reply_len, exit_to_json, quit, true);
}

/* ---- SWD transfer queue (gateware >= v45) -------------------------------- */

#define SWDQ_IDLE_TIMEOUT_US  250000u   /* 512 bytes of writes at the slowest SWCLK: ~30 ms */

int fpga_swdq_config(unsigned half, unsigned idle_cycles) {
    if (!swd_armed_local || !gw_caps()->swd_queue) return -1;
    if (half < 2u) half = 2u;
    if (half > 63u) half = 63u;
    if (idle_cycles > 31u) idle_cycles = 31u;
    uint8_t args[2] = { (uint8_t)half, (uint8_t)idle_cycles };
    return spi_cmd_write_retry(CMD_SWD_QCONFIG, args, sizeof(args)) == 0 ? 0 : -1;
}

int fpga_swdq_run(const uint8_t *q, size_t len, uint16_t *consumed, uint8_t *flags) {
    if (!swd_armed_local || !q || len == 0 || len > SWDQ_BYTES_MAX) return -1;
    swd_deadline = make_timeout_time_ms(SWD_INACTIVITY_MS);
    uint8_t hdr[3] = { CMD_SWD_QFEED, (uint8_t)(len & 0xFF), (uint8_t)((len >> 8) & 0xFF) };
    if (spi_frame_write(hdr, sizeof(hdr), q, len) != 0) return -2;

    absolute_time_t deadline = make_timeout_time_us(SWDQ_IDLE_TIMEOUT_US);
    uint8_t st[2];
    for (;;) {
        if (spi_cmd_read(CMD_SWD_QSTATUS, NULL, 0, st, 2) != 0 || (st[1] & 0x80)) return -2;   /* bit 7 is always 0: MISO stuck high */
        if (!(st[1] & SWDQ_FLAG_BUSY)) break;
        if (time_reached(deadline)) return -2;
    }
    *consumed = (uint16_t)(st[0] | ((st[1] & 0x40u) << 2));
    *flags    = st[1];
    return 0;
}

int fpga_swdq_read(uint8_t *buf, size_t n) {
    if (!buf || n == 0 || n > 4u * SWDQ_READS_MAX) return -1;
    /* SWD_READ repeats reply byte 0: read one more and drop it (see fpga_spi_xfer). */
    static uint8_t tmp[4u * SWDQ_READS_MAX + 1u];
    size_t want = n + 1;
    uint8_t args[2] = { (uint8_t)(want & 0xFF), (uint8_t)((want >> 8) & 0xFF) };
    if (spi_cmd_read(CMD_SWD_READ, args, sizeof(args), tmp, want) != 0) return -1;
    memcpy(buf, tmp + 1, n);
    return 0;
}

/* ===========================================================================
 * SPI master — the SWD engine's second job (gateware >= v44).
 *
 * SPI_ARM puts the engine in SPI mode on four LA channels.  SWD_FEED then queues data bytes
 * (<= 512) that the gateware shifts out MSB first at its own SCK rate, storing each byte it
 * clocks in; SPI_STATUS bit1 says when the queue has drained, and SWD_READ returns the bytes.
 * SWD_DISARM releases the pins, as for SWD.
 * ========================================================================== */

#define SPI_STATUS_ARMED  0x01u
#define SPI_STATUS_BUSY   0x02u
/* A 512-byte queue at the slowest rate (half 63, ~190 kHz) drains in ~22 ms. */
#define SPI_IDLE_TIMEOUT_US  100000u

unsigned fpga_spi_half_for_hz(uint32_t hz) {
    const uint32_t clk = FPGA_HFOSC_HZ;
    if (hz == 0) return SPI_HALF_MAX;
    uint32_t half = (clk + 2u * hz - 1u) / (2u * hz);   /* round up: never faster than asked */
    if (half < SPI_HALF_MIN) half = SPI_HALF_MIN;
    if (half > SPI_HALF_MAX) half = SPI_HALF_MAX;
    return (unsigned)half;
}

uint32_t fpga_spi_hz_for_half(unsigned half) {
    return half ? FPGA_HFOSC_HZ / (2u * half) : 0u;
}

/* The last CS change did not reach the FPGA: transfers fail until one does, rather than clock a device
   that is not selected (or still is). */
static bool s_spi_cs_lost;

SE_COLD int fpga_spi_arm(unsigned sck, unsigned mosi, unsigned miso, unsigned cs,
                 unsigned half, unsigned mode) {
    if (!gw_caps()->spi_master) return -3;
    if (!gw_caps()->bus_masters) return -3;
    if (swd_armed_local || spi_armed_local || i2c_armed_local || jtag_armed_local) return -2;
    int w[4] = { la_wire_index(sck), la_wire_index(mosi), la_wire_index(miso), la_wire_index(cs) };
    for (int i = 0; i < 4; i++) {
        if (w[i] < 0) return -1;
        for (int j = 0; j < i; j++) if (w[i] == w[j]) return -1;
    }
    if (mode > 3) return -1;
    if ((mode == 1 || mode == 2) && !gw_caps()->spi_modes12) return -3;
    if (half < SPI_HALF_MIN) half = SPI_HALF_MIN;
    if (half > SPI_HALF_MAX) half = SPI_HALF_MAX;
    /* [sck][mosi][miso][cs][half][flags: bit0 CPOL, bit1 invert SCK (v55: CPOL xor CPHA)] */
    unsigned cpol = (mode >> 1) & 1u, cpha = mode & 1u;
    uint8_t args[6] = { (uint8_t)w[0], (uint8_t)w[1], (uint8_t)w[2], (uint8_t)w[3],
                        (uint8_t)half, (uint8_t)(cpol | ((cpol ^ cpha) << 1)) };
    if (spi_cmd_write(CMD_SPI_ARM, args, sizeof(args)) != 0) return engine_arm_failed();
    spi_armed_local = true;
    s_spi_cs_lost = false;   /* the arm releases CS */
    LOG_D("[spi] armed  SCK=LA%u MOSI=LA%u MISO=LA%u CS=LA%u %lu Hz mode %u\n",
          sck, mosi, miso, cs, (unsigned long)fpga_spi_hz_for_half(half), mode);
    return 0;
}

void fpga_spi_disarm(void) {
    if (!spi_armed_local) return;
    (void)spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    spi_armed_local = false;
    LOG_D("[spi] disarmed\n");
}

bool fpga_spi_armed(void) { return spi_armed_local; }

void fpga_spi_cs(bool asserted) {
    if (!spi_armed_local) return;
    uint8_t level = asserted ? 1u : 0u;
    s_spi_cs_lost = spi_cmd_write_retry(CMD_SPI_CS, &level, 1) != 0;
}

/* The gateware (v45) shifts each byte out bit 0 first, sharing the SWD transfer sequencer; an
   SPI device wants MSB first, so bytes are bit-reversed on the way in and out. */
static uint8_t rev8(uint8_t b) {
    b = (uint8_t)((b & 0xF0u) >> 4 | (b & 0x0Fu) << 4);
    b = (uint8_t)((b & 0xCCu) >> 2 | (b & 0x33u) << 2);
    return (uint8_t)((b & 0xAAu) >> 1 | (b & 0x55u) << 1);
}

int fpga_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t n) {
    if (!spi_armed_local || !tx || n == 0 || n > SPI_XFER_MAX) return -1;
    if (s_spi_cs_lost) return FPGA_ERR_LINK;

    static uint8_t txr[SPI_XFER_MAX];
    for (size_t i = 0; i < n; i++) txr[i] = rev8(tx[i]);
    uint8_t hdr[3] = { CMD_SWD_FEED, (uint8_t)(n & 0xFF), (uint8_t)((n >> 8) & 0xFF) };
    if (spi_frame_write(hdr, sizeof(hdr), txr, n) != 0) return FPGA_ERR_LINK;
    return fpga_spi_finish(rx, n);
}

int fpga_spi_finish(uint8_t *rx, size_t n) {
    absolute_time_t deadline = make_timeout_time_us(SPI_IDLE_TIMEOUT_US);
    uint8_t st = SPI_STATUS_BUSY;
    for (;;) {
        if (spi_cmd_read(CMD_SPI_STATUS, NULL, 0, &st, 1) != 0) return FPGA_ERR_LINK;
        if (st & 0xFC) return -2;                 /* MISO stuck high: the iCE40 is not answering */
        if (!(st & SPI_STATUS_ARMED)) { spi_armed_local = false; return -3; }
        if (!(st & SPI_STATUS_BUSY)) break;
        if (time_reached(deadline)) return -2;
    }
    if (!rx) return 0;

    /* SWD_READ sends reply byte 0 twice (it always has; swd_ll's ack_lead absorbs it for SWD),
       so read one byte more and drop the first. */
    static uint8_t buf[SPI_XFER_MAX + 1];
    size_t want = n + 1;
    uint8_t args[2] = { (uint8_t)(want & 0xFF), (uint8_t)((want >> 8) & 0xFF) };
    if (spi_cmd_read(CMD_SWD_READ, args, sizeof(args), buf, want) != 0) return FPGA_ERR_LINK;
    for (size_t i = 0; i < n; i++) rx[i] = rev8(buf[1 + i]);
    return 0;
}

/* ===========================================================================
 * I2C master: the SWD engine's third job (gateware >= I2C_MASTER_MIN_GW, i2c_master.v).
 *
 * SPI_ARM with flags bit 2 puts the engine on two LA channels as an open-drain I2C master: SCL on
 * the sck and cs slots (cs is read back for clock stretching), SDA on mosi and miso.  SWD_FEED
 * queues tokens (fpga_i2c_run), SPI_STATUS bit 1 says when they are done, SWD_READ returns one
 * byte per WRITE (its ACK bit, 1 = NACK) and per READ (the byte), and SWD_QSTATUS bit 7 says the
 * master lost arbitration.  Bytes go MSB first: no bit reversal here.
 * ========================================================================== */

unsigned fpga_i2c_half_for_hz(uint32_t hz) {
    /* Each speed's floor keeps SCL low long enough for its bus mode (tLOW: 4.7 us standard,
       1.3 us fast, 0.5 us fast-mode plus); a target may stretch it further. */
    const uint32_t clk = FPGA_HFOSC_HZ;
    if (hz == 0) hz = 100000u;
    uint32_t half = (clk + 2u * hz - 1u) / (2u * hz);
    uint32_t floor = hz <= 100000u ? I2C_HALF_100K : hz <= 400000u ? I2C_HALF_400K : I2C_HALF_MIN;
    if (half < floor) half = floor;
    if (half > I2C_HALF_MAX) half = I2C_HALF_MAX;
    return (unsigned)half;
}

uint32_t fpga_i2c_hz_for_half(unsigned half) {
    return half ? FPGA_HFOSC_HZ / (2u * half) : 0u;
}

int fpga_i2c_arm(unsigned sda, unsigned scl, unsigned half) {
    if (!gw_caps()->i2c_master) return -3;
    if (!gw_caps()->bus_masters) return -3;
    if (swd_armed_local || spi_armed_local || i2c_armed_local || jtag_armed_local) return -2;
    int ws = la_wire_index(sda), wc = la_wire_index(scl);
    if (ws < 0 || wc < 0 || ws == wc) return -1;
    if (half < I2C_HALF_MIN) half = I2C_HALF_MIN;
    if (half > I2C_HALF_MAX) half = I2C_HALF_MAX;
    /* [sck=SCL][mosi=SDA][miso=SDA][cs=SCL][half][flags: bit2 I2C] */
    uint8_t args[6] = { (uint8_t)wc, (uint8_t)ws, (uint8_t)ws, (uint8_t)wc, (uint8_t)half, 0x04u };
    if (spi_cmd_write(CMD_SPI_ARM, args, sizeof(args)) != 0) return engine_arm_failed();
    i2c_armed_local = true;
    LOG_D("[i2c] armed  SDA=LA%u SCL=LA%u %lu Hz\n", sda, scl, (unsigned long)fpga_i2c_hz_for_half(half));
    return 0;
}

void fpga_i2c_disarm(void) {
    if (!i2c_armed_local) return;
    (void)spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    i2c_armed_local = false;
    LOG_D("[i2c] disarmed\n");
}

bool fpga_i2c_armed(void) { return i2c_armed_local; }

int fpga_i2c_run(const uint8_t *tok, size_t n, uint8_t *reply, size_t nreply, uint32_t timeout_us,
                 bool *arb_lost) {
    if (!i2c_armed_local || !tok || n == 0 || n > I2C_QUEUE_MAX || nreply > I2C_QUEUE_MAX) return -1;
    if (arb_lost) *arb_lost = false;
    uint8_t hdr[3] = { CMD_SWD_FEED, (uint8_t)(n & 0xFF), (uint8_t)((n >> 8) & 0xFF) };
    if (spi_frame_write(hdr, sizeof(hdr), tok, n) != 0) return -4;
    return fpga_i2c_finish(reply, nreply, timeout_us, arb_lost);
}

int fpga_i2c_finish(uint8_t *reply, size_t nreply, uint32_t timeout_us, bool *arb_lost) {
    if (arb_lost) *arb_lost = false;
    absolute_time_t deadline = make_timeout_time_us(timeout_us);
    for (;;) {
        uint8_t st = 0xFF;
        if (spi_cmd_read(CMD_SPI_STATUS, NULL, 0, &st, 1) != 0) return -4;
        if (st & 0xFC) return -4;                 /* MISO stuck high: the iCE40 is not answering */
        if (!(st & SPI_STATUS_ARMED)) { i2c_armed_local = false; return -3; }
        if (!(st & SPI_STATUS_BUSY)) break;
        if (time_reached(deadline)) return -2;    /* SCL held low (stretched) for too long */
    }
    uint8_t q[2] = { 0, 0 };
    if (spi_cmd_read(CMD_SWD_QSTATUS, NULL, 0, q, 2) != 0) return -4;
    if (arb_lost) *arb_lost = (q[1] & 0x80u) != 0;
    if (nreply == 0 || !reply) return 0;
    /* SWD_READ repeats reply byte 0: read one more into the caller's spare byte and drop it. */
    size_t want = nreply + 1;
    uint8_t args[2] = { (uint8_t)(want & 0xFF), (uint8_t)((want >> 8) & 0xFF) };
    if (spi_cmd_read(CMD_SWD_READ, args, sizeof(args), reply, want) != 0) return -4;
    memmove(reply, reply + 1, nreply);
    return 0;
}

/* ===========================================================================
 * JTAG master: the SWD engine's fourth job (gateware >= JTAG_MIN_GW, jtag_seq.v; loop and deep
 * images only, FPGA_FEATURES bit 3).
 *
 * SPI_ARM with flags bit 3: TCK on the sck slot, TDI on mosi, TDO on miso, TMS on cs, all driven,
 * TCK resting low.  SWD_FEED queues CMSIS-DAP DAP_JTAG_Sequence sequences as the host sends them
 * (info byte + TDI bytes), SPI_STATUS bit 1 says when they are done, and SWD_READ returns the TDO
 * bytes of the capturing ones.  In a capturing sequence's last byte of k < 8 bits the TDO bits are
 * the top k bits: jtag_ll.c right-aligns them.  The inactivity backstop is the SWD one.
 * ========================================================================== */

static uint8_t jtag_args[6];   /* the SPI_ARM payload of the armed session */

SE_COLD int fpga_jtag_arm(unsigned tck, unsigned tms, unsigned tdi, unsigned tdo, unsigned half) {
    if (!gw_caps()->jtag) return -3;
    if (swd_armed_local || spi_armed_local || i2c_armed_local || jtag_armed_local) return -2;
    int w[4] = { la_wire_index(tck), la_wire_index(tdi), la_wire_index(tdo), la_wire_index(tms) };
    for (int i = 0; i < 4; i++) {
        if (w[i] < 0) return -1;
        for (int j = 0; j < i; j++) if (w[i] == w[j]) return -1;
    }
    if (half < SPI_HALF_MIN) half = SPI_HALF_MIN;
    if (half > SPI_HALF_MAX) half = SPI_HALF_MAX;
    /* [sck=TCK][mosi=TDI][miso=TDO][cs=TMS][half][flags: bit3 JTAG] */
    uint8_t args[6] = { (uint8_t)w[0], (uint8_t)w[1], (uint8_t)w[2], (uint8_t)w[3], (uint8_t)half, 0x08u };
    if (spi_cmd_write(CMD_SPI_ARM, args, sizeof(args)) != 0) return engine_arm_failed();
    memcpy(jtag_args, args, sizeof(jtag_args));
    jtag_armed_local = true;
    swd_deadline     = make_timeout_time_ms(SWD_INACTIVITY_MS);
    LOG_D("[jtag] armed  TCK=LA%u TMS=LA%u TDI=LA%u TDO=LA%u %lu Hz\n",
          tck, tms, tdi, tdo, (unsigned long)fpga_spi_hz_for_half(half));
    return 0;
}

/* A new TCK rate on the armed engine: SPI_ARM again with the same channels.  That re-arm sets
   TMS and TDI high with TCK low; the TAP state does not move without a TCK edge, so the DAP layer
   calls this between sequences only (DAP_SWJ_Clock). */
int fpga_jtag_set_half(unsigned half) {
    if (!jtag_armed_local) return -1;
    if (half < SPI_HALF_MIN) half = SPI_HALF_MIN;
    if (half > SPI_HALF_MAX) half = SPI_HALF_MAX;
    if (jtag_args[4] == half) return 0;
    jtag_args[4] = (uint8_t)half;
    if (spi_cmd_write_retry(CMD_SPI_ARM, jtag_args, sizeof(jtag_args)) != 0) {
        jtag_args[4] = 0;   /* unknown: the next call sends it again */
        return FPGA_ERR_LINK;
    }
    return 0;
}

void fpga_jtag_disarm(void) {
    if (!jtag_armed_local) return;
    (void)spi_cmd_write_retry(CMD_SWD_DISARM, NULL, 0);
    jtag_armed_local = false;
    LOG_D("[jtag] disarmed\n");
}

bool fpga_jtag_armed(void) { return jtag_armed_local; }

int fpga_jtag_run(const uint8_t *q, size_t n, uint8_t *reply, size_t nreply) {
    if (!jtag_armed_local || !q || n == 0 || n > JTAG_QUEUE_MAX || nreply > JTAG_QUEUE_MAX) return -1;
    swd_deadline = make_timeout_time_ms(SWD_INACTIVITY_MS);
    uint8_t hdr[3] = { CMD_SWD_FEED, (uint8_t)(n & 0xFF), (uint8_t)((n >> 8) & 0xFF) };
    if (spi_frame_write(hdr, sizeof(hdr), q, n) != 0) return -4;

    absolute_time_t deadline = make_timeout_time_us(SPI_IDLE_TIMEOUT_US);
    for (;;) {
        uint8_t st = 0xFF;
        if (spi_cmd_read(CMD_SPI_STATUS, NULL, 0, &st, 1) != 0) return -4;
        if (st & 0xFC) return -4;                 /* MISO stuck high: the iCE40 is not answering */
        if (!(st & SPI_STATUS_ARMED)) { jtag_armed_local = false; return -3; }
        if (!(st & SPI_STATUS_BUSY)) break;
        if (time_reached(deadline)) return -2;
    }
    if (nreply == 0 || !reply) return 0;
    /* SWD_READ repeats reply byte 0: ask for one more, read the lead byte apart and drop it
       (as emu_read does), so no bounce buffer is needed. */
    size_t want = nreply + 1;
    uint8_t rhdr[3] = { CMD_SWD_READ, (uint8_t)(want & 0xFF), (uint8_t)((want >> 8) & 0xFF) };
    uint8_t lead;
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, rhdr, sizeof(rhdr));
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, &lead, 1);
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, reply, nreply);
    cs_deselect();
    return rc == 0 ? 0 : -4;
}

/* After a stuck or lost transfer: arm again, which releases both lines and clears the flags. */
int fpga_i2c_recover(unsigned sda, unsigned scl, unsigned half) {
    i2c_armed_local = false;
    return fpga_i2c_arm(sda, scl, half);
}

/* ===========================================================================
 * Emulation image (v54+): the sensor blocks, thin SPI wrappers (fpga_emu.h, ice40/PROTOCOL.md).
 * The sensor manager (sensor_mgr.c) drives them; LA channels are wire indices here.
 * ========================================================================== */

int fpga_emu_i2c_config(uint8_t target, uint8_t addr7, uint8_t sda_w, uint8_t scl_w, uint8_t flags,
                        uint8_t page, uint8_t busy_mask, uint8_t drdy) {
    if (target >= FPGA_EMU_I2C_TARGETS || sda_w > 13u || scl_w > 13u) return -1;
    uint8_t args[8] = { target, (uint8_t)(addr7 & 0x7F), sda_w, scl_w, flags, page, busy_mask, drdy };
    return spi_cmd_write(CMD_I2C_CONFIG, args, sizeof(args));
}

int fpga_emu_i2c_disable(uint8_t target) {
    if (target >= FPGA_EMU_I2C_TARGETS) return -1;
    return spi_cmd_write(CMD_I2C_DISABLE, &target, 1);
}

/* [CMD][target][start][len_lo][len_hi][N bytes] */
static int emu_load(uint8_t op, uint8_t target, uint8_t start, const uint8_t *data, size_t len) {
    if (target >= FPGA_EMU_TARGETS || !data || len == 0 || (size_t)start + len > 256) return -1;
    uint8_t hdr[5] = { op, target, start, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, hdr, sizeof(hdr));
    if (rc == 0) rc = spi_write_blocking(SPI_PORT, data, len);
    cs_deselect();
    return rc;
}

/* The read-backs send their first byte twice (like SWD_READ): ask for one more, drop the first. */
static int emu_read(uint8_t op, uint8_t target, uint8_t start, uint8_t *data, size_t len) {
    if (target >= FPGA_EMU_TARGETS || !data || len == 0 || (size_t)start + len > 256) return -1;
    size_t want = len + 1;
    uint8_t hdr[5] = { op, target, start, (uint8_t)(want & 0xFF), (uint8_t)(want >> 8) };
    uint8_t lead;
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, hdr, sizeof(hdr));
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, &lead, 1);
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, data, len);
    cs_deselect();
    return rc == 0 ? 0 : -1;
}

int fpga_emu_load_regs(uint8_t t, uint8_t start, const uint8_t *d, size_t n)  { return emu_load(CMD_I2C_LOAD_REGS, t, start, d, n); }
int fpga_emu_read_regs(uint8_t t, uint8_t start, uint8_t *d, size_t n)        { return emu_read(CMD_I2C_READ_REGS, t, start, d, n); }
int fpga_emu_load_attrs(uint8_t t, uint8_t start, const uint8_t *a, size_t n) { return emu_load(CMD_I2C_LOAD_ATTRS, t, start, a, n); }
int fpga_emu_read_attrs(uint8_t t, uint8_t start, uint8_t *a, size_t n)       { return emu_read(CMD_I2C_READ_ATTRS, t, start, a, n); }

int fpga_emu_status(uint8_t target, uint8_t *flags, uint8_t *wr_count) {
    if (target >= FPGA_EMU_TARGETS) return -1;
    uint8_t b[3] = { 0 };   /* pad (the snapshot loads), flags, wr_count */
    if (spi_cmd_read(CMD_I2C_STATUS, &target, 1, b, sizeof(b)) != 0) return -1;
    if (flags) *flags = b[1];
    if (wr_count) *wr_count = b[2];
    return 0;
}

int fpga_emu_read_log(uint8_t target, uint8_t first, uint8_t n, uint8_t *pairs) {
    if (target >= FPGA_EMU_TARGETS || !pairs || n == 0 || n > FPGA_EMU_LOG_ENTRIES) return -1;
    size_t want = 2u * n + 1u;   /* the first byte repeats */
    uint8_t args[4] = { target, (uint8_t)((2u * first) & 63u), (uint8_t)(want & 0xFF), (uint8_t)(want >> 8) };
    uint8_t lead;
    cs_select();
    uint8_t op = CMD_I2C_READ_LOG;
    int rc = spi_write_blocking(SPI_PORT, &op, 1);
    if (rc == 0) rc = spi_write_blocking(SPI_PORT, args, sizeof(args));
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, &lead, 1);
    if (rc == 0) rc = spi_read_blocking(SPI_PORT, 0x00, pairs, 2u * n);
    cs_deselect();
    return rc == 0 ? 0 : -1;
}

int fpga_emu_times(uint8_t target, uint8_t index, uint16_t time_us) {
    if (target >= FPGA_EMU_I2C_TARGETS || index >= FPGA_EMU_TIMES) return -1;
    uint8_t args[4] = { target, index, (uint8_t)(time_us & 0xFF), (uint8_t)(time_us >> 8) };
    return spi_cmd_write(CMD_I2C_TIMES, args, sizeof(args));
}

int fpga_emu_drdy(uint8_t target, bool assert_it) {
    if (target >= FPGA_EMU_I2C_TARGETS) return -1;
    uint8_t args[2] = { target, assert_it ? 1u : 0u };
    return spi_cmd_write(CMD_I2C_DRDY, args, sizeof(args));
}

int fpga_emu_pinmap(const uint8_t codes[14]) {
    uint8_t args[7];
    for (unsigned i = 0; i < 7; i++)
        args[i] = (uint8_t)((codes[2 * i] & 0x0F) | ((codes[2 * i + 1] & 0x0F) << 4));
    return spi_cmd_write(CMD_EMU_PINMAP, args, sizeof(args));
}

int fpga_emu_config(uint8_t dr_width_us, bool flush_fifo) {
    uint8_t args[2] = { dr_width_us ? dr_width_us : 1u, flush_fifo ? 1u : 0u };
    return spi_cmd_write(CMD_EMU_CONFIG, args, sizeof(args));
}

int fpga_emu_fifo_write(const uint8_t *data, size_t len) {
    if (!data || len == 0 || len > 0xFFFFu) return -1;
    uint8_t hdr[3] = { CMD_EMU_FIFO_WRITE, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, hdr, sizeof(hdr));
    if (rc == 0) rc = spi_write_blocking(SPI_PORT, data, len);
    cs_deselect();
    return rc;
}

int fpga_emu_fifo_status(uint16_t *level, bool *overflow, bool *underflow) {
    uint8_t b[2] = { 0 };
    if (spi_cmd_read(CMD_EMU_FIFO_STATUS, NULL, 0, b, sizeof(b)) != 0) return -1;
    uint16_t st = (uint16_t)(b[0] | (b[1] << 8));
    if (level) *level = (uint16_t)((st & 1u) + ((st >> 1) & 0x7FFu));
    if (overflow) *overflow = (st & 0x4000u) != 0;
    if (underflow) *underflow = (st & 0x8000u) != 0;
    return 0;
}

int fpga_emu_spi_config(uint8_t cs_w, uint8_t sck_w, uint8_t mosi_w, uint8_t flags, uint8_t read_bit,
                        uint8_t inc_bit, uint8_t addr_mask) {
    if (cs_w > 13u || sck_w > 13u || mosi_w > 13u) return -1;
    uint8_t args[7] = { cs_w, sck_w, mosi_w, flags, read_bit, inc_bit, addr_mask };
    return spi_cmd_write(CMD_SPIT_CONFIG, args, sizeof(args));
}

int fpga_emu_uart2_config(uint8_t rx_w, uint8_t tx_w, uint32_t baud, bool enable) {
    if (baud == 0) return -1;
    uint32_t div = (uint32_t)(((uint64_t)FPGA_HFOSC_HZ + baud / 2) / baud);   /* as the proxy */
    if (div < 2)        div = 2;
    if (div > 0x3FFFFu) div = 0x3FFFFu;
    /* [rx_ch][tx_ch][div_lo][div_mid][div_hi][flags]; an unused pin points at wire 0, which the
       pin map leaves undriven */
    uint8_t args[6] = {
        rx_w > 13u ? 0u : rx_w, tx_w > 13u ? 0u : tx_w,
        (uint8_t)(div & 0xFF), (uint8_t)((div >> 8) & 0xFF), (uint8_t)((div >> 16) & 0xFF),
        (uint8_t)(enable ? 0x01 : 0x00),
    };
    return spi_cmd_write(CMD_UART2_CONFIG, args, sizeof(args));
}

int fpga_emu_uart2_write(const uint8_t *data, size_t len) {
    if (!data || len == 0) return -1;
    if (len > FPGA_EMU_UART2_FIFO) len = FPGA_EMU_UART2_FIFO;
    uint8_t hdr[3] = { CMD_UART2_WRITE, (uint8_t)(len & 0xFF), (uint8_t)((len >> 8) & 0xFF) };
    cs_select();
    int rc = spi_write_blocking(SPI_PORT, hdr, sizeof(hdr));
    if (rc == 0) rc = spi_write_blocking(SPI_PORT, data, len);
    cs_deselect();
    return rc;
}

int fpga_emu_uart2_read(uint8_t *data, size_t len) {
    if (!data || len == 0 || len > FPGA_EMU_UART2_FIFO) return -1;
    uint8_t args[2] = { (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    return spi_cmd_read(CMD_UART2_READ, args, sizeof(args), data, len);
}

int fpga_emu_uart2_status(uint16_t *rx_avail, uint8_t *flags) {
    uint8_t b[2] = { 0 };
    if (spi_cmd_read(CMD_UART2_STATUS, NULL, 0, b, sizeof(b)) != 0) return -1;
    uint16_t avail = (uint16_t)(b[0] | ((b[1] & EMU_U2_RX_AVAIL_HI) ? 0x100u : 0u));
    if (avail > FPGA_EMU_UART2_FIFO) return -1;   /* a floating MISO reads 0x1FF */
    if (rx_avail) *rx_avail = avail;
    if (flags) *flags = b[1];
    return 0;
}

/* ===========================================================================
 * UART proxy — FPGA-backed soft UART on two LA channels, driven over SPI.
 *
 * The FPGA serialises/deserialises 8N1 frames on the chosen LA channels; this
 * firmware pushes TX bytes and drains RX bytes and bridges them to the console
 * or a TCP client (see console.c / command_handler.c).  Thin SPI wrappers,
 * mirroring the fpga_swd_* shape.  SDA/SCL... err, RX/TX are 1-based LA channels.
 * ========================================================================== */

/* STATUS flags byte (from CMD_UART_STATUS, must match cmd_dispatch). */
#define UART_FLAG_TX_FULL     (1u << 0)
#define UART_FLAG_TX_EMPTY    (1u << 1)
#define UART_FLAG_RX_OVERFLOW (1u << 2)
#define UART_FLAG_ARMED       (1u << 3)

/* Single-owner guard: only one UART proxy (console OR one TCP conn) at a time. */
static bool uart_armed_local = false;

static void uart_tx_clear(void);
static bool s_uart_rx_ovf, s_uart_rx_par, s_uart_rx_ferr;
static uint32_t s_utx_pace_us;      /* pump one byte per this many us (tx_gap_us); 0: whole bursts */
static uint32_t s_utx_lost;         /* TX bytes this session's queue had no room for, or a failed FIFO write lost */
static uint16_t s_urx_known;        /* RX bytes the TX pump's status read saw waiting: at least this many are there */
int fpga_uart_config(unsigned rx_ch, unsigned tx_ch, uint32_t baud, bool enable) {
    return fpga_uart_config_frame(rx_ch, tx_ch, baud, 0, enable);
}

int fpga_uart_config_frame(unsigned rx_ch, unsigned tx_ch, uint32_t baud, uint8_t frame, bool enable) {
    return fpga_uart_config_de(rx_ch, tx_ch, 0, false, baud, frame, 0, enable);
}

SE_COLD int fpga_uart_config_de(unsigned rx_ch, unsigned tx_ch, unsigned de_ch, bool de_active_low,
                        uint32_t baud, uint8_t frame, uint32_t gap_us, bool enable) {
    if (enable && uart_armed_local) return -2;   /* already in use */
    frame &= UART_FRAME_MASK;
    if (de_ch && !gw_caps()->uart_de) return -3;
    if (frame && !gw_caps()->uart_frame) return -3;
    if ((frame & UART_FRAME_HALFDUPLEX) && !gw_caps()->uart_half_duplex) return -3;
    if (gap_us > UART_TX_GAP_US_MAX) return -1;
    s_urx_known = 0;
    uart_tx_clear();                             /* a new session starts with nothing queued */
    s_utx_pace_us = 0;
    if (enable) {
        /* The gateware's RX FIFO keeps its bytes across disarm and arm (only its TX FIFO resets
           with the engine): what the last session received and never read came out as the first
           bytes of this one, on another pin and at another baud rate.  Empty it while the engine
           is still off, so nothing new can land in between.  The status read inside also clears
           the gateware's sticky overflow and parity flags of the old session. */
        uint8_t stale[64];
        uint32_t dropped = 0;
        for (unsigned pass = 0; pass < 16; pass++) {
            size_t n = fpga_uart_read(stale, sizeof(stale));
            if (n == 0) break;
            dropped += (uint32_t)n;
        }
        if (dropped) LOG_D("[uart] %lu unread RX bytes of the last session discarded\n", (unsigned long)dropped);
        s_uart_rx_ovf = false; s_uart_rx_par = false; s_uart_rx_ferr = false;
        s_utx_lost = 0;
    }

    int rx = la_wire_index(rx_ch);
    int tx = la_wire_index(tx_ch);
    if (rx < 0 || tx < 0) return -1;
    /* One wire in half duplex (open-drain TX, RX on the same pin); two otherwise. */
    if ((rx == tx) != ((frame & UART_FRAME_HALFDUPLEX) != 0)) return -1;
    if (baud == 0) return -1;
    int de = -1;
    if (de_ch) {
        de = la_wire_index(de_ch);
        if (de < 0 || de == rx || de == tx) return -1;
    }

    /* divisor = round(HFOSC / baud), clamped to what the gateware's bit counter holds: 2 ..
       2^18-1 (~92 baud).  Gateware <= v39 clamped it the same way itself; v40 takes it as sent. */
    uint32_t div = (uint32_t)(((uint64_t)FPGA_HFOSC_HZ + baud / 2) / baud);
    if (div < 2)        div = 2;
    if (div > 0x3FFFFu) div = 0x3FFFFu;

    /* The gap: the gateware's when it can hold it, else one byte at a time from the pump. */
    uint32_t gap_bits = fpga_uart_gap_bits(gap_us, baud);
    if (gap_bits > UART_TX_GAP_BITS_MAX || !gw_caps()->uart_tx_gap) {
        gap_bits = 0;
        if (gap_us) s_utx_pace_us = fpga_uart_pace_us(gap_us, baud, frame);
    }

    uint8_t args[8];
    size_t n = fpga_uart_config_args(args, gw_caps()->uart_config2, (unsigned)rx, (unsigned)tx, de,
                                     de_active_low, div, frame, (uint8_t)gap_bits, enable);
    if (spi_cmd_write(gw_caps()->uart_config2 ? CMD_UART_CONFIG2 : CMD_UART_CONFIG, args, n) != 0) {
        fpga_uart_disable();   /* it may have arrived: no driven TX pin without a session */
        return FPGA_ERR_LINK;
    }
    uart_armed_local = enable;

    float actual = (float)FPGA_HFOSC_HZ / (float)div;
    /* Integer baud — newlib-nano printf has no %f (the old %.0f printed nothing). */
    if (de >= 0)
        LOG_D("[uart] RS-485 DE on LA%u, active %s\n", de_ch, de_active_low ? "low" : "high");
    LOG_D("[uart] config RX=LA%u TX=LA%u baud=%lu (div=%lu → %lu baud) 8%c%c%s %s\n",
          rx_ch, tx_ch, (unsigned long)baud, (unsigned long)div,
          (unsigned long)lroundf(actual),
          !(frame & UART_FRAME_PARITY) ? 'N' : (frame & UART_FRAME_ODD) ? 'O' : 'E',
          (frame & UART_FRAME_STOP2) ? '2' : '1',
          (frame & UART_FRAME_HALFDUPLEX) ? " half-duplex" : "", enable ? "armed" : "disabled");
    return 0;
}

/* TX staging ring (v43 firmware).  The gateware's TX FIFO holds 256 bytes and drops what is
   written while it is full, and the proxy used to write whole TCP segments into it: a paste of
   more than 256 bytes lost the rest silently.  The FIFO reports only full/empty, so bytes wait
   here and go into it in bursts of up to its depth each time it reports empty (the shifter is
   still sending its last byte then, so the line stays busy).  fpga_uart_tx_pump() runs from the
   command poll. */
#define UART_TX_RING      4096u
#define UART_TX_FIFO      256u
static uint8_t  s_utx[UART_TX_RING];
static uint32_t s_utx_head, s_utx_count, s_utx_dropped;
static uint64_t s_utx_next_us;      /* paced: the earliest time for the next byte */

static void uart_tx_clear(void) {
    if (s_utx_dropped) LOG_W("[uart] %lu TX bytes dropped (client wrote faster than the baud rate)\n",
                             (unsigned long)s_utx_dropped);
    s_utx_head = s_utx_count = s_utx_dropped = 0;
    s_utx_next_us = 0;
}

bool fpga_uart_armed(void) { return uart_armed_local; }

void fpga_uart_disable(void) {
    (void)spi_cmd_write_retry(CMD_UART_DISABLE, NULL, 0);
    uart_armed_local = false;
    s_urx_known = 0;
    uart_tx_clear();
    LOG_D("[uart] disabled\n");
}

static int uart_fifo_write(const uint8_t *data, size_t len) {
    /* [CMD][len_lo][len_hi][N bytes] */
    uint8_t hdr[3] = { CMD_UART_WRITE,
                       (uint8_t)(len & 0xFF), (uint8_t)((len >> 8) & 0xFF) };
    return spi_frame_write(hdr, sizeof(hdr), data, len);
}

void fpga_uart_tx_pump(void) {
    if (s_utx_count == 0) return;
    if (s_utx_pace_us && time_us_64() < s_utx_next_us) return;
    uint8_t flags = 0;
    uint16_t rx = 0;
    if (fpga_uart_status(&rx, &flags) != 0) return;
    s_urx_known = rx;                     /* the read that usually follows needs no status read of its own */
    if (!(flags & UART_STATUS_TX_EMPTY)) return;
    uint32_t budget = s_utx_pace_us ? 1u : UART_TX_FIFO;
    while (budget && s_utx_count) {
        uint32_t tail = (s_utx_head + UART_TX_RING - s_utx_count) % UART_TX_RING;
        uint32_t n = UART_TX_RING - tail;               /* contiguous run */
        if (n > s_utx_count) n = s_utx_count;
        if (n > budget)      n = budget;
        const int rc = uart_fifo_write(&s_utx[tail], n);
        s_utx_count -= n; budget -= n;
        if (rc != 0) {
            /* Some of it may be in the FIFO already, so sending it again could repeat bytes on the
               DUT's line: they count as lost (`status`), and the pump goes on with the next ones. */
            s_utx_lost += n;
            LOG_E("[uart] ERROR: a write to the FPGA failed: up to %lu TX bytes lost\n", (unsigned long)n);
            break;
        }
    }
    /* after the write: the byte's start bit cannot be later than this plus a bit time */
    if (s_utx_pace_us) s_utx_next_us = time_us_64() + s_utx_pace_us;
}

int fpga_uart_write(const uint8_t *data, size_t len) {
    if (!data || len == 0) return -1;
    for (size_t i = 0; i < len; i++) {
        if (s_utx_count == UART_TX_RING) { s_utx_dropped += (uint32_t)(len - i); s_utx_lost += (uint32_t)(len - i); break; }
        s_utx[s_utx_head] = data[i];
        s_utx_head = (s_utx_head + 1u) % UART_TX_RING;
        s_utx_count++;
    }
    fpga_uart_tx_pump();
    return 0;
}

int fpga_uart_status(uint16_t *rx_avail, uint8_t *flags) {
    uint8_t b[3] = {0};
    if (spi_cmd_read(CMD_UART_STATUS, NULL, 0, b, sizeof(b)) != 0) return -1;
    /* rx_avail is a 9-bit count in [0, FPGA_UART_RX_FIFO]. A larger value can only be a
       bogus read — a floating MISO / unresponsive FPGA returns 0xFF for every byte, so
       avail comes back 0xFFFF.  Reject it (return -1) instead of reporting 65535 "bytes
       available", which made fpga_uart_read flood 0xFF at the client and tear the proxy
       down.  Report nothing on a bad read so the caller treats it as "no data / error". */
    /* byte 1: bit 0 = rx_avail bit 8, bit 1 = the sticky parity error (v56; 0 before). A bogus
       0xFF read keeps its other high bits here, so the range check below still rejects it. */
    uint16_t avail = (uint16_t)(b[0] | ((uint16_t)(b[1] & (uint8_t)~UART_STATUS1_PARITY_ERR) << 8));
    if (!fpga_uart_avail_ok(avail, &avail)) return -1;
    /* The read cleared the gateware's sticky RX overflow: latch it here, whoever asked (the
       TX pump and UART2's poll read this status too, and used to drop the flag). */
    if ((b[2] & UART_STATUS_RX_OVERFLOW) && uart_armed_local && !s_uart_rx_ovf) {
        s_uart_rx_ovf = true;
        LOG_W("[uart] RX overflow: the DUT sent faster than the proxy drained it; bytes were lost\n");
    }
    if ((b[1] & UART_STATUS1_PARITY_ERR) && uart_armed_local && !s_uart_rx_par) {
        s_uart_rx_par = true;
        LOG_W("[uart] RX parity error: a frame's parity bit was wrong (check the DUT's frame format)\n");
    }
    if ((b[2] & UART_STATUS_RX_FRAME_ERR) && uart_armed_local && !s_uart_rx_ferr) {
        s_uart_rx_ferr = true;   /* info, not a warning: a DUT powering up often looks like a break */
        LOG_I("[uart] RX framing error: a frame's stop bit read low (a break or the wrong baud rate); its byte was dropped\n");
    }
    if (rx_avail) *rx_avail = avail;
    if (flags)    *flags    = b[2];
    return 0;
}

/* The DUT sent faster than the proxy drained the 256-byte RX FIFO during this session (the
   gateware's sticky flag): latched here (s_uart_rx_ovf, declared above), logged once, and
   reported in `status`. */
bool fpga_uart_rx_overflowed(void) { return s_uart_rx_ovf; }
bool fpga_uart_rx_parity_error(void) { return s_uart_rx_par; }
bool fpga_uart_rx_frame_error(void) { return s_uart_rx_ferr; }
uint32_t fpga_uart_tx_dropped(void) { return s_utx_lost; }

size_t fpga_uart_read(uint8_t *buf, size_t len) {
    if (!buf || len == 0) return 0;
    /* Read only what's actually available so the FIFO never underflows. A bad status
       read (unresponsive FPGA) reports no data rather than flooding garbage. */
    uint16_t avail = s_urx_known;
    s_urx_known = 0;
    if (avail == 0 && fpga_uart_status(&avail, NULL) != 0) return 0;
    size_t n = (avail < len) ? avail : len;
    if (n == 0) return 0;
    uint8_t args[2] = { (uint8_t)(n & 0xFF), (uint8_t)((n >> 8) & 0xFF) };
    if (spi_cmd_read(CMD_UART_READ, args, sizeof(args), buf, n) != 0) {
        LOG_E("[uart] ERROR: a read from the FPGA failed: up to %u RX bytes lost\n", (unsigned)n);
        return 0;                             /* never the caller's old buffer as if it were data */
    }
    return n;
}
