#pragma once

#include "log_level.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "fpga_config.h"   /* FPGA_PSRAM_*_BASE + derived FPGA_*_MAX_SAMPLES caps */
#include "wave16.h"        /* wave16_shape_t for dac_generate16 */
#include "i2c_bus.h"       /* analog_path_t for dac_quad_route */

/* Size of the FPGA waveform BRAM in BYTES (gateware dac8551_engine.v has ADDR_W=12
 * -> 4096 byte addresses). Also bounds a few host-side scratch buffers. LOAD_WAVE
 * rejects a byte length > SIGNAL_BUF_SIZE. */
#define SIGNAL_BUF_SIZE 4096

/* Max DAC-waveform length in SAMPLES. DAC waveforms are 16-bit (DAC8551, 2
 * bytes/sample), so a single waveform is at most SIGNAL_BUF_SIZE/2 samples and
 * LOAD_WAVE then loads exactly SIGNAL_BUF_SIZE bytes. Bounding a sample count by
 * SIGNAL_BUF_SIZE directly (as if it were samples) silently asks for 2x the BRAM,
 * so the gateware rejects the load ("generate failed"); generate/measure clamp
 * their per-period / capture sample counts to SIGNAL_MAX_SAMPLES instead. */
#define SIGNAL_MAX_SAMPLES (SIGNAL_BUF_SIZE / 2u)

/* Max ADC-capture depth on v2 (gateware >= 16, DEEP ADC).  The samples stream into
 * the multi-MB PSRAM ADC region and are read back CHUNKED from PSRAM (never buffered
 * whole in MCU SRAM), so the cap is the region size, derived from the gateware map in
 * fpga_config.h — 2,097,152 samples (~5.2 s @ 0.4 MS/s) with the current 4 MB split.
 * The gateware ADC count is 24-bit to match.  (The small monolithic read-back buffer
 * used by the single-shot `read`/legacy paths is ADC_MONO_BUF_SAMPLES, decoupled from
 * this in command_handler.c.) */
#define ADC_CAP_MAX_SAMPLES FPGA_ADC_CAP_MAX_SAMPLES

typedef void (*capture_done_cb_t)(void);

void signal_engine_init(void);

/* Call from main loop: stops timed waveforms when their duration expires. */
void signal_engine_poll(void);

/* The FPGA's DAC engine was started (a waveform, a replay, a control loop; a held level only on a board without
   the DAC8554) and not stopped since. */
bool signal_engine_dac_on(void);

/* The last capture never finished (its time limit passed). Reading it clears it. */
bool signal_engine_take_capture_stuck(void);
/* How many captures finished since boot. */
uint32_t signal_engine_captures_finished(void);

/* DAC waveform generators.
   freq in Hz, amplitude 0-127 (half-scale), offset 0-255 (DC bias).
   duration_ms = 0 means run continuously until dac_stop().
   sample_rate_hz selects the FPGA DAC sample clock; pass 0 to auto-pick the
   highest rate whose per-period sample count fits the buffer.  A lower
   sample rate reduces high-frequency clock feedthrough at the cost of a
   coarser (fewer-samples-per-period) waveform.
   Return 0 on success, -1 if parameters are out of range. */
int dac_generate_sine(float freq, uint8_t amplitude, uint8_t offset,
                      uint32_t duration_ms, float sample_rate_hz);
int dac_generate_square(float freq, uint8_t amplitude, uint8_t offset,
                        uint32_t duration_ms, float sample_rate_hz);
int dac_generate_sawtooth(float freq, uint8_t amplitude, uint8_t offset,
                          uint32_t duration_ms, float sample_rate_hz);

/* The same three shapes at the DAC8551's full 16 bits: `amp` (peak) and `mid` are 16-bit DAC
   codes, fractional, from wave16_codes_for_volts/_for_ua (wave16.h), so the calibrated
   `generate` form is not held to 256 levels. Same timing rules as above. */
#if defined(BENCHPOD_EMI_TEST)
/* EMI test build: start the table dac_generate16 last loaded again, after a stop that left it in
   the waveform BRAM (a W25Q session's quiesce). Microseconds instead of the table's rebuild.
   -1 = nothing to restart (another load replaced it, or a timed generate). */
int dac_restart_generated(void);
/* EMI test build: the sample rate (S/s) of that table as it plays, 0 = none. */
uint32_t dac_generated_rate_hz(void);
/* EMI test build: the FPGA STATUS DAC_RUN bit (false when STATUS does not read). */
bool signal_engine_dac_run_bit(void);
#endif
/* A W25Q session's quiesce (an XIP image load, the EMI run log): stops the DAC only when a deep replay (the one DAC
   source that masters the PSRAM bus) is resident or something other than generate's waveform plays (a held level's
   or a loop's stream); else waits only for no capture busy and the writer drained, and the waveform plays on. Held
   quad-DAC channels are frames, not a stream: they stay. true = it stopped the DAC. */
bool signal_engine_quiesce_psram_keep_dac(void);
int dac_generate16(int bipolar, wave16_shape_t shape, float freq, double amp, double mid,
                   uint32_t duration_ms, float sample_rate_hz);

/* Play an arbitrary user-supplied waveform (loop=true: until dac_stop(); false: once) with the
   DAC sample clock from a target rate in Hz (0 = the max rate, 48 MHz / (4 + 75) ~= 608 kS/s on
   gateware v67+, 716 kS/s on v66, 48 MHz / (4 + 51) ~= 873 kS/s before;
   faster requests are clamped to it). Replay a captured trace at the rate it was captured at,
   so the playback time base matches the recording. */
int dac_generate_arbitrary_rate(const uint8_t *data, size_t len, bool loop,
                                float sample_rate_hz);

/* Deep replay (gateware >= v17): play `count` 16-bit samples ALREADY STAGED in
   PSRAM (top-anchored base, >=v18; overlays ADC on older gw), looping until dac_stop.  iCE40 streams the
   waveform straight from PSRAM (not the 4 KB LOAD_WAVE BRAM), so `count` can span
   the whole 8 MB region (up to FPGA_DAC_REPLAY_MAX_SAMPLES) — enough to replay a
   full stored ADC recording.  The caller must have staged the bytes into PSRAM and
   released the shared bus (psram_bus_release) so the iCE40 can read.  Pass 0 rate
   for the max clock (48 MHz / (4 + 76) = 600 kS/s from PSRAM on gateware v67+, 706 kS/s on v66,
   857 kS/s before;
   faster requests are clamped). */
int dac_replay_psram(uint32_t count, float sample_rate_hz);

/* The sample rate (S/s, rounded) the last dac_generate_arbitrary_rate / dac_replay_psram plays at:
   the request snapped to the nearest achievable divider, or clamped to the DAC's range. */
uint32_t signal_engine_dac_replay_rate_hz(void);

/* Connected iCE40 gateware version (CMD_VERSION, read at init).  Deep DAC replay
   (dac_replay_psram / CMD_START_DAC_PSRAM) requires >= 17. */
uint8_t signal_engine_fpga_version(void);

/* Live-read + refresh the cached gateware version over SPI (reflects a runtime
   flash-ice40). Returns true iff the FPGA answered; leaves the cache intact on
   failure. Quiet — for `status`; use fpga_ping() for the verbose bring-up path. */
bool signal_engine_refresh_version(void);
/* What the boot self-test did about the iCE40 (passed, reloaded, rewrote its flash), for status. */
const char *ice40_boot_note(void);

/* Minimum gateware version whose SPI slave takes the link at SPI1 kernel / 64 (3.9 MHz; v52 moves
   MISO on the SCK rise and samples MOSI aligned with SCK).  Older gateware is clean only at /128.
   fpga_ping() and signal_engine_refresh_version() always talk at /128 first, then pick the rate
   from the version they read. */
#define SPI_FAST_LINK_MIN_GW  52u
/* Gateware from which a capture with ADC samples runs the LA at the full 12 MS/s (8 MS/s
   before: the PSRAM writer starved the ADC FIFO; command_handler_capture.c). */
#define DUAL_LA_FULL_RATE_MIN_GW  53u

/* Minimum gateware version that supports streaming DAC replay from PSRAM. */
#define DAC_DEEP_REPLAY_MIN_GW  17u

/* Minimum gateware version with the burst-granular PSRAM bus arbiter (>=v18): deep
   DAC replay and an ADC/LA capture can run CONCURRENTLY in disjoint regions, and the
   region map is LA@front / ADC@4MB / DAC floating from the top. */
#define CONCURRENT_PSRAM_MIN_GW  18u

/* Minimum gateware version with the capture-tied DAC auto-stop (>=v21, OP_SET_DAC_STOP_AFTER
   0x14): the iCE40 cuts a concurrently-running DAC a firmware-set number of 24 MHz clk cycles
   after a capture's hardware t0, so the captured window shows the DAC switch off at a
   sample-precise point.  Older gateware does not decode the opcode. */
#define DAC_CAPTURE_STOP_MIN_GW  21u

/* Minimum gateware version with RUNTIME capture region bases (>=v22, SET_CAPTURE_BASES
   0x32): the ADC (and LA) PSRAM region base is programmable so the firmware can pack
   DAC/ADC/LA zones dynamically to fit 8 MB (docs/tri-capture-unified-psram.md). */
#define CAPTURE_BASES_MIN_GW  22u

/* Minimum gateware with the deterministic CLOSED-LOOP DAC control engine (>=v23,
   START_DAC_LOOP 0x15 + DAC_PROBE 0x16): each tick the iCE40 reads the live ADC, indexes
   the LOAD_WAVE curve as a LUT, damps + clamps, and drives the DAC — a control loop that
   depends on the ADC, e.g. a solar-panel/MPPT emulator (docs/dac-control-loop.md). */
#define DAC_CONTROL_LOOP_MIN_GW  23u

/* Arm the control loop: load `curve` (16-bit LE, up to 2048 pts) as the transfer
   function, then run the loop with Q15 damping `k`, output clamp [vmin,vmax] and control
   period `tick_div` (clk48 cycles).  STOP with fpga_stop_dac / dac_stop.  Returns -2 on
   gateware < v23, -3 when the RUNNING IMAGE has no loop engine (see below). */
/* Before dac_loop_set_source / dac_loop_set_inmap for a new loop: stops a running one, so it does not run
   on the new input. The same returns. */
int      dac_control_loop_begin(void);
int      dac_control_loop_start(const uint8_t *curve, size_t curve_len,
                                uint16_t k_q15, uint16_t vmin, uint16_t vmax, uint16_t tick_div);
/* Live loop DAC output code (DAC_PROBE), for telemetry. */
uint16_t fpga_dac_loop_probe(void);

/* Minimum gateware with a SELECTABLE LOOP INPUT SOURCE (>=v29, DAC_LOOP_SRC 0x1A +
   DAC_LOOP_IN_PROBE 0x1B): the loop's input can be the live ADC (closed loop), a host-held
   FIXED value, or an internal per-tick SWEEP — the last two drive the curve OPEN-loop, with
   the ADC and the analog input path out of the picture, which is how the DAC/output side is
   validated on its own (docs/dac-control-loop.md). */
#define DAC_LOOP_SOURCE_MIN_GW  29u
/* Input conditioner + over-range trip (DAC_LOOP_INMAP 0x1C, STATUS bit 6). */
#define DAC_LOOP_INMAP_MIN_GW   30u

/* Select where the running (or next-armed) loop takes its input from.  `src` is a
   dac_loop_src_t (0 = ADC, 1 = fixed, 2 = sweep), `in_fixed` the fixed value / sweep start,
   `sweep_step` the per-tick increment.  Persistent across arms and settable WHILE ARMED — a
   running loop picks the new source up on its next tick, which is what lets a client step
   through curve points without re-arming or re-uploading the curve.  Returns 0, -2 on
   gateware < v29, -3 when the running image has no loop engine. */
int      dac_loop_set_source(uint8_t src, uint16_t in_fixed, uint16_t sweep_step);
/* Program the loop's input map (gateware >= v30).  Derive the arguments with
   dac_loop_inmap_derive() rather than computing them at a call site — it is the one place
   that composes the bench description with this board's ADC calibration.
   Returns 0, -1 SPI, -2 gateware too old, -3 wrong FPGA image. */
int      dac_loop_set_inmap(uint16_t in_zero, int16_t in_gain, uint16_t in_trip,
                            bool map_en, bool trip_en);
/* True when the loop has latched its over-range trip and parked the output at vmin. */
bool     fpga_dac_loop_tripped(void);

/* The input value the loop's LAST TICK indexed the curve with (DAC_LOOP_IN_PROBE).  In a
   fixed/sweep run there is no ADC in the path, so this — not ADC_PROBE — is the loop's
   input.  Returns 0 on gateware < v29 (compare signal_engine_fpga_version() against
   DAC_LOOP_SOURCE_MIN_GW to tell that apart from a genuine 0 input). */
uint16_t fpga_dac_loop_input(void);

/* FPGA_FEATURES (0x18) bits — which optional block the running warmboot image carries. */
#define FPGA_FEATURE_CONTROL_LOOP  0x01u
#define FPGA_FEATURE_DEEP_REPLAY   0x02u
#define FPGA_FEATURE_EMULATION     0x04u   /* v54: the sensor-emulation image (I2C/SPI targets, UART2) */
#define FPGA_FEATURE_JTAG          0x08u   /* v61: the JTAG master (loop and deep images, not emulation) */
#define FPGA_FEATURE_SWIM          0x10u   /* v62-v64: the SWIM master (deep image only); no image since v65 */
#define FPGA_FEATURE_BUS_MASTERS   0x20u   /* v65: SWD, the SPI master and the I2C master (loop and deep images;
                                              up to v64 every image had them and the bit reads 0) */
#define FPGA_FEATURE_STROBE        0x40u   /* v70: hard timing, the apply pulse on pin 48 (strobe_apply.v; every image) */
uint8_t  signal_engine_fpga_features(void);
/* The last FPGA_FEATURES reading, without an SPI read (gw_caps.h). */
uint8_t  signal_engine_fpga_features_cached(void);
/* The running image: 0 loop, 1 deep replay, 2 sensor emulation, -1 unknown. Reads FPGA_FEATURES
   over SPI (hw worker). */
int      signal_engine_image_kind(void);
/* "loop", "deep", "emulation", or "unknown" for any other value. */
const char *signal_engine_image_name(int kind);
/* The gateware version from which the emulation image exists (FPGA_FEATURES bit2). */
#define EMULATION_MIN_GW  54u

/* Is the CLOSED-LOOP engine actually present in the image that is running right now?
   The two swappable images report the SAME GATEWARE_VERSION (only FEATURES differs), so a
   version test alone does NOT tell them apart: on the deep-replay image dac_loop is not
   instantiated at all (top_v2.v ties dac_loop_mode48 to 0), and START_DAC_LOOP is accepted
   into a register that drives nothing — the loop would report "armed" and silently never
   drive the DAC (DAC_PROBE reads 0 forever).  Every closed-loop entry point gates on this.
   Reads FPGA_FEATURES live over SPI, so call it from the hw worker (heavy gate held). */
bool     signal_engine_has_control_loop(void);

/* iCE40 image switch (0=closed-loop, 1=deep-DAC-replay, 2=sensor emulation).  Despite the name
   this is not an SB_WARMBOOT: it quiesces the PSRAM masters, then loads the image from W25Q slot
   gw0/gw1/gw2 in SPI slave mode (ice40_load_image, ~80 ms, no flash write; retried once, then
   written to the config flash as before, ice40_reflash_image, ~2.4 s), then re-reads
   version/features and runs a 16-sample PSRAM-write selftest.  Returns 0 ok, -1 bad image number,
   -2 the image's W25Q slot is empty (nothing changed), -3 every load failed (falls back to
   image 0), -5 the PSRAM-write selftest failed on the new image (falls back to image 0).
   When the requested image already runs (CDONE high, a live FPGA_FEATURES read names it, the
   PSRAM write path works) it returns 0 at once and touches nothing (ice40_switch_plan): no flash
   write, no DAC stop. fpga_warmboot_ex(image, true, ...) reloads it anyway. *skipped (may be NULL)
   says which happened. */
int      fpga_warmboot(uint8_t image);
int      fpga_warmboot_ex(uint8_t image, bool force, bool *skipped);
/* The image the last switch loaded (0 after a restart: the iCE40 powers up with the loop image
   at offset 0). */
int      signal_engine_wanted_image(void);
/* After a reload from the config flash (it lands on loop), load the wanted image again from its
   slot; nothing when it is loop or already runs. Hw worker only. */
void     signal_engine_restore_wanted_image(void);

/* Bring every gateware PSRAM master (deep-replay reader / closed loop / capture writer) to a
   safe IDLE boundary before firmware grabs the shared quad bus for a runtime reflash or OTA.
   Stops the DAC and waits (bounded) for STATUS to report no DAC/capture busy + BUSY high, so
   a bus grab never lands mid-burst and wedges the arbiter/PSRAM.  Call BEFORE psram_bus_acquire
   on any runtime path that can race a live master (image swap, flash-ice40, OTA commit). */
void     signal_engine_quiesce_psram_masters(void);

/* DAC peak update rate on gateware up to v65 — clk48/(4+51) ~= 873 kS/s since the DAC divider floor
   of 4 (DAC_MIN_DIVIDER, DAC8554 frame timing; it was clk48/54 ~= 889 kS/s with the DAC8551 floor of
   3, and clk48/53 ~= 906 kS/s before that) — used as the bus-load term for a resident deep-DAC
   replay in the tri-capture bandwidth pre-check.  v66+ peaks at clk48/(4+63) ~= 716 kS/s; the
   older, higher figure is kept here as the safe upper bound for any gateware. */
#define DAC_MAX_RATE_HZ  873000u

/* Latch the runtime PSRAM capture bases into the iCE40 (0x32) for dynamic tri-capture
   zone allocation, and mirror them for read-back.  Call BEFORE arming CAPTURE; keeps the
   legacy fixed map on gateware < CAPTURE_BASES_MIN_GW.  LA is normally 0. */
int      fpga_set_capture_bases(uint32_t la_base, uint32_t adc_base);
uint32_t signal_engine_adc_cap_base(void);
uint32_t signal_engine_la_cap_base(void);   /* byte base of the LA capture region */

/* Re-sync the firmware's mirrors of gateware registers after a RECONFIGURATION (the fabric
 * resets them; the mirrors do not).  Called by ice40_reflash_image() — the single point every
 * reconfiguration passes through.  See the definition for the desync this fixes. */
void signal_engine_on_gateware_reconfigured(void);
uint32_t signal_engine_dac_resident_bytes(void);

/* Arm (or disarm) the capture-tied DAC auto-stop for the NEXT capture: the iCE40 will cut a
   concurrently-running DAC `us` microseconds into that capture (0 = disarm / leave it running).
   Call it right BEFORE arming the capture; a no-op on gateware < DAC_CAPTURE_STOP_MIN_GW. */
int fpga_set_dac_stop_after_us(uint32_t us);   /* 0, or <0 when the FPGA did not take it */

/* Minimum gateware with HARDWARE CO-TRIGGERED DAC START (>=v27, OP_DAC_ARM_ON_CAPTURE 0x19):
   defers the NEXT DAC start so it fires on the same cycle as the next capture's t0 — DAC sample 0
   == capture t0, sample-exact and jitter-free. Older gateware ignores the opcode (firmware falls
   back to the old sequential start, which the DAC free-runs at an arbitrary phase). */
#define DAC_COTRIG_MIN_GW  27u
/* Gateware >= v40 arms EVERY capture with CMD_CAPTURE (0x31): START_CAPTURE (0x20), LA_CAPTURE
   (0x69) and START_MEASURE (0x30) were retired from the iCE40 to free logic.  ADC-only and
   LA-only are CMD_CAPTURE with the other count 0; measure is DAC_ARM_ON_CAPTURE + START_DAC +
   CMD_CAPTURE (the co-trigger starts the DAC on the capture's t0, the same cycle MEASURE did).
   Older gateware keeps getting the old opcodes. */
#define CAPTURE_OPCODE_ONLY_MIN_GW  40u

/* LA CHANGE capture (v50): CMD_CAPTURE with la_div = LA_CHANGE_DIV samples at 48 MS/s and stores
   only the ticks where a channel changed, 3 bytes each; la_cnt is the duration in units of
   LA_CHANGE_UNIT_TICKS 48 MHz ticks.  Format in ice40/src/la_change_capture.v.  The gateware
   floor and la_change_divisor() are in la_rate.h. */
#define LA_CHANGE_DIV         0xFFFFu
#define LA_CHANGE_UNIT_TICKS  256u

/* Stage a co-trigger for the NEXT DAC start: after this, the following START_DAC / START_DAC_PSRAM
   latches its params (and, deep, primes its reader FIFO) but HOLDS the engine start until the next
   capture arm.  Returns true if armed (gw >= v27), false if the gateware can't co-trigger (caller
   then uses the sequential start).  Cancelled by fpga_stop_dac / dac_stop. */
bool fpga_dac_arm_on_capture(void);
/* Stop every fabric engine and release the LA pins: the iCE40 survives an MCU reset, so at boot
   it can still be running what the previous firmware session started. */
void signal_engine_fabric_to_idle(void);

/* Minimum gateware with GPIO_GET (0x43: the 12 live LA levels through a 2-flop synchroniser) and
   the CAPTURE TRIGGER (SET_TRIGGER 0x33 / TRIGGER_STATUS 0x34: an armed capture's producers wait
   in the fabric for rising/falling/high/low on one LA pin, and that cycle becomes t0 — for the
   DAC co-trigger and SET_DAC_STOP_AFTER too). */
#define GPIO_GET_MIN_GW         35u
#define CAPTURE_TRIGGER_MIN_GW  35u

/* Live LA levels, bit la-1.  0 ok, -1 SPI failure, -2 gateware < GPIO_GET_MIN_GW. */
int  fpga_gpio_get(uint16_t *levels);
/* Trigger for the NEXT capture arm (CAPTURE / LA_CAPTURE / START_CAPTURE): la 1..12, mode
   1 rising, 2 falling, 3 high, 4 low; mode 0 = off (la ignored).  It persists in the fabric until
   changed, so send mode 0 after every triggered capture.  0 ok, -1 bad args/SPI, -2 too old. */
int  fpga_set_trigger(unsigned la, uint8_t mode);
int  fpga_set_trigger_pre(unsigned la, uint8_t mode, bool pre);   /* flags bit0: pre-trigger window (gw >= v50) */
#define TRIGGER_STATUS_WAITING 0x01u   /* armed, condition not seen yet */
#define TRIGGER_STATUS_FIRED   0x02u   /* a triggered capture fired since the last arm */
#define TRIGGER_STATUS_LINES_LOW 0x04u /* v69: the module lines are low (fpga_module_lines_low) */
int  fpga_trigger_status(uint8_t *status);   /* 0 ok, -1 SPI, -2 too old */

/* MODULE LINES LOW (gateware >= MODULE_LINES_LOW_MIN_GW): DAC SCLK / DIN / SYNC and ADC SCLK / SDI /
   CNVST held low, both engines in reset (the CAPTURE_TEST ramp still runs).  For a module with
   no power (module_power.h): an FPGA load or reset makes them active again.
   fpga_module_lines_supported: pings and re-reads the version first: 0, -1 (the FPGA does not
   answer) or -2 (older gateware).
   fpga_module_lines_low: pings, sets it and reads it back: 0 = confirmed, -1 not, -2 low on older
   gateware (active there: 0, its lines always are). */
#define MODULE_LINES_LOW_MIN_GW 69u
int  fpga_module_lines_supported(void);
int  fpga_module_lines_low(bool low);
/* The free-running ADC converts slowly while no capture or control loop uses it (adc_idle.h). The
   worker calls this when nothing holds the instrument. */
void adc_idle_poll(void);
void adc_idle_reconfigured(void);   /* the gateware was loaded again: its reset rate, no loop */
#if defined(BENCHPOD_EMI_TEST)
void adc_idle_enable(bool on);   /* `emi adcidle on|off`; off = 400 kS/s all the time, as before */
bool adc_idle_enabled(void);
#endif
/* Push the in-flight capture's completion deadline out by `ms`: the trigger wait comes on top of
   the capture window.  Call right after the *_start() that set the deadline. */
void fpga_capture_extend_deadline_ms(uint32_t ms);
/* Abort a capture still waiting for its trigger: a count-0 re-arm (v35: an arm with no producer
   never waits), preceded by STOP_DAC when a co-triggered DAC start was staged for this capture
   (the abort is an untriggered t0 and would fire it), then trigger off. */
void fpga_capture_abort(void);

/* ---- gateware-derived feature set: ONE source of truth ----------------------
 * These flags are computed from the RUNNING iCE40 image (version + feature bits) and
 * were, until now, derived twice: once in cloud_client.c's `capabilities` announce and
 * once — implicitly, as a hardcoded literal — in command_handler.c's `status` reply.
 * The two drifted. `status` advertised only ["signal","gpio","power","swd","i2c_sensor" (since retired),
 * "uart","la"], so a client on a DIRECT LAN/serial connection could not see deep replay,
 * the control loop or the co-trigger AT ALL, while a cloud client saw all of them from
 * the announce. That made the SDK skip hardware tests for features the pod demonstrably
 * had (hwe2e TestHW_V2_DeepReplay / TestHW_V2_DacCotriggerPhaseLock pass on the very pod
 * whose `status` denied them), silently giving the direct transport thinner coverage than
 * the cloud one.
 *
 * Both emitters now call signal_engine_caps(), so a new feature is advertised on every
 * transport or on none. */
typedef struct {
    bool deep_replay;     /* deep DAC replay streams from PSRAM (past the BRAM cap) */
    bool control_loop;    /* in-fabric DAC control loop is present in the running image */
    bool cotrig;          /* HW co-triggered DAC start: DAC sample 0 lands on capture t0 */
    bool loop_sources;    /* selectable loop INPUT source (live ADC / held / sweep) */
    bool loop_input_map;  /* affine input conditioner in front of the loop curve */
    bool gpio_read;       /* GPIO_GET: live LA pin levels (gpio read, la_pins levels) */
    bool capture_trigger; /* SET_TRIGGER / TRIGGER_STATUS: triggered captures */
    bool spi_master;      /* SPI_ARM: SPI master on LA pins (spi_start / spi_xfer / spi_flash) */
    bool uart_frame;      /* UART_CONFIG parity + stop bits (uart_proxy_start parity, stop_bits) */
    bool emulation;       /* the sensor-emulation image (v54+) runs or is installed in slot gw2 */
} signal_engine_caps_t;

/* Fill *out with the running image's feature flags. Safe to call from any task. */
void signal_engine_caps(signal_engine_caps_t *out);

/* ---- deep-DAC PSRAM region bookkeeping (top-anchored, >=v18) ----
 * The waveform is staged at the TOP of PSRAM so an LA/ADC capture can use the space
 * below it.  Call _stage() once the total byte length is known (load_bin) to fix the
 * base; dac_replay_psram() then marks the region occupied; dac_stop() frees it. */
void     signal_engine_dac_psram_stage(uint32_t total_bytes);  /* fix base = TOP - bytes */
uint32_t signal_engine_dac_psram_base(void);                   /* byte base for stage + replay */
void     signal_engine_dac_psram_release(void);                /* region free again (dac_stop) */

/* Max LA (or ADC) samples that fit BELOW a resident deep-DAC waveform, 2 B/sample.
 * adc_in_capture=true bounds LA to the ADC region boundary (dual ADC+LA capture);
 * false lets LA use everything up to the DAC base (or the whole chip if none). */
uint32_t signal_engine_la_max_samples(bool adc_in_capture);
uint32_t signal_engine_adc_max_samples(void);

/* Stop DAC DMA output. */
/* 0; <0: the stop did not reach the FPGA. signal_engine_poll then stops it again until it does. */
int dac_stop(void);

/* ---- Quad DAC8554, analog v3r2 (dac_quad.h) ------------------------------------------------
 * DAC_CTRL (0x38) sets the control byte of the 24-bit DAC frame: the channel every DAC start
 * streams to, and one-off frames to any channel.  All of these are no-ops (or -1) unless
 * dac_quad_present(). */
#define DAC_CTRL_MIN_GW  49u

/* Point the DAC at the path's channel and park the voltage channel(s) it leaves; called by
   analog_path_set.  0 ok, <0 SPI failure or gateware older than DAC_CTRL_MIN_GW. */
int  dac_quad_route(analog_path_t path);
/* One frame: channel ch (DAC_QUAD_A..D) to code.  Waits until it went out. */
int  dac_quad_write(int ch, uint16_t code);
/* The 4-20 mA output (channel D), leaving the voltage outputs alone. */
int  dac_quad_current_out(uint16_t code);
/* The channel streams and held levels go to (DAC_QUAD_NONE when the analog path is off). */
int  dac_quad_channel(void);
/* The +-12 V output's (channel C's) held code: true when it holds *code, false after a stream
   played on it or before the boot park (dac_quad.h, the ADC low range). */
bool dac_quad_c_level(uint16_t *code);
/* Timed sequences (seq_split_pod.c): can a held level go out as one DAC_CTRL frame from a prepared
   frame?  0 yes, 1 no DAC8554 or gateware without DAC_CTRL, 2 the module is off or its DAC pins do
   not match, 3 a DAC stream is playing (STATUS; skipped when idle_known).  Reads STATUS over SPI. */
int  dac_quad_hold_ready(bool idle_known);
/* After such a frame went out (the post step): the state dac_quad_hold records. */
void dac_quad_hold_note(int ch, uint16_t code);
/* A stimulus on a DAC output (timed sequences, phase 5c-2b). stream_note: a prepared start frame went out on channel ch
   (the post step): the state quad_stream_ctrl records. plan: the rate a BRAM replay plays at for `rate` S/s asked (*rate),
   the START_DAC divider on the wire and the DAC_CTRL SCLK flags (0: gateware without the switch); 0, -1 no DAC8554 or
   gateware without DAC_CTRL, -2 the module is off, -3 a DAC waveform or the control loop runs (STATUS). load: n 16-bit
   codes into the waveform memory (the DAC is idle: plan said so); 0 or <0. */
void dac_quad_stream_note(int ch);
int  dac_stim_plan(double *rate, uint16_t *div_wire, uint8_t *sclk);
int  dac_stim_load(const uint16_t *codes, unsigned n);
/* At boot, as soon as the iCE40 can drive the DAC: park the three voltage outputs. */
void dac_quad_boot(void);

/* PSRAM blocking capture: the iCE40 streams `samples` 16-bit samples into the
   external PSRAM, then the MCU reads them back over its own XSPI.  Spins until
   done; use the start/poll pair below from an event loop instead.  Returns 0 on
   success. */
int  adc_capture_psram(uint16_t *out16, size_t samples, float sample_rate_hz);

/* v2 unified capture: arm the ADC and raw 12-ch LA producers TOGETHER (one
   trigger, shared t0) and read both PSRAM regions back.  adc_count==0 => ADC not
   captured; la_count==0 => LA not captured.  out_adc receives adc_count 16-bit ADC
   samples; out_la receives la_count 16-bit LA words (low 14 bits = LA1..LA14);
   either out may be NULL if its count is 0.  Dividers are in 24 MHz clk ticks.
   Blocking; returns 0 on success, -1 on error/timeout/overflow. */
int  fpga_dual_capture(uint16_t *out_adc, uint16_t adc_count, uint16_t adc_div,
                       uint16_t *out_la,  uint16_t la_count,  uint16_t la_div);
/* Async form of fpga_dual_capture for the streaming server path: arm then poll.
   Counts are 24-bit (deep ADC + deep LA, gateware >= 16); dividers stay 16-bit. */
int  fpga_dual_capture_start(uint32_t adc_count, uint16_t adc_div,
                             uint32_t la_count, uint16_t la_div);
/* Small/legacy monolithic read-back into caller RAM (bounded by ADC_MONO_BUF_SAMPLES);
   deep captures use the chunked fpga_capture_psram_* path below instead. */
int  fpga_dual_capture_poll(uint16_t *out_adc, uint16_t adc_count,
                            uint16_t *out_la,  uint16_t la_count);
/* Rate-based async arm; returns the achieved ADC/LA sample rates in Hz. */
int  fpga_dual_capture_start_hz(uint32_t adc_samples, float adc_req_hz,
                                uint32_t la_samples, float la_req_hz,
                                float *adc_rate_hz, float *la_rate_hz);

/* ---- Deep unified capture: CHUNKED PSRAM read-back (no whole-capture SRAM buffer).
   After fpga_dual_capture_start[_hz](), poll fpga_capture_psram_wait() until it
   returns 1 (CAP_DONE — it drains the writer and GRABS+HOLDS the shared bus).  Then
   stream the combined result out chunk-by-chunk with fpga_capture_psram_read16():
   global sample indices [0, adc_samples) come from the ADC region, the rest from the
   LA region — matching the old combined "ADC then LA, all 16-bit" wire format the
   server splits at adc_samples.  Call fpga_capture_psram_release() when done.  This
   is the deep-ADC analogue of the fpga_la_psram_* trio. */
int  fpga_capture_psram_wait(void);
/* true = the ADC no-write sentinel survived => the iCE40 never wrote the ADC region
   (capture datapath/timing fault, NOT the analog ADC).  Bus must be held. */
bool fpga_capture_adc_sentinel_survived(void);
/* Read `n` 16-bit samples starting at global `sample_index` into out16, spanning the
   ADC region then the LA region at the `adc_samples` boundary.  The caller (bulk
   sender) must clamp a chunk so it does NOT straddle the boundary.  Bus held. */
int  fpga_capture_psram_read16(size_t sample_index, uint16_t *out16, size_t n,
                               size_t adc_samples);
/* Release the shared bus after the chunked read-back is complete. */
void fpga_capture_psram_release(void);

/* ---- v2 (PSRAM) NON-BLOCKING capture/measure --------------------------------
   The iCE40 captures autonomously into PSRAM, so the MCU need not spin while it
   runs.  *_start() arms the iCE40 (hands it the shared bus) and returns at once;
   poll repeatedly with adc_capture_psram_poll() until it reports completion.
   This keeps the network task servicing lwIP while a capture is in flight.

   adc_capture_psram_start: arm an ADC-only capture of `samples` 16-bit samples.
   measure_psram_start:     arm a phase-locked DAC waveform + ADC capture.  The
                            DAC plays one period of `waveform` across the capture
                            window (the v2 gateware ties the DAC period to the
                            capture count for MEASURE), at `freq` (or the forced
                            sample rate if sample_rate_hz > 0).
   adc_capture_psram_poll:  1 = done (out16 holds `samples` LE uint16), 0 = still
                            running, -1 = timeout / read-back error.
   Both *_start() return 0 when armed, -1 on bad params / non-v2 gateware. */
int adc_capture_psram_start(size_t samples, float sample_rate_hz);
uint32_t adc_capture_psram_rate_hz(void);   /* the rate the last one runs at, S/s */
/* Timed sequences (a bounded adc_read): the capture command of ADC_SEQ_SAMPLES at the default rate as one
   FPGA frame ([n][cmd][args]; 0 when the analog module is off), and what adc_capture_psram_start does
   before it (sentinel, bus handover, deadline): adc_seq_arm runs unmasked before the step's window, the
   frame in it, adc_capture_psram_poll after. */
#define ADC_SEQ_SAMPLES 16u
unsigned adc_seq_frame(uint8_t out[12]);
int      adc_seq_arm(void);   /* 0, or -1 = the gateware could not be set up: send no frame */
/* adc_capture_psram_poll for a timed sequence's read: its settle spun on the sequence clock (20 us), not a sleep. */
int      adc_capture_seq_poll(uint16_t *out16, size_t samples);
int measure_psram_start(const char *waveform, float freq, uint8_t amplitude,
                        uint8_t offset, size_t samples, float sample_rate_hz);
int adc_capture_psram_poll(uint16_t *out16, size_t samples);

/* Blocking v2 measure (DAC waveform + ADC->PSRAM): measure_psram_start() then
   spin until done, stopping the DAC at the end.  For the synchronous SCPI path;
   the JSON path uses the start/poll pair so it never blocks the net task. */
int measure_psram(uint16_t *out16, const char *waveform, float freq,
                  uint8_t amplitude, uint8_t offset, size_t samples,
                  float sample_rate_hz);

/* True once the SPI1 GPDMA channels inited OK (big transfers use DMA). */
bool signal_engine_dma_active(void);

/* SPI-clock diagnostics: set SCK live (div = 128 or 256; faster clocks exceed the gateware's
   MOSI sampling and are refused; returns SCK Hz or 0),
   and loop-test read reliability at the current clock (prints CLEAN/CORRUPT). */
uint32_t signal_engine_spi_set_prescaler(uint32_t div);
void     signal_engine_spi_diag(int n);

/* Direct-over-SPI ADC read (CMD_ADC_PROBE): live sample with NO PSRAM/CDC in the
   path.  _diag reads n samples + prints min/max/span (STATIC vs VARYING). */
int      signal_engine_adc_spi(uint16_t *out);
void     signal_engine_adc_spi_diag(int n);

/* ADC->PSRAM capture-path self-test (CMD_CAPTURE_TEST): the iCE40 streams a known
   replicated 8-bit counter through the real capture datapath (writer + PSRAM +
   read-back).  _selftest returns 0=PASS / -1=FAIL (first bad index in *bad_idx),
   distinguishing an iCE40 capture/timing fault from an actual ADC problem. */
int      signal_engine_capture_test_mode(int mode);   /* 0=ADC 1=ramp@24MHz 2=ramp@48MHz */
int      signal_engine_capture_selftest(int n, int *bad_idx);
/* The same with its console lines at lv (debug when the caller reports the outcome itself). */
int      signal_engine_capture_selftest_at(bp_log_level_t lv, int n, int *bad_idx);

/* Test STM32 writes and the FPGA capture ramp without forcing PSRAM CE. */
void     psram_boot_selftest(void);

/* Cached psram_boot_selftest result, surfaced on the console 'status' line. */
#define PSRAM_ST_NOT_RUN           (-1)
#define PSRAM_ST_OK                0
#define PSRAM_ST_STM32_FAIL        1
#define PSRAM_ST_ICE40_WRITE_FAIL  2
int          psram_selftest_result(void);   /* one of PSRAM_ST_* */
const char  *psram_selftest_str(void);       /* human-readable for 'status' */
bool         signal_engine_psram_operable(void);        /* status.psram_ok — true iff last selftest passed */
void         signal_engine_psram_report_wedge(void);    /* mark inoperable after a runtime capture wedge */
void         psram_boot_selftest_with_recovery(void);   /* boot selftest + auto-reflash the iCE40 on fault */

/* ---- Diagnostics — exposed for console debug commands ---------------------*/

/* Send a SPI PING to the FPGA, retry up to attempts times.  Logs each attempt
   on UART1.  Returns 0 if any attempt got the expected 0xA5 reply, -1 if all
   attempts failed.  When 0 is returned, *out_version (if non-NULL) is filled
   in by an immediate follow-up VERSION read. */
int fpga_ping(int attempts, uint8_t *out_version);

/* Read the FPGA STATUS byte over SPI.  Returns 0 on plausibly-valid response
   (top 5 bits clear), -1 on garbage (top 5 bits set indicates miswired MISO).
   *out_status is always written.  Useful as a "is the link still alive?" probe
   from the console after init. */
int fpga_status_read(uint8_t *out_status);

/* Hold the DAC at one 16-bit code (loaded as a 1-sample waveform): dac_set, dac_out,
   current_out, the dac_limits park and the DMM calibration.  divider selects the DAC clock rate
   (sample_rate = FPGA_HFOSC_HZ / divider).  Use a large divider (e.g. 240 → 100 kHz) when
   debugging with a 24 MS/s logic analyzer that can't resolve 12 MHz cleanly.
   dac_stop() halts it. */
int dac_set_constant16(uint16_t code, uint32_t divider);

/* Single-sample ADC capture.  Returns the byte the ADC pins are showing
   after one capture cycle (subject to ADC chip pipeline delay).  Useful
   paired with dac_set_constant16() to verify the analog DAC→ADC path with
   no waveform sequencing involved.
   Returns 0 on success, -1 on timeout. */
int adc_probe_one(uint8_t *out_value);

/* ===========================================================================
 * Logic-Analyzer (LA) GPIO bank — bidirectional pins owned by the iCE40.
 *
 * The stepper pulse generator and the SWD bit-bang engine used to run on the
 * RP2350's PIO driving RP-native GPIOs.  They now run inside the FPGA gateware
 * (stepper_engine.v / swd_engine.v) driving the FPGA's LA bank, and the RP just
 * issues high-level commands over SPI.  The host addresses pins by 1-based LA
 * channel index (LA1..LA14); the firmware maps LA<n> → FPGA la[n-1].  See
 * docs/API.md and ice40/README.md for the channel→pin table.
 * ========================================================================== */

#define LA_CHANNEL_MIN       1u
#define LA_CHANNEL_MAX       14u

/* A command did not reach the FPGA (the SPI transfer failed).  From the pin, step, arm, SPI and UART
   calls below; an arm that returns it leaves the engine disarmed. */
#define FPGA_ERR_LINK        (-5)

/* Stepper bounds (LA_STEP_*): la_pins.h. */
#include "la_pins.h"

/* Drive an LA channel: mode 0 = low, 1 = high, 2 = high-Z.
   Returns 0 on success, -1 if channel is outside LA1..LA14, FPGA_ERR_LINK. */
int fpga_la_set(unsigned channel, int mode);

/* Drive the iCE40 onboard status LEDs: bit0 = green, bit1 = yellow,
   bit2 = red.  Visual indicator only. */
void fpga_set_led(uint8_t mask);

/* Start a non-blocking step train on an LA channel: `steps` pulses, each high
   for delay_us then low for delay_us (a full step period is 2*delay_us).  The
   FPGA runs the train autonomously.
   Returns 0 on success, -1 bad channel, -2 a step train is already running,
   -3 steps == 0 or > LA_STEP_MAX_STEPS,
   -4 delay_us outside [LA_STEP_MIN_DELAY_US, LA_STEP_MAX_DELAY_US]. */
int fpga_la_step(unsigned channel, uint32_t steps, uint32_t delay_us);   /* FPGA_ERR_LINK: the command failed on the way, the train may run */

/* True while a step train is running (the FPGA's STATUS STEP_BUSY bit), and when the status could not
   be read: the train may still run, so its pins stay taken. */
bool fpga_la_step_busy(void);

/* The LA I/O-bank voltage (la_vccio_*, la_io_*, LA_VCCIO_*) is la_io.h. */

/* ---- SWD over the FPGA (OpenOCD remote_bitbang offloaded to gateware) ------
   swclk/swdio are LA channels (1..12).  nRESET is NOT an LA channel any more:
   rev3 gave the pod a dedicated /NRST_CONTROL pin (PF4 -> J1 pin 22), and
   swd_ll_nreset() drives that instead of the gateware — see nrst_ctrl.h.
   These mirror the old swd_probe_* API so command_handler/console need minimal
   changes. */
int  fpga_swd_arm(unsigned swclk, unsigned swdio);
void fpga_swd_disarm(void);
bool fpga_swd_armed(void);

/* Main-loop hook: auto-disarm a silent SWD session after an inactivity timeout
   (backstop for a wedged session whose TCP close never fired). */
void fpga_swd_poll(void);

/* Feed raw remote_bitbang bytes: forwards wire-driving bytes to the FPGA and
   reads sample replies back.  Drop-in for the old swd_probe_feed():
   stops WITHOUT consuming at '{' (sets *exit_to_json); consumes 'Q' (sets
   *quit); each 'c' sample appends an ASCII '0'/'1' to `reply` (capped at
   reply_cap so the caller can flush and resume).  Returns bytes consumed;
   *reply_len, *exit_to_json and *quit are always written. */
size_t fpga_swd_feed(const uint8_t *in, size_t len,
                     char *reply, size_t reply_cap, size_t *reply_len,
                     bool *exit_to_json, bool *quit);
/* fpga_swd_feed, but reply[i] is exactly the i-th 'c' sample. fpga_swd_feed hands back
   SWD_READ's raw reply, whose byte 0 is repeated (swd_ll's ack_lead absorbs it): every sample
   one slot late. The pin programmers (prog_wire.c) need the exact samples. */
size_t fpga_swd_feed_exact(const uint8_t *in, size_t len,
                           char *reply, size_t reply_cap, size_t *reply_len,
                           bool *exit_to_json, bool *quit);

/* ---- SPI master over the FPGA (gateware >= SPI_MASTER_MIN_GW) ---------------
   The SWD engine's second job: SCK/MOSI/MISO/CS on four LA channels (1..14), so an SWD
   session and an SPI session exclude each other (both return -2 while the other is armed).
   The shifter clocks at 24 MHz / (2 * half): half 2..63 = 6 MHz .. 190 kHz.  CS starts
   released (driven high); fpga_spi_cs() asserts it around a transaction. */
#define SPI_MASTER_MIN_GW   45u   /* v45: bytes go out bit 0 first (fpga_spi_xfer reverses) */
#define SPI_MODES12_MIN_GW  55u   /* v55: SPI modes 1 and 2 (SPI_ARM flags bit 1 inverts SCK) */
#define I2C_MASTER_MIN_GW   55u   /* v55: the I2C master (SPI_ARM flags bit 2, i2c_master.v) */
#define JTAG_MIN_GW         61u   /* v61: the JTAG master (SPI_ARM flags bit 3, jtag_seq.v; FPGA_FEATURE_JTAG) */
#define SWIM_MIN_GW         62u   /* v62: the SWIM master (SPI_ARM flags bit 4, swim_engine.v; FPGA_FEATURE_SWIM).
                                     Constants only for now: the STM8 flash protocol follows. */
#define SWD_QUEUE_MIN_GW    45u
#define BUS_MASTERS_SPLIT_MIN_GW 65u  /* v65: the emulation image has no bus masters (FPGA_FEATURE_BUS_MASTERS) */
#define ADC_DECIM_MIN_GW    79u   /* v79: ADC_DECIM, a capture stores one of every n conversions (loop image) */
#define ADC_RATE_MIN_GW     79u   /* v79: ADC_RATE, the free-running ADC's rate without a capture (every image) */
#define EMU_SPI_SINCE_MIN_GW 79u  /* v79: the SPI target's I2C_STATUS flags EMU_ST_CS_SEEN and EMU_ST_WRAPS */
#define CAPTURE_CRC_MIN_GW  80u   /* v80: CAPTURE_CRC_ADC / _LA, the checksums of what a capture stored (cap_crc.h) */
#define STROBE_MIN_GW       70u   /* v70: STROBE_ARM / STROBE_STATUS / STROBE_EDGE, FPGA_FEATURE_STROBE */
#define STROBE_EDGE_BUSY_MIN_GW 71u   /* v71: STROBE_EDGE bit 6 keeps the edge's timestamp, BUSY shows the latch */

/* ---- SWD transfer queue (gateware >= SWD_QUEUE_MIN_GW; the SWD engine must be armed) ----
   See swd_ll_batch() for the layer on top. */
#define SWDQ_BYTES_MAX      511u    /* queue bytes per run: 1 per read, 5 per write. Not the queue's 512: the
                                       consumed count is 9 bits, so a run stopped by its 512th byte
                                       read 0 consumed, and all its writes went out again */
#define SWDQ_READS_MAX      128u    /* reads per run: 4 reply bytes each */
#define SWDQ_FLAG_BUSY      0x01u
#define SWDQ_FLAG_STOPPED   0x02u
#define SWDQ_FLAG_PERR      0x20u
int fpga_swdq_config(unsigned half, unsigned idle_cycles);
/* Queue q[0..len) and wait until the engine is idle.  0 ok: *consumed = queue bytes the engine
   took (a stopped transfer took its request byte only), *flags as SWD_QSTATUS reports them;
   -1 not armed or bad args; -2 the engine never went idle. */
int fpga_swdq_run(const uint8_t *q, size_t len, uint16_t *consumed, uint8_t *flags);
/* The first n reply bytes of the last run (4 LE per read). */
int fpga_swdq_read(uint8_t *buf, size_t n);
#define SPI_XFER_MAX        512u    /* bytes per fpga_spi_xfer: the gateware queue */
#define SPI_HALF_MIN        2u
#define SPI_HALF_MAX        63u

/* Half-period (in 24 MHz clk) for a requested SCK rate, rounded to the next slower rate
   and clamped to SPI_HALF_MIN..MAX; and the rate a half gives. */
unsigned fpga_spi_half_for_hz(uint32_t hz);
uint32_t fpga_spi_hz_for_half(unsigned half);

/* 0 ok; -1 bad channel (out of range or two roles on one pin); -2 SWD or SPI already armed;
   -3 gateware too old.  mode is 0..3 (1 and 2 need gateware v55). */
int  fpga_spi_arm(unsigned sck, unsigned mosi, unsigned miso, unsigned cs,
                  unsigned half, unsigned mode);
void fpga_spi_disarm(void);
bool fpga_spi_armed(void);
void fpga_spi_cs(bool asserted);
/* Shift tx[0..n) out and store what came back in rx (may be NULL); n <= SPI_XFER_MAX.  CS is
   not touched.  0 ok; -1 bad args / not armed; -2 the engine never went idle; -3 the engine
   is no longer armed (the gateware was reconfigured). */
int  fpga_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t n);
/* Its second half, after the SWD_FEED frame (a timed sequence writes that frame itself): wait for the
   engine, then read rx (NULL: no read-back). Same returns. */
int  fpga_spi_finish(uint8_t *rx, size_t n);

/* ---- I2C master over the FPGA (gateware >= I2C_MASTER_MIN_GW) ----------------
   The SWD engine's third job, open drain on two LA channels (1..14); excludes SWD and SPI.  The
   tokens (I2C_TOK_*) and their replies are in signal_engine.c's section comment. */
#define I2C_TOK_START       1u
#define I2C_TOK_STOP        2u
#define I2C_TOK_WRITE       3u      /* followed by the data byte; replies {0, nack} */
#define I2C_TOK_READ_ACK    4u      /* replies the byte */
#define I2C_TOK_READ_NACK   5u
#define I2C_QUEUE_MAX       512u    /* token bytes per run, and reply bytes */
#define I2C_HALF_MIN        13u     /* ~923 kHz: tLOW 0.54 us (fast-mode plus >= 0.5 us) */
#define I2C_HALF_400K       33u     /* ~364 kHz: tLOW 1.38 us (fast mode >= 1.3 us) */
#define I2C_HALF_100K       120u    /* 100 kHz: tLOW 5 us (standard mode >= 4.7 us) */
#define I2C_HALF_MAX        127u    /* ~94 kHz */
unsigned fpga_i2c_half_for_hz(uint32_t hz);
uint32_t fpga_i2c_hz_for_half(unsigned half);
/* 0 ok; -1 bad channel; -2 SWD, SPI or I2C already armed; -3 gateware too old. */
int  fpga_i2c_arm(unsigned sda, unsigned scl, unsigned half);
void fpga_i2c_disarm(void);
bool fpga_i2c_armed(void);
/* Run tok[0..n) and read the first nreply reply bytes into reply, which must hold nreply + 1.  0 ok (*arb_lost says whether the master
   lost arbitration and stopped); -1 bad args / not armed; -2 not done within timeout_us (a target
   holds SCL low); -3 the engine is no longer armed (gateware reconfigured); -4 no FPGA answer. */
/* fpga_i2c_run's second half, after the SWD_FEED frame (a timed sequence writes it): same returns. */
int  fpga_i2c_finish(uint8_t *reply, size_t nreply, uint32_t timeout_us, bool *arb_lost);
int  fpga_i2c_run(const uint8_t *tok, size_t n, uint8_t *reply, size_t nreply, uint32_t timeout_us,
                  bool *arb_lost);

/* ---- JTAG master over the FPGA (gateware >= JTAG_MIN_GW and FPGA_FEATURE_JTAG) ----------------
   The SWD engine's fourth job: TCK/TMS/TDI out and TDO in on four LA channels (1..14); excludes
   SWD, SPI and I2C.  TCK = 24 MHz / (2 * half), half SPI_HALF_MIN..MAX.  The queue holds
   DAP_JTAG_Sequence sequences (see jtag_ll.h for the layer that splits and aligns them). */
#define JTAG_QUEUE_MAX      512u    /* sequence bytes per run, and TDO reply bytes */
/* 0 ok; -1 bad channel; -2 SWD, SPI, I2C or JTAG already armed; -3 not in this gateware/image. */
int  fpga_jtag_arm(unsigned tck, unsigned tms, unsigned tdi, unsigned tdo, unsigned half);
int  fpga_jtag_set_half(unsigned half);
void fpga_jtag_disarm(void);
bool fpga_jtag_armed(void);
/* Run q[0..n) (whole sequences) and read the first nreply TDO bytes.  0 ok; -1 bad args / not
   armed; -2 not done in time; -3 the engine is no longer armed (gateware reconfigured); -4 no
   FPGA answer. */
int  fpga_jtag_run(const uint8_t *q, size_t n, uint8_t *reply, size_t nreply);
/* Arm again on the same pins (releases both lines, clears the arbitration flag). */
int  fpga_i2c_recover(unsigned sda, unsigned scl, unsigned half);

/* ===========================================================================
 * Emulated sensors: the emulation image's blocks are in fpga_emu.h (sensor_mgr.c drives them).
 * ========================================================================== */

/* ---- deep multi-channel LA capture into PSRAM ----------------------------
   The iCE40 streams `samples` 14-channel LA samples (2 little-endian bytes each:
   byte 2k = LA1..LA8, byte 2k+1 = {00,LA9..LA14}) straight into the shared PSRAM, so the depth
   is bounded by PSRAM (up to LA_PSRAM_MAX_SAMPLES) rather than the 4 KB trace
   buffer.  The MCU reads the region back over its own XSPI in chunks.  Mirrors
   the async ADC PSRAM capture: arm with _start(), poll _wait() (it grabs the
   shared bus on completion), then read chunks with fpga_la_psram_read() and
   release the bus with fpga_la_psram_release() when done. */
/* 24-bit gateware sample count + streaming read-back => the LA capture can fill the
   whole LA PSRAM region.  Derived from the gateware map in fpga_config.h so it can
   never drift from the bases: (0x800000 - FPGA_PSRAM_LA_BASE) / 2 = 2,097,152 samples
   with the current 4 MB ADC / 4 MB LA split. */
#define LA_PSRAM_MAX_SAMPLES FPGA_LA_PSRAM_MAX_SAMPLES

/* Arm a deep LA→PSRAM capture of `samples` samples at sample_rate_hz (0 = max).
   The sample rate is clamped so the writer keeps up (see the .c).  Hands the
   shared bus to the iCE40.  Returns 0, or -1 (no v2>=8 gateware / bad count). */
int fpga_la_capture_psram_start(size_t samples, float sample_rate_hz, float *actual_hz);
/* la_change_divisor() for the running gateware: 0 = the raw path. */
uint32_t signal_engine_la_change_divisor(float sample_rate_hz);
/* Arm a change capture of `samples` at 48 MHz / k after t0 (gateware >= v50); `pre` = SET_TRIGGER
   asked for a pre-trigger window.  -1 when it can't (it then leaves the fabric idle). */
int fpga_la_change_start(size_t samples, uint32_t k, bool pre);
/* capture_dual with the LA as a change capture (gw >= v50): the LA region ends at the ADC base. */
int fpga_dual_change_start(uint32_t adc_count, float adc_req_hz, size_t la_samples, uint32_t k,
                           float *adc_rate_hz);
/* The ring keeps at most this much pre-trigger stream (PRE_WORDS = 8192 words of 6 bytes). */
#define LA_CHANGE_PRE_BYTES  (8192u * 6u)
/* The last change capture's duration in 256-tick units. */
uint32_t signal_engine_la_change_units(void);
/* Wait for a change capture: 1 = done, bus held (CAP_OVF is not a failure, see
   signal_engine_last_cap_overflowed), 0 = running, -1 = timeout / iCE40 not answering. */
int fpga_la_change_wait(void);
/* The last capture that ended failed on CAP_OVF (a full buffer), not a timeout. */
bool signal_engine_last_cap_overflowed(void);
/* The last small capture failed because its samples are not the ones the FPGA stored (BP0129). */
bool signal_engine_last_cap_corrupted(void);
/* A timed sequence's capture (seq_cap.h): before and after the run's own CMD_CAPTURE write. */
int  fpga_seq_capture_arm(uint32_t adc_count, uint32_t la_count);   /* 0, or -1 = not armed */
void fpga_seq_capture_started(uint32_t adc_count, uint32_t adc_div, uint32_t la_count, uint32_t la_div);

/* Poll an armed capture.  Returns 1 = done (the shared bus has been ACQUIRED for
   the MCU; read it back then release), 0 = still capturing, -1 = timeout. */
int fpga_la_capture_psram_wait(void);

/* Read `n` bytes of the captured trace back from PSRAM at `offset` (bus must be
   held — i.e. after _wait() returned 1).  Returns 0 on success. */
int fpga_la_psram_read(uint32_t offset, uint8_t *buf, uint32_t n);

/* Release the shared bus back to the iCE40 after the read-back is complete. */
void fpga_la_psram_release(void);

/* ===========================================================================
 * UART proxy — FPGA-backed soft UART (8N1) on two LA channels.
 *
 * The FPGA serialises/deserialises frames on the chosen LA channels; this
 * firmware pushes TX bytes and drains RX bytes over SPI and bridges them to the
 * console (`uart-proxy`) or a TCP client (`uart_proxy_start`).  RX/TX are
 * 1-based LA channel indices (LA1..LA14).
 * ========================================================================== */

/* Soft-UART RX FIFO depth (uart_engine.v). rx_avail is a 9-bit count in [0, 256];
   any larger value is a bogus SPI read (floating MISO / unresponsive FPGA) and must
   never be treated as real data — see fpga_uart_status/read. */
#define FPGA_UART_RX_FIFO       256u

/* Validate a raw CMD_UART_STATUS rx_avail count. A plausible FIFO count is
   <= FPGA_UART_RX_FIFO; a floating MISO / unresponsive FPGA reads 0xFFFF, which must
   be rejected so fpga_uart_read doesn't flood 0xFF at the client. Returns true and
   (when out != NULL) writes the count when plausible. Pure — unit-tested. */
static inline bool fpga_uart_avail_ok(uint16_t raw_avail, uint16_t *out) {
    if (raw_avail > FPGA_UART_RX_FIFO) return false;
    if (out) *out = raw_avail;
    return true;
}

/* CMD_UART_STATUS flag bits (the `flags` byte from fpga_uart_status). */
#define UART_STATUS_TX_FULL     (1u << 0)
#define UART_STATUS_TX_EMPTY    (1u << 1)
#define UART_STATUS_RX_OVERFLOW (1u << 2)
#define UART_STATUS_ARMED       (1u << 3)
#define UART2_STATUS_TX_FULL    (1u << 4)   /* v48..v53: UART2, the TX-only second UART */
#define UART2_STATUS_TX_EMPTY   (1u << 5)
#define UART2_STATUS_ARMED      (1u << 6)
#define UART_STATUS_RX_FRAME_ERR (1u << 7)  /* v52+: sticky, a stop bit read low (byte dropped) */

/* UART frame format (gateware >= UART_FRAME_MIN_GW): UART_CONFIG flags bits 1..3.  0 = 8N1, the
   only format before v56.  The receiver checks the parity bit and the first stop bit. */
#define UART_FRAME_MIN_GW       56u
#define UART_FRAME_PARITY       (1u << 1)   /* a parity bit after the 8 data bits */
#define UART_FRAME_ODD          (1u << 2)   /* odd parity (with UART_FRAME_PARITY), else even */
#define UART_FRAME_STOP2        (1u << 3)   /* two stop bits */
/* Half duplex (gateware >= UART_HALFDUPLEX_MIN_GW): flags bit 4.  TX goes open drain (0 drives the
   line low, 1 releases it to the pull-up), RX may be the TX channel itself, and RX ignores the line
   while TX sends a frame, so the pod does not read back its own bytes.  For one-wire UARTs. */
#define UART_HALFDUPLEX_MIN_GW  57u
#define UART_FRAME_HALFDUPLEX   (1u << 4)
/* RS-485 DE (gateware >= UART_DE_MIN_GW): flags bit 5 drives a transceiver's DE + /RE on the LA
   channel in the rx_ch byte's high nibble, active from before the first start bit to the end of
   the last stop bit; bit 6 makes it active low.  fpga_uart_config_de sets them. */
#define UART_DE_MIN_GW          58u
#define UART_FRAME_DE           (1u << 5)
#define UART_FRAME_DE_INV       (1u << 6)
/* UART_CONFIG2 (gateware >= UART_CONFIG2_MIN_GW): UART_CONFIG with [ext][de_ch] in front, so DE's
   channel has its own byte; ext carries the TX gap below (v78; 0 before).  fpga_uart_config_de sends it on v60+ and UART_CONFIG on older gateware. */
#define UART_CONFIG2_MIN_GW     60u
/* TX inter-byte gap: idle time after the stop bit(s) of each sent byte, for a receiver that needs
   time between bytes (a boot ROM at a low clock, a console that polls its UART).  The gateware
   (>= UART_TX_GAP_MIN_GW) times up to UART_TX_GAP_BITS_MAX bit times itself: UART_CONFIG2's ext bits
   0..5.  A longer gap, or any gap on older gateware, is paced by fpga_uart_tx_pump() instead, one
   byte at a time: never shorter than asked, longer by up to a poll pass. */
#define UART_TX_GAP_MIN_GW      78u
#define UART_TX_GAP_BITS_MAX    63u
#define UART_TX_GAP_US_MAX      1000000u
/* The gap of at least `us` microseconds in bit times at `baud`, rounded up.  Pure. */
static inline uint32_t fpga_uart_gap_bits(uint32_t us, uint32_t baud) {
    uint64_t b = ((uint64_t)us * baud + 999999u) / 1000000u;
    return b > 0xFFFFu ? 0xFFFFu : (uint32_t)b;
}
/* Paced by the pump: microseconds from handing a byte to the idle shifter to the earliest next one:
   the frame, a bit time for the shifter to start, and the gap.  Pure. */
static inline uint32_t fpga_uart_pace_us(uint32_t gap_us, uint32_t baud, uint8_t frame) {
    uint32_t bits = 11u + ((frame & UART_FRAME_PARITY) ? 1u : 0u) + ((frame & UART_FRAME_STOP2) ? 1u : 0u);
    return gap_us + (uint32_t)(((uint64_t)bits * 1000000u + baud - 1u) / baud);
}
#define UART_FRAME_MASK         (UART_FRAME_PARITY | UART_FRAME_ODD | UART_FRAME_STOP2 | UART_FRAME_HALFDUPLEX)
/* The UART_CONFIG / UART_CONFIG2 payload for wire indices rx, tx (0..13), de (-1 for none), the
   bit divider and the UART_FRAME_* bits; returns its length (6, or 8 with config2).  Pure (host
   tests).  UART_CONFIG:  [rx | de << 4][tx][div_lo][div_mid][div_hi][flags]
                UART_CONFIG2: [ext = gap_bits][de][rx][tx][div_lo][div_mid][div_hi][flags]
   flags: bit 0 arms, bits 1..3 the frame (v56), bit 4 half duplex (v57), bit 5 DE and bit 6 DE
   active low (v58). */
static inline size_t fpga_uart_config_args(uint8_t out[8], bool config2, unsigned rx, unsigned tx, int de,
                                           bool de_active_low, uint32_t div, uint8_t frame, uint8_t gap_bits,
                                           bool enable) {
    uint8_t flags = (uint8_t)((enable ? 0x01u : 0x00u) | (frame & UART_FRAME_MASK) |
                              (de >= 0 ? (UART_FRAME_DE | (de_active_low ? UART_FRAME_DE_INV : 0u)) : 0u));
    uint8_t dch = (uint8_t)(de >= 0 ? (unsigned)de & 0x0Fu : 0u);
    size_t n = 0;
    if (config2) { out[n++] = (uint8_t)(gap_bits & UART_TX_GAP_BITS_MAX); out[n++] = dch; out[n++] = (uint8_t)(rx & 0x0Fu); }
    else         { out[n++] = (uint8_t)((rx & 0x0Fu) | (unsigned)(dch << 4)); }
    out[n++] = (uint8_t)(tx & 0x0Fu);
    out[n++] = (uint8_t)(div & 0xFFu); out[n++] = (uint8_t)((div >> 8) & 0xFFu); out[n++] = (uint8_t)((div >> 16) & 0xFFu);
    out[n++] = flags;
    return n;
}
/* CMD_UART_STATUS byte 1: bit 0 is rx_avail bit 8, bit 1 (v56) the sticky parity error. */
#define UART_STATUS1_PARITY_ERR (1u << 1)

/* Arm the soft UART on the given RX/TX LA channels at `baud` (the firmware
   computes the FPGA bit-period divisor).  enable=false configures without
   arming.  Returns 0 on success, -1 bad channel/baud (rx == tx without
   UART_FRAME_HALFDUPLEX, or rx != tx with it), -2 a proxy is already
   active (single-owner). */
int fpga_uart_config(unsigned rx_ch, unsigned tx_ch, uint32_t baud, bool enable);
/* fpga_uart_config with a frame format (UART_FRAME_* bits; 0 = 8N1).  -3: frame != 0 and the
   running gateware is older than UART_FRAME_MIN_GW. */
int fpga_uart_config_frame(unsigned rx_ch, unsigned tx_ch, uint32_t baud, uint8_t frame, bool enable);
/* fpga_uart_config_frame with an RS-485 DE pin: de_ch is an LA channel (1..14), 0 for none;
   de_active_low inverts it.  gap_us: idle time after each sent byte (0 none), timed by the gateware
   or by fpga_uart_tx_pump() (above).  -1 when de_ch is rx_ch or tx_ch or the gap is over
   UART_TX_GAP_US_MAX, -3 on gateware older than UART_DE_MIN_GW (de). */
int fpga_uart_config_de(unsigned rx_ch, unsigned tx_ch, unsigned de_ch, bool de_active_low,
                        uint32_t baud, uint8_t frame, uint32_t gap_us, bool enable);

/* Disarm the UART and release the TX channel to high-Z. */
void fpga_uart_disable(void);
/* A soft UART session is armed (a uart_proxy session, a sequence's bp.uart.wait_for). */
bool fpga_uart_armed(void);

/* Queue `len` bytes for the DUT: they wait in a 4 KB firmware ring and move into the FPGA's
   256-byte TX FIFO whenever it is empty (fpga_uart_tx_pump).  Returns 0 on success. */
int fpga_uart_write(const uint8_t *data, size_t len);
/* Move queued TX bytes into the FPGA FIFO if it is empty.  Called from the command poll. */
void fpga_uart_tx_pump(void);

/* Read the UART status: RX bytes available + flag bits (see UART_STATUS_*). */
int fpga_uart_status(uint16_t *rx_avail, uint8_t *flags);

/* Drain up to `len` bytes from the FPGA RX FIFO into `buf`; returns the count
   actually read (0 if none available). */
size_t fpga_uart_read(uint8_t *buf, size_t len);

/* UART2 (the emulated UART sensor, sensor_mgr.c) is in fpga_emu.h; from v54 it exists only in
   the emulation image and has its own status (UART2_STATUS). */
/* The RX FIFO overflowed during the current (or last) UART session: DUT bytes were lost. */
bool fpga_uart_rx_overflowed(void);
/* A frame of the current (or last) UART session arrived with a wrong parity bit (the gateware's
   sticky flag, latched here; the byte itself was kept). */
bool fpga_uart_rx_parity_error(void);
/* A frame of this session had a low stop bit (a break, the wrong baud rate, a reply cut short): its
   byte was dropped.  Latched like the two above. */
bool fpga_uart_rx_frame_error(void);
/* Bytes of this session that did not fit the 4096-byte TX queue: written faster than the baud rate
   and the gap let them out. */
uint32_t fpga_uart_tx_dropped(void);
/* Reprogram the iCE40 when its gateware is not the version this firmware was built with, or the
   running kind's W25Q slot holds another image than the one recorded as written (a new build of
   the same version: boot_policy_gateware_action), from that slot; no-op otherwise. With no record
   yet it read-compares once and records. Runs at boot and after a gateware blob install. */
void signal_engine_gateware_update(void);
/* Capture read-backs that needed a retry, that failed all three tries, and the last error code
   (psram_read_settled). */
void signal_engine_psram_read_stats(uint32_t *retried, uint32_t *failed, int *last_rc);
