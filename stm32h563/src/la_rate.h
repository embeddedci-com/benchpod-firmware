#ifndef LA_RATE_H
#define LA_RATE_H
#include <stdbool.h>
#include <stdint.h>

/* Deep-LA (spram_ring16) burst-buffer rate planning — the pure, host-testable core
 * of fpga_la_capture_psram_start().  Extracted so test/test_la_rate.c can pin the
 * exact (samples, rate) -> divider mapping and catch regressions like the shipped
 * "LA stuck at 0.3 MS/s" bug (the divider was computed via the ADC's min-divider
 * floor, which the LA must NOT inherit).  See ice40/src/spram_ring16.v. */

/* Capture-divider semantics.  On the wire (START_CAPTURE / START_MEASURE cap_div /
 * CAPTURE / LA_CAPTURE) a capture divider is the sample PERIOD in 24 MHz clocks, so the
 * rate is exactly 24 MHz / divider.  Gateware >= EXACT_CAP_DIVIDER_MIN_GW implements
 * that; older gateware sampled every divider + 1 clocks (LA: the hi-byte write cycle
 * didn't count; ADC: its registered period flag added a cycle), so the real rate was
 * d/(d+1) of the reported one — 8% slow at 2 MS/s, measured on the bench against a DUT
 * UART.  Everything in firmware works in PERIODS; cap_divider_wire() is the one place
 * that encodes a period for the connected gateware. */
/* v75 shortens the conversion wait only for explicit fast captures.
 * Keep unspecified rates and synchronous measurements at 400 kS/s. */
#define ADC_FAST_MIN_GW 75u
#define ADC_FAST_DIV 54u
#define ADC_DEFAULT_DIV 60u
#define EXACT_CAP_DIVIDER_MIN_GW  32u

/* Single source of truth for the burst-buffer sizing.  Retuned 2026-07-08 for the
 * 48 MHz DDR PSRAM drain (docs/task8-48mhz-ddr-drain.md, GATEWARE_VERSION 11).  The DDR
 * writer is fast (~24 MB/s), but the SUSTAINED deep-capture rate is bounded by the
 * single-port spram_ring16, not the writer (see LA_PSRAM_DRAIN_HZ below): short bursts
 * that fit the ring run at the full 12 MS/s ceiling, while captures larger than the ring
 * are burst-capped to the fastest rate whose peak occupancy still fits. */
#define LA_PSRAM_MIN_DIV    2u          /* 24 MHz / 2 = 12 MS/s peak (la_psram_capture period >= 2) */
#define LA_RING_BYTES       98304u      /* spram_ring48 depth (ice40 la_ring_i, AW=14: 16K 48-bit words -> 96 KB, v50) */
/* SUSTAINED deep-capture drain is bounded by the single-port spram_ring16, NOT the
 * 24 MB/s DDR writer: each sample costs 1 write + a 3-cycle read on the shared SPRAM
 * port, and a read can only start in the sampler's idle gap.  At the 12 MS/s peak there
 * is no gap at all, so the ring only BUFFERS (<= LA_RING_BYTES/2 samples, drained after
 * the burst).
 *
 * All rates here are REAL.  The HW tuning (65535 samples at "12 MS/s" fits the ring
 * lossless, 100000 overflows; the TestHW_RawLA_Long depths pass) was done on gateware
 * <= v31, whose divider 2 really sampled at 8 MS/s, not 12.  In real units that bench
 * data puts the ring's sustained drain between ~4.0 and ~5.4 MS/s, so the old 4 MS/s
 * estimate — which read as "conservative" against a mislabelled ~6 MS/s — actually sat
 * at the bottom edge of that range. */
#define LA_PSRAM_DRAIN_HZ   3000000.0f  /* sustained ring-limited supply (S/s, real); >= 25% below the
     * measured ~4.0-5.4 MS/s.  It also reproduces the exact real rates the deep captures were
     * HW-verified at on v31 (65536 -> 6 MS/s, 131072 -> 4, 262144 -> 3.43), so no deep capture
     * runs faster than it has been proven lossless.  <=32K-sample bursts still run at 12 MS/s. */

typedef struct {
    uint32_t divider;   /* sample period in 24 MHz clocks (>= LA_PSRAM_MIN_DIV); encode with cap_divider_wire() */
    uint32_t rate_hz;   /* actual rate the divider yields = cap_hz / divider */
    uint8_t  capped;    /* 1 = burst budget LOWERED the rate so the capture fits the ring */
    uint8_t  floored;   /* 1 = request exceeded the 12 MS/s peak, clamped up to MIN_DIV */
} la_plan_t;

/* Pick the LA capture divider for `samples` at `req_rate_hz`, against a `cap_hz`
 * capture clock (24 MHz).  Two limits, both handled here:
 *   - burst depth: if the capture is bigger than the ring can hold at that rate, the
 *     rate is lowered so its peak occupancy fits (no dropped samples).
 *   - peak rate: divider is floored at LA_PSRAM_MIN_DIV (the 12 MS/s sampler ceiling).
 * Deliberately does NOT apply the ADC's conversion-time floor — the LA has none. */
la_plan_t la_psram_plan(uint32_t cap_hz, uint32_t samples, float req_rate_hz);

/* The most samples (at most `limit`) a raw capture at `rate_hz` takes without la_psram_plan
   lowering the rate (the burst buffer's limit). `limit` when the rate is at or below the drain. */
uint32_t la_psram_max_samples_at(uint32_t cap_hz, float rate_hz, uint32_t limit);

/* Encode a capture sample PERIOD (24 MHz clocks) as the wire divider for gateware
 * `gw_version`: the period itself on >= EXACT_CAP_DIVIDER_MIN_GW, period - 1 before
 * (where the engines added a clock).  Clamped to 16 bits.  ADC and LA alike; NOT the
 * DAC divider, whose sequencer overhead firmware already models (DAC_SEQ_OVERHEAD_CLK). */
uint16_t cap_divider_wire(uint32_t period, uint8_t gw_version);

/* Gateware >= RELOAD_WIRE_MIN_GW takes the RELOAD value its counter needs instead of doing
 * the compare + subtract itself (the v40 LC pass moved them into firmware): the LA divider is
 * period - 2, the DAC divider is divider - 1, the GPIO_STEP delay is half-phase us - 1.  Older
 * gateware takes the period / divider / delay as before.  All clamp to the 16-bit fields. */
#define RELOAD_WIRE_MIN_GW  40u

/* LA capture PERIOD (24 MHz clocks) -> wire divider.  v40+: period - 2, floored at 0 (the
 * sampler's 2-clock minimum).  Older: cap_divider_wire(). */
uint16_t la_divider_wire(uint32_t period, uint8_t gw_version);
/* DAC inter-sample divider (the firmware's DAC_SEQ_OVERHEAD_CLK model) -> wire.  v40+:
 * divider - 1 (0 stays 0; the gateware still floors the reload, at 3 from v59 for the DAC8554's
 * t9, at 2 on v40-v58). */
uint16_t dac_divider_wire(uint32_t divider, uint8_t gw_version);
/* GPIO_STEP half-phase in us (>= 1) -> wire.  v40+: delay - 1. */
uint16_t step_delay_wire(uint32_t delay_us, uint8_t gw_version);

/* ---- DAC sample period ------------------------------------------------------------------
 * Extra clk48 the DAC8551 sequencer spends per sample BEYOND the inter-sample divider gap:
 * 3 fetch/latch cycles (BRAM: S_RDLO + S_RDHI + S_LAT) plus the 24-bit SPI frame (S_SHIFT).
 * Gateware v67+ shifts it at 3 clocks/bit (a 16 MHz SCLK through DDR pads, both phases 31 ns, for
 * the DAC8554's 20 ns SCLK high/low time): 3 + 72 = 75.  v66: 2.5 clocks/bit (19.2 MHz) = 63.  Up
 * to v65, 2 clocks/bit (24 MHz): 3 + 48 = 51.  See
 * ice40/src/dac8551_engine.v and tb_dac8551.  So one sample takes max(divider, DAC_MIN_DIVIDER)
 * + overhead clocks and the real update rate is DAC_CLK/(divider + overhead), NOT
 * DAC_CLK/divider.  Ignoring it made generate() play far below the requested frequency at small
 * dividers, and made replay play slow (80 kS/s asked came out at 73.7 kS/s, 400 kS/s at
 * 281 kS/s; measured on the pod).  Use dac_seq_overhead_clk(gw) for the running gateware. */
#define DAC_SCLK_DDR_MIN_GW      66u
#define DAC_SCLK_16M_MIN_GW      67u
#define DAC_SCLK_SWITCH_MIN_GW   68u   /* OP_DAC_CTRL flags bit2/bit3 pick 16 or 24 MHz per start */
#define DAC_SEQ_OVERHEAD_CLK_24M 51u   /* gateware >= DAC_SCLK_SWITCH_MIN_GW in its 24 MHz mode */
#define DAC_SEQ_OVERHEAD_CLK     75u   /* gateware >= DAC_SCLK_16M_MIN_GW (16 MHz, 3 clocks/bit) */
#define DAC_SEQ_OVERHEAD_CLK_V66 63u   /* gateware 66 (19.2 MHz, 2.5 clocks/bit) */
#define DAC_SEQ_OVERHEAD_CLK_OLD 51u   /* gateware <  DAC_SCLK_DDR_MIN_GW (24 MHz) */
uint32_t dac_seq_overhead_clk(uint8_t gw_version);
/* The same for an SCLK mode: sclk24 counts only on gateware >= DAC_SCLK_SWITCH_MIN_GW (24 MHz, 51);
   otherwise (and with sclk24 false) it is dac_seq_overhead_clk(). */
uint32_t dac_seq_overhead_clk_mode(uint8_t gw_version, bool sclk24);
/* The SCLK mode for a requested rate (gateware >= DAC_SCLK_SWITCH_MIN_GW; false before it):
 * 16 MHz (false) whenever the rate is reachable there within half a clock, i.e. not above the
 * 16 MHz maximum (48 MHz / 79 = 607.6 kS/s from RAM, / 80 = 600 kS/s from PSRAM); 24 MHz (true)
 * only for an explicit rate above that.  req_rate_hz <= 0 (the maximum / auto) is 16 MHz, so
 * the default stays inside the DAC8554's 20 ns SCLK high/low time.  fast_io = a board whose DAC
 * meets 10 ns (IOVDD on its 5 V AVDD, module_dac_io_5v()): always 24 MHz. */
bool dac_sclk24_for_rate(uint32_t dac_clk_hz, float req_rate_hz, bool from_psram, uint8_t gw_version,
                         bool fast_io);
/* A deep (PSRAM) replay takes one more clk48 per sample: the dac_psram_reader FIFO is
 * first-word-fall-through and refills its head one clk48 after each pop, so the engine's
 * S_PHI waits a cycle for the high byte.  tb_dac_psram_replay checks it (divider + 64 on v66+,
 * + 52 before); the pod measured the same (48 MHz / (4 + 52) ~= 857 kS/s on v59-v65;
 * 48 MHz / (4 + 64) ~= 706 kS/s on v66+). */
#define DAC_PSRAM_EXTRA_CLK  1u

/* Smallest DAC divider firmware sends.  The next frame's SYNC falls divider+3 clocks after the
 * previous frame's 24th SCLK falling edge (t9).  The DAC8551 needs >= 100 ns there and the
 * DAC8554 (analog v3r2 and later) >= 130 ns (SLAS431B, both IOVDD ranges).  Gateware v34-v58 floors
 * the divider at 3 (6 clk = 125 ns), enough for the DAC8551 only, v59+ at 4; the firmware floors it at 4:
 * 7 x 20.8 = 146 ns on every board and every gateware, for ~2% of the peak update rate
 * (48 MHz/55 ~= 873 kS/s, was 48 MHz/54 ~= 889 kS/s). */
#define DAC_MIN_DIVIDER 4u
#define DAC_MAX_DIVIDER 65535u   /* the 16-bit divider field */

typedef struct {
    uint32_t divider;   /* inter-sample divider, DAC_MIN_DIVIDER..DAC_MAX_DIVIDER; encode with dac_divider_wire() */
    uint32_t rate_hz;   /* the rate that divider really plays at, rounded */
    uint8_t  clamped;   /* 1 = request above the ceiling, played at the ceiling;
                           2 = request below the slowest rate, played at that */
    bool     sclk24;    /* the SCLK mode the plan is for (dac_sclk24_for_rate) */
} dac_rate_plan_t;

/* Clocks one DAC sample takes at `divider`, from the BRAM (from_psram false) or PSRAM, on
 * gateware `gw_version` in its default (16 MHz) SCLK mode; _mode for an explicit one. */
uint32_t dac_sample_clocks(uint32_t divider, bool from_psram, uint8_t gw_version);
uint32_t dac_sample_clocks_mode(uint32_t divider, bool from_psram, uint8_t gw_version, bool sclk24);

/* Divider for a replay at `req_rate_hz` (the real sample rate) on a `dac_clk_hz` engine clock:
 * the nearest achievable one, accounting for the frame overhead.  req_rate_hz <= 0 asks for the
 * maximum rate (DAC_MIN_DIVIDER).  Requests outside the range are clamped and flagged. */
dac_rate_plan_t dac_replay_plan(uint32_t dac_clk_hz, float req_rate_hz, bool from_psram,
                                uint8_t gw_version);
/* The same with the board's fast_io (dac_sclk24_for_rate); dac_replay_plan() is fast_io false.
 * The plan picks the SCLK mode first (plan.sclk24), then the divider for it. */
dac_rate_plan_t dac_replay_plan_ex(uint32_t dac_clk_hz, float req_rate_hz, bool from_psram,
                                   uint8_t gw_version, bool fast_io);

/* LA CHANGE capture (gateware >= LA_CHANGE_MIN_GW): above the raw sampler's LA_RAW_MAX_HZ the
   firmware records the changes at 48 MS/s instead and reads them back as 48 MHz / k samples,
   k = 1..3 (48, 24, 16 MS/s), the k nearest the request.  Returns k, or 0 for the raw path
   (rate <= 12 MS/s, rate 0 = "max" which stays raw, or older gateware). */
#define LA_CHANGE_MIN_GW  50u
#define LA_RAW_MAX_HZ     12e6f
uint32_t la_change_divisor(float sample_rate_hz, uint8_t gw_version);
/* A pre-trigger capture always uses the change capture: k = 48 MHz / rate rounded, 1..65535 (any
   rate up to 48 MS/s); rate 0 ("max") keeps the raw default of 12 MS/s (k = 4).  0 = older gateware. */
uint32_t la_change_divisor_pre(float sample_rate_hz, uint8_t gw_version);

/* The trigger tick of a change capture, refined to the 48 MHz sample.  The gateware's trigger looks
   at the LA in the 24 MHz clk domain while the change capture samples at 48 MHz, so the tick it
   marks is the edge's sample when the edge fell in the second half of a clk period and one sample
   late when it fell in the first half.  (A DUT's edges land in either half; since gateware v64 the
   pod's own registered outputs land in the first.)  `trig` is the marked tick, `edge` the trigger
   mode (la_edge_t: 1 rising, 2 falling, 3 high, 4 low), `lvl_m1` / `lvl_m2` the trigger channel's
   level at trig - 1 / trig - 2 (0, 1, or -1 unknown).  Returns trig - 1 when the condition already
   held at trig - 1 and not at trig - 2 (the change was on trig - 1), else trig. */
uint64_t la_change_trigger_tick(uint64_t trig, uint8_t edge, int lvl_m1, int lvl_m2);

#endif /* LA_RATE_H */
