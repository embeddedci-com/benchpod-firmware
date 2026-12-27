// ============================================================================
// dac_loop.v — deterministic in-fabric DAC control engine (gateware >= v23;
// selectable loop INPUT SOURCE since v29).
//
// Turns the DAC into a scriptable transfer function: each control TICK it takes an
// INPUT value, looks the target output up on a reloadable CURVE (out = curve[in]),
// damps toward it and clamps, then drives that value out the DAC8551.  The loop runs
// entirely in-fabric (input + BRAM curve + DSP + DAC) so it is DETERMINISTIC — no host
// in the control path — and touches NO PSRAM, so an LA capture can run alongside it.
// A solar-panel / MPPT emulator is one curve you can load (input = the DUT's demanded
// current, output = the panel voltage); nothing here is panel-specific.
//
// ---- Where the INPUT comes from (SRC_SEL, v29) ------------------------------
//   SRC_ADC   (0) live ADC reading   -> CLOSED loop: the output reacts to the DUT.
//   SRC_FIXED (1) `in_fixed` register -> OPEN loop: the host holds one point of the
//                 curve, so the DAC output can be metered against curve[in] with the
//                 ADC/front-end taken entirely out of the picture.  This is the first
//                 bring-up test of any new curve or output path.
//   SRC_SWEEP (2) internal accumulator: in += sweep_step every tick (mod 65536)
//                 -> OPEN loop function of TIME, walking the whole curve at a
//                 deterministic rate with no ADC involved.
// The source can change while armed; the next tick uses the new one.  `in_used`
// reports the value the last tick actually indexed with (telemetry read-back), so a
// host never has to infer the loop's input.
//
// ---- INPUT CONDITIONER (v30): why the raw count was never the right index ----
// Until v30 the curve index was the RAW input count (`in >> SHIFT`).  That is only
// sane when the input axis happens to BE the count axis.  On this board's analog front
// end it is not: the fit is volts = 65.7889 - 0.001003762*count (cal_data.h ADC_CAL_EXT),
// i.e. INVERTING, offset ~65.79 V, and WRAPPING past the 16-bit top near 0 V.  A real
// bench window — say 0..1 A through a 0.04 ohm shunt and an INA282 — lands on counts
// 63550..65542(->6): ~1992 counts, 3% of the index range, running BACKWARDS, straddling
// the wrap.  So the curve got indexed inside 3% of itself, in reverse, and only ~60 of
// the 2048 LUT entries were ever reachable.
//
// The conditioner puts an affine map in front of the index:
//
//     d   = in - in_zero                (16-bit MODULAR subtract, always)
//     idx = sat_0_2047( (d * in_gain) >>> 15 )
//
// Three properties earn their keep:
//   * in_gain is SIGNED, so an inverting front end is just a negative gain — the curve
//     is authored in the natural direction and the hardware runs it the right way round.
//   * the modular subtract IS the unwrap.  For any window narrower than 32768 counts,
//     `in - in_zero` read as signed is exactly the true distance even when the count
//     wrapped between them, so the seam at 0 V costs nothing and needs no special case.
//   * saturation is the physically correct clamp: below the window the source is
//     unloaded (index 0), above it, past short-circuit (index 2047).
//
// |in_gain| <= 1.0 is all that is ever useful: one LUT entry per input count is the
// hardware's own limit, and the map only ever needs to SHRINK a wide window onto 2048
// entries. With the reference bench (1992 counts) the window maps ~1:1 and the loop
// resolves 0.50 mA — one ADC LSB, the floor.
//
// map_en=0 restores `in >> SHIFT` bit-for-bit (the multiplier result is simply not
// selected), so a host that knows nothing about the conditioner behaves exactly as on
// v29.  The two extra pipeline states run either way, so tick timing is one constant.
//
// ---- TRIP + SLEW (v30): this loop now drives real power ----
// With an op-amp/MOSFET stage on the output the loop can command real current into a
// real DUT, so two bounds moved into fabric where they cannot be missed:
//   * in_trip  — index at or past which the loop LATCHES tripped and forces v = vmin.
//                A shorted DUT otherwise has the loop commanding full current.
// A programmable per-tick SLEW BOUND was designed alongside the trip and then CUT: two
// 17-bit variable compares plus a negate cost ~50 carry cells on an image that could not
// place at all with them in.  k_q15 already bounds the step as a fraction of the error and
// tick_div bounds the rate, which is most of what the slew bound would have added; the trip
// is the part that actually protects the pass device, so the trip is what stayed.  Revisit
// if bench testing finds a transient the loop gain cannot tame.
//
// ---- Curve = the existing waveform BRAM (sample_buf), no new BRAM ----
// In loop mode the DAC8551 is fed from this engine (strm source), so its
// sample_buf READ port is free — we reuse it as the curve LUT.  The host loads the
// curve with the ordinary LOAD_WAVE (16-bit LE, 2 bytes/entry).  The LUT is indexed
// by the top (ADDR_W-1) bits of the input value: idx = in >> SHIFT, byte addr =
// {idx, byte_sel}.  SHIFT is compile-time (no runtime barrel shifter) — 2048-entry
// curve over the full 16-bit input range at SHIFT=5.
//
// ---- The loop, per tick (pipelined over clk48 so no long combinational path) ----
//   target = curve[in >> SHIFT]                         (2 BRAM reads: lo, hi)
//   delta  = clamp16(target - v)                        (slew-bounded error)
//   v     += (k * delta) >>> 15                         (Q15 damping, ONE DSP mult)
//   v      = clamp(v, vmin, vmax)                        (output window; the compare
//                                                          and the select are two states, v38)
// The DAC8551 continuously streams `v` (this engine is a 2-byte strm producer, LE,
// byte-aligned from arm — same contract as dac_psram_reader), one WHOLE value per frame:
// see `vf` below.
//
// ---- Parameters are clk48 registers (v38) ----
// Every parameter input is a clk48 register written through cdc_pulse_payload (top_v2), never
// a clk-domain register read across the domain boundary: a write while armed lands on one
// clk48 edge, whole, so no state here can sample a half-updated value.
//
// Inert when not armed (arm=0): the FSM idles, strm_valid=0, lut_raddr=0 — so the
// top-level muxes hand the DAC/BRAM back to the normal replay paths untouched.
// ============================================================================
module dac_loop #(
    parameter ADDR_W = 12,          // sample_buf byte-address width (4 KB => 12)
    parameter SHIFT  = 5            // in >> SHIFT = curve index (2048 pts @ SHIFT=5)
)(
    input  wire        clk48,
    input  wire        rst48,
    input  wire        arm,              // level: 1 = loop active

    // live ADC reading, already synchronised into clk48 (see top_v2)
    input  wire [15:0] adc_sample,

    // control parameters (clk48 registers; a live update lands whole on one clk48 edge)
    input  wire [15:0] k_q15,            // damping coefficient, Q15 (32768 = 1.0)
    input  wire [15:0] vmin,             // output clamp low
    input  wire [15:0] vmax,             // output clamp high
    input  wire [15:0] tick_div,         // control period in clk48 cycles (>= 8)

    // loop INPUT source (v29).  0 = live ADC, 1 = in_fixed, 2/3 = internal sweep.
    input  wire [1:0]  src_sel,
    input  wire [15:0] in_fixed,         // SRC_FIXED value; also the SRC_SWEEP start
    input  wire [15:0] sweep_step,       // SRC_SWEEP increment per tick (mod 65536)

    // ---- INPUT CONDITIONER (v30) — see the header block ------------------------
    input  wire [15:0] in_zero,          // input value that maps to curve index 0
    input  wire signed [15:0] in_gain,   // Q15 index gain; NEGATIVE for an inverting front end
    input  wire [10:0] in_trip,          // trip threshold, as a curve index (0..2047)
    input  wire        map_en,           // 0 = legacy idx = in >> SHIFT, conditioner bypassed
    input  wire        trip_en,          // 1 = arm the over-range trip

    // curve LUT read port (drives sample_buf's read port at the top when armed)
    output reg  [ADDR_W-1:0] lut_raddr,
    input  wire [7:0]        lut_rdata,

    // 2-byte LE strm source into dac8551_engine (mux'd with the PSRAM reader at top)
    output wire [7:0]  strm_data,
    output wire        strm_valid,
    input  wire        strm_pop,

    // ---- telemetry (v39): one coherent snapshot, published for a clk-domain reader ----
    // v_out/in_used/tripped change together, only on the edge that raises tlm_stb (the tick's
    // commit, or an arm/disarm), and then hold until the next such edge: >= 12 clk48 later even
    // at tick_div 0.  That is the source contract cdc_pulse_payload needs to carry them into
    // clk (top_v2) without a torn or metastable read.
    output reg  [15:0] v_out,            // current output
    output reg  [15:0] in_used,          // input the committed tick indexed with
    output reg         tripped,          // latched: the trip fired, output forced to vmin
    output reg         tlm_stb           // 1 clk48: v_out/in_used/tripped just changed
);
    localparam [1:0] SRC_ADC = 2'd0, SRC_FIXED = 2'd1;
    // ---- output register + 2-byte strm producer -------------------------------
    reg  [15:0] v;
    reg         byte_sel;                // 0 => low byte next, 1 => high byte
    // `vf` = the value the DAC is sending, one WHOLE value per frame (v38).  dac8551_engine
    // takes a sample as two pops, low byte then high byte, and it latches each byte one cycle
    // BEFORE its pop reaches here.  Served straight from `v`, a tick landing between the two
    // pops sent {new high, old low} — 0x00FF -> 0x0100 went out as 0x01FF (tb_dac_loop_frames:
    // 176 of 1111 frames torn).  So `vf` only takes `v` on the edge that sees the HIGH-byte pop:
    // by then that frame has latched both bytes, and the next frame's low byte is at least one
    // DAC divider away.  Cost: a new `v` reaches the DAC up to one sample period later.
    reg  [15:0] vf;
    assign strm_data  = byte_sel ? vf[15:8] : vf[7:0];
    assign strm_valid = arm;             // always ready while armed (DAC holds `vf`)

    always @(posedge clk48) begin
        if (rst48 || !arm) begin
            byte_sel <= 1'b0;                        // arm => aligned, low byte first
            vf       <= vmin;                        // the value v starts from, below
        end else if (strm_pop) begin
            byte_sel <= ~byte_sel;
            if (byte_sel) vf <= v;                   // high byte popped: frame done
        end
    end

    // ---- damping multiply (inferred SB_MAC16 DSP: k_q15 * delta, both signed) ---
    // Pipelined so no clk48 cycle carries MAC16 + adds + clamp at once (that path only
    // closed ~44 MHz).  prod_r is a registered MAC16 output (fast); the add and the clamp
    // then live in their own cycles.  Extra latency is a few clk48 per tick — negligible.
    reg  signed [15:0] delta_q;          // clamped error, signed 16-bit
    reg  signed [15:0] k_s;              // k_q15 as signed (always >= 0)
    reg  signed [31:0] prod_r;           // registered DSP product (absorbed into SB_MAC16)
    reg  signed [17:0] vsum;             // v + damped step, pre-clamp

    // ---- control FSM (clk48), one pipelined pass per tick ----------------------
    // S_IMUL/S_IDX (v30) run the input conditioner's multiply and saturate BEFORE the
    // LUT address exists. They run in every mode — including map_en=0, where the result
    // is simply not selected — so one tick is one constant number of cycles either way
    // and the host's sweep arithmetic has nothing to branch on.
    localparam S_IDLE=4'd0, S_IMUL=4'd1, S_IDX=4'd2, S_RDLO=4'd3, S_RDHI=4'd4,
               S_ASM=4'd5, S_MUL=4'd6, S_MAC=4'd7, S_UPD=4'd8, S_CMP=4'd10, S_CLAMP=4'd9;
    // S_CMP (v38) registers the clamp compares, so S_CLAMP is only a select.  In one state the
    // 18-bit compares' carry chains fed v's mux directly: the loop image's clk48 critical path
    // at v36 (vsum -> compare -> v), and once vmin/vmax became clk48 registers (v38) their path
    // into that cone became a timed one too.  One more clk48 cycle per tick.
    reg        lt_min, gt_max;
    wire signed [18:0] d_min = $signed({vsum[17], vsum}) - $signed({3'b0, vmin});   // < 0: below vmin
    wire signed [18:0] d_max = $signed({3'b0, vmax}) - $signed({vsum[17], vsum});   // < 0: above vmax
    reg [3:0]  st;
    // Tick timer: a registered DOWN-counter (reload = tick_div, fire at 0) with a
    // registered `tick_z` flag, so the S_IDLE fire test reads ONE bit instead of a
    // 16-bit `tick_cnt >= tick_div` magnitude compare.  That compare was the last wide
    // magnitude comparator in the clk48 domain — the exact class of path that makes
    // clk48 seed-fragile (mirrors dac8551_engine `dz` / adc_mcp33131 `period_zero`).
    // Cycle-exact with the old up-counter (dwell = tick_div+1 S_IDLE cycles) for all
    // tick_div incl. 0/1, so tb_dac_loop timing is unchanged.
    wire [15:0] tick_cnt;
    reg        tick_z;                    // registered (tick_cnt == 0): fire next S_IDLE
    wire tick_reload = rst48 || !arm || (st == S_IDLE && tick_z);
    // Keep the arm/reset-to-load path off a 16-bit carry chain. Both
    // bytes reload together. A low-byte borrow enables the high byte.
    lc_counter #(.W(8)) tick_lo (
        .clk(clk48), .rst(1'b0), .load(tick_reload), .val(tick_div[7:0]),
        .en(st == S_IDLE), .hold0(1'b0), .q(tick_cnt[7:0]), .co()
    );
    lc_counter #(.W(8)) tick_hi (
        .clk(clk48), .rst(1'b0), .load(tick_reload), .val(tick_div[15:8]),
        .en(st == S_IDLE && tick_cnt[7:0] == 0), .hold0(1'b0), .q(tick_cnt[15:8]), .co()
    );
    reg [7:0]  lo;
    reg signed [16:0] delta17;

    // Kept apart: merged into one compare of (reload ? tick_div : tick_cnt), the arm went through six
    // LUTs to tick_z, and no loop image placement met clk48 (v79).
    (* keep *) wire div_is0 = (tick_div == 0);
    (* keep *) wire cnt_is1 = (tick_cnt == 1);
    // Match the counter's load/enable priority, without the FSM reset mux.
    always @(posedge clk48) begin
        if (tick_reload) tick_z <= div_is0;
        else if (st == S_IDLE) tick_z <= cnt_is1;
    end

    // ---- loop input selection (v29) -------------------------------------------
    // The sweep accumulator holds `in_fixed` while disarmed, so a sweep always STARTS
    // from the host-set point (and a fixed->sweep switch continues from where the fixed
    // point was) instead of from whatever the previous run left behind.
    reg  [15:0] sweep_acc;
    wire [15:0] in_now = (src_sel == SRC_ADC)   ? adc_sample :
                         (src_sel == SRC_FIXED) ? in_fixed   : sweep_acc;
    reg  [15:0] in_lat;                   // the input this tick uses (set at its start)
    reg  [15:0] in_pub;                   // ...published with the tick's v at S_CLAMP

    // ---- input conditioner datapath (v30) --------------------------------------
    // The legacy index, kept as its own wire so map_en=0 is provably unchanged.
    // The legacy index, read off the already-latched input rather than a register of its
    // own, so map_en=0 costs nothing but the mux.
    wire [ADDR_W-2:0] idx_leg = in_lat[15:SHIFT];

    // d = in - in_zero, ALWAYS as a 16-bit modular subtract read as signed. For any window
    // narrower than 32768 counts that is exactly the unwrapped distance, so the ADC's wrap
    // costs nothing. A window wider than that is refused by the host (it cannot be indexed
    // unambiguously anyway), and an axis that genuinely wants the whole count range is what
    // map_en=0 is for -- so there is no second subtract mode to pay for.
    wire signed [15:0] d_now = $signed(in_now - in_zero);
    reg  signed [15:0] d_r;                  // registered at the tick
    wire signed [31:0] prod_f = d_r * in_gain;   // 2nd SB_MAC16 (hard block)
    reg  signed [16:0] prod_i;               // only (d*gain)>>>15 is ever read

    // (d*gain) >>> 15, saturated into the LUT's 0..2047. Negative (below the window) is
    // the unloaded end; over-range is the short-circuit end.
    wire signed [16:0] idx_s   = prod_i;
    wire               idx_neg = idx_s[16];
    wire               idx_ovf = ~idx_neg & (|idx_s[15:ADDR_W-1]);
    wire [ADDR_W-2:0]  idx_sat = idx_neg ? {(ADDR_W-1){1'b0}} :
                                 idx_ovf ? {(ADDR_W-1){1'b1}} : idx_s[ADDR_W-2:0];
    wire [ADDR_W-2:0]  idx_next = map_en ? idx_sat : idx_leg;

    // Capture the decision at RDLO. The clamp consumes it several clocks later.
    reg trip_pending;
    reg trip_l;                              // latched until disarm
    reg trip_pub;                            // ...published with the tick's v at S_CLAMP
    // (The curve index a tick resolved to is lut_raddr[ADDR_W-1:1]; the idx_used port that
    //  exposed it had no reader in the design and was removed in v40 — tb_dac_loop reads it
    //  hierarchically.)

    always @(posedge clk48) begin
        if (rst48 || !arm) begin
            st <= S_IDLE; v <= vmin;
            lut_raddr <= {ADDR_W{1'b0}};
            // Private arithmetic stages are overwritten before use on every tick.
            sweep_acc <= in_fixed;        // a sweep starts from the host-set point
            in_lat    <= 16'd0;
            // Keep the subtract result in fabric. Packing it into the DSP
            // input register stretches the source-select path across the chip.
            d_r <= 16'sd0;
            in_pub    <= 16'd0;  trip_pub <= 1'b0;
            trip_l <= 1'b0;               // the trip clears only on disarm/reset
        end else begin
            case (st)
            S_IDLE: begin
                // lut_raddr is NOT cleared while idling: it is the index register now (see
                // S_RDLO), and holding it keeps `idx_used` telemetry readable between ticks.
                // Harmless — the loop owns the curve BRAM's read port while armed, and the
                // held address just re-reads a byte nothing samples until the next tick.
                if (tick_z) begin
                    in_lat   <= in_now;                  // telemetry: what this tick used
                    d_r      <= d_now;                   // conditioner: distance from zero
                    // Advance the time sweep once per tick.  Free-running (mod 65536) in
                    // every mode so a source switch never resumes a stale ramp: while a
                    // fixed/ADC source is selected the accumulator is held at in_fixed.
                    sweep_acc <= (src_sel[1] ? sweep_acc + sweep_step : in_fixed);
                    st <= S_IMUL;
                end
            end
            S_IMUL: begin
                prod_i <= prod_f[31:15];                 // (d*gain)>>>15
                st <= S_IDX;
            end
            S_IDX: begin
                lut_raddr <= {idx_next, 1'b0};           // curve[idx] low byte
                st <= S_RDLO;
            end
            S_RDLO: begin
                // lut_raddr already carries the index from S_IDX, so there is no separate
                // `idx` register to keep in step with it.
                lut_raddr[0] <= 1'b1;                    // high byte (lo arrives next cyc)
                // Trip test runs HERE, off the REGISTERED index, not in S_IDX off the
                // combinational one: the saturate already costs ~4 LUT levels out of the
                // multiplier, and hanging an 11-bit comparator's carry chain on the end of
                // it was the clk48 critical path (42 MHz, FAIL at 48).  The output is still
                // parked before the curve value can reach it — S_CLAMP is five states away.
                trip_pending <= map_en && trip_en && (lut_raddr[ADDR_W-1:1] >= in_trip);
                st <= S_RDHI;
            end
            S_RDHI: begin
                if (trip_pending) trip_l <= 1'b1;
                lo <= lut_rdata;                         // low byte captured
                st <= S_ASM;
            end
            S_ASM: begin
                // delta = clamp16(target - v)
                delta17 <= $signed({1'b0, {lut_rdata, lo}}) - $signed({1'b0, v});
                st <= S_MUL;
            end
            S_MUL: begin
                // slew-bound the error to signed 16-bit for the DSP
                // Sign extension agrees iff the result fits in signed 16 bits.
                delta_q <= (delta17[16] == delta17[15]) ? delta17[15:0] :
                           {delta17[16], {15{delta17[15]}}};
                k_s     <= $signed({1'b0, k_q15[14:0]}); // Q15 magnitude (>=0)
                st <= S_MAC;
            end
            S_MAC: begin
                prod_r <= k_s * delta_q;                 // registered DSP product
                st <= S_UPD;
            end
            S_UPD: begin
                // v + (k*delta)>>>15 (round-to-nearest) — one registered add
                vsum <= $signed({2'b0, v}) + $signed(prod_r[30:15] + prod_r[14]);
                st <= S_CMP;
            end
            S_CMP: begin
                // v51: the sign of a 19-bit difference, which maps onto the carry chain.  As
                // `<` / `>` abc9 sometimes mapped the vmax compare to a 7-deep LUT ripple (the
                // v51 loop image's clk48 then capped at 49.52 MHz on every seed).
                lt_min <= d_min[18];             // vsum < vmin
                gt_max <= d_max[18];             // vsum > vmax
                st <= S_CLAMP;
            end
            S_CLAMP: begin
                // A latched trip outranks the curve: the loop keeps running (so the host
                // can see the input that tripped it) but the output is parked at vmin
                // until the loop is disarmed.  If a live START_DAC_LOOP rewrote vmin/vmax
                // between S_CMP and here, v is still either vsum inside the OLD window or one
                // of the NEW bounds, i.e. what the tick would give one edge either side of it.
                if (trip_l)      v <= vmin;
                else if (lt_min) v <= vmin;
                else if (gt_max) v <= vmax;
                else             v <= vsum[15:0];
                in_pub   <= in_lat;              // publish this tick's input and trip with v
                trip_pub <= trip_l;
                st <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end

    // Telemetry publisher (v43).  The loop's {v, in_pub, trip_pub} change at a commit (S_CLAMP)
    // and again at an arm or disarm, and a STOP_DAC can land a clk48 after a commit: two updates
    // one clk48 apart.  cdc_pulse_payload needs strobes >= 2 clk (4 clk48) apart and the value
    // held 4 clk, so the clk side could keep the commit's snapshot until the next arm (a stale
    // DAC_PROBE and a stale tripped bit).  So publish a SNAPSHOT: `upd` marks a change, and the
    // snapshot is retaken (with its strobe) only when 8 clk48 have passed since the last
    // one.  A change inside the gap is published at its end, so the last word is always the
    // loop's current state.
    // Snapshots are exactly 8 clk48 apart at most: a publish loads tlm_wait = 6, it counts down
    // to 0 over the next 6 edges, the 7th sets `tlm_ok`, and the 8th may publish again.  tlm_ok
    // is a flop, so the ~35 snapshot enables test one bit, not a compare (that compare bound the
    // loop image's clk48 on a third of the seeds).
    reg       arm_d, upd, upd_pend, tlm_ok;
    reg [2:0] tlm_wait;
    wire      tlm_go = (upd | upd_pend) & tlm_ok;
    always @(posedge clk48) begin
        arm_d   <= arm & ~rst48;
        upd     <= ~rst48 & ((arm & (st == S_CLAMP)) | (arm != arm_d));   // the edge AFTER a change
        tlm_stb <= 1'b0;
        if (rst48) begin
            upd_pend <= 1'b0; tlm_ok <= 1'b1; tlm_wait <= 3'd0;
            v_out <= 16'd0; in_used <= 16'd0; tripped <= 1'b0;
        end else begin
            if (tlm_go) begin
                v_out <= v; in_used <= in_pub; tripped <= trip_pub;
                tlm_stb  <= 1'b1;
                upd_pend <= 1'b0;
                tlm_ok   <= 1'b0;
                tlm_wait <= 3'd6;
            end else begin
                if (upd) upd_pend <= 1'b1;
                if (!tlm_ok) begin
                    if (tlm_wait == 3'd0) tlm_ok <= 1'b1;
                    else                  tlm_wait <= tlm_wait - 3'd1;
                end
            end
        end
    end
endmodule
