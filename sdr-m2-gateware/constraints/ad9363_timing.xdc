# AD9363 CMOS data port timing (LiteX port names). Read by litex/sdr_m2.py after the pin XDC.
#
# Numbers: AD9363 data sheet Rev. D, "Digital data timing (CMOS), VDD_INTERFACE = 1.8 V", and
# UG-570 Rev. A Table 49:
#   tCP   16.276 ns min (DATA_CLK 61.44 MHz max; constrained here at the maximum)
#   tMP   45 % .. 55 % of tCP (DATA_CLK and FB_CLK pulse width) -> shortest half period 7.324 ns
#   tDDRX 0 .. 1.5 ns   DATA_CLK edge to P0 data
#   tDDDV 0 .. 1.0 ns   DATA_CLK edge to RX_FRAME
#   tSTX  1 ns setup, tHTX 0 ns hold, P1 and TX_FRAME to FB_CLK
# Board: P0/P1 bus 33 to 37 mm, routed with the clocks; +-0.1 ns allowed for clock/data skew.

# ---------------------------------------------------------------------------------------------
# Receive: DATA_CLK -> IBUF -> BUFG; data -> IBUF -> IDELAYE2 -> IDDR.
# The word launched by DATA_CLK edge E is captured by the same edge E after the BUFG delay
# ("same-edge" capture). Written as an input delay relative to the opposite edge before E:
#   max = tCP/2 + tDDRX(max) + skew = 8.138 + 1.5 + 0.1 = 9.738
#   min = tMP(min) + tDDRX(min) - skew = 7.324 + 0 - 0.1   = 7.224
# Setup slack is then BUFG delay - data path - 1.6 ns; hold slack 7.224 + data path - BUFG delay.
# Without a clock delay Vivado 2026.2 gave: clock path 1.40 ns, data path 0.66 ns -> setup -0.93 ns,
# hold +4.34 ns (fails with AD9363 reg 0x006 at 0). The PHY therefore puts a fixed IDELAYE2
# (CLK_DLY_TAPS, default 20 = 1.56 ns + insertion and routing) on DATA_CLK before the BUFG: capture
# clock delay 2.82 ns at 16 taps. Vivado 2026.2 (routed, data taps 0), RX P0 setup / hold:
#   12 taps 0.197 / 2.627 ns, 16 taps 0.491 / 2.285 ns, 20 taps 0.785 / 1.940 ns, 24 taps 1.079 / 1.598,
#   28 taps 1.372 / 1.257 ns (73 ps per tap; same after the 2026-12-04 routing pin swaps).
# 28 taps is about the centre; 20 stays the default (the tuning range is the data IDELAY taps). The data IDELAY taps delay the data, which takes
# from setup and adds to hold.
create_clock -name ad_data_clk -period 16.276 [get_ports ad9363_data_clk]
set_input_delay -clock ad_data_clk -max 9.738 [get_ports {ad9363_rx_data[*]}]
set_input_delay -clock ad_data_clk -min 7.224 [get_ports {ad9363_rx_data[*]}]
set_input_delay -clock ad_data_clk -clock_fall -max 9.738 -add_delay [get_ports {ad9363_rx_data[*]}]
set_input_delay -clock ad_data_clk -clock_fall -min 7.224 -add_delay [get_ports {ad9363_rx_data[*]}]
#   RX_FRAME: tDDDV 0 .. 1.0 ns
set_input_delay -clock ad_data_clk -max 9.238 [get_ports ad9363_rx_frame]
set_input_delay -clock ad_data_clk -min 7.224 [get_ports ad9363_rx_frame]
set_input_delay -clock ad_data_clk -clock_fall -max 9.238 -add_delay [get_ports ad9363_rx_frame]
set_input_delay -clock ad_data_clk -clock_fall -min 7.224 -add_delay [get_ports ad9363_rx_frame]

# ---------------------------------------------------------------------------------------------
# Transmit: P1, TX_FRAME and FB_CLK all leave through ODDRs on the same (delayed) DATA_CLK BUFG, so
# FB_CLK is edge aligned with the data at the pins. The AD9363 delays FB_CLK internally by reg
# 0x007 bits 7:4 (FB_CLK delay); with that delay each word is captured by the FB_CLK edge that
# matches the DATA_CLK edge that launched it ("same-edge"). Constrained for the driver default
# 0x007 = 0x70: 7 steps, taken as 2.1 ns (about 0.3 ns per step; the step size is not in the data
# sheet: check it on the bench with the PRBS sweep). Written against the opposite FB_CLK edge:
#   setup: data + tSTX <= same edge + d7       -> max = tSTX - d7 + tCP/2 + skew = 1.0 - 2.1 + 8.138 + 0.1 = 7.138
#   hold : data after the previous (opposite) edge + d7 + tHTX, that edge as late as tMP min allows
#          -> min = -(tCP/2 - tMP(min)) - d7 - tHTX - skew = -0.814 - 2.1 - 0 - 0.1 = -3.014
# rise->rise and fall->fall pairs are not real captures: false paths.
# Vivado 2026.2 (routed) with these numbers: TX setup +0.722 ns, hold +4.858 ns. So d7 may be
# about 1.4 to 6.9 ns; 0x70 sits near the setup end (0xA0, 10 steps, would centre it at 0.3 ns/step).
create_generated_clock -name ad_fb_clk -divide_by 1 -source [get_pins -hierarchical -filter {NAME =~ *i_fb_oddr/C}] [get_ports ad9363_fb_clk]
set_output_delay -clock ad_fb_clk -max 7.138 [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -min -3.014 [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -clock_fall -max 7.138 -add_delay [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -clock_fall -min -3.014 -add_delay [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_false_path -rise_from [get_clocks ad_data_clk] -rise_to [get_clocks ad_fb_clk]
set_false_path -fall_from [get_clocks ad_data_clk] -fall_to [get_clocks ad_fb_clk]

# The fixed DATA_CLK IDELAY reaches its BUFG through general routing (only IBUF -> BUFG is
# dedicated). The delay is timed; this only stops the placer from refusing the route (the
# 2026-12-04 run routed it).
set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets -of_objects [get_pins -hierarchical -filter {NAME =~ *i_clk_idelay/DATAOUT}]]

# ---------------------------------------------------------------------------------------------
# AD9363 CLK_OUT (N3, SRCC): only counted (clk_meter). At most 61.44 MHz (UG-570).
create_clock -name ad_clk_out -period 16.276 [get_ports ad9363_clk_out]
set_clock_groups -asynchronous -group [get_clocks ad_clk_out]

# ---------------------------------------------------------------------------------------------
# Slow pins. Two-stage MISO synchronizers. Budget at most 6 ns each
# for FPGA SCK launch and MISO capture, leaving 12 ns (AD9363) or
# 36 ns (SX1262) for board flight time and slave response at minimum div.
set_max_delay -datapath_only 6.0 -from [get_pins -hierarchical -filter {NAME =~ */spi_clk_reg/C || NAME =~ */spi_sck_reg/C}] -to [get_ports {ad9363_spi_clk lora_sck}]
set_max_delay -datapath_only 6.0 -from [get_ports {ad9363_spi_miso lora_miso}]
# Control pins are levels (ENABLE/TXNRX are edge-detected by FB_CLK inside the AD9363; in SPI ENSM
# mode they are ignored).
set_false_path -to   [get_ports {ad9363_spi_cs_n ad9363_spi_mosi}]
set_false_path -to   [get_ports {ad9363_enable ad9363_txnrx ad9363_reset_n ad9363_en_agc ad9363_sync_in}]
set_false_path -from [get_ports {pg_all pcie_x1_rst_n}]
set_false_path -to   [get_ports {user_led* fan_pwm pps_out}]
# SX1262 (sys flops, SCK <= 15.625 MHz) and its level/IRQ pins.
set_false_path -to   [get_ports {lora_nss lora_mosi lora_nreset}]
set_false_path -from [get_ports {lora_busy lora_dio1}]
