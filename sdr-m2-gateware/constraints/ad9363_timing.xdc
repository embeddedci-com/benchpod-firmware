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
# Vivado 2026.2 (routed, IDELAY at 0 taps): clock path 1.40 ns, data path 0.66 ns -> setup -0.93 ns,
# hold +4.34 ns. So this fails with AD9363 reg 0x006 at 0: the DATA_CLK delay in 0x006 (bits 7:4)
# has to move the clock about 1 ns or more later (dig_tune does this, as on Pluto). The IDELAY
# taps delay the data, which only helps hold.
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
# Transmit: P1, TX_FRAME and FB_CLK all leave through ODDRs on DATA_CLK, so FB_CLK is edge aligned
# with the data at the FPGA pins. Analysed against the next FB_CLK edge (setup) and the launching
# edge (hold). The hold result is the pin-to-pin skew of the ODDR outputs: it says what the
# AD9363 gets with its FB_CLK delay (reg 0x007) at 0. The real sampling point is set by 0x007
# (dig_tune), which must give >= 1 ns setup + skew.
create_generated_clock -name ad_fb_clk -divide_by 1 -source [get_pins -hierarchical -filter {NAME =~ *i_fb_oddr/C}] [get_ports ad9363_fb_clk]
set_output_delay -clock ad_fb_clk -max 1.0 [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -min 0.0 [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -clock_fall -max 1.0 -add_delay [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
set_output_delay -clock ad_fb_clk -clock_fall -min 0.0 -add_delay [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]

# ---------------------------------------------------------------------------------------------
# AD9363 CLK_OUT (N3, SRCC): only counted (clk_meter). At most 61.44 MHz (UG-570).
create_clock -name ad_clk_out -period 16.276 [get_ports ad9363_clk_out]
set_clock_groups -asynchronous -group [get_clocks ad_clk_out]

# ---------------------------------------------------------------------------------------------
# Slow pins. SPI: SCLK <= 25 MHz from sys flops; MISO is sampled a half SCLK period after the
# launching edge (AD9363 tCO <= 8 ns), MOSI changes a half period before the sampling edge.
# Control pins are levels (ENABLE/TXNRX are edge-detected by FB_CLK inside the AD9363; in SPI ENSM
# mode they are ignored).
set_false_path -to   [get_ports {ad9363_spi_cs_n ad9363_spi_clk ad9363_spi_mosi}]
set_false_path -from [get_ports ad9363_spi_miso]
set_false_path -to   [get_ports {ad9363_enable ad9363_txnrx ad9363_reset_n ad9363_en_agc ad9363_sync_in}]
set_false_path -from [get_ports {pg_all pcie_x1_rst_n serial_rx}]
set_false_path -to   [get_ports {user_led* serial_tx fan_pwm pps_out}]
