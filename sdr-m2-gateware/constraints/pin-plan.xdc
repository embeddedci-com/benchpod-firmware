# SDR M.2 card pin plan, XC7A35T-2CSG325I. Generated with pin-plan.md; not yet run through Vivado.
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property CONFIG_MODE SPIx4 [current_design]
# Configuration from the QSPI flash (W25Q128JV) with the 80 MHz EMCCLK oscillator on K18.
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property BITSTREAM.CONFIG.EXTMASTERCCLK_EN DIV-1 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
# 80 MHz CCLK: flash tCLQV 6 ns + FPGA setup 3 ns > half a period, so sample on the falling edge (review R7).
set_property BITSTREAM.CONFIG.SPI_FALL_EDGE YES [current_design]
# RF polarity (pin-plan.md): the TX A antenna outputs (TX1A, TX2A) are inverted at the baluns relative to the
# AD9363 convention; the gateware/driver negates I and Q on transmit (or calibration absorbs the 180 deg).
# RX A (RX1A, RX2A) is inverted too: the gateware negates RX A I and Q on receive. The loopback TX B -> RX C is not inverted, so loopback and over-the-air differ by 180 deg.

set_property -dict {PACKAGE_PIN P4   IOSTANDARD LVCMOS18} [get_ports AD_DATA_CLK_P]  ;# bank 34 IO_L12P_T1_MRCC_34
set_property -dict {PACKAGE_PIN R2   IOSTANDARD LVCMOS18} [get_ports AD_FB_CLK_P]  ;# bank 34 IO_L13P_T2_MRCC_34
set_property -dict {PACKAGE_PIN R3   IOSTANDARD LVCMOS18} [get_ports AD_RX_FRAME_P]  ;# bank 34 IO_L14P_T2_SRCC_34
set_property -dict {PACKAGE_PIN M4   IOSTANDARD LVCMOS18} [get_ports AD_TX_FRAME_P]  ;# bank 34 IO_L10P_T1_34
set_property -dict {PACKAGE_PIN N3   IOSTANDARD LVCMOS18} [get_ports AD_CLK_OUT]  ;# bank 34 IO_L11P_T1_SRCC_34
set_property -dict {PACKAGE_PIN T4   IOSTANDARD LVCMOS18} [get_ports AD_P0_D1]  ;# bank 34 IO_L17P_T2_34
set_property -dict {PACKAGE_PIN T3   IOSTANDARD LVCMOS18} [get_ports AD_P0_D0]  ;# bank 34 IO_L17N_T2_34
set_property -dict {PACKAGE_PIN V3   IOSTANDARD LVCMOS18} [get_ports AD_P0_D3]  ;# bank 34 IO_L16P_T2_34
set_property -dict {PACKAGE_PIN V2   IOSTANDARD LVCMOS18} [get_ports AD_P0_D2]  ;# bank 34 IO_L16N_T2_34
set_property -dict {PACKAGE_PIN M2   IOSTANDARD LVCMOS18} [get_ports AD_P0_D5]  ;# bank 34 IO_L7P_T1_34
set_property -dict {PACKAGE_PIN M1   IOSTANDARD LVCMOS18} [get_ports AD_P0_D4]  ;# bank 34 IO_L7N_T1_34
set_property -dict {PACKAGE_PIN N1   IOSTANDARD LVCMOS18} [get_ports AD_P0_D7]  ;# bank 34 IO_L9P_T1_DQS_34
set_property -dict {PACKAGE_PIN P1   IOSTANDARD LVCMOS18} [get_ports AD_P0_D6]  ;# bank 34 IO_L9N_T1_DQS_34
set_property -dict {PACKAGE_PIN U2   IOSTANDARD LVCMOS18} [get_ports AD_P0_D9]  ;# bank 34 IO_L15P_T2_DQS_34
set_property -dict {PACKAGE_PIN U1   IOSTANDARD LVCMOS18} [get_ports AD_P0_D8]  ;# bank 34 IO_L15N_T2_DQS_34
set_property -dict {PACKAGE_PIN M6   IOSTANDARD LVCMOS18} [get_ports AD_P0_D11]  ;# bank 34 IO_L8P_T1_34
set_property -dict {PACKAGE_PIN N6   IOSTANDARD LVCMOS18} [get_ports AD_P0_D10]  ;# bank 34 IO_L8N_T1_34
set_property -dict {PACKAGE_PIN R7   IOSTANDARD LVCMOS18} [get_ports AD_P1_D1]  ;# bank 34 IO_L22P_T3_34
set_property -dict {PACKAGE_PIN T7   IOSTANDARD LVCMOS18} [get_ports AD_P1_D0]  ;# bank 34 IO_L22N_T3_34
set_property -dict {PACKAGE_PIN V8   IOSTANDARD LVCMOS18} [get_ports AD_P1_D3]  ;# bank 34 IO_L24P_T3_34
set_property -dict {PACKAGE_PIN V7   IOSTANDARD LVCMOS18} [get_ports AD_P1_D2]  ;# bank 34 IO_L24N_T3_34
set_property -dict {PACKAGE_PIN U7   IOSTANDARD LVCMOS18} [get_ports AD_P1_D5]  ;# bank 34 IO_L23P_T3_34
set_property -dict {PACKAGE_PIN V6   IOSTANDARD LVCMOS18} [get_ports AD_P1_D4]  ;# bank 34 IO_L23N_T3_34
set_property -dict {PACKAGE_PIN R5   IOSTANDARD LVCMOS18} [get_ports AD_P1_D7]  ;# bank 34 IO_L21P_T3_DQS_34
set_property -dict {PACKAGE_PIN T5   IOSTANDARD LVCMOS18} [get_ports AD_P1_D6]  ;# bank 34 IO_L21N_T3_DQS_34
set_property -dict {PACKAGE_PIN U6   IOSTANDARD LVCMOS18} [get_ports AD_P1_D9]  ;# bank 34 IO_L20P_T3_34
set_property -dict {PACKAGE_PIN U5   IOSTANDARD LVCMOS18} [get_ports AD_P1_D8]  ;# bank 34 IO_L20N_T3_34
set_property -dict {PACKAGE_PIN U4   IOSTANDARD LVCMOS18} [get_ports AD_P1_D11]  ;# bank 34 IO_L18P_T2_34
set_property -dict {PACKAGE_PIN V4   IOSTANDARD LVCMOS18} [get_ports AD_P1_D10]  ;# bank 34 IO_L18N_T2_34
set_property -dict {PACKAGE_PIN K6   IOSTANDARD LVCMOS18} [get_ports AD_SPI_CS_N]  ;# bank 34 IO_L1P_T0_34
set_property -dict {PACKAGE_PIN K5   IOSTANDARD LVCMOS18} [get_ports AD_SPI_CLK]  ;# bank 34 IO_L1N_T0_34
set_property -dict {PACKAGE_PIN J5   IOSTANDARD LVCMOS18} [get_ports AD_SPI_DI]  ;# bank 34 IO_L2P_T0_34
set_property -dict {PACKAGE_PIN J4   IOSTANDARD LVCMOS18} [get_ports AD_SPI_DO]  ;# bank 34 IO_L2N_T0_34
set_property -dict {PACKAGE_PIN K2   IOSTANDARD LVCMOS18} [get_ports AD_ENABLE]  ;# bank 34 IO_L3P_T0_DQS_34
set_property -dict {PACKAGE_PIN K1   IOSTANDARD LVCMOS18} [get_ports AD_TXNRX]  ;# bank 34 IO_L3N_T0_DQS_34
set_property -dict {PACKAGE_PIN K3   IOSTANDARD LVCMOS18} [get_ports AD_RESET_N]  ;# bank 34 IO_L4P_T0_34
set_property -dict {PACKAGE_PIN L2   IOSTANDARD LVCMOS18} [get_ports AD_EN_AGC]  ;# bank 34 IO_L4N_T0_34
# AD_SYNC_IN: AD9361 option only (R66 DNP). On the AD9363 build H5 is grounded through R65: drive low or leave unused.
set_property -dict {PACKAGE_PIN J6   IOSTANDARD LVCMOS18} [get_ports AD_SYNC_IN]  ;# bank 34 IO_0_34
# AD9363 CTRL_IN/OUT are not connected to the FPGA (dropped for the BGA escape): CTRL_OUT0-7 are left open at the AD9363, CTRL_IN0-3 are tied to GND there. Everything they do is also available over SPI.
set_property -dict {PACKAGE_PIN K16  IOSTANDARD LVCMOS33} [get_ports FLASH_D0_MOSI]  ;# bank 14 IO_L1P_T0_D00_MOSI_14
set_property -dict {PACKAGE_PIN L17  IOSTANDARD LVCMOS33} [get_ports FLASH_D1_MISO]  ;# bank 14 IO_L1N_T0_D01_DIN_14
set_property -dict {PACKAGE_PIN J15  IOSTANDARD LVCMOS33} [get_ports FLASH_D2_WP]  ;# bank 14 IO_L2P_T0_D02_14
set_property -dict {PACKAGE_PIN J16  IOSTANDARD LVCMOS33} [get_ports FLASH_D3_HOLD]  ;# bank 14 IO_L2N_T0_D03_14
set_property -dict {PACKAGE_PIN L15  IOSTANDARD LVCMOS33} [get_ports FLASH_CS_N]  ;# bank 14 IO_L6P_T0_FCS_B_14
# J18 PUDC_B is not a design port: strapped by R7 1k to +3V3 (VCCO_14), UG470 asks <= 1k to VCCO_14 or GND; never drive it.
# CFG_EMCCLK (K18) is for configuration only and not clock-capable: gateware clocks come from CLK_FPGA (P14, MRCC).
set_property -dict {PACKAGE_PIN K18  IOSTANDARD LVCMOS33} [get_ports CFG_EMCCLK]  ;# bank 14 IO_L3N_T0_DQS_EMCCLK_14
set_property -dict {PACKAGE_PIN P14  IOSTANDARD LVCMOS33} [get_ports CLK_FPGA]  ;# bank 14 IO_L12P_T1_MRCC_14
set_property -dict {PACKAGE_PIN T14  IOSTANDARD LVCMOS33} [get_ports PCIE_PERST_N]  ;# bank 14 IO_L13P_T2_MRCC_14
set_property -dict {PACKAGE_PIN R16  IOSTANDARD LVCMOS33} [get_ports PPS_IN]  ;# bank 14 IO_L14P_T2_SRCC_14
set_property -dict {PACKAGE_PIN R17  IOSTANDARD LVCMOS33} [get_ports PPS_OUT]  ;# bank 14 IO_L14N_T2_SRCC_14
set_property -dict {PACKAGE_PIN M16  IOSTANDARD LVCMOS33} [get_ports LED0]  ;# bank 14 IO_L7P_T1_D09_14
set_property -dict {PACKAGE_PIN M17  IOSTANDARD LVCMOS33} [get_ports LED1]  ;# bank 14 IO_L7N_T1_D10_14
set_property -dict {PACKAGE_PIN M14  IOSTANDARD LVCMOS33} [get_ports LED2]  ;# bank 14 IO_L8P_T1_D11_14
set_property -dict {PACKAGE_PIN N14  IOSTANDARD LVCMOS33} [get_ports LED3]  ;# bank 14 IO_L8N_T1_D12_14
set_property -dict {PACKAGE_PIN N16  IOSTANDARD LVCMOS33} [get_ports FAN_PWM]  ;# bank 14 IO_L9P_T1_DQS_14
set_property -dict {PACKAGE_PIN N17  IOSTANDARD LVCMOS33} [get_ports FAN_TACH]  ;# bank 14 IO_L9N_T1_DQS_D13_14
set_property -dict {PACKAGE_PIN N18  IOSTANDARD LVCMOS33} [get_ports DBG_UART_TX]  ;# bank 14 IO_L10P_T1_D14_14
set_property -dict {PACKAGE_PIN P18  IOSTANDARD LVCMOS33} [get_ports DBG_UART_RX]  ;# bank 14 IO_L10N_T1_D15_14
set_property -dict {PACKAGE_PIN R18  IOSTANDARD LVCMOS33} [get_ports DBG_IO0]  ;# bank 14 IO_L15P_T2_DQS_RDWR_B_14
set_property -dict {PACKAGE_PIN T18  IOSTANDARD LVCMOS33} [get_ports DBG_IO1]  ;# bank 14 IO_L15N_T2_DQS_DOUT_CSO_B_14
set_property -dict {PACKAGE_PIN T17  IOSTANDARD LVCMOS33} [get_ports DBG_IO2]  ;# bank 14 IO_L16P_T2_CSI_B_14
set_property -dict {PACKAGE_PIN U17  IOSTANDARD LVCMOS33} [get_ports DBG_IO3]  ;# bank 14 IO_L16N_T2_A15_D31_14
set_property -dict {PACKAGE_PIN U15  IOSTANDARD LVCMOS33} [get_ports DBG_IO4]  ;# bank 14 IO_L17P_T2_A14_D30_14
set_property -dict {PACKAGE_PIN U16  IOSTANDARD LVCMOS33} [get_ports DBG_IO5]  ;# bank 14 IO_L17N_T2_A13_D29_14
set_property -dict {PACKAGE_PIN V16  IOSTANDARD LVCMOS33} [get_ports DBG_IO6]  ;# bank 14 IO_L18P_T2_A12_D28_14
set_property -dict {PACKAGE_PIN V17  IOSTANDARD LVCMOS33} [get_ports DBG_IO7]  ;# bank 14 IO_L18N_T2_A11_D27_14
set_property -dict {PACKAGE_PIN R13  IOSTANDARD LVCMOS33} [get_ports I2C_SCL]  ;# bank 14 IO_L19P_T3_A10_D26_14
set_property -dict {PACKAGE_PIN T13  IOSTANDARD LVCMOS33} [get_ports I2C_SDA]  ;# bank 14 IO_L19N_T3_A09_D25_VREF_14
set_property -dict {PACKAGE_PIN U14  IOSTANDARD LVCMOS33} [get_ports TCXO_EN]  ;# bank 14 IO_L20P_T3_A08_D24_14
set_property -dict {PACKAGE_PIN V14  IOSTANDARD LVCMOS33} [get_ports PG_ALL]  ;# bank 14 IO_L20N_T3_A07_D23_14
set_property -dict {PACKAGE_PIN V12  IOSTANDARD LVCMOS33} [get_ports RF_CTL0]  ;# bank 14 IO_L21P_T3_DQS_14
set_property -dict {PACKAGE_PIN V13  IOSTANDARD LVCMOS33} [get_ports RF_CTL1]  ;# bank 14 IO_L21N_T3_DQS_A06_D22_14
set_property -dict {PACKAGE_PIN T12  IOSTANDARD LVCMOS33} [get_ports RF_CTL2]  ;# bank 14 IO_L22P_T3_A05_D21_14
set_property -dict {PACKAGE_PIN U12  IOSTANDARD LVCMOS33} [get_ports RF_CTL3]  ;# bank 14 IO_L22N_T3_A04_D20_14

# PCIe: lane 0 on GTP X0Y3 (PG054 v3.3 Table 91, XC7A35T CSG325)
set_property PACKAGE_PIN D6 [get_ports PCIE_REFCLK_P]
set_property PACKAGE_PIN B2 [get_ports PCIE_TX_P]
set_property PACKAGE_PIN G4 [get_ports PCIE_RX_P]
