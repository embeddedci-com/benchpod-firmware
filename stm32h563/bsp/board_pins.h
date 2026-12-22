/*
 * board_pins.h — vbench-pod STM32H563ZIT6 pin map
 *
 * Derived from the board netlist (bench-pod-firmware/vbench-pod.net, MCU = U5).
 * This is the single source of truth for which STM32 pin carries which signal.
 * Phase 1 only uses the console UART; the remaining groups are captured here so
 * later phases (iCE40 SPI, I2C, RMII, USB, XSPI PSRAM) wire against this header.
 *
 * Net name (from schematic) is noted next to each pin.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/* ---------------------------------------------------------------------------
 * Console UART  — USART2 on PD5/PD6 (AF7)   [/USART2_TX, /USART2_RX]
 * ------------------------------------------------------------------------- */
#define CONSOLE_UART                 USART2
#define CONSOLE_UART_BAUD            115200u
#define CONSOLE_UART_CLK_ENABLE()    __HAL_RCC_USART2_CLK_ENABLE()
#define CONSOLE_UART_CLK_DISABLE()   __HAL_RCC_USART2_CLK_DISABLE()
#define CONSOLE_UART_IRQn            USART2_IRQn
#define CONSOLE_UART_GPIO_PORT       GPIOD
#define CONSOLE_UART_GPIO_CLK_EN()   __HAL_RCC_GPIOD_CLK_ENABLE()
#define CONSOLE_UART_TX_PIN          GPIO_PIN_5     /* PD5 */
#define CONSOLE_UART_RX_PIN          GPIO_PIN_6     /* PD6 */
#define CONSOLE_UART_GPIO_AF         GPIO_AF7_USART2

/* ---------------------------------------------------------------------------
 * iCE40 operational SPI link (signal engine) — SPI1   [/ICE_STM32_*]
 *   PA5 SCK, PA6 MISO, PB5 MOSI (AF5), PB10 CS0 (GPIO)
 *   PG1 = ICE_STM32_OTHER0 = BUSY/done (FPGA low while busy, rising edge = done)
 *   PG0 = ICE_STM32_OTHER1 = flash-bus ownership (STM32 asserts to make the
 *         iCE40 tristate the shared quad-SPI bus so the STM32 can drive it)
 *   PF15 = ICE_STM32_OTHER2 = spare
 * ------------------------------------------------------------------------- */
#define ICE_SPI                      SPI1
#define ICE_SPI_SCK_PORT             GPIOA
#define ICE_SPI_SCK_PIN              GPIO_PIN_5
#define ICE_SPI_MISO_PORT            GPIOA
#define ICE_SPI_MISO_PIN             GPIO_PIN_6
#define ICE_SPI_MOSI_PORT            GPIOB
#define ICE_SPI_MOSI_PIN             GPIO_PIN_5
#define ICE_SPI_AF                   GPIO_AF5_SPI1
#define ICE_SPI_CS_PORT              GPIOB
#define ICE_SPI_CS_PIN               GPIO_PIN_10   /* /ICE_STM32_CS0 */
#define ICE_BUSY_PORT                GPIOG         /* /ICE_STM32_OTHER0 (PG1) */
#define ICE_BUSY_PIN                 GPIO_PIN_1
#define ICE_BUSY_EXTI_IRQn           EXTI1_IRQn
#define ICE_FLASH_OWN_PORT           GPIOG         /* /ICE_STM32_OTHER1 (PG0) */
#define ICE_FLASH_OWN_PIN            GPIO_PIN_0
#define ICE_SPARE_PORT               GPIOF         /* /ICE_STM32_OTHER2 (PF15) */
#define ICE_SPARE_PIN                GPIO_PIN_15

/* ---------------------------------------------------------------------------
 * Shared quad-SPI bus (XSPI) — iCE40 cfg-flash (W25Q64, U2) + PSRAM (APS6404L,
 * U7) + iCE40 (U1).  Two chip-selects.   [/ICE_SCLK, /ICE_SPI_SO/SI, /ICE_IO2/3]
 *   PF10 SCLK, PF8 IO0, PF9 IO1, PF7 IO2, PF6 IO3
 *   /ICE_SS (cfg-flash CS) and /ICE_SS_PSRAM (PSRAM CS): PE3 and PE4, on digital v4 PB6 and
 *   PC11.  Chosen per revision at boot (qspi_cs.h), so the macros below read RAM variables.
 *   PF13 = /ICE_CRESET,  PF14 = /ICE_CDONE
 * ------------------------------------------------------------------------- */
#define XSPI_SCLK_PORT               GPIOF
#define XSPI_SCLK_PIN                GPIO_PIN_10
#define XSPI_IO0_PORT                GPIOF
#define XSPI_IO0_PIN                 GPIO_PIN_8
#define XSPI_IO1_PORT                GPIOF
#define XSPI_IO1_PIN                 GPIO_PIN_9
#define XSPI_IO2_PORT                GPIOF
#define XSPI_IO2_PIN                 GPIO_PIN_7
#define XSPI_IO3_PORT                GPIOF
#define XSPI_IO3_PIN                 GPIO_PIN_6
#include "qspi_cs.h"
#define ICE_FLASH_CS_PORT            (qspi_cs.flash_port)   /* /ICE_SS: PE3, v4 PB6 */
#define ICE_FLASH_CS_PIN             (qspi_cs.flash_pin)
#define PSRAM_CS_PORT                (qspi_cs.psram_port)   /* /ICE_SS_PSRAM: PE4, v4 PC11 */
#define PSRAM_CS_PIN                 (qspi_cs.psram_pin)
#define ICE_CRESET_PORT              GPIOF         /* /ICE_CRESET (PF13) */
#define ICE_CRESET_PIN               GPIO_PIN_13
#define ICE_CDONE_PORT               GPIOF         /* /ICE_CDONE (PF14) */
#define ICE_CDONE_PIN                GPIO_PIN_14

/* ---------------------------------------------------------------------------
 * I2C0 power/IO bus — STM32 I2C1 on PB8/PB9 (AF4)   [/I2C0_SCL, /I2C0_SDA]
 *   Devices: INA2xx current monitors (U29/U33, U35 on the USB path), TCA9554 U56 (eFuse
 *   control), and on digital v4 the TCA6416A pull expanders U18/U54 (pull_exp.h)
 *   PA8 = /EFUSE_INT (TCA9554 U56 INT)
 * ------------------------------------------------------------------------- */
#define PWR_I2C                      I2C1
#define PWR_I2C_SCL_PORT             GPIOB
#define PWR_I2C_SCL_PIN              GPIO_PIN_8
#define PWR_I2C_SDA_PORT             GPIOB
#define PWR_I2C_SDA_PIN              GPIO_PIN_9
#define PWR_I2C_AF                   GPIO_AF4_I2C1

/* ---------------------------------------------------------------------------
 * Module link (digital v3r3): the analog module on CN1, a 24-pin 1.0 mm FFC
 *   PF0 = MOD_I2C_SDA, PF1 = MOD_I2C_SCL: STM32 I2C2 (AF4), 4.7k pull-ups (R193/R194)
 *   PD8  = MOD_RESET#     (not connected on the module today; left alone)
 *   PD9  = MOD_PRESENT#   10k pull-up (R186); the module ties it to GND
 *   PD10 = MOD_PWR_EN     U59 SY6280AAC, +5V_MOD (~1.45 A); 10k pull-up (R183): on at power-up
 *   PD13 = MOD_SPARE      (not connected on the module; left alone)
 *   PD14 = BRIDGE_PWR_EN  U60 SY6280AAC, the always-on USB-A bridge port (~1 A); 10k pull-up
 *                         (R190): on at power-up
 * On every earlier board PD8..PD15 go to the H3 user header and PF0/PF1 to the H2 header (with
 * pull-ups on the one-piece analog boards), so none of these is driven unless the board is
 * recognised as digital v3r3 (module_link.h).
 * ------------------------------------------------------------------------- */
#define MOD_I2C                      I2C2
#define MOD_I2C_SCL_PORT             GPIOF
#define MOD_I2C_SCL_PIN              GPIO_PIN_1
#define MOD_I2C_SDA_PORT             GPIOF
#define MOD_I2C_SDA_PIN              GPIO_PIN_0
#define MOD_I2C_AF                   GPIO_AF4_I2C2
#define MOD_GPIO_PORT                GPIOD
#define MOD_GPIO_CLK_EN()            __HAL_RCC_GPIOD_CLK_ENABLE()
#define MOD_PRESENT_PIN              GPIO_PIN_9
#define MOD_PWR_EN_PIN               GPIO_PIN_10
#define BRIDGE_PWR_EN_PIN            GPIO_PIN_14

#define EFUSE_INT_PORT               GPIOA
#define EFUSE_INT_PIN                GPIO_PIN_8

/* ---------------------------------------------------------------------------
 * RMII Ethernet — LAN8742A (U6), REF_CLK supplied by PHY into PA1 (AF11)
 *   PA1 REF_CLK, PA2 MDIO, PC1 MDC, PA7 CRS_DV, PC4 RXD0, PC5 RXD1,
 *   PG13 TXD0, PB15 TXD1, PG11 TX_EN, PE2 PHY nRST (GPIO)
 * ------------------------------------------------------------------------- */
#define RMII_NRST_PORT               GPIOE
#define RMII_NRST_PIN                GPIO_PIN_2

/* ---------------------------------------------------------------------------
 * USB-FS (CDC) — USB_DRD_FS on PA11 (D-) / PA12 (D+)   [/P_USB_D-, /P_USB_D+]
 * ------------------------------------------------------------------------- */
/* handled by the USB device stack; pins fixed by silicon */

/* ---------------------------------------------------------------------------
 * LA bank Vio control
 *   PG3 = /LA_VCCIO_SWITCH (-> TPS2116 mux),  PG4 = /LA_VCCIO_ST (status)
 * ------------------------------------------------------------------------- */
/* v4r1 only. PE0 = REF_MODE (U67 MODE), PE5 = CAN_STB, PE7 = LA_CONNECT.
   PG5 high pulls PR1 low through Q3. PF4 high sinks reset via Q7. */
#define VREF_MODE_PORT GPIOE
#define VREF_MODE_PIN GPIO_PIN_0
#define CAN_STB_PORT GPIOE
#define CAN_STB_PIN GPIO_PIN_5
#define LA_CONNECT_PORT GPIOE
#define LA_CONNECT_PIN GPIO_PIN_7
#define LA_VCCIO_SW_PORT             GPIOG
#define LA_VCCIO_SW_PIN              GPIO_PIN_3
#define LA_VCCIO_ST_PORT             GPIOG
#define LA_VCCIO_ST_PIN              GPIO_PIN_4

/* ---------------------------------------------------------------------------
 * CAN — TCAN1044 transceiver (U10) on FDCAN1.   [/FDCAN1_TX, /FDCAN1_RX]
 *   PD1 = FDCAN1_TX, PD0 = FDCAN1_RX (AF9).
 *   PA4 = /CAN_TERM_CTRL — drives one half of U24 (SN74LVC2G66) to switch the
 *         120 Ω bus termination in/out (high = termination engaged).
 *   The transceiver's STB (standby) pin is strapped by a resistor, not the MCU.
 *   Bus screw terminal = CAN+ / CAN-.  See can_bus.c.
 * ------------------------------------------------------------------------- */
#define CAN_FD                       FDCAN1
#define CAN_GPIO_PORT                GPIOD
#define CAN_GPIO_CLK_EN()            __HAL_RCC_GPIOD_CLK_ENABLE()
#define CAN_TX_PIN                   GPIO_PIN_1    /* PD1 -> U10 TXD */
#define CAN_RX_PIN                   GPIO_PIN_0    /* PD0 <- U10 RXD */
#define CAN_GPIO_AF                  GPIO_AF9_FDCAN1
#define CAN_IRQn                     FDCAN1_IT0_IRQn
#define CAN_TERM_PORT                GPIOA         /* /CAN_TERM_CTRL (PA4) */
#define CAN_TERM_PIN                 GPIO_PIN_4
#define CAN_TERM_CLK_EN()            __HAL_RCC_GPIOA_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * ESP32-C3-MINI-1 (U4) Wi-Fi co-processor — esp-hosted SPI link
 *   STM32 is SPI master; ESP32 is the Wi-Fi NIC running esp-hosted slave fw.
 *   SPI4: SCK PE12, MISO PE13, MOSI PE14 (AF5).  CS PB2 is a software GPIO.
 *   Slave-driven status lines:  HANDSHAKE PB0 (slave ready for a transaction),
 *   DATA_READY PB1 (slave has a frame to send).  Host-driven control:
 *   EN PF11 (reset, active-low: low = held in reset), BOOT PF12 (IO9 strap;
 *   high = normal boot, low = serial download for flashing).
 *   UART fallback (unused for SPI): USART1 TX PA9 / RX PA10 (AF7).
 * ------------------------------------------------------------------------- */
#define ESP_SPI                      SPI4
#define ESP_SPI_SCK_PORT             GPIOE
#define ESP_SPI_SCK_PIN              GPIO_PIN_12
#define ESP_SPI_MISO_PORT            GPIOE
#define ESP_SPI_MISO_PIN             GPIO_PIN_13
#define ESP_SPI_MOSI_PORT            GPIOE
#define ESP_SPI_MOSI_PIN             GPIO_PIN_14
#define ESP_SPI_AF                   GPIO_AF5_SPI4
#define ESP_CS_PORT                  GPIOB         /* /ESP32_CS  (PB2, GPIO)   */
#define ESP_CS_PIN                   GPIO_PIN_2
#define ESP_HANDSHAKE_PORT           GPIOB         /* /ESP32_HANDSHAKE (PB0)   */
#define ESP_HANDSHAKE_PIN            GPIO_PIN_0
#define ESP_DATAREADY_PORT           GPIOB         /* /ESP32_DATAREADY (PB1)   */
#define ESP_DATAREADY_PIN            GPIO_PIN_1
#define ESP_EN_PORT                  GPIOF         /* /ESP32_EN  (PF11, reset) */
#define ESP_EN_PIN                   GPIO_PIN_11
#define ESP_BOOT_PORT                GPIOF         /* /ESP32_BOOT (PF12, IO9)  */
#define ESP_BOOT_PIN                 GPIO_PIN_12
/* USART1 to the ESP32-C3 ROM UART (RXD0/TXD0) — used only to flash the C3's
 * serial download bootloader (esp_rom_flash.c).  Not used by the SPI transport. */
#define ESP_UART                     USART1
#define ESP_UART_GPIO_PORT           GPIOA
#define ESP_UART_TX_PIN              GPIO_PIN_9    /* PA9  -> ESP32 RXD0 (U4 pin30) */
#define ESP_UART_RX_PIN              GPIO_PIN_10   /* PA10 <- ESP32 TXD0 (U4 pin31) */
#define ESP_UART_GPIO_AF             GPIO_AF7_USART1

/* ---------------------------------------------------------------------------
 * Board revision strap (rev3+)   [Net-(U5-PA3), MCU pin 37]
 *   PA3 sits on a 1 k (R164, to +3V3) / 10 k (R163, to GND) divider, so a rev3
 *   board holds it at ~3.0 V.  On v2 the pin is a NC pad.  Detection is a
 *   digital pull-down test (NC collapses to 0, the divider does not), then an
 *   ADC read of the strap voltage so a future revision can be told apart by its
 *   divider ratio.  See board_rev.c.
 *   PA3 = ADC12_INP15 (DS14258 Table 12, "Pin/ball definition").
 * ------------------------------------------------------------------------- */
#define BOARD_REV_PORT               GPIOA
#define BOARD_REV_PIN                GPIO_PIN_3
#define BOARD_REV_CLK_EN()           __HAL_RCC_GPIOA_CLK_ENABLE()
#define BOARD_REV_ADC_CH             ADC_CHANNEL_15
/* Nominal strap voltage of a rev3 board: 3300 * 10k/(10k+1k). */
#define BOARD_REV_V3_NOMINAL_MV      3000
/* Analog v3r2: R164 2.2k over R163 10k: 3300 * 10k/(10k+2.2k). */
#define BOARD_REV_V3R2_NOMINAL_MV    2705
/* Digital v4: R164 1k over R163 100k: 3300 * 100k/(100k+1k). */
#define BOARD_REV_V4_NOMINAL_MV    3267

/* ---------------------------------------------------------------------------
 * Second revision strap (digital v4+)   [/BOARD_REV2, PF12, MCU pin 50]
 *   R226 10 k to +3V3 over R227 10 k to GND: 1.65 V on digital v4. The first
 *   strap (PA3) sits at the top of its range on v4, so later revisions change
 *   this divider instead. Read only when PA3 says v4 or later: on every older
 *   board PF12 is something else (ESP32_BOOT on v3r2 and older) and is never
 *   touched. See board_rev.c.
 *   PF12 = ADC1_INP6 (datasheet pin table, pin 50).
 * ------------------------------------------------------------------------- */
#define BOARD_REV2_PORT              GPIOF
#define BOARD_REV2_PIN               GPIO_PIN_12
#define BOARD_REV2_CLK_EN()          __HAL_RCC_GPIOF_CLK_ENABLE()
#define BOARD_REV2_ADC_CH            ADC_CHANNEL_6
/* Digital v4: 10k/10k, half the rail. */
#define BOARD_REV2_V4_NOMINAL_MV   1650

/* ---------------------------------------------------------------------------
 * J1 pin 21 VREF_OUT (digital v4 only: board_caps()->vref_out)
 *   U67 (TPS2116, manual mode) feeds pin 21 and the pull expanders' VCCP from VIN1 = LA_VCCIO
 *   (the bank, 1.8 or 3.3 V) or VIN2 = VREF_5V (U68 SY6280 switch from +5V).
 *   A 1k bleeder from pin 21 to GND brings it down to the bank after 5 V (1.2 ms time constant,
 *   plus 1 ms per uF of DUT capacitance): U67 keeps VIN1 off while pin 21 is above it.
 *   The bank's own mux (U8) gets its 3.3 V input (+3V3_LA) from +3V3 through a current-limited
 *   SY6280 (about 0.68 A, always on, no MCU pin): a short on pin 21 at 3.3 V takes the LA bank
 *   down with it, not the MCU's +3V3.
 *   v4r1: PE0 high enables U67 and PG5 high selects 5 V via Q3. Both low = off.
 *   v4: PG5 VREF_SEL  -> U67 PR1, R208 100 k to +3V3: high or released = VIN1 (follow the bank),
 *                    low = VIN2 (5 V).  [MCU pin 90]
 *   PG6 VREF_5V_EN -> U68 EN, R209 100 k to GND: high = 5 V switch on.  [MCU pin 91]
 *   PF11 VREF_SENSE <- R224 200 k from pin 21 / R225 100 k to GND, C289 100 n: one third of
 *                    pin 21, a 6.7 ms filter.  ADC1_INP2 (datasheet pin table, pin 49).  PF11 was
 *                    ESP32_EN on boards with the C3 (v3r2 and older); v3r3+ has no C3, and every
 *                    C3 user of the pin is gated on esp_wifi_ctrl_module_present().
 *   Never select VIN2 while the 5 V switch is off: pin 21 (and every pull-up) would drop to 0 V.
 *   Back from 5 V: PULL_RST low, select the bank, then the 5 V switch off (vref_out_set_source).
 *   On every older board these three pins are something else and are never touched.
 * ------------------------------------------------------------------------- */
#define VREF_SEL_PORT                GPIOG
#define VREF_SEL_PIN                 GPIO_PIN_5
#define VREF_5V_EN_PORT              GPIOG
#define VREF_5V_EN_PIN               GPIO_PIN_6
#define VREF_SENSE_PORT              GPIOF
#define VREF_SENSE_PIN               GPIO_PIN_11
#define VREF_SENSE_ADC_CH            ADC_CHANNEL_2
/* R224 + R225 over R225. */
#define VREF_SENSE_MUL               3

/* ---------------------------------------------------------------------------
 * LA pull expanders' reset (digital v4 only: board_caps()->pull_expanders)
 *   PG7 PULL_RST -> U18 and U54 /RESET, R64 10 k to GND: both TCA6416A held in reset (every
 *   port an input, every pull off) until firmware drives it high.  pull_exp.c.  [MCU pin 92]
 * USB switch (digital v4 only: board_caps()->usb_sel)
 *   PC9 USB_SEL -> U64 S, R202 10 k to GND: low = USB-C (the default), high = the USB-A host
 *   port.  Driven only by the USB host role (usb_device.c, USB_HOST=1).  [MCU pin 99]
 * ------------------------------------------------------------------------- */
#define PULL_RST_PORT                GPIOG
#define PULL_RST_PIN                 GPIO_PIN_7
#define USB_SEL_PORT                 GPIOC
#define USB_SEL_PIN                  GPIO_PIN_9

/* ---------------------------------------------------------------------------
 * J1 pins 17 and 18, the switched DUT supplies (digital v4 only: board_caps()->supply_3v3_1v8)
 *   PE4 DUT_3V3_EN -> U69 SY6280AAC EN (pin 17 +3V3_DUT, ~1.45 A limit, reverse blocking),
 *                     100 k to GND: off until firmware drives it high.  [MCU pin 3]
 *   PE3 DUT_1V8_EN -> U70 AP2112K-1.8 EN (pin 18 +1V8_DUT, its own regulator), 100 k to GND.
 *                     [MCU pin 2]
 *   Up to digital v3r3 PE3/PE4 are the quad bus chip-selects; digital v4 moves those to PB6/PC11
 *   (qspi_cs.h), which frees PE3/PE4 for these enables.  On every older board pins 17 and 18 are
 *   always on and dut_supply.c never touches PE3/PE4.  v4 means both revision straps agree
 *   (board_rev.c); any doubt runs as v3, which keeps PE3/PE4 as the chip-selects.
 * ------------------------------------------------------------------------- */
#define DUT_3V3_EN_PORT              GPIOE
#define DUT_3V3_EN_PIN               GPIO_PIN_4
#define DUT_1V8_EN_PORT              GPIOE
#define DUT_1V8_EN_PIN               GPIO_PIN_3
#define DUT_EN_CLK_EN()              __HAL_RCC_GPIOE_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * USB-C CC monitoring (rev3+)   [/CC_SENSE1 PC0, /CC_SENSE2 PC2]
 *   The pod is a USB-C sink: R76/R75 are the 5.1 k Rd pull-downs on USBC1's
 *   CC1/CC2.  Each CC line is tapped into an ADC pin through 10 k (R178/R179)
 *   with 10 n to GND (C259/C258) — the ADC input is high-Z, so the series
 *   resistor drops nothing and the pin sees the true CC voltage.  The level
 *   encodes the source's Rp advertisement (default / 1.5 A / 3.0 A) and which
 *   of the two lines is live gives the cable orientation.  See usb_cc.c.
 *   PC0 = ADC12_INP10, PC2 = ADC12_INP12 (DS14258 Table 12).
 * ------------------------------------------------------------------------- */
#define USB_CC1_PORT                 GPIOC
#define USB_CC1_PIN                  GPIO_PIN_0
#define USB_CC1_ADC_CH               ADC_CHANNEL_10
#define USB_CC2_PORT                 GPIOC
#define USB_CC2_PIN                  GPIO_PIN_2
#define USB_CC2_ADC_CH               ADC_CHANNEL_12
#define USB_CC_CLK_EN()              __HAL_RCC_GPIOC_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * Pod power cycle (digital v4)   [/PWR_CYCLE, PC10 -> Q2 2N7002 gate, R240 100 k pull-down]
 *   High: Q2 pulls the USB-C input eFuse U57's EN low, so +5V_EFUSE (the pod's own
 *   supply) goes off; C297 on EN keeps it off for ~0.6 s after the STM32 loses power,
 *   then the pod boots again.  Left alone (reset state, R240) the FET is off.
 *   Used only by reboot "hard" when board_caps()->power_cycle (pwr_cycle.h).
 * ------------------------------------------------------------------------- */
#define PWR_CYCLE_PORT               GPIOC
#define PWR_CYCLE_PIN                GPIO_PIN_10

/* ---------------------------------------------------------------------------
 * Input power alert (digital v4)   [INA3_ALERT, PE10 <- U35 INA226 ALERT, R245 10 k to +3V3]
 *   Open drain, active low: U35 (0x41) watches +5V_IN behind the USB-C input eFuse U57.
 *   An input with no pull (R245 holds it).  Read only when board_caps()->input_alert
 *   (input_alert.h); on older boards PE10 is not connected to it and stays as reset left it.
 * ------------------------------------------------------------------------- */
#define INPUT_ALERT_PORT             GPIOE
#define INPUT_ALERT_PIN              GPIO_PIN_10
#define INPUT_ALERT_CLK_EN()         __HAL_RCC_GPIOE_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * Target NRST control (rev3+)   [/NRST_CONTROL on J1 pin 22]
 *   v3: PF4 -> R174 330 R -> J1 pin 22, pulled up by R7 (10 k) to LA_VCCIO.
 *   v4: PF4 (/NRST_A, R7 10 k to LA_VCCIO) -> LSF0108 U66 channel 7 (A7/B7) ->
 *       R174 100 R -> J1 pin 22, so the line also takes a 5 V DUT.
 *   v4r1: PF4 high turns Q7 on. R7 biases the gate low and the DUT supplies the pull-up.
 *   On the older direct connections PF4 must NEVER drive high: a 3.3 V push-pull high would back-drive a lower
 *   DUT reset net.  The pin is configured OPEN-DRAIN and only ever pulled low
 *   (v3 asserted ~= LA_VCCIO * 330/10330 = 105 mV; v4 a few tens of mV through
 *   the pass FET and 100 R); released it is Hi-Z and the DUT's own level returns.
 *   See nrst_ctrl.c.
 *   On v2 this pad is NC — nrst_ctrl reports unsupported there.
 * ------------------------------------------------------------------------- */
#define NRST_CTRL_PORT               GPIOF
#define NRST_CTRL_PIN                GPIO_PIN_4
#define NRST_CTRL_CLK_EN()           __HAL_RCC_GPIOF_CLK_ENABLE()

#endif /* BOARD_PINS_H */
