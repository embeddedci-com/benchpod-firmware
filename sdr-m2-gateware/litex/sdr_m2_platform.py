"""LiteX platform for the SDR M.2 card (XC7A35T-2CSG325I).

The pin assignments are read from constraints/pin-plan.xdc, a copy of the hardware repo's
docs/sdr-m2-card/pin-plan.xdc (`make check-pins` diffs the two). Nothing about ball positions
is written here: data pairs are reordered during routing and only the XDC follows that.
"""

import os
import re

from litex.build.generic_platform import Pins, IOStandard, Subsignal, Misc
from litex.build.xilinx import Xilinx7SeriesPlatform

HERE    = os.path.dirname(os.path.abspath(__file__))
PIN_XDC = os.path.join(HERE, "..", "constraints", "pin-plan.xdc")


def read_pin_plan(path=PIN_XDC):
    """Returns {port: (ball, iostandard or None)} from the pin-plan XDC."""
    pins = {}
    rx_dict = re.compile(r"set_property\s+-dict\s+\{\s*PACKAGE_PIN\s+(\w+)\s+IOSTANDARD\s+(\w+)\s*\}\s+\[get_ports\s+(\w+)\]")
    rx_pin  = re.compile(r"set_property\s+PACKAGE_PIN\s+(\w+)\s+\[get_ports\s+(\w+)\]")
    with open(path) as f:
        for line in f:
            line = line.split(";#")[0].strip()
            if line.startswith("#"):
                continue
            m = rx_dict.search(line)
            if m:
                pins[m.group(3)] = (m.group(1), m.group(2))
                continue
            m = rx_pin.search(line)
            if m:
                pins[m.group(2)] = (m.group(1), None)
    return pins


def _io(p):
    def ball(name):
        return p[name][0]

    def std(name):
        return IOStandard(p[name][1])

    def sig(sub, name, *extra):
        return Subsignal(sub, Pins(ball(name)), std(name), *extra)

    def bus(sub, fmt, n):
        names = [fmt.format(i) for i in range(n)]
        stds  = {p[x][1] for x in names}
        assert len(stds) == 1, names
        return Subsignal(sub, Pins(" ".join(ball(x) for x in names)), IOStandard(stds.pop()))

    ref_p, ref_n = ball("PCIE_REFCLK_P"), "D5"   # the XDC only names the P side
    tx_p,  tx_n  = ball("PCIE_TX_P"), "B1"
    rx_p,  rx_n  = ball("PCIE_RX_P"), "G3"

    return [
        ("clk80", 0, Pins(ball("CLK_FPGA")), std("CLK_FPGA")),

        ("pcie_x1", 0,
            sig("rst_n", "PCIE_PERST_N", Misc("PULLUP=TRUE")),
            Subsignal("clk_p", Pins(ref_p)),
            Subsignal("clk_n", Pins(ref_n)),
            Subsignal("rx_p",  Pins(rx_p)),
            Subsignal("rx_n",  Pins(rx_n)),
            Subsignal("tx_p",  Pins(tx_p)),
            Subsignal("tx_n",  Pins(tx_n)),
        ),

        ("ad9363", 0,
            sig("data_clk", "AD_DATA_CLK_P"),
            sig("fb_clk",   "AD_FB_CLK_P"),
            sig("rx_frame", "AD_RX_FRAME_P"),
            sig("tx_frame", "AD_TX_FRAME_P"),
            sig("clk_out",  "AD_CLK_OUT"),
            bus("rx_data",  "AD_P0_D{}", 12),
            bus("tx_data",  "AD_P1_D{}", 12),
            sig("spi_cs_n", "AD_SPI_CS_N"),
            sig("spi_clk",  "AD_SPI_CLK"),
            sig("spi_mosi", "AD_SPI_DI"),
            sig("spi_miso", "AD_SPI_DO"),
            sig("enable",   "AD_ENABLE"),
            sig("txnrx",    "AD_TXNRX"),
            sig("reset_n",  "AD_RESET_N"),
            sig("en_agc",   "AD_EN_AGC"),
            sig("sync_in",  "AD_SYNC_IN"),
        ),

        # QSPI flash, x1 use after configuration: CCLK goes through STARTUPE2.
        ("spiflash", 0,
            sig("cs_n", "FLASH_CS_N"),
            sig("mosi", "FLASH_D0_MOSI"),
            sig("miso", "FLASH_D1_MISO"),
            sig("wp",   "FLASH_D2_WP"),
            sig("hold", "FLASH_D3_HOLD"),
        ),

        ("serial", 0,
            sig("tx", "DBG_UART_TX"),
            sig("rx", "DBG_UART_RX", Misc("PULLUP=TRUE")),
        ),

        ("user_led", 0, Pins(ball("LED0")), std("LED0")),
        ("user_led", 1, Pins(ball("LED1")), std("LED1")),
        ("user_led", 2, Pins(ball("LED2")), std("LED2")),
        ("user_led", 3, Pins(ball("LED3")), std("LED3")),

        ("fan", 0,
            sig("pwm",  "FAN_PWM"),
            sig("tach", "FAN_TACH"),
        ),

        ("pg_all",  0, Pins(ball("PG_ALL")),  std("PG_ALL")),
        ("pps_in",  0, Pins(ball("PPS_IN")),  std("PPS_IN")),
        ("pps_out", 0, Pins(ball("PPS_OUT")), std("PPS_OUT")),

        ("rf_ctl", 0, Pins(" ".join(ball(f"RF_CTL{i}") for i in range(4))), std("RF_CTL0")),

        ("dbg_io", 0, Pins(" ".join(ball(f"DBG_IO{i}") for i in range(8))), std("DBG_IO0")),

        ("i2c", 0,
            sig("scl", "I2C_SCL"),
            sig("sda", "I2C_SDA"),
        ),
    ]


class Platform(Xilinx7SeriesPlatform):
    default_clk_name   = "clk80"
    default_clk_period = 1e9 / 80e6

    def __init__(self, toolchain="vivado"):
        Xilinx7SeriesPlatform.__init__(self, "xc7a35tcsg325-2", _io(read_pin_plan()),
            toolchain=toolchain)
        # Configuration, same as the pin plan's XDC header (pin-plan.xdc is not read by Vivado
        # here: LiteX writes its own XDC from the IOs above).
        self.toolchain.bitstream_commands = [
            "set_property CFGBVS VCCO [current_design]",
            "set_property CONFIG_VOLTAGE 3.3 [current_design]",
            "set_property CONFIG_MODE SPIx4 [current_design]",
            "set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]",
            "set_property BITSTREAM.CONFIG.EXTMASTERCCLK_EN DIV-1 [current_design]",
            "set_property BITSTREAM.CONFIG.SPI_FALL_EDGE YES [current_design]",
            "set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]",
        ]
        self.toolchain.additional_commands = [
            "write_cfgmem -force -format bin -interface spix4 -size 16 "
            "-loadbit \"up 0x0 {build_name}.bit\" -file {build_name}.bin",
        ]
        self.add_platform_command("set_property CFGBVS VCCO [current_design]")
        self.add_platform_command("set_property CONFIG_VOLTAGE 3.3 [current_design]")

    def do_finalize(self, fragment):
        Xilinx7SeriesPlatform.do_finalize(self, fragment)
        self.add_period_constraint(self.lookup_request("clk80", loose=True), 1e9 / 80e6)
