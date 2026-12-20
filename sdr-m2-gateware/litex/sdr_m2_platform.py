"""LiteX platform for the SDR M.2 card (XC7A35T-2CSG325I).

The pin assignments are read from constraints/pin-plan.xdc, a copy of the hardware repo's
docs/sdr-m2-card/pin-plan.xdc (`make check-pins` diffs the two). Nothing about ball positions
is written here: data pairs are reordered during routing and only the XDC follows that.
"""

import os
import re

from migen import ClockDomain, ResetSignal
from migen.fhdl.structure import _Assign, _Operator
from migen.genlib.resetsync import AsyncResetSynchronizer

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


def _io(p, ad_drive):
    # FPGA-driven LVCMOS18 pins to the AD9363: slow slew, low drive. The P1 bus has no series
    # resistors (27-40 mm stripline on L3); FB_CLK has R27 33R at the FPGA end on top.
    ad_out = (Misc("SLEW=SLOW"), Misc(f"DRIVE={ad_drive}"))

    def ball(name):
        return p[name][0]

    def std(name):
        return IOStandard(p[name][1])

    def sig(sub, name, *extra):
        return Subsignal(sub, Pins(ball(name)), std(name), *extra)

    def bus(sub, fmt, n, *extra):
        names = [fmt.format(i) for i in range(n)]
        stds  = {p[x][1] for x in names}
        assert len(stds) == 1, names
        return Subsignal(sub, Pins(" ".join(ball(x) for x in names)), IOStandard(stds.pop()), *extra)

    ref_p, ref_n = ball("PCIE_REFCLK_P"), "D5"   # the XDC only names the P side
    tx_p,  tx_n  = ball("PCIE_TX_P"), "B1"
    rx_p,  rx_n  = ball("PCIE_RX_P"), "G3"

    return [
        ("clk80", 0, Pins(ball("CLK_FPGA")), std("CLK_FPGA")),

        ("pcie_x1", 0,
            # No internal pull: the host holds PERST# low with its own pull-down (AI-Vision MP257:
            # 10k, R128) until it releases the link; a FPGA pull-up would fight it.
            sig("rst_n", "PCIE_PERST_N"),
            Subsignal("clk_p", Pins(ref_p)),
            Subsignal("clk_n", Pins(ref_n)),
            Subsignal("rx_p",  Pins(rx_p)),
            Subsignal("rx_n",  Pins(rx_n)),
            Subsignal("tx_p",  Pins(tx_p)),
            Subsignal("tx_n",  Pins(tx_n)),
        ),

        ("ad9363", 0,
            sig("data_clk", "AD_DATA_CLK_P"),
            sig("fb_clk",   "AD_FB_CLK_P", *ad_out),
            sig("rx_frame", "AD_RX_FRAME_P"),
            sig("tx_frame", "AD_TX_FRAME_P", *ad_out),
            sig("clk_out",  "AD_CLK_OUT"),
            bus("rx_data",  "AD_P0_D{}", 12),
            bus("tx_data",  "AD_P1_D{}", 12, *ad_out),
            sig("spi_cs_n", "AD_SPI_CS_N", *ad_out),
            sig("spi_clk",  "AD_SPI_CLK",  *ad_out),
            sig("spi_mosi", "AD_SPI_DI",   *ad_out),
            sig("spi_miso", "AD_SPI_DO"),
            sig("enable",   "AD_ENABLE",   *ad_out),
            sig("txnrx",    "AD_TXNRX",    *ad_out),
            sig("reset_n",  "AD_RESET_N",  *ad_out),
            sig("en_agc",   "AD_EN_AGC",   *ad_out),
            sig("sync_in",  "AD_SYNC_IN",  *ad_out),
        ),

        # QSPI flash, x1 use after configuration: CCLK goes through STARTUPE2.
        ("spiflash", 0,
            sig("cs_n", "FLASH_CS_N"),
            sig("mosi", "FLASH_D0_MOSI"),
            sig("miso", "FLASH_D1_MISO"),
            sig("wp",   "FLASH_D2_WP"),
            sig("hold", "FLASH_D3_HOLD"),
        ),

        # SX1262 LoRa transceiver (bank 14, 3.3 V). NSS has a 10k pull-up on the board (R74), which
        # also keeps it high while the FPGA configures (PUDC_B is high: no pre-config pull-ups).
        # NRESET has none on the board: the SX1262's own 50k pull-up holds it high during configuration
        # (DS 8.3 Table 8-3), then the gateware drives it low. MISO is high-Z while NSS is high
        # (DS 8.2): a weak pull-up keeps the input from floating.
        ("lora", 0,
            sig("nss",    "LORA_NSS"),
            sig("sck",    "LORA_SCK"),
            sig("mosi",   "LORA_MOSI"),
            sig("miso",   "LORA_MISO", Misc("PULLUP=TRUE")),
            sig("busy",   "LORA_BUSY"),
            sig("dio1",   "LORA_DIO1"),
            sig("nreset", "LORA_NRESET"),
        ),

        ("user_led", 0, Pins(ball("LED0")), std("LED0")),   # the only user LED (DONE has its own)

        ("fan", 0,
            sig("pwm",  "FAN_PWM"),
            sig("tach", "FAN_TACH"),
        ),

        ("pg_all",  0, Pins(ball("PG_ALL")),  std("PG_ALL")),   # bank 34, 1.8 V pull-up
        ("pps_in",  0, Pins(ball("PPS_IN")),  std("PPS_IN")),
        ("pps_out", 0, Pins(ball("PPS_OUT")), std("PPS_OUT")),
    ]


def split_fifo_resets(fragment):
    """Move LiteX common FIFO reset ORs behind independent release chains.

    ClockDomainCrossing(with_common_rst=True) creates two private FIFO
    domains sharing a combinational reset. Match that fragment shape only,
    before Migen lowers ResetSignal. Keep the same assertion and two-edge
    release on both sides even if one clock stops.
    """
    resets = {}
    for special in fragment.specials:
        if isinstance(special, AsyncResetSynchronizer):
            resets.setdefault(id(special.async_reset), []).append(special)
    if not any(isinstance(s, AsyncResetSynchronizer) and s.cd.name == "jtag"
               and isinstance(s.async_reset, ResetSignal) and s.async_reset.cd == "sys"
               for s in fragment.specials):
        raise ValueError("JTAGBone no longer synchronizes sys reset into TCK")
    counts = {"jtag": 0, "pcie": 0}
    chains = {}
    for stmt in list(fragment.comb):
        if not isinstance(stmt, _Assign) or id(stmt.l) not in resets:
            continue
        expr = stmt.r
        if not isinstance(expr, _Operator) or expr.op != "|":
            continue
        if not all(isinstance(r, ResetSignal) for r in expr.operands):
            continue
        names = {r.cd for r in expr.operands}
        if names not in ({"sys", "jtag"}, {"sys", "pcie"}):
            continue
        pair = sorted(resets[id(stmt.l)], key=lambda x: x.duid)
        if len(pair) != 2 or {re.sub(r"[0-9]+$", "", x.cd.name) for x in pair} != {"from", "to"}:
            raise ValueError("Unexpected LiteX FIFO reset topology")
        counts[next(iter(names - {"sys"}))] += 1
        fragment.comb.remove(stmt)
        for old in pair:
            fragment.specials.remove(old)
            # Resolve the destination from its actual clock alias.
            clocks = [x.r.cd for x in fragment.comb
                      if isinstance(x, _Assign) and x.l is old.cd.clk]
            if len(clocks) != 1 or clocks[0] not in names:
                raise ValueError("Unexpected LiteX FIFO clock")
            target = clocks[0]
            released = []
            for source in expr.operands:
                # JTAGBone already derives jtag_rst from sys_rst with an
                # async-assert synchronizer. Reuse it on the TCK side.
                if target == "jtag" and source.cd == "sys":
                    continue
                key = (source.cd, target)
                if key not in chains:
                    branch = ClockDomain(f"fifo_{source.cd}_in_{target}")
                    branch.clk = old.cd.clk
                    fragment.specials.add(AsyncResetSynchronizer(branch, source))
                    chains[key] = branch.rst
                released.append(chains[key])
            reset = released[0] if len(released) == 1 else released[0] | released[1]
            fragment.comb.append(old.cd.rst.eq(reset))
    if counts["jtag"] != 2 or counts["pcie"] != (3 if "pcie" in {d.name for d in fragment.clock_domains} else 0):
        raise ValueError(f"Review LiteX common reset topology: {counts}")


class Platform(Xilinx7SeriesPlatform):
    default_clk_name   = "clk80"
    default_clk_period = 1e9 / 80e6

    def __init__(self, toolchain="vivado", ad_drive=4):
        assert ad_drive in (4, 8, 12, 16)   # HR LVCMOS18 drive strengths (mA)
        Xilinx7SeriesPlatform.__init__(self, "xc7a35tcsg325-2", _io(read_pin_plan(), ad_drive),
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
            "write_cfgmem -force -format bin -interface spix4 -size 4 "
            "-loadbit \"up 0x0 {build_name}.bit\" -file {build_name}.bin",
        ]
        self.add_platform_command("set_property CFGBVS VCCO [current_design]")
        self.add_platform_command("set_property CONFIG_VOLTAGE 3.3 [current_design]")

    def do_finalize(self, fragment):
        split_fifo_resets(fragment)
        Xilinx7SeriesPlatform.do_finalize(self, fragment)
        self.add_period_constraint(self.lookup_request("clk80", loose=True), 1e9 / 80e6)
