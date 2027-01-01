"""The faults the runner injects, and what a pass is for each (docs/usb-serial-interface.md, `fault`)."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Scenario:
    key: str                  # --only
    test: str                 # its number in the pre-lab list
    title: str
    inject: tuple             # `fault inject` arguments, one after the other
    # What must be seen before a good capture counts as a recovery:
    #   "reset"    the pod restarted
    #   "probe"    the check below failed (or, for "i2c", the pod counted a failed bus transfer: it
    #              clears a short fault faster than this computer can look)
    effect: str = "reset"
    # What this computer checks, over and over:
    #   "capture"  a capture whose every sample it verifies
    #   "console"  the USB console answers
    #   "i2c"      the pod's own supply voltage, read over the power bus, is plausible
    #   "ethernet" the pod answers over Ethernet (--eth-addr)
    probe: str = "capture"
    # "recovers": a verified good capture within the limit, nobody touching the pod.
    # "bounded":  the fault stays, so captures must fail with an error and never return wrong data,
    #             and the pod must keep answering; it works again once the fault is cleared.
    # One word for every build, or per build.
    expect: object = "recovers"
    # Before each round: "" nothing, "reboot" (the hourly iCE40 reload limit starts over).
    fresh: str = ""
    reboot_after: bool = False   # the fault takes effect at the next reset: ask for one
    watch_s: float = 65.0        # how long to look
    way_out_s: float = 0.0       # the fault ends itself this late when nothing else does
    builds: tuple = ("normal", "emi")
    # Patterns the console log or the last crash must show: proof that every fault of a combined
    # scenario really happened, not only the first one.
    proof: tuple = ()

    def expected(self, build):
        return self.expect if isinstance(self.expect, str) else self.expect[build]


SCENARIOS = (
    Scenario("crash", "1", "HardFault", ("crash",)),
    Scenario("hang-net", "2", "Network task hangs", ("hang-net",)),
    Scenario("hang-hw", "3", "Hardware worker hangs", ("hang-hw",)),
    Scenario("irq-off", "4", "Interrupts off for good", ("irq-off",)),
    Scenario("ice40-hold", "5", "FPGA held in reset", ("ice40-hold once",), effect="probe", fresh="reboot"),
    Scenario("ice40-stuck", "6", "FPGA stuck through a reboot", ("ice40-hold persistent",), effect="probe",
             fresh="reboot", expect={"normal": "bounded", "emi": "recovers"}, reboot_after=True),
    Scenario("cap-stuck", "7", "FPGA answers, captures never finish", ("cap-stuck once",), effect="probe",
             fresh="reboot"),
    Scenario("psram-flip", "8", "PSRAM corruption", ("psram-flip duration=5000",), effect="probe"),
    Scenario("adc-fail", "9", "Only the ADC fails", ("adc-fail persistent",), effect="probe", fresh="reboot",
             expect={"normal": "bounded", "emi": "recovers"}),
    Scenario("eth-mute", "10", "Ethernet link up, no traffic", ("eth-mute once",), effect="probe", probe="ethernet"),
    Scenario("usb-freeze", "11", "USB console frozen", ("usb-freeze once",), effect="probe", probe="console"),
    Scenario("i2c-stuck", "12a", "I2C bus stuck", ("i2c-stuck once",), effect="probe", probe="i2c"),
    Scenario("i2c-held", "12b", "I2C bus held for 10 s", ("i2c-stuck duration=10000",), effect="probe", probe="i2c"),
    Scenario("i2c-scl", "12c", "I2C clock line held for 10 s", ("i2c-scl duration=10000",), effect="probe", probe="i2c"),
    # Captures stay refused, also once it has cooled down on a two-board pod: its module stays off.
    Scenario("too-hot", "17", "Too hot: the pod shuts its outputs down", ("hot persistent",), effect="probe",
             fresh="reboot", expect="bounded", watch_s=30.0),
    Scenario("boot-net", "13a", "Crashes while the network starts", ("boot-net count=2",), reboot_after=True),
    Scenario("boot-hw", "13b", "Crashes while the FPGA starts", ("boot-hw count=2",), reboot_after=True),
    Scenario("crash-in-reload", "15a", "Crash while the FPGA reloads", ("ice40-hold once", "crash-reload"),
             fresh="reboot", proof=(r"ice40-hold: holding", r"UsageFault")),
    Scenario("hang-then-crash", "15b", "Hang, then a crash in the next boot", ("boot-hw count=1", "hang-hw"),
             proof=(r"hang-hw: hanging", r"UsageFault")),
    Scenario("stuck-and-hang", "15c", "FPGA held for 15 s, and a network hang",
             ("ice40-hold duration=15000", "hang-net"), fresh="reboot",
             proof=(r"ice40-hold: holding", r"hang-net: hanging")),
    Scenario("clock-hang", "16", "Hang with the millisecond clock stopped", ("clock-stop", "hang-hw"), effect="probe",
             way_out_s=125, proof=(r"clock-stop: the microsecond timer stops", r"hang-hw: hanging", r"clock stalled")),
)
