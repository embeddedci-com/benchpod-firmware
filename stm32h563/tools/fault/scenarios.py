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
    #   "capture"  a capture failed
    effect: str = "reset"
    # "recovers": a verified good capture within the limit, nobody touching the pod.
    # "bounded":  the fault stays, so captures must fail with an error and never return wrong data,
    #             and the pod must keep answering; it works again once the fault is cleared.
    expect: str = "recovers"
    # Before each round: "" nothing, "reboot" (the hourly iCE40 reload limit starts over).
    fresh: str = ""
    reboot_after: bool = False   # the fault takes effect at the next reset: ask for one
    watch_s: float = 90.0        # how long to look
    builds: tuple = ("normal", "emi")


SCENARIOS = (
    Scenario("crash", "1", "HardFault", ("crash",)),
    Scenario("hang-net", "2", "Network task hangs", ("hang-net",)),
    Scenario("hang-hw", "3", "Hardware worker hangs", ("hang-hw",)),
    Scenario("irq-off", "4", "Interrupts off for good", ("irq-off",)),
    Scenario("ice40-hold", "5", "FPGA held in reset", ("ice40-hold once",), effect="capture", fresh="reboot"),
    Scenario("boot-net", "13a", "Crashes while the network starts", ("boot-net count=2",), reboot_after=True),
    Scenario("boot-hw", "13b", "Crashes while the FPGA starts", ("boot-hw count=2",), reboot_after=True),
)
