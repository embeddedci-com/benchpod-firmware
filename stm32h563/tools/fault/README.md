# Fault runner

Recreates what an ESD hit can leave behind, without an ESD gun, and measures how the pod recovers.
The pod runs a fault injection build and hangs on this computer's USB; the faults are listed in
[docs/usb-serial-interface.md](../../../docs/usb-serial-interface.md#fault-injection-development-builds-only).

```bash
make -C stm32h563 FAULT_INJECTION=1               # or EMI_TEST=1 FAULT_INJECTION=1
benchpod flash-self stm32h563/build-fault/bench_pod_stm32.bin --enter-dfu
python3 stm32h563/tools/fault/fault_run.py --port /dev/cu.usbmodemXXXX --rounds 10 --out results/
```

`--list` shows the scenarios, `--only crash,hang-hw` picks some, `--eth-addr <ip>` adds the Ethernet
one (the pod needs a cable and an address). It needs Python 3.10+ and pyserial.

The runner judges from outside. It pings the pod, watches the USB console come and go, and takes
captures of a known pattern that it checks sample by sample. A round passes when the pod works again
within 60 s (`--limit`) without anybody touching it: the part that failed, and a verified capture. Then
that has to last for 10 s, with 5 verified captures in a row and no other restart. A combined
scenario also needs the proof in the log that each of its faults happened. For a fault that stays, it passes when every
request ends in an error. Wrong capture data without an error always fails, and so does a needless
write of the FPGA's configuration flash (the build counts those and skips them).

`--burst` repeats a fault without a restart between rounds, as the hits of an ESD test come: it finds
a recovery that gives up after a few times although each one helped.

Results: a JSON file with every round (times, reset cause, crash record, console log) and a Markdown
table. Exit code 0: all passed, 1: some failed, 2: the pod needs a person.
