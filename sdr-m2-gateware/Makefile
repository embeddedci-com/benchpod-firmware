# SDR M.2 card gateware (XC7A35T-2CSG325I + AD9363).
#
#   make sim          iverilog testbenches (no Vivado)
#   make gen          LiteX: write the Vivado project into build/sdr_m2 (needs LiteX + LitePCIe)
#   make gen-nopcie   same without PCIe (build/sdr_m2_nopcie)
#   make remote       gen, then synth + impl + bitstream + reports on the build server
#   make check-pins   diff constraints/pin-plan.xdc against the hardware repo's copy
#   make clean
#
# PYTHON must have migen, litex, litepcie (see README).

PYTHON   ?= python3
IVERILOG ?= iverilog
VVP      ?= vvp
HW_REPO  ?= $(HOME)/dev/github.com/embeddedci-com/benchpod-private

SRC = src/ad9363_core.v src/ad9363_cmos_phy.v src/ad9363_rx_deframer.v src/ad9363_tx_framer.v \
      src/ad9363_prbs.v
MODELS = sim/models/xilinx_prims.v sim/ad9363_cmos_model.v

.PHONY: sim gen gen-nopcie remote check-pins clean

TIMING_SRC = src/sdr_timebase.v src/sdr_timebase_sys.v src/sdr_rx_stamp.v src/sdr_rx_framer.v src/sdr_tx_deframer.v \
             src/sdr_tx_sched.v

sim: build/tb_sdr_rx_dma.vvp build/tb_ad9363_core.vvp build/tb_ad9363_spi.vvp build/tb_sx1262_spi.vvp build/tb_sdr_timing.vvp
	sh sim/run_vvp.sh build/tb_sdr_rx_dma.vvp
	sh sim/run_vvp.sh build/tb_ad9363_spi.vvp
	sh sim/run_vvp.sh build/tb_sx1262_spi.vvp
	cd build && sh ../sim/run_vvp.sh tb_ad9363_core.vvp
	sh sim/run_vvp.sh build/tb_sdr_timing.vvp

build/tb_sdr_timing.vvp: sim/tb_sdr_timing.v sim/models/async_fifo.v $(TIMING_SRC)
	@mkdir -p build
	$(IVERILOG) -g2012 -o $@ -s tb_sdr_timing sim/tb_sdr_timing.v sim/models/async_fifo.v $(TIMING_SRC)

build/tb_ad9363_core.vvp: sim/tb_ad9363_core.v $(SRC) $(MODELS)
	@mkdir -p build
	$(IVERILOG) -g2012 -o $@ -s tb_ad9363_core sim/tb_ad9363_core.v $(MODELS) $(SRC)

build/tb_ad9363_spi.vvp: sim/tb_ad9363_spi.v src/ad9363_spi.v
	@mkdir -p build
	$(IVERILOG) -g2012 -o $@ -s tb_ad9363_spi sim/tb_ad9363_spi.v src/ad9363_spi.v

build/tb_sx1262_spi.vvp: sim/tb_sx1262_spi.v sim/sx1262_model.v src/sx1262_spi.v
	@mkdir -p build
	$(IVERILOG) -g2012 -o $@ -s tb_sx1262_spi sim/tb_sx1262_spi.v sim/sx1262_model.v src/sx1262_spi.v

gen:
	cd litex && $(PYTHON) sdr_m2.py --output-dir ../build/sdr_m2

gen-nopcie:
	cd litex && $(PYTHON) sdr_m2.py --no-pcie --output-dir ../build/sdr_m2_nopcie

remote: gen
	sh vivado/run_remote.sh sdr_m2

check-pins:
	diff -u $(HW_REPO)/docs/sdr-m2-card/pin-plan.xdc constraints/pin-plan.xdc && echo "pin-plan.xdc matches"

clean:
	rm -rf build

# Optional cross-repository IQ test. PYTHON needs the nbiot package installed.
.PHONY: sim-nbiot
sim-nbiot: build/tb_sdr_timing.vvp
	$(PYTHON) -m nbiot.sim.sdr_m2 build/nbiot.hex
	sh sim/run_vvp.sh build/tb_sdr_timing.vvp +nbiot
	$(PYTHON) -m nbiot.sim.sdr_m2 --check build/nbiot-out.hex

build/tb_sdr_rx_dma.vvp: sim/tb_sdr_rx_dma.v sim/models/async_fifo.v src/sdr_rx_stamp.v src/sdr_rx_framer.v
	@mkdir -p build
	$(IVERILOG) -g2012 -o $@ -s tb_sdr_rx_dma $^

# Exercise the generated reset paths in isolation.
.PHONY: sim-reset
sim-reset: gen
	cd build/sdr_m2/gateware && $(PYTHON) ../../../sim/fifo_resets.py > fifo_resets.vh && \
	    $(IVERILOG) -g2012 -s tb_generated_reset -o reset.vvp reset_paths.v ../../../sim/tb_generated_reset.v && \
	    sh ../../../sim/run_vvp.sh reset.vvp
