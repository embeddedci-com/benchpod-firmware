# The sensor definition engine (../src/sensor_def*.c, ../src/sensor_stim.c) as WebAssembly, for
# the server's validator and the web/desktop editors.  README.md documents the ABI.
#
#   make            build build/sensor_def.wasm
#   make test       shim math vs libm, host golden outputs, then the same calls in Node
#   make clean
#
# Needs Homebrew LLVM + LLD (brew install llvm lld); the host parts use the system cc.

LLVM    ?= /opt/homebrew/opt/llvm/bin
WASMLD  ?= /opt/homebrew/opt/lld/bin/wasm-ld
CLANG   ?= $(LLVM)/clang
NODE    ?= node
CC      ?= cc

ENGINE := ../src/sensor_def_json.c ../src/sensor_def_math.c ../src/sensor_def_vm.c ../src/sensor_def_expr.c \
          ../src/sensor_def_compile.c ../src/sensor_def_inst.c ../src/sensor_def_regs.c \
          ../src/sensor_def_uart.c ../src/sensor_def_analog.c ../src/sensor_stim.c ../src/sensor_stim_play.c ../src/sensor_stim_cc.c \
          ../src/bp_strtod.c
SEQ := ../src/seq_compile.c ../src/seq_lex.c ../src/seq_eval.c ../src/seq_prep.c ../src/seq_run.c ../src/seq_split.c ../src/seq_frame.c ../src/seq_cap.c ../src/seq_cap_plan.c ../src/seq_fset.c ../src/seq_stim.c ../src/seq_prep_end.c ../src/seq_cap_json.c ../src/seq_result.c ../src/la_rate.c ../src/psram_alloc.c ../src/bp_json.c ../src/b64url.c
HEADERS := $(wildcard ../src/seq_*.h) seq_sim.h ../src/bp_json.h ../src/la_rate.h ../src/psram_alloc.h $(wildcard ../src/sensor_def*.h) sd_wasm.h $(wildcard libc/include/*.h)
FIXTURES := ../test/fixtures/sensor_defs

# -ffp-contract=off: no fused multiply-add, so every platform rounds the same way.
WASM_CFLAGS := --target=wasm32 -nostdlib -ffreestanding -O2 -ffp-contract=off -std=c11 \
               -Wall -Wextra -Wno-unused-parameter -isystem libc/include -I../src -fvisibility=hidden
# The exports come from __attribute__((export_name(...))) in sd_wasm.c, so they keep their ABI
# names (validate, preview, ...) while the C symbols stay sdw_*.
WASM_LDFLAGS := --no-entry --gc-sections --strip-all -z stack-size=1048576
HOST_CFLAGS := -std=gnu11 -O2 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter -I../src

all: build/sensor_def.wasm

build:
	mkdir -p build

build/obj: | build
	mkdir -p build/obj

WASM_OBJS := $(patsubst ../src/%.c,build/obj/%.o,$(ENGINE) $(SEQ)) build/obj/sd_wasm.o build/obj/seq_wasm.o build/obj/seq_sim.o build/obj/shim.o build/obj/shim_stdio.o

build/obj/%.o: ../src/%.c $(HEADERS) | build/obj
	$(CLANG) $(WASM_CFLAGS) -c $< -o $@

build/obj/sd_wasm.o: sd_wasm.c $(HEADERS) | build/obj
	$(CLANG) $(WASM_CFLAGS) -c $< -o $@

build/obj/seq_sim.o: seq_sim.c $(HEADERS) | build/obj
	$(CLANG) $(WASM_CFLAGS) -c $< -o $@

build/obj/seq_wasm.o: seq_wasm.c $(HEADERS) | build/obj
	$(CLANG) $(WASM_CFLAGS) -c $< -o $@

build/obj/shim_stdio.o: libc/shim_stdio.c libc/stdio_shim.h | build/obj
	$(CLANG) $(WASM_CFLAGS) -fno-builtin -c $< -o $@

build/obj/shim.o: libc/shim.c $(HEADERS) | build/obj
	$(CLANG) $(WASM_CFLAGS) -fno-builtin -c $< -o $@

build/sensor_def.wasm: $(WASM_OBJS)
	$(WASMLD) $(WASM_LDFLAGS) $(WASM_OBJS) -o $@
	@ls -l $@ | awk '{print "sensor_def.wasm: " $$5 " bytes"}'

build/golden_host: golden_host.c sd_wasm.c seq_wasm.c seq_sim.c $(ENGINE) $(SEQ) $(HEADERS) | build
	$(CC) $(HOST_CFLAGS) -o $@ golden_host.c sd_wasm.c seq_wasm.c seq_sim.c $(ENGINE) $(SEQ) -lm

build/seq_sim_test: test_seq_sim.c sd_wasm.c seq_wasm.c seq_sim.c $(ENGINE) $(SEQ) $(HEADERS) | build
	$(CC) $(HOST_CFLAGS) -o $@ test_seq_sim.c sd_wasm.c seq_wasm.c seq_sim.c $(ENGINE) $(SEQ) -lm

build/shim_stdio_test: shim_stdio_test.c libc/shim_stdio.c libc/stdio_shim.h ../src/bp_strtod.c ../src/sensor_def_math.c | build
	$(CC) -std=gnu11 -O1 -ffp-contract=off -Wall -Wextra -I. -I../src -o $@ shim_stdio_test.c libc/shim_stdio.c ../src/bp_strtod.c ../src/sensor_def_math.c -lm

build/shim_math_test: shim_math_test.c libc/shim.c | build
	$(CC) -std=gnu11 -O2 -ffp-contract=off -DSHIM_MATH_ONLY -o $@ shim_math_test.c libc/shim.c -lm

build/golden.jsonl: build/golden_host $(wildcard $(FIXTURES)/*.json)
	./build/golden_host $(FIXTURES) > $@

test: build/sensor_def.wasm build/shim_math_test build/shim_stdio_test build/seq_sim_test build/golden.jsonl
	./build/shim_math_test
	./build/shim_stdio_test
	./build/seq_sim_test
	@if command -v $(NODE) >/dev/null 2>&1; then \
		$(NODE) test_wasm.mjs build/sensor_def.wasm build/golden.jsonl $(FIXTURES); \
	else echo "SKIP: node not found, the WASM golden comparison did not run"; fi

clean:
	rm -rf build

.PHONY: all test clean
