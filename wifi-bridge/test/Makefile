# Host unit tests for components/bridge_core and for main/management.c and the mode code (no ESP-IDF needed).
#   make -C test        build and run
CC ?= cc
CFLAGS ?= -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
CORE := ../components/bridge_core
MONO := ../components/monocypher
# The pod firmware's signing test vectors: the bridge must agree with the pod on every case.
POD_VECTORS := ../../stm32h563/test/vectors
SRCS := test_main.c $(CORE)/bwp.c $(CORE)/l2fwd.c $(CORE)/mat.c $(CORE)/bridge_util.c $(CORE)/hmac_sha256.c $(CORE)/pairing.c \
        $(CORE)/bwp_crypto.c $(CORE)/fwsig.c $(CORE)/lms.c $(CORE)/bwp_id.c $(MONO)/monocypher.c $(MONO)/monocypher-ed25519.c test_fwsig2.c

all: run

build/test_bridge: $(SRCS) $(wildcard $(CORE)/include/*.h) $(POD_VECTORS)/fwsign_vectors.h $(POD_VECTORS)/fwsign2_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) -I$(CORE)/include -I$(MONO) -I$(POD_VECTORS) -o $@ $(SRCS)

# main/management.c against fakes: every ESP-IDF header it includes is fake/fake_idf.h.
FAKES := $(addprefix build/fake/,esp_timer.h mbedtls/ssl.h nvs.h esp_app_desc.h esp_https_server.h \
         esp_http_server.h esp_log.h esp_ota_ops.h esp_partition.h esp_random.h esp_system.h esp_err.h esp_wifi.h \
         sdkconfig.h freertos/FreeRTOS.h freertos/task.h freertos/queue.h freertos/semphr.h)
build/fake/%.h: Makefile
	@mkdir -p $(@D)
	@echo '#include "fake_idf.h"' > $@

MGMT := test_management.c ../main/management.c $(CORE)/hmac_sha256.c
build/test_management: $(MGMT) $(FAKES) fake/fake_idf.h $(wildcard ../main/*.h $(CORE)/include/*.h)
	$(CC) $(CFLAGS) -Wno-missing-field-initializers -Ibuild/fake -Ifake -I../main -I$(CORE)/include -o $@ $(MGMT)

# The bridge's mode: main/mode.c, autopair.c, control.c and creds.c on a simulated bench, against the pod's own
# client (stm32h563/src/wifi_bridge.c).
POD := ../../stm32h563/src
MODE := test_mode.c ../main/mode.c ../main/autopair.c ../main/control.c ../main/creds.c $(POD)/wifi_bridge.c \
        $(addprefix $(CORE)/,mode_plan.c cable.c l2fwd.c bwp.c bridge_util.c pairing.c bwp_crypto.c bwp_id.c hmac_sha256.c) \
        $(MONO)/monocypher.c $(MONO)/monocypher-ed25519.c
build/test_mode: $(MODE) $(FAKES) fake/fake_idf.h $(POD)/wifi_bridge.h $(wildcard ../main/*.h $(CORE)/include/*.h)
	$(CC) $(CFLAGS) -Wno-missing-field-initializers -Wno-unused-parameter -Ibuild/fake -Ifake -I../main -I$(CORE)/include -I$(MONO) -I$(POD) -o $@ $(MODE) -lpthread

# The setup pages: the real main/portal.c. `build/test_portal DIR` also writes the pages there, to look at them.
PORTAL := test_portal.c ../main/portal.c $(CORE)/bridge_util.c
PORTAL_FAKES := $(addprefix build/fake/,esp_netif.h esp_event.h)
build/fake/lwip/sockets.h: Makefile
	@mkdir -p $(@D)
	@printf '#include <netinet/in.h>\n#include <strings.h>\n#include <sys/socket.h>\n#include <sys/time.h>\n' > $@
build/test_portal: $(PORTAL) $(FAKES) $(PORTAL_FAKES) build/fake/lwip/sockets.h fake/fake_idf.h $(wildcard ../main/*.h $(CORE)/include/*.h)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -Wno-missing-field-initializers -Wno-unused-parameter -Ibuild/fake -Ifake -I../main -I$(CORE)/include -o $@ $(PORTAL)

# The buttons: the real main/board.c with a simulated pin and clock.
build/test_board: test_board.c ../main/board.c $(FAKES) build/fake/driver/gpio.h fake/fake_idf.h $(wildcard ../main/*.h $(CORE)/include/*.h)
	$(CC) $(CFLAGS) -Wno-unused-parameter -Ibuild/fake -Ifake -I../main -I$(CORE)/include -o $@ test_board.c ../main/board.c

run: build/test_bridge build/test_management build/test_mode build/test_portal build/test_board
	./build/test_bridge
	./build/test_management
	./build/test_mode
	./build/test_portal
	./build/test_board

clean:
	rm -rf build

.PHONY: all run clean
