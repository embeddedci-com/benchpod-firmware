# Host unit tests for components/bridge_core and main/management.c (no ESP-IDF needed).
#   make -C test        build and run
CC ?= cc
CFLAGS ?= -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
CORE := ../components/bridge_core
MONO := ../components/monocypher
# The pod firmware's signing test vectors: the bridge must agree with the pod on every case.
POD_VECTORS := ../../stm32h563/test/vectors
SRCS := test_main.c $(CORE)/bwp.c $(CORE)/l2fwd.c $(CORE)/mat.c $(CORE)/bridge_util.c $(CORE)/hmac_sha256.c $(CORE)/pairing.c \
        $(CORE)/bwp_crypto.c $(CORE)/fwsig.c $(CORE)/bwp_id.c $(MONO)/monocypher.c $(MONO)/monocypher-ed25519.c

all: run

build/test_bridge: $(SRCS) $(wildcard $(CORE)/include/*.h) $(POD_VECTORS)/fwsign_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) -I$(CORE)/include -I$(MONO) -I$(POD_VECTORS) -o $@ $(SRCS)

# main/management.c against fakes: every ESP-IDF header it includes is fake/fake_idf.h.
FAKES := $(addprefix build/fake/,esp_timer.h mbedtls/ssl.h nvs.h esp_app_desc.h esp_https_server.h \
         esp_http_server.h esp_log.h esp_ota_ops.h esp_partition.h esp_system.h esp_err.h esp_wifi.h \
         sdkconfig.h freertos/FreeRTOS.h freertos/task.h)
build/fake/%.h: Makefile
	@mkdir -p $(@D)
	@echo '#include "fake_idf.h"' > $@

MGMT := test_management.c ../main/management.c $(CORE)/hmac_sha256.c
build/test_management: $(MGMT) $(FAKES) fake/fake_idf.h $(wildcard ../main/*.h $(CORE)/include/*.h)
	$(CC) $(CFLAGS) -Wno-missing-field-initializers -Ibuild/fake -Ifake -I../main -I$(CORE)/include -o $@ $(MGMT)

run: build/test_bridge build/test_management
	./build/test_bridge
	./build/test_management

clean:
	rm -rf build

.PHONY: all run clean
