# bench-pod STM32H563ZIT6 firmware — Makefile
#
# `make` builds, `make test` runs the host tests, `make flash-dfu` / `make flash`
# program a pod, `make clean`, `make help`.
# Every library is a git submodule under lib/ (so Dependabot sees each one): the STM32CubeH5
# pieces under lib/stm32cube/ (HAL, CMSIS, LAN8742, mbedTLS; see docs/DEPENDENCIES.md), plus
# FreeRTOS, LwIP, TinyUSB, scpi-parser and Monocypher.

TARGET            := bench_pod_stm32
# EMI_TEST=1 (EMC test build, see "EMI test build" below) builds into its own directory, so its
# image is never mistaken for the normal one in build/.
EMI_TEST          ?= 0
# FAULT_INJECTION=1 (see "Fault injection" below) too: build-fault, build-emi-fault.
FAULT_INJECTION   ?= 0
BUILD_DIR         := $(if $(filter 1,$(EMI_TEST)),build-emi,build)$(if $(filter 1,$(FAULT_INJECTION)),-fault)

# Split DFU images (built by `all`; recipes further below). Defined up here so the
# `all:` prerequisite list — read before those recipes — sees them.

# STM32CubeH5 components, one submodule each (docs/DEPENDENCIES.md). STM32CUBE=<dir> points
# the build at another copy laid out the same way.
STM32CUBE         ?= $(abspath lib/stm32cube)

# Programmer: OpenOCD interface cfg (stlink, cmsis-dap, jlink, ...).
OPENOCD_INTERFACE ?= stlink

# USB DFU flashing (no SWD probe): host tool + the STM32 main-flash base. Used by
# the `flash-dfu` target, which writes over the device's own USB-FS port once it
# is in the ROM bootloader (BOOT0 high at reset, or `benchpod dfu` on a running pod).
DFU_UTIL          ?= dfu-util
DFU_FLASH_ADDR    ?= 0x08000000

#######################################
# Toolchain
#######################################
PREFIX  := arm-none-eabi-
CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc -x assembler-with-cpp
CP      := $(PREFIX)objcopy
SZ      := $(PREFIX)size
NM      := $(PREFIX)nm
HEX     := $(CP) -O ihex -R .xip -R .xip_maint -R .xip_prog -R .xip_seq -R .xip_seqp -R .xip_seqx -R .xip_seqt -R .xip_seqs
BIN     := $(CP) -O binary -S -R .xip -R .xip_maint -R .xip_prog -R .xip_seq -R .xip_seqp -R .xip_seqx -R .xip_seqt -R .xip_seqs

#######################################
# SDK / library paths
#######################################
CMSIS_CORE  := $(STM32CUBE)/cmsis_core/Include
CMSIS_DEV   := $(STM32CUBE)/cmsis_device_h5
HAL         := $(STM32CUBE)/stm32h5xx_hal_driver
FREERTOS    := lib/FreeRTOS-Kernel
FREERTOS_PORT := $(FREERTOS)/portable/GCC/ARM_CM33_NTZ/non_secure
TUSB        := lib/tinyusb/src
LWIP        := lib/stm32_mw_lwip
LAN8742     := $(STM32CUBE)/stm32-lan8742
MBEDTLS     := $(STM32CUBE)/stm32-mw-mbedtls
# Mbed TLS 4.x: the TLS and X.509 code is in library/, the cryptography in the TF-PSA-Crypto submodule.
TFPSA       := $(MBEDTLS)/tf-psa-crypto
MBEDTLS_GEN := lib/mbedtls4_gen

#######################################
# Sources
#######################################
# The sensor definition engine (sensor_def.h): pure C11, the same double math everywhere, so no
# fused multiply-add (-ffp-contract=off below) and the pod computes the bytes the browser does.
SENSOR_DEF_SRCS := src/sensor_def_json.c src/sensor_def_math.c src/sensor_def_vm.c src/sensor_def_expr.c \
                   src/sensor_def_compile.c src/sensor_def_inst.c src/sensor_def_regs.c \
                   src/sensor_def_uart.c src/sensor_def_analog.c src/sensor_stim.c src/sensor_stim_play.c src/sensor_stim_cc.c src/sensor_def_up.c

C_SOURCES := \
  src/main.c \
  src/bp_strtod.c \
  src/recovery.c \
  src/system_stm32h5xx.c \
  src/stm32h5xx_it.c \
  src/stm32h5xx_hal_timebase_tim.c \
  src/signal_engine.c \
  src/la_io.c \
  src/gw_caps.c \
  src/la_rate.c \
  src/la_pins.c \
  src/power_profile.c \
  src/dac_loop_params.c \
  src/dac_rearm.c \
  src/idle_sleep.c \
  src/adc_scale.c \
  src/mcu_adc.c \
  src/die_health.c \
  src/vdd_sag.c \
  src/log_ring.c \
  src/log_keep.c \
  src/board_rev.c \
  src/board_caps.c \
  src/qspi_cs.c \
  src/vref_logic.c \
  src/vref_out.c \
  src/dut_supply.c \
  src/supply.c \
  src/pull_exp_logic.c \
  src/pull_exp.c \
  src/board_variant.c \
  src/module_link.c \
  src/module_power.c \
  src/module_eeprom.c \
  src/dac_link.c \
  src/command_handler_module.c \
  src/usb_cc.c \
  src/nrst_ctrl.c \
  src/pwr_cycle.c \
  src/psram_alloc.c \
  src/cap_crc.c \
  src/bus_owner.c \
  src/psram_regions.c \
  src/xfer.c \
  src/dma_wait.c \
  src/dap.c \
  src/dap_id.c \
  src/dap_jtag.c \
  src/jtag_ll.c \
  src/swd_ll.c \
  src/i2c_bus.c \
  src/la_pull.c \
  src/la_pull_auto.c \
  src/pull_tca9554.c \
  src/ina238.c \
  src/tca9554.c \
  src/target_power.c \
  src/can_bus.c \
  src/can_timing.c \
  src/can_ring.c \
  src/can_fault.c \
  src/console_io.c \
  src/bp_log.c \
  src/log_level.c \
  src/console_prompt.c \
  src/console_seq_guard.c \
  src/console.c \
  src/usb_desc.c \
  src/usb_netif.c \
  src/usb_dhcpd.c \
  src/usb_device.c \
  src/ethernetif.c \
  src/net_server.c \
  src/net_evict.c \
  src/libc_heap.c \
  src/net_dhcp.c \
  src/net_route.c \
  src/mdns_nsec.c \
  src/mdns_nsec_lwip.c \
  src/eth_diag.c \
  src/esp_hosted_frame.c \
  src/esp_hosted_spi.c \
  src/esp_hosted_pump.c \
  src/esp_netif.c \
  src/esp_wifi_ctrl.c \
  src/c3_restarts.c \
  src/efuse_flt.c \
  src/input_alert.c \
  src/input_alert_hw.c \
  src/ext_heat.c \
  src/ext_heat_hw.c \
  src/heat_off.c \
  src/heat_off_hw.c \
  src/cloud_config.c \
  src/cloud_client.c \
  src/cloud_rx.c \
  src/cloud_caps.c \
  src/wifi_scan.c \
  src/cloud_caps_hw.c \
  src/cloud_reply_cap.c \
  src/cloud_backoff.c \
  src/cloud_cert_time.c \
  src/ws_frame.c \
  src/mbedtls_port.c \
  src/command_handler.c \
  src/command_handler_analog.c \
  src/command_handler_can.c \
  src/command_handler_capture.c \
  src/command_handler_dac.c \
  src/command_handler_dap.c \
  src/command_handler_device.c \
  src/command_handler_recovery.c \
  src/command_handler_usb.c \
  src/command_handler_xip.c \
  src/command_handler_status.c \
  src/command_handler_ota.c \
  src/command_handler_net.c \
  src/command_handler_uart.c \
  src/command_handler_pins.c \
  src/command_handler_power.c \
  src/scpi_server.c \
  src/command_handler_sensors.c \
  src/sensor_cmd.c \
  src/req_ids.c src/command_handler_sequence.c src/seq_cmd.c src/seq_run.c src/seq_clock.c src/seq_port.c \
  src/seq_compile.c src/seq_lex.c src/seq_prep.c src/seq_result.c src/seq_eval.c \
  src/seq_split.c src/seq_split_pod.c src/seq_pod.c src/seq_pod_wire.c src/seq_frame.c src/seq_cap.c src/seq_cap_plan.c src/seq_fset.c src/seq_stim.c src/seq_prep_end.c \
  src/seq_cap_json.c \
  src/sensor_mgr.c \
  src/sensor_port.c \
  $(SENSOR_DEF_SRCS) \
  src/b64url.c \
  src/bp_json.c \
  src/bp_scan.c \
  src/bp_errors.c \
  src/j1_apply.c \
  src/j1_profile.c \
  src/wiring_doc.c \
  src/wiring_store.c \
  src/command_handler_wiring.c \
  src/conn_tx.c \
  src/hw_worker.c \
  src/ota.c \
  src/ota_commit.c \
  src/fw_boot.c \
  src/loader_update.c \
  src/loader_update_hw.c \
  src/xip_keep.c \
  src/boot_log.c \
  src/fault.c \
  src/watchdog.c \
  src/boot_guard.c \
  src/boot_policy.c \
  src/ice40_switch.c \
  src/sys_health.c \
  src/device_identity.c \
  src/config_store.c \
  src/dac_limits.c \
  src/dac_quad.c \
  src/analog_path.c \
  src/dac_limits_hw.c \
  src/cal_data.c \
  src/adc_cal.c \
  src/adc_cal_hw.c \
  src/status_led.c \
  src/status_led_hw.c \
  src/current_out.c \
  src/wave16.c \
  src/uart_clk.c \
  src/flash_compat.c \
  src/flash_layout.c \
  src/fw_info.c \
  src/fw_info_block.c \
  src/fw_sign.c \
  src/fw_sign_lms.c \
  src/adc_pool.c \
  src/cmd_tier.c \
  src/cmd_gate.c \
  src/pod_policy.c \
  src/lease_gate.c \
  src/lease_local.c \
  src/net_reload.c \
  src/cloud_ca.c \
  src/cloud_tls_policy.c \
  src/cloud_extras.c \
  src/lan_tls.c \
  src/lan_tls_pem.c src/lan_clients.c src/lan_tls_resume.c src/tls13_hs_free.c \
  src/altcp_bp_proxy.c \
  src/command_handler_policy.c \
  src/command_handler_lease.c \
  src/rng.c src/clk_sel.c \
  src/psram.c \
  src/xspi_guard.c \
  src/ice40_flash.c \
  src/w25q.c \
  src/blob_store.c \
  src/blob_hooks.c \
  src/blob_manifest.c \
  src/xip_image.c \
  src/cal_write.c src/xip_maint_mod.c src/xip_mod_core.c \
  src/lan_cert_writer.c \
  src/xip_prog_mod.c src/xip_seq_mod.c src/xip_seqp_mod.c src/seq_eval_cc.c src/xip_seqx_mod.c src/seq_eval_x.c src/seq_frame_x.c src/xip_seqt_mod.c src/seq_tl.c src/seq_split_t.c src/seq_eval_t.c src/seq_frame_t.c src/seq_fm_t.c src/seq_split_pod_t.c \
  src/xip_mod_msc_flash.c \
  src/msc_flash_names.c \
  src/xip_mod_ctrl_flash.c \
  src/ctrl_flash_names.c \
  src/xip_mod_ser_flash.c \
  src/ser_flash_names.c \
  src/xip_session.c \
  src/spi_flash.c \
  src/spi_stream.c \
  src/command_handler_spi.c \
  src/command_handler_esp.c \
  src/command_handler_i2c.c \
  src/command_handler_bus_send.c \
  src/i2c_txn.c \
  src/command_handler_transport.c \
  src/esp_rom_flash.c \
  src/c3_image.c \
  src/c3_update.c \
  src/xip_mod_esp_rom.c \
  src/esp_rom_names.c \
  src/esp_rom_run.c \
  src/esp_dut_flash.c \
  src/prog_flash.c \
  src/prog_job.c \
  src/prog_wire.c \
  src/prog_reply.c \
  src/command_handler_prog.c \
  src/prog_desc.c \
  src/prog_updi.c \
  src/prog_pic.c \
  src/prog_c2.c \
  src/prog_tpi.c \
  src/prog_pdi.c \
  src/prog_sbw.c \
  src/esp_part_table.c \
  src/dfu_boot.c \
  $(LAN8742)/lan8742.c \
  port/pico_compat.c \
  port/pico_delay.c \
  port/lwip/lwip_assert.c

# libscpi (SCPI parser) + monocypher (Ed25519) — vendored submodules.
SCPI := lib/scpi-parser/libscpi
C_SOURCES += $(addprefix $(SCPI)/src/,error.c expression.c fifo.c ieee488.c \
             minimal.c parser.c scanner.c units.c utils.c)
C_SOURCES += lib/monocypher/src/monocypher.c \
             lib/monocypher/src/optional/monocypher-ed25519.c

# HAL driver sources (curated; unused funcs are GC'd anyway).
HAL_C := stm32h5xx_hal.c stm32h5xx_hal_cortex.c stm32h5xx_hal_icache.c stm32h5xx_hal_rcc.c \
         stm32h5xx_hal_rcc_ex.c stm32h5xx_hal_gpio.c stm32h5xx_hal_pwr.c \
         stm32h5xx_hal_pwr_ex.c stm32h5xx_hal_flash.c stm32h5xx_hal_flash_ex.c \
         stm32h5xx_hal_dma.c stm32h5xx_hal_dma_ex.c stm32h5xx_hal_uart.c \
         stm32h5xx_hal_uart_ex.c stm32h5xx_hal_tim.c stm32h5xx_hal_tim_ex.c \
         stm32h5xx_hal_exti.c stm32h5xx_hal_spi.c stm32h5xx_hal_spi_ex.c \
         stm32h5xx_hal_i2c.c stm32h5xx_hal_i2c_ex.c \
         stm32h5xx_hal_eth.c \
         stm32h5xx_hal_rng.c stm32h5xx_hal_xspi.c stm32h5xx_hal_fdcan.c \
         stm32h5xx_hal_iwdg.c stm32h5xx_hal_adc.c stm32h5xx_hal_adc_ex.c
C_SOURCES += $(addprefix $(HAL)/Src/,$(HAL_C))

# TinyUSB device stack: CDC-ACM (console) + CDC-NCM (USB network), stm32_fsdev port.
C_SOURCES += \
  $(TUSB)/tusb.c \
  $(TUSB)/common/tusb_fifo.c \
  $(TUSB)/device/usbd.c \
  $(TUSB)/class/cdc/cdc_device.c \
  $(TUSB)/class/net/ncm_device.c \
  $(TUSB)/portable/st/stm32_fsdev/dcd_stm32_fsdev.c \
  $(TUSB)/portable/st/stm32_fsdev/fsdev_common.c

# LwIP (NO_SYS=1): core + IPv4 + ethernet netif + DNS + altcp(+TLS) + mDNS.
# igmp is needed for the mDNS responder (joins the 224.0.0.251 multicast group).
LWIP_CORE := init def inet_chksum ip mem memp netif pbuf raw tcp tcp_in \
             tcp_out timeouts udp sys stats dns altcp altcp_alloc altcp_tcp
LWIP_V4   := ip4 ip4_addr ip4_frag etharp icmp dhcp acd igmp
C_SOURCES += $(addprefix $(LWIP)/src/core/,$(addsuffix .c,$(LWIP_CORE)))
C_SOURCES += $(addprefix $(LWIP)/src/core/ipv4/,$(addsuffix .c,$(LWIP_V4)))
C_SOURCES += $(LWIP)/src/netif/ethernet.c
# altcp_tls_mbedtls: our patched copy (src/altcp_tls_bp/, see the top of altcp_tls_mbedtls_bp.c).
C_SOURCES += src/altcp_tls_bp/altcp_tls_mbedtls_bp.c \
             src/altcp_tls_bp/altcp_tls_mbedtls_mem.c
C_SOURCES += $(LWIP)/src/apps/mdns/mdns.c \
             $(LWIP)/src/apps/mdns/mdns_out.c \
             $(LWIP)/src/apps/mdns/mdns_domain.c

# FreeRTOS kernel + Cortex-M33 (no TrustZone) port + heap_4.
C_SOURCES += \
  $(FREERTOS)/tasks.c $(FREERTOS)/queue.c $(FREERTOS)/list.c \
  $(FREERTOS)/timers.c $(FREERTOS)/event_groups.c $(FREERTOS)/stream_buffer.c \
  $(FREERTOS_PORT)/port.c $(FREERTOS_PORT)/portasm.c \
  $(FREERTOS)/portable/MemMang/heap_4.c

ASM_SOURCES := config/startup_stm32h563zitx.s
# The ESP32-C3 esp-hosted slave image is not embedded: the pod keeps it in a W25Q blob slot
# (src/blob_store.h) and flashes the C3 from there; an installer sends it from build/blobs/.
ESP_SLAVE_BIN := ../esp32-hosted-slave/prebuilt/esp32c3-hosted-slave-merged.bin

#######################################
# Flags
#######################################
MCU := -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard

# USE_CUSTOM_DTOSTRE: libscpi's own number printing. newlib-nano's printf has no %g, so decimal replies (FREQ?) were empty.
DEFS := -DUSE_HAL_DRIVER -DSTM32H563xx -DHSE_VALUE=25000000 \
        -DUSE_FULL_ERROR_LIST=1 -DSCPI_LINE_ENDING=LINE_ENDING_CRLF \
        -DUSE_UNITS_POWER=0 -DUSE_UNITS_ELECTRIC=0 -DUSE_CUSTOM_DTOSTRE=1 -DBLAKE2_NO_UNROLLING=1 \
        -DMBEDTLS_CONFIG_FILE='"mbedtls_bench_config.h"' \
        -DTF_PSA_CRYPTO_CONFIG_FILE='"tf_psa_crypto_bench_config.h"'

# RELEASE=1: trust only keys/release-N.pub (see "Firmware signing" below) and refuse a plain
# (non-TLS) cloud connection (cloud-hardening.md section 1). This must come before CFLAGS below
# (`:=` expands DEFS there): appended further down, -DBENCHPOD_RELEASE=1 never reached the compiler.
RELEASE ?= 0
C_SOURCES += src/sdo_bias.c
ifdef PARKED_DIR
ifeq ($(RELEASE),1)
$(error Parked images require hardware verification before promotion)
endif
DEFS += -DPARKED_QUALIFICATION
BUILD_DIR := $(PARKED_DIR)/fw
endif
# The flash floor (tools/flash_left.sh): with FLASH_FLOOR_KB=N the link fails when less than N KB
# of the code region is left; unset, below 24 KB only warns. CI sets it for the release build.
FLASH_FLOOR_KB ?=
ifeq ($(RELEASE),1)
DEFS += -DBENCHPOD_RELEASE=1
endif

INCLUDES := \
  -Iconfig -Ibsp -Isrc -Iport -Iport/lwip -I$(BUILD_DIR) \
  -Ilib/scpi-parser/libscpi/inc \
  -Ilib/monocypher/src -Ilib/monocypher/src/optional \
  -I$(CMSIS_CORE) \
  -I$(CMSIS_DEV)/Include \
  -I$(HAL)/Inc \
  -I$(HAL)/Inc/Legacy \
  -I$(FREERTOS)/include \
  -I$(FREERTOS_PORT) \
  -I$(TUSB) \
  -I$(LWIP)/src/include \
  -I$(LWIP)/system \
  -I$(LAN8742) \
  -I$(MBEDTLS)/include \
  -I$(MBEDTLS)/library \
  -I$(TFPSA)/include \
  -I$(TFPSA)/core \
  -I$(TFPSA)/dispatch \
  -I$(TFPSA)/drivers/builtin/include \
  -I$(TFPSA)/drivers/builtin/src \
  -I$(TFPSA)/drivers/pqcp/include \
  -I$(TFPSA)/platform \
  -I$(TFPSA)/utilities \
  -I$(TFPSA)/extras \
  -I$(MBEDTLS_GEN) \
  -Ilib/mlkem-native/mlkem \
  -Ilib/esp_hosted/common

# WIFI_BRIDGE=1: the pod side of the Wi-Fi bridge control channel (EtherType 0x88B5, see
# ../wifi-bridge/docs/PROTOCOL.md): src/wifi_bridge*.c plus the bridge firmware's own codec and
# HMAC from ../wifi-bridge/components/bridge_core. Override with WIFI_BRIDGE=0.
WIFI_BRIDGE ?= 1
BRIDGE_CORE := ../wifi-bridge/components/bridge_core
ifeq ($(WIFI_BRIDGE),1)
DEFS      += -DBENCHPOD_WIFI_BRIDGE=1
INCLUDES  += -I$(BRIDGE_CORE)/include
C_SOURCES += src/wifi_bridge.c src/wifi_bridge_net.c \
             $(BRIDGE_CORE)/bwp.c $(BRIDGE_CORE)/hmac_sha256.c $(BRIDGE_CORE)/bwp_crypto.c $(BRIDGE_CORE)/bwp_id.c \
             src/sha256_block.c
endif
# the HMAC's SHA-256 block is mbedtls' (src/sha256_block.c): no second copy of the compression and its table
$(BUILD_DIR)/hmac_sha256.o: CFLAGS += -DHMAC_SHA256_EXT_BLOCK=1

# W25Q code (src/xip_image.h, src/xip_session.h; defines here, before CFLAGS expands DEFS; the
# linker script switch is further down):
#   XIP_RAM=1        (the default, releases too) link the images over the adc_pool buffer (up to 64 KB
#                    each, nothing taken from the heap) and copy one there at session start: runs on every board. The
#                    pods shipped so far (before digital v4) cannot memory-map their W25Q.
#                    XIP_RAM=0 builds the memory-mapped image (digital v4, or the PB6 bodge).
#   XIP_BODGE_PB6=1  the W25Q's chip-select is PB6 (a wire from PB6 to the W25Q's /CS, PE3 left an
#                    input): the real memory-mapped mode on a board before digital v4 (with
#                    XIP_RAM=0). Development only.
# The EMC test build (EMI_TEST=1) has its own activity loop and no room for these: it keeps
# building without USB host mode and with the memory-mapped image, as before (both can be set).
ifeq ($(EMI_TEST),1)
USB_HOST ?= 0
XIP_RAM ?= 0
endif
XIP_RAM ?= 1
ifeq ($(XIP_BODGE_PB6),1)
XIP_RAM := 0
endif
ifeq ($(XIP_RAM),1)
DEFS      += -DBENCHPOD_XIP_RAM=1
endif
ifeq ($(XIP_BODGE_PB6),1)
ifeq ($(RELEASE),1)
$(error XIP_BODGE_PB6=1 is a development build and cannot be combined with RELEASE=1)
endif
DEFS      += -DBENCHPOD_XIP_BODGE_PB6=1
endif

# TLS 1.3 only by default (mbedtls_bench_config.h, docs/design/post-quantum.md). TLS12=1 adds
# TLS 1.2 on the cloud link and the LAN API, for a peer without TLS 1.3: 14.8 KB of flash.
TLS12 ?= 0
ifeq ($(TLS12),1)
DEFS      += -DBENCHPOD_TLS12=1
endif

# PKA=1 (default): the P-256 and P-384 math of TLS (ECDHE, ECDSA sign and verify) runs on the
# STM32H563 public key accelerator, src/pka_ecc.c: a TLS 1.3 handshake is several times faster.
# The PKA cannot do X25519, so the pod then prefers P-256 on the LAN and the cloud link
# (altcp_tls_mbedtls_bp.c). PKA=0 is the all-software build of before (X25519 first).
# PKA_SELFTEST: the console command pka-selftest (cross-checks the PKA with software and prints
# timings, about 3 KB of flash): only with PKA_SELFTEST=1, in a development build or a release.
# Off by default (it was on in every development build until 2026-11-30).
PKA ?= 1
# MLKEM=1 (default): has the hybrid post-quantum key exchange X25519MLKEM768 (src/mlkem768.c,
# docs/design/mbedtls4.md), experimental and switched off until `lan-tls post-quantum on`. MLKEM=0 is the build without it, and the default with
# TLS12=1 and in the EMC lab build (EMI_TEST=1): those do not fit in flash with it.
MLKEM ?= $(if $(filter 1,$(TLS12) $(EMI_TEST)),0,1)
ifeq ($(MLKEM),1)
DEFS      += -DBENCHPOD_MLKEM=1
C_SOURCES += src/mlkem768.c
endif
ifeq ($(PKA),1)
DEFS      += -DBENCHPOD_PKA=1
PKA_SELFTEST ?= 0
ifeq ($(PKA_SELFTEST),1)
DEFS      += -DBENCHPOD_PKA_SELFTEST=1
endif
C_SOURCES += $(HAL)/Src/stm32h5xx_hal_pka.c
C_SOURCES += src/pka_ecc.c src/pka_selftest.c
endif

# USB host mode (usb_host.h, the usb_host and usb_flash commands: the pod hosts the DUT on its
# USB-A host port, or its own USB-C connector on pods without one). On by default, releases too
# (hardware-tested 2026-11-22); USB_HOST=0 leaves it out (the commands then answer as unknown).
USB_HOST ?= 1
ifeq ($(USB_HOST),1)
DEFS      += -DBENCHPOD_USB_HOST=1
# USB_HOST_LOG=1: TinyUSB's host log in a 3 KB RAM ring, read with usb_host "log" (development only).
ifeq ($(USB_HOST_LOG),1)
ifeq ($(RELEASE),1)
$(error USB_HOST_LOG=1 is a development build and cannot be combined with RELEASE=1)
endif
DEFS      += -DBENCHPOD_USB_HOST_LOG=1
C_SOURCES += src/usb_host_log.c
endif
C_SOURCES += src/usb_host.c src/usb_host_desc.c src/usb_host_reply.c \
             $(TUSB)/host/usbh.c $(TUSB)/portable/st/stm32_fsdev/hcd_stm32_fsdev.c \
             $(TUSB)/class/msc/msc_host.c src/usb_msc.c src/usb_flash.c \
             src/usb_bus.c src/usb_check.c src/usb_check_core.c src/xip_mod_usb_check.c \
             $(TUSB)/class/cdc/cdc_host.c src/usb_serial.c src/usb_serial_con.c \
             $(TUSB)/class/hid/hid_host.c src/usb_hid.c src/usb_hid_core.c
endif

# Dev builds that need static RAM take it from the FreeRTOS heap (282 KB before the deductions
# below; 16 KB of it came from lwIP in 4.0.10: MEM_SIZE 48 to 32 KB, 7 KB in 4.0.10 from sharing
# the cloud client's and the SPI handlers' scratch buffers, which paid for the main stack's
# doubling to 8 KB):
# USB_HOST=1 6 KB (the host stack and its classes, a 1 KB descriptor buffer, the HID class). XIP_RAM=1
# takes none: its images run from the adc_pool's RAM (XIP_RAM_KB below).
HEAP_KB := 282
# TLS 1.3's PSA state is static RAM, and the main stack (main() before the scheduler, then every
# interrupt) is what static RAM leaves: 1 KB of heap goes to it so it keeps the 4 KB the linker
# script asks for (_Min_Stack_Size; 3,120 B left USB dead). The two log rings that survive a
# reset (log_keep.c, .noinit) take 2 KB more; they grew from 1 to 3 KB each on newlib's heap room.
HEAP_KB := $(shell expr $(HEAP_KB) - 3)
ifeq ($(EMI_TEST),1)
# The EMI build's own static RAM left the log rings 88 bytes over the limit.
HEAP_KB := $(shell expr $(HEAP_KB) - 1)
endif
ifeq ($(USB_HOST),1)
HEAP_KB := $(shell expr $(HEAP_KB) - 6)
endif
ifeq ($(USB_HOST_LOG),1)
HEAP_KB := $(shell expr $(HEAP_KB) - 3)
endif
ifneq ($(HEAP_KB),282)
DEFS      += -DBENCHPOD_HEAP_KB=$(HEAP_KB)U
endif

# Fault injection: FAULT_INJECTION=1 adds the console command `fault` (src/fault_inject.h), which
# makes the pod crash, hang or lose its FPGA on purpose to test the recovery. With the normal
# development build or with EMI_TEST=1; never released, so refused together with RELEASE=1.
ifeq ($(FAULT_INJECTION),1)
ifeq ($(RELEASE),1)
$(error FAULT_INJECTION=1 is a development build and cannot be combined with RELEASE=1)
endif
DEFS      += -DBENCHPOD_FAULT_INJECTION=1
C_SOURCES += src/fault_inject.c src/fault_inject_hw.c
endif

# EMI test build: EMI_TEST=1 adds src/emi_test.c, which runs the EMC lab's operating mode from
# boot (target power, DAC, captures, NMEA, the Ethernet stream; src/emi_sched.h) for
# spectrum-analyser measurements, and the `emi` console command. Development only: never released,
# so refused together with RELEASE=1.
ifeq ($(EMI_TEST),1)
ifeq ($(RELEASE),1)
$(error EMI_TEST=1 is a development build and cannot be combined with RELEASE=1)
endif
DEFS      += -DBENCHPOD_EMI_TEST=1
# No room for the loader (docs/design/ota-fallback.md): the EMC lab build is the app alone, linked at
# 0x08000000 and written by DFU; it refuses firmware updates over the air (fw_boot.c).
DEFS      += -DBENCHPOD_NO_LOADER=1
C_SOURCES += src/emi_test.c src/emi_sched.c src/emi_log.c src/emi_http.c $(BUILD_DIR)/gen/emi_page.c
# EMI_MODE=ci|interactive|sensor|stress: the mode the build starts in (src/emi_sched.h); ci, the
# lab's, by default. `emi mode` switches it at run time.
ifneq ($(EMI_MODE),)
EMI_MODE_ID := $(if $(filter ci,$(EMI_MODE)),EMI_MODE_CI,$(if $(filter interactive,$(EMI_MODE)),EMI_MODE_INTERACTIVE,$(if $(filter sensor,$(EMI_MODE)),EMI_MODE_SENSOR,$(if $(filter stress,$(EMI_MODE)),EMI_MODE_STRESS,))))
ifeq ($(EMI_MODE_ID),)
$(error EMI_MODE must be ci, interactive, sensor or stress)
endif
DEFS      += -DEMI_MODE_DEFAULT=$(EMI_MODE_ID)
endif
# EMI_LOG_SECTORS=<n>: shrink the run log (emi_log.h) to n sectors (>= 2) to watch it wrap on a bench.
ifneq ($(EMI_LOG_SECTORS),)
DEFS      += -DEMI_LOG_TEST_SECTORS=$(EMI_LOG_SECTORS)
endif
# EMI_SYSCLK=240: run the core at 240 MHz instead of 250, so the core clock's emissions move and
# can be told apart from other sources at 250 MHz (the 25 MHz crystal x10, the PHY's 50 MHz x5).
ifneq ($(EMI_SYSCLK),)
DEFS      += -DBENCHPOD_SYSCLK_MHZ=$(EMI_SYSCLK)
endif
endif

# Cold code at -Os (measured per file on 2026-11-25, release build, bytes saved): none of it runs on
# a capture, DAC, LA, DAP, PSRAM or USB data path, and none is crypto (that stays -O2 for AES/SHA).
# Setup, parsing and reporting code, run once per command, connection, upload or boot:
#   console.c -1.0 KB, adc_cal.c -0.7, dac_limits.c -0.9 (calibration/limit records, per command)
#   ota.c -1.4, wifi_bridge*.c -1.5, esp_wifi_ctrl.c -1.2, usb_check*.c -1.3 (update, bridge, test flows)
#   lan_tls.c, lan_tls_pem.c -1.0 (certificate and session setup; the TLS records are mbedTLS)
#   sensor_def_compile/expr/json.c -8.0 (compile at upload only; sensor_def_vm.c runs live: stays -O2)
#   lwIP dhcp.c -2.1, mdns*.c, mdns_nsec*.c, net_dhcp.c, usb_dhcpd.c -2.0 (lease and name announcements)
#   boot_log.c, xip_keep.c, ota_commit.c -0.5 (2026-11-29: the boot log, at boot and per update)
#   command_handler_{net,wiring,power,pins,usb}.c, HAL rcc_ex, fw_sign_lms.c + mbedTLS lms/lmots
#   (2026-11-29, for the LMS verifier: network/profile/power/pin/USB command setup, clock setup at
#   boot, and the LMS check once per update; its SHA-256 stays -O2)
#   command_handler_{dac,analog,status,lease,module,spi,i2c,can}.c, sensor_cmd.c, prog_desc.c, cmd_tier.c,
#   lease_local.c -6.7 (2026-11-29,
#   for sig_lock and HSS: command parsing and replies, device tables, the per-command table and
#   lease lookups; the DAC loop, wave16, the sensor VM and
#   the capture read-back and the SPI stream stay -O2)
#   loader_update.c, loader_update_hw.c, HAL tim, tim_ex, uart, uart_ex, dma_ex, adc, adc_ex,
#   i2c, i2c_ex, la_pins.c, the SCPI parser, sensor_stim.c, tinyusb usbh + cdc/hid host (2026-11-29,
#   for loader_update: peripheral setup and polled I2C transfers that wait on the bus (none of these
#   HAL files has an interrupt handler in use; HAL_DMA_IRQHandler is in hal_dma.c, still -O2), LA
#   pin bookkeeping per command, SCPI command parsing, the stimulus player (100 ms ticks), USB host
#   enumeration and class logic at full speed (the host controller driver stays -O2))
# Not here on purpose: scpi_server.c (paced reply send) and cloud_client.c (tunnel/WebSocket data).
COLD_OS_OBJS := console adc_cal dac_limits ota wifi_bridge wifi_bridge_net \
                esp_wifi_ctrl lan_tls lan_tls_pem usb_check usb_check_core \
                sensor_def_compile sensor_def_expr sensor_def_json \
                dhcp mdns mdns_out mdns_domain mdns_nsec mdns_nsec_lwip net_dhcp usb_dhcpd \
                cloud_cert_time cloud_ca cloud_tls_policy fw_boot fault command_handler_ota blob_store c3_update \
                boot_guard boot_policy fw_sign device_identity config_store wiring_store wiring_doc \
                command_handler_policy pod_policy lan_clients esp_rom_flash c3_image command_handler_esp \
                command_handler_device command_handler_recovery command_handler_xip module_eeprom cal_data \
                board_caps board_variant status_led dfu_boot boot_log xip_keep ota_commit \
                command_handler_net command_handler_wiring command_handler_power command_handler_pins \
                command_handler_usb stm32h5xx_hal_rcc_ex fw_sign_lms \
                command_handler_dac command_handler_analog command_handler_status command_handler_lease \
                command_handler_module sensor_cmd prog_desc command_handler_spi command_handler_i2c \
                command_handler_can cmd_tier lease_local loader_update loader_update_hw \
                stm32h5xx_hal_tim stm32h5xx_hal_tim_ex la_pins parser stm32h5xx_hal_uart \
                stm32h5xx_hal_uart_ex stm32h5xx_hal_dma_ex stm32h5xx_hal_adc stm32h5xx_hal_adc_ex \
                stm32h5xx_hal_i2c stm32h5xx_hal_i2c_ex sensor_stim sensor_stim_cc sensor_def_up usbh cdc_host hid_host
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS))): CFLAGS += -Os
# The sequence verb layer, evaluator and glue (2026-12-08): per command, never inside the timed loop
# (seq_run.c is -Os too, but its deadline loop and step dispatch are -O2 by attribute).
SEQ_OS_OBJS := seq_run seq_result seq_cmd seq_eval seq_eval_cc seq_eval_x xip_seq_mod xip_seqp_mod xip_seqx_mod xip_seqt_mod command_handler_sequence seq_port seq_prep seq_compile seq_lex seq_split seq_split_pod seq_pod seq_pod_wire seq_frame seq_frame_x seq_cap seq_cap_plan seq_fset seq_stim seq_prep_end seq_cap_json seq_tl seq_split_t seq_eval_t seq_frame_t seq_fm_t seq_split_pod_t
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(SEQ_OS_OBJS))): CFLAGS += -Os
# the planner (.xip_seqp, 64 KB): no scalar replacement of aggregates and less inlining, 110 B (it runs before t0)
$(BUILD_DIR)/seq_prep.o: CFLAGS += -fno-ipa-sra -finline-limit=8
# More cold code at -Os (2026-11-30): per command, per connection or at boot, none on a data path.
#   cloud_extras/caps/caps_hw.c (cloud setup and capability reports), lan_tls_resume.c, tls13_hs_free.c,
#   usb_host.c, usb_host_desc.c, usb_host_reply.c (USB host command setup and the device report),
#   wifi_scan.c, esp_part_table.c, module_link.c, sys_health.c, die_health.c, vdd_sag.c, net_evict.c,
#   bp_json.c (command parsing), bp_errors.c (error replies), req_ids.c (per command), command_handler.c (the dispatcher and
#   reply wrappers), lwIP dns.c, igmp.c, ip4_frag.c, icmp.c, altcp_alloc.c.
# Not here on purpose (data paths or timing): command_handler_{capture,dap,uart,transport,bus_send}.c,
# sensor_mgr.c and sensor_def_{vm,regs,inst}.c (the sensor engine answers a bus in real time),
# usb_flash.c, msc_host.c, usb_msc.c, power_profile.c, hw_worker.c, lwIP tcp/ip/pbuf.
COLD_OS_OBJS2 := cloud_extras cloud_caps cloud_caps_hw lan_tls_resume tls13_hs_free usb_host usb_host_desc \
                 usb_host_reply wifi_scan esp_part_table module_link sys_health die_health vdd_sag net_evict \
                 bp_json bp_errors command_handler req_ids dns igmp ip4_frag icmp altcp_alloc
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS2))): CFLAGS += -Os
# And (2026-12-10, flash for the sequence work): the PKA (a TLS handshake's ECDSA/ECDH, under 1 ms of its
# 150 ms), the RCC setup (boot and clock switches) and the Ethernet diagnostics (a command).
# Then (2026-12-10) the rest of the SCPI parser library (parser.c is above): per SCPI command, like parser.c; the
# flash programming HAL (updates), the HAL's init, main.c (boot), the pull setup (la_pull, pull_exp: per command,
# I2C bound), the DAP's target identification and the pin programmers' command layer.
# Then (2026-12-10, flash for sequence tasks) esp_dut_flash.c -0.4 KB: the ESP32 DUT flash's glue and state
# machine, stepped by the hw worker at the UART's pace (115200 to 921600 baud); the protocol is unchanged.
# Then (2027-01-01) the log: bp_log.c, log_ring.c, log_keep.c, per log line and per `log` command.
COLD_OS_OBJS3 := stm32h5xx_hal_pka pka_ecc stm32h5xx_hal_rcc eth_diag \
                 utils scanner expression units minimal ieee488 error fifo \
                 stm32h5xx_hal_flash stm32h5xx_hal_flash_ex stm32h5xx_hal main la_pull pull_exp dap_id command_handler_prog esp_dut_flash \
                 log_ring log_keep bp_log
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS3))): CFLAGS += -Os
# And (2026-12-27, for the failed-transfer handling): the J1 supplies, reference, profile and setup, module power, the
# USB-C reading, CAN bit timing, the input alert and the board revision straps: per command or a slow poll. The current
# monitors (I2C bound), the USB serial console and HID capture set-up, and the USB device stack's start and stop.
COLD_OS_OBJS4 := dut_supply vref_out j1_apply j1_profile module_power usb_cc can_timing input_alert_hw board_rev \
                 ina238 usb_serial_con usb_hid_core usb_device
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS4))): CFLAGS += -Os
# And (2027-01-01, flash for scpi-parser 3.0): the USB device core, TinyUSB's shared helpers and the console class:
# per transfer, a few hundred a second at full speed. The network class (ncm_device) and the FIFO copies stay -O2.
COLD_OS_USB := usbd tusb cdc_device
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_USB))): CFLAGS += -Os
# The EMC test build's own files (never released): its page, its log and its activity loop, which steps every few ms.
$(addprefix $(BUILD_DIR)/,emi_test.o emi_log.o emi_http.o): CFLAGS += -Os
# And (2026-12-10, 5c-0: internal flash for the 5c executor): the Wi-Fi bridge's control-channel codec and its
# HMAC (bwp*, hmac_sha256: hello, status, settings; wifi_bridge*.c around them is -Os already), the rail
# profile sampler (power_profile: paced by its I2C reads), the XSPI HAL (PSRAM and W25Q transfer setup; the
# data moves by DMA or memory-mapped), the cloud client (bound by TLS and the link) and the SCPI server (per
# command): 3.7 KB. clk_sel.c (peripheral kernel clocks, at boot and on a USB or CAN mode switch) too.
# And (5c-1a, can_fault): the CAN command handlers (per command; the RX interrupt and the TX path are in can_bus.c,
# which stays -O2) and the fault table (one short loop on the TX path, only while rules exist).
COLD_OS_OBJS4 := bwp hmac_sha256 bwp_crypto bwp_id power_profile stm32h5xx_hal_xspi cloud_client scpi_server \
                 command_handler_can can_fault clk_sel
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS4))): CFLAGS += -Os
# Command parsing, capture readback and peripheral setup. Keep net_server,
# the I2C sequence poller, signal engine, GPIO, DMA and cryptographic loops at -O2.
COLD_OS_OBJS5 := cal_write xip_maint_mod command_handler_uart command_handler_dap command_handler_capture \
                 stm32h5xx_hal_fdcan stm32h5xx_hal_spi usb_flash usb_msc msc_host \
                 altcp_tls_mbedtls_bp xip_session xip_image xspi_guard ice40_flash w25q
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS5))): CFLAGS += -Os

# The EMC test build is close to the app's flash limit; its own code schedules in milliseconds.
$(BUILD_DIR)/emi_test.o: CFLAGS += -Os

# Configuration, diagnostics and control paths. Keep capture, streaming and interrupt code at -O2.
COLD_OS_OBJS6 := recovery gw_caps la_rate dac_loop_params vref_logic vref_out dut_supply \
    pull_tca9554 tca9554 target_power can_timing console_io log_level console_prompt \
    console_seq_guard usb_desc net_route c3_restarts input_alert input_alert_hw ext_heat ext_heat_hw heat_off heat_off_hw cloud_config \
    cloud_reply_cap cloud_backoff command_handler_sensors sensor_port ice40_switch dac_quad \
    analog_path dac_limits_hw adc_cal_hw current_out flash_compat flash_layout cmd_gate lease_gate \
    net_reload altcp_bp_proxy blob_manifest spi_flash netif altcp_tcp etharp
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS6))): CFLAGS += -Os
# And (2027-01-02): what runs at boot, per command or per slow event, left at -O2 until now: HAL set-up drivers, the
# PHY driver, the supplies' and USB port's control, and the altcp wrappers.
COLD_OS_OBJS8 := stm32h5xx_hal_rng stm32h5xx_hal_cortex stm32h5xx_hal_icache stm32h5xx_hal_pwr stm32h5xx_hal_pwr_ex \
                 stm32h5xx_hal_iwdg system_stm32h5xx lan8742 rng nrst_ctrl supply pull_exp_logic usb_bus usb_serial \
                 sdo_bias esp_netif psram_regions altcp ip4_addr mbedtls_port status_led_hw pwr_cycle la_pull_auto bp_scan
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS8))): CFLAGS += -Os
# And (2026-12-27, for the ADC's idle rate): the UART sensors' messages (built once per epoch) and the EXTI setup.
COLD_OS_OBJS7 := sensor_def_uart stm32h5xx_hal_exti
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS7))): CFLAGS += -Os
# And (2027-01-01, room for Mbed TLS 4.1 with ML-KEM): the network server and the command dispatch (per connection
# and per command; the send path itself is conn_tx.c and lwIP's TCP, still -O2), UDP (DHCP, mDNS) and small handlers.
COLD_OS_OBJS8 := net_server hw_worker udp event_groups command_handler_transport command_handler_bus_send usb_hid
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS8))): CFLAGS += -Os
# And (2027-01-01, for the capture checksum): the power/IO I2C bus, whose transfers wait on a 100 kHz peripheral.
COLD_OS_OBJS9 := i2c_bus
$(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(COLD_OS_OBJS9))): CFLAGS += -Os
# ML-KEM runs once per handshake; -Os keeps the release above the flash floor (docs/design/mbedtls4.md).
$(BUILD_DIR)/mlkem768.o: CFLAGS += -Os
$(BUILD_DIR)/mbedtls/lms.o $(BUILD_DIR)/mbedtls/lmots.o: CFLAGS += -Os
# monocypher (Ed25519 verify of a firmware image, X25519 for the pairing): once per update or session.
$(BUILD_DIR)/monocypher.o $(BUILD_DIR)/monocypher-ed25519.o: CFLAGS += -Os
# -O2: measured on a v3r2 pod (2026-11-05, with the ICACHE on) AES-GCM 1.75x and SHA-256 1.2x
# faster than -Og, a 1M-sample LAN ADC read-back 3.8 s -> 2.3 s, for 8 KB more flash.
# ota_commit.c's RAM-resident code is guarded against -O2 turning loops into libcalls.
OPT := -O2 -g3

# -MMD -MP emits a per-object .d file of header deps (included below) so editing a
# header forces a recompile — without it, editing e.g. la_rate.h left a stale la_rate.o.
CFLAGS := $(MCU) $(DEFS) $(INCLUDES) $(OPT) -std=gnu11 \
          -Wall -Wextra -Wno-unused-parameter \
          -ffunction-sections -fdata-sections -fno-common -fstack-usage -MMD -MP

# The W25Q images have up to 64 KB in the default (XIP_RAM=1) build (it was 20 KB): the drive writer, the largest module
# (FAT12/16/32 and exFAT), is optimized for size: -Os saves 0.8 KB there, and at -O2 the compiler also
# puts literal-pool addresses of flash data into it, which check_xip_refs.py refuses.
$(BUILD_DIR)/xip_mod_msc_flash.o: CFLAGS += -Os
# The pin programmers are linked into the second W25Q image (the .xip_prog section, by object name
# in the linker script); PROG_XIP leaves out their host-test structs of function pointers, which
# the image may not hold (xip_image.h).
$(BUILD_DIR)/xip_prog_mod.o $(BUILD_DIR)/prog_updi.o $(BUILD_DIR)/prog_pic.o $(BUILD_DIR)/prog_c2.o \
$(BUILD_DIR)/prog_tpi.o $(BUILD_DIR)/prog_pdi.o $(BUILD_DIR)/prog_sbw.o: CFLAGS += -DPROG_XIP=1
# The two sequence images (xip_image.h) never call each other: the compiler folds constants with its
# own copy of the evaluator (seq_eval_cc.c), its functions renamed by SEQ_EVAL_CC (seq_prog.h); the
# result (seq_result.c, seq_cap_json.c) is in the compiler's image too and uses that copy.
$(BUILD_DIR)/seq_compile.o $(BUILD_DIR)/seq_eval_cc.o: CFLAGS += -DSEQ_EVAL_CC=1
# The compiler's image is near its 64 KB: no IPA constant propagation or argument splitting there (0.4 KB less code,
# 48 bytes more in parse_call's frame and 32 in parse_function's, both off the per-block recursion). Functions called
# once stay functions (0.2 KB less code, and parse_stmt's frame is 200 bytes, not 320: its rare statements, a capture,
# a stimulus or a task, keep their locals in their own frames).
$(BUILD_DIR)/seq_compile.o: CFLAGS += -fno-ipa-cp -fno-ipa-sra -fno-inline-functions-called-once
# the refusal texts go to the xip_seq slot's strings part (F() in seq_compile.c, seq_far_copy in seq_port.c)
$(BUILD_DIR)/seq_compile.o: CFLAGS += -DSEQ_FAR_STR=1
# The compiler's lexer and its evaluator copy: no jump tables (0.25 KB, compares instead; once per token or fold).
$(BUILD_DIR)/seq_lex.o: CFLAGS += -fno-jump-tables
$(BUILD_DIR)/seq_eval_cc.o: CFLAGS += -fno-jump-tables -fno-inline-functions-called-once
# The third part (.xip_seqx: the result, the capture's plan) has its own copies of the evaluator and the frame
# helpers (seq_eval_x.c, seq_frame_x.c), renamed by SEQ_EVAL_X (seq_prog.h, seq_split.h).
$(BUILD_DIR)/xip_seqx_mod.o $(BUILD_DIR)/seq_result.o $(BUILD_DIR)/seq_cap_json.o $(BUILD_DIR)/seq_cap_plan.o $(BUILD_DIR)/seq_fset.o $(BUILD_DIR)/seq_stim.o $(BUILD_DIR)/seq_prep_end.o $(BUILD_DIR)/seq_eval_x.o $(BUILD_DIR)/seq_frame_x.o: CFLAGS += -DSEQ_EVAL_X=1
# The fourth part (.xip_seqt: a timeline's ops) has its own copies of those, of the static split and of the fault
# texts (seq_eval_t.c, seq_frame_t.c, seq_split_t.c, seq_fm_t.c), renamed by SEQ_EVAL_T.
$(BUILD_DIR)/xip_seqt_mod.o $(BUILD_DIR)/seq_tl.o $(BUILD_DIR)/seq_split_t.o $(BUILD_DIR)/seq_eval_t.o $(BUILD_DIR)/seq_frame_t.o $(BUILD_DIR)/seq_fm_t.o $(BUILD_DIR)/seq_split_pod_t.o: CFLAGS += -DSEQ_EVAL_T=1
# The planner stops before the capture's plan (in .xip_seqx), so it never calls into the third part.
$(BUILD_DIR)/seq_prep.o: CFLAGS += -DSEQ_PREP_XIP=1

ASFLAGS := $(MCU) $(OPT) -Wall -ffunction-sections -fdata-sections

LDSCRIPT := config/STM32H563ZITX_FLASH.ld

# The sensor definition compiler (sensor_def_compile.o, sensor_def_expr.o) is linked into the
# xip_prog image by the linker script (lines marked XIP_PROG_SENSOR_COMPILE). The EMC test build
# defines its emi_uart sensor without an XIP session, on boards that cannot map the W25Q, so it
# keeps the compiler in internal flash: its linker script has those lines removed.
ifeq ($(EMI_TEST),1)
EMI_LD := $(BUILD_DIR)/emi_flash.ld
$(EMI_LD): $(LDSCRIPT) Makefile | $(BUILD_DIR)
	@grep -v -e XIP_PROG_SENSOR_COMPILE -e XIP_LAN_CERT $< \
	  | sed -e 's|^  FLASH       (rx)    : ORIGIN = 0x08006000,   LENGTH = 872K|  FLASH       (rx)    : ORIGIN = 0x08000000,   LENGTH = 896K|' > $@
	@grep -q 'ORIGIN = 0x08000000,   LENGTH = 896K' $@ || { echo "emi_flash.ld: the linker script's FLASH line changed"; rm -f $@; exit 1; }
$(BUILD_DIR)/$(TARGET).elf: $(EMI_LD)
LDSCRIPT := $(EMI_LD)
endif

# XIP_RAM=1: both images (xip_image.h) are linked over adc_pool (src/adc_pool.h), the one shared
# sample buffer, which gets a fixed region at the end of RAM (POOL). The pool is idle during a session
# (adc_pool_overlay_begin refuses while a capture or upload uses it), so an image may take all of it:
# up to XIP_RAM_KB (the pool's 64 KB) each, and nothing is carved from the FreeRTOS heap for them.
# XIP_RAM_KB is the one number: the link asserts it equals the pool's size.
XIP_RAM_KB     := 64
XIP_RAM_ORIGIN := 0x20090000
XIP_RAM_RAM_KB := 576
ifeq ($(XIP_RAM),1)
XIP_RAM_LD := $(BUILD_DIR)/xip_ram.ld
XIP_POOL_LD := $(BUILD_DIR)/xip_pool_section.ld
$(XIP_POOL_LD): Makefile | $(BUILD_DIR)
	@printf '%s\n' \
	  '  .adc_pool (NOLOAD) : { . = ALIGN(4); KEEP(*(.adc_pool)) } >POOL' \
	  '  ASSERT(ADDR(.adc_pool) == ORIGIN(POOL), "adc_pool is not at the start of the POOL region")' \
	  '  ASSERT(SIZEOF(.adc_pool) == LENGTH(POOL), "POOL (XIP_RAM_KB in the Makefile) and ADC_POOL_BYTES differ")' \
	  '  ASSERT(ORIGIN(XIP_MAINT) == ORIGIN(POOL) + 8192 && ORIGIN(XIP_MAINT) + LENGTH(XIP_MAINT) == ORIGIN(POOL) + LENGTH(POOL), "maintenance must use only scratch")' \
	  '  ASSERT(ORIGIN(XIP) == ORIGIN(POOL) && ORIGIN(XIP_PROG) == ORIGIN(POOL) && ORIGIN(XIP_SEQ) == ORIGIN(POOL) && ORIGIN(XIP_SEQP) == ORIGIN(POOL) && ORIGIN(XIP_SEQX) == ORIGIN(POOL) && ORIGIN(XIP_SEQT) == ORIGIN(POOL), "the XIP images are not linked at the adc_pool")' \
	  '  ASSERT(SIZEOF(.xip) <= SIZEOF(.adc_pool) && SIZEOF(.xip_prog) <= SIZEOF(.adc_pool) && SIZEOF(.xip_seq) <= SIZEOF(.adc_pool) && SIZEOF(.xip_seqp) <= SIZEOF(.adc_pool) && SIZEOF(.xip_seqx) <= SIZEOF(.adc_pool) && SIZEOF(.xip_seqt) <= SIZEOF(.adc_pool), "a W25Q image does not fit the adc_pool it overlays")' > $@
$(XIP_RAM_LD): $(LDSCRIPT) $(XIP_POOL_LD) Makefile | $(BUILD_DIR)
	@sed -e 's|^  RAM         (xrw)   : ORIGIN = 0x20000000,   LENGTH = 640K|  RAM         (xrw)   : ORIGIN = 0x20000000,   LENGTH = $(XIP_RAM_RAM_KB)K\n  POOL        (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP         (rx)    : ORIGIN = 0x90201000,   LENGTH = 252K|  XIP         (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP_MAINT .*|  XIP_MAINT   (rwx)   : ORIGIN = 0x20092000,   LENGTH = 56K|' \
	     -e 's|/\* MAINT_RAM_CAL \*/|*cal_write.o(.text .text* .rodata .rodata*) *adc_cal.o(.text.adc_cal_*_store .text.adc_cal_gain_ready .text.adc_cal_clear*)|' \
	     -e 's|^  XIP_PROG    (rx)    : ORIGIN = 0x90241000,   LENGTH = 252K|  XIP_PROG    (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP_SEQ     (rx)    : ORIGIN = 0x90501000,   LENGTH = 64K|  XIP_SEQ     (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP_SEQP    (rx)    : ORIGIN = 0x90511000,   LENGTH = 64K|  XIP_SEQP    (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP_SEQX    (rx)    : ORIGIN = 0x90521000,   LENGTH = 64K|  XIP_SEQX    (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e 's|^  XIP_SEQT    (rx)    : ORIGIN = 0x90531000,   LENGTH = 40K|  XIP_SEQT    (rwx)   : ORIGIN = $(XIP_RAM_ORIGIN),   LENGTH = $(XIP_RAM_KB)K|' \
	     -e '/ADC_POOL_SECTION/r $(XIP_POOL_LD)' $< > $@
	@test "$$(grep -c '$(XIP_RAM_ORIGIN)' $@)" = 7 && grep -q 'LENGTH = $(XIP_RAM_RAM_KB)K' $@ && grep -q '>POOL' $@ || { echo "xip_ram.ld: the linker script's RAM, XIP, XIP_PROG or ADC_POOL_SECTION line changed"; $(RM) $@; exit 1; }
$(BUILD_DIR)/$(TARGET).elf: $(XIP_RAM_LD)
LDSCRIPT := $(XIP_RAM_LD)
endif
# --no-warn-rwx-segments: .data is RWX on purpose. It carries .RamFunc (code that must run from
# RAM), so the RAM LOAD segment must be executable.
LDFLAGS := $(MCU) -specs=nano.specs -specs=nosys.specs -T$(LDSCRIPT) \
           -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
           -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments \
           -Wl,--wrap=HAL_RCCEx_GetPeriphCLKFreq \
           -Wl,--wrap=printf -Wl,--wrap=puts -Wl,--wrap=putchar -lc -lm
# PKA=1: the P-256/P-384 scalar multiplication and ECDSA verification go to the PKA (src/pka_ecc.c header)
ifeq ($(PKA),1)
LDFLAGS += -Wl,--wrap=mbedtls_ecp_mul -Wl,--wrap=mbedtls_ecp_mul_restartable -Wl,--wrap=mbedtls_ecdsa_verify
endif

#######################################
# Build rules
#######################################
OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

# mbedTLS: compile the whole library and TF-PSA-Crypto trees into a dedicated object subdir.
# A subdir (not the flat vpath path the rest of the build uses) is required so
# mbedTLS's library/error.c doesn't collide with libscpi's error.c at link time;
# unused source files compile to (near-)empty objects under our config and are
# dropped by --gc-sections.
MBEDTLS_DIRS := $(MBEDTLS)/library $(TFPSA)/core $(TFPSA)/drivers/builtin/src $(TFPSA)/platform \
                $(TFPSA)/utilities $(TFPSA)/extras $(MBEDTLS_GEN)
MBEDTLS_SRCS := $(wildcard $(addsuffix /*.c,$(MBEDTLS_DIRS)))
MBEDTLS_OBJS := $(addprefix $(BUILD_DIR)/mbedtls/,$(notdir $(MBEDTLS_SRCS:.c=.o)))
OBJECTS += $(MBEDTLS_OBJS)

$(BUILD_DIR)/mbedtls:
	mkdir -p $@

define MBEDTLS_RULE
$(BUILD_DIR)/mbedtls/%.o: $(1)/%.c | $(BUILD_DIR)/mbedtls
	$$(CC) -c $$(CFLAGS) $$< -o $$@
endef
$(foreach d,$(MBEDTLS_DIRS),$(eval $(call MBEDTLS_RULE,$(d))))

# mbedTLS at -Os except the bulk record path: AES, GCM (the GHASH loop) and SHA-256 stay -O2, and
# constant_time (the tag compare). Everything else here runs once per handshake or per update
# (bignum, ecp, PSA, X.509, ASN.1, the SSL state machine, SHA-512/384). It costs handshake time:
# bench it (docs/design/memory-budget.md has the figure).
MBEDTLS_HOT := aes aesce aesni gcm sha256 constant_time
$(filter-out $(addprefix $(BUILD_DIR)/mbedtls/,$(addsuffix .o,$(MBEDTLS_HOT))),$(MBEDTLS_OBJS)): CFLAGS += -Os

.DEFAULT_GOAL := all

# The iCE40 gateware images are not embedded: the pod keeps them in W25Q blob slots
# (src/blob_store.h), and an installer sends them from build/blobs/ (below).
ICE40_DIR := $(if $(PARKED_DIR),$(PARKED_DIR)/ice40,../ice40)
ICE40_LOOP_BIN := $(ICE40_DIR)/bench_pod_fpga_vbench_pod_loop.bin
ICE40_DEEP_BIN := $(ICE40_DIR)/bench_pod_fpga_vbench_pod_deep.bin
ICE40_EMU_BIN  := $(ICE40_DIR)/bench_pod_fpga_vbench_pod_emu.bin

# The blobs that go with this firmware, as the pod's W25Q slots hold them (src/blob_store.h):
# build/blobs/blob-{gw0,gw1,gw2,esp}.bin (gw2 = the emulation image, gateware v54+) + blobs-manifest.json for installers, and blob_manifest_gen.h so the
# firmware knows which blobs it was built with.
BLOB_DIR      := $(BUILD_DIR)/blobs
GEN_BLOB_MANIFEST := $(BUILD_DIR)/blob_manifest_gen.h
$(GEN_BLOB_MANIFEST): tools/blob_manifest.py $(wildcard $(ICE40_LOOP_BIN)) $(wildcard $(ICE40_DEEP_BIN)) $(wildcard $(ICE40_EMU_BIN)) $(wildcard $(ICE40_LOOP_BIN).gwversion) $(wildcard $(ESP_SLAVE_BIN)) | $(BUILD_DIR)
	@v=$$(cat $(ICE40_LOOP_BIN).gwversion 2>/dev/null); \
	 python3 tools/blob_manifest.py --gw0 $(ICE40_LOOP_BIN) --gw1 $(ICE40_DEEP_BIN) --gw2 $(ICE40_EMU_BIN) --esp $(ESP_SLAVE_BIN) \
	   --gw-version $${v:-0} --out-dir $(BLOB_DIR) --header $@
	@echo "blobs: $$(ls $(BLOB_DIR) | tr '\n' ' ')"
$(BUILD_DIR)/blob_manifest.o: $(GEN_BLOB_MANIFEST)


# Firmware signing (docs/design/firmware-signing.md). The build trusts the release keys in
# keys/release-N.pub and, unless RELEASE=1, the developer key from `make dev-key` too. A dev build
# signs its own image and blobs with that key (build/*.sig), so OTA, install-blobs and hwe2e can
# send a signed update to a pod running a dev build. CI signs releases itself (release-stm32.yml).
DEV_SIGN_KEY  ?= $(HOME)/.config/benchpod/fw-signing-dev.key
# Format 2 (post-quantum) manifests also need an HSS root: keys/lms-release-N.pub, and on a dev build
# this machine's root (`make dev-key` makes it next to the Ed25519 key, with its .state counter, and
# a release key signed by it, which signs the dev .sig2 files).
DEV_LMS_KEY   ?= $(HOME)/.config/benchpod/fw-signing-dev.lms
DEV_LMS_RELEASE ?= $(HOME)/.config/benchpod/fw-signing-dev-release.lms
FWSIGN        := python3 ../tools/fwsign.py
FW_VERSION    := $(shell sed -n 's/^\#define FIRMWARE_VERSION "\(.*\)"/\1/p' src/version.h)
SIGN_PUBS     := $(sort $(wildcard keys/release-*.pub))
SIGN_LMS_PUBS := $(sort $(wildcard keys/lms-release-*.pub))
ifneq ($(RELEASE),1)
DEV_SIGN_PUB  := $(if $(wildcard $(DEV_SIGN_KEY)),$(BUILD_DIR)/dev-signing.pub)
DEV_LMS_PUB   := $(if $(wildcard $(DEV_LMS_KEY).state),$(BUILD_DIR)/dev-signing-lms.pub)
endif
GEN_SIGN_KEYS := $(BUILD_DIR)/fw_sign_keys_gen.h
# Rewritten only when its content changes (keys-header compares), so the FORCE does not rebuild
# anything unless RELEASE or the dev key changed.
$(GEN_SIGN_KEYS): FORCE $(SIGN_PUBS) $(SIGN_LMS_PUBS) $(DEV_SIGN_PUB) $(DEV_LMS_PUB) | $(BUILD_DIR)
	@$(FWSIGN) keys-header $(foreach k,$(SIGN_PUBS) $(DEV_SIGN_PUB),--pub $(k)) \
	  $(foreach k,$(SIGN_LMS_PUBS) $(DEV_LMS_PUB),--lms-pub $(k)) -o $@
$(BUILD_DIR)/dev-signing.pub: $(DEV_SIGN_KEY) | $(BUILD_DIR)
	@$(FWSIGN) pubkey $< | cut -d' ' -f1 > $@
$(BUILD_DIR)/dev-signing-lms.pub: $(DEV_LMS_KEY).state | $(BUILD_DIR)
	@$(FWSIGN) pubkey-lms $(DEV_LMS_KEY) | cut -d' ' -f1 > $@
$(BUILD_DIR)/fw_sign.o: $(GEN_SIGN_KEYS)
.PHONY: FORCE
FORCE:

# A dev build signs what it built: the image and the three blobs, as `<file>.sig`. With SIGN_LMS=1
# also format 2 (`<file>.sig2`, Ed25519 + LMS). Not by default: every LMS signature uses up one of
# the key's 1,024 one-time keys.
SIGNED_OUT := $(if $(DEV_SIGN_PUB),$(BUILD_DIR)/$(TARGET).bin.sig)
LMS_SIGN_ARG := $(if $(filter 1,$(SIGN_LMS)),--lms-key $(DEV_LMS_RELEASE))
$(BUILD_DIR)/$(TARGET).bin.sig: $(BUILD_DIR)/$(TARGET).bin $(GEN_BLOB_MANIFEST) $(DEV_SIGN_KEY)
	@$(FWSIGN) sign --key $(DEV_SIGN_KEY) $(LMS_SIGN_ARG) --target firmware --release $(FW_VERSION) $<
	@$(FWSIGN) sign-blobs --key $(DEV_SIGN_KEY) $(LMS_SIGN_ARG) --release $(FW_VERSION) $(BLOB_DIR)/blobs-manifest.json

# One developer signing key per machine (the private seed never leaves ~/.config/benchpod/).
.PHONY: dev-key
dev-key:
	@if [ -f $(DEV_SIGN_KEY) ]; then $(FWSIGN) pubkey $(DEV_SIGN_KEY); \
	 else $(FWSIGN) keygen $(DEV_SIGN_KEY); fi
	@if [ -f $(DEV_LMS_KEY) ]; then $(FWSIGN) pubkey-lms $(DEV_LMS_KEY); \
	 else $(FWSIGN) keygen-lms $(DEV_LMS_KEY); fi
	@if [ -f $(DEV_LMS_RELEASE) ]; then $(FWSIGN) pubkey-lms $(DEV_LMS_RELEASE); \
	 else $(FWSIGN) hss-new-release-key $(DEV_LMS_KEY) $(DEV_LMS_RELEASE); fi

# The embedded C3 slave image is a ~1.07 MB vendored binary, intentionally NOT in
# git (caught by *.bin). If it's absent, fail the build loudly with the command to
# produce it — rather than silently shipping a pod that can't flash the C3.
$(ESP_SLAVE_BIN):
	@printf '\nERROR: missing binary build dependency:\n         %s\n\n' '$(ESP_SLAVE_BIN)' >&2
	@printf '  The ESP32-C3 esp-hosted slave image is not committed. Produce it with:\n\n' >&2
	@printf '         make fetch\n\n' >&2
	@printf '  (reproducible ESP-IDF Docker build; or set ESP_SLAVE_URL=<asset-url> to\n' >&2
	@printf '   download a prebuilt image instead). See ../esp32-hosted-slave/README.md\n\n' >&2
	@exit 1

# Fetch/produce the out-of-tree binary build dependencies (currently just the
# ESP32-C3 esp-hosted slave image). Default: ESP-IDF Docker build, reproducible
# byte for byte: the image is pinned by digest (esp32-hosted-slave/idf-image),
# the component versions by esp32-hosted-slave/dependencies.lock, and the build
# uses CONFIG_APP_REPRODUCIBLE_BUILD. Override with ESP_SLAVE_URL to download a
# prebuilt asset instead of running Docker.
#
# Either way the result must match the committed
# esp32-hosted-slave/prebuilt/esp32c3-hosted-slave-merged.bin.sha256, or this
# fails. (It used to be advisory on a Docker build: with the floating
# espressif/idf:release-v5.5 tag a rebuild could differ in the self-referential
# app_elf_sha256 field and the image trailer. With the digest pinned, a rebuild
# reproduces the committed hash.) Changing the recipe, the lock or the image
# means committing the new hash: make fetch prints it on a mismatch.
ESP_SLAVE_DIR := ../esp32-hosted-slave
ESP_SLAVE_URL ?=
ESP_IDF_IMAGE := $(shell cat $(ESP_SLAVE_DIR)/idf-image)
fetch:
	@if [ -n "$(ESP_SLAVE_URL)" ]; then \
	   echo "==> Downloading esp-hosted slave image: $(ESP_SLAVE_URL)"; \
	   mkdir -p $(ESP_SLAVE_DIR)/prebuilt; \
	   curl -fL "$(ESP_SLAVE_URL)" -o $(ESP_SLAVE_BIN); \
	 else \
	   echo "==> Building ESP32-C3 esp-hosted slave image (ESP-IDF Docker $(ESP_IDF_IMAGE))..."; \
	   ( cd $(ESP_SLAVE_DIR) && docker run --rm --platform linux/amd64 \
	       -v "$$PWD:/board" -v "$$PWD/work:/work" -v "$$PWD/prebuilt:/out" \
	       "$(ESP_IDF_IMAGE)" bash /board/build.sh ) || exit 1; \
	 fi
	@echo "==> Verifying sha256 against the committed hash..."
	@cd $(ESP_SLAVE_DIR)/prebuilt && if ! shasum -a 256 -c esp32c3-hosted-slave-merged.bin.sha256; then \
	   echo "fetch: the ESP32-C3 slave image does not match esp32c3-hosted-slave-merged.bin.sha256." >&2; \
	   echo "       Got: $$(shasum -a 256 esp32c3-hosted-slave-merged.bin)" >&2; \
	   echo "       If the recipe, the lock or idf-image changed on purpose, commit the new hash." >&2; \
	   exit 1; \
	 fi
	@echo "==> OK: $(ESP_SLAVE_BIN)"

.PHONY: all flash flash-dfu flash-dfu-code clean help test fetch
all: check-uid check-printf check-libc $(GEN_BLOB_MANIFEST) $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex \
     $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).syms $(SIGNED_OUT)

# The unique-ID area must be read as whole words (a byte read is a bus fault on the H5 and
# once left a pod crashing before USB came up).  Only board_uid.h may touch UID_BASE.
.PHONY: check-uid
check-uid:
	@if grep -rn 'UID_BASE' src port bsp | grep -v '^src/board_uid.h:' ; then \
	  echo 'check-uid: read the unique ID through board_uid_words() (src/board_uid.h), never UID_BASE directly' >&2; \
	  exit 1; \
	fi

# newlib-nano's printf has no %f, %g or %e: the number is missing on the pod, and host tests do not see it.
.PHONY: check-printf
check-printf:
	@if grep -nE '^[^*]*"[^"]*[^%"]%[-+0 ]*[0-9]*(\.[0-9]+)?l?[fFgGeE]' src/*.c port/*.c | grep -vE ':[0-9]+: *(/\*|\*|old )' ; then \
	  echo 'check-printf: print an integer (mV, Hz, us) or use seq_fmt_num; newlib-nano prints no decimals' >&2; \
	  exit 1; \
	fi

# Library functions that each link a few KB for one call: say what to use instead.
.PHONY: check-libc
check-libc:
	@if grep -nE '(^|[^a-zA-Z0-9_])(v?sscanf|strtok|rand|sinf|cosf|tanf|sin|cos|fopen|fflush|setvbuf|fprintf)\(' src/*.c port/*.c | grep -vE ':[0-9]+: *(/\*|\*|//)' ; then \
	  echo 'check-libc: use bp_scan.h or strtoul, strtok_r, get_rand_32, sd_sin/sd_cos, log_printf (docs/design/memory-budget.md)' >&2; \
	  exit 1; \
	fi

# Host unit tests for the platform-independent logic (no STM32 HAL, native cc).
test:
	$(MAKE) -C test

# The LwIP altcp_tls_mbedtls.c (our copy, src/altcp_tls_bp/altcp_tls_mbedtls_bp.c) is mbedTLS 2.x-era: it reads the now-private
# ssl_context.out_left (needs MBEDTLS_ALLOW_PRIVATE_ACCESS) and the renamed-away
# MBEDTLS_SSL_MAX_CONTENT_LEN (now split into IN/OUT) — alias it back for this file only.
$(addprefix $(BUILD_DIR)/,$(notdir $(SENSOR_DEF_SRCS:.c=.o))): CFLAGS += -ffp-contract=off
$(BUILD_DIR)/altcp_tls_mbedtls_bp.o: CFLAGS += -DMBEDTLS_ALLOW_PRIVATE_ACCESS \
                                               -DMBEDTLS_SSL_MAX_CONTENT_LEN=16384

# libscpi's SCPI_ErrorTranslate is one switch over error codes 0..-800 (121 cases); GCC's
# switch conversion turns it into an 801-entry pointer table (CSWTCH, 3.2 KB). A compare tree
# at -Os is plenty for an error lookup: the file's code and tables go from 3.6 KB to 2.1 KB.
$(BUILD_DIR)/error.o: CFLAGS += -Os -fno-tree-switch-conversion -DSCPI_USER_CONFIG=1
# ... and only the texts of the codes that can be pushed (config/scpi_user_config.h).
$(BUILD_DIR)/error.o: config/scpi_user_config.h
# The pin programmers (prog_flash) run at the chip's pace, not the CPU's: -Os keeps the five
# protocols and their job within the flash budget (docs/design/memory-budget.md).
$(BUILD_DIR)/prog_desc.o $(BUILD_DIR)/prog_flash.o $(BUILD_DIR)/prog_job.o $(BUILD_DIR)/prog_wire.o $(BUILD_DIR)/prog_reply.o $(BUILD_DIR)/command_handler_prog.o \
$(BUILD_DIR)/prog_updi.o $(BUILD_DIR)/prog_pic.o $(BUILD_DIR)/prog_c2.o $(BUILD_DIR)/prog_tpi.o \
$(BUILD_DIR)/prog_pdi.o $(BUILD_DIR)/prog_sbw.o: CFLAGS += -Os

# The EMI build's lab page (src/emi_http.h), built in from tools/emi/lab_page.html.
$(BUILD_DIR)/gen/emi_page.c: tools/emi/lab_page.html tools/emi/embed_page.py
	@mkdir -p $(dir $@)
	python3 tools/emi/embed_page.py $< $@

$(BUILD_DIR)/emi_page.o: $(BUILD_DIR)/gen/emi_page.c | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) -Wa,-a,-ad,-alms=$(BUILD_DIR)/$(notdir $(<:.c=.lst)) $< -o $@

$(BUILD_DIR)/%.o: %.s | $(BUILD_DIR)
	$(AS) -c $(ASFLAGS) $< -o $@

# The compile flags and defines are part of every object: RELEASE=1 adds -DBENCHPOD_RELEASE=1, a
# different STM32CUBE moves the include paths. make only compares file times, so without this a
# `make RELEASE=1` after a dev build relinked the dev objects into a "release" image. The stamp is
# rewritten only when its content changes, so an unchanged build rebuilds nothing.
DEFS_STAMP := $(BUILD_DIR)/flags.stamp
DEFS_STAMP_TEXT := $(CC) $(CFLAGS) | $(AS) $(ASFLAGS) | $(LDFLAGS)
$(DEFS_STAMP): FORCE | $(BUILD_DIR)
	@printf '%s\n' '$(subst ','\'',$(DEFS_STAMP_TEXT))' > $@.tmp; \
	 if cmp -s $@.tmp $@; then rm -f $@.tmp; \
	 else if [ -f $@ ]; then echo "compile flags changed: rebuilding every object"; fi; mv $@.tmp $@; fi
# The stamp tracks global flags only. Changes to target-specific options
# (for example, moving a file into COLD_OS_OBJS6) must recompile it too.
$(OBJECTS): $(DEFS_STAMP) Makefile

# Header-dependency files emitted by -MMD (one .d per .o); the leading '-' ignores
# them on a first/clean build when they don't exist yet.
-include $(OBJECTS:.o=.d)

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	@OBJDUMP=$(PREFIX)objdump OBJCOPY=$(CP) SIZE=$(SZ) python3 tools/check_xip_refs.py --self-test || { rm -f $@; exit 1; }
	@NM=$(PREFIX)nm OBJDUMP=$(PREFIX)objdump OBJCOPY=$(CP) SIZE=$(SZ) python3 tools/check_xip_refs.py $@ $(BUILD_DIR) || { rm -f $@; exit 1; }
	@OBJCOPY=$(CP) python3 tools/xip_finish.py $@ $(BLOB_DIR) || { rm -f $@; exit 1; }
ifeq ($(PKA),1)
	@OBJDUMP=$(PREFIX)objdump python3 tools/check_pka_wrap.py $@ || { rm -f $@; exit 1; }
endif
	$(SZ) $@
	@READELF=$(PREFIX)readelf sh tools/flash_left.sh $@ $(LDSCRIPT) $(FLASH_FLOOR_KB) || { rm -f $@; exit 1; }

# The first-stage loader (loader/, src/fw_image.h, docs/design/ota-fallback.md): its own small
# link at 0x08000000, with the same signing keys as the app (it checks every image it installs).
LOADER_DIR    := $(BUILD_DIR)/loader
LOADER_SRCS   := loader/loader.c src/boot_log.c src/fw_sign.c lib/monocypher/src/monocypher.c \
                 lib/monocypher/src/optional/monocypher-ed25519.c \
                 $(TFPSA)/drivers/builtin/src/sha256.c $(TFPSA)/platform/platform_util.c \
                 src/fw_sign_lms.c src/psa_hash_lite.c $(TFPSA)/extras/lms.c $(TFPSA)/extras/lmots.c \
                 $(TFPSA)/drivers/builtin/src/psa_util_internal.c
# The loader's version (loader/loader.c LOADER_VERSION): loader_update refuses a lower one.
# `make LOADER_VERSION=3` builds a test loader that differs, to try loader_update on the bench.
LOADER_VERSION ?=
LOADER_CFLAGS := -mcpu=cortex-m33 -mthumb -mfloat-abi=soft -Os -g -std=gnu11 -Wall \
                 $(if $(LOADER_VERSION),-DLOADER_VERSION=$(LOADER_VERSION)u) \
                 -ffunction-sections -fdata-sections -fno-common -DSTM32H563xx \
                 -DTF_PSA_CRYPTO_CONFIG_FILE='"mbedtls_loader_config.h"' -Iloader -Iloader/include -Isrc -I$(BUILD_DIR) \
                 -I$(CMSIS_CORE) -I$(CMSIS_DEV)/Include -I$(TFPSA)/include -I$(TFPSA)/core -I$(TFPSA)/dispatch -I$(TFPSA)/drivers/builtin/include \
                 -I$(TFPSA)/drivers/builtin/src -I$(TFPSA)/platform -I$(MBEDTLS_GEN) -Ilib/monocypher/src -Ilib/monocypher/src/optional
LOADER_VER_STAMP := $(LOADER_DIR)/version
$(LOADER_VER_STAMP): FORCE
	@mkdir -p $(LOADER_DIR)
	@echo '$(LOADER_VERSION)' | cmp -s - $@ || echo '$(LOADER_VERSION)' > $@
$(LOADER_DIR)/loader.elf: $(LOADER_SRCS) loader/loader.ld loader/mbedtls_loader_config.h $(LOADER_VER_STAMP) \
                          src/boot_log.h src/fw_image.h src/fw_info.h src/blob_store.h src/fw_sign.h \
                          src/fw_sign_lms.h src/sig_lock_apply.h $(GEN_SIGN_KEYS) Makefile
	@mkdir -p $(LOADER_DIR)
	$(CC) $(LOADER_CFLAGS) $(LOADER_SRCS) -nostartfiles -specs=nano.specs -specs=nosys.specs \
	  -Wl,--gc-sections -Wl,--print-memory-usage -Wl,-Map=$(LOADER_DIR)/loader.map -Tloader/loader.ld -o $@
	$(SZ) $@
$(LOADER_DIR)/loader.bin: $(LOADER_DIR)/loader.elf
	$(CP) -O binary -S $< $@

# The app alone (linked at 0x08008000), and the release file: loader + app + CRC trailer, written
# at 0x08000000 by DFU, `make flash`, `benchpod flash-self` and the factory.
$(BUILD_DIR)/$(TARGET)-app.bin: $(BUILD_DIR)/$(TARGET).elf
	$(BIN) $< $@
ifeq ($(EMI_TEST),1)
# The EMC test build has no loader: its .bin is the app, written at 0x08000000 by DFU.
$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET)-app.bin
	cp $< $@
else
$(BUILD_DIR)/$(TARGET).bin: $(LOADER_DIR)/loader.bin $(BUILD_DIR)/$(TARGET)-app.bin tools/fw_combine.py
	@python3 tools/fw_combine.py --self-test >/dev/null
	python3 tools/fw_combine.py $(LOADER_DIR)/loader.bin $(BUILD_DIR)/$(TARGET)-app.bin $@
endif
$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).bin
	$(CP) -I binary -O ihex --change-addresses 0x08000000 $< $@

# Function symbol map ("address size type name", sorted), published with each release so the
# server can name the function a crash report's pc and lr point into.
$(BUILD_DIR)/%.syms: $(BUILD_DIR)/%.elf
	$(NM) -n -S --defined-only $< | awk '$$3 ~ /^[tTwW]$$/' > $@

$(BUILD_DIR):
	mkdir -p $@

# Flash via OpenOCD/ST-Link SWD (PA13/PA14): the release file (loader + app) at 0x08000000.
flash: all
	openocd -f interface/$(OPENOCD_INTERFACE).cfg -f target/stm32h5x.cfg \
		-c "program $(BUILD_DIR)/$(TARGET).bin 0x08000000 verify reset exit"

# Flash over USB DFU — no SWD probe. The device must already be in the ROM
# bootloader: hold BOOT0 high at reset on a blank board, or run `benchpod dfu`
# (or the `dfu` console command) on a pod already running this firmware. The
# trailing `:leave` makes the bootloader start the new firmware when done.
#
# dfu-util exits non-zero (EX_IOERR = 74) on the post-`:leave` get_status: the
# STM32 resets into the app and detaches before dfu-util can read the final
# status. That is benign — the write already succeeded — so we judge success on
# the "File downloaded successfully" marker rather than dfu-util's exit code, and
# only fail on a real download error.
#
# $(call dfu_write,<bin>,<flash-address>) writes one image and leaves into the app.
define dfu_write
	@echo "$(DFU_UTIL) -a 0 --dfuse-address $(2):leave -D $(1)"
	@$(DFU_UTIL) -a 0 --dfuse-address $(2):leave -D $(1) 2>&1 \
		| tee $(BUILD_DIR)/dfu-flash.log; \
	if grep -q "File downloaded successfully" $(BUILD_DIR)/dfu-flash.log; then \
		echo "flash-dfu: OK ($(notdir $(1)) -> $(2); benign post-':leave' get_status / Error 74 ignored)"; \
	else \
		echo "flash-dfu: FAILED — see dfu-util output above"; exit 1; \
	fi
endef

# The firmware image (~0.5 MB). The gateware and ESP32-C3 images are not in it: they live in
# the W25Q blob slots and go in with `benchpod flash-self` (or any OTA) after this write.
flash-dfu: all
	@python3 tools/dfu_fit_check.py $(BUILD_DIR)/$(TARGET).bin $(DFU_UTIL)
	$(call dfu_write,$(BUILD_DIR)/$(TARGET).bin,$(DFU_FLASH_ADDR))

# Same image; kept for the old split-image habit.
flash-dfu-code: flash-dfu

clean:
	rm -rf $(BUILD_DIR)

help:
	@echo "Targets: all (default), flash, clean, fetch"
	@echo "  flash          : SWD flash via OpenOCD (needs a probe; verifies)"
	@echo "  flash-dfu      : USB-DFU write of the firmware (~0.5 MB); blobs go to the W25Q separately"
	@echo "  fetch          : build/download the ESP32-C3 slave image (ESP_SLAVE_URL=<url> to download)"
	@echo "  build/blobs/   : blob-{gw0,gw1,gw2,esp,xip,xip_prog,xip_seq}.bin + blobs-manifest.json for the W25Q blob slots"
	@echo "  dev-key        : make (or show) this machine's firmware signing key; dev builds then sign"
	@echo "                   build/*.bin.sig and trust it (RELEASE=1 builds trust only keys/release-N.pub)"
	@echo "                   (also an LMS key for format 2: SIGN_LMS=1 adds build/*.bin.sig2)"
	@echo "  EMI_TEST=1     : the EMC test build into build-emi/ (activity loop from boot; never released)"
	@echo "  FAULT_INJECTION=1 : adds the console command 'fault' (build-fault/, or build-emi-fault/ with EMI_TEST=1)"
	@echo "Vars:    STM32CUBE=$(STM32CUBE)  OPENOCD_INTERFACE=$(OPENOCD_INTERFACE)"
	@echo "         DFU_UTIL=$(DFU_UTIL)  DFU_FLASH_ADDR=$(DFU_FLASH_ADDR)"
