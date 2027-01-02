# Host unit tests for the platform-independent firmware logic.
# Run with:  make            (builds + runs)
CC      ?= cc
CFLAGS  := -std=gnu11 -Wall -Wextra -O1 -I../src -I../port -I. -I../lib/esp_hosted/common
# Code under test logs through plain printf (bp_log.h); test_bp_log tests log_printf itself.
CFLAGS  += -DLOG_PRINTF_IS_PRINTF
# The command table (cmd_tier.c) without its handlers, so it links without command_handler.c.
CFLAGS  += -DCMD_TABLE_NO_HANDLERS

# Every test binary depends on every header (see the $(TESTS) rule near the bottom).  The rules
# below list only .c prerequisites, so before this a header edit left stale binaries behind and
# `make test` reported a PASS for code that was no longer being compiled — or a FAIL for a fix
# that was.  These suites link in seconds, so depending on all headers is cheaper than being
# wrong; it is also why there is no -MMD dependency machinery to get subtly incomplete.
HEADERS := $(wildcard ../src/*.h) $(wildcard ../port/*.h) $(wildcard *.h) $(wildcard mocks/*.h) \
           $(wildcard shim/lwip/*.h) $(wildcard shim_altcp/*.h) $(wildcard shim_altcp/arch/*.h) \
           $(wildcard shim_ch/*.h)

PORTABLE_SRCS := test_portable.c ../src/b64url.c ../src/esp_hosted_frame.c
# The C sensor models and the NMEA builder the engine replaced, kept in ref/ as references.
GPS_SRCS      := test_gps.c ref/gps_nmea.c
# The sensor definition engine (pure C11), against the C models it replaces.
SENSORDEF_CORE := ../src/sensor_def_json.c ../src/sensor_def_math.c ../src/sensor_def_vm.c ../src/sensor_def_expr.c \
                  ../src/sensor_def_compile.c ../src/sensor_def_inst.c ../src/sensor_def_regs.c \
                  ../src/sensor_def_uart.c ../src/sensor_def_analog.c ../src/sensor_stim.c ../src/sensor_stim_play.c ../src/sensor_stim_cc.c
SENSORDEF_SRCS := test_sensor_def.c $(SENSORDEF_CORE) ref/sensor_bmp280.c ref/sensor_sht4x.c \
                  ref/sensor_mpu6050.c ref/gps_nmea.c
# The sensor manager and its commands end to end against a fake emulation gateware.
SENSORMGR_SRCS := test_sensor_mgr.c fake_fpga_emu.c $(SENSORDEF_CORE) ../src/sensor_def_up.c ../src/sensor_mgr.c ../src/sensor_cmd.c \
                  ../src/la_pins.c ../src/la_pull.c fake_pull.c ../src/pull_exp_logic.c ../src/board_caps.c ../src/bp_json.c ../src/bp_errors.c
SENSORDEF_FUZZ_SRCS := test_sensor_def_fuzz.c $(SENSORDEF_CORE)
SEQ_CORE := ../src/seq_compile.c ../src/seq_lex.c ../src/seq_eval.c ../src/sensor_def_math.c
SEQ_COMPILE_SRCS := test_seq_compile.c $(SEQ_CORE)
SEQ_RUN_SRCS := test_seq_run.c ../src/seq_run.c ../src/seq_tl.c ../src/seq_prep.c ../src/seq_result.c ../src/seq_split.c ../src/seq_frame.c ../src/seq_cap.c ../src/seq_cap_plan.c ../src/seq_fset.c ../src/seq_stim.c ../src/sensor_stim_play.c ../src/seq_prep_end.c ../src/seq_cap_json.c ../src/la_rate.c ../src/psram_alloc.c $(SEQ_CORE) ../src/bp_json.c ../src/b64url.c \
    ../src/dut_supply.c ../src/board_caps.c
SEQ_CMD_SRCS := test_seq_cmd.c ../src/cmd_gate.c ../src/cmd_tier.c ../src/bp_errors.c ../src/seq_cmd.c ../src/seq_tl.c ../src/seq_run.c ../src/seq_prep.c ../src/seq_result.c ../src/seq_split.c ../src/seq_frame.c ../src/seq_cap.c ../src/seq_cap_plan.c ../src/seq_fset.c ../src/seq_stim.c ../src/sensor_stim_play.c ../src/seq_prep_end.c ../src/seq_cap_json.c ../src/la_rate.c ../src/psram_alloc.c $(SEQ_CORE) ../src/bp_json.c ../src/b64url.c
SANITIZE := -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all
DAP_SRCS      := test_dap.c ../src/dap.c ../src/dap_jtag.c mocks/mock_swd_ll.c mocks/mock_jtag_ll.c
DAPJ_SRCS     := test_dap_jtag.c ../src/dap.c ../src/dap_jtag.c mocks/mock_swd_ll.c mocks/mock_jtag_ll.c
DAPID_SRCS   := test_dap_id.c ../src/dap_id.c
SWDLL_SRCS    := test_swd_ll.c ../src/gw_caps.c ../src/swd_ll.c
NET_DHCP_SRCS := test_net_dhcp.c ../src/net_dhcp.c
NET_ROUTE_SRCS := test_net_route.c ../src/net_route.c
USB_DHCPD_SRCS := test_usb_dhcpd.c ../src/usb_dhcpd.c
XFER_SRCS     := test_xfer.c ../src/xfer.c
TGTPWR_SRCS   := test_target_power.c ../src/target_power.c ../src/tca9554.c ../src/efuse_flt.c
STATUSLED_SRCS := test_status_led.c ../src/status_led.c
EMILOG_SRCS   := test_emi_log.c ../src/emi_log.c
EMIHTTP_SRCS  := test_emi_http.c ../src/emi_http.c
EMISCHED_SRCS := test_emi_sched.c ../src/emi_sched.c
WATCHDOG_SRCS := test_watchdog.c ../src/watchdog.c
FAULTINJECT_SRCS := test_fault_inject.c ../src/fault_inject.c
RECOVERY_SRCS := test_recovery.c ../src/recovery.c
USBGUARD_SRCS := test_usb_guard.c
LARATE_SRCS   := test_la_rate.c ../src/la_rate.c
PSRAMALLOC_SRCS := test_psram_alloc.c ../src/psram_alloc.c
CAPCRC_SRCS := test_cap_crc.c ../src/cap_crc.c
BUSOWNER_SRCS := test_bus_owner.c ../src/bus_owner.c
XSPIGUARD_SRCS := test_xspi_guard.c ../src/xspi_guard.c
USBFLASHWAIT_SRCS := test_usb_flash_wait.c
MSCFLASH_SRCS := test_msc_flash.c ../src/xip_mod_msc_flash.c ../src/msc_flash_names.c
CTRLFLASH_SRCS := test_ctrl_flash.c ../src/xip_mod_ctrl_flash.c ../src/ctrl_flash_names.c
PICOBOOT_SRCS := test_picoboot.c ../src/xip_mod_ctrl_flash.c ../src/ctrl_flash_names.c
USBHID_SRCS   := test_usb_hid.c ../src/usb_hid_core.c
PROGREPLY_SRCS := test_prog_reply.c ../src/prog_reply.c ../src/prog_flash.c
PROGUPDI_SRCS := test_prog_updi.c prog_sim.c ../src/prog_updi.c
PROGPIC_SRCS := test_prog_pic.c prog_sim.c ../src/prog_pic.c
PROGC2_SRCS := test_prog_c2.c prog_sim.c ../src/prog_c2.c
PROGTPI_SRCS := test_prog_tpi.c prog_sim.c ../src/prog_tpi.c
PROGPDI_SRCS := test_prog_pdi.c prog_sim.c ../src/prog_pdi.c
PROGDESC_SRCS := test_prog_desc.c ../src/prog_desc.c ../src/bp_json.c
PROGSBW_SRCS := test_prog_sbw.c prog_sim.c ../src/prog_sbw.c
SERFLASH_SRCS := test_ser_flash.c ../src/xip_mod_ser_flash.c ../src/ser_flash_names.c
PSRAMREG_SRCS := test_psram_regions.c ../src/psram_regions.c
JSON_SRCS     := test_json.c ../src/bp_json.c
BP_ERRORS_SRCS := test_bp_errors.c ../src/bp_errors.c ../src/bp_json.c
WIRING_DOC_SRCS := test_wiring_doc.c ../src/j1_profile.c ../src/wiring_doc.c ../src/supply.c
SUPPLY_SRCS   := test_supply.c ../src/supply.c
CONNTX_SRCS   := test_conn_tx.c ../src/conn_tx.c
CLOUDRX_SRCS  := test_cloud_rx.c ../src/cloud_rx.c
CLOUDCAPS_SRCS := test_cloud_caps.c ../src/cloud_caps.c ../src/bp_json.c
CLOUDBACKOFF_SRCS := test_cloud_backoff.c ../src/cloud_backoff.c
BOOTLOG_SRCS := test_boot_log.c ../src/boot_log.c
LOADERUPD_SRCS := test_loader_update.c ../src/loader_update.c
CLOUDCERTTIME_SRCS := test_cloud_cert_time.c ../src/cloud_cert_time.c
CLOUDREPLY_SRCS := test_cloud_reply_cap.c ../src/cloud_reply_cap.c ../src/bp_errors.c ../src/bp_json.c
DEVID_SRCS     = test_device_identity.c ../src/device_identity.c ../src/b64url.c mocks/mock_flash.c $(MONOCYPHER)
WSFRAME_SRCS  := test_ws_frame.c ../src/ws_frame.c ../src/bp_json.c
UARTSTAT_SRCS := test_uart_status.c
DACLOOP_SRCS  := test_dac_loop_params.c ../src/dac_loop_params.c
IDLESLEEP_SRCS := test_idle_sleep.c ../src/idle_sleep.c
DACREARM_SRCS := test_dac_rearm.c ../src/dac_rearm.c
ADCIDLE_SRCS := test_adc_idle.c
ADCSCALE_SRCS := test_adc_scale.c ../src/adc_scale.c
ESPPUMP_SRCS  := test_esp_pump.c ../src/esp_hosted_pump.c
SPIFLASH_SRCS := test_spi_flash.c ../src/spi_flash.c
SPISTREAM_SRCS := test_spi_stream.c ../src/spi_stream.c
I2CTXN_SRCS   := test_i2c_txn.c ../src/i2c_txn.c
LAPINS_SRCS   := test_la_pins.c ../src/la_pins.c ../src/la_pull.c fake_pull.c ../src/pull_exp_logic.c ../src/board_caps.c ../src/bp_json.c ../src/bp_errors.c
ETHDIAG_SRCS  := test_eth_diag.c ../src/eth_diag.c
# Wi-Fi bridge client, tested against the bridge firmware's own codec and pairing logic.
BRIDGE_CORE := ../../wifi-bridge/components/bridge_core
WIFIBRIDGE_SRCS = test_wifi_bridge.c ../src/wifi_bridge.c ../src/wifi_bridge_ota.c ../src/bp_scan.c $(BRIDGE_CORE)/bwp.c $(BRIDGE_CORE)/hmac_sha256.c $(BRIDGE_CORE)/pairing.c \
                   $(BRIDGE_CORE)/bwp_crypto.c $(BRIDGE_CORE)/bwp_id.c ../src/fw_sign.c ../lib/monocypher/src/monocypher.c \
                   ../lib/monocypher/src/optional/monocypher-ed25519.c $(LMS_SRCS) $(MBEDTLS_SHA256)
PWRPROF_SRCS  := test_power_profile.c ../src/power_profile.c ../src/ina238.c ../src/bp_json.c
BOOTPOL_SRCS  := test_boot_policy.c ../src/boot_policy.c
ICE40SW_SRCS  := test_ice40_switch.c ../src/ice40_switch.c ../src/bp_json.c
# hw_worker.c is #included by its test; shim_worker has the FreeRTOS + HAL headers it needs.
HWWORKER_SRCS := test_hw_worker.c ../src/hw_worker.c ../src/net_reload.c ../src/bp_scan.c
# boot_guard.c is #included by its test (shim_hal stands in for the HAL header).
BOOTGUARD_SRCS := test_boot_guard.c ../src/boot_guard.c ../src/boot_policy.c
FLASHLAYOUT_SRCS := test_flash_layout.c
BOARDVAR_SRCS := test_board_variant.c ../src/board_variant.c ../src/board_caps.c
BOARDCAPS_SRCS := test_board_caps.c ../src/board_caps.c
USBHOST_SRCS  := test_usb_host_desc.c ../src/usb_host_desc.c ../src/usb_host_reply.c
USBSERCON_SRCS := test_usb_serial_con.c ../src/usb_serial_con.c ../src/bp_json.c ../src/b64url.c
USBCHECK_SRCS := test_usb_check.c ../src/usb_check_core.c ../src/xip_mod_usb_check.c ../src/bp_json.c
GWCAPS_SRCS := test_gw_caps.c ../src/gw_caps.c
LAIO_SRCS := test_la_io.c ../src/la_io.c ../src/board_caps.c ../src/vref_logic.c ../src/bp_json.c
VREF_SRCS     := test_vref.c ../src/vref_logic.c ../src/bp_json.c
# Pin 21 back from 5 V: vref_out.c, pull_exp.c and la_io.c on a simulated circuit (shim_vref/).
VREFSW_SRCS   := test_vref_switch.c ../src/vref_out.c ../src/vref_logic.c ../src/pull_exp.c \
                 ../src/pull_exp_logic.c ../src/la_io.c ../src/board_caps.c ../src/bp_json.c
PULLEXP_SRCS  := test_pull_exp.c ../src/pull_exp_logic.c
# pull_exp.c is #included by its state test (shim_pull stands in for the HAL, I2C, pin 21, power).
PULLEXPSTATE_SRCS := test_pull_exp_state.c ../src/pull_exp.c ../src/pull_exp_logic.c ../src/board_caps.c
MODEE_SRCS := test_module_eeprom.c ../src/module_eeprom.c
MODPWR_SRCS := test_module_power.c ../src/module_power.c
DACLINK_SRCS := test_dac_link.c ../src/dac_link.c ../src/module_eeprom.c ../src/board_caps.c ../src/bp_json.c
BUSREC_SRCS   := test_bus_recovery.c
CANTIM_SRCS   := test_can_timing.c ../src/can_timing.c ../src/can_ring.c
CANFAULT_SRCS := test_can_fault.c ../src/can_fault.c
CFGSTORE_SRCS := test_config_store.c ../src/config_store.c ../src/cloud_config.c mocks/mock_flash.c
DACLIM_SRCS   := test_dac_limits.c ../src/dac_limits.c ../src/dac_quad.c ../src/analog_path.c ../src/cal_data.c ../src/board_caps.c ../src/config_store.c ../src/bp_json.c mocks/mock_flash.c
ADCCAL_SRCS  := test_adc_cal.c ../src/adc_cal.c ../src/cal_data.c ../src/board_caps.c ../src/adc_scale.c ../src/config_store.c mocks/mock_flash.c
ANAPATH_SRCS := test_analog_path.c ../src/analog_path.c ../src/dac_quad.c ../src/dac_limits.c ../src/cal_data.c ../src/board_caps.c ../src/config_store.c ../src/bp_json.c mocks/mock_flash.c
DACQUAD_SRCS := test_dac_quad.c ../src/dac_quad.c ../src/analog_path.c ../src/dac_limits.c ../src/cal_data.c ../src/board_caps.c ../src/config_store.c ../src/bp_json.c mocks/mock_flash.c
CURROUT_SRCS := test_current_out.c ../src/current_out.c ../src/cal_data.c ../src/board_caps.c
DACCODE16_SRCS := test_dac_code16.c ../src/cal_data.c ../src/board_caps.c
WAVE16_SRCS := test_wave16.c ../src/wave16.c ../src/sensor_def_math.c ../src/cal_data.c ../src/board_caps.c ../src/current_out.c
# Wi-Fi control state machine, compiled unmodified against a fake transport/C3.  shim/ stands in
# for the two lwIP headers esp_netif.h pulls in (only the netif type name is needed).
WIFICTRL_SRCS := test_esp_wifi_ctrl.c ../src/esp_wifi_ctrl.c ../src/log_level.c ../src/c3_restarts.c ../src/wifi_scan.c ../src/bp_json.c
C3RESTARTS_SRCS := test_c3_restarts.c ../src/c3_restarts.c
VDDSAG_SRCS := test_vdd_sag.c ../src/vdd_sag.c ../src/bp_json.c
WIFISCAN_SRCS := test_wifi_scan.c ../src/wifi_scan.c ../src/bp_json.c
# Where wifi-clear erases on the ESP32-C3: the NVS partition, looked up in the slave image.
ESPPART_SRCS  := test_esp_part_table.c ../src/esp_part_table.c
# SCPI reply pacing: scpi_server.c on the real libscpi, instrument + conn ring faked.
SCPI_LIB      := ../lib/scpi-parser/libscpi
SCPI_SRCS     := test_scpi_paced.c ../src/scpi_server.c ../src/sensor_def_math.c ../src/b64url.c \
                 ../src/cmd_gate.c ../src/cmd_tier.c ../src/bp_json.c ../src/bp_errors.c ../src/adc_pool.c \
                 $(addprefix $(SCPI_LIB)/src/,error.c expression.c fifo.c ieee488.c \
                   minimal.c parser.c scanner.c units.c utils.c)

# OTA staging/verify (src/ota.c). It hashes with mbedTLS (the lib/stm32cube/stm32-mw-mbedtls
# submodule), so this one suite is conditional: without the submodule checked out the rest of the
# host tests still build and run, and `make test` says why this was skipped rather than failing.
STM32CUBE ?= $(abspath ../lib/stm32cube)
MBEDTLS  := $(STM32CUBE)/stm32-mw-mbedtls
# Mbed TLS 4.x: TLS and X.509 in library/, the cryptography in the TF-PSA-Crypto submodule.
TFPSA    := $(MBEDTLS)/tf-psa-crypto
MBEDTLS_GEN := $(abspath ../lib/mbedtls4_gen)
MBEDTLS_INC := -DMBEDTLS_DECLARE_PRIVATE_IDENTIFIERS= -I$(abspath ../config) -I$(MBEDTLS)/include -I$(MBEDTLS)/library -I$(TFPSA)/include -I$(TFPSA)/core \
               -I$(TFPSA)/dispatch -I$(TFPSA)/drivers/builtin/include -I$(TFPSA)/drivers/builtin/src \
               -I$(TFPSA)/drivers/pqcp/include -I$(TFPSA)/platform -I$(TFPSA)/utilities -I$(TFPSA)/extras -I$(MBEDTLS_GEN)
MBEDTLS_SHA256 := $(TFPSA)/drivers/builtin/src/sha256.c $(TFPSA)/platform/platform_util.c
# Signed-manifest check (src/fw_sign.c) on the real Monocypher; fw_sign_keys_gen.h here holds the
# test vectors' key (vectors/, made by tools/fwsign.py vectors).
MONOCYPHER := ../lib/monocypher/src/monocypher.c ../lib/monocypher/src/optional/monocypher-ed25519.c
MONO_INC   := -I../lib/monocypher/src -I../lib/monocypher/src/optional
# Format 2 manifests (src/fw_sign_lms.c): mbedTLS's LMS verifier with the loader's mbedTLS config,
# its PSA hash calls on src/psa_hash_lite.c. Every suite that links fw_sign.c links these too.
LMS_SRCS   := ../src/fw_sign_lms.c ../src/psa_hash_lite.c $(TFPSA)/extras/lms.c \
              $(TFPSA)/extras/lmots.c $(TFPSA)/drivers/builtin/src/psa_util_internal.c
LMS_FLAGS  := -DTF_PSA_CRYPTO_CONFIG_FILE='"mbedtls_loader_config.h"' -I../loader $(MBEDTLS_INC)
PODPOL_SRCS := test_pod_policy.c ../src/pod_policy.c ../src/log_level.c ../src/fw_sign.c ../src/config_store.c mocks/mock_flash.c $(MONOCYPHER) ../src/bp_errors.c ../src/bp_json.c $(LMS_SRCS) $(MBEDTLS_SHA256)
NETRELOAD_SRCS := test_net_reload.c ../src/net_reload.c
LEASE_SRCS := test_lease_gate.c ../src/lease_gate.c ../src/cmd_tier.c ../src/bp_json.c
LEASELOCAL_SRCS := test_lease_local.c ../src/lease_local.c ../src/cmd_tier.c ../src/bp_json.c
ADCPOOL_SRCS := test_adc_pool.c ../src/adc_pool.c
CMDTIER_SRCS := test_cmd_tier.c ../src/cmd_tier.c ../src/bp_json.c
LANCLIENTS_SRCS := test_lan_clients.c ../src/lan_clients.c ../src/bp_json.c
REQIDS_SRCS := test_req_ids.c ../src/req_ids.c ../src/bp_json.c
CMDGATE_SRCS := test_cmd_gate.c ../src/cmd_gate.c ../src/cmd_tier.c ../src/bp_json.c ../src/bp_errors.c
# The command_handler modules, each on its own with the modules around it faked in the test
# (shim_ch: the HAL tick/reset they call).
CH_INC := -Ishim_ch
CHTRANSPORT_SRCS := test_ch_transport.c ../src/command_handler_transport.c ../src/req_ids.c ../src/bp_json.c ../src/lease_local.c
CHDAP_SRCS := test_ch_dap.c ../src/command_handler_dap.c ../src/dap_id.c ../src/bp_json.c ../src/bp_errors.c
CHUART_SRCS := test_ch_uart.c ../src/gw_caps.c ../src/command_handler_uart.c ../src/bp_json.c ../src/board_caps.c ../src/la_pins.c \
              ../src/la_pull.c fake_pull.c ../src/pull_exp_logic.c ../src/bp_errors.c
CHDAC_SRCS := test_ch_dac.c ../src/gw_caps.c ../src/command_handler_dac.c ../src/bp_json.c ../src/b64url.c ../src/adc_pool.c \
              ../src/psram_regions.c ../src/dac_loop_params.c ../src/cal_data.c ../src/board_caps.c \
              ../src/wave16.c ../src/sensor_def_math.c ../src/current_out.c ../src/adc_cal.c ../src/config_store.c mocks/mock_flash.c ../src/bp_errors.c
CHCAL_SRCS := ../src/cmd_tier.c test_ch_calibrate.c ../src/cal_write.c ../src/command_handler_analog.c ../src/adc_cal.c ../src/cal_data.c ../src/board_caps.c ../src/adc_scale.c \
              ../src/config_store.c ../src/bp_json.c ../src/dac_limits.c ../src/dac_quad.c ../src/current_out.c mocks/mock_flash.c
CHCAPTURE_SRCS := test_ch_capture.c ../src/sensor_def_math.c ../src/gw_caps.c ../src/cap_crc.c ../src/command_handler_capture.c ../src/bp_json.c ../src/b64url.c \
                  ../src/adc_pool.c ../src/psram_regions.c ../src/la_pins.c ../src/la_pull.c fake_pull.c ../src/pull_exp_logic.c ../src/board_caps.c ../src/psram_alloc.c ../src/la_rate.c ../src/bp_errors.c
# The LA pull commands and the pull driver on every board revision (shim_pull: pull_exp.c's HAL).
CHPINS_SRCS := test_ch_pins.c ../src/gw_caps.c ../src/command_handler_pins.c ../src/la_pull.c ../src/la_pull_auto.c ../src/pull_tca9554.c ../src/la_pins.c ../src/board_caps.c \
               ../src/bp_json.c ../src/pull_exp.c ../src/pull_exp_logic.c ../src/bp_errors.c
# Timed sequences, phase 2: split steps on the real pin handlers (shim_pull as test_ch_pins).
SEQSPLIT_SRCS := test_seq_split.c ../src/seq_tl.c ../src/seq_split_pod.c ../src/seq_pod.c ../src/seq_split.c ../src/seq_frame.c ../src/seq_prep.c ../src/seq_run.c ../src/seq_result.c ../src/seq_cap.c ../src/seq_cap_plan.c ../src/seq_fset.c ../src/seq_stim.c ../src/sensor_stim_play.c ../src/seq_prep_end.c ../src/seq_cap_json.c ../src/psram_alloc.c \
                 $(SEQ_CORE) ../src/b64url.c ../src/la_rate.c \
                 ../src/gw_caps.c ../src/command_handler_pins.c ../src/la_pull.c ../src/la_pull_auto.c ../src/pull_tca9554.c ../src/la_pins.c ../src/board_caps.c \
                 ../src/bp_json.c ../src/pull_exp.c ../src/pull_exp_logic.c ../src/bp_errors.c \
                 ../src/dac_quad.c ../src/analog_path.c ../src/dac_limits.c ../src/cal_data.c ../src/config_store.c mocks/mock_flash.c \
                 ../src/target_power.c ../src/tca9554.c ../src/supply.c ../src/can_timing.c ../src/i2c_txn.c
# status: the real handler with its inputs faked at their longest, the caps[] list from cloud_caps.c.
CHSTATUS_SRCS := test_ch_status.c ../src/log_ring.c ../src/command_handler_status.c ../src/vdd_sag.c ../src/ice40_switch.c ../src/cloud_caps.c ../src/bp_json.c
CHSTATUS_DEFS := -DBENCHPOD_WIFI_BRIDGE=1 -I../../wifi-bridge/components/bridge_core/include \
                 -DLWIP_STATS=1 -DMEM_STATS=1 -DMEMP_STATS=1
CHESP_SRCS := test_ch_esp.c ../src/command_handler_esp.c ../src/bp_json.c
CHNET_SRCS := test_ch_net.c ../src/command_handler_net.c ../src/c3_restarts.c ../src/wifi_scan.c ../src/bp_json.c ../src/config_store.c \
              ../src/cloud_config.c ../src/eth_diag.c mocks/mock_flash.c ../src/bp_errors.c
FWSIGN_SRCS := test_fw_sign.c ../src/fw_sign.c $(MONOCYPHER) $(LMS_SRCS) $(MBEDTLS_SHA256)
FWSIGN2_SRCS := test_fw_sign2.c ../src/fw_sign.c $(MONOCYPHER) $(LMS_SRCS) $(MBEDTLS_SHA256)
SIGLOCK_SRCS := test_sig_lock.c ../src/boot_log.c ../src/fw_sign.c $(MONOCYPHER) $(LMS_SRCS) $(MBEDTLS_SHA256)
OTA_SRCS := test_ota.c ../src/ota.c ../src/bp_json.c ../src/bp_errors.c ../src/fw_info.c ../src/fw_sign.c ../src/b64url.c ../src/blob_store.c ../src/psram_regions.c mocks/mock_ota_psram.c mocks/mock_w25q.c $(MBEDTLS_SHA256) $(MONOCYPHER) $(LMS_SRCS)
HAVE_MBEDTLS := $(wildcard $(TFPSA)/drivers/builtin/src/sha256.c)
BLOB_SRCS := test_blob_store.c ../src/blob_store.c mocks/mock_w25q.c $(MBEDTLS_SHA256)
XIPKEEP_SRCS := test_xip_keep.c ../src/xip_keep.c ../src/blob_store.c mocks/mock_w25q.c $(MBEDTLS_SHA256)
# Which image the ESP32-C3 runs (src/c3_image.c), over the same W25Q model.
C3IMG_SRCS := test_c3_image.c ../src/c3_image.c ../src/blob_store.c mocks/mock_w25q.c $(MBEDTLS_SHA256)
# The company CA load (src/cloud_extras.c) parses X.509, so it links the whole mbedTLS library
# (default config), built once into an archive.
LANTLSPEM_SRCS := test_lan_tls_pem.c ../src/lan_tls_pem.c
# The LAN TLS resumption policy against a real mbedTLS server/client built with the pod's own
# configuration (config/mbedtls_bench_config.h), once into an archive.
LANTLSRESUME_SRCS := test_lan_tls_resume.c ../src/mlkem768.c ../src/lan_tls_resume.c ../src/tls13_hs_free.c ../src/lan_clients.c ../src/bp_json.c
BENCHTLS_CFLAGS_ABS := -DBENCHPOD_HOST_TEST=1 -DBENCHPOD_MLKEM=1 -I$(abspath ../lib/mlkem-native/mlkem) -DMBEDTLS_CONFIG_FILE='"mbedtls_bench_config.h"' -DTF_PSA_CRYPTO_CONFIG_FILE='"tf_psa_crypto_bench_config.h"' $(MBEDTLS_INC)
BENCHTLS_CFLAGS := $(BENCHTLS_CFLAGS_ABS)
CLOUDEXTRAS_SRCS := test_cloud_extras.c ../src/cloud_ca.c ../src/blob_store.c mocks/mock_w25q.c
MBEDTLS_ALL := $(wildcard $(MBEDTLS)/library/*.c $(TFPSA)/core/*.c $(TFPSA)/drivers/builtin/src/*.c \
                 $(TFPSA)/platform/*.c $(TFPSA)/utilities/*.c $(TFPSA)/extras/*.c $(MBEDTLS_GEN)/*.c)
# The ESP32-C3 ROM-loader write job (src/xip_mod_esp_rom.c) checks its write with the C3's MD5.
ESPROMJOB_SRCS := test_esp_rom_job.c ../src/xip_mod_esp_rom.c ../src/esp_rom_names.c $(TFPSA)/drivers/builtin/src/md5.c $(TFPSA)/platform/platform_util.c
ifneq ($(HAVE_MBEDTLS),)
OTA_TARGET := build/test_ota build/test_ota_pq build/test_blob_store build/test_sdo_bias build/test_xip_keep build/test_c3_image build/test_cloud_extras build/test_esp_rom_job build/test_tls_hybrid build/test_altcp_tls_config
endif

.PHONY: all clean run docs-check
all: run

build/test_portable: $(PORTABLE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PORTABLE_SRCS) -lm -o $@

build/test_gps: $(GPS_SRCS) ref/gps_nmea.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Iref $(GPS_SRCS) -lm -o $@

build/test_sensor_def: $(SENSORDEF_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -Iref -ffp-contract=off $(SENSORDEF_SRCS) -lm -o $@

# Under ASan + UBSan, like the fuzz suite: the manager juggles heap blocks and FIFO/log indexes.
build/test_sensor_mgr: $(SENSORMGR_SRCS) fake_fpga_emu.h
	@mkdir -p build
	$(CC) $(CFLAGS) -O1 -g -ffp-contract=off $(SANITIZE) $(SENSORMGR_SRCS) -lm -o $@

# Malformed, truncated, huge and hostile definitions under ASan + UBSan.
# The solver: fast search against the original bisection, over synthetic formulas and every library definition.
# The VM is built with SD_SOLVE_TEST_HOOK so the test can run the reference bisection in place of the fast search.
build/test_sensor_solve: test_sensor_solve.c $(SENSORDEF_CORE)
	@mkdir -p build
	$(CC) $(CFLAGS) -O2 -ffp-contract=off -DSD_SOLVE_TEST_HOOK test_sensor_solve.c $(SENSORDEF_CORE) -lm -o $@

build/test_sensor_def_fuzz: $(SENSORDEF_FUZZ_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -O1 -g -ffp-contract=off $(SANITIZE) $(SENSORDEF_FUZZ_SRCS) -lm -o $@

# The sequence compiler: every error message, line numbers, truncated and mutated sources, under ASan + UBSan.
build/test_seq_compile: $(SEQ_COMPILE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -O1 -g -ffp-contract=off $(SANITIZE) $(SEQ_COMPILE_SRCS) -lm -o $@

build/test_seq_run: $(SEQ_RUN_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -O1 -g -ffp-contract=off $(SANITIZE) -Ishim_dut $(SEQ_RUN_SRCS) -lm -o $@

build/test_seq_cmd: $(SEQ_CMD_SRCS) ../src/seq_tl.h
	@mkdir -p build
	$(CC) $(CFLAGS) -DSEQ_CMD_TEST -O1 -g -ffp-contract=off $(SANITIZE) $(SEQ_CMD_SRCS) -lm -o $@

build/test_dap: $(DAP_SRCS) mocks/mock_swd_ll.h mocks/mock_jtag_ll.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(DAP_SRCS) -lm -o $@

build/test_dap_jtag: $(DAPJ_SRCS) mocks/mock_swd_ll.h mocks/mock_jtag_ll.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(DAPJ_SRCS) -lm -o $@

build/test_dap_id: $(DAPID_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DAPID_SRCS) -o $@

build/test_swd_ll: $(SWDLL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SWDLL_SRCS) -lm -o $@

build/test_net_dhcp: $(NET_DHCP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(NET_DHCP_SRCS) -lm -o $@

build/test_net_route: $(NET_ROUTE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(NET_ROUTE_SRCS) -lm -o $@

build/test_usb_dhcpd: $(USB_DHCPD_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(USB_DHCPD_SRCS) -lm -o $@

build/test_xfer: $(XFER_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(XFER_SRCS) -lm -o $@

build/test_target_power: $(TGTPWR_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(TGTPWR_SRCS) -lm -o $@

build/test_bp_scan: test_bp_scan.c ../src/bp_scan.c ../src/bp_scan.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_bp_scan.c ../src/bp_scan.c -o $@

build/test_bp_strtod: test_bp_strtod.c ../src/bp_strtod.c ../src/sensor_def_math.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_bp_strtod.c ../src/bp_strtod.c ../src/sensor_def_math.c -lm -o $@

build/test_emi_log: $(EMILOG_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(EMILOG_SRCS) -o $@

build/test_emi_http: $(EMIHTTP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(EMIHTTP_SRCS) -o $@

build/test_emi_sched: $(EMISCHED_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(EMISCHED_SRCS) -o $@

build/test_watchdog: $(WATCHDOG_SRCS) $(wildcard shim_watchdog/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_watchdog test_watchdog.c -lm -o $@

build/test_fault_inject: $(FAULTINJECT_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -DBENCHPOD_FAULT_INJECTION=1 $(filter-out ../src/fault_inject.c,$(FAULTINJECT_SRCS)) -lm -o $@

build/test_usb_guard: $(USBGUARD_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(USBGUARD_SRCS) -o $@

build/test_recovery: $(RECOVERY_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(RECOVERY_SRCS) -o $@

build/test_status_led: $(STATUSLED_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(STATUSLED_SRCS) -lm -o $@

build/test_la_rate: $(LARATE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LARATE_SRCS) -lm -o $@

build/test_psram_alloc: $(PSRAMALLOC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PSRAMALLOC_SRCS) -lm -o $@

build/test_cap_crc: $(CAPCRC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CAPCRC_SRCS) -o $@

build/test_bus_owner: $(BUSOWNER_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(BUSOWNER_SRCS) -lm -o $@

build/test_prog_updi: $(PROGUPDI_SRCS) ../src/prog_flash.h ../src/prog_wire.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGUPDI_SRCS) -o $@

build/test_prog_pic: $(PROGPIC_SRCS) ../src/prog_flash.h ../src/prog_wire.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGPIC_SRCS) -o $@

build/test_prog_c2: $(PROGC2_SRCS) ../src/prog_flash.h ../src/prog_wire.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGC2_SRCS) -o $@

build/test_prog_reply: $(PROGREPLY_SRCS) ../src/prog_reply.h ../src/prog_flash.h reply_budget.h ../src/bp_errors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGREPLY_SRCS) -o $@

build/test_prog_desc: $(PROGDESC_SRCS) ../src/prog_desc.h ../src/prog_pic.h ../src/prog_avr12.h ../src/prog_c2.h ../src/bp_json.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGDESC_SRCS) -o $@

build/test_prog_tpi: $(PROGTPI_SRCS) ../src/prog_flash.h ../src/prog_wire.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGTPI_SRCS) -o $@

build/test_prog_pdi: $(PROGPDI_SRCS) ../src/prog_flash.h ../src/prog_wire.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGPDI_SRCS) -o $@

build/test_prog_sbw: $(PROGSBW_SRCS) ../src/prog_flash.h ../src/prog_wire.h ../src/prog_sbw.h prog_sim.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PROGSBW_SRCS) -o $@

build/test_ser_flash: $(SERFLASH_SRCS) ../src/ser_flash.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(SERFLASH_SRCS) -o $@

build/test_ctrl_flash: $(CTRLFLASH_SRCS) ../src/ctrl_flash.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(CTRLFLASH_SRCS) -o $@

build/test_usb_flash_wait: $(USBFLASHWAIT_SRCS) ../src/usb_flash_wait.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(USBFLASHWAIT_SRCS) -o $@

build/test_picoboot: $(PICOBOOT_SRCS) ../src/ctrl_flash.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(PICOBOOT_SRCS) -o $@

build/test_usb_hid: $(USBHID_SRCS) ../src/usb_hid_core.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(USBHID_SRCS) -o $@

build/test_msc_flash: $(MSCFLASH_SRCS) ../src/msc_flash.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(MSCFLASH_SRCS) -o $@

build/test_capture_ramp: test_capture_ramp.c ../src/capture_ramp.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $< -o $@

build/test_psram_timing: test_psram_timing.c ../src/psram_timing.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $< -o $@

build/test_xspi_guard: $(XSPIGUARD_SRCS) ../src/xspi_guard.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(XSPIGUARD_SRCS) -o $@

build/test_psram_regions: $(PSRAMREG_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PSRAMREG_SRCS) -lm -o $@

build/test_json: $(JSON_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(JSON_SRCS) -lm -o $@

build/test_bp_errors: $(BP_ERRORS_SRCS) ../src/bp_errors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(BP_ERRORS_SRCS) -lm -o $@

build/test_supply: $(SUPPLY_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(SUPPLY_SRCS) -o $@

build/test_j1: test_j1.c ../src/j1_apply.c ../src/j1_profile.c ../src/dut_supply.c ../src/board_caps.c ../src/wiring_doc.c ../src/supply.c $(wildcard shim_dut/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) -Ishim_dut $(filter %.c,$^) -o $@

build/test_wiring_doc: $(WIRING_DOC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(WIRING_DOC_SRCS) -o $@

# The proxy layer compiles against lwIP's real altcp headers; the altcp core and the layers
# around it are fakes in the test (shim_altcp holds the host lwipopts.h and arch/cc.h).
PROXY_SRCS := test_altcp_bp_proxy.c ../src/altcp_bp_proxy.c
PROXY_INC  := -Ishim_altcp -I../lib/stm32_mw_lwip/src/include
build/test_altcp_bp_proxy: $(PROXY_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PROXY_INC) $(PROXY_SRCS) -lm -o $@

# NSEC answers to AAAA (src/mdns_nsec*.c) against lwIP's real mDNS responder: a NO_SYS IPv4/UDP/IGMP
# stack on a fake netif (shim_mdns holds the host lwipopts.h; arch/cc.h comes from shim_altcp).
LWIP_SRC   := ../lib/stm32_mw_lwip/src
MDNS_SRCS  := test_mdns_nsec.c ../src/mdns_nsec.c ../src/mdns_nsec_lwip.c \
              $(addprefix $(LWIP_SRC)/core/,init.c def.c inet_chksum.c ip.c mem.c memp.c netif.c pbuf.c \
                                            udp.c timeouts.c stats.c sys.c) \
              $(addprefix $(LWIP_SRC)/core/ipv4/,ip4.c ip4_addr.c ip4_frag.c igmp.c) \
              $(addprefix $(LWIP_SRC)/apps/mdns/,mdns.c mdns_out.c mdns_domain.c)
MDNS_INC   := -Ishim_mdns -Ishim_altcp -I$(LWIP_SRC)/include
build/test_mdns_nsec: $(MDNS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(MDNS_INC) $(MDNS_SRCS) -o $@

build/test_conn_tx: $(CONNTX_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CONNTX_SRCS) -lm -o $@

build/test_cloud_rx: $(CLOUDRX_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CLOUDRX_SRCS) -lm -o $@

build/test_cloud_caps: $(CLOUDCAPS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CLOUDCAPS_SRCS) -lm -o $@

build/test_cloud_backoff: $(CLOUDBACKOFF_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CLOUDBACKOFF_SRCS) -o $@

build/test_boot_log: $(BOOTLOG_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(BOOTLOG_SRCS) -o $@

build/test_loader_update: $(LOADERUPD_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(LOADERUPD_SRCS) -o $@

build/test_cloud_cert_time: $(CLOUDCERTTIME_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CLOUDCERTTIME_SRCS) -o $@

build/test_cloud_reply_cap: $(CLOUDREPLY_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CLOUDREPLY_SRCS) -lm -o $@

build/test_device_identity: $(DEVID_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -Imocks $(MONO_INC) $(DEVID_SRCS) -lm -o $@

build/test_ws_frame: $(WSFRAME_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(WSFRAME_SRCS) -lm -o $@

build/test_uart_status: $(UARTSTAT_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(UARTSTAT_SRCS) -lm -o $@

build/test_dac_loop_params: $(DACLOOP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACLOOP_SRCS) -lm -o $@

build/test_idle_sleep: $(IDLESLEEP_SRCS) ../src/idle_sleep.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_sleep $(IDLESLEEP_SRCS) -o $@

build/test_dac_rearm: $(DACREARM_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACREARM_SRCS) -lm -o $@

build/test_adc_idle: $(ADCIDLE_SRCS) ../src/adc_idle.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(ADCIDLE_SRCS) -o $@

build/test_adc_scale: $(ADCSCALE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ADCSCALE_SRCS) -lm -o $@

build/test_esp_pump: $(ESPPUMP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ESPPUMP_SRCS) -lm -o $@

build/test_spi_flash: $(SPIFLASH_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SPIFLASH_SRCS) -lm -o $@

build/test_spi_stream: $(SPISTREAM_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SPISTREAM_SRCS) -lm -o $@

build/test_bp_log: test_bp_log.c ../src/bp_log.c ../src/log_level.c
	@mkdir -p build
	$(CC) $(CFLAGS) -ULOG_PRINTF_IS_PRINTF test_bp_log.c ../src/bp_log.c ../src/log_level.c -o $@

build/test_log_level: test_log_level.c ../src/log_level.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_log_level.c ../src/log_level.c -o $@

build/test_console_seq_guard: test_console_seq_guard.c ../src/console_seq_guard.c ../src/console_seq_guard.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_console_seq_guard.c ../src/console_seq_guard.c -o $@

build/test_console_prompt: test_console_prompt.c ../src/console_prompt.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_console_prompt.c ../src/console_prompt.c -o $@

build/test_i2c_txn: $(I2CTXN_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(I2CTXN_SRCS) -o $@

build/test_la_pins: $(LAPINS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LAPINS_SRCS) -lm -o $@

build/test_eth_diag: $(ETHDIAG_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ETHDIAG_SRCS) -lm -o $@

build/test_wifi_bridge: $(WIFIBRIDGE_SRCS) ../src/wifi_bridge.h ../src/wifi_bridge_ota.h $(wildcard $(BRIDGE_CORE)/include/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LMS_FLAGS) -I$(BRIDGE_CORE)/include -I../lib/monocypher/src -I../lib/monocypher/src/optional -I. $(WIFIBRIDGE_SRCS) -o $@

build/test_power_profile: $(PWRPROF_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PWRPROF_SRCS) -lm -o $@

build/test_board_variant: $(BOARDVAR_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(BOARDVAR_SRCS) -lm -o $@

build/test_board_caps: $(BOARDCAPS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(BOARDCAPS_SRCS) -lm -o $@

build/test_usb_host_desc: $(USBHOST_SRCS) ../src/usb_host.h ../src/usb_host_desc.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(USBHOST_SRCS) -o $@

build/test_usb_serial_con: $(USBSERCON_SRCS) ../src/usb_serial_con.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(USBSERCON_SRCS) -o $@
build/test_usb_check: $(USBCHECK_SRCS) ../src/usb_check_core.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(USBCHECK_SRCS) -o $@

build/test_gw_caps: $(GWCAPS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(GWCAPS_SRCS) -lm -o $@

# la_io.c with host stand-ins (shim_la_io/) for the HAL and the bank mux pins.
build/test_la_io: $(LAIO_SRCS) $(wildcard shim_la_io/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_la_io $(LAIO_SRCS) -lm -o $@

build/test_vref: $(VREF_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(VREF_SRCS) -lm -o $@

build/test_vref_switch: $(VREFSW_SRCS) ../src/vref_out.h $(wildcard shim_vref/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_vref $(VREFSW_SRCS) -lm -o $@

INALERT_SRCS := test_input_alert.c ../src/input_alert.c ../src/input_alert_hw.c ../src/board_caps.c
build/test_input_alert: $(INALERT_SRCS) ../src/input_alert.h $(wildcard shim_input_alert/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_input_alert $(INALERT_SRCS) -lm -o $@

HEATOFF_SRCS := test_heat_off.c ../src/heat_off.c ../src/target_power.c ../src/tca9554.c
build/test_heat_off: $(HEATOFF_SRCS) ../src/heat_off_hw.c ../src/heat_off.h $(wildcard shim_input_alert/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_input_alert $(HEATOFF_SRCS) -lm -o $@

EXTHEAT_SRCS := test_ext_heat.c ../src/ext_heat.c ../src/ext_heat_hw.c ../src/target_power.c ../src/tca9554.c ../src/board_caps.c
build/test_ext_heat: $(EXTHEAT_SRCS) ../src/ext_heat.h $(wildcard shim_input_alert/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_input_alert $(EXTHEAT_SRCS) -lm -o $@

build/test_dut_supply: test_dut_supply.c ../src/dut_supply.c ../src/qspi_cs.c ../src/board_caps.c $(wildcard shim_dut/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_dut test_dut_supply.c ../src/dut_supply.c ../src/qspi_cs.c ../src/board_caps.c -lm -o $@

build/test_pull_exp: $(PULLEXP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(PULLEXP_SRCS) -lm -o $@

build/test_pull_exp_state: $(PULLEXPSTATE_SRCS) $(wildcard shim_pull/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_pull test_pull_exp_state.c ../src/pull_exp_logic.c ../src/board_caps.c -lm -o $@

build/test_module_eeprom: $(MODEE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(MODEE_SRCS) -lm -o $@

build/test_module_power: $(MODPWR_SRCS) ../src/module_power.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MODPWR_SRCS) -o $@

build/test_dac_link: $(DACLINK_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACLINK_SRCS) -lm -o $@

build/test_flash_layout: $(FLASHLAYOUT_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(FLASHLAYOUT_SRCS) -lm -o $@

build/test_boot_policy: $(BOOTPOL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(BOOTPOL_SRCS) -lm -o $@

build/test_ice40_switch: $(ICE40SW_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ICE40SW_SRCS) -lm -o $@

build/test_seq_clock: test_seq_clock.c ../src/seq_clock.c ../src/seq_clock.h $(wildcard shim_clock/*.h) shim_worker/FreeRTOS.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_clock -Ishim_worker test_seq_clock.c -o $@

build/test_hw_worker: $(HWWORKER_SRCS) $(wildcard shim_worker/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_worker test_hw_worker.c ../src/net_reload.c ../src/bp_scan.c -lm -o $@

build/test_boot_guard: $(BOOTGUARD_SRCS) shim_hal/stm32h5xx_hal.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_hal test_boot_guard.c ../src/boot_policy.c -lm -o $@

build/test_wifi_scan: $(WIFISCAN_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(WIFISCAN_SRCS) -lm -o $@

build/test_esp_wifi_ctrl: $(WIFICTRL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim $(WIFICTRL_SRCS) -lm -o $@

build/test_c3_restarts: $(C3RESTARTS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(C3RESTARTS_SRCS) -o $@

build/test_vdd_sag: $(VDDSAG_SRCS) ../src/vdd_sag.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(VDDSAG_SRCS) -lm -o $@

build/test_esp_part_table: $(ESPPART_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ESPPART_SRCS) -lm -o $@

# -Wno-missing-field-initializers: scpi_server.c's command table omits libscpi's `tag` field.
build/test_scpi_paced: $(SCPI_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -Wno-missing-field-initializers -DSCPI_LINE_ENDING=LINE_ENDING_CRLF -DUSE_UNITS_POWER=0 -DUSE_UNITS_ELECTRIC=0 -DUSE_CUSTOM_DTOSTRE=1 -I$(SCPI_LIB)/inc $(SCPI_SRCS) -lm -o $@

build/test_lan_tls_pem: $(LANTLSPEM_SRCS)
	$(CC) $(CFLAGS) $(LANTLSPEM_SRCS) -o $@

build/test_config_store: $(CFGSTORE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CFGSTORE_SRCS) -lm -o $@

build/test_dac_limits: $(DACLIM_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACLIM_SRCS) -lm -o $@

build/test_analog_path: $(ANAPATH_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ANAPATH_SRCS) -lm -o $@

build/test_dac_quad: $(DACQUAD_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACQUAD_SRCS) -lm -o $@

build/test_adc_cal: $(ADCCAL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ADCCAL_SRCS) -lm -o $@

build/test_current_out: $(CURROUT_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CURROUT_SRCS) -lm -o $@

build/test_dac_code16: $(DACCODE16_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(DACCODE16_SRCS) -lm -o $@

build/test_wave16: $(WAVE16_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(WAVE16_SRCS) -lm -o $@

build/test_bus_recovery: $(BUSREC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(BUSREC_SRCS) -lm -o $@

build/test_can_fault: $(CANFAULT_SRCS) ../src/can_fault.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(CANFAULT_SRCS) -o $@

build/test_can_timing: $(CANTIM_SRCS) ../src/can_timing.h ../src/can_ring.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(CANTIM_SRCS) -o $@

SDO_SRCS := test_sdo_bias.c ../src/sdo_bias.c ../src/boot_policy.c ../src/blob_store.c mocks/mock_w25q.c $(MBEDTLS_SHA256)
build/test_sdo_bias: $(SDO_SRCS) ../src/sdo_images.inc ../src/sdo_bias.h ../src/module_eeprom.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MBEDTLS_INC) $(SDO_SRCS) -lm -o $@

ifdef PARKED_DIR
.PHONY: test-parked
test-parked:
	$(CC) $(CFLAGS) -DPARKED_QUALIFICATION -DPARKED_IMAGE_DIR='"$(PARKED_DIR)/ice40"' $(MBEDTLS_INC) $(SDO_SRCS) -lm -o $(PARKED_DIR)/test_sdo
	$(PARKED_DIR)/test_sdo
endif

build/test_blob_store: $(BLOB_SRCS) mocks/mock_w25q.h ../src/emi_log.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MBEDTLS_INC) $(BLOB_SRCS) -lm -o $@

build/test_xip_keep: $(XIPKEEP_SRCS) mocks/mock_w25q.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MBEDTLS_INC) $(XIPKEEP_SRCS) -lm -o $@

build/test_c3_image: $(C3IMG_SRCS) mocks/mock_w25q.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MBEDTLS_INC) $(C3IMG_SRCS) -lm -o $@

build/mbedtls/libmbedtls_host.a: $(MBEDTLS_ALL)
	@mkdir -p build/mbedtls
	cd build/mbedtls && $(CC) -O1 -w -c $(MBEDTLS_INC) $(MBEDTLS_ALL)
	ar rcs $@ build/mbedtls/*.o

build/mbedtls_bench/libmbedtls_bench.a: $(MBEDTLS_ALL) ../config/mbedtls_bench_config.h ../config/tf_psa_crypto_bench_config.h
	@rm -rf build/mbedtls_bench && mkdir -p build/mbedtls_bench
	@cd build/mbedtls_bench && $(CC) -O1 -w -c $(BENCHTLS_CFLAGS_ABS) $(MBEDTLS_ALL)
	ar rcs $@ build/mbedtls_bench/*.o

build/test_lan_tls_resume: $(LANTLSRESUME_SRCS) build/mbedtls_bench/libmbedtls_bench.a
	@mkdir -p build
	$(CC) $(CFLAGS) $(BENCHTLS_CFLAGS) $(LANTLSRESUME_SRCS) build/mbedtls_bench/libmbedtls_bench.a -o $@

# The same with TLS12=1 (TLS 1.2 next to 1.3) and a client that offers TLS 1.2 only: the TLS 1.2
# tickets and the session cache.
build/mbedtls_bench12/libmbedtls_bench12.a: $(MBEDTLS_ALL) ../config/mbedtls_bench_config.h ../config/tf_psa_crypto_bench_config.h
	@rm -rf build/mbedtls_bench12 && mkdir -p build/mbedtls_bench12
	@cd build/mbedtls_bench12 && $(CC) -O1 -w -c -DBENCHPOD_TLS12=1 $(BENCHTLS_CFLAGS_ABS) $(MBEDTLS_ALL)
	ar rcs $@ build/mbedtls_bench12/*.o

build/test_lan_tls_resume_tls12: $(LANTLSRESUME_SRCS) build/mbedtls_bench12/libmbedtls_bench12.a
	@mkdir -p build
	$(CC) $(CFLAGS) -DBENCHPOD_TLS12=1 -DRESUME_TEST_CLIENT_TLS12=1 $(BENCHTLS_CFLAGS) $(LANTLSRESUME_SRCS) build/mbedtls_bench12/libmbedtls_bench12.a -o $@

# The cloud client's certificate policy against a real mbedTLS server, with the pod's own
# configuration (as the LAN TLS resume test): TLS 1.3, and TLS 1.2 as well in the TLS12=1 build.
CLOUDTLSPOL_SRCS := test_cloud_tls_policy.c ../src/cloud_tls_policy.c ../src/cloud_ca.c ../src/lan_cert_writer.c ../src/mlkem768.c ../src/tls13_hs_free.c

# Making a TLS configuration while memory runs out, with the pod's altcp glue and configuration.
ALTCPCFG_SRCS := test_altcp_tls_config.c altcp_tls_stubs.c ../src/altcp_tls_bp/altcp_tls_mbedtls_bp.c ../src/altcp_tls_bp/altcp_tls_mbedtls_mem.c \
                 ../src/lan_tls_resume.c ../src/tls13_hs_free.c ../src/mlkem768.c ../src/lan_cert_writer.c
build/test_altcp_tls_config: $(ALTCPCFG_SRCS) build/mbedtls_bench/libmbedtls_bench.a
	@mkdir -p build
	$(CC) $(CFLAGS) -Wno-unused-parameter -DBENCHPOD_PKA=1 -DBENCHPOD_MLKEM=1 -DMBEDTLS_ALLOW_PRIVATE_ACCESS -DMBEDTLS_SSL_MAX_CONTENT_LEN=16384 -Ishim_altcp_tls -I../src/altcp_tls_bp -I../lib/stm32_mw_lwip/src/include $(BENCHTLS_CFLAGS) $(ALTCPCFG_SRCS) build/mbedtls_bench/libmbedtls_bench.a -o $@

# The hybrid post-quantum key exchange, both sides, with the pod's configuration.
HYBRID_SRCS := test_tls_hybrid.c ../src/mlkem768.c ../src/lan_cert_writer.c
build/test_tls_hybrid: $(HYBRID_SRCS) build/mbedtls_bench/libmbedtls_bench.a
	@mkdir -p build
	$(CC) $(CFLAGS) $(BENCHTLS_CFLAGS) $(HYBRID_SRCS) build/mbedtls_bench/libmbedtls_bench.a -o $@

build/test_cloud_tls_policy: $(CLOUDTLSPOL_SRCS) build/mbedtls_bench/libmbedtls_bench.a
	@mkdir -p build
	$(CC) $(CFLAGS) $(BENCHTLS_CFLAGS) $(CLOUDTLSPOL_SRCS) build/mbedtls_bench/libmbedtls_bench.a -o $@

build/test_cloud_tls_policy_tls12: $(CLOUDTLSPOL_SRCS) build/mbedtls_bench12/libmbedtls_bench12.a
	@mkdir -p build
	$(CC) $(CFLAGS) -DBENCHPOD_TLS12=1 $(BENCHTLS_CFLAGS) $(CLOUDTLSPOL_SRCS) build/mbedtls_bench12/libmbedtls_bench12.a -o $@

build/test_cloud_extras: $(CLOUDEXTRAS_SRCS) build/mbedtls/libmbedtls_host.a mocks/mock_w25q.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_rtos -Imocks $(MBEDTLS_INC) $(CLOUDEXTRAS_SRCS) build/mbedtls/libmbedtls_host.a -lm -o $@

build/test_esp_rom_job: $(ESPROMJOB_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(MBEDTLS_INC) $(ESPROMJOB_SRCS) -lm -o $@

build/test_ota: $(OTA_SRCS) mocks/mock_ota_psram.h mocks/mock_w25q.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_rtos $(MONO_INC) $(LMS_FLAGS) $(OTA_SRCS) -lm -o $@

# Format 2 manifests over OTA: the same sources with test_ota_pq.c in place of test_ota.c.
build/test_ota_pq: $(subst test_ota.c,test_ota_pq.c,$(OTA_SRCS)) vectors/fwsign2_vectors.h mocks/mock_ota_psram.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_rtos $(MONO_INC) $(LMS_FLAGS) $(subst test_ota.c,test_ota_pq.c,$(OTA_SRCS)) -lm -o $@

build/test_pod_policy: $(PODPOL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) -DBENCHPOD_MLKEM=1 $(MONO_INC) $(LMS_FLAGS) $(PODPOL_SRCS) -lm -o $@

# The same for a build without ML-KEM (MLKEM=0, the EMC lab build): the post-quantum switch stays off there.
build/test_pod_policy_nopq: $(PODPOL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(MONO_INC) $(LMS_FLAGS) $(PODPOL_SRCS) -lm -o $@

build/test_lease_gate: $(LEASE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LEASE_SRCS) -lm -o $@

build/test_lease_local: $(LEASELOCAL_SRCS) ../src/lease_local.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(LEASELOCAL_SRCS) -lm -o $@

build/test_net_reload: $(NETRELOAD_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(NETRELOAD_SRCS) -lm -lpthread -o $@

build/test_adc_pool: $(ADCPOOL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(ADCPOOL_SRCS) -lm -o $@

build/test_cmd_tier: $(CMDTIER_SRCS) vectors/cmd_tier_vectors.json
	@mkdir -p build
	$(CC) $(CFLAGS) $(CMDTIER_SRCS) -lm -o $@

build/test_lan_tls_load: test_lan_tls_load.c ../src/lan_tls_load.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_lan_tls_load.c -o $@

build/test_tls_admit: test_tls_admit.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_tls_admit.c -o $@

build/test_tls_rec_stats: test_tls_rec_stats.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_tls_rec_stats.c -o $@

build/test_pico_delay: test_pico_delay.c ../port/pico_delay.c shim_worker/task.h shim_worker/FreeRTOS.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_worker -DconfigTICK_RATE_HZ=1000 test_pico_delay.c ../port/pico_delay.c -o $@

build/test_time_math: test_time_math.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_time_math.c -o $@

build/test_log_ring: test_log_ring.c ../src/log_ring.c
	@mkdir -p build
	$(CC) $(CFLAGS) test_log_ring.c ../src/log_ring.c -o $@

build/test_log_keep: test_log_keep.c ../src/log_keep.c ../src/log_ring.c shim_log_keep/stm32h5xx.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_log_keep test_log_keep.c ../src/log_keep.c ../src/log_ring.c -o $@

build/test_net_evict: test_net_evict.c ../src/net_evict.c ../src/net_evict.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_net_evict.c ../src/net_evict.c -o $@

build/test_lan_clients: $(LANCLIENTS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LANCLIENTS_SRCS) -o $@

build/test_req_ids: $(REQIDS_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SANITIZE) $(REQIDS_SRCS) -o $@

build/test_cmd_gate: $(CMDGATE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CMDGATE_SRCS) -lm -o $@

build/test_ch_transport: $(CHTRANSPORT_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHTRANSPORT_SRCS) -lm -o $@

build/test_ch_dap: $(CHDAP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHDAP_SRCS) -lm -o $@

build/test_ch_uart: $(CHUART_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHUART_SRCS) -lm -o $@

build/test_ch_calibrate_xip: CFLAGS += -DBENCHPOD_XIP_RAM
build/test_ch_calibrate build/test_ch_calibrate_xip: $(CHCAL_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHCAL_SRCS) -lm -o $@

build/test_ch_dac: $(CHDAC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) -Ishim_rtos $(CHDAC_SRCS) -lm -o $@

build/test_ch_capture: $(CHCAPTURE_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHCAPTURE_SRCS) -lm -o $@

# a timeline's copies (the seqt image's, renamed by SEQ_EVAL_T): its own objects
SEQSPLIT_X := build/seqt/seq_split_pod_t.o build/seqt/seq_split_t.o build/seqt/seq_frame_t.o
build/seqt/%.o: ../src/%.c ../src/seq_split_pod.c ../src/seq_split.c ../src/seq_frame.c ../src/seq_split.h ../src/seq_pod.h ../src/seq_tl.h $(wildcard shim_pull/*.h)
	@mkdir -p build/seqt
	$(CC) $(CFLAGS) -DSEQ_HOST_COST -DSEQ_EVAL_T=1 -Ishim_pull -c $< -o $@

build/test_seq_split: $(SEQSPLIT_SRCS) ../src/seq_tl.h $(SEQSPLIT_X) $(wildcard shim_pull/*.h) ../src/seq_run.h ../src/seq_split.h ../src/seq_pod.h
	@mkdir -p build
	$(CC) $(CFLAGS) -DSEQ_HOST_COST -Ishim_pull $(SEQSPLIT_SRCS) $(SEQSPLIT_X) -lm -o $@

build/test_ch_pins: $(CHPINS_SRCS) $(wildcard shim_pull/*.h)
	@mkdir -p build
	$(CC) $(CFLAGS) -Ishim_pull $(CHPINS_SRCS) -lm -o $@

build/test_ch_status: $(CHSTATUS_SRCS) ../src/command_handler_status.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(PROXY_INC) $(CHSTATUS_DEFS) $(CHSTATUS_SRCS) -lm -o $@

build/test_ch_esp: $(CHESP_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(CHESP_SRCS) -lm -o $@

# command_handler_net.c reaches lwIP's types through net_server.h (as test_altcp_bp_proxy does).
build/test_ch_net: $(CHNET_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(CH_INC) $(PROXY_INC) $(CHNET_SRCS) -lm -o $@

build/test_fw_sign: $(FWSIGN_SRCS) vectors/fwsign_vectors.h fw_sign_keys_gen.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MONO_INC) $(LMS_FLAGS) $(FWSIGN_SRCS) -lm -o $@

build/test_fw_sign2: $(FWSIGN2_SRCS) vectors/fwsign2_vectors.h fw_sign_keys_gen.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(MONO_INC) $(LMS_FLAGS) $(FWSIGN2_SRCS) -lm -o $@

# The boot log's signature policy into fw_sign (two keys of each kind: keys2/).
build/test_sig_lock: $(SIGLOCK_SRCS) vectors/fwsign2_vectors.h keys2/fw_sign_keys_gen.h ../src/sig_lock_apply.h
	@mkdir -p build
	$(CC) -Ikeys2 $(CFLAGS) $(MONO_INC) $(LMS_FLAGS) $(SIGLOCK_SRCS) -lm -o $@

TESTS := build/test_j1 build/test_supply build/test_portable build/test_sensor_def build/test_sensor_mgr build/test_sensor_def_fuzz build/test_gps build/test_dap build/test_dap_jtag build/test_dap_id build/test_swd_ll build/test_net_dhcp build/test_net_route build/test_usb_dhcpd build/test_xfer build/test_target_power build/test_status_led build/test_la_rate build/test_psram_alloc build/test_cap_crc build/test_bus_owner build/test_xspi_guard build/test_psram_timing build/test_capture_ramp build/test_msc_flash build/test_usb_flash_wait build/test_ctrl_flash build/test_ser_flash build/test_prog_updi build/test_prog_pic build/test_prog_c2 build/test_prog_tpi build/test_prog_desc build/test_prog_reply build/test_prog_pdi build/test_prog_sbw build/test_psram_regions build/test_json build/test_bp_errors build/test_wiring_doc build/test_conn_tx build/test_cloud_rx build/test_cloud_caps build/test_cloud_reply_cap build/test_cloud_backoff build/test_boot_log build/test_loader_update build/test_device_identity build/test_ws_frame build/test_uart_status build/test_dac_loop_params build/test_dac_rearm build/test_adc_idle build/test_idle_sleep build/test_adc_scale build/test_esp_pump build/test_la_pins build/test_spi_flash build/test_spi_stream build/test_i2c_txn build/test_eth_diag build/test_wifi_bridge build/test_power_profile build/test_boot_policy build/test_ice40_switch build/test_boot_guard build/test_hw_worker build/test_seq_clock build/test_esp_wifi_ctrl build/test_c3_restarts build/test_vdd_sag build/test_wifi_scan build/test_esp_part_table build/test_scpi_paced build/test_bus_recovery build/test_can_timing build/test_can_fault build/test_config_store build/test_lan_tls_pem build/test_dac_limits build/test_dac_quad build/test_analog_path build/test_adc_cal build/test_current_out build/test_dac_code16 build/test_wave16 build/test_flash_layout build/test_board_variant build/test_board_caps build/test_usb_host_desc build/test_usb_check build/test_picoboot build/test_usb_hid build/test_usb_serial_con build/test_gw_caps build/test_la_io build/test_vref build/test_vref_switch build/test_dut_supply build/test_input_alert build/test_pull_exp build/test_pull_exp_state build/test_module_eeprom build/test_module_power build/test_dac_link build/test_fw_sign build/test_fw_sign2 build/test_sig_lock build/test_adc_pool build/test_cmd_tier build/test_lan_clients build/test_cmd_gate build/test_req_ids build/test_pod_policy build/test_lease_gate build/test_lease_local build/test_net_reload build/test_altcp_bp_proxy build/test_mdns_nsec build/test_ch_transport build/test_ch_dap build/test_ch_uart build/test_ch_pins build/test_seq_split build/test_ch_dac build/test_ch_calibrate build/test_ch_calibrate_xip build/test_ch_capture build/test_ch_net build/test_ch_status build/test_lan_tls_resume build/test_lan_tls_resume_tls12 build/test_cloud_tls_policy build/test_cloud_tls_policy_tls12 build/test_net_evict build/test_cloud_cert_time build/test_tls_admit build/test_lan_tls_load build/test_tls_rec_stats build/test_time_math build/test_pico_delay build/test_log_ring build/test_log_keep $(OTA_TARGET) build/test_ch_esp build/test_pod_policy_nopq

TESTS += build/test_sensor_solve
TESTS += build/test_ext_heat build/test_heat_off
TESTS += build/test_seq_compile build/test_seq_run build/test_seq_cmd
TESTS += build/test_bp_log build/test_log_level build/test_console_prompt build/test_console_seq_guard build/test_emi_log build/test_bp_strtod build/test_bp_scan build/test_emi_http build/test_emi_sched build/test_recovery build/test_usb_guard build/test_watchdog build/test_fault_inject

# Header edits must rebuild every suite (see HEADERS above).
$(TESTS): $(HEADERS)

run: $(TESTS)
	@./build/test_portable
	@./build/test_sensor_def
	@./build/test_sensor_mgr
	@./build/test_sensor_def_fuzz
	@./build/test_sensor_solve
	@./build/test_seq_compile
	@./build/test_seq_run
	@./build/test_seq_cmd
	@./build/test_gps
	@./build/test_dap
	@./build/test_dap_jtag
	@./build/test_dap_id
	@./build/test_swd_ll
	@./build/test_net_dhcp
	@./build/test_net_route
	@./build/test_usb_dhcpd
	@./build/test_xfer
	@./build/test_target_power
	@./build/test_la_rate
	@./build/test_emi_log
	@./build/test_bp_strtod
	@./build/test_bp_scan
	@./build/test_emi_http
	@./build/test_emi_sched
	@./build/test_recovery
	@./build/test_usb_guard
	@./build/test_watchdog
	@./build/test_fault_inject
	@./build/test_psram_alloc
	@./build/test_cap_crc
	@./build/test_bus_owner
	@./build/test_xspi_guard
	@./build/test_psram_timing
	@./build/test_capture_ramp
	@./build/test_msc_flash
	@./build/test_usb_flash_wait
	@./build/test_ctrl_flash
	@./build/test_picoboot
	@./build/test_usb_hid
	@./build/test_ser_flash
	@./build/test_prog_updi
	@./build/test_prog_pic
	@./build/test_prog_c2
	@./build/test_prog_tpi
	@./build/test_prog_desc
	@./build/test_prog_reply
	@./build/test_prog_pdi
	@./build/test_prog_sbw
	@./build/test_psram_regions
	@./build/test_json
	@./build/test_bp_errors
	@./build/test_supply
	@./build/test_j1
	@./build/test_wiring_doc
	@./build/test_conn_tx
	@./build/test_altcp_bp_proxy
	@./build/test_mdns_nsec
	@./build/test_cloud_rx
	@./build/test_cloud_caps
	@./build/test_cloud_reply_cap > build/test_cloud_reply_cap.log || { cat build/test_cloud_reply_cap.log; exit 1; }
	@tail -n 1 build/test_cloud_reply_cap.log
	@./build/test_cloud_backoff
	@./build/test_boot_log
	@./build/test_loader_update
	@./build/test_cloud_cert_time
	@./build/test_device_identity > build/test_device_identity.log || { cat build/test_device_identity.log; exit 1; }
	@tail -n 1 build/test_device_identity.log
	@./build/test_ws_frame
	@./build/test_uart_status
	@./build/test_dac_loop_params
	@./build/test_dac_rearm
	@./build/test_adc_idle
	@./build/test_idle_sleep
	@./build/test_adc_scale
	@./build/test_esp_pump
	@./build/test_la_pins
	@./build/test_spi_flash
	@./build/test_spi_stream
	@./build/test_i2c_txn
	@./build/test_bp_log
	@./build/test_log_level
	@./build/test_console_prompt
	@./build/test_console_seq_guard
	@./build/test_eth_diag
	@./build/test_wifi_bridge
	@./build/test_power_profile
	@./build/test_boot_policy
	@./build/test_ice40_switch
	@./build/test_boot_guard > build/test_boot_guard.log || { cat build/test_boot_guard.log; exit 1; }
	@tail -n 1 build/test_boot_guard.log
	@./build/test_hw_worker
	@./build/test_seq_clock
	@./build/test_bus_recovery
	@./build/test_can_timing
	@./build/test_can_fault
	@./build/test_flash_layout
	@./build/test_board_variant
	@./build/test_board_caps
	@./build/test_usb_host_desc
	@./build/test_usb_serial_con
	@./build/test_usb_check
	@./build/test_gw_caps
	@./build/test_la_io
	@./build/test_vref
	@./build/test_vref_switch
	@./build/test_dut_supply
	@./build/test_input_alert
	@./build/test_ext_heat
	@./build/test_heat_off
	@./build/test_pull_exp
	@./build/test_pull_exp_state
	@./build/test_module_eeprom
	@./build/test_module_power
	@./build/test_dac_link
	@./build/test_fw_sign
	@./build/test_fw_sign2
	@./build/test_sig_lock
	@./build/test_adc_pool
	@./build/test_cmd_tier
	@./build/test_lan_clients
	@./build/test_lan_tls_resume
	@./build/test_lan_tls_resume_tls12
	@./build/test_cloud_tls_policy
	@./build/test_cloud_tls_policy_tls12
	@./build/test_net_evict
	@./build/test_log_ring
	@./build/test_log_keep
	@./build/test_time_math
	@./build/test_pico_delay
	@./build/test_tls_admit
	@./build/test_lan_tls_load
	@./build/test_tls_rec_stats
	@./build/test_cmd_gate
	@./build/test_req_ids
	@./build/test_pod_policy > build/test_pod_policy.log || { cat build/test_pod_policy.log; exit 1; }
	@tail -n 1 build/test_pod_policy.log
	@./build/test_pod_policy_nopq > build/test_pod_policy_nopq.log || { cat build/test_pod_policy_nopq.log; exit 1; }
	@./build/test_lease_gate
	@./build/test_lease_local
	@./build/test_net_reload
	@./build/test_config_store > build/test_config_store.log || { cat build/test_config_store.log; exit 1; }
	@tail -n 1 build/test_config_store.log
	@./build/test_lan_tls_pem > build/test_lan_tls_pem.log || { cat build/test_lan_tls_pem.log; exit 1; }
	@tail -n 1 build/test_lan_tls_pem.log
	@./build/test_dac_limits > build/test_dac_limits.log || { cat build/test_dac_limits.log; exit 1; }
	@tail -n 1 build/test_dac_limits.log
	@./build/test_dac_quad > build/test_dac_quad.log || { cat build/test_dac_quad.log; exit 1; }
	@tail -n 1 build/test_dac_quad.log
	@./build/test_analog_path > build/test_analog_path.log || { cat build/test_analog_path.log; exit 1; }
	@tail -n 1 build/test_analog_path.log
	@./build/test_adc_cal > build/test_adc_cal.log || { cat build/test_adc_cal.log; exit 1; }
	@tail -n 1 build/test_adc_cal.log
	@./build/test_current_out > build/test_current_out.log || { cat build/test_current_out.log; exit 1; }
	@tail -n 1 build/test_current_out.log
	@./build/test_dac_code16 > build/test_dac_code16.log || { cat build/test_dac_code16.log; exit 1; }
	@tail -n 1 build/test_dac_code16.log
	@./build/test_wave16 > build/test_wave16.log || { cat build/test_wave16.log; exit 1; }
	@tail -n 1 build/test_wave16.log
	@./build/test_esp_wifi_ctrl
	@./build/test_c3_restarts
	@./build/test_vdd_sag
	@./build/test_wifi_scan
	@./build/test_esp_part_table
	@./build/test_ch_transport > build/test_ch_transport.log || { cat build/test_ch_transport.log; exit 1; }
	@tail -n 1 build/test_ch_transport.log
	@./build/test_ch_dap > build/test_ch_dap.log || { cat build/test_ch_dap.log; exit 1; }
	@tail -n 1 build/test_ch_dap.log
	@./build/test_ch_uart > build/test_ch_uart.log || { cat build/test_ch_uart.log; exit 1; }
	@tail -n 1 build/test_ch_uart.log
	@./build/test_ch_pins > build/test_ch_pins.log || { cat build/test_ch_pins.log; exit 1; }
	@tail -n 1 build/test_ch_pins.log
	@./build/test_seq_split > build/test_seq_split.log || { cat build/test_seq_split.log; exit 1; }
	@tail -n 1 build/test_seq_split.log
	@./build/test_ch_dac > build/test_ch_dac.log || { cat build/test_ch_dac.log; exit 1; }
	@tail -n 1 build/test_ch_dac.log
	@./build/test_ch_calibrate > build/test_ch_calibrate.log || { cat build/test_ch_calibrate.log; exit 1; }
	@tail -n 1 build/test_ch_calibrate.log
	@./build/test_ch_calibrate_xip
	@./build/test_ch_capture > build/test_ch_capture.log || { cat build/test_ch_capture.log; exit 1; }
	@tail -n 1 build/test_ch_capture.log
	@./build/test_ch_net > build/test_ch_net.log || { cat build/test_ch_net.log; exit 1; }
	@tail -n 1 build/test_ch_net.log
	@./build/test_ch_status
	@./build/test_ch_esp
	@./build/test_scpi_paced
ifneq ($(HAVE_MBEDTLS),)
	@./build/test_ota
	@./build/test_ota_pq
	@./build/test_blob_store
	@./build/test_sdo_bias
	@./build/test_xip_keep
	@./build/test_c3_image
	@./build/test_cloud_extras > build/test_cloud_extras.log || { cat build/test_cloud_extras.log; exit 1; }
	@tail -n 1 build/test_cloud_extras.log
	./build/test_tls_hybrid
	./build/test_altcp_tls_config
	@./build/test_esp_rom_job > build/test_esp_rom_job.log || { cat build/test_esp_rom_job.log; exit 1; }
	@tail -n 1 build/test_esp_rom_job.log
else
	@echo "SKIP test_ota, test_blob_store, test_cloud_extras and test_esp_rom_job (mbedTLS not found under $(MBEDTLS); run git submodule update --init stm32h563/lib/stm32cube/stm32-mw-mbedtls)"
endif
	@$(MAKE) --no-print-directory docs-check

# Every JSON verb, SCPI command and console command must be in docs/ (check_docs_coverage.py), and
# the console replies host tools parse must not change (check_console_contract.py), only
# board_rev/board_caps read the board revision (check_board_rev_gates.py), every indirect OCTOSPI1
# command goes through xspi_guard (check_xspi_guard.py), the command table's
# hand-kept copies (tier vectors, the API.md index) match k_tiers (check_cmd_table.py), and the
# feature table's outputs must be current and its docs links must name real anchors (gen_features.py),
# no log line prints a secret (check_log_secrets.py: users download the log),
# and no %lld/%llu reaches newlib-nano's printf (check_printf_ll.py: the host tests' libc has it).
PYTHON ?= python3
docs-check:
	@$(PYTHON) ../tools/emi/test_emi_tools.py
	@$(PYTHON) ../tools/fault/test_fault_run.py
	@$(PYTHON) check_docs_coverage.py
	@$(PYTHON) check_console_contract.py
	@$(PYTHON) check_board_rev_gates.py
	@$(PYTHON) check_xspi_guard.py
	@$(PYTHON) check_printf_ll.py
	@$(PYTHON) check_cmd_table.py
	@$(PYTHON) check_log_secrets.py
	@$(PYTHON) ../../tools/gen_features.py --check

clean:
	rm -rf build
