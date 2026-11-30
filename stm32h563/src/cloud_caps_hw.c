/*
 * cloud_caps_hw.c: gathers the pod's capabilities (cloud_caps.h) from the drivers, once, for both
 * the cloud `capabilities` frame and the `status` reply's caps[] (they used to gather them
 * separately and could drift).
 */
#include "cloud_caps.h"
#include "vref_out.h"
#include "board_caps.h"
#include "dut_supply.h"

#include "board_info.h"
#include "board_variant.h"
#include "esp_wifi_ctrl.h"   /* esp_wifi_ctrl_module_present */
#include "boot_guard.h"
#include "bp_features.h"     /* BP_FEATURES_REV */
#include "cal_data.h"        /* ADC_CAL_EXT: the front-SMA cal shipped in capabilities */
#include "adc_cal.h"         /* adc_cal_fit: this pod's front-end offset */
#include "i2c_bus.h"         /* adc_range_get: the ADC input range */
#include "current_out.h"
#include "fault.h"
#include "flash_layout.h"
#include "fpga_config.h"     /* FPGA_DAC_REPLAY_MAX_SAMPLES */
#include "fw_sign.h"
#include "ina238.h"
#include "net_server.h"      /* net_mac_fmt */
#include "nrst_ctrl.h"
#include "pod_policy.h"
#include "signal_engine.h"
#include "usb_cc.h"
#include "version.h"
#if defined(BENCHPOD_WIFI_BRIDGE)
#include "wifi_bridge_net.h" /* a bridge joins Wi-Fi with the pod's own MAC */
#endif

#include <stdio.h>
#include <math.h>            /* lround: integer-scale the cal (nano printf has no %f) */
#include <string.h>

void cloud_caps_collect(cloud_caps_t *c) {
    memset(c, 0, sizeof(*c));
    /* The cached gateware version is current: the hw worker re-reads it after boot bring-up, the
       boot gateware update and every image swap, and re-announces when it is done. Reading it
       over SPI1 here, on the net task, would race the worker, which owns SPI1. The same goes for the
       image bits: signal_engine_fpga_features() returns its cache off the worker. */
    signal_engine_caps_t caps;
    signal_engine_caps(&caps);
    /* A digital-only board has the gateware's DAC/ADC engines but no DAC or ADC behind them
       (board_variant.h): none of the analog features there. */
    const bool analog = board_caps()->analog.present;
    c->firmware_version = FIRMWARE_VERSION;
    c->flash_kb = (unsigned long)(flash_layout_size() / 1024u);
    c->sig_policy = fw_sign_policy_name(fw_sign_policy());
    c->lan_policy = pod_policy_lan_name(pod_policy_lan());
    c->analog = analog;
#if !defined(BENCHPOD_WIFI_BRIDGE)
    c->no_wifi_scan = !esp_wifi_ctrl_module_present();   /* digital v3r3: no ESP32-C3 */
#endif
    c->adc_bits = ADC_BITS;
    c->adc_fullscale_mv = ADC_FULLSCALE_MV;
    c->adc_channels = ADC_CHANNELS;
    /* The affine front-end fit of the front-SMA path the scope capture uses (ADC_CAL_EXT, what
       handle_adc_read applies), so the server scales raw counts to the probe voltage. Shipped as
       integers (a in microvolts, b in nanovolts per count): newlib-nano's printf has no %f, and a
       %g once sent a malformed frame. The server divides back. */
    /* The fit of the range in use (analog module v3r4: adc_range); every range change re-sends
       the capabilities, so the server scales a capture with the range it was taken in. */
    adc_range_t range = analog ? adc_range_get() : ADC_RANGE_NORMAL;
    cal_lin_t ext = adc_cal_range_fit(ADC_CAL_SRC_EXT, range == ADC_RANGE_LOW ? 1 : 0);   /* with this pod's offset and gain (adc_cal.h) */
    c->adc_cal_a_uv = lround((double)ext.a * 1000000.0);
    c->adc_cal_b_nv = lround((double)ext.b * 1000000000.0);
    c->adc_low_range = analog && adc_range_supported();
    c->adc_range = adc_range_name(range);
    c->adc_range_fs_mv = adc_cal_fullscale_mv(ext);
    c->dac_ac = analog && DAC_AC;
    c->dac_replay = analog && DAC_REPLAY;
    c->dac_dc = analog && DAC_DC;
    c->dac_bits = DAC_BITS;
    c->dac_replay_bits = DAC_REPLAY_BITS;
    c->dac_fullscale_mv = DAC_FULLSCALE_MV;
    c->dac_channels = DAC_CHANNELS;
    /* Deep replay (a waveform streamed out of PSRAM, past the 4 KB DAC BRAM) and the depth that
       allows, so the server can offer full-length replay and clamp requests. */
    c->deep_replay = analog && caps.deep_replay;
    c->replay_max_samples = c->deep_replay ? (unsigned long)FPGA_DAC_REPLAY_MAX_SAMPLES
                                           : (unsigned long)SIGNAL_MAX_SAMPLES;
    c->control_loop = analog && caps.control_loop;
    c->loop_sources = analog && caps.loop_sources;
    c->loop_input_map = analog && caps.loop_input_map;
    c->cotrig = analog && caps.cotrig;
    c->generate16 = analog && DAC_AC;
    c->gpio_read = caps.gpio_read;
    c->capture_trigger = caps.capture_trigger;
    c->la_max_rate_hz = signal_engine_la_change_divisor(48e6f) ? 48000000ul : 12000000ul;
    c->spi_master = caps.spi_master;
    c->uart_frame = caps.uart_frame;
    c->sensors_digital = caps.emulation;
    c->features_rev = BP_FEATURES_REV;
    c->api = BP_API;
    c->min_client_api = BP_MIN_CLIENT_API;
    c->gateware_version = signal_engine_fpga_version();
    c->fpga_image = cloud_caps_image_name(c->gateware_version, signal_engine_fpga_features());
    c->nrst_pin = nrst_ctrl_supported();     /* the DUT reset pin (rev3+): hold reset for SPI/SWD */
    c->usb_cc = usb_cc_supported();
    c->pod_current = ina_pod_present();      /* the pod's own current monitor (0x41) */
    c->supply_3v3_1v8 = dut_supply_present();      /* J1 pins 17 and 18 switched (digital v4) */
    c->power_cycle = board_caps()->power_cycle;   /* reboot "hard" (digital v4) */
    c->vref_out = vref_out_present();        /* pin 21 switched + sensed, 5 V I/O (digital v4) */
    /* The 4-20 mA output's range, so the server can turn a waveform in mA into DAC codes with the
       pod's own numbers (current_out.h). */
    c->current_out_min_ua = current_out_min_ua();
    c->current_out_max_ua = current_out_max_ua();
    c->board = BOARD_NAME;
    /* Boot health: last_crash is "none" and safe_reason "" after a clean start, which clears an
       old warning on the server. */
    c->safe_mode = boot_guard_safe_mode();
    c->safe_reason = boot_guard_reason();
    c->reset_cause = fault_last_reset_str();
    c->last_crash = fault_last_crash_str();
    c->boot_id = fault_boot_id();
    c->unclean_resets = fault_unclean_resets();
    c->c3 = esp_wifi_ctrl_module_present();
    {
        const c3_restarts_t *r = esp_wifi_ctrl_restarts();
        c->c3_restarts = r->total;
        c->c3_restart_last = r->total ? c3_restart_cause_name((c3_restart_cause_t)r->last_cause) : NULL;
    }
    net_mac_fmt(c->eth_mac);
    c->has_wifi = cloud_caps_wifi_mac(c->wifi_mac);
}

bool cloud_caps_wifi_mac(char out[18]) {
    out[0] = '\0';
#if defined(BENCHPOD_WIFI_BRIDGE)
    if (wifi_bridge_in_use()) {
        /* The bridge is the pod's Wi-Fi and joins with the pod's Ethernet MAC (wifi-bridge
           README: Wi-Fi STA, MAC = pod MAC). */
        net_mac_fmt(out);
        return true;
    }
#endif
    uint8_t m[6];
    if (esp_wifi_ctrl_mac(m))
        snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
    return esp_wifi_ctrl_module_present();
}
