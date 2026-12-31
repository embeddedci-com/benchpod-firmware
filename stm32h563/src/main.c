/*
 * main.c — bench-pod STM32H563 firmware, Phase 1 boot skeleton.
 *
 * Brings up the clock tree (HSI -> PLL1 -> 250 MHz), the USART2 console, and
 * FreeRTOS, then runs a banner task.  Later phases add the iCE40 signal engine,
 * I2C devices, USB-CDC console, LwIP Ethernet server and XSPI PSRAM.
 *
 * Clock: 25 MHz HSE crystal (PH0/PH1) -> PLL1 -> 250 MHz SYSCLK.  USB (48 MHz
 * via HSI48+CRS) and RMII (50 MHz from the PHY) are brought up in later phases.
 */
#include "stm32h5xx_hal.h"
#include "sys_health.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board_pins.h"
#include "pico_compat.h"
#include "signal_engine.h"
#include "i2c_bus.h"
#include "input_alert.h"
#include "ext_heat.h"
#include "ina238.h"
#include "board_variant.h"
#include "module_link.h"
#include "tca9554.h"
#include "target_power.h"
#include "mcu_adc.h"
#include "board_rev.h"
#include "board_caps.h"
#include "qspi_cs.h"
#include "vref_out.h"
#include "dut_supply.h"
#include "la_pull.h"
#include "la_pull_auto.h"
#include "cal_data.h"
#include "usb_cc.h"
#include "nrst_ctrl.h"
#include "can_bus.h"
#include "console_io.h"
#include "console.h"
#include "usb_device.h"
#include "net_server.h"
#include "device_identity.h"
#include "psram.h"
#include "dfu_boot.h"
#include "fault.h"
#include "die_health.h"
#include "esp_wifi_ctrl.h"
#include "efuse_flt.h"
#include "watchdog.h"
#include "boot_guard.h"
#include "fw_boot.h"
#include "cloud_client.h"
#include "hw_worker.h"
#include "ice40_flash.h"
#include "version.h"
#include "mpu_layout.h"
#include "dac_limits.h"
#include "dac_quad.h"
#include "pod_policy.h"
#include "cloud_extras.h"
#include "wiring_store.h"
#include "j1_profile.h"
#include "adc_cal.h"
#include "blob_store.h"
#include "c3_image.h"
#include "w25q.h"
#include "bp_log.h"
#include "fault_inject.h"
#include "mbedtls_port.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart2;

/* Set when the crystal did not start and the clock runs from the internal HSI instead. */
static bool s_clock_on_hsi;

static void SystemClock_Config(void);
static void icache_init(void);
static void MX_USART2_UART_Init(void);
void Error_Handler(void);

/* (printf retarget _write lives in console_io.c and fans out to USART2 + USB.) */

/* --- console task: line editor + periodic module polls ------------------- */
static void console_task(void *arg)
{
    (void)arg;
    console_init();
    for (;;) {
        watchdog_heartbeat(WD_TASK_CONSOLE, "console");
        /* Line editing only — complete lines are executed on the hw worker task,
           which also runs signal_engine_poll() / target_power_poll(). */
        console_poll();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* --- net task: LwIP (NO_SYS=1) bring-up + poll loop ---------------------- */
static TaskHandle_t s_net_task;

/* Called from task context after publishing an RX frame or reply. The
   notification survives a race with the final poll before sleeping. */
void net_wake(void)
{
    if (s_net_task && s_net_task != xTaskGetCurrentTaskHandle())
        xTaskNotifyGiveIndexed(s_net_task, 1);
}

static void net_task(void *arg)
{
    (void)arg;
    const bool skip = boot_guard_skip_net();
    if (skip) {
        log_printf("[boot] safe mode: networking off\n");
    } else {
        /* Stage first: anything below that crashes or hangs counts as the network's. */
        boot_guard_stage(BOOT_STAGE_NET_INIT);
        boot_guard_sub_start(BOOT_SUB_NET);
        fi_boot_point(FI_BOOT_NET);   /* fault injection builds only (fault_inject.h), as every fi_ call */
        net_init();
        boot_guard_sub_done(BOOT_SUB_NET);
    }
    bool healthy = false;
    for (;;) {
        watchdog_heartbeat(WD_TASK_NET, "net");
        fi_net_poll();
        if (!skip) net_poll();
        watchdog_service();   /* refresh IWDG only if ALL tasks are alive */
        /* Fifteen seconds up with every task cycling: this boot is good, so a later reset does
           not count toward safe mode. */
        if (!healthy && boot_hw_ready() && HAL_GetTick() > 15000u) {
            boot_guard_healthy();
            fw_boot_healthy();   /* a new firmware on trial is confirmed (fw_boot.h) */
            healthy = true;
        }
        (void)ulTaskNotifyTakeIndexed(1, pdTRUE, 1);   /* poll timers and other interfaces too */
    }
}

int main(void)
{
    /* Must run before any clock/peripheral setup: if a prior `dfu` command armed
       the reboot flag, this jumps to the ROM USB DFU bootloader and never
       returns.  See dfu_boot.c. */
    dfu_boot_check();
    sys_health_msp_paint();   /* the main stack's watermark (diag msp_min) */

    HAL_Init();
    SystemClock_Config();
    icache_init();
    /* Latch the reset cause + any surviving crash record before anything can
       overwrite the .noinit slot, and clear the RCC flags. */
    fault_boot_init();
    MX_USART2_UART_Init();
    pico_compat_init();
    console_io_init();

    log_printf("\r\n\n");
    log_printf("========================================\n");
    log_printf(" bench-pod-firmware v%s\n", FIRMWARE_VERSION);
    log_printf(" STM32H563ZIT6  |  console: USB-CDC + USART2 PD5/PD6 @ %lu\n",
           (unsigned long)CONSOLE_UART_BAUD);
    log_printf(" sysclk=%lu Hz  FreeRTOS=%s\n",
           (unsigned long)HAL_RCC_GetSysClockFreq(), tskKERNEL_VERSION_NUMBER);
    log_printf(" reset: %s   last crash: %s\n",
           fault_last_reset_str(), fault_last_crash_str());
    log_printf("========================================\n");
    if (s_clock_on_hsi)
        LOG_W("[boot] WARNING: the 25 MHz crystal did not start; running from the internal HSI\n");

    /* Count this boot (safe mode after repeated failures) and arm the watchdog: from here a
       hang resets the chip instead of leaving it dark.  A power-on, the reset button or a new
       firmware's first boot starts the failed-boot count over. */
    {
        const char *why = fault_last_reset_str();
        const bool fresh = fault_power_lost() || strcmp(why, "pin") == 0;
        /* "unknown" (no reset flag) is the ROM bootloader starting the app after a USB install: a
           crash or a hang always leaves a flag. Reinstalling must get a pod out of safe mode. */
        const bool installed = strcmp(why, "unknown") == 0 || fw_boot_first_trial_boot();
        fi_boot(fault_power_lost());
        boot_guard_begin(fresh || installed, fw_boot_build_id());
        if (boot_guard_safe_mode()) fi_boot_faults_done();
        esp_wifi_ctrl_restarts_boot(fresh);   /* C3 restart counts: kept through soft resets */
    }
    boot_guard_stage(BOOT_STAGE_EARLY_HW);
    {   /* What the 3.3 V rail did before this reset (vdd_sag.h), then watch it from here on. */
        const vdd_sag_t *p = die_health_sag_prev();
        if (die_health_brownout() || p->sags)
            LOG_W("[power] before this reset (%s): %lu 3.3 V sag(s), lowest reading %u mV (0: none)%s\n",
                  fault_last_reset_str(), (unsigned long)p->sags, p->min_mv,
                  p->low ? ", the rail was low at the end" : "");
        die_health_start();
    }

    /* Bring up the hardware subsystems.  Only what must happen at once runs here: the power
       bus and the target rails (a stray DUT rail is dangerous).  The iCE40, PSRAM and their
       self-test run later on the hw worker task (boot_deferred_hw_init), AFTER USB and the
       scheduler are up, so nothing they do can keep the USB console from appearing. */

    /* Identify the PCB revision FIRST: it decides the TPS2116 LA-bank mux
       polarity (inverted between v2 and v3), whether the dedicated NRST pin
       exists, and whether the USB-C CC taps exist.  Everything below that
       touches those must already know the answer.  Cheap — one GPIO test and a
       few ADC conversions on the MCU's own ADC1. */
    (void)mcu_adc_init();   /* MCU ADC1: revision strap + USB-C CC sense */
    board_rev_init();       /* latches the revision and its board_caps() from the straps */
    qspi_cs_init();         /* quad bus chip-selects: PE3/PE4, or PB6/PC11 on digital v4 */
    fw_boot_init();         /* the loader's boot log: a trial image in safe mode rolls back */
    cal_data_use(board_caps()->cal_set);   /* DAC/ADC fits for this revision (cal_data.h) */
    nrst_ctrl_init();       /* DUT reset released (no-op on v2)       */
    usb_cc_init();          /* CC1/CC2 analog pins   (no-op on v2)          */
    vref_out_init();        /* J1 pin 21 off on v4r1, bank on v4 */
    dut_supply_init();       /* J1 pins 17 (3.3 V) and 18 (1.8 V) off until requested */
    /* Bring the I2C bus + expander outputs up FIRST, before the slower SPI/XSPI
       init, so every TCA9554 output is driven to its safe (OFF) state as early as
       possible.  Both expanders power up with pins high-Z and output latch 0xFF,
       so until firmware drives them a DUT rail (eFuse EN) or a cal relay
       (U58→U53→K1..K4) can float active.  target_power_init() goes FIRST — a
       stray DUT power rail is the worst of the two — then the analog relays.
       (The complete fix for the pre-firmware window is a hardware pulldown on
       each EN / U53 IN net.) */
    i2c_bus_init();         /* I2C1 power/IO bus  */
    target_power_init();    /* eFuse EN driven OFF ASAP (glitch-sensitive) */
    la_pull_init();         /* the LA pull backend; digital v4: expanders out of reset once pin 21 is up */
    la_pull_auto_init();    /* digital v4, 5 V mode: pull up the lines the pod drives */
    efuse_flt_init();       /* FLT: a real fault, or reverse-current blocking */
    (void)ina_pod_present(); /* pod current monitor fitted? (cached for status/caps) */
    ext_heat_init();        /* first v3 boards: 5v + external heat limit (ext_heat.h) */
    input_alert_init();     /* digital v4: U35's input undervoltage alert on PE10 (input_alert.h) */
    module_link_init();     /* digital v3r3: the analog module's link, I2C2 and its EEPROM */
    board_variant_init();   /* analog board, analog module or digital-only (board_variant.h) */
    /* Analog v3r2 and the analog module: a DAC8554 channel per output instead of the U55 muxes
       (dac_quad.h).  The module runs on the v3r2 calibration set until it carries its own. */
    dac_quad_set_present(dac_quad_for_board(board_caps()->dac_quad, board_caps()->analog.present,
                                            board_caps()->analog.module));
    if (board_caps()->analog.module) cal_data_use(BOARD_CAL_V3R2);
    if (board_caps()->analog.present) {
        analog_switch_init(); /* U55 DAC mux + U58 cal switching, all off */
        ana_5v5_report("boot");   /* analog module v4: the +5V5_ANA power-good (U58 P6) */
    }
    dac_limits_load();      /* DAC output limits: enforced from the first command (dac_limits.h) */
    if (board_caps()->analog.module)
        adc_cal_hw_use_module();   /* the calibration also lives in the module's EEPROM */
    adc_cal_load();         /* per-pod ADC calibration, on top of cal_data.h (adc_cal.h) */
    pod_policy_load();      /* signature + LAN policy, before OTA or the LAN listener (pod_policy.h) */
    can_bus_init();         /* FDCAN1 term GPIO safe (core stays down until can_start) */
    boot_guard_stage(BOOT_STAGE_IDENTITY);
    device_identity_init(); /* Ed25519 identity (internal flash + RNG) */
    boot_guard_stage(BOOT_STAGE_USB);
    MX_USB_DEVICE_Init();   /* USB-CDC virtual COM port */

    mbedtls_crypto_init();  /* before any task: the hw worker parses the company CA early (mbedtls_port.h) */

    /* The net task runs the lwIP poll loop AND the mbedTLS handshakes (the outbound WSS cloud
       client and the LAN TLS server). It has 10 KB (16 KB up to 4.0.9): `status` stacks.net has
       read about 12 KB free of 16 KB at worst with TLS 1.3, the PKA and the cloud tunnel, 4.4 KB
       used. Adding up the largest -fstack-usage frames on its paths (cloud_client_tunnel_out 2.4 KB
       over a TLS write, a TLS 1.3 PSK ticket parse, mDNS probe tie-breaking) gives 5 to 6 KB, so
       10 KB leaves about 4 KB over that. The console task gets 4 KB. */
    if (xTaskCreate(console_task, "console", 1024, NULL,
                    tskIDLE_PRIORITY + 1, NULL) != pdPASS ||
        /* The same priority as the hw worker (hw_worker.c), time-sliced on the 1 ms tick: a TLS
           handshake costs the net task about 150 ms of CPU (software ECDHE and ECDSA sign; the PKA
           only verifies), and one priority higher it stalled the hw worker for all of it: a sensor's
           data-ready pulses stretched to 128 ms, a UPDI reply was given up as late. Shared, the
           hw worker keeps running every other tick and the network waits at most one tick. */
        xTaskCreate(net_task, "net", 2560, NULL,
                    tskIDLE_PRIORITY + 1, &s_net_task) != pdPASS) {
        LOG_E("[fatal] task create failed\n");
        fault_sw_panic(FAULT_SW_TASKCREATE, "main");
    }

    /* The hw worker owns all instrument hardware + command execution; the console
       and net tasks feed it work and drain its replies.  Create it after the
       subsystems it drives are initialised. */
    if (!hw_worker_init()) fault_sw_panic(FAULT_SW_TASKCREATE, "hw");

    /* Arm the IWDG last, just before handing control to the scheduler: if the
       scheduler never starts (out of heap) the watchdog still resets the pod.
       The net task refreshes it once both tasks are cycling. */
    watchdog_init();
    boot_guard_stage(BOOT_STAGE_SCHEDULER);

    vTaskStartScheduler();

    /* Only reached if the scheduler could not start (out of heap). */
    Error_Handler();
    return 0;
}

/* --- deferred hardware bring-up (hw worker task, after USB is up) ------------ */
void boot_deferred_hw_init(void)
{
    if (boot_guard_skip_hw()) {
        log_printf("[boot] safe mode: iCE40/PSRAM bring-up skipped\n");
        cloud_extras_mark_ready();   /* no W25Q this boot: connect without a company CA or proxy */
        return;
    }
    boot_guard_stage(BOOT_STAGE_HW_INIT);
    boot_guard_sub_start(BOOT_SUB_HW);
    fi_boot_point(FI_BOOT_HW);
    fi_worker_poll();       /* an iCE40 that stays stuck through a reset is stuck from here on */
    signal_engine_init();   /* SPI1 to the iCE40 */
    /* signal_engine_init pinged it for a while, so a valid bitstream has loaded by now.  An iCE40
       that did not configure (blank or partial config flash) keeps hunting the flash, driving the
       lines psram_init() is about to drive: hold it in reset; the recovery below reflashes it. */
    if (!ice40_is_configured()) ice40_hold_off_bus();
    /* An output stage on the DAC (dac_limits.h) sits at full output while its input is near 0 V,
       which is where reset left it.  Park it as soon as the iCE40 can drive the DAC (SPI1 only,
       no PSRAM), not after the PSRAM self-test, which takes seconds.  On analog v3r2 every
       voltage output gets parked: the DAC8554 powers up at code 0, -12 V on the +-12 V output. */
    else {
        dac_quad_boot();
        if (dac_limits_get()->enabled) (void)dac_limits_park_now();
    }
    /* Bring up the OCTOSPI/XSPI unconditionally: the same bus hosts the PSRAM AND
       the iCE40 config flash, and the config flash must be reachable (flash-ice40)
       even when the FPGA is unconfigured. */
    watchdog_progress("boot");
    (void)psram_init();
    psram_bus_handover();
    /* What the W25Q blob slots hold (blob_store.h): read once, while nothing else uses the bus. */
    (void)blob_store_init();
    watchdog_progress("boot");
    fw_boot_xip_sync(false); /* a rollback gets its own W25Q code images back (xip_keep.h) */
    w25q_open(); c3_image_load(); w25q_close();   /* which image the ESP32-C3 runs (c3_image.h) */
    watchdog_progress("boot");
    ice40_ident_load();     /* which image the iCE40's config flash holds (boot_policy.h) */
    cloud_extras_load();    /* company CA + proxy for the cloud link (cloud_extras.h) */
    wiring_store_load();    /* the wiring profiles stored on the pod (wiring_store.h) */
    /* Layered PSRAM datapath self-test; loads the embedded gateware when the iCE40 never
       configured (a new board) or cannot write the PSRAM. */
    watchdog_progress("boot");
    psram_boot_selftest_with_recovery();
    watchdog_progress("boot");
    i2c_bus_status();       /* scan + name known devices */
    /* Park again: the self-test recovery or the gateware update may have reconfigured the
       iCE40 (or it was not configured above), which resets the DAC to 0 V. */
    dac_quad_boot();
    if (dac_limits_get()->enabled) (void)dac_limits_park_now();
    boot_guard_sub_done(BOOT_SUB_HW);
    j1_profile_boot();
    boot_guard_set_hw_ready();
    boot_guard_stage(BOOT_STAGE_RUNNING);
    cloud_client_request_caps_resend();   /* a cloud session may have announced before this */
}

/* --- clock tree: 25 MHz crystal (or HSI 64 MHz) -> PLL1 -> 250 MHz SYSCLK --- */
/* BENCHPOD_SYSCLK_MHZ (FreeRTOSConfig.h) sets PLLN for a VCO of twice the core clock from either
   PLL input (5 MHz from the crystal, 4 MHz from the HSI). */
_Static_assert((BENCHPOD_SYSCLK_MHZ * 2) % 5 == 0 && (BENCHPOD_SYSCLK_MHZ * 2) % 4 == 0,
               "BENCHPOD_SYSCLK_MHZ must give a whole PLLN from 5 and 4 MHz");
_Static_assert(BENCHPOD_SYSCLK_MHZ > 200 && BENCHPOD_SYSCLK_MHZ <= 250,
               "VOS0 and the flash latency below are set for 200-250 MHz");

bool clock_on_hsi(void) { return s_clock_on_hsi; }

/* The MPU regions (mpu_layout.h says which and why). Runs once, with the MPU off. */
extern uint8_t _edata[], _estack[];
uint8_t *libc_heap_limit(void);   /* libc_heap.c: the stack guard sits at the heap's end */

static void mpu_init(void)
{
    MPU_Attributes_InitTypeDef attr = {0};
    MPU_Region_InitTypeDef region = {0};

    HAL_MPU_Disable();
    attr.Number = MPU_ATTRIBUTES_NUMBER0;
    attr.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);
    HAL_MPU_ConfigMemoryAttributes(&attr);
    attr.Number = MPU_ATTRIBUTES_NUMBER1;
    attr.Attributes = MPU_DEVICE_nGnRE;
    HAL_MPU_ConfigMemoryAttributes(&attr);

    /* 0: flash that is written at run time, never cached by the ICACHE. */
    region.Enable = MPU_REGION_ENABLE;
    region.Number = MPU_REGION_NUMBER0;
    region.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
    region.BaseAddress = 0x080E0000UL;
    region.LimitAddress = 0x08FFFFFFUL;
    region.AccessPermission = MPU_REGION_ALL_RW;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
    region.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    HAL_MPU_ConfigRegion(&region);

    /* 1 and 4: SRAM that holds no code, execute-never. .data (with .RamFunc) is below it, and the
       adc_pool (where the W25Q images run) is above _estack. The guard (region 3) cuts a 32-byte
       hole in it: ARMv8-M regions must not overlap, so it is two regions around the guard. */
    uintptr_t guard = (uintptr_t)libc_heap_limit();   /* 32-byte aligned: see mpu_layout.h */
    region.Number = MPU_REGION_NUMBER1;
    region.BaseAddress = ((uintptr_t)_edata + 31u) & ~(uintptr_t)31u;
    region.LimitAddress = guard - 1u;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    HAL_MPU_ConfigRegion(&region);
    region.Number = MPU_REGION_NUMBER4;
    region.BaseAddress = guard + MPU_STACK_GUARD_BYTES;
    region.LimitAddress = (uintptr_t)_estack - 1u;
    HAL_MPU_ConfigRegion(&region);

    /* 2: peripherals, execute-never (the default map says so too). */
    region.Number = MPU_REGION_NUMBER2;
    region.AttributesIndex = MPU_ATTRIBUTES_NUMBER1;
    region.BaseAddress = 0x40000000UL;
    region.LimitAddress = 0x5FFFFFFFUL;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    HAL_MPU_ConfigRegion(&region);

    /* 3: the stack guard, read-only: the first push past the main stack's 4 KB faults. newlib's
       heap stops below it (libc_heap.c), so only a stack overflow ever writes here. */
    region.Number = MPU_REGION_NUMBER3;
    region.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
    region.BaseAddress = guard;
    region.LimitAddress = guard + MPU_STACK_GUARD_BYTES - 1u;
    region.AccessPermission = MPU_REGION_PRIV_RO;
    HAL_MPU_ConfigRegion(&region);

    /* A fault in these regions is a MemManage fault with its address (fault.c reports it), not
       an escalated HardFault. */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk;
    /* MSPLIM (startup_stm32h563zitx.s) turns a main stack overflow into a UsageFault with
       CFSR.STKOF (bit 20): enabled here so fault.c records it as "UsageFault ... cfsr=0x00100000"
       and not as an escalated HardFault. */
    SCB->SHCSR |= SCB_SHCSR_USGFAULTENA_Msk;
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* Instruction cache, code region only.
 *
 * The H5 ICACHE caches every C-bus read of the flash, data included, not just instruction
 * fetches. Two areas must therefore never be cached:
 *  - flash this firmware erases and programs: the persistence records in the top 128 KB of
 *    the chip (flash_layout.h) and, on a 2 MB part, bank 2. A cached line would keep returning
 *    the old bytes after a write;
 *  - the system/OTP/UID area at 0x08FFF000 (see board_uid.h).
 * The MPU marks everything from the end of the code budget (0x080E0000, the linker script's
 * FLASH limit) to the end of that area as Normal non-cacheable, so the ICACHE bypasses it.
 * The in-place OTA commit rewrites the code region itself, so it turns the ICACHE off before
 * its first erase (ota_commit.c); the chip resets right after.
 * Measured on a v3r2 pod (2026-11-05): crypto and control code about 2-3x faster, a 1M-sample
 * LAN ADC read-back 5.6 s -> 3.8 s. */
static void icache_init(void)
{
    mpu_init();

    /* The reset-time invalidation runs on its own; the cache bypasses itself until it ends. Wait
       for it anyway, so the cache is in a known state before it is configured. */
    (void)HAL_ICACHE_WaitForInvalidateComplete();
    (void)HAL_ICACHE_ConfigAssociativityMode(ICACHE_2WAYS);
    (void)HAL_ICACHE_Enable();
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    /* VOS0 is required for SYSCLK > 200 MHz.  Bounded: an endless spin here would hang the
       pod before anything could report it. */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    for (uint32_t spin = 0; !__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY) && spin < 10000000u; spin++) { }

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;                   /* 25 MHz crystal on PH0/PH1 */
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
    osc.PLL.PLLM = 5;                           /* 25/5 = 5 MHz PLL input */
    osc.PLL.PLLN = BENCHPOD_SYSCLK_MHZ * 2 / 5; /* 5 * 100 = 500 MHz VCO (EMI_SYSCLK=240: 96, 480) */
    osc.PLL.PLLP = 2;                           /* 500/2 = 250 MHz */
    osc.PLL.PLLQ = 2;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;       /* 4..8 MHz input */
    osc.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE; /* 192..836 MHz VCO */
    osc.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        /* The crystal did not start.  Nothing needs it (USB runs from HSI48, Ethernet from
           the PHY's clock), so fall back to the internal 64 MHz HSI with the SAME PLL outputs
           rather than Error_Handler(): that reset would repeat on every boot and the pod would
           never show up, not even to say what is wrong. */
        s_clock_on_hsi = true;
        RCC_OscInitTypeDef hsi = {0};
        hsi.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI;
        hsi.HSEState = RCC_HSE_OFF;
        hsi.HSIState = RCC_HSI_ON;
        hsi.HSIDiv = RCC_HSI_DIV1;                   /* 64 MHz */
        hsi.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        hsi.PLL.PLLState = RCC_PLL_ON;
        hsi.PLL.PLLSource = RCC_PLL1_SOURCE_HSI;
        hsi.PLL.PLLM = 16;                           /* 64/16 = 4 MHz PLL input */
        hsi.PLL.PLLN = BENCHPOD_SYSCLK_MHZ * 2 / 4;  /* 4 * 125 = 500 MHz VCO */
        hsi.PLL.PLLP = 2;                            /* 250 MHz, as with the crystal */
        hsi.PLL.PLLQ = 2;
        hsi.PLL.PLLR = 2;
        hsi.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;        /* 4..8 MHz input */
        hsi.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
        hsi.PLL.PLLFRACN = 0;
        if (HAL_RCC_OscConfig(&hsi) != HAL_OK) {
            Error_Handler();
        }
    }

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;        /* HCLK = 250 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    clk.APB3CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }

    /* I2C1, I2C2 and the MCU's ADC run from the HSI and are set up for 64 MHz. Every reset
       leaves it divided by 2 (the ROM's DFU loader by 1), so without this the I2C buses run
       at 50 kHz after a normal boot and at 100 kHz only after a DFU flash. Done here, with
       SYSCLK on the PLL. A no-op when the PLL runs from the HSI: that path set it already. */
    if (__HAL_RCC_GET_HSI_DIVIDER() != RCC_HSI_DIV1) {
        __HAL_RCC_HSI_DIVIDER_CONFIG(RCC_HSI_DIV1);
        for (uint32_t spin = 0; !__HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIVF) && spin < 1000000u; spin++) { }
    }
}

/* --- USART2 console ------------------------------------------------------ */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = CONSOLE_UART;
    huart2.Init.BaudRate = CONSOLE_UART_BAUD;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};
    if (huart->Instance == CONSOLE_UART) {
        CONSOLE_UART_GPIO_CLK_EN();
        CONSOLE_UART_CLK_ENABLE();
        gpio.Pin = CONSOLE_UART_TX_PIN | CONSOLE_UART_RX_PIN;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        gpio.Alternate = CONSOLE_UART_GPIO_AF;
        HAL_GPIO_Init(CONSOLE_UART_GPIO_PORT, &gpio);
    }
}

void Error_Handler(void)
{
    /* Record the reason and reset instead of spinning forever with IRQs off. HAL
       and SystemClock_Config call this on init failure — often before the IWDG is
       armed — so a bare while(1) here is a silent, unrecoverable hang. fault_sw_panic
       only writes the .noinit crash record and issues NVIC_SystemReset (no clock or
       peripheral dependency), so it is safe even this early; the next boot reports
       "last crash: error-handler". */
    fault_sw_panic(FAULT_SW_ERRHANDLER, "error-handler");
}

/* --- FreeRTOS hooks ------------------------------------------------------ */
/* These used to end in Error_Handler()'s while(1); now they record the reason in
   the crash log and reset, so the pod recovers and the next boot reports why. */
/* An allocation failed.  At boot that is fatal (the system cannot come up without it).  After
   boot, every caller handles NULL (a TLS handshake fails and backs off, power_profile refuses
   with "not enough memory"), so rebooting the pod for it turned a recoverable refusal into an
   outage.  Count it instead: the worker logs new failures and `status` reports malloc_failures.
   (This runs inside pvPortMalloc with the scheduler suspended: no printf here.) */
volatile uint32_t g_malloc_failures;

void vApplicationMallocFailedHook(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        printf("[fatal] malloc failed at boot\r\n");
        fault_sw_panic(FAULT_SW_MALLOC, "heap");
    }
    g_malloc_failures++;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    printf("[fatal] stack overflow in task %s\r\n", name ? name : "?");
    fault_sw_panic(FAULT_SW_STACKOVF, name);
}

void vAssertCalled(const char *file, int line)
{
    printf("[assert] %s:%d\r\n", file ? file : "?", line);
    fault_sw_panic(FAULT_SW_ASSERT, file);
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    printf("[hal-assert] %s:%lu\r\n", (char *)file, (unsigned long)line);
    Error_Handler();
}
#endif
