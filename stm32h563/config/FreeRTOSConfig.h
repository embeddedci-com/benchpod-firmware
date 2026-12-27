/*
 * FreeRTOSConfig.h — STM32H563 (Cortex-M33, no TrustZone) bench-pod port
 *
 * Uses the GCC ARM_CM33_NTZ/non_secure port.  TrustZone is disabled (TZEN=0,
 * single non-secure image), so configENABLE_TRUSTZONE = 0.  HAL keeps its own
 * timebase on TIM6 (see stm32h5xx_hal_timebase_tim.c); FreeRTOS owns SysTick,
 * PendSV and SVC.
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* Cortex-M33 port options (required by portmacrocommon.h). */
#define configENABLE_FPU                        1
#define configENABLE_MPU                        0
#define configENABLE_TRUSTZONE                  0
#define configRUN_FREERTOS_SECURE_ONLY          1

/* Scheduler / kernel. */
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE                 0
/* The core clock in MHz: 250, or 240 in an EMI test build made with EMI_SYSCLK=240 (Makefile),
   which moves the core clock's emissions to tell them apart from other 250 MHz sources. */
#ifndef BENCHPOD_SYSCLK_MHZ
#define BENCHPOD_SYSCLK_MHZ                     250
#endif
#define configCPU_CLOCK_HZ                      (BENCHPOD_SYSCLK_MHZ * 1000000UL)
#define configTICK_RATE_HZ                      (1000U)
#define configMAX_PRIORITIES                    (7)
#define configMINIMAL_STACK_SIZE                (128U)        /* words */
/* heap_4 backs FreeRTOS objects, the dynamically-allocated task stacks, AND the
   mbedTLS heap (mbedtls_calloc -> pvPortMalloc, see mbedtls_port.c).  A TLS 1.2
   handshake peaks at tens of KB (record buffers + RSA/ECDHE working memory), so
   size generously — the STM32H563 has 640 KB SRAM. */
/* 8 KB went to static buffers for the batched SWD path (dap.c / swd_ll.c), 4 KB to the
   CAN FD buffers and RAM headroom (the EMI_TEST=1 build no longer fit).  The heap's low-water mark
   on a busy pod was ~159 KB free of 256 KB, and 138.8 KB free of 248 KB after a full SDK e2e run
   with the cloud connected (2026-11-12, status heap_min). 243 KB: 1 KB to the pod lease
   (lease_local.c) and RAM headroom (the EMI_TEST=1 build was at 100.00% of RAM). */
/* BENCHPOD_HEAP_KB: a dev build that needs RAM elsewhere (XIP_RAM=1 runs W25Q code from RAM) takes
   it from here. Releases keep the default. */
#ifndef BENCHPOD_HEAP_KB
#define BENCHPOD_HEAP_KB 282U
#endif
#define configTOTAL_HEAP_SIZE                   (BENCHPOD_HEAP_KB * 1024U) /* heap_4 bytes; +16 KB from lwIP MEM_SIZE (4.0.1), +16 KB from the lwIP heap (4.0.10), +7 KB from shared scratch buffers (4.0.10) */
#define configMAX_TASK_NAME_LEN                 (16)
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
/* Index 0 for USB TX space, 1 for net wake, 2 for I2C completion. */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   3
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_NEWLIB_REENTRANT              0

/* Memory allocation. */
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configAPPLICATION_ALLOCATED_HEAP        0

/* Hooks. */
#define configUSE_IDLE_HOOK                     1   /* idle_sleep.c: WFI while the pod does nothing */
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/* Run-time stats / trace. */
#define configGENERATE_RUN_TIME_STATS           0
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    0

/* Software timers: none (lwIP runs NO_SYS on the net task, TinyUSB defers through its queue). */
#define configUSE_TIMERS                        0   /* nothing uses software timers: no timer task */
#define configTIMER_TASK_PRIORITY               (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            (256)

/* Optional API functions. */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xResumeFromISR                  1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          0
#define INCLUDE_xTaskAbortDelay                 1
#define INCLUDE_xQueueGetMutexHolder            1

/* Cortex-M interrupt priority configuration.  STM32 uses 4 priority bits. */
#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   5
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* Assert. */
extern void vAssertCalled(const char *file, int line);
#define configASSERT(x) if ((x) == 0) vAssertCalled(__FILE__, __LINE__)

#endif /* FREERTOS_CONFIG_H */
