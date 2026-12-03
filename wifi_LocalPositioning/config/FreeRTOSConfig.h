/*
 * FreeRTOSConfig.h - Pico 2 W (RP2350, Cortex-M33), FreeRTOS SMP on both cores.
 *
 * Same settings as ZumoCAN/config/FreeRTOSConfig.h (RP2040), plus the lines
 * marked "RP2350" that the RP2350_ARM_NTZ port requires.
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <assert.h>
#include <stdint.h>

/* ---- Scheduler ---- */
#define configCPU_CLOCK_HZ                     ( 150000000UL )   /* RP2350: 150 MHz */
#define configTICK_RATE_HZ                     ( (TickType_t)1000 )
#define configNUMBER_OF_CORES                  2   /* SMP: both cores (core affinity needs 2) */
#define configUSE_PREEMPTION                   1
#define configUSE_TIME_SLICING                 1
#define configMAX_PRIORITIES                   8
#define configMINIMAL_STACK_SIZE               256
#define configMAX_TASK_NAME_LEN                16
#define configUSE_16_BIT_TICKS                 0
#define configIDLE_SHOULD_YIELD                1
#define configUSE_CORE_AFFINITY                1
#define configRUN_MULTIPLE_PRIORITIES          1
#define configUSE_PASSIVE_IDLE_HOOK            0
#define configTICK_CORE                        0

/* ---- RP2350 (Cortex-M33) port ---- */
#define configENABLE_FPU                       1   /* RP2350: hardware float unit (the DSP uses floats) */
#define configENABLE_MPU                       0   /* RP2350 */
#define configENABLE_TRUSTZONE                 0   /* RP2350 */
#define configRUN_FREERTOS_SECURE_ONLY         1   /* RP2350 */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY   16  /* RP2350: ISRs at a lower urgency may call ...FromISR() */

/* ---- Memory ---- */
#define configSUPPORT_STATIC_ALLOCATION        0
#define configSUPPORT_DYNAMIC_ALLOCATION       1
#define configTOTAL_HEAP_SIZE                  (128 * 1024)
#define configAPPLICATION_ALLOCATED_HEAP       0

/* ---- Synchronisation ---- */
#define configUSE_MUTEXES                      1
#define configUSE_RECURSIVE_MUTEXES            1
#define configUSE_COUNTING_SEMAPHORES          1
#define configUSE_QUEUE_SETS                   1
#define configQUEUE_REGISTRY_SIZE              8

/* ---- Software timers (lwIP uses them) ---- */
#define configUSE_TIMERS                       1
#define configTIMER_TASK_PRIORITY              (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH               10
#define configTIMER_TASK_STACK_DEPTH           1024

/* ---- Hooks and debugging ---- */
#define configUSE_IDLE_HOOK                    0
#define configUSE_TICK_HOOK                    0
#define configCHECK_FOR_STACK_OVERFLOW         2
#define configUSE_MALLOC_FAILED_HOOK           1
#define configUSE_TRACE_FACILITY               1
#define configGENERATE_RUN_TIME_STATS          0
#define configUSE_STATS_FORMATTING_FUNCTIONS   0

/* ---- Pico SDK interop: SDK mutexes/sleeps become FreeRTOS-aware ---- */
#define configSUPPORT_PICO_SYNC_INTEROP        1
#define configSUPPORT_PICO_TIME_INTEROP        1

#define configASSERT(x)                        assert(x)

/* ---- Optional API functions ---- */
#define INCLUDE_vTaskPrioritySet               1
#define INCLUDE_uxTaskPriorityGet              1
#define INCLUDE_vTaskDelete                    1
#define INCLUDE_vTaskSuspend                   1
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_vTaskDelayUntil                1
#define INCLUDE_xTaskAbortDelay                1
#define INCLUDE_xTaskGetCurrentTaskHandle      1
#define INCLUDE_xTaskGetSchedulerState         1
#define INCLUDE_xTaskGetIdleTaskHandle         1
#define INCLUDE_xTaskGetHandle                 1
#define INCLUDE_xTaskResumeFromISR             1
#define INCLUDE_eTaskGetState                  1
#define INCLUDE_xTimerPendFunctionCall         1
#define INCLUDE_xSemaphoreGetMutexHolder       1   /* needed by the SDK's FreeRTOS Wi-Fi context */
#define INCLUDE_xQueueGetMutexHolder           1

#endif /* FREERTOS_CONFIG_H */
