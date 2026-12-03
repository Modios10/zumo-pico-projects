/*
 * freertos_hooks.c - FreeRTOS hook functions required by config/FreeRTOSConfig.h
 * (same as ZumoCAN, without the motor stop: the Pico 2 W has no motors).
 *
 *   configCHECK_FOR_STACK_OVERFLOW = 2 -> vApplicationStackOverflowHook()
 *   configUSE_MALLOC_FAILED_HOOK   = 1 -> vApplicationMallocFailedHook()
 *
 * Both are fatal errors: halt here so the log shows what happened.
 */
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    printf("FATAL: stack overflow in task '%s'\n", pcTaskName);
    taskDISABLE_INTERRUPTS();
    while (1) {
    }
}

void vApplicationMallocFailedHook(void) {
    printf("FATAL: FreeRTOS heap exhausted (pvPortMalloc failed)\n");
    taskDISABLE_INTERRUPTS();
    while (1) {
    }
}
