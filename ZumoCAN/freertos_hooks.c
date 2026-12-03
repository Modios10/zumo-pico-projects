/*
 * freertos_hooks.c - FreeRTOS hook functions required by config/FreeRTOSConfig.h
 *
 *   configCHECK_FOR_STACK_OVERFLOW = 2 -> vApplicationStackOverflowHook()
 *   configUSE_MALLOC_FAILED_HOOK   = 1 -> vApplicationMallocFailedHook()
 *
 * Both are fatal errors: stop the motors first (a robot must never keep driving
 * after a crash), then halt here so the debugger / the log shows what happened.
 */
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include <pololu_zumo_2040_robot.h>

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    motors_set_speeds(0, 0);
    printf("FATAL: stack overflow in task '%s'\n", pcTaskName);
    taskDISABLE_INTERRUPTS();
    while (1) {
    }
}

void vApplicationMallocFailedHook(void) {
    motors_set_speeds(0, 0);
    printf("FATAL: FreeRTOS heap exhausted (pvPortMalloc failed)\n");
    taskDISABLE_INTERRUPTS();
    while (1) {
    }
}
