/*
 * tone_detector.h - microphone tone detection (from the DSP_microphone project).
 *
 * Runs as a FreeRTOS task pinned to core 1 of the Pico 2 W: the mic on GP26 is sampled at 16 kHz by the
 * ADC + DMA, every 10 ms window (160 samples) is band-pass filtered and checked
 * with Goertzel at 1000 Hz (Field A) and 1600 Hz (Field B). A tone is CONFIRMED
 * only when it wins more than TONE_MIN_WINDOWS windows in a row.
 *
 * The other tasks (Wi-Fi + CAN on core 0) read the result with tone_detector_get().
 */
#ifndef TONE_DETECTOR_H
#define TONE_DETECTOR_H

#include <stdint.h>
#include "FreeRTOS.h"

#define TONE_FS_HZ        16000      // sample rate (must be > 2 x 1600 Hz)
#define TONE_F_A          1000.0f    // Field A tone [Hz]
#define TONE_F_B          1600.0f    // Field B tone [Hz]
#define TONE_WINDOW       160        // Goertzel window: 160 samples = 10 ms
#define TONE_MIN_WINDOWS  4          // tone must win MORE than 4 windows in a row (>= 50 ms)

typedef enum {
    TONE_NONE = 0,   // no tone confirmed
    TONE_A    = 1,   // 1000 Hz confirmed (Field A)
    TONE_B    = 2    // 1600 Hz confirmed (Field B)
} tone_t;

/* Creates the result mailbox and the "tone" task pinned to core 1. The task
 * designs the filters, starts the capture, measures the mic DC offset, then
 * detects forever. Call before or after vTaskStartScheduler(). */
void tone_detector_start(UBaseType_t priority);

/* Latest confirmed tone. If strength is not NULL it receives the Goertzel
 * magnitude of the winning tone (0 when TONE_NONE). Safe to call from any task. */
tone_t tone_detector_get(uint16_t *strength);

/* Number of 10 ms windows lost because the detector was too slow (should stay 0). */
uint32_t tone_detector_lost_windows(void);

#endif
