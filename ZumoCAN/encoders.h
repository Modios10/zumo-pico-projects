/*
 * encoders.h - Zumo 2040 wheel encoders (quadrature, counted in a GPIO interrupt).
 *
 * Based on blink/encoder.c. Pins: right A/B = GP8/GP9, left A/B = GP12/GP13.
 * Every edge of both channels is counted (x4 decoding). On this robot driving
 * FORWARD gives NEGATIVE counts (blink measured -7976.5 counts per metre); the
 * sign and the scale are applied in ZumoCAN.c (ENC_*_SIGN, ENC_COUNTS_PER_M).
 *
 * encoders_init() installs the GPIO interrupt on the core that calls it: call it
 * from a task pinned to core 0 (the "ctrl" task).
 */
#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

void encoders_init(void);
void encoders_get_counts(int32_t *left_count, int32_t *right_count);
void encoders_reset(void);

#endif // ENCODERS_H
