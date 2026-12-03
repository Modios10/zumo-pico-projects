/*
 * encoders.c - Zumo 2040 wheel encoders (see encoders.h).
 * Same decoding as blink/encoder.c.
 */
#include "encoders.h"

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#define RIGHT_ENCODER_A_PIN  8
#define RIGHT_ENCODER_B_PIN  9
#define LEFT_ENCODER_A_PIN   12
#define LEFT_ENCODER_B_PIN   13

static volatile int32_t left_count = 0;
static volatile int32_t right_count = 0;
static volatile uint8_t left_state = 0;
static volatile uint8_t right_state = 0;

/* Quadrature transition table, index = previous_AB << 2 | current_AB
 * (AB: bit 1 = channel A, bit 0 = channel B). Invalid jumps (both channels
 * changed at once) count 0. */
static const int8_t transition_table[16] = {
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0
};

static inline uint8_t read_state(uint pin_a, uint pin_b) {
    return (uint8_t)((gpio_get(pin_a) ? 2u : 0u) | (gpio_get(pin_b) ? 1u : 0u));
}

static void encoder_irq(uint gpio, uint32_t events) {
    (void)events;
    if (gpio == RIGHT_ENCODER_A_PIN || gpio == RIGHT_ENCODER_B_PIN) {
        uint8_t s = read_state(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
        right_count += transition_table[(right_state << 2) | s];
        right_state = s;
    }
    if (gpio == LEFT_ENCODER_A_PIN || gpio == LEFT_ENCODER_B_PIN) {
        uint8_t s = read_state(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
        left_count += transition_table[(left_state << 2) | s];
        left_state = s;
    }
}

static void init_pin(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);        // the Zumo already conditions the encoder outputs
}

void encoders_init(void) {
    init_pin(RIGHT_ENCODER_A_PIN);
    init_pin(RIGHT_ENCODER_B_PIN);
    init_pin(LEFT_ENCODER_A_PIN);
    init_pin(LEFT_ENCODER_B_PIN);
    right_state = read_state(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
    left_state = read_state(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);

    const uint32_t edges = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;
    gpio_set_irq_enabled_with_callback(RIGHT_ENCODER_A_PIN, edges, true, &encoder_irq);
    gpio_set_irq_enabled(RIGHT_ENCODER_B_PIN, edges, true);
    gpio_set_irq_enabled(LEFT_ENCODER_A_PIN, edges, true);
    gpio_set_irq_enabled(LEFT_ENCODER_B_PIN, edges, true);
}

void encoders_get_counts(int32_t *l, int32_t *r) {
    uint32_t irq = save_and_disable_interrupts();   // no half-updated 32-bit value
    *l = left_count;
    *r = right_count;
    restore_interrupts(irq);
}

void encoders_reset(void) {
    uint32_t irq = save_and_disable_interrupts();
    left_count = 0;
    right_count = 0;
    restore_interrupts(irq);
}
