/*
 * tone_detector.c - microphone tone detection on core 1 (from DSP_microphone.c).
 *
 * Same chain as the DSP_microphone test bench, without the test tools
 * (FFT printing, noise injection, hit-rate tests):
 *
 *   mic GP26 -> ADC 16 kHz -> DMA ping-pong (2 x 160 samples, no gaps)
 *            -> remove DC -> band-pass filter -> Goertzel 1000 / 1600 Hz
 *            -> decide per window -> streak > TONE_MIN_WINDOWS -> confirmed tone
 *
 * FreeRTOS: everything runs in tone_task, pinned to core 1 with the highest
 * application priority. It sleeps until the DMA interrupt wakes it (task
 * notification) and publishes the result in a 1-slot queue ("mailbox").
 */
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "tone_detector.h"
#include "fir.h"
#include "iir.h"

// ============================================================================
// SETTINGS (same values as DSP_microphone.c)
// ============================================================================
#define ADC_CLOCK_HZ  48000000                    // ADC clock on the RP2350
#define THRESHOLD     2000.0f                     // tone level, defined for a 1024-sample FFT
#define G_THRESHOLD   (THRESHOLD * TONE_WINDOW / 1024)  // same level scaled to 160 samples
#define IIR_BW        100.0                       // IIR band-pass width around each tone [Hz]

// Which signal the detector looks at (pick the best one from the hit-rate tests
// in DSP_microphone): 0 = raw mic, 1 = FIR multi-band, 2 = IIR band-passes.
#define PATH_RAW  0
#define PATH_FIR  1
#define PATH_IIR  2
#define DETECT_PATH  PATH_IIR

// The Wi-Fi driver on core 0 also uses DMA: use DMA_IRQ_1 so the two never
// share an interrupt line.
#define MIC_DMA_IRQ  DMA_IRQ_1

// ============================================================================
// RESULT shared with the other tasks: a 1-slot FreeRTOS queue ("mailbox").
// tone_task overwrites it every window, readers peek at the latest value.
// ============================================================================
typedef struct {
    tone_t   tone;
    uint16_t strength;
} tone_result_t;

static QueueHandle_t     result_mailbox;
static TaskHandle_t      tone_task_handle;
static volatile uint32_t lost_windows = 0;

tone_t tone_detector_get(uint16_t *strength) {
    tone_result_t r = { TONE_NONE, 0 };
    if (result_mailbox) xQueuePeek(result_mailbox, &r, 0);
    if (strength) *strength = r.strength;
    return r.tone;
}

uint32_t tone_detector_lost_windows(void) {
    return lost_windows;
}

static void publish(tone_t t, float strength) {
    if (strength > 65535.0f) strength = 65535.0f;
    tone_result_t r = { t, (uint16_t)strength };
    xQueueOverwrite(result_mailbox, &r);
}

// ============================================================================
// CONTINUOUS CAPTURE: ADC -> 2 DMA channels in ping-pong
//   channel 0 fills dma_buf[0], then AUTOMATICALLY starts channel 1 (dma_buf[1]),
//   which starts channel 0 again ... with no gap. The interrupt only re-arms the
//   write address of the channel that finished, counts finished windows and
//   wakes tone_task.
// ============================================================================
static uint16_t dma_buf[2][TONE_WINDOW];
static int      dma_ch[2];
static volatile uint32_t windows_done = 0;

static void dma_irq_handler(void) {
    BaseType_t woken = pdFALSE;
    for (int i = 0; i < 2; i++) {
        if (dma_hw->ints1 & (1u << dma_ch[i])) {
            dma_hw->ints1 = 1u << dma_ch[i];                          // acknowledge
            dma_channel_set_write_addr(dma_ch[i], dma_buf[i], false);  // ready for its next turn
            windows_done++;
            vTaskNotifyGiveFromISR(tone_task_handle, &woken);          // wake tone_task
        }
    }
    portYIELD_FROM_ISR(woken);   // switch to tone_task right away if it was woken
}

// Called from tone_task (core 1), so the DMA interrupt is also handled by core 1.
static void capture_start(void) {
    adc_init();
    adc_gpio_init(26);
    adc_select_input(0);
    adc_fifo_setup(true, true, 1, false, false);       // FIFO on, DMA request on, 12-bit
    adc_set_clkdiv(ADC_CLOCK_HZ / TONE_FS_HZ - 1);     // exactly 16 kHz

    for (int i = 0; i < 2; i++) dma_ch[i] = dma_claim_unused_channel(true);
    for (int i = 0; i < 2; i++) {
        dma_channel_config c = dma_channel_get_default_config(dma_ch[i]);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
        channel_config_set_read_increment(&c, false);
        channel_config_set_write_increment(&c, true);
        channel_config_set_dreq(&c, DREQ_ADC);
        channel_config_set_chain_to(&c, dma_ch[1 - i]);                // ping-pong
        dma_channel_configure(dma_ch[i], &c, dma_buf[i], &adc_hw->fifo, TONE_WINDOW, false);
        dma_channel_set_irq1_enabled(dma_ch[i], true);
    }
    irq_set_exclusive_handler(MIC_DMA_IRQ, dma_irq_handler);
    irq_set_enabled(MIC_DMA_IRQ, true);

    adc_fifo_drain();
    dma_channel_start(dma_ch[0]);
    adc_run(true);
}

// ============================================================================
// GOERTZEL - strength of ONE frequency
// ============================================================================
static float goertzel(const float *x, int n, float freq, float fs) {
    float k = freq * n / fs;
    float coeff = 2.0f * cosf(2.0f * (float)M_PI * k / n);
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < n; i++) {
        float s = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s;
    }
    return sqrtf(s1 * s1 + s2 * s2 - coeff * s1 * s2);
}

// One decision per window: the tone must be above the threshold AND twice as
// strong as the other one.
static tone_t decide(float a, float b, float thr) {
    if (a > thr && a > 2.0f * b) return TONE_A;
    if (b > thr && b > 2.0f * a) return TONE_B;
    return TONE_NONE;
}

// ============================================================================
// TONE TASK (core 1)
// ============================================================================
// Blocks until the DMA interrupt says a new window is ready (no busy-waiting).
static void wait_window(uint32_t consumed) {
    while (windows_done == consumed) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
}

static void tone_task(void *params) {
    (void)params;
    tone_task_handle = xTaskGetCurrentTaskHandle();   // the DMA interrupt notifies this task
    // --- filters: designed once ---
#if DETECT_PATH == PATH_FIR
    design_fir();
    static fir_t fir;
    fir_reset(&fir);
#elif DETECT_PATH == PATH_IIR
    biquad_d dA[2], dB[2];
    static biquad_t bandA[2], bandB[2];
    design_bandpass(dA, TONE_F_A, IIR_BW);
    design_bandpass(dB, TONE_F_B, IIR_BW);
    for (int i = 0; i < 2; i++) { biquad_init(&bandA[i], &dA[i]); biquad_init(&bandB[i], &dB[i]); }
#endif

    capture_start();

    // --- measure the microphone DC offset: 0.5 s (50 windows) ---
    uint32_t consumed = 0;
    float dc = 0.0f;
    for (int w = 0; w < 50; w++) {
        wait_window(consumed);
        const uint16_t *buf = dma_buf[consumed & 1];
        for (int i = 0; i < TONE_WINDOW; i++) dc += buf[i];
        consumed++;
    }
    dc /= 50.0f * TONE_WINDOW;
    printf("MIC DC offset = %.0f counts (%.2f V)  [should be about 2048 / 1.65 V]\n",
           dc, dc * 3.3f / 4096.0f);

    static float x[TONE_WINDOW];
    int runA = 0, runB = 0;                     // windows in a row won by each tone

    while (true) {
        // --- 1) sleep until the next 160-sample window is ready ---
        wait_window(consumed);
        uint32_t produced = windows_done;
        if (produced - consumed > 1) {          // too slow: windows were overwritten
            lost_windows += produced - consumed - 1;
            consumed = produced - 1;
        }
        const uint16_t *buf = dma_buf[consumed & 1];
        consumed++;

        // --- 2) remove DC, 3) filter ---
        for (int i = 0; i < TONE_WINDOW; i++) {
            float s = (float)buf[i] - dc;
#if DETECT_PATH == PATH_FIR
            s = fir_process(&fir, s);
#elif DETECT_PATH == PATH_IIR
            s = band_process(bandA, 2, s) + band_process(bandB, 2, s);
#endif
            x[i] = s;
        }

        // --- 4) Goertzel + decision + streak (one bad window resets it) ---
        float gA = goertzel(x, TONE_WINDOW, TONE_F_A, TONE_FS_HZ);
        float gB = goertzel(x, TONE_WINDOW, TONE_F_B, TONE_FS_HZ);
        tone_t win = decide(gA, gB, G_THRESHOLD);
        runA = (win == TONE_A) ? runA + 1 : 0;
        runB = (win == TONE_B) ? runB + 1 : 0;

        if (runA > TONE_MIN_WINDOWS)      publish(TONE_A, gA);
        else if (runB > TONE_MIN_WINDOWS) publish(TONE_B, gB);
        else                              publish(TONE_NONE, 0.0f);
    }
}

// ============================================================================
// START: create the mailbox and the task, pinned to core 1
// ============================================================================
void tone_detector_start(UBaseType_t priority) {
    result_mailbox = xQueueCreate(1, sizeof(tone_result_t));
    tone_result_t none = { TONE_NONE, 0 };
    xQueueOverwrite(result_mailbox, &none);

    // Created already pinned to core 1, so it can never start on core 0 and
    // attach the DMA interrupt there.
    xTaskCreateAffinitySet(tone_task, "tone", 2048, NULL, priority,
                           1u << 1, &tone_task_handle);
}
