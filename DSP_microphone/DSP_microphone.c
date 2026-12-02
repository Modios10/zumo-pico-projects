/*
 * DSP_microphone.c
 * Detects a 1000 Hz tone (Field A) or a 1600 Hz tone (Field B) with a mic on
 * GP26, using two methods side by side: Goertzel and FFT.
 *
 * Goertzel works on short windows of G_N = 160 samples (10 ms). A field is
 * confirmed only when the same tone wins MORE than 4 consecutive windows.
 * The FFT is NOT computed all the time: only when 'f' is received over USB
 * (typed in the serial monitor, or sent by plot_fft_serial.py).
 */

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"

// ============================================================================
// SETTINGS
// ============================================================================
#define FS_HZ         16000      // sample rate (must be > 2 x 1600 Hz, Nyquist)
#define ADC_CLOCK_HZ  48000000   // ADC clock (48 MHz on the RP2350 / Pico 2 W)
#define N             1024       // FFT block: 64 ms, bins 15.6 Hz apart
#define F_A           1000.0f    // Field A tone (Hz)
#define F_B           1600.0f    // Field B tone (Hz)
#define TEST_MODE     0          // 1 = use test_signal() instead of the mic
#define THRESHOLD     2000.0f    // min |X| for the FFT (N = 1024) to count as "tone present"

// --- Goertzel windows (NEW) ---
#define G_N           160                    // Goertzel window: 10 ms, bins 100 Hz apart (k = 10, 16)
#define G_WINDOWS     (N / G_N)              // 6 consecutive windows inside each 1024-sample block
#define MIN_WINDOWS   4                      // tone must win MORE than 4 windows in a row (>= 5)
#define G_THRESHOLD   (THRESHOLD * G_N / N)  // same tone level as THRESHOLD, scaled to 160 samples
#define BAR_FULL      (10.0f * G_THRESHOLD)  // display only: a full bar = 10 x the threshold

// ============================================================================
// BUFFERS
// ============================================================================
uint16_t block[N];    // raw ADC samples (0..4095), filled by the DMA
float    x[N];        // samples with the DC offset removed (centred on 0)
float    re[N];       // FFT: real part of X(k)
float    im[N];       // FFT: imaginary part of X(k)
float    A[N / 2 + 1];// FFT: magnitude |X(k)|, k = 0 .. N/2

// ============================================================================
// GOERTZEL - strength of ONE frequency
// ============================================================================
float goertzel(const float *x, int n, float freq, float fs) {
    float k = freq * n / fs;                                 // bin: with n = 160 -> 1000 Hz = 10, 1600 Hz = 16
    float coeff = 2.0f * cosf(2.0f * (float)M_PI * k / n);   // tunes the resonator to 'freq'

    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < n; i++) {
        float s = x[i] + coeff * s1 - s2;   // grows only if x[] contains 'freq'
        s2 = s1;
        s1 = s;
    }

    float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;      // |X|^2
    return sqrtf(power);                                     // |X|
}

// ============================================================================
// TEST SIGNAL - cos(2*pi*f1*n) + cos(2*pi*f2*n), f = F / Fs (cycles/sample)
// ============================================================================
float test_signal(int n) {
    float f1 = F_A / FS_HZ;
    float f2 = F_B / FS_HZ;
    return cosf(2.0f * (float)M_PI * f1 * n) + cosf(2.0f * (float)M_PI * f2 * n);
}

// ============================================================================
// FFT (radix-2) - X(k) for ALL bins
//   X(k)       = G(k) + W^k * H(k)     G = DFT of even samples
//   X(k + N/2) = G(k) - W^k * H(k)     H = DFT of odd samples
// In: re = x(n), im = 0      Out: X(k) = re[k] + j*im[k]
// ============================================================================
void fft(float *re, float *im, int n) {
    // --- 1) bit-reversal reorder ---
    int bits = 0;
    while ((1 << bits) < n) bits++;                          // log2(N) = 10

    for (int i = 0; i < n; i++) {
        int j = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b)) j |= 1 << (bits - 1 - b);      // j = i with bits reversed
        if (i < j) {                                         // swap each pair only once
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    // --- 2) butterflies: build DFTs of size 2, 4, 8 ... N ---
    for (int size = 2; size <= n; size *= 2) {
        int half = size / 2;

        for (int k = 0; k < half; k++) {
            float wr =  cosf(2.0f * (float)M_PI * k / size); // twiddle W = cos - j*sin
            float wi = -sinf(2.0f * (float)M_PI * k / size);

            for (int start = 0; start < n; start += size) {
                int g = start + k;                           // G(k)
                int h = g + half;                            // H(k)

                float tr = wr * re[h] - wi * im[h];          // W * H(k)
                float ti = wr * im[h] + wi * re[h];

                re[h] = re[g] - tr;                          // X(k+half) = G - W*H (before G changes)
                im[h] = im[g] - ti;
                re[g] = re[g] + tr;                          // X(k)      = G + W*H
                im[g] = im[g] + ti;
            }
        }
    }
}

// ============================================================================
// HELPERS
// ============================================================================

// Hz -> nearest FFT bin (k = F * N / Fs)
int bin_of(float F) {
    return (int)(F * N / FS_HZ + 0.5f);
}

// Decision for one measurement: louder than 'thr' and 2x the other tone
enum { NOTHING = 0, FIELD_A = 1, FIELD_B = 2 };
const char *NAME[] = { "nothing", "FIELD A", "FIELD B" };

int decide(float a, float b, float thr) {
    if (a > thr && a > 2.0f * b) return FIELD_A;
    if (b > thr && b > 2.0f * a) return FIELD_B;
    return NOTHING;
}

// Precise frequency of a peak between two bins (uses how the energy leaks)
float peak_freq(int k) {
    float left = A[k - 1], mid = A[k], right = A[k + 1];
    float d;
    if (right > left) d =  right / (mid + right);
    else              d = -left  / (mid + left);
    return (k + d) * FS_HZ / N;                              // F = k * Fs / N
}

// 3 strongest peaks (bins louder than both neighbours)
#define TOP 3
void find_top_peaks(int top_k[TOP]) {
    for (int i = 0; i < TOP; i++) top_k[i] = 0;
    for (int k = 2; k < N / 2; k++) {
        if (A[k] > A[k - 1] && A[k] >= A[k + 1]) {           // local maximum
            for (int i = 0; i < TOP; i++) {                  // insert sorted
                if (top_k[i] == 0 || A[k] > A[top_k[i]]) {
                    for (int m = TOP - 1; m > i; m--) top_k[m] = top_k[m - 1];
                    top_k[i] = k;
                    break;
                }
            }
        }
    }
}

// Bar of '#' (30 = max)
void print_bar(float value, float max) {
    int len = (max > 0.0f) ? (int)(30.0f * value / max) : 0;   // whole characters only
    for (int i = 0; i < len; i++) putchar('#');
}

// ============================================================================
// MAIN
// ============================================================================
int main() {
    stdio_init_all();

    // --- ADC: GP26 at 16 kHz ---
    adc_init();
    adc_gpio_init(26);                        // GPIO number
    adc_select_input(0);                      // ADC input 0 = GP26
    adc_fifo_setup(true, true, 1, false, false);   // FIFO on, DMA request on, 12-bit
    adc_set_clkdiv(ADC_CLOCK_HZ / FS_HZ - 1); // 48 MHz / 3000 = 16 kHz

    // --- DMA: ADC FIFO -> block[] ---
    int ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);  // always read the FIFO
    channel_config_set_write_increment(&c, true);  // block[0], block[1], ...
    channel_config_set_dreq(&c, DREQ_ADC);         // paced by the ADC (16 kHz)

    while (true) {
        // --- 1) CAPTURE 1024 samples (64 ms) ---
        adc_fifo_drain();
        dma_channel_configure(ch, &c, block, &adc_hw->fifo, N, true);
        adc_run(true);
        dma_channel_wait_for_finish_blocking(ch);
        adc_run(false);

        // --- 2) REMOVE DC OFFSET ---
        float mean = 0.0f;
        for (int i = 0; i < N; i++) mean += block[i];
        mean /= N;
        for (int i = 0; i < N; i++) x[i] = block[i] - mean;   // centre on 0

#if TEST_MODE
        for (int i = 0; i < N; i++) x[i] = test_signal(i);
#endif

        // --- 3) GOERTZEL on 6 consecutive windows of 160 samples (10 ms each) ---
        float sumA = 0.0f, sumB = 0.0f;    // to average the strength over the block
        int   win[G_WINDOWS];
        int   runA = 0, runB = 0;          // current streak of consecutive windows
        int   bestA = 0, bestB = 0;        // longest streak in this block

        uint64_t t0 = time_us_64();
        for (int w = 0; w < G_WINDOWS; w++) {
            const float *xw = &x[w * G_N];                 // window w starts at sample w*160
            float gA = goertzel(xw, G_N, F_A, FS_HZ);
            float gB = goertzel(xw, G_N, F_B, FS_HZ);
            sumA += gA;
            sumB += gB;
            win[w] = decide(gA, gB, G_THRESHOLD);

            runA = (win[w] == FIELD_A) ? runA + 1 : 0;     // one bad window resets the streak
            runB = (win[w] == FIELD_B) ? runB + 1 : 0;
            if (runA > bestA) bestA = runA;
            if (runB > bestB) bestB = runB;
        }
        int g_decision = (bestA > MIN_WINDOWS) ? FIELD_A
                       : (bestB > MIN_WINDOWS) ? FIELD_B : NOTHING;
        uint64_t t_goertzel = time_us_64() - t0;
        float mA = sumA / G_WINDOWS;       // how present is each tone (average |X|)
        float mB = sumB / G_WINDOWS;

        // --- 4) PRINT: ADC level, how present each tone is, and the decision ---
        printf("ADC %4.0f (%.2f V) | A %4.0f Hz %7.0f (%5.1fx) ", mean, mean * 3.3f / 4096.0f, F_A, mA, mA / G_THRESHOLD);
        print_bar(mA > BAR_FULL ? BAR_FULL : mA, BAR_FULL);
        printf(" | B %4.0f Hz %7.0f (%5.1fx) ", F_B, mB, mB / G_THRESHOLD);
        print_bar(mB > BAR_FULL ? BAR_FULL : mB, BAR_FULL);
        if (g_decision == NOTHING) printf(" | nothing  [%llu us]\n", t_goertzel);
        else                       printf(" | >>> %s <<<  (streak %d)  [%llu us]\n", NAME[g_decision],
                                          g_decision == FIELD_A ? bestA : bestB, t_goertzel);

        // --- 5) FFT: only ONCE, when the character 'f' arrives over USB ---
        int key = getchar_timeout_us(0);          // returns immediately; negative if nothing was received
        if (key == 'f') {
            t0 = time_us_64();
            for (int i = 0; i < N; i++) {
                re[i] = x[i];
                im[i] = 0.0f;                     // real input -> imaginary part 0
            }
            fft(re, im, N);
            for (int k = 0; k <= N / 2; k++)
                A[k] = sqrtf(re[k] * re[k] + im[k] * im[k]);   // |X(k)|
            uint64_t t_fft = time_us_64() - t0;

            float fA = A[bin_of(F_A)];            // bin 64
            float fB = A[bin_of(F_B)];            // bin 102

            int top_k[TOP];
            find_top_peaks(top_k);

            printf("\nFFT of this block (%d samples, %.1f Hz per bin), computed in %llu us\n", N, (float)FS_HZ / N, t_fft);
            printf("   %4.0f Hz: %9.0f   %4.0f Hz: %9.0f   decision: %s\n", F_A, fA, F_B, fB,
                   NAME[decide(fA, fB, THRESHOLD)]);
            float top_max = (top_k[0] > 0) ? A[top_k[0]] : 0.0f;
            for (int i = 0; i < TOP; i++) {
                int k = top_k[i];
                if (k == 0 || A[k] < 0.05f * top_max) break;   // skip tiny peaks
                printf("   peak %d: %7.1f Hz  |X| = %8.0f\n", i + 1, peak_freq(k), A[k]);
            }

            // spectrum in dB, the format plot_fft_serial.py expects
            printf("FFT_BEGIN\nf_hz,db\n");
            for (int k = 0; k <= N / 2; k++)
                printf("%.2f,%.2f\n", (float)k * FS_HZ / N, 20.0f * log10f(A[k] + 1e-6f));
            printf("FFT_END\n\n");
        }

        sleep_ms(100);
    }
}
