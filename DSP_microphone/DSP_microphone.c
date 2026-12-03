/*
 * DSP_microphone.c  -  CONTINUOUS capture version (no gaps)
 *
 * The ADC runs at exactly 16 kHz and two DMA channels fill two buffers of G_N = 160 samples
 * (10 ms) in ping-pong: while the CPU processes one buffer, the DMA is already filling the other.
 * So EVERY sample is heard and the FIR / IIR filters run as a true continuous stream.
 *
 * For every 160-sample window:  remove DC -> add noise -> raw / FIR / IIR -> Goertzel on each path.
 * A field is confirmed when the same tone wins MORE than 4 consecutive windows (streak kept per path).
 *
 * Keys over USB:  n = next noise level    f = FFT (raw, FIR, IIR from the same 1024 samples, one CSV)
 *                  a / b = HIT-RATE test: play tone A (or B) and press the key; for 10 s it counts, per path,
 *                          the windows where the CONFIRMED field is the right one (SNR stress curve)
 */
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "noise.h"          // noise_mix(), sigma_for_snr()   (REQ-AUD-03)
#include "fir.h"            // multi-band FIR                  (REQ-AUD-04)
#include "iir.h"            // Butterworth IIR band-passes     (REQ-AUD-05)

// ============================================================================
// SETTINGS
// ============================================================================
#define FS_HZ         16000
#define ADC_CLOCK_HZ  48000000
#define N             1024       // FFT length (the last 64 ms of every path are kept for it)
#define F_A           1000.0f
#define F_B           1600.0f
#define REF_AMP       200.0f     // reference tone amplitude (ADC counts) the SNR levels are defined against
#define THRESHOLD     2000.0f    // same tone level as before, defined for N = 1024
#define G_N           160        // Goertzel window: 10 ms
#define MIN_WINDOWS   4          // tone must win MORE than 4 windows in a row (>= 5)
#define G_THRESHOLD   (THRESHOLD * G_N / N)
#define IIR_BW        100.0
#define PRINT_EVERY   10         // print one status line every 10 windows (100 ms)
#define HIT_WINDOWS   1000       // hit-rate test length: 1000 windows = 10 s

enum { P_RAW = 0, P_FIR = 1, P_IIR = 2, NPATH = 3 };
static const char *PATH_NAME[NPATH] = { "raw", "FIR", "IIR" };

// ============================================================================
// CONTINUOUS CAPTURE: ADC -> 2 DMA channels in ping-pong
//   channel 0 fills dma_buf[0], then AUTOMATICALLY starts channel 1 (dma_buf[1]),
//   which starts channel 0 again ... with no gap. The interrupt only re-arms the
//   write address of the channel that finished and counts finished windows.
// ============================================================================
static uint16_t dma_buf[2][G_N];
static int      dma_ch[2];
static volatile uint32_t windows_done = 0;

static void dma_irq_handler(void) {
    for (int i = 0; i < 2; i++) {
        if (dma_hw->ints0 & (1u << dma_ch[i])) {
            dma_hw->ints0 = 1u << dma_ch[i];                          // acknowledge
            dma_channel_set_write_addr(dma_ch[i], dma_buf[i], false);  // ready for its next turn
            windows_done++;
        }
    }
}

static void capture_start(void) {
    adc_init();
    adc_gpio_init(26);
    adc_select_input(0);
    adc_fifo_setup(true, true, 1, false, false);       // FIFO on, DMA request on, 12-bit
    adc_set_clkdiv(ADC_CLOCK_HZ / FS_HZ - 1);          // exactly 16 kHz

    for (int i = 0; i < 2; i++) dma_ch[i] = dma_claim_unused_channel(true);
    for (int i = 0; i < 2; i++) {
        dma_channel_config c = dma_channel_get_default_config(dma_ch[i]);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
        channel_config_set_read_increment(&c, false);
        channel_config_set_write_increment(&c, true);
        channel_config_set_dreq(&c, DREQ_ADC);
        channel_config_set_chain_to(&c, dma_ch[1 - i]);                // ping-pong
        dma_channel_configure(dma_ch[i], &c, dma_buf[i], &adc_hw->fifo, G_N, false);
        dma_channel_set_irq0_enabled(dma_ch[i], true);
    }
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    adc_fifo_drain();
    dma_channel_start(dma_ch[0]);
    adc_run(true);
}

// ============================================================================
// GOERTZEL - strength of ONE frequency
// ============================================================================
float goertzel(const float *x, int n, float freq, float fs) {
    float k = freq * n / fs;
    float coeff = 2.0f * cosf(2.0f * (float)M_PI * k / n);
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < n; i++) {
        float s = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s;
    }
    float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return sqrtf(power);
}

// ============================================================================
// FFT (radix-2), same as before
// ============================================================================
void fft(float *re, float *im, int n) {
    int bits = 0;
    while ((1 << bits) < n) bits++;
    for (int i = 0; i < n; i++) {
        int j = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b)) j |= 1 << (bits - 1 - b);
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int size = 2; size <= n; size *= 2) {
        int half = size / 2;
        for (int k = 0; k < half; k++) {
            float wr =  cosf(2.0f * (float)M_PI * k / size);
            float wi = -sinf(2.0f * (float)M_PI * k / size);
            for (int start = 0; start < n; start += size) {
                int g = start + k, h = g + half;
                float tr = wr * re[h] - wi * im[h];
                float ti = wr * im[h] + wi * re[h];
                re[h] = re[g] - tr;  im[h] = im[g] - ti;
                re[g] = re[g] + tr;  im[g] = im[g] + ti;
            }
        }
    }
}

int bin_of(float F) { return (int)(F * N / FS_HZ + 0.5f); }

// ============================================================================
// DETECTOR: one decision per window, streak counted per path across windows
// ============================================================================
enum { NOTHING = 0, FIELD_A = 1, FIELD_B = 2 };
const char *NAME[] = { "nothing", "FIELD A", "FIELD B" };

int decide(float a, float b, float thr) {
    if (a > thr && a > 2.0f * b) return FIELD_A;
    if (b > thr && b > 2.0f * a) return FIELD_B;
    return NOTHING;
}

typedef struct { int runA, runB; } streak_t;

// Goertzel on one 160-sample window; returns the CONFIRMED field (streak > MIN_WINDOWS) for this path
int detect_window(streak_t *s, const float *xw) {
    float gA = goertzel(xw, G_N, F_A, FS_HZ);
    float gB = goertzel(xw, G_N, F_B, FS_HZ);
    int win = decide(gA, gB, G_THRESHOLD);
    s->runA = (win == FIELD_A) ? s->runA + 1 : 0;      // one bad window resets the streak
    s->runB = (win == FIELD_B) ? s->runB + 1 : 0;
    return (s->runA > MIN_WINDOWS) ? FIELD_A : (s->runB > MIN_WINDOWS) ? FIELD_B : NOTHING;
}

// ============================================================================
// NOISE CONTROL (REQ-AUD-03): press 'n' to step through OFF, +10, +5, 0, -5 dB
// ============================================================================
static const float SNR_LEVELS[] = { 99.0f, 10.0f, 5.0f, 0.0f, -5.0f };   // 99 = noise OFF
#define N_LEVELS (int)(sizeof SNR_LEVELS / sizeof SNR_LEVELS[0])
static int   snr_idx = 0;
static float sigma   = 0.0f;
static char  noise_tag[24];

void set_noise(int idx) {
    snr_idx = idx;
    if (SNR_LEVELS[idx] >= 99.0f) {
        sigma = 0.0f;
        snprintf(noise_tag, sizeof noise_tag, "noise OFF");
    } else {
        sigma = sigma_for_snr(REF_AMP, SNR_LEVELS[idx]);
        snprintf(noise_tag, sizeof noise_tag, "noise %+.0f dB", SNR_LEVELS[idx]);
    }
    printf("\n*** %s (sigma = %.1f counts) ***\n", noise_tag, sigma);
}

// ============================================================================
// BUFFERS
// ============================================================================
static float hist[NPATH][N];       // the last 1024 samples of each path (circular), for the FFT
static int   hpos = 0;             // next write position in hist[]
static float re_[N], im_[N];
static float dbs[NPATH][N / 2 + 1];

static void do_fft(void) {
    float mag[NPATH][N / 2 + 1];
    uint64_t t0 = time_us_64();
    for (int p = 0; p < NPATH; p++) {
        for (int i = 0; i < N; i++) { re_[i] = hist[p][(hpos + i) % N]; im_[i] = 0.0f; }   // oldest -> newest
        fft(re_, im_, N);
        for (int k = 0; k <= N / 2; k++) {
            mag[p][k] = sqrtf(re_[k] * re_[k] + im_[k] * im_[k]);
            dbs[p][k] = 20.0f * log10f(mag[p][k] + 1e-6f);
        }
    }
    uint64_t t_fft = time_us_64() - t0;
    printf("\nFFT of the last %d samples (%.1f Hz per bin), 3 FFTs in %llu us\n", N, (float)FS_HZ / N, t_fft);
    for (int p = 0; p < NPATH; p++)
        printf("   %-3s: %4.0f Hz %9.0f   %4.0f Hz %9.0f\n", PATH_NAME[p],
               F_A, mag[p][bin_of(F_A)], F_B, mag[p][bin_of(F_B)]);
    // ONE csv with 3 columns: plot_fft_serial.py draws one curve per column
    printf("FFT_BEGIN\nf_hz,raw_db,fir_db,iir_db\n");
    for (int k = 0; k <= N / 2; k++)
        printf("%.2f,%.2f,%.2f,%.2f\n", (float)k * FS_HZ / N, dbs[P_RAW][k], dbs[P_FIR][k], dbs[P_IIR][k]);
    printf("FFT_END\n\n");
}

// ============================================================================
// MAIN
// ============================================================================
int main() {
    stdio_init_all();

    // --- FILTERS: designed ONCE, they never restart ---
    design_fir();
    static fir_t fir;
    fir_reset(&fir);
    biquad_d dA[2], dB[2]; biquad_t bandA[2], bandB[2];
    design_bandpass(dA, F_A, IIR_BW);
    design_bandpass(dB, F_B, IIR_BW);
    for (int i = 0; i < 2; i++) { biquad_init(&bandA[i], &dA[i]); biquad_init(&bandB[i], &dB[i]); }

    sleep_ms(2000);                                  // time to open the serial monitor
    printf("FIR: %d taps | IIR: 2 + 2 biquads (BW %.0f Hz) | continuous capture, window %d samples\n",
           FIR_TAPS, IIR_BW, G_N);

    capture_start();

    // --- measure the microphone DC offset: 0.5 s (50 windows) ---
    uint32_t consumed = 0;
    float dc = 0.0f;
    for (int b = 0; b < 50; b++) {
        while (windows_done == consumed) tight_loop_contents();
        const uint16_t *buf = dma_buf[consumed & 1];
        for (int i = 0; i < G_N; i++) dc += buf[i];
        consumed++;
    }
    dc /= 50.0f * G_N;
    printf("Mic DC offset = %.0f counts (%.2f V)   [should be about 2048 / 1.65 V]\n", dc, dc * 3.3f / 4096.0f);
    set_noise(0);

    // hit-rate test state: expect = NOTHING (no test running), FIELD_A or FIELD_B
    int      expect = NOTHING;
    uint32_t hit_n = 0, hits[NPATH] = {0, 0, 0}, wrong[NPATH] = {0, 0, 0};

    float    x[G_N], xf[G_N], xi[G_N];
    streak_t st[NPATH] = {{0, 0}, {0, 0}, {0, 0}};
    int      dec[NPATH] = { NOTHING, NOTHING, NOTHING };
    uint32_t overruns = 0, nwin = 0;
    uint32_t t_noise = 0, t_fir = 0, t_iir = 0, t_det = 0, t_busy_max = 0;

    while (true) {
        // --- 1) wait for the next 160-sample window ---
        while (windows_done == consumed) tight_loop_contents();
        uint32_t produced = windows_done;
        if (produced - consumed > 1) {                   // the CPU was too slow: windows were lost
            overruns += produced - consumed - 1;
            consumed = produced - 1;
        }
        const uint16_t *buf = dma_buf[consumed & 1];
        consumed++;
        uint32_t t0 = time_us_32();

        // --- 2) remove DC + inject noise (REQ-AUD-03) ---
        float mean = 0.0f;
        for (int i = 0; i < G_N; i++) {
            mean += buf[i];
            x[i] = (float)buf[i] - dc;
            if (sigma > 0.0f) x[i] += sigma * noise_mix();
        }
        mean /= G_N;
        uint32_t t1 = time_us_32();

        // --- 3) the filters, sample by sample ---
        for (int i = 0; i < G_N; i++) xf[i] = fir_process(&fir, x[i]);
        uint32_t t2 = time_us_32();
        for (int i = 0; i < G_N; i++) xi[i] = band_process(bandA, 2, x[i]) + band_process(bandB, 2, x[i]);
        uint32_t t3 = time_us_32();

        // --- 4) same detector on the three paths ---
        dec[P_RAW] = detect_window(&st[P_RAW], x);
        dec[P_FIR] = detect_window(&st[P_FIR], xf);
        dec[P_IIR] = detect_window(&st[P_IIR], xi);
        for (int i = 0; i < G_N; i++) {                  // keep the last 1024 samples of every path for the FFT
            hist[P_RAW][(hpos + i) % N] = x[i];
            hist[P_FIR][(hpos + i) % N] = xf[i];
            hist[P_IIR][(hpos + i) % N] = xi[i];
        }
        hpos = (hpos + G_N) % N;
        uint32_t t4 = time_us_32();

        // --- 4b) hit-rate test: count the windows whose CONFIRMED field is right / wrong ---
        if (expect != NOTHING) {
            for (int p = 0; p < NPATH; p++) {
                if (dec[p] == expect) hits[p]++;
                else if (dec[p] != NOTHING) wrong[p]++;          // the OTHER field was confirmed
            }
            if (++hit_n == HIT_WINDOWS) {
                printf("\nHIT RATE | tone %s | %-11s | raw %5.1f %% | FIR %5.1f %% | IIR %5.1f %%"
                       " | wrong field: raw %lu FIR %lu IIR %lu of %d windows\n",
                       NAME[expect], noise_tag,
                       100.0f * hits[P_RAW] / HIT_WINDOWS, 100.0f * hits[P_FIR] / HIT_WINDOWS,
                       100.0f * hits[P_IIR] / HIT_WINDOWS,
                       (unsigned long)wrong[P_RAW], (unsigned long)wrong[P_FIR], (unsigned long)wrong[P_IIR],
                       HIT_WINDOWS);
                printf("HIT_CSV,%s,%s,%.1f,%.1f,%.1f\n\n", expect == FIELD_A ? "A" : "B", noise_tag,
                       100.0f * hits[P_RAW] / HIT_WINDOWS, 100.0f * hits[P_FIR] / HIT_WINDOWS,
                       100.0f * hits[P_IIR] / HIT_WINDOWS);
                expect = NOTHING;
            }
        }

        t_noise += t1 - t0;  t_fir += t2 - t1;  t_iir += t3 - t2;  t_det += t4 - t3;
        if (t4 - t0 > t_busy_max) t_busy_max = t4 - t0;

        // --- 5) every 100 ms: one status line (averages over the last PRINT_EVERY windows) ---
        if (expect == NOTHING && ++nwin % PRINT_EVERY == 0) {     // no status lines while a hit-rate test runs
            float k = 1.0f / (PRINT_EVERY * G_N);        // us per SAMPLE = total us / samples
            float us_fir = t_fir * k, us_iir = t_iir * k;
            printf("%-11s | ADC %4.0f (%.2f V) | raw: %-7s | FIR: %-7s | IIR: %-7s"
                   " | FIR %.2f us/sample (%4.1f%% CPU) | IIR %.2f us/sample (%4.1f%% CPU)"
                   " | worst window %lu of 10000 us | lost windows %lu\n",
                   noise_tag, mean, mean * 3.3f / 4096.0f,
                   NAME[dec[P_RAW]], NAME[dec[P_FIR]], NAME[dec[P_IIR]],
                   us_fir, 100.0f * us_fir / 62.5f, us_iir, 100.0f * us_iir / 62.5f,
                   (unsigned long)t_busy_max, (unsigned long)overruns);
            t_noise = t_fir = t_iir = t_det = 0;  t_busy_max = 0;

            // --- 6) keys (checked only here, so printing never starves the capture) ---
            int key = getchar_timeout_us(0);
            if (key == 'n') set_noise((snr_idx + 1) % N_LEVELS);
            if (key == 'a' || key == 'b') {                  // start a 10 s hit-rate test
                expect = (key == 'a') ? FIELD_A : FIELD_B;
                hit_n = 0;
                for (int p = 0; p < NPATH; p++) hits[p] = wrong[p] = 0;
                printf("\nHit-rate test: tone %s expected, %s, %d s... keep the tone playing\n",
                       NAME[expect], noise_tag, HIT_WINDOWS * G_N / FS_HZ);
            }
            if (key == 'f') {
                do_fft();
                consumed = windows_done;                 // printing 3 spectra takes long: skip the windows it missed
            }
        }
    }
}
