/*
 * noise_step1_complete.c  -  STEP 1 completed: hostile noise injection (REQ-AUD-03)
 *
 * Goal: make a function that returns noise with POWER = 1, mixing
 *   (a) AWGN you generate yourself, and
 *   (b) two NoiseX-92 recordings (factory1, volvo) stored in noisex_data.h,
 * and then scale it with sigma so the signal has the SNR you want.
 *
 * Fill in every TODO. Then run test_noise() and compare with the CHECKPOINTS.
 */
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "noisex_data.h"      // nx_factory1[], nx_volvo[], NX_LEN, NX_SCALE

// ---------------------------------------------------------------------------
// 1) Uniform random numbers in (0, 1)  -- given, nothing to do
// ---------------------------------------------------------------------------
static uint32_t rng = 12345;

float uniform01(void)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;     // xorshift32
    return ((rng >> 8) + 0.5f) * (1.0f / 16777216.0f);       // (0, 1), never 0
}

// ---------------------------------------------------------------------------
// 2) AWGN: Gaussian, mean 0, variance 1  (Box-Muller)
//      r  = sqrt( -2 ln(u1) )
//      g1 = r cos(2 pi u2)        g2 = r sin(2 pi u2)
// ---------------------------------------------------------------------------
float gauss(void)
{
    float u1 = uniform01();
    float u2 = uniform01();
    float r = sqrtf(-2.0f * logf(u1));              // radius
    return r * cosf(2.0f * (float)M_PI * u2);       // g1 (g2 = r*sin(...) is not used)
}

// ---------------------------------------------------------------------------
// 3) NoiseX samples. The arrays are int16 with RMS = 1 * NX_SCALE.
//    Read them in a loop (when pos reaches NX_LEN, go back to 0).
// ---------------------------------------------------------------------------
static int pos1 = 0, pos2 = 0;

float factory_sample(void)
{
    float v = nx_factory1[pos1] / NX_SCALE;         // int16 -> float, RMS = 1
    if (++pos1 >= NX_LEN) pos1 = 0;                 // loop the recording
    return v;
}

float volvo_sample(void)
{
    float v = nx_volvo[pos2] / NX_SCALE;
    if (++pos2 >= NX_LEN) pos2 = 0;
    return v;
}

// ---------------------------------------------------------------------------
// 4) Mix with total power 1.
//    Three independent sources of power 1 add up to power 3,
//    so divide the sum by sqrt(3).
// ---------------------------------------------------------------------------
float noise_mix(void)
{
    return (gauss() + factory_sample() + volvo_sample()) / sqrtf(3.0f);
}

// ---------------------------------------------------------------------------
// 5) sigma for a given SNR.
//    Tone of amplitude A  ->  power Ps = A^2 / 2
//    SNR = Ps / Pn  ->  Pn = Ps / 10^(SNR/10)  ->  sigma = sqrt(Pn)
//    Contaminated sample:  x[n] = tone[n] + sigma * noise_mix()
// ---------------------------------------------------------------------------
float sigma_for_snr(float A, float snr_db)
{
    float Ps = A * A / 2.0f;                        // tone power
    float Pn = Ps / powf(10.0f, snr_db / 10.0f);    // noise power for this SNR
    return sqrtf(Pn);                               // sigma
}

// ---------------------------------------------------------------------------
// TEST: prints mean and power. Call it once from main().
// ---------------------------------------------------------------------------
void test_noise(void)
{
    const int N = 100000;
    double m = 0, p = 0;
    for (int i = 0; i < N; i++) { float v = gauss(); m += v; p += v * v; }
    printf("gauss     : mean %.4f  power %.4f\n", m / N, p / N);

    m = p = 0;
    for (int i = 0; i < N; i++) { float v = noise_mix(); m += v; p += v * v; }
    printf("noise_mix : mean %.4f  power %.4f\n", m / N, p / N);

    printf("sigma(A=300): +10 dB %.1f | 0 dB %.1f | -5 dB %.1f\n",
           sigma_for_snr(300, 10), sigma_for_snr(300, 0), sigma_for_snr(300, -5));
}

/*
 * CHECKPOINTS (what you should see):
 *   gauss     : mean between -0.01 and 0.01, power between 0.98 and 1.02
 *   noise_mix : mean close to 0,             power between 0.95 and 1.05
 *   sigma(A=300): +10 dB 67.1 | 0 dB 212.1 | -5 dB 377.2
 */
