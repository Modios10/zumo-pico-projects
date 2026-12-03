/*
 * fir.c - multi-band FIR (REQ-AUD-04/06), window method + circular buffer.
 *
 *   hd[m] = sum over bands ( sin(w2*m) - sin(w1*m) ) / (pi*m),  m = n - M/2   ((w2-w1)/pi at m = 0)
 *   h[n]  = hd[n] * (0.54 - 0.46*cos(2*pi*n/M))                                 (Hamming)
 *   y[n]  = sum_{k=0}^{M} h[k] * x[n-k]                                         (353 MACs/sample)
 */
#include <math.h>
#include <string.h>
#include "fir.h"

#define FIR_FS  16000.0               // must match TONE_FS_HZ in tone_detector.h
#define NB      2
static const double F_LO[NB] = { 950.0, 1550.0 };    // pass-band edges (tone -50 Hz)
static const double F_HI[NB] = { 1050.0, 1650.0 };   // pass-band edges (tone +50 Hz)

static float h[FIR_TAPS];             // coefficients

// ============================================================================
// DESIGN - ideal multi-band response, cut to M+1 samples, Hamming window
// ============================================================================
void design_fir(void)
{
    for (int n = 0; n <= FIR_M; n++) {
        double m  = n - FIR_M / 2.0;
        double hd = 0.0;
        for (int b = 0; b < NB; b++) {
            double w1 = 2.0 * M_PI * F_LO[b] / FIR_FS;
            double w2 = 2.0 * M_PI * F_HI[b] / FIR_FS;
            if (m == 0.0)
                hd += (w2 - w1) / M_PI;
            else
                hd += (sin(w2 * m) - sin(w1 * m)) / (M_PI * m);
        }
        double window = 0.54 - 0.46 * cos(2.0 * M_PI * n / FIR_M);
        h[n] = (float)(hd * window);
    }
}

// ============================================================================
// RUN - circular buffer stored twice, so buf[idx .. idx+M] is always in order
// ============================================================================
void fir_reset(fir_t *f)
{
    memset(f->buf, 0, sizeof(f->buf));
    f->idx = 0;
}

float fir_process(fir_t *f, float x)
{
    f->idx = (f->idx == 0) ? (FIR_TAPS - 1) : (f->idx - 1);   // move back one slot

    f->buf[f->idx]            = x;
    f->buf[f->idx + FIR_TAPS] = x;

    const float *xp = &f->buf[f->idx];                        // xp[k] = x[n-k]
    float y = 0.0f;
    for (int k = 0; k < FIR_TAPS; k++)
        y += h[k] * xp[k];
    return y;
}
