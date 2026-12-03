/*
 * iir.c - Butterworth band-pass (REQ-AUD-05/06): prototype -> band-pass -> bilinear,
 * then run as biquads in Direct Form II.
 *
 *  1) pre-warp: W = K*tan(w/2), K = 2*Fs   ->   W0 = sqrt(W1*W2), B = W2 - W1
 *  2) prototype poles: p_k = exp(j*pi*(2k + N + 1)/(2N))
 *  3) band-pass: roots of s^2 - p*B*s + W0^2 = 0
 *  4) bilinear of B s / (s^2 + c1 s + c0):
 *       b0 = B K / D0, b1 = 0, b2 = -B K / D0
 *       a1 = (2 c0 - 2 K^2) / D0,  a2 = (K^2 - c1 K + c0) / D0,  D0 = K^2 + c1 K + c0
 *  DF-II:  w0 = x - a1*w1 - a2*w2,   y = b0*w0 + b1*w1 + b2*w2
 */
#include <math.h>
#include <complex.h>
#include "iir.h"

#define IIR_FS  16000.0               // must match TONE_FS_HZ in tone_detector.h

// ============================================================================
// DESIGN
// ============================================================================
int design_bandpass(biquad_d *sec, double f0, double bw)
{
    const double K = 2.0 * IIR_FS;

    double w1 = 2.0 * M_PI * (f0 - bw / 2.0) / IIR_FS;       // 1) pre-warp
    double w2 = 2.0 * M_PI * (f0 + bw / 2.0) / IIR_FS;
    double W1 = K * tan(w1 / 2.0);
    double W2 = K * tan(w2 / 2.0);
    double W0 = sqrt(W1 * W2);
    double B  = W2 - W1;

    int nsec = 0;
    for (int k = 0; k < IIR_ORDER; k++) {
        double complex p = cexp(I * M_PI * (2.0 * k + IIR_ORDER + 1) / (2.0 * IIR_ORDER));   // 2)
        if (cimag(p) < -1e-9) continue;          // conjugate pole -> conjugate roots

        double complex disc = csqrt(p * p * B * B - 4.0 * W0 * W0);                       // 3)
        double complex roots[2] = { (p * B + disc) / 2.0, (p * B - disc) / 2.0 };

        for (int r = 0; r < 2; r++) {
            double complex s = roots[r];
            if (cimag(s) < 0) s = conj(s);       // same biquad, written with its upper-plane pole

            double c1 = -2.0 * creal(s);                                                   // 4)
            double c0 = creal(s) * creal(s) + cimag(s) * cimag(s);
            double D0 = K * K + c1 * K + c0;

            biquad_d *q = &sec[nsec++];
            q->b0 =  B * K / D0;
            q->b1 =  0.0;
            q->b2 = -B * K / D0;
            q->a1 = (2.0 * c0 - 2.0 * K * K) / D0;
            q->a2 = (K * K - c1 * K + c0) / D0;
        }
    }
    return nsec;
}

// ============================================================================
// RUN - Direct Form II, the two memories flip an index instead of shifting
// ============================================================================
void biquad_init(biquad_t *q, const biquad_d *d)
{
    q->b0 = (float)d->b0;
    q->b1 = (float)d->b1;
    q->b2 = (float)d->b2;
    q->a1 = (float)d->a1;
    q->a2 = (float)d->a2;
    q->w[0] = q->w[1] = 0.0f;
    q->idx = 0;
}

float biquad_process(biquad_t *q, float x)
{
    float w1 = q->w[q->idx];
    float w2 = q->w[q->idx ^ 1];
    float w0 = x - q->a1 * w1 - q->a2 * w2;
    float y  = q->b0 * w0 + q->b1 * w1 + q->b2 * w2;
    q->idx ^= 1;
    q->w[q->idx] = w0;                // new w[n-1]; the old w[n-1] is now w[n-2]
    return y;
}

float band_process(biquad_t *s, int ns, float x)
{
    float y = x;
    for (int i = 0; i < ns; i++)
        y = biquad_process(&s[i], y);
    return y;
}
