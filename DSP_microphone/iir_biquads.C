/*
 * STEP 5 - Run the IIR band-pass sample by sample (REQ-AUD-05/06): biquads in Direct Form II.
 * PC test: gcc iir_step5.c -lm -o iir5 && ./iir5
 * Paste your design_bandpass() from step 4 where marked (keep it in double, then copy to float).
 *
 * One biquad, Direct Form II (2 numbers of memory, w1 = w[n-1], w2 = w[n-2]):
 *     w0 = x - a1*w1 - a2*w2
 *     y  = b0*w0 + b1*w1 + b2*w2        (5 MACs per sample)
 * The two memories form a tiny circular buffer: instead of shifting w1 -> w2, flip an index.
 * A band = 2 biquads in cascade: the output of the first is the input of the second (10 MACs).
 * Two bands (1000 Hz and 1600 Hz) = 4 biquads = 20 MACs per sample.
 */
#include <stdio.h>
#include <math.h>
#include <complex.h>

#define FS 16000.0
#define N  2

typedef struct { double b0, b1, b2, a1, a2; } biquad_d;   // from step 4 (double)

/* ---- paste your step 4 design_bandpass() here ---- */
int design_bandpass(biquad_d *sec, double f0, double bw)
{
    const double K = 2.0 * FS;

    /* 1) pre-warp the band edges */
    double w1 = 2.0 * M_PI * (f0 - bw / 2.0) / FS;
    double w2 = 2.0 * M_PI * (f0 + bw / 2.0) / FS;
    double W1 = K * tan(w1 / 2.0);
    double W2 = K * tan(w2 / 2.0);
    double W0 = sqrt(W1 * W2);
    double B  = W2 - W1;

    int nsec = 0;
    for (int k = 0; k < N; k++) {
        /* 2) Butterworth prototype pole */
        double complex p = cexp(I * M_PI * (2.0 * k + N + 1) / (2.0 * N));
        if (cimag(p) < -1e-9) continue;          // the conjugate pole gives the conjugate roots

        /* 3) low-pass -> band-pass: both roots of s^2 - p*B*s + W0^2 = 0, each one -> one biquad */
        double complex disc = csqrt(p * p * B * B - 4.0 * W0 * W0);
        double complex roots[2] = { (p * B + disc) / 2.0, (p * B - disc) / 2.0 };

        for (int r = 0; r < 2; r++) {
            double complex s = roots[r];
            if (cimag(s) < 0) s = conj(s);       // same biquad, written with its upper-plane pole

            /* 4) bilinear transform of  B s / (s^2 + c1 s + c0) */
            double c1 = -2.0 * creal(s);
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

typedef struct {
    float b0, b1, b2, a1, a2;
    float w[2];                    // w[idx] = w[n-1], w[idx^1] = w[n-2]
    int   idx;
} biquad_t;

void biquad_init(biquad_t *q, const biquad_d *d)
{
    /* TODO 1: copy the 5 coefficients (cast to float), w[0] = w[1] = 0, idx = 0 */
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
    /* TODO 2: w1 = q->w[q->idx];  w2 = q->w[q->idx ^ 1];
     *         w0 = x - a1*w1 - a2*w2;   y = b0*w0 + b1*w1 + b2*w2;
     *         flip the index:  q->idx ^= 1;  and store w0 in q->w[q->idx]   (it overwrites w[n-2]) */
    float w1 = q->w[q->idx];
    float w2 = q->w[q->idx ^ 1];
    float w0 = x - q->a1 * w1 - q->a2 * w2;
    float y  = q->b0 * w0 + q->b1 * w1 + q->b2 * w2;
    q->idx ^= 1;
    q->w[q->idx] = w0;             // new w[n-1]; the old w[n-1] is now w[n-2]
    return y;
}

float band_process(biquad_t *s, int ns, float x)
{
    /* TODO 3: pass x through s[0], then the result through s[1], ... and return the last output */
    float y = x;
    for (int i = 0; i < ns; i++)
        y = biquad_process(&s[i], y);
    return y;
}

float gain_at(biquad_t *s, int ns, double f)
{
    for (int i = 0; i < ns; i++) { s[i].w[0] = s[i].w[1] = 0; s[i].idx = 0; }
    float peak = 0;
    for (int n = 0; n < 4000; n++) {
        float y = band_process(s, ns, (float)cos(2.0 * M_PI * f / FS * n));
        if (n > 2500 && fabsf(y) > peak) peak = fabsf(y);    // after the transient (IIR rings longer)
    }
    return peak;
}

int main(void)
{
    biquad_d d[4]; biquad_t A[2];
    int ns = design_bandpass(d, 1000.0, 100.0);
    for (int i = 0; i < ns; i++) biquad_init(&A[i], &d[i]);

    /* Test A: impulse response of band A (first 4 outputs) */
    printf("impulse response: ");
    for (int n = 0; n < 4; n++) printf("%.6f ", band_process(A, ns, n == 0 ? 1.0f : 0.0f));
    printf("\n");

    /* Test B: gains of band A */
    double f[] = { 300, 950, 1000, 1050, 1300, 1600, 2000 };
    for (int i = 0; i < 7; i++) {
        float g = gain_at(A, ns, f[i]);
        printf("gain at %4.0f Hz = %.5f  (%.2f dB)\n", f[i], g, 20 * log10(g + 1e-12));
    }
    return 0;
}
