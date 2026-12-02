/*
 * STEP 3 - Run the FIR sample by sample with a CIRCULAR BUFFER (REQ-AUD-04/06).
 * PC test: gcc fir_step3.c -lm -o fir3 && ./fir3
 * Copy your design() and h[] from step 2 into the marked place (or keep this file next to it).
 *
 * Difference equation:  y[n] = sum_{k=0}^{M} h[k] * x[n-k]      (M+1 = 353 MACs per sample)
 *
 * Circular buffer trick (no shifting, no % in the loop):
 *   - keep ONE index 'idx' that moves BACK one slot per new sample (wraps at 0)
 *   - write the new sample at buf[idx] AND at buf[idx + TAPS]  (buffer has 2*TAPS floats)
 *   - then buf[idx], buf[idx+1], ... buf[idx+TAPS-1] = x[n], x[n-1], ... x[n-TAPS+1] in order
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
 
#define FS    16000.0
#define M     352
#define TAPS  (M + 1)
#define NB    2
static const double F_LO[NB] = { 950.0, 1550.0 };
static const double F_HI[NB] = { 1050.0, 1650.0 };
 
float h[TAPS];                       // coefficients as float (that is what the Pico will use)
 
/* ---- paste your step 2 design here, but store into float h[] ---- */
void design(void)
{
    /* TODO 0: same as step 2, with  h[n] = (float)(hd * window); */
    for (int n = 0; n <= M; n++) {
        double m  = n - M / 2.0;
        double hd = 0.0;
        for (int b = 0; b < NB; b++) {
            double w1 = 2.0 * M_PI * F_LO[b] / FS;
            double w2 = 2.0 * M_PI * F_HI[b] / FS;
            if (m == 0.0)
                hd += (w2 - w1) / M_PI;
            else
                hd += (sin(w2 * m) - sin(w1 * m)) / (M_PI * m);
        }
        double window = 0.54 - 0.46 * cos(2.0 * M_PI * n / M);
        h[n] = (float)(hd * window);
    }
}
 
typedef struct {
    float buf[2 * TAPS];             // the circular buffer, stored twice
    int   idx;                       // where the newest sample lives
} fir_t;
 
void fir_reset(fir_t *f)
{
    /* TODO 1: clear buf[] to zero and set idx = 0 */
    memset(f->buf, 0, sizeof(f->buf));
    f->idx = 0;
}
 
float fir_process(fir_t *f, float x)
{
    /* TODO 2: move idx back one slot:  if idx == 0 -> TAPS-1, else idx-1 */
    /* TODO 3: store x at buf[idx] and at buf[idx + TAPS] */
    /* TODO 4: y = sum over k=0..M of h[k] * buf[idx + k]   (the 353 MACs) and return y */
    f->idx = (f->idx == 0) ? (TAPS - 1) : (f->idx - 1);

    f->buf[f->idx]        = x;
    f->buf[f->idx + TAPS] = x;

    const float *xp = &f->buf[f->idx];   // xp[k] = x[n-k]
    float y = 0.0f;
    for (int k = 0; k < TAPS; k++)
        y += h[k] * xp[k];
    return y;
}
 
/* Feed a cosine of frequency f for 2000 samples, return the steady-state output amplitude */
float gain_at(double f)
{
    fir_t fir; fir_reset(&fir);
    float peak = 0;
    for (int n = 0; n < 2000; n++) {
        float y = fir_process(&fir, (float)cos(2.0 * M_PI * f / FS * n));
        if (n > 1000 && fabsf(y) > peak) peak = fabsf(y);    // after the transient
    }
    return peak;
}
 
int main(void)
{
    design();
 
    /* Test A: impulse in -> the output must be h[0], h[1], h[2] ... */
    fir_t fir; fir_reset(&fir);
    printf("impulse response: ");
    for (int n = 0; n < 4; n++) printf("%.6f ", fir_process(&fir, n == 0 ? 1.0f : 0.0f));
    printf("  (h[0..3] = %.6f %.6f %.6f %.6f)\n", h[0], h[1], h[2], h[3]);
    /* run until the peak of the impulse response comes out */
    float y = 0; for (int n = 4; n <= M / 2; n++) y = fir_process(&fir, 0.0f);
    printf("output at n = M/2 = %d: %.6f  (must be h[M/2] = %.6f -> group delay %d samples)\n",
           M / 2, y, h[M / 2], M / 2);
 
    /* Test B: gains. Compare with your step 2 table */
    double fs_[] = { 300, 1000, 1300, 1600, 2000 };
    for (int i = 0; i < 5; i++)
        printf("gain at %4.0f Hz = %.5f  (%.2f dB)\n", fs_[i], gain_at(fs_[i]), 20 * log10(gain_at(fs_[i]) + 1e-12));
    return 0;
}
 