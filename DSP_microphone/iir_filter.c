/*
 * STEP 4 - IIR band-pass design (REQ-AUD-05): Butterworth -> band-pass -> bilinear.
 * PC test: gcc iir_step4.c -lm -o iir4 && ./iir4
 * No black-box functions: every number comes from a formula you write here.
 *
 * We design ONE band-pass centred at f0 with bandwidth BW (do 1000 Hz and 1600 Hz, BW = 100 Hz).
 * Prototype: Butterworth low-pass of order N = 2, cut-off 1 rad/s.
 *
 * Recipe (K = 2*Fs):
 *  1) PRE-WARP the band edges (the bilinear transform squeezes frequencies, we undo it in advance)
 *       w1 = 2*pi*(f0 - BW/2)/Fs      W1 = K*tan(w1/2)
 *       w2 = 2*pi*(f0 + BW/2)/Fs      W2 = K*tan(w2/2)
 *       W0 = sqrt(W1*W2)   (analog centre)       B = W2 - W1   (analog bandwidth)
 *  2) PROTOTYPE POLES:  p_k = exp( j*pi*(2k + N + 1) / (2N) ),  k = 0..N-1   (left half-plane, |p| = 1)
 *  3) LOW-PASS -> BAND-PASS: every prototype pole p becomes the two roots of
 *       s^2 - p*B*s + W0^2 = 0        s = ( p*B +- sqrt(p^2 B^2 - 4 W0^2) ) / 2
 *     (order doubles: N = 2 -> 4 poles -> 2 biquads per band)
 *  4) BILINEAR  s = K*(1 - z^-1)/(1 + z^-1).  A section  H(s) = B s / (s^2 + c1 s + c0)
 *     with c1 = -2 Re(s), c0 = |s|^2  (s and its conjugate together) becomes, with D0 = K^2 + c1 K + c0:
 *       b0 =  B K / D0      b1 = 0      b2 = -B K / D0
 *       a1 = (2 c0 - 2 K^2) / D0        a2 = (K^2 - c1 K + c0) / D0
 *       H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2)
 *  5) POLE CHECK: digital pole z = (K + s)/(K - s). Stable only if |z| < 1.
 */
#include <stdio.h>
#include <math.h>
#include <complex.h>

#define FS 16000.0
#define N  2

typedef struct { double b0, b1, b2, a1, a2; } biquad_t;

/* returns the number of biquads written (should be N = 2) */
int design_bandpass(biquad_t *sec, double f0, double bw)
{
    const double K = 2.0 * FS;
    double W0 = 0, B = 0;
    /* TODO 1: pre-warp -> compute W1, W2, then W0 and B (step 1 of the recipe) */
    double w1 = 2.0 * M_PI * (f0 - bw / 2.0) / FS;
    double w2 = 2.0 * M_PI * (f0 + bw / 2.0) / FS;
    double W1 = K * tan(w1 / 2.0);
    double W2 = K * tan(w2 / 2.0);
    W0 = sqrt(W1 * W2);
    B  = W2 - W1;
    printf("[f0=%.0f] W1=%.2f W2=%.2f W0=%.2f B=%.2f rad/s\n", f0, W1, W2, W0, B);

    int nsec = 0;
    for (int k = 0; k < N; k++) {
        double complex p = 0;
        /* TODO 2: prototype pole p = cexp(I*M_PI*(2k+N+1)/(2N)) */
        p = cexp(I * M_PI * (2.0 * k + N + 1) / (2.0 * N));

        if (cimag(p) < -1e-9) continue;      // skip the conjugate half: we take only the upper-plane poles

        /* TODO 3: roots of s^2 - p*B*s + W0^2 = 0  (use csqrt). Keep the root with positive imaginary part
         *         (for N = 2 each p gives 2 roots; each root in the upper half-plane -> one biquad) */
        /* The upper pole p gives two roots: one in the upper half-plane and one in the lower one.
         * The roots of the skipped conjugate pole p* are their conjugates, so the 4 band-pass poles
         * are {r+, r+*, r-, r-*}. Each root, flipped to the upper half-plane, + its conjugate = 1 biquad. */
        double complex disc = csqrt(p * p * B * B - 4.0 * W0 * W0);
        double complex roots[2] = { (p * B + disc) / 2.0, (p * B - disc) / 2.0 };

        for (int r = 0; r < 2; r++) {
            double complex s = roots[r];
            if (cimag(s) < 0) s = conj(s);   // same biquad, written with its upper-plane pole

            /* TODO 4: c1 = -2 Re(s), c0 = |s|^2, D0, then b0 b1 b2 a1 a2 (step 4), store in sec[nsec++] */
            double c1 = -2.0 * creal(s);
            double c0 = creal(s) * creal(s) + cimag(s) * cimag(s);
            double D0 = K * K + c1 * K + c0;

            biquad_t *q = &sec[nsec++];
            q->b0 =  B * K / D0;
            q->b1 =  0.0;
            q->b2 = -B * K / D0;
            q->a1 = (2.0 * c0 - 2.0 * K * K) / D0;
            q->a2 = (K * K - c1 * K + c0) / D0;

            /* TODO 5: pole check: z = (K + s)/(K - s), print |z| */
            double complex z = (K + s) / (K - s);
            printf("  s = %10.2f %+10.2fj  ->  z = %.6f %+.6fj   |z| = %.6f  %s\n",
                   creal(s), cimag(s), creal(z), cimag(z), cabs(z),
                   cabs(z) < 1.0 ? "stable" : "UNSTABLE!");
        }
    }
    return nsec;
}

/* |H(f)| in dB of the cascade of biquads, straight from H(z) at z = e^{jw} */
double mag_db(const biquad_t *sec, int ns, double f)
{
    double complex z1 = cexp(-I * 2.0 * M_PI * f / FS), z2 = z1 * z1, H = 1.0;
    for (int i = 0; i < ns; i++)
        H *= (sec[i].b0 + sec[i].b1 * z1 + sec[i].b2 * z2) / (1.0 + sec[i].a1 * z1 + sec[i].a2 * z2);
    return 20.0 * log10(cabs(H) + 1e-12);
}

int main(void)
{
    biquad_t A[4], Bq[4];
    int na = design_bandpass(A, 1000.0, 100.0);
    int nb = design_bandpass(Bq, 1600.0, 100.0);
    printf("sections: %d and %d\n", na, nb);
    for (int i = 0; i < na; i++) printf("A%d: b0=%.6f b2=%.6f a1=%.6f a2=%.6f\n", i, A[i].b0, A[i].b2, A[i].a1, A[i].a2);
    double f[] = { 300, 950, 1000, 1050, 1300, 1600, 2000 };
    for (int i = 0; i < 7; i++)
        printf("%5.0f Hz:  band A %7.2f dB   band B %7.2f dB\n", f[i], mag_db(A, na, f[i]), mag_db(Bq, nb, f[i]));
    return 0;
}
