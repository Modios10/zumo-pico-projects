/*
 * STEP 2 - Multi-band FIR design (REQ-AUD-04), window method.
 * Runs on your PC (gcc fir_step2.c -lm -o fir2 && ./fir2) so you can check the
 * numbers BEFORE putting anything on the Pico. Fill in the 4 TODOs.
 *
 * Idea: the filter must let through ONLY 1000 Hz and 1600 Hz (+-50 Hz each).
 *   1) ideal impulse response of ONE band-pass = difference of two ideal low-passes
 *        hd[m] = ( sin(w2*m) - sin(w1*m) ) / (pi*m),   m = n - M/2,  w = 2*pi*f/Fs
 *        (at m = 0 the limit is (w2 - w1)/pi)
 *   2) two bands -> just ADD the two ideal responses
 *   3) cut it to M+1 samples and multiply by a Hamming window
 *        w[n] = 0.54 - 0.46*cos(2*pi*n/M)
 */
#include <stdio.h>
#include <math.h>

#define FS     16000.0
#define M      352            // order -> M+1 = 353 taps.  TODO 1 tells you why 352
#define NB     2
static const double F_LO[NB] = { 950.0, 1550.0 };    // pass-band edges (tone -50 Hz)
static const double F_HI[NB] = { 1050.0, 1650.0 };   // pass-band edges (tone +50 Hz)

double h[M + 1];

/* TODO 1 (on paper, goes in your report): with the Hamming window the transition width is
 *   dF = 3.3 * Fs / M.  The closest edge to the other tone is 1050 -> 1550 Hz (500 Hz apart),
 *   but we want a clean transition of about 150 Hz around each band.  Solve M = 3.3*Fs/dF
 *   for dF = 150 Hz.  Write the result here: M = 352  (it should round to 352, even so
 *   the delay M/2 is a whole number of samples). Group delay = M/2 / Fs = 11 ms.
 *
 *   M = 3.3 * 16000 / 150 = 52800 / 150 = 352  (already even -> M/2 = 176 samples)
 *   Group delay = 176 / 16000 = 0.011 s = 11 ms
 */

void design(void)
{
    for (int n = 0; n <= M; n++) {
        double m  = n - M / 2.0;
        double hd = 0.0;
        for (int b = 0; b < NB; b++) {
            double w1 = 2.0 * M_PI * F_LO[b] / FS;
            double w2 = 2.0 * M_PI * F_HI[b] / FS;
            /* TODO 2: add to hd the ideal band-pass b.
             *         Two cases: m == 0  and  m != 0  (see the formulas above). */
            if (m == 0.0)
                hd += (w2 - w1) / M_PI;
            else
                hd += (sin(w2 * m) - sin(w1 * m)) / (M_PI * m);
        }
        /* TODO 3: window.  h[n] = hd * (Hamming window at n) */
        double win = 0.54 - 0.46 * cos(2.0 * M_PI * n / M);
        h[n] = hd * win;
    }
}

/* |H(f)| in dB by brute force: H(f) = sum h[n] e^{-j 2 pi f n / Fs} */
double mag_db(double f)
{
    double re = 0, im = 0;
    for (int n = 0; n <= M; n++) {
        /* TODO 4: accumulate re += h[n]*cos(...), im -= h[n]*sin(...) with w = 2*pi*f/FS */
        double w = 2.0 * M_PI * f / FS;
        re += h[n] * cos(w * n);
        im -= h[n] * sin(w * n);
    }
    return 20.0 * log10(sqrt(re * re + im * im) + 1e-12);
}

int main(void)
{
    design();
    printf("h[M/2]  = %.6f\n", h[M / 2]);
    printf("h[0]    = %.6f   h[M] = %.6f   (must be equal: linear phase)\n", h[0], h[M]);
    double sum = 0; for (int n = 0; n <= M; n++) sum += h[n];
    printf("sum h   = %.6f\n", sum);
    double fs_[] = { 300, 800, 1000, 1300, 1600, 2000, 3000, 6000 };
    for (int i = 0; i < 8; i++) printf("|H(%4.0f Hz)| = %7.2f dB\n", fs_[i], mag_db(fs_[i]));
    return 0;
}
