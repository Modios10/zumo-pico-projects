/*
 * fir.h - multi-band FIR (REQ-AUD-04): passes 1000 Hz and 1600 Hz (+-50 Hz each).
 * Window method (Hamming), order 352 -> 353 taps, group delay 176 samples (11 ms).
 */
#ifndef FIR_H
#define FIR_H

#define FIR_M     352                 // order (dF = 3.3 * Fs / M = 150 Hz)
#define FIR_TAPS  (FIR_M + 1)

typedef struct {
    float buf[2 * FIR_TAPS];          // circular buffer, stored twice
    int   idx;                        // where the newest sample lives
} fir_t;

void  design_fir(void);               // compute the 353 coefficients h[] (call once)
void  fir_reset(fir_t *f);            // clear the delay line
float fir_process(fir_t *f, float x); // one sample in -> one sample out

#endif
