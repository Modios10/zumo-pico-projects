/*
 * iir.h - Butterworth IIR band-pass (REQ-AUD-05/06), biquads in Direct Form II.
 * Prototype order 2 -> 2 biquads per band.
 */
#ifndef IIR_H
#define IIR_H

#define IIR_ORDER  2                  // prototype order = biquads per band

typedef struct { double b0, b1, b2, a1, a2; } biquad_d;   // design (double)

typedef struct {
    float b0, b1, b2, a1, a2;
    float w[2];                       // w[idx] = w[n-1], w[idx^1] = w[n-2]
    int   idx;
} biquad_t;                           // run (float)

int   design_bandpass(biquad_d *sec, double f0, double bw);   // returns the number of biquads
void  biquad_init(biquad_t *q, const biquad_d *d);
float biquad_process(biquad_t *q, float x);
float band_process(biquad_t *s, int ns, float x);           // cascade of ns biquads

#endif
