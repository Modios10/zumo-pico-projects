#ifndef NOISE_H
#define NOISE_H
float noise_mix(void);                          // AWGN + factory1 + volvo, power = 1
float sigma_for_snr(float A, float snr_db);     // noise amplitude for tone amplitude A and a given SNR
#endif
 