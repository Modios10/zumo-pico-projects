# Test captures

Each capture is a pair: `name.csv` (the FFT the Pico sent, `f_hz,db`) and `name.png` (its plot).
Plot any of them with `python3 fft_plot.py --plot <name>` from the `DSP_microphone` folder.

| Folder | What is in it |
|---|---|
| `01_no_noise/` | Spectra before adding noise: silence (`before_noise`), 1000 Hz tone (`before_toneA`), 1600 Hz tone (`before_toneB`) |
| `02_noise/` | Spectra with the injected noise (AWGN + NoiseX-92): noise only (`noise1`, `noise2`), each tone with noise (`noise_toneA`, `noise_toneB`), and per-SNR captures (`noise_A5`, `noise_A-5`, `noise_B5`, `noise_B-5`) |
| `03_filters/` | Spectra after the FIR / IIR filters (`filters`, `filters2_*`: `0db`, `5db`, `A0db`, `B0db`) |
| `04_hit_rate/` | Detection hit rate of raw / FIR / IIR (`hitrate.csv`) and its curve (`hitrate_curve.png`) |

## Hit rate (`04_hit_rate/hitrate.csv`)

| Tone | Noise | Raw | FIR | IIR |
|---|---|---|---|---|
| A (1000 Hz) | OFF | 100.0 % | 100.0 % | 100.0 % |
| B (1600 Hz) | OFF | 99.5 % | 100.0 % | 99.5 % |
| A (1000 Hz) | 0 dB | 97.0 % | 99.5 % | 98.5 % |
| B (1600 Hz) | 0 dB | 100.0 % | 100.0 % | 100.0 % |
| A (1000 Hz) | −5 dB | 69.3 % | 91.6 % | 86.3 % |
| B (1600 Hz) | −5 dB | 93.3 % | 98.5 % | 98.5 % |
