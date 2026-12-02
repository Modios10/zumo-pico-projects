#!/usr/bin/env python3
"""
plot_fft_serial.py - asks the Pico for an FFT over USB and plots it.

  pip install pyserial matplotlib
  python fft_plot.py                          (plots the files in CSV_FILES)
  python fft_plot.py COM8 baseline            (asks the Pico, saves baseline.csv)
  python fft_plot.py COM8 noise10dB           (asks the Pico, saves noise10dB.csv)
  python fft_plot.py --plot baseline noise10dB   (overlays saved captures)

IMPORTANT: close the VS Code serial monitor first. Only one program can use
the COM port at a time.

Protocol with the Pico:
  PC  -> Pico : the character 'f'
  Pico -> PC  : FFT_BEGIN
                f_hz,db            <- header: names of the columns
                0.00,12.3          <- one line per frequency
                15.63,11.8
                ...
                FFT_END
"""
import csv, os, sys

# ---- PUT YOUR CSV FILES HERE, then just run:  python3 fft_plot.py ----
# Names are looked up inside "tests" and its subfolders. ".csv" is optional.
# A subfolder can be given to save a new capture there, e.g. '03_filters/test1'.
# Several files = several curves on the same plot.
CSV_FILES = ['before_toneA.csv', 'noise_toneA.csv']

HERE  = os.path.dirname(os.path.abspath(__file__))
TESTS = os.path.join(HERE, 'tests')          # all CSVs and PNGs live here

def csv_path(name):
    if name.lower().endswith('.csv'):
        name = name[:-4]
    if os.path.isabs(name):
        return name + '.csv'
    direct = os.path.join(TESTS, name + '.csv')
    if os.path.exists(direct):
        return direct
    target = os.path.basename(name) + '.csv'
    for root, _, files in os.walk(TESTS):        # search the experiment subfolders
        if target in files:
            return os.path.join(root, target)
    return direct                                # new file: tests/<name>.csv

def read_capture(port, baud=115200, timeout=10):
    import serial                      # pyserial
    with serial.Serial(port, baud, timeout=1) as s:
        s.reset_input_buffer()
        s.write(b'f')                  # <- the Pico runs ONE FFT now
        lines, inside, waited = [], False, 0
        while waited < timeout:
            raw = s.readline().decode(errors='ignore').strip()
            if not raw:
                waited += 1
                continue
            if raw == 'FFT_BEGIN':
                inside = True
            elif raw == 'FFT_END':
                return lines
            elif inside:
                lines.append(raw)
    raise RuntimeError('FFT_END not received: is the Pico running and is the monitor closed?')

def save(lines, name):
    path = csv_path(name)
    os.makedirs(os.path.dirname(path), exist_ok=True)    # create tests/ if missing
    with open(path, 'w', newline='') as f:
        f.write('\n'.join(lines) + '\n')
    print('saved', path, '(%d lines)' % (len(lines) - 1))

def load(name):
    path = csv_path(name)
    if not os.path.exists(path):
        sys.exit('File not found: %s  (capture it first, or fix CSV_FILES)' % path)
    with open(path) as f:
        rows = [r for r in csv.reader(f) if r]          # skip empty lines
    return rows[0], [[float(v) for v in r] for r in rows[1:]]

def plot(names, tones=(1000, 1600), fmax=4000, save_png=False):
    import matplotlib.pyplot as plt
    plt.figure(figsize=(10, 5))
    for name in names:
        head, data = load(name)
        f = [r[0] for r in data]
        for c in range(1, len(head)):                    # one curve per column
            label = name if len(head) == 2 else '%s: %s' % (name, head[c])
            plt.plot(f, [r[c] for r in data], lw=0.9, label=label)
    for t in tones:
        plt.axvline(t, color='g', ls='--', lw=0.8)
    plt.axvspan(1200, 1400, color='r', alpha=0.08)
    plt.xlim(0, fmax)
    plt.xlabel('Frequency (Hz)'); plt.ylabel('Magnitude (dB)')
    plt.grid(alpha=0.3); plt.legend(); plt.tight_layout()
    if save_png:                                 # only after a new capture
        stems = [os.path.basename(csv_path(n))[:-4] for n in names]
        png = os.path.join(os.path.dirname(csv_path(names[0])), '_'.join(stems) + '.png')   # next to the CSV
        plt.savefig(png, dpi=150)
        print('saved', png)
    plt.show()

if __name__ == '__main__':
    if len(sys.argv) >= 3 and sys.argv[1] == '--plot':
        plot(sys.argv[2:])                       # files given on the command line
    elif len(sys.argv) == 3:
        save(read_capture(sys.argv[1]), sys.argv[2])
        plot([sys.argv[2]], save_png=True)       # capture from the Pico, then plot + PNG
    elif len(sys.argv) == 1 and CSV_FILES:
        plot(CSV_FILES)                          # no arguments: plot CSV_FILES
    else:
        print(__doc__)
