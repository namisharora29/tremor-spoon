"""
Experiment 1 analysis: servo delay vs frequency.
  1. Copy the CSV lines DelayTest prints in Serial Monitor into a text file, e.g. delay_runs.csv
     (headers and '#' lines can stay -- they're skipped).
  2. python3 delay_analysis.py delay_runs.csv
Outputs: table (mean +- 95% CI per servo and frequency), predicted break-even frequency,
         results/delay_tau.svg/.png
"""
import math, os, sys
from analyze import mean_ci, svg_lines, to_png

COLS = ['#d9534f', '#1f77b4', '#2e7d32', '#f0ad4e', '#9467bd']

def load(path):
    rows = []
    for line in open(path):
        p = line.strip().split(',')
        if len(p) != 8 or not p[0].isdigit():
            continue
        rows.append(dict(run=int(p[0]), servo=p[1], f=float(p[2]), amp=float(p[3]), lag=float(p[4]),
                         tau=float(p[5]), gain=float(p[6])))
    return rows

if __name__ == '__main__':
    path = sys.argv[1] if len(sys.argv) > 1 else 'delay_runs.csv'
    rows = load(path)
    if not rows:
        sys.exit(f"No data lines found in {path}")
    res = os.path.join(os.path.dirname(os.path.abspath(path)), 'results')
    os.makedirs(res, exist_ok=True)
    series = {}
    for si, (servo, amp) in enumerate(sorted({(r['servo'], r['amp']) for r in rows})):
        sub = [r for r in rows if r['servo'] == servo and r['amp'] == amp]
        runs = len({r['run'] for r in sub})
        print(f"\nServo {servo}, {amp:g} deg test, {runs} runs")
        print(f"{'Hz':>4} {'delay ms':>14} {'gain':>12} {'phase lag':>10}")
        pts = []
        taus_tremor = []
        for f in sorted({r['f'] for r in sub}):
            t = [r['tau'] for r in sub if r['f'] == f]
            g = [r['gain'] for r in sub if r['f'] == f]
            lg = [r['lag'] for r in sub if r['f'] == f]
            mt, et = mean_ci(t); mg, eg = mean_ci(g); ml, _ = mean_ci(lg)
            print(f"{f:>4g} {mt:>8.1f} +-{et:<4.1f} {mg:>6.2f} +-{eg:<4.2f} {ml:>8.0f} deg")
            pts.append((f, mt, et, COLS[si % len(COLS)]))
            if 3 <= f <= 8:
                taus_tremor.extend(t)
        m, e = mean_ci(taus_tremor)
        print(f"  average delay at 3-8 Hz: {m:.1f} +- {e:.1f} ms  ->  predicted break-even f* = 1/(6*tau) = {1000/(6*m):.1f} Hz")
        print(f"  meaning: a REACTIVE stabiliser with this servo should make tremor WORSE above ~{1000/(6*m):.1f} Hz")
        series[f"servo {servo} ({amp:g} deg)"] = pts
    svg = os.path.join(res, 'delay_tau.svg')
    svg_lines(series, 'How late does the servo move?', 'Test frequency (Hz)', 'Delay (ms)', svg)
    to_png(svg)
    print("\nchart:", svg[:-4] + '.png')
