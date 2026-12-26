"""
Analyse tremor-spoon trials. Pure Python (no installs).

  python3 analyze.py                 # reads data/*.csv  (+ spill.csv if present)
  python3 analyze.py demo_data_SIMULATED   # test the pipeline on simulated data

Inputs
  data/<axis>_<f>Hz_mode<m>_t<NN>.csv   from log_trial.sh (100 Hz rows from the firmware)
  spill.csv   (you type it in):  spoon,mode,freq_hz,trial,grams_before,grams_after
              spoon = standard | deep | weighted ; mode = 0..3 (use 0 for passive spoons)

Outputs (results/)
  summary_motion.csv, summary_spill.csv, tremor_left.svg/.png, spill_retained.svg/.png
Metric: tremor left (%) = RMS(bowl tremor angle) / RMS(handle tremor angle) x 100
        (100% = no help; < 100% = better; > 100% = WORSE than no stabiliser)
"""
import csv, glob, math, os, re, subprocess, sys

MODE_NAME = {0: 'OFF', 1: 'REACTIVE', 2: 'PREDICT_FIXED', 3: 'PREDICT_AUTO', 4: 'PREDICT_CAL'}
MODE_COL = {0: '#9e9e9e', 1: '#d9534f', 2: '#f0ad4e', 3: '#2e7d32', 4: '#1f77b4'}
T_CRIT = {1: 12.71, 2: 4.30, 3: 3.18, 4: 2.78, 5: 2.57, 6: 2.45, 7: 2.36, 8: 2.31, 9: 2.26, 10: 2.23,
          12: 2.18, 15: 2.13, 20: 2.09, 30: 2.04}

def tcrit(df):
    keys = sorted(T_CRIT)
    for k in keys:
        if df <= k:
            return T_CRIT[k]
    return 1.96

def mean_ci(xs):
    n = len(xs)
    m = sum(xs) / n
    if n < 2:
        return m, 0.0
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (n - 1))
    return m, tcrit(n - 1) * sd / math.sqrt(n)

def analyse_trial(path):
    rows = []
    with open(path) as f:
        for line in f:
            parts = line.strip().split(',')
            if len(parts) != 12:
                continue
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                pass
    if len(rows) < 200:
        return None
    m = re.search(r'(roll|pitch)_([\d.]+)Hz_mode(\d)_t(\d+)', os.path.basename(path))
    axis, f, mode, trial = m.group(1), float(m.group(2)), int(m.group(3)), int(m.group(4))
    a = 0 if axis == 'roll' else 1
    h = [r[4 + a] for r in rows]
    b = [r[6 + a] for r in rows]
    fe = [r[2 + a] for r in rows]
    tau = [r[10 + a] for r in rows]
    rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
    left = rms(b) / max(rms(h), 1e-9)
    return dict(file=os.path.basename(path), axis=axis, f=f, mode=mode, trial=trial,
                handle_rms_deg=rms(h), bowl_rms_deg=rms(b), tremor_left_pct=100 * left,
                atten_db=20 * math.log10(max(left, 1e-6)), f_tracked=sum(fe) / len(fe),
                tau_ms=sum(tau) / len(tau))

# ---------------------------------------------------------------- tiny SVG charts
def svg_lines(series, title, xlabel, ylabel, path, ymax=None):
    W = H = 900                                   # square: qlmanage converts squares 1:1
    L, R, T, B = 110, 40, 80, 120
    xs = sorted({x for s in series.values() for x, *_ in s})
    ymax = ymax or max(10, max(y + e for s in series.values() for _, y, e, *_ in s) * 1.1)
    X = lambda x: L + (x - xs[0]) / max(xs[-1] - xs[0], 1e-9) * (W - L - R)
    Y = lambda y: H - B - y / ymax * (H - T - B)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="Helvetica">',
         f'<rect width="{W}" height="{H}" fill="white"/>',
         f'<text x="{W/2}" y="45" font-size="28" text-anchor="middle" font-weight="bold">{title}</text>']
    for k in range(0, 6):
        yv = ymax * k / 5
        o.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(yv)}" y2="{Y(yv)}" stroke="#ddd"/>')
        o.append(f'<text x="{L-10}" y="{Y(yv)+7}" font-size="20" text-anchor="end">{yv:.0f}</text>')
    if ymax > 100:
        o.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(100)}" y2="{Y(100)}" stroke="#000" stroke-dasharray="8,6"/>')
        o.append(f'<text x="{W-R-5}" y="{Y(100)-8}" font-size="18" text-anchor="end">100% = no stabiliser</text>')
    for x in xs:
        o.append(f'<text x="{X(x)}" y="{H-B+30}" font-size="20" text-anchor="middle">{x:g}</text>')
    o.append(f'<text x="{W/2}" y="{H-B+70}" font-size="22" text-anchor="middle">{xlabel}</text>')
    o.append(f'<text x="30" y="{H/2}" font-size="22" text-anchor="middle" transform="rotate(-90 30 {H/2})">{ylabel}</text>')
    ly = T + 10
    for i, (name, pts) in enumerate(series.items()):
        col = pts[0][3] if len(pts[0]) > 3 else '#333'
        pts = sorted(pts)
        d = ' '.join(f'{X(x)},{Y(y)}' for x, y, *_ in pts)
        o.append(f'<polyline points="{d}" fill="none" stroke="{col}" stroke-width="4"/>')
        for x, y, e, *_ in pts:
            o.append(f'<line x1="{X(x)}" x2="{X(x)}" y1="{Y(y-e)}" y2="{Y(y+e)}" stroke="{col}" stroke-width="2"/>')
            o.append(f'<circle cx="{X(x)}" cy="{Y(y)}" r="6" fill="{col}"/>')
        o.append(f'<rect x="{L+20}" y="{ly + 34*i - 14}" width="24" height="14" fill="{col}"/>')
        o.append(f'<text x="{L+52}" y="{ly + 34*i}" font-size="20">{name}</text>')
    o.append('</svg>')
    open(path, 'w').write('\n'.join(o))

def svg_bars(groups, title, ylabel, path):
    W = H = 900
    L, R, T, B = 110, 40, 80, 220
    n = len(groups)
    ymax = 100
    bw = (W - L - R) / max(n, 1) * 0.7
    Y = lambda y: H - B - y / ymax * (H - T - B)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="Helvetica">',
         f'<rect width="{W}" height="{H}" fill="white"/>',
         f'<text x="{W/2}" y="45" font-size="28" text-anchor="middle" font-weight="bold">{title}</text>']
    for k in range(0, 6):
        yv = ymax * k / 5
        o.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(yv)}" y2="{Y(yv)}" stroke="#ddd"/>')
        o.append(f'<text x="{L-10}" y="{Y(yv)+7}" font-size="20" text-anchor="end">{yv:.0f}</text>')
    for i, (label, m, e, col) in enumerate(groups):
        cx = L + (i + 0.5) * (W - L - R) / n
        o.append(f'<rect x="{cx-bw/2}" y="{Y(m)}" width="{bw}" height="{Y(0)-Y(m)}" fill="{col}"/>')
        o.append(f'<line x1="{cx}" x2="{cx}" y1="{Y(m-e)}" y2="{Y(min(m+e,100))}" stroke="#000" stroke-width="2"/>')
        o.append(f'<text x="{cx}" y="{Y(m)-10}" font-size="18" text-anchor="middle">{m:.0f}%</text>')
        o.append(f'<text x="{cx}" y="{H-B+20}" font-size="17" text-anchor="end" transform="rotate(-40 {cx} {H-B+20})">{label}</text>')
    o.append(f'<text x="30" y="{H/2}" font-size="22" text-anchor="middle" transform="rotate(-90 30 {H/2})">{ylabel}</text>')
    o.append('</svg>')
    open(path, 'w').write('\n'.join(o))

def to_png(svg):
    try:
        subprocess.run(['qlmanage', '-t', '-s', '1600', '-o', os.path.dirname(svg), svg],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
        src = svg + '.png'
        if os.path.exists(src):
            os.replace(src, svg[:-4] + '.png')
    except Exception:
        pass

# ---------------------------------------------------------------- main
if __name__ == '__main__':
    root = sys.argv[1] if len(sys.argv) > 1 else '.'
    data_dir = os.path.join(root, 'data')
    res = os.path.join(root, 'results')
    os.makedirs(res, exist_ok=True)
    trials = [t for t in (analyse_trial(p) for p in sorted(glob.glob(os.path.join(data_dir, '*.csv')))) if t]
    if trials:
        with open(os.path.join(res, 'per_trial_motion.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(trials[0].keys())); w.writeheader(); w.writerows(trials)
        print(f"\n{len(trials)} motion trials. Tremor left on the bowl (mean +- 95% CI):")
        axes = sorted({t['axis'] for t in trials})
        out_rows = []
        for ax in axes:
            series = {}
            freqs = sorted({t['f'] for t in trials if t['axis'] == ax})
            print(f"\n  {ax.upper()}  " + ''.join(f"{f:>16g}Hz" for f in freqs))
            for mode in sorted({t['mode'] for t in trials}):
                line = f"  {MODE_NAME[mode]:14s}"
                pts = []
                for fq in freqs:
                    xs = [t['tremor_left_pct'] for t in trials if t['axis'] == ax and t['mode'] == mode and t['f'] == fq]
                    if xs:
                        m, e = mean_ci(xs)
                        line += f"{m:>10.0f}% +-{e:<4.0f}"
                        pts.append((fq, m, e, MODE_COL[mode]))
                        out_rows.append(dict(axis=ax, mode=MODE_NAME[mode], freq_hz=fq, n=len(xs),
                                             tremor_left_pct=round(m, 1), ci95=round(e, 1)))
                    else:
                        line += f"{'-':>17}"
                print(line)
                if pts:
                    series[MODE_NAME[mode]] = pts
            svg = os.path.join(res, f'tremor_left_{ax}.svg')
            svg_lines(series, f'Tremor left on the bowl ({ax})', 'Tremor frequency (Hz)',
                      'Tremor left (% of handle tremor)', svg)
            to_png(svg)
        with open(os.path.join(res, 'summary_motion.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(out_rows[0].keys())); w.writeheader(); w.writerows(out_rows)
    else:
        print("No motion trials found in", data_dir)

    sp = os.path.join(root, 'spill.csv')
    if os.path.exists(sp):
        groups = {}
        with open(sp) as f:
            for r in csv.DictReader(f):
                key = (r['spoon'], int(r['mode']), float(r['freq_hz']))
                before, after = float(r['grams_before']), float(r['grams_after'])
                groups.setdefault(key, []).append(100 * after / before)
        bars, rows = [], []
        print("\nFood retained on the spoon (mean +- 95% CI):")
        for (spoon, mode, fq), xs in sorted(groups.items(), key=lambda kv: (kv[0][2], kv[0][0], kv[0][1])):
            m, e = mean_ci(xs)
            label = f"{spoon} {MODE_NAME[mode] if spoon not in ('weighted',) else ''} {fq:g}Hz".replace('  ', ' ')
            print(f"  {label:34s} {m:5.1f}% +- {e:.1f}  (n={len(xs)})")
            bars.append((label, m, e, MODE_COL[mode] if spoon != 'weighted' else '#5b7db1'))
            rows.append(dict(spoon=spoon, mode=MODE_NAME[mode], freq_hz=fq, n=len(xs), retained_pct=round(m, 1), ci95=round(e, 1)))
        with open(os.path.join(res, 'summary_spill.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        svg = os.path.join(res, 'spill_retained.svg')
        svg_bars(bars, 'Food kept on the spoon', '% of food retained', svg)
        to_png(svg)
    print("\nResults in", os.path.abspath(res))
