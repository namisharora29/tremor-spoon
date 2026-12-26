"""Creates demo_data_SIMULATED/ from the simulator, ONLY to test analyze.py. Never submit these numbers."""
import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim'))
import tremor_sim as S

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'demo_data_SIMULATED')
os.makedirs(os.path.join(out, 'data'), exist_ok=True)
skw = dict(dead_ms=25, lag_ms=15, max_dps=600, frame_hz=50)
base_table = S.DelayTable(); S.calibrate(lambda: S.Servo(**skw), base_table)
for f in [4, 6, 8]:
    for mode in [0, 1, 2, 3]:
        for trial in [1, 2, 3]:
            random.seed(100 * f + 10 * mode + trial)
            servo = S.Servo(**skw); est = S.AxisEstimator()
            tb = S.DelayTable(); tb.tau, tb.gain = list(base_table.tau), list(base_table.gain)
            st = {'ph': random.random() * 6.28}; prev_h = None; prev_pos = 0.0
            bowl_i = bowl_h = bowl_in = 0.0
            lam = math.exp(-S.DT * S.TWO_PI * 1.5); rc = 1 / (S.TWO_PI * 1.5); hpA = rc / (rc + S.DT)
            rows = []
            for n in range(int(24 * S.FS)):
                t = n * S.DT
                vol, trem = S.hand(t, f * (1 + random.gauss(0, 0.0005)), 4.0, st)
                h = vol + trem
                prev_h = h if prev_h is None else prev_h
                g = (h - prev_h) / S.DT + random.gauss(0, 1.5); prev_h = h
                est.update(g)
                if mode == 0: cmd = 0.0
                elif mode == 1: cmd = -est.ang
                elif mode == 2: cmd = -est.predict(0.030)
                else:
                    tau, gg = tb.lookup(est.freq_hz()); cmd = -est.predict(tau) / gg
                cmd = max(-30, min(30, cmd))
                pos = servo.step(cmd)
                rel = (pos - prev_pos) / S.DT; prev_pos = pos
                if mode == 3: tb.online(est.freq_hz(), est.phi, cmd, rel)
                bowl_rate = g + rel
                bowl_i = lam * bowl_i + bowl_rate * S.DT
                bowl_h = hpA * (bowl_h + bowl_i - bowl_in); bowl_in = bowl_i
                if t > 4 and n % 5 == 0:
                    tau_now = tb.lookup(est.freq_hz())[0] * 1000 if mode == 3 else 30
                    rows.append(f"{int(t*1000)},{mode},0,{est.freq_hz():.2f},0,{est.ang:.3f},0,{bowl_h:.3f},0,{cmd:.2f},0,{tau_now:.0f}")
            open(os.path.join(out, 'data', f'pitch_{f}Hz_mode{mode}_t{trial:02d}.csv'), 'w').write('\n'.join(rows) + '\n')
with open(os.path.join(out, 'spill.csv'), 'w') as fh:
    fh.write('spoon,mode,freq_hz,trial,grams_before,grams_after\n')
    random.seed(7)
    for spoon, mode, keep in [('standard', 0, 55), ('standard', 1, 40), ('standard', 3, 85), ('deep', 0, 75), ('deep', 3, 93), ('weighted', 0, 62)]:
        for t in range(1, 6):
            fh.write(f"{spoon},{mode},6,{t},10.0,{max(0, min(10, keep/10 + random.gauss(0, 0.5))):.2f}\n")
print('demo data written to', out)
