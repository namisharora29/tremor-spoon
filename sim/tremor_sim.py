"""
Tremor spoon simulation -- the SAME algorithm as firmware/TremorSpoon/TremorSpoon.ino, in Python.

Why: prove the idea (and tune it) before building. Pure Python, no installs:
    python3 tremor_sim.py

Models
  hand  : voluntary slow motion (0.3 Hz, +/-15 deg) + tremor at f (with 2nd harmonic, drifting
          frequency and amplitude) + gyro noise
  servo : dead time + first-order lag + speed limit  (what makes cheap spoons late)
  modes : OFF, REACTIVE (what DIY spoons do), PREDICT_FIXED (prediction with a fixed delay guess),
          PREDICT_AUTO (prediction + self-calibrated delay table)  <- the invention
Metric: tremor left on the bowl = RMS(bowl tremor angle) / RMS(handle tremor angle)
"""
import math, random, cmath

FS = 500.0
DT = 1.0 / FS
TWO_PI = 2 * math.pi

# ---------------------------------------------------------------- algorithm (mirrors firmware)
class AxisEstimator:
    """Gyro -> leaky integral (HPF1) -> HPF2 = tremor-band angle.
    Band-passed copy -> WFLC frequency tracker. 2-harmonic FLC models the tremor angle;
    predict() undoes both high-pass phase shifts and looks tau seconds ahead."""
    HP_FC = 1.5            # Hz, each of 2 high-pass stages (rejects voluntary motion < ~1 Hz)
    BP_FC = 2.5            # Hz, extra high-pass for the frequency tracker only
    LP_FC = 25.0           # Hz, low-pass for the frequency tracker only
    MU0 = 4e-5             # WFLC frequency adaptation (normalised input)
    MU1 = 0.01             # WFLC weight adaptation
    MU_FLC = 0.012         # FLC amplitude adaptation
    F_MIN, F_MAX = 2.5, 13.0
    HARM = 2

    def __init__(self):
        self.lam = math.exp(-DT * TWO_PI * self.HP_FC)
        rc = 1 / (TWO_PI * self.HP_FC); self.hp_a = rc / (rc + DT)
        rc2 = 1 / (TWO_PI * self.BP_FC); self.bp_a = rc2 / (rc2 + DT)
        self.lp_a = math.exp(-DT * TWO_PI * self.LP_FC)
        self.i1 = 0.0; self.h2 = 0.0; self.h2_in = 0.0
        self.b3 = 0.0; self.b3_in = 0.0; self.lp = 0.0
        self.ang = 0.0
        self.rms = 1.0
        self.w = TWO_PI * 5.0 / FS
        self.phi = 0.0
        self.a1 = self.b1 = self.bias = 0.0
        self.c = [0.0] * self.HARM
        self.d = [0.0] * self.HARM

    def update(self, gyro_dps):
        self.i1 = self.lam * self.i1 + gyro_dps * DT                 # integral + HPF #1
        self.h2 = self.hp_a * (self.h2 + self.i1 - self.h2_in); self.h2_in = self.i1   # HPF #2
        x = self.ang = self.h2
        self.b3 = self.bp_a * (self.b3 + x - self.b3_in); self.b3_in = x             # tracker band-pass
        self.lp = self.lp_a * self.lp + (1 - self.lp_a) * self.b3
        self.rms = 0.998 * self.rms + 0.002 * self.lp * self.lp
        s = self.lp / max(math.sqrt(self.rms), 0.05)
        sp, cp = math.sin(self.phi), math.cos(self.phi)
        e = s - (self.a1 * sp + self.b1 * cp) - self.bias
        self.w += 2 * self.MU0 * e * (self.a1 * cp - self.b1 * sp)
        self.w = min(max(self.w, TWO_PI * self.F_MIN / FS), TWO_PI * self.F_MAX / FS)
        self.a1 += 2 * self.MU1 * e * sp
        self.b1 += 2 * self.MU1 * e * cp
        self.bias += 2 * 0.001 * e
        pred = 0.0
        for k in range(self.HARM):
            pred += self.c[k] * math.sin((k + 1) * self.phi) + self.d[k] * math.cos((k + 1) * self.phi)
        err = x - pred
        for k in range(self.HARM):
            self.c[k] += 2 * self.MU_FLC * err * math.sin((k + 1) * self.phi)
            self.d[k] += 2 * self.MU_FLC * err * math.cos((k + 1) * self.phi)
        self.phi = (self.phi + self.w) % TWO_PI
        return x

    def freq_hz(self):
        return self.w * FS / TWO_PI

    def predict(self, tau_s):
        """True tremor angle tau seconds ahead. Each 1st-order high-pass has response
        H = jq'/(1+jq') ; dividing by it multiplies the phasor by (1 - j*q), q = fc/f. Two stages."""
        out = 0.0
        for k in range(self.HARM):
            f = (k + 1) * self.w * FS / TWO_PI
            q = self.HP_FC / f
            # phasor P = d - j c  ;  P_true = P * (1 - j q)^2
            P = complex(self.d[k], -self.c[k]) * (1 - 1j * q) ** 2
            ph = (k + 1) * (self.phi + self.w * tau_s * FS)
            out += P.real * math.cos(ph) - P.imag * math.sin(ph)
        return out


class DelayTable:
    """Per-frequency actuator delay + gain, measured by the spoon itself (the invention)."""
    FREQS = [3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0]
    CAL_IDX = [0, 2, 4, 6, 8]          # measured at startup; others interpolated

    def __init__(self, tau0=0.0):
        self.tau = [tau0] * len(self.FREQS)
        self.gain = [1.0] * len(self.FREQS)
        self.zr = [0j] * len(self.FREQS)
        self.zu = [0j] * len(self.FREQS)

    def lookup(self, f):
        F = self.FREQS
        if f <= F[0]: return self.tau[0], self.gain[0]
        if f >= F[-1]: return self.tau[-1], self.gain[-1]
        for i in range(len(F) - 1):
            if F[i] <= f <= F[i + 1]:
                t = (f - F[i]) / (F[i + 1] - F[i])
                return (self.tau[i] * (1 - t) + self.tau[i + 1] * t,
                        self.gain[i] * (1 - t) + self.gain[i + 1] * t)

    def set_from_phasors(self, i, zr, zu, f):
        om = TWO_PI * f
        G = zr / (1j * om * zu)                    # (rate/(j om)) / command  = servo response
        lag = -cmath.phase(G)
        while lag < 0: lag += TWO_PI
        self.tau[i] = lag / om
        self.gain[i] = min(max(abs(G), 0.5), 1.6)

    def online(self, f, phi, u_cmd, rel_rate, beta=1.0 / (2.0 * FS)):
        """Use the tremor itself as the test signal: lock-in at the tracked phase."""
        i = min(range(len(self.FREQS)), key=lambda j: abs(self.FREQS[j] - f))
        if abs(self.FREQS[i] - f) > 0.5:
            return
        ref = cmath.exp(-1j * phi)
        self.zr[i] = (1 - beta) * self.zr[i] + beta * rel_rate * ref
        self.zu[i] = (1 - beta) * self.zu[i] + beta * u_cmd * ref
        if abs(self.zu[i]) > 0.3:
            # blend, so one noisy second can't wreck the table
            old_t, old_g = self.tau[i], self.gain[i]
            self.set_from_phasors(i, self.zr[i], self.zu[i], f)
            self.tau[i] = 0.995 * old_t + 0.005 * self.tau[i]
            self.gain[i] = 0.995 * old_g + 0.005 * self.gain[i]

# ---------------------------------------------------------------- plant models
class Servo:
    def __init__(self, dead_ms=25.0, lag_ms=15.0, max_dps=600.0, frame_hz=50.0, scale_err=1.0):
        self.buf = [0.0] * max(1, int(dead_ms / 1000 * FS))
        self.pos = 0.0
        self.alpha = DT / (lag_ms / 1000 + DT)
        self.max_step = max_dps * DT
        self.frame_n = max(1, int(FS / frame_hz))
        self.held = 0.0
        self.n = 0
        self.scale = scale_err

    def step(self, cmd):
        if self.n % self.frame_n == 0:           # servo only sees a new pulse each PWM frame
            self.held = cmd * self.scale
        self.n += 1
        self.buf.append(self.held)
        target = self.buf.pop(0)
        dv = self.alpha * (target - self.pos)
        dv = max(-self.max_step, min(self.max_step, dv))
        self.pos += dv
        return self.pos


def hand(t, f0, amp, rng_state):
    f = f0 * (1 + 0.04 * math.sin(TWO_PI * 0.07 * t))            # slow frequency drift
    a = amp * (1 + 0.25 * math.sin(TWO_PI * 0.11 * t + 1.0))      # amplitude waxing/waning
    rng_state['ph'] += TWO_PI * f * DT
    trem = a * math.sin(rng_state['ph']) + 0.25 * a * math.sin(2 * rng_state['ph'] + 0.7)
    vol = 15.0 * math.sin(TWO_PI * 0.3 * t)
    return vol, trem


def calibrate(servo_factory, table):
    """Startup self-calibration: tiny sine twitches at each table frequency, handle held still."""
    for i in table.CAL_IDX:
        f = table.FREQS[i]
        servo = servo_factory()
        zr = zu = 0j
        prev = 0.0
        n_total = int(0.8 * FS)
        for n in range(n_total):
            t = n * DT
            u = 4.0 * math.sin(TWO_PI * f * t)
            pos = servo.step(u)
            rate = (pos - prev) / DT + random.gauss(0, 0.5)      # bowl gyro minus handle gyro
            prev = pos
            if n > int(0.3 * FS):
                ref = cmath.exp(-1j * TWO_PI * f * t)
                zr += rate * ref
                zu += u * ref
        table.set_from_phasors(i, zr, zu, f)
    for i in range(len(table.FREQS)):
        if i not in table.CAL_IDX:
            table.tau[i] = 0.5 * (table.tau[i - 1] + table.tau[i + 1])
            table.gain[i] = 0.5 * (table.gain[i - 1] + table.gain[i + 1])


def run(mode, f0, amp=4.0, servo_kw=None, secs=12.0, table=None, tau_fixed=0.030, seed=1):
    random.seed(seed)
    servo_kw = servo_kw or {}
    servo = Servo(**servo_kw)
    est = AxisEstimator()
    st = {'ph': 0.0}
    prev_pos = 0.0
    sq_h = sq_b = 0.0
    n_meas = 0
    for n in range(int(secs * FS)):
        t = n * DT
        vol, trem = hand(t, f0, amp, st)
        handle = vol + trem
        if n == 0:
            prev_handle = handle
        gyro = (handle - prev_handle) / DT + random.gauss(0, 1.5)
        prev_handle = handle
        est.update(gyro)
        if mode == 'OFF':
            cmd = 0.0
        elif mode == 'REACTIVE':
            cmd = -est.ang
        elif mode == 'PREDICT_FIXED':
            cmd = -est.predict(tau_fixed)
        else:
            tau, g = table.lookup(est.freq_hz())
            cmd = -est.predict(tau) / g
        cmd = max(-30.0, min(30.0, cmd))
        pos = servo.step(cmd)
        if mode == 'PREDICT_AUTO':
            rel_rate = (pos - prev_pos) / DT + random.gauss(0, 1.5)
            table.online(est.freq_hz(), est.phi, cmd, rel_rate)
        prev_pos = pos
        bowl_trem = trem + pos                       # bowl world angle minus voluntary motion
        if t > 4.0:                                  # let the estimator lock on first
            sq_h += trem * trem
            sq_b += bowl_trem * bowl_trem
            n_meas += 1
    return math.sqrt(sq_b / n_meas) / math.sqrt(sq_h / n_meas), est.freq_hz()


if __name__ == '__main__':
    freqs = [2, 3, 4, 5, 6, 7, 8, 9, 10]
    cases = {
        'SG90 analog, 50 Hz frames': dict(dead_ms=25, lag_ms=15, max_dps=600, frame_hz=50),
        'Digital servo, 333 Hz frames': dict(dead_ms=8, lag_ms=10, max_dps=800, frame_hz=333),
    }
    results = {}
    for cname, skw in cases.items():
        table = DelayTable()
        calibrate(lambda: Servo(**skw), table)
        print(f"\n=== {cname} ===")
        print("self-calibrated delay table: " +
              ", ".join(f"{table.FREQS[i]:.0f}Hz={table.tau[i]*1000:.0f}ms/g{table.gain[i]:.2f}" for i in table.CAL_IDX))
        print(f"{'f(Hz)':>6} {'OFF':>6} {'REACT':>6} {'PRED-30ms':>9} {'PRED-AUTO':>9}   tracked f")
        for f in freqs:
            row = {}
            for m in ['OFF', 'REACTIVE', 'PREDICT_FIXED', 'PREDICT_AUTO']:
                tb = DelayTable(); tb.tau, tb.gain = list(table.tau), list(table.gain)
                row[m], fe = run(m, f, servo_kw=skw, table=tb)
            results[(cname, f)] = row
            print(f"{f:>6} {row['OFF']*100:>5.0f}% {row['REACTIVE']*100:>5.0f}% "
                  f"{row['PREDICT_FIXED']*100:>8.0f}% {row['PREDICT_AUTO']*100:>8.0f}%   {fe:.2f}")

    # Battery-sag scenario: servo slows down after calibration -> online recalibration matters
    print("\n=== Battery sag: servo becomes 15 ms slower AFTER startup calibration (6 Hz) ===")
    skw = cases['SG90 analog, 50 Hz frames']
    slow = dict(skw, dead_ms=40, max_dps=450)
    table = DelayTable(); calibrate(lambda: Servo(**skw), table)
    frozen = DelayTable(); frozen.tau, frozen.gain = list(table.tau), list(table.gain)
    frozen.online = lambda *a, **k: None            # no online updates
    r_frozen, _ = run('PREDICT_AUTO', 6, servo_kw=slow, table=frozen, secs=30)
    tb = DelayTable(); tb.tau, tb.gain = list(table.tau), list(table.gain)
    r_online, _ = run('PREDICT_AUTO', 6, servo_kw=slow, table=tb, secs=30)
    print(f"startup-only calibration: {r_frozen*100:.0f}% tremor left | with online self-recalibration: {r_online*100:.0f}% left")
    print("(100% = same as no stabiliser; below 100% = better; above 100% = makes it WORSE)")
