# Predictive Self-Calibrating Tremor Spoon — Complete Build Guide

**One-line pitch:** *Cheap stabilizing spoons fail on real tremor because they react too late. This spoon
measures its own delay, predicts the tremor, and moves early — so $5 servos work at real tremor speeds.*

Folder map (`~/tremor_spoon/`):

| Folder / file | What it is |
|---|---|
| `BUILD_GUIDE.md` | this guide |
| `out_v2/*.stl` | **3D-print files** (handle, bracket, clamp, test rig) |
| `out_v2/assembly_*.png`, `rig_assembly.png`, `small_parts.png` | pictures of what goes where |
| `firmware/TremorSpoon/TremorSpoon.ino` | **the spoon's code** (ESP32) |
| `sim/tremor_sim.py` | computer simulation of the same algorithm (run it, put the result on your board) |
| `analysis/log_trial.sh` | records a test run from the spoon to a CSV file |
| `analysis/analyze.py` | turns your CSV files into tables + charts with 95% confidence intervals |
| `cad/make_parts.py` | regenerates the STLs if you change a measurement |

---

## 0. The idea in 60 seconds (say this to judges)

1. **Problem.** 10M+ people have essential tremor or Parkinson's tremor (4–12 shakes/second). The best-known
   motorized spoon (Liftware) has effectively disappeared from the market; Gyenno costs ~$329. A 2026 study
   (Adabi & Ondo, Houston Methodist) found simple spoons (deep bowl 93.6% success, weighted 80.7%) do about as
   well as motorized ones (Gyenno 88.9%) — so motorized spoons must get *much* better to be worth it.
2. **Why cheap spoons fail (my discovery).** Every stabilizer has a delay τ (sensor + code + servo). If it
   corrects late, it pushes at the wrong moment. When the phase error 360°·f·τ passes 60°, it makes shaking
   **worse**. With τ ≈ 50 ms that happens above ~3 Hz — exactly where real tremor lives.
3. **My invention.** The spoon (a) **predicts** the tremor τ ahead using its rhythm, (b) **measures its own τ**
   at startup with tiny test-twitches and a second sensor on the bowl, and (c) **keeps re-measuring τ during
   use**, using the tremor itself as the test signal — so it stays tuned as the battery drains, gears wear or
   the spoon gets heavier.
4. **Proof.** A motorized "fake wrist" rig shakes the spoon at exact 4/6/8/10 Hz. I compare 5 modes and
   measure tremor left on the bowl (IMU) and food kept on the spoon (scale), with 95% confidence intervals.

**Prior work to cite (don't claim these as yours):** tremor prediction with adaptive Fourier models (WFLC,
Riviere et al., 1998); LSTM tremor prediction (2022). **Your new part:** self-measured, self-updating delay
compensation for low-cost actuators + the delay-limit experiment + a fair comparison against simple spoons.
Before writing "novel" on the board, search Google Patents + Google Scholar for
"tremor spoon latency self-calibration" and note what you found.

---

## 1. How the bulky handle is fixed

| Bulky part (old) | Fix (new) | Space saved |
|---|---|---|
| Arduino Uno (69 × 53 mm) outside + cable | **XIAO ESP32-S3** (21 × 18 mm) **inside** the handle | Uno gone |
| Breadboard (50 × 35 × 10 mm) | **No breadboard** — wires soldered directly (much more reliable when shaking, too) | 17 cm³ |
| Batteries | Stay **outside**: one USB cable to a power bank on the table (keeps the handle light; heavy front = wrist strain) | — |
| Servo with tabs inside the walls | Servo goes **through** a window, tabs sit on the **outside** front face → walls can be thin | ~8 mm width |

**Result: 120 × 34 × 30 mm, almost oval** — about the size of a foam "built-up" handle that occupational
therapists already give people with weak grip (thin handles are actually *harder* to hold with tremor).
Weight of the printed handle ≈ 35–45 g + electronics ≈ 30 g.

Layout inside the handle (front → back): **roll servo** → **handle IMU** → **capacitor + wire joints** →
**XIAO** (its USB-C port pokes out the back). See `out_v2/assembly_inside.png`.

> **Buffers (v2.1):** MPU-6050 pockets are 28 × 17 mm for the measured 26 × 15 mm board (1 mm spare each side),
> with no screw posts beside them. SG90 windows have 1.2 mm (long side) / 2 mm (thin side) of extra room, tab
> holes are slots (hole spacing 26.5–30.5 mm fits), horn grooves are 37 × 9.5 mm. The tab screws clamp the servo,
> so a loose window doesn't make it wobble. To change a size, edit the PARAMETERS at the top of
> `cad/make_parts.py` (e.g. `IMU_BOARD`) and run `python3 cad/make_parts.py`.

---

## 2. Shopping list and cost

Prices are typical US online prices (Amazon/AliExpress/Seeed) — **check current listings**; packs leave spares.

### A. The spoon (what a patient would need)

| # | Part | Qty | Approx. cost | Notes |
|---|---|---|---|---|
| 1 | Seeed Studio **XIAO ESP32-S3** | 1 | $7–8 | must be **S3** (has the fast math chip). Not C3. |
| 2 | **MPU-6050 (GY-521)** boards | 2 (buy 3-pack) | $9–11 | one in handle, one on the spoon |
| 3 | **MG90S** metal-gear micro servos | 2 (buy 4-pack) | $10–14 | you'll also test your SG90s |
| 3b | *(optional, for Experiment 1)* **digital** metal-gear micro servo, 9 g class | 2 | $10–15 each | listing must say "digital"; lets you run 333 Hz |
| 4 | 1000 µF 10–16 V electrolytic capacitor | 1 | $1 | smooths servo current spikes |
| 5 | 6 × 6 mm tactile push button | 1 | <$1 | optional mode button |
| 6 | Silicone wire 28–30 AWG, 4–6 colors | 1 kit | $8–10 | thin + flexible for the moving gimbal |
| 7 | M2 self-tapping screws (6, 8, 12 mm) + M3 × 10 screws | 1 kit each | $8–12 | lid, servo tabs, spoon clamp |
| 8 | Stainless **teaspoon** + stainless **deep soup spoon** | 1 each | $3–5 | dollar store; cut handles to ~45 mm with a hacksaw |
| 9 | USB power bank with **two** USB-A ports (≥2.4 A) + USB-A-to-2-wire power cable | 1 | $5 (cable) | power bank you may already have |
| 10 | USB-C **data** cable | 1 | have | for programming/logging |
| | PLA filament | ~60 g | $1.50 | |
| | **Spoon subtotal** | | **≈ $45–60** | (≈ $65–90 with the optional digital servos) |

### B. Test rig + comparison spoons (for the experiments)

| # | Part | Qty | Approx. cost | Notes |
|---|---|---|---|---|
| 11 | **12 V DC gear motor, 25GA370 type, ~1000 RPM**, 4 mm D-shaft | 1 | $12–15 | tremor Hz = RPM ÷ 60 → 1000 RPM reaches 10+ Hz |
| 12 | PWM DC motor speed controller (knob, 6–28 V) | 1 | $7–9 | turn the knob to set tremor speed |
| 13 | 12 V 2 A power adapter | 1 | $8–10 | also feeds the buck converter below |
| 14 | LM2596 adjustable buck converter | 1–2 | $3–4 | sets servo voltage 4.8–6.0 V for the battery-drain test |
| 15 | M5 × 50 bolt + 2 nuts + washers (pivot); 2× M3 × 16 bolts + lock nuts (rod) | | $5 | |
| 16 | Wood board ≈ 25 × 10 cm + wood screws + zip ties | | $3 | |
| 17 | Kitchen scale, **0.01 g** resolution | 1 | $12–15 | spill test |
| 18 | **S'up deep-bowl spoon** | 1 | ~$20 + ship | passive comparison (best in the 2026 study) |
| 19 | Weighted tremor spoon | 1 | $15–25 | passive comparison |
| 20 | Uncooked rice / dried lentils | | $2 | spill-test "food" |
| | **Rig + comparison subtotal** | | **≈ $90–115** | |

**Project total ≈ $135–175. The spoon itself ≈ $45–60 vs Gyenno ≈ $329.**

---

## 3. Wiring (no breadboard)

```
 POWER BANK ──USB-A──► 2-wire cable (red +5V, black GND) ──► in through the REAR Ø5 hole
                                                     │
            1000 µF capacitor across +5V / GND  ◄────┤      (stripe = minus = GND!)
                                                     ├──► Roll servo  red(+) brown(−)
                                                     └──► Pitch servo red(+) brown(−)
 POWER BANK (2nd port) or LAPTOP ──USB-C──► XIAO ESP32-S3

 XIAO pin        connects to
 ─────────       ─────────────────────────────────────────────────────────────
 GND        ───  servo power GND (black)   ← ONE wire joins the two grounds (required)
 3V3        ───  VCC of BOTH MPU-6050 boards
 GND        ───  GND of BOTH MPU-6050 boards
 D4 (SDA)   ───  SDA of BOTH MPU-6050 boards
 D5 (SCL)   ───  SCL of BOTH MPU-6050 boards
 D0         ───  ROLL servo signal (orange)      (servo inside the handle)
 D1         ───  PITCH servo signal (orange)     (servo on the bracket)
 D3         ───  button ─── GND                  (optional)

 Handle IMU:  AD0 ─── GND   → address 0x68
 Bowl IMU:    AD0 ─── VCC   → address 0x69   (solder a tiny jumper on the board)
```

**Rules**
- **Never** connect the servo +5 V to the XIAO's 5V pin (two supplies would fight). Only the grounds join.
- Wires going out to the gimbal (pitch servo: 3, bowl IMU: 4 = 7 wires) exit through the **front Ø4.4 hole**.
  Leave a **loose loop** (~4 cm) so the spoon can swing ±30° both ways without pulling.
- Solder, then cover each joint with heat-shrink. Hot-glue the bundle near the rear hole (strain relief).

---

## 4a. Print TODAY (before the new parts arrive) — with an ESP32 board, 2× SG90, 1× MPU-6050

The electronics stay on a breadboard on the table; long (~30 cm) wires go to the servos and the MPU-6050.
**No handle yet** — the handle is designed for the tiny XIAO; a normal ESP32 board won't fit inside it.

| Order | File | Time (approx.) | Why |
|---|---|---|---|
| 1 | `fit_test.stl` | ~20 min | checks MY measurements against YOUR parts: **A** servo window + tab holes, **B** horn groove, **C** MPU-6050 tray, **D** spoon-handle slot. If anything is off, send the numbers and I'll regenerate. |
| 2 | `servo_holder_temp.stl` | ~30 min | holds SG90 #1 firmly (tape is too wobbly for delay measurements); screw or C-clamp it to the table |
| 3 | `gimbal_bracket.stl` | ~30 min | only if fit-test **A + B** pass |
| 4 | `spoon_clamp.stl` | ~35 min | only if fit-test **B + D** pass |

Today's set-up: `servo holder → SG90 #1 → bracket → SG90 #2 → clamp → spoon`, MPU-6050 glued **under the clamp**.
Run `firmware/DelayTest` on SG90 #2 → Experiment 1 delay data **with the real spoon on it** (try empty vs. with rice).

## 4. 3D printing (Bambu A1, PLA, 0.20 mm Standard, 3 walls, 20% infill)

| File | Qty | Orientation (already set) | Supports | Notes |
|---|---|---|---|---|
| `handle_base.stl` | 1 | floor down | off | |
| `handle_lid.stl` | 1 | rounded top down, lips up | off | |
| `gimbal_bracket.stl` | 1 | as loaded | off | 4 walls for stiffness |
| `spoon_clamp.stl` | 1 | as loaded | off | 4 walls; brim on if it lifts |
| `rig_crank.stl` | 1 | disc down | off | 100% infill around the hub helps |
| `rig_rod.stl` | 1 | flat | off | |
| `rig_cradle.stl` | 1 | floor down | off | long part — check it fits diagonally |
| `rig_tower.stl` | **2** | foot down | off | |
| `rig_motor_saddle.stl` | 1 | base down | off | |
| `fit_test.stl` | 1 | flat | off | print FIRST (Section 4a) |
| `servo_holder_temp.stl` | 1 | flange down | off | temporary, until the XIAO handle |

**Print the handle base first and test-fit** the servo, both boards and the XIAO before printing anything
else (Section 5, step 1). Tell me the measurement if something is tight; I'll regenerate.

---

## 5. Assembly

1. **Test-fit**: servo body slides through the front window, tabs rest on the outer front face. MPU-6050
   lies flat in its pocket. XIAO sits on its two strips with USB-C in the rear opening. Lid lips drop inside the walls.
2. **Roll servo**: before mounting, plug it in and run the code once so it moves to centre (Section 6), then
   push it through the window and fix the tabs with 2× M2 × 8 self-tapping screws.
3. **Handle IMU**: chip side UP, the little **X arrow pointing toward the spoon**. Hot-glue the corners
   (thin, hard glue — not foam tape, which would soak up the vibration you're trying to measure).
4. **XIAO**: hot-glue a little on the strips. Solder the wiring per Section 3. Capacitor in the middle bay.
5. **Bracket → roll servo**: screw the double-arm horn into the bracket's recessed slot (2 tiny horn screws,
   plus a drop of superglue). Press horn + bracket onto the roll servo spline **with the bracket level**,
   then put the horn's centre screw in through the bracket's centre hole.
6. **Pitch servo**: push its body through the bracket's side window, screw the tabs (2× M2 × 8).
7. **Spoon clamp → pitch servo**: same as step 5 with the second horn, clamp horizontal.
8. **Spoon**: cut the stainless spoon handle to ~45 mm, file the edge smooth. Slide it into the clamp slot
   until it touches the crossbar; tighten 2× M3 screws from the top.
9. **Bowl IMU**: glue it into the pocket **under** the clamp, same orientation as the handle IMU (X arrow
   toward the spoon tip). Run its 4 wires + the pitch servo's 3 wires back through the front hole with a slack loop.
10. **Lid**: 2× M2 × 12 self-tapping screws.

---

## 6. Software setup (Arduino IDE 2)

1. Install **Arduino IDE 2** (arduino.cc). *Boards Manager* → install **"esp32 by Espressif Systems"** (3.x).
2. *Tools → Board* → **XIAO_ESP32S3**. *Tools → USB CDC On Boot* → **Enabled**.
3. Open `firmware/TremorSpoon/TremorSpoon.ino`. Plug in the XIAO. Pick its port. **Upload**.
   (If upload fails: hold the tiny **B** (boot) button, tap **R** (reset), release B, upload again.)
4. Open *Serial Monitor*. You should see `# bowl IMU (0x69) OK`, then the self-calibration and two delay
   tables. Type `h` for help.

> I wrote and checked this code carefully but **could not compile it on this computer** (no ESP32 compiler
> installed here). If the IDE shows an error, paste it to me and I'll fix it.

### First-time checks (do these in order)

| Check | How | Fix if wrong |
|---|---|---|
| Both IMUs found | messages at startup | re-check SDA/SCL/3V3/GND; bowl AD0 → VCC |
| Spoon level at rest | type `0` (OFF) | change `CENTER_US` (e.g. 1500 → 1530) |
| IMUs agree | type `0`, `l`; tilt the **whole spoon** forward by hand: `h_pitch` and `b_pitch` columns must move the **same direction** (same for roll) | flip the matching sign in `B_SG` |
| Servo direction | automatic: calibration prints `servo reversed -> fixed` if needed | nothing |
| Delay table | printed at startup, e.g. `5:48/0.88` = 48 ms delay, gain 0.88 at 5 Hz | if a line says WARNING, keep the spoon still and type `c` |

**Modes** (button or type a number): `0` OFF · `1` REACTIVE (old way) · `2` PREDICT_FIXED (fixed 30 ms guess)
· `3` **PREDICT_AUTO (the invention)** · `4` PREDICT_CAL (startup calibration only — for Experiment 3).
The on-board LED blinks (mode + 1) times.

> **Analog servos (SG90/MG90S) must stay at `SERVO_HZ = 50`.** Only set 200–333 for servos sold as *digital*,
> or they can overheat.

---

## 7. Test rig ("fake wrist")

See `out_v2/rig_assembly.png`.
1. Screw the two **towers** to the board ~30 mm apart. M5 bolt through tower – cradle ear – cradle ear – tower (washers, two nuts, not tight — it must swing freely).
2. **Motor** in the saddle (zip ties), **crank** on the shaft with an M3 set screw on the flat. The motor sits under the end of the long lever.
3. **Rod**: M3 bolt + lock nut at the crank's pin hole and at the lever's end hole. Lock nuts snug, not tight.
4. Pin holes: inner = ±4.4°, middle = ±5.7°, outer = ±7.8° tremor size. Start with the middle one.
5. Motor → speed controller → 12 V adapter. Servos → buck converter (set to **5.0 V** with a multimeter) → 12 V adapter.
6. Zip-tie the spoon handle into the cradle (upright = **pitch** test; on its side = **roll** test).
7. Set the frequency: run any mode with logging (`l`) — the `f_pitch` column shows the tremor frequency the
   spoon measures. Turn the knob until it reads 4.0, 6.0, 8.0 or 10.0.

---

## 8. Experiments (this is what wins — clean, repeated, honest)

Record trials with: `cd analysis && ./log_trial.sh pitch 6 3 1 20` (axis, Hz, mode, trial #, seconds).
Analyse with: `python3 analyze.py` → `results/` gets tables + charts with 95% confidence intervals.
(Test the pipeline anytime: `python3 analyze.py demo_data_SIMULATED` — **simulated numbers, never submit them**.)

| # | Question | Independent variable | Measured | Trials |
|---|---|---|---|---|
| **1** | How big is each actuator's delay, and does it predict where stabilizing stops working? | SG90 @50 Hz, MG90S @50 Hz, digital @333 Hz | delay table τ(f) from self-calibration (`t`) | 5 calibrations each |
| **2** | Does prediction beat reacting? | modes 0, 1, 2, 3 × 4, 6, 8, 10 Hz (pitch, then roll) | tremor left on the bowl (%) | 5 per cell = 80 per axis |
| **3** | Does self-recalibration matter when the servo slows down? | calibrate at 6.0 V, then run at 4.8 V (buck knob) — mode 4 vs mode 3 | tremor left (%) | 5 each at 6 Hz |
| **4** | Does it keep food on the spoon, vs a deep bowl? | teaspoon: modes 0, 1, 3 · deep spoon: modes 0, 3 · 6 Hz, 30 s | % of 10.00 g rice kept (`spill.csv`) | 5 each |

**Exp 1 prediction to test:** stabilizing helps only below f* = 1 / (6τ). E.g. τ = 48 ms → f* ≈ 3.5 Hz. In
Exp 2, the REACTIVE line should cross 100% near f*. *If it does, you've proven the cause of the failure.*

**Simulation predictions** (from `sim/tremor_sim.py`, put next to your real results):

| Tremor | REACTIVE (SG90) | PREDICT_AUTO (SG90) |
|---|---|---|
| 4 Hz | 57% left | 17% left |
| 6 Hz | 109% (worse) | 21% |
| 8 Hz | 141% (worse) | 26% |
| battery-drain (6 Hz) | — | 50% (calibration only) → 14% (self-updating) |

Real hardware will be worse than the simulation (play in the gears, imperfect mounting). **That's fine —
report what you measure and explain the gap.** Judges reward honest data.

**`spill.csv` format** (type it in a spreadsheet, save as CSV in `analysis/`):
```
spoon,mode,freq_hz,trial,grams_before,grams_after
standard,0,6,1,10.00,6.12
deep,3,6,1,10.00,9.40
```

**Honest limitations to state on the board**
- A rig is not a person. The rig moves the spoon with a fixed motion; a real hand reacts to the spoon's weight.
  That's why the **weighted spoon can't be tested fairly on this rig** — its benefit comes from damping the
  hand itself. Compare to it using the published study instead, or test on people (below).
- The rig makes one-axis, regular tremor. Real tremor is messier (the simulation includes drift; still a model).
- Spoon tilt is stabilized; side-to-side *translation* of the bowl is not.

**Testing on people** (yourself, family, or people with tremor) is **human-participant research**: you need
your fair's **SRC/IRB approval and signed forms BEFORE** any testing, surveys or interviews. Ask your fair
coordinator in the first week if you want this — it's optional; the rig data is enough for the core project.

---

## 9. Timeline (assuming a Feb–March fair)

| Week | Do |
|---|---|
| 1 (now) | Order parts. Run `sim/tremor_sim.py`. Print handle base + test fit. Ask fair about SRC/IRB. |
| 2 | Wire the spoon on the bench (no gimbal yet). Upload code. First-time checks. |
| 3 | Print + build rig. Assemble gimbal. **Experiment 1** (delay tables for each servo). |
| 4–5 | **Experiment 2** pitch, then roll. Fix problems (loose horns = #1 enemy). |
| 6 | **Experiment 3** (battery drain) + **Experiment 4** (spill). |
| 7 | `analyze.py` → charts. Write conclusions, limitations, future work. |
| 8 | Board, logbook tidy, 60-second pitch, live demo (button: OFF vs PREDICT_AUTO on the rig). |

**Board layout:** Problem (cost/market + 2026 study) → Why cheap spoons fail (delay diagram + Exp 1) →
Invention (predict + self-calibrate, block diagram) → Rig photo → Results (Exp 2 chart, Exp 3, Exp 4) →
Cost table vs Gyenno/S'up/weighted → Limitations → Future work (in-handle battery, test with patients under IRB,
tip-position mode that also cancels side-to-side motion).

**Live demo that convinces judges:** rig at 6 Hz, rice on the spoon. Press the button: REACTIVE (shakes more
than OFF!) → PREDICT_AUTO (calm). Then turn the servo voltage down and show it re-tunes itself.

---

## 10. Sources

- Adabi & Ondo, *Evaluation of Tremor-Assisted Eating Devices*, Movement Disorders Clinical Practice (2026) — scholars.houstonmethodist.org
- Pathak et al., *A noninvasive handheld assistive device to accommodate essential tremor*, Mov Disord 2014 — PMC4156033
- Riviere, Rader & Thakor, *Adaptive canceling of physiological tremor…* IEEE TBME 1998 (WFLC) — ri.cmu.edu
- Real-time high-order tremor estimators in a wearable suppression device, IEEE (delay sources) — ieeexplore 9906950
- LSTM prediction of pathological tremor (2022) — PubMed 36170410
- Verily closes devices program, TechCrunch Aug 2025; Liftware availability — livingunlimited.ca (secondary)
- Gyenno Bravo Twist price — pisces-innovation.com; S'up spoon — sup-products.com
- Thermo Fisher JIC eligibility & 2025/2026 winners — societyforscience.org
