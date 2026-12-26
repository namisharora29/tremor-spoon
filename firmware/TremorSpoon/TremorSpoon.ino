/*
  TremorSpoon.ino  --  Predictive, self-calibrating tremor-cancelling spoon
  Board : Seeed Studio XIAO ESP32-S3   (Arduino IDE: install "esp32 by Espressif" 3.x,
          select board "XIAO_ESP32S3", USB CDC On Boot: Enabled)
  Parts : 2x MPU-6050 (handle 0x68, bowl 0x69), 2x micro servos (roll, pitch)

  The same algorithm is simulated in sim/tremor_sim.py -- change both together.

  What it does, every 2 ms (500 Hz):
    1. Read gyros from the HANDLE IMU and the BOWL IMU.
    2. Turn handle gyro into a "tremor-band angle" (voluntary motion below ~1.5 Hz removed).
    3. WFLC tracker locks onto the tremor frequency and phase.
    4. Model the tremor (2 harmonics) and PREDICT where it will be TAU ms in the future,
       TAU = this servo's own delay at this frequency (measured by the spoon itself).
    5. Command servos to the opposite of the predicted tremor.
    6. Keep re-measuring the delay during use: the tremor itself is the test signal.

  Modes (button or Serial '0'..'3'):
    0 OFF            servos centred              (negative control)
    1 REACTIVE       servo = -tremor now         (what normal DIY spoons do)
    2 PREDICT_FIXED  prediction, fixed delay     (prediction without self-calibration)
    3 PREDICT_AUTO   prediction + self-calibrated, self-updating delay table  <- the invention
    4 PREDICT_CAL    prediction + startup calibration only (no updates)     (for the battery-drain test)

  Serial (115200+, any baud works on native USB):
    0-4 set mode | c recalibrate (hold the spoon still!) | t print delay table
    l toggle CSV logging (100 Hz) | h help
*/
#include <Wire.h>
#include <math.h>
#include "esp_arduino_version.h"

// ============================== PINS (XIAO ESP32-S3) ==============================
const int PIN_SERVO_ROLL  = 1;   // D0
const int PIN_SERVO_PITCH = 2;   // D1
const int PIN_BUTTON      = 4;   // D3  (button to GND, internal pull-up)
const int PIN_SDA         = 5;   // D4
const int PIN_SCL         = 6;   // D5
const int PIN_LED         = 21;  // on-board user LED (active LOW)

// ============================== SETTINGS ==========================================
const int   SERVO_HZ      = 50;      // 50 for analog SG90/MG90S. 200-333 ONLY for digital servos
const float US_PER_DEG    = 10.5f;   // pulse width change per degree (self-cal corrects the rest)
const int   CENTER_US[2]  = {1500, 1500};   // trim so the spoon is level at rest
const float MAX_DEG       = 30.0f;   // servo travel limit either side of centre
const float TAU_FIXED_MS  = 30.0f;   // delay guess used in mode 2
// Axis mapping: which gyro axis is roll (twist about the handle) / pitch (nod), and sign.
// Mount both IMUs with chips facing UP and their X arrow pointing toward the spoon tip.
const int   H_AX[2] = {0, 1};  const float H_SG[2] = {+1, +1};   // handle IMU: roll=X, pitch=Y
const int   B_AX[2] = {0, 1};  const float B_SG[2] = {+1, +1};   // bowl IMU
const uint8_t ADDR_HANDLE = 0x68, ADDR_BOWL = 0x69;

// ============================== CONSTANTS =========================================
const float FS = 500.0f, DT = 1.0f / FS, TWO_PI_F = 6.28318531f;
const uint32_t LOOP_US = 2000;
enum Mode { OFF = 0, REACTIVE = 1, PREDICT_FIXED = 2, PREDICT_AUTO = 3, PREDICT_CAL = 4 };
const char* MODE_NAME[] = {"OFF", "REACTIVE", "PREDICT_FIXED", "PREDICT_AUTO", "PREDICT_CAL"};

// ============================== MPU-6050 ==========================================
float gyroBias[2][3];

bool mpuInit(uint8_t a) {
  Wire.beginTransmission(a); Wire.write(0x6B); Wire.write(0x01);            // wake, PLL clock
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(a); Wire.write(0x19); Wire.write(0x00); Wire.endTransmission(); // 1 kHz
  Wire.beginTransmission(a); Wire.write(0x1A); Wire.write(0x01); Wire.endTransmission(); // DLPF 188 Hz (low delay)
  Wire.beginTransmission(a); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // +-500 dps
  return true;
}

bool mpuGyro(uint8_t a, float g[3]) {             // deg/s
  Wire.beginTransmission(a); Wire.write(0x43);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, (size_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    int16_t v = (Wire.read() << 8) | Wire.read();
    g[i] = v / 65.5f;
  }
  return true;
}

// ============================== SERVOS (LEDC PWM) =================================
const int PWM_BITS = 14;
const int SERVO_PIN[2] = {PIN_SERVO_ROLL, PIN_SERVO_PITCH};
int servoSign[2] = {+1, +1};                       // auto-detected during self-calibration

void servoBegin() {
  for (int i = 0; i < 2; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(SERVO_PIN[i], SERVO_HZ, PWM_BITS);
#else
    ledcSetup(i, SERVO_HZ, PWM_BITS); ledcAttachPin(SERVO_PIN[i], i);
#endif
  }
}

void servoWriteDeg(int i, float deg) {
  if (deg > MAX_DEG) deg = MAX_DEG;
  if (deg < -MAX_DEG) deg = -MAX_DEG;
  float us = CENTER_US[i] + servoSign[i] * deg * US_PER_DEG;
  uint32_t duty = (uint32_t)(us * SERVO_HZ * (float)((1 << PWM_BITS) - 1) / 1e6f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

// ============================== TREMOR ESTIMATOR ==================================
struct Estimator {
  // filters
  const float HP_FC = 1.5f, BP_FC = 2.5f, LP_FC = 25.0f;
  const float MU0 = 4e-5f, MU1 = 0.01f, MU_FLC = 0.012f;
  const float F_MIN = 2.5f, F_MAX = 13.0f;
  float lam, hpA, bpA, lpA;
  float i1 = 0, h2 = 0, h2in = 0, b3 = 0, b3in = 0, lp = 0, ang = 0, ms = 1;
  // WFLC
  float w, phi = 0, a1 = 0, b1 = 0, bias = 0;
  // FLC, 2 harmonics
  float c[2] = {0, 0}, d[2] = {0, 0};

  void reset() {
    lam = expf(-DT * TWO_PI_F * HP_FC);
    float rc = 1.0f / (TWO_PI_F * HP_FC);  hpA = rc / (rc + DT);
    float rc2 = 1.0f / (TWO_PI_F * BP_FC); bpA = rc2 / (rc2 + DT);
    lpA = expf(-DT * TWO_PI_F * LP_FC);
    i1 = h2 = h2in = b3 = b3in = lp = ang = 0; ms = 1;
    w = TWO_PI_F * 5.0f / FS; phi = a1 = b1 = bias = 0;
    c[0] = c[1] = d[0] = d[1] = 0;
  }

  void update(float gyro) {
    i1 = lam * i1 + gyro * DT;                       // integral + high-pass #1
    h2 = hpA * (h2 + i1 - h2in); h2in = i1;          // high-pass #2
    ang = h2;
    b3 = bpA * (b3 + ang - b3in); b3in = ang;        // tracker band-pass
    lp = lpA * lp + (1 - lpA) * b3;
    ms = 0.998f * ms + 0.002f * lp * lp;
    float s = lp / fmaxf(sqrtf(ms), 0.05f);
    float sp = sinf(phi), cp = cosf(phi);
    float e = s - (a1 * sp + b1 * cp) - bias;
    w += 2 * MU0 * e * (a1 * cp - b1 * sp);
    w = fminf(fmaxf(w, TWO_PI_F * F_MIN / FS), TWO_PI_F * F_MAX / FS);
    a1 += 2 * MU1 * e * sp;
    b1 += 2 * MU1 * e * cp;
    bias += 2 * 0.001f * e;
    float s2 = 2 * sp * cp, c2 = cp * cp - sp * sp;  // harmonic 2 via double angle
    float err = ang - (c[0] * sp + d[0] * cp + c[1] * s2 + d[1] * c2);
    c[0] += 2 * MU_FLC * err * sp;  d[0] += 2 * MU_FLC * err * cp;
    c[1] += 2 * MU_FLC * err * s2;  d[1] += 2 * MU_FLC * err * c2;
    phi += w; if (phi > TWO_PI_F) phi -= TWO_PI_F;
  }

  float freqHz() const { return w * FS / TWO_PI_F; }

  // True tremor angle tau seconds ahead; undoes the two high-pass phase shifts.
  float predict(float tau) const {
    float out = 0;
    for (int k = 0; k < 2; k++) {
      float f = (k + 1) * freqHz();
      float q = HP_FC / f;
      // P = d - j c ;  P_true = P * (1 - j q)^2 = P * ((1 - q^2) - j 2q)
      float pr = d[k], pi = -c[k];
      float mr = 1 - q * q, mi = -2 * q;
      float tr = pr * mr - pi * mi, ti = pr * mi + pi * mr;
      float ph = (k + 1) * (phi + w * tau * FS);
      out += tr * cosf(ph) - ti * sinf(ph);
    }
    return out;
  }
};

// Tremor-band angle only (used for the bowl, for measuring results)
struct BandAngle {
  float lam, hpA, i1 = 0, h2 = 0, h2in = 0;
  void reset() { lam = expf(-DT * TWO_PI_F * 1.5f); float rc = 1 / (TWO_PI_F * 1.5f); hpA = rc / (rc + DT); i1 = h2 = h2in = 0; }
  float update(float g) { i1 = lam * i1 + g * DT; h2 = hpA * (h2 + i1 - h2in); h2in = i1; return h2; }
};

// ============================== SELF-CALIBRATED DELAY TABLE =======================
struct DelayTable {
  static const int N = 9;                           // 3..11 Hz
  float tau[N], gain[N], zrR[N], zrI[N], zuR[N], zuI[N];
  void reset(float t0) { for (int i = 0; i < N; i++) { tau[i] = t0; gain[i] = 1; zrR[i] = zrI[i] = zuR[i] = zuI[i] = 0; } }
  static float fOf(int i) { return 3.0f + i; }

  void lookup(float f, float& t, float& g) const {
    float x = f - 3.0f;
    if (x <= 0) { t = tau[0]; g = gain[0]; return; }
    if (x >= N - 1) { t = tau[N - 1]; g = gain[N - 1]; return; }
    int i = (int)x; float u = x - i;
    t = tau[i] * (1 - u) + tau[i + 1] * u;
    g = gain[i] * (1 - u) + gain[i + 1] * u;
  }

  // G = Zr / (j*om*Zu)  -> lag and gain of the real servo at this frequency
  static void solve(float zrR, float zrI, float zuR, float zuI, float f, float& lag, float& g) {
    float om = TWO_PI_F * f;
    float dr = -om * zuI, di = om * zuR;            // j*om*Zu
    float den = dr * dr + di * di + 1e-12f;
    float Gr = (zrR * dr + zrI * di) / den, Gi = (zrI * dr - zrR * di) / den;
    lag = -atan2f(Gi, Gr); while (lag < 0) lag += TWO_PI_F;
    g = sqrtf(Gr * Gr + Gi * Gi);
  }

  void online(float f, float phi, float u, float rel) {
    int i = (int)lroundf(f - 3.0f);
    if (i < 0 || i >= N || fabsf(fOf(i) - f) > 0.5f) return;
    const float beta = 1.0f / (2.0f * FS);          // ~2 s averaging
    float cr = cosf(phi), ci = -sinf(phi);          // e^{-j phi}
    zrR[i] = (1 - beta) * zrR[i] + beta * rel * cr;  zrI[i] = (1 - beta) * zrI[i] + beta * rel * ci;
    zuR[i] = (1 - beta) * zuR[i] + beta * u * cr;    zuI[i] = (1 - beta) * zuI[i] + beta * u * ci;
    if (sqrtf(zuR[i] * zuR[i] + zuI[i] * zuI[i]) > 0.3f) {
      float lag, g; solve(zrR[i], zrI[i], zuR[i], zuI[i], fOf(i), lag, g);
      tau[i]  = 0.995f * tau[i]  + 0.005f * (lag / (TWO_PI_F * fOf(i)));
      gain[i] = 0.995f * gain[i] + 0.005f * fminf(fmaxf(g, 0.5f), 1.6f);
    }
  }
};

// ============================== GLOBALS ===========================================
Estimator est[2];
BandAngle bowlBand[2];
DelayTable table[2];
Mode mode = PREDICT_AUTO;
bool logging = false;
uint32_t nextTick = 0, tickCount = 0, overruns = 0;
float cmdDeg[2] = {0, 0};
bool haveBowl = false;

bool readAxes(float h[2], float b[2]) {
  float gh[3], gb[3] = {0, 0, 0};
  if (!mpuGyro(ADDR_HANDLE, gh)) return false;
  if (haveBowl && !mpuGyro(ADDR_BOWL, gb)) return false;
  for (int k = 0; k < 2; k++) {
    h[k] = H_SG[k] * (gh[H_AX[k]] - gyroBias[0][H_AX[k]]);
    b[k] = B_SG[k] * (gb[B_AX[k]] - gyroBias[1][B_AX[k]]);
  }
  return true;
}

void waitTick() { while ((int32_t)(micros() - nextTick) < 0) {} nextTick += LOOP_US; }

void led(bool on) { digitalWrite(PIN_LED, on ? LOW : HIGH); }

void calibrateBias() {
  Serial.println("# Hold still: measuring gyro bias (1 s)...");
  float s[2][3] = {{0}};
  int n = 0;
  for (int k = 0; k < 500; k++) {
    float g[3];
    if (mpuGyro(ADDR_HANDLE, g)) { for (int i = 0; i < 3; i++) s[0][i] += g[i]; }
    if (haveBowl && mpuGyro(ADDR_BOWL, g)) { for (int i = 0; i < 3; i++) s[1][i] += g[i]; }
    n++; delay(2);
  }
  for (int j = 0; j < 2; j++) for (int i = 0; i < 3; i++) gyroBias[j][i] = s[j][i] / n;
}

// Lock-in measurement of one axis at one frequency: returns false if the handle moved.
bool probe(int ax, float f, float amp, float secs, float& lag, float& g) {
  float zrR = 0, zrI = 0, zuR = 0, zuI = 0, hMove = 0;
  int n = (int)(secs * FS), skip = (int)(0.25f * FS);
  nextTick = micros();
  for (int k = 0; k < n; k++) {
    waitTick();
    float t = k * DT, u = amp * sinf(TWO_PI_F * f * t);
    servoWriteDeg(ax, u);
    float h[2], b[2];
    if (!readAxes(h, b)) continue;
    if (k > skip) {
      float rel = b[ax] - h[ax], cr = cosf(TWO_PI_F * f * t), ci = -sinf(TWO_PI_F * f * t);
      zrR += rel * cr; zrI += rel * ci; zuR += u * cr; zuI += u * ci;
      hMove += h[0] * h[0] + h[1] * h[1];
    }
    led((k / 25) % 2);
  }
  servoWriteDeg(ax, 0);
  DelayTable::solve(zrR, zrI, zuR, zuI, f, lag, g);
  return sqrtf(hMove / (n - skip)) < 8.0f;          // handle RMS rate < 8 deg/s = still enough
}

void selfCalibrate() {
  if (!haveBowl) { Serial.println("# No bowl IMU -> using fixed delay"); for (int a = 0; a < 2; a++) table[a].reset(TAU_FIXED_MS / 1000); return; }
  Serial.println("# SELF-CALIBRATION: keep the handle still on the table (~9 s)");
  servoSign[0] = servoSign[1] = +1;
  for (int ax = 0; ax < 2; ax++) {
    float lag, g;
    probe(ax, 1.0f, 5.0f, 1.2f, lag, g);            // slow probe: is the servo mounted reversed?
    if (lag > 1.5708f && lag < 4.7124f) { servoSign[ax] = -servoSign[ax]; Serial.printf("# axis %d servo reversed -> fixed\n", ax); }
    const float CAL_F[5] = {3, 5, 7, 9, 11};
    bool still = true;
    for (int j = 0; j < 5; j++) {
      still &= probe(ax, CAL_F[j], 4.0f, 0.8f, lag, g);
      int i = (int)CAL_F[j] - 3;
      table[ax].tau[i] = lag / (TWO_PI_F * CAL_F[j]);
      table[ax].gain[i] = fminf(fmaxf(g, 0.5f), 1.6f);
    }
    for (int i = 1; i < DelayTable::N; i += 2) {    // fill 4,6,8,10 Hz by interpolation
      table[ax].tau[i] = 0.5f * (table[ax].tau[i - 1] + table[ax].tau[i + 1]);
      table[ax].gain[i] = 0.5f * (table[ax].gain[i - 1] + table[ax].gain[i + 1]);
    }
    for (int i = 0; i < DelayTable::N; i++) table[ax].zrR[i] = table[ax].zrI[i] = table[ax].zuR[i] = table[ax].zuI[i] = 0;
    if (!still) Serial.printf("# WARNING axis %d: handle moved during calibration -> press 'c' to redo\n", ax);
  }
  printTable();
}

void printTable() {
  for (int ax = 0; ax < 2; ax++) {
    Serial.printf("# %s delay table (Hz: ms / gain):", ax == 0 ? "ROLL " : "PITCH");
    for (int i = 0; i < DelayTable::N; i++) Serial.printf(" %d:%.0f/%.2f", 3 + i, table[ax].tau[i] * 1000, table[ax].gain[i]);
    Serial.println();
  }
}

void setMode(Mode m) {
  mode = m;
  Serial.printf("# MODE %d %s\n", (int)m, MODE_NAME[m]);
  for (int i = 0; i <= (int)m; i++) { led(true); delay(120); led(false); delay(150); }   // blink count = mode+1
  nextTick = micros();
}

void help() {
  Serial.println("# 0 OFF | 1 REACTIVE | 2 PREDICT_FIXED | 3 PREDICT_AUTO | 4 PREDICT_CAL | c recalibrate | t table | l log on/off");
  Serial.println("# CSV: ms,mode,f_roll,f_pitch,h_roll,h_pitch,b_roll,b_pitch,cmd_roll,cmd_pitch,tau_roll_ms,tau_pitch_ms");
}

// ============================== SETUP / LOOP ======================================
void setup() {
  Serial.begin(921600);
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE == 1
  Serial.setTxTimeoutMs(0);     // never stall the control loop when no computer is attached
#endif
  pinMode(PIN_LED, OUTPUT); led(false);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  delay(1500);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  servoBegin();
  servoWriteDeg(0, 0); servoWriteDeg(1, 0);
  if (!mpuInit(ADDR_HANDLE)) {
    Serial.println("# ERROR: handle IMU (0x68) not found. Check SDA=D4, SCL=D5, 3V3, GND, AD0->GND");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  haveBowl = mpuInit(ADDR_BOWL);
  Serial.println(haveBowl ? "# bowl IMU (0x69) OK" : "# bowl IMU (0x69) NOT found (AD0 must go to 3V3) - no self-calibration");
  delay(300);
  calibrateBias();
  selfCalibrate();
  for (int a = 0; a < 2; a++) { est[a].reset(); bowlBand[a].reset(); }
  help();
  setMode(PREDICT_AUTO);
}

void loop() {
  // ---- user input
  static uint32_t lastPress = 0;
  if (digitalRead(PIN_BUTTON) == LOW && millis() - lastPress > 400) { lastPress = millis(); setMode((Mode)((mode + 1) % 5)); }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch >= '0' && ch <= '4') setMode((Mode)(ch - '0'));
    else if (ch == 'c') { selfCalibrate(); for (int a = 0; a < 2; a++) est[a].reset(); nextTick = micros(); }
    else if (ch == 't') printTable();
    else if (ch == 'l') { logging = !logging; Serial.printf("# logging %s\n", logging ? "ON" : "OFF"); }
    else if (ch == 'h') help();
  }

  // ---- 500 Hz control tick
  if ((int32_t)(micros() - nextTick) > (int32_t)LOOP_US) overruns++;
  waitTick();
  float h[2], b[2];
  if (!readAxes(h, b)) return;
  float bAng[2], tauNow[2];
  for (int ax = 0; ax < 2; ax++) {
    est[ax].update(h[ax]);
    bAng[ax] = bowlBand[ax].update(b[ax]);
    float tau, g;
    table[ax].lookup(est[ax].freqHz(), tau, g);
    tauNow[ax] = tau;
    float u;
    switch (mode) {
      case OFF:           u = 0; break;
      case REACTIVE:      u = -est[ax].ang; break;
      case PREDICT_FIXED: u = -est[ax].predict(TAU_FIXED_MS / 1000.0f); tauNow[ax] = TAU_FIXED_MS / 1000.0f; break;
      default:            u = -est[ax].predict(tau) / g; break;
    }
    u = fminf(fmaxf(u, -MAX_DEG), MAX_DEG);
    cmdDeg[ax] = u;
    servoWriteDeg(ax, u);
    if (mode == PREDICT_AUTO && haveBowl) table[ax].online(est[ax].freqHz(), est[ax].phi, u, b[ax] - h[ax]);
  }

  // ---- 100 Hz CSV log
  if (logging && (tickCount % 5 == 0)) {
    Serial.printf("%lu,%d,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.0f,%.0f\n", (unsigned long)millis(), (int)mode,
                  est[0].freqHz(), est[1].freqHz(), est[0].ang, est[1].ang, bAng[0], bAng[1],
                  cmdDeg[0], cmdDeg[1], tauNow[0] * 1000, tauNow[1] * 1000);
  }
  if (tickCount % 5000 == 0 && overruns) { Serial.printf("# timing overruns: %lu\n", (unsigned long)overruns); overruns = 0; }
  tickCount++;
}
