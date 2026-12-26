/*
  DelayTest.ino  --  Experiment 1 with ONE MPU-6050 and ONE servo (works TODAY, before new parts arrive)

  Measures how LATE a servo really moves (its delay) at each tremor frequency.
  Setup: servo held still on the table; MPU-6050 glued/taped ON THE SERVO HORN (or on a stick screwed
  to the horn) so it turns with the servo. Loose, flexible wires.

  Board: any ESP32 (DevKit / WROOM) or XIAO ESP32-S3 -- set the pins below.
  Arduino IDE: "esp32 by Espressif" 3.x. Serial Monitor at 115200 baud, "Newline".

  Commands:  r = run a frequency sweep (prints CSV lines)
             s = step test (time until the servo starts moving / reaches 90%)
             a = change test size (4 or 8 degrees)
             n = next servo label (A -> B -> C ...), use when you swap servos
             h = help
*/
#include <Wire.h>
#include <math.h>
#include "esp_arduino_version.h"

// ---------------- PINS: ESP32 DevKit defaults (XIAO ESP32-S3: SDA 5, SCL 6, SERVO 1) ----------------
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_SERVO = 18;
// ---------------- SETTINGS ----------------
const int   SERVO_HZ   = 50;       // SG90 is analog: keep 50
const float US_PER_DEG = 10.5f;
const int   CENTER_US  = 1500;
const uint8_t MPU = 0x68;          // AD0 -> GND (or not connected)

const float FS = 500.0f, DT = 1.0f / FS, TWO_PI_F = 6.28318531f;
const uint32_t LOOP_US = 2000;
const int PWM_BITS = 14;
float bias[3] = {0, 0, 0};
int axis = 0; float axisSign = 1;
float ampDeg = 4.0f;
char servoLabel = 'A';
int runNo = 0;
uint32_t nextTick;

bool mpuInit() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0x01);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x19); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(0x01); Wire.endTransmission();  // DLPF 188 Hz
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();  // +-500 dps
  return true;
}

bool gyro(float g[3]) {
  Wire.beginTransmission(MPU); Wire.write(0x43);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (size_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) { int16_t v = (Wire.read() << 8) | Wire.read(); g[i] = v / 65.5f - bias[i]; }
  return true;
}

void servoBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_SERVO, SERVO_HZ, PWM_BITS);
#else
  ledcSetup(0, SERVO_HZ, PWM_BITS); ledcAttachPin(PIN_SERVO, 0);
#endif
}

void servoDeg(float d) {
  float us = CENTER_US + d * US_PER_DEG;
  uint32_t duty = (uint32_t)(us * SERVO_HZ * (float)((1 << PWM_BITS) - 1) / 1e6f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(0, duty);
#endif
}

void waitTick() { while ((int32_t)(micros() - nextTick) < 0) {} nextTick += LOOP_US; }

void measureBias() {
  float s[3] = {0, 0, 0}; float b0[3] = {bias[0], bias[1], bias[2]};
  bias[0] = bias[1] = bias[2] = 0;
  for (int k = 0; k < 500; k++) { float g[3]; if (gyro(g)) for (int i = 0; i < 3; i++) s[i] += g[i]; delay(2); }
  for (int i = 0; i < 3; i++) bias[i] = s[i] / 500;
  (void)b0;
}

// Lock-in at one frequency: returns lag (rad) and gain (actual/commanded)
void probe(float f, float amp, float secs, float& lag, float& g, float axisRms[3]) {
  float zrR = 0, zrI = 0, zuR = 0, zuI = 0;
  int n = (int)(secs * FS), skip = (int)(0.3f * FS);
  for (int i = 0; i < 3; i++) axisRms[i] = 0;
  nextTick = micros();
  for (int k = 0; k < n; k++) {
    waitTick();
    float t = k * DT, u = amp * sinf(TWO_PI_F * f * t);
    servoDeg(u);
    float gg[3];
    if (!gyro(gg)) continue;
    if (k > skip) {
      for (int i = 0; i < 3; i++) axisRms[i] += gg[i] * gg[i];
      float r = axisSign * gg[axis], cr = cosf(TWO_PI_F * f * t), ci = -sinf(TWO_PI_F * f * t);
      zrR += r * cr; zrI += r * ci; zuR += u * cr; zuI += u * ci;
    }
  }
  servoDeg(0);
  float om = TWO_PI_F * f, dr = -om * zuI, di = om * zuR, den = dr * dr + di * di + 1e-12f;
  float Gr = (zrR * dr + zrI * di) / den, Gi = (zrI * dr - zrR * di) / den;
  lag = -atan2f(Gi, Gr); while (lag < 0) lag += TWO_PI_F;
  g = sqrtf(Gr * Gr + Gi * Gi);
}

void findAxis() {
  Serial.println("# finding which gyro axis the servo turns (2 s)...");
  float lag, g, rms[3];
  axis = 0; axisSign = 1;
  probe(1.0f, 10.0f, 2.0f, lag, g, rms);
  for (int i = 1; i < 3; i++) if (rms[i] > rms[axis]) axis = i;
  probe(1.0f, 10.0f, 2.0f, lag, g, rms);
  if (lag > 1.5708f && lag < 4.7124f) axisSign = -1;     // mounted the other way round
  Serial.printf("# servo turns about gyro axis %c (sign %+d), 1 Hz gain %.2f\n", "XYZ"[axis], (int)axisSign, g);
  if (g < 0.3f) Serial.println("# WARNING: very small motion seen - is the MPU really on the horn?");
}

void sweep() {
  runNo++;
  const float F[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
  Serial.println("run,servo,freq_hz,amp_deg,lag_deg,tau_ms,gain,breakeven_hz");
  for (float f : F) {
    float lag, g, rms[3];
    probe(f, ampDeg, 1.3f, lag, g, rms);
    float tau = lag / (TWO_PI_F * f);
    Serial.printf("%d,%c,%.0f,%.0f,%.1f,%.1f,%.3f,%.2f\n", runNo, servoLabel, f, ampDeg, lag * 57.2958f, tau * 1000, g,
                  1.0f / (6.0f * tau));
    delay(200);
  }
  Serial.println("# breakeven_hz = 1/(6*tau): above this a REACTIVE stabiliser makes shaking worse");
}

void stepTest() {
  Serial.println("step,servo,dead_ms,t90_ms");
  for (int s = 0; s < 5; s++) {
    servoDeg(0); delay(600);
    float ang = 0; int tDead = -1, t90 = -1;
    nextTick = micros();
    for (int k = 0; k < 250; k++) {              // 0.5 s
      waitTick();
      servoDeg(10.0f);
      float g[3]; if (!gyro(g)) continue;
      float r = axisSign * g[axis];
      ang += r * DT;
      if (tDead < 0 && r > 20.0f) tDead = k * 2;
      if (t90 < 0 && ang > 9.0f) t90 = k * 2;
    }
    Serial.printf("%d,%c,%d,%d\n", s + 1, servoLabel, tDead, t90);
    servoDeg(0); delay(600);
  }
  Serial.println("# dead_ms = time before the servo starts moving; t90_ms = time to reach 90% of a 10 deg step");
}

void help() {
  Serial.println("# r sweep | s step test | a amplitude 4/8 deg | n next servo label | h help");
  Serial.printf("# servo %c, amplitude %.0f deg\n", servoLabel, ampDeg);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  servoBegin(); servoDeg(0);
  if (!mpuInit()) { Serial.println("# ERROR: MPU-6050 not found. Check SDA/SCL/VCC/GND."); while (1) delay(1000); }
  delay(500);
  Serial.println("# keep everything still: measuring gyro bias...");
  measureBias();
  findAxis();
  help();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'r') sweep();
  else if (c == 's') stepTest();
  else if (c == 'a') { ampDeg = (ampDeg < 6) ? 8.0f : 4.0f; help(); }
  else if (c == 'n') { servoLabel++; measureBias(); findAxis(); help(); }
  else if (c == 'h') help();
}
