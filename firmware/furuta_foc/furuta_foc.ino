/*
 * Furuta Pendulum — Torque-Source LQR Balance (GM3506 + TMC6300 + AS5048A + AS5600)
 *
 * Ben Katz's architecture: LQR outputs motor voltage directly. No velocity
 * integration, no dither — the gimbal motor produces smooth torque at any speed.
 *
 * Wiring:
 *   Motor:    25->UH 26->UL 27->VH 14->VL 4->WH 13->WL (TMC6300)
 *   Arm enc:  5->CS 18->SCK 23->MOSI 19->MISO (AS5048A SPI, 14-bit)
 *   Pend enc: 21->SDA 22->SCL (AS5600 I2C, 12-bit, theta=0 upright)
 *   Power:    TMC6300 VIO->3V3, VIN->11V
 *
 * Commands (Serial 115200):
 *   bal           arm balance (lift the rod to upright)
 *   t <volts>     direct torque/voltage
 *   s / 0         stop
 *   k <4 gains>   set LQR gains
 *   tr <deg>      theta trim
 *   hand <deg>    handoff window
 *   params        print all parameters
 *   calhang       calibrate AS5600 (pendulum hanging)
 *   raw           print AS5600 raw angle
 */
#include <SPI.h>
#include <Wire.h>
#include <math.h>

// === Pin definitions ===
#define UH 25
#define UL 26
#define VH 27
#define VL 14
#define WH  4
#define WL 13
#define CS_PIN 5
#define SDA_PIN 21
#define SCL_PIN 22

// === Motor parameters ===
const int POLE_PAIRS = 11;
const float V_SUPPLY = 11.0f;
const int PWM_MAX = 255;
const float V_LIMIT_MAX = 10.0f;

// === FOC calibration (found by auto-sweep) ===
int foc_dir = -1;
float foc_offset = 0.0f;

// === AS5600 (pendulum theta, I2C) ===
#define AS5600_ADDR 0x36
#define RAW_ANGLE_H 0x0C
int UPRIGHT_RAW = 0;
const int AS5600_MAX_RAW_STEP = 768;

// === LQR + Observer (from balance_torque.py) ===
const float AD[16] = {1.000000f, -0.001050f, 0.004855f, -0.000002f,
                      0.000000f, 1.003084f, 0.000087f, 0.005005f,
                      0.000000f, -0.416259f, 0.942374f, -0.001050f,
                      0.000000f, 1.231765f, 0.034604f, 1.003084f};
const float BD[4] = {0.002139f, -0.001284f, 0.847440f, -0.508886f};
const float LOBS[12] = {0.990201f, -0.001070f, 0.004634f,
                        -0.000021f, 1.064660f, -0.000054f,
                        0.000928f, -0.428129f, 0.899271f,
                        -0.004199f, 15.391941f, 0.005799f};
float Kgain[4] = {-4.656349f, -62.347487f, -1.531077f, -4.535903f};

// === Runtime state ===
enum RunMode : uint8_t { MODE_IDLE, MODE_MANUAL, MODE_BAL_ARMED, MODE_BALANCING };
RunMode run_mode = MODE_IDLE;

float bal_theta_ref = 0.0f;
float bal_handoff_rad = 5.0f * PI / 180.0f;
float bal_handoff_thd = 2.0f;
const float BAL_FALL_RAD = 30.0f * PI / 180.0f;
const float BAL_V_MAX = 400.0f;
float voltage_limit = 6.0f;
float manual_voltage = 0.0f;

float xhat[4] = {0, 0, 0, 0};
float bal_prev_V = 0.0f;

// Sensor state
float phi_angle = 0.0f;          // arm angle from AS5048A [rad]
float phi_prev = 0.0f;
float phi_full = 0.0f;           // unwrapped arm angle
float phi_dot_filt = 0.0f;
float theta_angle = 0.0f;        // pendulum from upright [rad]
float theta_prev_raw = 0.0f;
float theta_dot_filt = 0.0f;
bool sensor_init = false;
uint16_t as5600_last_raw = 0;
bool as5600_valid = false;

unsigned long loop_us = 0;
const unsigned long LOOP_PERIOD_US = 5000;  // 200 Hz

char cmd_buf[64];
uint8_t cmd_len = 0;

// ============================================================
// AS5048A (arm encoder, SPI)
// ============================================================
uint16_t readAS5048A() {
  uint16_t command = 0x3FFF | (1 << 14);
  uint16_t temp = command; int parity = 0;
  while (temp) { parity ^= (temp & 1); temp >>= 1; }
  if (parity) command |= (1 << 15);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW); SPI.transfer16(command); digitalWrite(CS_PIN, HIGH);
  delayMicroseconds(1);
  digitalWrite(CS_PIN, LOW); uint16_t r = SPI.transfer16(0xFFFF); digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return r & 0x3FFF;
}

// ============================================================
// AS5600 (pendulum encoder, I2C)
// ============================================================
bool readAS5600(uint16_t &raw) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(RAW_ANGLE_H);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(AS5600_ADDR, 2);
  if (Wire.available() < 2) return false;
  uint8_t h = Wire.read(), l = Wire.read();
  raw = ((h & 0x0F) << 8) | l;
  return true;
}

float wrapToPi(float x) {
  while (x > PI) x -= 2.0f * PI;
  while (x < -PI) x += 2.0f * PI;
  return x;
}

// ============================================================
// Motor drive (FOC)
// ============================================================
void setFOC(float elec_angle, float voltage) {
  float duty = fabsf(voltage) / V_SUPPLY;
  if (duty > 1.0f) duty = 1.0f;
  float q = elec_angle + ((voltage >= 0) ? (PI/2.0f) : (-PI/2.0f));
  float a = duty * (sinf(q)*0.5f+0.5f);
  float b = duty * (sinf(q-2.094f)*0.5f+0.5f);
  float c = duty * (sinf(q+2.094f)*0.5f+0.5f);
  float mn = min(a, min(b, c));
  float an = a-mn, bn = b-mn, cn = c-mn;
  analogWrite(UH, (int)(an*PWM_MAX));
  analogWrite(VH, (int)(bn*PWM_MAX));
  analogWrite(WH, (int)(cn*PWM_MAX));
  digitalWrite(UL, (an<0.01f)?HIGH:LOW);
  digitalWrite(VL, (bn<0.01f)?HIGH:LOW);
  digitalWrite(WL, (cn<0.01f)?HIGH:LOW);
}

void motorOff() {
  analogWrite(UH, 0); analogWrite(VH, 0); analogWrite(WH, 0);
  digitalWrite(UL, LOW); digitalWrite(VL, LOW); digitalWrite(WL, LOW);
}

void driveVoltage(float V) {
  float sa = readAS5048A() * 2.0f * PI / 16384.0f;
  float ea = foc_dir * sa * POLE_PAIRS - foc_offset;
  V = constrain(V, -voltage_limit, voltage_limit);
  setFOC(ea, V);
}

// ============================================================
// Sensor update
// ============================================================
void updateSensors(float dt) {
  // AS5048A: arm angle (phi)
  float sa = readAS5048A() * 2.0f * PI / 16384.0f;
  if (!sensor_init) {
    phi_prev = sa;
    sensor_init = true;
  }
  float d_phi = sa - phi_prev;
  if (d_phi > PI) d_phi -= 2.0f*PI;
  if (d_phi < -PI) d_phi += 2.0f*PI;
  phi_full += d_phi * foc_dir;
  phi_prev = sa;
  phi_angle = phi_full;
  if (dt > 0) phi_dot_filt = 0.85f * phi_dot_filt + 0.15f * (d_phi * foc_dir / dt);

  // AS5600: pendulum angle (theta)
  uint16_t raw;
  if (readAS5600(raw)) {
    if (as5600_valid) {
      int step = (int)raw - (int)as5600_last_raw;
      if (step > 2048) step -= 4096;
      if (step < -2048) step += 4096;
      if (abs(step) < AS5600_MAX_RAW_STEP) {
        as5600_last_raw = raw;
      }
    } else {
      as5600_last_raw = raw;
      as5600_valid = true;
    }
  }
  float new_theta = -wrapToPi((as5600_last_raw - UPRIGHT_RAW) * 2.0f * PI / 4096.0f);
  if (dt > 0) {
    float d_theta = wrapToPi(new_theta - theta_angle);
    theta_dot_filt = 0.5f * theta_dot_filt + 0.5f * (d_theta / dt);
  }
  theta_angle = new_theta;
}

// ============================================================
// FOC auto-calibration
// ============================================================
void calibrateFOC() {
  Serial.println("# FOC calibrating...");
  float best_motion = 0, best_offset = 0;
  int best_dir = 1;
  for (int dir = -1; dir <= 1; dir += 2) {
    for (int k = 0; k < 12; k++) {
      float offset = k * (2.0f * PI / 12.0f);
      float start = readAS5048A() * 2.0f * PI / 16384.0f;
      unsigned long t0 = millis();
      while (millis() - t0 < 200) {
        float sa = readAS5048A() * 2.0f * PI / 16384.0f;
        float ea = dir * sa * POLE_PAIRS - offset;
        setFOC(ea, 4.0f);
        delayMicroseconds(200);
      }
      float end = readAS5048A() * 2.0f * PI / 16384.0f;
      motorOff(); delay(150);
      float motion = end - start;
      if (motion > PI) motion -= 2.0f*PI;
      if (motion < -PI) motion += 2.0f*PI;
      if (fabsf(motion) > fabsf(best_motion)) {
        best_motion = motion; best_offset = offset; best_dir = dir;
      }
    }
  }
  foc_dir = best_dir;
  foc_offset = best_offset;
  motorOff();
  Serial.print("# FOC: dir="); Serial.print(foc_dir);
  Serial.print(" offset="); Serial.print(foc_offset * 57.3f, 0);
  Serial.print(" motion="); Serial.println(best_motion * 57.3f, 1);
}

// ============================================================
// Balance step
// ============================================================
void balanceStep(float dt) {
  if (run_mode == MODE_BAL_ARMED) {
    motorOff();
    if (fabsf(theta_angle - bal_theta_ref) < bal_handoff_rad
        && fabsf(theta_dot_filt) < bal_handoff_thd) {
      xhat[0] = phi_angle; xhat[1] = theta_angle;
      xhat[2] = phi_dot_filt; xhat[3] = theta_dot_filt;
      bal_prev_V = 0.0f;
      run_mode = MODE_BALANCING;
      Serial.println("# BALANCE engaged");
    }
    return;
  }

  if (fabsf(theta_angle - bal_theta_ref) > BAL_FALL_RAD) {
    run_mode = MODE_BAL_ARMED;
    motorOff();
    Serial.println("# balance lost -> re-arming");
    return;
  }

  // Observer: xhat[k] = AD*xhat[k-1] + BD*V[k-1] + L*(y - C*xhat[k-1])
  float in0 = phi_angle - xhat[0];
  float in1 = wrapToPi(theta_angle - xhat[1]);
  float in2 = phi_dot_filt - xhat[2];
  float xn[4];
  for (int i = 0; i < 4; i++) {
    float ax = AD[i*4]*xhat[0] + AD[i*4+1]*xhat[1] + AD[i*4+2]*xhat[2] + AD[i*4+3]*xhat[3];
    float lx = LOBS[i*3]*in0 + LOBS[i*3+1]*in1 + LOBS[i*3+2]*in2;
    xn[i] = ax + BD[i]*bal_prev_V + lx;
  }
  for (int i = 0; i < 4; i++) xhat[i] = xn[i];

  // LQR: V = -K * xhat
  float th_err = xhat[1] - bal_theta_ref;
  float V = -(Kgain[0]*xhat[0] + Kgain[1]*th_err + Kgain[2]*xhat[2] + Kgain[3]*xhat[3]);
  V = constrain(V, -voltage_limit, voltage_limit);

  bal_prev_V = V;
  driveVoltage(V);

  // Telemetry
  static unsigned long last_print = 0;
  if (millis() - last_print > 250) {
    last_print = millis();
    Serial.print("# bal th="); Serial.print(theta_angle * 57.3f, 1);
    Serial.print(" phi="); Serial.print(phi_angle * 57.3f, 0);
    Serial.print(" V="); Serial.print(V, 2);
    Serial.print(" thd="); Serial.println(xhat[3], 1);
  }
}

// ============================================================
// Command handling
// ============================================================
void handleCommand(char *cmd) {
  while (*cmd == ' ') cmd++;
  size_t len = strlen(cmd);
  while (len > 0 && cmd[len-1] == ' ') cmd[--len] = '\0';
  for (size_t i = 0; cmd[i]; i++) cmd[i] = tolower(cmd[i]);
  if (!*cmd) return;

  if (!strcmp(cmd, "s") || !strcmp(cmd, "0")) {
    run_mode = MODE_IDLE; manual_voltage = 0; motorOff();
    Serial.println("# STOP"); return;
  }
  if (!strcmp(cmd, "bal")) {
    run_mode = MODE_BAL_ARMED;
    Serial.println("# balance armed: lift the rod upright"); return;
  }
  if (!strcmp(cmd, "params") || !strcmp(cmd, "?")) {
    Serial.print("# K="); for (int i=0;i<4;i++) { Serial.print(Kgain[i],2); Serial.print(i<3?",":"|"); }
    Serial.print(" vlim="); Serial.print(voltage_limit, 1);
    Serial.print(" tr="); Serial.print(bal_theta_ref*57.3f, 1);
    Serial.print(" hand="); Serial.print(bal_handoff_rad*57.3f, 1);
    Serial.print(" mode="); Serial.println(run_mode);
    return;
  }
  if (!strcmp(cmd, "raw")) {
    uint16_t r; if (readAS5600(r)) {
      float th = -wrapToPi((r - UPRIGHT_RAW) * 2.0f * PI / 4096.0f);
      Serial.print("# raw="); Serial.print(r);
      Serial.print(" UP="); Serial.print(UPRIGHT_RAW);
      Serial.print(" th="); Serial.println(th * 57.3f, 1);
    } return;
  }
  if (!strcmp(cmd, "calhang")) {
    uint16_t r; if (readAS5600(r)) {
      UPRIGHT_RAW = (r + 2048) % 4096;
      Serial.print("# UPRIGHT_RAW="); Serial.println(UPRIGHT_RAW);
    } return;
  }
  if (!strcmp(cmd, "calup")) {
    uint16_t r; if (readAS5600(r)) {
      UPRIGHT_RAW = r;
      Serial.print("# UPRIGHT_RAW="); Serial.println(UPRIGHT_RAW);
    } return;
  }

  float val;
  if (sscanf(cmd, "t %f", &val) == 1) {
    manual_voltage = val; run_mode = MODE_MANUAL;
    Serial.print("# torque "); Serial.println(val, 1); return;
  }
  if (sscanf(cmd, "tr %f", &val) == 1) {
    bal_theta_ref = val * PI / 180.0f;
    Serial.print("# tr="); Serial.println(val, 1); return;
  }
  if (sscanf(cmd, "hand %f", &val) == 1) {
    bal_handoff_rad = val * PI / 180.0f;
    Serial.print("# hand="); Serial.println(val, 1); return;
  }
  if (sscanf(cmd, "vlim %f", &val) == 1) {
    voltage_limit = constrain(val, 0.5f, V_LIMIT_MAX);
    Serial.print("# vlim="); Serial.println(voltage_limit, 1); return;
  }
  if (!strncmp(cmd, "k ", 2)) {
    float v[4]; char *p = cmd+2; bool ok = true;
    for (int i=0; i<4; i++) {
      char *end; v[i] = strtof(p, &end);
      if (p == end) { ok = false; break; }
      p = end;
    }
    if (ok) {
      for (int i=0;i<4;i++) Kgain[i] = v[i];
      Serial.print("# K="); for (int i=0;i<4;i++) { Serial.print(Kgain[i],2); Serial.print(i<3?",":" "); }
      Serial.println();
    } else Serial.println("# usage: k <phi> <th> <phid> <thd>");
    return;
  }
  Serial.println("# cmds: bal s t<V> k<4> tr<d> hand<d> vlim<V> raw calhang calup params");
}

// ============================================================
// Setup & Loop
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(UH, OUTPUT); pinMode(UL, OUTPUT);
  pinMode(VH, OUTPUT); pinMode(VL, OUTPUT);
  pinMode(WH, OUTPUT); pinMode(WL, OUTPUT);
  motorOff();

  // SPI (AS5048A)
  pinMode(CS_PIN, OUTPUT); digitalWrite(CS_PIN, HIGH);
  SPI.begin(18, 19, 23, CS_PIN);

  // I2C (AS5600)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(5);

  delay(500);

  // FOC auto-calibration
  calibrateFOC();

  // Init sensors
  updateSensors(0);
  phi_full = 0;
  loop_us = micros();

  Serial.println("# Furuta FOC Balance (GM3506 + AS5048A + AS5600)");
  Serial.println("# cmds: bal | t <V> | s | k <4> | tr <deg> | params | calhang | raw");
}

void loop() {
  unsigned long now = micros();
  float dt = (now - loop_us) * 1e-6f;
  if (dt < LOOP_PERIOD_US * 1e-6f) return;
  loop_us = now;

  updateSensors(dt);

  switch (run_mode) {
    case MODE_BAL_ARMED:
    case MODE_BALANCING:
      balanceStep(dt);
      break;
    case MODE_MANUAL:
      driveVoltage(manual_voltage);
      break;
    default:
      motorOff();
      break;
  }

  // Serial commands
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      cmd_buf[cmd_len] = '\0';
      handleCommand(cmd_buf);
      cmd_len = 0;
    } else if (ch >= 32 && ch <= 126 && cmd_len < sizeof(cmd_buf)-1) {
      cmd_buf[cmd_len++] = (char)ch;
    }
  }
}
