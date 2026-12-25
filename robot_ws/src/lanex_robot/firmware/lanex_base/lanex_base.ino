// =====================================================================
//  LANEX robot - ESP32 base firmware (talks to the Raspberry Pi over USB serial)
//  Board: "ESP32 Dev Module".  Serial: 115200 baud, text lines ending in '\n'.
//  Same pin map as esp32_hw_test.ino (WIRING.md).
//  Libraries (Arduino library manager): "VL53L0X" and "VL53L1X", both by Pololu.
//
//  Pi -> ESP32 (one command per line)
//    V <left> <right>        wheel speed targets in rad/s (closed loop, PI on the encoders)
//    P <left> <right>        raw PWM -1023..1023 (open loop, for tests)
//    K <kff> <kp> <ki> <pwm_min>   change the speed controller (see SETTINGS)
//    Z                       zero the encoders
//    B                       re-measure the gyro bias (robot must be still for 1 s)
//    ?                       print the info line again
//    R                       restart the ESP32 (only while the wheels stand still)
//    M <ms>                  time per ToF measurement, 20 to 66 ms (only while the wheels stand still)
//    T [0|1]                 print 10 ToF measurements in full; 0 = default mode, 1 = long range mode (VL53L0X)
//    F <size> <md5>          new firmware over this same link (tools: update_esp32.sh); only while the motors are stopped
//  Any V or P must be repeated at least every 300 ms, or the motors stop (watchdog).
//
//  ESP32 -> Pi
//    S <ms> <encL> <encR> <ax> <ay> <az> <gx> <gy> <gz> <wL> <wR> <pwmL> <pwmR>     50 Hz
//        encoder counts (x4), accel m/s^2, gyro rad/s (robot frame: x forward, y left, z up),
//        measured wheel speeds rad/s, PWM applied
//    U <ms> <i> <cm>         one sonar reading, i = 0 left / 1 center / 2 right, cm = -1 for no echo  (~10 Hz each)
//                            With a ToF laser sensor (VL53L0X or VL53L1X on SDA 21 / SCL 22, VIN 3.3 V) the ESP32 finds it by
//                            itself, sends it as i = 1 (~20 Hz) and does not use the ultrasonics.
//    BTN                     the start button was pressed (the Pi toggles Start / Stop)
//    # ...                   info / log lines (the Pi just logs them)
//
//  START BUTTON: the ESP32 board's own BOOT button (GPIO 0) works with no wiring. For a button on the robot's
//  body, wire a push button from GPIO 15 to GND. Press = Start, press again = Stop.
//
//  SAFETY: first tests with the wheels off the ground. Motors stop 300 ms after the last command.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Update.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <stdarg.h>

// ------------------------- PIN MAP (same as the test sketch) --------
#define PIN_L_EN    25
#define PIN_L_IN1   27
#define PIN_L_IN2   26
#define PIN_R_EN    13
#define PIN_R_IN1   17
#define PIN_R_IN2   16
#define PIN_ENC_L_A 32
#define PIN_ENC_L_B 33
#define PIN_ENC_R_A 18
#define PIN_ENC_R_B 19
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_TRIG_L  4
#define PIN_ECHO_L  34
#define PIN_TRIG_C  23
#define PIN_ECHO_C  35
#define PIN_TRIG_R  5
#define PIN_ECHO_R  36
#define PIN_TOF_SDA 23    // ToF on its own two wires (the old centre TRIG pin and the unused left TRIG pin);
#define PIN_TOF_SCL 4     // it may also share SDA 21 / SCL 22 with the IMU, the ESP32 looks at both places
#define PIN_BTN_BOOT 0    // on-board BOOT button (only read after boot, so it is safe)
#define PIN_BTN_EXT  15   // optional external button to GND (GPIO 14 is the UART to the Pi)

// ------------------------- SETTINGS ---------------------------------
// Direction fixes: if the hardware test says REVERSED and you would rather not move wires, flip these.
#define MOTOR_L_SIGN  1
#define MOTOR_R_SIGN  -1   // right motor runs backward on +PWM (checked 2026-12-22)
#define ENC_L_SIGN    1
#define ENC_R_SIGN    1

#define TICKS_PER_WHEEL_REV 1501.0f   // x4 counts per wheel turn: measured 10 turns, new motors L 1500 / R 1498 (2026-12-22)
#define PWM_FREQ      20000
#define PWM_BITS      10
#define PWM_MAX       1023
#define CMD_TIMEOUT_MS 300
#define LOOP_MS       20              // 50 Hz control + state line
#define SONAR_PERIOD_MS 33            // one sonar every 33 ms -> each ~10 Hz, no cross-talk
#define SONAR_TIMEOUT_US 25000        // ~4.3 m
#define TOF_MAX_MM    2000            // ToF: farther than this counts as a clear road
uint32_t tofBudget = 20000;           // us per measurement, 20 ms is the sensor's minimum; longer = sees farther (command M)

// speed controller: pwm = kff * target + kp * error + ki * integral(error),  +/- pwm_min to beat friction
float KFF = 20.0f;     // PWM per rad/s (new motors, measured 2026-12-22: PWM ~ 538 + 20 * w, wheels in the air)
float KP  = 16.0f;     // PWM per rad/s of error
float KI  = 75.0f;     // PWM per rad of accumulated error
int   PWM_MIN = 538;   // PWM where the wheels start to turn (new motors, measured 2026-12-22: still at 550, turning at 600)

// ---------------- link to the Pi --------------------------------------
// UART2 to the Raspberry Pi: ESP32 RX = GPIO 39 (VN) <- Pi pin 8 (TXD), ESP32 TX = GPIO 14 -> Pi pin 10 (RXD), GND-GND.
// Everything is also printed on the USB port, and commands are accepted from both, so the Arduino Serial Monitor still
// works for tests. Set LINK_UART 0 to use only the USB cable (Pi on USB).
#define LINK_UART   1
#define PIN_LINK_RX 39
#define PIN_LINK_TX 14
#define LINK_BAUD   115200

void out(const char *fmt, ...) {
  char b[200];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(b)) n = sizeof(b) - 1;
  Serial.write((const uint8_t *)b, n);
#if LINK_UART
  Serial2.write((const uint8_t *)b, n);
#endif
}

// --------------------------------------------------------------------
static const float TWO_PI_F = 6.2831853f;
volatile long encL = 0, encR = 0;
static const int8_t QDEC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
volatile uint8_t stL = 0, stR = 0;
void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  encL += QDEC[(stL << 2) | s]; stL = s;
}
void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  encR += QDEC[(stR << 2) | s]; stR = s;
}
long readEnc(volatile long &e) { noInterrupts(); long v = e; interrupts(); return v; }

// ---------------- motors -------------------------------------------
void pwmAttach(int pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  static int ch = 0;
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
  ch++;
#endif
}
void pwmWrite(int pin, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == PIN_L_EN ? 0 : 1, duty);
#endif
}
void setMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  pwmWrite(en, abs(pwm));
}

enum Mode { MODE_STOP, MODE_SPEED, MODE_PWM };
Mode mode = MODE_STOP;
float tgtL = 0, tgtR = 0;          // rad/s (MODE_SPEED)
int   rawL = 0, rawR = 0;          // PWM (MODE_PWM)
float iL = 0, iR = 0;              // integrators
float wL = 0, wR = 0;              // measured wheel speeds, rad/s (filtered)
int   outL = 0, outR = 0;          // PWM applied
uint32_t lastCmd = 0;

// The Pi sends "V 0 0" all the time while the robot waits, so MODE_STOP alone does not mean that it stands.
bool standing() {
  return mode == MODE_STOP || (mode == MODE_SPEED && tgtL == 0 && tgtR == 0 && fabsf(wL) < 0.05f && fabsf(wR) < 0.05f);
}

int speedCtl(float tgt, float w, float &integ, float dt) {
  if (fabsf(tgt) < 1e-3f) { integ = 0; return 0; }
  float err = tgt - w;
  integ += err * dt;
  float ilim = PWM_MAX / max(KI, 1.0f);
  integ = constrain(integ, -ilim, ilim);
  float u = KFF * tgt + KP * err + KI * integ;
  u += (tgt > 0 ? PWM_MIN : -PWM_MIN);
  // never push against the commanded direction (no jerky reversals at low speed)
  if ((tgt > 0 && u < 0) || (tgt < 0 && u > 0)) u = 0;
  return constrain((int)u, -PWM_MAX, PWM_MAX);
}

// ---------------- IMU (MPU6050 family) ------------------------------
bool imuOk = false;
uint8_t imuAddr = 0x68;
float gbx = 0, gby = 0, gbz = 0;   // gyro bias, raw
// Starts an I2C bus. A sensor that was interrupted in the middle of an answer can hold SDA low: clock it free first.
void busStart(TwoWire &w, int sda, int scl, uint32_t hz) {
  w.end();
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 18; i++) { digitalWrite(scl, i & 1); delayMicroseconds(10); }
  pinMode(sda, OUTPUT_OPEN_DRAIN); digitalWrite(sda, LOW); delayMicroseconds(10); digitalWrite(sda, HIGH);   // stop
  w.begin(sda, scl, hz);
  w.setTimeOut(5);
}
int imuBad = 0;                    // failed readings in a row
uint32_t imuTry = 0;
bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
void mpuWrite8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}
bool mpuReadRaw(int16_t v[7]) {
  Wire.beginTransmission(imuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  return true;
}
void gyroBias() {
  long sx = 0, sy = 0, sz = 0; int n = 0; int16_t v[7];
  for (int i = 0; i < 200; i++) { if (mpuReadRaw(v)) { sx += v[4]; sy += v[5]; sz += v[6]; n++; } delay(5); }
  if (n) { gbx = (float)sx / n; gby = (float)sy / n; gbz = (float)sz / n; }
  out("# gyro bias raw %.1f %.1f %.1f from %d samples\n", gbx, gby, gbz, n);
}
void imuInit() {
  imuOk = false;
  for (uint8_t a : {0x68, 0x69}) if (i2cPresent(a)) { imuAddr = a; imuOk = true; break; }
  if (!imuOk) {
    if (i2cPresent(0x4A) || i2cPresent(0x4B)) out("# IMU: BNO085 found, not supported by this firmware yet: IMU values are 0\n");
    else out("# IMU: none found on SDA 21 / SCL 22: IMU values are 0\n");
    return;
  }
  mpuWrite8(0x6B, 0x00);   // wake
  mpuWrite8(0x1A, 0x03);   // DLPF 44 Hz
  mpuWrite8(0x1B, 0x08);   // +-500 dps, 65.5 LSB/dps
  mpuWrite8(0x1C, 0x00);   // +-2 g, 16384 LSB/g
  delay(50);
  gyroBias();
}

// ---------------- ToF laser distance sensor, non-blocking ------------
// VL53L0X: 1.2 m as delivered, here set to its long range mode (about 2 m on a light object, less on a dark one).
// VL53L1X: up to 4 m, and its view can be made narrower (ROI). Both have address 0x29; the chip id tells which one it is.
VL53L0X tof0;
VL53L1X tof1;
int tofType = -1;                      // -1 none, 0 = VL53L0X, 1 = VL53L1X
uint32_t tofLast = 0, tofTry = 0;
TwoWire *tofBus = &Wire;
bool tofLong = true;                   // VL53L0X: long range mode
int tofShow = 0;                       // this many measurements are also printed in full (command T)
bool tofFitted = false;               // found at the start: never go back to the ultrasonics during this run
bool tofOwn = false;                   // on its own two pins
void tofBusRestart() { if (tofOwn) busStart(Wire1, PIN_TOF_SDA, PIN_TOF_SCL, 100000); }
bool tofInit() {
  tofType = -1;
  tofTry = millis();
  tofBus = nullptr;
  for (TwoWire *w : {&Wire, &Wire1}) { w->beginTransmission(0x29); if (w->endTransmission() == 0) { tofBus = w; break; } }
  if (!tofBus) return false;
  tofBus->beginTransmission(0x29); tofBus->write(0xC0); tofBus->endTransmission();
  uint8_t id = tofBus->requestFrom((uint8_t)0x29, (uint8_t)1) == 1 ? tofBus->read() : 0;
  bool ok;
  if (id == 0xEE) {
    tof0.setBus(tofBus);
    tof0.setTimeout(100);
    ok = tof0.init() && (!tofLong || (tof0.setSignalRateLimit(0.1f)
         && tof0.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18)
         && tof0.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14)))
         && (tof0.setMeasurementTimingBudget(tofBudget) || tof0.setMeasurementTimingBudget(tofBudget = 33000));
    if (ok) { tof0.startContinuous(); tofType = 0; }
  } else {
    tof1.setBus(tofBus);
    tof1.setTimeout(100);
    ok = tof1.init() && tof1.setDistanceMode(VL53L1X::Long) && tof1.setMeasurementTimingBudget(max(tofBudget, (uint32_t)33000));
    if (ok) { tof1.setROISize(8, 8); tof1.startContinuous(max(tofBudget, (uint32_t)33000) / 1000); tofType = 1; }   // ~20 deg instead of 27
  }
  tofLast = millis();
  if (ok) out("# ToF: %s found on %s, range up to %d mm, ultrasonics not used\n", tofType ? "VL53L1X" : "VL53L0X",
              tofBus == &Wire ? "SDA 21 / SCL 22" : "SDA 23 / SCL 4", TOF_MAX_MM);
  else out("# ToF: a sensor answers at 0x29 but does not start\n");
  return ok;
}
// Sends nothing when the sensor stops working: the Pi then sees "no data" and stops, instead of believing in a clear road.
void tofStep() {
  static uint32_t t = 0;
  if (millis() - t < 3) return;
  t = millis();
  float mm = -1;
  if (tofType == 0) {
    if ((tof0.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0 || tof0.last_status) return;
    uint8_t st = (tof0.readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;       // 11 = a valid measurement
    uint16_t d = tof0.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    if (tof0.last_status) return;
    if (tofShow > 0) {
      tofShow--;
      float sig = tof0.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 6) / 128.0f, amb = tof0.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 8) / 128.0f;
      out("# ToF raw %u mm status %u signal %.2f ambient %.2f Mcps spads %.1f %s\n", d, st, sig, amb,
          tof0.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 2) / 256.0f, tofLong ? "long" : "default");
    }
    tof0.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (st == 11) mm = d;
  } else {
    if (!tof1.dataReady() || tof1.last_status) return;
    uint16_t d = tof1.read(false);
    if (tof1.last_status) return;
    if (tof1.ranging_data.range_status == VL53L1X::RangeValid) mm = d;
  }
  if (mm > TOF_MAX_MM) mm = -1;
  tofLast = millis();
  out("U %lu 1 %.1f\n", (unsigned long)tofLast, mm < 0 ? -1.0f : mm / 10.0f);
}

// ---------------- sonars, non-blocking -------------------------------
const int TRIG[3] = {PIN_TRIG_L, PIN_TRIG_C, PIN_TRIG_R};
const int ECHO[3] = {PIN_ECHO_L, PIN_ECHO_C, PIN_ECHO_R};
volatile uint32_t echoRise[3] = {0, 0, 0}, echoFall[3] = {0, 0, 0};
volatile bool echoDone[3] = {false, false, false};
void IRAM_ATTR echoIsr(int i) {
  uint32_t t = micros();
  if (digitalRead(ECHO[i])) echoRise[i] = t;
  else if (echoRise[i]) { echoFall[i] = t; echoDone[i] = true; }
}
void IRAM_ATTR echo0() { echoIsr(0); }
void IRAM_ATTR echo1() { echoIsr(1); }
void IRAM_ATTR echo2() { echoIsr(2); }
int sonarIdx = 0;
bool sonarBusy = false;
uint32_t sonarT0 = 0, sonarLast = 0;

void sonarStep() {
  uint32_t now = micros();
  if (sonarBusy) {
    int i = sonarIdx;
    if (echoDone[i] || now - sonarT0 > SONAR_TIMEOUT_US + 2000) {
      float cm = -1;
      if (echoDone[i]) cm = (echoFall[i] - echoRise[i]) * 0.01715f;
      out("U %lu %d %.1f\n", (unsigned long)millis(), i, cm);
      sonarBusy = false;
      sonarIdx = (sonarIdx + 1) % 3;
    }
    return;
  }
  if (millis() - sonarLast < SONAR_PERIOD_MS) return;
  sonarLast = millis();
  int i = sonarIdx;
  noInterrupts(); echoRise[i] = 0; echoFall[i] = 0; echoDone[i] = false; interrupts();
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  sonarT0 = micros();
  sonarBusy = true;
}

// ---------------- commands -------------------------------------------
void info() {
  out("# LANEX base v2 | dist %s | ticks/rev %.0f | imu %s 0x%02X | KFF %.1f KP %.1f KI %.1f PWM_MIN %d | watchdog %d ms | tof %u ms\n",
                tofType == 0 ? "VL53L0X" : tofType == 1 ? "VL53L1X" : tofFitted ? "ToF lost" : "ultrasonic", TICKS_PER_WHEEL_REV, imuOk ? "MPU6050" : "none", imuAddr, KFF, KP, KI, PWM_MIN, CMD_TIMEOUT_MS, (unsigned)(tofBudget / 1000));
}

char buf[96]; int blen = 0;      // USB
char buf2[96]; int blen2 = 0;    // UART to the Pi
// New firmware over the link: 1024-byte blocks, each answered with "K <bytes so far>". The old firmware stays until the
// complete new one is written and its MD5 is right.
void updateFirmware(Stream &port, uint32_t size, const char *md5) {
  if (mode != MODE_STOP) { port.print("# update refused: the motors are on\n"); return; }
  setMotor(PIN_L_EN, PIN_L_IN1, PIN_L_IN2, 0); setMotor(PIN_R_EN, PIN_R_IN1, PIN_R_IN2, 0);
  if (!Update.begin(size) || !Update.setMD5(md5)) { Update.abort(); port.print("# update failed: no room\n"); return; }
  static uint8_t block[1024];
  uint32_t done = 0;
  port.print("K 0\n");
  while (done < size) {
    size_t want = min((uint32_t)sizeof(block), size - done), n = 0;
    uint32_t t = millis();
    while (n < want && millis() - t < 3000) { int a = port.available(); if (a > 0) { n += port.readBytes(block + n, min((size_t)a, want - n)); t = millis(); } else delay(1); }
    if (n < want || Update.write(block, want) != want) { Update.abort(); port.printf("# update failed at %u, the old firmware stays\n", (unsigned)done); return; }
    done += want;
    port.printf("K %u\n", (unsigned)done);
  }
  if (!Update.end()) { port.printf("# update failed: %s, the old firmware stays\n", Update.errorString()); return; }
  port.print("# update ok, restarting\n");
  port.flush(); delay(100);
  ESP.restart();
}

void handleLine(char *s, Stream &port) {
  float a, b, c, d;
  switch (s[0]) {
    case 'V': if (sscanf(s + 1, "%f %f", &a, &b) == 2) { tgtL = a; tgtR = b; mode = MODE_SPEED; lastCmd = millis(); } break;
    case 'P': if (sscanf(s + 1, "%f %f", &a, &b) == 2) { rawL = (int)a; rawR = (int)b; mode = MODE_PWM; lastCmd = millis(); } break;
    case 'K': if (sscanf(s + 1, "%f %f %f %f", &a, &b, &c, &d) == 4) { KFF = a; KP = b; KI = c; PWM_MIN = (int)d; iL = iR = 0; info(); } break;
    case 'Z': noInterrupts(); encL = encR = 0; interrupts(); out("# encoders zeroed\n"); break;
    case 'B': if (imuOk) gyroBias(); break;
    case '?': case 'h': info(); break;
    case 'T': if (sscanf(s + 1, "%f", &a) == 1 && standing() && tofType == 0) { tofLong = a > 0.5f; tofInit(); } tofShow = 10; break;
    case 'M': if (sscanf(s + 1, "%f", &a) == 1 && a >= 20 && a <= 66 && standing()) { tofBudget = (uint32_t)(a * 1000); if (tofType >= 0) { tofBusRestart(); tofInit(); } } break;
    case 'R': if (standing()) { out("# restarting\n"); Serial.flush(); Serial2.flush(); delay(50); ESP.restart(); } else out("# not restarted: the wheels are turning\n"); break;
    case 'F': { unsigned size; char md5[33]; if (sscanf(s + 1, "%u %32s", &size, md5) == 2 && strlen(md5) == 32) updateFirmware(port, size, md5); } break;
  }
}

void readCommands(Stream &port, char *b, int &len) {
  while (port.available()) {
    char ch = port.read();
    if (ch == '\n' || ch == '\r') { if (len) { b[len] = 0; len = 0; handleLine(b, port); } }
    else if (len < 95) b[len++] = ch;
  }
}

// ---------------- setup / loop ---------------------------------------
void setup() {
  for (int p : {PIN_L_IN1, PIN_L_IN2, PIN_R_IN1, PIN_R_IN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmAttach(PIN_L_EN); pwmAttach(PIN_R_EN);
  setMotor(PIN_L_EN, PIN_L_IN1, PIN_L_IN2, 0);
  setMotor(PIN_R_EN, PIN_R_IN1, PIN_R_IN2, 0);

  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
#if LINK_UART
  Serial2.setRxBufferSize(2048);       // a whole block of a firmware update
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
#endif
  delay(200);

  for (int p : {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B}) pinMode(p, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrR, CHANGE);

  for (int i = 0; i < 3; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_L), echo0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_C), echo1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_R), echo2, CHANGE);

  pinMode(PIN_BTN_BOOT, INPUT_PULLUP);
  pinMode(PIN_BTN_EXT, INPUT_PULLUP);

  busStart(Wire, PIN_SDA, PIN_SCL, 400000);
  imuInit();
  tofOwn = true;
  tofBusRestart();
  tofInit();
  tofFitted = tofBus != nullptr;       // also when it answers but does not start yet: it is tried again
  tofOwn = tofBus == &Wire1;
  if (!tofOwn) {              // nothing there: give the two pins back to the ultrasonics
    Wire1.end();
    for (int p : {PIN_TOF_SDA, PIN_TOF_SCL}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  }
  info();
}

void loop() {
  // commands
  readCommands(Serial, buf, blen);
#if LINK_UART
  readCommands(Serial2, buf2, blen2);
#endif
  // watchdog
  if (mode != MODE_STOP && millis() - lastCmd > CMD_TIMEOUT_MS) { mode = MODE_STOP; tgtL = tgtR = 0; rawL = rawR = 0; }

  if (tofType >= 0) {
    tofStep();
    if (millis() - tofLast > 1000) { tofType = -1; out("# ToF: no answer any more\n"); }
  } else if (tofFitted) {
    if (standing() && millis() - tofTry > 2000) { tofBusRestart(); tofInit(); }      // takes a moment: only while standing
  } else sonarStep();

  // start button: report each press once (50 ms debounce)
  static bool btnWas = false; static uint32_t btnT = 0;
  bool btn = digitalRead(PIN_BTN_BOOT) == LOW || digitalRead(PIN_BTN_EXT) == LOW;
  if (btn != btnWas && millis() - btnT > 50) {
    btnT = millis(); btnWas = btn;
    if (btn) out("BTN\n");
  }

  if (!imuOk && standing() && millis() - imuTry > 3000) {     // came loose or started badly: look for it again
    imuTry = millis();
    busStart(Wire, PIN_SDA, PIN_SCL, 400000);
    if (i2cPresent(0x68) || i2cPresent(0x69)) { imuInit(); if (imuOk) out("# IMU found again\n"); }
  }

  static uint32_t lastLoop = 0;
  static long pL = 0, pR = 0;
  uint32_t now = millis();
  if (now - lastLoop < LOOP_MS) return;
  float dt = (now - lastLoop) * 1e-3f;
  if (lastLoop == 0) dt = LOOP_MS * 1e-3f;
  lastLoop = now;

  long l = ENC_L_SIGN * readEnc(encL), r = ENC_R_SIGN * readEnc(encR);
  float rawWL = (l - pL) * TWO_PI_F / TICKS_PER_WHEEL_REV / dt;
  float rawWR = (r - pR) * TWO_PI_F / TICKS_PER_WHEEL_REV / dt;
  pL = l; pR = r;
  wL = 0.5f * wL + 0.5f * rawWL;     // light low-pass: ~27 counts per 20 ms at 0.25 m/s
  wR = 0.5f * wR + 0.5f * rawWR;

  if (mode == MODE_SPEED) { outL = speedCtl(tgtL, wL, iL, dt); outR = speedCtl(tgtR, wR, iR, dt); }
  else if (mode == MODE_PWM) { outL = constrain(rawL, -PWM_MAX, PWM_MAX); outR = constrain(rawR, -PWM_MAX, PWM_MAX); iL = iR = 0; }
  else { outL = outR = 0; iL = iR = 0; }
  setMotor(PIN_L_EN, PIN_L_IN1, PIN_L_IN2, MOTOR_L_SIGN * outL);
  setMotor(PIN_R_EN, PIN_R_IN1, PIN_R_IN2, MOTOR_R_SIGN * outR);

  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  int16_t v[7];
  bool got = imuOk && mpuReadRaw(v);
  if (imuOk && !got && ++imuBad > 50) { imuOk = false; out("# IMU: no answer any more\n"); }
  if (got) {
    imuBad = 0;
    const float A = 9.80665f / 16384.0f, G = 0.0174533f / 65.5f;
    ax = v[0] * A; ay = v[1] * A; az = v[2] * A;
    gx = (v[4] - gbx) * G; gy = (v[5] - gby) * G; gz = (v[6] - gbz) * G;
  }
  out("S %lu %ld %ld %.3f %.3f %.3f %.4f %.4f %.4f %.3f %.3f %d %d\n", (unsigned long)now, l, r,
                ax, ay, az, gx, gy, gz, wL, wR, outL, outR);
}
