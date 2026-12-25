// =====================================================================
//  MCT443 robot - ESP32 low-level hardware test (no ROS needed)
//  Board: "ESP32 Dev Module" (ESP32-DevKitC on the BaseMobile PCB)
//  Serial Monitor: 115200 baud, line ending "No line ending" or "Newline"
//
//  Tests: 2x 25GA370 motors on the L298N, their hall encoders,
//         the IMU on I2C (MPU6050 or BNO085, found automatically),
//         and 3x HC-SR04 ultrasonic sensors.
//
//  Needs NO extra libraries. Works with ESP32 Arduino core 2.x and 3.x.
//
//  SAFETY: put the robot on a box with the wheels in the air before
//  any motor test. Every motor command stops by itself after 2 s.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>

// ------------------------- PIN MAP ----------------------------------
// L298N  (remove the ENA/ENB jumpers; ENA/ENB need PWM)
#define PIN_L_EN    25   // ENA  -> left rear motor (OUT1/OUT2)
#define PIN_L_IN1   26   // IN1
#define PIN_L_IN2   27   // IN2
#define PIN_R_EN    13   // ENB  -> right rear motor (OUT3/OUT4)
#define PIN_R_IN1   16   // IN3
#define PIN_R_IN2   17   // IN4

// 25GA370 hall encoders (power the encoder from 3.3 V!)
#define PIN_ENC_L_A 32
#define PIN_ENC_L_B 33
#define PIN_ENC_R_A 18
#define PIN_ENC_R_B 19

// IMU on I2C (power from 3.3 V)
#define PIN_SDA     21
#define PIN_SCL     22

// HC-SR04 x3 (power from 5 V). ECHO is 5 V -> divider/level shifter!
#define PIN_TRIG_L  4
#define PIN_ECHO_L  34   // input-only pin, fine for echo
#define PIN_TRIG_C  23
#define PIN_ECHO_C  35
#define PIN_TRIG_R  5
#define PIN_ECHO_R  36   // "VP" on the DevKitC

// ------------------------- SETTINGS ---------------------------------
#define PWM_FREQ    20000          // 20 kHz: quiet motors
#define PWM_BITS    10             // 0..1023
#define PWM_MAX     1023
#define TICKS_PER_WHEEL_REV 1496.0f // x4 counts per wheel turn (11 PPR x 34:1). Check with 'c'.
#define MOTOR_TIMEOUT_MS 2000

// --------------------------------------------------------------------
volatile long encL = 0, encR = 0;
int  pwmTest = 600;                 // test duty, change with + / -
uint32_t motorStopAt = 0;
bool streamEnc = false, streamSonar = false, streamImu = false;
bool gotKey = false;                // until the first key: print "alive" every 2 s

enum ImuType { IMU_NONE, IMU_MPU6050, IMU_BNO085 };
ImuType imu = IMU_NONE;
uint8_t imuAddr = 0;
float gyroBiasZ = 0;

// ---------------- encoders: full x4 quadrature in interrupts --------
// state table: prev(2 bits)<<2 | now(2 bits) -> -1, 0, +1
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
  static int ch = 0;                 // core 2.x: ENA -> channel 0, ENB -> channel 1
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

// pwm: -1023..1023 (sign = direction)
void setMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  pwmWrite(en, abs(pwm));
}
void drive(int left, int right, uint32_t ms = MOTOR_TIMEOUT_MS) {
  setMotor(PIN_L_EN, PIN_L_IN1, PIN_L_IN2, left);
  setMotor(PIN_R_EN, PIN_R_IN1, PIN_R_IN2, right);
  motorStopAt = (left || right) ? millis() + ms : 0;
}
void stopMotors() { drive(0, 0); }

// ---------------- ultrasonics --------------------------------------
const int TRIG[3] = {PIN_TRIG_L, PIN_TRIG_C, PIN_TRIG_R};
const int ECHO[3] = {PIN_ECHO_L, PIN_ECHO_C, PIN_ECHO_R};
const char *SONAR_NAME[3] = {"left", "center", "right"};

float readSonarCm(int i) {            // -1 = no echo (nothing within ~4 m or wiring fault)
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(3);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long us = pulseIn(ECHO[i], HIGH, 25000);   // 25 ms ~ 4.3 m
  if (us == 0) return -1;
  return us * 0.01715f;                               // 343 m/s, there and back
}

// ---------------- I2C / IMU ----------------------------------------
bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

void i2cScan() {
  Serial.println(F("I2C scan (SDA 21, SCL 22):"));
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) if (i2cPresent(a)) {
    Serial.printf("  found 0x%02X", a);
    if (a == 0x68 || a == 0x69) Serial.print(F("  <- MPU6050 / MPU6500 / MPU9250"));
    if (a == 0x4A || a == 0x4B) Serial.print(F("  <- BNO085 / BNO080"));
    if (a == 0x28 || a == 0x29) Serial.print(F("  <- BNO055"));
    Serial.println(); n++;
  }
  if (!n) Serial.println(F("  nothing found: check 3.3V, GND, SDA=21, SCL=22, pull-ups"));
}

uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom(imuAddr, (uint8_t)1); return Wire.available() ? Wire.read() : 0xFF;
}
void mpuWrite8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}
bool mpuReadRaw(int16_t v[7]) {          // ax ay az temp gx gy gz
  Wire.beginTransmission(imuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  return true;
}

void imuDetect() {
  imu = IMU_NONE;
  for (uint8_t a : {0x68, 0x69}) if (i2cPresent(a)) { imu = IMU_MPU6050; imuAddr = a; }
  if (imu == IMU_NONE) for (uint8_t a : {0x4A, 0x4B}) if (i2cPresent(a)) { imu = IMU_BNO085; imuAddr = a; }

  if (imu == IMU_MPU6050) {
    uint8_t who = mpuRead8(0x75);
    mpuWrite8(0x6B, 0x00);   // wake up, internal clock
    mpuWrite8(0x1A, 0x03);   // DLPF 44 Hz
    mpuWrite8(0x1B, 0x08);   // gyro +-500 dps  (65.5 LSB/dps)
    mpuWrite8(0x1C, 0x00);   // accel +-2 g     (16384 LSB/g)
    Serial.printf("IMU: MPU6050-family at 0x%02X, WHO_AM_I=0x%02X (0x68 = MPU6050, 0x70 = MPU6500, 0x71 = MPU9250)\n", imuAddr, who);
    // gyro Z bias: keep the robot still for 1 s
    long sum = 0; int16_t v[7]; int n = 0;
    for (int i = 0; i < 200; i++) { if (mpuReadRaw(v)) { sum += v[6]; n++; } delay(5); }
    gyroBiasZ = n ? (float)sum / n : 0;
    Serial.printf("     gyro Z bias = %.1f raw (%.2f deg/s)\n", gyroBiasZ, gyroBiasZ / 65.5f);
  } else if (imu == IMU_BNO085) {
    Serial.printf("IMU: BNO085 found at 0x%02X. Wiring is OK.\n", imuAddr);
    Serial.println(F("     Reading it needs the Adafruit BNO08x library; the ROS firmware does that."));
  } else {
    Serial.println(F("IMU: none found. Run 's' to scan the bus."));
  }
}

void printImu() {
  if (imu != IMU_MPU6050) { Serial.println(F("IMU: no MPU6050 to read (see 's')")); streamImu = false; return; }
  int16_t v[7];
  if (!mpuReadRaw(v)) { Serial.println(F("IMU: read failed")); return; }
  float ax = v[0] / 16384.0f * 9.81f, ay = v[1] / 16384.0f * 9.81f, az = v[2] / 16384.0f * 9.81f;
  float gx = v[4] / 65.5f, gy = v[5] / 65.5f, gz = (v[6] - gyroBiasZ) / 65.5f;
  float t = v[3] / 340.0f + 36.53f;
  Serial.printf("IMU acc[m/s2] x=%6.2f y=%6.2f z=%6.2f | gyro[deg/s] x=%7.2f y=%7.2f z=%7.2f | %.1f C\n",
                ax, ay, az, gx, gy, gz, t);
}

// ---------------- automatic motor + encoder test --------------------
void checkMotor(const char *name, int l, int r, volatile long &enc) {
  long e0 = readEnc(enc);
  drive(l, r); delay(1000); stopMotors(); delay(400);
  long d = readEnc(enc) - e0;
  float rpm = d / TICKS_PER_WHEEL_REV * 60.0f;     // over 1 s
  const char *res = abs(d) < 20 ? "FAIL: no encoder counts (motor not turning or encoder not wired)"
                  : ((l + r) > 0) == (d > 0) ? "OK"
                  : "REVERSED: swap encoder A/B (or the motor wires)";
  Serial.printf("  %-14s ticks=%7ld  ~%6.1f wheel rpm  -> %s\n", name, d, rpm, res);
}
void autoTest() {
  Serial.printf("Auto test at PWM %d. Wheels must be OFF the ground.\n", pwmTest);
  checkMotor("left  forward", pwmTest, 0, encL);
  checkMotor("left  reverse", -pwmTest, 0, encL);
  checkMotor("right forward", 0, pwmTest, encR);
  checkMotor("right reverse", 0, -pwmTest, encR);
  Serial.println(F("Also check by eye: 'forward' must turn each wheel so the robot would drive forward."));
  Serial.println(F("If a wheel turns backwards, swap that motor's two wires on the L298N AND swap its encoder A/B."));
}

// ---------------- menu ---------------------------------------------
void help() {
  Serial.println(F("\n=== MCT443 ESP32 hardware test ==="));
  Serial.println(F(" MOTORS (stop after 2 s):  w fwd | x back | a spin left | d spin right | space/0 stop"));
  Serial.println(F("   1 left fwd | 2 left rev | 3 right fwd | 4 right rev | + / - PWM step 50"));
  Serial.println(F("   t  automatic motor+encoder test"));
  Serial.println(F(" ENCODERS: e stream on/off | z zero | c count one wheel turn by hand"));
  Serial.println(F(" SONAR:    u stream on/off | o read once"));
  Serial.println(F(" IMU:      i stream on/off | s I2C scan | r re-detect IMU"));
  Serial.println(F(" h  this help"));
  Serial.printf(" PWM now = %d / %d\n\n", pwmTest, PWM_MAX);
}

void handle(char c) {
  switch (c) {
    case 'w': drive(pwmTest, pwmTest);   Serial.println(F("forward")); break;
    case 'x': drive(-pwmTest, -pwmTest); Serial.println(F("backward")); break;
    case 'a': drive(-pwmTest, pwmTest);  Serial.println(F("spin left")); break;
    case 'd': drive(pwmTest, -pwmTest);  Serial.println(F("spin right")); break;
    case '1': drive(pwmTest, 0);  Serial.println(F("left forward")); break;
    case '2': drive(-pwmTest, 0); Serial.println(F("left reverse")); break;
    case '3': drive(0, pwmTest);  Serial.println(F("right forward")); break;
    case '4': drive(0, -pwmTest); Serial.println(F("right reverse")); break;
    case ' ': case '0': stopMotors(); Serial.println(F("STOP")); break;
    case '+': pwmTest = min(PWM_MAX, pwmTest + 50); Serial.printf("PWM = %d\n", pwmTest); break;
    case '-': pwmTest = max(0, pwmTest - 50);       Serial.printf("PWM = %d\n", pwmTest); break;
    case 't': autoTest(); break;
    case 'e': streamEnc = !streamEnc; break;
    case 'z': noInterrupts(); encL = encR = 0; interrupts(); Serial.println(F("encoders zeroed")); break;
    case 'c': {
      noInterrupts(); encL = encR = 0; interrupts();
      Serial.println(F("Turn ONE wheel exactly one full turn forward by hand, then send any key..."));
      while (!Serial.available()) delay(10);
      while (Serial.available()) Serial.read();
      Serial.printf("left=%ld  right=%ld  -> put the bigger one in TICKS_PER_WHEEL_REV (now %.0f)\n",
                    readEnc(encL), readEnc(encR), TICKS_PER_WHEEL_REV);
    } break;
    case 'u': streamSonar = !streamSonar; break;
    case 'o': for (int i = 0; i < 3; i++) { Serial.printf("sonar %-6s %7.1f cm\n", SONAR_NAME[i], readSonarCm(i)); delay(30); } break;
    case 'i': streamImu = !streamImu; break;
    case 's': i2cScan(); break;
    case 'r': imuDetect(); break;
    case 'h': case '?': help(); break;
  }
}

void setup() {
  // motor pins first, so the motors stay off while booting
  for (int p : {PIN_L_IN1, PIN_L_IN2, PIN_R_IN1, PIN_R_IN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmAttach(PIN_L_EN); pwmAttach(PIN_R_EN); stopMotors();

  Serial.begin(115200);
  delay(300);

  for (int p : {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B}) pinMode(p, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrR, CHANGE);

  for (int i = 0; i < 3; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  help();
  i2cScan();
  imuDetect();
}

void loop() {
  while (Serial.available()) { char c = Serial.read(); if (c != '\n' && c != '\r') { gotKey = true; handle(c); } }

  // The menu is printed once at boot, often before Serial Monitor is open.
  // Keep saying we're alive until a key arrives, so a silent monitor really means "not running".
  static uint32_t lastAlive = 0;
  if (!gotKey && millis() - lastAlive >= 2000) {
    lastAlive = millis();
    Serial.printf("[alive %lu s] ESP32 running. Press h + Enter for the menu.\n", millis() / 1000);
  }

  if (motorStopAt && (int32_t)(millis() - motorStopAt) >= 0) { stopMotors(); Serial.println(F("(auto stop)")); }

  static uint32_t last = 0;
  if (millis() - last >= 200) {          // 5 Hz print
    last = millis();
    if (streamEnc) {
      static long pl = 0, pr = 0;
      long l = readEnc(encL), r = readEnc(encR);
      Serial.printf("ENC left=%8ld (%6.1f rpm)  right=%8ld (%6.1f rpm)\n",
                    l, (l - pl) / TICKS_PER_WHEEL_REV * 300.0f, r, (r - pr) / TICKS_PER_WHEEL_REV * 300.0f);
      pl = l; pr = r;
    }
    if (streamSonar) {
      float d[3];
      for (int i = 0; i < 3; i++) { d[i] = readSonarCm(i); delay(10); }   // one at a time: no cross-talk
      Serial.printf("SONAR left=%6.1f  center=%6.1f  right=%6.1f cm  (-1 = no echo)\n", d[0], d[1], d[2]);
    }
    if (streamImu) printImu();
  }
}
