// ESP32 base controller for the MCT443 robot.
//  Pub  /esp32/wheel_ticks  std_msgs/Int32MultiArray   [left, right] cumulative counts   50 Hz
//  Pub  /esp32/imu          sensor_msgs/Imu            BNO085 game rotation vector/gyro/accel 100 Hz
//  Pub  /esp32/sonar        std_msgs/Float32MultiArray [left, center, right] m (-1 = no echo) 20 Hz
//  Sub  /esp32/wheel_cmd    std_msgs/Float32MultiArray [left, right] rad/s  -> PI speed loop @ 100 Hz
// Unit conversion, frames, covariances and the /cmd_vel interface live in the Jetson
// node mct443_hardware/base_driver so they can be changed from YAML.
#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <sensor_msgs/msg/imu.h>
#include <Adafruit_BNO08x.h>
#include <ESP32Encoder.h>
#include "config.h"

#define RCCHECK(fn) { if ((fn) != RCL_RET_OK) { return false; } }

// ---------------- hardware
ESP32Encoder encL, encR;
Adafruit_BNO08x bno;
sh2_SensorValue_t sv;

struct Wheel { int en, in1, in2, ch; float target, integ; long lastTicks; };
Wheel wl{PIN_L_EN, PIN_L_IN1, PIN_L_IN2, 0, 0, 0, 0};
Wheel wr{PIN_R_EN, PIN_R_IN1, PIN_R_IN2, 1, 0, 0, 0};
volatile uint32_t lastCmdMs = 0;

const int TRIG[3] = {PIN_SONAR_TRIG_L, PIN_SONAR_TRIG_C, PIN_SONAR_TRIG_R};
const int ECHO[3] = {PIN_SONAR_ECHO_L, PIN_SONAR_ECHO_C, PIN_SONAR_ECHO_R};
volatile uint32_t echoStart[3], echoUs[3];
volatile bool echoDone[3];
float sonarM[3] = {-1, -1, -1};
int sonarIdx = 0;

void IRAM_ATTR echoIsr(void *arg) {
  int i = (int)(intptr_t)arg;
  if (digitalRead(ECHO[i])) echoStart[i] = micros();
  else { echoUs[i] = micros() - echoStart[i]; echoDone[i] = true; }
}

void setMotor(Wheel &w, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  digitalWrite(w.in1, pwm > 0);
  digitalWrite(w.in2, pwm < 0);
  ledcWrite(w.ch, abs(pwm));
}

void controlWheel(Wheel &w, long ticks, float dt) {
  float meas = (ticks - w.lastTicks) * 2.0f * PI / TICKS_PER_REV / dt;  // rad/s
  w.lastTicks = ticks;
  if (fabsf(w.target) < 0.05f) { w.integ = 0; setMotor(w, 0); return; }
  float err = w.target - meas;
  w.integ = constrain(w.integ + err * dt, -8.0f, 8.0f);
  float u = KFF * w.target + KP * err + KI * w.integ;
  u += (u > 0 ? PWM_MIN_MOVE : -PWM_MIN_MOVE);
  setMotor(w, (int)u);
}

// ---------------- micro-ROS
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;
rcl_publisher_t pubTicks, pubImu, pubSonar;
rcl_subscription_t subCmd;
rcl_timer_t timer50, timer20;
std_msgs__msg__Int32MultiArray msgTicks;  int32_t ticksBuf[2];
std_msgs__msg__Float32MultiArray msgSonar; float sonarBuf[3];
std_msgs__msg__Float32MultiArray msgCmd;   float cmdBuf[4];
sensor_msgs__msg__Imu msgImu;
enum { WAITING, CONNECTED, LOST } state = WAITING;

void cmdCb(const void *m) {
  auto *c = (const std_msgs__msg__Float32MultiArray *)m;
  if (c->data.size >= 2) { wl.target = c->data.data[0]; wr.target = c->data.data[1]; lastCmdMs = millis(); }
}

void timer50Cb(rcl_timer_t *, int64_t) {
  ticksBuf[0] = (int32_t)encL.getCount();
  ticksBuf[1] = (int32_t)encR.getCount();
  rcl_publish(&pubTicks, &msgTicks, NULL);
}

void timer20Cb(rcl_timer_t *, int64_t) {
  for (int i = 0; i < 3; i++) sonarBuf[i] = sonarM[i];
  rcl_publish(&pubSonar, &msgSonar, NULL);
}

bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_base", "", &support));
  RCCHECK(rclc_publisher_init_best_effort(&pubTicks, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "esp32/wheel_ticks"));
  RCCHECK(rclc_publisher_init_best_effort(&pubImu, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "esp32/imu"));
  RCCHECK(rclc_publisher_init_best_effort(&pubSonar, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "esp32/sonar"));
  RCCHECK(rclc_subscription_init_default(&subCmd, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "esp32/wheel_cmd"));
  RCCHECK(rclc_timer_init_default2(&timer50, &support, RCL_MS_TO_NS(20), timer50Cb, true));
  RCCHECK(rclc_timer_init_default2(&timer20, &support, RCL_MS_TO_NS(50), timer20Cb, true));
  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subCmd, &msgCmd, &cmdCb, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer50));
  RCCHECK(rclc_executor_add_timer(&executor, &timer20));
  return true;
}

void destroyEntities() {
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  rcl_publisher_fini(&pubTicks, &node);
  rcl_publisher_fini(&pubImu, &node);
  rcl_publisher_fini(&pubSonar, &node);
  rcl_subscription_fini(&subCmd, &node);
  rcl_timer_fini(&timer50);
  rcl_timer_fini(&timer20);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);

  for (Wheel *w : {&wl, &wr}) {
    pinMode(w->in1, OUTPUT); pinMode(w->in2, OUTPUT);
    ledcSetup(w->ch, PWM_FREQ_HZ, PWM_BITS);
    ledcAttachPin(w->en, w->ch);
    setMotor(*w, 0);
  }
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encL.attachFullQuad(PIN_ENC_L_A, PIN_ENC_L_B);
  encR.attachFullQuad(PIN_ENC_R_A, PIN_ENC_R_B);

  for (int i = 0; i < 3; i++) {
    pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT);
    attachInterruptArg(ECHO[i], echoIsr, (void *)(intptr_t)i, CHANGE);
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (bno.begin_I2C(BNO_ADDR, &Wire)) {
    bno.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);   // 100 Hz, no magnetometer
    bno.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
    bno.enableReport(SH2_LINEAR_ACCELERATION, 10000);
  }

  msgTicks.data.data = ticksBuf; msgTicks.data.size = 2; msgTicks.data.capacity = 2;
  msgSonar.data.data = sonarBuf; msgSonar.data.size = 3; msgSonar.data.capacity = 3;
  msgCmd.data.data = cmdBuf; msgCmd.data.size = 0; msgCmd.data.capacity = 4;
  msgImu.header.frame_id.data = (char *)"imu_link";
  msgImu.header.frame_id.size = 8; msgImu.header.frame_id.capacity = 9;
}

void loop() {
  static uint32_t lastCtrl = 0, lastSonar = 0;
  uint32_t now = millis();

  // ---- speed loop + command watchdog (runs even without the agent)
  if (now - lastCtrl >= 1000 / CTRL_HZ) {
    float dt = (now - lastCtrl) / 1000.0f;
    lastCtrl = now;
    if (now - lastCmdMs > CMD_TIMEOUT_MS) { wl.target = 0; wr.target = 0; }
    controlWheel(wl, encL.getCount(), dt);
    controlWheel(wr, encR.getCount(), dt);
  }

  // ---- sonars: one at a time (no cross-talk), 25 ms slot each
  if (now - lastSonar >= 25) {
    lastSonar = now;
    int i = sonarIdx;
    sonarM[i] = echoDone[i] ? echoUs[i] * 0.0001715f : -1.0f;   // us -> m (343 m/s / 2)
    if (sonarM[i] > 4.0f) sonarM[i] = -1.0f;
    sonarIdx = (sonarIdx + 1) % 3;
    echoDone[sonarIdx] = false;
    digitalWrite(TRIG[sonarIdx], HIGH); delayMicroseconds(10); digitalWrite(TRIG[sonarIdx], LOW);
  }

  // ---- IMU: collect one sample of each report, publish on the rotation vector
  if (state == CONNECTED && bno.getSensorEvent(&sv)) {
    switch (sv.sensorId) {
      case SH2_GYROSCOPE_CALIBRATED:
        msgImu.angular_velocity.x = sv.un.gyroscope.x;
        msgImu.angular_velocity.y = sv.un.gyroscope.y;
        msgImu.angular_velocity.z = sv.un.gyroscope.z; break;
      case SH2_LINEAR_ACCELERATION:
        msgImu.linear_acceleration.x = sv.un.linearAcceleration.x;
        msgImu.linear_acceleration.y = sv.un.linearAcceleration.y;
        msgImu.linear_acceleration.z = sv.un.linearAcceleration.z; break;
      case SH2_GAME_ROTATION_VECTOR:
        msgImu.orientation.w = sv.un.gameRotationVector.real;
        msgImu.orientation.x = sv.un.gameRotationVector.i;
        msgImu.orientation.y = sv.un.gameRotationVector.j;
        msgImu.orientation.z = sv.un.gameRotationVector.k;
        rcl_publish(&pubImu, &msgImu, NULL); break;
    }
  }

  // ---- micro-ROS connection state machine (reconnects if the agent restarts)
  switch (state) {
    case WAITING:
      if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) state = createEntities() ? CONNECTED : WAITING;
      break;
    case CONNECTED:
      if (now % 1000 < 5 && rmw_uros_ping_agent(50, 3) != RMW_RET_OK) { state = LOST; break; }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
      break;
    case LOST:
      destroyEntities();
      wl.target = wr.target = 0;
      state = WAITING;
      break;
  }
}
