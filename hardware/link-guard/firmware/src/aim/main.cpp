// AIM board (one in each unit): ESP32-WROOM-32U + small 2.4 GHz panel antenna on a
// pan-tilt servo bracket, plus an MPU-6050 for the unit's heading.
//
//   - SENDS every radio packet its main board hands it over the serial wire,
//     through the directional antenna.
//   - LISTENS to the other unit through the same antenna, only to know where to
//     point (lg_aim.h: TRACK with a small wiggle, SCAN when nothing is heard).
//   - Reports servo angles, mode and heading to the main board 10 times a second.
//
// Build env aim_controller or aim_stick (sets AIM_UNIT). SERVO_RANGE = 180 for
// SG90/MG90S, 270 for a 270-degree servo (better on the stick: see README).
#include <Arduino.h>
#include <Wire.h>

#include "lg_aim.h"
#include "lg_protocol.h"
#include "lg_radio.h"

#ifndef AIM_UNIT
#define AIM_UNIT 1
#endif
#ifndef SERVO_RANGE
#define SERVO_RANGE 180
#endif
// If a servo turns the wrong way (depends on how the bracket is built), flip it here
// or with build_flags = -DPAN_SIGN=-1 in platformio.ini.
#ifndef PAN_SIGN
#define PAN_SIGN 1
#endif
#ifndef TILT_SIGN
#define TILT_SIGN 1
#endif

static const int PIN_PAN = 25, PIN_TILT = 26;     // servo signal wires
static const int PIN_SDA = 21, PIN_SCL = 22;      // MPU-6050
static const int PIN_LINK_RX = 16, PIN_LINK_TX = 17;   // to the main board (cross over: TX -> RX)
static const int PIN_LED = 2;                     // on-board LED: on = TRACK, blink = SCAN

lg::AimController* aim;
lg::FrameReader link_rd;
static uint8_t tx_q = 8;
static bool fixed_mode = false;
static int8_t last_rssi = -127;
static uint32_t seq_seen = 0;

// ---------------------------------------------------------------- servos (50 Hz PWM via LEDC)
static const int SERVO_FREQ = 50, SERVO_BITS = 14;
static void servo_attach(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcAttach(pin, SERVO_FREQ, SERVO_BITS);
#else
  ledcSetup(ch, SERVO_FREQ, SERVO_BITS); ledcAttachPin(pin, ch);
#endif
}
// deg: 0 = straight ahead, +-SERVO_RANGE/2 at the ends. 500..2500 us pulse.
static void servo_write(int pin, int ch, float deg) {
  float half = SERVO_RANGE / 2.0f;
  if (deg > half) deg = half;
  if (deg < -half) deg = -half;
  float us = 1500.0f + deg / half * 1000.0f;
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1 << SERVO_BITS) - 1));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}

// ---------------------------------------------------------------- IMU (same as before, raw registers)
// Mount flat, the board's printed Y arrow pointing to the unit's front.
static bool imu_ok = false;
static float gbx = 0, gby = 0, gbz = 0, yaw = 0, pitch = 0, roll = 0;
static uint32_t imu_us = 0;

static bool imu_read(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(0x68); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (Wire.read() << 8) | Wire.read();
  ax = r[0] / 16384.0f; ay = r[1] / 16384.0f; az = r[2] / 16384.0f;
  gx = r[4] / 65.5f; gy = r[5] / 65.5f; gz = r[6] / 65.5f;
  return true;
}
static void imu_begin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0); imu_ok = Wire.endTransmission() == 0;
  if (!imu_ok) return;
  Wire.beginTransmission(0x68); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();  // +-500 dps
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission();  // +-2 g
  Wire.beginTransmission(0x68); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();  // 44 Hz filter
  delay(100);
  float sx = 0, sy = 0, sz = 0; int n = 0;   // gyro bias: keep still for 1 s at power-up
  for (int i = 0; i < 200; i++) {
    float ax, ay, az, gx, gy, gz;
    if (imu_read(ax, ay, az, gx, gy, gz)) { sx += gx; sy += gy; sz += gz; n++; }
    delay(5);
  }
  if (n) { gbx = sx / n; gby = sy / n; gbz = sz / n; }
  imu_us = micros();
}
static void imu_update() {
  if (!imu_ok) return;
  float ax, ay, az, gx, gy, gz;
  if (!imu_read(ax, ay, az, gx, gy, gz)) return;
  uint32_t now = micros(); float dt = (now - imu_us) * 1e-6f; imu_us = now;
  if (dt <= 0 || dt > 0.1f) return;
  gx -= gbx; gy -= gby; gz -= gbz;
  pitch = 0.98f * (pitch + gx * dt) + 0.02f * atan2f(ay, sqrtf(ax * ax + az * az)) / lg::kDeg;
  roll = 0.98f * (roll + gy * dt) + 0.02f * atan2f(-ax, az) / lg::kDeg;
  yaw = lg::wrap180(yaw - gz * dt);
}

// ---------------------------------------------------------------- main board link
static void link_poll() {
  while (Serial2.available()) {
    if (!link_rd.feed((uint8_t)Serial2.read())) continue;
    if (link_rd.type() == lg::LINK_SEND && link_rd.len() >= sizeof(lg::Header)) {
      lg::radio_send(link_rd.data(), link_rd.len());
    } else if (link_rd.type() == lg::LINK_SET && link_rd.len() == sizeof(lg::AimSet)) {
      const lg::AimSet* s = (const lg::AimSet*)link_rd.data();
      if (s->tx_power_qdbm != tx_q) { tx_q = s->tx_power_qdbm; lg::radio_set_power(tx_q); }
      if (s->flags & lg::AIMSET_ZERO_YAW) yaw = 0;
      if (s->flags & lg::AIMSET_CLEAR_MAP) aim->clear();
      bool f = s->flags & lg::AIMSET_FIXED;
      if (f != fixed_mode) { fixed_mode = f; aim->set_fixed(f); }
    }
  }
}

static void send_status() {
  const lg::AimOut& o = aim->out();
  lg::AimStatus st = {};
  st.mode = o.mode; st.behind = o.behind; st.rssi = last_rssi; st.have_best = o.have_target;
  st.pan10 = (int16_t)(o.pan * 10); st.tilt10 = (int16_t)(o.tilt * 10);
  st.best_yaw10 = (int16_t)(o.target_yaw * 10); st.best_pitch10 = (int16_t)(o.target_pitch * 10);
  st.yaw10 = (int16_t)(yaw * 10); st.pitch10 = (int16_t)(pitch * 10); st.roll10 = (int16_t)(roll * 10);
  uint8_t buf[40];
  int n = lg::make_frame(lg::LINK_STATUS, &st, sizeof(st), buf);
  Serial2.write(buf, n);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(460800, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  pinMode(PIN_LED, OUTPUT);
  lg::AimConfig c;
  c.pan_min = -(SERVO_RANGE / 2.0f - 10); c.pan_max = SERVO_RANGE / 2.0f - 10;
  aim = new lg::AimController(c);
  servo_attach(PIN_PAN, 0); servo_attach(PIN_TILT, 1);
  servo_write(PIN_PAN, 0, 0); servo_write(PIN_TILT, 1, 10);
  imu_begin();   // keep the unit still for a second
  lg::radio_begin(tx_q, AIM_UNIT);
  Serial.printf("aim board, unit %d, servo range %d, imu %s\n", AIM_UNIT, SERVO_RANGE, imu_ok ? "ok" : "MISSING");
}

void loop() {
  static uint32_t t_servo = 0, t_status = 0, t_imu = 0;
  uint32_t ms = millis();
  float now = ms / 1000.0f;
  if (ms - t_imu >= 10) { t_imu = ms; imu_update(); }
  link_poll();

  lg::RxItem it;
  while (lg::radio_pop(it)) {          // the other unit, through the directional antenna
    if (it.rssi <= -127) continue;
    last_rssi = it.rssi;
    seq_seen = ((const lg::Header*)it.data)->seq;
    aim->heard(it.ms / 1000.0f, it.rssi);
  }

  if (ms - t_servo >= 20) {            // 50 Hz
    t_servo = ms;
    const lg::AimOut& o = aim->step(now, yaw, pitch);
    servo_write(PIN_PAN, 0, PAN_SIGN * o.pan);
    servo_write(PIN_TILT, 1, TILT_SIGN * o.tilt);
    digitalWrite(PIN_LED, o.mode == lg::AIM_TRACK ? HIGH : ((ms / 150) % 2 ? HIGH : LOW));
  }
  if (ms - t_status >= 100) { t_status = ms; send_status(); }
}
