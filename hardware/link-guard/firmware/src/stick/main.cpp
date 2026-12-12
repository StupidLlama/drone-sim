// STICK main board (the "drone"): AI-Thinker ESP32-CAM. Its own antenna is the OMNI
// RECEIVER; it sends through the stick's AIM board (directional on servos) over a
// serial wire, and through its own antenna while the aim board sweeps.
//
//   - 20 Hz telemetry: what it hears from the controller, battery, mode
//   - a small camera picture every 2 s (the PC keeps the last one: "last seen")
//   - lost-link behaviour (lg_failsafe.h, Evan's sketch page 4):
//       battery OK  -> HOVER: stand still and wait   (yellow blink, a beep every 3 s)
//       battery low -> RETURN to the pilot's spot    (red fast blink, double beeps)
//     and BACK OFF when the controller says red     (red, short beeps: walk back slowly)
//   The person holding the stick does what the LED says: the stick can't fly.
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "esp_camera.h"

#include "lg_aimlink.h"
#include "lg_danger.h"
#include "lg_failsafe.h"
#include "lg_protocol.h"
#include "lg_radio.h"

// free pins on the ESP32-CAM (no SD card used)
static const int PIN_LED = 13;                      // WS2812 data (8-LED stick or single pixel)
static const int PIN_BUZZER = 2;                    // active buzzer module (high = on)
static const int PIN_LINK_RX = 14, PIN_LINK_TX = 15;   // to the aim board
static const int N_LEDS = 8;
static const bool OMNI_FALLBACK = true;             // tests: helps on the stick (see README)

Adafruit_NeoPixel leds(N_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
lg::AimLink aimlink;
lg::LinkStats stats_up;          // controller -> stick, heard on the omni antenna
lg::StickFailsafe failsafe;
lg::SimBattery battery;

static uint32_t seq = 0, last_rx_ms = 0;
static bool ever_rx = false, cam_ok = false, low_flag = false;
static uint8_t ctrl_danger = lg::DANGER_LOST, tx_q = 8;
static uint16_t img_id = 0;

// ---------------------------------------------------------------- camera (AI-Thinker pins)
static bool camera_begin() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5; c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21; c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27; c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QQVGA;     // 160 x 120: ~2-4 KB, ~10-18 radio packets
  c.jpeg_quality = 14;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c) == ESP_OK;
}

// sending a picture: one chunk every few ms so the serial wire keeps up
static uint8_t* img = nullptr;
static size_t img_len = 0;
static int img_next = 0, img_chunks = 0;
static uint32_t img_t = 0;

static void camera_update(uint32_t ms, bool allowed) {
  static uint32_t t_snap = 0;
  if (!cam_ok) return;
  if (!img && allowed && ms - t_snap >= 2000) {
    t_snap = ms;
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
      if (fb->len <= 64 * lg::kImgChunk) {
        img = (uint8_t*)malloc(fb->len);
        if (img) { memcpy(img, fb->buf, fb->len); img_len = fb->len; img_next = 0; img_chunks = (fb->len + lg::kImgChunk - 1) / lg::kImgChunk; img_id++; }
      }
      esp_camera_fb_return(fb);
    }
  }
  if (img && ms - img_t >= 8) {
    img_t = ms;
    lg::ImgPacket p = {};
    p.h.group = lg::kGroup; p.h.type = lg::PKT_IMG; p.h.unit = lg::UNIT_STICK; p.h.seq = seq++;
    p.img_id = img_id; p.chunk = img_next; p.n_chunks = img_chunks; p.total_len = img_len;
    size_t off = (size_t)img_next * lg::kImgChunk;
    p.len = (uint8_t)min((size_t)lg::kImgChunk, img_len - off);
    memcpy(p.data, img + off, p.len);
    aimlink.send(&p, (uint8_t)(sizeof(p) - lg::kImgChunk + p.len), OMNI_FALLBACK);
    if (++img_next >= img_chunks) { free(img); img = nullptr; }
  }
}

// ---------------------------------------------------------------- LEDs + buzzer
static void set_all(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < N_LEDS; i++) leds.setPixelColor(i, leds.Color(r, g, b));
  leds.show();
}

static void signals_update(uint32_t ms, uint8_t mode) {
  static uint32_t t_led = 0;
  static uint8_t last_mode = 255;
  if (ms - t_led < 50) return;
  t_led = ms;
  bool beep = false;
  uint32_t ph = ms % 3000;
  switch (mode) {
    case lg::MODE_FLYING:
      if (ctrl_danger == lg::DANGER_MEDIUM) set_all(160, 110, 0); else set_all(0, 140, 20);
      if (last_mode == lg::MODE_LOST_IDLE || last_mode == lg::MODE_LOST_RETURN) beep = (ms % 300) < 150;   // back!
      break;
    case lg::MODE_BACK_OFF:      // red: walk back slowly toward the pilot
      set_all(200, 0, 0);
      beep = (ms % 500) < 70;
      break;
    case lg::MODE_LOST_IDLE:     // hovering: stand still
      if ((ms / 500) % 2) set_all(160, 110, 0); else set_all(0, 0, 0);
      beep = ph < 120;
      break;
    default:                     // returning: walk back to where the pilot was
      if ((ms / 125) % 2) set_all(220, 0, 60); else set_all(0, 0, 0);
      beep = (ms % 1000) < 80 || ((ms % 1000) > 160 && (ms % 1000) < 240);
  }
  digitalWrite(PIN_BUZZER, beep ? HIGH : LOW);
  if (mode == lg::MODE_FLYING && (last_mode == lg::MODE_LOST_IDLE || last_mode == lg::MODE_LOST_RETURN)) {
    last_mode = 254;   // keep the "back!" chirp for this one tick only
  } else last_mode = mode;
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  leds.begin(); leds.setBrightness(80); set_all(0, 0, 60);
  cam_ok = camera_begin();
  aimlink.begin(Serial2, PIN_LINK_RX, PIN_LINK_TX);
  lg::radio_begin(tx_q, lg::UNIT_STICK);
  Serial.printf("link-guard stick, camera %s\n", cam_ok ? "ok" : "MISSING");
}

void loop() {
  static uint32_t t_send = 0, t_tick = 0;
  uint32_t ms = millis();
  float now = ms / 1000.0f;
  aimlink.poll();

  lg::RxItem it;
  while (lg::radio_pop(it)) {
    const lg::Header* h = (const lg::Header*)it.data;
    if (h->type == lg::PKT_CTRL && it.len >= sizeof(lg::CtrlPacket)) {
      const lg::CtrlPacket* c = (const lg::CtrlPacket*)it.data;
      stats_up.on_packet(it.rssi);
      ctrl_danger = c->danger;
      low_flag = c->flags & lg::FLAG_LOW_BATT;
      if (c->tx_power_qdbm != tx_q) { tx_q = c->tx_power_qdbm; lg::radio_set_power(tx_q); }
      last_rx_ms = it.ms; ever_rx = true;
    }
  }

  if (ms - t_tick >= 100) {
    t_tick = ms;
    stats_up.tick(lg::kRateHz / 10);
    battery.step(0.1f);
    float since = ever_rx ? (ms - last_rx_ms) / 1000.0f : 0.0f;   // not "lost" before the first contact
    float batt = low_flag ? fminf(battery.pct, 20.0f) : battery.pct;
    failsafe.step(now, since, ctrl_danger, batt);
    lg::AimSet s = {}; s.unit = lg::UNIT_STICK; s.tx_power_qdbm = tx_q;
    aimlink.set(s);
  }

  if (ms - t_send >= 1000 / lg::kRateHz) {
    t_send = ms;
    lg::TelemPacket p = {};
    p.h.group = lg::kGroup; p.h.type = lg::PKT_TELEM; p.h.unit = lg::UNIT_STICK; p.h.seq = seq++;
    float r = stats_up.rssi();
    p.rssi_up = isnan(r) ? -127 : (int8_t)r;
    p.loss_up_pct = (uint8_t)(stats_up.loss() * 100);
    float batt = low_flag ? fminf(battery.pct, 20.0f) : battery.pct;
    p.battery_pct = (uint8_t)batt;
    p.mode = failsafe.mode();
    p.last_img_id = img_id;
    aimlink.send(&p, sizeof(p), OMNI_FALLBACK);
  }

  uint8_t mode = failsafe.mode();
  camera_update(ms, mode == lg::MODE_FLYING || mode == lg::MODE_BACK_OFF);
  signals_update(ms, mode);
}
