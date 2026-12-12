// CONTROLLER main board (the pilot's unit): ESP32 DevKit with its own antenna as the
// OMNI RECEIVER, a 2.8" ILI9341 screen, joystick, UP/DOWN buttons, buzzer.
// Serial wire to the AIM board (directional sender on servos) and USB to the PC.
//
// Every 100 ms: link stats both ways -> danger level (lg_danger.h, the sim's
// RangeGuard idea), draw the screen (Evan's sketch pages 2-3), send a line to the PC.
//
// Buttons:
//   joystick press, short   zero the heading (point the unit at the stick first)
//   joystick press, 2 s     next TX power (shorter / longer range for the demo)
//   DOWN held 3 s           demo: toggle "drone battery low"
//   UP + DOWN held 2 s      antenna: aiming on / held straight (to compare)
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

#include "lg_aim.h"
#include "lg_aimlink.h"
#include "lg_danger.h"
#include "lg_failsafe.h"
#include "lg_pointer.h"
#include "lg_protocol.h"
#include "lg_radio.h"

// ---------------------------------------------------------------- pins
static const int PIN_TFT_CS = 5, PIN_TFT_DC = 4, PIN_TFT_RST = -1;   // SCK 18, MOSI 23, MISO 19; RST -> 3V3
static const int PIN_LINK_RX = 16, PIN_LINK_TX = 17;                 // to the aim board
static const int PIN_JOY_X = 34, PIN_JOY_Y = 35, PIN_JOY_SW = 32;
static const int PIN_UP = 25, PIN_DOWN = 26;
static const int PIN_BUZZER = 27;

// Send through the omni antenna too while the aim board sweeps. The tests say this
// costs a little on the controller (the pilot faces the drone anyway): off here.
static const bool OMNI_FALLBACK = false;

static const uint8_t kPowers[] = {8, 20, 34, 52, 78};   // 2, 5, 8.5, 13, 19.5 dBm
static int power_i = 0;                                 // start at the shortest range

Adafruit_ILI9341 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
GFXcanvas16 arrowCanvas(160, 150);

lg::DangerMeter danger;
lg::LinkStats stats_dn;          // stick -> controller, heard on the omni antenna
lg::AimLink aimlink;

// latest from the stick
static int8_t rssi_up = -127;
static uint8_t loss_up_pct = 100;
static uint8_t battery = 0, stick_mode = lg::MODE_FLYING;
static uint32_t last_rx_ms = 0;
static bool ever_rx = false;
static bool low_batt_flag = false, aim_fixed = false;
static uint8_t aim_flags_once = 0;
static uint32_t seq = 0;

// ---------------------------------------------------------------- buzzer
static uint32_t buzz_until = 0;
static void beep(int ms) { buzz_until = millis() + ms; digitalWrite(PIN_BUZZER, HIGH); }
static void buzzer_update() { if (buzz_until && millis() > buzz_until) { digitalWrite(PIN_BUZZER, LOW); buzz_until = 0; } }

// ---------------------------------------------------------------- camera reassembly -> PC
static uint8_t img_buf[16384];
static uint16_t img_id = 0xFFFF, img_len = 0;
static uint8_t img_have[64];
static uint8_t img_chunks = 0, img_got = 0;

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static void send_image_to_pc(uint16_t id, const uint8_t* d, int n) {
  Serial.printf("I,%u,%d,", id, n);
  char out[4];
  for (int i = 0; i < n; i += 3) {
    uint32_t v = (uint32_t)d[i] << 16;
    if (i + 1 < n) v |= d[i + 1] << 8;
    if (i + 2 < n) v |= d[i + 2];
    out[0] = B64[(v >> 18) & 63]; out[1] = B64[(v >> 12) & 63];
    out[2] = i + 1 < n ? B64[(v >> 6) & 63] : '=';
    out[3] = i + 2 < n ? B64[v & 63] : '=';
    Serial.write((const uint8_t*)out, 4);
  }
  Serial.write('\n');
}

static void on_img(const lg::ImgPacket& p) {
  if (p.n_chunks == 0 || p.n_chunks > 64 || p.total_len > sizeof(img_buf)) return;
  if (p.img_id != img_id) {
    img_id = p.img_id; img_len = p.total_len; img_chunks = p.n_chunks; img_got = 0;
    memset(img_have, 0, sizeof(img_have));
  }
  if (p.chunk >= img_chunks || img_have[p.chunk]) return;
  uint32_t off = (uint32_t)p.chunk * lg::kImgChunk;
  if (off + p.len > img_len) return;
  memcpy(img_buf + off, p.data, p.len);
  img_have[p.chunk] = 1;
  if (++img_got == img_chunks) send_image_to_pc(img_id, img_buf, img_len);   // a lost chunk drops the picture
}

// ---------------------------------------------------------------- screen
static const uint16_t C_BG = ILI9341_BLACK, C_TXT = ILI9341_WHITE;
static uint16_t c_green, c_yellow, c_red, c_gray, c_dim, c_orange;

static uint16_t danger_color(uint8_t d) {
  return d == lg::DANGER_LOW ? c_green : d == lg::DANGER_MEDIUM ? c_yellow : d == lg::DANGER_HIGH ? c_red : c_gray;
}

// the drone's (stick's) battery, sketch page 2
static void draw_battery(int x, int y, int pct) {
  tft.fillRect(x, y, 76, 26, C_BG);
  tft.drawRect(x, y + 3, 44, 20, C_TXT);
  tft.fillRect(x + 44, y + 9, 4, 8, C_TXT);
  uint16_t c = pct > 50 ? c_green : pct > 25 ? c_yellow : c_red;
  int w = (40 * pct) / 100; if (w < 0) w = 0;
  tft.fillRect(x + 2, y + 5, w, 16, c);
  tft.setTextSize(1); tft.setTextColor(C_TXT, C_BG);
  tft.setCursor(x + 52, y + 9); tft.printf("%d%%", pct);
}

// Sketch page 3: 4 bars; green = low, yellow = medium, red + "!" = high,
// grey and crossed out = lost.
static void draw_bars(int x, int y, uint8_t d, uint8_t bars) {
  tft.fillRect(x, y, 90, 34, C_BG);
  uint16_t c = danger_color(d);
  for (int i = 0; i < 4; i++) {
    int h = 8 + i * 8, bx = x + 22 + i * 16, by = y + 32 - h;
    bool on = d == lg::DANGER_LOST ? true : i < bars;
    uint16_t fill = d == lg::DANGER_LOST ? c_dim : (on ? c : C_BG);
    tft.fillRect(bx, by, 11, h, fill);
    tft.drawRect(bx, by, 11, h, d == lg::DANGER_LOST ? c_gray : C_TXT);
  }
  if (d == lg::DANGER_HIGH) {   // red "!"
    tft.fillRect(x + 6, y + 2, 6, 20, c_red);
    tft.fillRect(x + 6, y + 26, 6, 6, c_red);
  }
  if (d == lg::DANGER_LOST) {   // crossed out
    for (int k = -1; k <= 1; k++) {
      tft.drawLine(x + 18, y + 2 + k, x + 88, y + 32 + k, c_red);
      tft.drawLine(x + 18, y + 32 + k, x + 88, y + 2 + k, c_red);
    }
  }
}

// 3-D arrow seen from behind the controller: x right, y up, z = the unit's front.
static void project(const lg::Vec3& p, int& sx, int& sy) {
  const float cam_y = 0.45f, cam_z = -2.6f, f = 150.0f;
  float z = p.z - cam_z; if (z < 0.3f) z = 0.3f;
  sx = 80 + (int)(f * p.x / z);
  sy = 82 - (int)(f * (p.y - cam_y) / z);
}

static void thick_line(GFXcanvas16& g, int x0, int y0, int x1, int y1, int w, uint16_t c) {
  float dx = x1 - x0, dy = y1 - y0, L = sqrtf(dx * dx + dy * dy);
  if (L < 1) { g.fillCircle(x0, y0, w / 2, c); return; }
  float nx = -dy / L * w / 2, ny = dx / L * w / 2;
  g.fillTriangle(x0 + nx, y0 + ny, x0 - nx, y0 - ny, x1 + nx, y1 + ny, c);
  g.fillTriangle(x0 - nx, y0 - ny, x1 + nx, y1 + ny, x1 - nx, y1 - ny, c);
}

// Sketch page 5: the arrow points at the best path to the drone (direct or a wall
// bounce) as the aim board found it; when the signal is lost it stays on the last
// one, greyed out ("last seen").
static void draw_arrow(bool have, const lg::Vec3& a, float turn, float tilt, uint8_t d, bool lost,
                       bool scanning, bool behind, bool fixed) {
  GFXcanvas16& g = arrowCanvas;
  g.fillScreen(C_BG);
  int px = 0, py = 0;
  for (int k = 0; k <= 360; k += 15) {   // floor ring for depth
    lg::Vec3 p; p.x = sinf(k * lg::kDeg); p.y = -0.35f; p.z = cosf(k * lg::kDeg);
    int sx, sy; project(p, sx, sy);
    if (k) g.drawLine(px, py, sx, sy, c_dim);
    px = sx; py = sy;
  }
  int ox, oy; lg::Vec3 o; project(o, ox, oy);
  if (!have) {
    g.setTextColor(C_TXT); g.setTextSize(2);
    g.setCursor(10, 60); g.print(fixed ? "NO AIMING" : "SEARCHING");
    g.setTextSize(1); g.setCursor(10, 90); g.print(fixed ? "antenna held straight" : "antenna sweeping for the drone");
  } else {
    bool back = a.z < -0.2f;
    uint16_t col = lost ? c_gray : back ? c_orange : danger_color(d);
    lg::Vec3 tip; tip.x = a.x * 1.1f; tip.y = a.y * 1.1f; tip.z = a.z * 1.1f;
    lg::Vec3 base; base.x = a.x * 0.65f; base.y = a.y * 0.65f; base.z = a.z * 0.65f;
    int tx, ty, bx, by; project(tip, tx, ty); project(base, bx, by);
    thick_line(g, ox, oy, bx, by, 8, col);
    float dx = tx - bx, dy = ty - by, L = sqrtf(dx * dx + dy * dy);
    float hw = 16.0f * 2.6f / (2.6f + base.z);   // nearer = bigger head
    if (L < 4) g.fillCircle(tx, ty, (int)hw, col);
    else {
      float nx = -dy / L * hw, ny = dx / L * hw;
      g.fillTriangle(tx, ty, bx + nx, by + ny, bx - nx, by - ny, col);
    }
    g.setTextColor(col); g.setTextSize(1);
    g.setCursor(4, 4);
    g.printf("%s %d  %s %d", turn >= 0 ? "RIGHT" : "LEFT", (int)fabsf(turn), tilt >= 0 ? "UP" : "DOWN", (int)fabsf(tilt));
    if (lost) { g.setCursor(4, 16); g.print("last seen here"); }
    else if (behind) { g.setCursor(4, 16); g.print("out of servo reach: turn"); }
  }
  if (scanning) { g.setTextColor(c_yellow); g.setCursor(4, 138); g.print("antenna sweeping..."); }
  tft.drawRGBBitmap(0, 44, g.getBuffer(), g.width(), g.height());
}

static void draw_side(const lg::DangerOut& r, const lg::AimStatus* as) {
  tft.fillRect(162, 44, 158, 150, C_BG);
  tft.setTextColor(C_TXT, C_BG); tft.setTextSize(2);
  tft.setCursor(166, 48);
  if (r.danger == lg::DANGER_LOST) tft.print("-- dB");
  else tft.printf("%+.0f dB", r.margin);
  tft.setTextSize(1);
  tft.setCursor(166, 70); tft.print("spare signal (line 10)");
  tft.setCursor(166, 86); tft.printf("trend %+.1f dB/s", r.trend);
  tft.setCursor(166, 98);
  if (r.time_to_line >= 0 && r.time_to_line < 60) tft.printf("yellow in ~%.0f s", r.time_to_line);
  else tft.print("not falling");
  tft.setCursor(166, 110); tft.printf("loss %d%%  floor %.0f", (int)(r.loss * 100), r.floor_dbm);
  tft.setCursor(166, 126); tft.printf("drone: %s", lg::mode_name(stick_mode));
  tft.setCursor(166, 138); tft.printf("TX %.1f dBm", kPowers[power_i] / 4.0f);
  tft.setCursor(166, 150);
  if (!as) { tft.setTextColor(c_orange, C_BG); tft.print("no aim board: omni"); }
  else tft.printf("antenna %s %+d", lg::aim_name(as->mode), as->pan10 / 10);
}

static void draw_footer(const lg::DangerOut& r) {
  tft.fillRect(0, 198, 320, 42, C_BG);
  tft.setTextSize(2);
  tft.setTextColor(danger_color(r.danger), C_BG);
  tft.setCursor(6, 206);
  float since = (millis() - last_rx_ms) / 1000.0f;
  switch (r.danger) {
    case lg::DANGER_LOW: tft.print("OK - no action needed"); break;
    case lg::DANGER_MEDIUM: tft.print("CAREFUL - see arrow"); break;
    case lg::DANGER_HIGH: tft.print("MOVE! drone backs off"); break;
    default:
      if (!ever_rx) { tft.print("waiting for drone..."); break; }
      tft.printf("LOST %ds: %s", (int)since, battery < 25 ? "RETURNING" : "HOVERING");
  }
}

// ---------------------------------------------------------------- inputs
static int8_t joy_x = 0, joy_y = 0, updown = 0;
static int joy_cx = 2048, joy_cy = 2048;
static uint32_t sw_down = 0, down_held = 0, both_held = 0;

static int8_t joy_axis(int raw, int center) {
  int v = raw - center;
  if (abs(v) < 250) return 0;   // dead band
  long s = (long)v * 100 / 1800;
  return (int8_t)(s < -100 ? -100 : s > 100 ? 100 : s);
}

static void inputs_update() {
  joy_x = joy_axis(analogRead(PIN_JOY_X), joy_cx);
  joy_y = -joy_axis(analogRead(PIN_JOY_Y), joy_cy);
  bool up = !digitalRead(PIN_UP), dn = !digitalRead(PIN_DOWN), sw = !digitalRead(PIN_JOY_SW);
  updown = up && !dn ? 1 : dn && !up ? -1 : 0;
  uint32_t now = millis();
  if (sw && !sw_down) sw_down = now;
  if (!sw && sw_down) {
    uint32_t held = now - sw_down; sw_down = 0;
    if (held < 1500) { aim_flags_once |= lg::AIMSET_ZERO_YAW; beep(40); }
  }
  if (sw && sw_down && now - sw_down >= 2000) {
    power_i = (power_i + 1) % (int)sizeof(kPowers); lg::radio_set_power(kPowers[power_i]);
    beep(150); sw_down = now + 100000;   // once per press
  }
  if (dn && !up) { if (!down_held) down_held = now; if (now - down_held >= 3000) { low_batt_flag = !low_batt_flag; beep(300); down_held = now + 100000; } }
  else down_held = 0;
  if (up && dn) { if (!both_held) both_held = now; if (now - both_held >= 2000) { aim_fixed = !aim_fixed; beep(80); both_held = now + 100000; } }
  else both_held = 0;
}

// ---------------------------------------------------------------- PC commands
static char line[64]; static int line_n = 0;
static void pc_update(float now_s) {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      line[line_n] = 0;
      if (line_n > 2 && line[0] == 'F' && line[1] == ',') danger.set_map_forecast(atof(line + 2), now_s);
      else if (line_n == 1 && line[0] == 'L') low_batt_flag = !low_batt_flag;
      else if (line_n == 1 && line[0] == 'P') { power_i = (power_i + 1) % (int)sizeof(kPowers); lg::radio_set_power(kPowers[power_i]); }
      else if (line_n == 1 && line[0] == 'A') aim_fixed = !aim_fixed;
      else if (line_n == 1 && line[0] == 'Z') aim_flags_once |= lg::AIMSET_ZERO_YAW;
      line_n = 0;
    } else if (line_n < (int)sizeof(line) - 1) line[line_n++] = ch;
  }
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(921600);
  pinMode(PIN_UP, INPUT_PULLUP); pinMode(PIN_DOWN, INPUT_PULLUP); pinMode(PIN_JOY_SW, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  analogReadResolution(12);
  joy_cx = analogRead(PIN_JOY_X); joy_cy = analogRead(PIN_JOY_Y);   // joystick centre at power-up

  tft.begin(40000000);
  tft.setRotation(1);   // landscape 320 x 240
  tft.fillScreen(C_BG);
  c_green = tft.color565(40, 220, 60); c_yellow = tft.color565(255, 210, 0); c_red = tft.color565(240, 40, 40);
  c_gray = tft.color565(140, 140, 140); c_dim = tft.color565(50, 50, 50); c_orange = tft.color565(255, 130, 0);

  aimlink.begin(Serial2, PIN_LINK_RX, PIN_LINK_TX);
  if (!lg::radio_begin(kPowers[power_i], lg::UNIT_CONTROLLER)) {
    tft.setTextColor(c_red); tft.setTextSize(2); tft.setCursor(10, 130); tft.print("ESP-NOW failed");
    delay(2000);
  }
  Serial.println("# link-guard controller; T lines 10 Hz, I lines = camera JPEG (base64)");
}

void loop() {
  static uint32_t t_send = 0, t_tick = 0;
  static uint8_t last_danger = 255, last_bars = 255, last_batt = 255;
  static uint32_t t_alarm = 0;
  uint32_t ms = millis();
  float now = ms / 1000.0f;

  inputs_update();
  buzzer_update();
  pc_update(now);
  aimlink.poll();

  lg::RxItem it;
  while (lg::radio_pop(it)) {            // the stick, heard on the omni antenna
    const lg::Header* h = (const lg::Header*)it.data;
    if (h->type == lg::PKT_TELEM && it.len >= sizeof(lg::TelemPacket)) {
      const lg::TelemPacket* t = (const lg::TelemPacket*)it.data;
      stats_dn.on_packet(it.rssi);
      rssi_up = t->rssi_up; loss_up_pct = t->loss_up_pct; battery = t->battery_pct; stick_mode = t->mode;
      last_rx_ms = it.ms; ever_rx = true;
    } else if (h->type == lg::PKT_IMG && it.len >= sizeof(lg::Header) + 8) {
      on_img(*(const lg::ImgPacket*)it.data);
      last_rx_ms = it.ms; ever_rx = true;
    }
  }

  if (ms - t_send >= 1000 / lg::kRateHz) {
    t_send = ms;
    lg::CtrlPacket p = {};
    p.h.group = lg::kGroup; p.h.type = lg::PKT_CTRL; p.h.unit = lg::UNIT_CONTROLLER; p.h.seq = seq++;
    p.joy_x = joy_x; p.joy_y = joy_y; p.updown = updown;
    p.danger = danger.out().danger;
    float r = stats_dn.rssi(); p.rssi_dn = isnan(r) ? -127 : (int8_t)r;
    p.tx_power_qdbm = kPowers[power_i];
    p.flags = low_batt_flag ? lg::FLAG_LOW_BATT : 0;
    aimlink.send(&p, sizeof(p), OMNI_FALLBACK);
  }

  if (ms - t_tick >= 100) {
    t_tick = ms;
    // tell the aim board our settings (cheap, 10 Hz)
    lg::AimSet s = {}; s.unit = lg::UNIT_CONTROLLER; s.tx_power_qdbm = kPowers[power_i];
    s.flags = aim_flags_once | (aim_fixed ? lg::AIMSET_FIXED : 0); aim_flags_once = 0;
    aimlink.set(s);

    stats_dn.tick(lg::kRateHz / 10);
    float since = ever_rx ? (ms - last_rx_ms) / 1000.0f : 99.0f;
    float rd = stats_dn.rssi();
    float ru = rssi_up > -127 ? (float)rssi_up : NAN;
    float rssi = isnan(rd) ? ru : isnan(ru) ? rd : fminf(rd, ru);   // worst of both directions
    float loss = fmaxf(stats_dn.loss(), loss_up_pct / 100.0f);
    const lg::DangerOut& r = danger.update(now, rssi, loss, since);

    // arrow: where the aim board says the drone is, turned into the controller's frame
    bool alive = aimlink.alive();
    const lg::AimStatus& as = aimlink.status();
    bool have = alive && as.have_best;
    lg::Vec3 a; float turn = 0, tilt = 0;
    float uy = as.yaw10 / 10.0f, up_ = as.pitch10 / 10.0f, ur = as.roll10 / 10.0f;
    if (have) {
      a = lg::world_to_body(lg::dir_world(as.best_yaw10 / 10.0f, as.best_pitch10 / 10.0f), uy, up_, ur);
      turn = atan2f(a.x, a.z) / lg::kDeg;
      tilt = atan2f(a.y, sqrtf(a.x * a.x + a.z * a.z)) / lg::kDeg;
    }

    if (r.danger != last_danger || r.bars != last_bars) draw_bars(228, 4, r.danger, r.bars);
    if (battery != last_batt) { draw_battery(4, 8, battery); last_batt = battery; }
    if (r.danger != last_danger) {
      tft.fillRect(84, 4, 140, 34, C_BG);
      tft.setTextSize(2); tft.setTextColor(danger_color(r.danger), C_BG);
      tft.setCursor(90, 14); tft.print(lg::danger_name(r.danger));
      if (last_danger != 255 && r.danger > last_danger) beep(r.danger == lg::DANGER_MEDIUM ? 60 : 200);
    }
    draw_arrow(have, a, turn, tilt, r.danger, r.danger == lg::DANGER_LOST,
               alive && as.mode == lg::AIM_SCAN, alive && as.behind, aim_fixed);
    if ((ms / 100) % 3 == 0) { draw_side(r, alive ? &as : nullptr); draw_footer(r); }
    last_danger = r.danger; last_bars = r.bars;
    if ((r.danger == lg::DANGER_HIGH && ms - t_alarm > 1500) || (r.danger == lg::DANGER_LOST && ever_rx && ms - t_alarm > 3000)) {
      t_alarm = ms; beep(r.danger == lg::DANGER_HIGH ? 120 : 400);
    }

    // line for the PC (pc/linkguard_view.py)
    Serial.printf("T,%lu,%d,%d,%.2f,%.1f,%.2f,%.1f,%.1f,%u,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%u,%u,%d,%d,%d,%u,%.1f,%d,%.1f,%d\n",
                  (unsigned long)ms, isnan(rd) ? -127 : (int)rd, (int)rssi_up, loss, r.margin, r.trend, r.predicted,
                  r.time_to_line, r.danger, r.bars, r.floor_dbm, uy, up_, ur, as.best_yaw10 / 10.0f, as.best_pitch10 / 10.0f,
                  (int)have, alive ? as.mode : 9, alive ? as.behind : 0, battery, stick_mode, joy_x, joy_y, updown,
                  kPowers[power_i], since > 99 ? 99.0f : since, alive ? (int)as.rssi : -127, as.pan10 / 10.0f, (int)aim_fixed);
  }
}
