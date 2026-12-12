// Host test + benchmark for the link-loss prototype logic (no hardware needed).
//
//   g++ -O2 -std=c++17 -I ../lib/linkguard sim_walk.cpp -o sim_walk && ./sim_walk
//
// 1. unit checks (arrow math, failsafe ladder)
// 2. walk-out scenarios: how many seconds of warning before the link really
//    drops, predictive danger meter vs a plain "warn when weak" meter
// 3. nuisance warnings when the link is fine
// 4. the 3-D arrow: after one sweep, how close does it point to the best path
#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include <algorithm>
#include <string>

#include "lg_danger.h"
#include "lg_failsafe.h"
#include "lg_pointer.h"

using namespace lg;

static DangerConfig g_cfg;   // base settings for every run (the sweep changes it)

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

// ---------------------------------------------------------------- radio model
struct Radio {
  float p0 = -50;        // dBm at 1 m
  float n = 2.0f;        // path-loss exponent
  float floor_true = -91;// where packets really start dropping
  float shadow_sigma = 3.0f, shadow_tau = 2.0f;
  float fast_sigma = 2.5f;
  float deep_fade_p = 0.04f;
  std::mt19937 rng;
  float shadow = 0;
  std::normal_distribution<float> N{0, 1};
  std::uniform_real_distribution<float> U{0, 1};
  explicit Radio(unsigned seed) : rng(seed) {}
  void step_shadow(float dt) {
    float phi = expf(-dt / shadow_tau);
    shadow = phi * shadow + sqrtf(1 - phi * phi) * shadow_sigma * N(rng);
  }
  float mean_rssi(float d, float extra_loss) const { return p0 - 10 * n * log10f(std::max(d, 1.0f)) - extra_loss; }
  // one packet: returns RSSI if received, NAN if lost
  float packet(float mean) {
    float r = mean + shadow + fast_sigma * N(rng) - (U(rng) < deep_fade_p ? 10.0f : 0.0f);
    float p_ok = 1.0f / (1.0f + expf(-(r - floor_true) / 1.0f));
    return U(rng) < p_ok ? r : NAN;
  }
};

struct Scenario {
  const char* name;
  float p0, n;
  float d0, speed;                 // start distance, walking speed (m/s)
  std::vector<std::pair<float, float>> walls;  // (distance, dB) crossing points
  bool body_blocks;
};

static float wall_loss(const Scenario& s, float d) {
  float l = 0;
  for (auto& w : s.walls) { float x = (d - w.first) / 0.8f; l += w.second * std::min(1.0f, std::max(0.0f, x + 0.5f)); }
  return l;
}

struct RunOut { float t_loss = -1, t_med = -1, t_high = -1; bool lost_without_warning = false; };

// Walk out until the link is gone. Danger is evaluated at 10 Hz like the firmware.
static RunOut walk_out(const Scenario& s, unsigned seed, bool predictive) {
  Radio up(seed), dn(seed * 7 + 1);
  up.p0 = dn.p0 = s.p0; up.n = dn.n = s.n;
  DangerConfig cfg = g_cfg; cfg.predictive = predictive;
  DangerMeter dm(cfg);
  std::mt19937 rng(seed * 13 + 5);
  std::uniform_real_distribution<float> U(0, 1);
  RunOut o;
  std::vector<int> win;  // packets received per tick over the last 1 s (both ways, worst)
  float last_rx = 0, body = 0, body_until = -1;
  for (int k = 0; k < 3000; k++) {
    float t = k * 0.1f;
    float d = s.d0 + s.speed * t;
    if (s.body_blocks) {
      if (t > body_until && U(rng) < 0.02f) { body_until = t + 1 + 2 * U(rng); }
      body = t < body_until ? 6.0f : 0.0f;
    }
    up.step_shadow(0.1f); dn.step_shadow(0.1f);
    float mean = up.mean_rssi(d, wall_loss(s, d) + body);
    int got_up = 0, got_dn = 0; float sum_up = 0, sum_dn = 0;
    for (int p = 0; p < 2; p++) {  // 20 Hz each way
      float a = up.packet(mean); if (!std::isnan(a)) { got_up++; sum_up += a; }
      float b = dn.packet(mean); if (!std::isnan(b)) { got_dn++; sum_dn += b; last_rx = t; }
    }
    int got = std::min(got_up, got_dn);
    win.push_back(got); if (win.size() > 10) win.erase(win.begin());
    float rx_ratio = 0; for (int g : win) rx_ratio += g; rx_ratio /= (2.0f * win.size());
    float loss = 1 - rx_ratio;
    float rssi = NAN;
    if (got_up && got_dn) rssi = std::min(sum_up / got_up, sum_dn / got_dn);
    else if (got_dn) rssi = sum_dn / got_dn;
    const DangerOut& r = dm.update(t, rssi, loss, t - last_rx);
    if (o.t_med < 0 && r.danger >= DANGER_MEDIUM && t > 2) o.t_med = t;
    if (o.t_high < 0 && r.danger >= DANGER_HIGH && t > 2) o.t_high = t;
    if (win.size() == 10 && loss >= 0.5f) { o.t_loss = t; break; }
  }
  if (o.t_med < 0 || (o.t_loss >= 0 && o.t_med >= o.t_loss)) o.lost_without_warning = true;
  return o;
}

// Link fine the whole time (true margin around `margin_db`): count warnings per minute.
static float nuisance(unsigned seed, bool predictive, float margin_db, bool pacing) {
  Radio up(seed), dn(seed * 3 + 2);
  DangerConfig cfg = g_cfg; cfg.predictive = predictive;
  DangerMeter dm(cfg);
  int warnings = 0; uint8_t prev = DANGER_LOW;
  float last_rx = 0;
  const int N = 1800;  // 3 minutes
  std::vector<int> win;
  for (int k = 0; k < N; k++) {
    float t = k * 0.1f;
    // pacing: walk out 8 m and back again every 20 s (margin swings ~ +-5 dB)
    float swing = pacing ? 5.0f * sinf(2 * 3.14159f * t / 20.0f) : 0.0f;
    float mean = up.floor_true + margin_db + swing;
    up.step_shadow(0.1f); dn.step_shadow(0.1f);
    int got = 0; float sum = 1e9;
    float su = 0, sd = 0; int gu = 0, gd = 0;
    for (int p = 0; p < 2; p++) {
      float a = up.packet(mean); if (!std::isnan(a)) { gu++; su += a; }
      float b = dn.packet(mean); if (!std::isnan(b)) { gd++; sd += b; last_rx = t; }
    }
    got = std::min(gu, gd);
    win.push_back(got); if (win.size() > 10) win.erase(win.begin());
    float rx = 0; for (int g : win) rx += g; rx /= (2.0f * win.size());
    float rssi = (gu && gd) ? std::min(su / gu, sd / gd) : (gd ? sd / gd : NAN);
    (void)sum;
    const DangerOut& r = dm.update(t, rssi, 1 - rx, t - last_rx);
    if (t > 3 && r.danger >= DANGER_MEDIUM && prev < DANGER_MEDIUM) warnings++;
    prev = r.danger;
  }
  return warnings / (N * 0.1f / 60.0f);
}

// ---------------------------------------------------------------- arrow test
static float ang_between(float y1, float p1, float y2, float p2) {
  Vec3 a = dir_world(y1, p1), b = dir_world(y2, p2);
  float c = a.x * b.x + a.y * b.y + a.z * b.z; c = std::max(-1.0f, std::min(1.0f, c));
  return acosf(c) / kDeg;
}

struct ArrowRes { float err; bool reflection_case; };

static ArrowRes arrow_trial(unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> U(0, 1);
  std::normal_distribution<float> N(0, 1);
  float b_yaw = -180 + 360 * U(rng), b_pitch = -5 + 30 * U(rng);
  bool blocked = U(rng) < 0.5f;
  float r_yaw = wrap180(b_yaw + (U(rng) < 0.5f ? -1 : 1) * (60 + 90 * U(rng))), r_pitch = 0;
  float p_direct = -70 - (blocked ? 15.0f : 0.0f);
  float p_refl = -76;
  bool refl_best = p_refl > p_direct;
  float t_yaw = refl_best ? r_yaw : b_yaw, t_pitch = refl_best ? r_pitch : b_pitch;
  auto gain = [](float off_deg) { float g = 8 - 12 * (off_deg / 70) * (off_deg / 70); return std::max(g, -12.0f); };
  SignalPointer sp;
  // one slow sweep left to right (8 s), hand wobbling +-5 deg, then a second one tilted up
  float t = 0;
  for (int pass = 0; pass < 2; pass++) {
    for (int k = 0; k < 160; k++, t += 0.05f) {
      float yaw = -180 + 360 * k / 160.0f + 5 * N(rng);
      float pitch = (pass == 0 ? 0 : 25) + 5 * N(rng);
      float pd = p_direct + gain(ang_between(yaw, pitch, b_yaw, b_pitch));
      float pr = p_refl + gain(ang_between(yaw, pitch, r_yaw, r_pitch));
      float mw = powf(10, pd / 10) + powf(10, pr / 10);
      float rssi = 10 * log10f(mw) + 2.5f * N(rng);
      sp.add(yaw, pitch, rssi, t);
    }
  }
  const PointerOut& o = sp.solve(0, 0, 0, t);
  return {o.valid ? ang_between(o.best_yaw, o.best_pitch, t_yaw, t_pitch) : 180.0f, refl_best};
}

static float pct(std::vector<float> v, float q) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, (size_t)(q * (v.size() - 1) + 0.5f))];
}

static void sweep() {
  Scenario sc[] = {{"open", -50, 2.0f, 5, 1.3f, {}, true}, {"indoor", -45, 2.6f, 3, 1.0f, {{9, 7}, {16, 7}}, true}};
  for (float la : {3.0f, 5.0f, 8.0f}) for (float cap : {4.0f, 6.0f, 8.0f}) for (float per : {0.8f, 1.5f}) for (float win : {5.0f, 8.0f}) {
    g_cfg = DangerConfig(); g_cfg.lookahead_s = la; g_cfg.max_drop_db = cap; g_cfg.persist_s = per; g_cfg.trend_window_s = win;
    float gain[2] = {0, 0};
    for (int k = 0; k < 2; k++) {
      std::vector<float> a, b;
      for (int i = 0; i < 150; i++) {
        RunOut r0 = walk_out(sc[k], 1000 + i, false), r1 = walk_out(sc[k], 1000 + i, true);
        if (r0.t_loss > 0 && r0.t_high > 0 && r1.t_high > 0) { a.push_back(r0.t_high); b.push_back(r1.t_high); }
      }
      std::vector<float> d; for (size_t i = 0; i < a.size(); i++) d.push_back(a[i] - b[i]);
      std::sort(d.begin(), d.end()); gain[k] = d[d.size() / 2];
    }
    float nz = 0; for (int i = 0; i < 30; i++) nz += nuisance(500 + i, true, 20, false) + nuisance(500 + i, true, 20, true);
    printf("look %.0f cap %.0f persist %.1f win %.0f | red earlier by: open %.1f s indoor %.1f s | nuisance %.2f/min\n", la, cap, per, win, gain[0], gain[1], nz / 60);
  }
}

int main(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--sweep") { sweep(); return 0; }
  // ---------------- unit checks
  {
    // pointing at heading 30, best at heading 70 -> turn right 40, no tilt
    Vec3 a = world_to_body(dir_world(70, 0), 30, 0, 0);
    float turn = atan2f(a.x, a.z) / kDeg;
    CHECK(fabsf(turn - 40) < 0.1f);
    // nose up 20, target level ahead -> tilt down 20
    Vec3 b = world_to_body(dir_world(0, 0), 0, 20, 0);
    float tilt = atan2f(b.y, sqrtf(b.x * b.x + b.z * b.z)) / kDeg;
    CHECK(fabsf(tilt + 20) < 0.1f);
    // rolled right 90 (right side down): a target straight right shows as "up" on the screen
    Vec3 c = world_to_body(dir_world(90, 0), 0, 0, 90);
    CHECK(c.y > 0.99f);
    // failsafe: lost with battery -> idle, low battery -> return, back for 1 s -> flying
    StickFailsafe fs;
    CHECK(fs.step(0, 0.1f, DANGER_LOW, 80) == MODE_FLYING);
    CHECK(fs.step(1, 0.1f, DANGER_HIGH, 80) == MODE_BACK_OFF);
    CHECK(fs.step(2, 2.0f, DANGER_HIGH, 80) == MODE_LOST_IDLE);
    CHECK(fs.step(3, 3.0f, DANGER_HIGH, 20) == MODE_LOST_RETURN);   // ran low while waiting
    CHECK(fs.step(4, 0.1f, DANGER_LOW, 20) == MODE_LOST_RETURN);    // link back, not yet 1 s
    CHECK(fs.step(5.2f, 0.1f, DANGER_LOW, 20) == MODE_FLYING);
    StickFailsafe fs2;
    CHECK(fs2.step(0, 2.0f, DANGER_LOW, 10) == MODE_LOST_RETURN);
    // pointer: sky map with one strong cell -> it points there
    SignalPointer sp;
    for (int i = 0; i < 12; i++) sp.add(i * 30.0f, 0, i == 4 ? -60.0f : -80.0f, 1);
    const PointerOut& po = sp.solve(0, 0, 0, 1.5f);
    CHECK(po.valid && !po.need_sweep && fabsf(po.best_yaw - 120) < 16);
    CHECK(po.turn_deg > 100 && po.turn_deg < 140);
    printf("unit checks: %s\n\n", fails ? "FAILED" : "all passed");
  }

  // ---------------- warning lead time
  std::vector<Scenario> sc = {
      {"open field, walking away", -50, 2.0f, 5, 1.3f, {}, false},
      {"open field, body blocks too", -50, 2.0f, 5, 1.3f, {}, true},
      {"indoors, 2 walls", -45, 2.6f, 3, 1.0f, {{9, 7}, {16, 7}}, true},
      {"brisk walk (2 m/s)", -50, 2.0f, 5, 2.0f, {}, true},
  };
  const int SEEDS = 300;
  printf("Seconds of warning before the link drops (median / 10th pct; %d runs each)\n", SEEDS);
  printf("%-30s | %-22s | %-22s | %-14s\n", "scenario", "yellow: reactive -> pred", "red: reactive -> pred", "no warning");
  for (auto& s : sc) {
    std::vector<float> lm[2], lh[2]; int miss[2] = {0, 0};
    for (int i = 0; i < SEEDS; i++)
      for (int p = 0; p < 2; p++) {
        RunOut r = walk_out(s, 1000 + i, p == 1);
        if (r.t_loss < 0) continue;
        if (r.lost_without_warning) miss[p]++;
        if (r.t_med >= 0) lm[p].push_back(r.t_loss - r.t_med);
        if (r.t_high >= 0) lh[p].push_back(r.t_loss - r.t_high);
      }
    printf("%-30s | %4.1f/%4.1f -> %4.1f/%4.1f | %4.1f/%4.1f -> %4.1f/%4.1f | %3d -> %3d\n", s.name,
           pct(lm[0], .5f), pct(lm[0], .1f), pct(lm[1], .5f), pct(lm[1], .1f),
           pct(lh[0], .5f), pct(lh[0], .1f), pct(lh[1], .5f), pct(lh[1], .1f), miss[0], miss[1]);
  }

  printf("\nNuisance warnings per minute while the link is fine (avg of 50 runs)\n");
  printf("%-34s | %-8s | %-8s\n", "case", "reactive", "predict");
  struct NC { const char* n; float m; bool pace; } nc[] = {
      {"standing, 20 dB spare", 20, false}, {"standing, 15 dB spare", 15, false},
      {"pacing in and out, 20 dB +-5", 20, true}, {"pacing in and out, 17 dB +-5", 17, true}};
  for (auto& c : nc) {
    float a = 0, b = 0;
    for (int i = 0; i < 50; i++) { a += nuisance(500 + i, false, c.m, c.pace); b += nuisance(500 + i, true, c.m, c.pace); }
    printf("%-34s | %8.2f | %8.2f\n", c.n, a / 50, b / 50);
  }

  printf("\n3-D arrow after two sweeps (8 s each): angle from the best path (500 runs)\n");
  std::vector<float> e_all, e_dir, e_ref;
  for (int i = 0; i < 500; i++) {
    ArrowRes r = arrow_trial(9000 + i);
    e_all.push_back(r.err); (r.reflection_case ? e_ref : e_dir).push_back(r.err);
  }
  printf("  all            median %5.1f deg, 90th pct %5.1f deg\n", pct(e_all, .5f), pct(e_all, .9f));
  printf("  direct path    median %5.1f deg, 90th pct %5.1f deg (%zu runs)\n", pct(e_dir, .5f), pct(e_dir, .9f), e_dir.size());
  printf("  wall bounce    median %5.1f deg, 90th pct %5.1f deg (%zu runs)\n", pct(e_ref, .5f), pct(e_ref, .9f), e_ref.size());
  int within30 = 0; for (float e : e_all) within30 += e <= 30;
  printf("  within 30 deg (inside the antenna's beam): %d / 500\n", within30);

  return fails ? 1 : 0;
}
