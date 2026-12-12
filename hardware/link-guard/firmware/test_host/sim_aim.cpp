// Host test for the servo-aimed directional sender (lg_aim.h).
//
//   g++ -O2 -std=c++17 -I ../lib/linkguard sim_aim.cpp -o sim_aim && ./sim_aim
//
// One unit aims at the other while the other walks around it (and sometimes
// behind a wall for a few seconds), and the person holding the aiming unit turns
// now and then. We compare how much signal the sender puts toward the other unit:
//   omni sender                  2 dBi every way
//   fixed directional            8 dBi, but only where it was pointed at the start
//   servo-aimed directional      8 dBi, follows the other unit (this design)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "lg_aim.h"

using namespace lg;

static float ang_between(float y1, float p1, float y2, float p2) {
  Vec3 a = dir_world(y1, p1), b = dir_world(y2, p2);
  float c = a.x * b.x + a.y * b.y + a.z * b.z; c = std::max(-1.0f, std::min(1.0f, c));
  return acosf(c) / kDeg;
}
// small 2.4 GHz panel: 8 dBi, about 70 deg wide, -12 dBi behind
static float patch_gain(float off) { return std::max(8 - 12 * (off / 70) * (off / 70), -12.0f); }
static const float OMNI = 2.0f;

struct Stats {
  double reach_err = 0; int reach_n = 0; double reach_gain = 0;
  double gain_sum = 0; int n = 0; int worse_than_omni = 0;
  std::vector<float> reacq;
  int scans = 0;
};

static void run(unsigned seed, bool servo, bool faces_target, Stats& st, float& mean_err, float reach = 80, bool omni_fallback = false) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> N(0, 1);
  std::uniform_real_distribution<float> U(0, 1);
  AimConfig ac; ac.pan_min = -reach; ac.pan_max = reach;
  AimController aim(ac);
  float bearing = -40 + 80 * U(rng), elev = 3;   // where the other unit is (world)
  float bear_rate = 0;
  float unit_yaw = 0, turn_to = 0;               // the holder's body
  float block_until = -1;
  float lost_at = -1, back_at = -1;
  double err_sum = 0; int err_n = 0;
  const float dt = 0.02f;                        // 50 Hz servo loop
  float next_pkt = 0;
  for (int k = 0; k < 120 / dt; k++) {
    float t = k * dt;
    // the other unit walks around: bearing drifts up to ~8 deg/s
    bear_rate += 3.0f * N(rng) * dt; bear_rate = std::max(-10.0f, std::min(10.0f, bear_rate));
    bearing = wrap180(bearing + bear_rate * dt);
    if (faces_target) {
      // pilot: turns to face the other unit when it is more than 50 deg off (roughly)
      if (fabsf(wrap180(bearing - turn_to)) > 50) turn_to = wrap180(bearing + 20 * N(rng));
    } else {
      // stick: the person faces where they walk, which has nothing to do with the pilot
      if (U(rng) < dt / 6) turn_to = wrap180(turn_to + 120 * N(rng));
    }
    float dy = wrap180(turn_to - unit_yaw);
    unit_yaw = wrap180(unit_yaw + std::max(-45 * dt, std::min(45 * dt, dy)));
    // every ~25 s the other unit goes behind something for 2..5 s: nothing gets through
    if (t > block_until && U(rng) < dt / 25) block_until = t + 2 + 3 * U(rng);
    bool blocked = t < block_until;

    const AimOut& o = servo ? aim.step(t, unit_yaw, 0) : aim.out();
    float aim_yaw = servo ? wrap180(unit_yaw + o.pan) : unit_yaw;   // fixed: straight ahead of the holder
    float aim_tilt = servo ? o.tilt : 5.0f;
    float off = ang_between(aim_yaw, aim_tilt, bearing, elev);
    float g = patch_gain(off);
    // fallback: while sweeping, or with the other unit out of the servo's reach,
    // the main board sends through its omni antenna instead
    if (servo && omni_fallback && (o.mode == AIM_SCAN || o.behind)) g = OMNI;
    if (!blocked) {
      st.gain_sum += g; st.n++; if (g < OMNI) st.worse_than_omni++;
      err_sum += off; err_n++;
    }
    // packets from the other unit, 20 Hz, heard through the directional antenna
    if (t >= next_pkt) {
      next_pkt += 0.05f;
      float rssi = -78 + g + 3 * N(rng);
      if (!blocked && rssi > -92 && servo) aim.heard(t, rssi);
    }
    // reacquire time: from "link back" to pointing within 30 deg again
    if (blocked && lost_at < 0) lost_at = t;
    if (!blocked && lost_at >= 0 && back_at < 0) back_at = t;
    bool reachable = fabsf(wrap180(bearing - unit_yaw)) < reach;
    if (servo && reachable && !blocked && o.mode == AIM_TRACK) { st.reach_err += off; st.reach_gain += g; st.reach_n++; }
    if (back_at >= 0 && !reachable) lost_at = back_at = -1;   // can't point there at all: don't count
    if (back_at >= 0 && off < 30) { st.reacq.push_back(t - back_at); lost_at = back_at = -1; }
    if (servo && o.mode == AIM_SCAN) st.scans++;
  }
  mean_err = err_n ? err_sum / err_n : 0;
}

static float pct(std::vector<float> v, float q) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, (size_t)(q * (v.size() - 1) + 0.5f))];
}

int main() {
  // unit checks
  int fails = 0;
  {
    AimController a;
    for (int k = 0; k < 100; k++) {   // heard best at world heading 40
      float t = k * 0.05f;
      const AimOut& o = a.step(t, 0, 0);
      float off = fabsf(wrap180(o.pan - 40));
      a.heard(t, -70 - off * 0.2f);
    }
    const AimOut& o = a.step(5.0f, 0, 0);
    if (o.mode != AIM_TRACK || fabsf(wrap180(o.target_yaw - 40)) > 25) { printf("FAIL: should track at 40, is %s at %.0f\n", aim_name(o.mode), o.target_yaw); fails++; }
    // nothing heard for 2 s -> scan
    const AimOut& o2 = a.step(7.0f, 0, 0);
    if (o2.mode != AIM_SCAN) { printf("FAIL: should scan when lost\n"); fails++; }
    printf("unit checks: %s\n\n", fails ? "FAILED" : "all passed");
  }
  const int RUNS = 200;
  printf("Signal the sender puts toward the other unit (2 min walks, %d runs each)\n", RUNS);
  printf("%-26s | %-10s | %-14s | %-10s\n", "sender", "avg gain", "worse than omni", "mean error");
  printf("%-26s | %7.1f dB | %13s | %10s\n", "omni (2 dBi)", OMNI, "-", "-");
  Stats servo;
  for (int side = 0; side < 2; side++) {
    bool faces = side == 0;
    printf("%s\n", faces ? "-- controller (the pilot roughly faces the drone)" : "-- stick (the person faces where they walk)");
    Stats fixed, sv; float e_f = 0, e_s = 0;
    for (int i = 0; i < RUNS; i++) {
      float e; run(100 + i, false, faces, fixed, e); e_f += e;
      run(100 + i, true, faces, sv, e); e_s += e;
    }
    printf("%-26s | %7.1f dB | %12.0f%% | %7.0f deg\n", "fixed directional", fixed.gain_sum / fixed.n, 100.0 * fixed.worse_than_omni / fixed.n, e_f / RUNS);
    printf("%-26s | %7.1f dB | %12.0f%% | %7.0f deg\n", "servo-aimed directional", sv.gain_sum / sv.n, 100.0 * sv.worse_than_omni / sv.n, e_s / RUNS);
    printf("   servo time spent sweeping: %.0f%%\n", 100.0 * sv.scans * 0.02 / (RUNS * 120.0));
    {
      Stats w; float e_w = 0;
      for (int i = 0; i < RUNS; i++) { float e; run(100 + i, true, faces, w, e, 80, true); e_w += e; }
      printf("%-26s | %7.1f dB | %12.0f%% | %7s\n", "servo + omni fallback", w.gain_sum / w.n, 100.0 * w.worse_than_omni / w.n, "-");
    }
    if (!faces) {
      Stats w; float e_w = 0;
      for (int i = 0; i < RUNS; i++) { float e; run(100 + i, true, faces, w, e, 135); e_w += e; }
      printf("%-26s | %7.1f dB | %12.0f%% | %7.0f deg\n", "servo-aimed, 270 deg servo", w.gain_sum / w.n, 100.0 * w.worse_than_omni / w.n, e_w / RUNS);
      printf("   servo time spent sweeping: %.0f%%\n", 100.0 * w.scans * 0.02 / (RUNS * 120.0));
      servo = w;
      printf("   while tracking and the other unit is within reach: error %.0f deg, gain %.1f dB (%.0f%% of the time)\n",
             w.reach_err / w.reach_n, w.reach_gain / w.reach_n, 100.0 * w.reach_n / w.n);
    }
  }
  printf("\nAfter a 2-5 s blackout (stick, 270 deg servo, other unit within reach):\n  time from signal back to pointing within 30 deg\n");
  printf("  median %.1f s, 90th pct %.1f s (%zu blackouts)\n", pct(servo.reacq, .5f), pct(servo.reacq, .9f), servo.reacq.size());
  return fails ? 1 : 0;
}
