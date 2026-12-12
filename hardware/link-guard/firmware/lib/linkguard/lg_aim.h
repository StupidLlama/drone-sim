// Antenna aiming for the AIM board (Evan, 2026-12-12): the directional SENDER sits
// on a pan-tilt servo and points where the other unit was last heard best. It only
// sweeps when it has lost the other unit.
//
// Direction comes from the aim board's own receiver: every packet from the other
// unit is heard through the directional antenna, so its RSSI says how good the
// current pointing is (an antenna's send and receive gain are the same). Angles are
// kept in WORLD terms (servo angle + the unit's heading from the gyro), so when the
// person turns, the servo turns back the other way and stays on target.
//
//   TRACK  look straight at the target, then a bit right, straight, a bit left
//          (+-wiggle_deg, 0.3 s each), fit a parabola through the three, and move
//          the centre toward its top. The steps also give a turning speed, so the
//          centre keeps sliding with a target that walks around the unit.
//          This follows a walking target without ever looking far away.
//   SCAN   nothing heard for scan_after_s, or the signal fell far under what it was
//          a few seconds ago (we slid off the beam): sweep the servo range at two
//          tilts. Once the signal has been heard and then drops 6 dB past its peak,
//          go back to the peak and TRACK from there.
//   If the target is outside the servo's reach, the servo waits at the end stop and
//   `behind` tells the person holding the unit to turn around.
#pragma once
#include <math.h>
#include <stdint.h>

#include "lg_pointer.h"

namespace lg {

enum AimMode : uint8_t { AIM_TRACK = 0, AIM_SCAN = 1, AIM_FIXED = 2 };

inline const char* aim_name(uint8_t m) { return m == AIM_TRACK ? "TRACK" : m == AIM_SCAN ? "SCAN" : "FIXED"; }

struct AimConfig {
  float pan_min = -80, pan_max = 80;     // servo reach, deg (0 = straight ahead)
  float tilt_min = -10, tilt_max = 50;
  float scan_after_s = 1.5f;             // nothing heard this long -> sweep
  float slid_off_db = 10.0f;             // this far under the recent best -> sweep
  float scan_speed = 90.0f;              // deg/s while sweeping
  float scan_tilts[2] = {5.0f, 30.0f};
  float peak_drop_db = 6.0f;             // sweep went this far past the peak -> go back to it
  float wiggle_deg = 25.0f;           // the beam is ~70 deg wide: smaller wiggles drown in noise
  float phase_s = 0.3f;                  // time at each wiggle position
  float settle_s = 0.12f;                // ignore packets right after the servo moved
  float slew = 240.0f;                   // max servo speed, deg/s
};

struct AimOut {
  float pan = 0, tilt = 10;              // servo command, deg
  uint8_t mode = AIM_SCAN;
  bool behind = false;                   // target outside the servo's reach: turn the unit
  float target_yaw = 0, target_pitch = 10; // where we think the other unit is (world)
  float rssi = -127;                     // smoothed RSSI at the centre of the wiggle
  bool have_target = false;
};

class AimController {
 public:
  explicit AimController(const AimConfig& c = AimConfig()) : c_(c) {}

  // A packet from the other unit, heard through the directional antenna.
  void heard(float now, float rssi) {
    last_heard_ = now;
    if (out_.mode == AIM_SCAN) {
      if (!scan_heard_) { scan_first_ = rssi; travel_ = 0; }
      // remember the loudest spot of this sweep
      if (rssi > scan_best_) { scan_best_ = rssi; scan_best_yaw_ = world_pan_; scan_best_tilt_ = out_.tilt; }
      scan_heard_ = true;
      scan_last_ = scan_last_ < -126 ? rssi : scan_last_ + 0.5f * (rssi - scan_last_);
      return;
    }
    if (out_.mode != AIM_TRACK || now - moved_t_ < c_.settle_s) return;   // servo still moving
    ph_sum_[phase_] += rssi; ph_n_[phase_]++;
  }

  const AimOut& step(float now, float unit_yaw, float unit_pitch) {
    float dt = t_ < 0 ? 0.02f : now - t_; t_ = now;
    if (dt <= 0) dt = 0.02f;
    bool lost = now - last_heard_ > c_.scan_after_s;
    if (out_.mode == AIM_FIXED) { /* stays straight */ }
    else if (out_.mode == AIM_TRACK && (lost || (peak_ > -126 && out_.rssi < peak_ - c_.slid_off_db))) start_scan(now);

    float want_yaw = unit_yaw, want_tilt = 10;   // AIM_FIXED: straight ahead
    if (out_.mode == AIM_SCAN) {
      // done? heard something and now well past the loudest spot
      // done? heard something, and either swept the whole range since then, or went
      // clearly past a real peak (6 dB over the first thing heard, then 6 dB down again)
      bool past_peak = scan_last_ < scan_best_ - c_.peak_drop_db && scan_best_ > scan_first_ + c_.peak_drop_db;
      if (scan_heard_ && !lost && (past_peak || travel_ >= c_.pan_max - c_.pan_min)) {
        start_track(now, scan_best_yaw_, scan_best_tilt_, scan_best_);
        want_yaw = out_.target_yaw; want_tilt = out_.target_pitch;
      } else {
        float pan = out_.pan + dir_ * c_.scan_speed * dt;
        if (scan_heard_) travel_ += c_.scan_speed * dt;
        if (pan >= c_.pan_max) { pan = c_.pan_max; dir_ = -1; pass_++; }
        if (pan <= c_.pan_min) { pan = c_.pan_min; dir_ = 1; pass_++; }
        want_yaw = unit_yaw + pan;
        want_tilt = c_.scan_tilts[(pass_ / 2) % 2];
      }
    }
    if (out_.mode == AIM_TRACK) {
      // end of a wiggle phase?
      if (now - phase_t0_ >= c_.phase_s) {
        float m = ph_n_[phase_] ? ph_sum_[phase_] / ph_n_[phase_] : NAN;
        ph_val_[phase_] = m;
        if (phase_ == 0 && !isnan(m)) {
          out_.rssi = out_.rssi < -126 ? m : out_.rssi + 0.5f * (m - out_.rssi);
          // recent best, slowly forgotten (the target walks away -> it gets weaker anyway)
          peak_ = peak_ < -126 || out_.rssi > peak_ ? out_.rssi : peak_ - 0.2f * c_.phase_s;
        }
        if (clamped_) ph_val_[phase_] = NAN;   // servo was at its end stop: not a fair sample
        if (phase_ == 3) climb();
        clamped_ = false;
        phase_ = (phase_ + 1) % 4; phase_t0_ = now; ph_sum_[phase_] = 0; ph_n_[phase_] = 0;
      }
      out_.target_yaw = wrap180(out_.target_yaw + vel_ * dt);   // follow the walking target between steps
      static const float offs[4] = {0, 1, 0, -1};   // centre, right, centre, left
      want_yaw = out_.target_yaw + offs[phase_] * c_.wiggle_deg;
      want_tilt = out_.target_pitch;
    }

    // world -> servo, with the unit's own heading taken out
    float pan = wrap180(want_yaw - unit_yaw);
    float tilt = want_tilt - unit_pitch;
    out_.behind = out_.mode == AIM_TRACK && (pan > c_.pan_max + 10 || pan < c_.pan_min - 10);
    if (pan > c_.pan_max || pan < c_.pan_min) clamped_ = true;
    pan = clamp(pan, c_.pan_min, c_.pan_max);
    tilt = clamp(tilt, c_.tilt_min, c_.tilt_max);
    float np = approach(out_.pan, pan, c_.slew * dt), nt = approach(out_.tilt, tilt, c_.slew * dt);
    if (out_.mode == AIM_TRACK && (fabsf(np - out_.pan) > 4.0f || fabsf(nt - out_.tilt) > 4.0f)) moved_t_ = now;
    out_.pan = np; out_.tilt = nt;
    world_pan_ = wrap180(unit_yaw + out_.pan);
    return out_;
  }

  // Servo held straight ahead (compare against aiming, or no servo fitted).
  void set_fixed(bool f) { if (f) out_.mode = AIM_FIXED; else if (out_.mode == AIM_FIXED) out_.mode = AIM_SCAN; }
  void clear() { out_.have_target = false; peak_ = -127; out_.rssi = -127; }
  const AimOut& out() const { return out_; }

 private:
  void start_scan(float now) {
    out_.mode = AIM_SCAN;
    scan_best_ = -127; scan_last_ = -127; scan_heard_ = false; pass_ = 0;
    dir_ = out_.pan < 0 ? 1 : -1;  // sweep across the middle first
    (void)now;
  }
  void start_track(float now, float yaw, float tilt, float rssi) {
    out_.mode = AIM_TRACK; out_.have_target = true;
    out_.target_yaw = yaw; out_.target_pitch = tilt;
    out_.rssi = rssi; peak_ = rssi;
    phase_ = 0; phase_t0_ = now; ph_sum_[0] = 0; ph_n_[0] = 0; vel_ = 0;
    for (int i = 0; i < 4; i++) ph_val_[i] = NAN;
  }
  // after centre, right, centre, left: step toward the louder side
  void climb() {
    float R = ph_val_[1], L = ph_val_[3];
    float C = !isnan(ph_val_[0]) && !isnan(ph_val_[2]) ? 0.5f * (ph_val_[0] + ph_val_[2]) : (!isnan(ph_val_[0]) ? ph_val_[0] : ph_val_[2]);
    if (isnan(R) || isnan(L) || isnan(C)) return;
    // fit a parabola through left / centre / right: where is the top?
    float den = 2 * C - R - L, step;
    if (den > 0.5f) step = 0.5f * c_.wiggle_deg * (R - L) / (2 * den);
    else step = R > L ? 0.6f * c_.wiggle_deg : -0.6f * c_.wiggle_deg;   // on the side of the beam: walk uphill
    step = clamp(step, -c_.wiggle_deg, c_.wiggle_deg);
    vel_ = clamp(0.6f * vel_ + 0.4f * step / (4 * c_.phase_s), -40, 40);
    out_.target_yaw = wrap180(out_.target_yaw + step);
  }
  static float clamp(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
  static float approach(float v, float target, float step) {
    if (v < target) return v + step > target ? target : v + step;
    return v - step < target ? target : v - step;
  }

  AimConfig c_;
  AimOut out_;
  float last_heard_ = -100, t_ = -1, moved_t_ = -1, world_pan_ = 0;
  // scan
  int dir_ = 1, pass_ = 0;
  float scan_best_ = -127, scan_best_yaw_ = 0, scan_best_tilt_ = 10, scan_last_ = -127;
  bool scan_heard_ = false, clamped_ = false;
  float scan_first_ = -127, travel_ = 0;
  // track
  int phase_ = 0;
  float phase_t0_ = 0, ph_sum_[4] = {0}, ph_val_[4] = {NAN, NAN, NAN, NAN};
  int ph_n_[4] = {0};
  float peak_ = -127, vel_ = 0;
};

}  // namespace lg
