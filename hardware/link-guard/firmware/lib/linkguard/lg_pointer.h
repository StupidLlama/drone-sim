// Smart signal pointer: the 3-D arrow on the controller screen.
//
// The controller has a DIRECTIONAL antenna and a motion sensor (MPU-6050). Every
// packet from the stick arrives with an RSSI, and we know which way the antenna
// pointed when it arrived. So we keep a coarse sky map around the pilot:
//
//     12 headings (30 deg) x 7 tilts (-90..+90 deg, 30 deg)  ->  smoothed RSSI + time
//
// The best recent cell is the best path: the direct line to the stick, or a
// reflection off a wall when the direct line is blocked. The arrow is that
// direction turned into the controller's own frame (x right, y up, z forward),
// so it says "turn right 40 deg and tilt up 15 deg" from wherever the pilot is
// pointing right now. Old cells fade out (the stick moves), so the pilot is
// asked to sweep again when the map gets thin.
//
// Plain C++: shared by the firmware and the host tests.
#pragma once
#include <math.h>
#include <stdint.h>

namespace lg {

struct Vec3 { float x = 0, y = 0, z = 0; };

static constexpr float kDeg = 3.14159265f / 180.0f;

inline float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}

// heading yaw (deg, + = right), tilt pitch (deg, + = up) -> world unit vector
// world: x = right of the zero heading, y = up, z = the zero heading
inline Vec3 dir_world(float yaw_deg, float pitch_deg) {
  float y = yaw_deg * kDeg, p = pitch_deg * kDeg;
  Vec3 v; v.x = sinf(y) * cosf(p); v.y = sinf(p); v.z = cosf(y) * cosf(p);
  return v;
}

// world vector -> controller frame (x right, y up, z where the antenna points).
// roll: + = right side down.
inline Vec3 world_to_body(Vec3 d, float yaw_deg, float pitch_deg, float roll_deg) {
  float cy = cosf(yaw_deg * kDeg), sy = sinf(yaw_deg * kDeg);
  float cp = cosf(pitch_deg * kDeg), sp = sinf(pitch_deg * kDeg);
  float cr = cosf(roll_deg * kDeg), sr = sinf(roll_deg * kDeg);
  Vec3 a;  // undo yaw
  a.x = d.x * cy - d.z * sy; a.y = d.y; a.z = d.x * sy + d.z * cy;
  Vec3 b;  // undo pitch
  b.x = a.x; b.y = a.y * cp - a.z * sp; b.z = a.y * sp + a.z * cp;
  Vec3 c;  // undo roll
  c.x = b.x * cr - b.y * sr; c.y = b.x * sr + b.y * cr; c.z = b.z;
  return c;
}

struct PointerConfig {
  float max_age_s = 15.0f;          // a cell older than this is forgotten
  float age_penalty_db_per_s = 0.3f;// older cells count a bit less
  float ema = 0.35f;                // smoothing inside a cell
  float on_target_db = 2.5f;        // within this of the best -> "you're on it"
  int min_cells = 3;                // fewer recent cells -> ask for a sweep
};

struct PointerOut {
  bool valid = false;       // we have a best direction at all
  bool need_sweep = true;   // map too thin: sweep slowly left-right
  bool on_target = false;   // already pointing at (about) the best path
  float best_yaw = 0, best_pitch = 0;   // world, deg
  float best_rssi = -127, cur_rssi = -127;
  float gain_db = 0;        // how much better the best path is than where you point now
  Vec3 arrow;               // controller frame, unit length
  float turn_deg = 0;       // + = turn right
  float tilt_deg = 0;       // + = tilt up
  int cells = 0;
};

class SignalPointer {
 public:
  static constexpr int NY = 12, NP = 7;
  explicit SignalPointer(const PointerConfig& c = PointerConfig()) : c_(c) { clear(); }

  void clear() {
    for (int i = 0; i < NY; i++)
      for (int j = 0; j < NP; j++) { has_[i][j] = false; rssi_[i][j] = -127; t_[i][j] = -1e9f; }
  }

  static int yaw_bin(float yaw) {
    float a = yaw; while (a < 0) a += 360; while (a >= 360) a -= 360;
    int i = (int)floorf((a + 15.0f) / 30.0f); return i % NY;
  }
  static int pitch_bin(float pitch) {
    if (pitch > 90) pitch = 90;
    if (pitch < -90) pitch = -90;
    int j = (int)floorf((pitch + 90.0f + 15.0f) / 30.0f); if (j > NP - 1) j = NP - 1; return j;
  }

  // one packet heard while the antenna pointed at (yaw, pitch)
  void add(float yaw, float pitch, float rssi, float now) {
    int i = yaw_bin(yaw), j = pitch_bin(pitch);
    Vec3 v = dir_world(yaw, pitch);
    if (!has_[i][j] || now - t_[i][j] > c_.max_age_s) { rssi_[i][j] = rssi; has_[i][j] = true; v_[i][j] = v; }
    else {
      rssi_[i][j] += c_.ema * (rssi - rssi_[i][j]);
      // where inside the cell the antenna really pointed, leaning to the louder samples
      float w = c_.ema * (rssi >= rssi_[i][j] ? 1.5f : 0.5f);
      v_[i][j].x += w * (v.x - v_[i][j].x); v_[i][j].y += w * (v.y - v_[i][j].y); v_[i][j].z += w * (v.z - v_[i][j].z);
    }
    t_[i][j] = now;
  }

  // last best direction stays available after the link is lost ("last seen")
  const PointerOut& solve(float yaw, float pitch, float roll, float now) {
    PointerOut o;
    float best = -1e9f; int bi = -1, bj = -1;
    for (int i = 0; i < NY; i++)
      for (int j = 0; j < NP; j++) {
        if (!has_[i][j]) continue;
        float age = now - t_[i][j];
        if (age > c_.max_age_s) continue;
        o.cells++;
        float s = rssi_[i][j] - c_.age_penalty_db_per_s * age;
        if (s > best) { best = s; bi = i; bj = j; }
      }
    if (bi < 0) {
      // nothing recent: keep pointing where the best path was last time
      o = last_; o.need_sweep = true; o.cells = 0; o.on_target = false;
      if (o.valid) finish(o, yaw, pitch, roll);
      out_ = o; return out_;
    }
    o.valid = true;
    o.need_sweep = o.cells < c_.min_cells;
    o.best_rssi = rssi_[bi][bj];
    // refine inside the beam: average where the antenna pointed in the best cell and
    // its neighbours, weighted by power squared (louder cells pull harder)
    Vec3 acc;
    for (int di = -1; di <= 1; di++)
      for (int dj = -1; dj <= 1; dj++) {
        int i = (bi + di + NY) % NY, j = bj + dj;
        if (j < 0 || j >= NP || !fresh(i, j, now)) continue;
        float w = powf(10.0f, (rssi_[i][j] - rssi_[bi][bj]) / 5.0f);
        acc.x += w * v_[i][j].x; acc.y += w * v_[i][j].y; acc.z += w * v_[i][j].z;
      }
    float nrm = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
    if (nrm < 1e-3f) { acc = dir_world(bi * 30.0f, bj * 30.0f - 90.0f); nrm = 1; }
    o.best_yaw = wrap180(atan2f(acc.x, acc.z) / kDeg);
    o.best_pitch = asinf(fmaxf(-1.0f, fminf(1.0f, acc.y / nrm))) / kDeg;
    int ci = yaw_bin(yaw), cj = pitch_bin(pitch);
    o.cur_rssi = fresh(ci, cj, now) ? rssi_[ci][cj] : -127;
    o.gain_db = o.best_rssi - o.cur_rssi;
    o.on_target = (ci == bi && cj == bj) || (o.cur_rssi > -127 && o.gain_db < c_.on_target_db);
    finish(o, yaw, pitch, roll);
    last_ = o;
    out_ = o;
    return out_;
  }

  const PointerOut& out() const { return out_; }
  bool fresh(int i, int j, float now) const { return has_[i][j] && now - t_[i][j] <= c_.max_age_s; }
  float cell(int i, int j) const { return rssi_[i][j]; }

 private:
  void finish(PointerOut& o, float yaw, float pitch, float roll) {
    o.arrow = world_to_body(dir_world(o.best_yaw, o.best_pitch), yaw, pitch, roll);
    o.turn_deg = atan2f(o.arrow.x, o.arrow.z) / kDeg;
    o.tilt_deg = atan2f(o.arrow.y, sqrtf(o.arrow.x * o.arrow.x + o.arrow.z * o.arrow.z)) / kDeg;
  }

  PointerConfig c_;
  bool has_[NY][NP];
  float rssi_[NY][NP];
  float t_[NY][NP];
  Vec3 v_[NY][NP];
  PointerOut out_, last_;
};

}  // namespace lg
