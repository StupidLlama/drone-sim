// Link danger levels for the handheld link-loss prototype.
//
// Ported from the drone sim's RangeGuard (core/drone_core/usecases/link_guard.py):
// keep ~10 dB of spare signal ("margin") above the level where packets start to
// drop, and warn BEFORE the margin runs out, not after.
//
//   margin   = RSSI - floor            (floor = where packets start to drop, learned)
//   level    = smoothed margin         (median of 5, then a low-pass)
//   trend    = dB per second           (straight-line fit over the last 8 s; how fast
//                                       it falls depends on walking speed and walls)
//   predicted= level + trend * lookahead  (only falling trends count, at most 6 dB,
//                                          and a forecast-only warning must hold 1 s:
//                                          signal wobbles by itself, see the nuisance test)
//
//   LOW    (green)  margin >= 10 dB now AND in `lookahead_s`, little packet loss
//   MEDIUM (yellow) margin under 10 dB now, OR predicted to go under it soon
//   HIGH   (red !)  margin under 4 dB, OR predicted to hit 0 dB soon, OR >= 30 % loss
//   LOST   (X)      no packet for `lost_after_s`
//
// Levels go up at once, and come down only after `hold_s` with 2 dB of hysteresis,
// so the screen does not flicker on every fade.
//
// Plain C++ (no Arduino): the same file runs in the firmware and in the host tests.
#pragma once
#include <math.h>
#include <stdint.h>

namespace lg {

enum Danger : uint8_t { DANGER_LOW = 0, DANGER_MEDIUM = 1, DANGER_HIGH = 2, DANGER_LOST = 3 };

inline const char* danger_name(uint8_t d) {
  switch (d) {
    case DANGER_LOW: return "LOW";
    case DANGER_MEDIUM: return "MEDIUM";
    case DANGER_HIGH: return "HIGH";
    default: return "LOST";
  }
}

struct DangerConfig {
  float floor_dbm = -90.0f;     // start value; auto_floor moves it to what this hardware really does
  float warn_margin_db = 10.0f; // the sim's RangeGuard line
  float high_margin_db = 4.0f;
  float lookahead_s = 5.0f;     // walking is slow: look 5 s ahead (the sim used 2.5 s at drone speed)
  float lost_after_s = 1.0f;
  float loss_medium = 0.10f;
  float loss_high = 0.30f;
  float hold_s = 1.0f;
  float hysteresis_db = 2.0f;
  float alpha = 0.30f;          // smoothing of the margin at a 10 Hz tick
  float trend_window_s = 8.0f;  // trend = straight-line fit over this much history
  float max_drop_db = 6.0f;     // the forecast may add at most this much on top of "now"
  float persist_s = 1.0f;       // a forecast-only warning must hold this long
  float max_trend = 10.0f;      // dB/s clamp
  bool predictive = true;       // false = plain "warn when weak" baseline (for comparison)
  bool auto_floor = true;
};

struct DangerOut {
  uint8_t danger = DANGER_LOST;
  uint8_t bars = 0;          // 0..4 (0 = lost)
  float margin = 0;          // smoothed margin, dB
  float trend = 0;           // dB/s
  float predicted = 0;       // margin expected in lookahead_s, dB
  float time_to_line = -1;   // s until margin < warn line at this trend (-1 = not falling)
  float floor_dbm = -90;
  float loss = 0;
};

class DangerMeter {
 public:
  explicit DangerMeter(const DangerConfig& c = DangerConfig()) : c_(c), floor_(c.floor_dbm) {}

  void reset() {
    n_ = 0; have_ = false; level_ = 0; trend_ = 0; cur_ = DANGER_LOST; since_lower_ = -1; hn_ = 0; fc_since_ = -1;
  }

  // Call every tick (10 Hz is what the gains are tuned for).
  //   rssi_dbm: worst of the two directions this tick (NAN if no packet arrived)
  //   loss:     packet loss over the last second, 0..1 (worst direction)
  //   since_rx: seconds since the last packet from the other side
  const DangerOut& update(float now, float rssi_dbm, float loss, float since_rx) {
    float dt = have_t_ ? now - t_ : 0.1f;
    if (dt <= 0) dt = 0.1f;
    t_ = now; have_t_ = true;

    if (since_rx >= c_.lost_after_s) {
      out_ = DangerOut();
      out_.danger = cur_ = DANGER_LOST;
      out_.floor_dbm = floor_;
      out_.loss = 1.0f;
      out_.margin = level_;
      have_ = false; n_ = 0; hn_ = 0; // start fresh when the link comes back
      since_lower_ = -1;
      return out_;
    }

    if (!isnan(rssi_dbm)) {
      learn_floor(rssi_dbm, loss);
      push(rssi_dbm - floor_);
    }
    if (n_ > 0) {
      float m = median();
      if (!have_) { level_ = m; have_ = true; hn_ = 0; }
      else level_ += c_.alpha * (m - level_);
      push_hist(now, level_);
      trend_ = slope();
    }

    float fall = (c_.predictive && trend_ < 0) ? trend_ * c_.lookahead_s : 0.0f;
    if (fall < -c_.max_drop_db) fall = -c_.max_drop_db;
    float pred = level_ + fall;
    // forecast from the PC's signal map ("you are heading into a spot that was bad")
    if (have_ext_ && now - ext_t_ <= 1.0f && ext_pred_ < pred) pred = ext_pred_;

    // raw level, with hysteresis against the level we are in now
    float hy = c_.hysteresis_db;
    auto now_level = [&](float h) -> uint8_t {   // from what is measured right now
      if (level_ < c_.high_margin_db + h || loss >= c_.loss_high) return DANGER_HIGH;
      if (level_ < c_.warn_margin_db + h || loss >= c_.loss_medium) return DANGER_MEDIUM;
      return DANGER_LOW;
    };
    auto fc_level = [&](float h) -> uint8_t {    // from the forecast
      if (pred < 0 + h) return DANGER_HIGH;
      if (pred < c_.warn_margin_db + h) return DANGER_MEDIUM;
      return DANGER_LOW;
    };
    uint8_t fc = fc_level(0);
    if (fc > now_level(0)) {
      if (fc_since_ < 0 || fc != fc_lvl_) { fc_since_ = now; fc_lvl_ = fc; }
      if (now - fc_since_ < c_.persist_s) fc = now_level(0);
    } else fc_since_ = -1;
    auto raw_for = [&](float h) -> uint8_t {
      uint8_t a = now_level(h), b = h > 0 ? fc_level(h) : fc;
      return a > b ? a : b;
    };
    uint8_t raw = raw_for(0);
    if (cur_ == DANGER_LOST) cur_ = raw;
    if (raw >= cur_) {
      cur_ = raw; since_lower_ = -1;
    } else {
      // only relax if it is also clear with hysteresis, and has been for hold_s
      uint8_t strict = raw_for(hy);
      if (strict < cur_) {
        if (since_lower_ < 0) since_lower_ = now;
        if (now - since_lower_ >= c_.hold_s) { cur_ = strict; since_lower_ = -1; }
      } else since_lower_ = -1;
    }

    out_.danger = cur_;
    out_.margin = level_;
    out_.trend = trend_;
    out_.predicted = pred;
    out_.time_to_line = (trend_ < -0.05f && level_ > c_.warn_margin_db) ? (level_ - c_.warn_margin_db) / -trend_ : -1;
    out_.floor_dbm = floor_;
    out_.loss = loss;
    out_.bars = level_ >= 25 ? 4 : level_ >= 17 ? 3 : level_ >= 10 ? 2 : 1;
    return out_;
  }

  // Optional: margin the PC's signal map expects a few seconds ahead (valid for 1 s).
  void set_map_forecast(float margin_db, float now) { ext_pred_ = margin_db; ext_t_ = now; have_ext_ = true; }

  const DangerOut& out() const { return out_; }
  float floor_dbm() const { return floor_; }
  DangerConfig& cfg() { return c_; }

 private:
  // Packets dropping while RSSI still looks fine -> the real floor is higher.
  // Packets fine well under the floor -> the real floor is lower. Slow, bounded.
  void learn_floor(float rssi, float loss) {
    if (!c_.auto_floor) return;
    if (loss >= 0.5f && rssi - floor_ > 2.0f) floor_ += 0.05f;
    else if (loss <= 0.05f && rssi < floor_ + 1.0f) floor_ -= 0.05f;
    if (floor_ > -70) floor_ = -70;
    if (floor_ < -98) floor_ = -98;
  }
  void push_hist(float t, float v) {
    ht_[hh_] = t; hv_[hh_] = v; hh_ = (hh_ + 1) % kHist; if (hn_ < kHist) hn_++;
  }
  // least-squares slope of the level over the last trend_window_s
  float slope() const {
    if (hn_ < 5) return 0;
    float tl = ht_[(hh_ + kHist - 1) % kHist];
    double st = 0, sv = 0, stt = 0, stv = 0; int n = 0;
    for (int k = 0; k < hn_; k++) {
      int i = (hh_ + kHist - 1 - k) % kHist;
      float t = ht_[i] - tl;
      if (-t > c_.trend_window_s) break;
      st += t; sv += hv_[i]; stt += t * t; stv += t * hv_[i]; n++;
    }
    if (n < 5) return 0;
    double den = n * stt - st * st;
    if (den <= 1e-6) return 0;
    float b = (float)((n * stv - st * sv) / den);
    if (b > c_.max_trend) b = c_.max_trend;
    if (b < -c_.max_trend) b = -c_.max_trend;
    return b;
  }
  void push(float m) {
    buf_[head_] = m; head_ = (head_ + 1) % 5; if (n_ < 5) n_++;
  }
  float median() const {
    float a[5]; for (int i = 0; i < n_; i++) a[i] = buf_[i];
    for (int i = 1; i < n_; i++) { float v = a[i]; int j = i - 1; while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; } a[j + 1] = v; }
    return a[n_ / 2];
  }

  DangerConfig c_;
  float floor_;
  float buf_[5] = {0};
  int n_ = 0, head_ = 0;
  bool have_ = false, have_t_ = false;
  float level_ = 0, trend_ = 0, t_ = 0;
  uint8_t cur_ = DANGER_LOST;
  float since_lower_ = -1;
  float fc_since_ = -1; uint8_t fc_lvl_ = 0;
  float ext_pred_ = 0, ext_t_ = -10; bool have_ext_ = false;
  static constexpr int kHist = 80;   // 8 s at 10 Hz
  float ht_[kHist] = {0}, hv_[kHist] = {0};
  int hh_ = 0, hn_ = 0;
  DangerOut out_;
};

}  // namespace lg
