// What the "drone" (the stick) does about the link. Runs ON THE STICK: when the
// link is gone, the controller can't tell it anything.
//
// From Evan's sketch (page 4) and the sim's link_failsafe.py:
//   FLYING       link fine
//   BACK_OFF     controller says HIGH danger: back slowly toward the pilot until
//                it is yellow again (the sim's RangeGuard retreat)
//   LOST_IDLE    no packets for lost_after_s, battery OK  -> hover and wait
//   LOST_RETURN  no packets, battery low (or it ran low while waiting)
//                -> return to the pilot's last spot
// Link back for resume_after_s -> FLYING again.
//
// The stick can't fly, so "hover" and "return" are told to the person holding
// it (LEDs + beeps) and drawn on the PC map.
#pragma once
#include <stdint.h>

namespace lg {

enum StickMode : uint8_t { MODE_FLYING = 0, MODE_BACK_OFF = 1, MODE_LOST_IDLE = 2, MODE_LOST_RETURN = 3 };

inline const char* mode_name(uint8_t m) {
  switch (m) {
    case MODE_FLYING: return "FLYING";
    case MODE_BACK_OFF: return "BACK OFF";
    case MODE_LOST_IDLE: return "IDLE (lost)";
    default: return "RETURN (lost)";
  }
}

struct FailsafeConfig {
  float lost_after_s = 1.5f;
  float resume_after_s = 1.0f;
  float low_battery_pct = 25.0f;
};

class StickFailsafe {
 public:
  explicit StickFailsafe(const FailsafeConfig& c = FailsafeConfig()) : c_(c) {}

  // since_rx: seconds since the last controller packet; danger: what the controller
  // last said (lg::Danger); battery: 0..100
  uint8_t step(float now, float since_rx, uint8_t danger, float battery) {
    bool lost = since_rx >= c_.lost_after_s;
    if (lost) {
      back_since_ = -1;
      if (mode_ != MODE_LOST_RETURN) {
        uint8_t m = battery < c_.low_battery_pct ? MODE_LOST_RETURN : MODE_LOST_IDLE;
        if (m != mode_) { mode_ = m; if (m == MODE_LOST_RETURN) returns_++; else idles_++; }
      }
      return mode_;
    }
    if (mode_ == MODE_LOST_IDLE || mode_ == MODE_LOST_RETURN) {
      if (back_since_ < 0) back_since_ = now;
      if (now - back_since_ < c_.resume_after_s) return mode_;
      back_since_ = -1;
    }
    mode_ = danger >= 2 ? MODE_BACK_OFF : MODE_FLYING;
    return mode_;
  }

  uint8_t mode() const { return mode_; }
  int returns() const { return returns_; }
  int idles() const { return idles_; }

 private:
  FailsafeConfig c_;
  uint8_t mode_ = MODE_FLYING;
  float back_since_ = -1;
  int returns_ = 0, idles_ = 0;
};

// Simulated drone battery (the stick runs off a power bank): drains while flying,
// the controller can force "low" for the demo.
struct SimBattery {
  float pct = 100.0f;
  float drain_pct_per_min = 6.0f;   // ~12 min from full to the 25 % line
  void step(float dt_s) { pct -= drain_pct_per_min * dt_s / 60.0f; if (pct < 0) pct = 0; }
};

}  // namespace lg
