// Radio packets between the controller and the stick (ESP-NOW broadcast, 250 B max),
// and the serial frames between the two boards inside each unit.
//
// Each unit has two ESP32s (Evan's design, 2026-12-12):
//   MAIN board  omni antenna, RECEIVES the other unit; runs the screen / camera / logic
//   AIM board   directional antenna on a pan-tilt servo, SENDS what the main board
//               gives it over a serial wire, and listens only to aim itself
// An ESP32 has one radio and one antenna port, hence two boards (an RF switch
// would have to flip antennas on every packet and is hard to buy and solder).
// Broadcast on purpose: no automatic retries, so packet loss is the raw link,
// and no MAC addresses to type in. A group id keeps other ESP-NOW gear out.
#pragma once
#include <stdint.h>

namespace lg {

static constexpr uint16_t kGroup = 0x4C47;   // "LG"; change it if two kits are in one room
static constexpr uint8_t kChannel = 1;       // Wi-Fi channel both units use
static constexpr int kRateHz = 20;           // control and telemetry packets per second
static constexpr int kImgChunk = 232;        // JPEG bytes per camera packet

enum PacketType : uint8_t { PKT_CTRL = 1, PKT_TELEM = 2, PKT_IMG = 3 };
enum Unit : uint8_t { UNIT_CONTROLLER = 1, UNIT_STICK = 2 };

// command flags in CtrlPacket.flags
static constexpr uint8_t FLAG_LOW_BATT = 1;   // demo: force the stick's battery low
static constexpr uint8_t FLAG_SNAPSHOT = 2;   // ask for a camera picture now

#pragma pack(push, 1)
struct Header {
  uint16_t group;
  uint8_t type;
  uint8_t unit;      // who sent it: UNIT_CONTROLLER or UNIT_STICK (boards ignore their own unit)
  uint32_t seq;
};

// controller -> stick, 20 Hz
struct CtrlPacket {
  Header h;
  int8_t joy_x, joy_y;   // -100..100 (move the virtual drone on the PC map)
  int8_t updown;         // -1, 0, +1
  uint8_t danger;        // lg::Danger as the controller sees it
  int8_t rssi_dn;        // what the controller hears from the stick, dBm
  uint8_t tx_power_qdbm; // both units use this TX power (quarter dBm, 8..84)
  uint8_t flags;
};

// stick -> controller, 20 Hz
struct TelemPacket {
  Header h;
  int8_t rssi_up;        // avg RSSI the stick heard from the controller last 100 ms (-127 = none)
  uint8_t loss_up_pct;   // controller packets the stick missed in the last second
  uint8_t battery_pct;
  uint8_t mode;          // lg::StickMode
  uint16_t last_img_id;
};

// stick -> controller, a JPEG cut into chunks
struct ImgPacket {
  Header h;
  uint16_t img_id;
  uint8_t chunk, n_chunks;
  uint16_t total_len;
  uint8_t len;
  uint8_t data[kImgChunk];
};
// ---- serial link between the MAIN and AIM boards of one unit (115200..921600 baud)
// frame: 0xA5 0x5A type len payload[len] xor
enum LinkType : uint8_t {
  LINK_SEND = 1,      // main -> aim: send this radio packet (payload = packet)
  LINK_STATUS = 2,    // aim -> main: AimStatus, 10 Hz
  LINK_SET = 3,       // main -> aim: AimSet
};

struct AimStatus {
  uint8_t mode;          // lg::AimMode
  uint8_t behind;        // best direction out of servo reach
  int8_t rssi;           // last RSSI heard through the directional antenna
  uint8_t have_best;
  int16_t pan10, tilt10; // servo now, 0.1 deg
  int16_t best_yaw10, best_pitch10;    // world
  int16_t yaw10, pitch10, roll10;      // the unit's heading and tilt (gyro)
};

struct AimSet {
  uint8_t unit;          // which unit this aim board belongs to (it listens to the OTHER one)
  uint8_t tx_power_qdbm;
  uint8_t flags;         // AIMSET_ZERO_YAW, AIMSET_CLEAR_MAP, AIMSET_FIXED (servo straight, no aiming)
};
static constexpr uint8_t AIMSET_ZERO_YAW = 1, AIMSET_CLEAR_MAP = 2, AIMSET_FIXED = 4;
#pragma pack(pop)

// Byte-by-byte frame reader for the main<->aim serial link.
class FrameReader {
 public:
  // feed one byte; returns true when a full, valid frame is ready in type()/data()/len()
  bool feed(uint8_t b) {
    switch (st_) {
      case 0: st_ = b == 0xA5 ? 1 : 0; return false;
      case 1: st_ = b == 0x5A ? 2 : (b == 0xA5 ? 1 : 0); return false;
      case 2: type_ = b; x_ = b; st_ = 3; return false;
      case 3: len_ = b; x_ ^= b; n_ = 0; st_ = len_ ? 4 : 5; return false;
      case 4: buf_[n_++] = b; x_ ^= b; if (n_ >= len_) st_ = 5; return false;
      default: st_ = 0; return b == x_;
    }
  }
  uint8_t type() const { return type_; }
  uint8_t len() const { return len_; }
  const uint8_t* data() const { return buf_; }
 private:
  uint8_t st_ = 0, type_ = 0, len_ = 0, n_ = 0, x_ = 0;
  uint8_t buf_[255];
};

// Builds a frame into out (needs len + 5 bytes); returns its size.
inline int make_frame(uint8_t type, const void* payload, uint8_t len, uint8_t* out) {
  const uint8_t* p = (const uint8_t*)payload;
  out[0] = 0xA5; out[1] = 0x5A; out[2] = type; out[3] = len;
  uint8_t x = type ^ len;
  for (int i = 0; i < len; i++) { out[4 + i] = p[i]; x ^= p[i]; }
  out[4 + len] = x;
  return len + 5;
}

static_assert(sizeof(ImgPacket) <= 250, "ESP-NOW v1 payload is 250 bytes");

}  // namespace lg
