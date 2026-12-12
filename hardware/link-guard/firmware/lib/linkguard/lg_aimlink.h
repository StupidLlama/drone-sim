// MAIN board side of the serial wire to its AIM board (Arduino only).
// If no aim board answers (not built yet, wire loose), the main board sends
// through its own omni antenna instead, so the kit works without servos too.
#pragma once
#ifdef ARDUINO
#include <Arduino.h>

#include "lg_protocol.h"
#include "lg_radio.h"

namespace lg {

class AimLink {
 public:
  void begin(HardwareSerial& port, int rx_pin, int tx_pin, uint32_t baud = 460800) {
    port_ = &port;
    port_->begin(baud, SERIAL_8N1, rx_pin, tx_pin);
  }

  // Read status frames; call often.
  void poll() {
    if (!port_) return;
    while (port_->available()) {
      if (rd_.feed((uint8_t)port_->read()) && rd_.type() == LINK_STATUS && rd_.len() == sizeof(AimStatus)) {
        memcpy(&st_, rd_.data(), sizeof(st_));
        last_ms_ = millis();
        ever_ = true;
      }
    }
  }

  bool alive() const { return ever_ && millis() - last_ms_ < 1000; }
  const AimStatus& status() const { return st_; }

  // Send a radio packet: through the aim board's directional antenna, and through
  // our own omni antenna when there is no aim board, or (omni_fallback) while the
  // aim board is sweeping or can't reach the other unit.
  void send(const void* pkt, uint8_t len, bool omni_fallback) {
    bool use_aim = alive();
    if (use_aim) {
      uint8_t buf[260];
      int n = make_frame(LINK_SEND, pkt, len, buf);
      port_->write(buf, n);
    }
    bool aim_weak = use_aim && (st_.mode == AIM_SCAN_CODE || st_.behind);
    if (!use_aim || (omni_fallback && aim_weak)) radio_send(pkt, len);
  }

  void set(const AimSet& s) {
    if (!port_) return;
    uint8_t buf[16];
    int n = make_frame(LINK_SET, &s, sizeof(s), buf);
    port_->write(buf, n);
  }

 private:
  static constexpr uint8_t AIM_SCAN_CODE = 1;   // lg::AIM_SCAN
  HardwareSerial* port_ = nullptr;
  FrameReader rd_;
  AimStatus st_ = {};
  uint32_t last_ms_ = 0;
  bool ever_ = false;
};

}  // namespace lg
#endif
