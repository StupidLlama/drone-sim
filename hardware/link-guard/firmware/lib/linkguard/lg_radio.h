// ESP-NOW helper shared by both units (Arduino only).
// Works with Arduino-ESP32 core 3.x (RSSI comes with each packet) and core 2.x
// (RSSI is caught in promiscuous mode instead).
#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#include <WiFi.h>
#include <esp_arduino_version.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

#include "lg_protocol.h"

namespace lg {

struct RxItem {
  int8_t rssi;
  uint8_t len;
  uint32_t ms;
  uint8_t data[250];
};

namespace radio_detail {
static constexpr int kRing = 32;
static RxItem ring[kRing];
static volatile int head = 0, tail = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int8_t promisc_rssi = -127;
static const uint8_t kBcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static volatile uint8_t own_unit = 0;   // packets from our own unit are ignored

inline void push(const uint8_t* data, int len, int8_t rssi) {
  if (len < (int)sizeof(Header) || len > 250) return;
  const Header* h = (const Header*)data;
  if (h->group != kGroup) return;
  if (own_unit && h->unit == own_unit) return;
  portENTER_CRITICAL(&mux);
  int n = (head + 1) % kRing;
  if (n != tail) {   // full -> drop the newest
    RxItem& it = ring[head];
    it.rssi = rssi; it.len = (uint8_t)len; it.ms = millis();
    memcpy(it.data, data, len);
    head = n;
  }
  portEXIT_CRITICAL(&mux);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
inline void on_recv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  push(data, len, info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : (int8_t)-127);
}
#else
inline void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  push(data, len, promisc_rssi);
}
inline void on_promisc(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t* p = (const wifi_promiscuous_pkt_t*)buf;
  promisc_rssi = (int8_t)p->rx_ctrl.rssi;
}
#endif
}  // namespace radio_detail

// TX power in quarter dBm (8 = 2 dBm ... 84 = 21 dBm). Low power = short range = easy demo.
inline void radio_set_power(uint8_t qdbm) {
  if (qdbm < 8) qdbm = 8;
  if (qdbm > 84) qdbm = 84;
  esp_wifi_set_max_tx_power((int8_t)qdbm);
}

// own_unit: UNIT_CONTROLLER or UNIT_STICK (0 = not known yet, hear everything)
inline void radio_set_unit(uint8_t u) { radio_detail::own_unit = u; }

inline bool radio_begin(uint8_t tx_qdbm, uint8_t own_unit = 0) {
  using namespace radio_detail;
  radio_set_unit(own_unit);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);   // no power save: steadier timing and RSSI
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_wifi_set_promiscuous(false);
#else
  wifi_promiscuous_filter_t f = {};
  f.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(&on_promisc);
#endif
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(on_recv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBcast, 6);
  peer.channel = kChannel;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) return false;
  radio_set_power(tx_qdbm);
  return true;
}

inline bool radio_send(const void* pkt, size_t len) {
  return esp_now_send(radio_detail::kBcast, (const uint8_t*)pkt, len) == ESP_OK;
}

// pop one received packet; false if none
inline bool radio_pop(RxItem& out) {
  using namespace radio_detail;
  bool got = false;
  portENTER_CRITICAL(&mux);
  if (tail != head) { out = ring[tail]; tail = (tail + 1) % kRing; got = true; }
  portEXIT_CRITICAL(&mux);
  return got;
}

// Counts packets per 100 ms slot over the last second -> loss and average RSSI.
class LinkStats {
 public:
  void on_packet(int8_t rssi) {
    if (rssi > -127) { sum_ += rssi; n_rssi_++; }
    got_++;
  }
  // call every 100 ms; expected = packets the other side sends per 100 ms
  void tick(int expected) {
    slots_[i_] = got_; i_ = (i_ + 1) % 10; if (filled_ < 10) filled_++;
    tick_rssi_ = n_rssi_ ? (float)sum_ / n_rssi_ : NAN;
    got_ = 0; sum_ = 0; n_rssi_ = 0;
    int tot = 0; for (int k = 0; k < filled_; k++) tot += slots_[k];
    float exp_tot = (float)expected * filled_;
    loss_ = exp_tot > 0 ? 1.0f - tot / exp_tot : 0;
    if (loss_ < 0) loss_ = 0;
  }
  float rssi() const { return tick_rssi_; }   // NAN if no packet this tick
  float loss() const { return loss_; }
 private:
  int slots_[10] = {0};
  int i_ = 0, filled_ = 0, got_ = 0, n_rssi_ = 0;
  long sum_ = 0;
  float tick_rssi_ = NAN, loss_ = 1;
};

}  // namespace lg
#endif
