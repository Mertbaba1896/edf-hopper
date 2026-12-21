#include "radio.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

namespace {
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
ControlPacket g_last{};
uint32_t g_last_ms = 0;
bool g_has = false;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void handle(const uint8_t* data, int len) {
  if (len != (int)sizeof(ControlPacket)) return;
  ControlPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != PROTO_MAGIC) return;  // bizim kumandamız değil
  portENTER_CRITICAL(&g_mux);
  g_last = p;
  g_last_ms = millis();
  g_has = true;
  portEXIT_CRITICAL(&g_mux);
}

// Arduino-ESP32 sürüm 3 ile callback imzası değişti; ikisini de destekliyoruz.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t*, const uint8_t* data, int len) { handle(data, len); }
#else
void onRecv(const uint8_t*, const uint8_t* data, int len) { handle(data, len); }
#endif
}  // namespace

namespace radio {

bool begin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

bool latest(ControlPacket* out, uint32_t* age_ms) {
  portENTER_CRITICAL(&g_mux);
  bool has = g_has;
  *out = g_last;
  uint32_t t = g_last_ms;
  portEXIT_CRITICAL(&g_mux);
  *age_ms = has ? (millis() - t) : UINT32_MAX;
  return has;
}

void sendStatus(const StatusPacket& st) {
  esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&st), sizeof(st));
}

}  // namespace radio
