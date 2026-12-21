// EDF Hopper - Kumanda
//
// Parçalar:
//   - ARM anahtarı (aç/kapa switch): açıkken motor çalışabilir
//   - KILL düğmesi (büyük kırmızı buton): basınca motor anında kesilir
//   - MODE anahtarı (aç/kapa switch): açıkken YÜKSEKLİK TUTMA modu
//   - Gaz potansiyometresi (10k): elle modda motor gücü,
//     yükseklik modunda hedef yükseklik (en alt = in, en üst = 1,5 m)
//   - LED: roketle bağlantı durumu
//
// Mod, ARM anahtarını açtığın anda seçilir. Uçarken MODE'u değiştirmek etkisizdir.
//
// Güvenlik: Kumanda saniyede 50 paket gönderir. Roket 0,2 saniye paket
// alamazsa (pil bitti, menzil dışı, kablo koptu) motoru kendisi keser.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

#include "protocol.h"

// ---------- Pinler ----------
constexpr int PIN_ARM_SWITCH = 32;  // diğer ucu GND'ye. Kapalı devre = ARM
constexpr int PIN_KILL_BTN   = 27;  // diğer ucu GND'ye
constexpr int PIN_MODE_SWITCH = 33; // diğer ucu GND'ye. Kapalı devre = YÜKSEKLİK modu
constexpr int PIN_THROTTLE   = 34;  // potun orta bacağı. Kenarlar 3.3V ve GND
constexpr int PIN_LED        = 2;   // çoğu kartta dahili LED

constexpr int SEND_HZ = 50;
constexpr int THROTTLE_DEADBAND = 30;  // potun en altında titreşimi yok say

namespace {
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
StatusPacket g_status{};
uint32_t g_status_ms = 0;
bool g_has_status = false;

uint32_t seq = 0;
bool killed = false;

void handle(const uint8_t* data, int len) {
  if (len != (int)sizeof(StatusPacket)) return;
  StatusPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != PROTO_MAGIC) return;
  portENTER_CRITICAL(&g_mux);
  g_status = p;
  g_status_ms = millis();
  g_has_status = true;
  portEXIT_CRITICAL(&g_mux);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t*, const uint8_t* data, int len) { handle(data, len); }
#else
void onRecv(const uint8_t*, const uint8_t* data, int len) { handle(data, len); }
#endif

int readThrottle() {
  // Gürültüyü azaltmak için 4 ölçümün ortalaması
  int sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(PIN_THROTTLE);
  int raw = sum / 4;  // 0..4095
  int t = map(raw, 0, 4095, 0, 1000);
  if (t < THROTTLE_DEADBAND) t = 0;
  return constrain(t, 0, 1000);
}

const char* stateName(uint8_t s) {
  switch (s) {
    case STATE_DISARMED: return "KAPALI";
    case STATE_ARMED:    return "ARMED";
    case STATE_FAILSAFE: return "FAILSAFE";
    default:             return "?";
  }
}
}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(PIN_ARM_SWITCH, INPUT_PULLUP);
  pinMode(PIN_KILL_BTN, INPUT_PULLUP);
  pinMode(PIN_MODE_SWITCH, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  analogReadResolution(12);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    while (true) { Serial.println("HATA: ESP-NOW baslatilamadi"); delay(1000); }
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.println("\n=== Kumanda hazir ===");
}

void loop() {
  static uint32_t last_send = 0;
  static uint32_t last_print = 0;

  bool arm_switch = digitalRead(PIN_ARM_SWITCH) == LOW;
  bool alt_switch = digitalRead(PIN_MODE_SWITCH) == LOW;
  if (digitalRead(PIN_KILL_BTN) == LOW) killed = true;
  if (!arm_switch) killed = false;  // KILL'den çıkmak için ARM'ı kapatıp aç

  if (millis() - last_send >= 1000 / SEND_HZ) {
    last_send = millis();
    ControlPacket p{};
    p.magic = PROTO_MAGIC;
    p.seq = seq++;
    p.armed = (arm_switch && !killed) ? 1 : 0;
    p.throttle = p.armed ? readThrottle() : 0;
    p.alt_mode = alt_switch ? 1 : 0;
    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&p), sizeof(p));
  }

  portENTER_CRITICAL(&g_mux);
  StatusPacket st = g_status;
  bool has = g_has_status;
  uint32_t age = millis() - g_status_ms;
  portEXIT_CRITICAL(&g_mux);
  bool connected = has && age < 500;

  // LED: bağlantı yok = sönük, bağlı = yanık, roket ARMED = hızlı yanıp söner
  if (!connected) {
    digitalWrite(PIN_LED, LOW);
  } else if (st.state == STATE_ARMED) {
    digitalWrite(PIN_LED, (millis() / 100) % 2);
  } else {
    digitalWrite(PIN_LED, HIGH);
  }

  if (millis() - last_print >= 200) {
    last_print = millis();
    if (connected) {
      Serial.printf("Roket: %s neden:%d pitch:%.1f roll:%.1f yukseklik:%umm",
                    stateName(st.state), st.reason, st.pitch_cdeg / 100.0f,
                    st.roll_cdeg / 100.0f, st.height_mm);
      if (st.state == STATE_ARMED && st.alt_mode) Serial.printf(" hedef:%umm", st.target_mm);
      Serial.printf(" | ARM:%d KILL:%d MOD:%s pot:%d\n", arm_switch, killed,
                    alt_switch ? "YUKSEKLIK" : "ELLE", readThrottle());
    } else {
      Serial.printf("Roket baglantisi YOK | ARM:%d KILL:%d MOD:%s pot:%d\n",
                    arm_switch, killed, alt_switch ? "YUKSEKLIK" : "ELLE", readThrottle());
    }
  }
}
