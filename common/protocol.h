// Roket ile kumanda arasındaki ESP-NOW mesajları.
// Bu dosya iki projede de ortak kullanılır.
#pragma once
#include <stdint.h>

// Başka cihazlardan gelen mesajları ayırt etmek için sabit "imza" ("ROKT").
constexpr uint32_t PROTO_MAGIC = 0x524F4B54;

// İki ESP32'nin de aynı Wi-Fi kanalında olması gerekir.
constexpr uint8_t WIFI_CHANNEL = 1;

// Kumanda -> Roket (saniyede 50 kez gönderilir)
struct __attribute__((packed)) ControlPacket {
  uint32_t magic;     // PROTO_MAGIC olmalı
  uint32_t seq;       // her pakette 1 artar
  uint8_t  armed;     // 1 = motor çalışabilir, 0 = motor KAPALI
  uint16_t throttle;  // gaz: 0..1000 (yükseklik modunda: hedef yükseklik oranı)
  uint8_t  alt_mode;  // 1 = yükseklik tutma modu, 0 = elle gaz
};

// Roketin durumları
enum RocketState : uint8_t {
  STATE_DISARMED = 0,  // motor kapalı, güvenli
  STATE_ARMED    = 1,  // motor çalışıyor / çalışabilir
  STATE_FAILSAFE = 2,  // bir sorun oldu, motor kesildi
};

// Roket -> Kumanda (saniyede 10 kez gönderilir)
struct __attribute__((packed)) StatusPacket {
  uint32_t magic;
  uint32_t seq;
  uint8_t  state;       // RocketState
  uint8_t  reason;      // failsafe nedeni (FailReason)
  int16_t  pitch_cdeg;  // eğim, derecenin 100 katı
  int16_t  roll_cdeg;
  uint16_t height_mm;   // yere uzaklık (0 = ölçüm yok)
  uint8_t  alt_mode;    // 1 = yükseklik tutma modunda uçuyor
  uint16_t target_mm;   // yükseklik modunda hedef yükseklik
};

enum FailReason : uint8_t {
  FAIL_NONE       = 0,
  FAIL_LINK_LOST  = 1,  // kumanda sinyali kesildi
  FAIL_TILT       = 2,  // roket çok fazla yattı
  FAIL_IMU        = 3,  // sensör okunamadı
  FAIL_TOF        = 4,  // yükseklik modunda mesafe sensörü kayboldu
};
