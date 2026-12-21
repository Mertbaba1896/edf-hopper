// Yükseklik tutma (altitude hold)
//
// Kumandadaki MODE anahtarı açıkken gaz potansiyometresi artık motor gücünü değil,
// HEDEF YÜKSEKLİĞİ belirler: pot en altta = in, en üstte = ALT_MAX_M.
// Gerekli gazı roket kendisi hesaplar.
//
// Bu dosyadaki mantığın birebir Python kopyası sim/inis_simulasyonu.py içinde.
// Burayı değiştirirsen simülasyonu da güncelle.
#pragma once
#include <Arduino.h>
#include "config.h"

// ---------------------------------------------------------------------------
// Yükseklik tahmini: VL53L1X + ivmeölçer
// ---------------------------------------------------------------------------
// Mesafe sensörü saniyede ~30 ölçüm yapar ve gürültülüdür; ondan hesaplanan hız
// gecikmeli olur. İvmeölçer saniyede 250 kez ölçer ama tek başına zamanla kayar.
// İkisini birleştiriyoruz: ivmeölçerle ileriye tahmin, mesafe sensörüyle düzeltme.
class HeightEstimator {
 public:
  // Her kontrol döngüsünde çağrılır. acc_vert: dikey ivme (m/s², yukarı artı)
  void predict(float acc_vert, float dt) {
    if (!valid_) return;
    height_m_ += vz_ * dt;
    vz_ += acc_vert * dt;
  }

  // Yeni bir mesafe ölçümü geldiğinde çağrılır.
  //   raw_mm  : sensörün okuduğu mesafe
  //   tilt_cos: roket yatıkken sensör eğik ölçer; cos(eğim) ile düzeltiyoruz
  void addSample(uint16_t raw_mm, float tilt_cos, uint32_t now_ms) {
    float h = (float(raw_mm) - TOF_GROUND_OFFSET_MM) / 1000.0f * tilt_cos;
    float dt = (now_ms - last_ms_) / 1000.0f;
    if (!valid_ || dt > 0.5f) {
      height_m_ = h;  // ilk ölçüm ya da uzun aradan sonra: direkt kabul et
      vz_ = 0;
    } else if (dt > 0.005f) {
      float r = h - height_m_;          // tahmin ile ölçüm arasındaki fark
      height_m_ += ALT_EST_ALPHA * r;
      vz_ += ALT_EST_BETA / dt * r;
    }
    last_ms_ = now_ms;
    valid_ = true;
    // İniş algılama ham ölçüme bakar (tahmine değil)
    ground_count_ = (h < ALT_GROUND_M) ? min(ground_count_ + 1, 100) : 0;
  }

  // Sensörden yakın zamanda geçerli ölçüm geldi mi?
  bool fresh(uint32_t now_ms) const {
    return valid_ && (now_ms - last_ms_) < ALT_SENSOR_TIMEOUT_MS;
  }

  float height() const { return height_m_; }
  float vz() const { return vz_; }
  // Art arda ALT_GROUND_SAMPLES ölçüm "yerdeyim" dediyse
  bool onGround() const { return ground_count_ >= ALT_GROUND_SAMPLES; }

 private:
  float height_m_ = 0, vz_ = 0;
  uint32_t last_ms_ = 0;
  bool valid_ = false;
  int ground_count_ = 0;
};

// ---------------------------------------------------------------------------
// Yükseklik kontrolü: hedef yükseklik -> gaz
// ---------------------------------------------------------------------------
class AltHold {
 public:
  void reset() {
    target_m_ = 0;
    integral_ = 0;
    landed_ = true;
  }

  // pilot_m: kumandanın istediği yükseklik (m). Dönüş: gaz (0..1000)
  float update(float pilot_m, const HeightEstimator& h, float dt) {
    const bool want_land = pilot_m < ALT_LAND_PILOT_M;

    if (landed_) {
      // Yerdeyiz: pilot pot'u yeterince kaldırınca kalk.
      if (pilot_m < ALT_TAKEOFF_PILOT_M) return 0;
      landed_ = false;
      target_m_ = h.height();
      integral_ = 0;
    }

    // Hedefi birden değil, yumuşakça değiştir (rampa).
    float goal = want_land ? -0.05f : min(pilot_m, ALT_MAX_M);  // inerken biraz "yerin altını" hedefle
    float down_rate = (target_m_ < ALT_SLOW_HEIGHT) ? ALT_SLOW_RATE : ALT_DESCENT_RATE;
    if (goal > target_m_) {
      target_m_ = min(goal, target_m_ + ALT_CLIMB_RATE * dt);
    } else {
      target_m_ = max(goal, target_m_ - down_rate * dt);
    }

    // İniş algılama: inmek istiyoruz, hedef yere yakın ve sensör birkaç kez "yerdeyim" dedi.
    if (want_land && target_m_ < 0.10f && h.onGround()) {
      landed_ = true;
      integral_ = 0;
      return 0;
    }

    float err = target_m_ - h.height();
    if (h.height() > 0.03f) {  // integral sadece havadayken birikir
      integral_ += err * ALT_KI * dt;
      integral_ = constrain(integral_, -ALT_I_LIMIT, ALT_I_LIMIT);
    }
    return HOVER_THROTTLE + ALT_KP * err + integral_ - ALT_KD * h.vz();
  }

  // Sensör kaybolursa kontrollü iniş için: şu ana kadar öğrenilen "havada durma" gazı
  float learnedHover() const { return HOVER_THROTTLE + integral_; }
  // Kör inişten sonra sensör geri gelirse: hedefi roketin olduğu yere çek ki
  // roket birden eski hedefe zıplamasın.
  void resyncTarget(float height_m) { target_m_ = height_m; }

  bool landed() const { return landed_; }
  float target() const { return target_m_; }

 private:
  float target_m_ = 0;
  float integral_ = 0;
  bool landed_ = true;
};

// ---------------------------------------------------------------------------
// Kör iniş: mesafe sensörü uçuşta kaybolursa
// ---------------------------------------------------------------------------
// Yüksekliği artık bilmiyoruz ama son ölçülen yüksekliği ve hızı biliyoruz.
// Dikey hızı ivmeölçerden hesaplayıp (integral alarak) roketi sabit
// ALT_BLIND_RATE hızıyla indiriyoruz. Yere ne zaman değeceğimizi göremediğimiz
// için süre sınırı koyuyoruz: süre dolunca motor kesilir.
class BlindDescent {
 public:
  void start(float last_height_m, float last_vz, float hover_throttle, uint32_t now_ms) {
    vz_ = last_vz;
    hover_ = hover_throttle;
    integral_ = 0;
    // Sensör roket yükselirken bozulduysa roket bir süre daha yükselir: payını ekle.
    float worst_h = max(last_height_m, 0.0f) + max(last_vz, 0.0f) * 1.0f;
    float secs = worst_h / ALT_BLIND_RATE + ALT_BLIND_EXTRA_S;
    deadline_ms_ = now_ms + (uint32_t)(secs * 1000.0f);
  }

  // acc_vert: yerçekimi çıkarılmış dikey ivme (m/s², yukarı artı)
  float update(float acc_vert, float dt) {
    vz_ += acc_vert * dt;
    float err = -ALT_BLIND_RATE - vz_;
    integral_ += err * ALT_BLIND_KI * dt;
    integral_ = constrain(integral_, -ALT_I_LIMIT, ALT_I_LIMIT);
    return hover_ + ALT_BLIND_KP * err + integral_;
  }

  bool expired(uint32_t now_ms) const { return (int32_t)(now_ms - deadline_ms_) >= 0; }

 private:
  float vz_ = 0, hover_ = 0, integral_ = 0;
  uint32_t deadline_ms_ = 0;
};
