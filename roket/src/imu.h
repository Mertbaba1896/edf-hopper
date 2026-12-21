// MPU6050 sensöründen eğim açılarını hesaplar.
// Sensörün Z ekseni roketin burnuna doğru (yukarı) bakacak şekilde monte edilmeli.
#pragma once
#include <Arduino.h>

struct Attitude {
  float pitch_deg;  // X yönüne eğilme
  float roll_deg;   // Y yönüne eğilme
  float pitch_rate; // derece/saniye
  float roll_rate;
  float yaw_rate;   // kendi ekseni etrafında dönme hızı
  float acc_z_g;    // burun yönündeki ivme (g). Dururken ~1, yerçekimi dahil
  float acc_norm_g; // toplam ivme büyüklüğü (g). Dururken eğimden bağımsız ~1
};

class Imu {
 public:
  bool begin();
  void calibrateGyro(int samples = 500);  // açılışta roket HAREKETSİZ olmalı
  // use_accel=false: sadece jiroskop (motor itki üretirken kullanılır)
  bool update(float dt, bool use_accel = true);  // false = sensör okunamadı
  const Attitude& attitude() const { return att_; }

 private:
  bool readRaw(int16_t* ax, int16_t* ay, int16_t* az,
               int16_t* gx, int16_t* gy, int16_t* gz);
  bool writeReg(uint8_t reg, uint8_t value);

  float gx_off_ = 0, gy_off_ = 0, gz_off_ = 0;
  bool first_ = true;
  Attitude att_{};
};
