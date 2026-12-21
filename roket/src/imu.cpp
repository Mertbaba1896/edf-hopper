#include "imu.h"
#include <Wire.h>
#include <math.h>
#include "config.h"

namespace {
constexpr uint8_t MPU_ADDR = 0x68;
constexpr float GYRO_LSB_PER_DPS = 65.5f;  // ±500 °/s ayarında
constexpr float ACC_LSB_PER_G = 4096.0f;   // ±8 g ayarında
constexpr float RAD2DEG = 57.2957795f;
}  // namespace

bool Imu::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Imu::begin() {
  if (!writeReg(0x6B, 0x00)) return false;  // uykudan uyandır
  delay(50);
  writeReg(0x1A, 0x03);  // dijital filtre ~44 Hz (motor titreşimini azaltır)
  writeReg(0x1B, 0x08);  // jiroskop ±500 °/s
  writeReg(0x1C, 0x10);  // ivmeölçer ±8 g
  return true;
}

bool Imu::readRaw(int16_t* ax, int16_t* ay, int16_t* az,
                  int16_t* gx, int16_t* gy, int16_t* gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  *ax = (int16_t)(b[0] << 8 | b[1]);
  *ay = (int16_t)(b[2] << 8 | b[3]);
  *az = (int16_t)(b[4] << 8 | b[5]);
  // b[6], b[7] = sıcaklık, kullanmıyoruz
  *gx = (int16_t)(b[8] << 8 | b[9]);
  *gy = (int16_t)(b[10] << 8 | b[11]);
  *gz = (int16_t)(b[12] << 8 | b[13]);
  return true;
}

void Imu::calibrateGyro(int samples) {
  // Hareketsiz dururken jiroskobun gösterdiği küçük hatayı ölçüp çıkarıyoruz.
  double sx = 0, sy = 0, sz = 0;
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
      sx += gx; sy += gy; sz += gz; ok++;
    }
    delay(2);
  }
  if (ok > 0) {
    gx_off_ = sx / ok; gy_off_ = sy / ok; gz_off_ = sz / ok;
  }
}

bool Imu::update(float dt, bool use_accel) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readRaw(&ax, &ay, &az, &gx, &gy, &gz)) return false;

  // Dönme hızları (derece/saniye)
  // İşaretler öyle seçildi ki: burun +X'e yatınca pitch artı, +Y'ye yatınca roll artı.
  float roll_rate  = -(gx - gx_off_) / GYRO_LSB_PER_DPS;
  float pitch_rate = (gy - gy_off_) / GYRO_LSB_PER_DPS;
  float yaw_rate   = (gz - gz_off_) / GYRO_LSB_PER_DPS;

  // İvmeölçerden yerçekimine göre açı (yavaş ama kaymaz)
  float fx = ax, fy = ay, fz = az;
  float acc_pitch = atan2f(-fx, sqrtf(fy * fy + fz * fz)) * RAD2DEG;
  float acc_roll  = atan2f(-fy, fz) * RAD2DEG;

  if (first_) {
    att_.pitch_deg = acc_pitch;
    att_.roll_deg = acc_roll;
    first_ = false;
  } else if (!use_accel) {
    // Uçuşta: ivmeölçer motor itkisinden yanılır, sadece jiroskobu topla.
    att_.pitch_deg += pitch_rate * dt;
    att_.roll_deg  += roll_rate * dt;
  } else {
    // Tamamlayıcı filtre: jiroskop (hızlı ama kayar) + ivmeölçer (yavaş ama kaymaz)
    const float a = COMPLEMENTARY_ALPHA;
    att_.pitch_deg = a * (att_.pitch_deg + pitch_rate * dt) + (1 - a) * acc_pitch;
    att_.roll_deg  = a * (att_.roll_deg  + roll_rate  * dt) + (1 - a) * acc_roll;
  }
  att_.pitch_rate = pitch_rate;
  att_.roll_rate = roll_rate;
  att_.yaw_rate = yaw_rate;
  att_.acc_z_g = fz / ACC_LSB_PER_G;
  att_.acc_norm_g = sqrtf(fx * fx + fy * fy + fz * fz) / ACC_LSB_PER_G;
  return true;
}
