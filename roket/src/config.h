// ===================== AYARLAR =====================
// Bütün ayarlanabilir değerler burada. Kodun geri kalanına dokunman gerekmez.
#pragma once

// ---------- Pinler (klasik ESP32 DevKit için) ----------
// I2C: MPU6050 ve VL53L1X aynı iki kabloya bağlanır.
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;

// Kanatçık servoları. GPIO 12'yi kullanma: açılışta karta sorun çıkarabilir.
//   Servo A ve C: havayı X yönünde saptıran iki karşılıklı kanatçık (pitch)
//   Servo B ve D: havayı Y yönünde saptıran iki karşılıklı kanatçık (roll)
//   Dördü birlikte kendi ekseni etrafında dönmeyi (yaw) de engeller.
constexpr int PIN_SERVO[4] = {25, 26, 27, 14};  // A, B, C, D

// ESC'nin sinyal kablosu (motor sürücü)
constexpr int PIN_ESC = 33;

// ---------- Servo ayarları ----------
// Kanatçık tam düzken servoya giden sinyal (mikrosaniye). Her servo için
// kanatçık tam düz durana kadar bu sayıları ayarla.
constexpr int SERVO_CENTER_US[4] = {1500, 1500, 1500, 1500};

// Servo ters yöne düzeltiyorsa o servonun değerini -1 yap.
constexpr int SERVO_DIR[4] = {1, 1, 1, 1};

// MG90S için yaklaşık: 1 derece = 10 mikrosaniye
constexpr float SERVO_US_PER_DEG = 10.0f;

// Kanatçıkların en fazla kaç derece döneceği. Fazlası havayı keser, itki düşer.
constexpr float MAX_VANE_DEG = 20.0f;

// ---------- Kontrol (PID) ----------
// Başlangıç değerleri. Ayar yöntemi README'de anlatılıyor.
// Çıkış birimi: kanatçık açısı (derece)
constexpr float PITCH_KP = 1.2f, PITCH_KI = 0.3f, PITCH_KD = 0.15f;
constexpr float ROLL_KP  = 1.2f, ROLL_KI  = 0.3f, ROLL_KD  = 0.15f;
constexpr float YAW_KP   = 0.10f;  // kendi ekseni etrafında dönmeyi frenler

// İntegral birikiminin sınırı (derece)
constexpr float I_LIMIT = 8.0f;

// ---------- Döngü ----------
constexpr int LOOP_HZ = 250;           // kontrol döngüsü saniyede 250 kez
constexpr float COMPLEMENTARY_ALPHA = 0.98f;  // jiroskopa ne kadar güvenilsin
// Gaz bundan yüksekken ivmeölçer kullanılmaz, eğim sadece jiroskoptan hesaplanır.
// Neden: motor itki üretirken ivmeölçer itkiyi "aşağı" sanır ve roket yatmış olsa
// bile eğimi sıfır gösterir (sim/ klasöründeki simülasyon bunu gösteriyor).
constexpr int ACCEL_OFF_THROTTLE = 300;

// ---------- Güvenlik ----------
constexpr uint32_t LINK_TIMEOUT_MS = 200;   // bu kadar sinyal gelmezse motor kesilir
constexpr float ARM_MAX_TILT_DEG   = 15.0f; // bundan fazla eğikken motor çalışmaz
constexpr float CRASH_TILT_DEG     = 45.0f; // uçuşta bundan fazla yatarsa motor kesilir
constexpr int   ARM_MAX_THROTTLE   = 50;    // gaz %5'in üstündeyse motor çalışmaz (0..1000)

// ESC sinyal aralığı
constexpr int ESC_MIN_US = 1000;
constexpr int ESC_MAX_US = 2000;

// Test aşamasında gazı sınırlamak için (0..1000). Önce düşük tut!
constexpr int THROTTLE_LIMIT = 700;
