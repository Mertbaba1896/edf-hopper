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

// ---------- Yükseklik tutma (kumandada MODE anahtarı açıkken) ----------
// Roketin havada asılı kaldığı gaz. Bağlı testte ölç: gazı yavaşça artır,
// roket ağırlığını tam taşıdığı anda kumanda ekranındaki gazı buraya yaz.
// Tam doğru olmasa da olur, kod uçarken kendisi düzeltir (integral).
constexpr int HOVER_THROTTLE = 600;

// Yükseklik PID'i. Çıkış birimi: gaz (0..1000), hata birimi: metre.
constexpr float ALT_KP = 350.0f, ALT_KI = 150.0f, ALT_KD = 250.0f;
constexpr float ALT_I_LIMIT = 200.0f;

constexpr float ALT_MAX_M = 1.5f;          // pot en üstteyken hedef yükseklik
constexpr float ALT_CLIMB_RATE = 0.5f;     // m/s, en hızlı yükselme
constexpr float ALT_DESCENT_RATE = 0.25f;  // m/s, en hızlı alçalma
constexpr float ALT_SLOW_HEIGHT = 0.20f;   // bu yüksekliğin altında...
constexpr float ALT_SLOW_RATE = 0.08f;     // ...bu kadar yavaş alçal (yumuşak iniş)
constexpr float ALT_LAND_PILOT_M = 0.05f;    // pot bunun altındaysa: in
constexpr float ALT_TAKEOFF_PILOT_M = 0.10f; // yerdeyken pot bunun üstüne çıkınca: kalk

// İniş algılama: sensör art arda ALT_GROUND_SAMPLES kez ALT_GROUND_M'den alçak
// ölçerse roket yerde sayılır ve motor durur.
constexpr float ALT_GROUND_M = 0.012f;
constexpr int   ALT_GROUND_SAMPLES = 3;

// Roket yerde dik dururken VL53L1X'in okuduğu mesafe (mm). imu_test modunda
// "tof_mm" değerine bakıp buraya yaz. YANLIŞ OLURSA İNİŞ ALGILANMAZ!
constexpr int TOF_GROUND_OFFSET_MM = 0;

// Yükseklik tahmini: her mesafe ölçümünde tahminin ne kadar düzeltileceği.
// Büyük = sensöre daha çok güven (daha gürültülü), küçük = ivmeölçere daha çok güven.
constexpr float ALT_EST_ALPHA = 0.35f, ALT_EST_BETA = 0.10f;

// Sensör bu kadar süre ölçüm veremezse "kör iniş" başlar: düşüş hızı
// ivmeölçerden hesaplanır ve roket sabit hızla alçalır.
constexpr uint32_t ALT_SENSOR_TIMEOUT_MS = 200;
constexpr float ALT_BLIND_RATE = 0.25f;     // m/s, kör inişte alçalma hızı
constexpr float ALT_BLIND_KP = 150.0f, ALT_BLIND_KI = 120.0f;  // hız kontrolü
// Kör iniş süresi = (son yükseklik + yükselirken bozulduysa ekstra yol) / ALT_BLIND_RATE
// + bu kadar pay (s). Süre dolunca motor kesilir.
constexpr float ALT_BLIND_EXTRA_S = 3.5f;
