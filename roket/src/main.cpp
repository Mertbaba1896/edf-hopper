// EDF Hopper - uçuş bilgisayarı
// Hangi modun derleneceği platformio.ini'den seçilir:
//   MODE_IMU_TEST   -> sadece açıları yazdırır
//   MODE_SERVO_TEST -> kanatçıklar eğime tepki verir, motor yok
//   MODE_FLIGHT     -> tam sistem

#include <Arduino.h>
#include <ESP32Servo.h>
#include <VL53L1X.h>
#include <Wire.h>

#include "config.h"
#include "imu.h"
#include "pid.h"
#include "protocol.h"

#if defined(MODE_FLIGHT)
#include "radio.h"
#endif

#if !defined(MODE_IMU_TEST) && !defined(MODE_SERVO_TEST) && !defined(MODE_FLIGHT)
#error "Bir mod seçilmeli: imu_test, servo_test veya flight"
#endif

namespace {

Imu imu;
VL53L1X tof;
bool tof_ok = false;
uint16_t height_mm = 0;

Servo servos[4];
Pid pitch_pid(PITCH_KP, PITCH_KI, PITCH_KD, I_LIMIT);
Pid roll_pid(ROLL_KP, ROLL_KI, ROLL_KD, I_LIMIT);

float vane_deg[4] = {0, 0, 0, 0};

#if defined(MODE_FLIGHT)
Servo esc;
RocketState state = STATE_DISARMED;
FailReason fail_reason = FAIL_NONE;
bool need_arm_reset = true;  // açılışta kumanda ARM konumundaysa önce kapatılmalı
int motor_throttle = 0;      // 0..1000
uint32_t status_seq = 0;
#endif

// ---------------------------------------------------------------------------

void stopForever(const char* msg) {
  // Kritik bir hata: motor kapalı, sürekli mesaj yaz.
  while (true) {
    Serial.println(msg);
    delay(1000);
  }
}

void writeServos() {
  for (int i = 0; i < 4; i++) {
    float d = constrain(vane_deg[i], -MAX_VANE_DEG, MAX_VANE_DEG);
    int us = SERVO_CENTER_US[i] + (int)(SERVO_DIR[i] * d * SERVO_US_PER_DEG);
    servos[i].writeMicroseconds(us);
  }
}

void centerServos() {
  for (float& v : vane_deg) v = 0;
  writeServos();
}

// Eğim hatasını kanatçık açılarına çevirir.
// pitch artı (burun +X'e yatmış) -> hava -X'e üflenir -> kuyruk +X'e itilir -> burun düzelir
void computeControl(const Attitude& a, float dt, bool integrate) {
  float u_pitch = pitch_pid.update(-a.pitch_deg, a.pitch_rate, dt, integrate);
  float u_roll  = roll_pid.update(-a.roll_deg, a.roll_rate, dt, integrate);
  float u_yaw   = -YAW_KP * a.yaw_rate;

  // Karıştırıcı (mixer): karşılıklı kanatçıklar aynı yöne dönerse roketi iter,
  // ters yöne dönerse roketi kendi ekseni etrafında çevirir.
  vane_deg[0] = u_pitch + u_yaw;  // A
  vane_deg[2] = u_pitch - u_yaw;  // C
  vane_deg[1] = u_roll + u_yaw;   // B
  vane_deg[3] = u_roll - u_yaw;   // D
}

void readHeight() {
  if (tof_ok && tof.dataReady()) {
    uint16_t mm = tof.read(false);
    height_mm = (tof.ranging_data.range_status == VL53L1X::RangeValid) ? mm : 0;
  }
}

#if defined(MODE_FLIGHT)
void setMotor(int throttle) {
  motor_throttle = constrain(throttle, 0, THROTTLE_LIMIT);
  esc.writeMicroseconds(map(motor_throttle, 0, 1000, ESC_MIN_US, ESC_MAX_US));
}

void failsafe(FailReason why) {
  setMotor(0);
  if (state != STATE_FAILSAFE) {
    Serial.printf("!!! FAILSAFE: neden=%d, motor kesildi\n", why);
  }
  state = STATE_FAILSAFE;
  fail_reason = why;
  need_arm_reset = true;
}

void updateStateMachine(const Attitude& a) {
  ControlPacket cmd;
  uint32_t age_ms;
  bool has = radio::latest(&cmd, &age_ms);
  bool link_ok = has && age_ms < LINK_TIMEOUT_MS;
  float tilt = max(fabsf(a.pitch_deg), fabsf(a.roll_deg));

  // Kumanda ARM anahtarını kapattıysa her şeyi sıfırla.
  if (link_ok && !cmd.armed) {
    if (state != STATE_DISARMED) Serial.println("Motor kapatildi (DISARMED)");
    state = STATE_DISARMED;
    fail_reason = FAIL_NONE;
    need_arm_reset = false;
  }

  switch (state) {
    case STATE_DISARMED:
      setMotor(0);
      if (link_ok && cmd.armed && !need_arm_reset) {
        if (cmd.throttle > ARM_MAX_THROTTLE) {
          Serial.println("ARM reddedildi: once gazi sifira indir");
          need_arm_reset = true;
        } else if (tilt > ARM_MAX_TILT_DEG) {
          Serial.println("ARM reddedildi: roket dik degil");
          need_arm_reset = true;
        } else {
          Serial.println("ARMED - motor calisabilir!");
          pitch_pid.reset();
          roll_pid.reset();
          state = STATE_ARMED;
        }
      }
      break;

    case STATE_ARMED:
      if (!link_ok) {
        failsafe(FAIL_LINK_LOST);
      } else if (tilt > CRASH_TILT_DEG) {
        failsafe(FAIL_TILT);
      } else {
        setMotor(cmd.throttle);
      }
      break;

    case STATE_FAILSAFE:
      setMotor(0);  // ARM anahtarı kapatılıp açılana kadar burada kalır
      break;
  }
}

void sendStatus(const Attitude& a) {
  StatusPacket st{};
  st.magic = PROTO_MAGIC;
  st.seq = status_seq++;
  st.state = state;
  st.reason = fail_reason;
  st.pitch_cdeg = (int16_t)(a.pitch_deg * 100);
  st.roll_cdeg = (int16_t)(a.roll_deg * 100);
  st.height_mm = height_mm;
  radio::sendStatus(st);
}
#endif

}  // namespace

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== EDF Hopper ===");

#if defined(MODE_FLIGHT)
  // ESC'ye hemen "motor kapalı" sinyali ver ki kendi kendine çalışmasın.
  esc.attach(PIN_ESC, ESC_MIN_US, ESC_MAX_US);
  setMotor(0);
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!imu.begin()) stopForever("HATA: MPU6050 bulunamadi. Kablolari kontrol et.");

  Serial.println("Jiroskop kalibre ediliyor, roketi KIPIRDATMA...");
  imu.calibrateGyro();
  Serial.println("Kalibrasyon tamam.");

  tof.setTimeout(50);
  tof_ok = tof.init();
  if (tof_ok) {
    tof.setDistanceMode(VL53L1X::Long);
    tof.setMeasurementTimingBudget(33000);
    tof.startContinuous(33);
    Serial.println("VL53L1X hazir.");
  } else {
    Serial.println("Uyari: VL53L1X bulunamadi, yukseklik olculmeyecek.");
  }

#if !defined(MODE_IMU_TEST)
  for (int i = 0; i < 4; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(PIN_SERVO[i], 500, 2500);
  }
  centerServos();
#endif

#if defined(MODE_FLIGHT)
  if (!radio::begin()) stopForever("HATA: ESP-NOW baslatilamadi.");
  Serial.println("Kumanda bekleniyor. ARM anahtari KAPALI olmali.");
#endif
}

void loop() {
  static uint32_t last_us = micros();
  static uint32_t last_print_ms = 0;
#if defined(MODE_FLIGHT)
  static uint32_t last_status_ms = 0;
#endif
  const uint32_t period_us = 1000000UL / LOOP_HZ;

  // Döngüyü sabit hızda çalıştır.
  uint32_t now_us = micros();
  if (now_us - last_us < period_us) return;
  float dt = (now_us - last_us) * 1e-6f;
  last_us = now_us;

#if defined(MODE_FLIGHT)
  bool flying = state == STATE_ARMED && motor_throttle > ACCEL_OFF_THROTTLE;
#else
  bool flying = false;
#endif
  if (!imu.update(dt, !flying)) {
#if defined(MODE_FLIGHT)
    failsafe(FAIL_IMU);
#endif
    return;
  }
  const Attitude& a = imu.attitude();
  readHeight();

#if defined(MODE_SERVO_TEST)
  computeControl(a, dt, false);
  writeServos();
#elif defined(MODE_FLIGHT)
  updateStateMachine(a);
  if (state == STATE_ARMED) {
    // İntegrali sadece roket gerçekten itki üretirken biriktir.
    computeControl(a, dt, flying);
    writeServos();
  } else {
    centerServos();
  }
  if (millis() - last_status_ms >= 100) {
    last_status_ms = millis();
    sendStatus(a);
  }
#endif

  // Seri port çıktısı (saniyede 20 kez). Arduino IDE'nin "Serial Plotter"ı ile
  // grafik olarak da görebilirsin.
  if (millis() - last_print_ms >= 50) {
    last_print_ms = millis();
    Serial.printf("pitch:%.1f roll:%.1f yawrate:%.0f height_mm:%u",
                  a.pitch_deg, a.roll_deg, a.yaw_rate, height_mm);
#if !defined(MODE_IMU_TEST)
    Serial.printf(" A:%.1f B:%.1f C:%.1f D:%.1f",
                  vane_deg[0], vane_deg[1], vane_deg[2], vane_deg[3]);
#endif
#if defined(MODE_FLIGHT)
    Serial.printf(" state:%d gaz:%d", state, motor_throttle);
#endif
    Serial.println();
  }
}
