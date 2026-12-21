#!/usr/bin/env python3
"""
EDF Hopper - kalkış ve iniş simülasyonu

Roketi bilgisayarda uçurur: yerden kalkar, 1 metreye çıkar, havada durur,
sonra yavaşça inip motoru keser. Bu sırada:
  - eğim kontrolü, roketteki kodla AYNI mantıkla çalışır (PID, tamamlayıcı filtre,
    kanatçık karıştırıcı),
  - PID değerleri ve sınırlar doğrudan ../roket/src/config.h dosyasından okunur,
  - sensör gürültüsü, servo gecikmesi, motor gecikmesi, rüzgâr darbesi ve
    ağırlık merkezinin kaymış olması gibi gerçek hayattaki sorunlar eklenir.

Böylece config.h'yi değiştirip roketi riske atmadan "bu ayarla devrilir mi?"
sorusuna cevap alabilirsin.

Yükseklik kontrolü de roketteki koddur (roket/src/alt_hold.h): simülasyonda pilot,
kumandadaki pot'u 0,5. saniyede kaldırır, 6. saniyede en alta indirir; gerisini
roketin yükseklik tutma kodu yapar.

Kullanım:
    pip install numpy matplotlib
    python inis_simulasyonu.py                 # varsayılan senaryo, grafik kaydeder
    python inis_simulasyonu.py --ruzgar 0      # rüzgârsız
    python inis_simulasyonu.py --kutle 0.7     # daha ağır roket
    python inis_simulasyonu.py --goster        # grafiği pencerede de aç
    python inis_simulasyonu.py --sensor-kaybi 4  # 4. saniyede mesafe sensörü bozulsun

Basitleştirme: Hareket tek bir düzlemde hesaplanır (yükseklik + yana kayma +
pitch). Roll ekseni simetrik olduğu için aynı şekilde davranır; yaw yok sayılır.
"""

import argparse
import math
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

G = 9.81
CONFIG_H = Path(__file__).resolve().parent.parent / "roket" / "src" / "config.h"


# ---------------------------------------------------------------------------
# config.h'den ayarları oku
# ---------------------------------------------------------------------------
def read_config(path: Path) -> dict:
    """'constexpr float AD = 1.2f, AD2 = ...;' satırlarındaki sayıları okur."""
    text = path.read_text(encoding="utf-8")
    text = re.sub(r"//.*", "", text)  # yorumları at
    cfg = {}
    for m in re.finditer(r"constexpr\s+(?:float|int|uint32_t)\s+([^;]+);", text):
        for part in m.group(1).split(","):
            kv = re.match(r"\s*([A-Z_][A-Z0-9_]*)\s*=\s*(-?[\d.]+)f?\s*$", part)
            if kv:
                cfg[kv.group(1)] = float(kv.group(2))
    return cfg


# ---------------------------------------------------------------------------
# Roketin fiziksel özellikleri (kendi roketine göre değiştir)
# ---------------------------------------------------------------------------
@dataclass
class Rocket:
    mass: float = 0.60           # kg, pil dahil toplam
    max_thrust_kg: float = 1.46  # EDF'nin tam gazdaki itkisi (Powerfun 64mm, 4S)
    length: float = 0.40         # m, gövde boyu
    vane_arm: float = 0.12       # m, ağırlık merkezinden kanatçıklara uzaklık
    vane_eff: float = 0.6        # kanatçığın havayı saptırma verimi (0..1)
    motor_tau: float = 0.08      # s, motorun gaza tepki gecikmesi
    servo_rate: float = 600.0    # derece/s, MG90S yaklaşık hızı
    drag: float = 0.3            # N/(m/s), yana harekette hava direnci
    cg_offset_torque: float = 0.004  # N·m, ağırlık merkezi tam ortada değil

    @property
    def inertia(self) -> float:
        # İnce çubuk yaklaşımı: I = m·L²/12
        return self.mass * self.length**2 / 12

    def thrust(self, throttle: float) -> float:
        """Gaz (0..1000) -> itki (N). Fan itkisi kabaca gazın karesiyle artar."""
        return self.max_thrust_kg * G * (throttle / 1000.0) ** 2


# ---------------------------------------------------------------------------
# Roketteki kodun Python kopyası
# ---------------------------------------------------------------------------
class Pid:
    """roket/src/pid.h ile aynı."""

    def __init__(self, kp, ki, kd, i_limit):
        self.kp, self.ki, self.kd, self.i_limit = kp, ki, kd, i_limit
        self.integral = 0.0

    def update(self, error, rate, dt, integrate):
        if integrate:
            self.integral += error * self.ki * dt
            self.integral = max(-self.i_limit, min(self.i_limit, self.integral))
        return self.kp * error + self.integral - self.kd * rate


class ComplementaryFilter:
    """roket/src/imu.cpp ile aynı (sadece pitch ekseni)."""

    def __init__(self, alpha):
        self.alpha = alpha
        self.angle = None

    def update(self, gyro_rate, ax, az, dt, use_accel=True):
        acc_angle = math.degrees(math.atan2(-ax, abs(az)))
        if self.angle is None:
            self.angle = acc_angle
        elif use_accel:
            a = self.alpha
            self.angle = a * (self.angle + gyro_rate * dt) + (1 - a) * acc_angle
        else:
            # Motor itki üretirken ivmeölçer itkiyi "aşağı" sanır ve eğimi
            # yanlış (sıfıra yakın) gösterir. Bu yüzden uçuşta sadece jiroskop.
            self.angle += gyro_rate * dt
        return self.angle


class HeightEstimator:
    """roket/src/alt_hold.h içindeki HeightEstimator'ın birebir kopyası."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.height_m = 0.0
        self.vz = 0.0
        self.last_ms = 0
        self.valid = False
        self.ground_count = 0

    def predict(self, acc_vert, dt):
        if not self.valid:
            return
        self.height_m += self.vz * dt
        self.vz += acc_vert * dt

    def add_sample(self, raw_mm, tilt_cos, now_ms):
        h = (raw_mm - self.cfg["TOF_GROUND_OFFSET_MM"]) / 1000.0 * tilt_cos
        dt = (now_ms - self.last_ms) / 1000.0
        if not self.valid or dt > 0.5:
            self.height_m = h
            self.vz = 0.0
        elif dt > 0.005:
            r = h - self.height_m
            self.height_m += self.cfg["ALT_EST_ALPHA"] * r
            self.vz += self.cfg["ALT_EST_BETA"] / dt * r
        self.last_ms = now_ms
        self.valid = True
        self.ground_count = min(self.ground_count + 1, 100) if h < self.cfg["ALT_GROUND_M"] else 0

    def fresh(self, now_ms):
        return self.valid and (now_ms - self.last_ms) < self.cfg["ALT_SENSOR_TIMEOUT_MS"]

    def on_ground(self):
        return self.ground_count >= self.cfg["ALT_GROUND_SAMPLES"]


class AltHold:
    """roket/src/alt_hold.h içindeki AltHold'un birebir kopyası."""

    def __init__(self, cfg):
        self.c = cfg
        self.target_m = 0.0
        self.integral = 0.0
        self.landed = True

    def update(self, pilot_m, h: HeightEstimator, dt):
        c = self.c
        want_land = pilot_m < c["ALT_LAND_PILOT_M"]
        if self.landed:
            if pilot_m < c["ALT_TAKEOFF_PILOT_M"]:
                return 0.0
            self.landed = False
            self.target_m = h.height_m
            self.integral = 0.0

        goal = -0.05 if want_land else min(pilot_m, c["ALT_MAX_M"])
        down_rate = c["ALT_SLOW_RATE"] if self.target_m < c["ALT_SLOW_HEIGHT"] else c["ALT_DESCENT_RATE"]
        if goal > self.target_m:
            self.target_m = min(goal, self.target_m + c["ALT_CLIMB_RATE"] * dt)
        else:
            self.target_m = max(goal, self.target_m - down_rate * dt)

        if want_land and self.target_m < 0.10 and h.on_ground():
            self.landed = True
            self.integral = 0.0
            return 0.0

        err = self.target_m - h.height_m
        if h.height_m > 0.03:
            self.integral += err * c["ALT_KI"] * dt
            self.integral = max(-c["ALT_I_LIMIT"], min(c["ALT_I_LIMIT"], self.integral))
        return c["HOVER_THROTTLE"] + c["ALT_KP"] * err + self.integral - c["ALT_KD"] * h.vz

    def learned_hover(self):
        return self.c["HOVER_THROTTLE"] + self.integral

    def resync_target(self, height_m):
        self.target_m = height_m


class BlindDescent:
    """roket/src/alt_hold.h içindeki BlindDescent'in birebir kopyası."""

    def __init__(self, cfg):
        self.c = cfg
        self.vz = self.hover = self.integral = 0.0
        self.deadline_ms = 0

    def start(self, last_height_m, last_vz, hover_throttle, now_ms):
        self.vz = last_vz
        self.hover = hover_throttle
        self.integral = 0.0
        worst_h = max(last_height_m, 0.0) + max(last_vz, 0.0) * 1.0
        secs = worst_h / self.c["ALT_BLIND_RATE"] + self.c["ALT_BLIND_EXTRA_S"]
        self.deadline_ms = now_ms + int(secs * 1000)

    def update(self, acc_vert, dt):
        c = self.c
        self.vz += acc_vert * dt
        err = -c["ALT_BLIND_RATE"] - self.vz
        self.integral += err * c["ALT_BLIND_KI"] * dt
        self.integral = max(-c["ALT_I_LIMIT"], min(c["ALT_I_LIMIT"], self.integral))
        return self.hover + c["ALT_BLIND_KP"] * err + self.integral

    def expired(self, now_ms):
        return now_ms >= self.deadline_ms


# ---------------------------------------------------------------------------
# Pilotun kumandadaki hareketi (yükseklik modunda pot = hedef yükseklik)
# ---------------------------------------------------------------------------
def pilot_target(t, hover_h, takeoff_t=0.5, land_t=6.0):
    """0,5. saniyede pot'u hover_h'ye kaldır, 6. saniyede en alta indir."""
    return hover_h if takeoff_t <= t < land_t else 0.0


# ---------------------------------------------------------------------------
# Simülasyon
# ---------------------------------------------------------------------------
def simulate(rocket: Rocket, cfg: dict, hover_h=1.0, wind_n=0.4, init_tilt=5.0,
             t_end=None, seed=1, tof_loss_t=None):
    rng = np.random.default_rng(seed)
    if hover_h > cfg["ALT_MAX_M"]:
        print(f"Not: hedef {hover_h} m, ALT_MAX_M={cfg['ALT_MAX_M']} ile sınırlandı.")
        hover_h = cfg["ALT_MAX_M"]
    if t_end is None:
        # kalkış + havada durma + hızlı iniş + yavaş iniş + 2 sn pay
        t_end = (6.0 + max(0.0, hover_h - cfg["ALT_SLOW_HEIGHT"]) / cfg["ALT_DESCENT_RATE"]
                 + (cfg["ALT_SLOW_HEIGHT"] + 0.05) / cfg["ALT_SLOW_RATE"] + 2.0)

    phys_dt = 0.001                         # fizik adımı: 1 ms
    ctrl_dt = 1.0 / cfg["LOOP_HZ"]          # kontrol döngüsü (250 Hz)
    servo_dt = 0.020                        # servolar 50 Hz sinyal alır
    tof_dt = 0.033                          # VL53L1X ~30 Hz ölçer

    pitch_pid = Pid(cfg["PITCH_KP"], cfg["PITCH_KI"], cfg["PITCH_KD"], cfg["I_LIMIT"])
    filt = ComplementaryFilter(cfg["COMPLEMENTARY_ALPHA"])
    max_vane = cfg["MAX_VANE_DEG"]
    thr_limit = cfg["THROTTLE_LIMIT"]

    # Roketin gerçekte havada durduğu gaz. Firmware bunu bilmez; config.h'deki
    # HOVER_THROTTLE tahminiyle başlar ve integral ile kendisi düzeltir.
    true_hover = 1000 * math.sqrt(rocket.mass * G / (rocket.max_thrust_kg * G))
    height_est = HeightEstimator(cfg)
    alt = AltHold(cfg)
    blind_descent = BlindDescent(cfg)
    blind = False

    # Durum değişkenleri
    x = vx = 0.0                 # yana konum / hız
    z = vz = 0.0                 # yükseklik / dikey hız
    th = math.radians(init_tilt)  # gerçek eğim (rad)
    om = 0.0                     # eğim hızı (rad/s)
    thrust = 0.0
    vane_cmd = vane_act = 0.0    # derece
    throttle_cmd = 0.0
    gyro_bias = rng.normal(0, 0.1)  # kalibrasyondan sonra kalan küçük hata (°/s)
    acc_bias = rng.normal(0, 0.01)  # ivmeölçerin küçük ölçüm hatası (g)
    # Firmware, roket yerde DISARMED beklerken "1 g" değerini öğrenir (acc_ref_g).
    # Toplam ivme büyüklüğü kullanılır, böylece yerdeki eğim sonucu bozmaz.
    acc_ref_g = math.hypot(math.sin(th), math.cos(th) + acc_bias)

    airborne = False
    took_off = False
    motor_cut = False
    touchdown_speed = None
    touchdown_tilt = None
    tilt_est = 0.0
    events = []

    next_ctrl = next_servo = next_tof = 0.0
    log = {k: [] for k in ("t", "z", "target", "tilt", "tilt_est", "vane",
                           "throttle", "x", "vz")}

    steps = int(t_end / phys_dt)
    for i in range(steps):
        t = i * phys_dt

        # ---- Dış etkiler ----
        gust = wind_n if 3.5 <= t < 4.0 else 0.0  # yarım saniyelik rüzgâr darbesi

        # ---- Kuvvetler ----
        # Kanatçık: hava +X'e saparsa roketin kuyruğu -X'e itilir
        f_vane = -rocket.vane_eff * thrust * math.sin(math.radians(vane_act))
        bx = (math.cos(th), -math.sin(th))   # gövdenin X ekseni (dünyada)
        bz = (math.sin(th), math.cos(th))    # gövdenin burun yönü (dünyada)
        fx = thrust * bz[0] + f_vane * bx[0] - rocket.drag * vx + gust
        fz = thrust * bz[1] + f_vane * bx[1]

        # Tork: kanatçık + kaymış ağırlık merkezi + rüzgârın gövdeye vurması
        torque = (rocket.vane_arm * rocket.vane_eff * thrust
                  * math.sin(math.radians(vane_act)))
        torque += rocket.cg_offset_torque * (1 if airborne else 0)
        torque += gust * 0.10   # rüzgâr gövdenin üst kısmına vuruyor

        # ---- İvmeölçer ne görür? (yerçekimi hariç tüm kuvvetler, gövdeye göre) ----
        normal = 0.0 if airborne else max(0.0, rocket.mass * G - fz)
        fz_total = fz + normal
        acc_bx = (fx * bx[0] + fz_total * bx[1]) / rocket.mass
        acc_bz = (fx * bz[0] + fz_total * bz[1]) / rocket.mass

        # ---- Hareket ----
        if airborne:
            ax_w = fx / rocket.mass
            az_w = fz / rocket.mass - G
            vx += ax_w * phys_dt
            vz += az_w * phys_dt
            x += vx * phys_dt
            z += vz * phys_dt
            om += torque / rocket.inertia * phys_dt
            th += om * phys_dt
            if z <= 0.0:                      # yere değdi
                if touchdown_speed is None and took_off:
                    touchdown_speed = -vz
                    touchdown_tilt = math.degrees(th)
                    events.append((t, f"Yere temas: {-vz:.2f} m/s, eğim {math.degrees(th):.1f}°"))
                z, vz, vx = 0.0, 0.0, 0.0
                th, om = 0.0, 0.0             # bacaklar roketi düzeltir
                airborne = False
        else:
            if fz > rocket.mass * G * 1.001 and not motor_cut:
                airborne = True
                if not took_off:
                    took_off = True
                    events.append((t, "Kalkış"))

        if abs(math.degrees(th)) > cfg["CRASH_TILT_DEG"] and not motor_cut:
            motor_cut = True
            events.append((t, f"DEVRİLDİ! Eğim {math.degrees(th):.0f}° - motor kesildi"))

        # ---- Motor (gecikmeli) ----
        thr_now = 0.0 if motor_cut else throttle_cmd
        thrust += (rocket.thrust(thr_now) - thrust) * phys_dt / rocket.motor_tau

        # ---- Servo (hız sınırlı) ----
        step = rocket.servo_rate * phys_dt
        vane_act += max(-step, min(step, vane_cmd - vane_act))

        now_ms = int(t * 1000)

        # ---- Mesafe sensörü (30 Hz) ----
        if t >= next_tof:
            next_tof += tof_dt
            sensor_alive = tof_loss_t is None or t < tof_loss_t
            if sensor_alive:
                # Sensör eğik bakınca daha uzun ölçer; yerdeyken TOF_GROUND_OFFSET_MM okur.
                slant = z / max(0.3, math.cos(th))
                raw_mm = round(slant * 1000 + cfg["TOF_GROUND_OFFSET_MM"] + rng.normal(0, 4))
                c = math.cos(math.radians(tilt_est))
                height_est.add_sample(max(0, raw_mm), c, now_ms)

        # ---- Kontrol döngüsü (250 Hz) - firmware ile aynı ----
        if t >= next_ctrl:
            next_ctrl += ctrl_dt
            gyro = math.degrees(om) + gyro_bias + rng.normal(0, 0.3)
            ax_s = acc_bx / G + rng.normal(0, 0.02)    # gövde X eksenindeki kuvvet (g)
            az_s = acc_bz / G + acc_bias + rng.normal(0, 0.02)
            flying = throttle_cmd > cfg["ACCEL_OFF_THROTTLE"]
            tilt_est = filt.update(gyro, ax_s, az_s, ctrl_dt, use_accel=not flying)
            acc_vert = (az_s * math.cos(math.radians(tilt_est)) - acc_ref_g) * 9.81
            height_est.predict(acc_vert, ctrl_dt)

            u = pitch_pid.update(-tilt_est, gyro, ctrl_dt, integrate=flying)
            next_vane = max(-max_vane, min(max_vane, u))

            if not motor_cut:
                # --- roket/src/main.cpp: updateAltHold() ile aynı ---
                pilot_m = pilot_target(t, hover_h)
                was_landed = alt.landed
                if height_est.fresh(now_ms):
                    if blind:
                        alt.resync_target(height_est.height_m)
                        blind = False
                    thr = alt.update(pilot_m, height_est, ctrl_dt)
                elif alt.landed:
                    thr = 0.0
                else:
                    if not blind:
                        blind = True
                        blind_descent.start(height_est.height_m, height_est.vz,
                                            alt.learned_hover(), now_ms)
                        events.append((t, "Mesafe sensörü kayboldu - KÖR İNİŞ"))
                    if blind_descent.expired(now_ms):
                        motor_cut = True
                        events.append((t, "Kör iniş süresi doldu - motor kesildi"))
                        thr = 0.0
                    else:
                        thr = blind_descent.update(acc_vert, ctrl_dt)
                throttle_cmd = max(0.0, min(thr_limit, thr))
                if alt.landed and not was_landed and took_off:
                    events.append((t, "İniş algılandı - motor durdu"))
            else:
                throttle_cmd = 0.0

        if t >= next_servo:
            next_servo += servo_dt
            vane_cmd = next_vane if not motor_cut else 0.0

        # ---- Kayıt (100 Hz) ----
        if i % 10 == 0:
            log["t"].append(t)
            log["z"].append(z)
            log["target"].append(max(0.0, alt.target_m))
            log["tilt"].append(math.degrees(th))
            log["tilt_est"].append(tilt_est)
            log["vane"].append(vane_act)
            log["throttle"].append(0.0 if motor_cut else throttle_cmd)
            log["x"].append(x)
            log["vz"].append(vz)

    log = {k: np.array(v) for k, v in log.items()}
    result = dict(
        true_hover=true_hover,
        touchdown_speed=touchdown_speed,
        touchdown_tilt=touchdown_tilt,
        max_tilt=float(np.max(np.abs(log["tilt"]))),
        max_drift=float(np.max(np.abs(log["x"]))),
        max_throttle=float(np.max(log["throttle"])),
        took_off=took_off,
        crashed=any("DEVRİLDİ" in e for _, e in events),
        events=events,
    )
    return log, result


# ---------------------------------------------------------------------------
# Rapor ve grafik
# ---------------------------------------------------------------------------
def report(result, cfg, rocket):
    print("=" * 60)
    print("EDF HOPPER - SİMÜLASYON SONUCU")
    print("=" * 60)
    print(f"Kütle: {rocket.mass:.2f} kg   Maks. itki: {rocket.max_thrust_kg:.2f} kg"
          f"   İtki/ağırlık: {rocket.max_thrust_kg / rocket.mass:.2f}")
    print(f"Havada durmak için gereken gaz: {result['true_hover']:.0f} / 1000"
          f"   (THROTTLE_LIMIT = {cfg['THROTTLE_LIMIT']:.0f})")
    print()
    for t, e in result["events"]:
        print(f"  t={t:5.2f} s  {e}")
    print()
    ok = True
    if result["crashed"]:
        print("✗ Roket devrildi. PID değerlerini ya da kanatçık açısını değiştir.")
        ok = False
    if result["true_hover"] > 0.85 * cfg["THROTTLE_LIMIT"]:
        print("⚠ Uyarı: Havada durmak için gereken gaz THROTTLE_LIMIT'e çok yakın.\n"
              "  Kontrol için az yedek güç kalıyor; güçlü rüzgârda roket toparlanamayabilir.\n"
              "  Serbest uçuştan önce roketi hafiflet ya da THROTTLE_LIMIT'i artır (ör. 900).")
    if not result["took_off"]:
        lim = cfg["THROTTLE_LIMIT"]
        max_kg = rocket.max_thrust_kg * (lim / 1000) ** 2
        print(f"✗ Roket hiç kalkmadı: THROTTLE_LIMIT={lim:.0f} ile itki {max_kg:.2f} kg,\n"
              f"  ama roket {rocket.mass:.2f} kg. Roketi hafiflet ya da THROTTLE_LIMIT'i artır.")
        ok = False
    elif result["touchdown_speed"] is None:
        print("✗ Roket yere inmedi (süre yetmedi).")
        ok = False
    else:
        v = result["touchdown_speed"]
        mark = "✓" if v < 0.5 else "✗"
        ok &= v < 0.5
        print(f"{mark} İniş hızı: {v:.2f} m/s  (0,5 m/s altı yumuşak sayılır)")
    mark = "✓" if result["max_tilt"] < 15 else "✗"
    ok &= result["max_tilt"] < 15
    print(f"{mark} En büyük eğim: {result['max_tilt']:.1f}°  (15° altı iyi)")
    print(f"  Yana kayma: en fazla {result['max_drift'] * 100:.0f} cm")
    print()
    print("SONUÇ:", "BAŞARILI İNİŞ ✓" if ok else "SORUN VAR ✗")
    return ok


def plot(log, out_path, show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    t = log["t"]

    axs[0].plot(t, log["target"], "--", color="gray", label="hedef")
    axs[0].plot(t, log["z"], color="tab:blue", label="gerçek")
    axs[0].set_ylabel("Yükseklik (m)")
    axs[0].legend(loc="upper right")

    axs[1].plot(t, log["tilt"], color="tab:red", label="gerçek eğim")
    axs[1].plot(t, log["tilt_est"], color="tab:orange", alpha=0.7, label="sensörün tahmini")
    axs[1].axvspan(3.5, 4.0, color="tab:cyan", alpha=0.15, label="rüzgâr darbesi")
    axs[1].set_ylabel("Eğim (°)")
    axs[1].legend(loc="upper right")

    axs[2].plot(t, log["vane"], color="tab:green")
    axs[2].set_ylabel("Kanatçık (°)")

    axs[3].plot(t, log["throttle"], color="tab:purple")
    axs[3].set_ylabel("Gaz (0-1000)")
    axs[3].set_xlabel("Zaman (s)")

    for ax in axs:
        ax.grid(alpha=0.3)
    fig.suptitle("EDF Hopper - kalkış, havada durma ve iniş")
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    print(f"Grafik kaydedildi: {out_path}")
    if show:
        plt.show()


def main():
    p = argparse.ArgumentParser(description="EDF Hopper iniş simülasyonu")
    p.add_argument("--kutle", type=float, default=Rocket.mass, help="roketin kütlesi (kg)")
    p.add_argument("--itki", type=float, default=Rocket.max_thrust_kg, help="EDF maks. itki (kg)")
    p.add_argument("--yukseklik", type=float, default=1.0, help="havada durma yüksekliği (m)")
    p.add_argument("--ruzgar", type=float, default=0.4, help="rüzgâr darbesi kuvveti (N)")
    p.add_argument("--egim", type=float, default=5.0, help="kalkıştaki başlangıç eğimi (°)")
    p.add_argument("--tohum", type=int, default=1, help="rastgele gürültü tohumu")
    p.add_argument("--sensor-kaybi", type=float, default=None, metavar="SANIYE",
                   help="mesafe sensörü bu saniyede bozulsun (kontrollü iniş testi)")
    p.add_argument("--gaz-limit", type=float, default=None,
                   help="config.h'deki THROTTLE_LIMIT yerine bunu kullan (0-1000)")
    p.add_argument("--cikti", default="simulasyon.png", help="grafik dosyası")
    p.add_argument("--goster", action="store_true", help="grafiği pencerede aç")
    p.add_argument("--grafiksiz", action="store_true", help="grafik çizme")
    args = p.parse_args()

    cfg = read_config(CONFIG_H)
    if args.gaz_limit is not None:
        cfg["THROTTLE_LIMIT"] = args.gaz_limit
    rocket = Rocket(mass=args.kutle, max_thrust_kg=args.itki)
    log, result = simulate(rocket, cfg, hover_h=args.yukseklik, wind_n=args.ruzgar,
                           init_tilt=args.egim, seed=args.tohum,
                           tof_loss_t=args.sensor_kaybi)
    ok = report(result, cfg, rocket)
    if not args.grafiksiz:
        plot(log, args.cikti, args.goster)
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
