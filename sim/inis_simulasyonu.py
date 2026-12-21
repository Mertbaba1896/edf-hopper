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

Kullanım:
    pip install numpy matplotlib
    python inis_simulasyonu.py                 # varsayılan senaryo, grafik kaydeder
    python inis_simulasyonu.py --ruzgar 0      # rüzgârsız
    python inis_simulasyonu.py --kutle 0.7     # daha ağır roket
    python inis_simulasyonu.py --goster        # grafiği pencerede de aç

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


class AltitudeController:
    """
    Yükseklik kontrolü (henüz roketin kodunda yok, README'deki "sonraki adım").
    Simülasyonda doğru çalıştığını görünce firmware'e eklenebilir.
    """

    def __init__(self, hover_guess, kp=350.0, ki=150.0, kd=250.0):
        self.hover_guess = hover_guess  # havada durmak için tahmini gaz
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral = 0.0

    def update(self, target_m, height_m, vz_est, dt, airborne):
        err = target_m - height_m
        if airborne:
            self.integral += err * self.ki * dt
            self.integral = max(-200.0, min(200.0, self.integral))
        return self.hover_guess + self.kp * err + self.integral - self.kd * vz_est


# ---------------------------------------------------------------------------
# Görev planı: yükseklik hedefi zamana göre
# ---------------------------------------------------------------------------
def target_height(t, hover_h, climb_end=2.5, hover_end=6.0, descent_speed=0.25):
    if t < 0.5:
        return 0.0
    if t < climb_end:
        # Yumuşak kalkış (S eğrisi)
        s = (t - 0.5) / (climb_end - 0.5)
        return hover_h * (3 * s**2 - 2 * s**3)
    if t < hover_end:
        return hover_h
    # İniş: önce hızlı, yere 20 cm kala yavaşla (Falcon 9 da son anda yavaşlar)
    slow_h, slow_speed = 0.20, 0.08
    h = hover_h - descent_speed * (t - hover_end)
    if h > slow_h:
        return h
    t_slow = hover_end + (hover_h - slow_h) / descent_speed
    return max(-0.05, slow_h - slow_speed * (t - t_slow))


# ---------------------------------------------------------------------------
# Simülasyon
# ---------------------------------------------------------------------------
def simulate(rocket: Rocket, cfg: dict, hover_h=1.0, wind_n=0.4, init_tilt=5.0,
             t_end=None, seed=1):
    rng = np.random.default_rng(seed)
    if t_end is None:
        # kalkış + havada durma + hızlı iniş + yavaş iniş + 2 sn pay
        t_end = 6.0 + max(0.0, hover_h - 0.20) / 0.25 + 0.25 / 0.08 + 2.0

    phys_dt = 0.001                         # fizik adımı: 1 ms
    ctrl_dt = 1.0 / cfg["LOOP_HZ"]          # kontrol döngüsü (250 Hz)
    servo_dt = 0.020                        # servolar 50 Hz sinyal alır
    tof_dt = 0.033                          # VL53L1X ~30 Hz ölçer

    pitch_pid = Pid(cfg["PITCH_KP"], cfg["PITCH_KI"], cfg["PITCH_KD"], cfg["I_LIMIT"])
    filt = ComplementaryFilter(cfg["COMPLEMENTARY_ALPHA"])
    max_vane = cfg["MAX_VANE_DEG"]
    thr_limit = cfg["THROTTLE_LIMIT"]

    # Gerçek hover gazını bilmiyoruz; tahminimiz %10 yanlış olsun (gerçekçi).
    true_hover = 1000 * math.sqrt(rocket.mass * G / (rocket.max_thrust_kg * G))
    alt = AltitudeController(hover_guess=true_hover * 0.9)

    # Durum değişkenleri
    x = vx = 0.0                 # yana konum / hız
    z = vz = 0.0                 # yükseklik / dikey hız
    th = math.radians(init_tilt)  # gerçek eğim (rad)
    om = 0.0                     # eğim hızı (rad/s)
    thrust = 0.0
    vane_cmd = vane_act = 0.0    # derece
    throttle_cmd = 0.0
    gyro_bias = rng.normal(0, 0.1)  # kalibrasyondan sonra kalan küçük hata (°/s)

    h_meas, h_prev, vz_est = 0.0, 0.0, 0.0
    ground_count = 0             # art arda kaç ölçüm "yerdeyim" dedi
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

        # ---- Mesafe sensörü (30 Hz) ----
        if t >= next_tof:
            next_tof += tof_dt
            cos_t = max(0.3, math.cos(th))
            h_prev = h_meas
            h_meas = z / cos_t + rng.normal(0, 0.004)
            raw_v = (h_meas - h_prev) / tof_dt
            vz_est += 0.35 * (raw_v - vz_est)  # gürültüyü yumuşat
            ground_count = ground_count + 1 if h_meas < 0.012 else 0

        # ---- Kontrol döngüsü (250 Hz) - firmware ile aynı ----
        if t >= next_ctrl:
            next_ctrl += ctrl_dt
            gyro = math.degrees(om) + gyro_bias + rng.normal(0, 0.3)
            ax_s = acc_bx / G + rng.normal(0, 0.02)    # gövde X eksenindeki kuvvet (g)
            az_s = acc_bz / G + rng.normal(0, 0.02)
            flying = throttle_cmd > cfg["ACCEL_OFF_THROTTLE"]
            tilt_est = filt.update(gyro, ax_s, az_s, ctrl_dt, use_accel=not flying)

            u = pitch_pid.update(-tilt_est, gyro, ctrl_dt, integrate=flying)
            next_vane = max(-max_vane, min(max_vane, u))

            if not motor_cut:
                tgt = target_height(t, hover_h)
                if t < 0.5:
                    throttle_cmd = 0.0
                elif took_off and t > 6.0 and tgt < 0.10 and ground_count >= 3:
                    # İniş aşamasında sensör art arda 3 kez (~0,1 s) "yerdeyim" dedi.
                    # Tek ölçüme güvenmiyoruz: gürültü yüzünden erken kesip roketi düşürebilir.
                    motor_cut = True
                    events.append((t, "İniş algılandı - motor kapatıldı"))
                else:
                    thr = alt.update(tgt, h_meas, vz_est, ctrl_dt, airborne)
                    throttle_cmd = max(0.0, min(thr_limit, thr))
            else:
                throttle_cmd = 0.0

        if t >= next_servo:
            next_servo += servo_dt
            vane_cmd = next_vane if not motor_cut else 0.0

        # ---- Kayıt (100 Hz) ----
        if i % 10 == 0:
            log["t"].append(t)
            log["z"].append(z)
            log["target"].append(max(0.0, target_height(t, hover_h)))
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
                           init_tilt=args.egim, seed=args.tohum)
    ok = report(result, cfg, rocket)
    if not args.grafiksiz:
        plot(log, args.cikti, args.goster)
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
