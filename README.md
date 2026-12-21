# EDF Hopper 🚀

Elektrikli fanla (EDF) dik kalkıp inen küçük bir roket prototipi.
Roket, fanın üflediği havanın içindeki 4 kanatçığı servolarla döndürerek dengede kalır.
Falcon 9'un inişindeki mantığın küçük ve güvenli bir versiyonu.

```
edf-hopper/
├── common/protocol.h   # roket ile kumandanın ortak mesaj formatı
├── roket/              # uçuş bilgisayarı (roketteki ESP32)
│   ├── platformio.ini  # 3 mod: imu_test, servo_test, flight
│   └── src/
│       ├── config.h    # BÜTÜN AYARLAR BURADA (pinler, PID, güvenlik)
│       ├── main.cpp    # ana program
│       ├── imu.*       # MPU6050'den eğim açısı hesaplama
│       ├── pid.h       # PID denetleyici
│       └── radio.*     # kumandayla ESP-NOW haberleşmesi
├── kumanda/            # elde tutulan ikinci ESP32
│   └── src/main.cpp
└── sim/                # bilgisayarda kalkış/iniş simülasyonu (Python)
    └── inis_simulasyonu.py
```

---

## Kurulum

1. [VS Code](https://code.visualstudio.com/) kur.
2. VS Code içinden **PlatformIO IDE** eklentisini kur.
3. Bu depoyu indir ve VS Code'da `roket` klasörünü aç (File → Open Folder).
4. Alt çubuktaki ✓ (Build) düğmesi kodu derler, → (Upload) düğmesi ESP32'ye yükler, 🔌 (Serial Monitor) düğmesi ESP32'nin yazdıklarını gösterir.
5. Gerekli kütüphaneler (ESP32Servo, VL53L1X) ilk derlemede otomatik iner.

> **ESP32-S3 kullanıyorsan** (Deneyap Kart 1A v2, ESP32-S3 Mini): `platformio.ini` dosyalarındaki
> `board = esp32dev` satırını kartına göre değiştir (ör. `esp32-s3-devkitc-1`) ve
> `config.h` içindeki pin numaralarının kartında olduğunu kontrol et.

---

## Bağlantılar

### Roket

| Parça | Parça pini | ESP32 pini |
|---|---|---|
| MPU6050 | VCC / GND | 3.3V / GND |
| MPU6050 | SDA / SCL | GPIO 21 / GPIO 22 |
| VL53L1X | VIN / GND | 3.3V / GND |
| VL53L1X | SDA / SCL | GPIO 21 / GPIO 22 (MPU6050 ile aynı hat) |
| Servo A | sinyal (turuncu) | GPIO 25 |
| Servo B | sinyal | GPIO 26 |
| Servo C | sinyal | GPIO 27 |
| Servo D | sinyal | GPIO 14 |
| ESC | sinyal (beyaz/sarı) | GPIO 33 |

⚠️ **Servoları ESP32'nin 3.3V veya 5V pininden besleme!** 4 servo aynı anda hareket edince
ESP32 resetlenir. Servoların kırmızı (+) kablolarını ESC'nin BEC çıkışına (5V) ya da ayrı bir
5V regülatöre bağla. **Bütün GND'ler birbirine bağlı olmalı** (ESP32, servolar, ESC).

**Sensör yönü:** MPU6050'yi roketin tam ortasına, **Z ekseni burna (yukarıya) bakacak** şekilde düz monte et.
VL53L1X roketin altına, **yere bakacak** şekilde takılır.

**Kanatçıklar:** Fanın çıkışında artı (+) şeklinde 4 kanatçık var.
- **A ve C:** karşılıklı duran, havayı **X yönünde** saptıran çift (pitch)
- **B ve D:** karşılıklı duran, havayı **Y yönünde** saptıran çift (roll)

MPU6050 kartının üstünde X ve Y okları basılıdır. Kanatçıkları bu oklara göre yerleştir.

### Kumanda

| Parça | Bağlantı |
|---|---|
| ARM anahtarı (aç/kapa switch) | GPIO 32 ↔ GND |
| KILL düğmesi (büyük kırmızı buton) | GPIO 27 ↔ GND |
| Gaz potansiyometresi (10k) | kenar bacaklar: 3.3V ve GND, orta bacak: GPIO 34 |
| LED | Kartın dahili LED'i (GPIO 2), ek parça gerekmez |

Kumanda pilsiz de çalışır, USB'den powerbank ile besleyebilirsin.

---

## Adım 1: Sensör testi (`imu_test`)

Sadece ESP32 + MPU6050 (+ istersen VL53L1X) bağlı olsun.

1. PlatformIO'da ortam olarak **`env:imu_test`** seç, yükle, Serial Monitor'ü aç.
2. Açılışta 1-2 saniye kartı **kıpırdatma** (jiroskop kalibre ediliyor).
3. Ekranda şuna benzer satırlar akmalı:
   ```
   pitch:0.3 roll:-0.1 yawrate:0 height_mm:412
   ```
4. **Yön kontrolü (önemli!):**
   - Kartın burnunu (üst ucunu) **+X okunun gösterdiği yöne** yatır → `pitch` **artı** olmalı.
   - Burnunu **+Y yönüne** yatır → `roll` **artı** olmalı.
   - Kartı kendi ekseni etrafında çevir → `yawrate` değişmeli.

   Dik dururken pitch ve roll 0'a yakın değilse sensör eğik monte edilmiş demektir.

💡 Arduino IDE'deki **Serial Plotter** bu çıktıyı canlı grafik olarak gösterir. Çok faydalı.

---

## Adım 2: Kanatçık testi (`servo_test`)

Servoları da bağla. **Bu modda motor kodu hiç yok, ESC'yi bağlamana gerek yok.**

1. `env:servo_test` ile yükle.
2. **Ortalama:** Roket dik dururken 4 kanatçık da tam düz olmalı. Değilse `config.h` içindeki
   `SERVO_CENTER_US` değerlerini 10'ar 10'ar değiştirerek ayarla.
3. **Yön kontrolü:** Roketi eline al ve burnunu bir tarafa yatır.
   Kanatçıkların **alt (arka) kenarı, roketin yattığı tarafın TERSİNE** dönmeli.
   Böylece hava ters tarafa üflenir, kuyruk itilir ve burun geri düzelir.
   - Yanlış yöne dönen servo varsa `SERVO_DIR` içinde onun değerini `-1` yap.
4. Roketi hızlıca kendi ekseni etrafında çevir. Kanatçıklar dönmeye karşı koymaya çalışmalı.
   Karşı koymuyorsa ve pitch/roll yönleri doğruysa `YAW_KP` değerini eksi yap.

**Bu adım düzgün çalışmadan motorlu teste geçme!** Kanatçıklar ters dönerse roket
düzelmek yerine kendini devirir.

---

## Adım 3: Kumanda testi

1. `kumanda` klasörünü aç, ikinci ESP32'ye yükle.
2. Roketi `env:flight` ile yükle, ama **ESC'yi henüz bağlama**.
3. İkisini de aç. Kumandanın LED'i yanmalı (bağlantı var).
4. Şunları dene ve roketin Serial Monitor'ünde `state` değerine bak (0=kapalı, 1=ARMED, 2=FAILSAFE):
   - ARM'ı aç, gaz sıfırdayken → `state:1` olmalı.
   - Gaz yüksekken ARM'ı aç → reddedilmeli.
   - ARMED iken KILL'e bas → `state:0` olmalı.
   - ARMED iken kumandanın fişini çek → 0,2 saniye içinde `state:2` (FAILSAFE) olmalı.

---

## Adım 4: Motorlu, BAĞLI test

⚠️ Bu adımdan itibaren **pervanesi dönen bir motor** var.

- Koruyucu gözlük tak. EDF'nin önünde ve arkasında durma.
- Roket **mutlaka bir test standına bağlı** olsun: iplerle 4 tarafa gerili ya da bir gimbal içinde.
- İlk denemelerde `config.h` içindeki `THROTTLE_LIMIT` değerini düşük tut (ör. 400).
- ESC'yi ilk kez kullanıyorsan, ESC'nin kendi kılavuzundaki "throttle range calibration"
  (gaz aralığı kalibrasyonu) adımını yap.
- Her zaman önce ARM anahtarı **kapalıyken** pili tak.

Sıra:
1. Gaz sıfır, ARM'ı aç.
2. Gazı yavaşça artır. Roket kalkmaya yakın olsun ama kalkmasın.
3. Roketi elinle hafifçe it (eldivenle, pervaneden uzaktan). Düzeltiyor mu?

---

## PID ayarı (en çok zaman alan kısım)

`config.h` içindeki değerler sadece başlangıç noktası. Her roket farklıdır.

1. Önce `KI` ve `KD` değerlerini 0 yap, sadece `KP` ile başla.
2. **KP'yi** roket salınım yapmaya (sağa sola sallanmaya) başlayana kadar artır, sonra yarıya indir.
3. **KD'yi** artırarak salınımı sönümle. Fazla olursa motor titreşir, servolar "cızırdar".
4. **KI'yı** en son ekle. Roket hep bir tarafa kayıyorsa (ağırlık merkezi tam ortada değilse) bu düzeltir.

Her değişiklikten sonra not al. Neyin işe yaradığını unutmak çok kolay.

---

## Simülasyon: roketi uçurmadan önce bilgisayarda dene

`sim/inis_simulasyonu.py` roketi bilgisayarda uçurur. Roket kalkar, 1 metreye çıkar,
havada durur, rüzgâr darbesi yer, sonra yavaşça inip motoru keser.

- Eğim kontrolü roketteki kodla **aynı mantıkla** çalışır.
- PID değerleri ve sınırlar **doğrudan `roket/src/config.h` dosyasından okunur**.
  Yani config.h'yi değiştir, simülasyonu çalıştır, roketin devrilip devrilmediğini gör.
- Sensör gürültüsü, servo hızı, motor gecikmesi ve kaymış ağırlık merkezi de hesaba katılır.

```bash
cd sim
pip install -r requirements.txt
python inis_simulasyonu.py                       # varsayılan senaryo
python inis_simulasyonu.py --ruzgar 1.0          # daha güçlü rüzgâr
python inis_simulasyonu.py --kutle 0.7           # roket daha ağır olursa?
python inis_simulasyonu.py --gaz-limit 900       # THROTTLE_LIMIT'i dene
python inis_simulasyonu.py --goster              # grafiği pencerede aç
```

Kendi roketinin ölçülerini (kütle, boy, fan itkisi) dosyanın başındaki `Rocket`
bölümüne yaz. Ne kadar gerçeğe yakın olursa simülasyon o kadar işe yarar.

![Örnek simülasyon](sim/ornek_grafik.png)

### Simülasyonun bulduğu önemli şeyler

1. **Uçuşta ivmeölçer yanılıyor.** Motor itki üretirken ivmeölçer itkiyi "aşağı" sanıyor
   ve roket 12° yatmış olsa bile eğimi 0° gösteriyor. İlk sürümde roket bu yüzden kör uçup
   4 metre kayıyordu. Düzeltme: Gaz `ACCEL_OFF_THROTTLE` değerinin üstündeyken eğim
   **sadece jiroskoptan** hesaplanıyor. Bu yüzden açılıştaki jiroskop kalibrasyonu sırasında
   roketin kıpırdamaması çok önemli.
2. **`THROTTLE_LIMIT = 700` serbest uçuş için az.** 0,6 kg'lık roket havada durmak için
   ~640 gaz istiyor, kontrol için yedek güç kalmıyor. Bağlı testlerde 700 iyi. Serbest
   uçuşta 900 civarına çıkar.
3. **Roket yana kayıyor (1-3 m).** Kod sadece eğimi düzeltiyor, roketin nerede olduğunu
   bilmiyor. Bunu çözmek için ileride bir "optical flow" (yere bakan kamera) sensörü gerekir.
4. **Çok güçlü rüzgâr (≈1,5 N) roketi deviriyor.** Kanatçıkların gücü sınırlı. Rüzgârlı havada uçurma.

---

## Güvenlik özellikleri

| Durum | Ne olur |
|---|---|
| Kumanda sinyali 0,2 sn gelmez | Motor kesilir (FAILSAFE) |
| Roket uçuşta 45°'den fazla yatar | Motor kesilir (FAILSAFE) |
| Sensör okunamaz | Motor kesilir (FAILSAFE) |
| Gaz açıkken ARM denenir | Reddedilir |
| Roket eğikken ARM denenir | Reddedilir |
| Açılışta ARM anahtarı açık | Önce kapatılması gerekir |
| FAILSAFE'den çıkmak | ARM anahtarı kapatılıp tekrar açılmalı |

---

## Sonraki adımlar

- [x] Bilgisayarda iniş simülasyonu
- [ ] VL53L1X ile otomatik yükseklik tutma (simülasyondaki `AltitudeController`'ı firmware'e taşı)
- [ ] Otomatik iniş: belli bir yüksekliğe çık, bekle, yavaşça in (simülasyonda çalışıyor)
- [ ] Uçuş verilerini kaydetme ve simülasyonla karşılaştırma
- [ ] Optical flow sensörü ile yana kaymayı önleme
