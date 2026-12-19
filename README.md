# TEKNOFEST ROV — Kontrol ve Otonom Sistemler

Beray Topal'ın kontrol ve otonom çalışmaları: Cube Orange+ (ArduSub 4.7.3) üzerinde sensör okuma,
Bar30 derinlik filtresi ve takımın Jetson–Cube köprüsünün bizim karta uyarlanması.

## Donanım

| Bileşen | Bilgi |
|---|---|
| Otopilot | CubePilot Cube Orange+, ArduSub V4.7.3 |
| Derinlik sensörü | Blue Robotics Bar30, I2C2 → **SCALED_PRESSURE3** (`BARO_PRIMARY = 2`) |
| Bilgisayar bağlantısı | USB (Windows'ta COM6), ileride Jetson |
| Yüzey basıncı | ~917–919 mbar (rakımlı havuz) |

## Klasörler

| Klasör | İçerik | Durum |
|---|---|---|
| `01_telemetri_okuyucu/` | Cube'dan mod, arm, açı, derinlik okuyan Python programı (sadece okur) | Gerçek Cube'da test edildi |
| `02_bar30_lua_filtresi/` | Cube'un SD kartında çalışan Bar30 filtresi (medyan + EMA, Bar30 yoksa susar) ve PC test programı | Gerçek Cube'da çalışıyor |
| `03_takim_kopru_uyarlamasi/` | Takımın `ardusub_mavlink_driver.py` sürücüsünün bizim Cube'a uyarlanmış hâli, testleri ve patch dosyası | Takım testleri 13/13; okuma tarafı gerçek Cube'da test edildi |
| `04_kopru_masa_testi/` | Uyarlanmış sürücüyü gerçek Cube'da sadece okuyarak deneyen program | Gerçek Cube'da geçti (5 Aralık) |
| `05_mod_degistirme_testi/` | Disarm iken MANUAL → STABILIZE → ALT_HOLD → MANUAL mod testi (arm yok, motor komutu yok) | Gerçek Cube'da geçti (5 Aralık): 3 mod da kabul edildi ve doğrulandı |
| `06_2027_uyum/` | Takım kodunun 2027 şartnamesine uyum yaması: maç modu (simülasyon verisi yasak), kamera/sonar sahte veri kapatma, kumanda devralma kilidi, 2027 keşif görevi durum makinesi | 2 yama: takım testleri 59/59 (Cube yamasıyla 62/62); 2027 Komuta Kontrol ekranı (:8091) ve görev yöneticisi bağlantısı; ROS'ta henüz çalıştırılmadı |
| `raporlar/` | İlerleme raporu (PDF) | |

## Takım kodu hakkında

`03_takim_kopru_uyarlamasi/` ve `04_kopru_masa_testi/mergen_hardware/` içindeki sürücü kodu
**Mehmet Fatih İnal'ın** [gazebo-foxglove-station](https://github.com/mehmetfatihinal/gazebo-foxglove-station)
deposundan (commit `4ab2d7d`) alınmıştır. Burada sadece bizim Cube'a uyarlanmış kopyası duruyor;
değişiklikler `cube_uyarlama.patch` ve `BENI_OKU.md` dosyalarında açıklandı. Asıl depoya
eklenmesi Fatih'in onayıyla yapılacak.

Önemli bulgular:
- Cube Orange'da Bar30, SCALED_PRESSURE2 değil **SCALED_PRESSURE3** olarak gelir.
- Takım sürücüsü yüzey basıncını sadece 950–1080 mbar arasında kabul ediyordu; bizim havuzda ~919 mbar.
- ArduSub, EKF başlangıç konumu (origin) yoksa VFR_HUD derinliğini **0** gönderir; GPS'siz araçta derinlik Bar30'dan hesaplanmalı (`depth_source="bar30"`).

## Güvenlik kuralları

- Masa testlerinde araç **arm edilmez**; programlar arm komutu göndermez.
- Parametre değişikliği önce açıklanır, mevcut değer kontrol edilir ve onay alınır.
- Firmware, bootloader ve kalibrasyon düğmelerine dokunulmaz.

## Çalıştırma (Windows)

QGroundControl kapalıyken, ilgili klasörde terminal açıp:

```
python cube_telemetri_okuyucu.py COM6
python kopru_masa_testi.py COM6
```

Gerekli paketler (Python 3.13): `pip install pymavlink pyserial`
