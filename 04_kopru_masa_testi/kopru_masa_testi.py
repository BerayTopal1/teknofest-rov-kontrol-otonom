"""
KÖPRÜ MASA TESTİ — Uyarlanmış takım sürücüsünü gerçek Cube'da dener (SADECE OKUR)
-------------------------------------------------------------------------------
Takımın ArduSubMavlinkDriver sürücüsünü (bizim Cube'a uyarlanmış hâli, mergen_hardware/
klasöründe) USB üzerinden Cube'a bağlar ve sürücünün gördüğü değerleri ekrana yazar.

Amaç: Uyarlamanın gerçek kartta çalıştığını görmek:
  - Bar30 artık SCALED_PRESSURE3'ten okunuyor mu?
  - Yüzey basıncı (~917 mbar) kabul edilip sıfır alınıyor mu?
  - Sürücünün derinliği, açıları, modu dünkü cube_telemetri_okuyucu.py ile aynı mı?

GÜVENLİK: Bu program sürücünün SADECE okuma kısmını kullanır.
  - Arm, disarm, mod değiştirme, derinlik komutu, MANUAL_CONTROL GÖNDERMEZ.
  - Cube'a giden tek şey: kalp atışı (QGC'nin yaptığı gibi) ve "şu mesajları gönder" isteği.

Çalıştırma (QGroundControl KAPALI olmalı):
    python kopru_masa_testi.py COM6
Durdurmak için Ctrl+C.
"""

import sys
import time

from mergen_hardware.ardusub_mavlink_driver import ArduSubConfig, ArduSubMavlinkDriver

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"

cfg = ArduSubConfig(
    connection_url=PORT,
    baudrate=115200,           # USB
    depth_source="bar30",      # Derinliği Bar30 basıncından hesapla (düzelttiğimiz yolu denemek için)
    water_density_kgm3=997.0,  # Tatlı su
    heartbeat_timeout_s=10.0,  # Cube'un kalp atışını en çok 10 sn bekle
)

print(f"{PORT} portuna bağlanılıyor (takım sürücüsü, uyarlanmış hâli)...")
surucu = ArduSubMavlinkDriver(cfg)
try:
    surucu.connect()
except Exception as e:
    print(f"Bağlanamadı: {e}")
    print("QGroundControl açık mı? Açıksa kapatıp tekrar dene. Port doğru mu (COM6)?")
    sys.exit(1)

if surucu._tlm.flight_mode == "":
    print("Cube'un kalp atışı gelmedi. Port yanlış olabilir.")
    sys.exit(1)

print(f"Bağlandı. Bar30 mesajı: {cfg.bar30_message}. Ctrl+C ile durdur.\n")
BASLIK = (f"{'Mod':<9} {'Arm':<6} | {'Roll':>6} {'Pitch':>6} {'Yaw':>5} | "
          f"{'Bar30(mbar)':>11} {'Yüzey(mbar)':>11} {'Sıfır?':>6} | {'Derinlik(cm)':>12} | {'HUD(cm)':>7}")

son_hb = 0.0
son_ekran = 0.0
satir = 0
try:
    while True:
        simdi = time.monotonic()

        # Gelen mesajları sürücünün kendi fonksiyonuyla oku (3. bölümde okuduğumuz _poll_rx)
        surucu._poll_rx()

        # Her saniye kalp atışı gönder. (Sürücünün step() fonksiyonunu BİLEREK kullanmıyoruz,
        # çünkü o MANUAL_CONTROL de gönderiyor. Bu test sadece okuma.)
        if simdi - son_hb >= 1.0:
            surucu._conn.mav.heartbeat_send(6, 8, 0, 0, 0)   # 6 = GCS, 8 = otopilot değil
            son_hb = simdi

        for metin in surucu.pop_status_texts():
            print(f"  [Cube mesajı] {metin}")

        if simdi - son_ekran >= 1.0:
            t = surucu.read_telemetry()
            if satir % 20 == 0:
                print(BASLIK)
            bar30 = f"{surucu._last_bar30_mbar:11.1f}" if surucu._has_bar30 else f"{'---':>11}"
            sifir = "EVET" if surucu._surface_calibrated else "HAYIR"
            hud = f"{surucu._last_vfr_depth_m * 100:7.1f}" if surucu._has_vfr_hud else f"{'---':>7}"
            print(f"{t.flight_mode:<9} {('ARMED!' if t.armed else 'disarm'):<6} | "
                  f"{t.roll_deg:6.1f} {t.pitch_deg:6.1f} {t.yaw_deg:5.1f} | "
                  f"{bar30} {surucu._surface_mbar:11.1f} {sifir:>6} | "
                  f"{t.depth_m * 100:12.1f} | {hud}", flush=True)
            satir += 1
            son_ekran = simdi

        time.sleep(0.02)
except KeyboardInterrupt:
    print("\nDurduruldu.")
finally:
    # Sürücünün close() fonksiyonu E-STOP (zorla disarm) gönderir; araç zaten disarm ama
    # masa testinde hiçbir komut göndermemek için bağlantıyı doğrudan kapatıyoruz.
    try:
        surucu._conn.close()
    except Exception:
        pass
