"""
BAR30 GÜRÜLTÜ FİLTRESİ — USB üzerinden bilgisayarda test
---------------------------------------------------------
Orange Cube'a USB ile bağlanır, Bar30 verisini (SCALED_PRESSURE3) okur ve
bar30_gurultu_filtresi.lua ile AYNI filtreyi uygular:
  1) Medyan filtre (son 5 ölçüm)  -> ani sıçramaları atar
  2) EMA filtre                    -> küçük titreşimleri yumuşatır

Kurulum (bir kez):
    pip install pymavlink matplotlib pyserial

Çalıştırma (QGroundControl ve Mission Planner KAPALI olmalı, aynı USB portunu kullanırlar):
    python bar30_filtre_test.py COM7

COM numarasını Aygıt Yöneticisi -> Bağlantı Noktaları (COM ve LPT) altından öğrenin.
Durdurmak için Ctrl+C. Durdurunca veriler bar30_kayit.csv dosyasına yazılır
ve matplotlib kuruluysa ham/filtreli grafik açılır.
"""

import sys
import time
import csv
import statistics

from pymavlink import mavutil

# ---- AYARLAR (Lua'daki DRNF_ parametrelerinin karşılığı) ----
ALFA          = 0.2       # 0.01-1. Küçük = daha düzgün ama daha geç tepki
SU_YOGUNLUGU  = 997       # Tatlı su 997, deniz suyu 1029 (kg/m^3)
G             = 9.80665
KALIBRE_ORNEK = 50        # Yüzey basıncı için ölçüm sayısı
MEDYAN_BOYUT  = 5
MIN_BASINC_PA = 50000
MAX_BASINC_PA = 300000
HIZ_HZ        = 10        # Cube'dan Bar30 verisini saniyede kaç kez isteyelim

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM7"
BAUD = 115200
SCALED_PRESSURE3_ID = 143


def portlari_listele():
    """Bilgisayardaki seri portları açıklamalarıyla yazar."""
    try:
        from serial.tools import list_ports
        print("\nBilgisayardaki portlar:")
        for p in list_ports.comports():
            print(f"  {p.device:8} {p.description}")
    except Exception:
        pass


def gcs_heartbeat(cube):
    """Cube'a 'ben bir yer kontrol istasyonuyum' sinyali gönderir (QGroundControl'ün yaptığı gibi)."""
    cube.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def bar30_iste(cube):
    """Bar30 mesajını (SCALED_PRESSURE3) HIZ_HZ hızında iste. Kalıcı değil, kart yeniden başlayınca sıfırlanır."""
    cube.mav.command_long_send(
        cube.target_system, cube.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        SCALED_PRESSURE3_ID, int(1_000_000 / HIZ_HZ), 0, 0, 0, 0, 0)


def main():
    print(f"{PORT} portuna bağlanılıyor...")
    try:
        cube = mavutil.mavlink_connection(PORT, baud=BAUD)
    except Exception as e:
        print(f"Port açılamadı: {e}")
        portlari_listele()
        return

    # Cube'dan HEARTBEAT bekle; gelmezse bu port yanlış port demektir
    hb = None
    for _ in range(10):
        gcs_heartbeat(cube)
        hb = cube.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb is not None and hb.get_srcSystem() != 255:
            break
        hb = None
    if hb is None:
        print(f"{PORT} portundan Cube'un sinyali (HEARTBEAT) gelmedi. Muhtemelen yanlış port.")
        portlari_listele()
        print("\nCube'un diğer portuyla tekrar deneyin, ör: python bar30_filtre_test.py COM8")
        return

    cube.target_system = hb.get_srcSystem()
    cube.target_component = hb.get_srcComponent()
    print(f"Bağlandı (sistem {cube.target_system}).")
    bar30_iste(cube)

    yuzey_basinci = None
    kalibre = []
    pencere = []
    filtreli = None
    kayit = []          # (zaman, ham_cm, filtreli_cm)
    t0 = time.time()

    print(f"Yüzey kalibrasyonu: {KALIBRE_ORNEK} ölçüm alınıyor, sensörü SABİT tutun...")
    son_hb = time.time()
    son_bar30 = time.time()
    gelen_tipler = set()
    try:
        while True:
            # Her saniye GCS heartbeat gönder (Cube veri akışını sürdürsün)
            if time.time() - son_hb > 1:
                gcs_heartbeat(cube)
                son_hb = time.time()

            msg = cube.recv_match(blocking=True, timeout=1)
            if msg is not None:
                gelen_tipler.add(msg.get_type())

            # 5 saniye Bar30 verisi gelmezse ne geldiğini göster ve tekrar iste
            if time.time() - son_bar30 > 5:
                print("SCALED_PRESSURE3 gelmiyor. Gelen mesajlar:",
                      ", ".join(sorted(gelen_tipler)) or "hiçbiri")
                bar30_iste(cube)
                son_bar30 = time.time()
                gelen_tipler.clear()

            if msg is None or msg.get_type() != "SCALED_PRESSURE3":
                continue
            son_bar30 = time.time()

            basinc = msg.press_abs * 100.0   # hPa (mbar) -> Pa

            # Geçersiz ölçümü atla
            if basinc < MIN_BASINC_PA or basinc > MAX_BASINC_PA:
                continue

            # Yüzey kalibrasyonu
            if yuzey_basinci is None:
                kalibre.append(basinc)
                if len(kalibre) >= KALIBRE_ORNEK:
                    yuzey_basinci = sum(kalibre) / len(kalibre)
                    print(f"Yüzey basıncı: {yuzey_basinci:.0f} Pa. Ölçüm başlıyor (Ctrl+C ile durdur).")
                    print(f"{'zaman(s)':>9} {'ham(cm)':>9} {'filtreli(cm)':>13}")
                continue

            ham = (basinc - yuzey_basinci) / (SU_YOGUNLUGU * G)   # metre

            # 1) Medyan
            pencere.append(ham)
            if len(pencere) > MEDYAN_BOYUT:
                pencere.pop(0)
            med = statistics.median(pencere)

            # 2) EMA
            filtreli = med if filtreli is None else filtreli + ALFA * (med - filtreli)

            t = time.time() - t0
            kayit.append((t, ham * 100, filtreli * 100))
            print(f"{t:9.1f} {ham * 100:9.2f} {filtreli * 100:13.2f}")

    except KeyboardInterrupt:
        print("\nDurduruldu.")

    if not kayit:
        return

    with open("bar30_kayit.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["zaman_s", "ham_cm", "filtreli_cm"])
        w.writerows(kayit)
    print(f"{len(kayit)} ölçüm bar30_kayit.csv dosyasına yazıldı.")

    try:
        import matplotlib.pyplot as plt
        zaman = [k[0] for k in kayit]
        plt.plot(zaman, [k[1] for k in kayit], label="Ham", alpha=0.5)
        plt.plot(zaman, [k[2] for k in kayit], label=f"Filtreli (alfa={ALFA})", linewidth=2)
        plt.xlabel("Zaman (s)")
        plt.ylabel("Derinlik (cm)")
        plt.title("Bar30: ham ve filtreli derinlik")
        plt.legend()
        plt.grid(True)
        plt.show()
    except ImportError:
        print("Grafik için: pip install matplotlib")


if __name__ == "__main__":
    main()
