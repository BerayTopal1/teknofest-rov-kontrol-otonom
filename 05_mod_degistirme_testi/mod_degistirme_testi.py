"""
MOD DEĞİŞTİRME TESTİ — Çalışma planı Adım 5
---------------------------------------------
Araç DISARM iken Python'dan Cube'un uçuş modunu sırayla değiştirir ve her seferinde
Cube'un gerçekten o moda geçtiğini HEARTBEAT'ten doğrular:

    (şu anki mod) -> STABILIZE -> ALT_HOLD -> başladığı moda geri döner

GÜVENLİK:
  - Bu programda ARM komutu YOK. Motor komutu (MANUAL_CONTROL) YOK. Parametre değişikliği YOK.
  - Araç ARMED görünürse program hiçbir şey göndermeden durur.
  - Mod değişikliği kalıcı değildir: Cube yeniden başlayınca varsayılan moda döner.
  - Disarm iken mod değişince motorlar DÖNMEZ (ArduSub disarm iken motor çıkışı vermez).

Çalıştırma (QGroundControl KAPALI olmalı):
    python mod_degistirme_testi.py COM6
"""

import sys
import time

from pymavlink import mavutil

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"

ARDUSUB_MODLARI = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
                   7: "CIRCLE", 9: "SURFACE", 16: "POSHOLD", 19: "MANUAL",
                   20: "MOTOR_DETECT", 21: "SURFTRAK"}
ONAY = {0: "KABUL EDILDI", 1: "SIMDI YAPAMAM", 2: "REDDEDILDI", 3: "DESTEKLENMIYOR", 4: "BASARISIZ"}

DENENECEK_MODLAR = [0, 2]   # STABILIZE, ALT_HOLD


def gcs_heartbeat(cube):
    cube.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def cube_heartbeat_mi(msg):
    return (msg.get_type() == "HEARTBEAT"
            and msg.type != mavutil.mavlink.MAV_TYPE_GCS
            and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)


def kalp_atisi_bekle(cube, sure=3.0):
    """Cube'dan bir sonraki gerçek kalp atışını bekler (en çok `sure` saniye)."""
    bitis = time.time() + sure
    while time.time() < bitis:
        gcs_heartbeat(cube)
        msg = cube.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if msg is not None and cube_heartbeat_mi(msg):
            return msg
    return None


def armed_mi(hb):
    return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def mod_adi(numara):
    return ARDUSUB_MODLARI.get(numara, f"BILINMEYEN({numara})")


def mod_iste(cube, mod_no):
    """MAV_CMD_DO_SET_MODE (176) gönderir, Cube'un cevabını (COMMAND_ACK) döndürür."""
    cube.mav.command_long_send(
        cube.target_system, cube.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,  # param1: "ArduSub'ın kendi mod numarasını kullan"
        mod_no,                                           # param2: hangi mod
        0, 0, 0, 0, 0)
    bitis = time.time() + 2.0
    while time.time() < bitis:
        ack = cube.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.3)
        if ack is not None and ack.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
            return ONAY.get(ack.result, str(ack.result))
    return "CEVAP YOK"


def moda_gec_ve_dogrula(cube, mod_no):
    """Modu ister, sonra 3 sn boyunca kalp atışlarına bakıp gerçekten geçti mi kontrol eder."""
    print(f"\n-> {mod_adi(mod_no)} isteniyor...")
    cevap = mod_iste(cube, mod_no)
    print(f"   Cube'un cevabı: {cevap}")
    bitis = time.time() + 3.0
    hb = None
    while time.time() < bitis:
        hb = kalp_atisi_bekle(cube, sure=1.5)
        if hb is None:
            continue
        if armed_mi(hb):
            print("   !!! Araç ARMED görünüyor. Güvenlik için test durduruldu.")
            return False
        if hb.custom_mode == mod_no:
            print(f"   DOĞRULANDI: Cube şu an {mod_adi(hb.custom_mode)} modunda (disarm).")
            return True
    print(f"   Cube {mod_adi(mod_no)} moduna GEÇMEDİ (son görülen: {mod_adi(hb.custom_mode) if hb else '---'}).")
    return False


def main():
    print(f"{PORT} portuna bağlanılıyor...")
    try:
        cube = mavutil.mavlink_connection(PORT, baud=115200)
    except Exception as e:
        print(f"Port açılamadı: {e}  (QGroundControl açık mı?)")
        return

    hb = kalp_atisi_bekle(cube, sure=10.0)
    if hb is None:
        print("Cube'un kalp atışı gelmedi. Port yanlış olabilir.")
        return
    cube.target_system = hb.get_srcSystem()
    cube.target_component = hb.get_srcComponent()

    baslangic_modu = hb.custom_mode
    print(f"Bağlandı. Şu anki mod: {mod_adi(baslangic_modu)}, durum: {'ARMED' if armed_mi(hb) else 'disarm'}")

    if armed_mi(hb):
        print("Araç ARMED. Bu test sadece DISARM iken yapılır. Hiçbir komut gönderilmedi.")
        return

    for mod_no in DENENECEK_MODLAR:
        if not moda_gec_ve_dogrula(cube, mod_no):
            break
        time.sleep(1.0)

    # Başladığı moda geri dön
    if baslangic_modu in ARDUSUB_MODLARI:
        print(f"\nBaşlangıç moduna ({mod_adi(baslangic_modu)}) geri dönülüyor...")
        moda_gec_ve_dogrula(cube, baslangic_modu)

    print("\nTest bitti.")


if __name__ == "__main__":
    main()
