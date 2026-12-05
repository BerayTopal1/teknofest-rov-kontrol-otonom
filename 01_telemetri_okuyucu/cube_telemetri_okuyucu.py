"""
CUBE TELEMETRİ OKUYUCU — Çalışma planı Adım 4
-----------------------------------------------
Orange Cube'a USB ile bağlanır ve şunları canlı olarak ekrana yazar:
  - HEARTBEAT          -> uçuş modu (STABILIZE, ALT_HOLD...) ve ARM durumu
  - ATTITUDE           -> roll / pitch / yaw (derece)
  - VFR_HUD            -> ArduSub'ın kendi derinliği (alt, metre; suyun altında eksi)
  - SCALED_PRESSURE3   -> Bar30 ham basıncı (mbar) ve sıcaklığı
  - NAMED_VALUE_FLOAT  -> bizim Lua filtresinin çıktısı BAR30_FLT (cm)

Bu program SADECE OKUR. Arm etmez, mod değiştirmez, parametre değiştirmez.
Cube'a gönderdiği tek şey: "ben yer istasyonuyum" sinyali (HEARTBEAT) ve
"şu mesajı şu hızda gönder" isteği (kalıcı değil, kart yeniden başlayınca sıfırlanır).

Bu dosya ileride Jetson'daki köprü programının temeli olacak: orada da
aynı mesajlar aynı şekilde okunacak, sadece port /dev/ttyACM0 olacak.

Çalıştırma (QGroundControl KAPALI olmalı, aynı USB portunu kullanırlar):
    python cube_telemetri_okuyucu.py COM6

Durdurmak için Ctrl+C.
"""

import sys
import time
import math

from pymavlink import mavutil

# ---------------- AYARLAR ----------------
PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"
BAUD = 115200
EKRAN_HZ = 1          # Ekrana saniyede kaç satır yazalım
ESKI_VERI_SN = 2.0    # Bu kadar saniyedir gelmeyen veri "---" olarak gösterilir

# Cube'dan istediğimiz mesajlar: {mesaj numarası: saniyede kaç kez}
# (Numaralar MAVLink standardından: ATTITUDE=30, VFR_HUD=74, SCALED_PRESSURE3=143)
ISTENEN_MESAJLAR = {
    30: 10,    # ATTITUDE
    74: 4,     # VFR_HUD
    143: 4,    # SCALED_PRESSURE3 (Bar30)
}
# Not: HEARTBEAT zaten saniyede 1 kez gelir. BAR30_FLT'yi Lua script
# kendisi 20 Hz gönderir, istemeye gerek yok.

# ArduSub mod numaraları -> adları (ArduSub kaynak kodu, mode.h)
ARDUSUB_MODLARI = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    7: "CIRCLE",
    9: "SURFACE",
    16: "POSHOLD",
    19: "MANUAL",
    20: "MOTOR_DETECT",
    21: "SURFTRAK",
}


# ---------------- YARDIMCI FONKSİYONLAR ----------------
def portlari_listele():
    """Bilgisayardaki seri portları açıklamalarıyla yazar (yanlış port seçilirse yardımcı olsun)."""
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


MESAJ_ADLARI = {30: "ATTITUDE", 74: "VFR_HUD", 143: "SCALED_PRESSURE3"}

ONAY_SONUCLARI = {0: "KABUL EDILDI", 1: "SIMDI YAPAMAM", 2: "REDDEDILDI",
                  3: "DESTEKLENMIYOR", 4: "BASARISIZ"}


def mesajlari_iste(cube, onay_bekle=False):
    """ISTENEN_MESAJLAR listesindeki her mesajı istenen hızda gönder diye Cube'a söyler.
    onay_bekle=True ise her istekten sonra Cube'un cevabını (COMMAND_ACK) bekler ve ekrana yazar."""
    for mesaj_id, hz in ISTENEN_MESAJLAR.items():
        cube.mav.command_long_send(
            cube.target_system, cube.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mesaj_id,                 # param1: hangi mesaj
            int(1_000_000 / hz),      # param2: iki mesaj arası süre (mikrosaniye)
            0, 0, 0, 0, 0)
        if onay_bekle:
            ad = MESAJ_ADLARI.get(mesaj_id, str(mesaj_id))
            bitis = time.time() + 1.5
            sonuc = None
            while time.time() < bitis:
                ack = cube.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.3)
                if ack is not None and ack.command == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
                    sonuc = ONAY_SONUCLARI.get(ack.result, str(ack.result))
                    break
            print(f"  {ad:<17} {hz:>2} Hz isteği -> Cube'un cevabı: {sonuc or 'CEVAP YOK'}")


def cube_heartbeat_mi(msg):
    """Gelen HEARTBEAT gerçekten Cube'un otopilotundan mı? (Kendi gönderdiğimiz GCS sinyali veya
    başka bir cihaz değil.) Otopilotun bileşen numarası 1'dir (MAV_COMP_ID_AUTOPILOT1)."""
    return (msg.get_type() == "HEARTBEAT"
            and msg.type != mavutil.mavlink.MAV_TYPE_GCS
            and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)


def cube_heartbeat_mi_kaynak(msg):
    """Mesaj Cube'un otopilotundan mı geldi? (bileşen 1)"""
    return msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1


def yeni_durum():
    """Okunan son değerleri tutan sözlük. Her değerin yanında ne zaman geldiği de tutulur."""
    return {
        "mod": None, "armed": None,                 # HEARTBEAT
        "roll": None, "pitch": None, "yaw": None,   # ATTITUDE (derece)
        "hud_derinlik_m": None,                     # VFR_HUD.alt (metre)
        "bar30_mbar": None, "bar30_sicaklik": None, # SCALED_PRESSURE3
        "bar30_flt_cm": None,                       # Lua: BAR30_FLT
        "zaman": {},                                # her alanın son geliş zamanı
    }


def mesaji_isle(msg, durum):
    """Gelen tek bir MAVLink mesajına bakar, tanıdığımız bir mesajsa durum sözlüğünü günceller.
    Jetson köprüsünde de aynı fonksiyon kullanılabilir."""
    tip = msg.get_type()
    simdi = time.time()

    if tip == "HEARTBEAT":
        if not cube_heartbeat_mi(msg):
            return
        # custom_mode = ArduSub'ın kendi mod numarası
        durum["mod"] = ARDUSUB_MODLARI.get(msg.custom_mode, f"BILINMEYEN({msg.custom_mode})")
        # base_mode içindeki bir bit (bayrak) aracın arm olup olmadığını söyler
        durum["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        durum["zaman"]["hb"] = simdi

    elif tip == "ATTITUDE":
        # ATTITUDE radyan gönderir, dereceye çeviriyoruz
        durum["roll"] = math.degrees(msg.roll)
        durum["pitch"] = math.degrees(msg.pitch)
        # yaw -180..+180 gelir; pusula gibi 0..360 göstermek daha anlaşılır
        durum["yaw"] = math.degrees(msg.yaw) % 360
        durum["zaman"]["att"] = simdi

    elif tip == "VFR_HUD":
        # ArduSub'da alt = derinlik (metre), suyun altında EKSİ değer
        durum["hud_derinlik_m"] = msg.alt
        durum["zaman"]["hud"] = simdi

    elif tip == "SCALED_PRESSURE3":
        durum["bar30_mbar"] = msg.press_abs              # hPa = mbar
        durum["bar30_sicaklik"] = msg.temperature / 100  # santi-derece -> °C
        durum["zaman"]["sp3"] = simdi

    elif tip == "NAMED_VALUE_FLOAT":
        # İsim 10 karakterlik sabit alan; sonunda boş (\x00) karakterler olabilir
        isim = msg.name.rstrip("\x00") if isinstance(msg.name, str) else msg.name.decode().rstrip("\x00")
        if isim == "BAR30_FLT":
            durum["bar30_flt_cm"] = msg.value
            durum["zaman"]["flt"] = simdi


def taze_mi(durum, anahtar):
    """O veri son ESKI_VERI_SN saniye içinde geldiyse True."""
    t = durum["zaman"].get(anahtar)
    return t is not None and time.time() - t < ESKI_VERI_SN


BASLIK = (f"{'Mod':<9} {'Arm':<6} | {'Roll':>6} {'Pitch':>6} {'Yaw':>5} | "
          f"{'HUD(m)':>6} | {'Bar30(mbar)':>11} {'°C':>4} | {'FLT(cm)':>7}")


def ekran_satiri(durum):
    """Durum sözlüğünden tek satırlık okunabilir metin üretir.
    Eski (ESKI_VERI_SN'den uzun süredir gelmeyen) veriler '---' olarak görünür."""
    def sayi(deger, anahtar, genislik, ondalik):
        if taze_mi(durum, anahtar) and deger is not None:
            return f"{deger:{genislik}.{ondalik}f}"
        return f"{'---':>{genislik}}"

    if taze_mi(durum, "hb"):
        mod = durum["mod"]
        arm = "ARMED!" if durum["armed"] else "disarm"
    else:
        mod, arm = "---", "---"

    return (f"{mod:<9} {arm:<6} | "
            f"{sayi(durum['roll'], 'att', 6, 1)} "
            f"{sayi(durum['pitch'], 'att', 6, 1)} "
            f"{sayi(durum['yaw'], 'att', 5, 1)} | "
            f"{sayi(durum['hud_derinlik_m'], 'hud', 6, 2)} | "
            f"{sayi(durum['bar30_mbar'], 'sp3', 11, 1)} "
            f"{sayi(durum['bar30_sicaklik'], 'sp3', 4, 1)} | "
            f"{sayi(durum['bar30_flt_cm'], 'flt', 7, 1)}")


# ---------------- ANA PROGRAM ----------------
def main():
    print(f"{PORT} portuna bağlanılıyor...")
    try:
        cube = mavutil.mavlink_connection(PORT, baud=BAUD)
    except Exception as e:
        print(f"Port açılamadı: {e}")
        print("QGroundControl açık mı? Açıksa kapatıp tekrar deneyin.")
        portlari_listele()
        return

    # 1) Cube'un HEARTBEAT'ini bekle (en çok 10 saniye). Gelmezse yanlış porttayız.
    hb = None
    for _ in range(10):
        gcs_heartbeat(cube)
        msg = cube.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg is not None and cube_heartbeat_mi(msg):
            hb = msg
            break
    if hb is None:
        print(f"{PORT} portundan Cube'un sinyali (HEARTBEAT) gelmedi. Muhtemelen yanlış port.")
        portlari_listele()
        return

    cube.target_system = hb.get_srcSystem()
    cube.target_component = hb.get_srcComponent()
    print(f"Bağlandı (sistem {cube.target_system}). Veriler isteniyor...")

    # 2) İstediğimiz mesajları istenen hızda göndermesini söyle
    mesajlari_iste(cube, onay_bekle=True)

    durum = yeni_durum()
    mesaji_isle(hb, durum)
    son_gcs_hb = time.time()
    son_ekran = 0.0
    satir_sayisi = 0
    son_istek = time.time()
    baslangic = time.time()
    bar30_uyarisi_verildi = False

    print("Ctrl+C ile durdurun.\n")
    try:
        while True:
            simdi = time.time()

            # Her saniye GCS heartbeat gönder (Cube veri akışını sürdürsün)
            if simdi - son_gcs_hb > 1:
                gcs_heartbeat(cube)
                son_gcs_hb = simdi

            # Bir veri 5 sn gelmezse (ör. kart yeniden başladıysa) istekleri tekrarla
            if simdi - son_istek > 5 and not (taze_mi(durum, "att") and taze_mi(durum, "sp3")):
                mesajlari_iste(cube)
                son_istek = simdi

            # Gelen mesajı al ve işle (en çok 0.1 sn bekle ki ekran donmasın)
            msg = cube.recv_match(blocking=True, timeout=0.1)
            if msg is not None and msg.get_type() != "BAD_DATA":
                mesaji_isle(msg, durum)
                # Cube'un QGC'deki "Messages" kutusuna yazdığı metinleri burada da göster
                if msg.get_type() == "STATUSTEXT" and cube_heartbeat_mi_kaynak(msg):
                    print(f"  [Cube mesajı] {msg.text}")

            # 8 saniye geçti ve Bar30 (SCALED_PRESSURE3) hiç gelmediyse bir kez uyar
            if (not bar30_uyarisi_verildi and simdi - baslangic > 8
                    and "sp3" not in durum["zaman"]):
                print("\n  UYARI: SCALED_PRESSURE3 (Bar30) hiç gelmedi, istek kabul edilse bile.")
                print("  Cube bu mesajı sadece 3. barometreyi (Bar30) görüyorsa gönderir.")
                print("  Muhtemel sebep: Bar30 bu açılışta algılanmadı (I2C2 kablosu).\n")
                bar30_uyarisi_verildi = True

            # EKRAN_HZ hızında yeni bir satır yaz; her 20 satırda bir başlığı tekrarla
            if simdi - son_ekran >= 1 / EKRAN_HZ:
                if satir_sayisi % 20 == 0:
                    print(BASLIK)
                print(ekran_satiri(durum), flush=True)
                satir_sayisi += 1
                son_ekran = simdi

    except KeyboardInterrupt:
        print("\nDurduruldu.")


if __name__ == "__main__":
    main()
