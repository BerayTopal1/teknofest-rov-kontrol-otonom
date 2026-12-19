# 2027 şartnamesine uyum yaması (2027_uyum.patch)

Takım deposu: github.com/mehmetfatihinal/gazebo-foxglove-station (commit 4ab2d7d).
Depoya HİÇBİR ŞEY gönderilmedi. Bu yama Fatih'in onayıyla `git apply 2027_uyum.patch` ile uygulanabilir.
`cube_uyarlama.patch` ile birlikte de sorunsuz uygulanıyor.

## Testler
- Önce: 45/45 test geçti (`scripts/test_core.sh`).
- Sonra: 55/55 test geçti (10 yeni test). İki yama birlikte uygulanınca: 58/58.
- ROS 2 düğümleri ve launch dosyası ROS'lu ortamda (Docker veya Jetson) henüz çalıştırılmadı; sadece söz dizimi kontrol edildi.

## Değişenler

### 1. Gerçek / simülasyon ayrımı (şartname 7.3.2.3: simüle veri = maç puanı 0)
- `mergen_hardware/veri_kaynagi.py` (yeni): sürücü adından "GERÇEK ARAÇ" / "SİMÜLASYON" etiketi; bilinmeyen sürücü asla "gerçek" sayılmaz.
- `vehicle.launch.py`: yeni `match_mode:=true` argümanı. Sürücü fake_rov ise, kamera veya sonar "fake" ise başlatmayı hatayla reddeder.
- `camera_node.py` ve `ping360_node.py`: önceden gerçek kamera/sonar açılamazsa SESSİZCE sahte görüntü/hedef üretiyorlardı. Yeni `allow_fake_fallback` parametresi: maç modunda false, sahte veri yayınlanmaz, hata yazılır. Varsayılan true (simülasyon eskisi gibi çalışır).
- `mission_manager_node.py` + `referee_ui_node.py`: durum verisine `veri_kaynagi` eklendi; hakem ekranının üstünde büyük "VERİ KAYNAĞI: GERÇEK ARAÇ / SİMÜLASYON" etiketi.

### 2. Kumanda devralma kilidi (Temel 6.3.1, İleri 7.3.2.3)
- `arbiter.py` + `cmd_arbiter_node.py`: `latch_manual_takeover` parametresi. Otonom çalışırken pilot joystick'e dokunursa araç bir daha otonoma dönmez; `/arbiter/reset_takeover` servisiyle yeni görevde sıfırlanır. Maç modunda açık, varsayılan kapalı (eski davranış korunur).

### 3. 2027 keşif görevi durum makinesi
- `mergen_mission/kesif2027_fsm.py` (yeni): 2026 Görev 1'den uyarlandı. Kare 1 → Kare 2 → varış; su altından gidiş; sadece karede ve varışta yüzeye çıkış; otomatik obje tespiti kaydı (kare adı, zaman, karenin içine sınırlanmış tahmini koordinat); kare giriş/tespit/varış bildirimleri; varışta son nokta ve iz dondurma; planlanmamış yüzeye çıkış sayacı (araçta GPS: 5 kez / 60 sn); 2027 puan tablosu (100 + süre + 20 bonus, en fazla 220).
- Henüz görev yöneticisine ve ekrana BAĞLANMADI. Bu bir sonraki adım.

## Dokunulmayanlar
- Arm eden yerler (hakem arayüzündeki "ARM Et ve Görevi Başlat", cube_hil_bridge.py) değiştirilmedi.
- Cube parametreleri değiştirilmedi.
