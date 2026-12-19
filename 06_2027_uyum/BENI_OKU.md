# 2027 şartnamesine uyum yaması (2027_uyum.patch)

Takım deposu: github.com/mehmetfatihinal/gazebo-foxglove-station (commit 4ab2d7d).
Depoya HİÇBİR ŞEY gönderilmedi. Bu yama Fatih'in onayıyla `git apply 2027_uyum.patch` ile uygulanabilir.
`cube_uyarlama.patch` ile birlikte de sorunsuz uygulanıyor.

## Testler
- Önce: 45/45 test geçti (`scripts/test_core.sh`).
- Sonra: 55/55 test geçti (10 yeni test). İki yama birlikte uygulanınca: 58/58. 2. yamayla: 59/59 (Cube yamasıyla 62/62).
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
- 2. yamada görev yöneticisine ve ekrana bağlandı (aşağıda).

## 2. yama: 2027_uyum_2.patch (1. yamanın ÜSTÜNE uygulanır)
Bilgisayarında 1. yama zaten uygulandıysa takım reposu klasöründe: `git apply 2027_uyum_2.patch`.
Hiç uygulanmadıysa ikisinin toplamı: `2027_uyum_tam.patch`.

- `mission_manager_node.py`: yeni görev `kesif_2027`. Plan `/kesif2027/plan_json`, başlatma `/kesif2027/baslat`, iptal `/kesif2027/iptal`. BAŞLAT araç ARM ETMEZ; araç disarm ise uyarı verir. Başlarken kumanda devralma kilidi sıfırlanır. YOLO tespitleri (`/perception/targets`) göreve girer; tespit anındaki kamera görüntüsü çerçeve + saat + koordinatla kaydedilir. Durum `/kesif2027/status_json` ile yayınlanır (seyir izi, bildirimler, tespit, puan, veri kaynağı).
- `kesif2027_ui_node.py` (yeni): Komuta Kontrol ekranı, http://<jetson-ip>:8091. İnternetsiz metre ızgaralı harita, mesafe cetveli, koordinat yazarak veya haritaya tıklayarak Kare 1 / Kare 2 / Varış, sırayı değiştirme, Başlat / İptal, telemetri penceresi (konum, irtifa, yön, derinlik), canlı kamera, tespit görüntüsü ve haritada pembe simge, otomatik bildirimler, varışta ★ son nokta ve iz dondurma, üstte veri kaynağı etiketi.
- `vehicle.launch.py`: `mission_profile:=kesif_2027` profili (ekran + Ping360 + YOLO her zaman açık).
- `kesif2027_arayuz.py` (yeni): plan doğrulama, iz ve durum yardımcıları + testleri.
- Önizleme: `komuta_kontrol_onizleme.png` (simülasyon verisiyle, ROS'suz).
- Testler: 59/59 (Cube yamasıyla 62/62).

Bilinen eksikler: irtifa ekranda "sensör yok" (altimetre yok), harita karo (uydu) görüntüsü yok, ROS'lu gerçek çalıştırma Docker/Jetson'da denenmedi, Gazebo'da 2027 sahası yok.

## Dokunulmayanlar
- Arm eden yerler (hakem arayüzündeki "ARM Et ve Görevi Başlat", cube_hil_bridge.py) değiştirilmedi.
- Cube parametreleri değiştirilmedi.
