# ardusub_mavlink_driver.py — Cube Orange+ uyarlaması

Takım deposu: github.com/mehmetfatihinal/gazebo-foxglove-station (commit 4ab2d7d).
Depoya HİÇBİR ŞEY gönderilmedi. Bu klasördeki dosyalar düzeltilmiş kopyalardır.

## Değişen 2 şey (kodda)
1. **Bar30 mesajı:** SCALED_PRESSURE2 (137) yerine **SCALED_PRESSURE3 (143)**.
   Cube Orange'ın 2 iç barometresi SCALED_PRESSURE ve SCALED_PRESSURE2; I2C'deki Bar30 3. barometre.
   Yeni ayar `bar30_message` ile başka kartta SCALED_PRESSURE2 seçilebilir.
2. **Yüzey kalibrasyonu:** 950–1080 mbar sınırı yerine 700–1100 mbar (`surface_min_mbar`, `surface_max_mbar`).
   Bizim havuzda yüzey ~917 mbar, eski kod hiç sıfırlamıyordu. Ayrıca sıfır artık sadece araç DISARM iken alınıyor.

## Kod değişikliği gerekmeyenler (çalıştırırken seçilir)
- Tatlı su havuzu: `water_density:=997.0`
- USB ile bağlantı: `mavlink_url:=/dev/ttyACM0 mavlink_baud:=115200`
- TELEM2 ile 921600 bağlantı: Cube'da `SERIAL2_BAUD` değişikliği gerekir (ayrıca konuşulacak, onaysız değişmez).

## Testler
Takımın kendi testleri: önce 10/10, değişiklikten sonra 13/13 geçti (3 yeni test: SCALED_PRESSURE3, rakımlı yüzey 917.6 mbar → 10 cm, ARM iken sıfırlama yapmama). `scripts/test_core.sh` tamamı yeşil.
Gerçek Cube'da henüz denenmedi.

## Dosyalar
- `ardusub_mavlink_driver.py` — düzeltilmiş sürücü
- `test_ardusub_mavlink_driver.py` — güncellenmiş testler
- `cube_uyarlama.patch` — Fatih'in tek komutla uygulayabileceği fark dosyası (`git apply cube_uyarlama.patch`)

## İleride gerçek Cube'da test edilecek bulgu (kod değiştirilmedi)
- `set_depth()`: mod değiştirme (ALT_HOLD) ile derinlik hedefi (SET_POSITION_TARGET_GLOBAL_INT) arka arkaya gidiyor.
  ArduSub kaynak koduna göre hedef yalnızca araç zaten ALT_HOLD'dayken işleniyor; mod henüz değişmediyse hedef sessizce atılır.
  Öneri: mod ALT_HOLD'a geçtiği HEARTBEAT'te görülünce hedefi bir kez daha gönder.
- `set_armed(True)`: Cube'un cevabını beklemeden `armed=True` yazıyor (en fazla ~1 sn yanlış "armed" görünebilir).
