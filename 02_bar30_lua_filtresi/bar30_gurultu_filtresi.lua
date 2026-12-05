--[[
   BAR30 GÜRÜLTÜ FİLTRESİ — Orange Cube (ArduSub) için Lua script
   ----------------------------------------------------------------
   Bar30'dan gelen derinlik verisindeki gürültüyü iki aşamada temizler:

     1) MEDYAN FİLTRE (son 5 ölçüm): Ani sıçramaları (spike) tamamen atar.
        5 ölçümü sıralar, ortadakini alır. Tek bir saçma değer sonucu etkileyemez.
     2) EMA FİLTRE (üssel hareketli ortalama): Kalan küçük titreşimleri yumuşatır.
        filtreli = filtreli + ALFA * (yeni - filtreli)

   Ek olarak:
     - Açılışta araç DISARM iken 50 ölçümle yüzey basıncını sıfır noktası alır
     - Fiziksel olarak imkânsız basınç değerlerini (I2C hatası vb.) atar
     - Ham ve filtreli derinliği QGroundControl'e gönderir, SD karttaki log'a yazar
     - Bar30 YOKSA (takılı değil / bozuk) HİÇBİR derinlik göndermez. Cube'un iç
       barometresine geçip yanıltıcı ~0 değer yayınlamaz. Durum değişince
       mesaj atar: "BAR30 YOK: derinlik yayinlanmiyor" / "BAR30 bulundu"

   AYARLAR QGroundControl -> Parameters ekranından değiştirilebilir (kodu yeniden yüklemeden):
     DRNF_ALFA   : 0.01-1 arası. Küçük = daha düzgün ama daha geç tepki (varsayılan 0.2)
     DRNF_YOGUN  : Su yoğunluğu kg/m^3. Tatlı su 997, deniz suyu 1029 (varsayılan 997)

   GEREKLİ:
     - Cube'da SD kart, script SD kartta APM/scripts/ klasöründe
     - SCR_ENABLE = 1   (script çalıştırmayı açar)
     - BARO_PRIMARY = 2 (Bar30'u birincil barometre yapar; baro:get_pressure() sadece birincili okur)

   SONUÇLARI GÖRMEK: MAVLink Inspector -> NAMED_VALUE_FLOAT
     [BAR30_HAM] : filtresiz derinlik (cm)
     [BAR30_FLT] : filtreli derinlik (cm)
     Bar30 yoksa bu iki satır hiç gelmez (güncellenmez).
--]]

-- ---- KULLANICI PARAMETRELERİ (Parameters ekranında görünür) ----
local PARAM_TABLO = 73
assert(param:add_table(PARAM_TABLO, "DRNF_", 2), "DRNF parametre tablosu olusturulamadi")
assert(param:add_param(PARAM_TABLO, 1, "ALFA", 0.2), "DRNF_ALFA eklenemedi")
assert(param:add_param(PARAM_TABLO, 2, "YOGUN", 997), "DRNF_YOGUN eklenemedi")
local P_ALFA  = Parameter("DRNF_ALFA")
local P_YOGUN = Parameter("DRNF_YOGUN")
local P_BARO_PRIMARY = Parameter("BARO_PRIMARY")  -- Bar30'un barometre sırası (bizde 2)

-- ---- SABİT AYARLAR ----
local G             = 9.80665   -- Yerçekimi (m/s^2)
local KALIBRE_ORNEK = 50        -- Yüzey kalibrasyonu için ölçüm sayısı
local MEDYAN_BOYUT  = 5         -- Medyan pencere boyutu (tek sayı olmalı)
local MIN_BASINC_PA = 50000     -- Bunun altı fiziksel olarak imkânsız
local MAX_BASINC_PA = 300000    -- ~20 m derinlik
local PERIYOT_MS    = 50        -- 50 ms = saniyede 20 ölçüm

-- ---- DURUM ----
local yuzey_basinci  = nil      -- Pa, nil = henüz kalibre edilmedi
local kalibre_toplam = 0
local kalibre_sayac  = 0
local pencere        = {}       -- Medyan için son ölçümler
local filtreli       = nil      -- Filtreli derinlik (m)
local bar30_var      = nil      -- Son görülen Bar30 durumu (mesajı bir kez atmak için)

-- Son MEDYAN_BOYUT ölçümün ortancasını döndürür
local function medyan(dizi)
  local kopya = {}
  for i = 1, #dizi do kopya[i] = dizi[i] end
  table.sort(kopya)
  return kopya[math.floor(#kopya / 2) + 1]
end

local function update()
  -- Bar30 var mı? BARO_PRIMARY sıradaki sensör sağlıklı değilse ArduSub
  -- get_pressure()'ı sessizce iç barometreye çevirir. O zaman hiçbir şey yayınlama.
  local bar30_sira = P_BARO_PRIMARY:get()
  local saglikli = bar30_sira and baro:healthy(math.floor(bar30_sira))
  if not saglikli then
    if bar30_var ~= false then
      gcs:send_text(4, "BAR30 YOK: derinlik yayinlanmiyor")
      bar30_var = false
    end
    pencere  = {}           -- eski ölçümler yeni ölçümlere karışmasın
    filtreli = nil
    if yuzey_basinci == nil then  -- yarım kalan kalibrasyonu baştan başlat
      kalibre_toplam = 0
      kalibre_sayac  = 0
    end
    return update, PERIYOT_MS
  end
  if bar30_var ~= true then
    gcs:send_text(6, "BAR30 bulundu")
    bar30_var = true
  end

  local basinc = baro:get_pressure()   -- Pascal

  -- Geçersiz ölçümü atla
  if (not basinc) or basinc < MIN_BASINC_PA or basinc > MAX_BASINC_PA then
    return update, PERIYOT_MS
  end

  -- Yüzey kalibrasyonu (sadece motorlar kapalıyken)
  if yuzey_basinci == nil then
    if not arming:is_armed() then
      kalibre_toplam = kalibre_toplam + basinc
      kalibre_sayac  = kalibre_sayac + 1
      if kalibre_sayac >= KALIBRE_ORNEK then
        yuzey_basinci = kalibre_toplam / kalibre_sayac
        gcs:send_text(6, string.format("BAR30: yuzey basinci %.0f Pa", yuzey_basinci))
      end
    end
    return update, PERIYOT_MS
  end

  -- Ham derinlik (m)
  local yogunluk = P_YOGUN:get()
  local ham = (basinc - yuzey_basinci) / (yogunluk * G)

  -- 1) MEDYAN: pencereye ekle, eskiyi çıkar
  table.insert(pencere, ham)
  if #pencere > MEDYAN_BOYUT then table.remove(pencere, 1) end
  local med = medyan(pencere)

  -- 2) EMA
  local alfa = math.max(0.01, math.min(1.0, P_ALFA:get()))
  if filtreli == nil then
    filtreli = med
  else
    filtreli = filtreli + alfa * (med - filtreli)
  end

  -- QGroundControl'e gönder (cm) ve log'a yaz
  gcs:send_named_float("BAR30_HAM", ham * 100)
  gcs:send_named_float("BAR30_FLT", filtreli * 100)
  logger:write("BR30", "Ham,Med,Filt", "fff", ham, med, filtreli)

  return update, PERIYOT_MS
end

gcs:send_text(6, "BAR30 filtresi basladi")
return update()
