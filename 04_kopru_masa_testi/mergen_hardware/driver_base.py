"""Firmware-bağımsız araç sürücü sözleşmesi (Hardware Abstraction Layer).

Yeni otopilot / alt seviye firmware seçildiğinde (ör. yeni STM32/ESP32 seri/CAN
protokolü, Pixhawk/ArduSub MAVLink vb.) yalnızca bu `VehicleDriver` sınıfından
yeni bir alt sınıf türetilir. Algılama, navigasyon, kontrol, görev makinesi ve
Foxglove yer istasyonunda TEK SATIR değişiklik gerekmez.

Eksen kuralı (ROS 2 REP-103 gövde eksenleri - FLU):
  surge    : +1.0 = tam ileri,   -1.0 = tam geri
  sway     : +1.0 = tam sola,    -1.0 = tam sağa
  heave    : +1.0 = tam yukarı,  -1.0 = tam aşağı (dalış)
  yaw_rate : +1.0 = sola (CCW),  -1.0 = sağa (CW)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field


@dataclass
class VehicleCommand:
    surge: float = 0.0      # -1..1 (+ ileri)
    sway: float = 0.0       # -1..1 (+ sola)
    heave: float = 0.0      # -1..1 (+ yukarı)
    yaw_rate: float = 0.0   # -1..1 (+ sola / CCW)


@dataclass
class VehicleTelemetry:
    armed: bool = False
    estop_active: bool = False
    roll_deg: float = 0.0             # + sancak aşağı
    pitch_deg: float = 0.0            # + burun yukarı
    yaw_deg: float = 0.0              # 0..360 pusula (0=kuzey, +saat yönü/sağa)
    depth_m: float = 0.0              # 0=yüzey, + aşağı
    target_depth_m: float = 0.0
    target_yaw_deg: float = 0.0
    thruster_efforts: list[float] = field(default_factory=lambda: [0.0] * 8)
    battery_voltage: float = 16.0
    gps_valid: bool = False
    gps_lat: float = 0.0
    gps_lon: float = 0.0
    gps_alt_m: float = 0.0
    flight_mode: str = ""


class VehicleDriver(ABC):
    """Tüm alt seviye araç sürücülerinin (simülatör veya gerçek kart) arayüzü."""

    name: str = "abstract"

    @abstractmethod
    def connect(self) -> None:
        """Donanım veya simülatör bağlantısını başlat."""

    @abstractmethod
    def close(self) -> None:
        """Güvenli kapanış: motorları kes ve kaynakları serbest bırak."""

    @abstractmethod
    def set_armed(self, armed: bool) -> tuple[bool, str]:
        """Motorları etkinleştir (True) veya kapat (False)."""

    @abstractmethod
    def emergency_stop(self) -> tuple[bool, str]:
        """Acil durdurma: tüm motorları anında sıfırla ve disarm et."""

    @abstractmethod
    def stop_motion(self) -> tuple[bool, str]:
        """Manuel/otonom hareket komutlarını sıfırla (derinlik/yön tutma sürebilir)."""

    @abstractmethod
    def set_velocity(self, cmd: VehicleCommand, now_s: float) -> None:
        """Normalize hız/itki komutu uygula."""

    @abstractmethod
    def set_depth(self, depth_m: float) -> tuple[bool, str]:
        """Hedef derinliği (metre, >= 0) ayarla."""

    @abstractmethod
    def turn_relative(self, delta_deg: float) -> tuple[bool, str]:
        """Hedef pusulaya göreli açı (+ sağa / CW, - sola / CCW) ekle."""

    @abstractmethod
    def calibrate_depth(self) -> tuple[bool, str]:
        """Yüzey basıncı / derinlik sıfırlaması yap."""

    @abstractmethod
    def step(self, dt_s: float, now_s: float) -> None:
        """Periyodik güncelleme (simülatör adımı veya seri okuma/yazma döngüsü)."""

    @abstractmethod
    def read_telemetry(self) -> VehicleTelemetry:
        """Son araç durumunu döndür."""
