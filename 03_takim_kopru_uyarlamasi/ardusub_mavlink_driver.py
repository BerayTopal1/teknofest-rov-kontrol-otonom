"""Cube Orange (ArduSub) <-> Jetson Orin Nano doğrudan MAVLink 2 sürücüsü (`pymavlink`).

Fiziksel bağlantı:
  - Önerilen: Jetson 40-pin GPIO UART (`/dev/ttyTHS1`, 921600 bps) <-> Cube Orange `TELEM2`
  - Alternatif: FTDI USB-UART (`/dev/cube_orange`) veya `mavlink-router` UDP (`udpin:0.0.0.0:14550`)

Eksen dönüşümü (ROS 2 REP-103 -> ArduSub MANUAL_CONTROL):
  - surge    (+1 ileri)  -> x = +1000
  - sway     (+1 sola)   -> y = -1000  (ArduSub'da +y sağa!)
  - heave    (+1 yukarı) -> z = 500 + 500 * heave  (ArduSub'da 500 nötr!)
  - yaw_rate (+1 sola)   -> r = -1000  (ArduSub'da +r sağa/CW!)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable

from .driver_base import VehicleCommand, VehicleDriver, VehicleTelemetry

# ArduSub özel uçuş modu kimlikleri (custom_mode)
ARDUSUB_MODE_STABILIZE = 0
ARDUSUB_MODE_ALT_HOLD = 2
ARDUSUB_MODE_MANUAL = 19

_MODE_NAMES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    9: "SURFACE",
    19: "MANUAL",
}

# MAVLink sabitleri (pymavlink olmadan da saf Python birim testlerinde çalışabilmesi için)
_MAV_TYPE_GCS = 6
_MAV_TYPE_ADSB = 27
_MAV_AUTOPILOT_INVALID = 8
_MAV_COMP_ID_AUTOPILOT1 = 1
_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
_MAV_MODE_FLAG_SAFETY_ARMED = 128
_MAV_CMD_DO_SET_MODE = 176
_MAV_CMD_COMPONENT_ARM_DISARM = 400
_MAV_CMD_SET_MESSAGE_INTERVAL = 511
_MAV_FRAME_GLOBAL_INT = 5
# SET_POSITION_TARGET_GLOBAL_INT: yalnızca `alt` (derinlik = -z) alanını etkinleştir
_MASK_DEPTH_ONLY = 0x0FFB
_FORCE_DISARM_MAGIC = 21196.0
# Bar30'un hangi barometre örneği olarak geldiğine göre MAVLink mesaj kimliği
_BAR30_MSG_IDS = {"SCALED_PRESSURE": 29, "SCALED_PRESSURE2": 137, "SCALED_PRESSURE3": 143}


def _clamp(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, float(v)))


def _shortest_angle_deg(target_deg: float, current_deg: float) -> float:
    return ((target_deg - current_deg + 180.0) % 360.0) - 180.0


def rep103_to_ardusub_manual(cmd: VehicleCommand) -> tuple[int, int, int, int]:
    """REP-103 normalize hız komutunu ArduSub `MANUAL_CONTROL` (x, y, z, r) değerlerine çevirir."""
    x = int(round(_clamp(cmd.surge) * 1000.0))
    y = int(round(_clamp(-cmd.sway) * 1000.0))
    z = int(round(500.0 + _clamp(cmd.heave) * 500.0))
    z = max(0, min(1000, z))
    r = int(round(_clamp(-cmd.yaw_rate) * 1000.0))
    return x, y, z, r


def bar30_pressure_to_depth_m(
    press_abs_mbar: float,
    surface_pressure_mbar: float = 1013.25,
    water_density_kgm3: float = 1025.0,
) -> float:
    """Bar30 (MS5837) mutlak basıncını (mbar/hPa) metre cinsinden su derinliğine çevirir."""
    delta_pa = (float(press_abs_mbar) - float(surface_pressure_mbar)) * 100.0
    if delta_pa <= 0.0:
        return 0.0
    return delta_pa / (max(900.0, float(water_density_kgm3)) * 9.80665)


@dataclass
class ArduSubConfig:
    connection_url: str = "/dev/ttyTHS1"
    baudrate: int = 921600
    cmd_timeout_s: float = 0.6
    heartbeat_period_s: float = 1.0
    heartbeat_timeout_s: float = 5.0
    water_density_kgm3: float = 1025.0     # Deniz suyu 1025, tatlı su havuzu 997
    surface_pressure_mbar: float = 1013.25
    depth_source: str = "vfr_hud"          # "vfr_hud" (Cube Orange Bar30 derinliği) | "bar30" (yerel Bar30 basınç hesabı)
    # Cube Orange'ın 2 iç barometresi SCALED_PRESSURE ve SCALED_PRESSURE2'dir; harici Bar30
    # (I2C) 3. barometre olduğu için SCALED_PRESSURE3 olarak gelir.
    bar30_message: str = "SCALED_PRESSURE3"
    # Açılışta yüzey basıncı oto-kalibrasyonu için kabul edilen aralık (mbar).
    # Rakımlı havuzlarda yüzey basıncı 1013 mbar'ın epey altında olabilir (ör. ~917 mbar).
    surface_min_mbar: float = 700.0
    surface_max_mbar: float = 1100.0
    source_system: int = 255
    source_component: int = 191            # MAV_COMP_ID_ONBOARD_COMPUTER
    max_depth_m: float = 15.0


class ArduSubMavlinkDriver(VehicleDriver):
    """Cube Orange (ArduSub) için MAVLink 2 donanım sürücüsü."""

    name = "ardusub_mavlink"

    def __init__(
        self,
        cfg: ArduSubConfig | None = None,
        mav_factory: Callable[[str, int, int, int], Any] | None = None,
    ):
        self.cfg = cfg or ArduSubConfig()
        self._mav_factory = mav_factory
        self._conn: Any = None
        self._tlm = VehicleTelemetry()
        self._cmd = VehicleCommand()
        self._last_cmd_s = -1e9
        self._last_hb_tx_s = -1e9
        self._connected = False
        self._has_bar30 = False
        self._has_vfr_hud = False
        self._last_vfr_depth_m = 0.0
        self._vfr_depth_offset_m = 0.0
        self._last_bar30_mbar = self.cfg.surface_pressure_mbar
        self._surface_mbar = self.cfg.surface_pressure_mbar
        self._surface_calibrated = False
        self._active_mode_id = ARDUSUB_MODE_STABILIZE
        self._heading_hold_active = False
        self._status_texts: list[str] = []
        self._autopilot_sys: int = 1
        self._autopilot_comp: int = _MAV_COMP_ID_AUTOPILOT1

    def pop_status_texts(self) -> list[str]:
        """Cube Orange'dan gelen son MAVLink STATUSTEXT (ör. PreArm uyarıları) mesajlarını döndürür."""
        msgs = list(self._status_texts)
        self._status_texts.clear()
        return msgs

    @staticmethod
    def _is_autopilot_heartbeat(msg: Any) -> bool:
        """Cube Orange ADS-B (type=27, autopilot=8) veya GCS heartbeat'lerini eler."""
        mtype = int(getattr(msg, "type", 12))
        autopilot = int(getattr(msg, "autopilot", 3))
        if autopilot == _MAV_AUTOPILOT_INVALID or mtype in (_MAV_TYPE_GCS, _MAV_TYPE_ADSB):
            return False
        return True

    def _target_sys(self) -> int:
        if self._autopilot_sys > 0:
            return self._autopilot_sys
        return int(getattr(self._conn, "target_system", 1) or 1)

    def _target_comp(self) -> int:
        if self._autopilot_comp > 0:
            return self._autopilot_comp
        return int(getattr(self._conn, "target_component", _MAV_COMP_ID_AUTOPILOT1) or _MAV_COMP_ID_AUTOPILOT1)

    def _send_command_long(
        self,
        command: int,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
    ) -> None:
        if self._conn is None:
            return
        self._conn.mav.command_long_send(
            self._target_sys(),
            self._target_comp(),
            int(command),
            0,
            float(p1),
            float(p2),
            float(p3),
            float(p4),
            float(p5),
            float(p6),
            float(p7),
        )

    def _set_flight_mode(self, custom_mode_id: int) -> None:
        self._active_mode_id = int(custom_mode_id)
        self._send_command_long(
            _MAV_CMD_DO_SET_MODE,
            p1=float(_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            p2=float(custom_mode_id),
        )

    def _request_telemetry_streams(self) -> None:
        # Yalnızca gereken MAVLink 2 mesajlarını ideal hızlarda iste (TELEM2 bant genişliği temiz kalır)
        bar30_msg_id = _BAR30_MSG_IDS.get(self.cfg.bar30_message, 143)
        intervals_us = (
            (30, 20_000),   # ATTITUDE: 50 Hz
            (74, 50_000),   # VFR_HUD: 20 Hz
            (bar30_msg_id, 50_000),  # SCALED_PRESSURE3 (Bar30, varsayılan): 20 Hz
            (36, 100_000),  # SERVO_OUTPUT_RAW (8 motor PWM): 10 Hz
            (24, 200_000),  # GPS_RAW_INT (yüzey GPS): 5 Hz
            (1, 500_000),   # SYS_STATUS (batarya): 2 Hz
        )
        for msg_id, period_us in intervals_us:
            self._send_command_long(_MAV_CMD_SET_MESSAGE_INTERVAL, p1=float(msg_id), p2=float(period_us))

    def connect(self) -> None:
        if self._mav_factory is not None:
            self._conn = self._mav_factory(
                self.cfg.connection_url,
                self.cfg.baudrate,
                self.cfg.source_system,
                self.cfg.source_component,
            )
        else:
            import time as _time
            from pymavlink import mavutil

            self._conn = mavutil.mavlink_connection(
                self.cfg.connection_url,
                baud=self.cfg.baudrate,
                source_system=self.cfg.source_system,
                source_component=self.cfg.source_component,
                dialect="ardupilotmega",
            )
            if self.cfg.heartbeat_timeout_s > 0.0:
                # Cube Orange yerleşik ADS-B (type=27, autopilot=8) yerine gerçek otopilot HEARTBEAT'ini bekle!
                deadline = _time.monotonic() + self.cfg.heartbeat_timeout_s
                while _time.monotonic() < deadline:
                    hb = self._conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
                    if hb is not None and self._is_autopilot_heartbeat(hb):
                        self._autopilot_sys = int(hb.get_srcSystem() or 1)
                        self._autopilot_comp = int(hb.get_srcComponent() or _MAV_COMP_ID_AUTOPILOT1)
                        self._tlm.armed = bool(int(getattr(hb, "base_mode", 0)) & _MAV_MODE_FLAG_SAFETY_ARMED)
                        self._active_mode_id = int(getattr(hb, "custom_mode", 0))
                        self._tlm.flight_mode = _MODE_NAMES.get(self._active_mode_id, str(self._active_mode_id))
                        break

        self._connected = True
        self._request_telemetry_streams()

    def close(self) -> None:
        if self._conn is not None:
            try:
                self.emergency_stop()
            except Exception:
                pass
            if hasattr(self._conn, "close"):
                try:
                    self._conn.close()
                except Exception:
                    pass
        self._connected = False

    def set_armed(self, armed: bool) -> tuple[bool, str]:
        if armed:
            self._tlm.estop_active = False
            self._send_command_long(_MAV_CMD_COMPONENT_ARM_DISARM, p1=1.0, p2=0.0)
            self._tlm.armed = True
            return True, "Cube Orange ARM komutu gönderildi"
        self._cmd = VehicleCommand()
        self._send_manual(self._cmd)
        self._send_command_long(_MAV_CMD_COMPONENT_ARM_DISARM, p1=0.0, p2=0.0)
        self._tlm.armed = False
        return True, "Cube Orange DISARM komutu gönderildi"

    def emergency_stop(self) -> tuple[bool, str]:
        self._cmd = VehicleCommand()
        self._heading_hold_active = False
        self._tlm.estop_active = True
        self._tlm.armed = False
        self._tlm.thruster_efforts = [0.0] * 8
        self._send_manual(self._cmd)
        # ArduPilot zorla disarm (21196) -> anında tüm motorları 0 PWM'e çeker!
        self._send_command_long(_MAV_CMD_COMPONENT_ARM_DISARM, p1=0.0, p2=_FORCE_DISARM_MAGIC)
        return True, "ACİL DURDURMA (E-STOP): Cube Orange zorla DISARM edildi"

    def stop_motion(self) -> tuple[bool, str]:
        self._cmd = VehicleCommand()
        self._heading_hold_active = False
        self._send_manual(self._cmd)
        return True, "Hareket komutları sıfırlandı (derinlik tutma korunur)"

    def set_velocity(self, cmd: VehicleCommand, now_s: float) -> None:
        if self._tlm.estop_active:
            return
        self._cmd = VehicleCommand(
            surge=_clamp(cmd.surge),
            sway=_clamp(cmd.sway),
            heave=_clamp(cmd.heave),
            yaw_rate=_clamp(cmd.yaw_rate),
        )
        if abs(self._cmd.yaw_rate) > 1e-3:
            self._heading_hold_active = False
        self._last_cmd_s = now_s

    def set_depth(self, depth_m: float) -> tuple[bool, str]:
        target = max(0.0, min(self.cfg.max_depth_m, float(depth_m)))
        self._tlm.target_depth_m = target
        if self._active_mode_id != ARDUSUB_MODE_ALT_HOLD:
            self._set_flight_mode(ARDUSUB_MODE_ALT_HOLD)
        if self._conn is not None:
            # ArduSub resmi ALT_HOLD derinlik hedefi: alt = -depth_m (metre, yüzey=0, aşağı negatif)
            self._conn.mav.set_position_target_global_int_send(
                0,
                self._target_sys(),
                self._target_comp(),
                _MAV_FRAME_GLOBAL_INT,
                _MASK_DEPTH_ONLY,
                0,
                0,
                -target,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
        return True, f"Cube Orange ALT_HOLD hedef derinlik: {target:.2f} m"

    def turn_relative(self, delta_deg: float) -> tuple[bool, str]:
        self._tlm.target_yaw_deg = (self._tlm.yaw_deg + float(delta_deg)) % 360.0
        self._heading_hold_active = True
        return True, f"Hedef pusula: {self._tlm.target_yaw_deg:.1f}°"

    def calibrate_depth(self) -> tuple[bool, str]:
        self._surface_mbar = self._last_bar30_mbar
        self._surface_calibrated = True
        self._vfr_depth_offset_m = self._last_vfr_depth_m if self._has_vfr_hud else 0.0
        self._tlm.depth_m = 0.0
        if self.cfg.depth_source != "bar30" and self._has_vfr_hud:
            return True, f"ROS 2 derinlik ofseti sıfırlandı (Cube VFR_HUD={self._last_vfr_depth_m:.2f} m)"
        return True, f"Bar30 yüzey basıncı sıfırlandı ({self._surface_mbar:.2f} mbar)"

    def _send_manual(self, cmd: VehicleCommand) -> None:
        if self._conn is None:
            return
        x, y, z, r = rep103_to_ardusub_manual(cmd)
        self._conn.mav.manual_control_send(self._target_sys(), x, y, z, r, 0)

    def _poll_rx(self) -> None:
        if self._conn is None:
            return
        # Kuyrukta bekleyen tüm mesajları bloklamadan oku (en fazla 64 mesaj/tick)
        for _ in range(64):
            msg = self._conn.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                # Cube Orange ADS-B kartının (type=27, autopilot=8) sahte DISARMED/STABILIZE heartbeat'ini yok say!
                if not self._is_autopilot_heartbeat(msg):
                    continue
                if hasattr(msg, "get_srcSystem"):
                    s_sys = int(msg.get_srcSystem() or 0)
                    s_comp = int(msg.get_srcComponent() or 0)
                    if s_sys > 0:
                        self._autopilot_sys = s_sys
                    if s_comp > 0:
                        self._autopilot_comp = s_comp
                base_mode = int(getattr(msg, "base_mode", 0))
                custom_mode = int(getattr(msg, "custom_mode", 0))
                self._tlm.armed = bool(base_mode & _MAV_MODE_FLAG_SAFETY_ARMED)
                self._active_mode_id = custom_mode
                self._tlm.flight_mode = _MODE_NAMES.get(custom_mode, str(custom_mode))
            elif mtype == "COMMAND_ACK":
                cmd_id = int(getattr(msg, "command", 0))
                res = int(getattr(msg, "result", 0))
                if res != 0 and cmd_id in (_MAV_CMD_COMPONENT_ARM_DISARM, _MAV_CMD_DO_SET_MODE):
                    self._status_texts.append(f"COMMAND_ACK reddedildi (cmd={cmd_id}, result={res})")
            elif mtype == "ATTITUDE":
                self._tlm.roll_deg = math.degrees(float(getattr(msg, "roll", 0.0)))
                self._tlm.pitch_deg = math.degrees(float(getattr(msg, "pitch", 0.0)))
                self._tlm.yaw_deg = math.degrees(float(getattr(msg, "yaw", 0.0))) % 360.0
            elif mtype == self.cfg.bar30_message:
                press = float(getattr(msg, "press_abs", 0.0))
                if press > 500.0:
                    self._last_bar30_mbar = press
                    # Yüzey sıfırı yalnızca araç DISARM iken alınır (suya dalmışken yanlış sıfır olmasın)
                    if (
                        not self._surface_calibrated
                        and not self._tlm.armed
                        and self.cfg.surface_min_mbar <= press <= self.cfg.surface_max_mbar
                    ):
                        self._surface_mbar = press
                        self._surface_calibrated = True
                    self._has_bar30 = True
                    if self.cfg.depth_source == "bar30" or not self._has_vfr_hud:
                        self._tlm.depth_m = bar30_pressure_to_depth_m(
                            press, self._surface_mbar, self.cfg.water_density_kgm3
                        )
            elif mtype == "VFR_HUD":
                vfr_depth = max(0.0, -float(getattr(msg, "alt", 0.0)))
                self._last_vfr_depth_m = vfr_depth
                self._has_vfr_hud = True
                if self.cfg.depth_source != "bar30" or not self._has_bar30:
                    self._tlm.depth_m = max(0.0, vfr_depth - self._vfr_depth_offset_m)
                if self._tlm.yaw_deg == 0.0 and hasattr(msg, "heading"):
                    self._tlm.yaw_deg = float(msg.heading) % 360.0
            elif mtype == "SYS_STATUS":
                mv = float(getattr(msg, "voltage_battery", 0.0))
                if mv > 0.0:
                    self._tlm.battery_voltage = mv / 1000.0
            elif mtype == "SERVO_OUTPUT_RAW":
                eff = []
                for idx in range(1, 9):
                    pwm = float(getattr(msg, f"servo{idx}_raw", 1500.0))
                    eff.append(_clamp((pwm - 1500.0) / 400.0) if pwm > 800.0 else 0.0)
                self._tlm.thruster_efforts = eff
            elif mtype == "GPS_RAW_INT":
                fix = int(getattr(msg, "fix_type", 0))
                if fix >= 3:
                    self._tlm.gps_valid = True
                    self._tlm.gps_lat = float(getattr(msg, "lat", 0)) * 1e-7
                    self._tlm.gps_lon = float(getattr(msg, "lon", 0)) * 1e-7
                    self._tlm.gps_alt_m = float(getattr(msg, "alt", 0)) * 1e-3
                else:
                    self._tlm.gps_valid = False
            elif mtype == "STATUSTEXT":
                raw_txt = getattr(msg, "text", "")
                if isinstance(raw_txt, bytes):
                    raw_txt = raw_txt.decode("utf-8", errors="ignore")
                txt = str(raw_txt).strip("\x00 ").strip()
                if txt:
                    self._status_texts.append(txt)
                    if len(self._status_texts) > 20:
                        self._status_texts = self._status_texts[-20:]

    def step(self, dt_s: float, now_s: float) -> None:
        del dt_s
        self._poll_rx()

        # 1) Kablosuz yarışma fail-safe'i için zorunlu 1 Hz HEARTBEAT
        if self._conn is not None and (now_s - self._last_hb_tx_s) >= self.cfg.heartbeat_period_s:
            self._conn.mav.heartbeat_send(_MAV_TYPE_GCS, _MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._last_hb_tx_s = now_s

        # 2) Komut zaman aşımı koruması
        if (now_s - self._last_cmd_s) > self.cfg.cmd_timeout_s:
            self._cmd = VehicleCommand()

        if self._tlm.estop_active or not self._tlm.armed:
            self._send_manual(VehicleCommand())
            return

        # 3) Göreli dönüş (turn_relative) aktifse pusula P-kontrolü uygula
        out_cmd = VehicleCommand(
            surge=self._cmd.surge,
            sway=self._cmd.sway,
            heave=self._cmd.heave,
            yaw_rate=self._cmd.yaw_rate,
        )
        if self._heading_hold_active and abs(out_cmd.yaw_rate) < 1e-3:
            err_cw = _shortest_angle_deg(self._tlm.target_yaw_deg, self._tlm.yaw_deg)
            if abs(err_cw) <= 2.5:
                self._heading_hold_active = False
            else:
                # err_cw > 0 (sağa dönmeli) -> REP-103 yaw_rate negatif
                out_cmd.yaw_rate = _clamp(-err_cw / 35.0, -0.55, 0.55)

        self._send_manual(out_cmd)

    def read_telemetry(self) -> VehicleTelemetry:
        return VehicleTelemetry(
            armed=self._tlm.armed,
            estop_active=self._tlm.estop_active,
            roll_deg=self._tlm.roll_deg,
            pitch_deg=self._tlm.pitch_deg,
            yaw_deg=self._tlm.yaw_deg,
            depth_m=self._tlm.depth_m,
            target_depth_m=self._tlm.target_depth_m,
            target_yaw_deg=self._tlm.target_yaw_deg,
            thruster_efforts=list(self._tlm.thruster_efforts),
            battery_voltage=self._tlm.battery_voltage,
            gps_valid=self._tlm.gps_valid,
            gps_lat=self._tlm.gps_lat,
            gps_lon=self._tlm.gps_lon,
            gps_alt_m=self._tlm.gps_alt_m,
            flight_mode=self._tlm.flight_mode,
        )
