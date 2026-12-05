import math
import unittest

from mergen_hardware.ardusub_mavlink_driver import (
    ARDUSUB_MODE_ALT_HOLD,
    ARDUSUB_MODE_MANUAL,
    ArduSubConfig,
    ArduSubMavlinkDriver,
    bar30_pressure_to_depth_m,
    rep103_to_ardusub_manual,
)
from mergen_hardware.driver_base import VehicleCommand


class _FakeMsg:
    def __init__(self, mtype: str, **kwargs):
        self._type = mtype
        for k, v in kwargs.items():
            setattr(self, k, v)

    def get_type(self) -> str:
        return self._type


class _FakeMav:
    def __init__(self):
        self.commands = []
        self.manuals = []
        self.heartbeats = 0
        self.depth_targets = []

    def command_long_send(self, tsys, tcomp, cmd, conf, p1, p2, p3, p4, p5, p6, p7):
        self.commands.append((cmd, p1, p2))

    def manual_control_send(self, tsys, x, y, z, r, buttons):
        self.manuals.append((x, y, z, r, buttons))

    def heartbeat_send(self, mtype, autop, bmode, cmode, status):
        self.heartbeats += 1

    def set_position_target_global_int_send(self, *args):
        # args[7] = alt (-depth_m)
        self.depth_targets.append(args[7])


class _FakeConn:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.mav = _FakeMav()
        self.rx_queue = []
        self.closed = False

    def recv_match(self, blocking=False):
        return self.rx_queue.pop(0) if self.rx_queue else None

    def close(self):
        self.closed = True


class TestArduSubMavlinkDriver(unittest.TestCase):
    def test_axis_sign_conversion_rep103_to_ardusub(self):
        # Nötr komut -> z = 500 (ArduSub'da 0 değil!)
        self.assertEqual(rep103_to_ardusub_manual(VehicleCommand()), (0, 0, 500, 0))
        # İleri (+1), Sola sway (+1 -> y=-1000), Yukarı (+1 -> z=1000), Sola yaw (+1 -> r=-1000)
        self.assertEqual(
            rep103_to_ardusub_manual(VehicleCommand(surge=1.0, sway=1.0, heave=1.0, yaw_rate=1.0)),
            (1000, -1000, 1000, -1000),
        )
        # Tam dalış (heave=-1 -> z=0)
        self.assertEqual(rep103_to_ardusub_manual(VehicleCommand(heave=-1.0)), (0, 0, 0, 0))

    def test_bar30_pressure_to_depth_m(self):
        # Deniz suyunda (1025 kg/m³) ~100.5 mbar artış ≈ 1.0 m derinlik
        d = bar30_pressure_to_depth_m(1113.77, surface_pressure_mbar=1013.25, water_density_kgm3=1025.0)
        self.assertAlmostEqual(d, 1.0, delta=0.02)
        self.assertEqual(bar30_pressure_to_depth_m(990.0, 1013.25), 0.0)

    def test_full_lifecycle_telemetry_depth_gps_and_estop(self):
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(
            ArduSubConfig(cmd_timeout_s=0.5, heartbeat_period_s=1.0),
            mav_factory=lambda *_: conn,
        )
        drv.connect()
        # connect() 6 adet telemetri akış aralığı (MAV_CMD_SET_MESSAGE_INTERVAL=511) istemeli
        interval_cmds = [c for c in conn.mav.commands if c[0] == 511]
        self.assertEqual(len(interval_cmds), 6)

        # Telemetri paketlerini enjekte et (Cube -> Jetson)
        conn.rx_queue.extend(
            [
                _FakeMsg("HEARTBEAT", base_mode=128, custom_mode=ARDUSUB_MODE_ALT_HOLD),
                _FakeMsg("ATTITUDE", roll=math.radians(3.0), pitch=math.radians(-2.0), yaw=math.radians(90.0)),
                _FakeMsg("SCALED_PRESSURE3", press_abs=1013.25),  # yüzey oto-kalibrasyon
                _FakeMsg("SCALED_PRESSURE3", press_abs=1214.29),  # ~2.0 m derinlik
                _FakeMsg("SYS_STATUS", voltage_battery=15800),
                _FakeMsg("GPS_RAW_INT", fix_type=3, lat=407201000, lon=298202000, alt=1500),
                _FakeMsg(
                    "SERVO_OUTPUT_RAW",
                    servo1_raw=1700,
                    servo2_raw=1700,
                    servo3_raw=1500,
                    servo4_raw=1500,
                    servo5_raw=1300,
                    servo6_raw=1300,
                    servo7_raw=1500,
                    servo8_raw=1500,
                ),
            ]
        )

        drv.set_armed(True)
        drv.set_depth(2.5)
        drv.set_velocity(VehicleCommand(surge=0.6, sway=0.4, yaw_rate=-0.2), now_s=1.0)
        drv.step(0.05, now_s=1.05)

        tlm = drv.read_telemetry()
        self.assertTrue(tlm.armed)
        self.assertEqual(tlm.flight_mode, "ALT_HOLD")
        self.assertAlmostEqual(tlm.yaw_deg, 90.0, delta=0.1)
        self.assertAlmostEqual(tlm.depth_m, 2.0, delta=0.05)
        self.assertAlmostEqual(tlm.battery_voltage, 15.8, delta=0.01)
        self.assertTrue(tlm.gps_valid)
        self.assertAlmostEqual(tlm.gps_lat, 40.7201, delta=1e-5)
        self.assertAlmostEqual(tlm.thruster_efforts[0], 0.5, delta=0.01)
        self.assertAlmostEqual(tlm.thruster_efforts[4], -0.5, delta=0.01)

        # 1 Hz Heartbeat + derinlik hedefi (-2.5 m) + doğru işaretli MANUAL_CONTROL gönderilmiş olmalı
        self.assertEqual(conn.mav.heartbeats, 1)
        self.assertEqual(conn.mav.depth_targets[-1], -2.5)
        self.assertEqual(conn.mav.manuals[-1][:4], (600, -400, 500, 200))

        # Komut zaman aşımı (0.5 s sonra) -> nötr MANUAL_CONTROL (0, 0, 500, 0)
        drv.step(0.05, now_s=2.2)
        self.assertEqual(conn.mav.manuals[-1][:4], (0, 0, 500, 0))
        self.assertEqual(conn.mav.heartbeats, 2)

        # E-STOP -> zorla disarm magic kodu (21196) gönderilmeli!
        drv.emergency_stop()
        self.assertFalse(drv.read_telemetry().armed)
        self.assertTrue(drv.read_telemetry().estop_active)
        self.assertIn((400, 0.0, 21196.0), conn.mav.commands)

        # STATUSTEXT (PreArm uyarıları) yakalanmalı
        conn.rx_queue.append(_FakeMsg("STATUSTEXT", text="PreArm: Safety Switch\x00"))
        drv._poll_rx()
        self.assertEqual(drv.pop_status_texts(), ["PreArm: Safety Switch"])
        self.assertEqual(drv.pop_status_texts(), [])

        drv.close()
        self.assertTrue(conn.closed)

    def test_ignores_cube_orange_adsb_heartbeat(self):
        """Cube Orange ADS-B kartının (type=27, autopilot=8) sahte DISARMED heartbeat'i motorları kesmemeli!"""
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(ArduSubConfig(cmd_timeout_s=0.5), mav_factory=lambda *_: conn)
        drv.connect()
        # Önce gerçek ArduSub otopilotu (type=12, autopilot=3, ARMED, MANUAL=19)
        conn.rx_queue.append(_FakeMsg("HEARTBEAT", type=12, autopilot=3, base_mode=128 + 81, custom_mode=19))
        # Ardından Cube Orange ADS-B kartının sahte DISARMED/STABILIZE heartbeat'i
        conn.rx_queue.append(_FakeMsg("HEARTBEAT", type=27, autopilot=8, base_mode=4, custom_mode=0))
        drv.set_velocity(VehicleCommand(surge=0.5, sway=-0.4), now_s=1.0)
        drv.step(0.05, now_s=1.05)

        tlm = drv.read_telemetry()
        self.assertTrue(tlm.armed)
        self.assertEqual(tlm.flight_mode, "MANUAL")
        # ADS-B heartbeat'i yüzünden motor komutu sıfırlanmamış olmalı!
        self.assertEqual(conn.mav.manuals[-1][:4], (500, 400, 500, 0))

    def test_depth_source_vfr_hud_priority_and_bar30_mode(self):
        """Varsayılan 'vfr_hud' modunda Cube Orange'ın kendi derinliği (-VFR_HUD.alt) öncelikli olmalı."""
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(ArduSubConfig(depth_source="vfr_hud"), mav_factory=lambda *_: conn)
        drv.connect()
        conn.rx_queue.extend(
            [
                _FakeMsg("SCALED_PRESSURE3", press_abs=1013.25),
                _FakeMsg("SCALED_PRESSURE3", press_abs=1214.29),  # yerel hesap ~2.0 m
                _FakeMsg("VFR_HUD", alt=-1.35, heading=45.0),     # Cube Orange kalibreli Bar30 derinliği 1.35 m
            ]
        )
        drv._poll_rx()
        self.assertAlmostEqual(drv.read_telemetry().depth_m, 1.35, delta=0.01)

        # 'bar30' modunda ise yerel Bar30 (SCALED_PRESSURE3) hesabı öncelikli olmalı
        conn2 = _FakeConn()
        drv2 = ArduSubMavlinkDriver(ArduSubConfig(depth_source="bar30"), mav_factory=lambda *_: conn2)
        drv2.connect()
        conn2.rx_queue.extend(
            [
                _FakeMsg("SCALED_PRESSURE3", press_abs=1013.25),
                _FakeMsg("SCALED_PRESSURE3", press_abs=1214.29),
                _FakeMsg("VFR_HUD", alt=-1.35, heading=45.0),
            ]
        )
        drv2._poll_rx()
        self.assertAlmostEqual(drv2.read_telemetry().depth_m, 2.0, delta=0.05)

    def test_bar30_is_scaled_pressure3_on_cube_orange(self):
        """Cube Orange'da Bar30 3. barometredir: SCALED_PRESSURE3 istenmeli ve okunmalı,
        SCALED_PRESSURE2 (kartın kendi iç barometresi) derinlik için kullanılmamalı."""
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(
            ArduSubConfig(depth_source="bar30", water_density_kgm3=997.0),
            mav_factory=lambda *_: conn,
        )
        drv.connect()
        requested = [int(c[1]) for c in conn.mav.commands if c[0] == 511]
        self.assertIn(143, requested)       # SCALED_PRESSURE3
        self.assertNotIn(137, requested)    # SCALED_PRESSURE2 değil

        conn.rx_queue.extend(
            [
                _FakeMsg("HEARTBEAT", base_mode=0, custom_mode=ARDUSUB_MODE_MANUAL),
                _FakeMsg("SCALED_PRESSURE2", press_abs=950.0),   # iç barometre: yok sayılmalı
                _FakeMsg("SCALED_PRESSURE3", press_abs=917.6),   # rakımlı havuz yüzeyi
                _FakeMsg("SCALED_PRESSURE3", press_abs=927.38),  # ~10 cm tatlı su
            ]
        )
        drv._poll_rx()
        self.assertAlmostEqual(drv._surface_mbar, 917.6, delta=0.01)
        self.assertAlmostEqual(drv.read_telemetry().depth_m, 0.10, delta=0.005)

    def test_surface_calibration_skipped_while_armed(self):
        """Araç ARM iken (ör. suyun altında yeniden başlarsa) yüzey sıfırı alınmamalı."""
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(ArduSubConfig(depth_source="bar30"), mav_factory=lambda *_: conn)
        drv.connect()
        conn.rx_queue.extend(
            [
                _FakeMsg("HEARTBEAT", base_mode=128, custom_mode=ARDUSUB_MODE_MANUAL),
                _FakeMsg("SCALED_PRESSURE3", press_abs=1000.0),
            ]
        )
        drv._poll_rx()
        self.assertFalse(drv._surface_calibrated)

    def test_bar30_message_is_configurable(self):
        """Farklı bir kartta Bar30 2. barometre ise ayarla SCALED_PRESSURE2 seçilebilmeli."""
        conn = _FakeConn()
        drv = ArduSubMavlinkDriver(
            ArduSubConfig(depth_source="bar30", bar30_message="SCALED_PRESSURE2"),
            mav_factory=lambda *_: conn,
        )
        drv.connect()
        requested = [int(c[1]) for c in conn.mav.commands if c[0] == 511]
        self.assertIn(137, requested)
        conn.rx_queue.extend(
            [
                _FakeMsg("SCALED_PRESSURE2", press_abs=1013.25),
                _FakeMsg("SCALED_PRESSURE2", press_abs=1214.29),
            ]
        )
        drv._poll_rx()
        self.assertAlmostEqual(drv.read_telemetry().depth_m, 2.0, delta=0.05)

    def test_hil_bridge_safe_scaling_and_watchdog(self):
        import importlib.util
        from pathlib import Path

        bridge_path = Path(__file__).resolve().parents[3] / "scripts" / "cube_hil_bridge.py"
        spec = importlib.util.spec_from_file_location("cube_hil_bridge", bridge_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        pkt = {"armed": True, "estop": False, "surge": 0.4, "sway": -0.6, "heave": -0.8, "yaw_rate": 0.5}
        cmd = mod.compute_safe_hil_cmd(pkt, power_scale=0.25, allow_heave=True, stale=False)
        self.assertAlmostEqual(cmd.surge, 0.10, places=4)
        self.assertAlmostEqual(cmd.sway, -0.15, places=4)
        self.assertAlmostEqual(cmd.heave, -0.20, places=4)
        self.assertAlmostEqual(cmd.yaw_rate, 0.125, places=4)

        # allow_heave=False iken dikey sıfır olmalı
        cmd_no_h = mod.compute_safe_hil_cmd(pkt, power_scale=0.25, allow_heave=False, stale=False)
        self.assertEqual(cmd_no_h.heave, 0.0)
        self.assertAlmostEqual(cmd_no_h.sway, -0.15, places=4)

        # Bayat (stale) veya estop veya disarmed iken tüm motorlar sıfır olmalı
        self.assertEqual(mod.compute_safe_hil_cmd(pkt, 0.5, True, stale=True), VehicleCommand())
        self.assertEqual(mod.compute_safe_hil_cmd({**pkt, "estop": True}, 0.5, True, False), VehicleCommand())
        self.assertEqual(mod.compute_safe_hil_cmd({**pkt, "armed": False}, 0.5, True, False), VehicleCommand())

    def test_mac_usb_bench_safe_command_gating(self):
        import importlib.util
        from pathlib import Path
        from mergen_mission.lane_mission_fsm import MissionStepOutput

        bench_path = Path(__file__).resolve().parents[3] / "scripts" / "mac_usb_bench.py"
        spec = importlib.util.spec_from_file_location("mac_usb_bench", bench_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        # TRACK durumunda güç ölçeği uygulanmalı
        out_track = MissionStepOutput(surge=0.4, sway=-0.4, yaw_rate=0.2, state="TRACK")
        cmd = mod.fsm_to_safe_vehicle_cmd(out_track, power_scale=0.25, stop_on_lost=True, allow_surge=True)
        self.assertAlmostEqual(cmd.surge, 0.10, places=4)
        self.assertAlmostEqual(cmd.sway, -0.10, places=4)
        self.assertAlmostEqual(cmd.yaw_rate, 0.05, places=4)
        self.assertEqual(cmd.heave, 0.0)

        # allow_surge=False iken sadece yanal + dönüş aktif olmalı
        cmd_ns = mod.fsm_to_safe_vehicle_cmd(out_track, power_scale=0.25, stop_on_lost=True, allow_surge=False)
        self.assertEqual(cmd_ns.surge, 0.0)
        self.assertAlmostEqual(cmd_ns.sway, -0.10, places=4)

        # stop_on_lost=True iken LOST/SEARCH durumunda motorlar durmalı
        out_lost = MissionStepOutput(surge=0.24, sway=0.3, state="LOST")
        self.assertEqual(mod.fsm_to_safe_vehicle_cmd(out_lost, 0.25, stop_on_lost=True, allow_surge=True), VehicleCommand())
        # stop_on_lost=False iken tam arama akışı geçmeli
        cmd_search = mod.fsm_to_safe_vehicle_cmd(out_lost, 0.25, stop_on_lost=False, allow_surge=True)
        self.assertAlmostEqual(cmd_search.surge, 0.06, places=4)


if __name__ == "__main__":
    unittest.main()
