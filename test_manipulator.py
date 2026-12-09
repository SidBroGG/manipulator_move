"""Тесты для конфигурации, кинематики шагов/ШИМ и ключевых точек."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from config_loader import clamp_angle, get_home_pose, load_config
from hardware import ManipulatorHardware, angle_to_pulse_us
from main import _preview_move_time, edit_waypoint
from waypoints import load_waypoints, make_waypoint, save_waypoints


class TestManipulator(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = load_config()

    def test_pinout_and_microstep(self) -> None:
        self.assertEqual(self.cfg["base"]["step_gpio"], 17)
        self.assertEqual(self.cfg["base"]["dir_gpio"], 27)
        self.assertEqual(self.cfg["base"]["MICROSTEP"], 1)
        self.assertEqual(self.cfg["servos"]["shoulder"]["gpio"], 19)
        self.assertEqual(self.cfg["servos"]["shoulder"]["max_angle"], 120.0)
        self.assertEqual(self.cfg["servos"]["elbow"]["gpio"], 13)
        self.assertEqual(self.cfg["servos"]["wrist"]["gpio"], 6)
        self.assertEqual(self.cfg["servos"]["gripper"]["gpio"], 22)

    def test_soft_limits(self) -> None:
        self.assertEqual(clamp_angle(self.cfg, "base", 999), 180.0)
        self.assertEqual(clamp_angle(self.cfg, "base", -999), -180.0)
        self.assertEqual(clamp_angle(self.cfg, "shoulder", 150), 120.0)
        self.assertEqual(clamp_angle(self.cfg, "shoulder", -10), 0.0)
        self.assertEqual(clamp_angle(self.cfg, "gripper", 200), 180.0)

    def test_angle_to_pulse_us(self) -> None:
        shoulder_cfg = self.cfg["servos"]["shoulder"]
        self.assertEqual(angle_to_pulse_us(shoulder_cfg, 0), 500)
        self.assertEqual(angle_to_pulse_us(shoulder_cfg, 60), 1500)
        self.assertEqual(angle_to_pulse_us(shoulder_cfg, 120), 2500)

        elbow_cfg = self.cfg["servos"]["elbow"]
        self.assertEqual(angle_to_pulse_us(elbow_cfg, 90), 1500)
        self.assertEqual(angle_to_pulse_us(elbow_cfg, 180), 2500)

    def test_hardware_sim_move_and_steps(self) -> None:
        hw = ManipulatorHardware(self.cfg, simulate=True)
        try:
            self.assertEqual(hw.current_step, 0)
            self.assertEqual(hw.current_pose["base"], 0.0)

            target = get_home_pose(self.cfg)
            target["base"] = 90.0
            target["shoulder"] = 120.0
            target["gripper"] = 45.0

            pose = hw.move_to(target, move_time=0.5)
            # 200 steps/rev, MICROSTEP=1 -> 90 deg = 50 steps
            self.assertEqual(hw.current_step, 50)
            self.assertAlmostEqual(pose["base"], 90.0, places=2)
            self.assertEqual(hw.pi.servo_pw[19], 2500)

            # Возврат в -90 deg -> -50 steps
            target["base"] = -90.0
            hw.move_to(target, move_time=0.5)
            self.assertEqual(hw.current_step, -50)

            # Проверка мягкого лимита базы (попытка уйти на 360° -> ограничится 180°)
            target["base"] = 360.0
            pose = hw.move_to(target, move_time=0.2)
            self.assertEqual(hw.current_step, 100)
            self.assertAlmostEqual(pose["base"], 180.0, places=2)
        finally:
            hw.close()

    def test_waypoints_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            wp_path = Path(tmpdir) / "waypoints.json"
            wp1 = make_waypoint(
                self.cfg,
                "Захват",
                {"base": 45, "shoulder": 80, "elbow": 110, "wrist": 60, "gripper": 20},
                move_time=1.2,
                wait_time=0.8,
            )
            wp2 = make_waypoint(
                self.cfg,
                "Сброс",
                {"base": -45, "shoulder": 150, "elbow": 90, "wrist": 90, "gripper": 160},
                move_time=2.0,
                wait_time=1.0,
            )
            save_waypoints([wp1, wp2], wp_path)
            loaded = load_waypoints(self.cfg, wp_path)

            self.assertEqual(len(loaded), 2)
            self.assertEqual(loaded[0]["name"], "Захват")
            self.assertEqual(loaded[0]["move_time"], 1.2)
            self.assertEqual(loaded[0]["wait_time"], 0.8)
            # Shoulder ограничен 120°
            self.assertEqual(loaded[1]["pose"]["shoulder"], 120.0)

    def test_edit_waypoint_live_smooth_preview(self) -> None:
        hw = ManipulatorHardware(self.cfg, simulate=True)
        try:
            with tempfile.TemporaryDirectory() as tmpdir:
                wp_path = Path(tmpdir) / "waypoints.json"
                waypoints = [
                    make_waypoint(
                        self.cfg,
                        "Точка 1",
                        {"base": 45.0, "shoulder": 60.0, "elbow": 90.0, "wrist": 90.0, "gripper": 90.0},
                        move_time=1.0,
                        wait_time=0.5,
                    )
                ]
                save_waypoints(waypoints, wp_path)

                move_calls = []
                orig_move_to = hw.move_to

                def spy_move_to(pose, move_time=None):
                    move_calls.append((dict(pose), move_time))
                    return orig_move_to(pose, move_time)

                # Выбираем ось 2 (shoulder -> 100°), затем сохраняем (s)
                with patch.object(hw, "move_to", side_effect=spy_move_to), patch(
                    "builtins.input", side_effect=["2", "100", "s"]
                ):
                    edit_waypoint(self.cfg, hw, waypoints, 0, str(wp_path))

                # 1-й вызов: плавный переход к точке при открытии редактора
                # 2-й вызов: плавный переход при изменении shoulder в реальном времени
                self.assertEqual(len(move_calls), 2)
                self.assertEqual(move_calls[0][1], 1.0)
                self.assertAlmostEqual(move_calls[1][0]["shoulder"], 100.0)
                self.assertGreaterEqual(move_calls[1][1], 0.4)
                self.assertAlmostEqual(hw.current_pose["shoulder"], 100.0)
                self.assertAlmostEqual(waypoints[0]["pose"]["shoulder"], 100.0)
        finally:
            hw.close()

    def test_preview_move_time(self) -> None:
        p1 = {"base": 0.0, "shoulder": 60.0, "elbow": 90.0, "wrist": 90.0, "gripper": 90.0}
        p2 = {"base": 0.0, "shoulder": 60.0, "elbow": 90.0, "wrist": 90.0, "gripper": 90.0}
        self.assertEqual(_preview_move_time(p1, p2), 0.0)

        p2["shoulder"] = 70.0
        self.assertEqual(_preview_move_time(p1, p2), 0.4)

        p2["elbow"] = 180.0
        self.assertEqual(_preview_move_time(p1, p2), 1.5)


if __name__ == "__main__":
    unittest.main()
