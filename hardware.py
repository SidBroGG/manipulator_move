"""Управление шаговым двигателем (A4988) и сервоприводами через pigpio."""

from __future__ import annotations

import math
import time
from typing import Any, Dict, Optional

from config_loader import JOINT_ORDER, SERVO_KEYS, clamp_pose, get_home_pose


class _MockPi:
    """Простая заглушка pigpio для тестирования без Raspberry Pi."""

    OUTPUT = 1

    def __init__(self) -> None:
        self.connected = True
        self.modes: Dict[int, int] = {}
        self.pins: Dict[int, int] = {}
        self.servo_pw: Dict[int, int] = {}
        self.step_count: int = 0

    def set_mode(self, gpio: int, mode: int) -> None:
        self.modes[gpio] = mode

    def write(self, gpio: int, level: int) -> None:
        self.pins[gpio] = level

    def gpio_trigger(self, gpio: int, pulse_len: int, level: int) -> None:
        self.step_count += 1

    def set_servo_pulsewidth(self, gpio: int, pulsewidth: int) -> None:
        self.servo_pw[gpio] = pulsewidth

    def stop(self) -> None:
        self.connected = False


def angle_to_pulse_us(srv_cfg: Dict[str, Any], angle: float) -> int:
    """Переводит угол сервопривода [0..max_angle] в длительность импульса (мкс)."""
    max_angle = float(srv_cfg["max_angle"])
    min_us = float(srv_cfg["min_us"])
    max_us = float(srv_cfg["max_us"])
    ratio = max(0.0, min(1.0, float(angle) / max_angle))
    return int(round(min_us + ratio * (max_us - min_us)))


class ManipulatorHardware:
    """Аппаратный контроллер 5-осевого манипулятора (NEMA 17 + 4 серво)."""

    def __init__(self, cfg: Dict[str, Any], simulate: bool = False) -> None:
        self.cfg = cfg
        self.simulate = simulate

        if simulate:
            self.pi: Any = _MockPi()
        else:
            try:
                import pigpio  # type: ignore
            except ImportError as exc:
                raise RuntimeError(
                    "Библиотека pigpio не установлена. Установите python3-pigpio "
                    "или запустите программу с флагом --sim."
                ) from exc

            self.pi = pigpio.pi()
            if not self.pi.connected:
                raise RuntimeError(
                    "Не удалось подключиться к демону pigpiod. "
                    "Запустите: sudo systemctl start pigpiod (или используйте --sim)."
                )
            self._output_mode = pigpio.OUTPUT

        base_cfg = cfg["base"]
        self._step_gpio = int(base_cfg["step_gpio"])
        self._dir_gpio = int(base_cfg["dir_gpio"])
        self._microstep = int(base_cfg["MICROSTEP"])
        self._steps_per_rev = int(base_cfg["steps_per_rev"])
        self._gear_ratio = float(base_cfg.get("gear_ratio", 1.0))
        self._invert_dir = bool(base_cfg.get("invert_dir", False))
        self._step_pulse_us = int(base_cfg.get("step_pulse_us", 10))

        self._steps_per_deg = (
            self._steps_per_rev * self._microstep * self._gear_ratio
        ) / 360.0

        # При старте текущая позиция базы считается 0° (без механического концевика)
        self._current_step = 0
        self.current_pose: Dict[str, float] = get_home_pose(cfg)
        self.current_pose["base"] = 0.0

        self._setup_gpio()

    def _setup_gpio(self) -> None:
        out_mode = _MockPi.OUTPUT if self.simulate else self._output_mode
        self.pi.set_mode(self._step_gpio, out_mode)
        self.pi.set_mode(self._dir_gpio, out_mode)
        self.pi.write(self._step_gpio, 0)
        self.pi.write(self._dir_gpio, 0)

        for key in SERVO_KEYS:
            gpio = int(self.cfg["servos"][key]["gpio"])
            self.pi.set_mode(gpio, out_mode)

    @property
    def steps_per_deg(self) -> float:
        return self._steps_per_deg

    @property
    def current_step(self) -> int:
        return self._current_step

    def apply_servos(self, pose: Dict[str, float]) -> None:
        """Устанавливает импульсы ШИМ на все сервоприводы согласно позе."""
        for key in SERVO_KEYS:
            srv_cfg = self.cfg["servos"][key]
            gpio = int(srv_cfg["gpio"])
            pw = angle_to_pulse_us(srv_cfg, pose[key])
            self.pi.set_servo_pulsewidth(gpio, pw)

    def relax_servos(self) -> None:
        """Снимает ШИМ-сигнал со всех сервоприводов (убирает удержание)."""
        for key in SERVO_KEYS:
            gpio = int(self.cfg["servos"][key]["gpio"])
            self.pi.set_servo_pulsewidth(gpio, 0)

    def _emit_steps(self, delta_steps: int, tick_duration_s: float) -> None:
        """Выполняет delta_steps шагов на A4988, равномерно распределяя их в окне tick."""
        if delta_steps == 0:
            return

        direction = 1 if delta_steps > 0 else 0
        if self._invert_dir:
            direction = 1 - direction
        self.pi.write(self._dir_gpio, direction)

        count = abs(delta_steps)
        # Небольшой интервал между шагами внутри тика
        interval = max(0.0002, (tick_duration_s * 0.8) / count)
        for i in range(count):
            self.pi.gpio_trigger(self._step_gpio, self._step_pulse_us, 1)
            self._current_step += 1 if delta_steps > 0 else -1
            if i + 1 < count and not self.simulate:
                time.sleep(interval)

    def set_zero_base(self) -> None:
        """Сбрасывает программный ноль поворотной базы в текущее положение."""
        self._current_step = 0
        self.current_pose["base"] = 0.0

    def move_to(
        self,
        target_pose: Dict[str, float],
        move_time: Optional[float] = None,
    ) -> Dict[str, float]:
        """Плавно перемещает все оси к target_pose за move_time секунд."""
        clamped_target = clamp_pose(self.cfg, target_pose)
        duration = (
            float(self.cfg["motion"]["default_move_time"])
            if move_time is None
            else max(0.0, float(move_time))
        )

        update_hz = max(10, int(self.cfg["motion"].get("update_hz", 50)))
        dt = 1.0 / update_hz

        if duration <= dt:
            self.apply_servos(clamped_target)
            target_step = int(round(clamped_target["base"] * self._steps_per_deg))
            delta = target_step - self._current_step
            # Безопасная минимальная задержка при мгновенном шаге
            self._emit_steps(delta, max(0.05, abs(delta) * 0.002))
            self.current_pose = dict(clamped_target)
            self.current_pose["base"] = self._current_step / self._steps_per_deg
            return dict(self.current_pose)

        start_pose = dict(self.current_pose)
        start_time = time.monotonic()
        total_ticks = max(1, int(round(duration * update_hz)))

        for tick in range(1, total_ticks + 1):
            progress = tick / total_ticks
            # Плавное косинусное сглаживание (ускорение и торможение)
            alpha = 0.5 * (1.0 - math.cos(math.pi * progress))

            interp_pose: Dict[str, float] = {}
            for joint in JOINT_ORDER:
                interp_pose[joint] = start_pose[joint] + (
                    clamped_target[joint] - start_pose[joint]
                ) * alpha

            self.apply_servos(interp_pose)

            desired_step = int(round(interp_pose["base"] * self._steps_per_deg))
            delta_steps = desired_step - self._current_step
            self._emit_steps(delta_steps, dt * 0.7)

            target_wall = start_time + tick * dt
            remaining = target_wall - time.monotonic()
            if remaining > 0 and not self.simulate:
                time.sleep(remaining)

        self.current_pose = dict(clamped_target)
        self.current_pose["base"] = self._current_step / self._steps_per_deg
        return dict(self.current_pose)

    def close(self) -> None:
        """Безопасно отключает ШИМ и закрывает соединение с pigpio."""
        try:
            self.relax_servos()
        finally:
            self.pi.stop()
