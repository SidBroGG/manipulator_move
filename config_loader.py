"""Загрузка и валидация конфигурации манипулятора из config.json."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Tuple

JOINT_ORDER = ("base", "shoulder", "elbow", "wrist", "gripper")
SERVO_KEYS = ("shoulder", "elbow", "wrist", "gripper")

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "config.json"


def load_config(path: Path | str = DEFAULT_CONFIG_PATH) -> Dict[str, Any]:
    """Загружает config.json и проверяет обязательные поля."""
    config_path = Path(path)
    with config_path.open("r", encoding="utf-8") as f:
        cfg = json.load(f)

    base = cfg["base"]
    if int(base.get("MICROSTEP", 1)) < 1:
        raise ValueError("MICROSTEP должен быть >= 1")
    if float(base["min_angle"]) >= float(base["max_angle"]):
        raise ValueError("base.min_angle должен быть меньше base.max_angle")

    for key in SERVO_KEYS:
        srv = cfg["servos"][key]
        if float(srv["min_angle"]) > float(srv["soft_max_angle"]):
            raise ValueError(f"servos.{key}.min_angle > soft_max_angle")
        if float(srv["soft_max_angle"]) > float(srv["max_angle"]):
            raise ValueError(f"servos.{key}.soft_max_angle > max_angle")

    return cfg


def get_joint_limits(cfg: Dict[str, Any], joint: str) -> Tuple[float, float]:
    """Возвращает программные лимиты (min_deg, max_deg) для указанной оси."""
    if joint == "base":
        b = cfg["base"]
        return float(b["min_angle"]), float(b["max_angle"])
    if joint in SERVO_KEYS:
        s = cfg["servos"][joint]
        return float(s["min_angle"]), float(s["soft_max_angle"])
    raise KeyError(f"Неизвестная ось: {joint}")


def clamp_angle(cfg: Dict[str, Any], joint: str, angle: float) -> float:
    """Ограничивает угол мягкими программными лимитами."""
    min_deg, max_deg = get_joint_limits(cfg, joint)
    return max(min_deg, min(max_deg, float(angle)))


def clamp_pose(cfg: Dict[str, Any], pose: Dict[str, float]) -> Dict[str, float]:
    """Ограничивает все углы позы программными лимитами."""
    return {joint: clamp_angle(cfg, joint, pose[joint]) for joint in JOINT_ORDER}


def get_home_pose(cfg: Dict[str, Any]) -> Dict[str, float]:
    """Возвращает стартовую/домашнюю позу (база всегда 0° при старте)."""
    pose: Dict[str, float] = {"base": float(cfg["base"].get("home_angle", 0.0))}
    for key in SERVO_KEYS:
        pose[key] = float(cfg["servos"][key]["home_angle"])
    return clamp_pose(cfg, pose)
