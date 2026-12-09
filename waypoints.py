"""Работа с ключевыми точками (waypoints.json)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List

from config_loader import clamp_pose

DEFAULT_WAYPOINTS_PATH = Path(__file__).resolve().parent / "waypoints.json"


def make_waypoint(
    cfg: Dict[str, Any],
    name: str,
    pose: Dict[str, float],
    move_time: float,
    wait_time: float,
) -> Dict[str, Any]:
    """Создаёт объект ключевой точки с проверкой программных лимитов."""
    return {
        "name": name.strip() or "Точка",
        "pose": clamp_pose(cfg, pose),
        "move_time": max(0.0, float(move_time)),
        "wait_time": max(0.0, float(wait_time)),
    }


def load_waypoints(
    cfg: Dict[str, Any],
    path: Path | str = DEFAULT_WAYPOINTS_PATH,
) -> List[Dict[str, Any]]:
    """Загружает список ключевых точек из JSON."""
    wp_path = Path(path)
    if not wp_path.exists():
        return []

    with wp_path.open("r", encoding="utf-8") as f:
        raw = json.load(f)

    result: List[Dict[str, Any]] = []
    for idx, item in enumerate(raw, start=1):
        result.append(
            make_waypoint(
                cfg,
                name=str(item.get("name", f"Точка {idx}")),
                pose=item["pose"],
                move_time=float(item.get("move_time", cfg["motion"]["default_move_time"])),
                wait_time=float(item.get("wait_time", cfg["motion"]["default_wait_time"])),
            )
        )
    return result


def save_waypoints(
    waypoints: List[Dict[str, Any]],
    path: Path | str = DEFAULT_WAYPOINTS_PATH,
) -> None:
    """Сохраняет список ключевых точек в JSON."""
    wp_path = Path(path)
    with wp_path.open("w", encoding="utf-8") as f:
        json.dump(waypoints, f, ensure_ascii=False, indent=2)
