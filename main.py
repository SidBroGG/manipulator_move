"""Интерактивная программа управления манипулятором для Raspberry Pi Zero W."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Any, Dict, List, Optional

from config_loader import (
    DEFAULT_CONFIG_PATH,
    JOINT_ORDER,
    clamp_angle,
    get_home_pose,
    get_joint_limits,
    load_config,
)
from hardware import ManipulatorHardware
from waypoints import (
    DEFAULT_WAYPOINTS_PATH,
    load_waypoints,
    make_waypoint,
    save_waypoints,
)

JOINT_LABELS = {
    "base": "База (NEMA 17)",
    "shoulder": "Shoulder B (120°)",
    "elbow": "Elbow (180°)",
    "wrist": "Wrist Pitch (180°)",
    "gripper": "Gripper Jaw (180°)",
}


def format_pose(pose: Dict[str, float]) -> str:
    return (
        f"Base={pose['base']:.1f}° | "
        f"Shoulder={pose['shoulder']:.1f}° | "
        f"Elbow={pose['elbow']:.1f}° | "
        f"Wrist={pose['wrist']:.1f}° | "
        f"Gripper={pose['gripper']:.1f}°"
    )


def prompt_float(label: str, default: float, min_val: Optional[float] = None) -> float:
    while True:
        raw = input(f"{label} [{default}]: ").strip()
        if raw == "":
            return default
        try:
            val = float(raw.replace(",", "."))
        except ValueError:
            print("Введите число.")
            continue
        if min_val is not None and val < min_val:
            print(f"Значение должно быть >= {min_val}.")
            continue
        return val


def prompt_int(label: str, default: int, min_val: Optional[int] = None) -> int:
    while True:
        raw = input(f"{label} [{default}]: ").strip()
        if raw == "":
            return default
        try:
            val = int(raw)
        except ValueError:
            print("Введите целое число.")
            continue
        if min_val is not None and val < min_val:
            print(f"Значение должно быть >= {min_val}.")
            continue
        return val


def print_waypoints(waypoints: List[Dict[str, Any]]) -> None:
    if not waypoints:
        print("\nСписок ключевых точек пуст.")
        return
    print("\n=== Ключевые точки ===")
    for idx, wp in enumerate(waypoints, start=1):
        print(
            f"  {idx}. {wp['name']} | {format_pose(wp['pose'])} | "
            f"перемещение={wp['move_time']:.2f}с, ожидание={wp['wait_time']:.2f}с"
        )


def create_waypoint_interactive(
    cfg: Dict[str, Any],
    hw: ManipulatorHardware,
    waypoints: List[Dict[str, Any]],
    wp_path: str,
    from_current: bool = False,
) -> None:
    name = input(f"Название точки [Точка {len(waypoints) + 1}]: ").strip()
    if not name:
        name = f"Точка {len(waypoints) + 1}"

    pose: Dict[str, float] = {}
    if from_current:
        pose = dict(hw.current_pose)
    else:
        use_curr = input("Взять текущие углы? (y/n) [y]: ").strip().lower()
        if use_curr in ("", "y", "yes", "д", "да"):
            pose = dict(hw.current_pose)
        else:
            for joint in JOINT_ORDER:
                lo, hi = get_joint_limits(cfg, joint)
                val = prompt_float(
                    f"  {JOINT_LABELS[joint]} ({lo}..{hi}°)",
                    round(hw.current_pose[joint], 1),
                )
                pose[joint] = clamp_angle(cfg, joint, val)

    move_time = prompt_float(
        "Время перемещения к точке (сек)",
        float(cfg["motion"]["default_move_time"]),
        min_val=0.0,
    )
    wait_time = prompt_float(
        "Время ожидания в точке (сек)",
        float(cfg["motion"]["default_wait_time"]),
        min_val=0.0,
    )

    wp = make_waypoint(cfg, name, pose, move_time, wait_time)
    waypoints.append(wp)
    save_waypoints(waypoints, wp_path)
    print(f"Точка '{wp['name']}' сохранена.")


def manual_control(
    cfg: Dict[str, Any],
    hw: ManipulatorHardware,
    waypoints: List[Dict[str, Any]],
    wp_path: str,
) -> None:
    print("\n=== Ручное управление ===")
    print("Выберите ось: 1=Base, 2=Shoulder, 3=Elbow, 4=Wrist, 5=Gripper")
    print("Команды: s — сохранить текущую позу как точку, q — назад в меню")

    while True:
        print(f"\nТекущая поза: {format_pose(hw.current_pose)}")
        cmd = input("Ось (1-5 / s / q): ").strip().lower()
        if cmd in ("q", "exit", ""):
            break
        if cmd == "s":
            create_waypoint_interactive(cfg, hw, waypoints, wp_path, from_current=True)
            continue
        if cmd not in ("1", "2", "3", "4", "5"):
            print("Неизвестная команда.")
            continue

        joint = JOINT_ORDER[int(cmd) - 1]
        lo, hi = get_joint_limits(cfg, joint)
        target = prompt_float(
            f"Целевой угол для {JOINT_LABELS[joint]} ({lo}..{hi}°)",
            round(hw.current_pose[joint], 1),
        )
        clamped = clamp_angle(cfg, joint, target)
        if clamped != target:
            print(f"Ограничено программным лимитом до {clamped:.1f}°.")

        move_t = prompt_float("Время перемещения (сек)", 0.8, min_val=0.0)
        new_pose = dict(hw.current_pose)
        new_pose[joint] = clamped
        hw.move_to(new_pose, move_t)


def _preview_move_time(
    pose_from: Dict[str, float],
    pose_to: Dict[str, float],
    min_time: float = 0.4,
    max_time: float = 1.5,
) -> float:
    """Вычисляет плавное время перемещения для предпросмотра по максимальному изменению угла."""
    max_delta = max(abs(pose_to[j] - pose_from[j]) for j in JOINT_ORDER)
    if max_delta <= 1e-6:
        return 0.0
    return max(min_time, min(max_time, max_delta / 60.0))


def _edit_single_joint(
    cfg: Dict[str, Any],
    hw: ManipulatorHardware,
    pose: Dict[str, float],
    joint: str,
) -> None:
    """Запрашивает новый угол оси и плавно перемещает к нему манипулятор."""
    lo, hi = get_joint_limits(cfg, joint)
    val = prompt_float(
        f"  {JOINT_LABELS[joint]} ({lo}..{hi}°)",
        round(pose[joint], 1),
    )
    clamped = clamp_angle(cfg, joint, val)
    if clamped != val:
        print(f"  Ограничено программным лимитом до {clamped:.1f}°.")
    pose[joint] = clamped

    move_t = _preview_move_time(hw.current_pose, pose)
    if move_t > 0.0:
        print(f"  Плавное перемещение ({move_t:.2f}с)...")
        hw.move_to(pose, move_t)


def edit_waypoint(
    cfg: Dict[str, Any],
    hw: ManipulatorHardware,
    waypoints: List[Dict[str, Any]],
    idx: int,
    wp_path: str,
) -> None:
    """Интерактивное редактирование точки с плавным предпросмотром положения в реальном времени."""
    wp = waypoints[idx]
    new_name = wp["name"]
    new_pose = dict(wp["pose"])
    new_move = float(wp["move_time"])
    new_wait = float(wp["wait_time"])

    init_t = max(
        0.5,
        new_move if new_move > 0.0 else float(cfg["motion"]["default_move_time"]),
    )
    print(f"\nПлавное перемещение к точке '{new_name}' за {init_t:.2f}с...")
    hw.move_to(new_pose, init_t)

    while True:
        print(f"\n=== Редактирование '{new_name}' ===")
        print(f"Положение (реальное время): {format_pose(hw.current_pose)}")
        for i, joint in enumerate(JOINT_ORDER, start=1):
            lo, hi = get_joint_limits(cfg, joint)
            print(f"  {i}. {JOINT_LABELS[joint]} ({lo}..{hi}°): {new_pose[joint]:.1f}°")
        print(f"  Время перемещения: {new_move:.2f}с | Ожидание: {new_wait:.2f}с")
        print(
            "Команды: 1-5 — изменить ось (сразу двигает манипулятор), a — все оси подряд,\n"
            "         n — название, t — время, s — сохранить, q — отмена"
        )

        sub = input("Выбор: ").strip().lower()
        if sub in ("1", "2", "3", "4", "5"):
            _edit_single_joint(cfg, hw, new_pose, JOINT_ORDER[int(sub) - 1])
        elif sub == "a":
            for joint in JOINT_ORDER:
                _edit_single_joint(cfg, hw, new_pose, joint)
        elif sub == "n":
            entered = input(f"  Название [{new_name}]: ").strip()
            if entered:
                new_name = entered
        elif sub == "t":
            new_move = prompt_float("  Время перемещения (сек)", new_move, min_val=0.0)
            new_wait = prompt_float("  Время ожидания (сек)", new_wait, min_val=0.0)
        elif sub == "s":
            waypoints[idx] = make_waypoint(cfg, new_name, new_pose, new_move, new_wait)
            save_waypoints(waypoints, wp_path)
            print("Точка обновлена.")
            return
        elif sub in ("q", "x", "exit"):
            print("Редактирование отменено.")
            return
        else:
            print("Неизвестная команда.")


def manage_waypoints(
    cfg: Dict[str, Any],
    hw: ManipulatorHardware,
    waypoints: List[Dict[str, Any]],
    wp_path: str,
) -> None:
    while True:
        print_waypoints(waypoints)
        if not waypoints:
            return
        print("\nДействия: e <№> — изменить, d <№> — удалить, c — очистить все, q — назад")
        cmd = input("Команда: ").strip().lower()
        if cmd in ("q", ""):
            return
        if cmd == "c":
            confirm = input("Удалить ВСЕ точки? (y/n): ").strip().lower()
            if confirm in ("y", "yes", "д", "да"):
                waypoints.clear()
                save_waypoints(waypoints, wp_path)
                print("Все точки удалены.")
            return

        parts = cmd.split()
        if len(parts) != 2 or parts[0] not in ("e", "d"):
            print("Неверный формат. Пример: e 1 или d 2")
            continue

        try:
            idx = int(parts[1]) - 1
        except ValueError:
            print("Укажите номер точки.")
            continue

        if not (0 <= idx < len(waypoints)):
            print("Точка с таким номером не найдена.")
            continue

        if parts[0] == "d":
            removed = waypoints.pop(idx)
            save_waypoints(waypoints, wp_path)
            print(f"Удалена точка '{removed['name']}'.")
        else:
            edit_waypoint(cfg, hw, waypoints, idx, wp_path)


def move_to_waypoint(hw: ManipulatorHardware, waypoints: List[Dict[str, Any]]) -> None:
    print_waypoints(waypoints)
    if not waypoints:
        return
    num = prompt_int("Номер точки", 1, min_val=1)
    if not (1 <= num <= len(waypoints)):
        print("Неверный номер точки.")
        return
    wp = waypoints[num - 1]
    move_t = prompt_float("Время перемещения (сек)", wp["move_time"], min_val=0.0)
    print(f"Перемещение к '{wp['name']}' за {move_t:.2f}с...")
    hw.move_to(wp["pose"], move_t)
    print(f"Достигнуто: {format_pose(hw.current_pose)}")


def run_sequence(
    hw: ManipulatorHardware,
    waypoints: List[Dict[str, Any]],
    loops: int = 1,
    override_move: Optional[float] = None,
    override_wait: Optional[float] = None,
) -> None:
    if not waypoints:
        print("Нет ключевых точек для запуска.")
        return

    print("\nЗапуск движения по точкам. Нажмите Ctrl+C для остановки.")
    cycle = 0
    try:
        while loops == 0 or cycle < loops:
            cycle += 1
            print(f"\n--- Цикл {cycle} ---")
            for idx, wp in enumerate(waypoints, start=1):
                move_t = wp["move_time"] if override_move is None else override_move
                wait_t = wp["wait_time"] if override_wait is None else override_wait
                print(
                    f"[{idx}/{len(waypoints)}] -> '{wp['name']}' "
                    f"(движение {move_t:.2f}с, ожидание {wait_t:.2f}с)"
                )
                hw.move_to(wp["pose"], move_t)
                if wait_t > 0 and not hw.simulate:
                    time.sleep(wait_t)
    except KeyboardInterrupt:
        print("\nЦикл остановлен пользователем.")


def run_sequence_interactive(hw: ManipulatorHardware, waypoints: List[Dict[str, Any]]) -> None:
    if not waypoints:
        print("Список ключевых точек пуст. Сначала создайте точки.")
        return

    loops = prompt_int("Количество циклов (0 = бесконечно)", 1, min_val=0)
    mode = input("Использовать индивидуальное время точек? (y/n) [y]: ").strip().lower()
    override_move: Optional[float] = None
    override_wait: Optional[float] = None
    if mode in ("n", "no", "н", "нет"):
        override_move = prompt_float("Общее время перемещения (сек)", 1.5, min_val=0.0)
        override_wait = prompt_float("Общее время ожидания (сек)", 0.5, min_val=0.0)

    run_sequence(hw, waypoints, loops=loops, override_move=override_move, override_wait=override_wait)


def main() -> int:
    parser = argparse.ArgumentParser(description="Управление манипулятором на RPi Zero W")
    parser.add_argument("--sim", action="store_true", help="Режим симуляции без GPIO/pigpio")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG_PATH), help="Путь к config.json")
    parser.add_argument("--waypoints", default=str(DEFAULT_WAYPOINTS_PATH), help="Путь к waypoints.json")
    parser.add_argument("--run", action="store_true", help="Сразу запустить цикл по сохранённым точкам")
    parser.add_argument("--loops", type=int, default=1, help="Число циклов для --run (0 = бесконечно)")
    args = parser.parse_args()

    cfg = load_config(args.config)
    waypoints = load_waypoints(cfg, args.waypoints)

    try:
        hw = ManipulatorHardware(cfg, simulate=args.sim)
    except RuntimeError as exc:
        print(f"Ошибка инициализации: {exc}", file=sys.stderr)
        return 1

    print(
        f"Манипулятор готов ({'СИМУЛЯЦИЯ' if args.sim else 'pigpio'}). "
        f"MICROSTEP={cfg['base']['MICROSTEP']}, база = 0.0°."
    )

    try:
        if args.run:
            run_sequence(hw, waypoints, loops=args.loops)
            return 0

        while True:
            print("\n================ МЕНЮ ================")
            print(f"Поза: {format_pose(hw.current_pose)}")
            print("1. Ручное управление осями")
            print("2. Создать ключевую точку")
            print("3. Список / редактировать / удалить точки")
            print("4. Переместиться к точке")
            print("5. Запустить цикл по точкам")
            print("6. Вернуться домой (Base = 0°)")
            print("7. Установить текущую позицию базы как 0°")
            print("8. Снять напряжение с серво (отключить ШИМ)")
            print("0. Выход")

            choice = input("Выбор: ").strip()
            if choice == "1":
                manual_control(cfg, hw, waypoints, args.waypoints)
            elif choice == "2":
                create_waypoint_interactive(cfg, hw, waypoints, args.waypoints)
            elif choice == "3":
                manage_waypoints(cfg, hw, waypoints, args.waypoints)
            elif choice == "4":
                move_to_waypoint(hw, waypoints)
            elif choice == "5":
                run_sequence_interactive(hw, waypoints)
            elif choice == "6":
                t = prompt_float("Время возврата домой (сек)", 1.5, min_val=0.0)
                hw.move_to(get_home_pose(cfg), t)
            elif choice == "7":
                hw.set_zero_base()
                print("Текущая позиция базы принята за 0.0°.")
            elif choice == "8":
                hw.relax_servos()
                print("ШИМ на сервоприводах отключён.")
            elif choice == "0":
                break
            else:
                print("Неизвестный пункт меню.")
    except (KeyboardInterrupt, EOFError):
        print("\nЗавершение работы...")
    finally:
        hw.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
