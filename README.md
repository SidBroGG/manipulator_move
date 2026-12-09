# Управление манипулятором на Raspberry Pi Zero W (1.1w)

Простая программа для создания ключевых точек и плавного перемещения между ними с настройкой времени перемещения и времени ожидания.

## Распиновка (BCM)

- **Поворотная база** (NEMA 17 + A4988, `MICROSTEP=1`, старт = `0°`, мягкие программные лимиты):
  - `GPIO 17` — `STEP`
  - `GPIO 27` — `DIR`
- **Shoulder B** (PDI-6221MG, 120°) — `GPIO 19`
- **Elbow** (MG996R, 180°) — `GPIO 13`
- **Wrist Pitch** (MG996R, 180°) — `GPIO 6`
- **Gripper Jaw** (MG90S, 180°) — `GPIO 22`

## Установка на Raspberry Pi Zero W

Используется `pigpio`, так как аппаратный DMA-ШИМ не дёргает сервоприводы на одноядерном RPi Zero W:

```bash
sudo apt update
sudo apt install -y pigpio python3-pigpio
sudo systemctl enable --now pigpiod
```

## Запуск

```bash
# Обычный запуск на Raspberry Pi
python3 main.py

# Сразу запустить цикл по сохранённым точкам (например, 3 цикла или 0 = бесконечно)
python3 main.py --run --loops 3

# Тестовый запуск без Raspberry Pi (режим симуляции)
python3 main.py --sim
```

## Настройка

Все пины, `MICROSTEP`, передаточное число (`gear_ratio`), программные лимиты и диапазоны ШИМ сервоприводов задаются в [config.json](config.json).
Ключевые точки сохраняются автоматически в `waypoints.json`.
