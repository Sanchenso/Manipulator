"""Чтение геймпада по конфигу раскладки.

Номера осей не зашиты в код: они зависят от способа подключения и снимаются
замером (tools/probe_gamepad.py). Здесь только логика нормировки.
"""

from __future__ import annotations

import math
from typing import Any

import pygame


def _apply_deadzone(value: float, deadzone: float) -> float:
    """Мёртвая зона с пересчётом остатка на полный диапазон.

    Без пересчёта сустав трогался бы рывком: сразу за границей мёртвой зоны
    скорость прыгала бы с нуля до deadzone-доли от максимума.
    """
    if abs(value) <= deadzone:
        return 0.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return scaled if value > 0 else -scaled


class GamepadUnavailable(RuntimeError):
    pass


class Gamepad:
    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = cfg
        self.stick: pygame.joystick.Joystick | None = None
        self.name = ""
        self.connected = False
        # Кривая отклика стиков, меняется на ходу (стенд шага 0, крестовина).
        self.expo = float(cfg.get("expo", 1.0))
        # Доля скорости сразу за мёртвой зоной, тоже с крестовины. Общая —
        # для осей без своего min_ratio; своя — у базы: она быстрее.
        self.min_ratio = float(cfg.get("min_ratio", 0.0))
        # Раскладка — копия, а не cfg: режим (modes.py) меняет в ней номер
        # оси и порог, и вернуть исходную должно быть откуда.
        self.axes: dict[str, dict[str, Any]] = {
            name: dict(spec) for name, spec in cfg["axes"].items()
        }
        # Одна ось за раз (режим «малыш»): едет только та, куда стик отклонён
        # сильнее, — без неожиданных диагоналей.
        self.one_axis = False
        # Про какие оси уже ругались. Жаловаться каждый круг цикла нельзя:
        # 50 раз в секунду — это не диагностика, а забитый экран.
        self._warned_axes: set[int] = set()

    def open(self) -> None:
        pygame.init()
        pygame.joystick.init()

        wanted = self.cfg["device"]["name_contains"].lower()
        # Выбираем по имени, а не по индексу: в системе стоит ViGEm-шина,
        # которая умеет подсунуть виртуальный геймпад под индексом 0.
        for index in range(pygame.joystick.get_count()):
            stick = pygame.joystick.Joystick(index)
            stick.init()
            if wanted in stick.get_name().lower():
                self.stick = stick
                self.name = stick.get_name()
                self.connected = True
                return

        raise GamepadUnavailable(
            f"Геймпад с именем, содержащим {self.cfg['device']['name_contains']!r}, "
            f"не найден. Включить его и дождаться подключения."
        )

    def pump(self) -> None:
        """Обработать события. Здесь же ловим отключение геймпада."""
        for event in pygame.event.get():
            if event.type == pygame.JOYDEVICEREMOVED:
                self.connected = False

    def _axis(self, index: int) -> float:
        """Сырое значение оси. Нет такой оси — ноль, но громко.

        Ноль здесь единственно верный ответ: несуществующая ось означает
        «сустав не трогаем», а не «поехали наугад». Но молчать об этом
        нельзя — снаружи это выглядит как исправно работающий геймпад,
        у которого просто все стики в центре, и причину будут искать
        где угодно, только не в номерах осей.
        """
        if self.stick is None:
            return 0.0

        count = self.stick.get_numaxes()
        if index >= count:
            # Ругаемся один раз на ось: цикл крутится 50 раз в секунду,
            # и жалоба каждый круг — это не диагностика, а забитый экран.
            if index not in self._warned_axes:
                self._warned_axes.add(index)
                print(
                    rf"""
В конфиге раскладки задана ось {index}, а у геймпада «{self.name}»
их всего {count} — то есть 0..{count - 1}. Сустав на этой оси двигаться
не будет. Снять номера заново:
    .\.venv\Scripts\python.exe tools\probe_gamepad.py"""
                )
            return 0.0

        return self.stick.get_axis(index)

    def read(self) -> dict[str, float]:
        """Доли максимальной скорости по каждому суставу, от -1 до 1.

        При потере связи возвращаем нули: манипулятор обязан остановиться,
        а не ехать дальше с последней заданной скоростью.
        """
        if not self.connected:
            return {}

        result: dict[str, float] = {}

        deflection = {
            name: _apply_deadzone(self._axis(spec["axis"]), spec.get("deadzone", 0.0))
            for name, spec in self.axes.items()
        }
        if self.one_axis and any(deflection.values()):
            leader = max(deflection, key=lambda name: abs(deflection[name]))
            deflection = {name: value if name == leader else 0.0
                          for name, value in deflection.items()}

        for name, spec in self.axes.items():
            value = deflection[name]
            # Кривая отклика после мёртвой зоны: малое отклонение даёт ещё
            # меньшую скорость — точнее у цели, — а полный ход остаётся полным.
            # Та же формула, что `expo` у жестов.
            value = math.copysign(abs(value) ** self.expo, value)
            # Нижний порог: сразу за мёртвой зоной не ноль, а min_ratio.
            # Медленнее ~250 мкс/с DS3218 едет прыжками — её мёртвая зона
            # 3 мкс (Control Center, 31.10.2026), — и ползание дрожит при
            # любом гладком сигнале. Скачок 0 → min_ratio сглаживает рампа,
            # а сдвиг меньше минимума делается коротким тычком стика.
            if value:
                floor = float(spec.get("min_ratio", self.min_ratio))
                value = math.copysign(floor + (1.0 - floor) * abs(value), value)
            if spec.get("invert", False):
                value = -value
            result[name] = value

        result["grip"] = self._read_grip()
        return result

    def enabled(self) -> bool:
        """Удерживается ли кнопка разрешения движения.

        Это «рука на кнопке»: пока её держат, прошивка получает подтверждение
        и позволяет руке ехать. Отпустили — подтверждение перестаёт приходить,
        и через 300 мс всё встаёт. Отдельной команды «стоп» нет намеренно:
        её потеря была бы опасной, а потеря подтверждения — безопасна.

        Не назначена или геймпад отвалился — движения нет. Умолчание здесь
        может быть только запрещающим.
        """
        if not self.connected or self.stick is None:
            return False

        number = (self.cfg.get("buttons") or {}).get("enable")
        if number is None:
            return False
        if number >= self.stick.get_numbuttons():
            return False
        return bool(self.stick.get_button(number))

    def hat(self) -> tuple[int, int]:
        """Крестовина: (x, y), вправо и вверх — +1. Нет её — (0, 0)."""
        if not self.connected or self.stick is None or self.stick.get_numhats() == 0:
            return (0, 0)
        return self.stick.get_hat(0)

    def _read_grip(self) -> float:
        """Захват: два курка навстречу друг другу.

        У курков покой равен -1, а не 0, и полный ход даёт +1 — их диапазон
        вдвое шире стикового. Нормируем к 0..1 отдельно, иначе захват поехал бы
        вдвое быстрее остальных суставов.
        """
        grip = self.cfg["grip"]
        deadzone = grip.get("deadzone", 0.0)

        total = 0.0
        for role in ("close", "open"):
            spec = grip[role]
            rest = float(spec["rest"])
            span = 1.0 - rest
            raw = (self._axis(spec["axis"]) - rest) / span if span else 0.0
            raw = max(0.0, min(1.0, raw))
            if raw <= deadzone:
                continue
            pressed = (raw - deadzone) / (1.0 - deadzone)
            # direction: max — в сторону max_us, min — в сторону min_us
            total += pressed if spec["direction"] == "max" else -pressed

        # Оба курка зажаты — суммарно ноль, захват стоит. Это разумно.
        return max(-1.0, min(1.0, total))

    def close(self) -> None:
        pygame.quit()
