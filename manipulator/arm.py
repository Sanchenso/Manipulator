"""Модель манипулятора: суставы, пределы, движение по скорости.

Один сустав = один канал Maestro. Все позиции в микросекундах.

Управление строится по скорости: наружу отдаётся не «встань в такую позицию»,
а «двигайся с такой долей от максимальной скорости». Целевая позиция
интегрируется здесь. Благодаря этому отпущенный стик означает «стой», а не
«прыгай в центр диапазона», и скорость ограничена по построению.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any

from .maestro import Maestro

LOOP_HZ = 50

# Единицы ограничений самой Maestro, пересчитанные в привычные микросекунды.
# Speed задаётся в (0.25 мкс)/(10 мс), Acceleration — в (0.25 мкс)/(10 мс)/(80 мс).
SPEED_UNIT_US_PER_S = 25.0
ACCEL_UNIT_US_PER_S2 = 312.5

MAX_SPEED_UNITS = 16383     # предел двухбайтового значения протокола
MAX_ACCEL_UNITS = 255


@dataclass
class Joint:
    name: str
    channel: int
    min_us: float
    max_us: float
    home_us: float
    max_speed_us_per_s: float
    description: str = ""
    target_us: float = 0.0

    def clamp(self, value: float) -> float:
        return max(self.min_us, min(self.max_us, value))

    @property
    def at_limit(self) -> str:
        if self.target_us <= self.min_us + 0.5:
            return "min"
        if self.target_us >= self.max_us - 0.5:
            return "max"
        return ""


class Arm:
    def __init__(self, maestro: Maestro, joints: dict[str, Joint], dry_run: bool = False) -> None:
        self.maestro = maestro
        self.joints = joints
        self.dry_run = dry_run
        self._sent: dict[str, float] = {}

    @classmethod
    def from_config(cls, maestro: Maestro, cfg: dict[str, Any], dry_run: bool = False) -> "Arm":
        margin = float(cfg.get("safety_margin_us", 0))
        joints: dict[str, Joint] = {}
        for name, spec in cfg["joints"].items():
            # Пределы в конфиге сняты вручную с небольшим запасом до упоров.
            # Отступ поджимает их ещё немного внутрь, чтобы серва не вставала
            # в упор и не грелась.
            low = spec["min_us"] + margin
            high = spec["max_us"] - margin
            if low >= high:
                raise ValueError(
                    f"Сустав {name}: safety_margin_us={margin} съел весь диапазон"
                )
            joint = Joint(
                name=name,
                channel=spec["channel"],
                min_us=low,
                max_us=high,
                home_us=spec["home_us"],
                max_speed_us_per_s=spec["max_speed_us_per_s"],
                description=spec.get("description", ""),
            )
            joint.home_us = joint.clamp(joint.home_us)
            joints[name] = joint
        return cls(maestro, joints, dry_run=dry_run)

    # -- инициализация -------------------------------------------------

    def sync_from_hardware(self) -> None:
        """Считать фактические позиции, чтобы при старте ничего не дёрнулось.

        Если канал ни разу не командовали, Maestro возвращает 0 — тогда берём
        домашнюю позу, иначе первая же команда швырнула бы сустав в min_us.
        """
        for joint in self.joints.values():
            if self.dry_run:
                joint.target_us = joint.home_us
                continue
            position = self.maestro.get_position_us(joint.channel)
            joint.target_us = joint.clamp(position) if position > 0 else joint.home_us
            self._sent[joint.name] = joint.target_us

    def apply_maestro_limits(self, headroom: float, ramp_time_s: float) -> dict[str, tuple[int, int]]:
        """Ограничения на уровне самого контроллера — независимый слой защиты.

        Работают, даже если управляющий скрипт упадёт, зависнет с отклонённым
        стиком или отвалится геймпад.

        Значения не задаются отдельно, а выводятся из max_speed_us_per_s каждого
        сустава: аппаратный потолок ставится в headroom раз выше программного.
        Так два ограничения не могут разъехаться при правке конфига — потолок
        всегда остаётся именно потолком, а обычное управление в него не упирается.

        ramp_time_s — за сколько секунд разрешено разогнаться до полной скорости.
        """
        applied: dict[str, tuple[int, int]] = {}
        for joint in self.joints.values():
            ceiling = joint.max_speed_us_per_s * headroom
            # Ноль в Maestro означает «без ограничения», поэтому снизу режем единицей.
            speed = max(1, min(MAX_SPEED_UNITS, round(ceiling / SPEED_UNIT_US_PER_S)))
            accel = max(
                1,
                min(
                    MAX_ACCEL_UNITS,
                    round(ceiling / ACCEL_UNIT_US_PER_S2 / ramp_time_s),
                ),
            )
            applied[joint.name] = (speed, accel)
            if not self.dry_run:
                self.maestro.set_speed(joint.channel, speed)
                self.maestro.set_acceleration(joint.channel, accel)
        return applied

    # -- движение ------------------------------------------------------

    def move(self, name: str, ratio: float, dt: float) -> None:
        """Сдвинуть сустав. ratio от -1 до 1 — доля максимальной скорости."""
        joint = self.joints[name]
        joint.target_us = joint.clamp(
            joint.target_us + ratio * joint.max_speed_us_per_s * dt
        )

    def commit(self) -> None:
        """Отправить изменившиеся цели. Молчим, когда ничего не менялось."""
        if self.dry_run:
            return
        for joint in self.joints.values():
            previous = self._sent.get(joint.name)
            # Порог в четверть микросекунды — ниже разрешения протокола,
            # слать такие изменения бессмысленно.
            if previous is None or abs(joint.target_us - previous) >= 0.25:
                self.maestro.set_target_us(joint.channel, joint.target_us)
                self._sent[joint.name] = joint.target_us

    def go_home(self, speed_scale: float = 0.4) -> None:
        """Плавно увести в домашнюю позу. Блокирующий вызов.

        Идём медленнее обычного: это движение выполняется без участия
        оператора, и он может не успеть среагировать.
        """
        dt = 1 / LOOP_HZ
        while True:
            moving = False
            for joint in self.joints.values():
                delta = joint.home_us - joint.target_us
                step = joint.max_speed_us_per_s * speed_scale * dt
                if abs(delta) <= step:
                    joint.target_us = joint.home_us
                else:
                    joint.target_us += step if delta > 0 else -step
                    moving = True
            self.commit()
            if not moving:
                return
            time.sleep(dt)

    def release(self) -> None:
        """Отключить выходы. Рука обмякнет и упадёт под собственным весом."""
        if self.dry_run:
            return
        for joint in self.joints.values():
            self.maestro.disable(joint.channel)

    # -- отображение ---------------------------------------------------

    def status_line(self) -> str:
        parts = []
        for joint in self.joints.values():
            mark = {"min": "<", "max": ">", "": " "}[joint.at_limit]
            parts.append(f"{joint.name}={joint.target_us:7.1f}{mark}")
        return "  ".join(parts)
