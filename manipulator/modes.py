"""Режимы управления: mod1 — профиль 31.10.2026, mod2 и mod3 — для детей.

Режим — набор перекрытий поверх arm_sg90.yaml и gamepad_xbox.yaml
(config/modes.yaml): скорости суставов, скорость точки, рампа, кривая
и порог стика, раскладка, «одна ось за раз». Что режим не перекрывает,
берётся из того, с чем стенд стартовал.

Крестовина ↑/↓ листает режимы по кругу. Смена — только в покое: стики
отпущены и рампа догорела. Иначе скорость прыгнула бы посреди движения.

С 31.10.2026 режимы есть и в прошивке: таблица firmware/main/modes.c — дубль
config/modes.yaml, выбор — та же крестовина, режим на экране. Правишь одно —
правь второе.
"""

from __future__ import annotations

import copy
from typing import Any

from .arm import Arm
from .gamepad import Gamepad


class Modes:
    def __init__(self, cfg: dict[str, Any], arm: Arm, pad: Gamepad) -> None:
        self.arm = arm
        self.pad = pad
        self.specs: dict[str, dict[str, Any]] = cfg["modes"]
        self.names = list(self.specs)
        self.current = ""
        # Исходное состояние — оно же mod1: каждый режим накладывается на него
        # заново, а не на предыдущий режим.
        self._base = {
            "speeds": {name: j.max_speed_us_per_s for name, j in arm.joints.items()},
            "tool_speed_mm_s": arm.tool_speed_mm_s,
            "ratio_ramp_s": arm.ratio_ramp_s,
            "expo": pad.expo,
            "min_ratio": pad.min_ratio,
            "axes": copy.deepcopy(pad.axes),
            "one_axis": pad.one_axis,
        }

    def title(self, name: str | None = None) -> str:
        return str(self.specs[name or self.current].get("title", ""))

    def apply(self, name: str) -> None:
        if name not in self.specs:
            raise ValueError(f"нет режима {name!r}, есть: {', '.join(self.names)}")
        spec, base = self.specs[name], self._base
        arm, pad = self.arm, self.pad

        speeds = {**base["speeds"], **(spec.get("speeds") or {})}
        for joint_name, value in speeds.items():
            if joint_name in arm.joints:
                arm.set_max_speed(joint_name, float(value))
        arm.tool_speed_mm_s = float(spec.get("tool_speed_mm_s", base["tool_speed_mm_s"]))
        arm.ratio_ramp_s = float(spec.get("ratio_ramp_s", base["ratio_ramp_s"]))

        pad.expo = float(spec.get("expo", base["expo"]))
        pad.min_ratio = float(spec.get("min_ratio", base["min_ratio"]))
        pad.axes = copy.deepcopy(base["axes"])
        for axis_name, override in (spec.get("axes") or {}).items():
            pad.axes[axis_name].update(override)
        pad.one_axis = bool(spec.get("one_axis", base["one_axis"]))

        self.current = name

    def step(self, direction: int) -> str:
        """Следующий (+1) или предыдущий (-1) режим по кругу."""
        index = (self.names.index(self.current) + direction) % len(self.names)
        self.apply(self.names[index])
        return self.current


class ModeSwitch:
    """Крестовина ↑/↓ — режим. Срабатывает на нажатие, а не на удержание.

    Нажатие — фронт по вертикали: съезд пальца ↑ → ↑↗ новым нажатием
    не считается (до 31.10.2026 считался и листал второй раз). Так же
    hat_poll() в firmware/main/ble_link.c.
    """

    def __init__(self, modes: Modes) -> None:
        self.modes = modes
        self._last_y = 0

    def poll(self, hat: tuple[int, int], at_rest: bool) -> str:
        """Событие для лога или пустая строка."""
        previous, self._last_y = self._last_y, hat[1]
        if hat[1] == previous or hat[1] == 0:
            return ""
        if not at_rest:
            return "режим не сменён: рука в движении"
        name = self.modes.step(1 if hat[1] > 0 else -1)
        return f"mode={name}"
