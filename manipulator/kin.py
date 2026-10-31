"""Кинематика рабочей точки и связанная область lift/reach.

ПОРТ firmware/main/kin.c и joint_lr_violation_us() / joint_lr_bounds_us()
из firmware/main/joints.c
для пути по USB (стенд шага 0 этапа 10): профиль движения, подобранный здесь,
должен переноситься в прошивку один в один. Числа сюда не копируются — они
берутся из config/arm_sg90.yaml (`kinematics`, `envelope_lr`), который сам
и есть дубль прошивки. Дублируется ЛОГИКА: правишь kin.c, joints.c или arm.c —
сверяйся с этим файлом и с Arm.step().

Плоская двухзвенка, захват параллелограммом всегда горизонтален. lift ведёт
первое звено, reach — второе, связи между приводами нет:

    a = a0 + a1 * (lift  - 1500)      первое звено, рад
    b = b0 + b2 * (reach - 1500)      второе звено, рад
    r = r0 + L1 * cos a + L2 * cos b  мм от оси базы
    z = z0 + L1 * sin a + L2 * sin b  мм над столом

Модель НЕ измеряет положение, она только объясняет, куда сдвинется точка.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

# Ниже этого |sin(b - a)| звенья почти на одной прямой: якобиан вырождается,
# скорость сервы на единицу скорости точки растёт без предела. Здесь движение
# точки не считаем. То же, что KIN_SINGULAR_SIN в kin.h.
SINGULAR_SIN = 0.05


@dataclass(frozen=True)
class Kinematics:
    r0: float
    z0: float
    l1: float
    l2: float
    a0: float
    a1: float
    b0: float
    b2: float

    @classmethod
    def from_config(cls, cfg: dict[str, Any]) -> "Kinematics":
        k = cfg["kinematics"]
        return cls(
            r0=float(k["r0_mm"]),
            z0=float(k["z0_mm"]),
            l1=float(k["l1_mm"]),
            l2=float(k["l2_mm"]),
            a0=float(k["a0_rad"]),
            a1=float(k["a1_rad_per_us"]),
            b0=float(k["b0_rad"]),
            b2=float(k["b2_rad_per_us"]),
        )

    def _angles(self, lift_us: float, reach_us: float) -> tuple[float, float]:
        return (
            self.a0 + self.a1 * (lift_us - 1500.0),
            self.b0 + self.b2 * (reach_us - 1500.0),
        )

    def forward(self, lift_us: float, reach_us: float) -> tuple[float, float]:
        """Положение рабочей точки (r, z), мм."""
        a, b = self._angles(lift_us, reach_us)
        return (
            self.r0 + self.l1 * math.cos(a) + self.l2 * math.cos(b),
            self.z0 + self.l1 * math.sin(a) + self.l2 * math.sin(b),
        )

    def joint_rates(
        self, lift_us: float, reach_us: float, vr_mm_s: float, vz_mm_s: float
    ) -> tuple[float, float] | None:
        """Скорости серв (мкс/с), при которых точка едет со скоростью (vr, vz).

        None — вырожденная поза: звенья почти на одной прямой.
        """
        a, b = self._angles(lift_us, reach_us)

        # Якобиан: столбец lift — первое звено, столбец reach — второе.
        j11 = -self.l1 * math.sin(a) * self.a1
        j12 = -self.l2 * math.sin(b) * self.b2
        j21 = self.l1 * math.cos(a) * self.a1
        j22 = self.l2 * math.cos(b) * self.b2

        if abs(math.sin(b - a)) < SINGULAR_SIN:
            return None
        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-12:
            return None

        return (
            (j22 * vr_mm_s - j12 * vz_mm_s) / det,
            (-j21 * vr_mm_s + j11 * vz_mm_s) / det,
        )

    def inverse(self, r_mm: float, z_mm: float) -> list[tuple[float, float]]:
        """Позы (lift, reach), мкс, в которых модель ставит рабочую точку в (r, z).

        Оба решения двухзвенки, без пределов: какое годится, решает вызывающий.
        Пусто — точка дальше суммы звеньев или ближе их разности. В kin.c этой
        функции нет: прошивка ведёт точку по скоростям (joint_rates), обратная
        задача нужна только обратному замеру (tools/calib_inverse.py).
        """
        dx, dz = r_mm - self.r0, z_mm - self.z0
        d = math.hypot(dx, dz)
        if d < 1e-9:
            return []
        c = (d * d + self.l1 ** 2 - self.l2 ** 2) / (2.0 * self.l1 * d)
        if abs(c) > 1.0:
            return []

        phi = math.atan2(dz, dx)
        poses = []
        for sign in (1.0, -1.0):
            a = phi + sign * math.acos(c)
            b = math.atan2(dz - self.l1 * math.sin(a), dx - self.l1 * math.cos(a))
            # Угол известен по модулю 2pi: берём ближайший к середине хода сервы.
            a += 2.0 * math.pi * round((self.a0 - a) / (2.0 * math.pi))
            b += 2.0 * math.pi * round((self.b0 - b) / (2.0 * math.pi))
            poses.append((1500.0 + (a - self.a0) / self.a1,
                          1500.0 + (b - self.b0) / self.b2))
        return poses


class Envelope:
    """Связанная область lift/reach: для каждого reach — допустимый отрезок lift.

    Между строками линейная интерполяция. Вне таблицы по reach область
    не ограничивает — там действует только ящик суставов.
    """

    def __init__(self, rows: list[tuple[float, float, float]]) -> None:
        self.rows = sorted(rows)

    @classmethod
    def from_config(cls, cfg: dict[str, Any]) -> "Envelope":
        return cls([
            (float(p["reach_us"]), float(p["lift_lo_us"]), float(p["lift_hi_us"]))
            for p in cfg.get("envelope_lr") or []
        ])

    def __bool__(self) -> bool:
        return len(self.rows) >= 2

    def bounds_us(self, reach_us: float) -> tuple[float, float] | None:
        """Допустимый отрезок lift при этом reach. None — вне таблицы."""
        rows = self.rows
        if len(rows) < 2 or reach_us < rows[0][0] or reach_us > rows[-1][0]:
            return None

        k = 1
        while k < len(rows) - 1 and reach_us > rows[k][0]:
            k += 1
        a, b = rows[k - 1], rows[k]

        span = b[0] - a[0]
        t = (reach_us - a[0]) / span if span > 0 else 0.0
        return a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])

    def violation_us(self, lift_us: float, reach_us: float) -> float:
        """Насколько (lift, reach) вне области, мкс по lift. 0 — внутри."""
        bounds = self.bounds_us(reach_us)
        if bounds is None:
            return 0.0
        lo, hi = bounds

        if lift_us < lo:
            return lo - lift_us
        if lift_us > hi:
            return lift_us - hi
        return 0.0
