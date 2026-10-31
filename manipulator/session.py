"""Стенд подбора профиля движения: подстройка на ходу и лог сеанса.

Шаг 0 этапа 10 (docs/roadmap.md): профиль — скорости, рампа, кривая
отклика — подбирается по ощущениям прямо во время езды, крестовиной
геймпада (ключ --tune), а разбирается потом по логу.

    ←/→  выбрать параметр        ↑/↓  больше / меньше

Найденные значения в конфиги сами НЕ пишутся: PyYAML потерял бы комментарии.
Их печатает итог сеанса, а переносят руками — в YAML и в прошивку.
"""

from __future__ import annotations

import csv
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

LOG_DIR = Path(__file__).resolve().parent.parent / "logs"

# Как часто сбрасывать лог на диск. Чаще незачем: 100 строк в секунду.
FLUSH_INTERVAL_S = 1.0


@dataclass
class Param:
    key: str                       # имя в строке состояния и в логе
    get: Callable[[], float]
    set: Callable[[float], None]
    lo: float
    hi: float
    step: float                    # множитель, если mul, иначе прибавка
    mul: bool
    fmt: str
    where: str                     # куда переносить найденное значение
    initial: float = 0.0

    def text(self) -> str:
        return format(self.get(), self.fmt)


class Tuner:
    """Параметры профиля по кругу, ←/→ — выбор, ↑/↓ — значение.

    Срабатывает на нажатие, а не на удержание: удерживаемая крестовина
    не должна разгонять скорость сама.
    """

    def __init__(self, params: list[Param]) -> None:
        self.params = params
        for p in params:
            p.initial = p.get()
        self.index = 0
        self._last = (0, 0)

    def poll(self, hat: tuple[int, int]) -> str:
        """Обработать крестовину. Возвращает событие для лога или пустую строку."""
        previous, self._last = self._last, hat
        if hat == previous or hat == (0, 0):
            return ""
        x, y = hat
        if x:
            self.index = (self.index + x) % len(self.params)
            return f"выбран {self.params[self.index].key}"
        p = self.params[self.index]
        value = p.get()
        if p.mul:
            value = value * p.step if y > 0 else value / p.step
        else:
            # Округление — чтобы 0.08 - 8 × 0.01 давало ноль, а не 1e-17.
            value = round(value + p.step if y > 0 else value - p.step, 6)
        value = max(p.lo, min(p.hi, value))
        p.set(value)
        return f"{p.key}={p.text()}"

    def status_line(self) -> str:
        parts = []
        for i, p in enumerate(self.params):
            text = f"{p.key} {p.text()}"
            parts.append(f"[{text}]" if i == self.index else text)
        return " ".join(parts)

    def summary(self) -> list[str]:
        lines = []
        for p in self.params:
            changed = abs(p.get() - p.initial) > 1e-9
            mark = f"  (было {format(p.initial, p.fmt)})" if changed else ""
            lines.append(f"  {p.key:6} {p.text():>8}{mark}  ->  {p.where}")
        return lines


class LoopStats:
    """Ровность цикла: период шага и время работы внутри него, мс."""

    def __init__(self) -> None:
        self.periods: list[float] = []
        self.works: list[float] = []

    def add(self, period_s: float, work_s: float) -> None:
        self.periods.append(period_s * 1000)
        self.works.append(work_s * 1000)

    @staticmethod
    def _quantile(values: list[float], q: float) -> float:
        return values[min(len(values) - 1, int(q * (len(values) - 1)))]

    def lines(self, loop_hz: float) -> list[str]:
        # Первый период — от старта до первого шага, он не показателен.
        periods = sorted(self.periods[1:])
        works = sorted(self.works)
        if not periods:
            return []
        nominal = 1000 / loop_hz
        late = sum(1 for x in periods if x > nominal * 1.5)
        q = self._quantile
        return [
            f"Цикл: {len(periods)} шагов, период медиана {q(periods, 0.5):.1f} мс, "
            f"99 % {q(periods, 0.99):.1f}, максимум {periods[-1]:.1f} "
            f"(норма {nominal:.0f}); длиннее {nominal * 1.5:.0f} мс — {late}",
            f"Работа внутри шага: медиана {q(works, 0.5):.1f} мс, "
            f"99 % {q(works, 0.99):.1f}, максимум {works[-1]:.1f}",
        ]


class SessionLog:
    """CSV на сеанс: строка на шаг цикла, шапка — строки с `#`.

    Событие (смена параметра, потеря геймпада) пишется в колонку `event`
    той строки, на которой оно случилось.
    """

    def __init__(self, prefix: str, header: dict[str, object], columns: list[str]) -> None:
        LOG_DIR.mkdir(exist_ok=True)
        self.path = LOG_DIR / f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self._file = self.path.open("w", encoding="utf-8", newline="")
        for key, value in header.items():
            self._file.write(f"# {key}: {value}\n")
        self._writer = csv.writer(self._file)
        self._writer.writerow(columns)
        self._last_flush = time.monotonic()

    def row(self, values: list[object]) -> None:
        self._writer.writerow(values)
        now = time.monotonic()
        if now - self._last_flush >= FLUSH_INTERVAL_S:
            self._last_flush = now
            self._file.flush()

    def close(self) -> None:
        self._file.close()
