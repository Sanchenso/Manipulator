"""Отправка команд скорости на ESP32 по UDP.

Это второй приёмник команд, наравне с прямым управлением Maestro по USB
(`arm.py`). Разница принципиальная: **velocity-модель здесь не работает**.
Целевые позиции интегрирует прошивка, ей же принадлежат пределы суставов
и ограничение скорости. Отсюда уходят только сырые доли скорости.

Интегрировать ещё и тут было бы ошибкой: пределы считались бы дважды,
двумя разными кусками кода, и разъехались бы при первой же правке одного
из них.

UDP, а не TCP: кадр устаревает за 20 мс. Потерянный кадр не жаль,
а переспрашивать его вредно — приедет уже неправда.

Формат кадра описан в firmware/main/link.h. Правишь здесь — правь и там.
"""

from __future__ import annotations

import socket
import struct
from typing import Any

# Заголовок кадра. Магия защищает от исполнения случайного мусора,
# прилетевшего на открытый порт.
FRAME_MAGIC = ord("M")
FRAME_VERSION = 1
FLAG_ENABLE = 1 << 0

# Порядок суставов в кадре. Задан протоколом; прошивка разбирает его
# по именам, так что переставлять строки здесь нельзя, а в joints.h — можно.
FRAME_JOINTS = ("base", "lift", "reach", "grip")

# 4 байта заголовка + 4 доли скорости, по байту на сустав.
FRAME_FORMAT = "<4B4b"

# Кадр версии 2 (позиционный режим, 01.10.2026): 4 байта заголовка, байт
# режимов (бит i = ось i — ЦЕЛЬ, иначе скорость), байт потолка скорости
# позиционного режима (%), 4 значения int16 = доля × 10000. Скорость
# −10000…+10000, цель 0…10000. Подробно — firmware/main/link.h.
FRAME_VERSION_GOALS = 2
FRAME_FORMAT_GOALS = "<6B4h"
FRAME_SCALE_GOALS = 10000


class Link:
    def __init__(self, cfg: dict[str, Any]) -> None:
        self.host = cfg["host"]
        self.port = int(cfg["port"])
        self.rate_hz = float(cfg.get("rate_hz", 50))
        self.sock: socket.socket | None = None
        self.sent = 0
        self._seq = 0
        self._last: dict[str, float] = {}
        self._goals: dict[str, float] = {}
        self._enabled = False

    @property
    def target(self) -> str:
        return f"{self.host}:{self.port}"

    def open(self) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Блокировать цикл управления ради отправки нельзя: если сеть встала,
        # правильная реакция — пропустить кадр, а не ждать. Прошивка через
        # 300 мс молчания остановит руку сама.
        self.sock.setblocking(False)

    def send(
        self,
        commands: dict[str, float],
        enabled: bool,
        dt: float = 0.0,
        goals: dict[str, float] | None = None,
        goal_cap: float = 0.0,
    ) -> None:
        """Отправить кадр. Звать КАЖДЫЙ круг цикла, в том числе с нулями.

        `goals` — цели позиционного режима по именам суставов, доли 0…1
        (`None` — обычный кадр версии 1, как раньше; `{}` — кадр версии 2
        без целей). Сустав, указанный в `goals`, ведёт прошивка сама, его
        скорость из `commands` игнорируется. `goal_cap` — потолок скорости
        позиционного режима, доля 0…1; прошивка не пустит выше своего.

        Молчание для прошивки — это команда «стой»: сторожевой таймер
        обнуляет скорости, если кадров нет дольше 300 мс. Поэтому кадр
        из нулей не бессмысленный, он означает «я жив, стики в центре».

        `dt` принимается и НЕ используется — он есть в общем интерфейсе
        приёмника ради LocalSink, который на него интегрирует. Здесь
        интегрировать нечего: целевые позиции считает прошивка, отсюда
        уходят только доли скорости. Параметр оставлен, чтобы оба приёмника
        звались из loop() одинаково, а не чтобы когда-нибудь пригодиться.
        """
        del dt
        if self.sock is None:
            return

        self._enabled = enabled

        # Разрешения нет — шлём нули, не отклонение стиков. Прошивка и сама
        # обнулит скорости без подтверждения, но отправлять реальные значения
        # в заведомо запрещённом состоянии незачем: один потерянный бит
        # разрешения не должен превращаться в движение.
        ratios = commands if enabled else {}
        targets = goals if (enabled and goals) else {}

        if goals is None:
            payload = [
                FRAME_MAGIC,
                FRAME_VERSION,
                FLAG_ENABLE if enabled else 0,
                self._seq,
            ]
            for name in FRAME_JOINTS:
                value = float(ratios.get(name, 0.0))
                value = max(-1.0, min(1.0, value))
                payload.append(int(round(value * 100)))
            packed = struct.pack(FRAME_FORMAT, *payload)
        else:
            modes = 0
            values = []
            for bit, name in enumerate(FRAME_JOINTS):
                if name in targets:
                    modes |= 1 << bit
                    goal = max(0.0, min(1.0, float(targets[name])))
                    values.append(int(round(goal * FRAME_SCALE_GOALS)))
                else:
                    speed = max(-1.0, min(1.0, float(ratios.get(name, 0.0))))
                    values.append(int(round(speed * FRAME_SCALE_GOALS)))
            cap = int(round(max(0.0, min(1.0, goal_cap)) * 100))
            packed = struct.pack(
                FRAME_FORMAT_GOALS,
                FRAME_MAGIC,
                FRAME_VERSION_GOALS,
                FLAG_ENABLE if enabled else 0,
                self._seq,
                modes,
                cap,
                *values,
            )

        self._seq = (self._seq + 1) & 0xFF
        self._last = {name: float(ratios.get(name, 0.0)) for name in FRAME_JOINTS}
        self._goals = {name: float(v) for name, v in targets.items()}

        try:
            self.sock.sendto(packed, (self.host, self.port))
            self.sent += 1
        except OSError:
            # Сеть отвалилась или адрес недостижим. Молчим и едем дальше:
            # на той стороне это и есть сигнал остановиться.
            pass

    def status_line(self) -> str:
        mark = "ДВИЖ" if self._enabled else "стоп"
        parts = [
            f"{name}=>{self._goals[name]:.2f}" if name in self._goals
            else f"{name}={self._last.get(name, 0.0):+.2f}"
            for name in FRAME_JOINTS
        ]
        return f"{mark}  " + "  ".join(parts) + f"  кадров={self.sent}"

    def close(self) -> None:
        if self.sock is not None:
            # Последний кадр — заведомо нулевой и без разрешения. Не замена
            # сторожу, а вежливость: рука встанет сразу, а не через 300 мс.
            self.send({}, False)
            self.sock.close()
            self.sock = None
