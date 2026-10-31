"""Модель манипулятора: суставы, пределы, движение по скорости.

Один сустав = один канал Maestro. Все позиции в микросекундах.

Управление строится по скорости: наружу отдаётся не «встань в такую позицию»,
а «двигайся с такой долей от максимальной скорости». Целевая позиция
интегрируется здесь. Благодаря этому отпущенный стик означает «стой», а не
«прыгай в центр диапазона», и скорость ограничена по построению.

С 24.10.2026 это стенд для подбора профиля движения (шаг 0 этапа 10), и шаг
цикла — ПОРТ arm_step() из firmware/main/arm.c, ветка управления по скорости:
рампа доли скорости, рабочая точка через якобиан, ящик суставов, связанная
область lift/reach, отправка с шагом 0.25 мкс. Иначе числа, подобранные
здесь, не переносились бы в прошивку один в один. Правишь arm.c — сверяйся
с Arm.step(), и наоборот.

Одно расхождение с arm.c намеренное и временное: поведение рабочей точки
у предела (Arm._step_tool). Его сначала пробуют на стенде, потом переносят.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

from .kin import Envelope, Kinematics
from .maestro import Maestro

# Частота цикла, как ARM_LOOP_HZ в прошивке. До 24.10.2026 здесь было 50.
LOOP_HZ = 100

# Подстраховка от зависшего кадра, как ARM_MAX_DT_S в прошивке.
MAX_DT_S = 0.1

# Ниже этого порога слать Set Target бессмысленно: протокол Maestro всё равно
# округляет позицию до четверти микросекунды.
SEND_THRESHOLD_US = 0.25

# Единицы ограничений самой Maestro, пересчитанные в привычные микросекунды.
# Speed задаётся в (0.25 мкс)/(10 мс), Acceleration — в (0.25 мкс)/(10 мс)/(80 мс).
SPEED_UNIT_US_PER_S = 25.0
ACCEL_UNIT_US_PER_S2 = 312.5

MAX_SPEED_UNITS = 16383     # предел двухбайтового значения протокола
MAX_ACCEL_UNITS = 255

# Объезд (_escape: подъём и спуск у дна, ловушка): пробный сдвиг точки и
# насколько дальше заданного направления можно искать допустимое. Спуску
# меньше: на пологом дне (наклон до 15°) рука не должна уезжать вбок, пока
# держат «вниз».
ESCAPE_PROBE_MM = 0.5
ESCAPE_MAX_TURN_DEG = 85
ESCAPE_MAX_SINK_TURN_DEG = 75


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
    sent_us: float = 0.0    # что реально ушло в Maestro, кратно 0.25 мкс
    ratio: float = 0.0      # доля скорости, как её просит пульт, -1..+1
    eff: float = 0.0        # доля, которой сустав реально едет: ratio через рампу
    blocked: bool = False   # упёрся в связанную область lift/reach

    def clamp(self, value: float) -> float:
        return max(self.min_us, min(self.max_us, value))

    @property
    def at_limit(self) -> str:
        if self.target_us <= self.min_us + 0.5:
            return "min"
        if self.target_us >= self.max_us - 0.5:
            return "max"
        return ""


def _speed_units(ceiling_us_per_s: float) -> int:
    # Ноль в Maestro означает «без ограничения», поэтому снизу режем единицей.
    return max(1, min(MAX_SPEED_UNITS, round(ceiling_us_per_s / SPEED_UNIT_US_PER_S)))


class Arm:
    def __init__(
        self,
        maestro: Maestro,
        joints: dict[str, Joint],
        kin: Kinematics | None = None,
        envelope: Envelope | None = None,
        tool_speed_mm_s: float = 150.0,
        ratio_ramp_s: float = 0.08,
        cartesian: bool = True,
        dry_run: bool = False,
    ) -> None:
        self.maestro = maestro
        self.joints = joints
        self.kin = kin
        self.envelope = envelope or Envelope([])
        self.tool_speed_mm_s = tool_speed_mm_s
        self.ratio_ramp_s = ratio_ramp_s
        self.dry_run = dry_run
        self.headroom = 1.0
        has_lr = "lift" in joints and "reach" in joints
        # Рабочая точка — как ARM_CARTESIAN в прошивке. Без кинематики или без
        # одного из суставов работать ей не на чем.
        self.cartesian = cartesian and has_lr and kin is not None
        # Связанная область действует и без рабочей точки — как в прошивке.
        self._lr = has_lr and bool(self.envelope)

    @classmethod
    def from_config(
        cls,
        maestro: Maestro,
        cfg: dict[str, Any],
        dry_run: bool = False,
        cartesian: bool = True,
    ) -> "Arm":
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

        kin = Kinematics.from_config(cfg) if "kinematics" in cfg else None
        limits = cfg.get("maestro_limits", {})
        return cls(
            maestro,
            joints,
            kin=kin,
            envelope=Envelope.from_config(cfg),
            tool_speed_mm_s=float((cfg.get("kinematics") or {}).get("tool_speed_mm_s", 150.0)),
            ratio_ramp_s=float(limits.get("ratio_ramp_s", 0.08)),
            cartesian=cartesian,
            dry_run=dry_run,
        )

    # -- инициализация -------------------------------------------------

    def sync_from_hardware(self) -> None:
        """Считать фактические позиции, чтобы при старте ничего не дёрнулось.

        Если канал ни разу не командовали, Maestro возвращает 0 — тогда берём
        домашнюю позу, иначе первая же команда швырнула бы сустав в min_us.
        """
        for joint in self.joints.values():
            if self.dry_run:
                joint.target_us = joint.home_us
            else:
                position = self.maestro.get_position_us(joint.channel)
                joint.target_us = joint.clamp(position) if position > 0 else joint.home_us
            joint.sent_us = joint.target_us
            joint.ratio = joint.eff = 0.0

    def apply_maestro_limits(self, headroom: float, ramp_time_s: float) -> dict[str, tuple[int, int]]:
        """Ограничения на уровне самого контроллера — независимый слой защиты.

        Работают, даже если управляющий скрипт упадёт, зависнет с отклонённым
        стиком или отвалится геймпад.

        Значения не задаются отдельно, а выводятся из max_speed_us_per_s каждого
        сустава: аппаратный потолок ставится в headroom раз выше программного.
        Так два ограничения не могут разъехаться при правке конфига — потолок
        всегда остаётся именно потолком, а обычное управление в него не упирается.

        ramp_time_s — за сколько секунд разрешено разогнаться до полной скорости.
        0 — ускорение не ограничено, как MAESTRO_RAMP_TIME_S = 0 в прошивке:
        плавность тогда даёт рампа доли скорости (ratio_ramp_s).
        """
        self.headroom = headroom
        applied: dict[str, tuple[int, int]] = {}
        for joint in self.joints.values():
            ceiling = joint.max_speed_us_per_s * headroom
            speed = _speed_units(ceiling)
            if ramp_time_s > 0:
                accel = max(
                    1,
                    min(MAX_ACCEL_UNITS, round(ceiling / ACCEL_UNIT_US_PER_S2 / ramp_time_s)),
                )
            else:
                accel = 0
            applied[joint.name] = (speed, accel)
            if not self.dry_run:
                self.maestro.set_speed(joint.channel, speed)
                self.maestro.set_acceleration(joint.channel, accel)
        return applied

    def set_max_speed(self, name: str, us_per_s: float) -> None:
        """Сменить скорость сустава на ходу — вместе с потолком в самой Maestro.

        Без второго потолок остался бы прежним, и Maestro срезала бы новую
        скорость, отставая от цели.
        """
        joint = self.joints[name]
        joint.max_speed_us_per_s = us_per_s
        if not self.dry_run:
            self.maestro.set_speed(joint.channel, _speed_units(us_per_s * self.headroom))

    # -- движение ------------------------------------------------------

    def step(self, commands: dict[str, float], dt: float) -> None:
        """Один шаг цикла: доли скорости → рампа → якобиан → пределы → область.

        commands — доли скорости по именам суставов, -1..+1; кого нет — тот 0.
        В режиме рабочей точки доля lift — вертикальная скорость точки (+ вверх),
        reach — горизонтальная (+ дальше от базы).
        """
        for joint in self.joints.values():
            ratio = float(commands.get(joint.name, 0.0))
            # Мусор не должен отравлять интегратор: одно NaN в target_us — и сустав
            # больше никогда не сдвинется осмысленно.
            joint.ratio = 0.0 if math.isnan(ratio) else max(-1.0, min(1.0, ratio))

        # Рампа доли скорости, ARM_RATIO_RAMP_S. Ноль — без рампы.
        max_delta = dt / self.ratio_ramp_s if self.ratio_ramp_s > 0 else math.inf
        for joint in self.joints.values():
            joint.eff += max(-max_delta, min(max_delta, joint.ratio - joint.eff))

        steps = {name: j.eff * j.max_speed_us_per_s * dt for name, j in self.joints.items()}

        if self.cartesian:
            # lift и reach в режиме рабочей точки едут только парой.
            self._step_tool(dt)
            del steps["lift"], steps["reach"]

        # Порядок обхода — как JOINTS в прошивке (base, lift, reach, grip): reach
        # проверяется по области уже с новым lift этого же шага.
        for name, step in steps.items():
            joint = self.joints[name]
            if step == 0.0:
                continue
            target = joint.clamp(joint.target_us + step)

            # Шаг принимается, если не уводит точку дальше от области, чем она
            # уже была: изнутри — остаёмся внутри, снаружи — можно только
            # выезжать. Второй сустав едет свободно: у стенки рука скользит.
            blocked = False
            if self._lr and joint.name in ("lift", "reach"):
                lift, reach = self.joints["lift"], self.joints["reach"]
                before = self.envelope.violation_us(lift.target_us, reach.target_us)
                after = self.envelope.violation_us(
                    target if joint is lift else lift.target_us,
                    target if joint is reach else reach.target_us,
                )
                if after > before:
                    target = joint.target_us
                    blocked = True
            joint.blocked = blocked
            joint.target_us = target

    def _tool_rates(self, vr: float, vz: float) -> tuple[float, float] | None:
        """Скорости lift и reach (мкс/с) для скорости точки (vr, vz) мм/с.

        None — вырожденная поза.
        """
        lift, reach = self.joints["lift"], self.joints["reach"]
        rates = self.kin.joint_rates(lift.target_us, reach.target_us, vr, vz)
        if rates is None:
            return None
        rate_lift, rate_reach = rates
        # Одна из серв не успевает — замедляем обе поровну: рабочая точка едет
        # в ту же сторону, только медленнее.
        k = 1.0
        if abs(rate_lift) > lift.max_speed_us_per_s:
            k = lift.max_speed_us_per_s / abs(rate_lift)
        if abs(rate_reach) > reach.max_speed_us_per_s:
            k = min(k, reach.max_speed_us_per_s / abs(rate_reach))
        return rate_lift * k, rate_reach * k

    def _try_pair(self, d_lift: float, d_reach: float) -> bool:
        """Сдвинуть lift и reach вместе, если оба остаются в ящике, а точка —
        не дальше от связанной области, чем была. Иначе не трогать ничего."""
        lift, reach = self.joints["lift"], self.joints["reach"]
        lift_next = lift.target_us + d_lift
        reach_next = reach.target_us + d_reach
        if not (lift.min_us <= lift_next <= lift.max_us
                and reach.min_us <= reach_next <= reach.max_us):
            return False
        if self._lr:
            before = self.envelope.violation_us(lift.target_us, reach.target_us)
            if self.envelope.violation_us(lift_next, reach_next) > before:
                return False
        lift.target_us, reach.target_us = lift_next, reach_next
        return True

    def _step_tool(self, dt: float) -> None:
        """Шаг рабочей точки, при котором предел не меняет направление движения.

        РАСХОЖДЕНИЕ С arm.c (решено 24.10.2026, в прошивку — на шаге 1 этапа 10).
        Там каждый сустав режется своим пределом отдельно, и у предела вторая
        серва едет одна: точка уходит по дуге её звена — «вперёд», а захват
        поднимается. Оператор при этом управляет уже плечами, а не точкой.

        Здесь пара движется только целиком. Не влез весь шаг — пробуем
        по отдельности горизонталь и вертикаль: их оператор задал сам, и
        скольжение вдоль предела идёт только по ним. Не влезло и так —
        подползаем к пределу укороченным шагом в том же направлении.
        Не сдвинулись совсем — последняя попытка, _escape(): подъём и спуск
        у дна, выход из ловушки.
        """
        lift, reach = self.joints["lift"], self.joints["reach"]
        vz = lift.eff * self.tool_speed_mm_s
        vr = reach.eff * self.tool_speed_mm_s
        if not (vz or vr):
            return

        directions = [(vr, vz)]
        if vr and vz:
            # Сначала составляющая, которую просят сильнее: в углу, где
            # по отдельности влезают обе, выигрывает она.
            directions += sorted([(vr, 0.0), (0.0, vz)], key=lambda d: -abs(d[0] + d[1]))
        for i, (r_try, z_try) in enumerate(directions):
            rates = self._tool_rates(r_try, z_try)
            if rates is not None and self._try_pair(rates[0] * dt, rates[1] * dt):
                lift.blocked = reach.blocked = i > 0
                return

        rates = self._tool_rates(vr, vz)
        moved = False
        if rates is not None:
            for fraction in (0.5, 0.25):
                if self._try_pair(rates[0] * dt * fraction, rates[1] * dt * fraction):
                    moved = True
                    break
        if not moved:
            self._escape(vr, vz, dt)
        lift.blocked = reach.blocked = True

    def _fits(self, vr: float, vz: float) -> bool:
        """Влезает ли сдвиг точки на ESCAPE_PROBE_MM в направлении (vr, vz)."""
        rates = self._tool_rates(vr, vz)
        if rates is None:
            return False
        lift, reach = self.joints["lift"], self.joints["reach"]
        saved = lift.target_us, reach.target_us
        norm = math.hypot(vr, vz)
        fits = self._try_pair(rates[0] / norm * ESCAPE_PROBE_MM, rates[1] / norm * ESCAPE_PROBE_MM)
        lift.target_us, reach.target_us = saved
        return fits

    def _near_floor(self) -> bool:
        """Точка ближе к нижней границе lift, чем к верхней (ящик и область)."""
        lift, reach = self.joints["lift"], self.joints["reach"]
        lo, hi = lift.min_us, lift.max_us
        if self._lr:
            bounds = self.envelope.bounds_us(reach.target_us)
            if bounds is not None:
                lo, hi = max(lo, bounds[0]), min(hi, bounds[1])
        return lift.target_us - lo <= hi - lift.target_us

    def _escape(self, vr: float, vz: float, dt: float) -> None:
        """Объезд, когда шаг точки не прошёл совсем (решено 31.10.2026).
        Едем по ближайшему допустимому направлению, не дальше
        ESCAPE_MAX_TURN_DEG от заданного. Три случая:

        - Подъём от дна: оператор просит вверх (vz > 0), а точка у нижней
          границы. Тогда рука поднимается всегда — по направлению, которое
          тоже ведёт вверх. У дальнего низа граница наклона захвата завалена
          вперёд, и чистое «вверх» в неё упирается: без этого из точки «взять
          со стола» (lift 1248 / reach 2208) было не выбраться. У потолка
          и без подъёма в команде — по-прежнему строго.
        - Спуск у дна (vz < 0) — зеркально, но не дальше
          ESCAPE_MAX_SINK_TURN_DEG. Дно области всюду спускается к точке
          «взять со стола», и «вниз» по нему ведёт туда; на пологих участках
          (r 178…229, наклон 7…13°) точка встаёт, а не уезжает вбок.
        - Ловушка: угол, откуда не выпускает ни одно из восьми направлений
          стика (в том же углу допустим клин около 8°).

        В остальных случаях правило 24.10 строгое: у предела точка стоит.
        В arm.c этого нет: там каждый сустав режется отдельно, и запереть
        точку нельзя. Переносить вместе с правилом 24.10 (шаг 1 этапа 10).
        """
        floor = vz != 0 and self._near_floor()
        if not floor and any(self._fits(math.cos(k * math.pi / 4), math.sin(k * math.pi / 4))
                             for k in range(8)):
            return
        speed, heading = math.hypot(vr, vz), math.atan2(vz, vr)
        max_turn = ESCAPE_MAX_SINK_TURN_DEG if floor and vz < 0 else ESCAPE_MAX_TURN_DEG
        for turn in range(5, max_turn + 1, 5):
            for angle in (heading + math.radians(turn), heading - math.radians(turn)):
                d_r, d_z = math.cos(angle), math.sin(angle)
                if floor and d_z * vz <= 0:     # подъём — только вверх, спуск — вниз
                    continue
                if not self._fits(d_r, d_z):
                    continue
                rates = self._tool_rates(speed * d_r, speed * d_z)
                if rates is not None and self._try_pair(rates[0] * dt, rates[1] * dt):
                    return

    def stop(self) -> None:
        """Обнулить скорости сразу, мимо рампы: аварийный стоп, как arm_stop()."""
        for joint in self.joints.values():
            joint.ratio = joint.eff = 0.0

    def commit(self) -> None:
        """Отправить изменившиеся цели. Молчим, когда ничего не менялось."""
        for joint in self.joints.values():
            if abs(joint.target_us - joint.sent_us) < SEND_THRESHOLD_US:
                continue
            # Шаг протокола — 0.25 мкс. Целые микросекунды дают ступеньки на малой
            # скорости. Запоминаем отправленное, а не цель: остаток меньше шага
            # копится в target_us и уедет следующей командой.
            value = math.floor(joint.target_us * 4 + 0.5) / 4
            if not self.dry_run:
                self.maestro.set_target_us(joint.channel, value)
            joint.sent_us = value

    def tool_point(self) -> tuple[float, float] | None:
        """Рабочая точка (r, z) по модели, мм. None — модели нет."""
        if self.kin is None or "lift" not in self.joints or "reach" not in self.joints:
            return None
        return self.kin.forward(self.joints["lift"].target_us, self.joints["reach"].target_us)

    def go_home(self, speed_scale: float = 0.4) -> None:
        """Плавно увести в домашнюю позу. Блокирующий вызов.

        Идём медленнее обычного: это движение выполняется без участия
        оператора, и он может не успеть среагировать. Связанную область этот
        путь не проверяет: дом внутри неё, и ход к нему прямой по суставам.
        """
        self.stop()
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
            if joint.blocked:
                mark = "#"
            parts.append(f"{joint.name[0].upper()}{joint.target_us:6.1f}{mark}")
        point = self.tool_point()
        if point is not None:
            parts.append(f"r{point[0]:4.0f} z{point[1]:4.0f}")
        return " ".join(parts)
