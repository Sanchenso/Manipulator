"""Замер области lift/reach и точек для подгонки кинематики.

Скрипт сам ставит манипулятор в точки плана — медленно, по одной оси за раз;
оператор меряет линейкой и вводит r и z. Каждая запись сразу дописывается
в таблицу в конце docs/calibration_lr.md, в формате, который читает
tools/fit_kinematics.py.

    r — по горизонтали от переднего края основания до центра губок, мм
    z — от стола до центра губок, мм
    base = 1520 (ставит сам), захват закрыт (не трогает — закрыть заранее)

ДВИГАЕТ МАНИПУЛЯТОР. Пределы стенда (ящик суставов, связанная область) здесь
НЕ действуют — их и ищем. Действуют только Min/Max каналов в Control Center.
Maestro — в режиме USB Dual Port, стенд (python -m manipulator) закрыт.

    .\\.venv\\Scripts\\python.exe tools\\calib_points.py              проход 1
    .\\.venv\\Scripts\\python.exe tools\\calib_points.py --round 2    проход 2
    .\\.venv\\Scripts\\python.exe tools\\calib_points.py --round 3    проход 3 (пол)

Граница «ещё свободно» — первое из трёх: звенья касаются, серва гудит,
захват перестаёт быть параллелен столу.

В каждой точке:
    135 95 [заметка]   записать r и z, дальше
    нет [заметка]      сюда не встать — записать прочерк, дальше
    -20 / +20          сдвинуть lift (не больше ±100 за раз)
    r-20 / r+20        сдвинуть reach
    s                  пропустить точку        q — выход
    Ctrl+C во время движения — стоп на месте.
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from manipulator import config as config_loader  # noqa: E402
from manipulator.maestro import Maestro, MaestroError, describe_errors  # noqa: E402

DOC = ROOT / "docs" / "calibration_lr.md"

# Скорость на время замера, мкс/с: медленно, чтобы успеть остановить.
SPEED_US_PER_S = 400

# base при замере — точка отсчёта r (calibration_lr.md).
BASE_US = 1520

# На этом lift переезжаем между значениями reach. Свободен при любом reach
# из плана: замер 30.09 (950 → 1950…2000) и точки 24.10 (1050…2150 → до 2050+).
TRAVEL_LIFT = 2000

# Ось стоит дольше этого, не дойдя до цели, — значит, Maestro упёрлась
# в Min/Max канала из Control Center.
STALL_S = 0.5

MAX_NUDGE_US = 100

# План: (reach, lift, тип). Внутри одного reach lift только убывает.
#
# Проход 1. Стартовые lift для «низ» — старая нижняя граница (замер 30.09)
# плюс ~40 мкс запаса: от них опускаться -N до границы «ещё свободно». Для
# «верх» при 950 и 2208 старый верх 2000 — это был предел канала: подниматься +N.
PLAN_1 = [
    (950, 2000, "верх"),
    (950, 1980, "низ"),
    (1250, 1950, "середина"),
    (1250, 1670, "низ"),
    (1450, 1490, "низ"),
    (1650, 1950, "середина"),
    (1650, 1290, "низ"),
    (1850, 1260, "низ"),
    (2000, 1700, "середина"),
    (2000, 1260, "низ"),
    (2150, 1250, "низ"),
    (2208, 2000, "верх"),
    (2208, 1240, "низ"),
]

# Проход 2 (по итогам прохода 1, 26.10.2026). Верх с учётом наклона захвата
# при reach 1050…1850: точки Control Center 24.10 его не искали. Низ при
# 1850…2150 — перепроверка от +40 над найденным. 1463 — reach домашней позы:
# по проходу 1 lift 1530 лежит у самой нижней границы.
PLAN_2 = [
    (1050, 2020, "верх"),
    (1250, 2000, "верх"),
    (1450, 2000, "верх"),
    (1463, 1600, "низ"),
    (1650, 2000, "верх"),
    (1850, 2000, "верх"),
    (1850, 1300, "низ"),
    (2000, 1300, "низ"),
    (2150, 1290, "низ"),
    (2200, 1960, "верх"),
]

# Проход 3 (26.10.2026). Пол у дальнего вылета: после прохода 2 низ при
# 2000…2200 поднялся до 1300…1350, захват перестал опускаться ниже ~20 мм.
# Граница — касание губками стола (не давить) или наклон, что раньше.
PLAN_3 = [
    (2000, 1300, "стол"),
    (2150, 1350, "стол"),
    (2200, 1350, "стол"),
]

PLANS = {1: PLAN_1, 2: PLAN_2, 3: PLAN_3}

HINT = {
    "верх": "поднимайте +N до границы «ещё свободно», потом r z",
    "низ": "опускайте -N до границы «ещё свободно», потом r z",
    "середина": "просто замерьте: r z",
    "стол": "опускайте -10 до касания губками стола, не давить; потом r z стол (или r z наклон)",
    "доп": "план пройден; двигайте и пишите r z для доп. точек, q — выход",
}


class Stopped(Exception):
    pass


def goto(maestro: Maestro, channel: int, target_us: float, name: str) -> float:
    """Поставить ось и дождаться, пока Maestro до неё доедет. Возвращает, где встала."""
    target = round(target_us * 4) / 4
    maestro.set_target_us(channel, target)
    last = None
    still_since = time.monotonic()
    try:
        while True:
            pos = maestro.get_position_us(channel)
            if abs(pos - target) < 0.3:
                return pos
            now = time.monotonic()
            if last is None or abs(pos - last) >= 0.25:
                last, still_since = pos, now
            elif now - still_since > STALL_S:
                print(f"  {name}: Maestro встала на {pos:.0f} мкс, а не на {target:.0f} — "
                      f"упёрлась в Min/Max канала в Control Center")
                maestro.set_target_us(channel, pos)
                return pos
            time.sleep(0.02)
    except KeyboardInterrupt:
        pos = maestro.get_position_us(channel)
        maestro.set_target_us(channel, pos)
        print(f"\n  стоп: {name} оставлен на {pos:.0f} мкс")
        raise Stopped from None


def append_row(reach: float, kind: str, lift: float, r: str, z: str, note: str) -> None:
    with DOC.open("a", encoding="utf-8") as handle:
        handle.write(f"| {reach:.0f} | {kind} | {lift:.0f} | {r} | {z} | {note} |\n")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--round", type=int, choices=sorted(PLANS), default=1, help="проход плана")
    PLAN = PLANS[ap.parse_args().round]

    lines = [x for x in DOC.read_text(encoding="utf-8").splitlines() if x.strip()]
    if not lines or not lines[-1].lstrip().startswith("|"):
        print(f"{DOC} должен кончаться таблицей замера — строки дописываются в её конец.")
        return 1

    cfg = config_loader.load("arm_sg90")
    ch = {name: cfg["joints"][name]["channel"] for name in ("base", "lift", "reach")}
    controller = cfg["controller"]
    maestro = Maestro(controller["port"], controller.get("baudrate", 9600),
                      controller.get("timeout_s", 0.5))
    try:
        maestro.open()
        print(f"Maestro: {maestro.port_name}, {describe_errors(maestro.get_errors())}")
    except MaestroError as exc:
        print(exc)
        print("Ответа нет — Maestro, скорее всего, не в режиме USB Dual Port.")
        maestro.close()
        return 1

    try:
        for name, channel in ch.items():
            if maestro.get_position_us(channel) == 0:
                print(f"{name}: выход канала выключен (позиция 0) — включить в Control Center.")
                return 1
            maestro.set_speed(channel, max(1, round(SPEED_US_PER_S / 25)))
            maestro.set_acceleration(channel, 0)

        print(__doc__.split("В каждой точке:")[1].rstrip())
        print(f"\nСкорость {SPEED_US_PER_S} мкс/с. Захват закрыт? base едет в {BASE_US}.\n")
        try:
            goto(maestro, ch["base"], BASE_US, "base")
        except Stopped:
            pass

        index = 0
        written = 0
        need_move = True
        while True:
            if index < len(PLAN):
                reach, lift, kind = PLAN[index]
            else:
                kind = "доп"
            if need_move and index < len(PLAN):
                need_move = False
                try:
                    if abs(maestro.get_position_us(ch["reach"]) - reach) >= 0.5:
                        goto(maestro, ch["lift"], TRAVEL_LIFT, "lift")
                        goto(maestro, ch["reach"], reach, "reach")
                    goto(maestro, ch["lift"], lift, "lift")
                except Stopped:
                    pass

            cur_reach = maestro.get_position_us(ch["reach"])
            cur_lift = maestro.get_position_us(ch["lift"])
            step = f"{index + 1}/{len(PLAN)}" if index < len(PLAN) else "доп"
            try:
                line = input(f"[{step}] {kind}: reach {cur_reach:.0f}, lift {cur_lift:.0f} "
                             f"— {HINT[kind]}\n> ").strip()
            except (KeyboardInterrupt, EOFError):
                print()
                break

            try:
                if line == "q":
                    break
                if line == "s":
                    index += 1
                    need_move = True
                    continue
                m = re.fullmatch(r"(r?)([+-]\d+)", line)
                if m:
                    delta = int(m.group(2))
                    if abs(delta) > MAX_NUDGE_US:
                        print(f"  не больше ±{MAX_NUDGE_US} за раз")
                        continue
                    if m.group(1):
                        goto(maestro, ch["reach"], cur_reach + delta, "reach")
                    else:
                        goto(maestro, ch["lift"], cur_lift + delta, "lift")
                    continue
                m = re.fullmatch(r"(\d+(?:[.,]\d+)?)\s+(\d+(?:[.,]\d+)?)\s*(.*)", line)
                if m or line.startswith("нет"):
                    if m:
                        r, z, note = m.group(1).replace(",", "."), m.group(2).replace(",", "."), m.group(3)
                    else:
                        r, z, note = "-", "-", line[3:].strip() or "нет"
                    append_row(cur_reach, kind, cur_lift, r, z, note)
                    written += 1
                    print(f"  записано: reach {cur_reach:.0f}, lift {cur_lift:.0f}, {kind}, "
                          f"r {r}, z {z}")
                    if index < len(PLAN):
                        index += 1
                        need_move = True
                    continue
                print("  не понял. r z — записать, ±N — lift, r±N — reach, s — пропуск, q — выход")
            except Stopped:
                continue

        print(f"Записано точек: {written} — в конец {DOC.name}.")
        print("Рука оставлена на месте.")
        return 0
    except MaestroError as exc:
        print(f"Ошибка связи с Maestro: {exc}")
        return 1
    finally:
        maestro.close()


if __name__ == "__main__":
    raise SystemExit(main())
