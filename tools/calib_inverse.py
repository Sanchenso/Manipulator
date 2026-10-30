"""Обратный замер модели кинематики: точка (r, z) → поза по модели → линейка.

Скрипт сам ставит рабочую точку в заданную (r, z) по обратной кинематике
(Kinematics.inverse в manipulator/kin.py); оператор сверяет линейкой. Каждая
запись сразу дописывается в таблицу в конце docs/calibration_lr.md, в формате,
который читает tools/fit_kinematics.py.

    r — по горизонтали от переднего края основания до центра губок, мм
    z — от стола до центра губок, мм
    base = 1520 (ставит сам), захват закрыт (не трогает — закрыть заранее)

Точки лежат на горизонталях z: разброс фактического z по линии — это и
проверка горизонтального движения точки.

ДВИГАЕТ МАНИПУЛЯТОР. В отличие от calib_points.py, ящик суставов (с отступом
safety_margin_us) и связанная область lift/reach здесь ДЕЙСТВУЮТ: точки вне
них отсеиваются до первого движения. Maestro — в режиме USB Dual Port,
стенд (python -m manipulator) закрыт.

    .\\.venv\\Scripts\\python.exe tools\\calib_inverse.py           замер
    .\\.venv\\Scripts\\python.exe tools\\calib_inverse.py --plan    план и пути, без Maestro

В каждой точке:
    Enter              совпало в пределах 5 мм — записать цель
    168 262 [заметка]  фактические r и z — записать их
    нет [заметка]      поза негодная (наклон, касание, гудит) — прочерк
    s                  пропустить точку        q — выход
    Ctrl+C во время движения — стоп на месте.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from calib_points import (BASE_US, DOC, SPEED_US_PER_S, TRAVEL_LIFT,  # noqa: E402
                          Stopped, append_row, goto)
from fit_kinematics import AXIS_OFFSET_MM  # noqa: E402
from manipulator import config as config_loader  # noqa: E402
from manipulator.kin import Envelope, Kinematics  # noqa: E402
from manipulator.maestro import Maestro, MaestroError, describe_errors  # noqa: E402

# План: горизонтали z и точки r на них в порядке обхода, мм (r от края
# основания). Змейкой сверху вниз, пол в конце. Подобрано по модели 26.10.2026:
# внутри ящика и области с запасом от стенок ≥ 20 мкс. z 10 — одна точка
# у пола с запасом 9 мкс: нижняя стенка там — замеренное касание стола
# губками. z 260 по модели недостижима (верх ≈ 255 при r 185).
LINES = [
    (250, [160, 175, 190]),
    (225, [255, 200, 150, 95]),
    (200, [90, 150, 215, 275]),
    (175, [285, 220, 155, 90]),
    (150, [110, 170, 230, 290]),
    (125, [290, 235, 175, 120]),
    (100, [110, 170, 225, 285]),
    (75, [275, 225, 175, 125]),
    (50, [185, 220, 255]),
    (25, [230, 215]),
    (10, [215]),
]

# Расхождение с целью больше этого — переспросить: r и z могли перепутать.
PLAUSIBLE_MM = 30

# Шаг проверки пути по области, мкс.
PATH_STEP_US = 5


def route(inside, cur: tuple[float, float],
          goal: tuple[float, float]) -> list[tuple[str, float]]:
    """Как доехать из cur в goal (lift, reach) по одной оси за раз.

    Напрямую — если путь одной осью, потом другой, не выходит из области.
    Иначе через TRAVEL_LIFT: он внутри области при любом reach.
    """
    def clear(lift0, reach0, lift1, reach1):
        n = max(1, math.ceil(max(abs(lift1 - lift0), abs(reach1 - reach0)) / PATH_STEP_US))
        return all(inside(lift0 + (lift1 - lift0) * i / n, reach0 + (reach1 - reach0) * i / n)
                   for i in range(n + 1))

    (lift0, reach0), (lift1, reach1) = cur, goal
    if clear(lift0, reach0, lift1, reach0) and clear(lift1, reach0, lift1, reach1):
        return [("lift", lift1), ("reach", reach1)]
    if clear(lift0, reach0, lift0, reach1) and clear(lift0, reach1, lift1, reach1):
        return [("reach", reach1), ("lift", lift1)]
    return [("lift", TRAVEL_LIFT), ("reach", reach1), ("lift", lift1)]


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--plan", action="store_true", help="только план и пути, Maestro не трогать")
    args = ap.parse_args()

    cfg = config_loader.load("arm_sg90")
    kin = Kinematics.from_config(cfg)
    envelope = Envelope.from_config(cfg)
    margin = float(cfg["safety_margin_us"])
    box = {name: (cfg["joints"][name]["min_us"] + margin, cfg["joints"][name]["max_us"] - margin)
           for name in ("lift", "reach")}

    def inside(lift: float, reach: float) -> bool:
        return (box["lift"][0] <= lift <= box["lift"][1]
                and box["reach"][0] <= reach <= box["reach"][1]
                and envelope.violation_us(lift, reach) == 0.0)

    plan = []
    for z, rs in LINES:
        for r in rs:
            poses = [p for p in kin.inverse(r + AXIS_OFFSET_MM, z) if inside(*p)]
            if poses:
                plan.append((r, z, *poses[0]))
            else:
                print(f"  z {z} · r {r}: вне области по модели — пропущена")

    print(f"Точек в плане: {len(plan)}")
    if args.plan:
        cur = (cfg["joints"]["lift"]["home_us"], cfg["joints"]["reach"]["home_us"])
        for i, (r, z, lift, reach) in enumerate(plan):
            steps = route(inside, cur, (lift, reach))
            how = "напрямую" if len(steps) == 2 else f"через lift {TRAVEL_LIFT}"
            print(f"  [{i + 1:2d}] z {z:3d} · r {r:3d}  →  lift {lift:4.0f}, reach {reach:4.0f}  ({how})")
            cur = (lift, reach)
        print("Путь от первой точки — от домашней позы; при замере — от того, где стоит рука.")
        return 0

    lines = [x for x in DOC.read_text(encoding="utf-8").splitlines() if x.strip()]
    if not lines or not lines[-1].lstrip().startswith("|"):
        print(f"{DOC} должен кончаться таблицей замера — строки дописываются в её конец.")
        return 1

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

        measured: dict[int, list[tuple[float, float]]] = {}
        index = 0
        written = 0
        need_move = True
        while index < len(plan):
            tr, tz, lift, reach = plan[index]
            if need_move:
                need_move = False
                cur = (maestro.get_position_us(ch["lift"]), maestro.get_position_us(ch["reach"]))
                try:
                    for axis, target in route(inside, cur, (lift, reach)):
                        goto(maestro, ch[axis], target, axis)
                except Stopped:
                    pass

            cur_lift = maestro.get_position_us(ch["lift"])
            cur_reach = maestro.get_position_us(ch["reach"])
            arrived = abs(cur_lift - lift) < 1 and abs(cur_reach - reach) < 1
            head = f"[{index + 1}/{len(plan)}] z {tz} · r {tr}"
            if arrived:
                prompt = f"{head}  →  lift {cur_lift:.0f}, reach {cur_reach:.0f}\n> "
            else:
                prompt = (f"{head}: не доехала (lift {cur_lift:.0f}, reach {cur_reach:.0f} "
                          f"вместо {lift:.0f}, {reach:.0f}) — Enter: ехать снова, "
                          f"r z: записать как есть, s, q\n> ")
            try:
                line = input(prompt).strip()
            except (KeyboardInterrupt, EOFError):
                print()
                break

            if line == "q":
                break
            if line == "s":
                index += 1
                need_move = True
                continue

            m = re.fullmatch(r"(\d+(?:[.,]\d+)?)\s+(\d+(?:[.,]\d+)?)\s*(.*)", line)
            if line in ("", "ок", "ok"):
                if not arrived:
                    need_move = True
                    continue
                r, z, note = float(tr), float(tz), "ок ±5"
            elif m:
                r, z = float(m.group(1).replace(",", ".")), float(m.group(2).replace(",", "."))
                note = m.group(3)
                miss = math.hypot(r - tr, z - tz)
                if miss > PLAUSIBLE_MM:
                    try:
                        answer = input(f"  факт {r:g} {z:g} при цели {tr} {tz} — расхождение "
                                       f"{miss:.0f} мм. r и z не перепутаны? Записать? (д/н) ")
                    except (KeyboardInterrupt, EOFError):
                        answer = ""
                    if answer.strip().lower() not in ("д", "да", "y"):
                        print("  не записано")
                        continue
            elif line.startswith("нет"):
                r = z = None
                note = line[3:].strip() or "нет"
            else:
                print("  не понял. Enter — совпало, r z — фактические, нет — прочерк, s — пропуск, q — выход")
                continue

            note = f"цель {tr} {tz}" + (f"; {note}" if note else "")
            if not arrived:
                note += "; цель не достигнута"
            if r is None:
                append_row(cur_reach, "обр", cur_lift, "-", "-", note)
                print(f"  записано: прочерк, {note}")
            else:
                append_row(cur_reach, "обр", cur_lift, f"{r:g}", f"{z:g}", note)
                measured.setdefault(tz, []).append((r - tr, z))
                print(f"  записано: цель {tr} {tz}, факт {r:g} {z:g} "
                      f"(Δr {r - tr:+g}, Δz {z - tz:+g})")
            written += 1
            index += 1
            need_move = True

        if measured:
            print("\nГоризонтальность по линиям (фактический z):")
            for tz, rows in measured.items():
                zs = [z for _, z in rows]
                print(f"  z {tz:3d}: {min(zs):g}…{max(zs):g}, разброс {max(zs) - min(zs):g} мм, "
                      f"среднее Δz {sum(zs) / len(zs) - tz:+.0f}, точек {len(zs)}")
        print(f"Записано точек: {written} из {len(plan)} — в конец {DOC.name}.")
        print("Рука оставлена на месте.")
        return 0
    except MaestroError as exc:
        print(f"Ошибка связи с Maestro: {exc}")
        return 1
    finally:
        maestro.close()


if __name__ == "__main__":
    raise SystemExit(main())
