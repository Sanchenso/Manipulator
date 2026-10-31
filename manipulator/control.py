"""Главный цикл: геймпад -> приёмник команд.

Приёмников два, и они принципиально разные.

**USB (`arm.py`).** ПК сам держит модель движения, интегрирует цели и шлёт
их в Maestro через свой драйвер. Maestro при этом висит на USB компьютера
в режиме `USB Dual Port`: в `UART, fixed baud rate` командный порт USB
молчит (проверено 24.10.2026). С 24.10.2026 это стенд подбора профиля
движения (шаг 0 этапа 10): шаг цикла повторяет прошивку — рабочая точка,
рампа, связанная область. Крестовина ↑/↓ листает режимы (modes.py,
с 31.10.2026), а с --tune — подбирает профиль на ходу.

**Wi-Fi (`link.py`).** Maestro висит на ESP32, а ПК — только пульт. Отсюда
уходят сырые доли скорости, всё остальное — интегрирование, пределы суставов,
ограничение скорости и остановка по молчанию — живёт в прошивке.
Интегрировать ещё и здесь было бы ошибкой: пределы считались бы дважды
и разъехались при первой правке.
"""

from __future__ import annotations

import argparse
import sys
import time

from . import config as config_loader
from .arm import LOOP_HZ, MAX_DT_S, Arm
from .gamepad import Gamepad, GamepadUnavailable
from .link import Link
from .maestro import Maestro, MaestroError, describe_errors
from .modes import Modes, ModeSwitch
from .session import LoopStats, Param, SessionLog, Tuner

RECONNECT_INTERVAL_S = 1.0
STATUS_INTERVAL_S = 0.1

# Шаг подстройки скоростей крестовиной: одно нажатие — ±15 %.
SPEED_STEP = 1.15


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Управление манипулятором с геймпада")
    parser.add_argument("--arm", default="arm_sg90", help="профиль манипулятора из config/")
    parser.add_argument("--gamepad", default="gamepad_xbox", help="раскладка из config/")
    parser.add_argument(
        "--link",
        nargs="?",
        const="link_esp32",
        default=None,
        metavar="ПРОФИЛЬ",
        help="управлять по Wi-Fi через ESP32, а не Maestro по USB. "
             "Без значения берётся профиль link_esp32 из config/",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="не открывать Maestro и ничего не двигать: только показывать, "
             "какие позиции были бы отправлены",
    )
    parser.add_argument(
        "--home",
        action="store_true",
        help="перед началом медленно увести манипулятор в домашнюю позу "
             "(по умолчанию стартуем из текущего положения, ничего не двигая)",
    )
    parser.add_argument(
        "--only",
        metavar="СУСТАВЫ",
        help="двигать только эти суставы, через запятую (например base,grip); "
             "остальные стоят. Только путь по USB",
    )
    parser.add_argument(
        "--joint-mode",
        action="store_true",
        help="lift и reach — серво напрямую, а не рабочая точка "
             "(как ARM_CARTESIAN 0 в прошивке). Только путь по USB",
    )
    parser.add_argument(
        "--no-log",
        action="store_true",
        help="не писать лог сеанса в logs/. Только путь по USB",
    )
    parser.add_argument(
        "--mode",
        metavar="РЕЖИМ",
        help="режим на старте из config/modes.yaml (mod1 — взрослый, mod2 — ребёнок, "
             "mod3 — малыш); по умолчанию default оттуда. Только путь по USB",
    )
    parser.add_argument(
        "--tune",
        action="store_true",
        help="крестовина подбирает профиль (←/→ — параметр, ↑/↓ — значение), "
             "а не листает режимы; режим — с --mode. Только путь по USB",
    )
    return parser.parse_args(argv)


def run(args: argparse.Namespace) -> int:
    pad_cfg = config_loader.load(args.gamepad)

    # Геймпад открываем первым: если его нет, до железа дело не дойдёт.
    pad = Gamepad(pad_cfg)
    try:
        pad.open()
    except GamepadUnavailable as exc:
        print(exc)
        return 1
    print(f"Геймпад: {pad.name}")

    try:
        if args.link:
            return run_link(args, pad, pad_cfg)
        return run_usb(args, pad, pad_cfg)
    finally:
        pad.close()


# -- Wi-Fi: пульт, вся механика в прошивке -----------------------------


def run_link(args: argparse.Namespace, pad: Gamepad, pad_cfg: dict) -> int:
    if (pad_cfg.get("buttons") or {}).get("enable") is None:
        print(
            "Кнопка разрешения движения не назначена: в config/"
            f"{args.gamepad}.yaml нет buttons.enable.\n"
            "Без неё прошивка не получит подтверждения и не двинет руку.\n"
            "Снять номер замером: python tools\\probe_gamepad.py --buttons"
        )
        return 1

    link_cfg = config_loader.load(args.link)
    link = Link(link_cfg)
    link.open()

    print(f"Канал: UDP {link.target}, {link.rate_hz:.0f} кадров/с")
    print(
        "ВНИМАНИЕ: пределы суставов, ограничение скорости и остановка "
        "по молчанию живут в прошивке. Здесь их нет."
    )
    if args.home or args.dry_run or args.only or args.joint_mode:
        print("Ключи --home, --dry-run, --only и --joint-mode в сетевом режиме "
              "не работают, пропущены.")

    number = pad_cfg["buttons"]["enable"]
    print(f"\nДЕРЖАТЬ кнопку {number} на геймпаде, чтобы рука ехала. "
          f"Отпустил — встала.")
    print("Ctrl+C — выход.\n")

    try:
        loop(link, pad, 1.0 / link.rate_hz)
    except KeyboardInterrupt:
        print("\nОстановлено с клавиатуры.")
    finally:
        link.close()
        print("Последний кадр — нулевой, рука остановлена.")
    return 0


def loop(sink, pad: Gamepad, dt_nominal: float) -> None:
    previous = time.monotonic()
    last_status = 0.0
    last_reconnect = 0.0
    warned_disconnect = False

    while True:
        now = time.monotonic()
        dt = min(now - previous, 0.1)  # подстраховка от зависшего кадра
        previous = now

        pad.pump()

        if not pad.connected:
            # Кадры перестают уходить вовсе, и прошивка останавливает руку сама.
            if not warned_disconnect:
                print("\nСВЯЗЬ С ГЕЙМПАДОМ ПОТЕРЯНА — движение остановлено.")
                warned_disconnect = True
            if now - last_reconnect >= RECONNECT_INTERVAL_S:
                last_reconnect = now
                try:
                    pad.open()
                    print("Геймпад снова на связи.")
                    warned_disconnect = False
                except GamepadUnavailable:
                    pass
            time.sleep(dt_nominal)
            continue

        sink.send(pad.read(), pad.enabled(), dt)

        if now - last_status >= STATUS_INTERVAL_S:
            last_status = now
            print(f"\r{sink.status_line()}   ", end="", flush=True)

        time.sleep(dt_nominal)


# -- USB: модель движения на ПК, стенд шага 0 --------------------------


def run_usb(args: argparse.Namespace, pad: Gamepad, pad_cfg: dict) -> int:
    """Путь по USB.

    Кнопку разрешения этот путь НЕ требует — как и боевой BLE-путь с 29.09.2026:
    отпущенные стики означают «стой», потеря геймпада останавливает руку.
    """
    arm_cfg = config_loader.load(args.arm)
    modes_cfg = config_loader.load("modes")
    if args.mode and args.mode not in modes_cfg["modes"]:
        print(f"--mode: нет режима {args.mode}. Есть: {', '.join(modes_cfg['modes'])}")
        return 1

    controller_cfg = arm_cfg["controller"]
    maestro = Maestro(
        controller_cfg["port"],
        controller_cfg.get("baudrate", 9600),
        controller_cfg.get("timeout_s", 0.5),
    )

    errors_text = "не проверялись (--dry-run)"
    if args.dry_run:
        print("Режим --dry-run: Maestro не открывается, движения не будет.")
    else:
        try:
            maestro.open()
            errors_text = describe_errors(maestro.get_errors())
        except MaestroError as exc:
            print(exc)
            print(
                "Если порт открылся, а ответа нет — Maestro скорее всего в режиме "
                "«UART, fixed baud rate», в котором она работает с ESP32: командный "
                "порт USB в нём молчит. Для этого пути — Control Center → Serial "
                "Settings → USB Dual Port, а перед возвратом к ESP32 — обратно."
            )
            maestro.close()
            return 1
        print(f"Maestro: {maestro.port_name}, {errors_text}")

    arm = Arm.from_config(maestro, arm_cfg, dry_run=args.dry_run, cartesian=not args.joint_mode)

    only = None
    if args.only:
        only = {name.strip() for name in args.only.split(",") if name.strip()}
        unknown = only - set(arm.joints)
        if unknown:
            print(f"--only: нет таких суставов: {', '.join(sorted(unknown))}. "
                  f"Есть: {', '.join(arm.joints)}")
            maestro.close()
            return 1

    stats = LoopStats()
    tuner: Tuner | None = None
    modes: Modes | None = None
    log: SessionLog | None = None
    try:
        arm.sync_from_hardware()

        limits = arm_cfg.get("maestro_limits", {})
        if limits.get("apply_on_start"):
            applied = arm.apply_maestro_limits(
                limits.get("headroom", 1.5), limits.get("ramp_time_s", 0.0)
            )
            summary = ", ".join(
                f"{name}: speed={speed} accel={accel}"
                for name, (speed, accel) in applied.items()
            )
            print(f"Ограничения Maestro — {summary}")
        else:
            print(
                "ВНИМАНИЕ: ограничения скорости в Maestro не заданы "
                "(maestro_limits.apply_on_start = false). "
                "Скорость ограничена только этой программой."
            )

        roundtrip = "" if args.dry_run else f"{measure_roundtrip(arm):.2f}"
        if roundtrip:
            print(f"Get Position по USB: {roundtrip} мс на запрос")

        if args.home:
            print("Уход в домашнюю позу...")
            arm.go_home()

        modes = Modes(modes_cfg, arm, pad)
        modes.apply(args.mode or modes_cfg.get("default", modes.names[0]))
        switch = None if args.tune else ModeSwitch(modes)

        tuner = Tuner(profile_params(arm, pad))
        if not args.no_log:
            log = open_log(arm, pad_cfg, tuner, modes, args, only, errors_text, roundtrip)

        print_controls(arm, pad, modes, only, args.tune)
        usb_loop(arm, pad, tuner, modes, switch, log, only, stats)
    except KeyboardInterrupt:
        print("\nОстановлено с клавиатуры.")
    except MaestroError as exc:
        print(f"\nОшибка связи с Maestro: {exc}")
        return 1
    finally:
        print()
        for line in stats.lines(LOOP_HZ):
            print(line)
        if modes is not None:
            print(f"Режим на конец сеанса: {modes.current} ({modes.title()})")
        if tuner is not None and args.tune:
            print("Профиль на конец сеанса (куда переносить):")
            if modes is not None and modes.current != modes.names[0]:
                print(f"  (режим {modes.current}: значения переносить "
                      f"в config/modes.yaml, а не в места ниже)")
            for line in tuner.summary():
                print(line)
        if log is not None:
            log.close()
            print(f"Лог: {log.path}")
        finish(arm, arm_cfg, maestro, dry_run=args.dry_run)

    return 0


def measure_roundtrip(arm: Arm, count: int = 20) -> float:
    """Сколько стоит один Get Position по USB, мс: от этого зависит, сколько
    каналов можно опросить за шаг цикла."""
    channel = next(iter(arm.joints.values())).channel
    start = time.perf_counter()
    for _ in range(count):
        arm.maestro.get_position_us(channel)
    return (time.perf_counter() - start) / count * 1000


def profile_params(arm: Arm, pad: Gamepad) -> list[Param]:
    """Что крутит крестовина. Пределы — около паспортной скорости серв без
    нагрузки: выше настройка теряет смысл, а не безопасность."""

    def speed(names: list[str], lo: float, hi: float, where: str) -> Param:
        def set_speed(value: float) -> None:
            for name in names:
                arm.set_max_speed(name, value)

        return Param(
            key="/".join(n[0] for n in names) if len(names) > 1 else names[0],
            get=lambda: arm.joints[names[0]].max_speed_us_per_s,
            set=set_speed,
            lo=lo, hi=hi, step=SPEED_STEP, mul=True, fmt=".0f",
            where=where,
        )

    def set_tool(value: float) -> None:
        arm.tool_speed_mm_s = value

    def set_ramp(value: float) -> None:
        arm.ratio_ramp_s = value

    def set_expo(value: float) -> None:
        pad.expo = value

    def set_min(value: float) -> None:
        pad.min_ratio = value

    def set_base_min(value: float) -> None:
        pad.axes["base"]["min_ratio"] = value

    params = [speed(["base"], 100, 4000,
                    "max_speed_us_per_s base: joints.c и arm_sg90.yaml")]
    if arm.cartesian:
        params.append(Param(
            key="tool", get=lambda: arm.tool_speed_mm_s, set=set_tool,
            lo=20, hi=600, step=SPEED_STEP, mul=True, fmt=".0f",
            where="KIN_TOOL_SPEED_MM_S (kin.h) и kinematics.tool_speed_mm_s",
        ))
    params += [
        speed(["lift", "reach"], 100, 4000,
              "max_speed_us_per_s lift и reach: joints.c и arm_sg90.yaml"),
        speed(["grip"], 100, 5000,
              "max_speed_us_per_s grip: joints.c и arm_sg90.yaml"),
        Param(
            key="ramp", get=lambda: arm.ratio_ramp_s, set=set_ramp,
            lo=0.0, hi=0.4, step=0.01, mul=False, fmt=".2f",
            where="ARM_RATIO_RAMP_S (arm.h) и maestro_limits.ratio_ramp_s",
        ),
        Param(
            key="expo", get=lambda: pad.expo, set=set_expo,
            lo=1.0, hi=3.0, step=0.1, mul=False, fmt=".1f",
            where="expo в gamepad_xbox.yaml и STICK_EXPO в ble_link.c",
        ),
        Param(
            key="min", get=lambda: pad.min_ratio, set=set_min,
            lo=0.0, hi=0.6, step=0.05, mul=False, fmt=".2f",
            where="min_ratio в gamepad_xbox.yaml и STICK_MIN_RATIO в ble_link.c",
        ),
        Param(
            key="min b", get=lambda: float(pad.axes["base"].get("min_ratio", pad.min_ratio)),
            set=set_base_min, lo=0.0, hi=0.6, step=0.01, mul=False, fmt=".2f",
            where="axes.base.min_ratio в gamepad_xbox.yaml и BASE_MIN_RATIO в ble_link.c",
        ),
    ]
    return params


def open_log(
    arm: Arm,
    pad_cfg: dict,
    tuner: Tuner,
    modes: Modes,
    args: argparse.Namespace,
    only: set[str] | None,
    errors_text: str,
    roundtrip: str,
) -> SessionLog:
    deadzones = {name: spec.get("deadzone", 0.0) for name, spec in pad_cfg["axes"].items()}
    deadzones["grip"] = pad_cfg["grip"].get("deadzone", 0.0)
    header = {
        "путь": "USB, стенд шага 0" + (" (--dry-run)" if args.dry_run else ""),
        "режим": "рабочая точка" if arm.cartesian else "суставы",
        "только": ",".join(sorted(only)) if only else "все",
        "цикл_гц": LOOP_HZ,
        "maestro": f"{arm.maestro.port_name}, {errors_text}, потолок ×{arm.headroom}",
        "get_position_мс": roundtrip or "-",
        "режим_управления": f"{modes.current} ({modes.title()})"
                            + (", подбор профиля --tune" if args.tune else ""),
        "профиль": ", ".join(f"{p.key}={p.text()}" for p in tuner.params),
        "мёртвая_зона": ", ".join(f"{k}={v}" for k, v in deadzones.items()),
        "колонки": "cmd — доля от пульта, eff — после рампы, tgt — цель мкс, "
                   "pos — выход Maestro, мкс (ширина импульса, не вал); "
                   "wall — чей шаг урезан пределом (в режиме точки lift и reach "
                   "вместе: ящик или область lift/reach)",
    }
    columns = ["t_s", "period_ms", "work_ms"]
    for name in arm.joints:
        columns += [f"cmd_{name}", f"eff_{name}", f"tgt_{name}"]
    columns += ["r_mm", "z_mm", "wall"]
    columns += [f"pos_{name}" for name in arm.joints]
    columns += ["event"]
    return SessionLog("usb", header, columns)


def layout_text(arm: Arm, pad: Gamepad) -> str:
    """Раскладка текущего режима словами. База — на правом стике X (ось 2)
    или, в режиме «малыш», на левом (ось 0)."""
    lift = "точка вверх/вниз" if arm.cartesian else "lift"
    reach = "точка дальше/ближе" if arm.cartesian else "reach"
    if pad.axes["base"]["axis"] == 0:
        text = (f"Левый стик: ←/→ база, ↑/↓ {reach}. Правый стик ↑/↓: {lift}. "
                f"LT/RT — захват.")
    else:
        text = (f"Правый стик: ←/→ база, ↑/↓ {lift}. Левый стик ↑/↓: {reach}. "
                f"LT/RT — захват.")
    if pad.one_axis:
        text += " Едет одна ось — куда стик отклонён сильнее."
    return text


def print_controls(arm: Arm, pad: Gamepad, modes: Modes, only: set[str] | None,
                   tune: bool) -> None:
    print(f"Режим {modes.current} ({modes.title()}). {layout_text(arm, pad)}")
    if only:
        print(f"Двигаются только: {', '.join(sorted(only))}.")
    if tune:
        print("Крестовина: ←/→ — параметр, ↑/↓ — больше/меньше (±15 %).")
    else:
        names = ", ".join(f"{name} {modes.title(name)}" for name in modes.names)
        print(f"Крестовина ↑/↓ — режим: {names}. Меняется, только когда стики отпущены.")
    print("Рука едет сразу, кнопку держать не надо. Ctrl+C — выход.\n")


def usb_loop(
    arm: Arm,
    pad: Gamepad,
    tuner: Tuner,
    modes: Modes,
    switch: ModeSwitch | None,
    log: SessionLog | None,
    only: set[str] | None,
    stats: LoopStats,
) -> None:
    period = 1.0 / LOOP_HZ
    start = time.perf_counter()
    previous = start
    next_tick = start
    last_status = 0.0
    last_reconnect = 0.0
    warned_disconnect = False

    while True:
        now = time.perf_counter()
        period_s = now - previous
        previous = now
        dt = min(period_s, MAX_DT_S)
        event = ""

        pad.pump()
        if pad.connected:
            commands = pad.read()
            if only is not None:
                commands = {name: value for name, value in commands.items() if name in only}
            if switch is None:
                event = tuner.poll(pad.hat())
            else:
                at_rest = (not any(commands.values())
                           and all(j.eff == 0.0 for j in arm.joints.values()))
                event = switch.poll(pad.hat(), at_rest)
                if event.startswith("mode="):
                    print(f"\nРежим {modes.current} ({modes.title()}). {layout_text(arm, pad)}")
                    # Новая раскладка — с этого же шага, а не со следующего.
                    commands = pad.read()
                    if only is not None:
                        commands = {n: v for n, v in commands.items() if n in only}
                elif event:
                    print(f"\n{event}: отпустите стики и дождитесь остановки.")
        else:
            commands = {}
            if not warned_disconnect:
                arm.stop()
                print("\nСВЯЗЬ С ГЕЙМПАДОМ ПОТЕРЯНА — движение остановлено.")
                warned_disconnect = True
                event = "геймпад пропал"
            if now - last_reconnect >= RECONNECT_INTERVAL_S:
                last_reconnect = now
                try:
                    pad.open()
                    print("Геймпад снова на связи.")
                    warned_disconnect = False
                    event = "геймпад вернулся"
                except GamepadUnavailable:
                    pass

        arm.step(commands, dt)
        arm.commit()

        # Выход Maestro по всем суставам: запрос с ответом по USB стоит ~0.15 мс
        # (замер 24.10.2026), четыре влезают в шаг 10 мс с запасом.
        positions = [""] * len(arm.joints)
        if not arm.dry_run:
            positions = [f"{arm.maestro.get_position_us(j.channel):.2f}"
                         for j in arm.joints.values()]

        work_s = time.perf_counter() - now
        stats.add(period_s, work_s)

        if log is not None:
            row: list[object] = [f"{now - start:.4f}", f"{period_s * 1000:.2f}",
                                 f"{work_s * 1000:.2f}"]
            for joint in arm.joints.values():
                # + 0.0 превращает -0.0 (стик в мёртвой зоне с инверсией) в 0.0.
                row += [f"{joint.ratio + 0.0:.3f}", f"{joint.eff + 0.0:.3f}",
                        f"{joint.target_us:.2f}"]
            point = arm.tool_point()
            row += [f"{point[0]:.1f}", f"{point[1]:.1f}"] if point else ["", ""]
            wall = "".join(j.name[0].upper() for j in arm.joints.values() if j.blocked)
            row += [wall, *positions, event]
            log.row(row)

        if now - last_status >= STATUS_INTERVAL_S:
            last_status = now
            profile = (tuner.status_line() if switch is None
                       else " ".join(f"{p.key} {p.text()}" for p in tuner.params))
            print(f"\r[{modes.current}] {profile} | {arm.status_line()}   ", end="", flush=True)

        # Шаг по расписанию, а не «работа + сон»: иначе период плыл бы
        # вместе с временем работы.
        next_tick += period
        delay = next_tick - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            next_tick = time.perf_counter()   # отстали — догонять пачкой нельзя


def finish(arm: Arm, arm_cfg: dict, maestro: Maestro, dry_run: bool) -> None:
    mode = arm_cfg.get("on_exit", "hold")

    try:
        if mode == "home":
            print("Уход в домашнюю позу...")
            arm.go_home()
        elif mode == "release":
            print("Выходы отключены — манипулятор не держит момент.")
            arm.release()
        else:
            print("Позиция удержана.")

        if not dry_run:
            errors = maestro.get_errors()
            if errors:
                print(f"Ошибки Maestro за сеанс: {describe_errors(errors)}")
    except MaestroError as exc:
        print(f"При завершении: {exc}")
    finally:
        maestro.close()


def main(argv: list[str] | None = None) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    return run(parse_args(argv))
