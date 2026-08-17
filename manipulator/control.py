"""Главный цикл: геймпад -> суставы -> Maestro."""

from __future__ import annotations

import argparse
import sys
import time

from . import config as config_loader
from .arm import LOOP_HZ, Arm
from .gamepad import Gamepad, GamepadUnavailable
from .maestro import Maestro, MaestroError, describe_errors

RECONNECT_INTERVAL_S = 1.0
STATUS_INTERVAL_S = 0.1


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Управление манипулятором с геймпада")
    parser.add_argument("--arm", default="arm_sg90", help="профиль манипулятора из config/")
    parser.add_argument("--gamepad", default="gamepad_xbox", help="раскладка из config/")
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
    return parser.parse_args(argv)


def run(args: argparse.Namespace) -> int:
    arm_cfg = config_loader.load(args.arm)
    pad_cfg = config_loader.load(args.gamepad)

    # Геймпад открываем первым: если его нет, до железа дело не дойдёт.
    pad = Gamepad(pad_cfg)
    try:
        pad.open()
    except GamepadUnavailable as exc:
        print(exc)
        return 1
    print(f"Геймпад: {pad.name}")

    controller_cfg = arm_cfg["controller"]
    maestro = Maestro(
        controller_cfg["port"],
        controller_cfg.get("baudrate", 9600),
        controller_cfg.get("timeout_s", 0.5),
    )

    if args.dry_run:
        print("Режим --dry-run: Maestro не открывается, движения не будет.")
    else:
        try:
            maestro.open()
        except MaestroError as exc:
            print(exc)
            pad.close()
            return 1
        print(f"Maestro: {maestro.port_name}, {describe_errors(maestro.get_errors())}")

    arm = Arm.from_config(maestro, arm_cfg, dry_run=args.dry_run)

    try:
        arm.sync_from_hardware()

        limits = arm_cfg.get("maestro_limits", {})
        if limits.get("apply_on_start"):
            applied = arm.apply_maestro_limits(
                limits.get("headroom", 1.5), limits.get("ramp_time_s", 0.25)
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

        if args.home:
            print("Уход в домашнюю позу...")
            arm.go_home()

        print("Старт. Ctrl+C — выход.\n")
        loop(arm, pad, arm_cfg)
    except KeyboardInterrupt:
        print("\nОстановлено с клавиатуры.")
    except MaestroError as exc:
        print(f"\nОшибка связи с Maestro: {exc}")
        return 1
    finally:
        finish(arm, arm_cfg, maestro, pad, dry_run=args.dry_run)

    return 0


def loop(arm: Arm, pad: Gamepad, arm_cfg: dict) -> None:
    dt_nominal = 1 / LOOP_HZ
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
            # Ни одна скорость не применяется: манипулятор замирает там, где был.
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

        commands = pad.read()
        for name, ratio in commands.items():
            if name in arm.joints and ratio:
                arm.move(name, ratio, dt)
        arm.commit()

        if now - last_status >= STATUS_INTERVAL_S:
            last_status = now
            print(f"\r{arm.status_line()}   ", end="", flush=True)

        time.sleep(dt_nominal)


def finish(arm: Arm, arm_cfg: dict, maestro: Maestro, pad: Gamepad, dry_run: bool) -> None:
    print()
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
        pad.close()


def main(argv: list[str] | None = None) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    return run(parse_args(argv))
