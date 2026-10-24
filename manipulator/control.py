"""Главный цикл: геймпад -> приёмник команд.

Приёмников два, и они принципиально разные.

**USB (`arm.py`).** Предыдущий этап: ПК сам держит velocity-модель,
интегрирует целевые позиции и шлёт их в Maestro через свой же драйвер.
Maestro при этом висит на USB компьютера в режиме `USB Dual Port`.

**Wi-Fi (`link.py`).** Текущий этап: Maestro висит на ESP32, а ПК —
только пульт. Отсюда уходят сырые доли скорости, всё остальное —
интегрирование, пределы суставов, ограничение скорости и остановка
по молчанию — живёт в прошивке. Интегрировать ещё и здесь было бы
ошибкой: пределы считались бы дважды и разъехались при первой правке.

Старый путь не убран намеренно: он проверен на живом железе и служит
эталоном, когда сетевой начнёт врать.
"""

from __future__ import annotations

import argparse
import sys
import time

from . import config as config_loader
from .arm import LOOP_HZ, Arm
from .gamepad import Gamepad, GamepadUnavailable
from .link import Link
from .maestro import Maestro, MaestroError, describe_errors

RECONNECT_INTERVAL_S = 1.0
STATUS_INTERVAL_S = 0.1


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
        return run_usb(args, pad)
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
    if args.home or args.dry_run:
        print("Ключи --home и --dry-run в сетевом режиме не работают, пропущены.")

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


# -- USB: velocity-модель на ПК, этап 2 --------------------------------


def run_usb(args: argparse.Namespace, pad: Gamepad) -> int:
    arm_cfg = config_loader.load(args.arm)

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
            return 1
        print(f"Maestro: {maestro.port_name}, {describe_errors(maestro.get_errors())}")

    arm = Arm.from_config(maestro, arm_cfg, dry_run=args.dry_run)
    sink = LocalSink(arm)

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
        loop(sink, pad, 1 / LOOP_HZ)
    except KeyboardInterrupt:
        print("\nОстановлено с клавиатуры.")
    except MaestroError as exc:
        print(f"\nОшибка связи с Maestro: {exc}")
        return 1
    finally:
        finish(arm, arm_cfg, maestro, dry_run=args.dry_run)

    return 0


class LocalSink:
    """Приёмник для USB-пути: velocity-модель крутится здесь, в arm.py.

    Кнопку разрешения этот путь НЕ требует — он старше её и проверен без неё
    на живом железе. Асимметрия осознанная и записана в docs/roadmap.md;
    сводить оба пути к одной модели разрешения имеет смысл заодно
    с аппаратной аварийной остановкой, а не раньше.
    """

    def __init__(self, arm: Arm) -> None:
        self.arm = arm

    def send(self, commands: dict[str, float], enabled: bool, dt: float) -> None:
        for name, ratio in commands.items():
            if name in self.arm.joints and ratio:
                self.arm.move(name, ratio, dt)
        self.arm.commit()

    def status_line(self) -> str:
        return self.arm.status_line()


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
            # Ни одна скорость не применяется. В сетевом режиме кадры при этом
            # перестают уходить вовсе, и прошивка останавливает руку сама.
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


def finish(arm: Arm, arm_cfg: dict, maestro: Maestro, dry_run: bool) -> None:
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


def main(argv: list[str] | None = None) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    return run(parse_args(argv))
