"""Определение номеров осей геймпада.

Скрипт проводит по шагам: на каждом шаге нужно отклонить одну ось до упора.
Нажимать ничего не надо — шаг засчитывается сам, обе руки остаются на геймпаде.
Перед каждым шагом скрипт ждёт, пока все оси вернутся в покой: иначе остаточное
отклонение с предыдущего шага перебивает новое и ось определяется неверно.

Манипулятор при этом не задействован, Maestro не открывается.

    .\\.venv\\Scripts\\python.exe tools\\probe_gamepad.py
    .\\.venv\\Scripts\\python.exe tools\\probe_gamepad.py --buttons

С ключом --buttons опрашиваются кнопки, а не оси. Их номера так же
неочевидны, и брать их из документации нельзя: раскладка осей этого
геймпада с документацией уже разошлась.
"""

import sys
import time

import pygame

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

STEPS = [
    ("base", "ЛЕВЫЙ стик — до упора ВЛЕВО (поворот базы влево)"),
    ("reach", "ЛЕВЫЙ стик — до упора ВПЕРЁД (вылет дальше от центра)"),
    ("lift", "ПРАВЫЙ стик — до упора ВВЕРХ (поднять кран)"),
    ("grip.close", "ПРАВЫЙ курок RT — нажать до упора (закрыть захват)"),
    ("grip.open", "ЛЕВЫЙ курок LT — нажать до упора (открыть захват)"),
]

BUTTON_STEPS = [
    ("enable", "ЛЕВЫЙ бампер LB — нажать и ДЕРЖАТЬ (разрешение движения)"),
]

# Сколько длится свободный перебор кнопок после основного замера.
EXPLORE_S = 15.0

SAMPLE_HZ = 60
RELEASED = 0.20     # отклонение меньше этого считаем покоем
TRIGGERED = 0.70    # отклонение больше этого считаем осознанным движением
HOLD_S = 0.35       # сколько досматриваем после срабатывания, ища крайнее значение
STEP_TIMEOUT_S = 30.0


def pick_device() -> pygame.joystick.Joystick:
    count = pygame.joystick.get_count()
    if count == 0:
        print("Геймпад не найден. Включить его и дождаться подключения.")
        raise SystemExit(1)

    print(f"Найдено устройств: {count}")
    devices = []
    for index in range(count):
        stick = pygame.joystick.Joystick(index)
        stick.init()
        devices.append(stick)
        print(f"  [{index}] {stick.get_name()} — осей: {stick.get_numaxes()}, "
              f"кнопок: {stick.get_numbuttons()}")

    # В системе стоит ViGEm-шина, она умеет подсовывать виртуальный геймпад,
    # поэтому выбираем по имени, а не по индексу 0.
    for stick in devices:
        if "xbox" in stick.get_name().lower():
            print(f"\nВыбран: {stick.get_name()}")
            return stick

    print(f"\nXbox по имени не найден, беру первый: {devices[0].get_name()}")
    return devices[0]


def read_axes(stick: pygame.joystick.Joystick) -> list[float]:
    pygame.event.pump()
    return [stick.get_axis(i) for i in range(stick.get_numaxes())]


def measure_rest(stick: pygame.joystick.Joystick, seconds: float = 1.0) -> list[float]:
    """Значения осей в покое. У курков покой не 0, а -1."""
    deadline = time.monotonic() + seconds
    values = read_axes(stick)
    while time.monotonic() < deadline:
        values = read_axes(stick)
        time.sleep(1 / SAMPLE_HZ)
    return values


def wait_released(stick: pygame.joystick.Joystick, rest: list[float]) -> bool:
    """Ждём, пока всё вернётся в покой. Без этого шаги слипаются."""
    deadline = time.monotonic() + STEP_TIMEOUT_S
    warned = False
    while time.monotonic() < deadline:
        values = read_axes(stick)
        if all(abs(v - rest[i]) < RELEASED for i, v in enumerate(values)):
            return True
        if not warned:
            print("       (отпусти всё...)", end=" ", flush=True)
            warned = True
        time.sleep(1 / SAMPLE_HZ)
    return False


def capture(stick: pygame.joystick.Joystick, rest: list[float]) -> tuple[int, float] | None:
    """Ждём осознанного отклонения одной оси и возвращаем (ось, крайнее значение)."""
    deadline = time.monotonic() + STEP_TIMEOUT_S
    while time.monotonic() < deadline:
        values = read_axes(stick)
        deltas = [abs(v - rest[i]) for i, v in enumerate(values)]
        best = max(range(len(deltas)), key=lambda i: deltas[i])
        if deltas[best] >= TRIGGERED:
            # Досматриваем короткое окно: ось могла ещё не дойти до упора.
            extreme = values[best]
            hold_until = time.monotonic() + HOLD_S
            while time.monotonic() < hold_until:
                current = read_axes(stick)[best]
                if abs(current - rest[best]) > abs(extreme - rest[best]):
                    extreme = current
                time.sleep(1 / SAMPLE_HZ)
            return best, extreme
        time.sleep(1 / SAMPLE_HZ)
    return None


def read_buttons(stick: pygame.joystick.Joystick) -> list[int]:
    pygame.event.pump()
    return [stick.get_button(i) for i in range(stick.get_numbuttons())]


def wait_buttons_released(stick: pygame.joystick.Joystick) -> bool:
    """Ждём, пока все кнопки отпущены. Иначе зажатая с прошлого шага перебьёт."""
    deadline = time.monotonic() + STEP_TIMEOUT_S
    warned = False
    while time.monotonic() < deadline:
        if not any(read_buttons(stick)):
            return True
        if not warned:
            print("       (отпусти все кнопки...)", end=" ", flush=True)
            warned = True
        time.sleep(1 / SAMPLE_HZ)
    return False


def capture_button(stick: pygame.joystick.Joystick) -> int | None:
    """Ждём нажатия и возвращаем номер кнопки.

    Досматриваем короткое окно после первого срабатывания: бампер и курок
    легко задеть вместе, и лучше сказать об этом вслух, чем записать в конфиг
    кнопку, которую не нажимали.
    """
    deadline = time.monotonic() + STEP_TIMEOUT_S
    while time.monotonic() < deadline:
        if any(read_buttons(stick)):
            hold_until = time.monotonic() + HOLD_S
            seen: set[int] = set()
            while time.monotonic() < hold_until:
                seen.update(i for i, v in enumerate(read_buttons(stick)) if v)
                time.sleep(1 / SAMPLE_HZ)
            if len(seen) > 1:
                print(f"       нажато несколько: {sorted(seen)} — "
                      f"повтори, нажимая только одну")
                if not wait_buttons_released(stick):
                    return None
                continue
            if seen:
                return seen.pop()
        time.sleep(1 / SAMPLE_HZ)
    return None


def probe_buttons(stick: pygame.joystick.Joystick) -> int:
    print(f"\nКнопок у устройства: {stick.get_numbuttons()}")
    print("Нажимай и держи — шаг засчитается сам, ENTER не нужен.\n")

    results: dict[str, int] = {}
    for key, prompt in BUTTON_STEPS:
        print(f"[{key}] {prompt}")
        if not wait_buttons_released(stick):
            print("       не дождался отпускания, шаг пропущен")
            continue
        found = capture_button(stick)
        if found is None:
            print("       нажатия не было, шаг пропущен")
            continue
        print(f"       -> кнопка {found}")
        results[key] = found

    print("\n" + "=" * 60)
    print("Фрагмент для config/gamepad_xbox.yaml:")
    print("=" * 60)
    if results:
        print("buttons:")
        for key, number in results.items():
            print(f"  {key}: {number}")
    else:
        print("# НЕ ОПРЕДЕЛЕНО")
    print("=" * 60)

    # Свободный перебор: заодно видно, что вообще есть на этом геймпаде.
    # Пригодится, когда будем назначать возврат домой и аварийную остановку.
    print(f"\nСвободный перебор {EXPLORE_S:.0f} с — жми что хочешь, "
          f"буду печатать номера.")
    if wait_buttons_released(stick):
        deadline = time.monotonic() + EXPLORE_S
        last: set[int] = set()
        while time.monotonic() < deadline:
            now = {i for i, v in enumerate(read_buttons(stick)) if v}
            for number in sorted(now - last):
                print(f"  кнопка {number}")
            last = now
            time.sleep(1 / SAMPLE_HZ)
    print("Готово.")

    pygame.quit()
    return 0


def main() -> int:
    pygame.init()
    pygame.joystick.init()

    stick = pick_device()

    if "--buttons" in sys.argv:
        return probe_buttons(stick)

    print("\nНе трогай геймпад — снимаю значения в покое...")
    rest = measure_rest(stick)
    print("Покой: " + ", ".join(f"ось{i}={v:+.2f}" for i, v in enumerate(rest)))

    print("\nНа каждом шаге просто отклони до упора и держи — шаг засчитается сам.")
    print("Нажимать ENTER не нужно.\n")

    results: dict[str, tuple[int, float]] = {}

    for key, prompt in STEPS:
        print(f"[{key}] {prompt}")
        if not wait_released(stick, rest):
            print("       не дождался покоя, шаг пропущен")
            continue
        found = capture(stick, rest)
        if found is None:
            print("       движения не было, шаг пропущен")
            continue
        axis, extreme = found
        print(f"       -> ось {axis}: покой {rest[axis]:+.2f} -> {extreme:+.2f}")
        results[key] = (axis, extreme)

    print("\n" + "=" * 60)
    print("Фрагмент для config/gamepad_xbox.yaml:")
    print("=" * 60)

    for key in ("base", "reach", "lift"):
        if key not in results:
            print(f"# {key}: НЕ ОПРЕДЕЛЕНО")
            continue
        axis, extreme = results[key]
        # Просили отклонить в сторону max_us. Если ось ушла в минус — нужна инверсия.
        print(f"  {key}:\n    axis: {axis}\n    invert: {str(extreme < 0).lower()}")

    for key, name in (("grip.close", "close"), ("grip.open", "open")):
        if key not in results:
            print(f"# {key}: НЕ ОПРЕДЕЛЕНО")
            continue
        axis, _ = results[key]
        print(f"  {name}:\n    axis: {axis}\n    rest: {rest[axis]:+.1f}")

    print("=" * 60)

    used = [axis for axis, _ in results.values()]
    if len(set(used)) != len(used):
        print("\nВНИМАНИЕ: одна ось определилась для нескольких действий — замер сбоил.")
        print("Повторить, полностью отпуская геймпад между шагами.")

    free = sorted(set(range(stick.get_numaxes())) - set(used))
    if free:
        print(f"\nНезадействованные оси: {', '.join(str(a) for a in free)}")

    pygame.quit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
