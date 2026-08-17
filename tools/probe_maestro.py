"""Диагностика связи с Pololu Micro Maestro.

Только чтение: скрипт запрашивает позиции и флаги ошибок и НИЧЕГО не двигает.
Перебирает COM-порты и находит тот, который отвечает как Maestro.

    .\\.venv\\Scripts\\python.exe tools\\probe_maestro.py
"""

import sys

import serial
from serial.tools import list_ports

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

CHANNELS = range(6)

# Флаги регистра ошибок Maestro, бит -> расшифровка.
ERROR_FLAGS = {
    0: "Serial Signal Error",
    1: "Serial Overrun Error",
    2: "Serial RX Buffer Full",
    3: "Serial CRC Error",
    4: "Serial Protocol Error",
    5: "Serial Timeout",
    6: "Script Stack Error",
    7: "Script Call Stack Error",
    8: "Script Program Counter Error",
}


def get_position_us(port: serial.Serial, channel: int) -> float:
    """Compact protocol: 0x90 + канал -> 2 байта, младший вперёд.

    Ответ приходит в четвертях микросекунды, наружу отдаём микросекунды.
    """
    port.reset_input_buffer()
    port.write(bytes([0x90, channel]))
    raw = port.read(2)
    if len(raw) != 2:
        raise TimeoutError(f"канал {channel}: ответ не пришёл")
    quarter_us = raw[0] | (raw[1] << 8)
    return quarter_us / 4


def get_errors(port: serial.Serial) -> int:
    """0xA1 -> 2 байта. Внимание: чтение сбрасывает флаги ошибок."""
    port.reset_input_buffer()
    port.write(bytes([0xA1]))
    raw = port.read(2)
    if len(raw) != 2:
        raise TimeoutError("запрос ошибок: ответ не пришёл")
    return raw[0] | (raw[1] << 8)


def describe_errors(code: int) -> str:
    if code == 0:
        return "0x0000 (ошибок нет)"
    names = [name for bit, name in ERROR_FLAGS.items() if code & (1 << bit)]
    return f"0x{code:04X} ({', '.join(names)})"


def probe(port_name: str) -> bool:
    try:
        with serial.Serial(port_name, 9600, timeout=0.7) as port:
            positions = {ch: get_position_us(port, ch) for ch in CHANNELS}
            errors = get_errors(port)
    except (serial.SerialException, TimeoutError, OSError) as exc:
        print(f"  {port_name}: не отвечает -- {exc}")
        return False

    print(f"  {port_name}: ОТВЕЧАЕТ, это командный порт Maestro")
    print(f"    Ошибки: {describe_errors(errors)}")
    print("    Позиции каналов (микросекунды):")
    for channel, value in positions.items():
        # Позиция 0 означает, что канал ни разу не получал команду
        # либо его выход отключён.
        note = "  <- канал не активен" if value == 0 else ""
        print(f"      {channel}: {value:8.2f}{note}")
    return True


def main() -> int:
    ports = sorted(p.device for p in list_ports.comports())
    if not ports:
        print("COM-портов в системе нет.")
        return 1

    print("Найденные порты:")
    for info in sorted(list_ports.comports(), key=lambda p: p.device):
        print(f"  {info.device}: {info.description}")
    print()

    print("Опрос (только чтение, ничего не двигается):")
    found = [name for name in ports if probe(name)]
    print()

    if not found:
        print("Maestro не ответил ни на одном порту.")
        print("Проверить: подключён ли USB, не занят ли порт Maestro Control Center.")
        return 1

    print(f"Командный порт: {', '.join(found)}")
    print("Записать его в config/arm_sg90.yaml -> controller.port")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
