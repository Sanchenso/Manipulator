"""Драйвер Pololu Micro Maestro поверх последовательного порта.

Работаем по Compact protocol, а не через Pololu USB SDK: те же самые байты
уйдут на Raspberry Pi через UART без единой правки логики.

ГРАНИЦА ЕДИНИЦ ИЗМЕРЕНИЯ ПРОХОДИТ ЗДЕСЬ. Наружу этот модуль принимает и отдаёт
микросекунды — те же числа, что показывает Maestro Control Center. Четверти
микросекунды, которых требует протокол, не покидают этот файл.
"""

from __future__ import annotations

import serial

# Команды Compact protocol.
_SET_TARGET = 0x84
_SET_SPEED = 0x87
_SET_ACCELERATION = 0x89
_GET_POSITION = 0x90
_GET_ERRORS = 0xA1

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


def describe_errors(code: int) -> str:
    if code == 0:
        return "ошибок нет"
    names = [name for bit, name in ERROR_FLAGS.items() if code & (1 << bit)]
    return f"0x{code:04X}: {', '.join(names)}"


class MaestroError(RuntimeError):
    pass


class Maestro:
    """Соединение с контроллером. Используется как контекстный менеджер."""

    def __init__(self, port: str, baudrate: int = 9600, timeout_s: float = 0.5) -> None:
        self.port_name = port
        self._baudrate = baudrate
        self._timeout_s = timeout_s
        self._port: serial.Serial | None = None

    def __enter__(self) -> "Maestro":
        self.open()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def open(self) -> None:
        try:
            self._port = serial.Serial(
                self.port_name, self._baudrate, timeout=self._timeout_s
            )
        except serial.SerialException as exc:
            raise MaestroError(
                f"Не удалось открыть {self.port_name}: {exc}\n"
                f"Проверить, что Maestro подключён и порт не занят другой программой."
            ) from exc

    def close(self) -> None:
        if self._port is not None:
            self._port.close()
            self._port = None

    @property
    def _serial(self) -> serial.Serial:
        if self._port is None:
            raise MaestroError("Порт не открыт")
        return self._port

    def _write(self, data: bytes) -> None:
        self._serial.write(data)

    def _read(self, count: int, what: str) -> bytes:
        raw = self._serial.read(count)
        if len(raw) != count:
            raise MaestroError(f"{what}: контроллер не ответил (таймаут)")
        return raw

    @staticmethod
    def _seven_bit_pair(value: int) -> bytes:
        """Двухбайтовое значение протокола: 7 бит на байт, младший вперёд.

        Старший бит каждого байта обязан быть нулём, иначе контроллер примет
        его за начало новой команды.
        """
        return bytes([value & 0x7F, (value >> 7) & 0x7F])

    def set_target_us(self, channel: int, microseconds: float) -> None:
        """Задать позицию канала."""
        quarter_us = round(microseconds * 4)
        self._write(bytes([_SET_TARGET, channel]) + self._seven_bit_pair(quarter_us))

    def get_position_us(self, channel: int) -> float:
        """Текущая позиция канала. 0 означает, что канал ни разу не командовали."""
        self._serial.reset_input_buffer()
        self._write(bytes([_GET_POSITION, channel]))
        raw = self._read(2, f"запрос позиции канала {channel}")
        return (raw[0] | (raw[1] << 8)) / 4

    def set_speed(self, channel: int, value: int) -> None:
        """Ограничение скорости канала в (0.25 мкс)/(10 мс). 0 = без ограничения."""
        self._write(bytes([_SET_SPEED, channel]) + self._seven_bit_pair(value))

    def set_acceleration(self, channel: int, value: int) -> None:
        """Ограничение ускорения канала, 0..255. 0 = без ограничения."""
        self._write(bytes([_SET_ACCELERATION, channel]) + self._seven_bit_pair(value))

    def get_errors(self) -> int:
        """Регистр ошибок. Внимание: чтение сбрасывает флаги."""
        self._serial.reset_input_buffer()
        self._write(bytes([_GET_ERRORS]))
        raw = self._read(2, "запрос ошибок")
        return raw[0] | (raw[1] << 8)

    def disable(self, channel: int) -> None:
        """Отключить выход канала.

        ВНИМАНИЕ: сервопривод перестанет держать момент, и рука упадёт под
        собственным весом. Вызывать только осознанно.
        """
        self._write(bytes([_SET_TARGET, channel]) + self._seven_bit_pair(0))
