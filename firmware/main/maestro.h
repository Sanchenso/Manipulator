// Pololu Micro Maestro 6 по последовательному порту, Compact protocol.
//
// Порт, а не USB SDK — сознательно: те же самые байты уходят на любой
// хост с UART. Требует, чтобы Maestro была переведена в режим
// «UART, fixed baud rate» через Maestro Control Center, иначе она гоняет
// байты с ноги RX транзитом в USB и на команды не отвечает.
//
// ЕДИНИЦЫ. Протокол работает в четвертях микросекунды, наружу этот
// интерфейс отдаёт и принимает МИКРОСЕКУНДЫ — те же числа, что показывает
// Control Center. Умножение на 4 живёт внутри maestro.c и больше нигде.
#pragma once

#include <stdint.h>

#include "esp_err.h"

// Флаги ошибок Maestro. Чтение сбрасывает их в самой Maestro.
#define MAESTRO_ERR_SERIAL_SIGNAL     (1u << 0)
#define MAESTRO_ERR_SERIAL_OVERRUN    (1u << 1)
#define MAESTRO_ERR_RX_BUFFER_FULL    (1u << 2)
#define MAESTRO_ERR_SERIAL_CRC        (1u << 3)
#define MAESTRO_ERR_SERIAL_PROTOCOL   (1u << 4)
#define MAESTRO_ERR_SERIAL_TIMEOUT    (1u << 5)
#define MAESTRO_ERR_SCRIPT_STACK      (1u << 6)
#define MAESTRO_ERR_SCRIPT_CALL_STACK (1u << 7)
#define MAESTRO_ERR_SCRIPT_PC         (1u << 8)

// Поднять UART. Ни одного байта в Maestro при этом не уходит.
esp_err_t maestro_init(int tx_gpio, int rx_gpio, int baudrate);

// Прочитать и сбросить флаги ошибок (команда 0xA1).
esp_err_t maestro_get_errors(uint16_t *flags);

// Текущая ширина импульса на канале, в микросекундах (команда 0x90).
// Ноль означает, что выход канала отключён: Maestro его не удерживает,
// серва обмякла. Это нормальное состояние сразу после подачи питания.
esp_err_t maestro_get_position_us(uint8_t channel, uint16_t *us);

// Расшифровка флагов в человеческий текст, для лога.
// Пишет в buf, возвращает buf.
const char *maestro_errors_to_string(uint16_t flags, char *buf, size_t buf_size);

// --- Ограничители. Двигать не могут, только замедляют будущее движение. ---
//
// Отправленные по последовательному порту, в энергонезависимую память
// Maestro они НЕ пишутся: после каждого включения питания на каналах
// снова нули, то есть ограничений нет. Поэтому прошивка выставляет их
// при каждом старте, а постоянные значения записываются отдельно
// через Maestro Control Center.

// Потолок скорости канала, в единицах Maestro (1 = 25 мкс/с).
esp_err_t maestro_set_speed(uint8_t channel, uint16_t units);

// Потолок ускорения канала, в единицах Maestro (1 = 312.5 мкс/с²).
esp_err_t maestro_set_acceleration(uint8_t channel, uint16_t units);

// --- Движение -------------------------------------------------------------

// Задать целевую позицию канала, в микросекундах.
//
// Пределов сустава этот слой НЕ знает и не проверяет — зажимать в
// joint_safe_min_us..joint_safe_max_us обязан вызывающий. Здесь только
// перевод в четверти микросекунды и упаковка в протокол.
//
// us == 0 — особый случай: выход канала отключается, серва перестаёт
// держать момент и рука падает под своим весом. Используется осознанно
// или никогда.
esp_err_t maestro_set_target_us(uint8_t channel, uint16_t us);

// То же, но с дробными микросекундами: округляется до шага протокола,
// 0.25 мкс. Нужна плавному движению: при медленной скорости шаг цели
// меньше микросекунды, и целые мкс превращают ход в ступеньки.
// Ноль, как и выше, отключает выход.
esp_err_t maestro_set_target_us_f(uint8_t channel, float us);
