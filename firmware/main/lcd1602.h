// LCD1602 через расширитель портов PCF8574 (типовой I2C-«ошейник»).
//
// Разводка ошейника, она же причина всех магических битов в .c:
//   P0 = RS, P1 = RW, P2 = E, P3 = подсветка, P4..P7 = D4..D7.
// Дисплей работает в 4-битном режиме: каждый байт уходит двумя полубайтами.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#define LCD1602_COLS 16
#define LCD1602_ROWS 2

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t backlight;   // маска подсветки, подмешивается в каждую посылку
} lcd1602_t;

// Поднять дисплей на уже существующей шине. Выполняет полную
// последовательность инициализации HD44780 в 4-битном режиме.
esp_err_t lcd1602_init(lcd1602_t *lcd, i2c_master_bus_handle_t bus, uint8_t addr);

esp_err_t lcd1602_clear(lcd1602_t *lcd);

// Курсор в строку row (0..1), столбец col (0..15).
esp_err_t lcd1602_goto(lcd1602_t *lcd, uint8_t row, uint8_t col);

// Печать строки с текущей позиции. Только ASCII: у HD44780 своя
// таблица знаков, кириллицы в ней нет.
esp_err_t lcd1602_print(lcd1602_t *lcd, const char *text);

// Занять строку row (0..1) целиком: текст обрезается или дополняется
// пробелами до 16 знаков. Нужно, чтобы от предыдущего кадра не оставались
// хвосты — очищать весь экран ради этого нельзя, он заметно мигает.
esp_err_t lcd1602_line(lcd1602_t *lcd, uint8_t row, const char *text);

esp_err_t lcd1602_backlight(lcd1602_t *lcd, bool on);
