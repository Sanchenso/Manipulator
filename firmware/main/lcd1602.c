#include "lcd1602.h"

#include <stdio.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"

static const char *TAG = "lcd";

#define I2C_HZ          100000
#define I2C_TIMEOUT_MS  100

// Биты в байте, который уходит в PCF8574
#define BIT_RS          0x01
#define BIT_RW          0x02
#define BIT_E           0x04
#define BIT_BACKLIGHT   0x08

// Команды HD44780
#define CMD_CLEAR       0x01
#define CMD_HOME        0x02
#define CMD_ENTRY_MODE  0x04   // +0x02 = курсор вправо, без сдвига экрана
#define CMD_DISPLAY     0x08   // +0x04 = экран включён
#define CMD_FUNCTION    0x20   // +0x08 = две строки, +0x00 = шрифт 5x8
#define CMD_SET_DDRAM   0x80

static esp_err_t write_raw(lcd1602_t *lcd, uint8_t data)
{
    const uint8_t b = data | lcd->backlight;
    const esp_err_t err = i2c_master_transmit(lcd->dev, &b, 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "передача 0x%02X не прошла: %s", b, esp_err_to_name(err));
    }
    return err;
}

// Защёлкнуть полубайт: выставить данные, дёрнуть E, снять E.
// Задержки — микросекундные, поэтому esp_rom_delay_us, а не vTaskDelay:
// у планировщика тик 1 мс, он бы растянул инициализацию на секунды.
static esp_err_t write_nibble(lcd1602_t *lcd, uint8_t nibble, uint8_t rs)
{
    const uint8_t payload = (uint8_t)(nibble & 0xF0) | rs;
    esp_err_t err = write_raw(lcd, payload | BIT_E);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(1);            // E должен продержаться не меньше 450 нс
    err = write_raw(lcd, payload);
    esp_rom_delay_us(50);           // время выполнения обычной команды
    return err;
}

static esp_err_t write_byte(lcd1602_t *lcd, uint8_t value, uint8_t rs)
{
    esp_err_t err = write_nibble(lcd, value & 0xF0, rs);
    if (err != ESP_OK) {
        return err;
    }
    return write_nibble(lcd, (uint8_t)(value << 4), rs);
}

static esp_err_t command(lcd1602_t *lcd, uint8_t cmd)
{
    return write_byte(lcd, cmd, 0);
}

esp_err_t lcd1602_init(lcd1602_t *lcd, i2c_master_bus_handle_t bus, uint8_t addr)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_HZ,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &lcd->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "не добавился на шину 0x%02X: %s", addr, esp_err_to_name(err));
        return err;
    }
    lcd->backlight = BIT_BACKLIGHT;

    // HD44780 после подачи питания просыпается до 40 мс.
    vTaskDelay(pdMS_TO_TICKS(50));

    // Переход в 4-битный режим. Контроллер может быть в любом из трёх
    // состояний (8-бит, 4-бит на первом полубайте, 4-бит), поэтому
    // 0x30 шлётся трижды — это гарантированно приводит его в 8-битный,
    // и только потом 0x20 переключает на 4 бита.
    for (int i = 0; i < 3; i++) {
        ESP_RETURN_ON_ERROR(write_nibble(lcd, 0x30, 0), TAG, "сброс в 8 бит, попытка %d", i + 1);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_RETURN_ON_ERROR(write_nibble(lcd, 0x20, 0), TAG, "переход в 4 бита");
    vTaskDelay(pdMS_TO_TICKS(5));

    ESP_RETURN_ON_ERROR(command(lcd, CMD_FUNCTION | 0x08), TAG, "function set");
    ESP_RETURN_ON_ERROR(command(lcd, CMD_DISPLAY), TAG, "display off");
    ESP_RETURN_ON_ERROR(lcd1602_clear(lcd), TAG, "clear");
    ESP_RETURN_ON_ERROR(command(lcd, CMD_ENTRY_MODE | 0x02), TAG, "entry mode");
    ESP_RETURN_ON_ERROR(command(lcd, CMD_DISPLAY | 0x04), TAG, "display on");

    ESP_LOGI(TAG, "дисплей 0x%02X поднят", addr);
    return ESP_OK;
}

esp_err_t lcd1602_clear(lcd1602_t *lcd)
{
    const esp_err_t err = command(lcd, CMD_CLEAR);
    vTaskDelay(pdMS_TO_TICKS(2));   // clear выполняется ~1.5 мс, это не 50 мкс
    return err;
}

esp_err_t lcd1602_goto(lcd1602_t *lcd, uint8_t row, uint8_t col)
{
    // Вторая строка в памяти начинается не сразу за первой, а с 0x40.
    static const uint8_t row_base[] = {0x00, 0x40};
    if (row > 1) {
        row = 1;
    }
    return command(lcd, (uint8_t)(CMD_SET_DDRAM | (row_base[row] + col)));
}

esp_err_t lcd1602_print(lcd1602_t *lcd, const char *text)
{
    for (const char *p = text; *p != '\0'; p++) {
        const esp_err_t err = write_byte(lcd, (uint8_t)*p, BIT_RS);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t lcd1602_line(lcd1602_t *lcd, uint8_t row, const char *text)
{
    const esp_err_t err = lcd1602_goto(lcd, row, 0);
    if (err != ESP_OK) {
        return err;
    }

    char padded[LCD1602_COLS + 1];
    snprintf(padded, sizeof(padded), "%-*s", LCD1602_COLS, text);
    return lcd1602_print(lcd, padded);
}

esp_err_t lcd1602_backlight(lcd1602_t *lcd, bool on)
{
    lcd->backlight = on ? BIT_BACKLIGHT : 0;
    return write_raw(lcd, 0);
}
