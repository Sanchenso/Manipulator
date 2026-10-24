#include "maestro.h"

#include <stdio.h>
#include <math.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "maestro";

#define UART_PORT       UART_NUM_2
#define UART_BUF_SIZE   256
#define REPLY_TIMEOUT_MS 100

// Compact protocol
#define CMD_SET_TARGET   0x84
#define CMD_SET_SPEED    0x87
#define CMD_SET_ACCEL    0x89
#define CMD_GET_POSITION 0x90
#define CMD_GET_ERRORS   0xA1

// Потолок двухбайтового значения в протоколе: 7 значащих бит на байт.
#define MAX_TWO_BYTE_VALUE 0x3FFF

static bool s_ready = false;

// Порт один, а говорящих с ним теперь двое: задача управления шлёт
// Set Target 50 раз в секунду, главный цикл раз в секунду читает ошибки
// и позиции. Транзакция «команда + ответ» обязана быть неделимой, иначе
// чужой ответ приедет не тому, кто спрашивал.
static SemaphoreHandle_t s_lock;

// Сколько ждать своей очереди к порту. Запас относительно самой долгой
// транзакции (4 байта туда, 2 обратно, плюс REPLY_TIMEOUT_MS).
#define PORT_WAIT_MS 500

esp_err_t maestro_init(int tx_gpio, int rx_gpio, int baudrate)
{
    const uart_config_t cfg = {
        .baud_rate = baudrate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(UART_PORT, UART_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_param_config(UART_PORT, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_set_pin(UART_PORT, tx_gpio, rx_gpio,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin: %s", esp_err_to_name(err));
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "мьютекс порта не создался");
        return ESP_ERR_NO_MEM;
    }

    s_ready = true;
    ESP_LOGI(TAG, "UART2 поднят: TX=GPIO%d, RX=GPIO%d, %d бод",
             tx_gpio, rx_gpio, baudrate);
    return ESP_OK;
}

// Отправить команду и дождаться ровно expect байт ответа.
// Перед отправкой чистим приёмник: в нём может лежать мусор, надутый
// плавающим входом 74AHCT125 в момент загрузки ESP32.
//
// Звать только через request(): порт общий, транзакция должна быть неделимой.
static esp_err_t request_locked(const uint8_t *cmd, size_t cmd_len,
                                uint8_t *reply, size_t expect)
{
    uart_flush_input(UART_PORT);

    const int written = uart_write_bytes(UART_PORT, cmd, cmd_len);
    if (written != (int)cmd_len) {
        ESP_LOGE(TAG, "отправлено %d из %u байт", written, (unsigned)cmd_len);
        return ESP_FAIL;
    }

    if (expect == 0) {
        return ESP_OK;
    }

    const int got = uart_read_bytes(UART_PORT, reply, expect,
                                    pdMS_TO_TICKS(REPLY_TIMEOUT_MS));
    if (got != (int)expect) {
        ESP_LOGW(TAG, "ответа нет: ждали %u байт, пришло %d",
                 (unsigned)expect, got);
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

static esp_err_t request(const uint8_t *cmd, size_t cmd_len,
                         uint8_t *reply, size_t expect)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(PORT_WAIT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "порт занят дольше %d мс", PORT_WAIT_MS);
        return ESP_ERR_TIMEOUT;
    }

    const esp_err_t err = request_locked(cmd, cmd_len, reply, expect);

    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t maestro_get_errors(uint16_t *flags)
{
    const uint8_t cmd = CMD_GET_ERRORS;
    uint8_t reply[2];

    const esp_err_t err = request(&cmd, 1, reply, sizeof(reply));
    if (err != ESP_OK) {
        return err;
    }
    // Двухбайтовые ответы: младший байт первым, по 7 значащих бит в байте.
    *flags = (uint16_t)(reply[0] | ((uint16_t)reply[1] << 7));
    return ESP_OK;
}

esp_err_t maestro_get_position_us(uint8_t channel, uint16_t *us)
{
    const uint8_t cmd[2] = {CMD_GET_POSITION, channel};
    uint8_t reply[2];

    const esp_err_t err = request(cmd, sizeof(cmd), reply, sizeof(reply));
    if (err != ESP_OK) {
        return err;
    }
    // Позиция приходит целым двухбайтовым числом (не 7-битными порциями)
    // в четвертях микросекунды. Здесь и только здесь делим на 4.
    const uint16_t quarters = (uint16_t)(reply[0] | ((uint16_t)reply[1] << 8));
    *us = (uint16_t)(quarters / 4);
    return ESP_OK;
}

const char *maestro_errors_to_string(uint16_t flags, char *buf, size_t buf_size)
{
    static const struct {
        uint16_t bit;
        const char *name;
    } names[] = {
        {MAESTRO_ERR_SERIAL_SIGNAL,     "signal"},
        {MAESTRO_ERR_SERIAL_OVERRUN,    "overrun"},
        {MAESTRO_ERR_RX_BUFFER_FULL,    "rx-full"},
        {MAESTRO_ERR_SERIAL_CRC,        "crc"},
        {MAESTRO_ERR_SERIAL_PROTOCOL,   "protocol"},
        {MAESTRO_ERR_SERIAL_TIMEOUT,    "timeout"},
        {MAESTRO_ERR_SCRIPT_STACK,      "script-stack"},
        {MAESTRO_ERR_SCRIPT_CALL_STACK, "script-callstack"},
        {MAESTRO_ERR_SCRIPT_PC,         "script-pc"},
    };

    if (flags == 0) {
        snprintf(buf, buf_size, "нет");
        return buf;
    }

    size_t pos = 0;
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if ((flags & names[i].bit) == 0) {
            continue;
        }
        const int n = snprintf(buf + pos, buf_size - pos, "%s%s",
                               pos ? ", " : "", names[i].name);
        if (n < 0 || (size_t)n >= buf_size - pos) {
            break;
        }
        pos += (size_t)n;
    }
    return buf;
}

// Двухбайтовый аргумент уходит семибитными половинками, младшая вперёд.
// Старший бит каждого байта обязан быть нулём, иначе Maestro примет его
// за начало новой команды.
static esp_err_t send_two_byte(uint8_t opcode, uint8_t channel, uint16_t value)
{
    if (value > MAX_TWO_BYTE_VALUE) {
        ESP_LOGE(TAG, "значение %u не влезает в 14 бит", value);
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t cmd[4] = {
        opcode,
        channel,
        (uint8_t)(value & 0x7F),
        (uint8_t)((value >> 7) & 0x7F),
    };
    return request(cmd, sizeof(cmd), NULL, 0);
}

esp_err_t maestro_set_speed(uint8_t channel, uint16_t units)
{
    return send_two_byte(CMD_SET_SPEED, channel, units);
}

esp_err_t maestro_set_acceleration(uint8_t channel, uint16_t units)
{
    return send_two_byte(CMD_SET_ACCEL, channel, units);
}

esp_err_t maestro_set_target_us_f(uint8_t channel, float us)
{
    // Тоже единственное место перевода в четверти: наружу они не выходят.
    if (!(us >= 0.0f)) {
        return ESP_ERR_INVALID_ARG;   // отрицательное и NaN
    }
    const float quarters = roundf(us * 4.0f);
    if (quarters > (float)MAX_TWO_BYTE_VALUE) {
        ESP_LOGE(TAG, "позиция %.2f мкс не влезает в протокол", (double)us);
        return ESP_ERR_INVALID_ARG;
    }
    return send_two_byte(CMD_SET_TARGET, channel, (uint16_t)quarters);
}

esp_err_t maestro_set_target_us(uint8_t channel, uint16_t us)
{
    // Единственное место в проекте, где микросекунды превращаются
    // в четверти микросекунды. Наружу четверти не выходят.
    const uint32_t quarters = (uint32_t)us * 4u;
    if (quarters > MAX_TWO_BYTE_VALUE) {
        ESP_LOGE(TAG, "позиция %u мкс не влезает в протокол", us);
        return ESP_ERR_INVALID_ARG;
    }
    return send_two_byte(CMD_SET_TARGET, channel, (uint16_t)quarters);
}
