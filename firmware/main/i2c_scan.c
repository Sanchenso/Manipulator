#include "i2c_scan.h"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "i2c";

// Диапазон 7-битных адресов, который имеет смысл опрашивать.
// 0x00-0x02 и 0x78-0x7F зарезервированы стандартом.
#define ADDR_FIRST 0x03
#define ADDR_LAST  0x77

#define PROBE_TIMEOUT_MS 20

void i2c_scan_check_idle(gpio_num_t sda, gpio_num_t scl)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    vTaskDelay(pdMS_TO_TICKS(10));

    const int a = gpio_get_level(sda);
    const int b = gpio_get_level(scl);
    ESP_LOGI(TAG, "уровни в покое: SDA(GPIO%d)=%d, SCL(GPIO%d)=%d%s",
             sda, a, scl, b,
             (a && b) ? "  (норма, подтяжки работают)"
                      : "  <-- ноль на линии: нет подтяжки или шина занята");

    gpio_reset_pin(sda);
    gpio_reset_pin(scl);
}

int i2c_scan_bus(i2c_master_bus_handle_t bus)
{
    int found = 0;
    int stuck = 0;

    for (uint16_t addr = ADDR_FIRST; addr <= ADDR_LAST; addr++) {
        const esp_err_t r = i2c_master_probe(bus, addr, PROBE_TIMEOUT_MS);
        if (r == ESP_OK) {
            ESP_LOGI(TAG, "ответил 0x%02X", addr);
            found++;
        } else if (r == ESP_ERR_TIMEOUT) {
            stuck++;
        }
        // ESP_ERR_NOT_FOUND — обычный NACK, по этому адресу никого нет
    }

    if (found == 0) {
        if (stuck > 0) {
            ESP_LOGW(TAG, "таймаут на всех адресах (%d) — шина не отпускается", stuck);
        } else {
            ESP_LOGW(TAG, "на шине никого. Проверить питание 5 В на модуле "
                          "и общую землю; LCD1602 ожидался на 0x27 или 0x3F");
        }
    }
    return found;
}
