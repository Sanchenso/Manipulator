#include "axp2101.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "axp2101";

#define PMU_SDA_GPIO 7
#define PMU_SCL_GPIO 6
#define AXP2101_ADDR 0x34

#define REG_LDO_ONOFF0 0x90 // бит 0 ALDO1, 1 ALDO2, 2 ALDO3, 3 ALDO4, 4 BLDO1
#define REG_ALDO1_VOL  0x92 // дальше по порядку: ALDO2 0x93, ALDO3 0x94, ALDO4 0x95
#define ALDO_VOL_MIN_MV  500
#define ALDO_VOL_STEP_MV 100
#define ALDO_VOL_MASK    0x1F // старшие три бита регистра чужие

static i2c_master_dev_handle_t s_dev;

static esp_err_t read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, 100);
}

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, 2, 100);
}

static esp_err_t set_aldo(int n, int mv) // n = 1..4
{
    const uint8_t reg = REG_ALDO1_VOL + (n - 1);
    uint8_t v;
    esp_err_t err = read_reg(reg, &v);
    if (err != ESP_OK) {
        return err;
    }
    v = (v & ~ALDO_VOL_MASK) | (((mv - ALDO_VOL_MIN_MV) / ALDO_VOL_STEP_MV) & ALDO_VOL_MASK);
    return write_reg(reg, v);
}

esp_err_t axp2101_camera_power_on(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PMU_SDA_GPIO,
        .scl_io_num = PMU_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        return err;
    }
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AXP2101_ADDR,
        .scl_speed_hz = 100000,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        return err;
    }

    // Напряжения из примера LilyGO. Сначала задать, потом включить.
    // ALDO1 — DVDD ядра сенсора (1.5 В), ALDO2 и ALDO4 — по 3.0 В (AVDD и
    // ещё одна камерная линия). Числа менять нельзя: в исходнике они
    // помечены «please do not change».
    if ((err = set_aldo(1, 1500)) != ESP_OK || (err = set_aldo(2, 3000)) != ESP_OK ||
        (err = set_aldo(4, 3000)) != ESP_OK) {
        ESP_LOGE(TAG, "PMU не отвечает по адресу 0x%02X: %s", AXP2101_ADDR,
                 esp_err_to_name(err));
        return err;
    }
    uint8_t onoff;
    if ((err = read_reg(REG_LDO_ONOFF0, &onoff)) != ESP_OK) {
        return err;
    }
    onoff |= (1 << 0) | (1 << 1) | (1 << 3); // ALDO1, ALDO2, ALDO4
    if ((err = write_reg(REG_LDO_ONOFF0, onoff)) != ESP_OK) {
        return err;
    }
    ESP_LOGI(TAG, "питание камеры включено: ALDO1 1.5 В, ALDO2 3.0 В, ALDO4 3.0 В");
    vTaskDelay(pdMS_TO_TICKS(50)); // дать рельсам подняться до подачи XCLK
    return ESP_OK;
}
