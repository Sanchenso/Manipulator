#include "battery.h"

#include <stdbool.h>

#include "board.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "battery";

// Выборок на одно измерение. Под током серв напряжение пакета скачет,
// и одиночная выборка ловила бы случайную фазу броска.
#define BATTERY_SAMPLES 32

// 12 дБ — верх шкалы около 3.1 В, линейный участок примерно до 2.45 В.
// При 12.6 В на входе делитель даёт 2.27 В — ещё на линейном участке.
#define BATTERY_ATTEN ADC_ATTEN_DB_12

// Опорное напряжение на случай, если в eFuse калибровки нет. У ESP32-D0WD-V3
// она прожжена, так что это запасной путь.
#define BATTERY_DEFAULT_VREF_MV 1100

// Грубый пересчёт без калибровки: полная шкала 12 бит ~ 3100 мВ при 12 дБ.
#define BATTERY_UNCALIBRATED_FULL_MV 3100
#define BATTERY_RAW_MAX 4095

// Ниже этого на входе делителя считаем, что делителя нет.
#define BATTERY_ABSENT_MV 5000

// Типовая кривая Li-ion в покое: напряжение на банку → процент.
// Не снята с этих банок. Ноль стоит на 3.27 В с запасом: BMS отрежет позже,
// так что «0%» значит «пора заряжать», а не «сейчас погаснет».
typedef struct {
    uint16_t cell_mv;
    uint8_t percent;
} soc_point_t;

static const soc_point_t SOC_CURVE[] = {
    {4200, 100}, {4110, 90}, {4020, 80}, {3950, 70}, {3870, 60}, {3840, 50},
    {3800, 40},  {3770, 30}, {3730, 20}, {3690, 10}, {3610, 5},  {3270, 0},
};
#define SOC_POINTS (sizeof(SOC_CURVE) / sizeof(SOC_CURVE[0]))

static adc_oneshot_unit_handle_t s_unit;
static adc_channel_t s_channel;
static adc_cali_handle_t s_cali;
static bool s_calibrated;

esp_err_t battery_init(void)
{
    // Номер канала выводится из номера ноги: сама нога живёт только
    // в board.h, и второй таблицы «GPIO → канал» здесь быть не должно.
    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(BATTERY_ADC_GPIO, &unit, &s_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d не вывод АЦП: %s", BATTERY_ADC_GPIO, esp_err_to_name(err));
        return err;
    }
    if (unit == ADC_UNIT_2) {
        // Не ошибка, но знать надо: при поднятом Wi-Fi чтение ADC2 будет
        // отказывать, и в логе раз за разом шла бы одна и та же ошибка.
        ESP_LOGW(TAG, "GPIO%d сидит на ADC2: в Wi-Fi-сборке батарея не читается",
                 BATTERY_ADC_GPIO);
    }

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_cfg, &s_unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC%d не поднялся: %s", unit + 1, esp_err_to_name(err));
        return err;
    }

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BATTERY_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_unit, s_channel, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "канал %d не настроился: %s", s_channel, esp_err_to_name(err));
        return err;
    }

    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .atten = BATTERY_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = BATTERY_DEFAULT_VREF_MV,
    };
    s_calibrated = adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali) == ESP_OK;
    if (!s_calibrated) {
        ESP_LOGW(TAG, "калибровка АЦП не поднялась, напряжение будет грубым");
    }

    ESP_LOGI(TAG, "GPIO%d (ADC%d канал %d), делитель %d / %d Ом, калибровка %s",
             BATTERY_ADC_GPIO, unit + 1, s_channel, BATTERY_DIVIDER_TOP_OHM,
             BATTERY_DIVIDER_BOTTOM_OHM, s_calibrated ? "есть" : "нет");
    return ESP_OK;
}

esp_err_t battery_read(battery_reading_t *out)
{
    if (s_unit == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int32_t sum = 0;
    for (int i = 0; i < BATTERY_SAMPLES; i++) {
        int raw = 0;
        const esp_err_t err = adc_oneshot_read(s_unit, s_channel, &raw);
        if (err != ESP_OK) {
            return err;
        }
        sum += raw;
    }
    const int raw = (int)(sum / BATTERY_SAMPLES);

    int pin_mv = 0;
    if (s_calibrated) {
        const esp_err_t err = adc_cali_raw_to_voltage(s_cali, raw, &pin_mv);
        if (err != ESP_OK) {
            return err;
        }
    } else {
        pin_mv = raw * BATTERY_UNCALIBRATED_FULL_MV / BATTERY_RAW_MAX;
    }

    out->pin_mv = (uint32_t)pin_mv;
    out->input_mv = (uint32_t)((uint64_t)pin_mv *
                               (BATTERY_DIVIDER_TOP_OHM + BATTERY_DIVIDER_BOTTOM_OHM) /
                               BATTERY_DIVIDER_BOTTOM_OHM);
    return ESP_OK;
}

bool battery_present(const battery_reading_t *r)
{
    return r->input_mv >= BATTERY_ABSENT_MV;
}

int battery_percent(const battery_reading_t *r)
{
    const uint32_t cell_mv = r->input_mv / BATTERY_CELLS;

    if (cell_mv >= SOC_CURVE[0].cell_mv) {
        return SOC_CURVE[0].percent;
    }
    for (size_t i = 1; i < SOC_POINTS; i++) {
        const soc_point_t *hi = &SOC_CURVE[i - 1];
        const soc_point_t *lo = &SOC_CURVE[i];
        if (cell_mv >= lo->cell_mv) {
            // Прямая между соседними точками кривой.
            return lo->percent + (int)((cell_mv - lo->cell_mv) * (hi->percent - lo->percent) /
                                       (hi->cell_mv - lo->cell_mv));
        }
    }
    return 0;
}
