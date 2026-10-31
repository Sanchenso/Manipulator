#include "modes.h"

#include <string.h>

#include "arm.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "modes";

// Где помнится последний режим. Хранится имя, а не номер: строки таблицы
// могут переехать, а «mod2» останется mod2.
#define MODES_NVS_NAMESPACE "arm"
#define MODES_NVS_KEY       "mode"

// Числа — config/modes.yaml (31.10.2026, стартовые для mod2/mod3).
// Нижний порог держит минимум около 250 мкс/с на серву: медленнее DS3218
// идёт прыжками (docs/stand.md). Поэтому меньше максимум — выше порог.
const arm_mode_t MODES[] = {
    {
        .name = "mod1",
        .title = "adult",
    },
    {
        .name = "mod2",
        .title = "child",
        .speeds = {{"base", 900}, {"lift", 960}, {"reach", 960}, {"grip", 1000}},
        .tool_speed_mm_s = 120.0f,
        .ratio_ramp_s = 0.15f,     // выбег ≈ 120 × 0.15 / 2 = 9 мм
        .expo = 1.5f,
        .min_ratio = 0.45f,        // 0.45 × 120 ≈ 54 мм/с
        .base_min_ratio = 0.28f,   // 0.28 × 900 ≈ 250 мкс/с
    },
    {
        .name = "mod3",
        .title = "kid",
        .speeds = {{"base", 750}, {"lift", 800}, {"reach", 800}, {"grip", 800}},
        .tool_speed_mm_s = 100.0f,
        .ratio_ramp_s = 0.2f,
        .expo = 1.5f,
        .min_ratio = 0.55f,        // 55 мм/с: по сути ровная спокойная скорость
        .base_min_ratio = 0.34f,   // 0.34 × 750 ≈ 255 мкс/с
        // Левый стик — «по столу»: вперёд-назад — вылет, влево-вправо — база.
        // Правый стик вверх-вниз — высота.
        .base_left_stick = true,
        .one_axis = true,          // без неожиданных диагоналей
    },
};

const size_t MODES_COUNT = sizeof(MODES) / sizeof(MODES[0]);

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static size_t s_current = MODE_DEFAULT;
static uint32_t s_event_seq;
static mode_event_t s_event_kind = MODE_EVENT_NONE;
static int64_t s_event_us;

uint16_t mode_joint_speed(const arm_mode_t *mode, const char *joint)
{
    for (size_t i = 0; i < MODE_MAX_SPEEDS && mode->speeds[i].joint != NULL; i++) {
        if (strcmp(mode->speeds[i].joint, joint) == 0) {
            return mode->speeds[i].us_per_s;
        }
    }
    return 0;
}

size_t mode_current_index(void)
{
    taskENTER_CRITICAL(&s_mux);
    const size_t index = s_current;
    taskEXIT_CRITICAL(&s_mux);
    return index;
}

const arm_mode_t *mode_current(void)
{
    return &MODES[mode_current_index()];
}

static void record(size_t index, mode_event_t kind)
{
    taskENTER_CRITICAL(&s_mux);
    s_current = index;
    s_event_kind = kind;
    s_event_us = esp_timer_get_time();
    s_event_seq++;
    taskEXIT_CRITICAL(&s_mux);
}

uint32_t mode_last_event(mode_event_t *kind, int64_t *when_us)
{
    taskENTER_CRITICAL(&s_mux);
    const uint32_t seq = s_event_seq;
    *kind = s_event_kind;
    *when_us = s_event_us;
    taskEXIT_CRITICAL(&s_mux);
    return seq;
}

static void save(const arm_mode_t *mode)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(MODES_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_str(nvs, MODES_NVS_KEY, mode->name);
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        // Режим уже применён, не запомнится только на следующее включение.
        ESP_LOGW(TAG, "%s не запомнился (%s)", mode->name, esp_err_to_name(err));
    }
}

void modes_init(void)
{
    // NVS поднимает и ble_pad.c — там привязка геймпада. Повторный
    // nvs_flash_init() безвреден: уже поднятый раздел возвращает ESP_OK.
    // Стирать раздел при ошибке здесь не надо: это решает ble_pad.c,
    // стирание уносит привязку.
    char name[16] = "";
    esp_err_t err = nvs_flash_init();
    if (err == ESP_OK) {
        size_t len = sizeof(name);
        nvs_handle_t nvs;
        err = nvs_open(MODES_NVS_NAMESPACE, NVS_READONLY, &nvs);
        if (err == ESP_OK) {
            err = nvs_get_str(nvs, MODES_NVS_KEY, name, &len);
            nvs_close(nvs);
        }
    }

    size_t index = MODE_DEFAULT;
    bool remembered = false;
    if (err == ESP_OK) {
        for (size_t i = 0; i < MODES_COUNT; i++) {
            if (strcmp(MODES[i].name, name) == 0) {
                index = i;
                remembered = true;
            }
        }
        if (!remembered) {
            ESP_LOGW(TAG, "в NVS режим «%s», такого нет", name);
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "последний режим не прочитался (%s)", esp_err_to_name(err));
    }

    // Применяем и режим по умолчанию: arm.c стартует с констант профиля,
    // и они обязаны совпасть с MODES[MODE_DEFAULT], даже если его сменят.
    err = arm_set_mode(&MODES[index]);
    if (err != ESP_OK && index != MODE_DEFAULT) {
        ESP_LOGW(TAG, "%s не применился (%s)", MODES[index].name, esp_err_to_name(err));
        index = MODE_DEFAULT;
        remembered = false;
        err = arm_set_mode(&MODES[index]);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s не применился (%s): скорости — профиль из констант",
                 MODES[index].name, esp_err_to_name(err));
    }

    taskENTER_CRITICAL(&s_mux);
    s_current = index;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "режим %s (%s)%s", MODES[index].name, MODES[index].title,
             remembered ? ", запомнен с прошлого раза" : "");
}

esp_err_t mode_step(int direction, bool controls_at_rest)
{
    const size_t current = mode_current_index();
    const size_t next = direction > 0 ? (current + 1) % MODES_COUNT
                                      : (current + MODES_COUNT - 1) % MODES_COUNT;

    const esp_err_t err = controls_at_rest ? arm_set_mode(&MODES[next])
                                           : ESP_ERR_INVALID_STATE;
    if (err == ESP_ERR_INVALID_STATE) {
        record(current, MODE_EVENT_REFUSED);
        ESP_LOGI(TAG, "режим не сменён: рука в движении — отпустить стики "
                      "и дождаться остановки");
        return err;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s не применился (%s), остаётся %s", MODES[next].name,
                 esp_err_to_name(err), MODES[current].name);
        return err;
    }

    record(next, MODE_EVENT_CHANGED);
    ESP_LOGI(TAG, "режим %s (%s)", MODES[next].name, MODES[next].title);
    save(&MODES[next]);
    return ESP_OK;
}
