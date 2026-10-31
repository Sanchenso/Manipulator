// Режимы управления: mod1 — взрослый (профиль 31.10.2026), mod2 — ребёнок,
// mod3 — малыш (5 лет).
//
// ЭТО ДУБЛЬ config/modes.yaml (стенд, manipulator/modes.py). Правишь
// одно — правь второе. Числа mod2/mod3 подбираются на стенде
// (`--mode mod2 --tune`) и переносятся сюда.
//
// Режим — перекрытия поверх профиля, как в YAML: ноль в поле значит
// «как в mod1», и mod1 не перекрывает ничего. Сам профиль mod1 живёт там же,
// где жил: скорости — joints.c, скорость точки — KIN_TOOL_SPEED_MM_S
// (kin.h), рампа — ARM_RATIO_RAMP_S (arm.h), кривая и порог стика —
// STICK_* и BASE_MIN_RATIO (ble_link.c). Поэтому перекрыть значение нулём
// нельзя: нулевая рампа или нулевой порог в режиме недоступны.
//
// Скорости и рампу применяет arm.c (arm_set_mode), кривую, порог и
// раскладку — ble_link.c. Смена только в покое: стики и курки отпущены,
// рука встала. Крестовина ↑/↓ — следующий и предыдущий по кругу,
// больше она ничего не делает.
//
// Только BLE-путь: в Wi-Fi-кадре крестовины нет, и Wi-Fi-сборка всегда
// едет в mod1. Последний режим помнится в NVS и переживает выключение.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define MODE_MAX_SPEEDS 4

typedef struct {
    const char *joint;     // имя сустава из JOINTS; NULL — конец списка
    uint16_t us_per_s;
} mode_speed_t;

typedef struct {
    const char *name;       // ключ в modes.yaml: mod1, mod2, mod3
    const char *title;      // латиницей, для экрана: HD44780 кириллицу не знает
    mode_speed_t speeds[MODE_MAX_SPEEDS];   // speeds в YAML
    float tool_speed_mm_s;  // tool_speed_mm_s
    float ratio_ramp_s;     // ratio_ramp_s
    float expo;             // expo
    float min_ratio;        // min_ratio
    float base_min_ratio;   // axes.base.min_ratio
    bool base_left_stick;   // axes.base.axis: 0 — база на левом стике X
    bool one_axis;          // one_axis: едет одна ось, куда стик отклонён сильнее
} arm_mode_t;

extern const arm_mode_t MODES[];
extern const size_t MODES_COUNT;

// Режим по умолчанию — `default` в modes.yaml: с ним BLE-сборка стартует,
// пока в NVS пусто. Wi-Fi-сборка modes_init() не зовёт и едет на константах
// профиля, то есть в mod1.
#define MODE_DEFAULT 0   // mod1

// Перекрытая скорость сустава в режиме, мкс/с. 0 — не перекрыта.
uint16_t mode_joint_speed(const arm_mode_t *mode, const char *joint);

// Текущий режим и его номер в MODES (на экране — номер + 1).
const arm_mode_t *mode_current(void);
size_t mode_current_index(void);

// Вспомнить последний режим из NVS и применить его. Звать после arm_init(),
// только в BLE-сборке. Не вышло — остаётся MODE_DEFAULT.
void modes_init(void);

// Следующий (+1) или предыдущий (-1) режим по кругу — нажатие крестовины.
// controls_at_rest — стики и курки отпущены: это знает только транспорт
// (при защёлке RB в arm.c уходят нули, хотя стик отклонён). Покой самой
// руки проверяет arm_set_mode(). ESP_ERR_INVALID_STATE — не в покое,
// режим не сменён.
esp_err_t mode_step(int direction, bool controls_at_rest);

// Последнее событие крестовины — для экрана.
typedef enum {
    MODE_EVENT_NONE,
    MODE_EVENT_CHANGED,
    MODE_EVENT_REFUSED,   // не в покое
} mode_event_t;

// Порядковый номер последнего события (растёт с каждым), его вид и время
// (esp_timer_get_time). Номер не сменился — нового ничего.
uint32_t mode_last_event(mode_event_t *kind, int64_t *when_us);
