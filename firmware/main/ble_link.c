#include "ble_link.h"

#include <math.h>
#include <string.h>

#include "arm.h"
#include "ble_pad.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "joints.h"
#include "modes.h"

static const char *TAG = "ble_link";

#define BLE_LINK_TASK_STACK 3072
#define BLE_LINK_TASK_PRIO  5

// Шаг выдачи скоростей. Совпадает с шагом самой задачи управления:
// чаще бессмысленно, реже — значит дискретизировать уже готовые числа
// второй раз.
#define BLE_LINK_PERIOD_MS (1000 / ARM_LOOP_HZ)

// Нижний порог скорости стиков: сразу за мёртвой зоной не ноль, а эта доля.
// Медленнее ~250 мкс/с DS3218 едет прыжками — её мёртвая зона 3 мкс
// (Control Center, 31.10.2026), — и ползание дрожит при любом гладком
// сигнале. Скачок 0 → порог сглаживает рампа arm.c, а сдвиг меньше минимума
// делается коротким тычком стика. ДУБЛЬ min_ratio из config/gamepad_xbox.yaml.
#define STICK_MIN_RATIO 0.25f

// У базы порог свой: она быстрее (1990 мкс/с), и общий 0.25 дал бы минимум
// 500 мкс/с — тычок на ~29°. 0.13 × 1990 ≈ 260 мкс/с, над порогом дрожи.
// ДУБЛЬ axes.base.min_ratio из config/gamepad_xbox.yaml.
#define BASE_MIN_RATIO 0.13f

// Кривая отклика стиков выше порога: доля = порог + (1 − порог) × ход^STICK_EXPO.
// Больше 1 — малый ход даёт скорость ближе к порогу, полный ход остаётся
// полным. ДУБЛЬ expo из config/gamepad_xbox.yaml.
#define STICK_EXPO 2.0f

// Три числа выше — профиль mod1. Режим (modes.h) может их перекрыть, как
// и раскладку базы и «одну ось за раз»: берутся из mode_current() каждый шаг.

// Порядок суставов — по ИМЕНАМ, как и в протоколе link.c: в joints.h
// строки могут переехать, а раскладка геймпада от этого меняться
// не должна.
static const char *const JOINT_BASE  = "base";
static const char *const JOINT_LIFT  = "lift";
static const char *const JOINT_REACH = "reach";
static const char *const JOINT_GRIP  = "grip";

static int s_base, s_lift, s_reach, s_grip;

static SemaphoreHandle_t s_lock;
static ble_pad_state_t s_pad;     // последнее состояние геймпада
static bool s_have_pad;

// Защёлка аварийной остановки. RB не шлёт «команду стоп» — он ПЕРЕСТАЁТ
// подтверждать разрешение и держит это состояние до перевзвода. Команды
// «стоп» в тракте по-прежнему нет и не будет.
//
// Удерживать LB для движения больше не нужно — решено 29.09.2026.
// Разрешение подтверждается, пока пульт на связи и защёлка не взведена.
//
// Перевзвод — ОТДЕЛЬНОЕ нажатие RB с удержанием BLE_LINK_REARM_MS.
// Отдельное, потому что тот, кто ударил по RB и не отпустил, иначе сам же
// снял бы свою остановку через две секунды. Через разрыв связи защёлка
// НЕ сбрасывается: аварийная остановка, которую отменяет севшая
// батарейка в пульте, — это не аварийная остановка.
static bool s_latched;

// С какого момента RB удерживается. Ноль — отпущена.
static int64_t s_rb_held_since_us;

// Была ли защёлка взведена УЖЕ, когда началось нынешнее нажатие RB.
// Только такое нажатие может перевзвести.
static bool s_rb_press_was_latched;

// Крестовина по вертикали в прошлом отчёте: +1 ↑, −1 ↓, 0 — нет.
static int s_hat_y;

static esp_err_t resolve_joints(void)
{
    s_base = arm_joint_index(JOINT_BASE);
    s_lift = arm_joint_index(JOINT_LIFT);
    s_reach = arm_joint_index(JOINT_REACH);
    s_grip = arm_joint_index(JOINT_GRIP);

    if (s_base < 0 || s_lift < 0 || s_reach < 0 || s_grip < 0) {
        ESP_LOGE(TAG, "раскладка и joints.h разошлись: base=%d lift=%d "
                      "reach=%d grip=%d", s_base, s_lift, s_reach, s_grip);
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

// Колбэк из задачи NimBLE. Только положить состояние под мьютекс:
// работать здесь долго нельзя, это задача хоста.
static void on_report(const ble_pad_state_t *state)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_pad = *state;
    s_have_pad = true;
    xSemaphoreGive(s_lock);
}

// Раскладка. Перенесена из config/gamepad_xbox.yaml ПО СМЫСЛУ, а не
// по номерам: там оси SDL на стороне ПК, здесь сырой HID, и общего
// у них нет ничего, кроме мёртвой зоны.
//
//   base  ← правый стик X, без инверсии: стик вправо → к max_us, это
//           поворот вправо (MG946R — стенд 24.10.2026, DS3218-270 —
//           стенд 31.10.2026). В mod3 — левый стик X, тот же знак
//   lift  ← правый стик Y, инверсия: стик вверх → к max_us
//   reach ← левый стик Y,  инверсия: стик вперёд → к max_us
//   grip  ← курки навстречу: LT открывает (к max_us),
//                            RT закрывает (к min_us)
//
// Знак минус — это и есть invert: true из конфига. В ble_pad.c оси
// нормированы по-SDL'овски (вправо и вниз положительные), поэтому
// правило переносится один в один.
//
// Мёртвая зона уже снята в ble_pad.c; здесь поверх неё — «одна ось»,
// кривая и нижний порог, как в Gamepad.read() стенда. Курков захвата
// они не касаются.
typedef struct {
    float base, lift, reach, grip;   // доли скорости, -1..+1
} commands_t;

static float stick_curve(float value, float min_ratio, float expo)
{
    if (value == 0.0f) {
        return 0.0f;
    }
    float shaped = powf(value > 0.0f ? value : -value, expo);
    float magnitude = min_ratio + (1.0f - min_ratio) * shaped;
    return value > 0.0f ? magnitude : -magnitude;
}

static commands_t shape(const ble_pad_state_t *pad, const arm_mode_t *mode)
{
    // Ноль в режиме — «как в mod1» (modes.h).
    const float expo = mode->expo > 0.0f ? mode->expo : STICK_EXPO;
    const float min_ratio = mode->min_ratio > 0.0f ? mode->min_ratio : STICK_MIN_RATIO;
    const float base_min = mode->base_min_ratio > 0.0f ? mode->base_min_ratio : BASE_MIN_RATIO;

    float base = mode->base_left_stick ? pad->lx : pad->rx;
    float lift = -pad->ry;
    float reach = -pad->ly;

    if (mode->one_axis) {
        // Одна ось за раз (mod3): едет та, куда стик отклонён сильнее, —
        // без неожиданных диагоналей. При равенстве — по порядку осей
        // в gamepad_xbox.yaml (base, reach, lift), как max() на стенде.
        const float b = fabsf(base);
        const float r = fabsf(reach);
        const float l = fabsf(lift);
        if (b >= r && b >= l) {
            reach = lift = 0.0f;
        } else if (r >= l) {
            base = lift = 0.0f;
        } else {
            base = reach = 0.0f;
        }
    }

    // Оба курка зажаты — суммарно ноль, захват стоит. Это разумно.
    float grip = pad->lt - pad->rt;
    if (grip > 1.0f) {
        grip = 1.0f;
    } else if (grip < -1.0f) {
        grip = -1.0f;
    }

    return (commands_t){
        .base = stick_curve(base, base_min, expo),
        .lift = stick_curve(lift, min_ratio, expo),
        .reach = stick_curve(reach, min_ratio, expo),
        .grip = grip,
    };
}

static void apply(const commands_t *cmd, bool allow)
{
    if (!allow) {
        // Разрешения нет — шлём нули, а не отклонение стиков. arm.c и сам
        // обнулит скорости без подтверждения, но отправлять реальные
        // значения в заведомо запрещённом состоянии незачем: один
        // потерянный бит не должен превращаться в движение.
        arm_set_velocity((size_t)s_base, 0.0f);
        arm_set_velocity((size_t)s_lift, 0.0f);
        arm_set_velocity((size_t)s_reach, 0.0f);
        arm_set_velocity((size_t)s_grip, 0.0f);
        return;
    }

    arm_hold_enable();

    arm_set_velocity((size_t)s_base, cmd->base);
    arm_set_velocity((size_t)s_lift, cmd->lift);
    arm_set_velocity((size_t)s_reach, cmd->reach);
    arm_set_velocity((size_t)s_grip, cmd->grip);
}

// Крестовина — классический hat (docs/ble.md, замер 16.09.2026): 0 покой,
// 1…8 по часовой от «вверх». Нужна только вертикаль: диагонали ↖↑↗ — это ↑.
static int hat_y(uint8_t hat)
{
    switch (hat) {
    case 8: case 1: case 2: return 1;
    case 4: case 5: case 6: return -1;
    default:                return 0;
    }
}

// Крестовина ↑/↓ листает режимы — и больше ничего (решение 31.10.2026: не
// усложнять). Срабатывает на нажатие, а не на удержание: съезд пальца
// ↑ → ↑↗ новым нажатием не считается. Смена — только в покое.
static void hat_poll(uint8_t hat, bool controls_at_rest)
{
    const int y = hat_y(hat);
    const int previous = s_hat_y;
    s_hat_y = y;
    if (y == 0 || y == previous) {
        return;
    }
    (void)mode_step(y, controls_at_rest);
}

// Опрос RB: короткое нажатие взводит защёлку, удержание отдельного
// нажатия — снимает. Зовётся каждый шаг задачи; состояние кнопки берётся
// из последнего отчёта, а геймпад шлёт его и на нажатие, и на отпускание.
static void rb_poll(bool pressed)
{
    const int64_t now_us = esp_timer_get_time();

    if (!pressed) {
        s_rb_held_since_us = 0;
        return;
    }

    if (s_rb_held_since_us == 0) {
        s_rb_held_since_us = now_us;
        s_rb_press_was_latched = s_latched;
        if (!s_latched) {
            s_latched = true;
            ESP_LOGW(TAG, "RB: аварийная остановка, перевзвод — "
                          "отдельно нажать и держать RB");
        }
        return;
    }

    if (!s_rb_press_was_latched || !s_latched) {
        return;
    }
    if ((now_us - s_rb_held_since_us) < (int64_t)BLE_LINK_REARM_MS * 1000) {
        return;
    }

    // Отметку удержания не сбрасываем: пока RB не отпустят, условие выше
    // не пропустит сюда снова. Взвести защёлку заново — только новым
    // нажатием.
    s_latched = false;
    ESP_LOGW(TAG, "перевзвод, движение снова возможно");
}

static void ble_link_task(void *arg)
{
    (void)arg;

    TickType_t last_wake = xTaskGetTickCount();
    bool was_connected = false;

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BLE_LINK_PERIOD_MS));

        const bool connected = ble_pad_connected();

        if (!connected) {
            if (was_connected) {
                was_connected = false;
                // Вежливость, а не замена сторожу: рука встанет сразу,
                // а не через ARM_COMMAND_TIMEOUT_MS. Сам сторож при этом
                // всё равно сработает — команд скорости мы больше
                // не шлём вовсе, и это правильный сигнал «источника нет».
                arm_stop();
                ESP_LOGW(TAG, "геймпад пропал, движение остановлено");
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_have_pad = false;
            xSemaphoreGive(s_lock);
            // Удержание RB через разрыв не тянется: после переподключения
            // перевзвод начинается с нового нажатия.
            s_rb_held_since_us = 0;
            continue;
        }

        if (!was_connected) {
            was_connected = true;
            ESP_LOGI(TAG, "геймпад на связи");
        }

        ble_pad_state_t pad;
        bool have;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        pad = s_pad;
        have = s_have_pad;
        xSemaphoreGive(s_lock);

        if (!have) {
            // Подписка стоит, но геймпад ещё ни разу ничего не прислал.
            // В покое он молчит, так что это нормальное состояние сразу
            // после подключения — а не повод считать стики в центре
            // и подтверждать разрешение. Первое же касание стика или
            // кнопки пришлёт отчёт.
            continue;
        }

        rb_poll(pad.stop);
        const commands_t cmd = shape(&pad, mode_current());
        apply(&cmd, !s_latched);
        hat_poll(pad.hat, cmd.base == 0.0f && cmd.lift == 0.0f &&
                          cmd.reach == 0.0f && cmd.grip == 0.0f);
    }
}

esp_err_t ble_link_init(void)
{
    const esp_err_t err = resolve_joints();
    if (err != ESP_OK) {
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "мьютекс не создался");
        return ESP_ERR_NO_MEM;
    }
    memset(&s_pad, 0, sizeof(s_pad));
    s_have_pad = false;
    s_latched = false;
    s_rb_held_since_us = 0;
    s_rb_press_was_latched = false;
    s_hat_y = 0;

    // Задачу поднимаем ДО стека: отчёты могут пойти сразу после подписки,
    // и принимать их должно быть уже кому.
    if (xTaskCreate(ble_link_task, "ble_link", BLE_LINK_TASK_STACK, NULL,
                    BLE_LINK_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "задача управления не запустилась");
        return ESP_ERR_NO_MEM;
    }

    return ble_pad_init(on_report);
}

void ble_link_take_stats(ble_link_stats_t *out)
{
    memset(out, 0, sizeof(*out));
    if (s_lock == NULL) {
        return;
    }

    ble_pad_stats_t pad;
    ble_pad_take_stats(&pad);

    out->connected = pad.connected && pad.subscribed;
    out->reports = pad.reports;
    out->bad = pad.bad;
    out->drops = pad.drops;
    out->latched = s_latched;
}
