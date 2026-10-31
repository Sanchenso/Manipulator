#include "arm.h"

#include <math.h>
#include <string.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "joints.h"
#include "kin.h"
#include "maestro.h"
#include "tool.h"

static const char *TAG = "arm";

#define ARM_TASK_STACK 3072
#define ARM_TASK_PRIO  5

// Ниже этого порога слать Set Target бессмысленно: протокол Maestro
// всё равно округляет позицию до четверти микросекунды.
#define ARM_SEND_THRESHOLD_US 0.25f

// Подстраховка от зависшего кадра. Если задача проспала дольше (затык
// в UART, долгий опрос из другой задачи), dt всё равно не превысит этого
// значения: иначе одна пауза превратилась бы в рывок на всё накопленное
// время. Та же защита стоит в питоновской версии.
#define ARM_MAX_DT_S 0.1f

typedef struct {
    float target_us;   // куда едем; дробные микросекунды, округление при отправке
    float sent_us;     // что реально ушло в Maestro последней командой
    float ratio;       // доля максимальной скорости, как её просит транспорт, -1..+1
    float eff;         // доля, которой сустав реально едет: ratio через рампу
    float goal;        // цель позиционного режима, 0..1 (см. arm_set_goal)
    bool has_goal;     // цель задана: ratio считает P-регулятор, а не клиент
} joint_state_t;

static joint_state_t s_state[JOINT_MAX];
static SemaphoreHandle_t s_lock;

// Позиционный режим. Потолок от клиента (никогда выше ARM_POS_MAX_RATIO), и
// признак «ещё выравниваемся после взвода»: пока стоит, потолок ниже.
static float s_goal_cap;
static bool s_align;
static bool s_align_reported;

// Номера суставов, между которыми действует связанная область
// (joints.h, LR_ENVELOPE). -1 — сустава нет в таблице, область отключена.
static int s_lift = -1;
static int s_reach = -1;
// Упирается ли сейчас сустав в связанную область. Для лога по переходу.
static bool s_lr_blocked[JOINT_MAX];
// То же для рабочей точки: lift и reach у предела едут парой (tool.c).
static bool s_tool_blocked;

// Профиль текущего режима (modes.h, arm_set_mode): скорость сустава при
// доле 1.0, скорость рабочей точки, рампа. До первой смены — константы,
// это mod1. Меняется только в покое, читается под блокировкой.
static float s_max_speed[JOINT_MAX];   // мкс/с
static float s_tool_speed;             // мм/с
static float s_ramp_s;

// Две отметки времени, и обе должны быть свежими, чтобы рука ехала.
// Команды скорости и разрешение приходят от одного источника, но по
// разным поводам: молчание транспорта и отпущенная кнопка — разные
// события, и различать их надо хотя бы в логе.
static int64_t s_last_command_us;
static int64_t s_enable_us;

// Едем ли прямо сейчас. Нужно только для того, чтобы писать в лог
// по переходу, а не каждый шаг цикла.
static bool s_running;

// Кнопки аварийной остановки на плате нет и не будет — решено 29.09.2026.
// Аппаратный рубеж — выключатель SW1, программная защёлка — RB на пульте
// (ble_link.c).

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

// Пока arm_init() не прошёл, наружу отвечаем «движения нет». Главный цикл
// зовёт эти функции в любом случае: слой может и не подняться, если
// Maestro не отозвалась, а падать из-за диагностической печати незачем.
static bool arm_ready(void)
{
    return s_lock != NULL;
}

// Не просрочена ли отметка. Звать под блокировкой.
static bool fresh_locked(int64_t stamp_us)
{
    return (esp_timer_get_time() - stamp_us) < (int64_t)ARM_COMMAND_TIMEOUT_MS * 1000;
}

void arm_hold_enable(void)
{
    if (!arm_ready()) {
        return;
    }
    LOCK();
    s_enable_us = esp_timer_get_time();
    UNLOCK();
}

bool arm_motion_allowed(void)
{
    if (!arm_ready()) {
        return false;
    }
    LOCK();
    const bool allowed = fresh_locked(s_enable_us);
    UNLOCK();
    return allowed;
}

int arm_joint_index(const char *name)
{
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        if (strcmp(JOINTS[i].name, name) == 0) {
            return (int)i;
        }
    }
    return -1;
}

float arm_target_us(size_t joint_index)
{
    if (joint_index >= JOINT_COUNT || !arm_ready()) {
        return 0.0f;
    }
    LOCK();
    const float value = s_state[joint_index].target_us;
    UNLOCK();
    return value;
}

void arm_set_velocity(size_t joint_index, float ratio)
{
    if (!arm_ready()) {
        return;
    }
    if (joint_index >= JOINT_COUNT) {
        ESP_LOGW(TAG, "нет сустава с номером %u", (unsigned)joint_index);
        return;
    }

    // Мусор из транспорта не должен отравлять интегратор: одно NaN
    // в target_us — и сустав больше никогда не сдвинется осмысленно.
    if (isnan(ratio)) {
        ratio = 0.0f;
    } else if (ratio > 1.0f) {
        ratio = 1.0f;
    } else if (ratio < -1.0f) {
        ratio = -1.0f;
    }

    LOCK();
    s_state[joint_index].ratio = ratio;
    s_state[joint_index].has_goal = false;   // скорость и цель — взаимоисключающие
    s_last_command_us = esp_timer_get_time();
    UNLOCK();
}

void arm_set_goal(size_t joint_index, float goal)
{
    if (!arm_ready()) {
        return;
    }
    if (joint_index >= JOINT_COUNT) {
        ESP_LOGW(TAG, "нет сустава с номером %u", (unsigned)joint_index);
        return;
    }
    // Мусорная цель — это «стой», а не «поехали куда-нибудь».
    if (isnan(goal)) {
        arm_set_velocity(joint_index, 0.0f);
        return;
    }
    if (goal > 1.0f) {
        goal = 1.0f;
    } else if (goal < 0.0f) {
        goal = 0.0f;
    }

    LOCK();
    bool any = false;
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        any = any || s_state[i].has_goal;
    }
    if (!any) {
        s_align = true;   // первая цель после паузы — едем к ней осторожно
    }
    s_state[joint_index].goal = goal;
    s_state[joint_index].has_goal = true;
    s_state[joint_index].ratio = 0.0f;   // посчитает arm_step, не клиент
    s_last_command_us = esp_timer_get_time();
    UNLOCK();
}

void arm_set_goal_cap(float ratio)
{
    if (!arm_ready()) {
        return;
    }
    if (isnan(ratio) || ratio < 0.0f) {
        ratio = 0.0f;
    } else if (ratio > ARM_POS_MAX_RATIO) {
        ratio = ARM_POS_MAX_RATIO;
    }
    LOCK();
    s_goal_cap = ratio;
    UNLOCK();
}

void arm_stop(void)
{
    if (!arm_ready()) {
        return;
    }
    LOCK();
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        s_state[i].ratio = 0.0f;
        s_state[i].eff = 0.0f;
        s_state[i].has_goal = false;
    }
    s_align = false;
    s_align_reported = false;
    UNLOCK();
}

esp_err_t arm_set_mode(const arm_mode_t *mode)
{
    if (!arm_ready()) {
        return ESP_ERR_INVALID_STATE;
    }

    float speed[JOINT_MAX];
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const uint16_t own = mode_joint_speed(mode, JOINTS[i].name);
        speed[i] = (float)(own ? own : JOINTS[i].max_speed_us_per_s);
    }

    LOCK();
    bool rest = true;
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const joint_state_t *st = &s_state[i];
        rest = rest && st->ratio == 0.0f && st->eff == 0.0f && !st->has_goal;
    }
    if (!rest) {
        UNLOCK();
        return ESP_ERR_INVALID_STATE;
    }

    // Блокировку держим и на время отправки (четыре Set Speed, ~1.4 мс):
    // режим меняется редко и в покое, а задача управления не должна начать
    // шаг, пока потолок в Maestro и профиль здесь не совпали.
    esp_err_t err = ESP_OK;
    size_t done = 0;
    while (done < JOINT_COUNT) {
        err = maestro_set_speed(JOINTS[done].channel, joint_maestro_speed_units(speed[done]));
        if (err != ESP_OK) {
            break;
        }
        done++;
    }
    if (err != ESP_OK) {
        // Кому новый потолок уже ушёл — вернуть прежний: профиль остаётся старым.
        for (size_t i = 0; i < done; i++) {
            (void)maestro_set_speed(JOINTS[i].channel, joint_maestro_speed_units(s_max_speed[i]));
        }
        UNLOCK();
        ESP_LOGE(TAG, "%s: Set Speed не прошёл (%s), профиль %s не применён",
                 JOINTS[done].name, esp_err_to_name(err), mode->name);
        return err;
    }

    for (size_t i = 0; i < JOINT_COUNT; i++) {
        s_max_speed[i] = speed[i];
    }
    s_tool_speed = mode->tool_speed_mm_s > 0.0f ? mode->tool_speed_mm_s : KIN_TOOL_SPEED_MM_S;
    s_ramp_s = mode->ratio_ramp_s > 0.0f ? mode->ratio_ramp_s : ARM_RATIO_RAMP_S;
    const float tool_speed = s_tool_speed;
    const float ramp_s = s_ramp_s;
    UNLOCK();

    char speeds[64];
    size_t used = 0;
    speeds[0] = '\0';
    for (size_t i = 0; i < JOINT_COUNT && used < sizeof(speeds); i++) {
        const int n = snprintf(speeds + used, sizeof(speeds) - used, "%s%s %.0f",
                               i ? ", " : "", JOINTS[i].name, (double)speed[i]);
        if (n < 0) {
            break;
        }
        used += (size_t)n;
    }
    ESP_LOGI(TAG, "профиль %s: точка %.0f мм/с, рампа %.2f с, мкс/с: %s",
             mode->name, (double)tool_speed, (double)ramp_s, speeds);
    return ESP_OK;
}

void arm_resync(void)
{
    if (!arm_ready()) {
        return;
    }
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const joint_t *j = &JOINTS[i];

        uint16_t position = 0;
        const esp_err_t err = maestro_get_position_us(j->channel, &position);

        float value;
        if (err == ESP_OK && position > 0) {
            uint16_t clamped = position;
            if (joint_clamp_us(j, &clamped)) {
                ESP_LOGW(TAG, "%s стоит на %u мкс, это вне безопасных пределов, "
                              "цель поджата до %u", j->name, position, clamped);
            }
            value = (float)clamped;
        } else {
            // Ноль означает, что канал ни разу не командовали: выход отключён,
            // серва обмякла. Взять ноль за цель нельзя, первая же команда
            // швырнула бы сустав в min_us. Берём домашнюю позу, но помним:
            // при следующем движении серва скакнёт к ней оттуда, где висит.
            value = (float)j->home_us;
            ESP_LOGW(TAG, "%s: позиция недоступна (%s, %u мкс), цель = дом %u мкс",
                     j->name, esp_err_to_name(err), position, j->home_us);
        }

        LOCK();
        s_state[i].target_us = value;
        s_state[i].sent_us = value;   // ничего не шлём: цель уже совпала с железом
        s_state[i].ratio = 0.0f;
        s_state[i].eff = 0.0f;
        s_state[i].has_goal = false;
        UNLOCK();
    }
    LOCK();
    s_align = false;
    s_align_reported = false;
    UNLOCK();
}

// Цели позиционного режима → доли скорости, как если бы их прислал клиент:
// дальше их подхватывают рампа, якобиан, пределы и область. Звать под
// блокировкой, только пока движение разрешено. Возвращает true, если все
// цели в допуске (снимает выравнивание).
static bool position_control_locked(void)
{
    const float cap = s_align ? fminf(s_goal_cap, ARM_POS_ALIGN_RATIO) : s_goal_cap;
    bool settled = true;
    float ratio[JOINT_MAX] = {0};
    bool has[JOINT_MAX] = {false};

#if ARM_CARTESIAN
    const bool cart = s_lift >= 0 && s_reach >= 0;
    float r_now = 0.0f;
    float z_now = 0.0f;
    float r_goal = 0.0f;   // вылет, по которому берётся вилка z (KIN_WS)
    if (cart) {
        kin_forward(s_state[s_lift].target_us, s_state[s_reach].target_us, &r_now, &z_now);
        // Вилка z зависит от вылета: если вылет ведёт цель, берём цель, иначе
        // (reach по скорости, гибридный режим) — где точка сейчас.
        r_goal = s_state[s_reach].has_goal
                     ? KIN_WS_R_MIN + s_state[s_reach].goal * (KIN_WS_R_MAX - KIN_WS_R_MIN)
                     : r_now;
    }
#endif

    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const joint_state_t *st = &s_state[i];
        if (!st->has_goal) {
            continue;
        }
        float err;
        float per_ratio;   // единиц ошибки в секунду при доле скорости 1.0
        float dead;
        float tol;
#if ARM_CARTESIAN
        if (cart && (int)i == s_lift) {
            err = kin_ws_z(r_goal, st->goal) - z_now;
            per_ratio = s_tool_speed;
            dead = ARM_POS_DEAD_MM;
            tol = ARM_POS_SETTLED_MM;
        } else if (cart && (int)i == s_reach) {
            err = r_goal - r_now;
            per_ratio = s_tool_speed;
            dead = ARM_POS_DEAD_MM;
            tol = ARM_POS_SETTLED_MM;
        } else
#endif
        {
            const float lo = (float)joint_safe_min_us(&JOINTS[i]);
            const float hi = (float)joint_safe_max_us(&JOINTS[i]);
            err = lo + st->goal * (hi - lo) - st->target_us;
            per_ratio = s_max_speed[i];
            dead = ARM_POS_DEAD_US;
            tol = ARM_POS_SETTLED_US;
        }
        if (fabsf(err) > tol) {
            settled = false;
        }
        ratio[i] = fabsf(err) < dead ? 0.0f : ARM_POS_KP * err / per_ratio;
        has[i] = true;
    }

    // Потолок скорости — на вектор рабочей точки, а не на каждую ось: иначе
    // у потолка путь гнулся бы, а не шёл прямой.
#if ARM_CARTESIAN
    if (cart && has[s_lift] && has[s_reach]) {
        const float n = hypotf(ratio[s_lift], ratio[s_reach]);
        if (n > cap) {
            ratio[s_lift] *= cap / n;
            ratio[s_reach] *= cap / n;
        }
    }
#endif
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        if (!has[i]) {
            continue;
        }
        s_state[i].ratio = fmaxf(-cap, fminf(cap, ratio[i]));
    }
    return settled;
}

// Один шаг интегрирования. Возвращать нечего: всё, что могло пойти не так,
// уходит в лог.
static void arm_step(float dt)
{
    float to_send[JOINT_MAX];   // мкс, с шагом протокола 0.25
    bool send[JOINT_MAX];
    uint8_t lr_edge[JOINT_MAX];   // 1 — упёрся в область, 2 — отпустило
    uint8_t align_event = 0;      // 1 — началось выравнивание, 2 — закончилось
    float goal_cap = 0.0f;
    memset(send, 0, sizeof(send));
    memset(lr_edge, 0, sizeof(lr_edge));

    LOCK();

    const bool enabled = fresh_locked(s_enable_us);
    const bool fresh = fresh_locked(s_last_command_us);

    if (!enabled || !fresh) {
        // Скорости обнуляются, а цели остаются где стоят: рука замирает
        // и продолжает держать момент, а не падает.
        for (size_t i = 0; i < JOINT_COUNT; i++) {
            s_state[i].ratio = 0.0f;
            s_state[i].eff = 0.0f;   // аварийный стоп — мгновенно, без рампы
            // Цели позиционного режима тоже сбрасываются: вернувшаяся связь
            // не должна везти руку к цели, оставшейся от прошлого сеанса.
            s_state[i].has_goal = false;
        }
        s_align = false;
        s_align_reported = false;
    } else {
        // Позиционные цели превращаются в доли скорости тут же, до рампы.
        const bool settled = position_control_locked();
        goal_cap = s_goal_cap;
        if (s_align && !s_align_reported) {
            s_align_reported = true;
            align_event = 1;
        }
        if (s_align && settled) {
            s_align = false;
            s_align_reported = false;
            align_event = 2;
        }

        // Рампа заменяет ограничение ускорения Maestro (ARM_RATIO_RAMP_S,
        // у режима — своя).
        const float max_delta = dt / s_ramp_s;
        for (size_t i = 0; i < JOINT_COUNT; i++) {
            float d = s_state[i].ratio - s_state[i].eff;
            if (d > max_delta) {
                d = max_delta;
            } else if (d < -max_delta) {
                d = -max_delta;
            }
            s_state[i].eff += d;
        }
    }

    // Шаг каждого сустава за этот круг, мкс: доля его максимальной скорости
    // в текущем режиме.
    float step[JOINT_MAX];
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        step[i] = s_state[i].eff * s_max_speed[i] * dt;
    }

    bool moving = false;
    tool_result_t tool_edge = TOOL_IDLE;   // TOOL_IDLE — перехода не было
#if ARM_CARTESIAN
    // Рабочая точка: lift и reach едут только парой, из скорости точки
    // (vz, vr), и у предела точка не меняет направление (tool.c, правила
    // стенда 24–31.10.2026). Прежнего скольжения по суставам здесь нет:
    // у предела вторая серва ехала одна, и точка уходила по дуге.
    if (s_lift >= 0 && s_reach >= 0) {
        const tool_limits_t lim = {
            .lift_min_us = (float)joint_safe_min_us(&JOINTS[s_lift]),
            .lift_max_us = (float)joint_safe_max_us(&JOINTS[s_lift]),
            .reach_min_us = (float)joint_safe_min_us(&JOINTS[s_reach]),
            .reach_max_us = (float)joint_safe_max_us(&JOINTS[s_reach]),
            .lift_max_speed_us_per_s = s_max_speed[s_lift],
            .reach_max_speed_us_per_s = s_max_speed[s_reach],
        };
        const tool_result_t result = tool_step(&s_state[s_lift].target_us,
                                               &s_state[s_reach].target_us,
                                               s_state[s_reach].eff * s_tool_speed,
                                               s_state[s_lift].eff * s_tool_speed, dt, &lim);
        if (result != TOOL_IDLE) {
            moving = true;
            const bool blocked = result != TOOL_FREE;
            if (blocked != s_tool_blocked) {
                s_tool_blocked = blocked;
                tool_edge = result;   // залогировать после блокировки
            }
        }
        step[s_lift] = 0.0f;   // уже сдвинуты
        step[s_reach] = 0.0f;
    }
#endif

    for (size_t i = 0; i < JOINT_COUNT; i++) {
        joint_state_t *st = &s_state[i];
        const joint_t *j = &JOINTS[i];

        if (step[i] != 0.0f) {
            moving = true;
            float next = st->target_us + step[i];
            const float lo = (float)joint_safe_min_us(j);
            const float hi = (float)joint_safe_max_us(j);
            if (next < lo) {
                next = lo;
            } else if (next > hi) {
                next = hi;
            }

            // Связанная область lift/reach — только в режиме суставов
            // (ARM_CARTESIAN 0, на стенде --joint-mode). Шаг принимается, если
            // он не уводит точку дальше от области, чем она уже была: изнутри —
            // остаёмся внутри, снаружи (после resync) — можно только
            // выезжать. Отвергнутый шаг оставляет цель на месте; другой
            // сустав при этом едет свободно, так что у границы рука
            // скользит, а не встаёт целиком.
            bool blocked = false;
            if (s_lift >= 0 && s_reach >= 0 && (i == (size_t)s_lift || i == (size_t)s_reach)) {
                const float lift_now = (i == (size_t)s_lift) ? next : s_state[s_lift].target_us;
                const float reach_now = (i == (size_t)s_reach) ? next : s_state[s_reach].target_us;
                const float before = joint_lr_violation_us(s_state[s_lift].target_us,
                                                           s_state[s_reach].target_us);
                const float after = joint_lr_violation_us(lift_now, reach_now);
                if (after > before) {
                    next = st->target_us;
                    blocked = true;
                }
            }
            if (blocked != s_lr_blocked[i]) {
                s_lr_blocked[i] = blocked;
                lr_edge[i] = blocked ? 1 : 2;   // залогировать после блокировки
            }
            st->target_us = next;
        }

        if (fabsf(st->target_us - st->sent_us) >= ARM_SEND_THRESHOLD_US) {
            // Шаг протокола Maestro — 0.25 мкс. Целые микросекунды дают
            // ступеньки на малой скорости, когда шаг цели за 10 мс меньше 1 мкс.
            to_send[i] = roundf(st->target_us * 4.0f) / 4.0f;
            send[i] = true;
        }
    }
    UNLOCK();

    for (size_t i = 0; i < JOINT_COUNT; i++) {
        if (lr_edge[i] == 1) {
            ESP_LOGI(TAG, "%s упёрся в связанную область lift/reach", JOINTS[i].name);
        } else if (lr_edge[i] == 2) {
            ESP_LOGI(TAG, "%s: область lift/reach отпустила", JOINTS[i].name);
        }
    }

    if (tool_edge == TOOL_FREE) {
        ESP_LOGI(TAG, "рабочая точка: предел отпустил");
    } else if (tool_edge != TOOL_IDLE) {
        ESP_LOGI(TAG, "рабочая точка у предела: %s", tool_result_name(tool_edge));
    }

    if (align_event == 1) {
        ESP_LOGI(TAG, "позиционный режим: выравнивание на скорости не выше %.2f",
                 (double)fminf(goal_cap, ARM_POS_ALIGN_RATIO));
    } else if (align_event == 2) {
        ESP_LOGI(TAG, "позиционный режим: выровнялись, потолок скорости %.2f",
                 (double)goal_cap);
    }

    if (moving != s_running) {
        s_running = moving;
        if (!moving) {
            const char *why = !enabled ? "разрешение не подтверждено"
                            : !fresh   ? "команд нет, сработал сторожевой таймер"
                                       : "скорости обнулены";
            ESP_LOGI(TAG, "стоп: %s", why);
        }
    }

    // Отправка идёт вне блокировки: даже на 115200 одна команда это 0.35 мс,
    // а держать мьютекс на четырёх подряд значило бы тормозить всех,
    // кто читает цели.
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        if (!send[i]) {
            continue;
        }
        const esp_err_t err = maestro_set_target_us_f(JOINTS[i].channel, to_send[i]);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "%s: Set Target %.2f мкс не прошёл (%s)",
                     JOINTS[i].name, (double)to_send[i], esp_err_to_name(err));
            continue;
        }
        LOCK();
        // Запоминаем именно отправленное (кратное 0.25 мкс): остаток меньше шага
        // накапливается в target_us и уедет следующей командой.
        s_state[i].sent_us = to_send[i];
        UNLOCK();
    }
}

static void arm_task(void *arg)
{
    (void)arg;

    const TickType_t period = pdMS_TO_TICKS(1000 / ARM_LOOP_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    int64_t previous_us = esp_timer_get_time();

    while (true) {
        vTaskDelayUntil(&last_wake, period);

        const int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - previous_us) / 1000000.0f;
        previous_us = now_us;
        if (dt > ARM_MAX_DT_S) {
            dt = ARM_MAX_DT_S;
        }

        arm_step(dt);
    }
}

esp_err_t arm_init(void)
{
    if (JOINT_COUNT > JOINT_MAX) {
        ESP_LOGE(TAG, "суставов %u, а JOINT_MAX = %d, поднять потолок в joints.h",
                 (unsigned)JOINT_COUNT, JOINT_MAX);
        return ESP_ERR_INVALID_SIZE;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "мьютекс не создался");
        return ESP_ERR_NO_MEM;
    }

    s_lift = arm_joint_index("lift");
    s_reach = arm_joint_index("reach");
    if (s_lift < 0 || s_reach < 0) {
        ESP_LOGW(TAG, "нет lift или reach в JOINTS: связанная область отключена");
        s_lift = s_reach = -1;
    }

    // Профиль до первого arm_set_mode() — константы, это mod1. Те же числа
    // main.c уже выставил потолком в Maestro.
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        s_max_speed[i] = (float)JOINTS[i].max_speed_us_per_s;
    }
    s_tool_speed = KIN_TOOL_SPEED_MM_S;
    s_ramp_s = ARM_RATIO_RAMP_S;

    // Стартуем из того положения, в котором рука стоит, ничего не дёргая.
    arm_resync();

    // Обе отметки намеренно оставлены просроченными: до первой команды
    // и первого подтверждения слой стоит остановленным, а не ждёт
    // истечения таймаута.
    LOCK();
    s_last_command_us = 0;
    s_enable_us = 0;
    UNLOCK();
    s_running = false;

    const BaseType_t ok = xTaskCreate(arm_task, "arm", ARM_TASK_STACK, NULL,
                                      ARM_TASK_PRIO, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "задача управления не запустилась");
        return ESP_ERR_NO_MEM;
    }

#if ARM_CARTESIAN
    if (s_lift >= 0 && s_reach >= 0) {
        float r, z;
        kin_forward(s_state[s_lift].target_us, s_state[s_reach].target_us, &r, &z);
        ESP_LOGI(TAG, "режим рабочей точки: %.0f мм/с, сейчас r=%.0f z=%.0f мм по модели",
                 (double)s_tool_speed, (double)r, (double)z);
    }
#endif
    ESP_LOGI(TAG, "управление по скорости: %d Гц, сторож %d мс "
                  "(и на команды, и на разрешение)",
             ARM_LOOP_HZ, ARM_COMMAND_TIMEOUT_MS);
    return ESP_OK;
}
