#include "joints.h"

#include <math.h>

#include "board.h"

// Пределы сняты вручную в Maestro Control Center 29.09.2026 после замены
// SG90 на MG946R / DS3218 / MG90S. Домашняя поза — значение «On startup:
// Go to» из той же утилиты. Направления («к max_us — это куда») на новых
// сервах ещё НЕ проверены.
//
// Скорости на первую обкатку снижены вдвое против SG90: сервы сильнее,
// ходы шире. Поднимать после проверки направлений.
//
// Номера каналов живут в board.h — там же записано, почему они 2..5.
const joint_t JOINTS[] = {
    {
        .name = "base",
        .channel = MAESTRO_CH_BASE,
        .min_us = 368,      // MG946R, расширено 30.09.2026 (проверено на железе)
        .max_us = 2608,
        .home_us = 1520,
        .max_speed_us_per_s = 750,
    },
    {
        .name = "lift",
        .channel = MAESTRO_CH_LIFT,
        .min_us = 1200,     // DS3218
        .max_us = 2000,
        .home_us = 1530,
        .max_speed_us_per_s = 600,
    },
    {
        .name = "reach",
        .channel = MAESTRO_CH_REACH,
        .min_us = 704,      // DS3218
        .max_us = 2208,
        .home_us = 1463,
        .max_speed_us_per_s = 600,
    },
    {
        .name = "grip",
        .channel = MAESTRO_CH_GRIP,
        .min_us = 912,      // MG90S
        .max_us = 2400,
        .home_us = 1653,
        .max_speed_us_per_s = 1250,
    },
};

const size_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);

// Замер 30.09.2026, docs/calibration_lr.md. Значения 1200 и 2000 у lift —
// пределы «ящика», а не найденная механика; реальная граница может быть дальше.
// На reach 704 свободна одна точка (lift 2000, ток серв 900 мА), в безопасном
// «ящике» (до 1980) её нет: reach около 700..800 фактически недоступен.
// При reach 1509 нижний lift теперь 1400 (раньше было наблюдение «ниже 1500
// клинит») — проверить при первом прогоне на малой скорости.
const envelope_pt_t LR_ENVELOPE[] = {
    { .reach_us =  704, .lift_lo_us = 2000, .lift_hi_us = 2000 },
    { .reach_us =  950, .lift_lo_us = 1950, .lift_hi_us = 2000 },
    { .reach_us = 1200, .lift_lo_us = 1677, .lift_hi_us = 1910 },
    { .reach_us = 1509, .lift_lo_us = 1400, .lift_hi_us = 1922 },
    { .reach_us = 1700, .lift_lo_us = 1200, .lift_hi_us = 1926 },
    { .reach_us = 1950, .lift_lo_us = 1227, .lift_hi_us = 1900 },
    { .reach_us = 2208, .lift_lo_us = 1200, .lift_hi_us = 2000 },
};

const size_t LR_ENVELOPE_COUNT = sizeof(LR_ENVELOPE) / sizeof(LR_ENVELOPE[0]);

float joint_lr_violation_us(float lift_us, float reach_us)
{
    if (LR_ENVELOPE_COUNT < 2 ||
        reach_us < (float)LR_ENVELOPE[0].reach_us ||
        reach_us > (float)LR_ENVELOPE[LR_ENVELOPE_COUNT - 1].reach_us) {
        return 0.0f;
    }

    size_t k = 1;
    while (k < LR_ENVELOPE_COUNT - 1 && reach_us > (float)LR_ENVELOPE[k].reach_us) {
        k++;
    }
    const envelope_pt_t *a = &LR_ENVELOPE[k - 1];
    const envelope_pt_t *b = &LR_ENVELOPE[k];

    const float span = (float)(b->reach_us - a->reach_us);
    const float t = span > 0.0f ? (reach_us - (float)a->reach_us) / span : 0.0f;
    const float lo = (float)a->lift_lo_us + t * ((float)b->lift_lo_us - (float)a->lift_lo_us);
    const float hi = (float)a->lift_hi_us + t * ((float)b->lift_hi_us - (float)a->lift_hi_us);

    if (lift_us < lo) {
        return lo - lift_us;
    }
    if (lift_us > hi) {
        return lift_us - hi;
    }
    return 0.0f;
}

uint16_t joint_safe_min_us(const joint_t *j)
{
    return (uint16_t)(j->min_us + JOINT_SAFETY_MARGIN_US);
}

uint16_t joint_safe_max_us(const joint_t *j)
{
    return (uint16_t)(j->max_us - JOINT_SAFETY_MARGIN_US);
}

// Аппаратный потолок скорости, мкс/с.
static float hardware_speed_us_per_s(const joint_t *j)
{
    return (float)j->max_speed_us_per_s * MAESTRO_HEADROOM;
}

uint16_t joint_maestro_speed_units(const joint_t *j)
{
    const float units = roundf(hardware_speed_us_per_s(j) / 25.0f);
    return (uint16_t)(units < 1.0f ? 1.0f : units);
}

uint16_t joint_maestro_accel_units(const joint_t *j)
{
    // Разогнаться до потолка за MAESTRO_RAMP_TIME_S секунд. 0 — без ограничения
    // ускорения (в Maestro ноль и означает «не ограничивать»).
    if (MAESTRO_RAMP_TIME_S <= 0.0f) {
        return 0;
    }
    const float accel_us_per_s2 = hardware_speed_us_per_s(j) / MAESTRO_RAMP_TIME_S;
    const float units = roundf(accel_us_per_s2 / 312.5f);
    return (uint16_t)(units < 1.0f ? 1.0f : units);
}

bool joint_clamp_us(const joint_t *j, uint16_t *us)
{
    const uint16_t lo = joint_safe_min_us(j);
    const uint16_t hi = joint_safe_max_us(j);

    if (*us < lo) {
        *us = lo;
        return true;
    }
    if (*us > hi) {
        *us = hi;
        return true;
    }
    return false;
}
