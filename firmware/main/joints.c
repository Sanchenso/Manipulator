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
        .min_us = 368,      // DS3218-270 с 31.10.2026: = механика (проверено на железе)
        .max_us = 2608,
        .home_us = 1520,
        .max_speed_us_per_s = 1990,   // стенд 31.10.2026, = arm_sg90.yaml
    },
    {
        .name = "lift",
        .channel = MAESTRO_CH_LIFT,
        .min_us = 1248,     // DS3218. = Maestro: низ «взять со стола» при reach 2208
        .max_us = 2256,     // = Maestro; внутри LR_ENVELOPE верх всё равно 2250
        .home_us = 1530,
        .max_speed_us_per_s = 1840,   // профиль 31.10.2026, = arm_sg90.yaml
    },
    {
        .name = "reach",
        .channel = MAESTRO_CH_REACH,
        .min_us = 1070,     // DS3218. Не Maestro (там 704): ниже 1050 захват
                            // перестаёт быть параллелен столу (замер 24–26.10.2026),
                            // 1070 — первая строка LR_ENVELOPE
        .max_us = 2208,     // = Maestro. Точка «взять со стола»: lift 1248 / reach 2208
        .home_us = 1463,
        .max_speed_us_per_s = 1840,   // профиль 31.10.2026, = arm_sg90.yaml
    },
    {
        .name = "grip",
        .channel = MAESTRO_CH_GRIP,
        .min_us = 912,      // MG90S
        .max_us = 2400,
        .home_us = 1653,
        .max_speed_us_per_s = 1900,   // профиль 31.10.2026, = arm_sg90.yaml
    },
};

const size_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);

// Замер 24–26.10.2026, проходы 1–2 tools/calib_points.py, docs/calibration_lr.md.
// Граница — первое из трёх: звенья касаются, серва гудит, захват перестаёт быть
// параллелен столу. Низ почти везде задаёт наклон захвата. 2250 у lift — предел
// «ящика». Вне таблицы область не ограничивает, поэтому первая строка совпадает
// с минимумом reach (1070), а последняя — с максимумом (2208).
const envelope_pt_t LR_ENVELOPE[] = {
    { .reach_us = 1070, .lift_lo_us = 1980, .lift_hi_us = 2020 },   // верх снят при reach 1050
    { .reach_us = 1100, .lift_lo_us = 1947, .lift_hi_us = 2250 },   // низ — интерполяция 1070..1350
    { .reach_us = 1350, .lift_lo_us = 1670, .lift_hi_us = 2250 },
    { .reach_us = 1450, .lift_lo_us = 1450, .lift_hi_us = 2250 },
    { .reach_us = 1650, .lift_lo_us = 1300, .lift_hi_us = 2250 },   // низ из прохода 1, не перепроверен
    { .reach_us = 1850, .lift_lo_us = 1350, .lift_hi_us = 2250 },
    { .reach_us = 2000, .lift_lo_us = 1300, .lift_hi_us = 2250 },
    { .reach_us = 2150, .lift_lo_us = 1350, .lift_hi_us = 2050 },
    { .reach_us = 2200, .lift_lo_us = 1300, .lift_hi_us = 2000 },   // низ — губки на столе (проход 3)
    { .reach_us = 2208, .lift_lo_us = 1248, .lift_hi_us = 1990 },   // низ — взять со стола (31.10.2026); верх — продолжение 2150..2200
};

const size_t LR_ENVELOPE_COUNT = sizeof(LR_ENVELOPE) / sizeof(LR_ENVELOPE[0]);

bool joint_lr_bounds_us(float reach_us, float *lift_lo_us, float *lift_hi_us)
{
    if (LR_ENVELOPE_COUNT < 2 ||
        reach_us < (float)LR_ENVELOPE[0].reach_us ||
        reach_us > (float)LR_ENVELOPE[LR_ENVELOPE_COUNT - 1].reach_us) {
        return false;
    }

    size_t k = 1;
    while (k < LR_ENVELOPE_COUNT - 1 && reach_us > (float)LR_ENVELOPE[k].reach_us) {
        k++;
    }
    const envelope_pt_t *a = &LR_ENVELOPE[k - 1];
    const envelope_pt_t *b = &LR_ENVELOPE[k];

    const float span = (float)(b->reach_us - a->reach_us);
    const float t = span > 0.0f ? (reach_us - (float)a->reach_us) / span : 0.0f;
    *lift_lo_us = (float)a->lift_lo_us + t * ((float)b->lift_lo_us - (float)a->lift_lo_us);
    *lift_hi_us = (float)a->lift_hi_us + t * ((float)b->lift_hi_us - (float)a->lift_hi_us);
    return true;
}

float joint_lr_violation_us(float lift_us, float reach_us)
{
    float lo, hi;
    if (!joint_lr_bounds_us(reach_us, &lo, &hi)) {
        return 0.0f;
    }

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

uint16_t joint_maestro_speed_units(float max_speed_us_per_s)
{
    // Ноль в Maestro означает «без ограничения», поэтому снизу режем единицей.
    const float units = roundf(max_speed_us_per_s * MAESTRO_HEADROOM / 25.0f);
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
