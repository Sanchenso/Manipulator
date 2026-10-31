#include "tool.h"

#include <math.h>

#include "joints.h"
#include "kin.h"

#define TOOL_PI 3.14159265358979f

// Скорости lift и reach (мкс/с) для скорости точки (vr, vz) мм/с.
// false — вырожденная поза. Как Arm._tool_rates.
static bool tool_rates(float lift_us, float reach_us, float vr, float vz,
                       const tool_limits_t *lim, float *rate_lift, float *rate_reach)
{
    if (!kin_joint_rates(lift_us, reach_us, vr, vz, rate_lift, rate_reach)) {
        return false;
    }
    // Одна из серв не успевает — замедляем обе поровну: рабочая точка едет
    // в ту же сторону, только медленнее.
    float k = 1.0f;
    if (fabsf(*rate_lift) > lim->lift_max_speed_us_per_s) {
        k = lim->lift_max_speed_us_per_s / fabsf(*rate_lift);
    }
    if (fabsf(*rate_reach) > lim->reach_max_speed_us_per_s) {
        k = fminf(k, lim->reach_max_speed_us_per_s / fabsf(*rate_reach));
    }
    *rate_lift *= k;
    *rate_reach *= k;
    return true;
}

// Влезает ли сдвиг пары: оба сустава в ящике, точка не дальше от области,
// чем была. Как Arm._try_pair, но без записи — пишет вызывающий.
static bool pair_fits(float lift_us, float reach_us, float d_lift, float d_reach,
                      const tool_limits_t *lim)
{
    const float lift_next = lift_us + d_lift;
    const float reach_next = reach_us + d_reach;
    if (!(lim->lift_min_us <= lift_next && lift_next <= lim->lift_max_us &&
          lim->reach_min_us <= reach_next && reach_next <= lim->reach_max_us)) {
        return false;
    }
    return joint_lr_violation_us(lift_next, reach_next) <=
           joint_lr_violation_us(lift_us, reach_us);
}

static bool try_pair(float *lift_us, float *reach_us, float d_lift, float d_reach,
                     const tool_limits_t *lim)
{
    if (!pair_fits(*lift_us, *reach_us, d_lift, d_reach, lim)) {
        return false;
    }
    *lift_us += d_lift;
    *reach_us += d_reach;
    return true;
}

// Влезает ли сдвиг точки на TOOL_ESCAPE_PROBE_MM в направлении (vr, vz).
static bool fits(float lift_us, float reach_us, float vr, float vz, const tool_limits_t *lim)
{
    float rate_lift, rate_reach;
    if (!tool_rates(lift_us, reach_us, vr, vz, lim, &rate_lift, &rate_reach)) {
        return false;
    }
    const float norm = hypotf(vr, vz);
    return pair_fits(lift_us, reach_us,
                     rate_lift / norm * TOOL_ESCAPE_PROBE_MM,
                     rate_reach / norm * TOOL_ESCAPE_PROBE_MM, lim);
}

// Точка ближе к нижней границе lift, чем к верхней (ящик и область).
static bool near_floor(float lift_us, float reach_us, const tool_limits_t *lim)
{
    float lo = lim->lift_min_us;
    float hi = lim->lift_max_us;
    float env_lo, env_hi;
    if (joint_lr_bounds_us(reach_us, &env_lo, &env_hi)) {
        lo = fmaxf(lo, env_lo);
        hi = fminf(hi, env_hi);
    }
    return lift_us - lo <= hi - lift_us;
}

// Объезд, когда шаг точки не прошёл совсем (стенд, 31.10.2026). Едем по
// ближайшему допустимому направлению, не дальше TOOL_ESCAPE_MAX_TURN_DEG
// от заданного. Три случая, подробно — Arm._escape:
//   - подъём от дна: просят вверх, точка у нижней границы — поднимаемся
//     всегда, по направлению, которое тоже ведёт вверх (у дальнего низа
//     граница наклона захвата завалена вперёд, и чистое «вверх» в неё
//     упирается);
//   - спуск у дна — зеркально, но не дальше TOOL_ESCAPE_MAX_SINK_TURN_DEG:
//     дно всюду спускается к точке «взять со стола», на пологом дне
//     точка встаёт, а не уезжает вбок;
//   - ловушка: не выпускает ни одно из восьми направлений стика.
// В остальных случаях у предела точка стоит. true — сдвинулись.
static bool escape(float *lift_us, float *reach_us, float vr, float vz, float dt,
                   const tool_limits_t *lim)
{
    const bool floor = vz != 0.0f && near_floor(*lift_us, *reach_us, lim);
    if (!floor) {
        for (int k = 0; k < 8; k++) {
            const float angle = (float)k * TOOL_PI / 4.0f;
            if (fits(*lift_us, *reach_us, cosf(angle), sinf(angle), lim)) {
                return false;   // не ловушка: правило 24.10 строгое
            }
        }
    }

    const float speed = hypotf(vr, vz);
    const float heading = atan2f(vz, vr);
    const int max_turn = (floor && vz < 0.0f) ? TOOL_ESCAPE_MAX_SINK_TURN_DEG
                                              : TOOL_ESCAPE_MAX_TURN_DEG;
    for (int turn = TOOL_ESCAPE_TURN_STEP_DEG; turn <= max_turn;
         turn += TOOL_ESCAPE_TURN_STEP_DEG) {
        const float delta = (float)turn * TOOL_PI / 180.0f;
        const float angles[2] = {heading + delta, heading - delta};
        for (int s = 0; s < 2; s++) {
            const float d_r = cosf(angles[s]);
            const float d_z = sinf(angles[s]);
            if (floor && d_z * vz <= 0.0f) {   // подъём — только вверх, спуск — вниз
                continue;
            }
            if (!fits(*lift_us, *reach_us, d_r, d_z, lim)) {
                continue;
            }
            float rate_lift, rate_reach;
            if (tool_rates(*lift_us, *reach_us, speed * d_r, speed * d_z, lim,
                           &rate_lift, &rate_reach) &&
                try_pair(lift_us, reach_us, rate_lift * dt, rate_reach * dt, lim)) {
                return true;
            }
        }
    }
    return false;
}

tool_result_t tool_step(float *lift_us, float *reach_us, float vr, float vz,
                        float dt, const tool_limits_t *lim)
{
    if (vr == 0.0f && vz == 0.0f) {
        return TOOL_IDLE;
    }

    // Весь шаг, потом составляющие. Сначала та, которую просят сильнее:
    // в углу, где по отдельности влезают обе, выигрывает она. При равенстве
    // первой идёт горизонталь — как sorted() на стенде.
    float dir_r[3] = {vr, 0.0f, 0.0f};
    float dir_z[3] = {vz, 0.0f, 0.0f};
    int count = 1;
    if (vr != 0.0f && vz != 0.0f) {
        const bool vertical_first = fabsf(vz) > fabsf(vr);
        dir_r[1] = vertical_first ? 0.0f : vr;
        dir_z[1] = vertical_first ? vz : 0.0f;
        dir_r[2] = vertical_first ? vr : 0.0f;
        dir_z[2] = vertical_first ? 0.0f : vz;
        count = 3;
    }
    for (int i = 0; i < count; i++) {
        float rate_lift, rate_reach;
        if (tool_rates(*lift_us, *reach_us, dir_r[i], dir_z[i], lim, &rate_lift, &rate_reach) &&
            try_pair(lift_us, reach_us, rate_lift * dt, rate_reach * dt, lim)) {
            return i == 0 ? TOOL_FREE : TOOL_SLIDE;
        }
    }

    // Подползти к пределу в том же направлении.
    float rate_lift, rate_reach;
    if (tool_rates(*lift_us, *reach_us, vr, vz, lim, &rate_lift, &rate_reach)) {
        static const float FRACTIONS[] = {0.5f, 0.25f};
        for (int i = 0; i < 2; i++) {
            if (try_pair(lift_us, reach_us, rate_lift * dt * FRACTIONS[i],
                         rate_reach * dt * FRACTIONS[i], lim)) {
                return TOOL_CREEP;
            }
        }
    }

    return escape(lift_us, reach_us, vr, vz, dt, lim) ? TOOL_ESCAPE : TOOL_STUCK;
}

const char *tool_result_name(tool_result_t result)
{
    switch (result) {
    case TOOL_IDLE:   return "стоит, команды нет";
    case TOOL_FREE:   return "свободно";
    case TOOL_SLIDE:  return "скольжение по оси оператора";
    case TOOL_CREEP:  return "подползает к пределу";
    case TOOL_ESCAPE: return "объезд у дна или из ловушки";
    case TOOL_STUCK:  return "стоит у предела";
    }
    return "?";
}
