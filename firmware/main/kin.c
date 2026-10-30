#include "kin.h"

#include <math.h>

// Данные — из tools/check_workspace.py --emit (запас 10 мм от стенок
// достижимой области). ДУБЛЬ: `workspace.rows` в config/arm_sg90.yaml.
// Пересчитано 26.10.2026 под замер 24–26.10 (модель, область, пределы).
const kin_ws_row_t KIN_WS[] = {
    { 200.0f, 80.0f, 243.0f },
    { 210.0f, 78.0f, 245.0f },
    { 220.0f, 76.0f, 247.0f },
    { 230.0f, 74.0f, 249.0f },
    { 240.0f, 72.0f, 247.0f },
    { 250.0f, 60.0f, 245.0f },
    { 260.0f, 46.0f, 243.0f },
    { 270.0f, 42.0f, 239.0f },
    { 280.0f, 36.0f, 235.0f },
    { 290.0f, 34.0f, 231.0f },
    { 300.0f, 42.0f, 225.0f },
    { 310.0f, 52.0f, 217.0f },
};

const size_t KIN_WS_COUNT = sizeof(KIN_WS) / sizeof(KIN_WS[0]);

float kin_ws_z(float r_mm, float v)
{
    if (v < 0.0f) {
        v = 0.0f;
    } else if (v > 1.0f) {
        v = 1.0f;
    }
    if (r_mm <= KIN_WS[0].r_mm) {
        return KIN_WS[0].z_lo_mm + v * (KIN_WS[0].z_hi_mm - KIN_WS[0].z_lo_mm);
    }
    for (size_t k = 1; k < KIN_WS_COUNT; k++) {
        if (r_mm <= KIN_WS[k].r_mm) {
            const kin_ws_row_t *a = &KIN_WS[k - 1];
            const kin_ws_row_t *b = &KIN_WS[k];
            const float t = (r_mm - a->r_mm) / (b->r_mm - a->r_mm);
            const float lo = a->z_lo_mm + t * (b->z_lo_mm - a->z_lo_mm);
            const float hi = a->z_hi_mm + t * (b->z_hi_mm - a->z_hi_mm);
            return lo + v * (hi - lo);
        }
    }
    const kin_ws_row_t *last = &KIN_WS[KIN_WS_COUNT - 1];
    return last->z_lo_mm + v * (last->z_hi_mm - last->z_lo_mm);
}

static void angles(float lift_us, float reach_us, float *a, float *b)
{
    *a = KIN_A0 + KIN_A1 * (lift_us - 1500.0f);
    *b = KIN_B0 + KIN_B2 * (reach_us - 1500.0f);
}

void kin_forward(float lift_us, float reach_us, float *r_mm, float *z_mm)
{
    float a, b;
    angles(lift_us, reach_us, &a, &b);
    *r_mm = KIN_R0 + KIN_L1 * cosf(a) + KIN_L2 * cosf(b);
    *z_mm = KIN_Z0 + KIN_L1 * sinf(a) + KIN_L2 * sinf(b);
}

bool kin_joint_rates(float lift_us, float reach_us, float vr_mm_s, float vz_mm_s,
                     float *lift_rate_us_s, float *reach_rate_us_s)
{
    *lift_rate_us_s = 0.0f;
    *reach_rate_us_s = 0.0f;

    float a, b;
    angles(lift_us, reach_us, &a, &b);

    // Якобиан: столбец lift — первое звено, столбец reach — второе.
    //   [ dr/dl  dr/dR ]   [ -L1 sin a * A1   -L2 sin b * B2 ]
    //   [ dz/dl  dz/dR ] = [  L1 cos a * A1    L2 cos b * B2 ]
    const float j11 = -KIN_L1 * sinf(a) * KIN_A1;
    const float j12 = -KIN_L2 * sinf(b) * KIN_B2;
    const float j21 = KIN_L1 * cosf(a) * KIN_A1;
    const float j22 = KIN_L2 * cosf(b) * KIN_B2;

    // det = A1*B2*L1*L2 * sin(b - a): обращается в ноль, когда звенья
    // лежат на одной прямой.
    if (fabsf(sinf(b - a)) < KIN_SINGULAR_SIN) {
        return false;
    }
    const float det = j11 * j22 - j12 * j21;
    if (fabsf(det) < 1e-12f) {
        return false;
    }

    *lift_rate_us_s = (j22 * vr_mm_s - j12 * vz_mm_s) / det;
    *reach_rate_us_s = (-j21 * vr_mm_s + j11 * vz_mm_s) / det;
    return true;
}
