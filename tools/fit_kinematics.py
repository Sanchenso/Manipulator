"""Подгонка кинематики (lift, reach) -> (r, z) по замеру docs/calibration_lr.md.

Модель — плоская двухзвенка; захват параллелограммом держится горизонтально,
его смещение постоянно и входит в (r0, z0):

    a = a0 + a1*(lift-1500) + a2*(reach-1500)    угол первого звена, рад
    b = b0 + b1*(lift-1500) + b2*(reach-1500)    угол второго звена, рад
    r = r0 + L1*cos a + L2*cos b
    z = z0 + L1*sin a + L2*sin b

r — от оси базы (в замере от края пластика, +60 мм), z — от стола.
Строки, в примечании которых стоит «не в подгонку», пропускаются: точка
замерена, но в модель не годится (захват был наклонён, поза перемерена).
Строки «только проверка» в подгонку не идут, но их ошибка под моделью
прошивки печатается: с 26.10.2026 так помечен весь замер до обратного —
модель подгоняется только по обратному замеру, он точнее.
Запуск: .\\.venv\\Scripts\\python.exe tools\\fit_kinematics.py
Печатает параметры (углы приведены к [-pi, pi]), невязки по точкам и оценку
«без одной точки».
"""

import re
from pathlib import Path

import numpy as np

AXIS_OFFSET_MM = 60.0
DOC = Path(__file__).resolve().parent.parent / "docs" / "calibration_lr.md"
SKIP_MARK = "не в подгонку"
CHECK_MARK = "только проверка"


def load_points():
    pts, checks = [], []
    skipped = 0
    for line in DOC.read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) < 5 or not cells[0].isdigit():
            continue
        if len(cells) > 5 and SKIP_MARK in cells[5]:
            skipped += 1
            continue
        try:
            reach, lift, r, z = (float(cells[0]), float(cells[2]),
                                 float(cells[3]), float(cells[4]))
        except ValueError:
            continue   # прочерк
        point = (lift, reach, r + AXIS_OFFSET_MM, z)
        (checks if len(cells) > 5 and CHECK_MARK in cells[5] else pts).append(point)
    return np.array(pts), np.array(checks), skipped


def forward(p, lift, reach):
    r0, z0, l1, l2, a0, a1, a2, b0, b1, b2 = p
    dl, dr = lift - 1500.0, reach - 1500.0
    a = a0 + a1 * dl + a2 * dr
    b = b0 + b1 * dl + b2 * dr
    return (r0 + l1 * np.cos(a) + l2 * np.cos(b),
            z0 + l1 * np.sin(a) + l2 * np.sin(b))


L_RANGE_MM = (90.0, 230.0)   # физически осмысленные длины звеньев
PENALTY = 5.0                # мм невязки за каждый мм выхода из диапазона

# Какие параметры свободны. Имена как в forward(); остальные = 0.
MODELS = {
    "полная":            ("r0", "z0", "L1", "L2", "a0", "a1", "a2", "b0", "b1", "b2"),
    "a(lift), b(reach)": ("r0", "z0", "L1", "L2", "a0", "a1", "b0", "b2"),
    "a(lift), b(lift,reach)": ("r0", "z0", "L1", "L2", "a0", "a1", "b0", "b1", "b2"),
}
# Эту структуру считают kin.c и manipulator/kin.py: её числа — в kin.h и YAML.
FIRMWARE_MODEL = "a(lift), b(reach)"
NAMES = ["r0", "z0", "L1", "L2", "a0", "a1", "a2", "b0", "b1", "b2"]
_free = list(range(len(NAMES)))


def _full(q):
    p = np.zeros(len(NAMES))
    p[_free] = q
    return p


def residual(q, pts):
    p = _full(q)
    r, z = forward(p, pts[:, 0], pts[:, 1])
    pen = []
    for length in (p[2], p[3]):
        pen.append(PENALTY * max(0.0, L_RANGE_MM[0] - length, length - L_RANGE_MM[1]))
    return np.concatenate([r - pts[:, 2], z - pts[:, 3], pen])


def lm(p, pts, iters=200):
    lam = 1e-2
    res = residual(p, pts)
    cost = res @ res
    for _ in range(iters):
        jac = np.empty((res.size, p.size))
        for k in range(p.size):
            step = 1e-6 * max(1.0, abs(p[k]))
            q = p.copy()
            q[k] += step
            jac[:, k] = (residual(q, pts) - res) / step
        h = jac.T @ jac
        g = jac.T @ res
        while True:
            try:
                delta = np.linalg.solve(h + lam * np.diag(np.diag(h) + 1e-12), -g)
            except np.linalg.LinAlgError:
                lam *= 10
                if lam > 1e12:
                    return p, cost
                continue
            new = residual(p + delta, pts)
            new_cost = new @ new
            if new_cost < cost:
                p, res, cost = p + delta, new, new_cost
                lam = max(lam / 3, 1e-9)
                break
            lam *= 4
            if lam > 1e12:
                return p, cost
    return p, cost


def fit(pts, starts=200, seed=1):
    rng = np.random.default_rng(seed)
    best = (None, np.inf)
    for _ in range(starts):
        full0 = np.array([
            rng.uniform(-50, 100), rng.uniform(0, 150),
            rng.uniform(90, 230), rng.uniform(90, 230),
            rng.uniform(-1.5, 1.5), rng.uniform(-0.003, 0.003), rng.uniform(-0.003, 0.003),
            rng.uniform(-1.5, 1.5), rng.uniform(-0.003, 0.003), rng.uniform(-0.003, 0.003),
        ])
        p, cost = lm(full0[_free], pts)
        if cost < best[1]:
            best = (p, cost)
    return best


def report(title, pts, starts):
    global _free
    _free = [NAMES.index(n) for n in MODELS[title]]
    q, cost = fit(pts, starts=starts)
    p = _full(q)
    for k in (NAMES.index("a0"), NAMES.index("b0")):   # угол по модулю 2pi, кинематике всё равно
        p[k] = np.arctan2(np.sin(p[k]), np.cos(p[k]))
    r, z = forward(p, pts[:, 0], pts[:, 1])
    err = np.hypot(r - pts[:, 2], z - pts[:, 3])
    loo = []
    for i in range(len(pts)):
        rest = np.delete(pts, i, axis=0)
        qi, _ = fit(rest, starts=starts // 3, seed=2)
        ri, zi = forward(_full(qi), pts[i:i + 1, 0], pts[i:i + 1, 1])
        loo.append(np.hypot(ri[0] - pts[i, 2], zi[0] - pts[i, 3]))
    loo = np.array(loo)
    print(f"\n== {title}: по точкам {np.sqrt(np.mean(err**2)):.1f} / макс {err.max():.1f} мм; "
          f"без одной {np.sqrt(np.mean(loo**2)):.1f} / макс {loo.max():.1f} мм")
    print("   " + "  ".join(f"{n}={v:.5g}" for n, v in zip(NAMES, p) if NAMES.index(n) in _free))
    return p, err


def table(p, pts):
    r, z = forward(p, pts[:, 0], pts[:, 1])
    err = np.hypot(r - pts[:, 2], z - pts[:, 3])
    print("  lift reach |  r_изм  z_изм |  r_мод  z_мод | ошибка")
    for (lift, reach, rm, zm), rr, zz, e in zip(pts, r, z, err):
        print(f"  {lift:4.0f} {reach:5.0f} | {rm:6.0f} {zm:5.0f} | {rr:6.0f} {zz:5.0f} | {e:5.1f}")
    return err


def main():
    pts, checks, skipped = load_points()
    print(f"точек: {len(pts)}, «{CHECK_MARK}»: {len(checks)}, пропущено «{SKIP_MARK}»: {skipped}")
    results = {t: report(t, pts, 150) for t in MODELS}
    best = min(results, key=lambda t: np.sqrt(np.mean(results[t][1] ** 2)))
    p = results[FIRMWARE_MODEL][0]
    print(f"\nлучшая по невязке: {best}; по точкам — модель прошивки, {FIRMWARE_MODEL}")
    table(p, pts)
    if len(checks):
        print(f"\n«{CHECK_MARK}» под моделью прошивки:")
        err = table(p, checks)
        print(f"  итого {np.sqrt(np.mean(err**2)):.1f} / макс {err.max():.1f} мм")


if __name__ == "__main__":
    main()
