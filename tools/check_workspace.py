"""Рабочая область позиционного режима: таблица, проверка, генерация.

Позиционный режим жестов отображает кадр руки на область рабочей точки (r, z)
(ось `reach` → r, ось `lift` → z). Область — не прямоугольник, а «следует
границе»: для каждого r своя вилка z (таблица `KIN_WS` в firmware/main/kin.c,
дубль `workspace.rows` в config/arm_sg90.yaml). Рука внизу кадра — манипулятор
у нижней стенки при любом вылете.

Скрипт считает достижимую область рабочей точки по модели кинематики, ящику
суставов и связанной области lift/reach из config/arm_sg90.yaml и

  по умолчанию  проверяет: таблица в YAML и в kin.c совпадает, и все точки
                отображения (сетка 101×101 по доле руки) лежат внутри
                достижимой области с запасом от стенок;
  --emit        пересчитывает таблицу и печатает её для kin.c и для YAML.

Ничего не двигает и ни с чем не соединяется. Запуск из корня проекта:
    .venv/Scripts/python.exe tools/check_workspace.py
    .venv/Scripts/python.exe tools/check_workspace.py --emit --margin 10
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from manipulator import config as config_loader  # noqa: E402

CELL_MM = 2.0
R_SIZE, Z_SIZE, Z_ORIGIN = 250, 300, -100   # ячеек по r, по z и смещение z, мм
STEP_MM = 10                                # шаг строк таблицы по r


def feasible_grid(cfg: dict) -> np.ndarray:
    """Булева сетка (z, r) достижимых точек рабочей точки."""
    k = cfg["kinematics"]
    margin = float(cfg["safety_margin_us"])
    lift_lo = cfg["joints"]["lift"]["min_us"] + margin
    lift_hi = cfg["joints"]["lift"]["max_us"] - margin
    reach_lo = cfg["joints"]["reach"]["min_us"] + margin
    reach_hi = cfg["joints"]["reach"]["max_us"] - margin
    env = cfg["envelope_lr"]

    def lift_limits(reach: float):
        for p, q in zip(env, env[1:]):
            if p["reach_us"] <= reach <= q["reach_us"]:
                t = (reach - p["reach_us"]) / (q["reach_us"] - p["reach_us"])
                return (p["lift_lo_us"] + t * (q["lift_lo_us"] - p["lift_lo_us"]),
                        p["lift_hi_us"] + t * (q["lift_hi_us"] - p["lift_hi_us"]))
        return None   # вне таблицы область не ограничивает, но и замера нет

    grid = np.zeros((Z_SIZE, R_SIZE), bool)
    for reach in np.arange(reach_lo, reach_hi + 0.5, 1.0):
        limits = lift_limits(reach)
        if limits is None:
            continue
        lifts = np.arange(max(limits[0], lift_lo), min(limits[1], lift_hi) + 0.1, 1.0)
        if lifts.size == 0:
            continue
        a = k["a0_rad"] + k["a1_rad_per_us"] * (lifts - 1500.0)
        b = k["b0_rad"] + k["b2_rad_per_us"] * (reach - 1500.0)
        r = k["r0_mm"] + k["l1_mm"] * np.cos(a) + k["l2_mm"] * math.cos(b)
        z = k["z0_mm"] + k["l1_mm"] * np.sin(a) + k["l2_mm"] * math.sin(b)
        iz = ((z - Z_ORIGIN) / CELL_MM).astype(int)
        ir = (r / CELL_MM).astype(int)
        ok = (iz >= 0) & (iz < Z_SIZE) & (ir >= 0) & (ir < R_SIZE)
        grid[iz[ok], ir[ok]] = True
    return grid


def erode(mask: np.ndarray, cells: int) -> np.ndarray:
    out = mask.copy()
    for di in range(-cells, cells + 1):
        for dj in range(-cells, cells + 1):
            out &= np.roll(np.roll(mask, di, 0), dj, 1)
    return out


def column_span(inner: np.ndarray, col: int):
    """Вилка z (мм) в столбце сетки: (низ, верх) или None. Проверяет сплошность."""
    idx = np.where(inner[:, col])[0]
    if idx.size == 0:
        return None
    if idx.max() - idx.min() + 1 != idx.size:
        raise RuntimeError(f"в столбце r={col * CELL_MM:.0f} мм область не сплошная")
    return Z_ORIGIN + idx.min() * CELL_MM, Z_ORIGIN + (idx.max() + 1) * CELL_MM


def build_table(inner: np.ndarray, r_min: int, r_max: int) -> list[tuple[int, int, int]]:
    """Строки (r, z_низ, z_верх). Вилка строки — пересечение вилок столбцов в окне
    ±STEP/2: между строками интерполяция линейная, и так она не выйдет за область."""
    rows = []
    for r in range(r_min, r_max + 1, STEP_MM):
        lo, hi = -1e9, 1e9
        for col in range(int((r - STEP_MM / 2) / CELL_MM), int((r + STEP_MM / 2) / CELL_MM) + 1):
            span = column_span(inner, col)
            if span is None:
                raise RuntimeError(f"r={r} мм вне области — сузь диапазон r")
            lo, hi = max(lo, span[0]), min(hi, span[1])
        if hi - lo < 20:
            raise RuntimeError(f"r={r} мм: вилка z всего {hi - lo:.0f} мм — сузь диапазон r")
        # Точка ровно на верхнем ребре ячейки уже в следующей, «пустой»: верх - 1 мм.
        rows.append((r, math.ceil(lo), math.floor(hi) - 1))
    return rows


def map_point(rows, r_min: float, r_max: float, u: float, v: float) -> tuple[float, float]:
    """То же, что kin_ws_goal() в прошивке: доли руки (u — вылет, v — высота) → (r, z) мм."""
    r = r_min + u * (r_max - r_min)
    rs = [row[0] for row in rows]
    lo = float(np.interp(r, rs, [row[1] for row in rows]))
    hi = float(np.interp(r, rs, [row[2] for row in rows]))
    return r, lo + v * (hi - lo)


def firmware_table() -> tuple[float, float, list[tuple[float, float, float]]]:
    text = (ROOT / "firmware" / "main" / "kin.c").read_text(encoding="utf-8")
    head = (ROOT / "firmware" / "main" / "kin.h").read_text(encoding="utf-8")
    r_min = float(re.search(r"#define\s+KIN_WS_R_MIN\s+([-\d.]+)f?", head).group(1))
    r_max = float(re.search(r"#define\s+KIN_WS_R_MAX\s+([-\d.]+)f?", head).group(1))
    block = text[text.index("KIN_WS[]"):]
    block = block[:block.index("};")]
    rows = [tuple(float(x) for x in m.groups())
            for m in re.finditer(r"\{\s*([-\d.]+)f,\s*([-\d.]+)f,\s*([-\d.]+)f\s*\}", block)]
    return r_min, r_max, rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--profile", default="arm_sg90")
    ap.add_argument("--margin", type=float, default=10.0, help="запас от стенок, мм")
    ap.add_argument("--r-min", type=int, default=190)
    ap.add_argument("--r-max", type=int, default=310)
    ap.add_argument("--emit", action="store_true", help="напечатать таблицу для kin.c и YAML")
    args = ap.parse_args()

    cfg = config_loader.load(args.profile)
    inner = erode(feasible_grid(cfg), int(round(args.margin / CELL_MM)))

    if args.emit:
        rows = build_table(inner, args.r_min, args.r_max)
        print(f"// kin.h: KIN_WS_R_MIN {args.r_min}.0f, KIN_WS_R_MAX {args.r_max}.0f")
        print("// kin.c, const kin_ws_row_t KIN_WS[]:")
        for r, lo, hi in rows:
            print(f"    {{ {r}.0f, {lo}.0f, {hi}.0f }},")
        print("\n# config/arm_sg90.yaml, workspace:")
        print(f"  r_min_mm: {args.r_min}\n  r_max_mm: {args.r_max}\n  rows:")
        for r, lo, hi in rows:
            print(f"    - {{r_mm: {r}, z_lo_mm: {lo}, z_hi_mm: {hi}}}")
        return 0

    bad = 0
    ws = cfg["workspace"]
    yaml_rows = [(float(x["r_mm"]), float(x["z_lo_mm"]), float(x["z_hi_mm"])) for x in ws["rows"]]
    fw_r_min, fw_r_max, fw_rows = firmware_table()
    same = (abs(float(ws["r_min_mm"]) - fw_r_min) < 1e-6
            and abs(float(ws["r_max_mm"]) - fw_r_max) < 1e-6
            and yaml_rows == fw_rows)
    print(f"YAML и kin.c/kin.h: {'совпадают' if same else 'РАЗОШЛИСЬ'}  "
          f"(r {ws['r_min_mm']}…{ws['r_max_mm']}, строк {len(yaml_rows)})")
    bad += not same

    # Сетка отображения. Точка должна лечь в ячейку области, съеденной на запас.
    out = 0
    for u in np.linspace(0.0, 1.0, 101):
        for v in np.linspace(0.0, 1.0, 101):
            r, z = map_point(fw_rows, fw_r_min, fw_r_max, float(u), float(v))
            iz, ir = int((z - Z_ORIGIN) / CELL_MM), int(r / CELL_MM)
            if not inner[iz, ir]:
                out += 1
    print(f"Точек отображения вне области с запасом {args.margin:g} мм: {out} из {101 * 101}")
    bad += out > 0

    print("r -> вилка z, мм над столом по модели:")
    for r, lo, hi in fw_rows:
        print(f"  r={r:.0f}: z {lo:.0f}…{hi:.0f}  (ход {hi - lo:.0f} мм)")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
