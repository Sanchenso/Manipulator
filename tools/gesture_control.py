"""Управление манипулятором жестами руки через камеру.

Камера (T-Camera S3 по USB как UVC, tools/tcam_uvc) → MediaPipe находит кисть →
отклонение кисти от нейтрали превращается в ДОЛИ СКОРОСТИ суставов → кадры уходят
на ESP32 по UDP тем же путём, что и с геймпада (manipulator/link.py).

Это отдельный скрипт, основной пакет manipulator/ он не меняет.

Правила безопасности, как в остальном проекте:
  - управление по скорости: рука вернулась в нейтраль — «стой»;
  - разрешение движения = ладонь открыта и непрерывно видна `arming_s` секунд,
    пропала из кадра на `lost_s` — разрешение снято, уходят нули;
  - кулак замораживает остальные оси и управляет захватом;
  - камера тише 300 мс — прошивка сама остановит все суставы.

Запуск (из корня проекта):
    .\\.venv\\Scripts\\python.exe tools\\gesture_control.py --dry-run --show
    .\\.venv\\Scripts\\python.exe tools\\gesture_control.py --show

--dry-run ничего не шлёт: только печатает, что было бы отправлено.
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
import urllib.request
from dataclasses import dataclass, field, replace
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks.python.vision import hand_landmarker as hl
from mediapipe.tasks.python.vision.core.vision_task_running_mode import (
    VisionTaskRunningMode as RunningMode,
)

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from manipulator import config as config_loader  # noqa: E402
from manipulator.link import Link  # noqa: E402

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/1/hand_landmarker.task"
)

# Индексы точек кисти MediaPipe.
WRIST = 0
MIDDLE_MCP = 9
FINGER_MCP = (5, 9, 13, 17)
FINGER_TIP = (8, 12, 16, 20)
PALM_POINTS = (0, 5, 9, 13, 17)

CONTROL_HZ = 50.0  # кадры уходят на плату чаще камеры: 15 к/с ниже порога сторожа


@dataclass
class Measurement:
    """Что увидела камера на последнем кадре."""

    stamp: float = 0.0
    seen: bool = False
    x: float = 0.0         # центр ладони, доля ширины кадра (0…1)
    y: float = 0.0         # доля высоты кадра, вниз растёт
    size: float = 0.0      # запястье → основание среднего пальца, в пикселях
    curl: float = 0.0      # средняя «вытянутость» пальцев, см. gesture.yaml
    points: list = field(default_factory=list)  # для рисования


def ensure_model(path: Path) -> Path:
    if path.exists():
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f"Модели нет, скачиваю (~8 МБ): {MODEL_URL}")
    urllib.request.urlretrieve(MODEL_URL, path)
    return path


def _dist(a, b, w: int, h: int) -> float:
    return math.hypot((a.x - b.x) * w, (a.y - b.y) * h)


def measure(landmarks, w: int, h: int) -> Measurement:
    wrist = landmarks[WRIST]
    size = _dist(wrist, landmarks[MIDDLE_MCP], w, h)
    if size < 1e-6:
        return Measurement(seen=False)
    ratios = [
        _dist(wrist, landmarks[tip], w, h) / max(_dist(wrist, landmarks[mcp], w, h), 1e-6)
        for tip, mcp in zip(FINGER_TIP, FINGER_MCP)
    ]
    cx = sum(landmarks[i].x for i in PALM_POINTS) / len(PALM_POINTS)
    cy = sum(landmarks[i].y for i in PALM_POINTS) / len(PALM_POINTS)
    return Measurement(
        seen=True,
        x=cx,
        y=cy,
        size=size,
        curl=sum(ratios) / len(ratios),
        points=[(p.x, p.y) for p in landmarks],
    )


class Vision(threading.Thread):
    """Читает камеру и держит последнее измерение. Не знает про управление."""

    def __init__(self, cfg: dict, model_path: Path, mirror: bool) -> None:
        super().__init__(daemon=True)
        cam = cfg["camera"]
        self.cap = cv2.VideoCapture(int(cam["index"]), cv2.CAP_MSMF)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cam["width"]))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cam["height"]))
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Камера {cam['index']} не открылась. Проверь: подключена ли "
                "T-Camera, включён ли доступ к камерам в Параметрах Windows, "
                "не держит ли её другая программа."
            )
        self.mirror = mirror
        self.lock = threading.Lock()
        self.latest = Measurement()
        self.frame = None
        self.frames = 0
        self.stop_flag = False
        options = hl.HandLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(model_path)),
            running_mode=RunningMode.VIDEO,
            num_hands=1,
        )
        self.detector = hl.HandLandmarker.create_from_options(options)

    def run(self) -> None:
        t0 = time.monotonic()
        while not self.stop_flag:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            if self.mirror:
                frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((time.monotonic() - t0) * 1000)
            result = self.detector.detect_for_video(image, ts_ms)
            if result.hand_landmarks:
                m = measure(result.hand_landmarks[0], w, h)
            else:
                m = Measurement(seen=False)
            m.stamp = time.monotonic()
            with self.lock:
                self.latest = m
                self.frame = frame
                self.frames += 1

    def snapshot(self):
        with self.lock:
            return self.latest, self.frame, self.frames

    def close(self) -> None:
        self.stop_flag = True
        self.join(timeout=1.0)
        self.cap.release()
        self.detector.close()


class OneEuro:
    """Фильтр «one euro»: сильно глушит дрожь при медленном движении и почти
    не запаздывает при быстром (Casiez et al., 2012).

    Частота среза растёт с быстротой сигнала: рука стоит или ползёт —
    срез низкий, шум съедается; рука идёт быстро — срез высокий, отставания нет.
    Для медленных жестов, где дрожь кисти сравнима с самим движением,
    обычный экспоненциальный фильтр такого не умеет.
    """

    def __init__(self, min_cutoff: float, beta: float, d_cutoff: float = 1.0) -> None:
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x = None
        self.dx = 0.0

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * max(cutoff, 1e-6))
        return 1.0 / (1.0 + tau / dt)

    def reset(self, x: float) -> None:
        self.x = x
        self.dx = 0.0

    def __call__(self, x: float, dt: float) -> float:
        if self.x is None or dt <= 0.0:
            self.reset(x)
            return x
        dx = (x - self.x) / dt
        self.dx += self._alpha(self.d_cutoff, dt) * (dx - self.dx)
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        self.x += self._alpha(cutoff, dt) * (x - self.x)
        return self.x


class Gestures:
    """Автомат: измерения → разрешение и доли скорости. Без камеры и сети."""

    IDLE, ARMING, ACTIVE = "IDLE", "ARMING", "ACTIVE"

    def __init__(self, cfg: dict) -> None:
        self.cfg = cfg
        self.state = self.IDLE
        self.neutral = None            # (x, y, size)
        self.palm_since = None
        self.fist = False
        self.fist_candidate_since = None
        self.grip_closed = False
        self.grip_until = 0.0
        self.grip_dir = 0.0
        self.smoothed: dict[str, float] = {}   # сглаженные доли скорости по осям
        self.last_now: float | None = None
        self.filters: dict[str, OneEuro] | None = None   # по кадрам камеры, x / y / ln(size)
        self.filter_stamp = 0.0
        self.filtered = None                             # (x, y, size) после фильтра
        self.goal_target: dict[str, float] = {}          # цели позиционного режима после «липкой» зоны
        self.goal_sent: dict[str, float] = {}            # то, что уходит в кадр (сглажено)
        self.any_position = any(self.axis_mode(n) == "position" for n in cfg["axes"])

    # -- вспомогательное -------------------------------------------------

    def axis_mode(self, name: str) -> str:
        """velocity — «стик от нейтрали», position — рука задаёт положение."""
        mode = self.cfg["axes"][name].get("mode", self.cfg.get("mode", "velocity"))
        if mode not in ("velocity", "position"):
            raise ValueError(f"axes.{name}.mode: неизвестный «{mode}»")
        return mode

    def _goal(self, name: str, m: Measurement) -> float:
        """Положение руки → цель 0…1 (позиционный режим).

        Рамка захвата `position.axes.<имя>.in` превращается в отрезок `out`
        хода сустава / рабочей области. Вне рамки — зажим к краю.
        """
        a = self.cfg["axes"][name]
        p = self.cfg["position"]["axes"][name]
        lo, hi = (float(v) for v in p["in"])
        src = a["source"]
        if src == "x":
            t = (m.x - lo) / max(hi - lo, 1e-6)
        elif src == "y":
            t = ((1.0 - m.y) - lo) / max(hi - lo, 1e-6)   # вверх по кадру = больше
        elif src == "size":
            # Размер кисти обратно пропорционален расстоянию до камеры:
            # по логарифму шкала ближе к равномерной.
            t = math.log(max(m.size, 1e-6) / lo) / max(math.log(hi / lo), 1e-6)
        else:
            raise ValueError(f"axes.{name}.source: неизвестный «{src}»")
        t = max(0.0, min(1.0, t))
        if int(a["sign"]) < 0:
            t = 1.0 - t
        o0, o1 = (float(v) for v in p.get("out", (0.0, 1.0)))
        return o0 + t * (o1 - o0)

    def _goal_step(self, name: str, m: Measurement, dt: float) -> float:
        """Цель оси: «липкая» зона против дрожи, потом сглаживание до частоты цикла."""
        pos = self.cfg["position"]
        g = self._goal(name, m)
        prev = self.goal_target.get(name)
        # У краёв зона не липнет: иначе упор диапазона был бы недостижим.
        if prev is None or abs(g - prev) >= float(pos.get("goal_deadband", 0.0)) \
                or g <= 0.0 or g >= 1.0:
            self.goal_target[name] = g
        target = self.goal_target[name]
        tau = float(pos.get("smooth_s", 0.0))
        cur = self.goal_sent.get(name)
        if cur is None or tau <= 0.0 or dt <= 0.0:
            cur = target
        else:
            cur += (target - cur) * (1.0 - math.exp(-dt / tau))
        self.goal_sent[name] = cur
        return cur

    def _axis(self, name: str, m: Measurement) -> float:
        a = self.cfg["axes"][name]
        x0, y0, s0 = self.neutral
        src = a["source"]
        if src == "x":
            d = m.x - x0
        elif src == "y":
            d = m.y - y0
            d = -d  # вверх по кадру = положительное отклонение
        elif src == "size":
            d = math.log(max(m.size, 1e-6) / max(s0, 1e-6))
        else:
            raise ValueError(f"axes.{name}.source: неизвестный «{src}»")
        dz, full = float(a["deadzone"]), float(a["full_scale"])
        mag = abs(d)
        if mag <= dz:
            return 0.0
        value = min(1.0, (mag - dz) / max(full - dz, 1e-6))
        # Кривая отклика: степень больше 1 сжимает малые отклонения. Дрожь кисти
        # на медленном ходу превращается в ещё меньшую скорость, полная скорость
        # на full_scale остаётся полной.
        value **= float(a.get("expo", self.cfg.get("expo", 1.0)))
        cap = float(a.get("max_ratio", self.cfg["max_ratio"]))
        return math.copysign(value, d) * int(a["sign"]) * cap

    def _update_fist(self, m: Measurement, now: float) -> None:
        f = self.cfg["fist"]
        if self.fist:
            want_fist = m.curl < float(f["open_above"])
        else:
            want_fist = m.curl < float(f["close_below"])
        if want_fist == self.fist:
            self.fist_candidate_since = None
            return
        if self.fist_candidate_since is None:
            self.fist_candidate_since = now
        if now - self.fist_candidate_since >= float(self.cfg["grip"]["debounce_s"]):
            self.fist = want_fist
            self.fist_candidate_since = None
            self._on_fist_change(now)

    def _on_fist_change(self, now: float) -> None:
        if self.state != self.ACTIVE:
            return
        g = self.cfg["grip"]
        closing = self.fist
        if closing == self.grip_closed:
            return
        self.grip_closed = closing
        sign = int(g["close_sign"]) * (1 if closing else -1)
        cap = float(g.get("max_ratio", self.cfg["max_ratio"]))
        self.grip_dir = sign * float(g["ratio"]) * cap
        self.grip_until = now + float(g["travel_s"])

    def _filter_measurement(self, m: Measurement) -> Measurement:
        """Отфильтровать положение кисти. Идёт по КАДРАМ камеры, а не по тикам
        цикла: между кадрами измерение не меняется, и фильтровать его повторно
        значит притворяться, что данных больше, чем есть."""
        # Позиционному режиму нужен фильтр плотнее: дрожь кисти там идёт в цель
        # напрямую, мёртвой зоны вокруг нейтрали нет.
        if self.any_position:
            f = self.cfg["position"].get("filter", {})
        else:
            f = self.cfg.get("filter", {})
        min_cutoff = float(f.get("min_cutoff", 0.0))
        if min_cutoff <= 0.0:
            return m
        beta = float(f.get("beta", 0.0))
        if self.filters is None:
            self.filters = {k: OneEuro(min_cutoff, beta) for k in ("x", "y", "size")}
            self.filters["x"].reset(m.x)
            self.filters["y"].reset(m.y)
            self.filters["size"].reset(math.log(max(m.size, 1e-6)))
            self.filter_stamp = m.stamp
            self.filtered = (m.x, m.y, max(m.size, 1e-6))
        elif m.stamp > self.filter_stamp:
            dt = min(max(m.stamp - self.filter_stamp, 0.005), 0.2)
            self.filter_stamp = m.stamp
            self.filtered = (
                self.filters["x"](m.x, dt),
                self.filters["y"](m.y, dt),
                math.exp(self.filters["size"](math.log(max(m.size, 1e-6)), dt)),
            )
        x, y, size = self.filtered
        return replace(m, x=x, y=y, size=size)

    def _smooth(self, name: str, target: float, dt: float) -> float:
        """Экспоненциальный фильтр доли скорости с постоянной времени smooth_s.

        Камера даёт ~15 кадров/с, и скорость иначе меняется ступеньками
        раз в 66 мс, а шум распознавания идёт в серво напрямую: манипулятор
        едет рывками. Фильтр работает на частоте цикла управления, а не камеры.
        """
        a = self.cfg["axes"][name]
        tau = float(a.get("smooth_s", self.cfg.get("smooth_s", 0.0)))
        prev = self.smoothed.get(name, 0.0)
        if tau <= 0.0 or dt <= 0.0:
            value = target
        else:
            value = prev + (target - prev) * (1.0 - math.exp(-dt / tau))
        self.smoothed[name] = value
        return value

    def _drop(self) -> None:
        self.smoothed = {}
        self.goal_target = {}
        self.goal_sent = {}
        self.last_now = None
        self.filters = None
        self.filtered = None
        self.state = self.IDLE
        self.neutral = None
        self.palm_since = None
        self.fist = False
        self.fist_candidate_since = None
        self.grip_until = 0.0
        self.grip_dir = 0.0

    # -- основной шаг ----------------------------------------------------

    def step(self, m: Measurement, now: float) -> tuple[dict[str, float], dict[str, float], bool]:
        """Вернуть (доли скорости, цели позиционных осей, разрешение)."""
        lost = (not m.seen) or (now - m.stamp > float(self.cfg["lost_s"]))
        if lost:
            self._drop()
            return {}, {}, False

        if self.state == self.IDLE:
            self.state = self.ARMING
            self.palm_since = None

        if self.state == self.ARMING:
            palm_open = m.curl >= float(self.cfg["fist"]["open_above"])
            if not palm_open:
                self.palm_since = None
                return {}, {}, False
            if self.palm_since is None:
                self.palm_since = now
            if now - self.palm_since < float(self.cfg["arming_s"]):
                return {}, {}, False
            self.neutral = (m.x, m.y, m.size)
            self.fist = False
            self.grip_closed = False
            self.state = self.ACTIVE
            return {}, {}, True

        # ACTIVE
        dt = 0.0 if self.last_now is None else min(now - self.last_now, 0.2)
        self.last_now = now
        self._update_fist(m, now)
        commands: dict[str, float] = {}
        goals: dict[str, float] = {}
        if self.fist:
            # Кулак: оси заморожены, работает только захват. Сглаживание
            # сбрасывается в ноль сразу: стоп не должен ползти по фильтру.
            # Позиционные оси держат последнюю цель: прошивка стоит на ней.
            self.smoothed = {}
            self.filters = None   # после кулака положение кисти начинаем с нуля
            goals = {n: v for n, v in self.goal_sent.items()
                     if self.axis_mode(n) == "position"}
        else:
            fm = self._filter_measurement(m)
            # Кулак ещё не засчитан (дебаунс), но пальцы уже пересекли порог:
            # цель замораживаем сразу. Иначе 0.2 с дебаунса цель плывёт за
            # кистью, которая как раз сжимается, и замерзает уже сдвинутой.
            closing = self.fist_candidate_since is not None
            for name in self.cfg["axes"]:
                if self.axis_mode(name) == "position":
                    if closing and name in self.goal_sent:
                        goals[name] = self.goal_sent[name]
                    else:
                        goals[name] = self._goal_step(name, fm, dt)
                else:
                    commands[name] = self._smooth(name, self._axis(name, fm), dt)
        commands["grip"] = self.grip_dir if now < self.grip_until else 0.0
        return commands, goals, True


def capture_box(g: Gestures, w: int, h: int):
    """Рамка захвата позиционных осей в пикселях: (x0, y0, x1, y1) или None."""
    x_rng = y_rng = None
    for name, a in g.cfg["axes"].items():
        if g.axis_mode(name) != "position":
            continue
        rng = tuple(float(v) for v in g.cfg["position"]["axes"][name]["in"])
        if a["source"] == "x":
            x_rng = rng
        elif a["source"] == "y":
            y_rng = rng
    if x_rng is None and y_rng is None:
        return None
    x_rng = x_rng or (0.0, 1.0)
    y_rng = y_rng or (0.0, 1.0)
    # y задан высотой от низа кадра, на экране ось идёт сверху вниз.
    return (int(x_rng[0] * w), int((1.0 - y_rng[1]) * h),
            int(x_rng[1] * w), int((1.0 - y_rng[0]) * h))


def draw(frame, m: Measurement, g: Gestures, sent: dict, goals: dict, enabled: bool):
    h, w = frame.shape[:2]
    for px, py in m.points:
        cv2.circle(frame, (int(px * w), int(py * h)), 3, (0, 255, 0), -1)
    if g.neutral is not None and any(g.axis_mode(n) == "velocity" for n in g.cfg["axes"]):
        nx, ny, _ = g.neutral
        cv2.drawMarker(frame, (int(nx * w), int(ny * h)), (255, 200, 0),
                       cv2.MARKER_CROSS, 24, 2)
    box = capture_box(g, w, h)
    if box is not None:
        cv2.rectangle(frame, box[:2], box[2:], (255, 200, 0), 2)
        if m.seen:
            cv2.drawMarker(frame, (int(m.x * w), int(m.y * h)), (0, 200, 255),
                           cv2.MARKER_CROSS, 16, 2)
    color = (0, 200, 0) if enabled else (0, 0, 255)
    label = f"{g.state}{' FIST' if g.fist else ''}  curl={m.curl:.2f}  size={m.size:.0f}px"
    cv2.putText(frame, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    text = "  ".join([f"{k}={v:+.2f}" for k, v in sent.items() if k not in goals]
                     + [f"{k}=>{v:.2f}" for k, v in goals.items()])
    cv2.putText(frame, text, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return frame


def run_calibration(vision: Vision) -> None:
    """Снять рабочий диапазон руки: водить кистью в комфортных пределах.

    Ничего не отправляет. По выходу (q) печатает отрезки `in` для
    `position.axes` в gesture.yaml — по 2-му и 98-му процентилям, чтобы
    случайный выброс распознавания не растягивал рамку.
    """
    xs: list[float] = []
    hs: list[float] = []
    ss: list[float] = []
    last_stamp = 0.0
    shown = -1
    print("Калибровка: води ладонью по комфортным крайним точкам — влево/вправо, "
          "вверх/вниз, ближе/дальше к камере. q в окне — конец.")
    while True:
        m, frame, frames = vision.snapshot()
        if m.seen and m.stamp > last_stamp:
            last_stamp = m.stamp
            xs.append(m.x)
            hs.append(1.0 - m.y)
            ss.append(m.size)
        if frame is not None and frames != shown:
            shown = frames
            view = frame.copy()
            h, w = view.shape[:2]
            for px, py in m.points:
                cv2.circle(view, (int(px * w), int(py * h)), 3, (0, 255, 0), -1)
            if xs:
                txt = (f"n={len(xs)}  x {min(xs):.2f}..{max(xs):.2f}  "
                       f"h {min(hs):.2f}..{max(hs):.2f}  size {min(ss):.0f}..{max(ss):.0f}")
                cv2.putText(view, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow("gesture", view)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        time.sleep(0.01)

    if len(xs) < 50:
        print("Мало данных (рука почти не была в кадре) — диапазон не предлагаю.")
        return

    def pct(values: list[float], q: float) -> float:
        ordered = sorted(values)
        return ordered[min(len(ordered) - 1, max(0, int(q * (len(ordered) - 1))))]

    print("\nПредлагаемые отрезки для config/gesture.yaml (position.axes):")
    print(f"  base:  {{in: [{pct(xs, 0.02):.2f}, {pct(xs, 0.98):.2f}]}}    # x, доля ширины")
    print(f"  lift:  {{in: [{pct(hs, 0.02):.2f}, {pct(hs, 0.98):.2f}]}}    # высота, доля от низа кадра")
    print(f"  reach: {{in: [{pct(ss, 0.02):.0f}, {pct(ss, 0.98):.0f}]}}    # размер кисти, px")
    print("Рамку лучше брать чуть уже снятой: у самого края кадра рука теряется.")


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Управление манипулятором жестами.")
    p.add_argument("--gesture", default="gesture", help="конфиг жестов (config/<имя>.yaml)")
    p.add_argument("--link", default="link_esp32", help="конфиг Wi-Fi-канала")
    p.add_argument("--dry-run", action="store_true", help="ничего не отправлять, только печатать")
    p.add_argument("--show", action="store_true", help="окно с картинкой и разметкой (q — выход)")
    p.add_argument("--only", nargs="+", choices=("base", "lift", "reach", "grip"),
                   help="пускать в кадр только эти суставы, остальные — ноль "
                        "(проверка направлений по одному)")
    p.add_argument("--max-ratio", type=float,
                   help="переопределить потолок скорости из конфига (0…1); "
                        "в позиционном режиме — потолок, о котором просим прошивку")
    p.add_argument("--mode", choices=("velocity", "position"),
                   help="velocity — стик от нейтрали, position — рука задаёт "
                        "положение (переопределяет `mode` из конфига)")
    p.add_argument("--calibrate", action="store_true",
                   help="снять рабочий диапазон руки и предложить position.axes.*.in; "
                        "ничего не отправляет")
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    cfg = config_loader.load(args.gesture)
    if args.mode is not None:
        cfg["mode"] = args.mode
    if args.max_ratio is not None:
        cap = max(0.0, min(1.0, args.max_ratio))
        cfg["max_ratio"] = cap
        for axis in cfg["axes"].values():
            axis["max_ratio"] = cap
        cfg["grip"]["max_ratio"] = cap
        cfg.setdefault("position", {})["max_ratio"] = cap
    model = ensure_model(ROOT / cfg["model"])

    if args.calibrate:
        try:
            vision = Vision(cfg, model, bool(cfg["camera"]["mirror"]))
        except RuntimeError as exc:
            print(exc)
            return 1
        vision.start()
        try:
            run_calibration(vision)
        except KeyboardInterrupt:
            print("\nОстановлено с клавиатуры.")
        finally:
            vision.close()
            cv2.destroyAllWindows()
        return 0

    link = None
    if not args.dry_run:
        link = Link(config_loader.load(args.link))
        link.open()
        print(f"Канал: UDP {link.target}. Пределы и остановка по молчанию — в прошивке.")
    else:
        print("DRY-RUN: на манипулятор ничего не уходит.")
    if args.only:
        print(f"Только суставы: {', '.join(args.only)}. Остальные держатся нулём.")
    print(f"Потолок скорости: {cfg['max_ratio']:.2f} от максимума.")

    try:
        gestures = Gestures(cfg)
    except (KeyError, ValueError) as exc:
        print(f"Конфиг жестов: {exc!r}")
        return 1
    position_axes = [n for n in cfg["axes"] if gestures.axis_mode(n) == "position"]
    goal_cap = float(cfg.get("position", {}).get("max_ratio", 0.0)) if position_axes else 0.0
    if position_axes:
        print(f"Позиционный режим: {', '.join(position_axes)}; остальные — по скорости. "
              f"Просим у прошивки потолок {goal_cap:.2f} (её собственный не выше "
              "ARM_POS_MAX_RATIO). Первое движение после взвода — выравнивание "
              "на малой скорости. Рука на SW1.")

    try:
        vision = Vision(cfg, model, bool(cfg["camera"]["mirror"]))
    except RuntimeError as exc:
        print(exc)
        return 1
    vision.start()

    print("Покажи открытую ладонь и держи ~"
          f"{cfg['arming_s']} с — движение разрешится. Пропала из кадра — стоп.")
    print("Ctrl+C или q в окне — выход.\n")

    period = 1.0 / CONTROL_HZ
    last_print = 0.0
    shown_frames = -1
    try:
        next_tick = time.monotonic()
        while True:
            now = time.monotonic()
            m, frame, frames = vision.snapshot()
            commands, goals, enabled = gestures.step(m, now)
            if args.only:
                commands = {k: v for k, v in commands.items() if k in args.only}
                goals = {k: v for k, v in goals.items() if k in args.only}
            if link is not None:
                # Кадр версии 2 — только если есть позиционные оси; иначе
                # уходит прежний кадр версии 1, как до 01.10.2026.
                link.send(commands, enabled,
                          goals=goals if position_axes else None, goal_cap=goal_cap)

            if now - last_print > 0.2:
                last_print = now
                shown = "  ".join(
                    f"{k}=>{goals[k]:.2f}" if k in goals else f"{k}={commands.get(k, 0.0):+.2f}"
                    for k in ("base", "lift", "reach", "grip"))
                mark = "ДВИЖ" if enabled else "стоп"
                seen = "рука" if m.seen else "----"
                print(f"\r{gestures.state:6s} {mark} {seen}  {shown}  "
                      f"curl={m.curl:4.2f} кадров={frames}   ", end="", flush=True)

            # Окно рисуем только на новый кадр камеры (~15 в секунду), а не на
            # каждый круг цикла (50): imshow и waitKey на Windows отнимают
            # миллисекунды и растягивают круг управления.
            if args.show and frame is not None and frames != shown_frames:
                shown_frames = frames
                cv2.imshow("gesture", draw(frame.copy(), m, gestures, commands, goals, enabled))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        print("\nОстановлено с клавиатуры.")
    finally:
        vision.close()
        if link is not None:
            link.close()
            print("\nПоследний кадр — нулевой, рука остановлена.")
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
