#!/usr/bin/env python3
"""Поиск жёлтого кубика вживую: картинка с камеры в браузере.

Запускается на Raspberry Pi. Рукой НЕ управляет: показывает подсказки —
куда вести захват, чтобы взять кубик, — и никуда их не шлёт.
    python3 cube_view.py            → http://<адрес Pi>:8090
Камера стоит на захвате, перевёрнута на 180° (docs/pi_camera.md).
"""
import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from libcamera import Transform
from picamera2 import Picamera2

SIZE = (1296, 972)   # весь кадр сенсора; 1080p обрезает края
SCALE = 2            # поиск идёт на уменьшенном кадре
EDGE = 3             # ближе к краю кадра — кубик считается обрезанным

# Похоже ли пятно на кубик. Ширина — в пикселях полного кадра.
WIDTH_MIN, WIDTH_MAX = 50, 1296   # у самых губок кубик занимает почти весь кадр
ASPECT = (0.6, 1.5)  # ширина / высота; у обрезанного кубика не проверяется
FILL_MIN = 0.7       # доля описанного прямоугольника, занятая пятном

# Цель принимается, только если держится подряд и не скачет.
STALE_S = 0.3        # кадр старше — камера считается пропавшей
CONFIRM = 5          # кадров подряд до захвата цели
FORGET = 5           # кадров без цели — захватывать заново
JUMP = 90            # пикселей между кадрами, не больше
GROW = 1.35          # во сколько раз может измениться ширина между кадрами

# Команда базе — доля скорости, как в кадре управления; плюс — вправо (max_us).
# Нижний порог — min_ratio базы из config/gamepad_xbox.yaml: медленнее серва дрожит.
BASE_MIN, BASE_MAX = 0.13, 0.20
STOP_PX, START_PX = 40, 80   # остановиться у центра, тронуться — дальше от него
FULL_PX = 400                # с этого смещения — BASE_MAX

# Где кубик должен быть в кадре, когда захват на правильной высоте. Длины —
# в рёбрах кубика. ОЦЕНКА по записи 28.12.2026 (кубик в губках и отъезд);
# сдвинул камеру на захвате — подобрать заново.
FOCAL = 1284                 # пикселей, OV5647 при ширине кадра 1296
TILT = math.radians(35)      # наклон камеры вниз
ABOVE = 1.3                  # камера выше верхней грани кубика
STOP_Y, START_Y = 40, 70     # точность по высоте, пикселей
NEAR_W = 450                 # с этой ширины вперёд — только выровнявшись
# Вплотную низ кубика выпадает из маски (высота пятна 0.7 ширины), и высоту по нему
# считать нельзя: звало вверх, поверх кубика. Поэтому — по верхнему краю. Замер
# 28.12.2026: четыре удачных подхода прошли на 64…212, неудачные — на 236…470.
TOP_W, TOP_Y = 600, 145      # с какой ширины и на какой строке держать верхний край
# Верхний край кубика, когда он между губками. Замер 28.12.2026: перед сжатием
# 412…478, сжат 540 и 572 (третий захват не читается; на прежней записи 636…844),
# после разжатия 374.
GRIP_Y = (400, 860)

# Цвет кубика: (H 0…179, S, V), от и до. Жёлтый одноцветный кубик, 28.12.2026.
# От картона и рисунков на фоне его отличает в основном яркость (V ≥ 190), поэтому
# нужна лампа, светящая на кубик. Красное (H < 6 и > 172) отброшено: ложные цели.
RANGES = (((6, 45, 190), (24, 255, 255)),)
OPEN = np.ones((5, 5), np.uint8)
CLOSE = np.ones((21, 21), np.uint8)

PAGE = """<!doctype html><html lang="ru"><meta charset="utf-8"><title>Кубик</title>
<style>body{background:#111;color:#eee;font:18px sans-serif;margin:12px}
img{height:78vh;max-width:100%;object-fit:contain;display:block}
#c{font-size:34px;font-weight:bold}#s{margin:4px 0 10px;font-size:18px}</style>
<div id="c">…</div><div id="s"></div><img src="/stream">
<script>setInterval(async()=>{const e=document.getElementById('s'),c=document.getElementById('c');try{
const d=await(await fetch('/stats')).json();
let t=d.found?`Кубик найден: по горизонтали ${d.dx}, по вертикали ${d.dy}, ширина ${d.w}`
+(d.cut?` — обрезан: ${d.cut}`:''):`Кубик не найден, похожих пятен: ${d.seen}`;
c.textContent=d.cmd;
c.style.color=!d.found?'#f66':(d.ratio||d.lift)?'#ff4':'#6f6';
e.textContent=t+` | свет ${d.lux} лк, выдержка ${d.exp_ms} мс, поиск ${d.ms} мс, ${d.fps} к/с`;
e.style.color=d.found?(d.cut?'#fc4':'#6f6'):'#f66'}catch(x){c.textContent='нет связи с Pi';c.style.color='#f66';e.textContent=''}},200)
</script></html>"""


def find_candidates(img):
    """Пятна кадра BGR, похожие на кубик; размеры — в пикселях полного кадра."""
    small = cv2.resize(img, None, fx=1 / SCALE, fy=1 / SCALE,
                       interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in RANGES:
        mask |= cv2.inRange(hsv, low, high)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, OPEN)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, CLOSE)
    height, width = mask.shape
    found = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        # Оболочка, а не само пятно: пересвеченный угол выпадает из маски.
        c = cv2.convexHull(c)
        area = cv2.contourArea(c)
        if min(w, h) * SCALE < WIDTH_MIN or w * SCALE > WIDTH_MAX or area < FILL_MIN * w * h:
            continue
        sides = (("слева", x <= EDGE), ("сверху", y <= EDGE),
                 ("справа", x + w >= width - EDGE), ("снизу", y + h >= height - EDGE))
        cut = ", ".join(name for name, hit in sides if hit)
        if not cut and not ASPECT[0] <= w / h <= ASPECT[1]:
            continue
        m = cv2.moments(c)
        found.append({"contour": c * SCALE, "cut": cut,
                      "x": x * SCALE, "y": y * SCALE, "w": w * SCALE, "h": h * SCALE,
                      "cx": round(m["m10"] / m["m00"] * SCALE),
                      "cy": round(m["m01"] / m["m00"] * SCALE)})
    return found


class Tracker:
    """Держит одну цель; новую принимает после CONFIRM кадров подряд."""

    def __init__(self):
        self.last, self.hits, self.misses, self.locked = None, 0, 0, False

    def _near(self, c):
        p = self.last
        return (abs(c["cx"] - p["cx"]) <= JUMP and abs(c["cy"] - p["cy"]) <= JUMP
                and 1 / GROW <= c["w"] / p["w"] <= GROW)

    def update(self, candidates):
        """Подтверждённая цель ЭТОГО кадра или None."""
        if self.last is not None:
            near = [c for c in candidates if self._near(c)]
            if near:
                self.last = min(near, key=lambda c: abs(c["cx"] - self.last["cx"])
                                + abs(c["cy"] - self.last["cy"]))
                self.hits, self.misses = self.hits + 1, 0
                self.locked = self.locked or self.hits >= CONFIRM
                return self.last if self.hits >= CONFIRM else None
            # Пропуск: счёт подряд идущих кадров — заново, иначе на краю
            # кадра цель мигала бы «есть — нет», а рука дёргалась.
            self.hits, self.misses = 0, self.misses + 1
            if self.locked and self.misses < FORGET:
                return None
        # Захватывать с нуля — с самого крупного и не обрезанного.
        self.last = max(candidates, key=lambda c: (not c["cut"], c["w"]), default=None)
        self.hits, self.misses, self.locked = int(self.last is not None), 0, False
        return None


def aim_y(down, distance):
    """Строка кадра для точки ниже камеры на down и впереди на distance."""
    return SIZE[1] / 2 + FOCAL * math.tan(math.atan2(down, distance) - TILT)


def height_error(cube):
    """На сколько пикселей кубик ниже нужного места; None — судить не по чему."""
    if "слева" in cube["cut"] or "справа" in cube["cut"]:
        return None                 # ширина обрезана — расстояние неизвестно
    if cube["w"] >= TOP_W and "сверху" not in cube["cut"]:
        return cube["y"] - TOP_Y
    distance = FOCAL / cube["w"]    # до передней грани
    if "снизу" not in cube["cut"]:
        return cube["y"] + cube["h"] - aim_y(ABOVE + 1, distance)
    if "сверху" not in cube["cut"]:
        return cube["y"] - aim_y(ABOVE, distance + 1)
    return None


class Advice:
    """Подсказки по трём осям. Цели в кадре нет — стоп сразу, без додумывания."""

    def __init__(self):
        self.turning = self.lifting = False

    def update(self, cube):
        """(доля скорости базы, высота −1/0/+1, вперёд 0/1, текст)."""
        if cube is None:
            self.turning = self.lifting = False
            return 0.0, 0, 0, "стоп, кубика нет"
        wide = "слева" in cube["cut"] and "справа" in cube["cut"]
        if (wide or cube["w"] > 1050) and GRIP_Y[0] <= cube["y"] <= GRIP_Y[1]:
            self.turning = self.lifting = False
            return 0.0, 0, 0, "МОЖНО БРАТЬ"
        # Вплотную край кубика уходит из кадра, и центр врёт: базу уже не крутим.
        dx = 0 if wide or cube["w"] > 1000 else cube["cx"] - SIZE[0] // 2
        self.turning = abs(dx) > (STOP_PX if self.turning else START_PX)
        ratio = 0.0
        if self.turning:
            part = min(1.0, max(0.0, (abs(dx) - STOP_PX) / (FULL_PX - STOP_PX)))
            ratio = math.copysign(BASE_MIN + (BASE_MAX - BASE_MIN) * part, dx)
        error = height_error(cube)
        self.lifting = error is not None and abs(error) > (
            STOP_Y if self.lifting else START_Y)
        lift = 0 if not self.lifting else (-1 if error > 0 else 1)
        aligned = not self.turning and not self.lifting
        forward = int(aligned or cube["w"] < NEAR_W)
        words = [("база вправо" if ratio > 0 else "база влево") if ratio else "",
                 {1: "выше", -1: "ниже", 0: ""}[lift], "вперёд" if forward else ""]
        return ratio, lift, forward, " + ".join(w for w in words if w)


class Shared:
    """Последний кадр и цифры: зритель всегда получает свежее, без очереди."""
    cond = threading.Condition()
    jpeg = None
    number = 0
    stats = {}
    time = 0.0          # когда пришёл последний кадр


def capture(cam):
    width, height = SIZE
    fps, last, state = 0.0, time.monotonic(), None
    tracker, advice = Tracker(), Advice()
    while True:
        request = cam.capture_request()
        try:
            img = request.make_array("main")
            meta = request.get_metadata()
        finally:
            request.release()
        t0 = time.perf_counter()
        candidates = find_candidates(img)
        cube = tracker.update(candidates)
        ratio, lift, forward, text = advice.update(cube)
        ms = (time.perf_counter() - t0) * 1000
        now = time.monotonic()
        fps = 0.9 * fps + 0.1 / max(now - last, 1e-3)
        last = now
        stats = {"found": cube is not None, "seen": len(candidates),
                 "cmd": text, "ratio": round(ratio, 2), "lift": lift,
                 "forward": forward, "ms": round(ms, 1), "fps": round(fps, 1),
                 "lux": round(meta.get("Lux", 0)),
                 "exp_ms": round(meta.get("ExposureTime", 0) / 1000)}
        # Крошечный серый кадр: по нему auto_grab.py замечает поднесённую ладонь.
        thumb = cv2.resize(cv2.cvtColor(img[::4, ::4], cv2.COLOR_BGR2GRAY), (16, 12),
                           interpolation=cv2.INTER_AREA).tolist()
        for c in candidates:        # тонким — похожее, но не принятое
            cv2.drawContours(img, [c["contour"]], -1, (0, 200, 255), 1)
        if cube:
            stats.update(dx=cube["cx"] - width // 2, dy=cube["cy"] - height // 2,
                         w=cube["w"], cut=cube["cut"],
                         box=[cube["x"], cube["y"], cube["w"], cube["h"]])
            cv2.drawContours(img, [cube["contour"]], -1, (0, 255, 0), 3)
            cv2.circle(img, (cube["cx"], cube["cy"]), 8, (255, 255, 0), -1)
        cv2.drawMarker(img, (width // 2, height // 2), (255, 255, 255),
                       cv2.MARKER_CROSS, 40, 2)
        if ratio:                   # стрелка — куда поехала бы база
            tip = width // 2 + round(ratio * 1500)
            cv2.arrowedLine(img, (width // 2, 60), (tip, 60), (0, 255, 255), 12,
                            tipLength=0.3)
        if lift:
            cv2.arrowedLine(img, (60, height // 2), (60, height // 2 - lift * 250),
                            (0, 255, 255), 12, tipLength=0.3)
        new_state = (stats["found"], stats.get("cut", ""), text)
        if new_state != state:      # в журнал — только перемены
            print(time.strftime("%H:%M:%S"), json.dumps(stats, ensure_ascii=False),
                  flush=True)
            state = new_state
        stats["thumb"] = thumb      # в журнал не пишем
        jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        with Shared.cond:
            Shared.jpeg, Shared.stats = jpeg, stats
            Shared.number += 1
            Shared.time = time.monotonic()
            Shared.cond.notify_all()


def fresh_stats():
    """Цифры последнего кадра; кадр старый — цели нет: по застывшему не водить."""
    with Shared.cond:
        stats, age = dict(Shared.stats), time.monotonic() - Shared.time
    if age > STALE_S:
        return {"found": False, "seen": 0, "cmd": "СТОП, камера молчит", "ratio": 0.0,
                "lift": 0, "forward": 0, "age": round(age, 1),
                "ms": 0, "fps": 0, "lux": 0, "exp_ms": 0}
    return stats


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            self.reply(PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path == "/stats":
            self.reply(json.dumps(fresh_stats()).encode(), "application/json")
        elif self.path == "/stream":
            self.stream()
        else:
            self.send_error(404)

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
        self.end_headers()
        seen = 0
        try:
            while True:
                with Shared.cond:
                    if not Shared.cond.wait_for(lambda: Shared.number != seen, 5):
                        return
                    jpeg, seen = Shared.jpeg, Shared.number
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass                    # зритель закрыл страницу


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()
    cam = Picamera2()
    # Формат RGB888 у Picamera2 — это порядок байт BGR, как ждёт OpenCV.
    cam.configure(cam.create_video_configuration(
        main={"size": SIZE, "format": "RGB888"},
        transform=Transform(hflip=1, vflip=1),
        controls={"FrameRate": args.fps}))
    cam.start()
    server = ThreadingHTTPServer(("", args.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"http://0.0.0.0:{args.port}", flush=True)
    try:
        capture(cam)
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
