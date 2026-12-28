"""Автомат: найти кубик, взять, отвезти вправо, отдать в руку.

ДВИГАЕТ МАНИПУЛЯТОР. Камера — подсказки с Pi, рука — Maestro по USB.
ПРОБЕЛ в окне программы — старт, ещё раз ПРОБЕЛ — пауза. Останавливают ещё
любая клавиша ручного ведения, потеря фокуса окном и замолчавшая камера.
Аппаратный стоп — SW1. Пределы и область lift/reach — из manipulator/arm.py.

    .venv/Scripts/python.exe tools/auto_grab.py
    .venv/Scripts/python.exe tools/auto_grab.py --dry-run    # Maestro не открывать

Нужно: на Pi работает tools/pi/cube_view.py; Maestro в USB Dual Port; ESP32
отключена. Настройки — config/auto_grab.yaml.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import threading
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from manipulator import config as config_loader  # noqa: E402
from manipulator.arm import LOOP_HZ, MAX_DT_S, Arm  # noqa: E402
from manipulator.maestro import Maestro, MaestroError  # noqa: E402

FOCAL, MIDDLE = 1284, (648, 486)    # как в tools/pi/cube_view.py, кадр 1296×972


class Camera:
    """Последний ответ /stats. Молчание видно по времени ответа."""

    def __init__(self, url: str) -> None:
        self.url = url + "/stats"
        self.sample: dict | None = None
        self.time = -1e9
        # Прокси и VPN системы к Pi в домашней сети не нужны.
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while True:
            asked = time.perf_counter()
            try:
                with self.opener.open(self.url, timeout=0.5) as reply:
                    data = json.loads(reply.read())
                if "age" not in data:       # age ставит Pi, когда кадр застыл
                    self.sample, self.time = data, asked
            except (OSError, ValueError):
                pass
            time.sleep(max(0.0, 0.04 - (time.perf_counter() - asked)))


class Pilot:
    """Сценарий: найти кубик, взять, отвезти вправо, отдать в руку.

    Железа и окна не знает — проверяется на модели. Сценарий — генератор:
    каждый yield — доли скорости на один шаг цикла. Не вызывать update() —
    значит поставить на паузу.
    """

    def __init__(self, cfg: dict, arm: Arm) -> None:
        self.cfg, self.arm = cfg, arm
        self.top_z = max(
            arm.kin.forward(lift, reach)[1]
            for lift in range(int(arm.joints["lift"].min_us), int(arm.joints["lift"].max_us) + 1, 8)
            for reach in range(int(arm.joints["reach"].min_us), int(arm.joints["reach"].max_us) + 1, 8)
            if arm.envelope.violation_us(lift, reach) <= 0)
        self.home_r = arm.kin.forward(arm.joints["lift"].home_us, arm.joints["reach"].home_us)[0]
        self.reset()

    def reset(self) -> None:
        self.text, self.phase = "", "ready"
        self.holding = False        # кубик в губках: план не забывать
        self.crooked = False        # взят, но за край
        self.light = 0.0            # свет в последнем верном взгляде на кубик
        self.clock = 0.0            # идёт, только пока автомат работает
        self.script = self._run()

    def update(self, now: float, dt: float, sample: dict | None, sample_time: float) -> dict:
        if self.phase in ("done", "fault"):
            return {}
        if sample is None or now - sample_time > self.cfg["camera_stale_s"]:
            self.text = "СТОП: камера молчит"
            return {}
        self.now, self.sample, self.sample_time = now, sample, sample_time
        self.clock += dt
        self.phase = "run"
        try:
            return next(self.script)
        except StopIteration as end:
            self.phase, self.text = end.value
            self.holding = False
            return {}

    # -- кирпичи --------------------------------------------------------

    def _value(self, axis: str) -> float:
        if axis in ("base", "grip"):
            return self.arm.joints[axis].target_us
        return self.arm.tool_point()[axis == "z"]

    def _move(self, until_found: bool = False, top: float = 0.0, ramp: float = 0.0,
              **goals: float):
        """Ехать сразу по всем осям до абсолютных целей: base и grip — мкс,
        r и z — мм. У цели тормозит, ramp — секунды плавного разгона.
        False — упёрлись, цель недостижима."""
        left = dict(goals)
        best, progress, start = math.inf, self.clock, self.clock
        while True:
            commands, total = {}, 0.0
            for axis, goal in list(left.items()):
                rest = goal - self._value(axis)
                tool = axis in ("r", "z")
                if abs(rest) < (0.7 if tool else 3.0):
                    del left[axis]
                    continue
                slow, fast = self.cfg["speed"]["tool" if tool else axis]
                fast = top or fast
                if ramp:
                    fast = max(slow, fast * min(1.0, (self.clock - start) / ramp))
                speed = max(min(slow, fast) if top else slow, min(fast, abs(rest) * self.cfg["brake_per_s"]))
                name = {"r": "reach", "z": "lift"}.get(axis, axis)
                full = (self.arm.tool_speed_mm_s if tool
                        else self.arm.joints[name].max_speed_us_per_s)
                commands[name] = math.copysign(min(1.0, speed / full), rest)
                total += abs(rest)
            if not left:
                return True
            if total < best - 0.5:
                best, progress = total, self.clock
            elif self.clock - progress > 0.4:
                return False
            if until_found and self.sample["found"]:
                return True
            yield commands

    def _look(self, timeout: float = 0.0):
        """Постоять и набрать кадры подряд с кубиком. Пустой список — кубика нет."""
        start = self.now + self.cfg["settle_s"]
        limit = self.clock + self.cfg["settle_s"] + (timeout or self.cfg["lost_s"])
        seen, last = [], 0.0
        while self.clock < limit:
            if self.sample_time > max(start, last):
                last = self.sample_time
                seen = seen + [self.sample] if self.sample["found"] else []
                if len(seen) >= self.cfg["frames"]:
                    return seen
            yield {}
        return []

    def _watch(self, seconds: float):
        """Постоять и собрать все кадры за это время."""
        limit, frames = self.clock + seconds, {}
        while self.clock < limit or not frames:
            frames[self.sample_time] = self.sample
            yield {}
        return list(frames.values())

    # -- сценарий -------------------------------------------------------

    def _run(self):
        cfg = self.cfg
        self.text = "открываю захват, поднимаюсь"
        yield from self._go_high()
        seen = False
        for _ in range(cfg["tries"]):
            if not seen and not (yield from self._find()):
                return "fault", "Кубика нигде не видно"
            result = yield from self._approach()
            if result == "ready":
                result = yield from self._grab()
            if result == "held":
                break
            if result != "lost":
                return "fault", "СТОП: " + result
            self.holding = False
            self.text = "отъезжаю, попробую ещё раз"
            yield from self._move(grip=cfg["grip_open_us"])
            yield from self._move(r=max(self.home_r, self._value("r") - 70))
            yield from self._move(z=self._value("z") + 20)
            seen = yield from self._look()
        else:
            return "fault", "Не получилось взять кубик"

        yield from self._wait_hand()
        self.text = "отпускаю"
        yield from self._move(grip=cfg["grip_open_us"])
        return "done", "ГОТОВО: кубик отдан"

    def _go_high(self):
        """Сначала назад, потом вверх: с малой высоты кубик выше кадра."""
        yield from self._move(r=self.home_r, grip=self.cfg["grip_open_us"])
        yield from self._move(z=self.cfg["search_z_mm"][0])

    def _find(self):
        self.text = "ищу кубик"
        yield from self._go_high()
        if (yield from self._look(0.35)):
            return True
        base = self.arm.joints["base"]
        # Сначала к ближнему краю, потом через весь ход; на второй высоте — обратно.
        ends = [base.min_us, base.max_us]
        ends.sort(key=lambda end: abs(end - base.target_us))
        for z, end in ((None, ends[0]), (None, ends[1]), (self.cfg["search_z_mm"][1], ends[0])):
            if z:
                yield from self._move(z=z)
            while abs(end - base.target_us) > 4:
                gap = end - base.target_us
                step = min(abs(gap), self.cfg["search_step_us"])
                yield from self._move(base=base.target_us + math.copysign(step, gap),
                                      until_found=True)
                if (yield from self._look(0.35)):
                    return True
        return False

    def _where(self, seen: list[dict]) -> tuple[float, float, float | None]:
        """Кубик относительно захвата, мм: вперёд, вправо, на сколько подняться.
        Высота None — верх кубика за кадром, судить не по чему."""
        cfg = self.cfg
        x, y, w, _ = (statistics.median(s["box"][i] for s in seen) for i in range(4))
        depth = FOCAL * cfg["cube_mm"] / w      # вдоль оси камеры, она наклонена
        side = (x + w / 2 - MIDDLE[0]) / FOCAL * depth
        drop = (y - MIDDLE[1]) / FOCAL * depth
        tilt = math.radians(cfg["tilt_deg"])
        ahead = depth * math.cos(tilt) - drop * math.sin(tilt)
        if y <= 3:
            return ahead, side, None
        return ahead, side, cfg["above_mm"] - depth * math.sin(tilt) - drop * math.cos(tilt)

    def _approach(self):
        """Встать перед кубиком, проверить, подъехать и дожать вслепую.
        ready — кубик между губками, lost — потерян, иначе причина остановки."""
        cfg = self.cfg
        close = None        # расстояние с последнего верного взгляда вблизи
        joint = self.arm.joints["base"]
        for _ in range(14):
            seen = yield from self._look()
            r, z, base = self._value("r"), self._value("z"), self._value("base")
            if not seen:
                if close is None:
                    return "lost"
                ahead, side, up = close, 0.0, 0.0       # вблизи теряется всегда
                tol = cfg["side_tol_mm"]
            else:
                self.light = self._light(seen)
                ahead, side, up = self._where(seen)
                # База у своего предела, а кубик ещё дальше: немного простить,
                # больше — сказать человеку, а не крутиться на месте.
                tol = cfg["side_tol_mm"]
                if base > joint.max_us - 5 and side > 0 or base < joint.min_us + 5 and side < 0:
                    tol = cfg["side_limit_mm"]
                    if abs(side) > tol:
                        return ("кубик правее упора, сдвиньте левее" if side > 0
                                else "кубик левее упора, сдвиньте правее")
                cut = seen[-1]["cut"]
                if "слева" in cut or "справа" in cut:
                    if ahead < 45 and close is not None:
                        ahead, side, up = min(ahead, close), 0.0, 0.0
                    elif not ("слева" in cut and "справа" in cut):
                        up = up or 0.0      # ширина обрезана: пока только довернуть
                        turn = math.atan2(side, r + ahead) / cfg["base_rad_per_us"]
                        self.text = "навожусь"
                        yield from self._move(base=base + turn)
                        continue
            if up is None:
                self.text = "поднимаюсь, верх кубика не виден"
                if not (yield from self._move(z=z + 20)):
                    return "кубик слишком высоко"
                continue
            # Издалека на нужной высоте верх кубика выше кадра (0.33 — это строка
            # 65), поэтому сначала едем выше, а опускаемся по мере подъезда.
            spare = lambda left: max(0.0, 0.33 * left - cfg["above_mm"])  # noqa: E731
            aligned = (abs(side) <= tol
                       and abs(up + spare(ahead)) <= cfg["height_tol_mm"])
            if aligned and ahead <= cfg["close_mm"] + 6:
                self.text = "вплотную"
                yield from self._move(z=z + up - cfg["grab_down_mm"])
                yield from self._move(r=r + ahead - cfg["final_mm"], top=cfg["push_mm_s"])
                return "ready"
            goals = {}
            if abs(side) > 1.0:
                goals["base"] = base + math.atan2(side, r + ahead) / cfg["base_rad_per_us"]
            # Ближе stand_mm губки достают до кубика: дальше — только ровно.
            stop = cfg["close_mm"] if aligned else cfg["stand_mm"]
            if ahead > stop + 3:
                goals["r"] = r + ahead - stop
            up += spare(min(ahead, stop))
            if abs(up) > 1.5:
                goals["z"] = z + up
            self.text = f"еду к кубику, осталось {ahead:.0f} мм"
            if not (yield from self._move(**goals)):
                # Высота упёрлась в область — не беда; не достать вылетом — беда.
                if "r" in goals and goals["r"] - self._value("r") > 8:
                    return "до кубика не дотянуться"
            close = cfg["close_mm"] if aligned and stop == cfg["close_mm"] else None
        return "lost"

    def _grab(self):
        """Сжать до конца, приподнять, проверить, увезти вправо, проверить ещё раз.
        held — кубик в губках, lost — остался или выпал, иначе причина остановки."""
        cfg = self.cfg
        self.text, self.holding = "сжимаю", True
        light = max(self.light, self.sample["lux"])
        yield from self._move(grip=cfg["grip_close_us"])
        # Команда дошла до цели раньше, чем сомкнулись губки: дать серве доехать.
        light = max(light, self._light((yield from self._watch(cfg["squeeze_s"]))))
        self.text = "проверяю, взял ли"
        low = self._value("z")
        yield from self._move(z=low + cfg["test_lift_mm"], top=cfg["test_lift_mm_s"])
        if not (yield from self._held(light)):
            return "lost"
        if self.crooked:        # выпадет на повороте: поставить и взять заново
            self.text = "взял криво, ставлю обратно"
            yield from self._move(z=low, top=cfg["test_lift_mm_s"])
            return "lost"
        self.text = "взял, поднимаю"
        if not (yield from self._move(z=self.top_z * cfg["carry_height"])):
            return "не поднять до 2/3 высоты"
        self.text = "везу вправо"
        yield from self._move(base=self.arm.joints["base"].max_us, top=cfg["carry_base"],
                              ramp=cfg["carry_ramp_s"])
        self.text = "проверяю, не выпал ли"
        return "held" if (yield from self._held(light)) else "lost"

    @staticmethod
    def _light(frames: list[dict]) -> float:
        return statistics.median(s["lux"] for s in frames)

    def _held(self, light: float):
        """Кубик в губках? light — оценка света камерой, пока он был перед ней.

        Вплотную поиск кубик то видит, то нет, поэтому одного «не найден» мало:
        пустые губки — это когда нет крупного кубика И упал свет.
        Заодно crooked: кубик виден сбоку или узким — зажат за край."""
        cfg = self.cfg
        yield from self._watch(0.4)         # рука успокоилась, выпавший уже ушёл
        frames = yield from self._watch(0.4)
        # Строка верха ниже 800 — кубик уходит под кадр, то есть падает.
        large = [s for s in frames if s["found"] and s["box"][2] >= cfg["held_w_px"]
                 and s["box"][1] < 800]
        boxes = [s["box"] for s in frames if s["found"]]
        self.crooked = len(boxes) * 3 >= len(frames) and (
            statistics.median(abs(x + w / 2 - MIDDLE[0]) for x, _, w, _ in boxes) > cfg["crooked_px"]
            or statistics.median(b[2] for b in boxes) < cfg["crooked_w_px"])
        return len(large) * 3 >= len(frames) or self._light(frames) >= cfg["held_light"] * light

    def _wait_hand(self):
        """Ладонь перед камерой: большая часть кадра над кубиком изменилась.

        Сравнение — с кадром, снятым сразу после остановки. Убрали руку раньше
        hand_s — отсчёт заново; дрожь доли между двумя порогами его не сбивает.
        """
        cfg = self.cfg
        self.text = "не подносите руку, запоминаю вид"
        frames, last, start = [], 0.0, self.now + 0.8
        while len(frames) < 10:
            if self.sample_time > max(start, last):
                last = self.sample_time
                frames.append(self.sample)
            yield {}
        rows = len(frames[0]["thumb"])
        cube = [s["box"][1] for s in frames if s["found"]]
        free = int(min(cube) / 972 * rows) - 1 if cube else rows * 2 // 3
        free = max(3, min(rows, free))      # строки над кубиком
        empty = [[statistics.median(s["thumb"][y][x] for s in frames)
                  for x in range(len(frames[0]["thumb"][0]))] for y in range(free)]
        since = None
        while True:
            cells = [abs(self.sample["thumb"][y][x] - value) > cfg["hand_diff"]
                     for y, line in enumerate(empty) for x, value in enumerate(line)]
            self.part = sum(cells) / len(cells)
            if self.part < cfg["hand_part" if since is None else "hand_gone"]:
                since, self.text = None, "жду вашу руку"
            else:
                since = self.clock if since is None else since
                left = cfg["hand_s"] - (self.clock - since)
                self.text = f"вижу руку, отпущу через {max(0, left):.1f} с"
                if left <= 0:
                    return
            yield {}


# -- окно и ручное ведение ---------------------------------------------


def manual(keys: set[int], scan) -> dict:
    axis = lambda plus, minus: (plus in keys) - (minus in keys)  # noqa: E731
    commands = {"base": 0.3 * axis(scan.KSCAN_RIGHT, scan.KSCAN_LEFT),
                "lift": 0.4 * axis(scan.KSCAN_UP, scan.KSCAN_DOWN),
                "reach": 0.4 * axis(scan.KSCAN_W, scan.KSCAN_S),
                "grip": 0.4 * axis(scan.KSCAN_Q, scan.KSCAN_E)}
    return {k: v for k, v in commands.items() if v}


def loop(arm: Arm, pilot: Pilot, camera: Camera, cfg: dict, log) -> None:
    import pygame

    pygame.display.init()
    pygame.font.init()
    screen = pygame.display.set_mode((820, 300))
    pygame.display.set_caption("Автозахват")
    big, small = pygame.font.SysFont("arial", 34, True), pygame.font.SysFont("arial", 20)
    keys: set[int] = set()      # по скан-кодам: раскладка клавиатуры не важна
    previous = next_tick = time.perf_counter()
    drawn, note = 0.0, "Пробел — автомат, стрелки и W/S — вручную"
    running = False             # автомат едет; пробел переключает
    while True:
        now = time.perf_counter()
        dt, previous = min(now - previous, MAX_DT_S), now
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return
            if event.type == pygame.WINDOWFOCUSLOST:
                keys.clear()
                running = False     # без фокуса пробел его не остановил бы
            elif event.type == pygame.KEYUP:
                keys.discard(event.scancode)
            elif event.type == pygame.KEYDOWN:
                keys.add(event.scancode)
                if event.scancode == pygame.KSCAN_ESCAPE:
                    return
                if event.scancode == pygame.KSCAN_SPACE:
                    running = not running

        sample, sample_time = camera.sample, camera.time
        by_hand = manual(keys, pygame)
        if by_hand:                 # рука человека важнее автомата
            commands, note, running = by_hand, "вручную", False
            # С кубиком в губках план не забывать: сброс открыл бы захват.
            if not pilot.holding or "grip" in by_hand:
                pilot.reset()
        elif running:
            commands = pilot.update(now, dt, sample, sample_time)
            note = pilot.text
            # Заминку камеры переждать, но после долгой самому не трогаться.
            if pilot.phase in ("done", "fault") or now - sample_time > 2:
                running = False
        else:
            commands = {}
            if pilot.phase in ("done", "fault"):
                pilot.reset()       # следующий пробел начнёт заново
            elif pilot.phase == "run":
                note = "пауза, пробел — продолжить"
        if not commands:
            arm.stop()
        arm.step(commands, dt)
        arm.commit()

        if now - drawn >= 0.1:
            drawn = now
            alive = sample is not None and now - sample_time <= cfg["camera_stale_s"]
            hint = f"{sample['cmd']}, свет {sample['lux']} лк" if alive else "НЕТ СВЯЗИ"
            screen.fill((20, 20, 20))
            rows = [(big, note, (255, 220, 80)), (small, "Камера: " + hint, (230, 230, 230)),
                    (small, arm.status_line(), (230, 230, 230)),
                    (small, "ПРОБЕЛ — старт/пауза.  Esc — выход.  Аварийно — SW1", (160, 160, 160)),
                    (small, "←/→ база  ↑/↓ высота  W/S вылет  Q открыть  E сжать", (160, 160, 160))]
            y = 14
            for font, text, color in rows:
                screen.blit(font.render(text, True, color), (16, y))
                y += font.get_height() + 12
            pygame.display.flip()
            log.write(json.dumps({"t": round(now, 2), "phase": pilot.phase, "note": note,
                                  "cmd": commands, "pose": [round(v, 1) for v in (arm.joints["base"].target_us, *arm.tool_point())],
                                  "grip": round(arm.joints["grip"].target_us),
                                  "cam": sample if alive else None,
                                  "hand": round(getattr(pilot, "part", 0), 2)}, ensure_ascii=False) + "\n")

        next_tick += 1 / LOOP_HZ
        delay = next_tick - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            next_tick = time.perf_counter()


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(description="Автоматический захват кубика")
    parser.add_argument("--dry-run", action="store_true", help="Maestro не открывать")
    args = parser.parse_args()
    cfg = config_loader.load("auto_grab")
    arm_cfg = config_loader.load("arm_sg90")
    port = arm_cfg["controller"]
    maestro = Maestro(port["port"], port["baudrate"], port["timeout_s"])
    log_path = ROOT / "logs" / time.strftime("auto_%Y%m%d_%H%M%S.jsonl")
    log_path.parent.mkdir(exist_ok=True)
    try:
        if not args.dry_run:
            maestro.open()
        arm = Arm.from_config(maestro, arm_cfg, dry_run=args.dry_run)
        arm.sync_from_hardware()
        limits = arm_cfg["maestro_limits"]
        arm.apply_maestro_limits(limits["headroom"], limits["ramp_time_s"])
        with log_path.open("w", encoding="utf-8") as log:
            loop(arm, Pilot(cfg, arm), Camera(cfg["camera_url"]), cfg, log)
    except MaestroError as exc:
        print(f"Maestro: {exc}")
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        maestro.close()
    print(f"Позиция удержана. Лог: {log_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
