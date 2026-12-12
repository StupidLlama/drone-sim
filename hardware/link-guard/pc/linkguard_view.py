"""PC dev view for the link-loss prototype (Evan's sketch, pages 2 and 6).

Shows, from the controller's USB serial lines:
  * a 3-D map of the room: particles coloured by signal (green / yellow / red, grey = lost),
    drag with the mouse to rotate, mouse wheel to zoom
  * live signal: spare signal (margin) and the forecast, last 40 s
  * the drone's last camera picture ("last seen" once the link is gone)
  * the antenna's best direction from the pilot

Where is the stick? Nothing on it measures position, so the map uses a virtual drone
that the controller's joystick and UP/DOWN buttons fly around the room. The person
holding the stick walks to where the marker is. (Arrow keys + PgUp/PgDn also work.)

The map also PREDICTS: when the virtual drone is heading into a spot that was weak
before, the forecast margin there is sent back to the controller ("F,<dB>"), which
turns yellow / red before you get there. That is the sim's RangeGuard idea.

    python linkguard_view.py --port COM5        # real hardware
    python linkguard_view.py --fake             # no hardware: scripted walk

Keys: H pilot is here   C clear map   S save screenshot   L drone battery low (demo)
      P next TX power   A antenna aiming on/off   Z zero heading   arrows/PgUp/PgDn move
"""
from __future__ import annotations

import argparse
import base64
import io
import math
import os
import queue
import random
import threading
import time
from collections import deque

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

ROOM = (8.0, 6.0, 3.0)      # metres: x (to the far wall), y (left-right), z (up)
VOX = 0.5                   # map cell size, m
SPEED = 1.0                 # m/s at full joystick
LOOKAHEAD = (0.5, 1.0, 1.5, 2.0, 3.0)   # s ahead for the map forecast

DANGER = ["LOW", "MEDIUM", "HIGH", "LOST"]
MODES = ["FLYING", "BACK OFF", "HOVER (lost)", "RETURN (lost)"]
AIM = {0: "TRACK", 1: "SCAN", 2: "FIXED", 9: "no aim board"}
GREEN, YELLOW, RED, GREY = (40, 220, 60), (255, 210, 0), (240, 50, 50), (120, 120, 120)
FIELDS = ["ms", "rssi_dn", "rssi_up", "loss", "margin", "trend", "pred", "ttl", "danger", "bars", "floor",
          "yaw", "pitch", "roll", "best_yaw", "best_pitch", "have", "aim_mode", "behind", "batt", "mode",
          "joy_x", "joy_y", "updown", "txq", "since", "aim_rssi", "pan", "aim_fixed"]


def margin_color(m):
    if m is None:
        return GREY
    return GREEN if m >= 10 else YELLOW if m >= 4 else RED


# ------------------------------------------------------------------ sources
class SerialSource:
    def __init__(self, port: str, baud: int = 921600):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.q: queue.Queue = queue.Queue()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        buf = b""
        while True:
            try:
                chunk = self.ser.read(4096)
            except Exception as e:  # unplugged
                self.q.put(("ERR", str(e)))
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.q.put(("LINE", line.decode("ascii", "replace").strip()))

    def send(self, text: str):
        try:
            self.ser.write((text + "\n").encode())
        except Exception:
            pass


class FakeSource:
    """Scripted walk through a room with a wall at x = 5.5 m, no hardware needed.
    Makes the same T lines the controller sends, plus fake camera pictures."""

    def __init__(self):
        self.q: queue.Queue = queue.Queue()
        self.low = False
        self.forecast = None
        self.forecast_t = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, text: str):
        if text == "L":
            self.low = not self.low
        elif text.startswith("F,"):
            self.forecast, self.forecast_t = float(text[2:]), time.time()

    def _run(self):
        rnd = random.Random(3)
        pilot = (1.0, 3.0, 1.2)
        pos = list(pilot)
        script = [(4, (1, 0, 0)), (3, (0, 0.6, 0)), (5, (1, 0, 0)), (4, (0, 0, 0)), (6, (-1, 0, 0)),
                  (3, (0, -1, 0.3)), (6, (1, 0.1, 0)), (4, (0, 0, 0)), (8, (-1, 0, -0.2))]
        t0 = time.time()
        level, hist, shadow, batt, img_id, lost_since = None, deque(maxlen=80), 0.0, 100.0, 0, None
        step, k = 0, 0
        seg_end = script[0][0]
        while True:
            t = time.time() - t0
            if t > seg_end:
                step = (step + 1) % len(script)
                seg_end = t + script[step][0]
            jx, jy, ud = script[step][1]
            pos[0] = min(max(pos[0] + jx * SPEED * 0.1, 0.2), ROOM[0] - 0.2)
            pos[1] = min(max(pos[1] + jy * SPEED * 0.1, 0.2), ROOM[1] - 0.2)
            pos[2] = min(max(pos[2] + ud * 0.5 * 0.1, 0.3), ROOM[2] - 0.2)
            d = max(math.dist(pos, pilot), 1.0)
            shadow = 0.95 * shadow + 0.3 * rnd.gauss(0, 1)
            wall = 14.0 if pos[0] > 5.5 else 0.0
            rssi = -52 - 25 * math.log10(d) - wall + shadow + rnd.gauss(0, 1.5)
            floor = -90.0
            m = rssi - floor
            lost = m < 1.0
            if not lost:
                level = m if level is None else level + 0.3 * (m - level)
                hist.append(level)
            trend = (hist[-1] - hist[0]) / (len(hist) * 0.1) if len(hist) > 10 else 0.0
            pred = level + max(min(trend, 0) * 5, -6) if level is not None else 0
            if self.forecast is not None and time.time() - self.forecast_t < 1 and self.forecast < pred:
                pred = self.forecast
            if lost:
                lost_since = lost_since or t
            else:
                lost_since = None
            since = (t - lost_since) if lost_since else 0.05
            if since > 1.0:
                dg = 3
            elif level < 4 or pred < 0:
                dg = 2
            elif level < 10 or pred < 10:
                dg = 1
            else:
                dg = 0
            batt = max(batt - 0.01, 0)
            b = min(batt, 20) if self.low else batt
            mode = (3 if b < 25 else 2) if dg == 3 else (1 if dg == 2 else 0)
            bear = math.degrees(math.atan2(pos[1] - pilot[1], pos[0] - pilot[0]))
            elev = math.degrees(math.atan2(pos[2] - pilot[2], math.hypot(pos[0] - pilot[0], pos[1] - pilot[1])))
            if wall:   # behind the wall the best path is a bounce off the side wall
                bear += 35
            aim_mode = 1 if dg == 3 else 0
            vals = [int(t * 1000), int(rssi), int(rssi + rnd.gauss(0, 1)), 0.0 if dg < 2 else 0.4, level or 0, trend, pred,
                    -1, dg, 4 if level and level > 25 else 3 if level and level > 17 else 2 if level and level > 10 else 1,
                    floor, 0, 0, 0, bear + rnd.gauss(0, 4), elev, 1, aim_mode, 0, int(b), mode,
                    int(-jy * 100), int(jx * 100), int(ud), 8, since, int(rssi), bear, 0]
            self.q.put(("LINE", "T," + ",".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in vals)))
            k += 1
            if k % 20 == 0 and dg < 3:
                img_id += 1
                self.q.put(("IMG", (img_id, fake_picture(pos, img_id))))
            time.sleep(0.1)


def fake_picture(pos, n):
    s = pygame.Surface((160, 120))
    s.fill((70, 90, 120))
    pygame.draw.rect(s, (90, 80, 60), (0, 80, 160, 40))
    x = int(80 + 40 * math.sin(n * 0.7))
    pygame.draw.rect(s, (200, 200, 190), (x - 15, 40, 30, 45))
    pygame.draw.circle(s, (230, 190, 150), (x, 32), 10)
    f = pygame.font.SysFont("consolas", 12)
    s.blit(f.render(f"fake cam #{n}  x={pos[0]:.1f}", True, (255, 255, 255)), (4, 4))
    return s


# ------------------------------------------------------------------ app
class App:
    def __init__(self, src, w=1280, h=720, log_dir="logs"):
        self.src = src
        self.screen = pygame.display.set_mode((w, h))
        pygame.display.set_caption("Link guard - dev view")
        self.font = pygame.font.SysFont("consolas", 14)
        self.big = pygame.font.SysFont("consolas", 26, bold=True)
        self.pilot = [1.0, 3.0, 1.2]
        self.pos = list(self.pilot)
        self.trail: list = []
        self.vox: dict = {}
        self.hist: deque = deque(maxlen=400)
        self.t = None
        self.img = None
        self.img_t = 0.0
        self.az, self.el, self.zoom = -55.0, 28.0, 1.0
        self.drag = None
        self.vel = [0.0, 0.0, 0.0]
        self.forecast = None
        self.last_send = 0.0
        self.info = ""
        os.makedirs(log_dir, exist_ok=True)
        self.log = open(os.path.join(log_dir, time.strftime("session-%Y%m%d-%H%M%S.csv")), "w")
        self.log.write("pc_time,x,y,z," + ",".join(FIELDS) + "\n")
        self.jitter = {}

    # ---------------- data in
    def on_line(self, line: str):
        if line.startswith("T,"):
            parts = line[2:].split(",")
            if len(parts) < len(FIELDS):
                return
            try:
                v = dict(zip(FIELDS, (float(p) for p in parts)))
            except ValueError:
                return
            self.on_t(v)
        elif line.startswith("I,"):
            try:
                _, iid, n, b64 = line.split(",", 3)
                data = base64.b64decode(b64)
                self.img = pygame.image.load(io.BytesIO(data), "cam.jpg").convert()
                self.img_t = time.time()
            except Exception as e:  # a broken picture: keep the last good one
                self.info = f"bad picture: {e}"
        elif line.startswith("#"):
            self.info = line[1:].strip()

    def on_t(self, v):
        now = time.time()
        dt = 0.1 if self.t is None else min(now - self.t, 0.5)
        # joystick: forward = +x (toward the far wall), right = -y
        self.t = now
        self.cur = v
        mode = int(v["mode"])
        if mode == 3 and self.trail:      # RETURN: fly back along the breadcrumbs to the pilot's spot
            goal = self.trail[-1]
            if math.dist(goal, self.pos) < 0.3:
                self.trail.pop()
            else:
                self.move_toward(goal, dt)
        elif mode == 3:
            self.move_toward(self.pilot, dt)
        elif mode == 2:                   # HOVER: stay put
            pass
        else:
            self.vel = [v["joy_y"] / 100 * SPEED, -v["joy_x"] / 100 * SPEED, v["updown"] * 0.5]
            self.step_pos(dt)
        # map: margin at this spot
        key = tuple(int(c // VOX) for c in self.pos)
        cell = self.vox.setdefault(key, [None, 0, 0])
        if int(v["danger"]) == 3:
            cell[2] += 1
        else:
            cell[0] = v["margin"] if cell[0] is None else cell[0] + 0.3 * (v["margin"] - cell[0])
            cell[1] += 1
        # breadcrumbs: good spots every 0.5 m
        if int(v["danger"]) <= 1 and (not self.trail or math.dist(self.trail[-1], self.pos) > 0.5):
            self.trail.append(tuple(self.pos))
        self.hist.append((now, v["margin"] if v["danger"] < 3 else None, v["pred"], int(v["danger"])))
        self.forecast = self.map_forecast()
        if self.forecast is not None and now - self.last_send > 0.2:
            self.src.send(f"F,{self.forecast:.1f}")
            self.last_send = now
        self.log.write(f"{now:.2f},{self.pos[0]:.2f},{self.pos[1]:.2f},{self.pos[2]:.2f},"
                       + ",".join(f"{v[f]:g}" for f in FIELDS) + "\n")

    def step_pos(self, dt):
        for i in range(3):
            self.pos[i] = min(max(self.pos[i] + self.vel[i] * dt, 0.1), ROOM[i] - 0.1)

    def move_toward(self, goal, dt):
        d = math.dist(goal, self.pos)
        if d < 1e-3:
            return
        s = min(1.0 * dt, d)
        self.vel = [(g - p) / d * 1.0 for g, p in zip(goal, self.pos)]
        self.pos = [p + (g - p) / d * s for g, p in zip(goal, self.pos)]

    def map_forecast(self):
        """Lowest margin the map knows along where the drone is heading."""
        if math.hypot(*self.vel) < 0.1:
            return None
        worst = None
        for la in LOOKAHEAD:
            p = [min(max(self.pos[i] + self.vel[i] * la, 0), ROOM[i] - 0.01) for i in range(3)]
            cell = self.vox.get(tuple(int(c // VOX) for c in p))
            if not cell:
                continue
            m = -5.0 if cell[2] > cell[1] else cell[0] if cell[1] >= 3 else None
            if m is not None and (worst is None or m < worst):
                worst = m
        return worst

    # ---------------- drawing
    def project(self, p, cx, cy, scale):
        x, y, z = p[0] - ROOM[0] / 2, p[1] - ROOM[1] / 2, p[2] - ROOM[2] / 2
        a, e = math.radians(self.az), math.radians(self.el)
        x1 = x * math.cos(a) - y * math.sin(a)
        y1 = x * math.sin(a) + y * math.cos(a)
        z2 = z * math.cos(e) - y1 * math.sin(e)
        depth = y1 * math.cos(e) + z * math.sin(e)
        f = 14.0 / (14.0 + depth)
        return int(cx + x1 * scale * f), int(cy - z2 * scale * f), depth

    def draw_map(self, rect):
        s = self.screen
        s.set_clip(rect)
        pygame.draw.rect(s, (12, 14, 20), rect)
        cx, cy, sc = rect.centerx, rect.centery + 20, 70 * self.zoom
        P = lambda p: self.project(p, cx, cy, sc)[:2]
        X, Y, Z = ROOM
        corners = [(x, y, z) for x in (0, X) for y in (0, Y) for z in (0, Z)]
        for i, a in enumerate(corners):
            for b in corners[i + 1:]:
                if sum(1 for u, w in zip(a, b) if u != w) == 1:
                    pygame.draw.line(s, (70, 70, 90), P(a), P(b), 1)
        for gx in range(int(X) + 1):   # floor grid
            pygame.draw.line(s, (30, 32, 44), P((gx, 0, 0)), P((gx, Y, 0)))
        for gy in range(int(Y) + 1):
            pygame.draw.line(s, (30, 32, 44), P((0, gy, 0)), P((X, gy, 0)))
        # particles (far first)
        pts = []
        for key, (m, n, lost) in self.vox.items():
            col = GREY if lost > n else margin_color(m)
            jit = self.jitter.get(key)
            if jit is None:
                r = random.Random(hash(key))
                jit = [(r.random(), r.random(), r.random()) for _ in range(7)]
                self.jitter[key] = jit
            for j in jit:
                p = ((key[0] + j[0]) * VOX, (key[1] + j[1]) * VOX, (key[2] + j[2]) * VOX)
                sx, sy, d = self.project(p, cx, cy, sc)
                pts.append((d, sx, sy, col))
        pts.sort(reverse=True)
        for d, sx, sy, col in pts:
            pygame.draw.circle(s, col, (sx, sy), 2)
        # trail, pilot, drone, forecast, antenna direction
        if len(self.trail) > 1:
            pygame.draw.lines(s, (90, 90, 200), False, [P(p) for p in self.trail[-200:]], 1)
        pygame.draw.circle(s, (80, 160, 255), P(self.pilot), 8)
        s.blit(self.font.render("pilot", True, (80, 160, 255)), (P(self.pilot)[0] + 10, P(self.pilot)[1] - 8))
        v = getattr(self, "cur", None)
        if v and v["have"] > 0:
            yaw = math.radians(v["best_yaw"])
            pit = math.radians(v["best_pitch"])
            tip = (self.pilot[0] + 2.0 * math.cos(pit) * math.cos(yaw), self.pilot[1] + 2.0 * math.cos(pit) * math.sin(yaw),
                   self.pilot[2] + 2.0 * math.sin(pit))
            pygame.draw.line(s, (255, 140, 0), P(self.pilot), P(tip), 3)
        if self.forecast is not None:
            ahead = [self.pos[i] + self.vel[i] * LOOKAHEAD[-1] for i in range(3)]
            pygame.draw.line(s, margin_color(self.forecast), P(self.pos), P(ahead), 2)
        dc = (255, 255, 255) if not v else [GREEN, YELLOW, RED, GREY][int(v["danger"])]
        pygame.draw.circle(s, dc, P(self.pos), 9, 3)
        pygame.draw.line(s, (60, 60, 60), P(self.pos), P((self.pos[0], self.pos[1], 0)), 1)
        s.blit(self.font.render("drag: rotate   wheel: zoom   H: pilot here   C: clear", True, (120, 120, 140)),
               (rect.x + 10, rect.bottom - 24))
        s.blit(self.big.render("signal map", True, (200, 200, 210)), (rect.x + 10, rect.y + 8))
        s.set_clip(None)

    def draw_graph(self, rect):
        s = self.screen
        pygame.draw.rect(s, (18, 18, 24), rect)
        if not self.hist:
            return
        now = time.time()
        span, lo, hi = 40.0, -5.0, 40.0
        X = lambda t: rect.x + rect.w - (now - t) / span * rect.w
        Yv = lambda m: rect.bottom - (min(max(m, lo), hi) - lo) / (hi - lo) * rect.h
        prev = None
        for t, m, p, d in self.hist:   # background by danger
            x = X(t)
            if prev is not None and x > rect.x:
                col = [(20, 50, 25), (60, 50, 10), (70, 15, 15), (40, 40, 40)][d]
                pygame.draw.rect(s, col, (prev, rect.y, max(x - prev, 1) + 1, rect.h))
            prev = x
        for line_db, col in ((10, YELLOW), (4, RED)):
            pygame.draw.line(s, col, (rect.x, Yv(line_db)), (rect.right, Yv(line_db)), 1)
        for idx, col, wdt in ((2, (170, 170, 255), 1), (1, (255, 255, 255), 2)):
            pts = [(X(h[0]), Yv(h[idx])) for h in self.hist if h[idx] is not None and X(h[0]) >= rect.x]
            if len(pts) > 1:
                pygame.draw.lines(s, col, False, pts, wdt)
        s.blit(self.font.render("spare signal (white), forecast (blue), dB, 40 s", True, (200, 200, 200)), (rect.x + 6, rect.y + 4))

    def draw_status(self, rect):
        s = self.screen
        pygame.draw.rect(s, (18, 18, 24), rect)
        v = getattr(self, "cur", None)
        if not v:
            s.blit(self.big.render("waiting for the controller...", True, (200, 200, 200)), (rect.x + 10, rect.y + 10))
            return
        d = int(v["danger"])
        col = [GREEN, YELLOW, RED, GREY][d]
        s.blit(self.big.render(f"{DANGER[d]}", True, col), (rect.x + 10, rect.y + 6))
        txt = "--" if d == 3 else f"{v['margin']:+.0f} dB"
        s.blit(self.big.render(txt, True, (255, 255, 255)), (rect.x + 170, rect.y + 6))
        fc = "" if self.forecast is None else f"  map ahead {self.forecast:+.0f}"
        lines = [
            f"ctrl hears {int(v['rssi_dn'])}  drone hears {int(v['rssi_up'])} dBm  loss {v['loss'] * 100:.0f}%",
            f"trend {v['trend']:+.1f} dB/s  forecast {v['pred']:+.0f} dB{fc}",
            f"drone {MODES[int(v['mode'])] if 0 <= v['mode'] < 4 else '?'}   battery {int(v['batt'])}%   TX {v['txq'] / 4:.1f} dBm",
            f"antenna {AIM.get(int(v['aim_mode']), '?')}  pan {v['pan']:+.0f}  best {v['best_yaw']:+.0f}/{v['best_pitch']:+.0f} deg"
            + ("  (out of reach)" if v["behind"] else ""),
        ]
        for i, l in enumerate(lines):
            s.blit(self.font.render(l, True, (210, 210, 210)), (rect.x + 10, rect.y + 44 + i * 22))
        if self.info:
            s.blit(self.font.render(self.info[:60], True, (130, 130, 150)), (rect.x + 10, rect.bottom - 22))

    def draw_camera(self, rect):
        s = self.screen
        pygame.draw.rect(s, (10, 10, 12), rect)
        s.blit(self.font.render("drone camera (last picture)", True, (200, 200, 200)), (rect.x + 6, rect.y + 4))
        if self.img is None:
            s.blit(self.font.render("no picture yet", True, (120, 120, 120)), (rect.x + 10, rect.y + 40))
            return
        w = rect.w - 20
        h = int(w * self.img.get_height() / self.img.get_width())
        h = min(h, rect.h - 40)
        img = pygame.transform.smoothscale(self.img, (int(h * self.img.get_width() / self.img.get_height()), h))
        v = getattr(self, "cur", None)
        lost = v is not None and int(v["danger"]) == 3
        if lost:
            img.set_alpha(150)
        s.blit(img, (rect.x + 10, rect.y + 28))
        age = time.time() - self.img_t
        if lost:
            s.blit(self.big.render(f"LAST SEEN {age:.0f} s ago", True, RED), (rect.x + 20, rect.y + 40))

    def run(self, seconds=None, screenshot=None):
        clock = pygame.time.Clock()
        t_end = time.time() + seconds if seconds else None
        kb = [0.0, 0.0, 0.0]
        while True:
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    return
                if e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
                    self.drag = e.pos
                if e.type == pygame.MOUSEBUTTONUP and e.button == 1:
                    self.drag = None
                if e.type == pygame.MOUSEMOTION and self.drag:
                    self.az += (e.pos[0] - self.drag[0]) * 0.4
                    self.el = min(max(self.el + (e.pos[1] - self.drag[1]) * 0.3, -10), 89)
                    self.drag = e.pos
                if e.type == pygame.MOUSEWHEEL:
                    self.zoom = min(max(self.zoom * (1.1 ** e.y), 0.4), 3)
                if e.type == pygame.KEYDOWN:
                    k = e.key
                    if k == pygame.K_h:
                        self.pilot = list(self.pos)
                    elif k == pygame.K_c:
                        self.vox.clear(); self.trail.clear()
                    elif k == pygame.K_s:
                        pygame.image.save(self.screen, time.strftime("logs/view-%H%M%S.png"))
                    elif k in (pygame.K_l, pygame.K_p, pygame.K_a, pygame.K_z):
                        self.src.send(pygame.key.name(k).upper())
            keys = pygame.key.get_pressed()
            kb = [(keys[pygame.K_UP] - keys[pygame.K_DOWN]), (keys[pygame.K_LEFT] - keys[pygame.K_RIGHT]),
                  (keys[pygame.K_PAGEUP] - keys[pygame.K_PAGEDOWN]) * 0.5]
            if any(kb):
                self.vel = [k * SPEED for k in kb]
                self.step_pos(1 / 30)
            while True:
                try:
                    kind, val = self.src.q.get_nowait()
                except queue.Empty:
                    break
                if kind == "LINE":
                    self.on_line(val)
                elif kind == "IMG":
                    self.img, self.img_t = val[1], time.time()
                elif kind == "ERR":
                    self.info = "serial: " + val
            W, H = self.screen.get_size()
            self.draw_map(pygame.Rect(0, 0, 760, H))
            self.draw_graph(pygame.Rect(770, 10, W - 780, 190))
            self.draw_status(pygame.Rect(770, 210, W - 780, 160))
            self.draw_camera(pygame.Rect(770, 380, W - 780, H - 390))
            pygame.display.flip()
            clock.tick(30)
            if t_end and time.time() > t_end:
                if screenshot:
                    pygame.image.save(self.screen, screenshot)
                return


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="controller's COM port, e.g. COM5")
    ap.add_argument("--fake", action="store_true", help="no hardware: scripted walk")
    ap.add_argument("--seconds", type=float, help="quit after this long (tests)")
    ap.add_argument("--screenshot", help="save a PNG when quitting (with --seconds)")
    a = ap.parse_args()
    pygame.init()
    if a.fake or not a.port:
        if not a.fake:
            print("no --port given: running the fake walk (use --port COM5 for the real controller)")
        src = FakeSource()
    else:
        src = SerialSource(a.port)
    App(src).run(a.seconds, a.screenshot)
    pygame.quit()


if __name__ == "__main__":
    main()
