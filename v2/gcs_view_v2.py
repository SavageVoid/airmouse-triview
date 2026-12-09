#!/usr/bin/env python3
"""
GCS side viewer (v2): one dashboard window with the RGB feed, the depth heat map and
live Jetson health. Works on Windows or Linux.

Needs:  ffmpeg on the PATH (the same install that gave you ffplay)
        pip install opencv-python numpy pillow

  python gcs_view_v2.py                 # live dashboard
  python gcs_view_v2.py --demo          # fake video + health, to check the layout
  python gcs_view_v2.py --snapshot a.png --demo   # write one picture and exit

Keys:  Q or Esc = quit    S = save a snapshot PNG    F = full screen
       Tab = move focus between the buttons, Enter or Space = press the focused button
Mouse: the three buttons bottom right do the same as S, F and Q.

Ports (must match jetson_send_v2.py): RGB 5600, HEAT 5602, HEALTH 5700 (all UDP).
Mission Planner and this viewer cannot listen on the same port at once.
"""
import argparse
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque

try:
    import cv2
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont
except ImportError as e:
    sys.exit("Missing a Python package (%s).\nInstall with:  pip install opencv-python numpy pillow" % e)

SDP = """v=0
o=- 0 0 IN IP4 127.0.0.1
s={name}
c=IN IP4 0.0.0.0
t=0 0
m=video {port} RTP/AVP 96
a=rtpmap:96 H264/90000
"""

# ================================================================ THEME =====
# Everything about how the dashboard LOOKS lives in this section. Change a colour,
# size or font here and nothing else needs to move. The layout is computed from the
# window size (see Layout), so the window can be any shape.

# --- colours (all text colours are at least 4.5:1 against the surface they sit on)
BG = (10, 14, 19)            # window background
PANEL = (19, 25, 33)         # cards and panels
PANEL_HI = (28, 37, 48)      # button default fill
VIDEO_BG = (6, 9, 13)        # behind the video, visible as a letterbox
BORDER = (44, 56, 72)        # hairlines and card outlines
BORDER_HI = (78, 95, 117)    # hovered outline
TEXT = (240, 244, 248)       # primary text, values
MUTED = (160, 172, 187)      # secondary text
FAINT = (125, 138, 155)      # tertiary text (never on a button)
ACCENT = (96, 155, 255)      # brand and focus ring only
LEVEL = {"ok": (63, 207, 125),       # healthy
         "warn": (255, 185, 60),     # warning
         "crit": (255, 95, 86),      # critical
         "na": (112, 124, 140)}      # unknown / off
LEVEL_WORD = {"ok": "ALL SYSTEMS OK", "warn": "WARNING", "crit": "CRITICAL"}

# --- font files, first one found wins (Windows, macOS and common Linux names)
FONT_REGULAR = ["Inter-Regular.ttf", "Inter.ttf", "segoeui.ttf", "Roboto-Regular.ttf",
                "NotoSans-Regular.ttf", "Ubuntu-R.ttf", "arial.ttf", "DejaVuSans.ttf"]
FONT_BOLD = ["Inter-Bold.ttf", "Inter-SemiBold.ttf", "segoeuib.ttf", "Roboto-Bold.ttf",
             "NotoSans-Bold.ttf", "Ubuntu-B.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf"]

# --- type scale in px at 100% (scaled with the window, never below MIN_FONT_PX)
SZ_TITLE, SZ_CLOCK, SZ_BADGE = 24, 20, 14
SZ_PANEL_TITLE, SZ_CHIP = 13, 12
SZ_CAPTION, SZ_VALUE, SZ_UNIT, SZ_DETAIL = 12, 36, 15, 13
SZ_STRIP, SZ_BUTTON, SZ_KEYCAP = 13, 13, 11
MIN_FONT_PX = 11

# --- spacing and shape (px at 100%; everything sits on an 8 px grid)
MARGIN, GAP = 24, 16
HEADER_H, TITLE_H, PAD = 64, 40, 10
TILE_H, STRIP_H, FOOT_H = 128, 44, 48
BTN_H, BTN_PAD, BTN_GAP = 30, 14, 8
R_CARD, R_BTN = 10, 8

MIN_W, MIN_H = 1000, 640

_font_cache = {}


def font(size, bold=False):
    size = max(MIN_FONT_PX, int(round(size)))
    key = (size, bold)
    if key in _font_cache:
        return _font_cache[key]
    f = None
    for n in (FONT_BOLD if bold else FONT_REGULAR):
        try:
            f = ImageFont.truetype(n, size)
            break
        except Exception:
            pass
    if f is None:
        try:
            f = ImageFont.load_default(size=size)
        except TypeError:
            f = ImageFont.load_default()
    _font_cache[key] = f
    return f


_measure = ImageDraw.Draw(Image.new("RGB", (4, 4)))


def tw(s, f):
    return _measure.textlength(s, font=f)


class Layout:
    """All rectangles for one window size, in pixels. Rebuilt only on resize."""

    def __init__(self, w, h):
        fs = max(0.85, min(w / 1280.0, h / 800.0, 1.6))
        self.fs = fs
        p = self.p = lambda v: int(round(v * fs))
        m, gap = p(MARGIN), p(GAP)
        self.m, self.gap = m, gap
        self.hdr = p(HEADER_H)
        self.panel_y = self.hdr + p(16)
        need = self.panel_y + p(TITLE_H) + p(150) + gap + p(TILE_H) + gap + p(STRIP_H) + p(FOOT_H)
        self.w, self.h = max(w, MIN_W), max(h, need, MIN_H)
        w, h = self.w, self.h
        self.foot_y = h - p(FOOT_H)
        self.strip_y = self.foot_y - p(STRIP_H)
        self.tile_y = self.strip_y - gap - p(TILE_H)
        self.panel_h = self.tile_y - gap - self.panel_y
        self.panel_w = (w - 2 * m - gap) // 2
        self.tile_w = (w - 2 * m - 5 * gap) / 6.0
        self.title_h, self.pad = p(TITLE_H), p(PAD)
        aw = self.panel_w - 2 * self.pad
        ah = self.panel_h - self.title_h - self.pad
        self.vw = min(aw, ah * 4 // 3)
        self.vh = self.vw * 3 // 4
        self.vx_off, self.vy_off = (aw - self.vw) // 2, (ah - self.vh) // 2
        # buttons, right aligned in the footer
        self.buttons = []
        x = w - m
        for bid, label, key in (("quit", "Quit", "Q"), ("full", "Full screen", "F"),
                                ("snap", "Snapshot", "S")):
            bw = p(BTN_PAD) * 2 + p(16) + p(8) + int(tw(label, self.f(SZ_BUTTON, True))) \
                + p(10) + int(tw(key, self.f(SZ_KEYCAP, True))) + p(14)
            y0 = self.foot_y + (p(FOOT_H) - p(BTN_H)) // 2
            self.buttons.append((bid, label, key, (x - bw, y0, x, y0 + p(BTN_H))))
            x -= bw + p(BTN_GAP)

    def f(self, size, bold=False):
        return font(size * self.fs, bold)

    def panel_x(self, i):
        return self.m + i * (self.panel_w + self.gap)

    def video_box(self, i):
        return (self.panel_x(i) + self.pad + self.vx_off,
                self.panel_y + self.title_h + self.vy_off, self.vw, self.vh)


# --------------------------------------------------------------- streams ----

def read_exact(f, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = f.readinto(view[got:])
        if not k:
            return None
        got += k
    return buf


class Stream(threading.Thread):
    """Runs ffmpeg on an SDP file, keeps the newest decoded frame."""

    def __init__(self, name, port, w, h, tmpdir):
        super().__init__(daemon=True)
        self.name_, self.port, self.w, self.h = name, port, w, h
        self.sdp = os.path.join(tmpdir, name + ".sdp")
        with open(self.sdp, "w") as f:
            f.write(SDP.format(name=name, port=port))
        self.frame, self.t_last, self.fps = None, 0.0, 0.0
        self.proc, self.t_start, self._n, self._t0 = None, 0.0, 0, time.time()
        self.alive = True

    def cmd(self):
        return ["ffmpeg", "-hide_banner", "-loglevel", "error",
                "-fflags", "nobuffer", "-flags", "low_delay",
                "-probesize", "500000", "-analyzeduration", "1000000",
                "-protocol_whitelist", "file,udp,rtp", "-i", self.sdp, "-an",
                "-vf", "scale=%d:%d" % (self.w, self.h), "-pix_fmt", "bgr24",
                "-f", "rawvideo", "-"]

    def run(self):
        n = self.w * self.h * 3
        while self.alive:
            try:
                self.proc = subprocess.Popen(self.cmd(), stdout=subprocess.PIPE,
                                             stderr=subprocess.DEVNULL, bufsize=0)
            except OSError:
                time.sleep(2)
                continue
            self.t_start = time.time()
            while self.alive:
                buf = read_exact(self.proc.stdout, n)
                if buf is None:
                    break
                self.frame = np.frombuffer(buf, np.uint8).reshape(self.h, self.w, 3)
                now = time.time()
                self.t_last = now
                self._n += 1
                if now - self._t0 >= 1:
                    self.fps, self._n, self._t0 = self._n / (now - self._t0), 0, now
            self.stop_proc()
            time.sleep(0.5)

    def stop_proc(self):
        p = self.proc
        if p and p.poll() is None:
            p.kill()

    def watchdog(self):
        """Restart a decoder that went quiet (e.g. the sender was restarted)."""
        now = time.time()
        if self.proc and self.proc.poll() is None and now - max(self.t_last, self.t_start) > 6:
            self.stop_proc()

    def age(self):
        return time.time() - self.t_last if self.t_last else None

    def close(self):
        self.alive = False
        self.stop_proc()


class DemoStream:
    """Synthetic frames so the layout can be checked without a drone."""

    def __init__(self, kind, w, h):
        self.kind, self.w, self.h, self.fps, self.alive = kind, w, h, 15.0, True
        self.frame, self.t_last = None, 0.0

    def update(self):
        t = time.time()
        x, y = np.meshgrid(np.linspace(0, 1, self.w), np.linspace(0, 1, self.h))
        v = (0.5 + 0.5 * np.sin(6 * x + t) * np.cos(4 * y - t * 0.7))
        if self.kind == "rgb":
            img = np.stack([40 + 90 * v, 70 + 110 * (1 - v), 90 + 60 * x], axis=2).astype(np.uint8)
        else:
            img = cv2.applyColorMap((v * 255).astype(np.uint8), cv2.COLORMAP_JET)
        cx = int(self.w * (0.5 + 0.3 * math.sin(t * 0.8)))
        cv2.rectangle(img, (cx - 40, self.h // 2 - 60), (cx + 40, self.h // 2 + 60), (255, 255, 255), 2)
        self.frame, self.t_last = img, t

    def age(self):
        return 0.05

    def watchdog(self):
        pass

    def close(self):
        pass


# ---------------------------------------------------------------- health ----

class HealthRx(threading.Thread):
    """Receives the sender's 1 Hz JSON health report."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = None
        if port:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind(("0.0.0.0", port))
        self.data, self.t_recv, self.src = None, 0.0, None

    def push(self, d, src):
        self.data, self.t_recv, self.src = d, time.time(), src

    def run(self):
        while True:
            try:
                raw, addr = self.sock.recvfrom(65535)
                self.push(json.loads(raw.decode()), addr[0])
            except (ValueError, OSError):
                pass

    def age(self):
        return time.time() - self.t_recv if self.t_recv else None


def demo_health(t0):
    t = time.time() - t0
    wifi_dbm = -48 - 8 * (1 + math.sin(t / 7))
    return {
        "v": 2, "uptime_s": int(t) + 842, "target_fps": 15, "width": 640, "height": 480,
        "fps": 15.0, "frames": 1000, "cam_timeouts": 0, "cam_age_s": 0.05,
        "streams": {"rgb": {"enabled": True, "port": 5600, "alive": True},
                    "heat": {"enabled": True, "port": 5602, "alive": True}},
        "cpu_pct": 24 + 6 * math.sin(t), "cpu_max_core": 41.0, "temp_c": 48.2,
        "ram_used_mb": 3170, "ram_total_mb": 7800,
        "wifi": {"iface": "wlP1p1s0", "signal_dbm": round(wifi_dbm), "tx_mbps": 400.0, "rx_mbps": 360.0},
        "levels": {"cam": "ok", "fps": "ok", "wifi": "ok", "cpu": "ok", "temp": "ok",
                   "ram": "ok", "enc": "ok"},
        "alerts": [], "overall": "ok",
    }


# =============================================================== DRAWING ====
# Pure presentation. Two cached layers keep it cheap: the static layer (rectangles) is
# built only when the window is resized; the text layer is redrawn 4x a second or when
# a button changes state. Video frames are only resized and pasted on top.

def T(d, xy, s, f, fill=TEXT, anchor="la"):
    d.text(xy, s, font=f, fill=fill, anchor=anchor)


def tracked(d, xy, s, f, fill, track):
    """Small-caps style label with letter spacing."""
    x, y = xy
    for ch in s:
        d.text((x, y), ch, font=f, fill=fill, anchor="lm")
        x += tw(ch, f) + track


def mix(c, k, base=PANEL):
    return tuple(int(base[i] + (c[i] - base[i]) * k) for i in range(3))


def card(d, box, r, fill=PANEL, outline=BORDER):
    d.rounded_rectangle(box, radius=r, fill=fill, outline=outline, width=1)


def static_layer(L):
    img = Image.new("RGB", (L.w, L.h), BG)
    d = ImageDraw.Draw(img)
    r = L.p(R_CARD)
    d.line((L.m, L.hdr, L.w - L.m, L.hdr), fill=BORDER)
    for i in range(2):
        x = L.panel_x(i)
        card(d, (x, L.panel_y, x + L.panel_w, L.panel_y + L.panel_h), r)
        d.line((x + 1, L.panel_y + L.title_h, x + L.panel_w - 1, L.panel_y + L.title_h), fill=BORDER)
        d.rectangle((x + L.pad, L.panel_y + L.title_h + L.pad // 2 + 1,
                     x + L.panel_w - L.pad, L.panel_y + L.panel_h - L.pad), fill=VIDEO_BG)
    for i in range(6):
        x = int(L.m + i * (L.tile_w + L.gap))
        card(d, (x, L.tile_y, int(x + L.tile_w), L.tile_y + L.p(TILE_H)), r)
    card(d, (L.m, L.strip_y, L.w - L.m, L.strip_y + L.p(STRIP_H)), r)
    return img


def placeholder(L, msg, sub):
    w, h = L.vw, L.vh
    img = Image.new("RGB", (w, h), VIDEO_BG)
    d = ImageDraw.Draw(img)
    T(d, (w // 2, h // 2 - L.p(6)), msg, L.f(22, True), MUTED, "mm")
    T(d, (w // 2, h // 2 + L.p(24)), sub, L.f(14), FAINT, "mm")
    return np.asarray(img)[:, :, ::-1].copy()


def fmt_up(s):
    s = int(s)
    return "%d:%02d:%02d" % (s // 3600, s % 3600 // 60, s % 60)


def dot(d, cx, cy, r, color):
    d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=color)


# Threshold gauges: (higher_is_worse, lo, hi, warn_at, crit_at). Same limits the sender uses.
def gauge_spec(kind, tgt):
    return {"wifi": (False, -90, -30, -60, -70), "fps": (False, 0, tgt * 1.2, tgt * 0.85, tgt * 0.5),
            "cpu": (True, 0, 100, 75, 90), "temp": (True, 30, 90, 70, 80),
            "ram": (True, 0, 100, 80, 92)}[kind]


def gauge(d, L, x0, x1, yc, spec, value):
    high, lo, hi, warn, crit = spec
    th = L.p(6)
    X = lambda v: x0 + (x1 - x0) * (min(max(v, lo), hi) - lo) / (hi - lo)
    cuts = [lo, warn, crit, hi] if high else [lo, crit, warn, hi]
    names = ["ok", "warn", "crit"] if high else ["crit", "warn", "ok"]
    for k in range(3):
        d.rectangle((X(cuts[k]) + (1 if k else 0), yc - th // 2, X(cuts[k + 1]), yc + th // 2),
                    fill=mix(LEVEL[names[k]], 0.4))
    if value is not None:
        mx = X(value)
        d.rounded_rectangle((mx - L.p(2), yc - th, mx + L.p(2), yc + th), radius=2, fill=TEXT)


def tile(d, L, i, caption, value, unit, detail, level, spec=None, num=None):
    x = int(L.m + i * (L.tile_w + L.gap))
    x1 = int(x + L.tile_w)
    pad = L.p(18)
    y = L.tile_y
    tracked(d, (x + pad, y + L.p(22)), caption, L.f(SZ_CAPTION, True), MUTED, L.p(1))
    dot(d, x1 - pad + L.p(2), y + L.p(22), L.p(4), LEVEL[level])
    fv, fu = L.f(SZ_VALUE, True), L.f(SZ_UNIT)
    base = y + L.p(68)
    T(d, (x + pad, base), value, fv, TEXT if level != "na" else FAINT, "ls")
    if unit:
        T(d, (x + pad + tw(value, fv) + L.p(6), base), unit, fu, MUTED, "ls")
    T(d, (x + pad, y + L.p(88)), detail, L.f(SZ_DETAIL), MUTED, "lm")
    if spec:
        gauge(d, L, x + pad, x1 - pad, y + L.p(TILE_H) - L.p(18), spec, num)


def icon(d, kind, cx, cy, u, color):
    w = max(2, u // 7)
    if kind == "snap":                           # camera
        d.rounded_rectangle((cx - u * 0.5, cy - u * 0.32, cx + u * 0.5, cy + u * 0.42), radius=u * 0.12,
                            outline=color, width=w)
        d.ellipse((cx - u * 0.17, cy - u * 0.07, cx + u * 0.17, cy + u * 0.27), outline=color, width=w)
    elif kind == "full":                         # four corner brackets
        a, b = u * 0.5, u * 0.22
        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = cx + sx * a, cy + sy * a
                d.line((x, y, x - sx * b, y), fill=color, width=w)
                d.line((x, y, x, y - sy * b), fill=color, width=w)
    else:                                        # close
        a = u * 0.38
        d.line((cx - a, cy - a, cx + a, cy + a), fill=color, width=w)
        d.line((cx - a, cy + a, cx + a, cy - a), fill=color, width=w)


def button(d, L, spec, ui, enabled, label_override=None):
    bid, label, key, (x0, y0, x1, y1) = spec
    hover, pressed = ui["hover"] == bid and enabled, ui["pressed"] == bid and enabled
    if not enabled:
        fill, outline, fg, hint = PANEL, BORDER, FAINT, FAINT
    elif pressed:
        fill, outline, fg, hint = BG, ACCENT, TEXT, MUTED
    elif hover:
        fill, outline, fg, hint = (38, 50, 66), BORDER_HI, TEXT, MUTED
    else:
        fill, outline, fg, hint = PANEL_HI, BORDER, TEXT, MUTED
    d.rounded_rectangle((x0, y0, x1, y1), radius=L.p(R_BTN), fill=fill, outline=outline, width=1)
    if ui["focus"] == bid and enabled:           # focus ring, 2 px, outside the button
        g = L.p(3)
        d.rounded_rectangle((x0 - g, y0 - g, x1 + g, y1 + g), radius=L.p(R_BTN) + g,
                            outline=ACCENT, width=2)
    cy = (y0 + y1) // 2
    ix = x0 + L.p(BTN_PAD) + L.p(8)
    if label_override:
        fg = LEVEL["ok"]
    icon(d, bid, ix, cy, L.p(16), fg)
    fl = L.f(SZ_BUTTON, True)
    lx = ix + L.p(8) + L.p(8)
    T(d, (lx, cy), label_override or label, fl, fg, "lm")
    kf = L.f(SZ_KEYCAP, True)
    kx1 = x1 - L.p(BTN_PAD)
    kx0 = kx1 - tw(key, kf) - L.p(10)
    d.rounded_rectangle((kx0, cy - L.p(9), kx1, cy + L.p(9)), radius=L.p(4), outline=mix(hint, 0.6, fill),
                        width=1)
    T(d, ((kx0 + kx1) / 2, cy), key, kf, hint, "mm")


def text_layer(static, L, st):
    img = static.copy()
    d = ImageDraw.Draw(img)
    h, age = st["health"], st["health_age"]
    link_lost = h is not None and age is not None and age > 3
    waiting = h is None
    live = h if (h and not link_lost) else None
    video_on = st["video_on"]
    dash = "\u2014"
    p = L.p

    # ---------------- header
    cy = L.hdr // 2
    ft = L.f(SZ_TITLE, True)
    T(d, (L.m, cy), "AIR MOUSE", ft, ACCENT, "lm")
    x = L.m + tw("AIR MOUSE", ft) + p(14)
    tracked(d, (x, cy + 1), "GROUND CONTROL", L.f(12, True), FAINT, p(1))
    x += sum(tw(c, L.f(12, True)) + p(1) for c in "GROUND CONTROL") + p(28)

    if waiting:
        overall, label, n_alerts = "na", "NO HEALTH DATA", None
    elif link_lost:
        overall, label, n_alerts = "crit", "LINK LOST", 1
    else:
        overall = h.get("overall", "na")
        label, n_alerts = LEVEL_WORD.get(overall, "UNKNOWN"), len(h.get("alerts", []))
    ac = LEVEL["na"] if n_alerts is None else LEVEL["ok"] if n_alerts == 0 else LEVEL["crit"]
    chip = "ALERTS  " + (dash if n_alerts is None else str(n_alerts))
    fc = L.f(SZ_CHIP, True)
    cw = tw(chip, fc) + p(28)
    d.rounded_rectangle((x, cy - p(13), x + cw, cy + p(13)), radius=p(13),
                        fill=mix(ac, 0.14, BG), outline=mix(ac, 0.55, BG))
    dot(d, x + p(13), cy, p(4), ac)
    T(d, (x + p(24), cy), chip, fc, TEXT, "lm")
    x += cw + p(14)
    if waiting:
        msg = ("Video is live but no health data. Copy the new jetson_send_v2.py to the Jetson."
               if video_on else "Waiting for the drone to start sending")
        col = LEVEL["warn"] if video_on else MUTED
    elif link_lost:
        msg, col = "No data from the drone for %.0f s" % age, LEVEL["crit"]
    elif live["alerts"]:
        msg, col = live["alerts"][0] + (" (+%d more)" % (len(live["alerts"]) - 1)
                                       if len(live["alerts"]) > 1 else ""), LEVEL[overall]
    else:
        msg, col = "No active alerts", MUTED
    T(d, (x, cy), msg, L.f(14, True if col != MUTED else False), col, "lm")

    fb = L.f(SZ_BADGE, True)
    bw = tw(label, fb) + p(46)
    bx1 = L.w - L.m
    bx0 = bx1 - bw
    c = LEVEL[overall]
    d.rounded_rectangle((bx0, cy - p(16), bx1, cy + p(16)), radius=p(16),
                        fill=mix(c, 0.16, BG), outline=mix(c, 0.7, BG))
    dot(d, bx0 + p(17), cy, p(5), c)
    T(d, (bx0 + p(31), cy), label, fb, TEXT, "lm")
    T(d, (bx0 - p(22), cy), time.strftime("%H:%M:%S"), L.f(SZ_CLOCK, True), TEXT, "rm")

    # ---------------- panel titles
    for i, (name, key) in enumerate((("RGB CAMERA", "rgb"), ("DEPTH HEAT MAP", "heat"))):
        x0 = L.panel_x(i)
        yc = L.panel_y + L.title_h // 2
        tracked(d, (x0 + p(16), yc), name, L.f(SZ_PANEL_TITLE, True), TEXT, p(1))
        s = st["streams"][key]
        a = s.age()
        off = bool(live and live["streams"].get(key, {}).get("enabled") is False)
        on = a is not None and a < 2 and not off
        lab = ("LIVE  %.0f fps" % s.fps) if on else ("OFF" if off else "NO SIGNAL")
        fch = L.f(SZ_CHIP, True)
        wl = tw(lab, fch)
        bx1 = x0 + L.panel_w - p(14)
        bx0 = bx1 - wl - p(34)
        c = LEVEL["ok"] if on else LEVEL["na"]
        d.rounded_rectangle((bx0, yc - p(12), bx1, yc + p(12)), radius=p(12),
                            fill=mix(c, 0.16), outline=mix(c, 0.6))
        dot(d, bx0 + p(13), yc, p(4), c)
        T(d, (bx0 + p(25), yc), lab, fch, TEXT if on else MUTED, "lm")

    # ---------------- metric tiles
    lv = live["levels"] if live else {}
    lvl = lambda k: lv.get(k, "na")
    wifi = live["wifi"] if live and live.get("wifi") else None
    tgt = live["target_fps"] if live else 15

    def v(x, fmt):
        return dash if x is None else fmt % x
    tile(d, L, 0, "WI-FI SIGNAL", v(wifi and wifi["signal_dbm"], "%.0f"), "dBm",
         ("tx %.0f  /  rx %.0f Mbit/s" % (wifi["tx_mbps"] or 0, wifi["rx_mbps"] or 0)) if wifi
         else "no wireless link", lvl("wifi"), gauge_spec("wifi", tgt), wifi and wifi["signal_dbm"])
    cam_lvl = lvl("fps") if lvl("cam") == "ok" else ("crit" if live else "na")
    tile(d, L, 1, "CAMERA RATE", v(live and live["fps"], "%.1f"), "fps",
         ("target %d  |  stalls %d" % (tgt, live["cam_timeouts"])) if live else "waiting for data",
         cam_lvl, gauge_spec("fps", tgt), live and live["fps"])
    sx = st["streams"]
    fresh = {k: s.fps for k, s in sx.items() if s.age() is not None and s.age() < 2}
    rx_val = min(fresh.values()) if fresh else None
    tile(d, L, 2, "VIDEO RECEIVED", dash if rx_val is None else "%.0f" % rx_val, "fps",
         "RGB %.0f  |  HEAT %.0f" % (fresh.get("rgb", 0), fresh.get("heat", 0)),
         "na" if not live else ("ok" if fresh else "warn"), gauge_spec("fps", tgt), rx_val)
    tile(d, L, 3, "CPU LOAD", v(live and live["cpu_pct"], "%.0f"), "%",
         ("hottest core %.0f%%" % live["cpu_max_core"]) if live and live["cpu_max_core"] is not None
         else "limits 75 / 90 %", lvl("cpu"), gauge_spec("cpu", tgt), live and live["cpu_pct"])
    tile(d, L, 4, "TEMPERATURE", v(live and live["temp_c"], "%.0f"), "\u00b0C",
         "warn 70  |  critical 80", lvl("temp"), gauge_spec("temp", tgt), live and live["temp_c"])
    ram = (100.0 * live["ram_used_mb"] / live["ram_total_mb"]) if live and live["ram_total_mb"] else None
    tile(d, L, 5, "MEMORY", v(ram, "%.0f"), "%",
         ("%.1f of %.1f GB" % (live["ram_used_mb"] / 1024, live["ram_total_mb"] / 1024)) if ram
         else "limits 80 / 92 %", lvl("ram"), gauge_spec("ram", tgt), ram)

    # ---------------- status bar
    s_ = live["streams"] if live else {}

    def enc(k):
        e = s_.get(k)
        if not e:
            return dash, "na"
        if not e["enabled"]:
            return "off", "na"
        return ("running", "ok") if e["alive"] else ("STOPPED", "crit")
    items = [("Camera", ("OK" if lvl("cam") == "ok" else "NO FRAMES") if live else dash, lvl("cam")),
             ("RGB encoder",) + enc("rgb"), ("Heat encoder",) + enc("heat"),
             ("Telemetry", v(age, "%.1f s") if live else dash, "na" if not live else "ok" if age < 2 else "warn"),
             ("Source", st["src"] or dash, "na"), ("Uptime", fmt_up(live["uptime_s"]) if live else dash, "na")]
    fl, fv = L.f(SZ_STRIP - 1), L.f(SZ_STRIP, True)
    widths = [p(16) + tw(a, fl) + p(8) + tw(b, fv) for a, b, _ in items]
    inner = L.w - 2 * L.m - 2 * p(20)
    gap = (inner - sum(widths)) / (len(items) - 1)
    x = L.m + p(20)
    yc = L.strip_y + p(STRIP_H) // 2
    for k, ((a, b, lv_), wd) in enumerate(zip(items, widths)):
        dot(d, x + p(4), yc, p(4), LEVEL[lv_])
        T(d, (x + p(16), yc), a, fl, MUTED, "lm")
        T(d, (x + p(16) + tw(a, fl) + p(8), yc), b, fv, TEXT if lv_ != "na" else MUTED, "lm")
        x += wd + gap
        if k < len(items) - 1:
            d.line((x - gap / 2, yc - p(10), x - gap / 2, yc + p(10)), fill=BORDER)

    # ---------------- footer: version + buttons
    T(d, (L.m, L.foot_y + p(FOOT_H) // 2), "Air Mouse GCS viewer v2", L.f(12), FAINT, "lm")
    for spec in L.buttons:
        bid = spec[0]
        enabled = video_on or bid != "snap"
        lab = "Saved" if bid == "snap" and time.time() < st["ui"]["saved_until"] else None
        button(d, L, spec, st["ui"], enabled, lab)
    return np.asarray(img)[:, :, ::-1].copy()


def compose(text_img, L, st, ph):
    out = text_img.copy()
    for i, key in enumerate(("rgb", "heat")):
        s = st["streams"][key]
        x, y, w, h = L.video_box(i)
        a = s.age()
        hd = st["health"]
        off = hd and hd["streams"].get(key, {}).get("enabled") is False
        if off:
            tile_img = ph["off"]
        elif s.frame is not None and a is not None and a < 2:
            tile_img = cv2.resize(s.frame, (w, h), interpolation=cv2.INTER_LINEAR)
        else:
            tile_img = ph["wait"] if s.frame is None else ph["lost"]
        out[y:y + h, x:x + w] = tile_img
    return out


# ================================================================== MAIN ====

def window_size(title, default):
    try:
        _, _, w, h = cv2.getWindowImageRect(title)
        if w >= 300 and h >= 200:
            return int(w), int(h)
    except Exception:
        pass
    return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rgb-port", type=int, default=5600)
    ap.add_argument("--heat-port", type=int, default=5602)
    ap.add_argument("--health-port", type=int, default=5700)
    ap.add_argument("--width", type=int, default=640, help="must match the sender")
    ap.add_argument("--height", type=int, default=480, help="must match the sender")
    ap.add_argument("--demo", action="store_true", help="fake video and health")
    ap.add_argument("--snapshot", metavar="PNG", help="save one picture and exit")
    ap.add_argument("--size", default="1280x800", help="window/picture size, e.g. 1920x1080")
    args = ap.parse_args()
    try:
        size0 = tuple(int(v) for v in args.size.lower().split("x"))
    except ValueError:
        sys.exit("--size must look like 1280x800")

    tmpdir = tempfile.mkdtemp(prefix="airmouse_")
    if args.demo:
        streams = {"rgb": DemoStream("rgb", args.width, args.height),
                   "heat": DemoStream("heat", args.width, args.height)}
        hrx, t_demo, t_push = HealthRx(None), time.time(), 0.0
        hrx.push(demo_health(t_demo), "192.168.10.20")
    else:
        if not shutil.which("ffmpeg"):
            sys.exit("ffmpeg not found. Install it (Windows: winget install ffmpeg).")
        streams = {"rgb": Stream("RGB", args.rgb_port, args.width, args.height, tmpdir),
                   "heat": Stream("HEAT", args.heat_port, args.width, args.height, tmpdir)}
        try:
            hrx = HealthRx(args.health_port)
        except OSError as e:
            sys.exit("Cannot listen on UDP %d (%s). Is another viewer open?" % (args.health_port, e))
        for s in streams.values():
            s.start()
        hrx.start()

    title = "Air Mouse GCS"
    headless = bool(args.snapshot)
    ui = {"hover": None, "pressed": None, "focus": None, "saved_until": 0.0, "dirty": False,
          "actions": [], "scale": 1.0}
    state = {"L": None}

    def hit(x, y):
        L = state["L"]
        for bid, _, _, (x0, y0, x1, y1) in (L.buttons if L else []):
            if x0 <= x <= x1 and y0 <= y <= y1:
                return bid
        return None

    def on_mouse(event, x, y, flags, _):
        x, y = x * ui["scale"], y * ui["scale"]
        b = hit(x, y)
        if b == "snap" and not state.get("video_on"):
            b = None                                  # disabled buttons ignore the mouse
        if event == cv2.EVENT_MOUSEMOVE and b != ui["hover"]:
            ui["hover"], ui["dirty"] = b, True
        elif event == cv2.EVENT_LBUTTONDOWN:
            ui["pressed"], ui["focus"], ui["dirty"] = b, None, True
        elif event == cv2.EVENT_LBUTTONUP:
            if ui["pressed"] and ui["pressed"] == b:
                ui["actions"].append(b)
            ui["pressed"], ui["dirty"] = None, True

    if not headless:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, *size0)
        cv2.setMouseCallback(title, on_mouse)
    fullscreen, size = False, size0
    L = state["L"] = Layout(*size)
    static, chrome, t_chrome, t_begin = static_layer(L), None, 0.0, time.time()
    ph = None
    try:
        while True:
            now = time.time()
            if not headless:
                ns = window_size(title, size)
                if ns != size:
                    size = ns
                    L = state["L"] = Layout(*ns)
                    static, chrome, ph = static_layer(L), None, None
                ui["scale"] = L.w / float(size[0]) if size[0] else 1.0
            if ph is None:
                ph = {"wait": placeholder(L, "WAITING FOR VIDEO", "start jetson_send_v2.py on the Jetson"),
                      "lost": placeholder(L, "NO SIGNAL", "the stream stopped; reconnecting"),
                      "off": placeholder(L, "HEAT MAP OFF", "not requested at the sender")}
            if args.demo:
                for s in streams.values():
                    s.update()
                if now - t_push >= 1:
                    hrx.push(demo_health(t_demo), "192.168.10.20")
                    t_push = now
            else:
                for s in streams.values():
                    s.watchdog()
            video_on = any(s.age() is not None and s.age() < 2 for s in streams.values())
            state["video_on"] = video_on
            st = {"streams": streams, "health": hrx.data, "health_age": hrx.age(),
                  "src": hrx.src, "video_on": video_on, "ui": ui}
            if args.demo:
                st["health_age"] = 0.4
            if chrome is None or ui["dirty"] or now - t_chrome > 0.25:
                chrome, t_chrome, ui["dirty"] = text_layer(static, L, st), now, False
            frame = compose(chrome, L, st, ph)
            if args.snapshot and now - t_begin > (1.5 if args.demo else 8.0):
                cv2.imwrite(args.snapshot, frame)
                print("saved", args.snapshot)
                return
            if headless:
                time.sleep(0.03)
                continue
            cv2.imshow(title, frame)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), 27) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
            acts = ui["actions"][:]
            del ui["actions"][:]
            if k == ord("s"):
                acts.append("snap")
            elif k == ord("f"):
                acts.append("full")
            elif k == 9:                                # Tab: move keyboard focus
                ids = [b[0] for b in L.buttons if b[0] != "snap" or video_on][::-1]
                cur = ids.index(ui["focus"]) if ui["focus"] in ids else -1
                ui["focus"], ui["dirty"] = ids[(cur + 1) % len(ids)], True
            elif k in (13, 32) and ui["focus"]:
                acts.append(ui["focus"])
            for a in acts:
                if a == "snap":
                    p = "airmouse_%s.png" % time.strftime("%Y%m%d_%H%M%S")
                    cv2.imwrite(p, frame)
                    print("saved", p)
                    ui["saved_until"], ui["dirty"] = time.time() + 1.5, True
                elif a == "full":
                    fullscreen = not fullscreen
                    cv2.setWindowProperty(title, cv2.WND_PROP_FULLSCREEN,
                                          cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
                elif a == "quit":
                    return
            if ui["saved_until"] and time.time() > ui["saved_until"]:
                ui["saved_until"], ui["dirty"] = 0.0, True
    except KeyboardInterrupt:
        pass
    finally:
        for s in streams.values():
            s.close()
        shutil.rmtree(tmpdir, ignore_errors=True)
        if not headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
