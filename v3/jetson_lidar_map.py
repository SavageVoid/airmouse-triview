#!/usr/bin/env python3
"""
Jetson side: RPLIDAR (A1 / A2 / C1 family, 2D) -> live 2D map built ON the Jetson,
streamed to the GCS over TCP.  numpy only (pyserial optional).  No ROS.

  step 1  check the lidar works:      python3 jetson_lidar_map.py --test
  step 2  build + stream the map:     python3 jetson_lidar_map.py
  no lidar handy?                     python3 jetson_lidar_map.py --sim
  record raw scans for offline tuning python3 jetson_lidar_map.py --record walk.npz
  play them back later                python3 jetson_lidar_map.py --replay walk.npz

The GCS viewer connects to this Jetson on TCP 5710 (--listen-port).

How the map is made (lidar only, no odometry): every revolution is matched against the
map built so far (correlative scan matching: coarse-to-fine search over x, y, heading on
a smoothed occupancy field), the robot pose is updated, then the scan is added to a
log-odds occupancy grid.  There is NO loop closure, so a long featureless corridor will
drift; the viewer shows the tracking quality so you can see when to distrust the map.
"""
import argparse
import glob
import json
import math
import os
import select
import socket
import struct
import sys
import threading
import time
import zlib

import numpy as np

# ============================================================ serial port ====


class Port:
    """Serial port. Uses pyserial if installed, else a small termios fallback (Linux)."""

    def __init__(self, path, baud, timeout=0.2):
        self.path, self.timeout = path, timeout
        self.ser = None
        self.fd = None
        try:
            import serial  # type: ignore
            self.ser = serial.Serial(path, baud, timeout=timeout)
            return
        except ImportError:
            pass
        import fcntl
        import termios
        self._fcntl, self._termios = fcntl, termios
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
        std = {115200: termios.B115200, 230400: termios.B230400, 460800: termios.B460800,
               500000: termios.B500000, 1000000: termios.B1000000}
        if baud in std:
            attrs[4] = attrs[5] = std[baud]
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        else:                                  # e.g. 256000: ask the kernel for a custom rate
            attrs[4] = attrs[5] = termios.B38400
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            buf = bytearray(44)
            fcntl.ioctl(self.fd, 0x802C542A, buf)                    # TCGETS2
            f = list(struct.unpack("IIIIB19sII", bytes(buf)))
            f[2] = (f[2] & ~0o010017) | 0o010000                      # BOTHER
            f[6] = f[7] = baud
            fcntl.ioctl(self.fd, 0x402C542B, struct.pack("IIIIB19sII", *f))  # TCSETS2

    def read(self, n, timeout=None):
        timeout = self.timeout if timeout is None else timeout
        if self.ser:
            old, self.ser.timeout = self.ser.timeout, timeout
            try:
                return self.ser.read(n)
            finally:
                self.ser.timeout = old
        out = b""
        end = time.time() + timeout
        while len(out) < n and time.time() < end:
            r, _, _ = select.select([self.fd], [], [], max(0.0, end - time.time()))
            if r:
                try:
                    out += os.read(self.fd, n - len(out))
                except BlockingIOError:
                    pass
        return out

    def read_available(self, n):
        """Whatever is waiting, up to n bytes (waits up to the timeout for the first byte)."""
        if self.ser:
            first = self.ser.read(1)
            if not first:
                return b""
            return first + self.ser.read(min(n - 1, self.ser.in_waiting))
        r, _, _ = select.select([self.fd], [], [], self.timeout)
        if not r:
            return b""
        try:
            return os.read(self.fd, n)
        except BlockingIOError:
            return b""

    def write(self, data):
        if self.ser:
            self.ser.write(data)
        else:
            os.write(self.fd, data)

    def flush_input(self):
        if self.ser:
            self.ser.reset_input_buffer()
        else:
            while select.select([self.fd], [], [], 0)[0]:
                try:
                    if not os.read(self.fd, 4096):
                        break
                except BlockingIOError:
                    break

    def set_dtr(self, on):
        try:
            if self.ser:
                self.ser.dtr = on
            else:
                bit = struct.pack("I", self._termios.TIOCM_DTR)
                self._fcntl.ioctl(self.fd, self._termios.TIOCMBIS if on else self._termios.TIOCMBIC, bit)
        except Exception:
            pass

    def close(self):
        try:
            if self.ser:
                self.ser.close()
            elif self.fd is not None:
                os.close(self.fd)
        except Exception:
            pass


# ============================================================ RPLIDAR driver ===

CMD_STOP, CMD_RESET, CMD_SCAN = 0x25, 0x40, 0x20
CMD_INFO, CMD_HEALTH, CMD_MOTOR_PWM = 0x50, 0x52, 0xA8
BAUDS = (115200, 256000, 460800, 1000000)      # A1, A2/A3, C1, S2 defaults


class LidarError(Exception):
    pass


class RPLidar:
    def __init__(self, path, baud):
        self.path, self.baud = path, baud
        self.port = Port(path, baud)
        self.info = None

    def send(self, cmd, payload=None):
        if payload is None:
            self.port.write(bytes([0xA5, cmd]))
        else:
            msg = bytes([0xA5, cmd, len(payload)]) + payload
            chk = 0
            for b in msg:
                chk ^= b
            self.port.write(msg + bytes([chk]))

    def descriptor(self, timeout=1.0):
        d = self.port.read(7, timeout)
        if len(d) != 7 or d[0] != 0xA5 or d[1] != 0x5A:
            raise LidarError("no response descriptor from the lidar")
        v = struct.unpack("<I", d[2:6])[0]
        return v & 0x3FFFFFFF, v >> 30, d[6]

    def get_info(self):
        self.send(CMD_STOP)
        time.sleep(0.05)
        self.port.flush_input()
        self.send(CMD_INFO)
        n, _, t = self.descriptor()
        data = self.port.read(n, 1.0)
        if t != 0x04 or len(data) != 20:
            raise LidarError("bad info reply")
        self.info = {"model": data[0], "fw": "%d.%02d" % (data[2], data[1]), "hw": data[3],
                     "serial": data[4:20].hex().upper()}
        return self.info

    def get_health(self):
        self.send(CMD_HEALTH)
        n, _, t = self.descriptor()
        data = self.port.read(n, 1.0)
        if t != 0x06 or len(data) != 3:
            raise LidarError("bad health reply")
        return data[0], data[1] | (data[2] << 8)       # status 0 good / 1 warning / 2 error

    def motor(self, on):
        self.port.set_dtr(not on)                      # A1 adapter: DTR low spins the motor
        self.send(CMD_MOTOR_PWM, struct.pack("<H", 600 if on else 0))   # A2 / A3: PWM command

    def stop(self):
        try:
            self.send(CMD_STOP)
            time.sleep(0.05)
            self.motor(False)
        except Exception:
            pass

    def close(self):
        self.stop()
        self.port.close()

    def measurements(self):
        """Yields (new_revolution, quality, angle_deg, dist_mm) from the standard scan."""
        self.send(CMD_STOP)
        time.sleep(0.05)
        self.port.flush_input()
        self.motor(True)
        time.sleep(1.5)
        self.port.flush_input()
        self.send(CMD_SCAN)
        n, _, t = self.descriptor(3.0)
        if t != 0x81 or n != 5:
            raise LidarError("lidar did not start a standard scan (type %#x)" % t)
        buf = b""
        quiet = 0
        while True:
            chunk = self.port.read_available(4096)
            if not chunk:
                quiet += 1
                if quiet > 15:
                    raise LidarError("lidar stopped sending data")
                continue
            quiet = 0
            buf += chunk
            i = 0
            while len(buf) - i >= 5:
                b0, b1, b2, b3, b4 = buf[i:i + 5]
                s, s_inv, chk = b0 & 1, (b0 >> 1) & 1, b1 & 1
                if s == s_inv or not chk:              # out of step: slide one byte
                    i += 1
                    continue
                ang = ((b2 << 7) | (b1 >> 1)) / 64.0
                dist = (b3 | (b4 << 8)) / 4.0
                yield bool(s), b0 >> 2, ang, dist
                i += 5
            buf = buf[i:]


def probe(path, bauds=BAUDS):
    """Find the baud rate the lidar answers on. Returns an open RPLidar."""
    last = None
    for baud in bauds:
        lid = RPLidar(path, baud)
        try:
            lid.get_info()
            return lid
        except Exception as e:
            last = e
            lid.close()
    raise LidarError("no answer on %s at %s (%s)" % (path, "/".join(map(str, bauds)), last))


def find_ports():
    """Auto mode only looks at USB-serial adapters (CP210x -> ttyUSB*). /dev/ttyACM* is where
    a Pixhawk flight controller appears, so it is never probed unless you pass --port."""
    return sorted(glob.glob("/dev/rplidar") + glob.glob("/dev/ttyUSB*"))


def bin_scan(ang_deg, dist_mm, qual, max_range, deg_step=1.0):
    """One revolution -> at most 360 points: nearest valid return per degree.
    Returns (angle_rad_clockwise, range_m)."""
    ang, r = np.asarray(ang_deg), np.asarray(dist_mm) / 1000.0
    ok = (r >= 0.15) & (r <= max_range) & (np.asarray(qual) > 0)
    ang, r = ang[ok], r[ok]
    if ang.size == 0:
        return np.zeros(0), np.zeros(0)
    b = (ang / deg_step).astype(int)
    order = np.lexsort((r, b))
    b, ang, r = b[order], ang[order], r[order]
    _, first = np.unique(b, return_index=True)
    return np.radians(ang[first]), r[first]


def revolutions(lid, max_range):
    """Yields (angle_rad_clockwise, range_m, n_raw) per revolution."""
    A, D, Q = [], [], []
    for new_rev, q, a, d in lid.measurements():
        if new_rev and len(A) > 30:
            ang, rng = bin_scan(A, D, Q, max_range)
            yield ang, rng, len(A)
            A, D, Q = [], [], []
        if d > 0:
            A.append(a), D.append(d), Q.append(q)


# ================================================================ simulator ====

def _arena():
    """A small building: a corridor with rooms off it. Meters. Returns wall segments."""
    S = []

    def wall(x1, y1, x2, y2):
        S.append((x1, y1, x2, y2))

    def hline(y, x0, x1, gaps=()):
        x = x0
        for g0, g1 in sorted(gaps):
            wall(x, y, g0, y)
            x = g1
        wall(x, y, x1, y)

    wall(0, 0, 14, 0), wall(14, 0, 14, 10), wall(14, 10, 0, 10), wall(0, 10, 0, 0)
    hline(4.0, 0, 14, [(1.2, 2.2), (5.2, 6.2), (9.2, 10.2)])
    hline(5.5, 0, 14, [(5.2, 6.2), (11.4, 12.4)])
    for x in (3.5, 7.0, 10.5):
        wall(x, 0, x, 4.0)
        wall(x, 5.5, x, 10)
    for cx, cy, h in ((2.2, 2.0, 0.4), (8.6, 1.5, 0.35), (4.6, 8.0, 0.45), (12.2, 8.0, 0.4),
                      (9.0, 4.75, 0.28)):                      # boxes
        wall(cx - h, cy - h, cx + h, cy - h), wall(cx + h, cy - h, cx + h, cy + h)
        wall(cx + h, cy + h, cx - h, cy + h), wall(cx - h, cy + h, cx - h, cy - h)
    return np.array(S, float)


SIM_ROUTE = [(0.8, 4.75), (1.7, 4.75), (1.7, 2.2), (1.7, 4.75), (5.7, 4.75), (5.7, 7.6), (5.7, 4.75),
             (9.8, 4.75), (9.8, 2.2), (9.8, 4.75), (12.9, 4.75), (11.9, 4.75), (11.9, 7.5), (11.9, 4.75),
             (0.8, 4.75)]


class SimLidar:
    """Walks a simulated RPLIDAR through the arena and yields revolutions like the real one.
    Also keeps the true pose so tests can measure the map error."""

    def __init__(self, rate_hz=8.0, speed=0.5, max_range=8.0, realtime=True, seed=1, turn_rate=0.7, noise=1.0):
        self.segs, self.rate, self.speed, self.turn_rate, self.noise = _arena(), rate_hz, speed, turn_rate, noise
        self.max_range, self.realtime = max_range, realtime
        self.rng = np.random.RandomState(seed)
        self.truth = []

    def cast(self, x, y, th):
        a = (th + np.radians(np.arange(360) + self.rng.uniform(-0.2, 0.2, 360)))
        dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
        x1, y1, x2, y2 = (self.segs[:, i][None, :] for i in range(4))
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((x1 - x) * ey - (y1 - y) * ex) / den
            u = ((x1 - x) * dy - (y1 - y) * dx) / den
        ok = (np.abs(den) > 1e-9) & (t > 0.12) & (u >= 0) & (u <= 1)
        t = np.where(ok, t, np.inf).min(axis=1)
        t = t * (1 + self.rng.normal(0, 0.008 * self.noise, 360)) + self.rng.normal(0, 0.012 * self.noise, 360)
        t[self.rng.rand(360) < 0.02] = np.inf                  # dropouts
        keep = np.isfinite(t) & (t < self.max_range)
        return a[keep] - th, t[keep]                           # angle in robot frame, CCW

    def __iter__(self):
        pts = np.array(SIM_ROUTE)
        x, y = pts[0]
        th, seg, dt = 0.0, 1, 1.0 / self.rate
        while seg < len(pts):
            tx, ty = pts[seg]
            dist = math.hypot(tx - x, ty - y)
            want = math.atan2(ty - y, tx - x)
            turn = (want - th + math.pi) % (2 * math.pi) - math.pi
            th += max(-self.turn_rate * dt, min(self.turn_rate * dt, turn))
            if abs(turn) < 0.6:
                step = min(self.speed * dt, dist)
                x, y = x + step * math.cos(want), y + step * math.sin(want)
            if dist < 0.05:
                seg += 1
            ang, rng = self.cast(x, y, th)
            self.truth.append((x, y, th))
            if self.realtime:
                time.sleep(dt)
            yield -ang % (2 * math.pi), rng, 360           # clockwise, like the real device


# ==================================================================== SLAM =====

class Slam:
    def __init__(self, res=0.05, size=800, max_range=8.0):
        self.res, self.n, self.max_range = res, size, max_range
        self.c = size // 2                                 # grid cell of the world origin
        self.lo = np.zeros((size, size), np.float32)       # log-odds, 0 = unknown
        self.pose = np.zeros(3)
        self.vel = np.zeros(3)                             # motion per second, robot frame
        self.t_prev, self.dt, self.force_wide = None, 0.125, 0
        self.degenerate = False                            # featureless corridor: one axis unobservable
        self.path = [(0.0, 0.0)]
        self.quality, self.lost, self.bad = 1.0, False, 0
        self.scans = 0
        self.ms = 0.0
        self.last_pts_world = np.zeros((0, 2))
        self.L_FREE, self.L_OCC, self.L_MIN, self.L_MAX = -0.4, 0.85, -2.0, 5.0
        # scan-matching stages: (max shift m, steps per axis, max turn rad, turn steps, pull to prediction)
        self.STAGES = [(0.0, 1, 0.24, 49, 0.0),        # A heading only
                       (0.30, 13, 0.03, 3, 0.02),      # B position (wide: survives 1 m/s at 5.5 Hz)
                       (0.04, 5, 0.03, 3, 0.0),        # C medium
                       (0.01, 5, 0.008, 5, 0.0)]       # D fine
        self.match_range = 99.0                         # only use returns closer than this to MATCH
        self.WIDE = [(0.5, 11, 0.4, 17, 0.05), (0.1, 11, 0.03, 5, 0.0)]
        self.vel_mix = 1.0                              # 1 = repeat last motion, 0 = assume still
        self.t0 = time.time()
        self._ray_t = (np.arange(int(max_range / res)) + 0.5) * res

    # -- helpers
    def cell(self, x, y):
        return (np.floor(y / self.res).astype(int) + self.c, np.floor(x / self.res).astype(int) + self.c)

    @staticmethod
    def _blur(a):
        for ax in (0, 1):
            p = np.pad(a, [(2, 2) if i == ax else (0, 0) for i in range(2)], mode="edge")
            n = a.shape[ax]
            sl = lambda s: tuple(slice(s, s + n) if i == ax else slice(None) for i in range(2))
            a = (p[sl(0)] + 4 * p[sl(1)] + 6 * p[sl(2)] + 4 * p[sl(3)] + p[sl(4)]) / 16.0
        return a

    def _field(self, cx, cy):
        """Likelihood field around (cx, cy): ~1 on occupied cells, falling off smoothly."""
        r = int((self.max_range + 0.8) / self.res)
        y0, y1 = max(cy - r, 0), min(cy + r + 1, self.n)
        x0, x1 = max(cx - r, 0), min(cx + r + 1, self.n)
        occ = (self.lo[y0:y1, x0:x1] > 0.5).astype(np.float32)
        for ax in (0, 1):                               # 3x3 max (dilate by one cell)
            p = np.pad(occ, [(1, 1) if i == ax else (0, 0) for i in range(2)])
            n = occ.shape[ax]
            sl = lambda k: tuple(slice(k, k + n) if i == ax else slice(None) for i in range(2))
            occ = np.maximum(np.maximum(p[sl(0)], p[sl(1)]), p[sl(2)])
        return self._blur(occ), x0, y0

    def _score(self, cands, lx, ly, field, fx0, fy0):
        c, s = np.cos(cands[:, 2])[:, None], np.sin(cands[:, 2])[:, None]
        wx = cands[:, 0:1] + c * lx - s * ly
        wy = cands[:, 1:2] + s * lx + c * ly
        ix = np.floor(wx / self.res).astype(int) + self.c - fx0
        iy = np.floor(wy / self.res).astype(int) + self.c - fy0
        h, w = field.shape
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        v = np.where(inside, field[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)], 0.0)
        return v.mean(axis=1), v

    def _search(self, lx, ly, start, field, fx0, fy0, dxy, nxy, dth, nth, lam):
        ox = np.linspace(-dxy, dxy, nxy)
        oth = np.linspace(-dth, dth, nth)
        gx, gy, gt = np.meshgrid(ox, ox, oth, indexing="ij")
        cands = np.stack([start[0] + gx.ravel(), start[1] + gy.ravel(), start[2] + gt.ravel()], 1)
        sc, _ = self._score(cands, lx, ly, field, fx0, fy0)
        if dxy > 0:
            sc = sc - lam * (gx.ravel() ** 2 + gy.ravel() ** 2) / dxy ** 2
        if dth > 0:                                     # tiny pull towards the prediction breaks ties
            sc = sc - 0.01 * (gt.ravel() / dth) ** 2
        k = int(np.argmax(sc))
        return cands[k], sc[k]

    @staticmethod
    def _degenerate(lx, ly):
        """True when the scan is mostly parallel walls (a corridor): position along them can't be
        measured. Uses the spread of local surface normals: a corridor has only one direction."""
        order = np.argsort(np.arctan2(ly, lx))
        x, y = lx[order], ly[order]
        dx, dy = np.diff(x), np.diff(y)
        L = np.hypot(dx, dy)
        ok = (L > 1e-3) & (L < 0.25)
        if ok.sum() < 40:
            return False
        nx, ny = -dy[ok] / L[ok], dx[ok] / L[ok]
        a, b, c = (nx * nx).sum(), (nx * ny).sum(), (ny * ny).sum()
        tr, det = a + c, a * c - b * b
        disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
        lam1, lam2 = tr / 2 + disc, tr / 2 - disc
        return bool(lam2 < 0.12 * lam1)

    # -- main entry
    def process(self, ang_cw, rng, yaw_off=0.0, t=None):
        """t = time the revolution was captured (seconds, any clock). Used to scale the motion
        prediction when revolutions are late or missing."""
        t0 = time.time()
        th = -ang_cw + yaw_off                              # clockwise -> counter-clockwise
        lx, ly = rng * np.cos(th), rng * np.sin(th)
        if lx.size < 30:
            return
        if self.scans == 0:
            self._update_map(self.pose, lx, ly)
            self.scans, self.t_prev = 1, t
            return
        if t is not None and self.t_prev is not None:
            dt = min(max(t - self.t_prev, 0.02), 5.0)
            if dt > 0.4 and self.dt < 0.3:               # revolutions went missing: widen the search
                self.force_wide = 6
            if dt > 1.5:                                  # a long blackout: dead reckoning cannot be trusted
                self.lost, self.force_wide = True, 10
            self.dt = dt
        self.t_prev = t
        # constant-velocity prediction
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        rel = self.vel * self.dt * self.vel_mix
        pred = np.array([self.pose[0] + c * rel[0] - s * rel[1],
                         self.pose[1] + s * rel[0] + c * rel[1],
                         self.pose[2] + rel[2]])
        iy, ix = self.cell(pred[0], pred[1])            # cell() returns (row, col)
        fine, fx0, fy0 = self._field(int(ix), int(iy))
        near = np.hypot(lx, ly) <= self.match_range
        if near.sum() < 60:
            near[:] = True
        L = (lx[near][None, :], ly[near][None, :])
        best, sc = pred, -1.0
        for k, st in enumerate(self.STAGES):
            best, sc = self._search(*L, best, fine, fx0, fy0, *st)
            if k == 1 and (sc < 0.2 or self.lost or self.force_wide > 0):   # very poor fit: look much wider
                b2 = pred
                for wst in self.WIDE:
                    b2, s2 = self._search(*L, b2, fine, fx0, fy0, *wst)
                if s2 > sc + 0.05:
                    best, sc = b2, s2
        _, v = self._score(best[None, :], *L, fine, fx0, fy0)
        quality = float((v > 0.5).mean())
        # velocity in the old robot frame (smoothed a little: one noisy match must not throw the next guess)
        d = best[:2] - self.pose[:2]
        v_new = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1],
                          (best[2] - self.pose[2] + math.pi) % (2 * math.pi) - math.pi]) / self.dt
        self.vel = v_new if self.scans < 3 else 0.7 * v_new + 0.3 * self.vel
        self.pose = best
        self.pose[2] = (self.pose[2] + math.pi) % (2 * math.pi) - math.pi
        self.force_wide = max(0, self.force_wide - 1)
        self.degenerate = self._degenerate(lx, ly)
        self.quality = 0.7 * self.quality + 0.3 * quality
        if self.scans > 20 and quality < 0.2:
            self.bad += 1
        else:
            self.bad = 0
        self.lost = self.bad > 10 or (self.lost and quality < 0.4)
        if not self.lost:
            self._update_map(self.pose, lx, ly)
        self.scans += 1
        if math.hypot(self.pose[0] - self.path[-1][0], self.pose[1] - self.path[-1][1]) > 0.05:
            self.path.append((float(self.pose[0]), float(self.pose[1])))
        self.ms = 0.9 * self.ms + 0.1 * (time.time() - t0) * 1000

    def _update_map(self, pose, lx, ly):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx, wy = pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly
        self.last_pts_world = np.stack([wx, wy], 1)
        d = np.hypot(lx, ly)
        ux, uy = (wx - pose[0]) / d, (wy - pose[1]) / d
        t = self._ray_t[None, :]
        free = t < (d[:, None] - 0.5 * self.res)
        fx = pose[0] + ux[:, None] * t
        fy = pose[1] + uy[:, None] * t
        iy, ix = self.cell(fx[free], fy[free])
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        iy, ix = iy[ok], ix[ok]
        self.lo[iy, ix] = np.maximum(self.lo[iy, ix] + self.L_FREE, self.L_MIN)
        iy, ix = self.cell(wx, wy)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        iy, ix = iy[ok], ix[ok]
        self.lo[iy, ix] = np.minimum(self.lo[iy, ix] + self.L_OCC, self.L_MAX)

    # -- export for the GCS
    def snapshot(self, extra=None):
        known = np.argwhere(self.lo != 0)
        if known.size == 0:
            return None
        (y0, x0), (y1, x1) = known.min(0), known.max(0)
        m = 6
        y0, x0 = max(y0 - m, 0), max(x0 - m, 0)
        y1, x1 = min(y1 + m + 1, self.n), min(x1 + m + 1, self.n)
        g = (127 + np.clip(self.lo[y0:y1, x0:x1], -2, 5) * (127.0 / 5)).astype(np.uint8)
        g[self.lo[y0:y1, x0:x1] == 0] = 127
        area = float((self.lo[y0:y1, x0:x1] < -0.3).sum()) * self.res * self.res
        path = np.array(self.path[-400:], float)
        if len(path) > 200:
            path = path[:: len(path) // 200 + 1]
        hdr = {"v": 1, "t": time.time(), "res": self.res, "w": int(x1 - x0), "h": int(y1 - y0),
               "ox": float((x0 - self.c) * self.res), "oy": float((y0 - self.c) * self.res),
               "pose": [float(self.pose[0]), float(self.pose[1]), float(self.pose[2])],
               "path": np.round(path, 2).tolist(), "quality": round(float(self.quality), 2),
               "lost": bool(self.lost), "degenerate": bool(self.degenerate), "scans": self.scans, "slam_ms": round(self.ms, 1),
               "area_m2": round(area, 1),
               "scan_hz": round(self.scans / max(time.time() - self.t0, 1e-6), 1)}
        if extra:
            hdr.update(extra)
        pts = np.round(self.last_pts_world * 100).astype(np.int16)
        return hdr, pts, g


def pack_map(hdr, pts, grid):
    h = json.dumps(hdr, separators=(",", ":")).encode()
    body = (struct.pack("<I", len(h)) + h + struct.pack("<I", pts.nbytes) + pts.tobytes()
            + zlib.compress(grid.tobytes(), 1))
    return struct.pack("<IB", len(body) + 1, 1) + body


def unpack_map(body):
    (hl,) = struct.unpack_from("<I", body, 0)
    hdr = json.loads(body[4:4 + hl].decode())
    o = 4 + hl
    (pl,) = struct.unpack_from("<I", body, o)
    pts = np.frombuffer(body[o + 4:o + 4 + pl], np.int16).reshape(-1, 2) / 100.0
    grid = np.frombuffer(zlib.decompress(body[o + 4 + pl:]), np.uint8).reshape(hdr["h"], hdr["w"])
    return hdr, pts, grid


# ============================================================== TCP server =====

class MapServer(threading.Thread):
    """Serves the newest map message to every connected viewer.
    Each viewer has its own sender thread holding only the LATEST message, so a slow or
    stalled Wi-Fi link drops old maps instead of slowing the mapper down."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.listen(4)
        self.clients, self.lock = [], threading.Lock()

    class _Client(threading.Thread):
        def __init__(self, conn, owner):
            super().__init__(daemon=True)
            self.conn, self.owner, self.msg, self.cv = conn, owner, None, threading.Condition()
            self.alive = True

        def offer(self, msg):
            with self.cv:
                self.msg = msg
                self.cv.notify()

        def run(self):
            try:
                while self.alive:
                    with self.cv:
                        while self.msg is None and self.alive:
                            self.cv.wait(1.0)
                        msg, self.msg = self.msg, None
                    if msg is not None:
                        self.conn.sendall(msg)
            except OSError:
                pass
            finally:
                self.alive = False
                try:
                    self.conn.close()
                except OSError:
                    pass

    def run(self):
        while True:
            try:
                conn, addr = self.sock.accept()
                conn.settimeout(3.0)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                c = self._Client(conn, self)
                c.start()
                with self.lock:
                    self.clients.append(c)
                print("[map] viewer connected:", addr[0])
            except OSError:
                return

    def broadcast(self, msg):
        with self.lock:
            self.clients = [c for c in self.clients if c.alive]
            for c in self.clients:
                c.offer(msg)

    def count(self):
        with self.lock:
            return sum(1 for c in self.clients if c.alive)


# ================================================================ hw test ======

def ascii_radar(ang_cw, rng, max_r=6.0, w=49, h=23):
    g = [[" "] * w for _ in range(h)]
    for x in range(w):
        g[h // 2][x] = "-" if g[h // 2][x] == " " else g[h // 2][x]
    for y in range(h):
        g[y][w // 2] = "|"
    for a, r in zip(ang_cw, rng):
        if r > max_r:
            continue
        x = int(round(w // 2 + (r * math.sin(a)) / max_r * (w // 2)))      # clockwise from front
        y = int(round(h // 2 - (r * math.cos(a)) / max_r * (h // 2)))
        if 0 <= x < w and 0 <= y < h:
            g[y][x] = "#"
    g[h // 2][w // 2] = "+"
    return "\n".join("".join(r) for r in g)


def open_lidar(args):
    ports = [args.port] if args.port != "auto" else find_ports()
    if not ports:
        sys.exit("No lidar port found (/dev/ttyUSB*).\n"
                 "  1. Plug the lidar's USB adapter straight into the Jetson (not through a weak hub).\n"
                 "  2. Run  dmesg | tail  and look for 'ttyUSB0'.\n"
                 "  3. Nothing there? Try another cable (many are charge-only).\n"
                 "  4. It appears and then vanishes? Ubuntu's brltty can steal it:  sudo apt remove brltty\n"
                 "  5. A Pixhawk appears as /dev/ttyACM0 and is never touched in auto mode.")
    lid, last = None, None
    for port in ports:
        print("Trying %s ..." % port)
        try:
            lid = probe(port, BAUDS if args.baud == "auto" else (int(args.baud),))
            break
        except PermissionError:
            sys.exit("Permission denied on %s.\n  Fix once:  sudo usermod -aG dialout $USER   (then log out and in)\n"
                     "  Quick fix now:  sudo chmod 666 %s" % (port, port))
        except (LidarError, OSError) as e:
            last = e
    if lid is None:
        sys.exit("The lidar did not answer: %s\n  Check power (the motor must spin), the cable, and try "
                 "--baud 115200 (A1) / 256000 (A2) / 460800 (C1).\n  If the motor spins but nothing answers, "
                 "ModemManager may be grabbing the port:  sudo systemctl stop ModemManager" % last)
    info = lid.get_info()
    st, code = lid.get_health()
    print("Connected on %s at %d baud. model %#04x  firmware %s  hardware %d  serial %s"
          % (lid.path, lid.baud, info["model"], info["fw"], info["hw"], info["serial"]))
    if st == 2:                                        # protection stop: one reset usually clears it
        print("Health: ERROR (code %#x). Sending a reset ..." % code)
        lid.send(CMD_RESET)
        time.sleep(2.0)
        lid.port.flush_input()
        st, code = lid.get_health()
    print("Health: %s%s" % (["GOOD", "WARNING", "ERROR"][min(st, 2)], "" if st == 0 else " (code %#x)" % code))
    if st == 2:
        sys.exit("The lidar still reports an error. Power-cycle it and check the motor spins freely.")
    return lid


def run_test(args):
    lid = open_lidar(args)
    print("Spinning up... (hold a hand 30 cm in front of the lidar's front, then wave it)")
    t0, revs, last = time.time(), 0, 0
    try:
        for ang, rng, raw in revolutions(lid, 12.0):
            revs += 1
            now = time.time()
            if now - last < 0.5:
                continue
            last = now
            near = int(np.argmin(rng)) if rng.size else 0
            line = ("revs/s %.1f | raw pts/rev %d | usable %d | nearest %.2f m at %3.0f deg (clockwise from front)"
                    % (revs / (now - t0), raw, rng.size, rng[near] if rng.size else 0,
                       math.degrees(ang[near]) if rng.size else 0))
            if args.ascii:
                sys.stdout.write("\x1b[H\x1b[J" + ascii_radar(ang, rng) + "\n")
            sys.stdout.write(line + "\n" if args.ascii else "\r" + line + "   ")
            sys.stdout.flush()
            if now - t0 > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        lid.close()
    print("\nGood signs: ~5-10 revs/s, 300+ usable points per revolution, nearest distance follows your hand.")


# ==================================================================== main =====

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto")
    ap.add_argument("--baud", default="auto", help="auto, 115200 (A1), 256000 (A2), 460800 (C1)")
    ap.add_argument("--test", action="store_true", help="only check the lidar, no mapping")
    ap.add_argument("--ascii", action="store_true", help="with --test: draw a live radar in the terminal")
    ap.add_argument("--seconds", type=float, default=20.0, help="with --test: how long to run")
    ap.add_argument("--sim", action="store_true", help="simulated lidar in a simulated building")
    ap.add_argument("--replay", metavar="NPZ", help="map from a recorded file instead of the lidar")
    ap.add_argument("--record", metavar="NPZ", help="save the raw scans to a file (Ctrl+C to finish)")
    ap.add_argument("--listen-port", type=int, default=5710)
    ap.add_argument("--max-range", type=float, default=8.0, help="metres used for mapping")
    ap.add_argument("--res", type=float, default=0.05, help="map cell size in metres")
    ap.add_argument("--yaw-offset", type=float, default=0.0,
                    help="degrees, positive = counter-clockwise seen from above: use it if the "
                         "lidar's front mark is not the drone's front")
    ap.add_argument("--flip", action="store_true", help="mirror the scan (lidar mounted upside down)")
    ap.add_argument("--rate", type=float, default=4.0, help="map messages per second to the GCS")
    args = ap.parse_args()

    if args.test:
        return run_test(args)

    lid, mode = None, "live"
    if args.sim:
        src, mode = iter(SimLidar(max_range=args.max_range)), "sim"
    elif args.replay:
        z = np.load(args.replay)
        off, A, R = z["offsets"], z["ang"], z["rng"]

        def replay():
            for i in range(len(off) - 1):
                yield A[off[i]:off[i + 1]], R[off[i]:off[i + 1]], off[i + 1] - off[i]
                time.sleep(0.125)
        src, mode = replay(), "replay"
    else:
        lid = open_lidar(args)
        src = revolutions(lid, args.max_range)

    slam = Slam(args.res, 800, args.max_range)
    server = MapServer(args.listen_port)
    server.start()
    print("Mapping (%s). Viewers connect to this Jetson on TCP %d. Ctrl+C to stop."
          % (mode, args.listen_port))
    rec_a, rec_r, rec_off = [], [], [0]
    last_send, last_print, yaw = 0.0, 0.0, math.radians(args.yaw_offset)
    model = "%#04x" % lid.info["model"] if lid else mode
    try:
        for ang, rng, raw in src:
            if args.flip:
                ang = -ang % (2 * math.pi)
            if args.record:
                rec_a.append(ang), rec_r.append(rng), rec_off.append(rec_off[-1] + len(ang))
            now = time.time()
            slam.process(ang, rng, yaw, now)
            if now - last_send >= 1.0 / args.rate:
                snap = slam.snapshot({"mode": mode, "lidar": model, "raw_pts": int(raw),
                                      "clients": server.count()})
                if snap and server.count():
                    server.broadcast(pack_map(*snap))
                last_send = now
            if now - last_print >= 2:
                print("[map] scans %d  %.1f scans/s  slam %.0f ms  quality %.0f%%%s  viewers %d  pose x %.2f y %.2f"
                      % (slam.scans, slam.scans / max(now - slam.t0, 1e-6), slam.ms, slam.quality * 100,
                         "  LOST" if slam.lost else "", server.count(), slam.pose[0], slam.pose[1]))
                last_print = now
    except KeyboardInterrupt:
        pass
    except LidarError as e:
        print("[error] lidar:", e)
    finally:
        if lid:
            lid.close()
        if args.record and rec_a:
            np.savez_compressed(args.record, offsets=np.array(rec_off), ang=np.concatenate(rec_a),
                                rng=np.concatenate(rec_r))
            print("saved %d revolutions to %s" % (len(rec_a), args.record))


if __name__ == "__main__":
    main()
