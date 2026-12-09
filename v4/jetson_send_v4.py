#!/usr/bin/env python3
"""
Jetson side (v4): RealSense RGB + colorized depth (heat map) -> H.264 RTP/UDP streams,
plus a 1 Hz health report to the GCS and to a local "jetson_stats" terminal.

  RGB     -> UDP port 5600
  HEAT    -> UDP port 5602   (RTCP of RGB uses 5601, so keep ports 2 apart)
  HEALTH  -> UDP port 5700   (JSON, 1 per second, to the GCS)
  local   -> UDP 127.0.0.1:5701 (feeds the jetson_stats terminal on this Jetson)
  CONTROL -> UDP port 5703   (the GCS viewer switches the heat map on and off)

On start it asks whether the heat map should start ON or OFF (y/n). Either way the depth
camera is always captured, and the heat-map encoder is started or stopped on request from
the GCS (only commands from --host are accepted), so the heat map can be switched during
a mission without touching the RGB stream. A second terminal titled "jetson_stats" pops up
on the Jetson screen with live health. No ROS needed.
Needs: pyrealsense2, numpy, gst-launch-1.0 (GStreamer with x264enc).
Close realsense-viewer / any ROS camera node first (they hold the device).

Examples:
  python3 jetson_send_v4.py --host 192.168.10.10
  python3 jetson_send_v4.py --host 192.168.10.10 --heat --no-stats-window
  python3 jetson_send_v4.py --stats-terminal        # open the stats screen by hand
"""
import argparse
import glob
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time

# ---------------------------------------------------------------- health ----

# Proposed thresholds (tune after range tests): (warn_at, crit_at)
WIFI_DBM = (-60, -70)      # signal below these is warn / crit
CPU_PCT = (75, 90)
TEMP_C = (70, 80)
RAM_PCT = (80, 92)
FPS_FRAC = (0.85, 0.5)     # fraction of the target frame rate
CAM_STALE_S = 2.0          # no camera frame for this long = critical

ORDER = {"na": -1, "ok": 0, "warn": 1, "crit": 2}


def worst(levels):
    best, name = -1, "na"
    for lv in levels:
        if ORDER[lv] > best:
            best, name = ORDER[lv], lv
    return name


def level_high(v, th):
    """Higher is worse."""
    if v is None:
        return "na"
    return "crit" if v >= th[1] else "warn" if v >= th[0] else "ok"


def level_low(v, th):
    """Lower is worse (th is (warn_below, crit_below))."""
    if v is None:
        return "na"
    return "crit" if v < th[1] else "warn" if v < th[0] else "ok"


class CpuSampler:
    def __init__(self):
        self.prev = self._read()

    @staticmethod
    def _read():
        out = []
        try:
            with open("/proc/stat") as f:
                for line in f:
                    if line.startswith("cpu") and line[3].isdigit():
                        v = [int(x) for x in line.split()[1:]]
                        idle = v[3] + (v[4] if len(v) > 4 else 0)
                        out.append((sum(v), idle))
        except Exception:
            pass
        return out

    def sample(self):
        cur = self._read()
        pcts = []
        for (t1, i1), (t0, i0) in zip(cur, self.prev):
            dt = t1 - t0
            pcts.append(100.0 * (dt - (i1 - i0)) / dt if dt > 0 else 0.0)
        self.prev = cur
        if not pcts:
            return None, None
        return sum(pcts) / len(pcts), max(pcts)


def read_temp_c():
    best = None
    for p in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            with open(p) as f:
                c = int(f.read().strip()) / 1000.0
            if 0 < c < 125 and (best is None or c > best):
                best = c
        except Exception:
            pass
    return best


def read_ram_mb():
    try:
        info = {}
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":")
                info[k] = int(v.split()[0])
        total = info["MemTotal"] / 1024.0
        return total - info["MemAvailable"] / 1024.0, total
    except Exception:
        return None, None


def wifi_iface():
    for p in sorted(glob.glob("/sys/class/net/*/wireless")):
        return p.split("/")[4]
    return None


def read_wifi(iface):
    if not iface or not shutil.which("iw"):
        return None
    try:
        out = subprocess.run(["iw", "dev", iface, "link"], capture_output=True,
                             text=True, timeout=1.5).stdout
    except Exception:
        return None
    w = {"iface": iface, "signal_dbm": None, "tx_mbps": None, "rx_mbps": None}
    for line in out.splitlines():
        line = line.strip()
        try:
            if line.startswith("signal:"):
                w["signal_dbm"] = float(line.split()[1])
            elif line.startswith("tx bitrate:"):
                w["tx_mbps"] = float(line.split()[2])
            elif line.startswith("rx bitrate:"):
                w["rx_mbps"] = float(line.split()[2])
        except Exception:
            pass
    return w


class Health:
    """Shared state: the capture loop updates counters, a thread publishes 1 Hz."""

    def __init__(self, args, procs, ctl_on=False):
        self.args, self.procs, self.ctl_on = args, procs, ctl_on
        self.lock = threading.Lock()
        self.frames = 0
        self.last_frame = None      # monotonic time of the newest camera frame
        self.timeouts = 0
        self.t_start = time.monotonic()
        self.cpu = CpuSampler()
        self.iface = wifi_iface()
        self.seq = 0
        self.prev_frames, self.prev_t = 0, time.monotonic()
        self.last_rates = None

    def frame_ok(self):
        with self.lock:
            self.frames += 1
            self.last_frame = time.monotonic()

    def timeout(self):
        with self.lock:
            self.timeouts += 1

    def build(self):
        a, now = self.args, time.monotonic()
        with self.lock:
            frames, last, timeouts = self.frames, self.last_frame, self.timeouts
        dt = now - self.prev_t
        if dt >= 0.8 or self.last_rates is None:
            fps = (frames - self.prev_frames) / max(dt, 1e-6)
            self.prev_frames, self.prev_t = frames, now
            self.last_rates = (fps,) + tuple(self.cpu.sample())
        # A report forced out early (heat-map switch) must not measure rates over a few
        # milliseconds, which would show a false "low frame rate": reuse the last values.
        fps, cpu, cpu_max = self.last_rates
        temp = read_temp_c()
        ram_used, ram_total = read_ram_mb()
        wifi = read_wifi(self.iface)
        cam_age = None if last is None else now - last

        streams = {}
        for name, port in (("rgb", a.rgb_port), ("heat", a.heat_port)):
            p = self.procs.get(name)
            streams[name] = {"enabled": p is not None, "port": port,
                             "alive": (p.poll() is None) if p is not None else None}

        lv = {
            "cam": "ok" if cam_age is not None and cam_age < CAM_STALE_S else "crit",
            "fps": "crit" if cam_age is None or cam_age >= CAM_STALE_S
                   else level_low(fps / a.fps, FPS_FRAC),
            "wifi": level_low(wifi["signal_dbm"], WIFI_DBM) if wifi else "na",
            "cpu": level_high(cpu, CPU_PCT),
            "temp": level_high(temp, TEMP_C),
            "ram": level_high(100.0 * ram_used / ram_total if ram_total else None, RAM_PCT),
            "enc": "crit" if any(s["enabled"] and not s["alive"] for s in streams.values())
                   else "ok",
        }
        alerts = []
        if lv["cam"] == "crit":
            alerts.append("No camera frames")
        elif lv["fps"] != "ok":
            alerts.append("Low frame rate (%.0f fps)" % fps)
        if lv["enc"] == "crit":
            alerts.append("Video encoder stopped")
        if lv["wifi"] in ("warn", "crit"):
            alerts.append("Wi-Fi signal %s (%.0f dBm)" %
                          ("weak" if lv["wifi"] == "warn" else "very weak", wifi["signal_dbm"]))
        if lv["temp"] in ("warn", "crit"):
            alerts.append("Jetson hot (%.0f C)" % temp)
        if lv["cpu"] in ("warn", "crit"):
            alerts.append("CPU load high (%.0f%%)" % cpu)
        if lv["ram"] in ("warn", "crit"):
            alerts.append("Memory high")

        self.seq += 1
        return {
            "v": 4, "seq": self.seq, "ctl": {"heat": self.ctl_on, "port": a.control_port}, "uptime_s": round(now - self.t_start),
            "target_fps": a.fps, "width": a.width, "height": a.height,
            "fps": round(fps, 1), "frames": frames, "cam_timeouts": timeouts,
            "cam_age_s": None if cam_age is None else round(cam_age, 2),
            "streams": streams,
            "cpu_pct": None if cpu is None else round(cpu, 1),
            "cpu_max_core": None if cpu_max is None else round(cpu_max, 1),
            "temp_c": None if temp is None else round(temp, 1),
            "ram_used_mb": None if ram_used is None else round(ram_used),
            "ram_total_mb": None if ram_total is None else round(ram_total),
            "wifi": wifi, "levels": lv, "alerts": alerts,
            "overall": worst(lv.values()),
        }


def publisher(health, host, health_port, local_port, stop, wake):
    """One report a second; `wake` makes it send at once (e.g. right after a heat-map switch)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while not stop.is_set():
        try:
            data = json.dumps(health.build()).encode()
            sock.sendto(data, (host, health_port))
            sock.sendto(data, ("127.0.0.1", local_port))
        except Exception as e:  # never let health reporting kill the video
            print("[warn] health report failed:", e)
        wake.wait(1.0)
        wake.clear()


class Control(threading.Thread):
    """Listens for small JSON commands from the GCS: {"cmd": "heat", "on": true|false}.
    Only the GCS address given with --host (or this Jetson itself) is obeyed."""

    def __init__(self, port, allowed, want, wake):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.allowed, self.want, self.wake = {allowed, "127.0.0.1"}, want, wake

    def run(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(2048)
                if addr[0] not in self.allowed:
                    continue
                msg = json.loads(data.decode())
                if msg.get("cmd") == "heat" and isinstance(msg.get("on"), bool):
                    self.want["heat"] = msg["on"]
                    self.wake.set()
            except (ValueError, UnicodeDecodeError, AttributeError):
                continue
            except OSError:
                return


# ------------------------------------------------------- jetson_stats UI ----

COL = {"ok": "\x1b[32m", "warn": "\x1b[33m", "crit": "\x1b[31m", "na": "\x1b[90m"}
RST, BOLD, DIM = "\x1b[0m", "\x1b[1m", "\x1b[90m"
WORD = {"ok": "OK", "warn": "WARNING", "crit": "CRITICAL", "na": "n/a"}


def bar(frac, width=20, level="ok"):
    frac = 0.0 if frac is None else max(0.0, min(1.0, frac))
    n = int(round(frac * width))
    return COL[level] + "#" * n + DIM + "." * (width - n) + RST


def fmt_up(s):
    s = int(s)
    return "%d:%02d:%02d" % (s // 3600, s % 3600 // 60, s % 60)


def render_stats(h, age):
    W = 62
    L = []

    def row(label, value, level="na", extra=""):
        L.append("  %s*%s %-14s %s%-24s%s %s" % (COL[level], RST, label, BOLD, value, RST, extra))

    if h is None or age > 3:
        L.append(BOLD + " JETSON STATS" + RST)
        L.append("-" * W)
        L.append("")
        L.append("  " + COL["warn"] + "Waiting for the sender..." + RST
                 if h is None else "  " + COL["crit"] + "SENDER OFFLINE (no data for %.0f s)" % age + RST)
        return "\n".join(L)

    lv, wifi = h["levels"], h["wifi"]
    L.append(BOLD + " JETSON STATS" + RST + DIM + "   air mouse video sender v4" + RST)
    L.append("-" * W)
    L.append("  Overall: %s%s%s%s   uptime %s" %
             (COL[h["overall"]], BOLD, WORD[h["overall"]], RST, fmt_up(h["uptime_s"])))
    L.append("")
    row("Camera", "OK" if lv["cam"] == "ok" else "NO FRAMES", lv["cam"],
        "timeouts: %d" % h["cam_timeouts"])
    row("Frame rate", "%.1f / %d fps" % (h["fps"], h["target_fps"]), lv["fps"],
        bar(h["fps"] / h["target_fps"], 16, lv["fps"]))
    for name in ("rgb", "heat"):
        s = h["streams"][name]
        if not s["enabled"]:
            row("Stream " + name.upper(), "off", "na",
                "(switch on from the GCS)" if name == "heat" else "(not requested)")
        else:
            row("Stream " + name.upper(), "sending" if s["alive"] else "STOPPED",
                "ok" if s["alive"] else "crit", "udp %d" % s["port"])
    L.append("")
    if wifi and wifi["signal_dbm"] is not None:
        row("Wi-Fi signal", "%.0f dBm" % wifi["signal_dbm"], lv["wifi"],
            bar((wifi["signal_dbm"] + 90) / 60.0, 16, lv["wifi"]))
        row("Link rate", "tx %s / rx %s Mbit/s" % (wifi["tx_mbps"], wifi["rx_mbps"]), "na")
    else:
        row("Wi-Fi signal", "n/a", "na", "(no wireless link found)")
    L.append("")
    if h["cpu_pct"] is not None:
        row("CPU load", "%.0f%%" % h["cpu_pct"], lv["cpu"], bar(h["cpu_pct"] / 100, 16, lv["cpu"]))
    if h["temp_c"] is not None:
        row("Temperature", "%.1f C" % h["temp_c"], lv["temp"], bar(h["temp_c"] / 100, 16, lv["temp"]))
    if h["ram_total_mb"]:
        row("Memory", "%.1f / %.1f GB" % (h["ram_used_mb"] / 1024, h["ram_total_mb"] / 1024),
            lv["ram"], bar(h["ram_used_mb"] / h["ram_total_mb"], 16, lv["ram"]))
    L.append("")
    L.append("-" * W)
    if h["alerts"]:
        for a in h["alerts"]:
            L.append("  " + COL["crit" if h["overall"] == "crit" else "warn"] + "! " + a + RST)
    else:
        L.append("  " + COL["ok"] + "All systems nominal" + RST)
    L.append(DIM + "  Ctrl+C closes this window" + RST)
    return "\n".join(L)


def stats_terminal(local_port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", local_port))
    except OSError as e:
        sys.exit("Cannot listen on 127.0.0.1:%d (%s). Is another jetson_stats open?" % (local_port, e))
    sock.settimeout(0.5)
    sys.stdout.write("\x1b]0;jetson_stats\x07\x1b[?25l\x1b[2J")
    h, t_last, bye = None, time.time(), None
    try:
        while True:
            try:
                msg = json.loads(sock.recv(65535).decode())
                if msg.get("bye"):
                    bye = time.time()
                else:
                    h, t_last = msg, time.time()
            except socket.timeout:
                pass
            except ValueError:
                continue
            if bye and time.time() - bye > 2:
                return
            age = time.time() - t_last
            out = render_stats(h, age).replace("\n", "\x1b[K\n")
            sys.stdout.write("\x1b[H" + out + "\x1b[K\n\x1b[J")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\x1b[?25h" + RST + "\n")


def open_stats_window(local_port):
    """Pop up a terminal titled jetson_stats on the Jetson screen. Returns Popen or None."""
    cmd = [sys.executable, os.path.abspath(__file__), "--stats-terminal",
           "--local-port", str(local_port)]
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    tries = []
    if shutil.which("gnome-terminal"):
        tries.append(["gnome-terminal", "--title=jetson_stats", "--wait", "--"] + cmd)
    if shutil.which("x-terminal-emulator"):
        tries.append(["x-terminal-emulator", "-T", "jetson_stats", "-e"] + cmd)
    if shutil.which("xterm"):
        tries.append(["xterm", "-T", "jetson_stats", "-geometry", "70x26", "-e"] + cmd)
    for t in tries:
        try:
            p = subprocess.Popen(t, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(1.5)
            if p.poll() is None or p.returncode == 0:
                return p
        except Exception:
            pass
    return None


# ----------------------------------------------------------------- video ----

def gst_cmd(w, h, fps, host, port, bitrate_kbps):
    # Raw BGR frames arrive on stdin; GStreamer encodes (software x264, the
    # Orin Nano has no hardware H.264 encoder) and sends RTP over UDP.
    return [
        "gst-launch-1.0", "-q",
        "fdsrc", "fd=0", "blocksize=%d" % (w * h * 3), "!",
        "rawvideoparse", "format=bgr", "width=%d" % w, "height=%d" % h,
        "framerate=%d/1" % fps, "!",
        "videoconvert", "!",
        "x264enc", "tune=zerolatency", "speed-preset=ultrafast",
        "bitrate=%d" % bitrate_kbps, "key-int-max=%d" % fps, "!",
        "rtph264pay", "config-interval=1", "pt=96", "!",
        "udpsink", "host=%s" % host, "port=%d" % port, "sync=false",
    ]


def ask_heat():
    """Ask whether the depth heat map should START on. Returns True for yes. It can be
    switched later from the GCS either way. With no keyboard attached it answers no."""
    if not sys.stdin.isatty():
        print("No terminal to ask on: depth heat map starts OFF (use --heat to start it on).")
        return False
    while True:
        ans = input("Start with the depth heat-map feed ON as well as the RGB feed? "
                    "(the GCS can switch it later) [y/n]: ").strip().lower()
        if ans in ("y", "yes"):
            return True
        if ans in ("n", "no"):
            return False
        print("Please type y or n.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", help="GCS IP address (required to stream)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--bitrate", type=int, default=2000, help="kbit/s per stream")
    ap.add_argument("--rgb-port", type=int, default=5600)
    ap.add_argument("--heat-port", type=int, default=5602)
    ap.add_argument("--health-port", type=int, default=5700, help="health reports to the GCS")
    ap.add_argument("--local-port", type=int, default=5701, help="health to the local stats window")
    ap.add_argument("--no-rgb", action="store_true")
    ap.add_argument("--no-heat", action="store_true",
                    help="start with the depth heat map OFF without asking")
    ap.add_argument("--heat", action="store_true",
                    help="start with the depth heat map ON without asking")
    ap.add_argument("--control-port", type=int, default=5703,
                    help="UDP port where the GCS can switch the heat map")
    ap.add_argument("--no-control", action="store_true",
                    help="ignore heat-map commands from the GCS")
    ap.add_argument("--no-stats-window", action="store_true",
                    help="do not pop up the jetson_stats terminal")
    ap.add_argument("--stats-terminal", action="store_true",
                    help="only show the live stats screen (normally opened for you)")
    ap.add_argument("--max-dist", type=float, default=6.0,
                    help="heat map far limit in metres (fixed so colours stay stable)")
    args = ap.parse_args()

    if args.stats_terminal:
        stats_terminal(args.local_port)
        return
    if not args.host:
        ap.error("--host is required")

    if args.heat and args.no_heat:
        sys.exit("Use only one of --heat and --no-heat.")
    if not args.heat and not args.no_heat:
        args.no_heat = not ask_heat()

    if args.no_rgb and args.no_heat:
        sys.exit("Nothing to send: both streams disabled.")
    if args.no_rgb and not args.no_control:
        print("[info] --no-rgb: heat-map switching from the GCS is disabled.")
        args.no_control = True

    import numpy as np          # imported here so --stats-terminal needs neither
    import pyrealsense2 as rs

    w, h, fps = args.width, args.height, args.fps

    procs = {}
    dying = []                          # encoders told to stop, reaped in the loop

    def start_heat():
        procs["heat"] = subprocess.Popen(
            gst_cmd(w, h, fps, args.host, args.heat_port, args.bitrate), stdin=subprocess.PIPE)

    def stop_heat():
        p = procs.pop("heat", None)     # first out of the table, so health says "off" at once
        if p is None:
            return
        try:
            p.stdin.close()
        except Exception:
            pass
        p.terminate()
        dying.append(p)

    if not args.no_rgb:
        procs["rgb"] = subprocess.Popen(
            gst_cmd(w, h, fps, args.host, args.rgb_port, args.bitrate),
            stdin=subprocess.PIPE)
    if not args.no_heat:
        start_heat()

    pipeline = rs.pipeline()
    config = rs.config()
    # Colour for the RGB stream. Depth is always captured so the heat map can be switched
    # on at any moment; only the heat-map ENCODER starts and stops.
    if not args.no_rgb:
        config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
    config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)

    colorizer = rs.colorizer()
    for opt, val in ((rs.option.histogram_equalization_enabled, 0),
                     (rs.option.min_distance, 0.3),
                     (rs.option.max_distance, args.max_dist)):
        try:
            colorizer.set_option(opt, val)
        except Exception as e:  # option names differ between SDK versions
            print("[warn] colorizer option %s not set: %s" % (opt, e))

    stop_sig = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop_sig.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop_sig.update(flag=True))

    want = {"heat": not args.no_heat}   # what the GCS (or the start question) asked for
    wake = threading.Event()
    ctl_on = False
    if not args.no_control:
        try:
            Control(args.control_port, args.host, want, wake).start()
            ctl_on = True
        except OSError as e:
            print("[warn] cannot listen on UDP %d for GCS commands (%s): the heat map "
                  "can only be set at start." % (args.control_port, e))
    health = Health(args, procs, ctl_on)
    stop_pub = threading.Event()
    threading.Thread(target=publisher, daemon=True, name="health",
                     args=(health, args.host, args.health_port, args.local_port, stop_pub, wake)).start()

    stats_proc = None
    if not args.no_stats_window:
        stats_proc = open_stats_window(args.local_port)
        if stats_proc is None:
            print("[info] could not open a terminal window here. In another terminal run:\n"
                  "       python3 %s --stats-terminal" % os.path.basename(__file__))

    pipeline.start(config)
    print("Streaming to %s: RGB:%s HEAT:%s HEALTH:%d CONTROL:%s  Ctrl+C to stop" % (
        args.host, args.rgb_port if not args.no_rgb else "off",
        args.heat_port if not args.no_heat else "off (can be switched on from the GCS)",
        args.health_port, args.control_port if ctl_on else "off"))

    n, t0 = 0, time.time()
    last_switch, heat_dead = -10.0, False
    try:
        while not stop_sig["flag"]:
            dying[:] = [p for p in dying if p.poll() is None]
            if want["heat"] != ("heat" in procs) and time.monotonic() - last_switch >= 1.5:
                last_switch, heat_dead = time.monotonic(), False
                if want["heat"]:
                    start_heat()
                else:
                    stop_heat()
                print("[ctl] heat map %s" % ("ON" if want["heat"] else "OFF"))
                wake.set()              # tell the GCS now, not at the next 1 s tick
            try:
                frames = pipeline.wait_for_frames(2000)
            except RuntimeError:        # camera stalled: count it, keep trying
                health.timeout()
                print("[warn] camera gave no frame for 2 s")
                continue
            health.frame_ok()
            if "rgb" in procs:
                c = frames.get_color_frame()
                if c:
                    procs["rgb"].stdin.write(np.asanyarray(c.get_data()).tobytes())
            if "heat" in procs and not heat_dead:
                d = frames.get_depth_frame()
                if d:
                    rgb8 = np.asanyarray(colorizer.colorize(d).get_data())
                    bgr = np.ascontiguousarray(rgb8[:, :, ::-1])
                    try:
                        procs["heat"].stdin.write(bgr.tobytes())
                    except (BrokenPipeError, ValueError):
                        # Only the heat encoder died: keep flying on RGB. Health now says
                        # "Video encoder stopped"; switching it off and on again restarts it.
                        heat_dead = True
                        print("[error] the heat-map encoder died; RGB keeps running. "
                              "Switch the heat map off and on to restart it.")
            n += 1
            if time.time() - t0 >= 5:
                print("[stats] %.1f fps captured" % (n / (time.time() - t0)))
                n, t0 = 0, time.time()
    except BrokenPipeError:
        print("[error] a GStreamer process died - run the gst-launch command "
              "by hand to see why (is x264enc installed?)")
    finally:
        stop_pub.set()
        try:                            # tell the stats window to close itself
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(
                b'{"bye": true}', ("127.0.0.1", args.local_port))
        except Exception:
            pass
        try:
            pipeline.stop()
        except Exception:
            pass
        for p in list(procs.values()) + dying:
            try:
                p.stdin.close()
            except Exception:
                pass
            p.terminate()


if __name__ == "__main__":
    main()
