#!/usr/bin/env python3
"""
GCS side test viewer: opens the RGB (port 5600) and heat map (port 5602) streams
in two windows. Works on Windows or Linux.

Needs ONE of:  ffplay (from ffmpeg)  or  gst-launch-1.0 (GStreamer).

  python gcs_view.py                 # two windows via ffplay
  python gcs_view.py --tool gst      # two windows via GStreamer
  python gcs_view.py --stats         # no video: just show packets/s and Mbit/s per port
                                     # (use this first to prove data is arriving)

Mission Planner and this viewer cannot listen on the same port at once.
"""
import argparse
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

SDP = """v=0
o=- 0 0 IN IP4 127.0.0.1
s={name}
c=IN IP4 0.0.0.0
t=0 0
m=video {port} RTP/AVP 96
a=rtpmap:96 H264/90000
"""


def launch_ffplay(name, port, tmpdir):
    if not shutil.which("ffplay"):
        sys.exit("ffplay not found. Install ffmpeg (Windows: winget install ffmpeg) "
                 "or use --tool gst.")
    sdp_path = os.path.join(tmpdir, f"{name}.sdp")
    with open(sdp_path, "w") as f:
        f.write(SDP.format(name=name, port=port))
    return subprocess.Popen([
        "ffplay", "-hide_banner", "-loglevel", "warning",
        "-fflags", "nobuffer", "-flags", "low_delay", "-framedrop",
        "-probesize", "500000", "-analyzeduration", "1000000",
        "-protocol_whitelist", "file,udp,rtp",
        "-window_title", f"{name} (udp {port})", sdp_path])


def launch_gst(name, port):
    if not shutil.which("gst-launch-1.0"):
        sys.exit("gst-launch-1.0 not found. Install GStreamer or use --tool ffplay.")
    caps = ("application/x-rtp,media=(string)video,clock-rate=(int)90000,"
            "encoding-name=(string)H264,payload=(int)96")
    return subprocess.Popen([
        "gst-launch-1.0", "-q",
        "udpsrc", f"port={port}", f"caps={caps}", "!",
        "rtpjitterbuffer", "latency=50", "!",
        "rtph264depay", "!", "h264parse", "!", "avdec_h264", "!",
        "videoconvert", "!", "autovideosink", "sync=false"])


def stats_mode(ports):
    socks = {}
    for p in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", p))
        s.setblocking(False)
        socks[p] = s
    print(f"Listening on UDP {ports}. Ctrl+C to stop.")
    cnt = {p: [0, 0] for p in ports}
    t0 = time.time()
    try:
        while True:
            for p, s in socks.items():
                try:
                    while True:
                        data = s.recv(65535)
                        cnt[p][0] += 1
                        cnt[p][1] += len(data)
                except BlockingIOError:
                    pass
            if time.time() - t0 >= 2:
                dt = time.time() - t0
                line = "  ".join(
                    f"udp{p}: {c[0] / dt:6.0f} pkt/s {c[1] * 8 / dt / 1e6:5.2f} Mbit/s"
                    for p, c in cnt.items())
                print(line)
                cnt = {p: [0, 0] for p in ports}
                t0 = time.time()
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tool", choices=["ffplay", "gst"], default="ffplay")
    ap.add_argument("--rgb-port", type=int, default=5600)
    ap.add_argument("--heat-port", type=int, default=5602)
    ap.add_argument("--stats", action="store_true")
    args = ap.parse_args()

    if args.stats:
        stats_mode([args.rgb_port, args.heat_port])
        return

    tmpdir = tempfile.mkdtemp(prefix="airmouse_")
    if args.tool == "ffplay":
        procs = [launch_ffplay("RGB", args.rgb_port, tmpdir),
                 launch_ffplay("HEATMAP", args.heat_port, tmpdir)]
    else:
        procs = [launch_gst("RGB", args.rgb_port),
                 launch_gst("HEATMAP", args.heat_port)]
    print("Viewer windows started. Press Ctrl+C here to close them.")
    try:
        while all(p.poll() is None for p in procs):
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()


if __name__ == "__main__":
    main()
