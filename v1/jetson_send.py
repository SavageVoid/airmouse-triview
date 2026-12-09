#!/usr/bin/env python3
"""
Jetson side: RealSense RGB + colorized depth (heat map) -> two H.264 RTP/UDP streams.

  RGB   -> UDP port 5600
  HEAT  -> UDP port 5602 (RTCP of RGB uses 5601, so keep ports 2 apart)

No ROS needed. Needs: pyrealsense2, numpy, gst-launch-1.0 (GStreamer with x264enc).
Close realsense-viewer / any ROS camera node first (they hold the device).

Example:
  python3 jetson_send.py --host 192.168.10.10
"""
import argparse
import signal
import subprocess
import sys
import time

import numpy as np
import pyrealsense2 as rs


def gst_cmd(w, h, fps, host, port, bitrate_kbps):
    # Raw BGR frames arrive on stdin; GStreamer encodes (software x264, the
    # Orin Nano has no hardware H.264 encoder) and sends RTP over UDP.
    return [
        "gst-launch-1.0", "-q",
        "fdsrc", "fd=0", f"blocksize={w * h * 3}", "!",
        "rawvideoparse", "format=bgr", f"width={w}", f"height={h}",
        f"framerate={fps}/1", "!",
        "videoconvert", "!",
        "x264enc", "tune=zerolatency", "speed-preset=ultrafast",
        f"bitrate={bitrate_kbps}", f"key-int-max={fps}", "!",
        "rtph264pay", "config-interval=1", "pt=96", "!",
        "udpsink", f"host={host}", f"port={port}", "sync=false",
    ]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True, help="GCS IP address")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--bitrate", type=int, default=2000, help="kbit/s per stream")
    ap.add_argument("--rgb-port", type=int, default=5600)
    ap.add_argument("--heat-port", type=int, default=5602)
    ap.add_argument("--no-rgb", action="store_true")
    ap.add_argument("--no-heat", action="store_true")
    ap.add_argument("--max-dist", type=float, default=6.0,
                    help="heat map far limit in metres (fixed so colours stay stable)")
    args = ap.parse_args()

    if args.no_rgb and args.no_heat:
        sys.exit("Nothing to send: both streams disabled.")

    w, h, fps = args.width, args.height, args.fps

    procs = {}
    if not args.no_rgb:
        procs["rgb"] = subprocess.Popen(
            gst_cmd(w, h, fps, args.host, args.rgb_port, args.bitrate),
            stdin=subprocess.PIPE)
    if not args.no_heat:
        procs["heat"] = subprocess.Popen(
            gst_cmd(w, h, fps, args.host, args.heat_port, args.bitrate),
            stdin=subprocess.PIPE)

    pipeline = rs.pipeline()
    config = rs.config()
    if not args.no_rgb:
        config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
    if not args.no_heat:
        config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)

    colorizer = rs.colorizer()
    for opt, val in ((rs.option.histogram_equalization_enabled, 0),
                     (rs.option.min_distance, 0.3),
                     (rs.option.max_distance, args.max_dist)):
        try:
            colorizer.set_option(opt, val)
        except Exception as e:  # option names differ between SDK versions
            print(f"[warn] colorizer option {opt} not set: {e}")

    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))

    pipeline.start(config)
    print(f"Streaming to {args.host}: "
          f"RGB:{args.rgb_port if not args.no_rgb else 'off'} "
          f"HEAT:{args.heat_port if not args.no_heat else 'off'}  Ctrl+C to stop")

    n, t0 = 0, time.time()
    try:
        while not stop["flag"]:
            frames = pipeline.wait_for_frames(5000)
            if "rgb" in procs:
                c = frames.get_color_frame()
                if c:
                    procs["rgb"].stdin.write(np.asanyarray(c.get_data()).tobytes())
            if "heat" in procs:
                d = frames.get_depth_frame()
                if d:
                    rgb8 = np.asanyarray(colorizer.colorize(d).get_data())
                    bgr = np.ascontiguousarray(rgb8[:, :, ::-1])
                    procs["heat"].stdin.write(bgr.tobytes())
            n += 1
            if time.time() - t0 >= 5:
                print(f"[stats] {n / (time.time() - t0):.1f} fps captured")
                n, t0 = 0, time.time()
    except BrokenPipeError:
        print("[error] a GStreamer process died - run the gst-launch command "
              "by hand to see why (is x264enc installed?)")
    finally:
        pipeline.stop()
        for p in procs.values():
            try:
                p.stdin.close()
            except Exception:
                pass
            p.terminate()


if __name__ == "__main__":
    main()
