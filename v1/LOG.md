# v1 log: video link

First working link from the Jetson to the GCS: live RGB camera feed and a depth heat map, nothing else.

## Files

| File | Runs on | What it does |
| --- | --- | --- |
| `jetson_send.py` | Jetson | Reads the RealSense, encodes RGB and the colorized depth as H.264, sends both as RTP over UDP |
| `gcs_view.py` | PC | Shows the two streams in two windows, or prints packets per second and Mbit/s per port (`--stats`) |

## What it does

- RealSense RGB goes to UDP 5600. The colorized depth heat map goes to UDP 5602. Port 5601 is left free because RTCP for the RGB stream uses it.
- Encoding is done in software (`x264enc`) by a GStreamer process per stream, because the Orin Nano has no hardware H.264 encoder. Defaults are 640x480, 15 fps, 2000 kbit/s per stream.
- The heat map uses a fixed far limit (`--max-dist`, 6 m) so colours mean the same distance from frame to frame.
- No ROS is needed. The sender needs `pyrealsense2`, `numpy` and GStreamer with `x264enc`. The viewer needs `ffplay` (from ffmpeg) or GStreamer.

## Network used for the tests

- Offline TP-Link router, subnet 192.168.10.0/24: router 192.168.10.1, PC 192.168.10.10, Jetson 192.168.10.20.
- Wi-Fi on 5 GHz channel 157. Power saving turned off on the Jetson's Wi-Fi, which matters for steady latency.

## Run

```
# Jetson
python3 jetson_send.py --host 192.168.10.10

# PC: first prove data is arriving, then open the windows
python3 gcs_view.py --stats
python3 gcs_view.py
```

## Measured on the bench

- Both streams ran at 15 fps for more than 20 minutes without a fault.
- About 2 Mbit/s on each port.

## Known limits (fixed later)

- No health information: nothing tells the GCS the Jetson's CPU, temperature or Wi-Fi state.
- Heat map on or off is chosen with a flag only.
- Two plain windows, no dashboard.
- No map.
