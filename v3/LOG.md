# v3 log: live 2D lidar map

Adds a 2D map that is built on the Jetson from an RPLIDAR and streamed to the dashboard. The sender is unchanged from v2.

## Files

| File | Runs on | What it does |
| --- | --- | --- |
| `jetson_lidar_map.py` | Jetson | Lidar driver, 2D SLAM, map server on TCP 5710. Also has test, simulation, record and replay modes |
| `jetson_send_v2.py` | Jetson | Unchanged from v2, copied here so this folder runs on its own |
| `gcs_view_v3.py` | PC | The v2 dashboard with a map panel and layout switching |

## What changed from v2

**Lidar mapper (`jetson_lidar_map.py`)**
- Talks to an RPLIDAR (A1, A2 and C1 families) over its USB serial adapter. Auto-detects the baud rate (115200, 256000, 460800, 1000000). Uses `pyserial` if installed, otherwise Linux `termios`.
- Lidar-only SLAM in NumPy: each revolution is matched against the map built so far (coarse-to-fine search over x, y and heading on a smoothed occupancy field), then added to a log-odds grid with 5 cm cells. No ROS, no odometry.
- Reports a match quality, a "tracking lost" flag and a "featureless corridor" flag.
- Streams the latest map over TCP 5710, about 4 messages a second, around 7 KB each. A slow viewer gets only the newest map and never slows the mapper.
- Auto port search only looks at `/dev/ttyUSB*`, so it never touches a Pixhawk on `/dev/ttyACM*`. A lidar in a protection-stop state gets one reset.
- Modes: `--test` (add `--ascii` for a live radar in the terminal), `--sim` (simulated lidar in a simulated building), `--record` and `--replay` for offline tuning.

**Viewer (`gcs_view_v3.py`)**
- New map panel: explored area, path, live scan points, drone marker, grid, pose, heading, match quality, area and SLAM time. The map is drawn with the start heading pointing up.
- Layouts: map plus video, map only, video only. Key `M` or the Layout button switches.
- Lidar state in the status strip. "Tracking lost", a stale map and a featureless corridor feed into the header alert count.
- New options: `--jetson` (default 192.168.10.20), `--map-port`, `--no-map`, `--mode`.

## Run

```
# Jetson, check the lidar first
python3 jetson_lidar_map.py --test --ascii

# Jetson, two terminals
python3 jetson_send_v2.py --host 192.168.10.10
python3 jetson_lidar_map.py

# PC
python gcs_view_v3.py --jetson 192.168.10.20
```

Lidar power and data: the adapter board has a 5V barrel input (power) and a micro-USB input (data). Only the micro-USB goes to the Jetson, and the barrel input needs its own 5V supply.

## Simulation results

A simulated building with known ground truth, mean position error:

| Scenario | Error |
| --- | --- |
| 8 Hz lidar, 0.5 m/s | 0.04 m |
| 5.5 Hz lidar, 1 m/s | 0.04 m |
| 10 Hz lidar, 1 m/s, fast turns | 0.04 m |
| Noise three times normal, 8 Hz | 0.19 m |
| Lidar data missing for 2 s | 0.04 m |
| Lidar data missing for 3 s | position lost |

Cost on the bench PC: 6 to 8 ms per scan.

## Hardware results

- The lidar appears as `/dev/ttyUSB0`. Test mode ran at 9.4 revolutions a second with about 1170 raw points and 244 usable points per revolution.
- Full stack running together on the Jetson (RGB, heat map, health, lidar map), lidar standing still:
  - both video streams at 15 fps, health 0.1 s old, no alerts;
  - CPU 35%, temperature 47 °C, memory 25%;
  - map at 3.3 Hz, match quality 93%, pose steady at x -0.02 m, y 0.00 m, heading +1°;
  - SLAM time **50 ms per scan** on the Jetson, against 6 to 8 ms on the bench PC.

## Problems met and fixed during v3

- Map message sending blocked the mapper when the Wi-Fi was slow. Each viewer now has its own sender holding only the latest map.
- The lidar needed longer to answer the first command after its motor starts. Timeouts raised.
- Recovery after missing scans: the motion guess is now scaled by the real time between scans.
- Viewer crashed with `could not broadcast input array ... (123,165,3) into (124,166,3)`. In the map plus video layout the two video boxes can differ by 1 pixel. Placeholders are now resized to fit.

## Not tested yet / open

- Mapping while the lidar is moving (walk test): drift, loop-back and tracking loss on real scans.
- Why SLAM takes 50 ms on the Jetson. Suspects: Jetson power mode or clock, competition with the two software video encoders, or the matcher's wide searches on a sparse map.
- Beams with no return are not marked free, so open areas show as thin rays.
- Free space is close to the background colour in the viewer and hard to read in a bright room.
- No loop closure. A tilting drone bends the map unless attitude from the flight controller is used.
- The heat map still cannot be turned on after start.
