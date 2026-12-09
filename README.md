# airmouse-triview

Three live feeds from the Air Mouse drone to the ground station, over a private Wi-Fi link with no internet:

1. RGB camera video
2. Depth heat-map video
3. A 2D map built on the drone from a lidar, updated in real time

Plus a health channel (CPU, temperature, Wi-Fi, camera rate) and a dashboard that shows all of it in one window.

This is the communications and ground-station side of the Air Mouse entry for Nidar 26-27: a drone that searches an unknown, GPS-denied indoor space. The drone's computer is a Jetson Orin Nano. The ground station is a PC on the same router.

![Dashboard, demo mode](docs/dashboard-demo.png)

*Demo mode (`--demo`): fake video and a simulated building. The layout, colours and numbers are the real ones.*

## How the data moves

```
Jetson Orin Nano (192.168.10.20)                        PC / ground station (192.168.10.10)

 RealSense RGB   --> x264 --> RTP/UDP 5600  ------------>  \
 RealSense depth --> x264 --> RTP/UDP 5602  ------------>   |  gcs_view
 Health JSON, 1 per second   UDP 5700       ------------>   |  (one dashboard window)
 RPLIDAR --> 2D SLAM --> map  TCP 5710      <------------  /   the viewer connects to the Jetson
```

| Port | Protocol | Carries | Direction |
| --- | --- | --- | --- |
| 5600 | UDP, RTP H.264 | RGB video | Jetson to PC |
| 5601 | UDP | Kept free for RTCP of the RGB stream | |
| 5602 | UDP, RTP H.264 | Depth heat-map video | Jetson to PC |
| 5700 | UDP | Health, one JSON message per second | Jetson to PC |
| 5701 | UDP, local | Same health, for the `jetson_stats` terminal | on the Jetson |
| 5703 | UDP | Heat-map on/off command (v4) | PC to Jetson |
| 5710 | TCP | 2D map, newest map only, about 4 per second | PC connects to Jetson |

Mission Planner and the viewer cannot listen on the same UDP port at once.

## Versions

Each folder runs on its own and has a `LOG.md` with what changed, how to run it, what was measured, and what is still open.

| Folder | Adds | Files |
| --- | --- | --- |
| [`v1`](v1/LOG.md) | RGB and depth heat-map video link | `jetson_send.py`, `gcs_view.py` |
| [`v2`](v2/LOG.md) | Heat-map y/n prompt, health channel, `jetson_stats` terminal, one-window dashboard | `jetson_send_v2.py`, `gcs_view_v2.py` |
| [`v3`](v3/LOG.md) | Lidar driver, 2D SLAM on the Jetson, live map panel in the dashboard | `jetson_lidar_map.py`, `jetson_send_v2.py`, `gcs_view_v3.py` |
| [`v4`](v4/LOG.md) | Heat map switched on and off from the dashboard; RGB takes the freed space | `jetson_send_v4.py`, `gcs_view_v4.py`, `jetson_lidar_map.py` |

Git tags `v1` to `v4` point at the commit where each version was added.

## Quick start (v4)

**Jetson**

```
# 1. check the lidar (a radar view appears in the terminal)
python3 jetson_lidar_map.py --test --ascii

# 2. in two terminals
python3 jetson_send_v4.py --host 192.168.10.10      # asks y/n for the starting heat-map state
python3 jetson_lidar_map.py                         # builds the map and serves it on TCP 5710
```

**PC**

```
python gcs_view_v4.py --jetson 192.168.10.20        # H switches the heat map
```

No Jetson to hand? `python gcs_view_v4.py --demo` runs the whole dashboard with fake video and a simulated map. `python3 jetson_lidar_map.py --sim` runs the mapper with a simulated lidar.

### Needs

| Where | What |
| --- | --- |
| Jetson | Python 3, `numpy`, `pyrealsense2`, GStreamer with `x264enc`. `pyserial` is optional for the lidar |
| PC | Python 3, `opencv-python`, `numpy`, `pillow`, and `ffmpeg` on the PATH. Works on Windows and Linux |
| Hardware | Jetson Orin Nano, Intel RealSense depth camera, RPLIDAR (A1, A2 or C1 family) on its USB adapter board, a router |

The lidar adapter board has two inputs. The micro-USB (data) goes to the Jetson. The 5V barrel input needs its own 5V supply, for example a phone charger.

### Network

Offline router on 192.168.10.0/24: router 192.168.10.1, PC 192.168.10.10, Jetson 192.168.10.20. 5 GHz Wi-Fi, with Wi-Fi power saving turned off on the Jetson. Keep Wi-Fi passwords out of this repo.

## Dashboard

| Key | Action |
| --- | --- |
| `M` | Switch layout: map plus video, map only, video only |
| `S` | Save a snapshot PNG |
| `F` | Full screen |
| `Q` or `Esc` | Quit |
| `Tab`, `Enter` | Move between the buttons and press one |

Viewer options: `--jetson`, `--map-port`, `--no-map`, `--mode split|map|video`, `--demo`, `--snapshot FILE`, `--size 1280x800`.

Health limits that turn a tile amber or red are listed in [`v2/LOG.md`](v2/LOG.md).

## Status

Checked on the bench:
- Both video streams at 15 fps, with the health channel and the 2D map running together on the Jetson. CPU 35%, 47 °C.
- Lidar driver on a real RPLIDAR: about 9.4 revolutions a second.

Checked in simulation only:
- Map position error about 0.04 m.

Not tested yet:
- Mapping while the lidar moves (drift, loop-back, tracking loss on real scans).
- SLAM takes 50 ms per scan on the Jetson, against 6 to 8 ms on a PC. The cause is not known yet.
- No loop closure. A tilting drone bends the map unless attitude from the flight controller is used.
- The heat-map switch is tested in simulation only, not yet on the Jetson.

The full list is in [`v4/LOG.md`](v4/LOG.md).

## Docs

- [`docs/maze-navigation-research.md`](docs/maze-navigation-research.md): research report on what can be built from the three feeds to help navigate an unknown maze (layered map, frontiers, mission rules, what to send to the flight controller), with sources and confidence levels. It is a plan, not built.

## Repository layout

```
airmouse-triview/
  v1/    video link
  v2/    health channel and dashboard
  v3/    lidar map and map panel
  v4/    heat map switch from the GCS
  docs/  screenshots and research
```

## Licence

Not chosen yet.
