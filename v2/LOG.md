# v2 log: health channel and ground-control dashboard

Same video link as v1, plus a health channel, a stats terminal on the Jetson, and a proper dashboard on the PC.

## Files

| File | Runs on | What it does |
| --- | --- | --- |
| `jetson_send_v2.py` | Jetson | The v1 sender, plus the heat-map question, the health thread and the `jetson_stats` terminal |
| `gcs_view_v2.py` | PC | One-window dashboard: RGB, depth heat map, six metric tiles, status strip, buttons |

## What changed from v1

**Sender**
- On start it asks `Send the depth heat-map feed as well as the RGB feed? [y/n]`. `--heat` or `--no-heat` skips the question. With no keyboard attached it answers no.
- A health thread sends one JSON message per second to the GCS on UDP 5700 and to `127.0.0.1:5701`.
- A second terminal titled `jetson_stats` opens with the same numbers. `--no-stats-window` stops it from opening, and `--stats-terminal` opens it by hand.
- The message carries Wi-Fi signal and link rate, camera rate and stalls, CPU load and hottest core, temperature, memory, encoder state, uptime, and a list of alerts.

**Viewer**
- Single window that scales to any size and never draws below a minimum text size. The theme (colours, type, spacing) is one section at the top of the file.
- Six metric tiles, each with its warning limits drawn on a bar: Wi-Fi signal, camera rate, video received, CPU load, temperature, memory.
- Status strip (camera, both encoders, telemetry age, source, uptime). Header shows alert count, alert text, clock and overall state.
- Buttons for Snapshot, Full screen and Quit with default, hover, pressed, disabled and keyboard-focus states. Keys: `S`, `F`, `Q` or Esc, Tab and Enter.
- Video comes in through an `ffmpeg` process per stream. Needs `opencv-python`, `numpy` and `pillow`.
- `--demo` fakes video and health so the layout can be checked without the Jetson. `--snapshot` writes one picture and exits.

## Alert limits

| Item | Warning | Critical |
| --- | --- | --- |
| Wi-Fi signal | below -60 dBm | below -70 dBm |
| Camera rate | below 85% of target | below 50% of target |
| CPU load | above 75% | above 90% |
| Temperature | above 70 °C | above 80 °C |
| Memory | above 80% | above 92% |

## Run

```
# Jetson
python3 jetson_send_v2.py --host 192.168.10.10

# PC
python gcs_view_v2.py
```

Ports: RGB 5600, heat map 5602, health 5700, local stats 5701. Mission Planner and the viewer cannot listen on the same UDP port at the same time.

## Checked on the bench

- The heat-map prompt works: answering `n` leaves only the RGB stream.
- Health values show in the viewer. (The `jetson_stats` window itself has not been confirmed on the bench yet.)

## Problems met and fixed during v2

- First dashboard had tiny text and a letterboxed board scaled from a fixed size. The layout is now computed from the real window size.
- A Jetson that still had the old sender showed "No health data". The viewer says to copy the new sender when video is live but health is missing.

## Known limits (fixed later)

- The heat map is decided once at start. It cannot be switched on later without restarting the sender.
- No map.
