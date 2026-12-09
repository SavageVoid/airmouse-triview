# v4 log: heat map switch from the GCS, layout reuse

The depth heat map can now be switched on and off from the dashboard while the mission runs. When it is off, its panel disappears and the RGB feed takes the space.

## Files

| File | Runs on | What it does |
| --- | --- | --- |
| `jetson_send_v4.py` | Jetson | Sender v2 plus a control port (UDP 5703) that starts and stops the heat-map encoder |
| `gcs_view_v4.py` | PC | The v3 dashboard with a Heat button, `H` key and heat-aware layout |
| `jetson_lidar_map.py` | Jetson | Unchanged from v3, copied here so this folder runs on its own |

## What changed from v3

**Sender (`jetson_send_v4.py`)**
- Depth is always captured. Only the heat-map encoder starts and stops, so switching on takes about a second and does not disturb RGB.
- The y/n prompt now sets the starting state only. `--heat` and `--no-heat` do the same without the prompt.
- Control port: UDP 5703, JSON `{"cmd":"heat","on":true}`. Accepted only from `--host` and from the Jetson itself. Anything malformed is ignored. `--control-port` changes the port, `--no-control` turns it off.
- The new state is reported in the next health message (within about 0.1 s). Health now carries `"v": 4` and `"ctl"`.
- Switches closer than 1.5 s apart are merged, so a flapping button settles on the last request.
- If the heat encoder dies, health says "Video encoder stopped" and RGB keeps running. Switching off and on restarts it.
- A forced health report right after a switch no longer shows a false "Low frame rate".

**Viewer (`gcs_view_v4.py`)**
- Heat map off: in split mode the RGB feed takes the whole right column; in video-only mode it takes the full width. Map-only mode is unchanged. The layout returns when the heat map is on again.
- The state always follows the Jetson's health message, never the button press. Until the first health message arrives the viewer assumes the heat map is on, so the layout does not jump at start.
- Heat button in the footer (`H` key): "Heat: ON" (green), "Heat: OFF", "Heat: ..." (amber, waiting for the Jetson), "Heat: --" (no health yet), "Heat: n/a" (older sender, button disabled).
- A pending request is re-sent every 0.5 s (UDP can drop a packet) and given up after 4 s with a message in the terminal.
- When the heat map comes back on, the heat decoder is restarted if it is not receiving, so the picture appears as soon as the first frames arrive.
- The "Video received" tile shows `HEAT off` instead of a zero.
- New option `--control-port` (default 5703).

## Run

```
# Jetson (--no-heat starts with the heat map off; leave it out to start with it on)
python3 jetson_send_v4.py --host 192.168.10.10 --no-heat
python3 jetson_lidar_map.py

# PC
python gcs_view_v4.py --jetson 192.168.10.20
```

Press `H` or click Heat to switch. `python gcs_view_v4.py --demo` shows the behaviour without a Jetson (`--demo-heat-off` starts with it off).

## Measured

Tested with a simulated RealSense and GStreamer, and with the viewer in demo mode. Not yet on the real Jetson.
- Switch on and off seen in health within about 0.05 s.
- Garbage, non-boolean and other-host commands ignored.
- Five rapid toggles end on the last request.
- Dead heat encoder: alert shown, RGB unaffected.
- Old sender (v2, no control port): button shows "Heat: n/a" and the layout still follows its health.

## Open

- Real-hardware check of the encoder restart time and of CPU while the heat encoder starts.
- The problem statement says the operator may only start or abort a mission. Check with the organisers that a display switch counts as allowed. `--no-control` turns the command port off.
- Control commands are not authenticated beyond the source address. Fine on the closed router network.
- Carried over from v3: SLAM takes 50 ms per scan on the Jetson, mapping while moving is untested, no loop closure.
