# Dynamixel Arm Teleop

Browser-based control and teleoperation for a 6-servo robot arm built from
4 × Dynamixel XM430-W350-T and 2 × XL-320 servos on a ROBOTIS OpenRB-150.
RAS 455 final project at Arizona State University (in progress).

Drag the end effector in a 3D view and the arm follows: the server solves inverse
kinematics on every update and streams speed-limited joint targets to the servos.
The GUI can also be opened from a phone or another laptop on the same WiFi.

**Live digital twin (no robot needed):** https://kaushikgunasekaren.github.io/projects/dynamixel-arm/twin/

## Features

- **Teleoperation:** left-drag a gizmo on the tool tip to move or rotate it.
  If the exact pose is out of reach, the IK solver still puts the tool tip where
  you dragged it and keeps the orientation as close as possible. For a 5-DOF arm,
  this is the usual case.
- **Joint sliders, Cartesian XYZ/RPY targets, and jog buttons** (world or tool axes).
- **Live 3D view** of the measured arm plus a transparent copy of the arm at the target pose.
- **Safety:** E-STOP button and space bar. Torque-off skips the position read and retries.
  Joint targets are clamped to limits, and the motion speed is limited server-side.
  Torque can't be enabled while any joint is outside its configured limits.
- **Mixed servo bus:** XM430 and XL-320 have different control tables. Each model group
  gets its own sync write. Sync writes are never answered, so no stray status
  packets corrupt the next read.
- **Wireless access (`--lan`):** serves the GUI on the local network.
  Other devices need a 6-digit access code; the laptop itself doesn't.
- **Simulator (`--sim`)** for running everything with no hardware.
- **Static digital twin (`export_demo.py`):** a server-free build of the GUI. The kinematics
  and control loop are ported to JavaScript (`static/sim.js`, tested against the Python version),
  so it can be hosted on any static site. It can't control a robot.

## Hardware

```
laptop ──USB──► OpenRB-150 (usb_to_dynamixel pass-through) ──TTL bus──► XM430 ×4 (12 V)
                                                             └─adapter─► XL-320 ×2 (7.4 V buck)
```

- The OpenRB-150 runs the ROBOTIS `usb_to_dynamixel` sketch (`firmware/`). The PC
  talks to the servos directly through the Dynamixel SDK.
- All servos use Protocol 2.0 at 1 Mbps (the XL-320's maximum), with IDs 1–6 from base to tool.
- **The XL-320 is rated 7.4 V.** The OpenRB passes VIN (12 V) to every port, so the
  XL-320s get data and ground from the board and power from a separate buck converter.

## Quick start

```bash
python -m venv .venv
.venv/bin/pip install fastapi "uvicorn[standard]" dynamixel-sdk pyserial numpy pytest

.venv/bin/python server.py --sim            # no hardware
.venv/bin/python server.py                  # real arm on /dev/ttyACM0
.venv/bin/python server.py --lan            # also reachable from other devices on the WiFi
.venv/bin/python server.py --bench          # loose servos only: limits = full servo travel
```

Open http://localhost:8000. Camera controls: middle-drag orbits, right-drag or
Shift+middle-drag pans, and the scroll wheel zooms. Left-drag is reserved for the tool gizmo.

### Servo setup

`dxl_setup.py` scans the bus and changes IDs and baud rates (an alternative to Dynamixel Wizard):

```bash
.venv/bin/python dxl_setup.py scan
.venv/bin/python dxl_setup.py set-id --baud 57600 1 2     # one servo on the bus at a time
.venv/bin/python dxl_setup.py set-baud --baud 57600 2     # move it to 1 Mbps
```

## Code layout

| File | Purpose |
|---|---|
| `robot_config.py` | Joint geometry (URDF-style origin + axis), servo IDs, zero offsets, limits |
| `kinematics.py` | FK, geometric Jacobian, damped-least-squares IK with restarts, soft-orientation IK for teleop |
| `dxl_bus.py` | Mixed XM430 / XL-320 bus driver, plus a simulated bus with the same API |
| `server.py` | FastAPI + WebSocket server and the 50 Hz control loop |
| `static/index.html` | Browser GUI (three.js) |
| `dxl_setup.py` | ID/baud setup tool |
| `static/sim.js` | In-browser digital twin: JS port of the kinematics + control loop, same message protocol as the server |
| `export_demo.py` | Builds the static digital-twin site from the GUI and `robot_config.py` |
| `firmware/usb_to_dynamixel/` | OpenRB-150 pass-through sketch (ROBOTIS, Apache 2.0) |
| `tests/` | Kinematics tests (FK/IK round trips, Jacobian vs finite differences, tick conversion) and JS-vs-Python twin checks |

## Status

- Done: the servo bus, setup tooling, GUI, teleoperation and LAN access. Tested on all
  six servos on a bench (unmounted) and in simulation.
- Not done: the arm geometry in `robot_config.py` is still **placeholder** dimensions.
  Next come the real CAD dimensions, zero-offset calibration after assembly, and
  testing on the assembled arm.
