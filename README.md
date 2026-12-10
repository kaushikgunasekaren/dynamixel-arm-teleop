# Dynamixel Arm Teleop

> **⚠️ Work in progress:** runs in simulation and on bench servos, but the arm is not yet assembled or
> calibrated. See **[TODO.md](TODO.md)** for what is done and what still needs to be completed.

Browser-based control and teleoperation for a 6-servo robot arm (5 joints + a gripper)
built from 3 × Dynamixel XM430-W350-T and 3 × XL-320 servos on a ROBOTIS OpenRB-150.
The robot model (joint axes, tool point and link meshes) is measured from the arm's CAD.
RAS 455 final project at Arizona State University (in progress).

Drag the end effector in a 3D view and the arm follows: the server solves inverse
kinematics on every update and streams speed-limited joint targets to the servos.
The GUI can also be opened from a phone or another laptop on the same WiFi.

**New here? Start with [HOW_TO_USE.md](HOW_TO_USE.md)** — wiring, servo setup, calibration, the GUI, and Isaac Lab training, step by step.

**Just need to drive the arm?** [PRESENTATION.md](PRESENTATION.md) is a short step-by-step for running it from your own laptop.

**Live digital twin (no robot needed):** https://kaushikgunasekaren.github.io/projects/dynamixel-arm/twin/

## Features

- **Teleoperation:** left-drag a gizmo on the tool tip to move or rotate it.
  If the exact pose is out of reach, the IK solver still puts the tool tip where
  you dragged it and keeps the orientation as close as possible. For a 5-DOF arm,
  this is the usual case.
- **Joint sliders, Cartesian XYZ/RPY targets, and jog buttons** (world or tool axes).
- **Live 3D view** of the real CAD geometry (one mesh per link) at the measured pose, plus a
  transparent copy of the arm at the target pose. **Gripper** open/close buttons and slider.
- **Safety:** E-STOP button and space bar. Torque-off skips the position read and retries.
  Joint targets are clamped to limits, and motion is smoothed server-side (`motion.py`):
  every joint ramps up, cruises at the speed limit and brakes into its target
  (60°/s and 180°/s² at 100% speed), so moves start and stop without a jolt.
  Torque can't be enabled while any joint is outside its configured limits.
- **Mixed servo bus:** XM430 and XL-320 have different control tables. Each model group
  gets its own sync write. Sync writes are never answered, so no stray status
  packets corrupt the next read.
- **Bluetooth (`--ble`, or the GUI's Connect Bluetooth button):** through the XIAO ESP32-S3
  bridge. Every connection starts locked until the client sends the bridge's PIN
  (`--ble-pin <code>` or `DXL_BLE_PIN`; the browser asks for it). The PIN lives in
  `firmware/esp32_ble_bridge/ble_pin.h`, which is gitignored: copy `ble_pin.h.example`.
- **Wireless access (`--lan`):** serves the GUI on the local network.
  Other devices need a 6-digit access code; the laptop itself doesn't.
- **Simulator (`--sim`)** for running everything with no hardware.
- **Static digital twin (`export_demo.py`):** a server-free build of the GUI. The kinematics
  and control loop are ported to JavaScript (`static/sim.js`, tested against the Python version),
  so it can be hosted on any static site. It can't control a robot.

## Hardware

```
laptop ──USB──► OpenRB-150 ──TTL bus──► XM430 ID1 ─► ID2 ─► ID3 ─► buck (12 → 7.4 V) ─► XL-320 ID4 ─► ID5 ─► ID6
  └──Bluetooth──► XIAO ESP32-S3 ──UART──┘  (bridge; the laptop over USB has priority)
```

- The OpenRB-150 runs the ROBOTIS `usb_to_dynamixel` sketch (`firmware/`). The PC
  talks to the servos directly through the Dynamixel SDK.
- All servos use Protocol 2.0 at 1 Mbps (the XL-320's maximum), with IDs 1–6 from base to tool:

  | ID | Servo | Joint |
  |---|---|---|
  | 1 | XM430 | J1 base yaw (housing fixed in the base, horn turns link 1; until 2026-12-09 it was mounted upside down) |
  | 2 | XM430 | J2 shoulder |
  | 3 | XM430 | J3 elbow |
  | 4 | XL-320 | J4 forearm roll (axis along the forearm) |
  | 5 | XL-320 | J5 wrist pitch |
  | 6 | XL-320 | gripper jaw (not part of the IK chain) |
- **The XL-320 is rated 7.4 V.** The OpenRB passes VIN (12 V) to every port, so the bus is one
  daisy chain with a buck converter wired in after ID 3 (since 2026-12-09): the XM430s run on
  12 V, the buck passes data and ground through and feeds the XL-320s 7.4 V. `server.py` shows
  each servo's supply voltage (XM ~12 V, XL ~7.2 V); an XL-320 reading 12 V means the buck is
  bypassed: cut power at once.

## Quick start

```bash
tools/setup.sh --dev          # .venv + every Python package (requirements-dev.txt); safe to re-run
# optional: tools/setup.sh --firmware (Arduino cores/libs), --isaac (Isaac Sim checks), --all
# by hand instead: python -m venv .venv && .venv/bin/pip install -r requirements-dev.txt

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

## Demo: phone GUI + Isaac Sim mirror

```bash
tools/demo.sh            # arm over Bluetooth; add --usb to use the cable instead
```

It starts `server.py --ble --lan` and `isaac/mirror.py`, and prints the address, a QR code and a
6-digit access code for the phone. On the phone, open the address (any browser: the laptop does
the Bluetooth), enter the code and drive the arm; the Isaac Sim window on the laptop shows the
real arm live (measured servo positions, with a red dot on the IK target while the arm moves to
it, and a glowing trail behind the tool tip, in a small studio scene: table, pick and place pads,
three-point lighting; `--plain` for a bare grid). If the Isaac window closes, the demo keeps the arm
running and reopens it. Phone and laptop must be on the same network: campus Wi-Fi blocks
phone-to-laptop traffic, so put the laptop on the phone's hotspot (no restart needed).
Ctrl+C ends the demo and turns torque off, so rest the arm first.

**The show.** After *Enable torque*, the GUI's **▶ Play show** button plays a ~2 min routine
(`show.py`): wake up and look around, wave, pick and place a 25 mm block (tool pointing down, fingertips down to 15 mm above the table), draw a circle and a figure eight, a rising spiral, a five-joint sine-wave dance
in the air, a forearm twirl and a bow, ending at HOME. It runs through the normal controller
(limits, speed ramps, joint sync), so the phone's 3D view and the Isaac window follow it live.
Any other command (a slider, Home, the gizmo, Stop, E-STOP) takes over immediately, and when
the show ends the arm is yours. The gripper's stall guard (hold on contact instead of tripping the XL-320's overload
shutdown) runs in `server.py` over USB and in the OpenRB firmware over Bluetooth. Every waypoint and the path into it is checked against the
joint limits and the table height when the server starts (`tests/test_show.py`).

## Code layout

| File | Purpose |
|---|---|
| `robot_config.py` | Joint geometry measured from the CAD (URDF-style origin + axis; zero = arm vertical, HOME = CAD pose), servo IDs, zero offsets, limits, gripper, tool point |
| `tools/step_to_model.py` | Exports per-link meshes and mass properties from the STEP file (OpenCascade) |
| `static/meshes/` | Link meshes (STL, metres, each in its joint frame) used by the GUI |
| `model/mass_props.json` | Per-part volume and centre of mass, for the physics model |
| `tools/make_urdf.py` | Generates `model/arm.urdf` from `robot_config.py`, the meshes and mass properties |
| `tools/build_isaac_model.sh` | URDF → USD with Isaac Lab, then the simulation check (one command) |
| `docs/presentation/` | How-it-works slides: `presentation.pdf` (10 slides) and its HTML source `slides.html` (re-export: `chromium --headless --no-pdf-header-footer --print-to-pdf=presentation.pdf slides.html`) |
| `docs/ik_demo_points.md` | Checked Cartesian targets to type into the GUI to show IK (full pose, position only, and two failures) |
| `docs/pick_place_plan.md` | Plan for the pick-and-place policy loop |
| `show.py` | The demo routine behind the GUI's Play show button |
| `tools/setup.sh` | Fresh-clone setup: `.venv` + `requirements*.txt`; `--firmware` Arduino cores/libs, `--isaac` Isaac checks, `--cad` CAD tool env |
| `tools/demo.sh` | The demo: server (Bluetooth or USB, phone GUI over Wi-Fi) + Isaac Sim mirror |
| `tools/calibrate.py` | After a rebuild: raw zero ticks in the calibration pose, live angles and limit sweeps |
| `model/usd/arm/arm.usda` | The robot for Isaac Sim / Isaac Lab (fixed base, 5 joints + gripper, `tcp` frame) |
| `isaac/arm_cfg.py`, `isaac/check_sim.py` | Isaac Lab `ArticulationCfg` and a sim-vs-FK check (see `isaac/README.md`) |
| `isaac/mirror.py` | Live Isaac Sim copy of the real arm (listens to `server.py`; drives nothing) |
| `isaac/dxl_reach.py`, `isaac/train_reach.py`, `isaac/export_policy.py`, `isaac/run_policy.py` | Reach task, training launcher, policy export, and the sim2real bridge that runs the policy through `server.py` |
| `model/reach_policy.npz` | Trained reach policy (NumPy weights) |
| `training/reach_run_2026-12-07c/` | The current policy's full Isaac Lab PPO run (J2/J3 re-measured, seed 7): checkpoints, TensorBoard log, env/agent params. Older runs: `reach_run_2026-12-07b/` (elbow limit 67°), `reach_run_2026-12-07/` (before the reassembly), `reach_run_2026-12-01/` (first policy) |
| `training/reach_run_2026-12-01/` | The first run (placeholder limits, CAD-pose zero; superseded): checkpoints, TensorBoard log, env/agent params, ONNX/TorchScript export |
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

Full checklist: [TODO.md](TODO.md).

- Done: the servo bus, setup tooling, GUI, teleoperation and LAN access. Tested on
  servos on a bench (unmounted) and in simulation. The kinematics now come from the CAD
  (STEP): at zero, FK reproduces every joint axis and the fingertip point exactly.
- Isaac Sim / Isaac Lab model built from the same data (URDF → USD). In simulation every joint
  tracks within 0.6° and the simulated tool point matches `kinematics.py` exactly (0.000 mm).
- A reach-and-hold policy trained with PPO in Isaac Lab runs through the same server as the GUI;
  on the simulated robot it holds targets at a median of 4-6 mm.
- Not done: zero-offset calibration after assembly (`zero_tick` / `direction` in
  `robot_config.py`), real joint limits, testing on the assembled arm, and real2sim tuning
  (weighing the links, fitting armature and gains to logged servo responses).
