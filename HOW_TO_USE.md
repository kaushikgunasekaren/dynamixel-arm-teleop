# How to use the Dynamixel arm

A step-by-step guide, from a box of parts to driving the arm from a browser and running a
policy trained in Isaac Lab. For what each file does, see [README.md](README.md).

**Contents**

1. [What you need](#1-what-you-need)
2. [Wiring and power](#2-wiring-and-power)
3. [Install the software](#3-install-the-software)
4. [Set up the servos (IDs and baud rate)](#4-set-up-the-servos-ids-and-baud-rate)
5. [Try the GUI without hardware](#5-try-the-gui-without-hardware)
6. [Using the GUI](#6-using-the-gui)
7. [Test loose servos on a bench](#7-test-loose-servos-on-a-bench)
8. [Assemble and calibrate](#8-assemble-and-calibrate)
9. [Run the real arm](#9-run-the-real-arm)
10. [Control it from a phone or another laptop](#10-control-it-from-a-phone-or-another-laptop)
11. [When the CAD changes](#11-when-the-cad-changes)
12. [Isaac Sim / Isaac Lab: simulate, train, deploy](#12-isaac-sim--isaac-lab-simulate-train-deploy)
13. [Troubleshooting](#13-troubleshooting)

All commands are run from the project folder unless a step says otherwise:

```bash
cd "~/Documents/School/RAS 455/Final Project"     # wherever you cloned the repo
```

---

## 1. What you need

| Part | Qty | Notes |
|---|---|---|
| Dynamixel **XM430-W350-T** | 3 | J1 base yaw, J2 shoulder, J3 elbow |
| Dynamixel **XL-320** | 3 | J4 forearm roll, J5 wrist pitch, gripper |
| ROBOTIS **OpenRB-150** | 1 | USB-to-servo bridge |
| **12 V** power supply | 1 | ~5 A; feeds the OpenRB VIN and the XM430s |
| **Buck converter** to 7.4 V | 1 | ≥ 1 A; powers the XL-320s |
| USB cable (data) | 1 | USB-A to the board's USB port worked best |
| Adapter cable JST (X-series) ↔ Molex (XL-320) | 1 | data + ground only, see below |
| Printed parts + screws | | from the CAD (`CAD/ARM.step`, not in the public repo) |

## 2. Wiring and power

```
laptop ──USB──► OpenRB-150 ──port A──► XM430 ID 1 ─► XM430 ID 2 ─► XM430 ID 3        (12 V)
                    ▲      └─port B──► [adapter] ─► XL-320 ID 4 ─► ID 5 ─► ID 6       (7.4 V)
             12 V on VIN                   ▲
                                 buck converter 7.4 V
```

* **Dynamixel connectors are not "in" and "out".** Both connectors on a servo are wired
  in parallel, and all four OpenRB ports are the same bus. Chain them in any order; the
  software finds each servo by its **ID**.
* **The OpenRB needs 12 V on VIN.** On this laptop it did not even appear over USB until
  VIN was powered.
* **Never put 12 V on an XL-320.** It is rated 7.4 V. The OpenRB passes VIN to every port,
  so the XL-320 branch goes through an adapter that takes **only DATA and GND** from the
  OpenRB and **VDD from the buck converter**:

  ```
  OpenRB port (JST)           XL-320 (Molex)
    GND  ─────────────────────── GND ──┐
    VDD (12 V)  ✂ not connected        │
    DATA ─────────────────────── DATA  │
                buck OUT+ ───────────── VDD
                buck OUT− ─────────────┘   (common ground)
  ```
  Set the buck output to 7.4 V with a multimeter **before** connecting a servo, and check
  the connector pinouts against the ROBOTIS e-manual.
* Power-up check: each servo's LED blinks once when it gets power.

## 3. Install the software

**Project environment** (Python 3.12+):

```bash
tools/setup.sh --dev          # .venv + every Python package (requirements-dev.txt); safe to re-run
# optional: tools/setup.sh --firmware (Arduino cores/libs), --isaac (Isaac Sim checks), --all
# by hand instead: python -m venv .venv && .venv/bin/pip install -r requirements-dev.txt
.venv/bin/python -m pytest -q tests          # should all pass
```

**OpenRB-150 firmware** (once per board): it must run the ROBOTIS *usb_to_dynamixel*
pass-through sketch (a copy is in `firmware/`). With `arduino-cli`:

```bash
arduino-cli config add board_manager.additional_urls \
  https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
arduino-cli core update-index && arduino-cli core install OpenRB-150:samd
arduino-cli lib install Dynamixel2Arduino
arduino-cli compile --fqbn OpenRB-150:samd:OpenRB-150 firmware/usb_to_dynamixel
arduino-cli upload  -p /dev/ttyACM0 --fqbn OpenRB-150:samd:OpenRB-150 firmware/usb_to_dynamixel
```

(The Arduino IDE works too: *File → Examples → OpenRB-150 → usb_to_dynamixel*.)
On Linux your user needs access to `/dev/ttyACM0` (the `uucp` or `dialout` group).

## 4. Set up the servos (IDs and baud rate)

Every servo needs a **unique ID** and the bus speed **1 Mbps** (the XL-320's maximum):

| ID | Servo | Joint |
|---|---|---|
| 1 | XM430 | J1 base yaw (mounted upside down: its horn is bolted to the base) |
| 2 | XM430 | J2 shoulder |
| 3 | XM430 | J3 elbow |
| 4 | XL-320 | J4 forearm roll |
| 5 | XL-320 | J5 wrist pitch |
| 6 | XL-320 | gripper |

New servos all answer as **ID 1** (XM430s at 57600 baud, XL-320s at 1 Mbps), so set them up
**one at a time**, with only that servo connected:

```bash
.venv/bin/python dxl_setup.py scan                        # finds it at every baud rate it might use
.venv/bin/python dxl_setup.py set-id --baud 57600 1 2     # e.g. an XM430 -> ID 2
.venv/bin/python dxl_setup.py set-baud --baud 57600 2     # XM430s only: -> 1 Mbps
.venv/bin/python dxl_setup.py set-id --baud 1000000 1 5   # e.g. an XL-320 -> ID 5 (already 1 Mbps)
```

Then chain everything and `scan` again: you should see IDs 1–6 at 1 000 000 baud.
The settings are stored in the servos, so this is a one-time job. Used servos may carry
leftover settings (for example a restricted position range); the GUI enforces its own limits.

## 5. Try the GUI without hardware

```bash
.venv/bin/python server.py --sim
```

Open **http://localhost:8000**, click **Enable torque**, and everything works on a simulated
arm. Stop the server with **Ctrl+C**. (The same GUI runs on the project's website as a
digital twin.)

## 6. Using the GUI

| Control | What it does |
|---|---|
| **Enable / Disable torque** | Servos are limp until enabled. Controls are greyed out while torque is off. |
| **E-STOP** (or **space bar**) | Cuts torque on every servo immediately. |
| **Joint sliders** | Move one joint. The slider shows the target; the number on the right is the measured angle. |
| **Home / Zero** | Go to the home pose (the CAD pose) / all joints 0 (arm pointing straight up). |
| **Open / Close gripper** | Gripper presets (set in `robot_config.py`, `GRIPPER["open"/"closed"]`). |
| **Speed** | Caps how fast every joint moves (fraction of 60°/s; the acceleration limit scales with it, so moves always ramp in and out). Start low on the real arm. |
| **Stop** | Freeze at the current position. |
| **Cartesian target** | Type X/Y/Z (mm) and roll/pitch/yaw (°), **Move (IK)**. *Use current* copies the tool pose. |
| **Jog** | Hold a button to step the tool along/around an axis (world axes for moves, tool axes for rotations). |
| **Teleoperation** | **Left-drag** the arrows on the yellow ball at the tool tip; the arm follows. **W** move, **E** rotate, **Q** world/tool axes. |

**Teleop ball colours:** yellow = exact pose reached, **blue** = tool tip reached but the
orientation is only approximate (normal for a 5-joint arm), red = out of reach.

**Camera:** middle-drag orbits, right-drag (or Shift + middle) pans, wheel zooms. Touch:
one finger orbits, two fingers zoom/pan, drag the arrows to move the tool.

The solid arm is the **measured** pose; the transparent copy is the **target**.

## 7. Test loose servos on a bench

Before the servos are mounted, `--bench` lets every joint use its full travel:

```bash
.venv/bin/python server.py --bench
```

**Never use `--bench` with the arm assembled** — it disables the real joint limits.

## 8. Assemble and calibrate

The software's joint angle **0 is the arm pointing straight up** (upper arm, forearm and
hand in one vertical line); **Home** is the CAD pose (the pose drawn in `CAD/ARM.step`). Each
servo needs to know which raw encoder value that is.

1. **Center the servos before mounting the horns.** With the bench server running, press
   **Zero** (every servo goes to its center), then **Disable torque**. Mount each horn so
   the joint points straight up. That way each joint has travel on both sides.
   An XM430 whose horn ended up off centre can be fixed without remounting: set its
   **Homing Offset** (address 20, torque off) so it reads 2048 when vertical. The XL-320
   has no homing offset, so remount its horn if it reads near 0 or 1023 when vertical.
2. **Pose the assembled arm straight up** by hand, torque off.
3. **Read the raw positions** (stop the server first, only one program can use the port):
   ```bash
   .venv/bin/python dxl_setup.py read
   ```
   Copy each printed `zero_tick=...` into that joint's entry in `robot_config.py`
   (`JOINTS` and `GRIPPER`).
4. **Check directions.** Start `server.py` (no `--bench`), enable torque at low speed, and
   nudge each slider a few degrees. If a joint turns the **opposite** way to the 3D view,
   set its `direction` to `-1` in `robot_config.py` and restart.
5. **Set real joint limits.** Move each joint slowly toward each end; where a bracket would
   hit something, put that angle (in radians) in the joint's `limits`.

The server **refuses to enable torque** if any joint is outside its configured limits, so a
wrong `zero_tick` shows up immediately instead of swinging the arm.

## 9. Run the real arm

```bash
.venv/bin/python server.py
```

On start it pings all six servos and checks their models; if one is missing it tells you
which. Then open http://localhost:8000, set a low **Speed**, **Enable torque**, and keep a
hand near the space bar (E-STOP).

Options: `--port /dev/ttyACM1` if the board shows up elsewhere, `--http-port 8080` for a
different web port.

## 10. Control it from a phone or another laptop

```bash
.venv/bin/python server.py --lan
```

It prints an address like `http://10.x.x.x:8000` and a **6-digit access code**. Open the
address on a device on the **same network** and enter the code (the laptop itself never
needs it). `--code 123456` picks the code yourself.

Campus WiFi (e.g. ASU) usually blocks devices from reaching each other. Use a **phone
hotspot** instead: connect the laptop to it, restart the server, and open the new address
on the phone.

## 11. When the CAD changes

The robot model is measured from the STEP file. After a CAD change:

1. Export **ARM.step** from Fusion (File → Export → STEP) into `CAD/`.
2. Regenerate the link meshes (needs OpenCascade, Python 3.12):
   ```bash
   uv venv -p 3.12 occ && uv pip install -p occ/bin/python cadquery-ocp numpy
   occ/bin/python tools/step_to_model.py CAD/ARM.step static/meshes
   ```
   The part-to-link grouping and joint axis points are listed at the top of
   `tools/step_to_model.py`; if parts were added or renamed, update them first.
3. Update `robot_config.py` (joint `origin_xyz`/`axis`, `TOOL_XYZ`) to match, and run the
   tests: `tests/test_kinematics.py::test_zero_pose_matches_cad` holds the CAD positions.
4. Rebuild the website twin and the Isaac model (sections below).

**Website twin:**
```bash
.venv/bin/python export_demo.py ~/Projects/kaushikgunasekaren.github.io/projects/dynamixel-arm/twin
```
then commit and push the website repo.

## 12. Isaac Sim / Isaac Lab: simulate, train, deploy

Requires Isaac Lab at `~/IsaacLab` (Isaac Sim 6.2). Run Isaac scripts with **Isaac Sim's
bundled Python from inside `~/IsaacLab`** (`./_isaac_sim/python.sh ...`), not
`isaaclab.sh -p`, which refuses to run next to the repo-local `~/IsaacLab/.venv`.

**Build the simulated robot** (URDF → USD) and check it against our kinematics:
```bash
tools/build_isaac_model.sh          # -> model/arm.urdf, model/usd/arm/arm.usda, then the sim check
```
The check should end with every joint within ~0.6° and the tool point matching within 0.000–0.07 mm.

**Train the reach policy** (~9 min on an RTX 4060 laptop GPU):
```bash
cd ~/IsaacLab
P="$HOME/Documents/School/RAS 455/Final Project"
./_isaac_sim/python.sh "$P/isaac/train_reach.py" --num_envs 1024 --max_iterations 800
./_isaac_sim/python.sh "$P/isaac/export_policy.py" logs/rsl_rl/dxl_reach/<run>/model_799.pt "$P/model/reach_policy.npz"
./_isaac_sim/python.sh "$P/isaac/train_reach.py" play --checkpoint logs/rsl_rl/dxl_reach/<run>/model_799.pt --viz kit
```

**Run the policy** on the simulated or real robot, through the same server as the GUI:
```bash
.venv/bin/python server.py --sim              # or the real robot; Enable torque in the GUI
.venv/bin/python isaac/run_policy.py model/reach_policy.npz --target 0.05 -0.34 0.15 --duration 8
```
The bridge low-pass filters the joint-velocity estimate and smooths the joint targets
(`--vel-filter 0.7 --smooth 0.7` by default). Without them the arm visibly jitters: positions
arrive in encoder steps, so the finite-difference velocity is noisy, the policy reacts to that
noise, and its corrections cause real motion. `--smooth 0 --vel-filter 0` turns both off.

Targets are in metres in the base frame and should be inside the training box
(x −0.10…0.10, y −0.40…−0.30, z 0.08…0.24, the region the measured joint limits reach
comfortably). The policy starts from HOME. On the real arm: calibrate first (section 8),
low speed, hand on E-STOP.

More detail (what's estimated, real2sim tuning) is in [isaac/README.md](isaac/README.md).

## 13. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| Laptop doesn't see the OpenRB (`/dev/ttyACM0` missing) | Power **12 V on VIN**; use a data-capable cable (USB-A worked when USB-C↔C did not). |
| Board is seen, but `scan` finds nothing | Servos unpowered or chain unplugged (LEDs should blink at power-up); OpenRB not running the pass-through sketch (it then ignores everything; reflash, section 3). |
| A servo is missing from a chained `scan` | Duplicate ID (set them one at a time) or a loose cable — add servos back one by one. |
| `server.py`: *Some servos did not respond* | Lists the missing joints: check their ID, baud (1 Mbps), power, and that it's the right model. |
| *address already in use* | Another server is running: Ctrl+C it (or `pkill -f server.py`). |
| *Torque refused, outside joint limits* | Calibrate (`zero_tick`, section 8), or move the joint into range by hand. |
| Sliders do nothing | Torque is off — click **Enable torque**. |
| GUI says *bus error* | A read/write failed (loose cable, power dip). It retries every cycle; E-STOP still works. |
| Phone can't open the page with `--lan` | Network isolation (campus WiFi): use a phone hotspot. |
| `isaaclab.sh`: *cannot be combined with a Python virtual environment* | Use `./_isaac_sim/python.sh` from inside `~/IsaacLab` (section 12). |
| Isaac training: *observation contains NaN* | The USD was built with `--fix_base`; rebuild with `tools/build_isaac_model.sh`. |
| Website still shows the old version | Hard refresh (Ctrl+Shift+R); GitHub Pages caches for 10 minutes. |
