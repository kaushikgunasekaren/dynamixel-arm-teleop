# Status and remaining work (as of 2026-12-09)

> **Disclaimer:** this is a work-in-progress RAS 455 final project. The software stack
> (GUI, kinematics, servo driver, Bluetooth bridge, Isaac Sim model and reinforcement-learning
> policy) has been calibrated on the assembled arm, and the GUI, Home, the show routine and
> earlier reach policies have been run on it. Keep a hand on the 12 V supply while torque is on.

## What is in this repo

| Area | Where |
|---|---|
| Python control stack (FK/IK, servo bus, FastAPI server, setup tool) | `kinematics.py`, `dxl_bus.py`, `server.py`, `dxl_setup.py`, `robot_config.py` |
| Browser GUI + in-browser digital twin | `static/`, `export_demo.py` |
| Bluetooth teleop (laptop/phone → XIAO ESP32-S3 → OpenRB-150) | `ble_bus.py`, `static/ble.js`, `firmware/esp32_ble_bridge/`, `firmware/openrb_ble_bridge/` |
| OpenRB USB pass-through firmware | `firmware/usb_to_dynamixel/` |
| Robot model (URDF, mass properties, meshes from the CAD) | `model/arm.urdf`, `model/mass_props.json`, `static/meshes/`, `tools/` |
| Isaac Sim / Isaac Lab USD (`.usda`) | `model/usd/arm/arm.usda` + `model/usd/arm/payloads/` |
| Isaac Lab reach task, training, export, sim2real bridge | `isaac/` (see `isaac/README.md`) |
| Trained policy (deployable NumPy weights) | `model/reach_policy.npz` |
| Full training runs (PPO, 1024 envs, 800 iterations) | `training/reach_run_2026-12-09/` (current policy: rebuilt arm, seed 7), `training/reach_run_2026-12-07c/` (J2/J3 re-measured, superseded), `training/reach_run_2026-12-07b/` (reassembled arm, elbow limit 67°), `training/reach_run_2026-12-07/` (before the reassembly, superseded) and `training/reach_run_2026-12-01/` (first policy, superseded) — checkpoints `model_*.pt`, TensorBoard `events.out.tfevents.*`, `params/` (env + agent config); the first run also has `exported/` (ONNX + TorchScript) |
| Tests | `tests/` |

**Not included:** the team CAD (`CAD/ARM_455.f3z`, `ARM.step`, `ARM.usdz`, `ARM_455.stl`).
It is shared by the project team and kept out of this public repo until the team agrees to publish it.

## Done

- [x] Mixed XM430 / XL-320 bus driver, ID/baud setup tool; full bus (IDs 1–6 @ 1 Mbps) verified on the replacement OpenRB-150
- [x] Kinematics measured from the CAD STEP (FK reproduces every joint axis and the fingertip at the CAD pose); DLS IK
- [x] Browser GUI, teleop gizmo, LAN mode with access code, simulator, static digital twin
- [x] Bluetooth bridge (XIAO ESP32-S3 BLE NUS → OpenRB Serial3) verified end to end on the bench
- [x] URDF → USD for Isaac Sim; sim tracks within 0.6°, sim tool point matches `kinematics.py`
- [x] PPO reach-and-hold policy trained in Isaac Lab (median 4–6 mm hold error in sim) and runnable through `server.py`

- [x] Arm assembled and calibrated (2026-12-04): joint 0 = arm pointing straight up, HOME = display pose
      close to the CAD pose (the elbow bracket stops J3 at ~70°, so HOME bends it 65°)
- [x] Joint directions checked (J3 reversed) and joint limits measured on the assembled arm
- [x] OpenRB firmware re-flashed with the new zeros, limits and HOME
- [x] Home tested on the real arm
- [x] Reach policy retrained for the measured limits / vertical zero (2026-12-07; sim-tested only)
- [x] Isaac USD rebuilt and reach policy retrained for the reassembled arm (2026-12-07 late; sim-tested only)
- [x] Motion smoothing: acceleration-limited trajectories (`motion.py`) in the server and twin; OpenRB streams per-point servo speeds

- [x] Joint synchronisation: arm joints start and finish every move together (`motion.sync_limits`, `SYNC_JOINTS`)
- [x] Gripper stall guard (stops squeezing before the XL-320 trips overload) + `reboot` command / GUI button for latched servo errors.
      Over USB it runs in `server.py`; over Bluetooth in the OpenRB firmware (it reads the gripper's load itself every 40 ms),
      flashed and tested 2026-12-09: held a block at -7° with no error (squeeze cut from 3° to 1° after 3° tripped overload
      after ~10-20 s; re-test a 30 s hold). Over Bluetooth the GUI's Reboot button doesn't work: reboot ID 6 over USB.
- [x] Bus reads/writes retry (with a port flush) on a dropped XL-320 reply

- [x] Rebuild recalibrated (2026-12-09): J2 horn re-seated at the servo centre (+ Homing Offset −69), J3 Homing Offset +8 and
      direction flipped, new limits (J2 −99..104, J3 −103..103, J4 −141..149, J5 −125..108, gripper −22..28); OpenRB flashed
- [x] Power: one daisy chain with the buck inline after ID 3 (XM 12 V, XL 7.2 V verified)
- [x] Demo: `tools/demo.sh` (phone GUI over Wi-Fi + Bluetooth link + Isaac Sim mirror `isaac/mirror.py` in a
      studio scene with a tool-tip trail; the demo survives the Isaac window closing and reopens it)
- [x] J1 servo housing moved into the base in the model (rebuild); new J4 / J5 / gripper zeros (511 / 429 / 213)
- [x] Show routine (`show.py`, GUI "Play show", ~107 s): look around, wave, pick and place a 25 mm block (fingertips 15 mm
      above the table), circle, figure eight, rising spiral, five-joint sine dance, twirl and bow. The first version ran on
      the real arm 2026-12-09; the block grasp height and the multi-axis moves are sim-tested only. The Isaac scene has the
      block, which the show picks and places
- [x] XL-320 jitter on multi-joint moves fixed: joint sync no longer slows the XL-320s, 30 deg/s floor
- [x] Reach policy retrained for the rebuilt arm (2026-12-09, Isaac 4.6 mm / 100%; sim-tested, see isaac/README.md)
- [x] `tools/setup.sh` + `requirements*.txt`: a fresh clone installs everything it needs

## To do

1. [x] **Retrained reach policy run on the real arm** (2026-12-07, reassembled arm, USB, from HOME):
       (−0.08, −0.36, 0.20) held at 8.9 mm median, (0.05, −0.34, 0.15) at 12.4 mm with the elbow on its
       67° limit. Error is mostly gravity sag (tool ~8 mm low). Next: XM integral gain and/or real2sim.
1d. [ ] **Hold still and on target**: the hold-still experiment cut movement to 1.6–4 mm at 2 of 3 targets but
       settled ~20 mm short (isaac/README.md). Next: incremental (integrating) actions, weaker tool-speed penalty.
1c. [x] **Domain-randomised policy on the real arm** (now the default): 3.5–8.6 mm median at the same 3 targets, bobbing
       largely gone. Still above the ~5 mm a grasp needs: see docs/pick_place_plan.md.
1b. [x] **2026-12-09 policy on the real arm** (USB, unfiltered): 10.2–14.4 mm median at 3 targets (sim 2.6–5.2 mm).
       It reaches 2–4 mm, then bobs vertically ±10 mm (~1.5 s period). Next: fit the shoulder/elbow dynamics
       (real2sim) and/or retrain with randomised gains and delay so the policy damps that.
2. [ ] **Bluetooth range:** fit the XIAO's external antenna (was only −96 dBm), retest `server.py --ble`.
3. [x] **Bluetooth PIN** flashed and tested 2026-12-07: every connection starts locked until `PIN <code>`
       (3 wrong tries → dropped + 30 s lockout); `server.py --ble --ble-pin` refuses a wrong PIN and reads the
       servos with the right one. `ble.js` prompts for it. The PIN is sent in the clear (stops casual
       connects, not a radio sniffer). The OpenRB side (per-point servo speeds) was flashed the same day.
4. [x] Website twin and Status pushed (site 2665122).
5. [x] Rebuilt the Isaac USD from the new URDF and retrained the policy in the new joint convention (2026-12-07).

## Next week: pick-and-place loop

- [ ] Pick-and-place policy shown in an endless loop between the two pads: plan in
      [docs/pick_place_plan.md](docs/pick_place_plan.md) (learned "place the tool pointing down" policy +
      sequencer + grasp check, IK fallback; end-to-end grasping as a stretch goal)

## Later / nice to have

- [ ] real2sim: measure the Bluetooth delay (~0.3 s) and model it as an action delay; log real step responses over
      USB at 50 Hz and fit each joint's PD gains / armature / friction in Isaac; weigh the printed links
- [ ] sim2real: retrain with domain randomisation (action delay 0–300 ms, gains ±30 %, masses ±20 %, observation
      noise); evaluate on the real arm at the 7 standard targets, scoring from the measured joints
- [ ] Root-cause why the original three XL-320s died on 2026-12-01 (check the buck output is ~7.4 V before powering)
- [ ] Decide with the team whether the CAD can be published
- [ ] Final report / presentation material (photos, video of the real arm)
