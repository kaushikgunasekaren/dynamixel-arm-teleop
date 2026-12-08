# Status and remaining work (as of 2026-12-07)

> **Disclaimer:** this is a work-in-progress RAS 455 final project. The software stack
> (GUI, kinematics, servo driver, Bluetooth bridge, Isaac Sim model and reinforcement-learning
> policy) has been calibrated on the assembled arm, but only the GUI and Home have been run on
> it so far. Keep a hand on the 12 V supply while torque is on.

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
| Full training runs (PPO, 1024 envs, 800 iterations) | `training/reach_run_2026-12-07/` (current policy: measured limits, starts at HOME) and `training/reach_run_2026-12-01/` (first policy, superseded) — checkpoints `model_*.pt`, TensorBoard `events.out.tfevents.*`, `params/` (env + agent config); the first run also has `exported/` (ONNX + TorchScript) |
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
- [x] Motion smoothing: acceleration-limited trajectories (`motion.py`) in the server and twin; OpenRB streams per-point servo speeds

## To do

0. [ ] **Retrain the reach policy for the reassembled arm (2026-12-07).** The J2 module was turned round
       at reassembly (with J3–J6 attached): J2/J3 directions flipped, J4's forearm is modelled with a fixed
       180° roll, HOME's wrist is now +25°, and the limits were re-measured (J1 ±90). `model/reach_policy.npz`
       was trained on the old model: do not run it until it is retrained (rebuild the USD first).
1. [ ] **Try the retrained reach policy on the real arm** (sim only so far). Retrained 2026-12-07 for
       the measured limits and the vertical zero (USD rebuilt, episodes start at HOME, targets in
       x −0.10..0.10, y −0.40..−0.30, z 0.08..0.24 m). On `server.py --sim` it holds 5 of 7 test
       targets at a 5–8 mm median; the near, low corner is worse (16–30 mm). Low GUI speed, hand on the
       12 V supply, targets ≥ 0.33 m out from the base axis first.
2. [ ] **Bluetooth range:** fit the XIAO's external antenna (was only −96 dBm), retest `server.py --ble`.
3. [x] **Bluetooth PIN** flashed and tested 2026-12-07: every connection starts locked until `PIN <code>`
       (3 wrong tries → dropped + 30 s lockout); `server.py --ble --ble-pin` refuses a wrong PIN and reads the
       servos with the right one. `ble.js` prompts for it. The PIN is sent in the clear (stops casual
       connects, not a radio sniffer). The OpenRB side (per-point servo speeds) was flashed the same day.
4. [x] Website twin and Status pushed (site 2665122).
5. [x] Rebuilt the Isaac USD from the new URDF and retrained the policy in the new joint convention (2026-12-07).

## Later / nice to have

- [ ] real2sim: weigh links, fit armature and PD gains to logged servo responses, retrain the policy
- [ ] Root-cause why the original three XL-320s died on 2026-12-01 (check the buck output is ~7.4 V before powering)
- [ ] Decide with the team whether the CAD can be published
- [ ] Final report / presentation material (photos, video of the real arm)
