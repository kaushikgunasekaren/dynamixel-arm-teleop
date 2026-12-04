# Status and remaining work (as of 2026-12-03)

> **Disclaimer:** this is a work-in-progress RAS 455 final project. The software stack
> (GUI, kinematics, servo driver, Bluetooth bridge, Isaac Sim model and reinforcement-learning
> policy) runs in simulation and on loose servos on a bench, but **it has not yet been run on
> the assembled arm.** Calibration values in `robot_config.py` (`zero_tick`, `direction`,
> `limits`) are placeholders until the steps below are done. Do not run the real arm without
> `--bench` limits or a hand on the E-STOP until calibration is finished.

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
| Full training run (PPO, 1024 envs, 800 iterations) | `training/reach_run_2026-12-01/` — checkpoints `model_*.pt`, TensorBoard `events.out.tfevents.*`, `params/` (env + agent config), `exported/` (ONNX + TorchScript) |
| Tests | `tests/` |

**Not included:** the team CAD (`CAD/ARM_455.f3z`, `ARM.step`, `ARM.usdz`, `ARM_455.stl`).
It is shared by the project team and kept out of this public repo until the team agrees to publish it.

## Done

- [x] Mixed XM430 / XL-320 bus driver, ID/baud setup tool; full bus (IDs 1–6 @ 1 Mbps) verified on the replacement OpenRB-150
- [x] Kinematics measured from the CAD STEP (FK reproduces every joint axis and the fingertip at zero); DLS IK
- [x] Browser GUI, teleop gizmo, LAN mode with access code, simulator, static digital twin
- [x] Bluetooth bridge (XIAO ESP32-S3 BLE NUS → OpenRB Serial3) verified end to end on the bench
- [x] URDF → USD for Isaac Sim; sim tracks within 0.6°, sim tool point matches `kinematics.py`
- [x] PPO reach-and-hold policy trained in Isaac Lab (median 4–6 mm hold error in sim) and runnable through `server.py`

## To do — tomorrow morning (2026-12-04)

1. [ ] **Assemble the arm.** Servos are centred (XM 2048, XL 512): mount every horn in the CAD pose without
       rotating the shafts. Wait for/confirm the teammate's final CAD first.
2. [ ] **Calibrate** (HOW_TO_USE.md §8): pose arm in CAD pose, torque off, `.venv/bin/python dxl_setup.py read`,
       copy each `zero_tick` into `robot_config.py` (`JOINTS` and `GRIPPER`).
3. [ ] **Check joint directions** at low speed; set `direction = -1` where a joint moves opposite to the 3D view.
4. [ ] **Set real joint limits** (`limits` in radians) where brackets collide.
5. [ ] **Sync the OpenRB BLE firmware** — `firmware/openrb_ble_bridge` keeps its own copy of `zero_tick`/limits;
       copy the new values in and re-flash (`arduino-cli`, FQBN `OpenRB-150:samd:OpenRB-150`).
6. [ ] **Bluetooth range:** fit the XIAO's external antenna (was only −96 dBm), retest `server.py --ble`.
7. [ ] **Bluetooth security:** the BLE bridge has no PIN/pairing — anyone in range can connect and move the arm.
       Add a pairing PIN or a command passphrase before demoing in public.
8. [ ] **Test on the assembled arm:** GUI teleop first, then the Isaac reach policy (`isaac/run_policy.py`)
       with E-STOP ready.
9. [ ] **Regenerate the website twin** after `robot_config.py` changes:
       `.venv/bin/python export_demo.py ~/Projects/kaushikgunasekaren.github.io/projects/dynamixel-arm/twin`,
       then push the site (its Bluetooth commit is still local) and update the site's Status section.

## Later / nice to have

- [ ] real2sim: weigh links, fit armature and PD gains to logged servo responses, retrain the policy
- [ ] Root-cause why the original three XL-320s died on 2026-12-01 (check the buck output is ~7.4 V before powering)
- [ ] Decide with the team whether the CAD can be published
- [ ] Final report / presentation material (photos, video of the real arm)
