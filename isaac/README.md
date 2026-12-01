# Isaac Sim / Isaac Lab model

The simulated arm is generated from the **same model** the GUI and the real robot use, so
sim and hardware can't drift apart:

```
CAD/ARM.step ──tools/step_to_model.py──► static/meshes/*.stl + model/mass_props.json
robot_config.py (joint axes/offsets/limits measured from the STEP) ─┐
                                                                    ├─ tools/make_urdf.py ─► model/arm.urdf
                                  Isaac Lab convert_urdf.py ◄───────┘
                                          │
                                          ▼
                                model/usd/arm/arm.usda  ──►  isaac/arm_cfg.py (ArticulationCfg)
```

Rebuild everything and run the check in one step:

```bash
tools/build_isaac_model.sh
```

`isaac/check_sim.py` drives the simulated arm through four poses and compares the
simulated tool point with `kinematics.py`'s FK. Current result: every joint is within
0.6° of its target, and the sim-vs-FK tool point is within **0.07 mm**.

## Using it in Isaac Lab

```python
import sys; sys.path.insert(0, "<project>/isaac")
from arm_cfg import DXL_ARM_CFG, ARM_JOINTS, GRIPPER_JOINT, TCP_BODY

robot_cfg = DXL_ARM_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")   # in an InteractiveSceneCfg
```

* Joints: `joint1..joint5` (the arm, same order and zero as the real robot), `gripper`.
* `tcp` is the body between the fingertips (robot_config `TOOL_XYZ`/`TOOL_RPY`).
* Joint angle 0 is the CAD pose, which is also the real robot's zero after calibration,
  so a policy's joint targets go to the hardware unchanged (through `server.py` /
  `dxl_bus.py`, which convert radians to servo ticks).

Run Isaac Lab scripts with Isaac Sim's bundled Python from `~/IsaacLab`:
`./_isaac_sim/python.sh my_script.py`. The repo-local `~/IsaacLab/.venv` is a separate
environment, and `isaaclab.sh -p` refuses to combine it with the downloaded Isaac Sim.

## What is estimated (tune these for real2sim)

| Quantity | Where | Current value | How to measure |
|---|---|---|---|
| Link masses | `tools/make_urdf.py` (`PRINT_DENSITY`, servo datasheet masses) | ~600 g total | weigh each printed link |
| Armature (gearbox inertia) | `isaac/arm_cfg.py` | 0.01 (XM430), 0.002 (XL-320) kg·m² | fit to logged step responses |
| Drive stiffness/damping | `isaac/arm_cfg.py` | 80 / 3 (XM430), 2 / 0.05 (XL-320) | match real tracking error and settling time |
| Collision shapes | converter default | one convex hull per link mesh | use convex decomposition for contact-rich tasks |

Real2sim loop: log joint step responses on the real arm through `dxl_bus.py`, replay the
same targets in sim, and adjust armature/gains/masses until the curves overlap.

## Things that were fixed along the way

* `rigid_props` / `articulation_props` must target `{"/.*": [...]}`: the converted USD keeps
  the articulation root below the spawn prim, so a bare cfg silently does nothing.
* Without armature and with few solver iterations, J1 (vertical axis!) settled ~10° off target
  under gravity: a solver-convergence artefact from the very light `tcp`/finger bodies.

## Reach task: train in Isaac Lab, run on the robot

`isaac/dxl_reach.py` is a position-reach task (Isaac Lab's reach environment adapted to this
arm): move the tool point to a random target in a 30 x 20 x 25 cm box in front of the arm
(every point checked reachable with our IK), and **hold it**. Episodes don't end on success:
an earlier version did, and its policy learned to touch the target and drift 1-3 cm away.

```bash
cd ~/IsaacLab
P="$HOME/Documents/School/RAS 455/Final Project"
# train: 1024 parallel arms, ~9 min on an RTX 4060 laptop GPU
./_isaac_sim/python.sh "$P/isaac/train_reach.py" --num_envs 1024 --max_iterations 800
# export the actor to NumPy weights (no PyTorch/ONNX needed to run it)
./_isaac_sim/python.sh "$P/isaac/export_policy.py" logs/rsl_rl/dxl_reach/<run>/model_799.pt "$P/model/reach_policy.npz"
# watch it in Isaac Sim
./_isaac_sim/python.sh "$P/isaac/train_reach.py" play --checkpoint logs/rsl_rl/dxl_reach/<run>/model_799.pt --viz kit
```

Run it on the robot (or `server.py --sim`) through the GUI's server, so the joint limits,
speed cap and E-STOP still apply:

```bash
.venv/bin/python server.py --sim            # or the real robot; click "Enable torque" in the GUI
.venv/bin/python isaac/run_policy.py model/reach_policy.npz --target 0.05 -0.22 0.15
```

`isaac/run_policy.py` rebuilds the policy's 24-number observation (joint positions and
velocities, target position + quaternion (xyzw), previous action) from the server's state at the
training rate (30 Hz) and sends the resulting joint targets.

Current policy (`model/reach_policy.npz`, 800 iterations):
* in Isaac Lab: mean distance to target over whole episodes (including each approach) ~9 mm;
* through the bridge on `server.py --sim` (different dynamics from training): holds a target at a
  median of 4-6 mm for central targets, ~15 mm in the far corner of the box.

The bridge filters its inputs and outputs (`--vel-filter`, `--smooth`, both 0.7 by default).
Unfiltered, the policy dithered its targets by 1-2° every step while holding, driven by
velocity noise from encoder quantisation (up to 0.3 rad/s with the arm still); filtered, the
step-to-step change drops to ~0.01° and it holds steady at ~3 mm with the same approach speed.
A longer-term fix is to retrain with a stronger action-rate penalty and joint-velocity
observation noise that matches the real encoders.

Before running on the real arm: calibrate `zero_tick`/`direction` (the policy assumes the CAD
pose is joint 0), start at a low GUI speed, and keep a hand on E-STOP.
