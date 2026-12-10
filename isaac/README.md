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
* Joint angle 0 is the arm pointing straight up, the same as the real robot's calibrated zero,
  so joint targets go to the hardware unchanged (through `server.py` / `dxl_bus.py`, which
  convert radians to servo ticks). The simulated arm starts at `robot_config.HOME`.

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
arm): move the tool point to a random target in a 24 x 14 x 18 cm box in front of the arm
(x -0.12..0.12, y -0.38..-0.24, z 0.08..0.26 m: the region the measured joint limits can reach;
79% of it within 5 mm by IK), starting each episode near HOME, and **hold it**. Episodes don't end on success:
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
.venv/bin/python isaac/run_policy.py model/reach_policy.npz --target 0.05 -0.34 0.15
```

`isaac/run_policy.py` rebuilds the policy's 24-number observation (joint positions and
velocities, target position + quaternion (xyzw), previous action) from the server's state at the
training rate (30 Hz) and sends the resulting joint targets.

Current policy (`model/reach_policy.npz`, retrained 2026-12-09 for the rebuilt arm: new zeros,
J2 -99..104, J3 -103..103, J4 -144..145, J5 -116..116; run in `training/reach_run_2026-12-09/`,
800 iterations, seed 7; a first run with the old J4/J5 zeros reached only 97% / 21 mm):
* in Isaac Lab (last training iteration): mean position error 4.6 mm, success rate 100%;
* through the bridge on `server.py --sim` (joint sync on, XL-320s unsynchronised, 50% speed), from
  HOME, second half of a 6 s run. Run it **unfiltered** (`--smooth 0 --vel-filter 0`): the default
  output filters cost this policy 10-15 mm on most targets (the server's own speed ramps already
  smooth the motion):

  | target (m) | unfiltered median / worst | default filters median |
  |---|---|---|
  | (0.05, -0.34, 0.15) | 2.8 / 4.1 mm | 17.8 mm |
  | (0.08, -0.31, 0.12) | 2.6 / 4.9 mm | 16.5 mm |
  | (0, -0.30, 0.08) | 6.0 / 10.5 mm | 6.6 mm |
  | (-0.08, -0.36, 0.20) | 5.2 / 9.2 mm | 16.4 mm |
  | (0, -0.38, 0.24) | 10.6 / 16.7 mm | 7.6 mm |
  | (0.10, -0.40, 0.10) | 6.5 / 7.2 mm | 6.5 mm |
  | (-0.10, -0.32, 0.16) | 6.6 / 7.4 mm | 19.0 mm |

  **On the real arm** (2026-12-09, USB, from HOME at 50 % speed, 6 s per target, unfiltered):

  | target (m) | real median / worst | sim median |
  |---|---|---|
  | (0.05, -0.34, 0.15) | 10.5 / 15.2 mm | 2.8 mm |
  | (-0.08, -0.36, 0.20) | 14.4 / 23.7 mm | 5.2 mm |
  | (0.08, -0.31, 0.12) | 10.2 / 17.1 mm | 2.6 mm |

  It gets within 2-4 mm after ~2 s, then bobs up and down (z ±10 mm, ~1.5 s period) while
  side-to-side stays put: a vertical limit cycle the simulator doesn't show, most likely the real
  shoulder/elbow's slower, sagging response to gravity (the real2sim item). The default output
  filters made it worse on the real arm too (18.2 mm at the first target).
  Command: `.venv/bin/python isaac/run_policy.py model/reach_policy.npz --target 0.05 -0.34 0.15 --smooth 0 --vel-filter 0`
  (over USB: the Bluetooth link adds ~0.3 s of delay the policy never saw).

**Domain-randomised policy** (`model/reach_policy_dr.npz`, `training/reach_run_2026-12-09_dr/`, seed 7):
trained against the real arm's vertical bobbing with per-episode joint stiffness x0.3-1.2, damping
x0.6-1.5 and link masses x0.8-1.2 (`isaac/dxl_reach.py`). Isaac: 100 % success, 12.8 mm mean error
(over the randomised arms). On `server.py --sim`, unfiltered, median / worst:
(0.05,-0.34,0.15) 2.7 / 4.5, (0.08,-0.31,0.12) 6.8 / 8.5, (0,-0.30,0.08) 12.6 / 15.5,
(-0.08,-0.36,0.20) 2.7 / 2.7, (0,-0.38,0.24) 16.9 / 18.2, (0.10,-0.40,0.10) 31.2 / 31.5,
(-0.10,-0.32,0.16) 15.7 / 16.1 mm. Steadier (worst close to median: it holds still) but biased
off target at the edges of the box. **On the real arm it beats the nominal policy** (2026-12-09, USB, unfiltered, median / worst):

| target (m) | nominal, 50 % speed | randomised, 50 % speed |
|---|---|---|
| (0.05, -0.34, 0.15) | 10.5 / 15.2 mm | **8.6 / 11.5 mm** |
| (-0.08, -0.36, 0.20) | 14.4 / 23.7 mm | **3.5 / 3.9 mm** |
| (0.08, -0.31, 0.12) | 10.2 / 17.1 mm | **7.6 / 10.7 mm** |

The worst-case error fell most: the vertical bobbing is largely gone. At 100 % speed the nominal
policy got much worse (29.2 mm: a quicker arm made its overshoot bigger), the randomised one held
9.1 mm. So it is now the default: `model/reach_policy.npz` = this policy (also kept as
`reach_policy_dr.npz`); the nominal one is `model/reach_policy_nominal.npz`.

**Hold-still experiment** (2026-12-09, run `2026-12-09_17-07-37`, 1,500 iterations; the policy is
kept outside the repo, in that Isaac Lab log folder, as `reach_policy_hold.npz`). Training adds
`isaac/hold_terms.py`: commands reach the joints 0-2 policy steps late and rate-limited to
0.5-4 rad/s (like the server's limiter), a tool-speed penalty near the target, 4-5x the
smoothness penalties and real-arm sensor noise. `run_policy.py` now also reports **movement**
(largest peak-to-peak swing of the tool over the hold). Real arm, USB, 50 % speed, median
distance / movement:

| target (m) | randomised (default) | hold-still |
|---|---|---|
| (0.05, -0.34, 0.15) | 8.7 / 13.7 mm | 20.1 / 4.1 mm |
| (-0.08, -0.36, 0.20) | 3.7 / 10.5 mm | 21.3 / 1.6 mm |
| (0.08, -0.31, 0.12) | 9.2 / 10.8 mm | 19.6 / 17.8 mm |

Stiller, but it settles ~20 mm short: near the target it acts like a low-gain P controller, whose
steady-state error against the arm's sag is about disturbance / gain, and the network has no
memory to integrate the error away. Next: incremental actions (`q_target += 0.05 * a`) so the
policy integrates like a PI controller, and a weaker tool-speed penalty (-0.5).

The previous policy (`training/reach_run_2026-12-07c/`, before the rebuild; J2 -69..90, J3 -91..92;
Isaac 5.8 mm / 100%) held 2-17 mm on the same targets.

Before that, `training/reach_run_2026-12-07b/` (reassembled arm, elbow limit 67°):
Policy for the reassembled arm (before the J2/J3 re-measure):
J2/J3 directions flipped, forearm rolled 180°, HOME wrist +25°, J1 ±90; run in
`training/reach_run_2026-12-07b/`, 800 iterations):
* in Isaac Lab (last training iteration): mean position error 5.2 mm, success rate 100%;
* through the bridge on `server.py --sim` (different dynamics from training), starting at HOME,
  second half of a 6 s run, median (worst):

  | target (m) | median | worst |
|---|---|---|
  | (0.05, -0.34, 0.15) | 5.1 mm | 14.5 mm |
  | (0.08, -0.31, 0.12) | 9.8 mm | 23.7 mm |
  | (0, -0.30, 0.08) | 16.8 mm | 34.4 mm |
  | (-0.08, -0.36, 0.20) | 4.1 mm | 5.5 mm |
  | (0, -0.38, 0.24) | 9.6 mm | 9.7 mm |
  | (0.10, -0.40, 0.10) | 12.5 mm | 12.8 mm |
  | (-0.10, -0.32, 0.16) | 6.9 mm | 18.1 mm |

  The near, low corner is still the weakest (elbow close to its stop). Keep real-arm targets at
  least ~0.33 m out from the base axis.

On the real arm (2026-12-07, over USB, from HOME at 30% GUI speed, second half of a 6 s run):
(-0.08, -0.36, 0.20) median 8.9 mm (worst 16 mm), tool ~8 mm low; (0.05, -0.34, 0.15) median
12.4 mm (worst 26 mm), ending with the elbow on its 67° limit. The real arm sags more under
gravity than the simulated one, so the policy asks for more elbow than the limit allows:
real2sim (link masses, servo gains) or an integral term on the XM servos should close the gap.

The previous policy (`training/reach_run_2026-12-07/`, before the reassembly) held 5-8 mm on most
targets in sim and 11-17 mm on the real arm, with the elbow pinned at its stop (the sim elbow sags
less than the real one: real2sim needed).

The first policy (2026-12-01, `training/reach_run_2026-12-01/`) was trained with placeholder
limits and the CAD pose as joint 0; on the calibrated arm's limits it stalled 17-19 cm from
every target, hence the retrain. A first retrain on a bigger box (x ±0.12, y -0.38..-0.24,
z 0.08..0.26) held targets 1-7 cm off: many of them need the elbow on its stop and the forearm
rolled ~60°.

The bridge filters its inputs and outputs (`--vel-filter`, `--smooth`, both 0.7 by default).
Unfiltered, the policy dithered its targets by 1-2° every step while holding, driven by
velocity noise from encoder quantisation (up to 0.3 rad/s with the arm still); filtered, the
step-to-step change drops to ~0.01° and it holds steady at ~3 mm with the same approach speed.
A longer-term fix is to retrain with a stronger action-rate penalty and joint-velocity
observation noise that matches the real encoders.

Before running on the real arm: check `zero_tick`/`direction` (the policy sees joint angles as
offsets from `robot_config.HOME`), start at a low GUI speed, and keep a hand on E-STOP.
