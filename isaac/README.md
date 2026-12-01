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
