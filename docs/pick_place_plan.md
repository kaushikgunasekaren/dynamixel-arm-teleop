# Pick-and-place policy: plan (showcase week of 2026-12-14)

Goal: the arm moves the 25 mm block between the green and blue pads **forever**: pick at A,
place at B, then pick at B, place at A, and so on. A learned policy drives the arm, and the
Isaac twin and phone GUI show it live. Any GUI command stops it.

## The recommendation: a learned "place-the-tool" policy + a small sequencer

Training a full end-to-end grasping policy (contacts, friction, a one-finger gripper) is
a multi-week job with no guarantee it transfers. With one week, split the work:

| Part | Who does it | Why |
|---|---|---|
| Moving the tool to a point, **pointing down**, and holding it there | **RL policy** (new task `Dxl-PickReach-v0`) | The showcase part; same pipeline as the current reach policy |
| Open / close the gripper, when to go up / down, which pad is next | **Sequencer** (`pick_place.py`, a state machine like `show.py`) | Simple, deterministic and safe; no camera needed |
| Knowing where the block is | **Bookkeeping**: it is on the pad where it was last placed | No vision on the arm; the pads are fixed |

Stretch goal, only if the above works by mid-week: train end-to-end grasping in Isaac Lab's
`lift` task (below).

## 1. The policy task: `Dxl-PickReach-v0` (copy of `isaac/dxl_reach.py`)

What changes from the current reach task:

* **Target region**: a box over both pads, low enough to grasp:
  x −0.18…0.18, y −0.26…−0.18, z 0.015…0.12 m. The current box (y −0.40…−0.30, z ≥ 0.08) does
  not contain the pads at (±0.15, −0.22).
* **Tool pointing down**: add an orientation reward on the tool's z axis only
  (`dot(tool_z, −Z)`). A 5-joint arm can always point down; the yaw stays free.
* **Hold accuracy**: the block is 25 mm and the open jaw has only a few mm to spare on each
  side, so the policy must hold within **≤ 5 mm**. Keep the fine reward terms (std 5 mm).
* **Against the bobbing seen on the real arm** (it reached 2–4 mm, then bobbed ±10 mm):
  keep the gain/mass randomisation, add a stronger action-rate penalty, and add **action
  delay** (0–2 policy steps, sampled per episode). That needs a small action wrapper, since
  `JointPositionAction` has none.
* **Collisions**: penalise the tool and links going below z = 10 mm (the table).
* **Gripper**: not driven by the policy (the sequencer does it); hold it open in training.
* Observation and action spaces as today (24 in, 5 out), so `run_policy.py`, `policy_mode.py`
  and the NumPy export are reused unchanged, except that the target box differs.

Train: 1,024 envs, 800–1,500 iterations, 2–3 seeds; keep the best. ~15 min each.

Success criteria before the arm sees it (on `server.py --sim`, unfiltered): ≤ 5 mm median at
the 4 grasp points (pads, 15 mm up) and the 2 points 60 mm above them; tool within 10° of
vertical.

## 2. The sequencer: `pick_place.py` + GUI "Pick & place loop" button

One cycle, with `src`/`dst` = the two pads (swapped every cycle):

1. Open the gripper; policy target = 60 mm above `src`; wait until within 5 mm and still.
2. Policy target = grasp height (15 mm) above `src`; wait.
3. Close the gripper. **Grasp check**: holding the block, the gripper stops at about −7°
   (the stall guard holds it there); closing on nothing it reaches about −34°. If it reached
   past −25°, the block is missing: open, go up, stop the loop and say so in the GUI.
4. Policy target = 60 mm above `src`, then 60 mm above `dst`, then 15 mm above `dst`.
5. Open the gripper; up to 60 mm above `dst`. Swap `src`/`dst`; repeat.

Rules: runs only with torque on; any GUI command (or E-STOP) stops it, as with the show and
the Policy button; a per-step timeout (e.g. 8 s) stops the loop, not the server. Built on
`policy_mode.PolicyMode`: the sequencer only changes the policy's target and the gripper.

The Isaac mirror already carries the block while the gripper is closed around it, and the
GUI's Home resets it, so the twin shows every cycle with no extra work. A cycle counter and
the current step go into the server state for the GUI.

**Fallback for the showcase**: the same sequencer with IK instead of the policy (a "Use IK"
switch). IK pick-and-place already runs on the real arm in the show. If the policy isn't accurate enough by the end of the week, the
demo still runs, and the policy can be shown separately on the Policy button.

## 3. Real-arm checks (needs the arm, ~1 hour)

* Measure where the pads really are relative to the base (mark them on the table), and put
  those numbers in one place (`robot_config.py`: `PICK_PADS`), used by the sequencer, the show,
  the Isaac scene and the training box.
* Check the grasp height on the real block (15 mm fingertip height worked in the show).
* Check the jaw opening clears the block turned 45°; if not, raise the "open" preset.
* Run the loop over **USB** (the Bluetooth link adds ~0.3 s of delay the policy never saw).

## 4. Stretch: end-to-end grasping with Isaac Lab's `lift` task

`~/IsaacLab/source/isaaclab_tasks/isaaclab_tasks/core/lift` (written for a Franka) can be adapted:
our URDF already has a collision mesh for the finger, which closes against the fixed jaw.
Needs: the 25 mm cube as a rigid object with friction, a gripper action (binary open/close),
rewards for reaching / lifting / moving the cube to the goal, and the cube's pose in the
observation (taken from the bookkeeping on the real arm). Expect a lot of tuning (grasp
physics with a 1-finger gripper); only worth starting once sections 1–3 work.

## Timeline

| Day | Work |
|---|---|
| 1 | `Dxl-PickReach-v0`: new box, pointing-down reward, table penalty, action delay; smoke test |
| 2 | Train 2–3 seeds; evaluate on `server.py --sim`; tune and retrain if > 5 mm |
| 3 | `pick_place.py` sequencer + GUI button + state; IK fallback; tests on the simulator |
| 4 | Real arm: pad positions, grasp height, jaw clearance; first loops over USB |
| 5 | Robustness (missed grasp, timeouts), long runs (10+ cycles), rehearse the demo |
| spare | Stretch goal, or more training if the policy is short of 5 mm |

## Risks

* **Accuracy on the real arm**: the current policies hold 10–14 mm, while the grasp needs about
  5 mm. Mitigations: action delay + randomisation in training, and the IK fallback.
* **Gripper overload** on a long loop: the stall guard is tested for ~10 s holds; a 30 s hold
  test is still pending, so test it on day 4.
* **Block position drifts** after many cycles (placed a few mm off each time): the grasp check
  catches a miss; re-centre the block on its pad between demos.
