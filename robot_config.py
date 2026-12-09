"""
Robot description, measured from CAD/ARM.step (see tools/step_to_model.py).

Layout (3 × XM430 + 3 × XL-320):
  J1 base yaw      XM430 ID 1   (mounted upside down: its horn is bolted to the base)
  J2 shoulder      XM430 ID 2
  J3 elbow         XM430 ID 3
  J4 forearm roll  XL-320 ID 4  (axis runs along the forearm, 50° from vertical in the CAD pose)
  J5 wrist pitch   XL-320 ID 5
  Gripper          XL-320 ID 6  (not part of the arm's kinematic chain)

Kinematic zero = the arm pointing straight up (upper arm, forearm and hand in one
vertical line). That is easy to set by eye, so it is the calibration pose.
CAD_POSE is the pose drawn in CAD/ARM.step: shoulder +50 deg, elbow +90 deg, wrist
-50 deg from vertical (HOME is close to it; see below). All joint frames are aligned with the
base frame at CAD_POSE,
which is the frame the link meshes, origin_xyz and axes were measured in; `origin_rpy`
holds the fixed rotation from vertical to that frame, so at q = 0 each link is turned
by origin_rpy and at q = CAD_POSE the rotations cancel and the model matches the CAD.
`origin_xyz` is the offset from the previous joint's axis point to this one's
(metres, in the parent link's CAD-aligned frame). `axis` is the joint's positive
rotation direction in its own frame (right-hand rule), from which side each servo's
horn faces in the CAD.
Base frame: origin at the bottom of the base bracket, Z up, the arm reaches toward -Y.
"""
import math

DEG = math.pi / 180

# ---- Serial / bus -----------------------------------------------------------
PORT = "/dev/ttyACM0"        # OpenRB-150 in USB pass-through mode
BAUDRATE = 1_000_000         # XL-320 max is 1 Mbps; set ALL servos to this
PROTOCOL = 2.0

# ---- Arm joints (base -> tool) ----------------------------------------------
# zero_tick:  raw encoder value when the joint is at 0 (arm vertical) - set by calibration
#             (recalibrated 2026-12-09 after the rebuild, arm vertical). The XM430s (J1-J3) hold
#             one turn (0-4095) in position mode, so a joint's whole range must fit around its
#             zero: J2 and J3 use the servo's Homing Offset register (EEPROM, written by hand with
#             torque off) so vertical reads 2048. A servo that has turned past one full turn
#             counts multi-turn and ignores a new offset until it is rebooted/power-cycled.
# direction:  +1/-1 so the servo's positive rotation matches `axis` - set by calibration
# limits:     joint range in radians, measured from vertical. Placeholders shifted from the CAD-zero
#             values and cut to what each servo can reach from its zero_tick (position mode:
#             XM 0..4095, XL-320 0..1023). Refine on the arm, and re-check after the direction check.
# mesh:       link geometry in this joint's frame, exported from the STEP file
# J4's axis (the elbow -> wrist line) leans 40 deg from the arm's long axis: (0, -sin 40, -cos 40).
# The forearm is mounted half a turn round about it (see J4 below); a 180 deg turn about that axis
# has roll-pitch-yaw (80 deg, 0, 180 deg).
_J4_AXIS = (0.0, -math.sin(40 * DEG), -math.cos(40 * DEG))

JOINTS = [
    dict(name="J1 base yaw", model="XM430", id=1, zero_tick=2048, direction=+1,   # horn refitted at centre 2026-12-04
         limits=(-90 * DEG, 90 * DEG),     # no hard stop: the base cable sets this; +/-90 (re-checked 2026-12-09)
         origin_xyz=(0.0, 0.0, 0.0431), origin_rpy=(0, 0, 0), axis=(0, 0, 1), mesh="link1"),
    dict(name="J2 shoulder", model="XM430", id=2, zero_tick=2048, direction=-1,
         # rebuilt 2026-12-09, horn re-seated at the servo centre: Homing Offset -69 (in the servo) makes vertical
         # read 2048, the middle of its one-turn position range; direction unchanged
         limits=(-99 * DEG, 104 * DEG),    # rebuilt 2026-12-09: hard stops at -104.5 / +109 (5 deg margin)
         origin_xyz=(0.0, 0.0, 0.0416), origin_rpy=(-50 * DEG, 0, 0),
         axis=(1, 0, 0), mesh="link2"),   # upper arm leans 50 deg in CAD
    dict(name="J3 elbow", model="XM430", id=3, zero_tick=2048, direction=-1,
         # rebuilt 2026-12-09: Homing Offset +8 in the servo makes vertical read 2048; the
         # direction flipped in the rebuild (bending forward now lowers the servo position)
         limits=(-103 * DEG, 103 * DEG),   # rebuilt 2026-12-09: hard stops at -108 / +108 (5 deg margin)
         origin_xyz=(0.0, -0.1556, 0.1306), origin_rpy=(-90 * DEG, 0, 0),
         axis=(1, 0, 0), mesh="link3"),   # elbow bent 90 deg in CAD
    dict(name="J4 forearm roll", model="XL320", id=4, zero_tick=511, direction=+1,   # zero re-set by eye 2026-12-09
         limits=(-144 * DEG, 145 * DEG),   # no hard stop: the XL-320's 300 deg travel ends at -150 / +150 from zero 511
         # The forearm (J4 onward) is mounted half a turn round from the CAD (reassembly, kept on
         # purpose 2026-12-07): origin_rpy is a 180 deg roll about this joint's axis, so at
         # J4 = 0 the wrist and gripper face the opposite way to the CAD drawing.
         origin_xyz=(0.0, -0.0996, -0.1187), origin_rpy=(80 * DEG, 0, math.pi),
         axis=_J4_AXIS, mesh="link4"),
    dict(name="J5 wrist pitch", model="XL320", id=5, zero_tick=429, direction=+1,   # zero re-set (wrist straight) 2026-12-09
         limits=(-116 * DEG, 116 * DEG),   # hard stops at -121.5 / +121.5 from the new zero (5 deg margin)
         origin_xyz=(0.0, -0.0231, -0.0275), origin_rpy=(50 * DEG, 0, 0),
         axis=(1, 0, 0), mesh="link5"),   # hand bent 50 deg in CAD
]

# Gripper jaw: hinged on the hand (link 5); moves the finger only, so it is not in the IK chain
GRIPPER = dict(name="Gripper", model="XL320", id=6, zero_tick=213, direction=+1,   # zero re-set 2026-12-09
               # 2026-12-09 (new zero 213): jaws touch at -35.8, fully open at +17 (the CAD drew the
               # jaw 26 mm open at 0, so the 3D finger is not exact)
               limits=(-35 * DEG, 14 * DEG),
               origin_xyz=(0.0241, -0.0305, 0.0), origin_rpy=(0, 0, 0), axis=(0, 0, 1), mesh="finger",
               open=12 * DEG, closed=-34 * DEG)   # closed stops just short of the jaws touching

BASE_MESH = "base"

# Tool centre point: midway between the fingertips, in the wrist-pitch (J5) frame.
# Tool Z points out of the gripper (approach direction, -Y in the CAD pose).
TOOL_XYZ = (0.0134, -0.0788, 0.0069)
TOOL_RPY = (math.pi / 2, 0, 0)

# The CAD pose (arm joints + gripper, radians). Each entry undoes that joint's origin_rpy,
# so FK(CAD_POSE) is exactly the CAD assembly. Since 2026-12-07 the forearm is mounted half a
# turn round, so the CAD drawing is this pose with J4 = 180 deg (outside J4's range); with J4 = 0
# the wrist bends the other way and the gripper is rolled over.
CAD_POSE = [0, 50 * DEG, 90 * DEG, 0, -50 * DEG, 0]

# Home pose: like the CAD pose (gripper level, pointing forward), but the real elbow bracket
# stops J3 at about 70 deg, so the elbow bends 65 instead of 90 and the wrist makes up the rest.
HOME = [0, 50 * DEG, 65 * DEG, 0, 25 * DEG, 0]   # J5 +25 (was -25 before the forearm was turned round)

# ---- Motion -----------------------------------------------------------------
MAX_JOINT_SPEED = 60 * DEG   # rad/s, the server-side trajectory limit
MAX_JOINT_ACCEL = 180 * DEG  # rad/s^2 at 100% speed: every move ramps up and down over ~0.33 s
                             # (scaled with the speed slider, so the ramp time stays the same)
CONTROL_HZ = 50              # rate the server streams goal positions
SYNC_JOINTS = True           # arm joints start and finish each move together (motion.sync_limits)
# ...except the XL-320s (J4, J5, gripper): they jitter when moving slowly (stepping tick by
# tick, 0.29 deg, at a few deg/s) and run smoothly when quick, so sync never slows them
# (share 1.0: they simply arrive early on a mixed move) and they never go below
# XL320_MIN_SPEED, whatever the speed slider says.
SYNC_MIN_SHARE_XL320 = 1.0
XL320_MIN_SPEED = 30 * DEG   # rad/s
XL320_MIN_ACCEL = 90 * DEG   # rad/s^2
SYNC_MIN_SHARE = [SYNC_MIN_SHARE_XL320 if s["model"] == "XL320" else 0.0 for s in JOINTS + [GRIPPER]]

# Gripper stall guard (server.py). Squeezing an object makes the gripper's XL-320 stall at
# full load, and after a few seconds it trips its overload protection: torque off, LED
# blinking, dead until rebooted. Instead the server watches the gripper's load and, once it
# stays above GRIP_STALL_LOAD (fraction of max torque) for GRIP_STALL_TIME seconds while the
# jaw is still short of its target, re-aims the jaw at where it actually is plus a small
# GRIP_SQUEEZE so it keeps a moderate grip. Opening always works; closing again re-grips.
GRIP_STALL_LOAD = 0.55
GRIP_STALL_TIME = 0.25        # s
GRIP_SQUEEZE = 1 * DEG        # how far past the contact point the jaw keeps pushing (3 deg tripped overload after ~10-20 s)

# All servos on the bus, in the order of the server's joint vector
SERVOS = JOINTS + [GRIPPER]
