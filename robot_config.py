"""
Robot description, measured from CAD/ARM.step (see tools/step_to_model.py).

Layout (3 × XM430 + 3 × XL-320):
  J1 base yaw      XM430 ID 1   (mounted upside down: its horn is bolted to the base)
  J2 shoulder      XM430 ID 2
  J3 elbow         XM430 ID 3
  J4 forearm roll  XL-320 ID 4  (axis runs along the forearm, 50° from vertical in the CAD pose)
  J5 wrist pitch   XL-320 ID 5
  Gripper          XL-320 ID 6  (not part of the arm's kinematic chain)

Kinematic zero = the CAD pose: with every joint at 0 the model matches the
assembly exactly, so all joint frames are aligned with the base frame at zero.
`origin_xyz` is the offset from the previous joint's axis point to this one's
(metres). `axis` is the joint's positive rotation direction in the base frame
(right-hand rule), from which side each servo's horn faces in the CAD.
Base frame: origin at the bottom of the base bracket, Z up, the arm reaches toward -Y.
"""
import math

DEG = math.pi / 180

# ---- Serial / bus -----------------------------------------------------------
PORT = "/dev/ttyACM0"        # OpenRB-150 in USB pass-through mode
BAUDRATE = 1_000_000         # XL-320 max is 1 Mbps; set ALL servos to this
PROTOCOL = 2.0

# ---- Arm joints (base -> tool) ----------------------------------------------
# zero_tick:  raw encoder value when the joint is at 0 (the CAD pose) - set by calibration
# direction:  +1/-1 so the servo's positive rotation matches `axis` - set by calibration
# limits:     joint range in radians (refine once the brackets' real clearances are known)
# mesh:       link geometry in this joint's frame, exported from the STEP file
JOINTS = [
    dict(name="J1 base yaw", model="XM430", id=1, zero_tick=2048, direction=+1,
         limits=(-150 * DEG, 150 * DEG),
         origin_xyz=(0.0, 0.0, 0.0431), origin_rpy=(0, 0, 0), axis=(0, 0, 1), mesh="link1"),
    dict(name="J2 shoulder", model="XM430", id=2, zero_tick=2048, direction=+1,
         limits=(-110 * DEG, 80 * DEG),
         origin_xyz=(0.0, 0.0, 0.0416), origin_rpy=(0, 0, 0), axis=(1, 0, 0), mesh="link2"),
    dict(name="J3 elbow", model="XM430", id=3, zero_tick=2048, direction=+1,
         limits=(-130 * DEG, 100 * DEG),
         origin_xyz=(0.0, -0.1556, 0.1306), origin_rpy=(0, 0, 0), axis=(1, 0, 0), mesh="link3"),
    dict(name="J4 forearm roll", model="XL320", id=4, zero_tick=512, direction=+1,
         limits=(-145 * DEG, 145 * DEG),
         origin_xyz=(0.0, -0.0996, -0.1187), origin_rpy=(0, 0, 0),
         axis=(0, -0.642788, -0.766044), mesh="link4"),
    dict(name="J5 wrist pitch", model="XL320", id=5, zero_tick=512, direction=+1,
         limits=(-120 * DEG, 120 * DEG),
         origin_xyz=(0.0, -0.0231, -0.0275), origin_rpy=(0, 0, 0), axis=(1, 0, 0), mesh="link5"),
]

# Gripper jaw: hinged on the hand (link 5); moves the finger only, so it is not in the IK chain
GRIPPER = dict(name="Gripper", model="XL320", id=6, zero_tick=512, direction=+1,
               limits=(-60 * DEG, 30 * DEG),   # 0 = as drawn in CAD (26 mm open); refine on hardware
               origin_xyz=(0.0241, -0.0305, 0.0), origin_rpy=(0, 0, 0), axis=(0, 0, 1), mesh="finger",
               open=0.0, closed=-25 * DEG)

BASE_MESH = "base"

# Tool centre point: midway between the fingertips, in the wrist-pitch (J5) frame.
# Tool Z points out of the gripper (approach direction, -Y in the CAD pose).
TOOL_XYZ = (0.0134, -0.0788, 0.0069)
TOOL_RPY = (math.pi / 2, 0, 0)

# Home pose (arm joints + gripper, radians): the CAD pose
HOME = [0, 0, 0, 0, 0, 0]

# ---- Motion -----------------------------------------------------------------
MAX_JOINT_SPEED = 60 * DEG   # rad/s, the server-side trajectory limit
CONTROL_HZ = 50              # rate the server streams goal positions

# All servos on the bus, in the order of the server's joint vector
SERVOS = JOINTS + [GRIPPER]
