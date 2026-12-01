"""
Robot description. THIS IS THE ONLY FILE THAT NEEDS THE CAD NUMBERS.

Kinematics are described URDF-style (easier to read off CAD than DH):
for each joint, `origin_xyz` / `origin_rpy` is the fixed transform from the
PREVIOUS joint's frame to THIS joint's frame when all joints are at 0, and
`axis` is the rotation axis expressed in this joint's frame.
Lengths in metres, angles in radians.

The placeholder numbers below describe a generic arm:
  J1 base yaw | J2 shoulder pitch | J3 elbow pitch | J4 wrist pitch   (XM430)
  J5 wrist roll | J6 wrist pitch/tool                                 (XL-320)
Replace them with the real dimensions.
"""
import math

DEG = math.pi / 180

# ---- Serial / bus -----------------------------------------------------------
PORT = "/dev/ttyACM0"        # OpenRB-150 in USB pass-through mode
BAUDRATE = 1_000_000         # XL-320 max is 1 Mbps; set ALL servos to this
PROTOCOL = 2.0

# ---- Joints (base -> tool) --------------------------------------------------
# model:      "XM430" or "XL320"
# id:         Dynamixel ID
# zero_tick:  raw encoder value when the joint is at 0 rad in the kinematic model
# direction:  +1 or -1 so positive angle matches the right-hand rule about `axis`
# limits:     (min, max) joint angle in radians (CAD/bracket collision limits)
JOINTS = [
    dict(name="J1 base",     model="XM430", id=1, zero_tick=2048, direction=+1,
         limits=(-150 * DEG, 150 * DEG),
         origin_xyz=(0, 0, 0.060), origin_rpy=(0, 0, 0), axis=(0, 0, 1)),
    dict(name="J2 shoulder", model="XM430", id=2, zero_tick=2048, direction=+1,
         limits=(-100 * DEG, 100 * DEG),
         origin_xyz=(0, 0, 0.045), origin_rpy=(0, 0, 0), axis=(0, 1, 0)),
    dict(name="J3 elbow",    model="XM430", id=3, zero_tick=2048, direction=+1,
         limits=(-135 * DEG, 135 * DEG),
         origin_xyz=(0, 0, 0.150), origin_rpy=(0, 0, 0), axis=(0, 1, 0)),
    dict(name="J4 wrist 1",  model="XM430", id=4, zero_tick=2048, direction=+1,
         limits=(-120 * DEG, 120 * DEG),
         origin_xyz=(0, 0, 0.130), origin_rpy=(0, 0, 0), axis=(0, 1, 0)),
    dict(name="J5 wrist 2",  model="XL320", id=5, zero_tick=512, direction=+1,
         limits=(-145 * DEG, 145 * DEG),
         origin_xyz=(0, 0, 0.050), origin_rpy=(0, 0, 0), axis=(0, 0, 1)),
    dict(name="J6 wrist 3",  model="XL320", id=6, zero_tick=512, direction=+1,
         limits=(-145 * DEG, 145 * DEG),
         origin_xyz=(0, 0, 0.035), origin_rpy=(0, 0, 0), axis=(0, 1, 0)),
]

# Fixed transform from the last joint frame to the tool tip (TCP)
TOOL_XYZ = (0, 0, 0.040)
TOOL_RPY = (0, 0, 0)

# Home pose (radians), used by the "Home" button
HOME = [0, 20 * DEG, 60 * DEG, 60 * DEG, 0, 0]

# ---- Motion -----------------------------------------------------------------
MAX_JOINT_SPEED = 60 * DEG   # rad/s, the server-side trajectory limit
CONTROL_HZ = 50              # rate the server streams goal positions
