"""
Generate model/arm.urdf from the same data the GUI uses, so the simulator, the GUI and
the real robot share one model:

  robot_config.py        joint axes, offsets, limits, gripper, tool point (measured from CAD)
  static/meshes/*.stl    link meshes in each joint's frame (tools/step_to_model.py)
  model/mass_props.json  volume + centre of mass of every CAD part

  .venv/bin/python tools/make_urdf.py            # writes model/arm.urdf

Then convert to USD for Isaac Sim / Isaac Lab (see isaac/README.md):
  ~/IsaacLab/isaaclab.sh -p ~/IsaacLab/scripts/tools/convert_urdf.py model/arm.urdf model/usd --fix_base --headless

Link frames: every link frame sits on its joint axis with axes parallel to the base frame
when q = 0 (the CAD pose). That is the frame the meshes were exported in, so each URDF
joint origin is simply robot_config's origin_xyz with no rotation.

Masses are ESTIMATES until the parts are weighed: servos use datasheet masses, printed
parts use CAD volume x PRINT_DENSITY (PLA is 1.24 g/cm^3 solid; infill and walls bring
a typical print to roughly 0.6-0.8). Weigh the real links and update these for real2sim.
"""
import json
import math
import sys
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import robot_config as cfg  # noqa: E402

# ---------------------------------------------------------------------------- physical data
PRINT_DENSITY = 0.75                     # g/cm^3, effective density of the printed parts (estimate)
SERVO_MASS_KG = {"XM,H-430": 0.082,      # XM430-W350-T datasheet
                 "XL-320": 0.0167}       # XL-320 datasheet
# Actuator limits from the datasheets (at 12 V for the XM430, 7.4 V for the XL-320)
ACTUATOR = {"XM430": dict(effort=4.1, velocity=4.8),    # stall torque N*m, no-load speed rad/s (46 rpm)
            "XL320": dict(effort=0.39, velocity=11.9)}  # 114 rpm

# URDF link names, in chain order. The meshes use the same names.
ARM_LINKS = ["link1", "link2", "link3", "link4", "link5"]


def part_mass(name, vol_cm3):
    """Mass (kg) of one CAD part: datasheet mass for servos, volume x density for prints."""
    for prefix, m in SERVO_MASS_KG.items():
        if name.startswith(prefix):
            return m
    return vol_cm3 * PRINT_DENSITY / 1000.0


def link_inertial(parts):
    """
    Combine the parts of one link into (mass, centre of mass, inertia tensor about the COM).
    Each part is modelled as a solid sphere of the same volume placed at its own COM;
    the parallel-axis theorem moves every part's inertia to the link COM. Crude, but the
    right order of magnitude, which is what the physics engine needs for stable joints.
    """
    masses = [part_mass(n, p["vol_cm3"]) for n, p in parts]
    coms = [p["com_m"] for _, p in parts]
    M = sum(masses)
    c = [sum(m * x[k] for m, x in zip(masses, coms)) / M for k in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for (n, p), m, x in zip(parts, masses, coms):
        r = (3 * p["vol_cm3"] * 1e-6 / (4 * math.pi)) ** (1 / 3)   # sphere radius with the part's volume (m)
        i_self = 0.4 * m * r * r                                    # solid sphere: 2/5 m r^2
        d = [x[k] - c[k] for k in range(3)]                         # offset from the link COM
        d2 = sum(v * v for v in d)
        for a in range(3):
            for b in range(3):
                # parallel axis: I += m (|d|^2 delta_ab - d_a d_b), plus the part's own inertia
                I[a][b] += m * ((d2 if a == b else 0.0) - d[a] * d[b]) + (i_self if a == b else 0.0)
    return M, c, I


def fmt(v):
    """Format a vector for URDF attributes."""
    return " ".join(f"{x:.12g}" for x in v)   # full precision: pi/2 must stay pi/2


def link_xml(name, meshes, inertial):
    """One <link>: inertia, plus a visual and a collision element per mesh file."""
    M, c, I = inertial
    out = [f'  <link name="{name}">',
           f'    <inertial>',
           f'      <origin xyz="{fmt(c)}" rpy="0 0 0"/>',
           f'      <mass value="{M:.6g}"/>',
           f'      <inertia ixx="{I[0][0]:.6g}" ixy="{I[0][1]:.6g}" ixz="{I[0][2]:.6g}" '
           f'iyy="{I[1][1]:.6g}" iyz="{I[1][2]:.6g}" izz="{I[2][2]:.6g}"/>',
           f'    </inertial>']
    for mesh in meshes:
        # mesh paths are relative to this URDF (model/ -> ../static/meshes/)
        geom = f'<geometry><mesh filename="../static/meshes/{mesh}.stl" scale="1 1 1"/></geometry>'
        out.append(f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/>{geom}</visual>')
        out.append(f'    <collision><origin xyz="0 0 0" rpy="0 0 0"/>{geom}</collision>')
    out.append('  </link>')
    return "\n".join(out)


def joint_xml(name, parent, child, j, kind="revolute"):
    """One revolute <joint> from a robot_config joint dict."""
    act = ACTUATOR[j["model"]]
    return "\n".join([
        f'  <joint name="{name}" type="{kind}">',
        f'    <parent link="{parent}"/>',
        f'    <child link="{child}"/>',
        f'    <origin xyz="{fmt(j["origin_xyz"])}" rpy="{fmt(j["origin_rpy"])}"/>',
        f'    <axis xyz="{fmt(j["axis"])}"/>',
        f'    <limit lower="{j["limits"][0]:.12g}" upper="{j["limits"][1]:.12g}" '
        f'effort="{act["effort"]}" velocity="{act["velocity"]}"/>',
        f'    <dynamics damping="0.01" friction="0.0"/>',
        '  </joint>'])


def main(out_path):
    props = json.load(open(ROOT / "model" / "mass_props.json"))["parts"]
    # group the CAD parts by the link they were assigned to in step_to_model.py
    by_link = {}
    for name, p in props.items():
        by_link.setdefault(p["link"], []).append((name, p))

    def meshes_for(link):
        return [f.stem for f in sorted((ROOT / "static" / "meshes").glob(f"{link}_*.stl"))]

    xml = ['<?xml version="1.0"?>',
           '<!-- Generated by tools/make_urdf.py from robot_config.py and the CAD meshes. Do not edit by hand. -->',
           '<robot name="dxl_arm">']
    # fixed base (bolted to the table): the URDF converter's --fix_base anchors it
    xml.append(link_xml("base", meshes_for("base"), link_inertial(by_link["base"])))
    # the 5-joint arm: base -> link1 -> ... -> link5
    parent = "base"
    for i, (link, j) in enumerate(zip(ARM_LINKS, cfg.JOINTS)):
        xml.append(link_xml(link, meshes_for(link), link_inertial(by_link[link])))
        xml.append(joint_xml(f"joint{i + 1}", parent, link, j))
        parent = link
    # gripper finger, hinged on the hand (link5)
    g = cfg.GRIPPER
    xml.append(link_xml("finger", meshes_for("finger"), link_inertial(by_link["finger"])))
    xml.append(joint_xml("gripper", "link5", "finger", g))
    # tool centre point: a tiny massless-ish frame for Isaac Lab to track as the end effector
    xml.append('\n'.join([
        '  <link name="tcp">',
        '    <inertial><origin xyz="0 0 0"/><mass value="0.001"/>'
        '<inertia ixx="1e-8" ixy="0" ixz="0" iyy="1e-8" iyz="0" izz="1e-8"/></inertial>',
        '  </link>',
        '  <joint name="tcp_joint" type="fixed">',
        '    <parent link="link5"/>',
        '    <child link="tcp"/>',
        f'    <origin xyz="{fmt(cfg.TOOL_XYZ)}" rpy="{fmt(cfg.TOOL_RPY)}"/>',
        '  </joint>']))
    xml.append('</robot>\n')
    Path(out_path).write_text("\n".join(xml))
    total = sum(link_inertial(v)[0] for v in by_link.values())
    print(f"wrote {out_path}  (total mass {total * 1000:.0f} g, estimate)")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ROOT / "model" / "arm.urdf")
