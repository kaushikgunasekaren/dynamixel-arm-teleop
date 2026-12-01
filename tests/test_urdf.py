"""
The URDF (model/arm.urdf, used for Isaac Sim / Isaac Lab) must describe exactly the same
robot as kinematics.py (used by the GUI and the real robot). This parses the URDF on its
own, computes FK by chaining its <joint> transforms, and compares with Arm.fk.
"""
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import robot_config as cfg
from kinematics import Arm, axis_angle_R, make_T, rpy_to_R

arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)


def load_urdf(tmp_path):
    """Regenerate the URDF into a temp dir (so the test checks the generator, not a stale file)."""
    out = tmp_path / "arm.urdf"
    subprocess.run([sys.executable, str(ROOT / "tools" / "make_urdf.py"), str(out)], check=True,
                   capture_output=True)
    # mesh paths are relative to model/; for this test only the joints matter
    return ET.parse(out).getroot()


def urdf_fk(root, q, child_link):
    """FK from the base to `child_link`, walking parent links up from the child."""
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain = []
    link = child_link
    while link in joints:                        # collect joints from the child back to the base
        chain.append(joints[link])
        link = joints[link].find("parent").get("link")
    T = np.eye(4)
    for j in reversed(chain):                    # then apply them base -> child
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        T = T @ make_T(rpy_to_R(*rpy), xyz)
        if j.get("type") == "revolute":
            axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
            T = T @ make_T(axis_angle_R(axis / np.linalg.norm(axis), q[j.get("name")]))
    return T


def test_urdf_matches_python_kinematics(tmp_path):
    root = load_urdf(tmp_path)
    names = [f"joint{i + 1}" for i in range(arm.n)]
    rng = np.random.default_rng(7)
    for _ in range(20):
        qa = rng.uniform(arm.lo, arm.hi)
        q = dict(zip(names, qa), gripper=0.0)
        assert np.allclose(urdf_fk(root, q, "tcp"), arm.fk(qa), atol=1e-9)
        for i, link in enumerate(["link1", "link2", "link3", "link4", "link5"]):
            assert np.allclose(urdf_fk(root, q, link), arm.fk_all(qa)[i], atol=1e-9)


def test_urdf_limits_and_masses(tmp_path):
    root = load_urdf(tmp_path)
    js = {j.get("name"): j for j in root.findall("joint")}
    for i, jc in enumerate(cfg.JOINTS):
        lim = js[f"joint{i + 1}"].find("limit")
        assert np.isclose(float(lim.get("lower")), jc["limits"][0])
        assert np.isclose(float(lim.get("upper")), jc["limits"][1])
    for link in root.findall("link"):
        m = float(link.find("inertial/mass").get("value"))
        assert m > 0                              # the physics engine needs positive mass
        I = link.find("inertial/inertia")
        assert all(float(I.get(k)) > 0 for k in ("ixx", "iyy", "izz"))
