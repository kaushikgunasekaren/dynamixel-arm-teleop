"""Check the browser digital twin (static/sim.js) against the Python kinematics."""
import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import robot_config as cfg
from export_demo import demo_config
from kinematics import Arm

pytestmark = pytest.mark.skipif(shutil.which("node") is None, reason="node not installed")

arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)


def run_js(body: str, data):
    """Run a JS snippet with `sim` (the module) and `data` in scope; it must print JSON."""
    script = (f"const sim = await import({json.dumps((ROOT / 'static/sim.js').as_uri())});\n"
              f"const data = {json.dumps(data)};\n{body}")
    r = subprocess.run(["node", "--input-type=module", "-e", script],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_fk_and_jacobian_match_python():
    qs = np.random.default_rng(3).uniform(arm.lo, arm.hi, (20, arm.n))
    out = run_js("""
      const a = new sim.Arm(data.cfg.kin.joints, data.cfg.kin.tool_xyz, data.cfg.kin.tool_rpy);
      console.log(JSON.stringify(data.qs.map(q => [a.fk(q), a.jacobian(q)])));
    """, dict(cfg=demo_config(), qs=qs.tolist()))
    for q, (T, J) in zip(qs, out):
        assert np.allclose(T, arm.fk(q), atol=1e-12)
        assert np.allclose(J, arm.jacobian(q), atol=1e-12)


def test_ik_and_soft_ik_reach_targets():
    rng = np.random.default_rng(4)
    qs = rng.uniform(arm.lo * 0.9, arm.hi * 0.9, (15, arm.n))
    goals = [arm.fk(q).tolist() for q in qs]
    seeds = (qs + rng.normal(0, 0.3, qs.shape)).tolist()
    out = run_js("""
      const a = new sim.Arm(data.cfg.kin.joints, data.cfg.kin.tool_xyz, data.cfg.kin.tool_rpy);
      console.log(JSON.stringify(data.goals.map((T, i) => {
        const r = a.ik(T, data.seeds[i]); return [r.ok, r.q];
      })));
    """, dict(cfg=demo_config(), goals=goals, seeds=seeds))
    for T, (ok, q) in zip(goals, out):
        assert ok
        assert np.linalg.norm(arm.fk(q)[:3, 3] - np.array(T)[:3, 3]) < 1e-3

    # soft IK along a drag path where the exact orientation may be infeasible
    q0 = np.array(cfg.HOME[:arm.n])
    T0 = arm.fk(q0)
    path = []
    for k in range(1, 21):
        T = T0.copy()
        T[:3, 3] += np.array([0.06, 0, -0.03]) * k / 20   # sideways and down
        path.append(T.tolist())
    res = run_js("""
      const a = new sim.Arm(data.cfg.kin.joints, data.cfg.kin.tool_xyz, data.cfg.kin.tool_rpy);
      let q = data.q0; const out = [];
      for (const T of data.path) { const r = a.ikSoft(T, q); q = r.q; out.push([r.ok, r.info.pos_err]); }
      console.log(JSON.stringify(out));
    """, dict(cfg=demo_config(), q0=q0.tolist(), path=path))
    assert all(ok and err < 5e-4 for ok, err in res)


def test_simsocket_protocol():
    out = run_js("""
      const s = new sim.SimSocket(data.cfg);
      const got = [];
      s.onmessage = e => { const m = JSON.parse(e.data); if (m.type !== 'state') got.push(m); };
      await new Promise(r => setTimeout(r, 20));
      const T = s.arm.fk(s.target.slice(0, s.n)); T[1][3] -= 0.02;
      s.send(JSON.stringify({ cmd: 'speed', value: 1 }));
      s.send(JSON.stringify({ cmd: 'teleop', xyz: [T[0][3], T[1][3], T[2][3]],
                              R: T.slice(0, 3).map(r => r.slice(0, 3)), orientation: true, seq: 1 }));
      s.send(JSON.stringify({ cmd: 'pose', xyz: [2, 0, 0], rpy: [0, 0, 0] }));
      s.send(JSON.stringify({ cmd: 'gripper', action: 'close' }));
      await new Promise(r => setTimeout(r, 1500));
      const tcp = s.snapshot().tcp.xyz;
      s.close();
      console.log(JSON.stringify({ got, tcp, goal: [T[0][3], T[1][3], T[2][3]], grip: s.snapshot().q[s.n] }));
    """, dict(cfg=demo_config()))
    tele, far = out["got"]
    assert tele["type"] == "teleop" and tele["ok"]
    assert far["type"] == "ik" and not far["ok"]          # 2 m away: unreachable
    assert np.linalg.norm(np.array(out["tcp"]) - out["goal"]) < 1e-3  # twin moved there
    assert np.isclose(out["grip"], cfg.GRIPPER["closed"])               # gripper closed


def test_smooth_step_matches_python():
    from motion import smooth_step
    q0, target = [0.0, 0.5, -1.0], [1.2, 0.5, 0.3]
    out = run_js("""
      let q = data.q0, v = data.q0.map(() => 0); const qs = [];
      for (let k = 0; k < 120; k++) { [q, v] = sim.smoothStep(q, v, data.target, 1.0, 3.0, 0.02); qs.push(q); }
      console.log(JSON.stringify(qs));
    """, dict(q0=q0, target=target))
    q, v = np.array(q0), np.zeros(3)
    for k in range(120):
        q, v = smooth_step(q, v, target, 1.0, 3.0, 0.02)
        assert np.allclose(out[k], q, atol=1e-12)


def test_sync_limits_matches_python():
    from motion import smooth_step, sync_limits
    q0, target = [0.0, 0.5, -1.0, 0.1], [1.2, 0.6, 0.3, 0.9]
    out = run_js("""
      let q = data.q0, v = data.q0.map(() => 0); const qs = [];
      for (let k = 0; k < 120; k++) {
        const [vm, am] = sim.syncLimits(q, v, data.target, 1.0, 3.0, 3);
        [q, v] = sim.smoothStep(q, v, data.target, vm, am, 0.02); qs.push(q);
      }
      console.log(JSON.stringify(qs));
    """, dict(q0=q0, target=target))
    q, v = np.array(q0), np.zeros(4)
    for k in range(120):
        vm, am = sync_limits(q, v, target, 1.0, 3.0, n=3)
        q, v = smooth_step(q, v, target, vm, am, 0.02)
        assert np.allclose(out[k], q, atol=1e-12)

