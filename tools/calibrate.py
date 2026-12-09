"""
Calibration helper for after a rebuild: zero ticks, directions and joint limits.

Talks to the servos directly over USB (stop server.py first) and never turns torque on.

    # 1. hold the arm in the calibration pose (arm straight up, base facing front, forearm roll
    #    neutral, wrist straight, gripper nearly closed) and read every servo's raw position:
    .venv/bin/python tools/calibrate.py zero
    #    -> new zero_tick per joint, and a check that each joint's limits still fit the servo's
    #       position-mode range from that zero (if not, re-seat the horn nearer the centre)

    # 2. after putting the new zero_ticks in robot_config.py: move joints by hand and watch the
    #    angles (directions: a joint moved "positive" must read positive), and sweep every joint to
    #    its hard stops to record the extremes (limits = stops minus a 5 deg margin):
    .venv/bin/python tools/calibrate.py watch --seconds 120

Positive directions (the kinematic model's convention, check against the GUI's 3D view):
J2/J3 positive = bending forward/down from vertical (HOME is J2 +50, J3 +65).
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot_config as cfg  # noqa: E402
from dxl_bus import MODELS, BusError, DxlBus, _signed32, tick_to_rad  # noqa: E402

DEG = math.pi / 180


def raw_positions(bus):
    """Raw present position (encoder ticks) of every servo, in robot_config.SERVOS order."""
    out = []
    for j in bus.joints:
        v = bus._read(j, "PRESENT_POS")
        out.append(_signed32(v) if j["model"] == "XM430" else v)
    return out


def cmd_zero(bus, samples):
    readings = []
    for _ in range(samples):
        readings.append(raw_positions(bus))
        time.sleep(0.05)
    print(f"{'joint':18} {'raw now':>8} {'zero_tick':>9} {'change':>9}   limits fit the servo range?")
    for i, j in enumerate(bus.joints):
        vals = sorted(r[i] for r in readings)
        t = vals[len(vals) // 2]                                  # median: ignores a stray read
        m = MODELS[j["model"]]
        tpr = m["ticks_per_rev"] / 360.0                          # ticks per degree
        change = (t - j["zero_tick"]) / tpr
        # in position mode the goal must stay inside tick_min..tick_max: do the limits fit?
        lo, hi = (math.degrees(x) for x in j["limits"])
        ends = sorted(t + j["direction"] * a * tpr for a in (lo, hi))
        fits = ends[0] >= m["tick_min"] and ends[1] <= m["tick_max"]
        spread = vals[-1] - vals[0]
        note = "ok" if fits else (f"NO: limits {lo:.0f}..{hi:.0f} need ticks {ends[0]:.0f}..{ends[1]:.0f} "
                                  f"(servo {m['tick_min']}..{m['tick_max']}): re-seat the horn")
        if spread > 3 * tpr:
            note += f"  (moved {spread / tpr:.1f} deg while reading: hold still)"
        print(f"{j['name']:18} {t:8d} {j['zero_tick']:9d} {change:+8.1f}°   {note}")
    status = bus.read_status()
    print("\nsupply: " + ", ".join(f"{j['name'].split()[0]} {s.get('volt', '?')} V"
                                   for j, s in zip(bus.joints, status)))


def cmd_watch(bus, seconds):
    lo = [math.inf] * len(bus.joints)
    hi = [-math.inf] * len(bus.joints)
    names = [j["name"].split()[0] for j in bus.joints]
    t_end = time.monotonic() + seconds
    last = 0.0
    while time.monotonic() < t_end:
        try:
            q = [math.degrees(tick_to_rad(t, j)) for t, j in zip(raw_positions(bus), bus.joints)]
        except BusError:
            continue                                             # a dropped reply: next sample
        for i, a in enumerate(q):
            lo[i], hi[i] = min(lo[i], a), max(hi[i], a)
        if time.monotonic() - last > 0.5:
            print("  ".join(f"{n} {a:7.1f}" for n, a in zip(names, q)), flush=True)
            last = time.monotonic()
        time.sleep(0.05)
    print("\nextremes reached (deg):")
    for n, j, a, b in zip(names, bus.joints, lo, hi):
        cl, ch = (math.degrees(x) for x in j["limits"])
        print(f"  {n:8} {a:7.1f} .. {b:6.1f}    (configured limits {cl:.0f} .. {ch:.0f})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=("zero", "watch"))
    ap.add_argument("--seconds", type=float, default=60, help="watch: how long to record")
    ap.add_argument("--samples", type=int, default=15, help="zero: readings to take the median of")
    ap.add_argument("--port", default=cfg.PORT)
    a = ap.parse_args()
    bus = DxlBus(cfg.SERVOS, a.port, cfg.BAUDRATE, cfg.PROTOCOL)
    try:
        bad = {k: v for k, v in bus.ping_all().items() if not v[0]}
        if bad:
            for k, v in bad.items():
                print(f"  {k}: {v[1]}")
            raise SystemExit("Some servos did not answer: check wiring and power first.")
        cmd_zero(bus, a.samples) if a.mode == "zero" else cmd_watch(bus, a.seconds)
    finally:
        bus.port.closePort()                                     # leave torque as it is


if __name__ == "__main__":
    main()
