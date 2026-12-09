"""The demo routine (show.py): every waypoint is reachable, inside the joint limits and clear
of the table, and playing it on the simulator ends at HOME and hands control back."""
import time

import numpy as np

import robot_config as cfg
import show
from dxl_bus import SimBus
from server import Controller, arm


def test_show_is_valid():
    acts = show.build(arm)
    show.validate(arm, acts)                      # raises on any problem
    assert [t for t, _ in acts][0] == "Waking up"


def test_pick_and_place_points_down_with_untwisted_forearm():
    acts = dict(show.build(arm))
    for s in acts["Pick and place"]:
        assert arm.fk(s["q"])[2, 2] < -0.95          # tool z axis points at the table
        assert abs(s["q"][3]) < 10 * show.DEG        # forearm roll stays near 0


def test_takeover_cancels_and_keeps_new_target():
    ctl = Controller(SimBus(cfg.SERVOS))
    try:
        ctl.set_torque(True)
        sh = show.Show(ctl, arm)
        sh.start()
        time.sleep(0.5)
        assert sh.running
        sh.stop()                                    # another command takes over...
        ctl.set_target(cfg.HOME)                     # ...and sets its own target
        time.sleep(0.2)
        assert not sh.running
        np.testing.assert_allclose(ctl.q_target[:arm.n], cfg.HOME[:arm.n])
    finally:
        ctl.close()
