"""
Dynamixel bus for a mixed XM430 + XL-320 chain (Protocol 2.0, one shared bus).

The two models have different control tables, so the XM servos use
GroupSyncWrite/GroupSyncRead and the XL-320s use individual packets.
All public methods take and return joint angles in radians (kinematic
convention), using each joint's zero_tick and direction from robot_config.
"""
from __future__ import annotations

import math
import time

# ---- control tables ---------------------------------------------------------
MODELS = {
    # XM430-W350 (X-series control table)
    "XM430": dict(
        model_number=1020,
        ticks_per_rev=4096, tick_min=0, tick_max=4095,
        TORQUE_ENABLE=(64, 1), LED=(65, 1), OPERATING_MODE=(11, 1), HW_ERROR=(70, 1),
        PROFILE_ACCEL=(108, 4), PROFILE_VEL=(112, 4),
        GOAL_POS=(116, 4), PRESENT_POS=(132, 4),
        PRESENT_VOLT=(144, 2), PRESENT_TEMP=(146, 1), PRESENT_LOAD=(126, 2),
    ),
    # XL-320 (its own control table; 0..1023 over 300 degrees)
    "XL320": dict(
        model_number=350,
        ticks_per_rev=1024 * 360 / 300, tick_min=0, tick_max=1023,
        TORQUE_ENABLE=(24, 1), LED=(25, 1), CONTROL_MODE=(11, 1), HW_ERROR=(50, 1),
        MOVING_SPEED=(32, 2),
        GOAL_POS=(30, 2), PRESENT_POS=(37, 2),
        PRESENT_VOLT=(45, 1), PRESENT_TEMP=(46, 1), PRESENT_LOAD=(41, 2),
    ),
}

XM_PROFILE_VEL = 120   # x0.229 rpm ~ 27 rpm cap (safety; server interpolates anyway)
XM_PROFILE_ACC = 30
XL_MOVING_SPEED = 400  # x0.111 rpm ~ 44 rpm (0 would mean "no limit" on XL-320!)


def rad_to_tick(q, j):
    m = MODELS[j["model"]]
    t = j["zero_tick"] + j["direction"] * q * m["ticks_per_rev"] / (2 * math.pi)
    return int(round(min(max(t, m["tick_min"]), m["tick_max"])))


def tick_to_rad(t, j):
    m = MODELS[j["model"]]
    return j["direction"] * (t - j["zero_tick"]) * 2 * math.pi / m["ticks_per_rev"]


def _signed32(v):
    return v - (1 << 32) if v & (1 << 31) else v


class BusError(RuntimeError):
    pass


class DxlBus:
    def __init__(self, joints, port, baudrate, protocol=2.0):
        from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncWrite, GroupSyncRead
        self.joints = joints
        self.port = PortHandler(port)
        self.ph = PacketHandler(protocol)
        if not self.port.openPort():
            raise BusError(f"Could not open {port}")
        if not self.port.setBaudRate(baudrate):
            raise BusError(f"Could not set baud {baudrate}")
        self.xm = [j for j in joints if j["model"] == "XM430"]
        self.xl = [j for j in joints if j["model"] == "XL320"]
        xm = MODELS["XM430"]
        self.sw_xm = GroupSyncWrite(self.port, self.ph, *xm["GOAL_POS"])
        # Sync write gets no status reply, so no stray packets corrupt the next read
        self.sw_xl = GroupSyncWrite(self.port, self.ph, *MODELS["XL320"]["GOAL_POS"])
        self.sr_xm = GroupSyncRead(self.port, self.ph, *xm["PRESENT_POS"])
        for j in self.xm:
            self.sr_xm.addParam(j["id"])
        self.simulated = False

    # ---- low level
    def _write(self, j, reg, val):
        addr, size = MODELS[j["model"]][reg]
        fn = {1: self.ph.write1ByteTxRx, 2: self.ph.write2ByteTxRx, 4: self.ph.write4ByteTxRx}[size]
        res, err = fn(self.port, j["id"], addr, int(val))
        if res != 0:
            raise BusError(f"{j['name']} (ID {j['id']}) write {reg}: {self.ph.getTxRxResult(res)}")
        return err

    def _read(self, j, reg):
        addr, size = MODELS[j["model"]][reg]
        fn = {1: self.ph.read1ByteTxRx, 2: self.ph.read2ByteTxRx, 4: self.ph.read4ByteTxRx}[size]
        val, res, err = fn(self.port, j["id"], addr)
        if res != 0:
            raise BusError(f"{j['name']} (ID {j['id']}) read {reg}: {self.ph.getTxRxResult(res)}")
        return val

    # ---- public API
    def ping_all(self):
        """{joint name: (ok, model_number or error text)}; checks the model matches config."""
        out = {}
        for j in self.joints:
            model, res, _ = self.ph.ping(self.port, j["id"])
            if res != 0:
                out[j["name"]] = (False, self.ph.getTxRxResult(res))
            elif model != MODELS[j["model"]]["model_number"]:
                out[j["name"]] = (False, f"model number {model}, expected {j['model']}")
            else:
                out[j["name"]] = (True, model)
        return out

    def setup(self):
        """One-time config at startup (torque must be off to change mode)."""
        for j in self.xm:
            self._write(j, "TORQUE_ENABLE", 0)
            self._write(j, "OPERATING_MODE", 3)       # position control
            self._write(j, "PROFILE_ACCEL", XM_PROFILE_ACC)
            self._write(j, "PROFILE_VEL", XM_PROFILE_VEL)
        for j in self.xl:
            self._write(j, "TORQUE_ENABLE", 0)
            self._write(j, "CONTROL_MODE", 2)         # joint (position) mode
            self._write(j, "MOVING_SPEED", XL_MOVING_SPEED)

    def torque(self, on: bool):
        """Enable/disable all servos. Torque-off tries every servo (twice) even if some fail."""
        if on:
            for j in self.joints:
                self._write(j, "TORQUE_ENABLE", 1)
            return
        failed = []
        for attempt in range(2):
            failed = []
            for j in self.joints:
                try:
                    self._write(j, "TORQUE_ENABLE", 0)
                except BusError as e:
                    failed.append(str(e))
            if not failed:
                return
            self.port.clearPort()
        raise BusError("Torque OFF failed for: " + "; ".join(failed))

    def write_goals(self, q):
        self.sw_xm.clearParam()
        for j, qi in zip(self.joints, q):
            if j["model"] != "XM430":
                continue
            t = rad_to_tick(qi, j)
            self.sw_xm.addParam(j["id"], [t & 0xFF, (t >> 8) & 0xFF, (t >> 16) & 0xFF, (t >> 24) & 0xFF])
        if self.xm:
            res = self.sw_xm.txPacket()
            if res != 0:
                raise BusError(f"sync write: {self.ph.getTxRxResult(res)}")
        self.sw_xl.clearParam()
        for j, qi in zip(self.joints, q):
            if j["model"] == "XL320":
                t = rad_to_tick(qi, j)
                self.sw_xl.addParam(j["id"], [t & 0xFF, (t >> 8) & 0xFF])
        if self.xl:
            res = self.sw_xl.txPacket()
            if res != 0:
                raise BusError(f"sync write (XL-320): {self.ph.getTxRxResult(res)}")

    def read_positions(self):
        q = [0.0] * len(self.joints)
        if self.xm:
            res = self.sr_xm.txRxPacket()
            if res != 0:
                raise BusError(f"sync read: {self.ph.getTxRxResult(res)}")
        for i, j in enumerate(self.joints):
            if j["model"] == "XM430":
                addr, size = MODELS["XM430"]["PRESENT_POS"]
                if not self.sr_xm.isAvailable(j["id"], addr, size):
                    raise BusError(f"{j['name']} missing from sync read")
                t = _signed32(self.sr_xm.getData(j["id"], addr, size))
            else:
                t = self._read(j, "PRESENT_POS")
            q[i] = tick_to_rad(t, j)
        return q

    def read_status(self):
        """Slow-rate diagnostics: temperature (C), voltage (V), hardware error byte."""
        out = []
        for j in self.joints:
            try:
                v = self._read(j, "PRESENT_VOLT")
                out.append(dict(temp=self._read(j, "PRESENT_TEMP"),
                                volt=v / 10.0,
                                hw_error=self._read(j, "HW_ERROR")))
            except BusError as e:
                out.append(dict(error=str(e)))
        return out

    def close(self):
        try:
            self.torque(False)
        finally:
            self.port.closePort()


class SimBus:
    """Stand-in with the same API so the GUI/kinematics can be tested with no hardware."""
    simulated = True

    def __init__(self, joints, *a, **k):
        self.joints = joints
        self.q = [0.0] * len(joints)
        self.goal = list(self.q)
        self.on = False
        self._t = time.monotonic()

    def ping_all(self):
        return {j["name"]: (True, "sim") for j in self.joints}

    def setup(self):
        pass

    def torque(self, on):
        self.on = on

    def write_goals(self, q):
        # quantise like the real servos would
        self.goal = [tick_to_rad(rad_to_tick(qi, j), j) for qi, j in zip(q, self.joints)]

    def read_positions(self):
        now = time.monotonic()
        dt, self._t = now - self._t, now
        if self.on:
            step = 3.0 * dt  # rad/s
            self.q = [q + max(-step, min(step, g - q)) for q, g in zip(self.q, self.goal)]
        return list(self.q)

    def read_status(self):
        return [dict(temp=30, volt=12.0 if j["model"] == "XM430" else 7.4, hw_error=0) for j in self.joints]

    def close(self):
        pass
