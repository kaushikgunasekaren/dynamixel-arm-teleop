"""
Bluetooth bus: drives the servos through the XIAO ESP32-S3 BLE bridge instead of the
USB cable, with the same API as dxl_bus.DxlBus, so server.py runs unchanged on top of it.

  laptop (server.py --ble) --BLE--> XIAO "DXL-Arm" --UART--> OpenRB-150 --> servos

The OpenRB runs firmware/openrb_ble_bridge, which speaks a small text protocol
(angles in degrees, 0 = arm vertical; see that sketch for the full list):
  Q d1..d6   stream goal positions (no reply)      R -> "POS d1..d6"
  T 1 / T 0  torque on / off                       D -> "DIAG t,v,e ..." (diagnostics)
  PING -> "PONG"

Timing: a Bluetooth round trip takes tens of milliseconds, far slower than the server's
50 Hz control loop. So the link runs in its own thread:
  * a poller reads positions (R) ~10x per second and diagnostics (D) every 2 s, and the
    control loop's read_positions()/read_status() just return the latest cached values;
  * write_goals() only stores the newest goal, and a streamer sends it (Q) ~20x per
    second, dropping stale goals instead of queueing them.
Torque on/off are the exceptions: they wait for the arm's reply, because the E-STOP
must be confirmed.

PIN: the XIAO bridge starts every connection locked and forwards nothing until it gets
"PIN <code>" (firmware/esp32_ble_bridge). Pass the code as BleBus(..., pin=...).

Note: the OpenRB firmware has its own copy of each joint's zero_tick, direction and
limits (it converts degrees to ticks itself) - keep it in sync with robot_config.py.
"""
from __future__ import annotations

import asyncio
import math
import threading
import time

from dxl_bus import BusError

# Nordic UART Service (fixed by the standard; must match firmware/esp32_ble_bridge)
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # we write commands here
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # replies arrive here as notifications

STREAM_HZ = 20          # goal updates sent to the arm per second
POLL_HZ = 10            # position reads per second
STATUS_EVERY_S = 2.0    # diagnostics interval
STALE_S = 1.0           # positions older than this count as a lost link
REPLY_TIMEOUT_S = 1.0


class BleBus:
    """The servo bus over Bluetooth. `joints` is robot_config.SERVOS (arm joints + gripper)."""
    simulated = False

    def __init__(self, joints, name="DXL-Arm", pin=None, scan_timeout=15.0):
        self.joints = joints
        self.name = name
        self.pin = pin                  # the bridge stays locked until it gets this PIN
        # shared state, written by the Bluetooth thread, read by the server's threads
        self._q = None                  # latest measured angles (rad)
        self._q_time = 0.0              # when they were read (time.monotonic)
        self._status = [dict(error="no data yet") for _ in joints]
        self._error = ""                # latest link/servo problem, raised to the server
        self._goal = None               # newest goal line to stream ("Q ..."), or None
        self._goal_lock = threading.Lock()
        self._goal_prev = None          # (time, q) of the goal before the newest one
        self._goal_now = None           # (time, q) of the newest goal
        self._stream = False            # only stream while torque is on (see torque())
        self._connected = False
        # the asyncio event loop that owns the Bluetooth connection runs in its own thread
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()
        self._run(self._connect(scan_timeout), timeout=scan_timeout + 20)

    # ------------------------------------------------------------------ thread plumbing
    def _run(self, coro, timeout=5.0):
        """Run a coroutine on the Bluetooth thread and wait for its result."""
        fut = asyncio.run_coroutine_threadsafe(coro, self._loop)
        try:
            return fut.result(timeout)
        except TimeoutError:
            fut.cancel()
            raise BusError("Bluetooth: no reply in time") from None

    async def _connect(self, scan_timeout):
        from bleak import BleakClient, BleakScanner   # imported here so --sim/USB don't need bleak
        print(f"Bluetooth: looking for {self.name}...")
        dev = await BleakScanner.find_device_by_name(self.name, timeout=scan_timeout)
        if dev is None:
            raise BusError(f"Bluetooth device {self.name} not found (powered? in range? "
                           "connected to a phone/browser already?)")
        self._client = BleakClient(dev, disconnected_callback=self._on_disconnect)
        await self._client.connect()
        self._replies: asyncio.Queue[str] = asyncio.Queue()
        self._write_lock = asyncio.Lock()   # one line on the air at a time (no interleaving)
        self._ask_lock = asyncio.Lock()     # one question at a time (replies come back in order)
        self._buf = ""
        await self._client.start_notify(NUS_TX, self._on_data)
        self._connected = True
        print(f"Bluetooth: connected to {self.name} ({dev.address})")
        # the bridge starts every connection locked: unlock it with the PIN
        if not self.pin:
            await self._client.disconnect()
            raise BusError("the Bluetooth bridge needs its PIN: start the server with --ble-pin <code> "
                           "(or set DXL_BLE_PIN)")
        reply = await self._ask(f"PIN {self.pin}")
        if reply != "OK":
            await self._client.disconnect()
            raise BusError(f"Bluetooth PIN refused: {reply}")
        # first position read before the server starts, then the background tasks
        await self._poll_positions()
        self._tasks = [asyncio.create_task(self._streamer()), asyncio.create_task(self._poller())]

    def _on_disconnect(self, _client):
        self._connected = False
        self._error = "Bluetooth link lost (the arm keeps its last state: holding if torque was on)"

    def _on_data(self, _char, data: bytearray):
        """Notifications arrive in small packets: rebuild whole reply lines."""
        self._buf += data.decode(errors="replace")
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            line = line.strip().lstrip("�")      # drop junk from link start-up
            if not line:
                continue
            if line.startswith("ERR Q"):
                # an error from a streamed goal (Q never replies on success)
                self._error = line[6:]
            else:
                self._replies.put_nowait(line)

    # ------------------------------------------------------------------ protocol
    async def _send(self, line: str):
        data = (line + "\n").encode()
        async with self._write_lock:
            # 20-byte pieces: the smallest BLE packet size, safe whatever the link negotiated
            for i in range(0, len(data), 20):
                await self._client.write_gatt_char(NUS_RX, data[i:i + 20], response=False)

    async def _ask(self, line: str) -> str:
        """Send a command and wait for its one-line reply."""
        if not self._connected:
            raise BusError(self._error or "Bluetooth not connected")
        async with self._ask_lock:
            while not self._replies.empty():          # drop anything unclaimed
                self._replies.get_nowait()
            await self._send(line)
            try:
                return await asyncio.wait_for(self._replies.get(), REPLY_TIMEOUT_S)
            except asyncio.TimeoutError:
                raise BusError(f"Bluetooth: no reply to {line!r}") from None

    async def _poll_positions(self):
        r = await self._ask("R")
        parts = r.split()
        if parts[:1] != ["POS"] or len(parts) != 1 + len(self.joints):
            raise BusError(f"unexpected reply to R: {r!r}")
        missing = [j["name"] for j, v in zip(self.joints, parts[1:]) if v == "?"]
        if missing:
            raise BusError("no answer from: " + ", ".join(missing))
        self._q = [math.radians(float(v)) for v in parts[1:]]
        self._q_time = time.monotonic()

    async def _poll_status(self):
        r = await self._ask("D")
        parts = r.split()
        if parts[:1] != ["DIAG"] or len(parts) != 1 + len(self.joints):
            raise BusError(f"unexpected reply to D: {r!r}")
        out = []
        for j, v in zip(self.joints, parts[1:]):
            if v == "?":
                out.append(dict(error=f"{j['name']} did not answer"))
            else:
                t, volt, e = (int(x) for x in v.split(","))
                out.append(dict(temp=t, volt=volt / 10.0, hw_error=e))
        self._status = out

    async def _poller(self):
        """Background: positions ~POLL_HZ, diagnostics every STATUS_EVERY_S."""
        last_status = 0.0
        while self._connected:
            try:
                await self._poll_positions()
                if time.monotonic() - last_status > STATUS_EVERY_S:
                    await self._poll_status()
                    last_status = time.monotonic()
                self._error = ""
            except BusError as e:
                self._error = str(e)
            await asyncio.sleep(1 / POLL_HZ)

    async def _streamer(self):
        """Background: send the newest goal STREAM_HZ times a second (only while torque is on).

        Runs on a fixed clock (next send = previous + 1/STREAM_HZ) rather than sleeping a
        fixed time after each send: the OpenRB sizes each servo's speed from the time between
        points, so an even rhythm gives even motion.
        """
        sent = None
        period = 1 / STREAM_HZ
        loop = asyncio.get_running_loop()
        next_t = loop.time()
        while self._connected:
            goal = self._sample_goal() if self._stream else None
            if goal is not None and goal != sent:
                try:
                    await self._send(goal)
                    sent = goal
                except Exception as e:                # e.g. the link dropped mid-write
                    self._error = f"Bluetooth write failed: {e}"
            next_t += period
            delay = next_t - loop.time()
            if delay < 0:                             # fell behind (slow write): resync
                next_t, delay = loop.time(), 0
            await asyncio.sleep(delay)

    # ------------------------------------------------------------------ DxlBus API
    def ping_all(self):
        """{joint name: (ok, info)}, from one position read."""
        try:
            self._run(self._poll_positions())
            return {j["name"]: (True, "ble") for j in self.joints}
        except BusError as e:
            msg = str(e)
            return {j["name"]: (j["name"] not in msg, msg if j["name"] in msg else "ble")
                    for j in self.joints}

    def setup(self):
        """Start limp. Speed limits are set by the OpenRB when streaming begins."""
        self.torque(False)

    def torque(self, on: bool):
        if not on:
            # stop streaming FIRST: a goal arriving after T 0 would switch torque back on
            # (the firmware enables torque when a stream starts)
            self._stream = False
            self._goal = None
            with self._goal_lock:
                self._goal_prev = self._goal_now = None
        # the XL-320s drop the odd reply (often right after the OpenRB resets), and T goes to
        # every servo: retry a few times before giving up (a failed T 0 at startup killed the server)
        for _ in range(3):
            r = self._run(self._ask("T 1" if on else "T 0"))
            if r == "OK":
                break
            time.sleep(0.2)
        if r != "OK":
            raise BusError(f"torque {'on' if on else 'off'}: {r}")
        if on:
            self._stream = True

    def write_goals(self, q):
        """Store the newest goal; the streamer sends it (stale goals are simply replaced)."""
        # 0.01 deg: coarser rounding makes slow steps uneven (0.1, 0.2, 0.1 ...), which the
        # OpenRB turns into uneven speeds, i.e. shaking at the start and end of every move
        # Keep the last two goals with their times: the streamer samples the trajectory at its
        # own moments (20 Hz) between the control loop's ticks (50 Hz), so it interpolates
        # instead of taking whichever tick came last. Taking the last tick made consecutive
        # points alternately 2 and 3 ticks apart: a +-20 % speed wobble on the arm.
        now = time.monotonic()
        q = [float(x) for x in q]
        with self._goal_lock:
            self._goal_prev = self._goal_now
            self._goal_now = (now, q)
            self._goal = self._format(q)

    @staticmethod
    def _format(q):
        return "Q " + " ".join(f"{math.degrees(x):.2f}" for x in q)

    def _sample_goal(self):
        """The trajectory at this moment, interpolated between the last two goals."""
        with self._goal_lock:
            prev, cur = self._goal_prev, self._goal_now
        if cur is None:
            return None
        t1, q1 = cur
        if prev is None:
            return self._format(q1)
        t0, q0 = prev
        if t1 - t0 <= 0 or q0 == q1:
            return self._format(q1)       # standing still: exactly the goal (no interpolation)
        # we are somewhere in the tick after t1; the trajectory then was heading from q1
        # toward q1 + (q1 - q0). Stay at most one tick ahead, so it never runs past the target
        # by more than the controller's own next step.
        f = min(max((time.monotonic() - t1) / (t1 - t0), 0.0), 1.0)
        return self._format([b + (b - a) * f for a, b in zip(q0, q1)])

    def read_positions(self):
        if not self._connected:
            raise BusError(self._error or "Bluetooth not connected")
        if self._q is None or time.monotonic() - self._q_time > STALE_S:
            raise BusError(self._error or "no position update from the arm for over a second")
        return list(self._q)

    def read_status(self):
        return [dict(s) for s in self._status]

    def close(self):
        """Torque off (best effort) and disconnect."""
        try:
            if self._connected:
                self.torque(False)
        except BusError:
            pass
        finally:
            async def _bye():
                for t in getattr(self, "_tasks", []):
                    t.cancel()
                if getattr(self, "_client", None) is not None:
                    await self._client.disconnect()
            try:
                self._run(_bye())
            except Exception:
                pass
            self._loop.call_soon_threadsafe(self._loop.stop)
