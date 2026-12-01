"""
Bus setup helper (alternative to Dynamixel Wizard). OpenRB-150 must be running
the usb_to_dynamixel pass-through sketch.

  python dxl_setup.py scan                      # ping IDs 0-30 at every common baud
  python dxl_setup.py set-id  --baud 57600 1 3  # change ID 1 -> 3 (only ONE servo with ID 1 on the bus!)
  python dxl_setup.py set-baud --baud 57600 3   # set ID 3 to 1 Mbps (the project's bus speed)
  python dxl_setup.py read                      # raw positions of the configured servos (for calibration)

Changes are written to EEPROM, so they persist after power-off.

Typical new-servo workflow: connect ONE servo, `scan` (new servos answer as ID 1 —
XM430s at 57600, XL-320s at 1 Mbps), `set-id` to its joint's ID, and for XMs `set-baud`
to 1 Mbps. Repeat per servo, then chain them all and `scan` again.
"""
import argparse
import sys
import time

from dynamixel_sdk import PortHandler, PacketHandler

import robot_config as cfg

# Baud rates tried by `scan`, most likely first
BAUDS = [57600, 1_000_000, 115200, 9600, 2_000_000, 3_000_000, 4_000_000]
# model_number -> (name, ID addr, baud addr, torque addr, {baud: register value})
# (addresses differ between the X-series and the XL-320 control tables)
MODELS = {
    1020: ("XM430-W350", 7, 8, 64, {9600: 0, 57600: 1, 115200: 2, 1_000_000: 3, 2_000_000: 4}),
    350:  ("XL-320",     3, 4, 24, {9600: 0, 57600: 1, 115200: 2, 1_000_000: 3}),
}


def open_bus(port, baud):
    """Open the serial port at `baud`; exit with a message if that fails."""
    p = PortHandler(port)
    if not p.openPort() or not p.setBaudRate(baud):
        sys.exit(f"cannot open {port} @ {baud}")
    return p, PacketHandler(2.0)


def scan(port, max_id):
    """Ping every ID at every baud rate and print what answers."""
    found = []
    for baud in BAUDS:
        p, ph = open_bus(port, baud)
        for i in range(max_id + 1):
            model, res, _ = ph.ping(p, i)
            if res == 0:
                name = MODELS.get(model, (f"model {model}",))[0]
                print(f"  baud {baud:>8}  ID {i:>3}  {name}")
                found.append((baud, i, model))
        p.closePort()
    if not found:
        print("nothing found - check power, cable, and that the pass-through sketch is flashed")
    return found


def _model(p, ph, i):
    """Ping ID i and return its MODELS entry (exits if it doesn't answer or is unknown)."""
    model, res, _ = ph.ping(p, i)
    if res != 0:
        sys.exit(f"ID {i} did not respond: {ph.getTxRxResult(res)}")
    if model not in MODELS:
        sys.exit(f"unknown model number {model}")
    return MODELS[model]


def set_id(port, baud, old, new):
    """Change a servo's ID from `old` to `new` (refuses if `new` is already in use)."""
    p, ph = open_bus(port, baud)
    model, res, _ = ph.ping(p, new)
    if res == 0:
        sys.exit(f"ID {new} is already taken on the bus")
    name, id_addr, _, tq, _ = _model(p, ph, old)
    ph.write1ByteTxRx(p, old, tq, 0)                   # EEPROM is only writable with torque off
    res, err = ph.write1ByteTxRx(p, old, id_addr, new)
    time.sleep(0.1)
    ok = ph.ping(p, new)[1] == 0                       # confirm it now answers at the new ID
    print(f"{name}: ID {old} -> {new}: {'OK' if ok else 'FAILED ' + ph.getTxRxResult(res)}")


def set_baud(port, baud, i, new_baud):
    """Change servo i's baud rate from `baud` (current) to `new_baud`."""
    p, ph = open_bus(port, baud)
    name, _, baud_addr, tq, table = _model(p, ph, i)
    if new_baud not in table:
        sys.exit(f"{name} doesn't support {new_baud}")
    ph.write1ByteTxRx(p, i, tq, 0)                     # torque off so EEPROM can be written
    ph.write1ByteTxOnly(p, i, baud_addr, table[new_baud])  # reply comes at the new baud
    p.closePort()
    time.sleep(0.2)
    # reopen at the new speed and check the servo answers there
    p, ph = open_bus(port, new_baud)
    ok = ph.ping(p, i)[1] == 0
    print(f"{name} ID {i}: baud -> {new_baud}: {'OK' if ok else 'not responding at new baud'}")


def read(port):
    """
    Calibration helper: print the raw position of every servo in robot_config.SERVOS.
    With torque off, pose the arm by hand in the CAD pose (the kinematic zero), run this,
    and copy each printed zero_tick into robot_config.py.
    """
    p, ph = open_bus(port, cfg.BAUDRATE)
    for s in cfg.SERVOS:
        model, res, _ = ph.ping(p, s["id"])
        if res != 0:
            print(f"  ID {s['id']} {s['name']:16s} no response")
            continue
        if MODELS.get(model, ("",))[0].startswith("XM"):
            raw, res, _ = ph.read4ByteTxRx(p, s["id"], 132)    # XM430 Present Position
            raw = raw - (1 << 32) if raw & (1 << 31) else raw   # register is signed
        else:
            raw, res, _ = ph.read2ByteTxRx(p, s["id"], 37)      # XL-320 Present Position
        print(f"  ID {s['id']} {s['name']:16s} raw {raw:5d}   ->  zero_tick={raw}")
    p.closePort()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=cfg.PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("scan"); s.add_argument("--max-id", type=int, default=30)
    s = sub.add_parser("set-id"); s.add_argument("--baud", type=int, default=cfg.BAUDRATE)
    s.add_argument("old", type=int); s.add_argument("new", type=int)
    s = sub.add_parser("set-baud"); s.add_argument("--baud", type=int, required=True, help="current baud")
    s.add_argument("id", type=int); s.add_argument("new_baud", type=int, nargs="?", default=cfg.BAUDRATE)
    sub.add_parser("read")
    a = ap.parse_args()
    if a.cmd == "scan":
        scan(a.port, a.max_id)
    elif a.cmd == "read":
        read(a.port)
    elif a.cmd == "set-id":
        set_id(a.port, a.baud, a.old, a.new)
    else:
        set_baud(a.port, a.baud, a.id, a.new_baud)
