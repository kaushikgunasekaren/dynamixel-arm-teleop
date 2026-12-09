# Running the arm for the presentation

A quick step-by-step for driving the arm from your own laptop. The full guide is
[HOW_TO_USE.md](HOW_TO_USE.md).

## Before you start

The arm runs from a laptop over USB through a small web page. You need these on the table:

- The assembled arm, with the OpenRB-150 controller board and the 7.4 V buck converter already
  wired to it. The board already has the right firmware on it: you do not need to flash anything.
- The 12 V power supply, plugged into the OpenRB's VIN input
- A USB-A to micro-USB **data** cable (a USB-C-to-C cable does not work with this board)
- Your laptop (Windows, macOS or Linux), set up once as in the next section

**Safety rules, every time:**

- **Unplugging the 12 V supply is the emergency stop.** Keep a hand near it whenever torque is on.
- **The on-screen E-STOP (or space bar) cuts torque on every servo, so the arm goes limp and falls.**
  Support the arm before pressing it, unless it is a real emergency.
- **Start every session with the speed slider at 20% or lower.**
- **Never connect an XL-320 (the three small servos: forearm roll, wrist, gripper) to 12 V.**
  They run on 7.4 V from the buck converter only; 12 V killed three of them.

## Set up your laptop (once, before the day)

You need **Python 3.12 or newer** and **git**, plus Chrome or Firefox. Do this at home; it needs internet.

1. **Download the code:**
   ```bash
   git clone https://github.com/kaushikgunasekaren/dynamixel-arm-teleop.git
   cd dynamixel-arm-teleop
   ```
   No git? On the GitHub page use **Code → Download ZIP**, unzip it, and open a terminal in that folder.
2. **Make a Python environment and install the packages.**

   macOS / Linux:
   ```bash
   python3 -m venv .venv
   .venv/bin/pip install fastapi "uvicorn[standard]" dynamixel-sdk pyserial numpy websockets
   ```
   Windows (PowerShell):
   ```powershell
   py -m venv .venv
   .venv\Scripts\pip install fastapi "uvicorn[standard]" dynamixel-sdk pyserial numpy websockets
   ```
3. **Linux only:** let your user open the USB port, then log out and back in:
   ```bash
   sudo usermod -aG dialout $USER
   ```
4. **Practise without the arm.** This runs a simulated arm with the same controls:
   ```bash
   .venv/bin/python server.py --sim        # Windows: .venv\Scripts\python server.py --sim
   ```
   Open http://localhost:8000, try every button, then stop it with **Ctrl+C**.

## Power up and connect

1. **Stand the arm roughly straight up by hand.** The software refuses to turn the motors on if
   any joint is past its limit, so starting near vertical avoids that.
2. **Plug the 12 V supply into the OpenRB's VIN.** Every servo's red LED blinks once. The board
   will not start from USB alone.
3. **Plug the USB cable into the OpenRB and your laptop.**
4. **Find the board's port name:**
   - **Linux:** `/dev/ttyACM0` (check with `ls /dev/ttyACM*`)
   - **macOS:** run `ls /dev/cu.usbmodem*` and use the name it prints
   - **Windows:** Device Manager → Ports (COM & LPT) → *USB Serial Device (COM5)* or similar;
     use that COM number

   Nothing shows up? See [If something goes wrong](#if-something-goes-wrong).

## Start the control software

1. Open a terminal **in the `dynamixel-arm-teleop` folder** and start the server with your port
   from the step above:
   ```bash
   # Linux
   .venv/bin/python server.py
   # macOS (your name from ls /dev/cu.usbmodem*)
   .venv/bin/python server.py --port /dev/cu.usbmodem1101
   # Windows (your COM number)
   .venv\Scripts\python server.py --port COM5
   ```
   It pings all six servos and prints `Open http://localhost:8000`. Leave this terminal open;
   closing it stops the arm.
2. **Open http://localhost:8000 in a browser.** You see a 3D arm and a control panel. The solid
   arm is where the real arm is; the see-through copy is where it is being told to go.
3. If the server says a servo is missing, stop it with **Ctrl+C**, fix the connection (see
   [If something goes wrong](#if-something-goes-wrong)), and start it again.

## Drive the arm

1. **Set Speed to 20%** with the slider.
2. **Support the arm and click Enable torque.** The arm holds where it is; nothing moves. If it
   says *Torque refused, outside joint limits*, it names the joint: move that joint by hand toward
   straight up and try again.
3. **Click Zero.** The arm straightens to point straight up. This is the safe starting pose.
4. **Click Home.** The arm leans forward into its display pose: shoulder 50°, elbow 65°, wrist
   tilted so the gripper points level and forward.
5. **Open gripper / Close gripper** work the jaw. Close stops just before the jaws touch.
6. **Move one joint:** drag its slider. The number on the right is the real measured angle.
7. **Move the gripper tip:** drag the arrows on the yellow ball at the tool tip. The arm follows.
   W switches to move, E to rotate. A blue ball means the tip is reached but not the exact tilt
   (normal for this arm); red means out of reach.
8. **Stop** freezes the arm where it is. **E-STOP** (or space bar) cuts all torque and the arm
   falls, so hold it first unless it is an emergency.

Once everything looks right you can raise Speed to about 50%. Avoid sweeping the base more than
half a turn either way: the base cable limits it to ±150°.

| Button / control | What it does |
| --- | --- |
| Enable / Disable torque | Motors on (holding) / off (limp) |
| Zero | All joints to 0: arm straight up |
| Home | Display pose, gripper level and forward |
| Open / Close gripper | Gripper presets |
| Joint sliders | Move one joint |
| Yellow ball arrows | Drag the tool tip; the arm follows |
| Cartesian target + Move (IK) | Type an X/Y/Z position in mm and go there |
| Speed | Caps every joint's speed (100% = 60°/s); moves always speed up and slow down gently |
| Stop | Brake to a stop (takes a fraction of a second, no jolt) |
| E-STOP / space bar | Cut all torque (arm falls) |

## Optional: control from a phone

The GUI demo above is the one to show. To let someone drive from a phone on the same network:

1. Turn on a **phone hotspot** and connect your laptop to it (campus WiFi blocks devices from
   reaching each other).
2. Stop the server (**Ctrl+C**) and start it with `--lan` added, plus your `--port` as before:
   ```bash
   .venv/bin/python server.py --lan
   ```
3. It prints an address like `http://10.x.x.x:8000` and a **6-digit code**. Open the address on
   the phone and enter the code.

**Do not use** the trained reach policy (`isaac/run_policy.py`) or the Bluetooth button: neither
has been tested on the calibrated arm. (Bluetooth also needs a PIN, which is not in the repo.)

## Shut down

1. Click **Zero** so the arm stands straight up.
2. **Hold the arm** and click **Disable torque**. Lower it gently or leave it balanced upright.
3. Stop the server with **Ctrl+C** in its terminal.
4. Unplug the 12 V supply, then the USB cable.

## If something goes wrong

| Problem | What to do |
| --- | --- |
| Laptop does not see the board (no port) | Check 12 V is on VIN (board LED lit). Use the USB-A to micro-USB data cable, not USB-C-to-C. Try another USB port. |
| *Torque refused, outside joint limits* | The message names the joint. Move it by hand toward straight up and enable torque again. |
| Server says a servo is missing, or *There is no status packet* | A connector is loose. Unplug the 12 V, reseat the cable at that servo and the one before it in the chain, plug back in, restart the server. The J4 → J5 cable has come loose before. |
| No servo answers at all | Unplug everything. Plug in one servo at a time to find the cable or servo holding the bus down. Check spliced cables: two swapped outer wires silenced the whole bus once. |
| The arm jerks or a joint moves the wrong way | Press E-STOP while holding the arm, or unplug the 12 V. Do not keep driving it. |
| A small servo (J4, J5, gripper) stops answering after a wiring change | It may have got 12 V. Measure the buck converter output: it must be about 7.4 V. |
| Browser shows nothing at localhost:8000 | The server is not running or crashed: look at its terminal, then start it again. |

## Reference: joints

Angles are measured from the arm pointing straight up (0°). All servos run at 1 Mbps.

| Joint | Servo (ID) | Range | Home | What limits it |
| --- | --- | --- | --- | --- |
| J1 base yaw | XM430 (1) | −90° to 90° | 0° | Base cable (no hard stop) |
| J2 shoulder | XM430 (2) | −99° to 104° | 50° | Bracket hard stops (−104.5° / +109°) |
| J3 elbow | XM430 (3) | −103° to 103° | 65° | Elbow bracket hard stops (±108°) |
| J4 forearm roll | XL-320 (4) | −141° to 149° | 0° | Servo travel (300°) |
| J5 wrist | XL-320 (5) | −125° to 108° | 25° | Wrist bracket (−130° / +113°) |
| Gripper | XL-320 (6) | −22° to 28° | 0° | Jaws touch at −22°, fully open at +31° |

Power: one daisy chain. The XM430s (IDs 1–3) take 12 V from the OpenRB; a buck converter wired
in after ID 3 passes data and ground through and feeds the XL-320s (IDs 4–6) 7.4 V. In the GUI's
servo table the XL-320s should read about 7.2 V: if one reads 12 V, cut power immediately.
