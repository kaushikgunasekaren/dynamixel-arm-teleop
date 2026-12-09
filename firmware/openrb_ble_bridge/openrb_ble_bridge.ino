/*
 * OpenRB-150 firmware: USB pass-through + text commands from the ESP32 (Bluetooth).
 *
 * Two ways to drive the arm, sharing one Dynamixel bus:
 *   1. USB  (laptop):  raw byte pass-through, exactly like ROBOTIS' usb_to_dynamixel
 *                      sketch, so server.py / dxl_setup.py keep working unchanged.
 *   2. Serial3 (ESP32): line-based text commands that arrive over Bluetooth on the
 *                      XIAO ESP32-S3 and are forwarded here over UART.
 *
 * Arbitration: the laptop wins. A Bluetooth command is refused ("ERR busy") while
 * USB traffic was seen in the last USB_QUIET_MS, because interleaving our packets
 * with the laptop's would corrupt both.
 *
 * Wiring (both boards are 3.3 V logic, no level shifter needed):
 *   XIAO D6 / GPIO43 (TX)  ->  OpenRB pin 13 (Serial3 RX)
 *   XIAO D7 / GPIO44 (RX)  <-  OpenRB pin 14 (Serial3 TX)
 *   XIAO GND               --  OpenRB GND
 *   (power the XIAO from its own USB-C, never from the OpenRB's 12 V)
 *
 * Commands (one per line, case-insensitive, angles in degrees, 0 = arm pointing straight up):
 *   J <id> <deg>          move one servo (ID 1-6)
 *   P <d1> ... <d6>       move all six servos at once
 *   G OPEN | G CLOSE      gripper presets
 *   HOME                  all servos to HOME_DEG (robot_config.HOME, close to the CAD pose)
 *   T 1 | T 0             torque on / off for all servos (T 0 lets the arm go limp!)
 *   S <deg_per_s>         motion speed for following moves (default 40)
 *   R                     read all positions -> "POS d1 d2 d3 d4 d5 d6"
 *   D                     diagnostics -> "DIAG t,v,e t,v,e ..." per servo: temperature (C),
 *                         voltage (0.1 V units), hardware-error byte; "?" if a servo didn't answer
 *   PING                  -> "PONG"
 *   Q <d1> ... <d6>       STREAMING move for teleoperation (the GUI sends ~15 per second):
 *                         only goal positions are written, and there is NO reply on success
 *                         (errors come back as "ERR Q ..." so they can't be mistaken for the
 *                         answer to another command). The servos' own speed limit is set to
 *                         STREAM_DEG_PER_S once, so they glide between the streamed points.
 * Every command answers "OK" or "ERR <reason>" so the phone sees the result.
 * Angles are clamped to each joint's limits.
 *
 * KEEP THE JOINTS[] TABLE IN SYNC WITH robot_config.py (zero_tick, direction, limits),
 * especially after calibration.
 *
 * Flash: arduino-cli compile --fqbn OpenRB-150:samd:OpenRB-150 firmware/openrb_ble_bridge
 *        arduino-cli upload  --fqbn OpenRB-150:samd:OpenRB-150 -p /dev/ttyACM0 firmware/openrb_ble_bridge
 */
#include <Dynamixel2Arduino.h>

#define DXL_BUS  Serial1          // internal Dynamixel port
#define USB      Serial           // laptop
#define ESP      Serial3          // header pins 13 (RX) / 14 (TX)

const uint32_t PROJECT_BAUD = 1000000;   // every servo on the arm runs at 1 Mbps
const uint32_t ESP_BAUD     = 115200;    // must match the ESP32 sketch
const uint32_t USB_QUIET_MS = 1000;      // laptop must be idle this long before BLE may drive

// ---------------------------------------------------------------------------
// Servo models: the X-series (XM430) and XL-320 have different control tables
// ---------------------------------------------------------------------------
struct Model {
  uint16_t torqueAddr;     // Torque Enable (1 byte)
  uint16_t goalAddr;       // Goal Position
  uint16_t presentAddr;    // Present Position
  uint8_t  posLen;         // size of the position registers in bytes
  uint16_t speedAddr;      // Profile Velocity (XM) / Moving Speed (XL-320)
  uint8_t  speedLen;
  float    ticksPerDeg;    // encoder resolution
  float    rpmPerUnit;     // speed register unit
};
const Model MODEL_XM430 = {64, 116, 132, 4, 112, 4, 4096.0f / 360.0f, 0.229f};
const Model MODEL_XL320 = {24,  30,  37, 2,  32, 2, 1024.0f / 300.0f, 0.111f};

struct Joint {
  const char  *name;
  uint8_t      id;
  const Model *model;
  int32_t      zeroTick;   // raw tick at 0 deg (arm vertical)
  int8_t       direction;  // +1 / -1
  float        minDeg, maxDeg;
};

// Mirrors robot_config.py: JOINTS + GRIPPER (ID order 1..6)
Joint JOINTS[] = {
  {"J1 base yaw",     1, &MODEL_XM430, 2048, +1,  -90,  90},   // cable limit
  {"J2 shoulder",     2, &MODEL_XM430, 2048, -1,  -99, 104},   // rebuilt 2026-12-09 (horn re-seated; servo Homing Offset -69)
  {"J3 elbow",        3, &MODEL_XM430, 2048, -1, -103, 103},   // rebuilt 2026-12-09 (Homing Offset +8, direction flipped)
  {"J4 forearm roll", 4, &MODEL_XL320,  511, +1, -144, 145},   // zero re-set 2026-12-09: servo travel
  {"J5 wrist pitch",  5, &MODEL_XL320,  429, +1, -116, 116},   // zero re-set 2026-12-09
  {"Gripper",         6, &MODEL_XL320,  213, +1,  -35,  14},   // zero re-set 2026-12-09: touch -35.8, open +17
};
// robot_config.HOME in degrees, measured from vertical (ID order 1..6): like the CAD pose,
// but the elbow bracket stops J3 at ~70 deg, so elbow 65 and the wrist makes up the rest
const float HOME_DEG[] = {0, 50, 65, 0, 25, 0};   // J5 +25: forearm mounted half a turn round (2026-12-07)
const int N_JOINTS = sizeof(JOINTS) / sizeof(JOINTS[0]);
const float GRIPPER_OPEN_DEG  = 12;    // robot_config.GRIPPER["open"]
const float GRIPPER_CLOSE_DEG = -34;   // robot_config.GRIPPER["closed"]

Dynamixel2Arduino dxl(DXL_BUS);

uint8_t  packetBuffer[1024];
uint32_t lastUsbActivity = 0;     // millis() of the last laptop byte
bool     usbEverActive   = false;
float    speedDegPerS    = 40;    // motion speed for BLE moves
// Streaming (Q) mode: the GUI / server sends a smoothed trajectory as points ~20 times a second.
// Sending each point as a plain goal makes the arm stutter at 20 Hz: every XM430 re-plans its
// accelerate/brake profile toward each point, reaches it early and stops until the next one.
// Instead each point is sent as a LEAD goal, pushed ahead along the direction of motion by
// STREAM_LEAD gaps, with the servo's speed set to the trajectory's own speed: the servo then
// glides at that speed and the next point arrives before it gets close to the goal, so it never
// brakes mid-move. When the points stop coming (end of a move) settleStream() sends the last
// real point as the goal, so the arm stops exactly there.
const float STREAM_DEG_PER_S = 90;        // speed cap while streaming
const float STREAM_MIN_DEG_PER_S = 1.5;   // slowest speed (0 would mean "no limit" to the servos)
const float STREAM_SPEED_MARGIN = 1.05;   // a hair faster than the trajectory, so lag never builds up
const float STREAM_LEAD = 1.5;            // lead goal = point + 1.5 gaps of motion
const float GAP_SMOOTHING = 0.2;          // weight of the newest gap in the running average
// Each joint's speed is averaged over the last few points too. At the start and end of a move
// the steps are tiny, and the points' rounding (0.01 deg; 0.1 deg from older senders) made the
// per-step speed jump between e.g. 2.4 and 4.8 deg/s every point: a visible shake.
const float SPEED_SMOOTHING = 0.7;        // weight of the newest step in a joint's speed average
const uint32_t STREAM_MIN_MS = 30, STREAM_MAX_MS = 150;   // plausible gaps between points
const int32_t XM_PROFILE_ACCEL = 30;      // gentle start/stop on the XM430s (x214.6 rev/min^2)
const int MAX_Q_FAILURES = 5;             // consecutive failed points before giving up the stream
bool     streaming       = false; // servos are set up for Q commands (speed + torque)
float    lastQDeg[6];             // previous streamed point (the real point, not the lead goal)
float    qVel[6];                 // each joint's averaged speed along the stream (deg/s, signed)
uint32_t lastQMs         = 0;     // when it arrived
float    gapMsAvg        = 50;    // running average of the gap between points (ms)
bool     settled         = true;  // the last real point has been sent as the goal
int      qFailures       = 0;     // consecutive points with a servo that did not answer
String   espLine;                 // command being received from the ESP32

// ---------------------------------------------------------------------------
// Low-level register helpers (raw reads/writes work for both servo models)
// ---------------------------------------------------------------------------
bool writeReg(uint8_t id, uint16_t addr, int32_t value, uint8_t len) {
  uint8_t b[4] = {(uint8_t)value, (uint8_t)(value >> 8),
                  (uint8_t)(value >> 16), (uint8_t)(value >> 24)};   // little-endian
  return dxl.write(id, addr, b, len, 20);
}

bool readReg(uint8_t id, uint16_t addr, uint8_t len, int32_t &out) {
  uint8_t b[4] = {0, 0, 0, 0};
  if (dxl.read(id, addr, len, b, sizeof(b), 20) != len) return false;
  out = b[0] | (b[1] << 8) | ((int32_t)b[2] << 16) | ((int32_t)b[3] << 24);
  if (len == 2) out &= 0xFFFF;
  return true;
}

Joint *findJoint(int id) {
  for (int i = 0; i < N_JOINTS; i++) if (JOINTS[i].id == id) return &JOINTS[i];
  return nullptr;
}

// The laptop may have left the bus at another baud (dxl_setup.py scans them all)
void useProjectBaud() {
  if (dxl.getPortBaud() != PROJECT_BAUD) dxl.begin(PROJECT_BAUD);
}

// ---------------------------------------------------------------------------
// Joint-level actions (degrees <-> ticks, limits, speed, torque)
// ---------------------------------------------------------------------------
bool setTorque(Joint &j, bool on) { return writeReg(j.id, j.model->torqueAddr, on ? 1 : 0, 1); }

// Convert deg/s into the servo's speed register so the move is smooth instead of a jump
bool applySpeed(Joint &j) {
  float rpm = speedDegPerS / 6.0f;                       // 1 rpm = 6 deg/s
  int32_t units = max((int32_t)1, (int32_t)(rpm / j.model->rpmPerUnit + 0.5f));
  return writeReg(j.id, j.model->speedAddr, units, j.model->speedLen);
}

// Set one servo's speed limit directly (deg/s), for streaming
bool setSpeedDeg(Joint &j, float degPerS) {
  int32_t units = max((int32_t)1, (int32_t)(degPerS / 6.0f / j.model->rpmPerUnit + 0.5f));
  return writeReg(j.id, j.model->speedAddr, units, j.model->speedLen);
}

// ---------------------------------------------------------------------------
// Gripper stall guard (same rule as server.py's, which only works over USB: over Bluetooth
// the server never sees the servo's load). Closing on an object, the XL-320 strains against
// it and trips its overload shutdown (torque off until a reboot). So every GRIP_CHECK_MS the
// board reads the gripper's load; if it has been above GRIP_STALL_LOAD for GRIP_STALL_MS
// while still short of its goal, the gripper is re-aimed at where it stopped plus a small
// squeeze and HELD there: further goals in the same direction (the stream keeps asking for
// "closed") are clamped to the hold; any goal the other way (open) releases it.
// ---------------------------------------------------------------------------
const uint8_t  GRIP_ID         = 6;
const int32_t  GRIP_STALL_LOAD = 563;      // XL-320 Present Load (0..1023 = 0..100 %): 55 %
const uint32_t GRIP_STALL_MS   = 250;
const uint32_t GRIP_CHECK_MS   = 40;
const float    GRIP_SQUEEZE    = 1.0f;     // deg past the contact point while holding (3 deg tripped the XL-320 overload after ~10-20 s)
bool     gripHold     = false;   // holding an object
float    gripHoldDeg  = 0;       // the goal being held
float    gripHoldDir  = 0;       // +1 / -1: the direction that was blocked
float    gripReqDeg   = NAN;     // the gripper goal last requested (before the guard)
uint32_t gripStallMs  = 0;       // how long it has been straining
uint32_t gripCheckAt  = 0;

// Applied to every gripper goal: clamp it to the hold while holding
float gripperGoal(float deg) {
  gripReqDeg = deg;
  if (!gripHold) return deg;
  if ((deg - gripHoldDeg) * gripHoldDir > 0) return gripHoldDeg;   // still asking to close: hold
  gripHold = false;                                                // opening: let go
  return deg;
}

bool writeGoalDeg(Joint &j, float deg);
Joint *findJoint(int id);

// Called from loop(): watch the gripper's load and hold it when it stalls on something
void gripCheck() {
  uint32_t now = millis();
  if (now < gripCheckAt || gripHold || isnan(gripReqDeg)) return;
  if (usbEverActive && now - lastUsbActivity < USB_QUIET_MS) return;   // the laptop owns the bus
  gripCheckAt = now + GRIP_CHECK_MS;
  Joint &g = *findJoint(GRIP_ID);
  int32_t load, tick;
  useProjectBaud();
  if (!readReg(GRIP_ID, 41, 2, load) || !readReg(GRIP_ID, g.model->presentAddr, 2, tick)) return;
  float pos = (tick - g.zeroTick) / g.model->ticksPerDeg * g.direction;
  float shortBy = gripReqDeg - pos;                                     // still to go
  if ((load & 0x3FF) > GRIP_STALL_LOAD && fabsf(shortBy) > 0.5f) gripStallMs += GRIP_CHECK_MS;
  else gripStallMs = 0;
  if (gripStallMs < GRIP_STALL_MS) return;
  gripStallMs = 0;
  float dir = shortBy > 0 ? 1.0f : -1.0f;
  float hold = pos + (fabsf(shortBy) > GRIP_SQUEEZE + 0.5f ? dir * GRIP_SQUEEZE : 0.0f);
  hold = constrain(hold, g.minDeg, g.maxDeg);
  float req = gripReqDeg;
  gripHold = false;
  writeGoalDeg(g, hold);           // (goes through gripperGoal, which records it as requested)
  gripReqDeg = req;                // keep the caller's request for the release check
  gripHold = true; gripHoldDeg = hold; gripHoldDir = dir;
  // (no message: Serial is the laptop's raw servo link, and Bluetooth replies are 1:1 with
  // commands; the GUI sees the gripper stop short of its target)
}

// Write one joint's goal position in degrees (already clamped to its limits)
bool writeGoalDeg(Joint &j, float deg) {
  if (j.id == GRIP_ID) deg = gripperGoal(deg);
  int32_t tick = j.zeroTick + (int32_t)lroundf(j.direction * deg * j.model->ticksPerDeg);
  if (j.model == &MODEL_XL320) tick = constrain(tick, 0, 1023);
  return writeReg(j.id, j.model->goalAddr, tick, j.model->posLen);
}

// End of a streamed move: no point for a while, so replace the lead goals with the last real
// point (at a modest speed) and the arm stops exactly where the trajectory ended.
void settleStream() {
  if (!streaming || settled) return;
  if (millis() - lastQMs < (uint32_t)(3 * gapMsAvg)) return;
  if (usbEverActive && millis() - lastUsbActivity < USB_QUIET_MS) return;
  useProjectBaud();
  bool ok = true;
  for (int i = 0; i < N_JOINTS; i++) {
    ok &= setSpeedDeg(JOINTS[i], 20);
    ok &= writeGoalDeg(JOINTS[i], lastQDeg[i]);
  }
  if (ok) settled = true;          // otherwise try again on the next loop
  else lastQMs = millis();         // ...but not immediately
}

// Move one joint to `deg` (clamped to its limits). Torque is switched on first;
// the XM430s ignore goal positions while torque is off.
bool moveJoint(Joint &j, float deg) {
  deg = constrain(deg, j.minDeg, j.maxDeg);
  if (j.id == GRIP_ID) deg = gripperGoal(deg);     // stall guard (see gripCheck)
  int32_t tick = j.zeroTick + (int32_t)lroundf(j.direction * deg * j.model->ticksPerDeg);
  if (j.model == &MODEL_XL320) tick = constrain(tick, 0, 1023);          // XL-320 range is 0..1023
  return applySpeed(j) && setTorque(j, true) &&
         writeReg(j.id, j.model->goalAddr, tick, j.model->posLen);
}

bool readJointDeg(Joint &j, float &deg) {
  int32_t tick;
  if (!readReg(j.id, j.model->presentAddr, j.model->posLen, tick)) return false;
  deg = (tick - j.zeroTick) / j.model->ticksPerDeg * j.direction;
  return true;
}

// ---------------------------------------------------------------------------
// Command parser
// ---------------------------------------------------------------------------
void reply(const String &s) { ESP.print(s); ESP.print('\n'); }

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;

  if (line == "PING") { reply("PONG"); return; }

  // Refuse to touch the bus while the laptop is using it
  bool isQ = line.startsWith("Q ");
  if (usbEverActive && millis() - lastUsbActivity < USB_QUIET_MS) {
    reply(isQ ? "ERR Q busy (laptop is driving)" : "ERR busy (laptop is driving)");
    streaming = false;            // the laptop may change speeds/torque: set up again later
    return;
  }
  useProjectBaud();

  // Split the line into words (max 8)
  String w[8];
  int n = 0, start = 0;
  while (n < 8 && start < (int)line.length()) {
    int sp = line.indexOf(' ', start);
    if (sp < 0) sp = line.length();
    if (sp > start) w[n++] = line.substring(start, sp);
    start = sp + 1;
  }
  const String &cmd = w[0];
  bool ok = true;

  // Every command except Q and R rewrites speed/torque, so streaming must set up again after it
  if (cmd != "Q" && cmd != "R" && cmd != "D") streaming = false;

  if (cmd == "Q") {
    if (n != 1 + N_JOINTS) { reply("ERR Q needs 6 angles"); return; }
    if (!streaming) {
      // one-time setup: stream speed + torque on for every servo
      float saved = speedDegPerS;
      speedDegPerS = STREAM_DEG_PER_S;
      bool setupOk = true;
      for (int i = 0; i < N_JOINTS; i++) {
        setupOk &= applySpeed(JOINTS[i]) && setTorque(JOINTS[i], true);
        if (JOINTS[i].model == &MODEL_XM430) setupOk &= writeReg(JOINTS[i].id, 108, XM_PROFILE_ACCEL, 4);
        // start from where the servo is, so the first point gets a sensible speed
        float d;
        lastQDeg[i] = readJointDeg(JOINTS[i], d) ? d : 0;
        qVel[i] = 0;
      }
      speedDegPerS = saved;
      if (!setupOk) { reply("ERR Q a servo did not respond"); return; }
      streaming = true;
      qFailures = 0;
      gapMsAvg = 50;
      lastQMs = millis() - 50;
    }
    // Gap between points, averaged so Bluetooth jitter (packets arriving bunched up or late)
    // does not make the speeds jump. A long pause (start of a new move) is not averaged in.
    uint32_t now = millis();
    uint32_t gapMs = now - lastQMs;
    lastQMs = now;
    if (gapMs <= STREAM_MAX_MS)
      gapMsAvg += GAP_SMOOTHING * (constrain(gapMs, STREAM_MIN_MS, STREAM_MAX_MS) - gapMsAvg);
    float gapS = gapMsAvg / 1000.0f;
    bool pointOk = true;
    for (int i = 0; i < N_JOINTS; i++) {
      Joint &j = JOINTS[i];
      float deg = constrain(w[1 + i].toFloat(), j.minDeg, j.maxDeg);
      // after a pause (new move) the speed starts from rest instead of from the old average
      if (gapMs > STREAM_MAX_MS) qVel[i] = 0;
      float rawVel = (deg - lastQDeg[i]) / gapS;    // this step's speed
      qVel[i] += SPEED_SMOOTHING * (rawVel - qVel[i]);
      // speed = the trajectory's own (averaged) speed; written before the goal, it applies to the move
      float v = fabsf(qVel[i]) * STREAM_SPEED_MARGIN;
      pointOk &= setSpeedDeg(j, constrain(v, STREAM_MIN_DEG_PER_S, STREAM_DEG_PER_S));
      // lead goal: keep going for STREAM_LEAD more gaps (within the joint limits), at the
      // SLOWER of this step's speed and the average. While the trajectory brakes, the average
      // lags behind (too fast); leading with it overshot the end point, and the settle then
      // pulled the joint back through its gear backlash: a clunk at every stop.
      float leadVel = (rawVel * qVel[i] <= 0) ? 0 : (fabsf(rawVel) < fabsf(qVel[i]) ? rawVel : qVel[i]);
      float lead = constrain(deg + STREAM_LEAD * leadVel * gapS, j.minDeg, j.maxDeg);
      pointOk &= writeGoalDeg(j, lead);
      lastQDeg[i] = deg;
    }
    settled = false;
    // One missed reply (the XL-320s drop the odd one) must not stop the stream: restarting
    // it re-reads every servo and causes a visible hitch. Give up only after several in a row.
    qFailures = pointOk ? 0 : qFailures + 1;
    if (qFailures >= MAX_Q_FAILURES) {
      reply("ERR Q a servo did not respond");
      streaming = false;
    }
    return;                       // silent on success
  } else if (cmd == "J" && n == 3) {
    Joint *j = findJoint(w[1].toInt());
    if (!j) { reply("ERR unknown id"); return; }
    ok = moveJoint(*j, w[2].toFloat());
  } else if (cmd == "P" && n == 1 + N_JOINTS) {
    for (int i = 0; i < N_JOINTS; i++) ok &= moveJoint(JOINTS[i], w[1 + i].toFloat());
  } else if (cmd == "HOME" && n == 1) {
    for (int i = 0; i < N_JOINTS; i++) ok &= moveJoint(JOINTS[i], HOME_DEG[i]);
  } else if (cmd == "G" && n == 2 && (w[1] == "OPEN" || w[1] == "CLOSE")) {
    ok = moveJoint(*findJoint(6), w[1] == "OPEN" ? GRIPPER_OPEN_DEG : GRIPPER_CLOSE_DEG);
  } else if (cmd == "T" && n == 2) {
    for (int i = 0; i < N_JOINTS; i++) ok &= setTorque(JOINTS[i], w[1].toInt() != 0);
  } else if (cmd == "S" && n == 2) {
    float s = w[1].toFloat();
    if (s < 1 || s > 180) { reply("ERR speed must be 1-180 deg/s"); return; }
    speedDegPerS = s;
  } else if (cmd == "D" && n == 1) {
    // Diagnostics for the server's servo table. Register addresses differ per model:
    //   XM430: temp 146 (1 B), voltage 144 (2 B), HW error 70 (1 B)
    //   XL-320: temp 46 (1 B), voltage 45 (1 B), HW error 50 (1 B)
    String out = "DIAG";
    for (int i = 0; i < N_JOINTS; i++) {
      Joint &j = JOINTS[i];
      bool xm = j.model == &MODEL_XM430;
      int32_t t, v, e;
      if (readReg(j.id, xm ? 146 : 46, 1, t) && readReg(j.id, xm ? 144 : 45, xm ? 2 : 1, v) &&
          readReg(j.id, xm ? 70 : 50, 1, e))
        out += " " + String(t) + "," + String(v) + "," + String(e);
      else
        out += " ?";
    }
    reply(out);
    return;
  } else if (cmd == "R" && n == 1) {
    String out = "POS";
    for (int i = 0; i < N_JOINTS; i++) {
      float d;
      out += readJointDeg(JOINTS[i], d) ? " " + String(d, 1) : String(" ?");
    }
    reply(out);
    return;
  } else {
    reply("ERR unknown command: " + line);
    return;
  }
  reply(ok ? "OK" : "ERR a servo did not respond");
}

// ---------------------------------------------------------------------------
// USB <-> Dynamixel pass-through (same behaviour as usb_to_dynamixel)
// ---------------------------------------------------------------------------
void passThrough() {
  int len = USB.available();
  if (len > 0) {
    // Follow the baud the laptop opened the port with (lets dxl_setup.py scan)
    if (USB.baud() != dxl.getPortBaud()) dxl.begin(USB.baud());
    for (int i = 0; i < len; i++) DXL_BUS.write(USB.read());
    lastUsbActivity = millis();
    usbEverActive = true;
    // The laptop has taken the bus: forget any Bluetooth stream in progress. Otherwise
    // settleStream() would replay the phone's last streamed pose the moment the laptop
    // goes quiet (e.g. server.py stopped) - and an XL-320 switches its torque ON when it
    // gets a goal position, so the wrist and gripper would lock and drive to that old pose.
    streaming = false;
  }
  len = DXL_BUS.available();
  if (len > 0) {
    len = min(len, (int)sizeof(packetBuffer));
    for (int i = 0; i < len; i++) packetBuffer[i] = DXL_BUS.read();
    // Only echo replies to the laptop when it is the one talking to the bus
    if (millis() - lastUsbActivity < USB_QUIET_MS) USB.write(packetBuffer, len);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  USB.begin(PROJECT_BAUD);
  ESP.begin(ESP_BAUD);
  dxl.begin(PROJECT_BAUD);
  dxl.setPortProtocolVersion(2.0);
}

void loop() {
  passThrough();
  settleStream();
  gripCheck();

  // Collect a line from the ESP32 and run it when the newline arrives
  while (ESP.available()) {
    char c = ESP.read();
    if (c == '\n' || c == '\r') {
      if (espLine.length()) {
        digitalWrite(LED_BUILTIN, HIGH);      // LED blinks on every Bluetooth command
        handleCommand(espLine);
        digitalWrite(LED_BUILTIN, LOW);
      }
      espLine = "";
    } else if (c < 0x20 || c > 0x7E) {
      // ignore non-text bytes: the UART line delivers a junk byte (0xC0) when the
      // Bluetooth link comes up, which would otherwise corrupt the first command
    } else if (espLine.length() < 120) {
      espLine += c;
    }
  }
}
