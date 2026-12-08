/*
 * XIAO ESP32-S3 firmware: Bluetooth (BLE) -> UART bridge to the OpenRB-150,
 * so the arm can be teleoperated over Bluetooth instead of Wi-Fi.
 *
 * The board shows up as a Bluetooth device named "DXL-Arm" offering the
 * Nordic UART Service (NUS), the de-facto standard "serial over BLE".
 * Anything that speaks NUS can drive the arm:
 *   - phone apps: "Serial Bluetooth Terminal" (Android), Bluefruit Connect (iOS),
 *     nRF Connect / nRF Toolbox (both)
 *   - a web page using Web Bluetooth (Chrome on Android / desktop)
 *
 * Bytes received over Bluetooth are forwarded to the OpenRB over UART; the
 * OpenRB's replies ("OK", "ERR ...", "POS ...") go back over Bluetooth.
 * Command list: see firmware/openrb_ble_bridge.
 *
 * Wiring (both boards are 3.3 V logic):
 *   XIAO D6 / GPIO43 (TX)  ->  OpenRB pin 13 (Serial3 RX)
 *   XIAO D7 / GPIO44 (RX)  <-  OpenRB pin 14 (Serial3 TX)
 *   XIAO GND               --  OpenRB GND
 *   Power the XIAO from its own USB-C, never from the OpenRB's 12 V.
 *
 * PIN: every Bluetooth connection starts LOCKED. Nothing is forwarded to the arm (and no
 * replies come back) until the client sends "PIN <code>" and gets "OK". Three wrong PINs
 * drop the connection and lock the bridge for 30 s, so the PIN can't be guessed quickly.
 * The PIN is set in ble_pin.h (copy ble_pin.h.example), which is kept out of git.
 * Note: the PIN only stops strangers from driving the arm; it travels unencrypted, so
 * someone sniffing the radio could read it.
 *
 * For testing without a phone, lines typed into the XIAO's USB serial monitor
 * (115200 baud) are forwarded to the OpenRB too (no PIN: that needs the USB cable).
 *
 * Uses the BLEStream class of the ESP32 Arduino core 4.x (library "BLE").
 * Flash: arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/esp32_ble_bridge
 *        arduino-cli upload  --fqbn esp32:esp32:XIAO_ESP32S3 -p /dev/ttyACM1 firmware/esp32_ble_bridge
 */
#include <Arduino.h>
#include <BLE.h>

#if __has_include("ble_pin.h")
#include "ble_pin.h"            // #define BLE_PIN "123456" - your own PIN, not in git
#else
#error "Copy ble_pin.h.example to ble_pin.h in this folder and set your own BLE_PIN"
#endif

#define DEVICE_NAME "DXL-Arm"

// UART link to the OpenRB (must match ESP_BAUD in the OpenRB sketch)
#define OPENRB_BAUD 115200
#define PIN_RX 44   // D7
#define PIN_TX 43   // D6
HardwareSerial &openrb = Serial1;

// Bluetooth serial port (Nordic UART Service)
BLEStream ble;

// Many apps send a command without a line ending, and long lines arrive split
// into several small packets. So we forward bytes as they come, and if the
// line has not been ended 80 ms after the last byte, we end it ourselves.
// (An extra newline is harmless: the OpenRB ignores empty lines.)
const uint32_t LINE_TIMEOUT_MS = 80;
bool lineOpen = false;
uint32_t lastByteMs = 0;

// PIN lock (see the top of this file)
const int MAX_PIN_TRIES = 3;
const uint32_t LOCKOUT_MS = 30000;
volatile bool unlocked = false;           // reset on every connect/disconnect
int badTries = 0;
uint32_t lockoutUntil = 0;
bool kickPending = false;                 // drop the connection from loop(), not a callback
volatile uint16_t connHandle = 0;
String authLine;                          // line being received while locked

void bleReply(const char *msg) {
  if (!ble.isConnected()) return;
  ble.write((const uint8_t *)msg, strlen(msg));
  ble.write((const uint8_t *)"\n", 1);
}

// Compare without stopping at the first wrong character (no timing hint)
bool pinMatches(const String &given) {
  const char *want = BLE_PIN;
  size_t n = strlen(want);
  uint8_t diff = given.length() != n;
  for (size_t i = 0; i < n; i++) diff |= (uint8_t)(i < given.length() ? given[i] : 0) ^ (uint8_t)want[i];
  return diff == 0;
}

// A whole line arrived while locked: it must be "PIN <code>"
void handleLockedLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (millis() < lockoutUntil) { bleReply("ERR locked out, try again later"); kickPending = true; return; }
  if (!line.startsWith("PIN ") && !line.startsWith("pin ")) { bleReply("ERR locked: send PIN <code> first"); return; }
  if (pinMatches(line.substring(4))) {
    unlocked = true;
    badTries = 0;
    Serial.println("[ble] PIN ok, unlocked");
    bleReply("OK");
  } else {
    badTries++;
    Serial.printf("[ble] wrong PIN (%d/%d)\n", badTries, MAX_PIN_TRIES);
    bleReply("ERR wrong PIN");
    if (badTries >= MAX_PIN_TRIES) {
      badTries = 0;
      lockoutUntil = millis() + LOCKOUT_MS;
      kickPending = true;
    }
  }
}

void setup() {
  Serial.begin(115200);                                   // USB serial monitor (debug)
  openrb.begin(OPENRB_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);

  ble.onConnect([](const BLEConnInfo &info) {
    connHandle = info.getHandle();
    unlocked = false;                                     // every connection starts locked
    Serial.println("[ble] connected (locked until PIN)");
  });
  ble.onDisconnect([](const BLEConnInfo &, uint8_t) {
    unlocked = false;
    Serial.println("[ble] disconnected");
    // Make sure the arm doesn't keep a half-received command
    openrb.write('\n');
  });

  BTStatus status = ble.begin(DEVICE_NAME);               // starts advertising too
  if (!status) {
    // Bluetooth failed to start: report it forever on USB so it's noticed
    while (true) {
      Serial.printf("BLE start FAILED: %s\n", status.toString());
      delay(2000);
    }
  }
  BLE.setPower(9);                                        // max radio power (+9 dBm) for range
  Serial.println("DXL-Arm Bluetooth bridge ready");
}

void loop() {
  // Too many wrong PINs: drop the connection (done here, outside the BLE callbacks)
  if (kickPending) {
    kickPending = false;
    delay(50);                                            // let the ERR reply go out first
    BLE.createServer().disconnect(connHandle);
    Serial.println("[ble] dropped the connection (PIN lockout)");
  }

  // Bluetooth while locked: collect one line and check it is the PIN; forward nothing
  while (!unlocked && ble.available()) {
    int c = ble.read();
    if (c < 0) break;
    lastByteMs = millis();
    if (c == '\n' || c == '\r') { handleLockedLine(authLine); authLine = ""; }
    else if (authLine.length() < 64) authLine += (char)c;
  }
  if (!unlocked && authLine.length() && millis() - lastByteMs > LINE_TIMEOUT_MS) {
    handleLockedLine(authLine);                           // apps that send no line ending
    authLine = "";
  }

  // Bluetooth -> OpenRB (only once the PIN was accepted)
  while (unlocked && ble.available()) {
    int c = ble.read();
    if (c < 0) break;
    openrb.write((uint8_t)c);
    Serial.write((uint8_t)c);                             // echo to the debug monitor
    lineOpen = (c != '\n' && c != '\r');
    lastByteMs = millis();
  }
  if (lineOpen && millis() - lastByteMs > LINE_TIMEOUT_MS) {
    openrb.write('\n');
    Serial.println();
    lineOpen = false;
  }

  // USB serial monitor -> OpenRB (testing without a phone)
  while (Serial.available()) openrb.write(Serial.read());

  // OpenRB -> Bluetooth (and the debug monitor)
  uint8_t buf[128];
  size_t n = 0;
  while (openrb.available() && n < sizeof(buf)) buf[n++] = openrb.read();
  if (n) {
    Serial.write(buf, n);
    if (ble.isConnected() && unlocked) ble.write(buf, n); // split into BLE packets by the library
  }

  delay(2);
}
