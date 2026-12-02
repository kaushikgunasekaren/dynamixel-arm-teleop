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
 * For testing without a phone, lines typed into the XIAO's USB serial monitor
 * (115200 baud) are forwarded to the OpenRB too.
 *
 * Uses the BLEStream class of the ESP32 Arduino core 4.x (library "BLE").
 * Flash: arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3 firmware/esp32_ble_bridge
 *        arduino-cli upload  --fqbn esp32:esp32:XIAO_ESP32S3 -p /dev/ttyACM1 firmware/esp32_ble_bridge
 */
#include <Arduino.h>
#include <BLE.h>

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

void setup() {
  Serial.begin(115200);                                   // USB serial monitor (debug)
  openrb.begin(OPENRB_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);

  ble.onConnect([](const BLEConnInfo &) { Serial.println("[ble] connected"); });
  ble.onDisconnect([](const BLEConnInfo &, uint8_t) {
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
  // Bluetooth -> OpenRB
  while (ble.available()) {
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
    if (ble.isConnected()) ble.write(buf, n);             // split into BLE packets by the library
  }

  delay(2);
}
