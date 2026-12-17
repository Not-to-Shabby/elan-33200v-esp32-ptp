/*
 * ELAN 33200V-3600 (PS/2) Touchpad — ESP32 Diagnostic & Test Firmware
 *
 * What this sketch does on boot (Serial Monitor @ 115200 baud):
 *   1. Sends PS/2 Reset (0xFF) -> expects 0xFA (ACK), 0xAA (BAT OK), 0x00 (ID)
 *   2. Runs the Elantech "Magic Knock" (3x 0xE6 + 0xE9) to confirm Elantech protocol
 *   3. Queries Elantech Firmware Version (0x01) & Capabilities (0x02)
 *      -> Copy these 3-byte responses to configure exact v2/v3/v4 multi-touch mode
 *   4. Enables standard PS/2 reporting (0xF4) and streams live X/Y movement & buttons
 *
 * Send 'r' over Serial Monitor at any time to re-run initialization.
 */

#include <Arduino.h>

// ---------------- Pin Configuration ----------------
// Safe outer header pins on ESP32-C3 / ESP32-S3 SuperMini (non-strapping, non-USB).
static constexpr int PIN_PS2_CLK = 6;
static constexpr int PIN_PS2_DAT = 7;

static constexpr uint32_t PS2_TIMEOUT_US = 30000; // 30 ms per clock edge

// ---------------- Low-Level Open-Drain Helpers ----------------
static inline void releaseLine(int pin) {
  pinMode(pin, INPUT_PULLUP);
}

static inline void pullLow(int pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

static bool waitPinState(int pin, int targetState, uint32_t timeoutUs) {
  uint32_t start = micros();
  while (digitalRead(pin) != targetState) {
    if ((uint32_t)(micros() - start) > timeoutUs) {
      return false;
    }
  }
  return true;
}

// ---------------- PS/2 Host-to-Device Write ----------------
bool ps2Write(uint8_t data) {
  uint8_t parity = 1; // Odd parity

  // 1. Inhibit communication: hold CLK low >= 100 us
  releaseLine(PIN_PS2_DAT);
  pullLow(PIN_PS2_CLK);
  delayMicroseconds(120);

  // 2. Request-to-send: pull DAT low (Start bit = 0), then release CLK
  pullLow(PIN_PS2_DAT);
  delayMicroseconds(15);
  releaseLine(PIN_PS2_CLK);

  // 3. Clock out 8 data bits (LSB first) on device-driven CLK falling edges
  for (int i = 0; i < 8; i++) {
    if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) {
      releaseLine(PIN_PS2_DAT);
      return false;
    }
    if (data & 0x01) {
      releaseLine(PIN_PS2_DAT);
      parity ^= 1;
    } else {
      pullLow(PIN_PS2_DAT);
    }
    if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) {
      releaseLine(PIN_PS2_DAT);
      return false;
    }
    data >>= 1;
  }

  // 4. Send odd parity bit
  if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) {
    releaseLine(PIN_PS2_DAT);
    return false;
  }
  if (parity) {
    releaseLine(PIN_PS2_DAT);
  } else {
    pullLow(PIN_PS2_DAT);
  }
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) {
    releaseLine(PIN_PS2_DAT);
    return false;
  }

  // 5. Stop bit (release DAT = HIGH)
  if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) {
    releaseLine(PIN_PS2_DAT);
    return false;
  }
  releaseLine(PIN_PS2_DAT);
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) {
    return false;
  }

  // 6. Wait for device ACK (DAT pulled LOW, then CLK pulse, then both HIGH)
  if (!waitPinState(PIN_PS2_DAT, LOW, PS2_TIMEOUT_US)) {
    return false;
  }
  if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) {
    return false;
  }
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) {
    return false;
  }
  if (!waitPinState(PIN_PS2_DAT, HIGH, PS2_TIMEOUT_US)) {
    return false;
  }

  return true;
}

// ---------------- PS/2 Device-to-Host Read ----------------
bool ps2Read(uint8_t &outByte, uint32_t startTimeoutMs = 500) {
  releaseLine(PIN_PS2_CLK);
  releaseLine(PIN_PS2_DAT);

  // Wait for start bit (CLK falling edge)
  uint32_t startMs = millis();
  while (digitalRead(PIN_PS2_CLK) == HIGH) {
    if ((uint32_t)(millis() - startMs) > startTimeoutMs) {
      return false;
    }
  }

  int startBit = digitalRead(PIN_PS2_DAT);
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) return false;

  uint8_t value = 0;
  uint8_t ones = 0;
  for (int i = 0; i < 8; i++) {
    if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) return false;
    int bit = digitalRead(PIN_PS2_DAT);
    if (bit) {
      value |= (1u << i);
      ones++;
    }
    if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) return false;
  }

  // Parity bit (odd parity)
  if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) return false;
  int parityBit = digitalRead(PIN_PS2_DAT);
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) return false;

  // Stop bit (should be 1)
  if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) return false;
  int stopBit = digitalRead(PIN_PS2_DAT);
  if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) return false;

  bool parityOk = ((ones + parityBit) & 1) == 1;
  if (startBit != 0 || stopBit != 1 || !parityOk) {
    Serial.printf("[PS/2] Frame error (start=%d stop=%d parityOk=%d raw=0x%02X)\n",
                  startBit, stopBit, parityOk ? 1 : 0, value);
    return false;
  }

  outByte = value;
  return true;
}

// Send a command byte and verify 0xFA ACK
bool ps2Command(uint8_t cmd, uint32_t ackTimeoutMs = 200) {
  if (!ps2Write(cmd)) {
    Serial.printf("[PS/2] Write timeout on cmd 0x%02X\n", cmd);
    return false;
  }
  uint8_t ack = 0;
  if (!ps2Read(ack, ackTimeoutMs)) {
    Serial.printf("[PS/2] No ACK for cmd 0x%02X\n", cmd);
    return false;
  }
  if (ack != 0xFA) {
    Serial.printf("[PS/2] Expected 0xFA ACK for 0x%02X, got 0x%02X\n", cmd, ack);
    return false;
  }
  return true;
}

// ---------------- Elantech Protocol Helpers ----------------
// Linux elantech.c sliced command: 0xE6, then 4x (0xE8 + 2-bit arg), then 0xE9 -> 3 bytes
bool elantechQuery(uint8_t queryCmd, uint8_t resp[3]) {
  if (!ps2Command(0xE6)) return false; // Set Scaling 1:1
  for (int shift = 6; shift >= 0; shift -= 2) {
    uint8_t arg = (queryCmd >> shift) & 0x03;
    if (!ps2Command(0xE8)) return false; // Set Resolution
    if (!ps2Command(arg)) return false;
  }
  if (!ps2Command(0xE9)) return false; // Status Request
  for (int i = 0; i < 3; i++) {
    if (!ps2Read(resp[i], 300)) return false;
  }
  return true;
}

bool elantechMagicKnock(uint8_t resp[3]) {
  ps2Command(0xF5); // Disable reporting (ignore failure if already disabled)
  if (!ps2Command(0xE6)) return false;
  if (!ps2Command(0xE6)) return false;
  if (!ps2Command(0xE6)) return false;
  if (!ps2Command(0xE9)) return false;
  for (int i = 0; i < 3; i++) {
    if (!ps2Read(resp[i], 300)) return false;
  }
  return true;
}

// ---------------- Full Initialization & Diagnostic ----------------
bool initTouchpad() {
  Serial.println("\n==========================================");
  Serial.println("ELAN 33200V-3600 PS/2 Touchpad Diagnostic");
  Serial.println("==========================================");

  releaseLine(PIN_PS2_CLK);
  releaseLine(PIN_PS2_DAT);
  delay(100);

  Serial.printf("Idle line state: CLK=%d, DAT=%d (both should be 1)\n",
                digitalRead(PIN_PS2_CLK), digitalRead(PIN_PS2_DAT));

  // 1. PS/2 Reset (0xFF)
  Serial.println("\n[1/4] Sending PS/2 Reset (0xFF)...");
  if (!ps2Command(0xFF, 500)) {
    Serial.println("FAIL: No ACK to 0xFF. Check power (3.3V), GND, CLK/DAT swap, or pull-ups.");
    return false;
  }

  uint8_t bat = 0, devId = 0;
  if (!ps2Read(bat, 1500) || !ps2Read(devId, 500)) {
    Serial.println("FAIL: Did not receive BAT/ID bytes after reset.");
    return false;
  }
  Serial.printf("Reset OK -> BAT=0x%02X (expect 0xAA), ID=0x%02X (expect 0x00)\n", bat, devId);

  // 2. Elantech Magic Knock
  Serial.println("\n[2/4] Running Elantech Magic Knock (3x 0xE6 + 0xE9)...");
  uint8_t knock[3] = {0};
  if (elantechMagicKnock(knock)) {
    Serial.printf("Magic Knock reply: 0x%02X 0x%02X 0x%02X\n", knock[0], knock[1], knock[2]);
    if (knock[0] == 0x3C && knock[1] == 0x03) {
      Serial.println("-> Confirmed Elantech touchpad!");
    } else {
      Serial.println("-> Non-standard knock reply (may still be PS/2 compatible).");
    }
  } else {
    Serial.println("Magic Knock failed.");
  }

  // 3. Query Elantech Firmware Version (0x01) and Capabilities (0x02)
  Serial.println("\n[3/4] Querying Elantech FW Version (0x01) & Capabilities (0x02)...");
  uint8_t fw[3] = {0};
  if (elantechQuery(0x01, fw)) {
    uint8_t hwMajor = fw[0] & 0x0F;
    Serial.printf("FW Version bytes: 0x%02X 0x%02X 0x%02X  (likely HW v%u)\n",
                  fw[0], fw[1], fw[2], hwMajor);
  } else {
    Serial.println("FW Version query failed.");
  }

  uint8_t cap[3] = {0};
  if (elantechQuery(0x02, cap)) {
    Serial.printf("Capabilities bytes: 0x%02X 0x%02X 0x%02X\n", cap[0], cap[1], cap[2]);
  } else {
    Serial.println("Capabilities query failed.");
  }

  // 4. Enable standard PS/2 relative data reporting (0xF4)
  Serial.println("\n[4/4] Enabling PS/2 Data Reporting (0xF4)...");
  if (!ps2Command(0xF4, 300)) {
    Serial.println("FAIL: Could not enable reporting.");
    return false;
  }

  Serial.println("Ready! Touch the pad to see relative packets (send 'r' to re-init).\n");
  return true;
}

bool touchpadReady = false;

void setup() {
  Serial.begin(115200);
  delay(800);
  touchpadReady = initTouchpad();
}

void loop() {
  // Allow user to re-run diagnostic by sending 'r' in Serial Monitor
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      touchpadReady = initTouchpad();
    }
  }

  if (!touchpadReady) {
    delay(100);
    return;
  }

  // Read standard 3-byte PS/2 mouse packet
  uint8_t pkt[3];
  if (ps2Read(pkt[0], 50)) {
    if (ps2Read(pkt[1], 50) && ps2Read(pkt[2], 50)) {
      bool leftBtn  = pkt[0] & 0x01;
      bool rightBtn = pkt[0] & 0x02;
      bool midBtn   = pkt[0] & 0x04;
      int16_t dx = (pkt[0] & 0x10) ? (int16_t)(pkt[1] - 256) : (int16_t)pkt[1];
      int16_t dy = (pkt[0] & 0x20) ? (int16_t)(pkt[2] - 256) : (int16_t)pkt[2];

      Serial.printf("RAW[%02X %02X %02X]  L:%d R:%d M:%d  dX:%4d  dY:%4d\n",
                    pkt[0], pkt[1], pkt[2], leftBtn, rightBtn, midBtn, dx, dy);
    }
  }
}
