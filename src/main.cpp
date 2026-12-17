/*
 * ELAN 33200V-3600 (Elantech v4 PS/2) -> ESP32-S3 Windows Precision Touchpad (PTP)
 *
 * Architecture:
 *   - Interrupt-driven PS/2 RX (IRAM_ATTR falling-edge ISR on CLK -> 128-byte ring buffer)
 *     so zero clock edges are ever missed while TinyUSB sends HID reports or Serial logs.
 *   - Ported Linux drivers/input/mouse/elantech.c (v4) protocol:
 *       * Magic Knock (3x 0xE6 + 0xE9), FW/ID/Capabilities/Resolution queries (0x00..0x04)
 *       * Exact v4 register write (reg 0x07 = 0x01)
 *       * Exact elantech_packet_check_v4() sync ((pkt[0]&0x0C)==0x04 && (pkt[3]&0x1C)==0x10)
 *       * 5-finger Status / Head / Motion decoding (ETP_WEIGHT_VALUE = 5)
 *       * Palm & trace-width rejection -> Windows PTP Confidence bit
 *       * ClickPad physical button -> Windows PTP Button 1
 *   - Native Windows Precision Touchpad (USB HID 0x0D / 0x05) + Fallback Mouse (Report ID 5)
 *
 * Serial Monitor (115200 baud):
 *   'r' = re-initialize touchpad
 *   'd' = toggle live finger/packet debug logs
 *   't' = send synthetic 1-finger PTP test swipe
 */

#include <Arduino.h>
#include "USB.h"
#include "USBHID.h"

// ---------------- Pin Configuration (ESP32-S3 SuperMini) ----------------
static constexpr int PIN_PS2_CLK = 6;
static constexpr int PIN_PS2_DAT = 7;
static constexpr uint32_t PS2_TIMEOUT_US = 30000;

// ---------------- Windows Precision Touchpad (PTP) HID Constants ----------------
static constexpr uint8_t REPORT_ID_TOUCHPAD   = 1;
static constexpr uint8_t REPORT_ID_MAX_COUNT  = 2;
static constexpr uint8_t REPORT_ID_INPUT_MODE = 3;
static constexpr uint8_t REPORT_ID_SELECTIVE  = 4;
static constexpr uint8_t REPORT_ID_MOUSE      = 5;

static constexpr uint16_t PTP_MAX_X  = 1216;
static constexpr uint16_t PTP_MAX_Y  = 832;
static constexpr uint16_t PTP_PHYS_X = 982;  // 98.2 mm (from 3249 / 33.1 dots/mm)
static constexpr uint16_t PTP_PHYS_Y = 672;  // 67.2 mm (from 2223 / 33.1 dots/mm)

static constexpr uint8_t ELAN_PALM_TRACES_THRESHOLD = 12;

#define HID_U16(v) (uint8_t)((v) & 0xFF), (uint8_t)(((v) >> 8) & 0xFF)

#define PTP_FINGER_COLLECTION \
  0x05, 0x0D,                   /* Usage Page (Digitizers) */ \
  0x09, 0x22,                   /* Usage (Finger) */ \
  0xA1, 0x02,                   /* Collection (Logical) */ \
    0x09, 0x47,                 /*   Usage (Confidence) */ \
    0x09, 0x42,                 /*   Usage (Tip Switch) */ \
    0x15, 0x00,                 /*   Logical Minimum (0) */ \
    0x25, 0x01,                 /*   Logical Maximum (1) */ \
    0x75, 0x01,                 /*   Report Size (1) */ \
    0x95, 0x02,                 /*   Report Count (2) */ \
    0x81, 0x02,                 /*   Input (Data, Var, Abs) */ \
    0x09, 0x51,                 /*   Usage (Contact Identifier) */ \
    0x75, 0x06,                 /*   Report Size (6) */ \
    0x95, 0x01,                 /*   Report Count (1) */ \
    0x25, 0x3F,                 /*   Logical Maximum (63) */ \
    0x81, 0x02,                 /*   Input (Data, Var, Abs) */ \
    0x05, 0x01,                 /*   Usage Page (Generic Desktop) */ \
    0x09, 0x30,                 /*   Usage (X) */ \
    0x75, 0x10,                 /*   Report Size (16) */ \
    0x95, 0x01,                 /*   Report Count (1) */ \
    0x55, 0x0E,                 /*   Unit Exponent (-2 -> 0.1 mm) */ \
    0x65, 0x11,                 /*   Unit (SI Linear: cm) */ \
    0x35, 0x00,                 /*   Physical Minimum (0) */ \
    0x46, HID_U16(PTP_PHYS_X),  /*   Physical Maximum */ \
    0x15, 0x00,                 /*   Logical Minimum (0) */ \
    0x26, HID_U16(PTP_MAX_X),   /*   Logical Maximum */ \
    0x81, 0x02,                 /*   Input (Data, Var, Abs) */ \
    0x09, 0x31,                 /*   Usage (Y) */ \
    0x46, HID_U16(PTP_PHYS_Y),  /*   Physical Maximum */ \
    0x26, HID_U16(PTP_MAX_Y),   /*   Logical Maximum */ \
    0x81, 0x02,                 /*   Input (Data, Var, Abs) */ \
    0x55, 0x00,                 /*   Unit Exponent (0) */ \
    0x65, 0x00,                 /*   Unit (None) */ \
    0x35, 0x00,                 /*   Physical Minimum (0) */ \
    0x45, 0x00,                 /*   Physical Maximum (0) */ \
  0xC0                          /* End Collection */

static const uint8_t ptp_hid_report_descriptor[] = {
  // -------- Collection 1: Windows Precision Touchpad --------
  0x05, 0x0D,
  0x09, 0x05,
  0xA1, 0x01,
    0x85, REPORT_ID_TOUCHPAD,

    PTP_FINGER_COLLECTION,
    PTP_FINGER_COLLECTION,
    PTP_FINGER_COLLECTION,
    PTP_FINGER_COLLECTION,
    PTP_FINGER_COLLECTION,

    // Scan Time (2 bytes, 100 us units)
    0x05, 0x0D,
    0x55, 0x0C,
    0x66, 0x01, 0x10,
    0x47, 0xFF, 0xFF, 0x00, 0x00,
    0x27, 0xFF, 0xFF, 0x00, 0x00,
    0x75, 0x10,
    0x95, 0x01,
    0x09, 0x56,
    0x81, 0x02,
    0x55, 0x00,
    0x65, 0x00,
    0x35, 0x00,
    0x45, 0x00,

    // Contact Count (1 byte)
    0x09, 0x54,
    0x25, 0x7F,
    0x75, 0x08,
    0x95, 0x01,
    0x81, 0x02,

    // ClickPad Button 1 (1 bit) + 7 bits padding (1 byte)
    0x05, 0x09,
    0x09, 0x01,
    0x15, 0x00,
    0x25, 0x01,
    0x75, 0x01,
    0x95, 0x01,
    0x81, 0x02,
    0x75, 0x07,
    0x95, 0x01,
    0x81, 0x03,

    // Feature Report: Contact Count Max (5) & Button Type (0 = ClickPad)
    0x85, REPORT_ID_MAX_COUNT,
    0x05, 0x0D,
    0x09, 0x55,
    0x09, 0x59,
    0x15, 0x00,
    0x25, 0x0F,
    0x75, 0x04,
    0x95, 0x02,
    0xB1, 0x02,
  0xC0,

  // -------- Collection 2: PTP Configuration --------
  0x05, 0x0D,
  0x09, 0x0E,
  0xA1, 0x01,
    0x85, REPORT_ID_INPUT_MODE,
    0x09, 0x22,
    0xA1, 0x02,
      0x09, 0x52,
      0x15, 0x00,
      0x25, 0x0A,
      0x75, 0x08,
      0x95, 0x01,
      0xB1, 0x02,
    0xC0,

    0x85, REPORT_ID_SELECTIVE,
    0x09, 0x22,
    0xA1, 0x02,
      0x09, 0x57,
      0x09, 0x58,
      0x15, 0x00,
      0x25, 0x01,
      0x75, 0x01,
      0x95, 0x02,
      0xB1, 0x02,
      0x75, 0x06,
      0x95, 0x01,
      0xB1, 0x03,
    0xC0,
  0xC0,

  // -------- Collection 3: Fallback Standard Mouse --------
  0x05, 0x01,
  0x09, 0x02,
  0xA1, 0x01,
    0x85, REPORT_ID_MOUSE,
    0x09, 0x01,
    0xA1, 0x00,
      0x05, 0x09,
      0x19, 0x01,
      0x29, 0x03,
      0x15, 0x00,
      0x25, 0x01,
      0x75, 0x01,
      0x95, 0x03,
      0x81, 0x02,
      0x75, 0x05,
      0x95, 0x01,
      0x81, 0x03,
      0x05, 0x01,
      0x09, 0x30,
      0x09, 0x31,
      0x09, 0x38,
      0x15, 0x81,
      0x25, 0x7F,
      0x75, 0x08,
      0x95, 0x03,
      0x81, 0x06,
    0xC0,
  0xC0
};

typedef struct __attribute__((packed)) {
  uint8_t  flagsId;
  uint16_t x;
  uint16_t y;
} PtpContactReport;

typedef struct __attribute__((packed)) {
  PtpContactReport contacts[5];
  uint16_t scanTime;
  uint8_t  contactCount;
  uint8_t  buttons;
} PtpTouchpadReport;

typedef struct __attribute__((packed)) {
  uint8_t buttons;
  int8_t  x;
  int8_t  y;
  int8_t  wheel;
} FallbackMouseReport;

class PrecisionTouchpadHID : public USBHIDDevice {
public:
  USBHID HID;
  volatile uint8_t inputMode       = 0x03;
  volatile bool    surfaceEnabled  = true;
  volatile bool    buttonEnabled   = true;
  volatile bool    modeChangedFlag = false;

  PrecisionTouchpadHID() {
    static bool initialized = false;
    if (!initialized) {
      initialized = true;
      HID.addDevice(this, sizeof(ptp_hid_report_descriptor));
    }
  }

  void begin() { HID.begin(); }

  uint16_t _onGetDescriptor(uint8_t *buffer) override {
    memcpy(buffer, ptp_hid_report_descriptor, sizeof(ptp_hid_report_descriptor));
    return sizeof(ptp_hid_report_descriptor);
  }

  uint16_t _onGetFeature(uint8_t report_id, uint8_t *buffer, uint16_t len) override {
    if (report_id == REPORT_ID_MAX_COUNT && len >= 1) {
      buffer[0] = 0x05; // 5 contacts max, ClickPad (button type 0)
      return 1;
    }
    if (report_id == REPORT_ID_INPUT_MODE && len >= 1) {
      buffer[0] = inputMode;
      return 1;
    }
    if (report_id == REPORT_ID_SELECTIVE && len >= 1) {
      buffer[0] = (surfaceEnabled ? 0x01 : 0x00) | (buttonEnabled ? 0x02 : 0x00);
      return 1;
    }
    return 0;
  }

  void _onSetFeature(uint8_t report_id, const uint8_t *buffer, uint16_t len) override {
    if (report_id == REPORT_ID_INPUT_MODE && len >= 1) {
      inputMode = buffer[0];
      modeChangedFlag = true;
    } else if (report_id == REPORT_ID_SELECTIVE && len >= 1) {
      surfaceEnabled = (buffer[0] & 0x01) != 0;
      buttonEnabled  = (buffer[0] & 0x02) != 0;
      modeChangedFlag = true;
    }
  }

  bool sendTouchpad(const PtpTouchpadReport &rpt) {
    if (!HID.ready()) return false;
    return HID.SendReport(REPORT_ID_TOUCHPAD, &rpt, sizeof(rpt), 5);
  }

  bool sendMouse(const FallbackMouseReport &rpt) {
    if (!HID.ready()) return false;
    return HID.SendReport(REPORT_ID_MOUSE, &rpt, sizeof(rpt), 5);
  }
};

static PrecisionTouchpadHID PtpHid;
static bool debugLogs = false;

// ---------------- Interrupt-Driven PS/2 Receiver (Zero Dropped Bits) ----------------
static constexpr uint8_t RX_BUF_MASK = 127; // 128-byte ring buffer
static volatile uint8_t  rxBuf[128];
static volatile uint8_t  rxHead = 0;
static volatile uint8_t  rxTail = 0;
static volatile uint32_t rxErrCount = 0;

static volatile uint8_t  isrBitIdx  = 0;
static volatile uint16_t isrFrame   = 0;
static volatile uint32_t isrLastUs  = 0;

void IRAM_ATTR ps2ClkISR() {
  uint32_t now = micros();
  // Inter-bit gap > 250 us means a new 11-bit PS/2 frame has started
  if ((uint32_t)(now - isrLastUs) > 250) {
    isrBitIdx = 0;
    isrFrame  = 0;
  }
  isrLastUs = now;

  uint16_t bit = (uint16_t)(digitalRead(PIN_PS2_DAT) ? 1 : 0);
  isrFrame |= (bit << isrBitIdx);
  isrBitIdx++;

  if (isrBitIdx == 11) {
    uint8_t startBit = isrFrame & 1u;
    uint8_t dataByte = (isrFrame >> 1) & 0xFFu;
    uint8_t parity   = (isrFrame >> 9) & 1u;
    uint8_t stopBit  = (isrFrame >> 10) & 1u;

    // Odd parity check
    uint8_t p = dataByte;
    p ^= p >> 4;
    p ^= p >> 2;
    p ^= p >> 1;
    bool parityOk = (((p & 1u) + parity) & 1u) == 1u;

    if (startBit == 0 && stopBit == 1 && parityOk) {
      uint8_t next = (rxHead + 1) & RX_BUF_MASK;
      if (next != rxTail) {
        rxBuf[rxHead] = dataByte;
        rxHead = next;
      }
    } else {
      rxErrCount++;
    }
    isrBitIdx = 0;
    isrFrame  = 0;
  }
}

static inline void releaseLine(int pin) {
  pinMode(pin, INPUT_PULLUP);
}

static inline void pullLow(int pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

static void ps2EnableRxInterrupt() {
  releaseLine(PIN_PS2_CLK);
  releaseLine(PIN_PS2_DAT);
  isrBitIdx = 0;
  isrFrame  = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_PS2_CLK), ps2ClkISR, FALLING);
}

static void ps2DisableRxInterrupt() {
  detachInterrupt(digitalPinToInterrupt(PIN_PS2_CLK));
}

static void ps2FlushRx() {
  rxTail = rxHead;
  isrBitIdx = 0;
  isrFrame  = 0;
}

static bool ps2ReadByte(uint8_t &outByte, uint32_t timeoutMs) {
  uint32_t start = millis();
  while (rxTail == rxHead) {
    if ((uint32_t)(millis() - start) >= timeoutMs) return false;
    delayMicroseconds(50);
  }
  outByte = rxBuf[rxTail];
  rxTail = (rxTail + 1) & RX_BUF_MASK;
  return true;
}

static bool waitPinState(int pin, int targetState, uint32_t timeoutUs) {
  uint32_t start = micros();
  while (digitalRead(pin) != targetState) {
    if ((uint32_t)(micros() - start) > timeoutUs) return false;
  }
  return true;
}

bool ps2Write(uint8_t data) {
  ps2DisableRxInterrupt();
  uint8_t parity = 1;

  releaseLine(PIN_PS2_DAT);
  pullLow(PIN_PS2_CLK);
  delayMicroseconds(120);

  pullLow(PIN_PS2_DAT);
  delayMicroseconds(15);
  releaseLine(PIN_PS2_CLK);

  bool ok = true;
  for (int i = 0; i < 8; i++) {
    if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) { ok = false; break; }
    if (data & 0x01) { releaseLine(PIN_PS2_DAT); parity ^= 1; }
    else             { pullLow(PIN_PS2_DAT); }
    if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) { ok = false; break; }
    data >>= 1;
  }

  if (ok) {
    if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) ok = false;
    else {
      if (parity) releaseLine(PIN_PS2_DAT); else pullLow(PIN_PS2_DAT);
      if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) ok = false;
    }
  }

  if (ok) {
    if (!waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US)) ok = false;
    else {
      releaseLine(PIN_PS2_DAT);
      if (!waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US)) ok = false;
    }
  }

  if (ok) {
    if (!waitPinState(PIN_PS2_DAT, LOW, PS2_TIMEOUT_US) ||
        !waitPinState(PIN_PS2_CLK, LOW, PS2_TIMEOUT_US) ||
        !waitPinState(PIN_PS2_CLK, HIGH, PS2_TIMEOUT_US) ||
        !waitPinState(PIN_PS2_DAT, HIGH, PS2_TIMEOUT_US)) {
      ok = false;
    }
  }

  releaseLine(PIN_PS2_DAT);
  ps2EnableRxInterrupt();
  return ok;
}

bool ps2Command(uint8_t cmd, uint32_t ackTimeoutMs = 200) {
  ps2FlushRx();
  if (!ps2Write(cmd)) return false;
  uint8_t ack = 0;
  if (!ps2ReadByte(ack, ackTimeoutMs)) return false;
  return (ack == 0xFA);
}

// ---------------- Linux elantech.c v4 Protocol ----------------
static constexpr uint8_t ETP_FW_ID_QUERY        = 0x00;
static constexpr uint8_t ETP_FW_VERSION_QUERY   = 0x01;
static constexpr uint8_t ETP_CAPABILITIES_QUERY = 0x02;
static constexpr uint8_t ETP_RESOLUTION_QUERY   = 0x04;

static constexpr uint8_t ETP_PS2_CUSTOM_COMMAND = 0xF8;
static constexpr uint8_t ETP_REGISTER_READWRITE = 0x00;
static constexpr uint8_t PSMOUSE_CMD_SETSCALE11 = 0xE6;

bool elantechQuery(uint8_t queryCmd, uint8_t resp[3]) {
  if (!ps2Command(0xE6)) return false;
  for (int shift = 6; shift >= 0; shift -= 2) {
    if (!ps2Command(0xE8)) return false;
    if (!ps2Command((queryCmd >> shift) & 0x03)) return false;
  }
  if (!ps2Command(0xE9)) return false;
  for (int i = 0; i < 3; i++) {
    if (!ps2ReadByte(resp[i], 300)) return false;
  }
  return true;
}

bool elantechMagicKnock(uint8_t resp[3]) {
  ps2Command(0xF5);
  if (!ps2Command(0xE6) || !ps2Command(0xE6) || !ps2Command(0xE6)) return false;
  if (!ps2Command(0xE9)) return false;
  for (int i = 0; i < 3; i++) {
    if (!ps2ReadByte(resp[i], 300)) return false;
  }
  return true;
}

bool elantechWriteRegV4(uint8_t reg, uint8_t val) {
  return ps2Command(ETP_PS2_CUSTOM_COMMAND) &&
         ps2Command(ETP_REGISTER_READWRITE) &&
         ps2Command(ETP_PS2_CUSTOM_COMMAND) &&
         ps2Command(reg) &&
         ps2Command(ETP_PS2_CUSTOM_COMMAND) &&
         ps2Command(ETP_REGISTER_READWRITE) &&
         ps2Command(ETP_PS2_CUSTOM_COMMAND) &&
         ps2Command(val) &&
         ps2Command(PSMOUSE_CMD_SETSCALE11);
}

// ---------------- Multi-Touch State ----------------
struct FingerState {
  bool    active     = false;
  bool    hasPos     = false; // True once HEAD has supplied valid coordinates
  bool    wasActive  = false; // True until 1 lift-off frame is sent
  bool    confident  = true;
  int32_t x          = 0;
  int32_t y          = 0;
  uint8_t traces     = 0;
  uint8_t pressure   = 0;
};

static FingerState slots[5];
static uint16_t    elanMaxX      = 3249;
static uint16_t    elanMaxY      = 2223;
static bool        clickPadBtn   = false;
static bool        palmActive    = false;
static bool        touchpadReady = false;

static uint16_t scaleX(int32_t rawX) {
  int32_t clamped = constrain(rawX, 0, (int32_t)elanMaxX);
  return (uint16_t)((clamped * (int32_t)PTP_MAX_X) / (int32_t)elanMaxX);
}

static uint16_t scaleY(int32_t rawY) {
  int32_t clamped = constrain(rawY, 0, (int32_t)elanMaxY);
  return (uint16_t)(((int32_t)(elanMaxY - clamped) * (int32_t)PTP_MAX_Y) / (int32_t)elanMaxY);
}

// Exact Linux elantech_packet_check_v4() for non-CRC v4 firmware (ic_version=6, 0x361F03)
static int checkPacketV4(const uint8_t pkt[6]) {
  if ((pkt[0] & 0x0C) != 0x04) return -1;
  if ((pkt[3] & 0x1C) != 0x10) return -1;
  uint8_t ptype = pkt[3] & 0x03;
  if (ptype > 0x02) return -1;
  return (int)ptype;
}

static void emitPtpReport() {
  PtpTouchpadReport rpt = {};
  uint8_t reportCount = 0;

  if (PtpHid.surfaceEnabled) {
    for (int i = 0; i < 5; i++) {
      if ((slots[i].active && slots[i].hasPos) || (!slots[i].active && slots[i].wasActive)) {
        bool tip  = slots[i].active && !palmActive;
        bool conf = slots[i].confident && !palmActive;

        rpt.contacts[reportCount].flagsId =
            (conf ? 0x01 : 0x00) |
            (tip  ? 0x02 : 0x00) |
            ((uint8_t)(i & 0x3F) << 2);
        rpt.contacts[reportCount].x = scaleX(slots[i].x);
        rpt.contacts[reportCount].y = scaleY(slots[i].y);
        reportCount++;

        if (!slots[i].active) {
          slots[i].wasActive = false;
          slots[i].hasPos    = false;
        }
      }
    }
  }

  rpt.scanTime     = (uint16_t)((micros() / 100u) & 0xFFFFu);
  rpt.contactCount = reportCount;
  rpt.buttons      = (PtpHid.buttonEnabled && clickPadBtn) ? 0x01 : 0x00;

  PtpHid.sendTouchpad(rpt);
}

static void processV4Packet(const uint8_t pkt[6], int ptype) {
  bool prevBtn = clickPadBtn;
  clickPadBtn = (pkt[0] & 0x01) != 0;

  if (ptype == 0x00) {
    // PACKET_V4_STATUS
    uint8_t mask = pkt[1] & 0x1F;
    palmActive   = (pkt[4] & 0x80) != 0;

    bool anyLifted = false;
    for (int i = 0; i < 5; i++) {
      bool now = (mask & (1u << i)) != 0;
      if (now && !slots[i].active) {
        slots[i].active    = true;
        slots[i].hasPos    = false; // Wait for HEAD before emitting coordinates
        slots[i].wasActive = true;
        slots[i].confident = !palmActive;
      } else if (!now && slots[i].active) {
        slots[i].active    = false;
        slots[i].wasActive = slots[i].hasPos; // Only emit lift-off if we previously reported it
        anyLifted = true;
      }
    }

    if (debugLogs) {
      Serial.printf("[STATUS] mask=0x%02X palm=%d btn=%d err=%lu\n",
                    mask, palmActive, clickPadBtn, (unsigned long)rxErrCount);
    }

    // Emit immediately on lift-off, palm change, or button change
    if (anyLifted || palmActive || (clickPadBtn != prevBtn)) {
      emitPtpReport();
    }

  } else if (ptype == 0x01) {
    // PACKET_V4_HEAD
    int id = ((pkt[3] & 0xE0) >> 5) - 1;
    if (id < 0 || id >= 5) return;

    int32_t x = ((int32_t)(pkt[1] & 0x0F) << 8) | pkt[2];
    int32_t y = ((int32_t)(pkt[4] & 0x0F) << 8) | pkt[5];
    uint8_t traces   = (pkt[0] & 0xF0) >> 4;
    uint8_t pressure = (pkt[1] & 0xF0) | ((pkt[4] & 0xF0) >> 4);

    if (PtpHid.inputMode == 0x00 && id == 0 && slots[0].hasPos) {
      FallbackMouseReport m = {};
      m.buttons = clickPadBtn ? 0x01 : 0x00;
      m.x = (int8_t)constrain((x - slots[0].x) / 3, -127, 127);
      m.y = (int8_t)constrain(-(y - slots[0].y) / 3, -127, 127);
      PtpHid.sendMouse(m);
    }

    slots[id].active    = true;
    slots[id].hasPos    = true;
    slots[id].wasActive = true;
    slots[id].x         = x;
    slots[id].y         = y;
    slots[id].traces    = traces;
    slots[id].pressure  = pressure;
    slots[id].confident = (!palmActive) && (traces < ELAN_PALM_TRACES_THRESHOLD);

    if (debugLogs) {
      Serial.printf("[HEAD] id=%d x=%ld y=%ld traces=%u p=%u conf=%d btn=%d\n",
                    id, (long)x, (long)y, traces, pressure, slots[id].confident, clickPadBtn);
    }

    if (PtpHid.inputMode != 0x00) {
      emitPtpReport();
    }

  } else if (ptype == 0x02) {
    // PACKET_V4_MOTION
    int32_t weight = (pkt[0] & 0x10) ? 5 : 1;
    int id1 = ((pkt[0] & 0xE0) >> 5) - 1;
    int id2 = ((pkt[3] & 0xE0) >> 5) - 1;

    int32_t dx1 = 0, dy1 = 0;
    if (id1 >= 0 && id1 < 5 && slots[id1].hasPos) {
      dx1 = (int32_t)(int8_t)pkt[1] * weight;
      dy1 = (int32_t)(int8_t)pkt[2] * weight;
      slots[id1].x = constrain(slots[id1].x + dx1, 0, (int32_t)elanMaxX);
      slots[id1].y = constrain(slots[id1].y + dy1, 0, (int32_t)elanMaxY);
    }
    if (id2 >= 0 && id2 < 5 && slots[id2].hasPos) {
      int32_t dx2 = (int32_t)(int8_t)pkt[4] * weight;
      int32_t dy2 = (int32_t)(int8_t)pkt[5] * weight;
      slots[id2].x = constrain(slots[id2].x + dx2, 0, (int32_t)elanMaxX);
      slots[id2].y = constrain(slots[id2].y + dy2, 0, (int32_t)elanMaxY);
    }

    if (debugLogs) {
      Serial.printf("[MOTION] id1=%d(%ld,%ld) id2=%d w=%ld\n",
                    id1, (long)dx1, (long)dy1, id2, (long)weight);
    }

    if (PtpHid.inputMode == 0x00 && id1 == 0) {
      FallbackMouseReport m = {};
      m.buttons = clickPadBtn ? 0x01 : 0x00;
      m.x = (int8_t)constrain(dx1 / 3, -127, 127);
      m.y = (int8_t)constrain(-dy1 / 3, -127, 127);
      PtpHid.sendMouse(m);
    } else {
      emitPtpReport();
    }
  }
}

// ---------------- Initialization ----------------
bool initTouchpad() {
  Serial.println("\n=======================================================");
  Serial.println("ELAN 33200V-3600 -> Windows Precision Touchpad (IRQ)");
  Serial.println("=======================================================");

  rxErrCount = 0;
  ps2EnableRxInterrupt();
  delay(100);

  if (!ps2Command(0xFF, 500)) {
    Serial.println("[ERR] Reset 0xFF failed.");
    return false;
  }
  uint8_t bat = 0, devId = 0;
  if (!ps2ReadByte(bat, 1500) || !ps2ReadByte(devId, 500)) {
    Serial.println("[ERR] Missing BAT/ID.");
    return false;
  }

  uint8_t knock[3] = {0}, fwId[3] = {0}, fwVer[3] = {0}, cap[3] = {0}, res[3] = {0};
  elantechMagicKnock(knock);
  bool hasId  = elantechQuery(ETP_FW_ID_QUERY, fwId);
  bool hasVer = elantechQuery(ETP_FW_VERSION_QUERY, fwVer);
  bool hasCap = elantechQuery(ETP_CAPABILITIES_QUERY, cap);
  bool hasRes = elantechQuery(ETP_RESOLUTION_QUERY, res);

  if (hasId) {
    uint16_t qx = ((uint16_t)(fwId[0] & 0x0F) << 8) | fwId[1];
    uint16_t qy = ((uint16_t)(fwId[0] & 0xF0) << 4) | fwId[2];
    if (qx > 100 && qy > 100) {
      elanMaxX = qx;
      elanMaxY = qy;
    }
  }

  Serial.printf("[OK] Reset: BAT=0x%02X ID=0x%02X | Knock=%02X %02X %02X\n",
                bat, devId, knock[0], knock[1], knock[2]);
  if (hasVer) Serial.printf("[OK] FW Version:   %02X %02X %02X (Elantech v4)\n", fwVer[0], fwVer[1], fwVer[2]);
  if (hasCap) Serial.printf("[OK] Capabilities: %02X %02X %02X (%u x %u traces)\n",
                            cap[0], cap[1], cap[2], cap[1], cap[2]);
  if (hasId)  Serial.printf("[OK] Sensor Range: X=0..%u, Y=0..%u\n", elanMaxX, elanMaxY);
  if (hasRes) Serial.printf("[OK] Resolution:   %02X %02X %02X\n", res[0], res[1], res[2]);

  bool rate200Ok = ps2Command(0xF3, 200) && ps2Command(0xC8, 200); // 200 Hz (0xC8)
  Serial.printf("[OK] Sample Rate 200 Hz: %s\n", rate200Ok ? "ACK" : "NACK (using default)");

  bool absOk = false;
  for (int i = 0; i < 3; i++) {
    if (elantechWriteRegV4(0x07, 0x01)) { absOk = true; break; }
    delay(20);
  }
  if (!absOk) {
    Serial.println("[ERR] Failed to enable Elantech v4 absolute mode.");
    return false;
  }

  if (!ps2Command(0xF4, 300)) {
    Serial.println("[ERR] Failed to enable PS/2 reporting (0xF4).");
    return false;
  }

  memset(slots, 0, sizeof(slots));
  clickPadBtn = false;
  palmActive  = false;
  ps2FlushRx();

  Serial.printf("[READY] Windows PTP IRQ active (inputMode=%u, surface=%d, button=%d)\n",
                PtpHid.inputMode, PtpHid.surfaceEnabled, PtpHid.buttonEnabled);
  Serial.println("        Send 'r'=re-init, 'd'=toggle debug, 't'=test PTP swipe.\n");
  return true;
}

static void runSyntheticPtpSwipe() {
  Serial.println("[TEST] Sending synthetic 1-finger PTP swipe...");
  for (int step = 0; step <= 20; step++) {
    PtpTouchpadReport rpt = {};
    bool tip = (step < 20);
    rpt.contacts[0].flagsId = (0x01) | (tip ? 0x02 : 0x00) | (0 << 2);
    rpt.contacts[0].x = (uint16_t)(300 + step * 20);
    rpt.contacts[0].y = 400;
    rpt.scanTime      = (uint16_t)((micros() / 100u) & 0xFFFFu);
    rpt.contactCount  = 1;
    rpt.buttons       = 0;
    PtpHid.sendTouchpad(rpt);
    delay(10);
  }
  Serial.println("[TEST] Done.");
}

static uint8_t  pktBuf[6];
static uint8_t  pktLen = 0;
static uint32_t lastByteMs = 0;

void setup() {
  Serial.begin(115200);
  USB.productName("ELAN Precision Touchpad");
  USB.manufacturerName("ESP32-S3");
  PtpHid.begin();
  USB.begin();

  delay(800);
  touchpadReady = initTouchpad();
}

void loop() {
  if (PtpHid.modeChangedFlag) {
    PtpHid.modeChangedFlag = false;
    Serial.printf("[Windows PTP] Host updated settings -> inputMode=%u (%s), surface=%d, button=%d\n",
                  PtpHid.inputMode,
                  (PtpHid.inputMode == 3) ? "Precision Touchpad" : "Mouse",
                  PtpHid.surfaceEnabled, PtpHid.buttonEnabled);
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      pktLen = 0;
      touchpadReady = initTouchpad();
    } else if (c == 'd' || c == 'D') {
      debugLogs = !debugLogs;
      Serial.printf("[Debug] Live finger logs: %s (rxErr=%lu)\n",
                    debugLogs ? "ON" : "OFF", (unsigned long)rxErrCount);
    } else if (c == 't' || c == 'T') {
      runSyntheticPtpSwipe();
    }
  }

  if (!touchpadReady) {
    delay(50);
    return;
  }

  // Drain all buffered bytes captured by the hardware CLK interrupt
  while (rxTail != rxHead) {
    uint8_t b = rxBuf[rxTail];
    rxTail = (rxTail + 1) & RX_BUF_MASK;
    lastByteMs = millis();

    pktBuf[pktLen++] = b;
    if (pktLen == 6) {
      int ptype = checkPacketV4(pktBuf);
      if (ptype >= 0) {
        processV4Packet(pktBuf, ptype);
        pktLen = 0;
      } else {
        if (debugLogs) {
          Serial.printf("[RESYNC] %02X %02X %02X %02X %02X %02X\n",
                        pktBuf[0], pktBuf[1], pktBuf[2], pktBuf[3], pktBuf[4], pktBuf[5]);
        }
        memmove(pktBuf, pktBuf + 1, 5);
        pktLen = 5;
      }
    }
  }

  if (pktLen > 0 && (uint32_t)(millis() - lastByteMs) > 25) {
    pktLen = 0;
  }
}
