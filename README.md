# ELAN 33200V-3600 → ESP32-S3 Windows Precision Touchpad (PTP)

Turn a salvaged ASUS laptop **ELAN `33200V-3600` (PS/2, Elantech v4)** ClickPad into a native **Windows 10/11 Precision Touchpad** over USB using an **ESP32-S3 SuperMini**.

It appears natively in **Windows Settings → Bluetooth & devices → Touchpad**, supporting cursor speed, natural scrolling, tap-to-click, pinch-to-zoom, 3/4-finger gestures, palm rejection, and ClickPad button clicks—plus a fallback standard USB HID Mouse collection for BIOS / non-PTP hosts.

## Features

- **Native Windows Precision Touchpad (USB HID `0x0D` / `0x05`)**
  - Up to **5 simultaneous fingers** (Contact ID, Tip Switch, Confidence, 12-bit X/Y, 100 µs Scan Time, Contact Count, ClickPad Button 1)
  - Supports Windows **Input Mode** (`0x03` = Precision Touchpad, `0x00` = Fallback Mouse) and **Selective Reporting** (Touchpad ON/OFF toggles in Windows Settings)
- **Interrupt-Driven PS/2 Receiver (`IRAM_ATTR`)**
  - Falling-edge hardware interrupt on `CLK` with a 128-byte ring buffer so zero clock edges are dropped during USB HID transfers or Serial debug logging
- **Ported Linux `drivers/input/mouse/elantech.c` (v4) Protocol**
  - Elantech Magic Knock (`3× 0xE6` + `0xE9`) & queries (`0x00`–`0x04`)
  - Dynamic sensor range (`X = 0..3249`, `Y = 0..2223`) and exact physical dimensions (`98.2 mm × 67.2 mm`, 840 CPI)
  - **200 Hz** PS/2 sample rate (`0xF3 0xC8`) + Elantech v4 absolute mode (`reg 0x07 = 0x01`)
  - Exact v4 packet sync & automatic resync (`(pkt[0] & 0x0C) == 0x04 && (pkt[3] & 0x1C) == 0x10`)
  - Palm flag & contact-width (`traces`) rejection mapped to the Windows PTP `Confidence` bit

## Wiring (ESP32-S3 SuperMini ↔ ELAN 33200V-3600)

| Touchpad Signal | ESP32-S3 SuperMini Pin | Notes |
| --- | --- | --- |
| `+3VS_TP` (3.3 V) | `3V3` | **3.3 V only** (do not connect to 5 V) |
| `GND` + FPC Shield | `GND` | Tie metal shield tabs (`SIDE1`/`SIDE2`) to `GND` |
| `TP_CLK` | `GPIO 6` | Outer header pin (open-drain; add 4.7–10 kΩ pull-up to 3.3 V if pad has none) |
| `TP_DAT` | `GPIO 7` | Outer header pin (open-drain; add 4.7–10 kΩ pull-up to 3.3 V if pad has none) |

### Reference Connector Pinouts
- **8-pin FPC (`J3105`):** Pin 8 = `3.3V`, Pin 7 = NC, Pin 6 = `TP_CLK`, Pin 5 = `TP_DAT`, Pin 4 = `GND`, Pins 3–1 = unused SMBus
- **6-pin ClickPad FPC (`J3102`):** Pin 6 = `3.3V`, Pin 5 = `TP_DAT`, Pin 4 = `TP_CLK`, Pin 3 = `GND`, Pins 2–1 = NC

> **Note:** Check `GND` continuity before powering on—depending on your FFC cable orientation, pin numbering on the touchpad connector (`CN1`) may be reversed relative to the motherboard schematic.

## Build & Flash (PlatformIO)

```powershell
# Build
pio run

# Flash (put ESP32-S3 SuperMini into bootloader mode first: hold BOOT -> tap RST -> release BOOT)
pio run -t upload
```

## Serial Diagnostics (USB CDC @ 115200 baud)

The ESP32-S3 enumerates as a composite **Precision Touchpad + USB Serial** device. Open the Serial Monitor at `115200` baud:
- `r` — Re-run touchpad reset, Elantech v4 queries, and initialization
- `d` — Toggle live `[STATUS]` / `[HEAD]` / `[MOTION]` packet debug output
- `t` — Send a synthetic 1-finger PTP swipe to verify Windows cursor response

## Repository Layout

- `src/main.cpp` — Main PlatformIO firmware (Windows Precision Touchpad + Elantech v4 IRQ driver)
- `platformio.ini` — PlatformIO ESP32-S3 SuperMini build configuration (TinyUSB HID + CDC)
- `elan_touchpad_esp32/elan_touchpad_esp32.ino` — Standalone Arduino IDE PS/2 diagnostic sketch
