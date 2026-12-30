# ESP32-C3 Smart Cat Food Dispenser

BLE-controlled cat food dispenser firmware for the **ESP32-C3 SuperMini**, built with PlatformIO and Arduino. Drives a servo-actuated rack-and-pinion gate with scheduled feeding, anti-jam jiggle, idle PWM detach, and persistent NVS storage for schedules, timezone, and servo calibration.

## Demo Video

[Watch Demo Video](./VID_20261230_224427.mp4)

## Features

- **BLE Control (NimBLE)**: Advertises as `CatDispenser-BLE` with read/notify telemetry and JSON command writes (MTU 512, TX power +9 dBm).
- **Non-blocking Servo State Machine**: Fast-snap multi-swing knocking cycle (`open → closed → open → ... → closed`) to break up bridged kibble:
  - Snaps directly to `openAngle` and holds for `durationMs` **per swing**, then snaps to `closedAngle` and pauses `250 ms` between swings.
  - Automatic PWM detach `500 ms` after all swings finish and return to idle to prevent hum and overheating.
  - Configurable closed angle, open angle, default open duration, and swing count (`swings`) saved in NVS (`catfeeder`).
- **Feeding Scheduler**: Up to `10` daily schedules (`HH:MM`, `durationMs`, enabled flag) persisted in NVS (`catsched`), synced against phone epoch time and timezone offset (defaults to `UTC+8`).
- **Feed History**: Tracks the latest `10` dispense events (manual, scheduled, and test swings) in memory and notifies connected BLE clients.
- **Status LED Indicator**: Reports clock sync and BLE connection state using the built-in LED.

## Hardware & Pinout

Target board: **ESP32-C3 SuperMini** (`board = esp32-c3-devkitm-1` in PlatformIO with USB CDC enabled).

| Function | GPIO | Notes |
|---|---|---|
| Servo PWM | `GPIO 3` | 50 Hz, 500–2400 µs pulse width (`ESP32Servo`). Note: ESP32-C3 has no `GPIO 13`. |
| Status LED | `GPIO 8` | Built-in blue LED (active-low on most SuperMini boards). |

### Status LED Patterns

| State | LED Behavior |
|---|---|
| Time not synced | Fast blink (`250 ms` toggle) |
| Time synced, BLE connected | Steady state (pin held `HIGH`; appears off if active-low) |
| Time synced, BLE disconnected | Slow blink (`1000 ms` toggle) |

## Project Structure

```text
.
├── platformio.ini             # PlatformIO env, USB CDC flags, library deps
├── include/
│   ├── config.h               # BLE UUIDs, GPIO pins, calibration defaults, limits
│   ├── ble_manager.h          # NimBLE server, write queue, LED status interface
│   ├── scheduler.h            # Time sync, daily schedule & history manager
│   └── servo_controller.h     # Non-blocking servo state machine & NVS calibration
└── src/
    ├── main.cpp               # Setup and cooperative update loop
    ├── ble_manager.cpp
    ├── scheduler.cpp
    └── servo_controller.cpp
```

## Dependencies

Configured in [platformio.ini](platformio.ini):

- `madhephaestus/ESP32Servo@^3.0.5`
- `bblanchon/ArduinoJson@^7.2.0`
- `h2zero/NimBLE-Arduino@^1.4.2`

## Build, Upload & Monitor

```bash
# Build firmware
pio run

# Upload to ESP32-C3 SuperMini
pio run -t upload

# Open serial monitor (115200 baud)
pio device monitor
```

> **Note**: `ARDUINO_USB_MODE=1` and `ARDUINO_USB_CDC_ON_BOOT=1` are enabled so `Serial` routes over the native USB-C port.

## Default Configuration

Defined in [include/config.h](include/config.h):

| Setting | Default | Range / Limit |
|---|---|---|
| BLE Device Name | `CatDispenser-BLE` | — |
| `SERVO_CLOSED_ANGLE` | `0°` | `0–180°` |
| `SERVO_OPEN_ANGLE` | `135°` | `0–180°` (~28.3 mm rack-and-pinion stroke) |
| `DEFAULT_OPEN_MS` | `600 ms` | `100–10000 ms` (per swing) |
| `DEFAULT_SWINGS` | `2` | `1–10` (`MAX_SWINGS`) |
| `SERVO_CLOSE_SETTLE_MS` | `250 ms` | Pause at `closedAngle` between swings |
| `SERVO_IDLE_DETACH_MS` | `500 ms` | Detaches after final swing completes |
| `MAX_SCHEDULES` | `10` | Persisted in NVS |
| `MAX_HISTORY` | `10` | Stored in RAM only |

## BLE GATT Protocol

**Device Name:** `CatDispenser-BLE`  
**Service UUID:** `4fafc201-1fb5-459e-8fcc-c5c9c331914b`

| Characteristic | UUID | Properties | Format |
|---|---|---|---|
| Status | `beb5483e-36e1-4688-b7f5-ea07361b26a8` | `READ`, `NOTIFY` | JSON object |
| Time Sync | `beb5483e-36e1-4688-b7f5-ea07361b26a9` | `WRITE`, `WRITE_NR` | JSON object |
| Command | `beb5483e-36e1-4688-b7f5-ea07361b26aa` | `WRITE`, `WRITE_NR` | JSON object |
| Schedules | `beb5483e-36e1-4688-b7f5-ea07361b26ab` | `READ`, `NOTIFY` | JSON array |
| History | `beb5483e-36e1-4688-b7f5-ea07361b26ac` | `READ`, `NOTIFY` | JSON array |

### Status Payload (`READ` / `NOTIFY`)

Pushed on connect, on servo/history state changes, and every `1000 ms` while connected.

```json
{
  "time": "2026-12-30 22:30:00",
  "epoch": 1798641000,
  "tzOffsetSec": 28800,
  "synced": true,
  "servo": "IDLE",
  "closed": 0,
  "open": 135,
  "defaultMs": 600,
  "swings": 2,
  "next": "07:00"
}
```

### Time Sync Payload (`WRITE`)

`epoch` must be `>= 1704067200` (2024-01-01 UTC) and `tzOffsetSec` within `[-43200, 50400]`.

```json
{
  "epoch": 1798641000,
  "tzOffsetSec": 28800
}
```

### Commands (`WRITE`)

All durations (`durationMs`, `defaultMs`) are clamped to `100–10000 ms` (`0` falls back to the saved default).

| Command | Payload |
|---|---|
| Manual feed | `{"cmd":"feed","durationMs":600,"swings":2}` (fields optional) |
| Test swing (does not save calibration) | `{"cmd":"test_swing","closed":0,"open":135,"durationMs":600,"swings":2}` (fields optional) |
| Save calibration to NVS | `{"cmd":"set_calibration","closed":0,"open":135,"defaultMs":600,"swings":2}` (fields optional) |
| Add schedule | `{"cmd":"add_schedule","hour":7,"minute":30,"durationMs":600}` |
| Toggle schedule | `{"cmd":"toggle_schedule","id":1,"enabled":false}` |
| Delete schedule | `{"cmd":"delete_schedule","id":1}` |

### Schedules Payload (`READ` / `NOTIFY`)

```json
[
  { "id": 1, "h": 7, "m": 30, "d": 600, "e": true }
]
```

### History Payload (`READ` / `NOTIFY`)

Newest event first. `s` is `"Manual"`, `"Schedule"`, or `"Test"`.

```json
[
  { "t": "12-30 22:30:00", "s": "Manual", "d": 600 }
]
```

## Notes & Behavior

- **Time sync required after reboot**: The ESP32-C3 has no battery-backed RTC, so scheduled feeds will not fire until a BLE client writes a valid Time Sync payload.
- **Volatile history**: Feed history is kept in RAM only and clears on reset; schedules, timezone offset, and servo calibration persist in NVS.
- **Single trigger per minute**: Each minute is checked once, and at most one enabled schedule triggers per minute.
- **Auto re-advertising**: Advertising restarts automatically when a BLE client disconnects.
# esp32-cat-food-dispenser
