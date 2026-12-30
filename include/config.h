#pragma once

#include <cstddef>
#include <cstdint>

// BLE Configuration
constexpr const char* BLE_DEVICE_NAME = "CatDispenser-BLE";
constexpr const char* BLE_SERVICE_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
constexpr const char* BLE_CHAR_STATUS_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
constexpr const char* BLE_CHAR_TIME_SYNC_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a9";
constexpr const char* BLE_CHAR_COMMAND_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26aa";
constexpr const char* BLE_CHAR_SCHEDULES_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26ab";
constexpr const char* BLE_CHAR_HISTORY_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26ac";

// Hardware Pins (ESP32-C3 SuperMini)
constexpr int SERVO_PIN = 3;       // General-purpose PWM GPIO (ESP32-C3 has no GPIO 13)
constexpr int STATUS_LED_PIN = 8;  // Built-in blue LED (active-low on most SuperMini boards)

// Default Servo Calibration (135 deg = ~28.3 mm linear rack-and-pinion stroke)
constexpr int SERVO_CLOSED_ANGLE = 0;
constexpr int SERVO_OPEN_ANGLE = 135;
constexpr uint16_t DEFAULT_OPEN_MS = 600;
constexpr uint8_t DEFAULT_SWINGS = 2;
constexpr uint8_t MAX_SWINGS = 10;
constexpr unsigned long SERVO_CLOSE_SETTLE_MS = 250;
constexpr unsigned long SERVO_IDLE_DETACH_MS = 500;

// Limits
constexpr size_t MAX_SCHEDULES = 10;
constexpr size_t MAX_HISTORY = 10;
