#pragma once

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <atomic>
#include <string>
#include <vector>

class ServoController;
class Scheduler;

class BleServerCallbacks;
class BleCharCallbacks;

class BleManager {
public:
    BleManager(ServoController& servo, Scheduler& scheduler);

    void begin();
    void update();
    bool isClientConnected() const;

private:
    friend class BleServerCallbacks;
    friend class BleCharCallbacks;

    enum class PendingType : uint8_t {
        TIME_SYNC = 0,
        COMMAND
    };

    struct PendingWrite {
        PendingType type;
        std::string payload;
    };

    static constexpr size_t MAX_PENDING_WRITES = 16;
    static constexpr unsigned long STATUS_NOTIFY_INTERVAL_MS = 1000;
    static constexpr unsigned long LED_FAST_BLINK_MS = 250;
    static constexpr unsigned long LED_SLOW_BLINK_MS = 1000;

    void handleConnect();
    void handleDisconnect();
    void enqueueWrite(PendingType type, const std::string& payload);

    void drainWriteQueue();
    void processTimeSync(const std::string& payload);
    void processCommand(const std::string& payload);

    void refreshStatus(bool notify);
    void refreshSchedules(bool notify);
    void refreshHistory(bool notify);
    void updateStatusLed(unsigned long nowMs);

    ServoController& _servo;
    Scheduler& _scheduler;

    NimBLEServer* _server = nullptr;
    NimBLECharacteristic* _statusChar = nullptr;
    NimBLECharacteristic* _timeSyncChar = nullptr;
    NimBLECharacteristic* _commandChar = nullptr;
    NimBLECharacteristic* _schedulesChar = nullptr;
    NimBLECharacteristic* _historyChar = nullptr;

    SemaphoreHandle_t _queueMutex = nullptr;
    std::vector<PendingWrite> _writeQueue;

    std::atomic<bool> _clientConnected{false};
    std::atomic<bool> _justConnected{false};

    unsigned long _lastStatusPushMs = 0;
    unsigned long _lastLedToggleMs = 0;
    bool _ledState = false;
};
