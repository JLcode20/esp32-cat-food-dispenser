#include "ble_manager.h"

#include <ArduinoJson.h>
#include <cstdio>
#include <cstring>
#include <utility>

#include "config.h"
#include "scheduler.h"
#include "servo_controller.h"

namespace {

uint16_t clampDurationMs(uint16_t raw, uint16_t fallback) {
    if (raw == 0) {
        return fallback;
    }
    if (raw < 100) {
        return 100;
    }
    if (raw > 10000) {
        return 10000;
    }
    return raw;
}

}  // namespace

class BleServerCallbacks : public NimBLEServerCallbacks {
public:
    explicit BleServerCallbacks(BleManager& manager) : _manager(manager) {}

    void onConnect(NimBLEServer* pServer) override {
        (void)pServer;
        _manager.handleConnect();
    }

    void onDisconnect(NimBLEServer* pServer) override {
        (void)pServer;
        _manager.handleDisconnect();
    }

private:
    BleManager& _manager;
};

class BleCharCallbacks : public NimBLECharacteristicCallbacks {
public:
    BleCharCallbacks(BleManager& manager, BleManager::PendingType type)
        : _manager(manager), _type(type) {}

    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        if (pCharacteristic == nullptr) {
            return;
        }
        std::string val = pCharacteristic->getValue();
        _manager.enqueueWrite(_type, val);
    }

private:
    BleManager& _manager;
    BleManager::PendingType _type;
};

BleManager::BleManager(ServoController& servo, Scheduler& scheduler)
    : _servo(servo), _scheduler(scheduler) {
    _writeQueue.reserve(MAX_PENDING_WRITES);
}

void BleManager::begin() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);
    _ledState = false;
    _lastLedToggleMs = millis();
    _lastStatusPushMs = millis();

    if (_queueMutex == nullptr) {
        _queueMutex = xSemaphoreCreateMutex();
    }

    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setMTU(512);
    // +3 dBm avoids RF self-interference and LDO droop on the ESP32-C3 SuperMini's
    // ceramic antenna while keeping strong short-range BLE reliability.
    NimBLEDevice::setPower(ESP_PWR_LVL_P3);

    _server = NimBLEDevice::createServer();
    _server->setCallbacks(new BleServerCallbacks(*this));

    NimBLEService* pService = _server->createService(BLE_SERVICE_UUID);

    _statusChar = pService->createCharacteristic(
        BLE_CHAR_STATUS_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    _timeSyncChar = pService->createCharacteristic(
        BLE_CHAR_TIME_SYNC_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    _timeSyncChar->setCallbacks(new BleCharCallbacks(*this, PendingType::TIME_SYNC));

    _commandChar = pService->createCharacteristic(
        BLE_CHAR_COMMAND_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    _commandChar->setCallbacks(new BleCharCallbacks(*this, PendingType::COMMAND));

    _schedulesChar = pService->createCharacteristic(
        BLE_CHAR_SCHEDULES_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    _historyChar = pService->createCharacteristic(
        BLE_CHAR_HISTORY_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    // Populate initial characteristic values before advertising starts.
    refreshStatus(false);
    refreshSchedules(false);
    refreshHistory(false);

    pService->start();

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->start();

    Serial.printf("[BLE] NimBLE started as '%s'\n", BLE_DEVICE_NAME);
}

void BleManager::update() {
    const unsigned long nowMs = millis();

    // 1. Update status LED (STATUS_LED_PIN).
    updateStatusLed(nowMs);

    // 2. Drain pending BLE writes on the main loop thread.
    drainWriteQueue();

    // 3. Push initial snapshots right after a client connects.
    if (_justConnected.exchange(false)) {
        refreshStatus(true);
        refreshSchedules(true);
        refreshHistory(true);
    }

    // 4. Push status immediately on servo state transitions.
    if (_servo.consumeStateChanged()) {
        refreshStatus(true);
    }

    // 5. Push history and status when scheduled feeds or history changes occur.
    if (_scheduler.consumeHistoryChanged()) {
        refreshHistory(true);
        refreshStatus(true);
    }

    // 6. Periodic live clock update while connected.
    if (_clientConnected.load() && (nowMs - _lastStatusPushMs >= STATUS_NOTIFY_INTERVAL_MS)) {
        refreshStatus(true);
    }
}

bool BleManager::isClientConnected() const {
    return _clientConnected.load();
}

void BleManager::handleConnect() {
    _clientConnected.store(true);
    _justConnected.store(true);
}

void BleManager::handleDisconnect() {
    _clientConnected.store(false);
    NimBLEDevice::startAdvertising();
}

void BleManager::enqueueWrite(PendingType type, const std::string& payload) {
    if (_queueMutex == nullptr) {
        return;
    }
    if (xSemaphoreTake(_queueMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (_writeQueue.size() < MAX_PENDING_WRITES) {
            _writeQueue.push_back(PendingWrite{type, payload});
        }
        xSemaphoreGive(_queueMutex);
    }
}

void BleManager::drainWriteQueue() {
    if (_queueMutex == nullptr) {
        return;
    }

    std::vector<PendingWrite> pending;
    if (xSemaphoreTake(_queueMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (!_writeQueue.empty()) {
            pending.swap(_writeQueue);
        }
        xSemaphoreGive(_queueMutex);
    }

    for (const auto& item : pending) {
        if (item.type == PendingType::TIME_SYNC) {
            processTimeSync(item.payload);
        } else if (item.type == PendingType::COMMAND) {
            processCommand(item.payload);
        }
    }
}

void BleManager::processTimeSync(const std::string& payload) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload);
    if (err) {
        Serial.printf("[BLE] TIME_SYNC JSON parse error: %s\n", err.c_str());
        return;
    }

    if (doc["epoch"].isNull()) {
        Serial.println("[BLE] TIME_SYNC missing 'epoch'");
        return;
    }

    int64_t epoch = doc["epoch"].as<int64_t>();
    int32_t tzOffsetSec = doc["tzOffsetSec"] | 0;

    if (_scheduler.setTimeFromPhone(epoch, tzOffsetSec)) {
        Serial.printf("[BLE] Time synced: epoch=%lld tzOffsetSec=%ld\n",
                      static_cast<long long>(epoch), static_cast<long>(tzOffsetSec));
    } else {
        Serial.println("[BLE] TIME_SYNC rejected by scheduler");
    }

    refreshStatus(true);
}

void BleManager::processCommand(const std::string& payload) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload);
    if (err) {
        Serial.printf("[BLE] COMMAND JSON parse error: %s\n", err.c_str());
        return;
    }

    const char* cmd = doc["cmd"] | "";

    if (std::strcmp(cmd, "feed") == 0) {
        const uint16_t fallback = _servo.getDefaultDurationMs();
        const uint16_t rawDuration = doc["durationMs"] | fallback;
        const uint16_t effectiveDuration = clampDurationMs(rawDuration, fallback);
        const uint8_t swings = doc["swings"] | 0;

        if (_servo.triggerFeed(effectiveDuration, "Manual", swings)) {
            _scheduler.recordEvent("Manual", effectiveDuration);
            refreshStatus(true);
            refreshHistory(true);
        }
    } else if (std::strcmp(cmd, "test_swing") == 0) {
        const int closed = doc["closed"] | _servo.getClosedAngle();
        const int open = doc["open"] | _servo.getOpenAngle();
        const uint16_t fallback = _servo.getDefaultDurationMs();
        const uint16_t rawDuration = doc["durationMs"] | fallback;
        const uint16_t effectiveDuration = clampDurationMs(rawDuration, fallback);
        const uint8_t swings = doc["swings"] | 0;

        if (_servo.testSwing(closed, open, effectiveDuration, swings)) {
            _scheduler.recordEvent("Test", effectiveDuration);
            refreshStatus(true);
            refreshHistory(true);
        }
    } else if (std::strcmp(cmd, "set_calibration") == 0) {
        const int closed = doc["closed"] | _servo.getClosedAngle();
        const int open = doc["open"] | _servo.getOpenAngle();
        const uint16_t fallback = _servo.getDefaultDurationMs();
        const uint16_t rawDefault = doc["defaultMs"] | fallback;
        const uint16_t defaultMs = clampDurationMs(rawDefault, fallback);
        const uint8_t swings = doc["swings"] | 0;

        _servo.setCalibration(closed, open, defaultMs, swings);
        refreshStatus(true);
    } else if (std::strcmp(cmd, "add_schedule") == 0) {
        uint8_t hour = doc["hour"] | 0;
        uint8_t minute = doc["minute"] | 0;
        uint16_t durationMs = doc["durationMs"] | 0;

        _scheduler.addSchedule(hour, minute, durationMs);
        refreshSchedules(true);
        refreshStatus(true);
    } else if (std::strcmp(cmd, "toggle_schedule") == 0) {
        uint8_t id = doc["id"] | 0;
        bool enabled = doc["enabled"] | true;

        _scheduler.toggleSchedule(id, enabled);
        refreshSchedules(true);
        refreshStatus(true);
    } else if (std::strcmp(cmd, "delete_schedule") == 0) {
        uint8_t id = doc["id"] | 0;

        _scheduler.deleteSchedule(id);
        refreshSchedules(true);
        refreshStatus(true);
    } else {
        Serial.printf("[BLE] Unknown command: '%s'\n", cmd);
    }
}

void BleManager::refreshStatus(bool notify) {
    if (_statusChar == nullptr) {
        return;
    }

    JsonDocument doc;
    char timeBuf[32] = "Not Synced";
    if (!_scheduler.getFormattedTime(timeBuf, sizeof(timeBuf))) {
        std::snprintf(timeBuf, sizeof(timeBuf), "Not Synced");
    }

    doc["time"] = timeBuf;
    doc["epoch"] = _scheduler.getCurrentEpoch();
    doc["tzOffsetSec"] = _scheduler.getTzOffsetSec();
    doc["synced"] = _scheduler.isTimeSynced();
    doc["servo"] = _servo.getStateString();
    doc["closed"] = _servo.getClosedAngle();
    doc["open"] = _servo.getOpenAngle();
    doc["defaultMs"] = _servo.getDefaultDurationMs();
    doc["swings"] = _servo.getDefaultSwings();
    doc["next"] = _scheduler.getNextScheduleLabel();

    std::string payload;
    serializeJson(doc, payload);
    _statusChar->setValue(payload);

    if (notify && _clientConnected.load()) {
        _statusChar->notify();
        _lastStatusPushMs = millis();
    }
}

void BleManager::refreshSchedules(bool notify) {
    if (_schedulesChar == nullptr) {
        return;
    }

    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();

    for (const auto& s : _scheduler.getSchedules()) {
        JsonObject obj = arr.add<JsonObject>();
        obj["id"] = s.id;
        obj["h"] = s.hour;
        obj["m"] = s.minute;
        obj["d"] = s.durationMs;
        obj["e"] = s.enabled;
    }

    std::string payload;
    serializeJson(doc, payload);
    _schedulesChar->setValue(payload);

    if (notify && _clientConnected.load()) {
        _schedulesChar->notify();
    }
}

void BleManager::refreshHistory(bool notify) {
    if (_historyChar == nullptr) {
        return;
    }

    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();

    for (const auto& ev : _scheduler.getHistory()) {
        JsonObject obj = arr.add<JsonObject>();
        obj["t"] = ev.timestamp;
        obj["s"] = ev.source;
        obj["d"] = ev.durationMs;
    }

    std::string payload;
    serializeJson(doc, payload);
    _historyChar->setValue(payload);

    if (notify && _clientConnected.load()) {
        _historyChar->notify();
    }
}

void BleManager::updateStatusLed(unsigned long nowMs) {
    if (!_scheduler.isTimeSynced()) {
        if (nowMs - _lastLedToggleMs >= LED_FAST_BLINK_MS) {
            _lastLedToggleMs = nowMs;
            _ledState = !_ledState;
            digitalWrite(STATUS_LED_PIN, _ledState ? HIGH : LOW);
        }
    } else if (_clientConnected.load()) {
        if (!_ledState) {
            _ledState = true;
            digitalWrite(STATUS_LED_PIN, HIGH);
        }
    } else {
        if (nowMs - _lastLedToggleMs >= LED_SLOW_BLINK_MS) {
            _lastLedToggleMs = nowMs;
            _ledState = !_ledState;
            digitalWrite(STATUS_LED_PIN, _ledState ? HIGH : LOW);
        }
    }
}
