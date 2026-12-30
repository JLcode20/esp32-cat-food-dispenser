#include "servo_controller.h"
#include "config.h"

namespace {
constexpr const char* PREFS_NAMESPACE = "catfeeder";
}

void ServoController::begin() {
    loadCalibration();
    _activeClosedAngle = _closedAngle;
    _activeOpenAngle = _openAngle;

    _servo.setPeriodHertz(50);
    _servo.attach(SERVO_PIN, 500, 2400);

    _currentAngle = _closedAngle;
    _servo.write(_currentAngle);
    _state = ServoState::IDLE;
    _stateChanged = false;
    _closedAtMs = millis();

    Serial.printf("[Servo] Initialized on GPIO %d (closed=%d, open=%d, defaultMs=%u, swings=%u)\n",
                  SERVO_PIN, _closedAngle, _openAngle, _defaultDurationMs, _defaultSwings);
}

void ServoController::update() {
    unsigned long now = millis();

    switch (_state) {
        case ServoState::IDLE:
            if (_servo.attached() && (now - _closedAtMs >= SERVO_IDLE_DETACH_MS)) {
                _servo.detach();
                Serial.println("[Servo] Detached PWM on idle to prevent hum/heat");
            }
            break;

        case ServoState::OPENING:
            // Fast-snap mode starts directly in HOLDING.
            setState(ServoState::HOLDING);
            _stateStartMs = now;
            break;

        case ServoState::HOLDING:
            if (now - _stateStartMs >= _activeDurationMs) {
                _currentAngle = _activeClosedAngle;
                _servo.write(_currentAngle);
                setState(ServoState::CLOSING);
                _stateStartMs = now;
            }
            break;

        case ServoState::CLOSING:
            if (now - _stateStartMs >= SERVO_CLOSE_SETTLE_MS) {
                ++_completedSwings;
                if (_completedSwings < _targetSwings) {
                    _currentAngle = _activeOpenAngle;
                    _servo.write(_currentAngle);
                    setState(ServoState::HOLDING);
                    _stateStartMs = now;
                    Serial.printf("[Servo] Swing %u/%u\n", _completedSwings + 1, _targetSwings);
                } else {
                    setState(ServoState::IDLE);
                    _closedAtMs = now;
                    Serial.printf("[Servo] Feed cycle complete (%u swing(s))\n", _targetSwings);
                }
            }
            break;
    }
}

bool ServoController::triggerFeed(uint16_t durationMs, const char* source, uint8_t swings) {
    if (!startCycle(_closedAngle, _openAngle, durationMs, swings)) {
        Serial.println("[Servo] Busy, ignoring feed trigger");
        return false;
    }

    Serial.printf("[Servo] Triggered feed (%u ms x %u swing(s)) from %s\n",
                  _activeDurationMs, _targetSwings, source ? source : "Unknown");
    return true;
}

bool ServoController::testSwing(int closedAngle, int openAngle, uint16_t durationMs, uint8_t swings) {
    int clampedClosed = constrain(closedAngle, 0, 180);
    int clampedOpen = constrain(openAngle, 0, 180);

    if (!startCycle(clampedClosed, clampedOpen, durationMs, swings)) {
        Serial.println("[Servo] Busy, ignoring test swing");
        return false;
    }

    Serial.printf("[Servo] Test swing (closed=%d, open=%d, duration=%u ms x %u swing(s))\n",
                  _activeClosedAngle, _activeOpenAngle, _activeDurationMs, _targetSwings);
    return true;
}

bool ServoController::startCycle(int closedAngle, int openAngle, uint16_t durationMs, uint8_t swings) {
    if (_state != ServoState::IDLE) {
        return false;
    }

    _activeClosedAngle = closedAngle;
    _activeOpenAngle = openAngle;

    uint16_t effectiveDuration = (durationMs > 0) ? durationMs : _defaultDurationMs;
    _activeDurationMs = constrain(effectiveDuration, static_cast<uint16_t>(100), static_cast<uint16_t>(10000));

    uint8_t effectiveSwings = (swings > 0) ? swings : _defaultSwings;
    _targetSwings = constrain(effectiveSwings, static_cast<uint8_t>(1), MAX_SWINGS);
    _completedSwings = 0;

    if (!_servo.attached()) {
        _servo.setPeriodHertz(50);
        _servo.attach(SERVO_PIN, 500, 2400);
    }

    // Fast snap to open angle to knock bridged kibble loose.
    _currentAngle = _activeOpenAngle;
    _servo.write(_currentAngle);
    setState(ServoState::HOLDING);
    _stateStartMs = millis();
    Serial.printf("[Servo] Swing 1/%u\n", _targetSwings);
    return true;
}

void ServoController::setState(ServoState nextState) {
    if (_state != nextState) {
        _state = nextState;
        _stateChanged = true;
    }
}

bool ServoController::isBusy() const {
    return _state != ServoState::IDLE;
}

int ServoController::getClosedAngle() const {
    return _closedAngle;
}

int ServoController::getOpenAngle() const {
    return _openAngle;
}

uint16_t ServoController::getDefaultDurationMs() const {
    return _defaultDurationMs;
}

uint8_t ServoController::getDefaultSwings() const {
    return _defaultSwings;
}

void ServoController::setCalibration(int closedAngle, int openAngle, uint16_t defaultDurationMs, uint8_t defaultSwings) {
    _closedAngle = constrain(closedAngle, 0, 180);
    _openAngle = constrain(openAngle, 0, 180);
    _defaultDurationMs = constrain(defaultDurationMs, static_cast<uint16_t>(100), static_cast<uint16_t>(10000));
    if (defaultSwings > 0) {
        _defaultSwings = constrain(defaultSwings, static_cast<uint8_t>(1), MAX_SWINGS);
    }

    saveCalibration();

    if (_state == ServoState::IDLE) {
        if (!_servo.attached()) {
            _servo.setPeriodHertz(50);
            _servo.attach(SERVO_PIN, 500, 2400);
        }
        _currentAngle = _closedAngle;
        _servo.write(_currentAngle);
        _closedAtMs = millis();
    }

    Serial.printf("[Servo] Calibration updated (closed=%d, open=%d, defaultMs=%u, swings=%u)\n",
                  _closedAngle, _openAngle, _defaultDurationMs, _defaultSwings);
}

const char* ServoController::getStateString() const {
    switch (_state) {
        case ServoState::IDLE:    return "IDLE";
        case ServoState::OPENING: return "OPENING";
        case ServoState::HOLDING: return "HOLDING";
        case ServoState::CLOSING: return "CLOSING";
        default:                  return "UNKNOWN";
    }
}

bool ServoController::consumeStateChanged() {
    bool changed = _stateChanged;
    _stateChanged = false;
    return changed;
}

void ServoController::loadCalibration() {
    _prefs.begin(PREFS_NAMESPACE, true);
    _closedAngle = constrain(_prefs.getInt("closedAngle", SERVO_CLOSED_ANGLE), 0, 180);
    _openAngle = constrain(_prefs.getInt("openAngle", SERVO_OPEN_ANGLE), 0, 180);
    _defaultDurationMs = constrain(
        _prefs.getUShort("defaultMs", DEFAULT_OPEN_MS),
        static_cast<uint16_t>(100),
        static_cast<uint16_t>(10000)
    );
    _defaultSwings = constrain(
        _prefs.getUChar("swings", DEFAULT_SWINGS),
        static_cast<uint8_t>(1),
        MAX_SWINGS
    );
    _prefs.end();
}

void ServoController::saveCalibration() {
    _prefs.begin(PREFS_NAMESPACE, false);
    _prefs.putInt("closedAngle", _closedAngle);
    _prefs.putInt("openAngle", _openAngle);
    _prefs.putUShort("defaultMs", _defaultDurationMs);
    _prefs.putUChar("swings", _defaultSwings);
    _prefs.end();
}
