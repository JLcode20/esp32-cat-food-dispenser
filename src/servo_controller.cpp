#include "servo_controller.h"
#include "config.h"

namespace {
constexpr const char* PREFS_NAMESPACE = "catfeeder";
constexpr unsigned long STEP_INTERVAL_MS = 10;
constexpr int STEP_DEGREES = 5;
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

    Serial.printf("[Servo] Initialized on GPIO %d (closed=%d, open=%d, defaultMs=%u)\n",
                  SERVO_PIN, _closedAngle, _openAngle, _defaultDurationMs);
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
            if (now - _lastStepMs >= STEP_INTERVAL_MS) {
                _lastStepMs = now;
                if (stepToward(_activeOpenAngle)) {
                    setState(ServoState::HOLDING);
                    _stateStartMs = now;
                    _jiggleDone = false;
                }
            }
            break;

        case ServoState::HOLDING: {
            unsigned long elapsed = now - _stateStartMs;
            // Anti-jam jiggle mid-hold to break up bridged kibble before closing
            if (!_jiggleDone && _activeDurationMs >= 350 && elapsed >= (_activeDurationMs / 3)) {
                int jiggleAngle = (_activeOpenAngle > _activeClosedAngle)
                                      ? max(_activeClosedAngle, _activeOpenAngle - SERVO_JIGGLE_DEG)
                                      : min(_activeClosedAngle, _activeOpenAngle + SERVO_JIGGLE_DEG);
                _servo.write(jiggleAngle);
                _jiggleDone = true;
            } else if (_jiggleDone && elapsed >= (_activeDurationMs / 3 + 70) && _currentAngle == _activeOpenAngle) {
                _servo.write(_activeOpenAngle);
            }

            if (elapsed >= _activeDurationMs) {
                _currentAngle = _activeOpenAngle;
                _servo.write(_currentAngle);
                setState(ServoState::CLOSING);
                _lastStepMs = now;
            }
            break;
        }

        case ServoState::CLOSING:
            if (now - _lastStepMs >= STEP_INTERVAL_MS) {
                _lastStepMs = now;
                if (stepToward(_activeClosedAngle)) {
                    setState(ServoState::IDLE);
                    _closedAtMs = now;
                    Serial.println("[Servo] Feed cycle complete");
                }
            }
            break;
    }
}

bool ServoController::triggerFeed(uint16_t durationMs, const char* source) {
    if (!startCycle(_closedAngle, _openAngle, durationMs, false)) {
        Serial.println("[Servo] Busy, ignoring feed trigger");
        return false;
    }

    Serial.printf("[Servo] Triggered feed (%u ms) from %s\n",
                  _activeDurationMs, source ? source : "Unknown");
    return true;
}

bool ServoController::testSwing(int closedAngle, int openAngle, uint16_t durationMs) {
    int clampedClosed = constrain(closedAngle, 0, 180);
    int clampedOpen = constrain(openAngle, 0, 180);

    if (!startCycle(clampedClosed, clampedOpen, durationMs, true)) {
        Serial.println("[Servo] Busy, ignoring test swing");
        return false;
    }

    Serial.printf("[Servo] Test swing (closed=%d, open=%d, duration=%u ms)\n",
                  _activeClosedAngle, _activeOpenAngle, _activeDurationMs);
    return true;
}

bool ServoController::startCycle(int closedAngle, int openAngle, uint16_t durationMs, bool snapToClosed) {
    if (_state != ServoState::IDLE) {
        return false;
    }

    _activeClosedAngle = closedAngle;
    _activeOpenAngle = openAngle;
    if (snapToClosed) {
        _currentAngle = _activeClosedAngle;
    }

    if (!_servo.attached()) {
        _servo.setPeriodHertz(50);
        _servo.attach(SERVO_PIN, 500, 2400);
    }
    _servo.write(_currentAngle);

    uint16_t effectiveDuration = (durationMs > 0) ? durationMs : _defaultDurationMs;
    _activeDurationMs = constrain(effectiveDuration, static_cast<uint16_t>(100), static_cast<uint16_t>(10000));
    setState(ServoState::OPENING);
    _stateStartMs = millis();
    _lastStepMs = _stateStartMs;
    _jiggleDone = false;
    return true;
}

bool ServoController::stepToward(int targetAngle) {
    if (_currentAngle < targetAngle) {
        _currentAngle = min(_currentAngle + STEP_DEGREES, targetAngle);
        _servo.write(_currentAngle);
    } else if (_currentAngle > targetAngle) {
        _currentAngle = max(_currentAngle - STEP_DEGREES, targetAngle);
        _servo.write(_currentAngle);
    }
    return _currentAngle == targetAngle;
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

void ServoController::setCalibration(int closedAngle, int openAngle, uint16_t defaultDurationMs) {
    _closedAngle = constrain(closedAngle, 0, 180);
    _openAngle = constrain(openAngle, 0, 180);
    _defaultDurationMs = constrain(defaultDurationMs, static_cast<uint16_t>(100), static_cast<uint16_t>(10000));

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

    Serial.printf("[Servo] Calibration updated (closed=%d, open=%d, defaultMs=%u)\n",
                  _closedAngle, _openAngle, _defaultDurationMs);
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
    _prefs.end();
}

void ServoController::saveCalibration() {
    _prefs.begin(PREFS_NAMESPACE, false);
    _prefs.putInt("closedAngle", _closedAngle);
    _prefs.putInt("openAngle", _openAngle);
    _prefs.putUShort("defaultMs", _defaultDurationMs);
    _prefs.end();
}
