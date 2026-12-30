#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>

enum class ServoState : uint8_t {
    IDLE = 0,
    OPENING,
    HOLDING,
    CLOSING
};

class ServoController {
public:
    void begin();
    void update();

    bool triggerFeed(uint16_t durationMs, const char* source = "Manual", uint8_t swings = 0);
    bool testSwing(int closedAngle, int openAngle, uint16_t durationMs, uint8_t swings = 0);
    bool isBusy() const;

    int getClosedAngle() const;
    int getOpenAngle() const;
    uint16_t getDefaultDurationMs() const;
    uint8_t getDefaultSwings() const;
    void setCalibration(int closedAngle, int openAngle, uint16_t defaultDurationMs, uint8_t defaultSwings = 0);

    const char* getStateString() const;
    bool consumeStateChanged();

private:
    bool startCycle(int closedAngle, int openAngle, uint16_t durationMs, uint8_t swings);
    void setState(ServoState nextState);
    void loadCalibration();
    void saveCalibration();

    Servo _servo;
    Preferences _prefs;

    ServoState _state = ServoState::IDLE;
    bool _stateChanged = false;

    int _closedAngle = 0;
    int _openAngle = 135;
    uint16_t _defaultDurationMs = 600;
    uint8_t _defaultSwings = 2;

    int _activeClosedAngle = 0;
    int _activeOpenAngle = 135;

    int _currentAngle = 0;
    uint16_t _activeDurationMs = 600;
    uint8_t _targetSwings = 2;
    uint8_t _completedSwings = 0;
    unsigned long _stateStartMs = 0;
    unsigned long _closedAtMs = 0;
};
