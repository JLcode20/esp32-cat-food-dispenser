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

    bool triggerFeed(uint16_t durationMs, const char* source = "Manual");
    bool testSwing(int closedAngle, int openAngle, uint16_t durationMs);
    bool isBusy() const;

    int getClosedAngle() const;
    int getOpenAngle() const;
    uint16_t getDefaultDurationMs() const;
    void setCalibration(int closedAngle, int openAngle, uint16_t defaultDurationMs);

    const char* getStateString() const;
    bool consumeStateChanged();

private:
    bool startCycle(int closedAngle, int openAngle, uint16_t durationMs, bool snapToClosed);
    bool stepToward(int targetAngle);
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

    int _activeClosedAngle = 0;
    int _activeOpenAngle = 135;

    int _currentAngle = 0;
    uint16_t _activeDurationMs = 600;
    unsigned long _stateStartMs = 0;
    unsigned long _lastStepMs = 0;
    unsigned long _closedAtMs = 0;
    bool _jiggleDone = false;
};
