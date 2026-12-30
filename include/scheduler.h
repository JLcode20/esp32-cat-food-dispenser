#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <stdint.h>
#include <vector>

class ServoController;

struct FeedSchedule {
    uint8_t id;
    uint8_t hour;
    uint8_t minute;
    uint16_t durationMs;
    bool enabled;
};

struct FeedEvent {
    char timestamp[24];
    char source[16];
    uint16_t durationMs;
};

class Scheduler {
public:
    void begin(ServoController* servo);
    void update();

    bool setTimeFromPhone(int64_t epochSec, int32_t tzOffsetSec);
    bool getFormattedTime(char* buf, size_t len) const;
    bool getShortTimestamp(char* buf, size_t len) const;
    bool isTimeSynced() const;
    int64_t getCurrentEpoch() const;
    int32_t getTzOffsetSec() const;
    String getNextScheduleLabel() const;

    const std::vector<FeedSchedule>& getSchedules() const;
    int addSchedule(uint8_t hour, uint8_t minute, uint16_t durationMs);
    bool deleteSchedule(uint8_t id);
    bool toggleSchedule(uint8_t id, bool enabled);

    const std::vector<FeedEvent>& getHistory() const;
    void recordEvent(const char* source, uint16_t durationMs);
    bool consumeHistoryChanged();

private:
    void applyTimezone(int32_t tzOffsetSec) const;
    bool getLocalTm(struct tm& timeinfo) const;
    void loadSchedules();
    void saveSchedules();

    ServoController* _servo = nullptr;
    Preferences _prefs;
    std::vector<FeedSchedule> _schedules;
    std::vector<FeedEvent> _history;

    uint8_t _nextId = 1;
    int32_t _lastCheckedMinuteKey = -1;
    int32_t _tzOffsetSec = 28800;
    bool _timeSynced = false;
    bool _historyChanged = false;
};
