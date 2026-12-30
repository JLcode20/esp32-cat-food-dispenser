#include "scheduler.h"
#include "servo_controller.h"
#include "config.h"

#include <stdlib.h>
#include <sys/time.h>
#include <time.h>

namespace {
constexpr const char* SCHED_PREFS_NAMESPACE = "catsched";
constexpr int64_t MIN_VALID_EPOCH_SEC = 1704067200LL; // 2024-01-01 00:00:00 UTC
constexpr int32_t MIN_TZ_OFFSET_SEC = -43200;       // UTC-12
constexpr int32_t MAX_TZ_OFFSET_SEC = 50400;        // UTC+14
constexpr int32_t DEFAULT_TZ_OFFSET_SEC = 28800;    // UTC+8
}

void Scheduler::begin(ServoController* servo) {
    _servo = servo;
    _timeSynced = false;
    _historyChanged = false;
    _lastCheckedMinuteKey = -1;

    loadSchedules();
    applyTimezone(_tzOffsetSec);

    Serial.printf("[Scheduler] Initialized with %u schedule(s), tzOffset=%ld s\n",
                  static_cast<unsigned>(_schedules.size()),
                  static_cast<long>(_tzOffsetSec));
}

void Scheduler::update() {
    struct tm timeinfo{};
    if (!getLocalTm(timeinfo) || (timeinfo.tm_year + 1900) < 2024) {
        return;
    }

    int32_t minuteKey = ((timeinfo.tm_year + 1900) * 525600) +
                        (timeinfo.tm_yday * 1440) +
                        (timeinfo.tm_hour * 60) +
                        timeinfo.tm_min;

    if (minuteKey == _lastCheckedMinuteKey) {
        return;
    }
    _lastCheckedMinuteKey = minuteKey;

    for (const auto& sched : _schedules) {
        if (sched.enabled &&
            sched.hour == static_cast<uint8_t>(timeinfo.tm_hour) &&
            sched.minute == static_cast<uint8_t>(timeinfo.tm_min)) {
            Serial.printf("[Scheduler] Triggering schedule #%u (%02u:%02u, %ums)\n",
                          sched.id, sched.hour, sched.minute, sched.durationMs);
            if (_servo && _servo->triggerFeed(sched.durationMs, "Schedule")) {
                recordEvent("Schedule", sched.durationMs);
            }
            break;
        }
    }
}

bool Scheduler::setTimeFromPhone(int64_t epochSec, int32_t tzOffsetSec) {
    if (epochSec < MIN_VALID_EPOCH_SEC ||
        tzOffsetSec < MIN_TZ_OFFSET_SEC ||
        tzOffsetSec > MAX_TZ_OFFSET_SEC) {
        Serial.printf("[Scheduler] Invalid time sync payload (epoch=%lld, tz=%ld)\n",
                      static_cast<long long>(epochSec),
                      static_cast<long>(tzOffsetSec));
        return false;
    }

    applyTimezone(tzOffsetSec);

    struct timeval tv{};
    tv.tv_sec = static_cast<time_t>(epochSec);
    tv.tv_usec = 0;
    if (settimeofday(&tv, nullptr) != 0) {
        Serial.println("[Scheduler] settimeofday failed");
        return false;
    }

    _tzOffsetSec = tzOffsetSec;
    _prefs.begin(SCHED_PREFS_NAMESPACE, false);
    _prefs.putInt("tzOffset", _tzOffsetSec);
    _prefs.end();

    _timeSynced = true;
    _lastCheckedMinuteKey = -1;

    char formatted[24];
    getFormattedTime(formatted, sizeof(formatted));
    Serial.printf("[Scheduler] Time synced from phone: %s (tzOffset=%ld s)\n",
                  formatted, static_cast<long>(_tzOffsetSec));
    return true;
}

bool Scheduler::isTimeSynced() const {
    return _timeSynced;
}

int64_t Scheduler::getCurrentEpoch() const {
    if (!_timeSynced) {
        return 0;
    }
    return static_cast<int64_t>(time(nullptr));
}

int32_t Scheduler::getTzOffsetSec() const {
    return _tzOffsetSec;
}

bool Scheduler::getFormattedTime(char* buf, size_t len) const {
    if (!buf || len == 0) {
        return false;
    }

    struct tm timeinfo{};
    if (getLocalTm(timeinfo)) {
        snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02d",
                 timeinfo.tm_year + 1900,
                 timeinfo.tm_mon + 1,
                 timeinfo.tm_mday,
                 timeinfo.tm_hour,
                 timeinfo.tm_min,
                 timeinfo.tm_sec);
        return true;
    }

    snprintf(buf, len, "Not synced");
    return false;
}

bool Scheduler::getShortTimestamp(char* buf, size_t len) const {
    if (!buf || len == 0) {
        return false;
    }

    struct tm timeinfo{};
    if (getLocalTm(timeinfo)) {
        snprintf(buf, len, "%02d-%02d %02d:%02d:%02d",
                 timeinfo.tm_mon + 1,
                 timeinfo.tm_mday,
                 timeinfo.tm_hour,
                 timeinfo.tm_min,
                 timeinfo.tm_sec);
        return true;
    }

    snprintf(buf, len, "Not synced");
    return false;
}

String Scheduler::getNextScheduleLabel() const {
    int earliestMin = 24 * 60;
    for (const auto& sched : _schedules) {
        if (!sched.enabled) {
            continue;
        }
        int schedMin = static_cast<int>(sched.hour) * 60 + static_cast<int>(sched.minute);
        if (schedMin < earliestMin) {
            earliestMin = schedMin;
        }
    }

    if (earliestMin >= 24 * 60) {
        return String("None");
    }

    int targetMin = earliestMin;
    struct tm timeinfo{};
    if (getLocalTm(timeinfo)) {
        int nowMin = timeinfo.tm_hour * 60 + timeinfo.tm_min;
        int bestAfterMin = 24 * 60;
        for (const auto& sched : _schedules) {
            if (!sched.enabled) {
                continue;
            }
            int schedMin = static_cast<int>(sched.hour) * 60 + static_cast<int>(sched.minute);
            if (schedMin > nowMin && schedMin < bestAfterMin) {
                bestAfterMin = schedMin;
            }
        }
        if (bestAfterMin < 24 * 60) {
            targetMin = bestAfterMin;
        }
    }

    char label[8];
    snprintf(label, sizeof(label), "%02d:%02d", targetMin / 60, targetMin % 60);
    return String(label);
}

const std::vector<FeedSchedule>& Scheduler::getSchedules() const {
    return _schedules;
}

int Scheduler::addSchedule(uint8_t hour, uint8_t minute, uint16_t durationMs) {
    if (hour >= 24 || minute >= 60 || _schedules.size() >= MAX_SCHEDULES) {
        return -1;
    }

    uint16_t effectiveDuration = durationMs;
    if (effectiveDuration == 0) {
        effectiveDuration = _servo ? _servo->getDefaultDurationMs() : DEFAULT_OPEN_MS;
    }
    effectiveDuration = constrain(effectiveDuration, static_cast<uint16_t>(100), static_cast<uint16_t>(10000));

    // Ensure unique non-zero ID
    uint8_t candidateId = _nextId;
    for (size_t tries = 0; tries < 255; ++tries) {
        if (candidateId == 0) {
            candidateId = 1;
        }
        bool collision = false;
        for (const auto& s : _schedules) {
            if (s.id == candidateId) {
                collision = true;
                break;
            }
        }
        if (!collision) {
            break;
        }
        ++candidateId;
    }
    _nextId = static_cast<uint8_t>(candidateId + 1);
    if (_nextId == 0) {
        _nextId = 1;
    }

    FeedSchedule sched{};
    sched.id = candidateId;
    sched.hour = hour;
    sched.minute = minute;
    sched.durationMs = effectiveDuration;
    sched.enabled = true;

    _schedules.push_back(sched);
    saveSchedules();

    Serial.printf("[Scheduler] Added schedule #%u at %02u:%02u (%ums)\n",
                  sched.id, sched.hour, sched.minute, sched.durationMs);
    return sched.id;
}

bool Scheduler::deleteSchedule(uint8_t id) {
    for (auto it = _schedules.begin(); it != _schedules.end(); ++it) {
        if (it->id == id) {
            _schedules.erase(it);
            saveSchedules();
            Serial.printf("[Scheduler] Deleted schedule #%u\n", id);
            return true;
        }
    }
    return false;
}

bool Scheduler::toggleSchedule(uint8_t id, bool enabled) {
    for (auto& sched : _schedules) {
        if (sched.id == id) {
            sched.enabled = enabled;
            saveSchedules();
            Serial.printf("[Scheduler] Schedule #%u %s\n", id, enabled ? "enabled" : "disabled");
            return true;
        }
    }
    return false;
}

const std::vector<FeedEvent>& Scheduler::getHistory() const {
    return _history;
}

void Scheduler::recordEvent(const char* source, uint16_t durationMs) {
    FeedEvent event{};
    getShortTimestamp(event.timestamp, sizeof(event.timestamp));

    if (source && source[0] != '\0') {
        strncpy(event.source, source, sizeof(event.source) - 1);
        event.source[sizeof(event.source) - 1] = '\0';
    } else {
        strncpy(event.source, "Manual", sizeof(event.source) - 1);
        event.source[sizeof(event.source) - 1] = '\0';
    }

    event.durationMs = durationMs;

    _history.insert(_history.begin(), event);
    if (_history.size() > MAX_HISTORY) {
        _history.pop_back();
    }
    _historyChanged = true;
}

bool Scheduler::consumeHistoryChanged() {
    bool changed = _historyChanged;
    _historyChanged = false;
    return changed;
}

void Scheduler::applyTimezone(int32_t tzOffsetSec) const {
    // POSIX TZ sign is inverted relative to UTC offset: UTC+8 => "UTC-08:00:00"
    char sign = (tzOffsetSec >= 0) ? '-' : '+';
    int32_t absOffset = (tzOffsetSec >= 0) ? tzOffsetSec : -tzOffsetSec;
    int hh = static_cast<int>(absOffset / 3600);
    int mm = static_cast<int>((absOffset % 3600) / 60);
    int ss = static_cast<int>(absOffset % 60);

    char tzBuf[24];
    snprintf(tzBuf, sizeof(tzBuf), "UTC%c%02d:%02d:%02d", sign, hh, mm, ss);
    setenv("TZ", tzBuf, 1);
    tzset();
}

bool Scheduler::getLocalTm(struct tm& timeinfo) const {
    if (!_timeSynced) {
        return false;
    }
    time_t now = time(nullptr);
    return localtime_r(&now, &timeinfo) != nullptr;
}

void Scheduler::loadSchedules() {
    _schedules.clear();
    _prefs.begin(SCHED_PREFS_NAMESPACE, true);
    uint8_t count = _prefs.getUChar("count", 0);
    _nextId = _prefs.getUChar("nextId", 1);
    if (_nextId == 0) {
        _nextId = 1;
    }

    int32_t storedTz = _prefs.getInt("tzOffset", DEFAULT_TZ_OFFSET_SEC);
    if (storedTz < MIN_TZ_OFFSET_SEC || storedTz > MAX_TZ_OFFSET_SEC) {
        storedTz = DEFAULT_TZ_OFFSET_SEC;
    }
    _tzOffsetSec = storedTz;

    if (count > MAX_SCHEDULES) {
        count = MAX_SCHEDULES;
    }

    if (count > 0) {
        size_t expectedBytes = count * sizeof(FeedSchedule);
        if (_prefs.getBytesLength("data") == expectedBytes) {
            _schedules.resize(count);
            _prefs.getBytes("data", _schedules.data(), expectedBytes);
        }
    }
    _prefs.end();
}

void Scheduler::saveSchedules() {
    _prefs.begin(SCHED_PREFS_NAMESPACE, false);
    uint8_t count = static_cast<uint8_t>(min(_schedules.size(), MAX_SCHEDULES));
    _prefs.putUChar("count", count);
    _prefs.putUChar("nextId", _nextId);
    if (count > 0) {
        _prefs.putBytes("data", _schedules.data(), count * sizeof(FeedSchedule));
    } else {
        _prefs.remove("data");
    }
    _prefs.end();
}
