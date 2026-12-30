#pragma once

#include <Arduino.h>
#include "MotorController.h"
#include "TargetSelector.h"

class TargetFollower {
public:
    enum class State : uint8_t {
        NoTarget,
        TargetNearby,
        Following,
        Turning
    };

    explicit TargetFollower(MotorController& motor);

    State update(const TargetSelector::Target& target);
    void maintainPulse();
    float getTargetDetectionRangeCm() const;
    static const char* stateName(State state);

private:
    void startPulse(uint32_t durationMs);

    MotorController& _motor;
    uint32_t _pulseStartMs;
    uint32_t _pulseDurationMs;
    uint32_t _noTargetStartMs;
    bool _noTargetTimerActive;
    bool _extendedRangeActive;
    bool _pulseActive;
};
