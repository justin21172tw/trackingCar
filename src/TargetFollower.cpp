#include "TargetFollower.h"

#include <math.h>
#include "Config.h"

namespace {
// 對正門檻：車頭或車尾偏離目標方向超出此角度時，優先原地旋轉對正；
// 低於此值才切換為行駛模式，並以差速微調殘餘偏差。
// 可視實際場地調整，建議範圍：20°~45°
constexpr float ALIGN_THRESHOLD_DEG = 40.0f;

constexpr float MAX_DRIVE_TURN_ANGLE_DEG = 100.0f;
constexpr float TURN_ANGLE_GAIN = 1.173f;
constexpr float MIN_INNER_WHEEL_RATIO = 0.42f;
constexpr uint8_t SPIN_SPEED = static_cast<uint8_t>(
    Config::MotorParams::RATED_MAX_SPEED * 0.7f
);
constexpr uint8_t FORWARD_STRAIGHT_SPEED = static_cast<uint8_t>(
    Config::MotorParams::MAX_SPEED * 0.8f
);
constexpr uint8_t DIAGONAL_OUTER_SPEED = FORWARD_STRAIGHT_SPEED;
constexpr uint8_t REVERSE_SPEED = static_cast<uint8_t>(
    FORWARD_STRAIGHT_SPEED * Config::TrackingParams::REVERSE_SPEED_RATIO
);
constexpr uint32_t DRIVE_PULSE_MS = 233;
constexpr uint32_t FORWARD_PULSE_MS = 175;

float computeTurnRatio(float angleOffsetDeg) {
    const float effectiveAngle = angleOffsetDeg * TURN_ANGLE_GAIN;
    return constrain(
        1.0f - effectiveAngle / MAX_DRIVE_TURN_ANGLE_DEG,
        MIN_INNER_WHEEL_RATIO,
        1.0f
    );
}
}

TargetFollower::TargetFollower(MotorController& motor)
    : _motor(motor),
      _pulseStartMs(0),
      _pulseDurationMs(0),
      _noTargetStartMs(0),
      _noTargetTimerActive(false),
      _extendedRangeActive(false),
      _pulseActive(false) {
}

void TargetFollower::startPulse(uint32_t durationMs) {
    _pulseStartMs = millis();
    _pulseDurationMs = durationMs;
    _pulseActive = true;
}

float TargetFollower::getTargetDetectionRangeCm() const {
    const bool searchDelayElapsed =
        _noTargetTimerActive &&
        millis() - _noTargetStartMs >=
            Config::TrackingParams::NO_TARGET_SEARCH_DELAY_MS;
    return (_extendedRangeActive || searchDelayElapsed)
        ? Config::TrackingParams::MAX_TRACK_DISTANCE_CM +
              Config::TrackingParams::SEARCH_DISTANCE_EXTENSION_CM
        : Config::TrackingParams::MAX_TRACK_DISTANCE_CM;
}

TargetFollower::State TargetFollower::update(
    const TargetSelector::Target& target
) {
    if (!target.found) {
        _extendedRangeActive = false;
        const uint32_t now = millis();
        if (!_noTargetTimerActive) {
            _noTargetStartMs = now;
            _noTargetTimerActive = true;
        }

        if (now - _noTargetStartMs <
            Config::TrackingParams::NO_TARGET_SEARCH_DELAY_MS) {
            _motor.stop();
            _pulseActive = false;
            return State::NoTarget;
        }

        _motor.spinRight(SPIN_SPEED);
        startPulse(DRIVE_PULSE_MS);
        return State::Turning;
    }

    _noTargetTimerActive = false;
    _extendedRangeActive =
        target.distanceCm > Config::TrackingParams::MAX_TRACK_DISTANCE_CM;
    const float angleMagnitude = fabsf(target.directionDeg);

    // ── 決定以車頭或車尾朝向目標 ────────────────────────────────────
    // 前半圓（|angle| ≤ 90°）→ 車頭朝目標前進
    // 後半圓（|angle| >  90°）→ 車尾朝目標後退
    const bool useRear = (angleMagnitude > 90.0f);

    // 對正誤差：所選端（前/後）距目標方向的角度差（恆 ≥ 0）
    const float alignError = useRear ? (180.0f - angleMagnitude) : angleMagnitude;

    // ── 旋轉方向 ────────────────────────────────────────────────────
    // 車頭對正：目標偏右(+) → 右旋，目標偏左(-) → 左旋
    // 車尾對正：目標偏右(+) → 左旋，目標偏左(-) → 右旋
    //   理由：車尾在 180° 方向，把車尾轉向右側目標需要整車左旋
    const bool spinRight = useRear
        ? (target.directionDeg < 0.0f)
        : (target.directionDeg > 0.0f);

    // ── 目標過近：退開 ───────────────────────────────────────────────
    if (target.distanceCm < Config::TrackingParams::TARGET_DISTANCE_CM) {
        if (alignError >= ALIGN_THRESHOLD_DEG) {
            // 未對正：旋轉對正優先，避免以斜角衝撞
            spinRight ? _motor.spinRight(SPIN_SPEED) : _motor.spinLeft(SPIN_SPEED);
            startPulse(DRIVE_PULSE_MS);
            return State::Turning;
        }
        // 已對正且過近：沿對正軸退開
        useRear
            ? _motor.forward(REVERSE_SPEED)
            : _motor.backward(REVERSE_SPEED);
        startPulse(DRIVE_PULSE_MS);
        return State::Following;
    }

    // ── 緩衝帶：停車 ─────────────────────────────────────────────────
    if (target.distanceCm <=
        Config::TrackingParams::TARGET_DISTANCE_CM +
            Config::TrackingParams::TARGET_DEADBAND_CM) {
        _motor.stop();
        _pulseActive = false;
        return State::TargetNearby;
    }

    // ── 追蹤：未對正先旋轉，對正後行駛 ──────────────────────────────
    if (alignError >= ALIGN_THRESHOLD_DEG) {
        // 偏差過大：原地旋轉對正
        spinRight ? _motor.spinRight(SPIN_SPEED) : _motor.spinLeft(SPIN_SPEED);
        startPulse(DRIVE_PULSE_MS);
        return State::Turning;
    }

    // 已對正：行駛並以差速修正殘餘偏差
    const float turnRatio = computeTurnRatio(alignError);
    if (useRear) {
        // 車尾朝目標 → 後退（依目標在左/右微調差速保持對正）
        if (target.directionDeg > 0.0f) {
            _motor.backwardRight(REVERSE_SPEED, turnRatio);
        } else if (target.directionDeg < 0.0f) {
            _motor.backwardLeft(REVERSE_SPEED, turnRatio);
        } else {
            _motor.backward(REVERSE_SPEED);
        }
    } else {
        // 車頭朝目標 → 前進（依目標在左/右微調差速保持對正）
        if (target.directionDeg > 0.0f) {
            _motor.turnRight(DIAGONAL_OUTER_SPEED, turnRatio);
        } else if (target.directionDeg < 0.0f) {
            _motor.turnLeft(DIAGONAL_OUTER_SPEED, turnRatio);
        } else {
            _motor.forward(FORWARD_STRAIGHT_SPEED);
        }
    }
    startPulse(useRear ? DRIVE_PULSE_MS : FORWARD_PULSE_MS);
    return State::Following;
}

void TargetFollower::maintainPulse() {
    if (_pulseActive &&
        (millis() - _pulseStartMs >= _pulseDurationMs)) {
        _motor.stop();
        _pulseActive = false;
    }
}

const char* TargetFollower::stateName(State state) {
    switch (state) {
        case State::NoTarget:
            return "no_target";
        case State::TargetNearby:
            return "target_nearby";
        case State::Following:
            return "following";
        case State::Turning:
            return "turning";
    }
    return "no_target";
}
