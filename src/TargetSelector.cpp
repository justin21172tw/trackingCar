#include "TargetSelector.h"

namespace {

bool isValidTrackReading(
    const StandardizedTelemetry::Sensor& sensor,
    float maxDistanceCm
) {
    return sensor.status == StandardizedTelemetry::SensorStatus::Valid &&
        sensor.index < Config::UltrasonicArrayPins::SENSOR_COUNT &&
        sensor.distanceCm <= maxDistanceCm;
}

}

TargetSelector::TargetSelector() = default;

TargetSelector::Target TargetSelector::update(
    const StandardizedTelemetry::Sensor* sensors,
    uint8_t sensorCount,
    float maxDistanceCm
) {
    if (sensors == nullptr) {
        return {false, 0, 0.0f, 0.0f};
    }

    const uint8_t count = sensorCount < Config::UltrasonicArrayPins::SENSOR_COUNT
        ? sensorCount
        : Config::UltrasonicArrayPins::SENSOR_COUNT;

    Target nearest = {false, 0, 0.0f, 0.0f};
    for (uint8_t i = 0; i < count; ++i) {
        const StandardizedTelemetry::Sensor& sensor = sensors[i];
        if (isValidTrackReading(sensor, maxDistanceCm) &&
            (!nearest.found || sensor.distanceCm < nearest.distanceCm)) {
            nearest = {
                true,
                sensor.index,
                sensor.distanceCm,
                Config::UltrasonicArrayPins::SENSOR_ANGLES[sensor.index]
            };
        }
    }

    return nearest;
}
