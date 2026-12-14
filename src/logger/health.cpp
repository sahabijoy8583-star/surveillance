#include <Drishti/logger/health.hpp>

SensorStatus check_sensor(const Telemetry::Health& health) {
    SensorStatus status = {
        .gyroscope = health.is_gyrometer_calibration_ok,
        .accelerometer = health.is_accelerometer_calibration_ok,
        .magnetometer = health.is_magnetometer_calibration_ok,
    };

    return status;
}

PositionStatus check_position(const Telemetry::Health& health) {
    PositionStatus status = {
        .local = health.is_local_position_ok,
        .global = health.is_global_position_ok,
        .home = health.is_home_position_ok,
    };

    return status;
}

ArmStatus check_armable(const Telemetry::Health& health) {
    ArmStatus status = health.is_armable;
    return status;
}

Telemetry::Health check_health(const Telemetry& telemetry) {
    Telemetry::Health health = telemetry.health();
    return health;
}
