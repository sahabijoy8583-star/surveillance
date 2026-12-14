#pragma once

#include <string>
#include <vector>
#include <iostream>

#include <plugins/telemetry/telemetry.hpp>

typedef bool Status;
using namespace mavsdk;

struct SensorStatus {
    Status gyroscope{false};
    Status accelerometer{false};
    Status magnetometer{false};
};

struct PositionStatus {
    Status local{false};
    Status global{false};
    Status home{false};
};

typedef Status ArmStatus;

SensorStatus check_sensor(const Telemetry::Health& health);
PositionStatus check_position(const Telemetry::Health& health);
ArmStatus check_armable(const Telemetry::Health& health);
Telemetry::Health check_health(const Telemetry& telemetry);
