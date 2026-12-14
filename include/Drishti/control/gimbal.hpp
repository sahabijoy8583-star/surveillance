#pragma once

#include <iostream>
#include <tuple>

#include <plugins/gimbal/gimbal.hpp>
#include <plugins/telemetry/telemetry.hpp>

using namespace mavsdk;

struct Camera {
    int32_t cam_id;
    Gimbal::EulerAngle euler_deg;

    Gimbal::GimbalMode cam_mode;
    bool in_control;
};

Gimbal::Result lock_position(const Gimbal& gimbal, Camera& camera);
Gimbal::EulerAngle get_cam_pos(const Gimbal& gimbal, Camera& camera);
Gimbal::Result release_cam(const Gimbal& gimbal, Camera& camera);
