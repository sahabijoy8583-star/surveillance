#pragma once

#include <optional>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

#include <eigen3/Eigen/src/Core/Matrix.h>
#include <plugins/gimbal/gimbal.hpp>
#include <plugins/telemetry/telemetry.hpp>

using namespace mavsdk;

struct BoundingBox {
    float xmin;
    float ymin;
    float xmax;
    float ymax;
};

struct CamParams {
    int img_width   = 3840;
    int img_height  = 2160;
    float hfov_deg  = 81.0f;
    float vfov_deg  = 63.0f;
};

Gimbal::EulerAngle make_euler(float roll, float pitch, float yaw);
Gimbal::EulerAngle euler_north_to_forward(const Gimbal::EulerAngle& north_eulr, const Telemetry& telemetry);
Gimbal::EulerAngle euler_forward_to_north(const Gimbal::EulerAngle& forward_eulr, const Telemetry& telemetry);

double refine_intersection_linear(double s1, double h1, double s2, double h2);
Eigen::Vector3f bbox_to_gimbal_ray(const BoundingBox& bbox, const CamParams& cam);
std::optional<Eigen::Vector3f> gimbal_to_ned_ray(
    const Eigen::Vector3f& ray_gimbal, const Gimbal::EulerAngle& forward_gimbal, const Telemetry& telemetry
);
