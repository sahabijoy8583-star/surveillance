#include <Drishti/utility/euler.hpp>

static inline float deg_to_rad(float deg) { return deg * static_cast<float>(M_PI) / 180.0f; }
static inline float rad_to_deg(float rad) { return rad * 180.0f / static_cast<float>(M_PI); }

double refine_intersection_linear(double s1, double h1, double s2, double h2) {
    return s1 + (s2 - s1) * (h1 / (h1 - h2));
}

static Eigen::Matrix3f euler_to_matrix(float roll_deg, float pitch_deg, float yaw_deg) {
    return (Eigen::AngleAxisf(deg_to_rad(yaw_deg),   Eigen::Vector3f::UnitZ()) *
            Eigen::AngleAxisf(deg_to_rad(pitch_deg), Eigen::Vector3f::UnitY()) *
            Eigen::AngleAxisf(deg_to_rad(roll_deg),  Eigen::Vector3f::UnitX())).toRotationMatrix();
}

static Gimbal::EulerAngle matrix_to_euler(const Eigen::Matrix3f& Rotate) {
    Gimbal::EulerAngle out;

    float sin_p = std::clamp(-Rotate(2, 0), -1.0f, 1.0f);
    out.pitch_deg = rad_to_deg(std::asin(sin_p));
    out.roll_deg  = rad_to_deg(std::atan2(Rotate(2, 1), Rotate(2, 2)));
    out.yaw_deg   = rad_to_deg(std::atan2(Rotate(1, 0), Rotate(0, 0)));

    return out;
}

Gimbal::EulerAngle make_euler(float roll, float pitch, float yaw) {
    return Gimbal::EulerAngle{
        .roll_deg = roll,
        .pitch_deg = pitch,
        .yaw_deg = yaw
    };
}

Gimbal::EulerAngle euler_north_to_forward(const Gimbal::EulerAngle& north_eulr, const Telemetry& telemetry) {
    const auto drone_att = telemetry.attitude_euler();

    Eigen::Matrix3f drone = euler_to_matrix(drone_att.roll_deg, drone_att.pitch_deg, drone_att.yaw_deg);
    Eigen::Matrix3f gimbal_earth = euler_to_matrix(north_eulr.roll_deg, north_eulr.pitch_deg, north_eulr.yaw_deg);
    Eigen::Matrix3f forward = drone.transpose() * gimbal_earth;

    return matrix_to_euler(forward);
}

Gimbal::EulerAngle euler_forward_to_north(const Gimbal::EulerAngle& forward_eulr, const Telemetry& telemetry) {
    const auto drone_att = telemetry.attitude_euler();

    Eigen::Matrix3f drone = euler_to_matrix(drone_att.roll_deg, drone_att.pitch_deg, drone_att.yaw_deg);
    Eigen::Matrix3f gimbal_forward = euler_to_matrix(forward_eulr.roll_deg, forward_eulr.pitch_deg, forward_eulr.yaw_deg);
    Eigen::Matrix3f earth = drone * gimbal_forward;

    return matrix_to_euler(earth);
}

Eigen::Vector3f bbox_to_gimbal_ray(const BoundingBox& bbox, const CamParams& cam = CamParams{}) {
    float u = (bbox.xmin + bbox.xmax) * 0.5f;
    float v = bbox.ymax;

    float cx = cam.img_width * 0.5f;
    float cy = cam.img_height * 0.5f;
    float fx = cx / std::tan(deg_to_rad(cam.hfov_deg * 0.5f));
    float fy = cy / std::tan(deg_to_rad(cam.vfov_deg * 0.5f));

    Eigen::Vector3f ray_cam((u - cx) / fx, (v - cy) / fy, 1.0f);

    Eigen::Matrix3f R_cam_to_gimbal;
    R_cam_to_gimbal << 0.0f, 0.0f, 1.0f,
                       1.0f, 0.0f, 0.0f,
                       0.0f, 1.0f, 0.0f;

    return (R_cam_to_gimbal * ray_cam).normalized();
}

std::optional<Eigen::Vector3f> gimbal_to_ned_ray(
    const Eigen::Vector3f& ray_gimbal, const Gimbal::EulerAngle& forward_gimbal, const Telemetry& telemetry
) {
    Gimbal::EulerAngle earth_euler = euler_forward_to_north(forward_gimbal, telemetry);
    Eigen::Matrix3f R_earth = euler_to_matrix(earth_euler.roll_deg, earth_euler.pitch_deg, earth_euler.yaw_deg);

    Eigen::Vector3f dir_ned = (R_earth * ray_gimbal).normalized();

    if (dir_ned.z() <= 1e-4f) return std::nullopt;
    return dir_ned;
}
