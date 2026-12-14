#include <Drishti/control/gimbal.hpp>

Gimbal::Result lock_position(const Gimbal& gimbal, Camera& camera) {
    std::cout << "lock_position: taking gimbal control....\n";
    Gimbal::Result ctrl_res = gimbal.take_control(camera.cam_id, Gimbal::ControlMode::Primary);
    if (ctrl_res != Gimbal::Result::Success) {
        std::cerr << "lock_position: take gimbal control failed\n";
        return ctrl_res;
    }
    camera.in_control = true;

    std::cout << "lock_position: setting camera angles....\n";
    Gimbal::Result pos_res = gimbal.set_angles(
        camera.cam_id,
        camera.euler_deg.roll_deg,
        camera.euler_deg.pitch_deg,
        camera.euler_deg.yaw_deg,
        camera.cam_mode, Gimbal::SendMode::Once
    );

    if (pos_res != Gimbal::Result::Success) {
        std::cerr << "lock_position: set camera angles failed\n";
        return pos_res;
    }

    return Gimbal::Result::Success;
}

Gimbal::EulerAngle get_cam_pos(const Gimbal& gimbal, Camera& camera) {
    Gimbal::Result att_res;
    Gimbal::Attitude att;

    std::cout << "get_cam_pos: getting camera attitude....\n";
    std::tie(att_res, att) = gimbal.get_attitude(camera.cam_id);
    if(att_res != Gimbal::Result::Success) {
        std::cerr << "get_cam_pos: get camera attitude failed\n";
        return {};
    }

    return att.euler_angle_forward; // rel_yaw
}

Gimbal::Result release_cam(const Gimbal& gimbal, Camera& camera) {
    std::cout << "release_cam: releasing gimbal control....\n";
    Gimbal::Result rels_res = gimbal.release_control(camera.cam_id);
    if (rels_res != Gimbal::Result::Success) {
        std::cerr << "release_cam: release gimbal control failed\n";
        return rels_res;
    }

    camera.in_control = false;
    return Gimbal::Result::Success;
}
