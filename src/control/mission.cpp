#include <Drishti/control/mission.hpp>

using namespace mavsdk;

static Mission::MissionItem create_mission_item(const Waypt& waypt) {
    Mission::MissionItem mission_item{};
    mission_item.latitude_deg = waypt.lat_deg;
    mission_item.longitude_deg = waypt.lon_deg;
    mission_item.relative_altitude_m = waypt.rel_alt;

    // mission_item.speed_m_s = 8.0f;
    mission_item.is_fly_through = !waypt.is_hold;
    mission_item.loiter_time_s = waypt.is_hold ? waypt.hold_time : 0.0f;

    mission_item.yaw_deg = NAN;
    mission_item.acceptance_radius_m = 2.0f;
    mission_item.camera_action = Mission::MissionItem::CameraAction::None;

    return mission_item;
}

Mission::MissionPlan create_mission_plan(const std::vector<Waypt>& waypts) {
    Mission::MissionPlan flight_plan{};
    flight_plan.mission_items.reserve(waypts.size());

    for (const Waypt& waypt : waypts) {
        Mission::MissionItem new_item = create_mission_item(waypt);
        flight_plan.mission_items.push_back(new_item);
    }

    return flight_plan;
}

static Mission::Result start_mission(Mission& mission, const char* caller) {
    std::cout << caller << "_mission: starting mission...\n";
    const Mission::Result start_result = mission.start_mission();
    if (start_result != Mission::Result::Success) {
        std::cerr << caller << "_mission: mission start failed\n";
        return start_result;
    }

    return Mission::Result::Success;
}

Mission::Result init_mission(Mission& mission, Action& action, const Mission::MissionPlan& mission_plan) {
    std::cout << "init_mission: uploading mission...\n";
    const Mission::Result upload_result = mission.upload_mission(mission_plan);
    if (upload_result != Mission::Result::Success) {
        std::cerr << "init_mission: mission upload failed\n";
        return upload_result;
    }

    std::cout << "init_mission: arming vehicle...\n";
    Action::Result arm_res = action.arm();
    if (arm_res != Action::Result::Success) {
        std::cerr << "init_mission: arm failed: " << arm_res << "\n";
        return Mission::Result::Error;
    }

    return start_mission(mission, "start");
}

Mission::Result pause_mission(Mission& mission) {
    std::cout << "pause_mission: pausing mission...\n";
    const Mission::Result pause_result = mission.pause_mission();
    if (pause_result != Mission::Result::Success) {
        std::cerr << "pause_mission: mission pause failed\n";
        return pause_result;
    }

    return Mission::Result::Success;
}

Mission::Result resume_mission(Mission& mission) {
    return start_mission(mission, "resume");
}
