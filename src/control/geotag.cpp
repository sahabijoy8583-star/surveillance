#include <Drishti/control/geotag.hpp>
#define ACCEPT_RADIUS 2.0f

static Action::Result goto_location(Action& action, Telemetry& telemetry, const Waypt& waypt) {
    Action::Result goto_result = action.goto_location(
        waypt.lat_deg,
        waypt.lon_deg,
        waypt.rel_alt, // abs_alt_m
        NAN
    );
    if (goto_result != Action::Result::Success) return goto_result;

    while(true) {
        Telemetry::Position curr_pos = telemetry.position();
        Waypt curr_waypt = {
            .lat_deg = curr_pos.latitude_deg,
            .lon_deg = curr_pos.longitude_deg,
            .rel_alt = static_cast<float>(curr_pos.absolute_altitude_m), // abs_alt_m
        };

        if (dist_waypt(waypt, curr_waypt) <= static_cast<double>(ACCEPT_RADIUS)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    return Action::Result::Success;
}

std::pair<Waypt, Action::Result> goto_survivor(Action& action, Telemetry& telemetry, const Waypt& location) {
    std::cout << "goto_survivor: fetching break point\n";
    Telemetry::Position break_pos = telemetry.position();
    Waypt break_point = {
        .lat_deg = break_pos.latitude_deg,
        .lon_deg = break_pos.longitude_deg,
        .rel_alt = static_cast<float>(break_pos.absolute_altitude_m) // abs_alt_m
    };

    std::cout << "goto_survivor: going to survivor coords\n";
    Action::Result goto_result = goto_location(action, telemetry, location);
    if (goto_result != Action::Result::Success) {
        std::cerr << "goto_survivor: survivor goto failed\n";
        return {break_point, goto_result};
    }

    std::cout << "goto_survivor: holding position\n";
    Action::Result hold_result = action.hold();
    if (hold_result != Action::Result::Success) {
        std::cerr << "goto_survivor: position hold failed\n";
        return {break_point, hold_result};
    }

    return {break_point, Action::Result::Success};
}

Action::Result reto_mission(Action& action, Telemetry& telemetry, const Waypt& break_point) {
    std::cout << "reto_mission: returning to break point\n";
    Action::Result reto_result = goto_location(action, telemetry, break_point);
    if (reto_result != Action::Result::Success) {
        std::cerr << "reto_mission: mission return failed\n";
        return reto_result;
    }

    return Action::Result::Success;
}
