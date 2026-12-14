#include <Drishti/handler/mission/internal.hpp>

using namespace mavsdk;

bool execute_divert(const Waypt& target, const std::stop_token& stop_token) {
    DaemonContext& ctx = get_context();
    std::cout << "[MissionDaemon] Divert to: " << target.lat_deg << ", " << target.lon_deg << "\n";

    transition_to(MissionState::DIVERTING);
    pause_mission(*ctx.mission);

    auto [break_point, goto_res] = goto_survivor(*ctx.action, *ctx.telemetry, target);
    if (goto_res != Action::Result::Success) {
        std::cerr << "[MissionDaemon] goto_survivor failed: " << goto_res << "\n";
        if (ctx.error_cb) ctx.error_cb("goto_survivor failed");

        resume_mission(*ctx.mission);
        transition_to(MissionState::SEARCHING);
        return false;
    }

    transition_to(MissionState::LOITERING);
    std::cout << "[MissionDaemon] Loitering for " << ctx.config.loiter_duration_s << "s...\n";

    int elapsed = 0;
    const auto loiter_ms = static_cast<int>(ctx.config.loiter_duration_s * 1000.0f);
    while (elapsed < loiter_ms && !stop_token.stop_requested()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        elapsed += 200;
    }

    if (stop_token.stop_requested()) return false;

    transition_to(MissionState::RETURNING);
    std::cout << "[MissionDaemon] Returning to breakpoint: " << break_point.lat_deg << ", " << break_point.lon_deg << "\n";
    Action::Result reto_res = reto_mission(*ctx.action, *ctx.telemetry, break_point);
    if (reto_res != Action::Result::Success) {
        std::cerr << "[MissionDaemon] reto_mission failed: " << reto_res << "\n";
    }

    std::cout << "[MissionDaemon] Resuming search sweep.\n";
    resume_mission(*ctx.mission);
    transition_to(MissionState::SEARCHING);

    return true;
}
