#include <Drishti/handler/mission/internal.hpp>

using namespace mavsdk;

bool start_mission_daemon(std::shared_ptr<System> system, const MissionConfig& config) {
    auto& ctx = get_context();
    {
        std::lock_guard<std::mutex> lk(ctx.state_mutex);
        if (ctx.current_state != MissionState::IDLE) {
            std::cerr << "[MissionDaemon] Cannot start: not in IDLE state.\n";
            return false;
        }
    }

    ctx.system = std::move(system);
    ctx.action = std::make_unique<Action>(ctx.system);
    ctx.telemetry = std::make_unique<Telemetry>(ctx.system);
    ctx.mission = std::make_unique<Mission>(ctx.system);
    ctx.geofence = std::make_unique<Geofence>(ctx.system);
    ctx.config = config;

    ctx.worker_thread = std::jthread([](std::stop_token st) {
        mission_thread_loop(st);
    });
    return true;
}

bool pause_mission_daemon() {
    if (get_mission_state() != MissionState::SEARCHING) return false;
    post_command({MissionCommandType::PAUSE, std::nullopt});
    return true;
}

bool resume_mission_daemon() {
    if (get_mission_state() != MissionState::PAUSED) return false;
    post_command({MissionCommandType::RESUME, std::nullopt});
    return true;
}

bool divert_mission_daemon(const Waypt& survivor_location) {
    auto s = get_mission_state();
    if (s != MissionState::SEARCHING && s != MissionState::PAUSED) return false;
    post_command({MissionCommandType::DIVERT, survivor_location});
    return true;
}

bool abort_mission_daemon() {
    post_command({MissionCommandType::ABORT, std::nullopt});
    return true;
}

void stop_mission_daemon() {
    auto& ctx = get_context();
    if (ctx.worker_thread.joinable()) {
        post_command({MissionCommandType::STOP, std::nullopt});
        ctx.worker_thread.request_stop();
        ctx.cmd_cv.notify_all();
        ctx.state_cv.notify_all();
        ctx.worker_thread.join();
    }
    ctx.action.reset();
    ctx.telemetry.reset();
    ctx.mission.reset();
    ctx.geofence.reset();
    ctx.system.reset();
}
