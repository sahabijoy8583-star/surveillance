#include <Drishti/handler/mission/internal.hpp>

using namespace mavsdk;

const char* mission_state_str(MissionState state) {
    switch (state) {
        case MissionState::IDLE:       return "IDLE";
        case MissionState::PREARMING:  return "PREARMING";
        case MissionState::PLANNING:   return "PLANNING";
        case MissionState::STARTING:   return "STARTING";
        case MissionState::SEARCHING:  return "SEARCHING";
        case MissionState::PAUSED:     return "PAUSED";
        case MissionState::DIVERTING:  return "DIVERTING";
        case MissionState::LOITERING:  return "LOITERING";
        case MissionState::RETURNING:  return "RETURNING";
        case MissionState::COMPLETED:  return "COMPLETED";
        case MissionState::ABORTED:    return "ABORTED";
        case MissionState::FAILED:     return "FAILED";
    }
    return "UNKNOWN";
}

void transition_to(MissionState new_state) {
    auto& ctx = get_context();
    MissionState old_state;
    {
        std::lock_guard<std::mutex> lk(ctx.state_mutex);
        old_state = ctx.current_state;
        ctx.current_state = new_state;
    }
    ctx.state_cv.notify_all();
    std::cout << "[MissionDaemon] " << mission_state_str(old_state) << " -> " << mission_state_str(new_state) << "\n";
    if (ctx.state_cb) ctx.state_cb(old_state, new_state);
}

MissionState get_mission_state() {
    auto& ctx = get_context();
    std::lock_guard<std::mutex> lk(ctx.state_mutex);
    return ctx.current_state;
}

MissionProgress get_mission_progress() {
    auto& ctx = get_context();
    std::lock_guard<std::mutex> lk(ctx.progress_mutex);
    return ctx.progress;
}

std::vector<Waypt> get_mission_waypoints() {
    auto& ctx = get_context();
    std::lock_guard<std::mutex> lk(ctx.state_mutex);
    return ctx.planned_waypoints;
}

bool wait_for_mission_completion(std::chrono::milliseconds timeout) {
    auto& ctx = get_context();
    std::unique_lock<std::mutex> lk(ctx.state_mutex);
    auto pred = [&]() {
        return ctx.current_state == MissionState::COMPLETED ||
               ctx.current_state == MissionState::ABORTED ||
               ctx.current_state == MissionState::FAILED;
    };
    if (timeout == std::chrono::milliseconds::max()) {
        ctx.state_cv.wait(lk, pred);
        return true;
    }
    return ctx.state_cv.wait_for(lk, timeout, pred);
}

bool wait_for_mission_state(MissionState target, std::chrono::milliseconds timeout) {
    auto& ctx = get_context();
    std::unique_lock<std::mutex> lk(ctx.state_mutex);
    auto pred = [&]() {
        return ctx.current_state == target ||
               ctx.current_state == MissionState::COMPLETED ||
               ctx.current_state == MissionState::ABORTED ||
               ctx.current_state == MissionState::FAILED;
    };
    if (timeout == std::chrono::milliseconds::max()) {
        ctx.state_cv.wait(lk, pred);
        return ctx.current_state == target;
    }
    return ctx.state_cv.wait_for(lk, timeout, pred) && (ctx.current_state == target);
}

void set_mission_state_callback(StateCallback cback) { get_context().state_cb = std::move(cback); }
void set_mission_progress_callback(ProgressCallback cback) { get_context().progress_cb = std::move(cback); }
void set_mission_completed_callback(SimpleCallback cback) { get_context().completed_cb = std::move(cback); }
void set_mission_error_callback(ErrorCallback cback) { get_context().error_cb = std::move(cback); }
