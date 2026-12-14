#pragma once

#include <Drishti/handler/mission.hpp>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <optional>
#include <thread>

using namespace mavsdk;
using namespace std::chrono;

enum class MissionCommandType {
    START,
    PAUSE,
    RESUME,
    DIVERT,
    ABORT,
    STOP
};

struct MissionCommand {
    MissionCommandType type;
    std::optional<Waypt> divert_target;
};

struct DaemonContext {
    std::shared_ptr<System> system;
    std::unique_ptr<Action> action;
    std::unique_ptr<Telemetry> telemetry;
    std::unique_ptr<Mission> mission;
    std::unique_ptr<Geofence> geofence;

    MissionConfig config;

    std::mutex state_mutex;
    std::condition_variable state_cv;
    MissionState current_state{MissionState::IDLE};

    std::mutex progress_mutex;
    MissionProgress progress{};
    std::vector<Waypt> planned_waypoints;

    std::mutex cmd_mutex;
    std::condition_variable cmd_cv;
    std::queue<MissionCommand> cmd_queue;

    std::mutex cb_mutex;
    StateCallback state_cb;
    ProgressCallback progress_cb;
    SimpleCallback completed_cb;
    ErrorCallback error_cb;

    std::jthread worker_thread;
};

DaemonContext& get_context();

void transition_to(MissionState new_state);
void post_command(const MissionCommand& cmd);
bool execute_divert(const Waypt& target, const std::stop_token& stop_token);
void mission_thread_loop(std::stop_token stop_token);
