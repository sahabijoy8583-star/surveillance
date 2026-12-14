#pragma once

#include <memory>
#include <chrono>
#include <functional>
#include <string>
#include <vector>

#include <mavsdk.hpp>

#include <Drishti/control/mission.hpp>
#include <Drishti/control/geotag.hpp>
#include <Drishti/planner/planner.hpp>
#include <Drishti/planner/parser.hpp>
#include <Drishti/logger/health.hpp>
#include <Drishti/utility/utility.hpp>

using namespace mavsdk;

enum class MissionState {
    IDLE,
    PREARMING,
    PLANNING,
    STARTING,
    SEARCHING,
    PAUSED,
    DIVERTING,
    LOITERING,
    RETURNING,
    COMPLETED,
    ABORTED,
    FAILED
};

const char* mission_state_str(MissionState state);

struct MissionConfig {
    std::string kml_path = "data/geofence.kml";
    Shapes fence_shape = Shapes::Polygon;
    Waypt home_point{.lat_deg = 22.6322000, .lon_deg = 88.3450000, .rel_alt = 13.716f};
    double altitude_m = 13.716;
    double fov_path_deg = 63.0;
    double fov_cov_deg = 81.0;
    double overlap = 0.20;
    double acceptance_radius_m = 2.0;
    float loiter_duration_s = 5.0f;
    int health_timeout_s = 30;
    bool skip_health_checks = false;
    bool auto_land_on_finish = true;
};

struct MissionProgress {
    int current{0};
    int total{0};
    float percentage{0.0f};
};

using StateCallback = std::function<void(MissionState old_s, MissionState new_s)>;
using ProgressCallback = std::function<void(int current, int total)>;
using SimpleCallback = std::function<void()>;
using ErrorCallback = std::function<void(const std::string& err)>;

bool start_mission_daemon(std::shared_ptr<System> system, const MissionConfig& config = {});
bool pause_mission_daemon();
bool resume_mission_daemon();
bool divert_mission_daemon(const Waypt& survivor_location);
bool abort_mission_daemon();
void stop_mission_daemon();

MissionState get_mission_state();
MissionProgress get_mission_progress();
std::vector<Waypt> get_mission_waypoints();

bool wait_for_mission_completion(std::chrono::milliseconds timeout = std::chrono::milliseconds::max());
bool wait_for_mission_state(MissionState target, std::chrono::milliseconds timeout = std::chrono::milliseconds::max());

void set_mission_state_callback(StateCallback cb);
void set_mission_progress_callback(ProgressCallback cb);
void set_mission_completed_callback(SimpleCallback cb);
void set_mission_error_callback(ErrorCallback cb);
