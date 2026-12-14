#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>

#include <mavsdk.hpp>

#include <Drishti/handler/mission.hpp>
#include <Drishti/stream/stream.hpp>
#include <Drishti/utility/utility.hpp>

#define DEFAULT_KML_PATH "data/geofence.kml"
#define DEFAULT_CONNECTION_URL "udp://:14540"
#define MISSION_ALTITUDE_M 13.716
#define MISSION_FOV_PATH_DEG 63.0
#define MISSION_FOV_COV_DEG 81.0
#define MISSION_OVERLAP 0.20
#define MISSION_ACCEPT_RADIUS_M 2.0

#define HOME_LAT_DEG 22.6322000
#define HOME_LON_DEG 88.3450000

using namespace mavsdk;

static void signal_handler(int sig) {
    std::cout << "\n[surveillance] Signal " << sig << " received. Requesting mission abort & safe land...\n";
    abort_mission_daemon();
}

int main(int argc, char **argv) {
    GEOSContextGuard geos_guard;

    const char *kml_path = (argc > 1) ? argv[1] : DEFAULT_KML_PATH;
    const char *connection_url = (argc > 2) ? argv[2] : DEFAULT_CONNECTION_URL;
    const char *env_remote_ip = std::getenv("NIDAR_REMOTE_IP");
    const char *remote_ip = (argc > 3) ? argv[3] : (env_remote_ip ? env_remote_ip : "127.0.0.1");

    std::cout << "=====================================================\n"
              << "       NIDAR Autonomous Surveillance System         \n"
              << "=====================================================\n"
              << " KML Geofence : " << kml_path << "\n"
              << " Telemetry URL: " << connection_url << "\n"
              << " Remote Stream: " << remote_ip << "\n"
              << " Target Alt   : " << MISSION_ALTITUDE_M << " m\n"
              << "=====================================================\n";

    Mavsdk mavsdk{Mavsdk::Configuration{ComponentType::GroundStation}};
    ConnectionResult conn_result = mavsdk.add_any_connection(connection_url);
    if (conn_result != ConnectionResult::Success) {
        std::cerr << "[surveillance] Failed to connect to " << connection_url << ": "
                  << conn_result << "\n";
        return 1;
    }

    std::cout << "[surveillance] Waiting for autopilot connection...\n";
    auto opt_system = mavsdk.first_autopilot(5.0);
    if (!opt_system) {
        std::cerr << "[surveillance] Timed out waiting for autopilot.\n";
        return 1;
    }
    std::shared_ptr<System> system = opt_system.value();
    std::cout << "[surveillance] Connected to autopilot system.\n";

    StreamConfig stream_cfg;
    stream_cfg.remote_ip = remote_ip;
    start_stream(system, stream_cfg);

    MissionConfig config = {
        .kml_path = kml_path,
        .fence_shape = Shapes::Polygon,

        .home_point = Waypt{
            .lat_deg = HOME_LAT_DEG,
            .lon_deg = HOME_LON_DEG,
            .rel_alt = static_cast<float>(MISSION_ALTITUDE_M),
            .is_hold = false,
            .hold_time = 0.0f
        },
        .altitude_m = MISSION_ALTITUDE_M,

        .fov_path_deg = MISSION_FOV_PATH_DEG,
        .fov_cov_deg = MISSION_FOV_COV_DEG,
        .overlap = MISSION_OVERLAP,

        .acceptance_radius_m = MISSION_ACCEPT_RADIUS_M,
        .loiter_duration_s = 5.0f,

        .health_timeout_s = 30,
        .auto_land_on_finish = true,
    };

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    set_mission_state_callback([](MissionState old_s, MissionState new_s) {
        std::cout << "[surveillance:state] " << mission_state_str(old_s)
                  << " -> " << mission_state_str(new_s) << "\n";
    });

    set_mission_progress_callback([](int current, int total) {
        std::cout << "[surveillance:progress] Waypoint " << current << " / " << total << "\n";
    });

    set_mission_completed_callback([]() {
        std::cout << "[surveillance] Mission completed successfully!\n";
    });

    set_mission_error_callback([](const std::string& err) {
        std::cerr << "[surveillance:error] " << err << "\n";
    });

    std::cout << "[surveillance] Starting mission daemon thread...\n";
    if (!start_mission_daemon(system, config)) {
        std::cerr << "[surveillance] Failed to start mission daemon.\n";
        return 1;
    }

    wait_for_mission_completion();

    MissionState final_state = get_mission_state();
    std::cout << "[surveillance] Mission ended with final state: "
              << mission_state_str(final_state) << "\n";

    stop_mission_daemon();
    stop_stream();
    return (final_state == MissionState::COMPLETED) ? 0 : 1;
}
