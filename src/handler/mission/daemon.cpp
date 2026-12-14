#include <Drishti/handler/mission/internal.hpp>

static bool run_prearm(DaemonContext& ctx, std::stop_token& st) {
    transition_to(MissionState::PREARMING);
    if (ctx.config.skip_health_checks) return true;

    auto t0 = steady_clock::now();
    while (!st.stop_requested()) {
        if (ctx.telemetry->health_all_ok()) return true;

        auto elapsed = duration_cast<seconds>(steady_clock::now() - t0).count();
        if (elapsed >= ctx.config.health_timeout_s) {
            SensorStatus status = check_sensor(ctx.telemetry->health());
            std::cerr << "[MissionDaemon] Health timeout. gyro=" << status.gyroscope
                      << " accel=" << status.accelerometer << " mag=" << status.magnetometer << "\n";
            return false;
        }

        std::this_thread::sleep_for(milliseconds(250));
    }
    return false;
}

static bool run_plan_and_start(DaemonContext& ctx) {
    transition_to(MissionState::PLANNING);
    try {
        ctx.planned_waypoints = generate_lawnmower_mission(
            *ctx.geofence, ctx.config.kml_path.c_str(), ctx.config.fence_shape,
            ctx.config.home_point, ctx.config.altitude_m, ctx.config.fov_path_deg,
            ctx.config.fov_cov_deg, ctx.config.overlap, ctx.config.acceptance_radius_m);
    } catch (const std::exception& e) {
        std::cerr << "[MissionDaemon] Planning error: " << e.what() << "\n";
        return false;
    }

    if (ctx.planned_waypoints.empty()) return false;
    {
        std::lock_guard<std::mutex> lk(ctx.progress_mutex);
        ctx.progress = {0, static_cast<int>(ctx.planned_waypoints.size()), 0.0f};
    }

    transition_to(MissionState::STARTING);
    return init_mission(*ctx.mission, *ctx.action, create_mission_plan(ctx.planned_waypoints)) == Mission::Result::Success;
}

void mission_thread_loop(std::stop_token stop_token) {
    auto& ctx = get_context();
    if (!run_prearm(ctx, stop_token)) {
        transition_to(stop_token.stop_requested() ? MissionState::ABORTED : MissionState::FAILED);
        return;
    }

    if (!run_plan_and_start(ctx)) {
        transition_to(MissionState::FAILED);
        return;
    }

    transition_to(MissionState::SEARCHING);
    ctx.mission->subscribe_mission_progress([](Mission::MissionProgress progress) {
        auto& ctx = get_context();
        {
            std::lock_guard<std::mutex> lk(ctx.progress_mutex);
            ctx.progress = {
                .current = progress.current,
                .total = progress.total,
                .percentage = progress.total > 0 ? static_cast<float>(progress.current) / progress.total * 100.0f : 0.0f
            };
        }

        if (ctx.progress_cb) ctx.progress_cb(progress.current, progress.total);
        if (progress.current == progress.total && progress.total > 0) post_command({MissionCommandType::STOP, std::nullopt});
    });

    while (!stop_token.stop_requested()) {
        MissionCommand cmd;
        {
            std::unique_lock<std::mutex> lk(ctx.cmd_mutex);
            ctx.cmd_cv.wait_for(lk, milliseconds(200), [&]() {
                return !ctx.cmd_queue.empty() || stop_token.stop_requested();
            });

            if (stop_token.stop_requested()) break;
            if (ctx.cmd_queue.empty()) continue;

            cmd = ctx.cmd_queue.front();
            ctx.cmd_queue.pop();
        }

        switch (cmd.type) {
            case MissionCommandType::PAUSE:
                pause_mission(*ctx.mission);
                transition_to(MissionState::PAUSED);
                break;

            case MissionCommandType::RESUME:
                resume_mission(*ctx.mission);
                transition_to(MissionState::SEARCHING);
                break;

            case MissionCommandType::DIVERT:
                if (cmd.divert_target) execute_divert(*cmd.divert_target, stop_token);
                break;

            case MissionCommandType::ABORT:
                pause_mission(*ctx.mission);
                ctx.action->land();
                transition_to(MissionState::ABORTED);
                return;

            case MissionCommandType::STOP:
                if (ctx.config.auto_land_on_finish) ctx.action->land();
                transition_to(MissionState::COMPLETED);
                if (ctx.completed_cb) ctx.completed_cb();
                return;

            default:
                break;
        }
    }

    pause_mission(*ctx.mission);
    transition_to(MissionState::ABORTED);
}
