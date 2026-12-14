#include <Drishti/stream/internal.hpp>
#include <iostream>

using namespace mavsdk;

StreamContext& get_stream_context() {
    static StreamContext s_ctx;
    return s_ctx;
}

bool start_stream(std::shared_ptr<System> system, const StreamConfig& config) {
    if (!system) return false;
    auto& ctx = get_stream_context();

    ctx.system = system;
    ctx.telemetry = std::make_unique<Telemetry>(system);
    ctx.config = config;

    udp_open(ctx.camera_sock, config.remote_ip, config.camera_port);
    udp_open(ctx.telem_sock, config.remote_ip, config.telem_port);
    udp_open(ctx.geopos_sock, config.remote_ip, config.geopos_port);

    init_telemetry_subscriptions(*ctx.telemetry);

    ctx.telem_thread = std::jthread(run_telemetry_stream);
    ctx.geopos_thread = std::jthread(run_geopos_stream);

    std::cout << "[stream] Active streams targeting " << config.remote_ip
              << ": camera=" << config.camera_port
              << ", telem=" << config.telem_port
              << ", geopos=" << config.geopos_port << "\n";
    return true;
}

void stop_stream() {
    auto& ctx = get_stream_context();
    if (ctx.telem_thread.joinable()) {
        ctx.telem_thread.request_stop();
        ctx.telem_thread.join();
    }
    if (ctx.geopos_thread.joinable()) {
        ctx.geopos_thread.request_stop();
        ctx.geopos_thread.join();
    }

    udp_close(ctx.camera_sock);
    udp_close(ctx.telem_sock);
    udp_close(ctx.geopos_sock);

    ctx.telemetry.reset();
    ctx.system.reset();
    std::cout << "[stream] All stream handlers stopped.\n";
}
