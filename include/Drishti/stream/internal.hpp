#pragma once

#include <Drishti/stream/stream.hpp>
#include <Drishti/stream/sender.hpp>
#include <mutex>
#include <thread>
#include <vector>

using namespace mavsdk;

struct StreamContext {
    std::shared_ptr<System> system;
    std::unique_ptr<Telemetry> telemetry;
    StreamConfig config;

    UdpSocket camera_sock;
    UdpSocket telem_sock;
    UdpSocket geopos_sock;

    std::mutex telem_mutex;
    TelemetryPacket latest_telem{};

    std::mutex geopos_mutex;
    GeoposPacket latest_geopos{};

    std::jthread telem_thread;
    std::jthread geopos_thread;
};

StreamContext& get_stream_context();
void run_telemetry_stream(std::stop_token st);
void run_geopos_stream(std::stop_token st);
void init_telemetry_subscriptions(Telemetry& telem);
