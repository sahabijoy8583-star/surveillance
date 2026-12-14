#include <Drishti/stream/internal.hpp>
#include <chrono>

using namespace mavsdk;

void init_telemetry_subscriptions(Telemetry& telem) {
    auto& ctx = get_stream_context();

    telem.subscribe_attitude_euler([&](Telemetry::EulerAngle e) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.roll_deg = e.roll_deg;
        ctx.latest_telem.pitch_deg = e.pitch_deg;
        ctx.latest_telem.yaw_deg = e.yaw_deg;
    });

    telem.subscribe_position([&](Telemetry::Position p) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.latitude_deg = p.latitude_deg;
        ctx.latest_telem.longitude_deg = p.longitude_deg;
        ctx.latest_telem.altitude_msl_m = p.absolute_altitude_m;
        ctx.latest_telem.altitude_rel_m = p.relative_altitude_m;
    });

    telem.subscribe_velocity_ned([&](Telemetry::VelocityNed v) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.velocity_north_m_s = v.north_m_s;
        ctx.latest_telem.velocity_east_m_s = v.east_m_s;
        ctx.latest_telem.velocity_down_m_s = v.down_m_s;
        ctx.latest_telem.groundspeed_m_s = std::hypot(v.north_m_s, v.east_m_s);
    });

    telem.subscribe_heading([&](Telemetry::Heading h) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.heading_deg = static_cast<float>(h.heading_deg);
    });

    telem.subscribe_battery([&](Telemetry::Battery b) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.battery_voltage_v = b.voltage_v;
        ctx.latest_telem.battery_remaining_pct = b.remaining_percent * 100.0f;
    });

    telem.subscribe_flight_mode([&](Telemetry::FlightMode fm) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.flight_mode = static_cast<uint8_t>(fm);
    });

    telem.subscribe_armed([&](bool armed) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.armed = armed ? 1 : 0;
    });

    telem.subscribe_in_air([&](bool in_air) {
        std::lock_guard<std::mutex> lk(ctx.telem_mutex);
        ctx.latest_telem.in_air = in_air ? 1 : 0;
    });
}

void run_telemetry_stream(std::stop_token st) {
    auto& ctx = get_stream_context();
    while (!st.stop_requested()) {
        TelemetryPacket pkt;
        {
            std::lock_guard<std::mutex> lk(ctx.telem_mutex);
            pkt = ctx.latest_telem;
        }
        pkt.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        udp_send(ctx.telem_sock, &pkt, sizeof(pkt));
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // ~50Hz
    }
}
