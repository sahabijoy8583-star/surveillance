#include <Drishti/stream/internal.hpp>
#include <chrono>
#include <cmath>

using namespace mavsdk;

void register_survivor(const GeoTarget& target, float confidence, uint16_t class_id) {
    auto& ctx = get_stream_context();
    std::lock_guard<std::mutex> lk(ctx.geopos_mutex);

    for (uint32_t i = 0; i < ctx.latest_geopos.survivor_count; ++i) {
        auto& s = ctx.latest_geopos.survivors[i];
        double dlat = (s.latitude_deg - target.lat) * 111139.0;
        double dlon = (s.longitude_deg - target.lon) * 111139.0 * std::cos(target.lat * 0.01745329);
        if (std::hypot(dlat, dlon) < 5.0) {
            s.confidence = std::max(s.confidence, confidence);
            s.confirmed = 1;
            return;
        }
    }

    if (ctx.latest_geopos.survivor_count < 16) {
        uint32_t idx = ctx.latest_geopos.survivor_count++;
        auto& s = ctx.latest_geopos.survivors[idx];
        s.latitude_deg = target.lat;
        s.longitude_deg = target.lon;
        s.altitude_msl_m = static_cast<float>(target.altitude_msl);
        s.detected_at_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        s.confidence = confidence;
        s.class_id = class_id;
        s.confirmed = 1;
    }
}

void run_geopos_stream(std::stop_token st) {
    auto& ctx = get_stream_context();

    ctx.telemetry->subscribe_gps_info([&](Telemetry::GpsInfo g) {
        std::lock_guard<std::mutex> lk(ctx.geopos_mutex);
        ctx.latest_geopos.num_satellites = g.num_satellites;
    });

    ctx.telemetry->subscribe_raw_gps([&](Telemetry::RawGps r) {
        std::lock_guard<std::mutex> lk(ctx.geopos_mutex);
        ctx.latest_geopos.hdop = r.hdop;
        ctx.latest_geopos.vdop = r.vdop;
        ctx.latest_geopos.horizontal_drift_m_s = r.horizontal_uncertainty_m;
        ctx.latest_geopos.vertical_drift_m_s = r.vertical_uncertainty_m;
    });

    while (!st.stop_requested()) {
        GeoposPacket pkt;
        {
            std::lock_guard<std::mutex> lk(ctx.geopos_mutex);
            pkt = ctx.latest_geopos;
        }
        pkt.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        size_t send_size = sizeof(GeoposPacket) - sizeof(SurvivorEntry) * (16 - pkt.survivor_count);
        udp_send(ctx.geopos_sock, &pkt, send_size);

        std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // ~1Hz
    }
}
