#pragma once
#include <cstdint>

#pragma pack(push, 1)

struct CameraPacketHeader {
    uint32_t magic{0x43414D31};
    uint64_t timestamp_ns{0};
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    float altitude_msl_m{0.0f};
    float altitude_rel_m{0.0f};
    uint16_t width{0};
    uint16_t height{0};
    uint16_t encoding{1};
    uint32_t payload_bytes{0};
};

struct TelemetryPacket {
    uint32_t magic{0x54454C4D};
    uint64_t timestamp_ns{0};
    float roll_deg{0.0f};
    float pitch_deg{0.0f};
    float yaw_deg{0.0f};
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    float altitude_msl_m{0.0f};
    float altitude_rel_m{0.0f};
    float velocity_north_m_s{0.0f};
    float velocity_east_m_s{0.0f};
    float velocity_down_m_s{0.0f};
    float groundspeed_m_s{0.0f};
    float heading_deg{0.0f};
    float battery_voltage_v{0.0f};
    float battery_remaining_pct{0.0f};
    uint8_t flight_mode{0};
    uint8_t armed{0};
    uint8_t in_air{0};
    uint8_t reserved{0};
};
static_assert(sizeof(TelemetryPacket) == 80, "TelemetryPacket must be exactly 80 bytes");

struct SurvivorEntry {
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    float altitude_msl_m{0.0f};
    uint64_t detected_at_ns{0};
    float confidence{0.0f};
    uint16_t class_id{0};
    uint8_t confirmed{0};
    uint8_t reserved{0};
};

struct GeoposPacket {
    uint32_t magic{0x47504F53};
    uint64_t timestamp_ns{0};
    uint32_t num_satellites{0};
    float hdop{0.0f};
    float vdop{0.0f};
    float horizontal_drift_m_s{0.0f};
    float vertical_drift_m_s{0.0f};
    uint32_t survivor_count{0};
    SurvivorEntry survivors[16]{};
};

#pragma pack(pop)
