#pragma once
#include <cstdint>
#include <string>
namespace drishti::payload {
struct SurvivorTarget {
    std::uint64_t target_id{0};
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    double ground_altitude_m{0.0};
    double horizontal_accuracy_m{0.0};
    float detection_confidence{0.0f};
    std::int64_t detected_at_unix_ms{0};
    std::string survivor_class{"person"};
    std::string source_vehicle_id;
};
enum class TargetStatus { UNKNOWN, PENDING_REVIEW, APPROVED, REJECTED, COMPLETED };
} // namespace drishti::payload
