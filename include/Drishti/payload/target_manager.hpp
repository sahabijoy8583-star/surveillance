#pragma once
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <Drishti/payload/types.hpp>
namespace drishti::payload {
struct TargetValidationConfig {
    float minimum_confidence{0.80f};
    double maximum_horizontal_accuracy_m{8.0};
    std::int64_t maximum_age_ms{30000};
    std::int64_t allowed_future_skew_ms{5000};
};
enum class TargetIngestResult {
    ACCEPTED_FOR_REVIEW, INVALID_ID, INVALID_COORDINATES, INVALID_CONFIDENCE,
    INACCURATE_GEOLOCATION, STALE_DETECTION, FUTURE_TIMESTAMP, DUPLICATE_ID
};
class TargetManager {
public:
    explicit TargetManager(TargetValidationConfig config = {});
    TargetIngestResult ingest_candidate(const SurvivorTarget& target);
    bool approve_target(std::uint64_t target_id, const std::string& operator_id);
    bool reject_target(std::uint64_t target_id);
    bool mark_completed(std::uint64_t target_id);
    std::optional<SurvivorTarget> approved_target(std::uint64_t target_id) const;
    TargetStatus status(std::uint64_t target_id) const;
private:
    TargetIngestResult validate(const SurvivorTarget& target) const;
    TargetValidationConfig config_;
    mutable std::mutex mutex_;
    std::unordered_map<std::uint64_t, SurvivorTarget> targets_;
    std::unordered_map<std::uint64_t, TargetStatus> statuses_;
    std::unordered_map<std::uint64_t, std::string> approvers_;
};
const char* target_ingest_result_str(TargetIngestResult result);
} // namespace drishti::payload
