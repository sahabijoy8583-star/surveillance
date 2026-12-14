#include <Drishti/payload/target_manager.hpp>
#include <chrono>
#include <cmath>
#include <utility>
namespace drishti::payload {
namespace {
std::int64_t unix_time_now_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}
}
TargetManager::TargetManager(TargetValidationConfig config) : config_(std::move(config)) {}
TargetIngestResult TargetManager::validate(const SurvivorTarget& target) const {
    if (target.target_id == 0) return TargetIngestResult::INVALID_ID;
    if (!std::isfinite(target.latitude_deg) || !std::isfinite(target.longitude_deg) ||
        !std::isfinite(target.ground_altitude_m) || target.latitude_deg < -90.0 ||
        target.latitude_deg > 90.0 || target.longitude_deg < -180.0 ||
        target.longitude_deg > 180.0) return TargetIngestResult::INVALID_COORDINATES;
    if (!std::isfinite(target.detection_confidence) ||
        target.detection_confidence < config_.minimum_confidence ||
        target.detection_confidence > 1.0f) return TargetIngestResult::INVALID_CONFIDENCE;
    if (!std::isfinite(target.horizontal_accuracy_m) ||
        target.horizontal_accuracy_m <= 0.0 ||
        target.horizontal_accuracy_m > config_.maximum_horizontal_accuracy_m)
        return TargetIngestResult::INACCURATE_GEOLOCATION;
    if (target.detected_at_unix_ms <= 0) return TargetIngestResult::STALE_DETECTION;
    const auto now_ms = unix_time_now_ms();
    if (target.detected_at_unix_ms > now_ms + config_.allowed_future_skew_ms)
        return TargetIngestResult::FUTURE_TIMESTAMP;
    if (now_ms - target.detected_at_unix_ms > config_.maximum_age_ms)
        return TargetIngestResult::STALE_DETECTION;
    return TargetIngestResult::ACCEPTED_FOR_REVIEW;
}
TargetIngestResult TargetManager::ingest_candidate(const SurvivorTarget& target) {
    const auto result = validate(target);
    if (result != TargetIngestResult::ACCEPTED_FOR_REVIEW) return result;
    std::lock_guard<std::mutex> lock(mutex_);
    if (targets_.find(target.target_id) != targets_.end())
        return TargetIngestResult::DUPLICATE_ID;
    targets_.emplace(target.target_id, target);
    statuses_[target.target_id] = TargetStatus::PENDING_REVIEW;
    return TargetIngestResult::ACCEPTED_FOR_REVIEW;
}
bool TargetManager::approve_target(std::uint64_t id, const std::string& operator_id) {
    if (operator_id.empty()) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = statuses_.find(id);
    if (it == statuses_.end() || it->second != TargetStatus::PENDING_REVIEW) return false;
    it->second = TargetStatus::APPROVED;
    approvers_[id] = operator_id;
    return true;
}
bool TargetManager::reject_target(std::uint64_t id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = statuses_.find(id);
    if (it == statuses_.end() || it->second != TargetStatus::PENDING_REVIEW) return false;
    it->second = TargetStatus::REJECTED;
    return true;
}
bool TargetManager::mark_completed(std::uint64_t id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = statuses_.find(id);
    if (it == statuses_.end() || it->second != TargetStatus::APPROVED) return false;
    it->second = TargetStatus::COMPLETED;
    return true;
}
std::optional<SurvivorTarget> TargetManager::approved_target(std::uint64_t id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto s = statuses_.find(id);
    const auto t = targets_.find(id);
    if (s == statuses_.end() || t == targets_.end() || s->second != TargetStatus::APPROVED)
        return std::nullopt;
    return t->second;
}
TargetStatus TargetManager::status(std::uint64_t id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = statuses_.find(id);
    return it == statuses_.end() ? TargetStatus::UNKNOWN : it->second;
}
const char* target_ingest_result_str(TargetIngestResult result) {
    switch (result) {
        case TargetIngestResult::ACCEPTED_FOR_REVIEW: return "ACCEPTED_FOR_REVIEW";
        case TargetIngestResult::INVALID_ID: return "INVALID_ID";
        case TargetIngestResult::INVALID_COORDINATES: return "INVALID_COORDINATES";
        case TargetIngestResult::INVALID_CONFIDENCE: return "INVALID_CONFIDENCE";
        case TargetIngestResult::INACCURATE_GEOLOCATION: return "INACCURATE_GEOLOCATION";
        case TargetIngestResult::STALE_DETECTION: return "STALE_DETECTION";
        case TargetIngestResult::FUTURE_TIMESTAMP: return "FUTURE_TIMESTAMP";
        case TargetIngestResult::DUPLICATE_ID: return "DUPLICATE_ID";
    }
    return "UNKNOWN";
}
} // namespace drishti::payload
