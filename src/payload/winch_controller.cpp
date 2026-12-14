#include <Drishti/payload/winch_controller.hpp>
#include <cmath>
namespace drishti::payload {
WinchController::WinchController(IWinchHardware& hardware, WinchConfig config)
    : hardware_(hardware), config_(config) {}
bool WinchController::telemetry_safe(const WinchTelemetry& t) const {
    return t.hardware_healthy && t.load_sensor_valid &&
        std::isfinite(t.line_length_m) && std::isfinite(t.line_tension_n) &&
        t.line_length_m >= 0.0 && t.line_length_m <= config_.maximum_line_length_m &&
        t.line_tension_n >= 0.0 && t.line_tension_n <= config_.maximum_line_tension_n;
}
bool WinchController::fail_closed(const char* reason) {
    hardware_.emergency_stop();
    hardware_.disable();
    state_ = WinchState::FAULT;
    last_error_ = reason;
    return false;
}
bool WinchController::initialize() {
    const auto t = hardware_.read_telemetry();
    if (!telemetry_safe(t) || !t.upper_limit_active)
        return fail_closed("Winch health check failed or line is not stowed");
    state_ = WinchState::STOWED;
    last_error_.clear();
    return true;
}
bool WinchController::arm(const DeliveryInterlocks& i) {
    if (state_ != WinchState::STOWED) {
        last_error_ = "Winch can only be armed from STOWED"; return false;
    }
    if (!i.operator_authorized || !i.target_approved || !i.aircraft_position_stable ||
        !i.propulsion_healthy || !i.delivery_area_clear || !i.communications_healthy) {
        last_error_ = "One or more delivery interlocks are not satisfied"; return false;
    }
    const auto t = hardware_.read_telemetry();
    if (!telemetry_safe(t) || !t.upper_limit_active)
        return fail_closed("Pre-arm telemetry or stow limit check failed");
    if (!hardware_.enable()) return fail_closed("Winch hardware enable failed");
    state_ = WinchState::ARMED;
    last_error_.clear();
    return true;
}
bool WinchController::lower(double speed, const DeliveryInterlocks& i) {
    if (state_ != WinchState::ARMED && state_ != WinchState::HOLDING) {
        last_error_ = "Winch is not armed or holding"; return false;
    }
    if (!i.operator_authorized || !i.target_approved || !i.aircraft_position_stable ||
        !i.propulsion_healthy || !i.delivery_area_clear || !i.communications_healthy) {
        last_error_ = "Delivery interlock lost; lowering denied"; return false;
    }
    if (!std::isfinite(speed) || speed <= 0.0 ||
        speed > config_.maximum_command_speed_mps) {
        last_error_ = "Lowering speed is outside configured limits"; return false;
    }
    const auto t = hardware_.read_telemetry();
    if (!telemetry_safe(t) || t.lower_limit_active ||
        t.line_length_m >= config_.maximum_line_length_m)
        return fail_closed("Unsafe telemetry, lower limit, or maximum line length reached");
    if (!hardware_.command_lower(speed)) return fail_closed("Winch lower command failed");
    state_ = WinchState::LOWERING;
    last_error_.clear();
    return true;
}
bool WinchController::hold() {
    if (state_ != WinchState::LOWERING && state_ != WinchState::RETRACTING) {
        last_error_ = "Winch cannot enter HOLDING from current state"; return false;
    }
    if (!hardware_.command_hold()) return fail_closed("Winch hold command failed");
    state_ = WinchState::HOLDING;
    return true;
}
bool WinchController::retract(double speed) {
    if (state_ != WinchState::HOLDING && state_ != WinchState::LOWERING &&
        state_ != WinchState::ARMED) {
        last_error_ = "Winch cannot retract from current state"; return false;
    }
    if (!std::isfinite(speed) || speed <= 0.0 ||
        speed > config_.maximum_command_speed_mps) {
        last_error_ = "Retract speed is outside configured limits"; return false;
    }
    const auto t = hardware_.read_telemetry();
    if (!telemetry_safe(t)) return fail_closed("Unsafe telemetry before retract");
    if (t.upper_limit_active) {
        if (!hardware_.command_hold()) return fail_closed("Unable to hold at upper limit");
        hardware_.disable();
        state_ = WinchState::COMPLETE;
        return true;
    }
    if (!hardware_.command_retract(speed)) return fail_closed("Winch retract command failed");
    state_ = WinchState::RETRACTING;
    return true;
}
bool WinchController::refresh() {
    if (state_ == WinchState::DISCONNECTED || state_ == WinchState::FAULT ||
        state_ == WinchState::EMERGENCY_STOP || state_ == WinchState::COMPLETE) return false;
    const auto t = hardware_.read_telemetry();
    if (!telemetry_safe(t)) return fail_closed("Winch telemetry unhealthy or outside safety limits");
    if (state_ == WinchState::LOWERING &&
        (t.lower_limit_active || t.line_length_m >= config_.maximum_line_length_m)) {
        if (!hardware_.command_hold()) return fail_closed("Unable to stop at lower limit");
        state_ = WinchState::HOLDING;
    }
    if (state_ == WinchState::RETRACTING && t.upper_limit_active) {
        if (!hardware_.command_hold()) return fail_closed("Unable to stop at upper limit");
        hardware_.disable();
        state_ = WinchState::COMPLETE;
    }
    return true;
}
void WinchController::emergency_stop() {
    hardware_.emergency_stop();
    hardware_.disable();
    state_ = WinchState::EMERGENCY_STOP;
    last_error_ = "Emergency stop requested";
}
const char* winch_state_str(WinchState s) {
    switch (s) {
        case WinchState::DISCONNECTED: return "DISCONNECTED";
        case WinchState::STOWED: return "STOWED";
        case WinchState::ARMED: return "ARMED";
        case WinchState::LOWERING: return "LOWERING";
        case WinchState::HOLDING: return "HOLDING";
        case WinchState::RETRACTING: return "RETRACTING";
        case WinchState::COMPLETE: return "COMPLETE";
        case WinchState::FAULT: return "FAULT";
        case WinchState::EMERGENCY_STOP: return "EMERGENCY_STOP";
    }
    return "UNKNOWN";
}
} // namespace drishti::payload
