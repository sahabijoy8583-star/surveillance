#pragma once
#include <string>
namespace drishti::payload {
enum class WinchState { DISCONNECTED, STOWED, ARMED, LOWERING, HOLDING, RETRACTING, COMPLETE, FAULT, EMERGENCY_STOP };
struct WinchTelemetry {
    bool hardware_healthy{false};
    bool load_sensor_valid{false};
    bool upper_limit_active{false};
    bool lower_limit_active{false};
    double line_length_m{0.0};
    double line_tension_n{0.0};
};
struct WinchConfig {
    double maximum_line_length_m{15.0};
    double maximum_line_tension_n{80.0};
    double maximum_command_speed_mps{0.20};
};
class IWinchHardware {
public:
    virtual ~IWinchHardware() = default;
    virtual WinchTelemetry read_telemetry() = 0;
    virtual bool enable() = 0;
    virtual bool command_lower(double speed_mps) = 0;
    virtual bool command_hold() = 0;
    virtual bool command_retract(double speed_mps) = 0;
    virtual void disable() = 0;
    virtual void emergency_stop() = 0;
};
struct DeliveryInterlocks {
    bool operator_authorized{false};
    bool target_approved{false};
    bool aircraft_position_stable{false};
    bool propulsion_healthy{false};
    bool delivery_area_clear{false};
    bool communications_healthy{false};
};
class WinchController {
public:
    explicit WinchController(IWinchHardware& hardware, WinchConfig config = {});
    bool initialize();
    bool arm(const DeliveryInterlocks& interlocks);
    bool lower(double speed_mps, const DeliveryInterlocks& interlocks);
    bool hold();
    bool retract(double speed_mps);
    bool refresh();
    void emergency_stop();
    WinchState state() const noexcept { return state_; }
    const char* last_error() const noexcept { return last_error_.c_str(); }
private:
    bool telemetry_safe(const WinchTelemetry& telemetry) const;
    bool fail_closed(const char* reason);
    IWinchHardware& hardware_;
    WinchConfig config_;
    WinchState state_{WinchState::DISCONNECTED};
    std::string last_error_;
};
const char* winch_state_str(WinchState state);
} // namespace drishti::payload
