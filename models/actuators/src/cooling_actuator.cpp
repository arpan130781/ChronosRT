#include "chronos/models/cooling_actuator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chronos::models {

CoolingActuator::CoolingActuator(ActuatorParameters params) : params_(params) {
    validate_parameters(params_);
    reset();
}

void CoolingActuator::validate_parameters(const ActuatorParameters& params) {
    if (params.pwm_resolution_steps == 0U) {
        throw std::invalid_argument("pwm_resolution_steps must be positive");
    }
    if (!std::isfinite(params.safe_override_duty) || params.safe_override_duty < 0.0 ||
        params.safe_override_duty > 1.0) {
        throw std::invalid_argument("safe_override_duty must be in [0.0, 1.0]");
    }
}

void CoolingActuator::reset() {
    status_ = ActuatorStatus{};
    has_previous_ = false;
    prev_effective_duty_ = 0.0;
}

ActuatorStatus CoolingActuator::apply(double requested_duty, bool safety_override, double dt_s) {
    if (!std::isfinite(requested_duty)) {
        throw std::invalid_argument("requested_duty must be finite");
    }
    if (!std::isfinite(dt_s) || dt_s < 0.0) {
        throw std::invalid_argument("dt_s must be finite and non-negative");
    }

    const double clamped_req = std::clamp(requested_duty, 0.0, 1.0);
    const double selected = safety_override ? params_.safe_override_duty : clamped_req;
    const double steps = static_cast<double>(params_.pwm_resolution_steps);
    const auto ticks = static_cast<std::uint16_t>(std::llround(selected * steps));
    const double quantized = static_cast<double>(ticks) / steps;

    if (has_previous_) {
        status_.cumulative_variation += std::abs(quantized - prev_effective_duty_);
    } else {
        has_previous_ = true;
    }
    prev_effective_duty_ = quantized;
    status_.cumulative_effort_s += quantized * dt_s;

    status_.requested_duty = clamped_req;
    status_.effective_duty = quantized;
    status_.pwm_per_mille =
        static_cast<std::uint16_t>(std::llround(quantized * 1000.0));
    status_.safety_override = safety_override;
    return status_;
}

} // namespace chronos::models
