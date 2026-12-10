#include "chronos/models/safety_supervisor_ref.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::models {

namespace {

constexpr std::int16_t kInvalidTempSentinel = std::numeric_limits<std::int16_t>::min(); // 0x8000

} // namespace

const char* to_string(SafetyState state) noexcept {
    switch (state) {
    case SafetyState::Initialize:
        return "INITIALIZE";
    case SafetyState::Normal:
        return "NORMAL";
    case SafetyState::Warning:
        return "WARNING";
    case SafetyState::FailSafe:
        return "FAIL_SAFE";
    }
    return "UNKNOWN";
}

SafetySupervisorRef::SafetySupervisorRef(SafetyConfig config) : config_(config) {
    validate_config(config_);
    reset(0.0);
}

void SafetySupervisorRef::validate_config(const SafetyConfig& config) {
    if (config.warn_thresh_q8_8 > config.crit_thresh_q8_8) {
        throw std::invalid_argument("warn_thresh_q8_8 must not exceed crit_thresh_q8_8");
    }
    if (config.min_valid_q8_8 >= config.max_valid_q8_8) {
        throw std::invalid_argument("min_valid_q8_8 must be less than max_valid_q8_8");
    }
    if (config.safe_duty_per_mille > 1000U) {
        throw std::invalid_argument("safe_duty_per_mille must be in [0, 1000]");
    }
    if (!std::isfinite(config.watchdog_timeout_s) || config.watchdog_timeout_s <= 0.0) {
        throw std::invalid_argument("watchdog_timeout_s must be finite and positive");
    }
    if (!std::isfinite(config.deadline_limit_s) || config.deadline_limit_s <= 0.0) {
        throw std::invalid_argument("deadline_limit_s must be finite and positive");
    }
    if (!std::isfinite(config.initialize_settle_s) || config.initialize_settle_s < 0.0) {
        throw std::invalid_argument("initialize_settle_s must be finite and non-negative");
    }
}

void SafetySupervisorRef::reset(double start_time_s) {
    if (!std::isfinite(start_time_s) || start_time_s < 0.0) {
        throw std::invalid_argument("start_time_s must be finite and non-negative");
    }
    init_start_time_s_ = start_time_s;
    last_heartbeat_time_s_ = start_time_s;
    task_active_ = false;
    task_start_time_s_ = start_time_s;
    prev_wdt_expired_ = false;
    prev_override_active_ = true;

    status_ = SafetyStatus{};
    status_.state = SafetyState::Initialize;
    status_.effective_duty_per_mille = config_.safe_duty_per_mille;
    status_.effective_duty_norm = static_cast<double>(config_.safe_duty_per_mille) / 1000.0;
    status_.override_active = true;
}

const SafetyStatus& SafetySupervisorRef::evaluate(const SafetyInputs& inputs) {
    if (!std::isfinite(inputs.current_time_s) || inputs.current_time_s < 0.0) {
        throw std::invalid_argument("current_time_s must be finite and non-negative");
    }
    if (inputs.soft_reset) {
        reset(inputs.current_time_s);
        return status_;
    }

    const double t = inputs.current_time_s;

    // 1. Live sensor & threshold evaluation (signed Q8.8 arithmetic)
    const bool out_of_range = (inputs.temp_q8_8 == kInvalidTempSentinel) ||
                              (inputs.temp_q8_8 < config_.min_valid_q8_8) ||
                              (inputs.temp_q8_8 > config_.max_valid_q8_8);
    status_.sensor_invalid_live = (!inputs.sensor_valid) || out_of_range;
    status_.temp_crit_live =
        (!status_.sensor_invalid_live) && (inputs.temp_q8_8 >= config_.crit_thresh_q8_8);
    status_.temp_warn_live =
        (!status_.sensor_invalid_live) && (inputs.temp_q8_8 >= config_.warn_thresh_q8_8);

    // 2. Watchdog timer evaluation
    if (inputs.heartbeat_kick) {
        last_heartbeat_time_s_ = t;
    }
    status_.wdt_expired_live =
        config_.watchdog_enabled && ((t - last_heartbeat_time_s_) >= config_.watchdog_timeout_s);
    if (status_.wdt_expired_live && !prev_wdt_expired_) {
        ++status_.watchdog_timeout_count;
    }
    prev_wdt_expired_ = status_.wdt_expired_live;

    // 3. Task deadline monitor evaluation
    if (inputs.task_start) {
        task_active_ = true;
        task_start_time_s_ = t;
    }
    bool deadline_missed_now = false;
    if (config_.deadline_monitor_enabled && task_active_) {
        if ((t - task_start_time_s_) > config_.deadline_limit_s) {
            deadline_missed_now = true;
            task_active_ = false; // Disarm single-shot timer once overrun fires
        }
    }
    if (inputs.task_done) {
        task_active_ = false;
    }
    status_.deadline_missed_live = deadline_missed_now;

    // 4. Sticky fault latching (critical faults latch until cleared AND inactive)
    std::uint16_t live_fault_bits = 0U;
    if (status_.temp_crit_live) {
        live_fault_bits |= FaultFlagBit::kCritOvertemp;
    }
    if (status_.sensor_invalid_live) {
        live_fault_bits |= FaultFlagBit::kSensorInvalid;
    }
    if (status_.wdt_expired_live) {
        live_fault_bits |= FaultFlagBit::kWdtTimeout;
    }
    if (status_.deadline_missed_live) {
        live_fault_bits |= FaultFlagBit::kDeadlineMiss;
    }
    if (status_.temp_warn_live) {
        live_fault_bits |= FaultFlagBit::kWarnSeen;
    }
    if (inputs.sw_fault_inject) {
        live_fault_bits |= FaultFlagBit::kSwFault;
    }

    if (inputs.clear_faults) {
        // Only bits no longer active can clear; persistent live faults remain latched.
        status_.latched_faults = live_fault_bits;
    } else {
        status_.latched_faults |= live_fault_bits;
    }

    // 5. Strict FSM priority arbitration: FAIL_SAFE > INITIALIZE_SETTLE > WARNING > NORMAL
    const bool any_crit_latched =
        (status_.latched_faults & FaultFlagBit::kCriticalMask) != 0U;

    const std::uint16_t clamped_req = std::min<std::uint16_t>(inputs.requested_duty_per_mille, 1000U);

    if (any_crit_latched) {
        status_.state = SafetyState::FailSafe;
        status_.effective_duty_per_mille = config_.safe_duty_per_mille;
        status_.override_active = true;
    } else if (status_.state == SafetyState::Initialize &&
               (t - init_start_time_s_) < config_.initialize_settle_s) {
        status_.state = SafetyState::Initialize;
        status_.effective_duty_per_mille = config_.safe_duty_per_mille;
        status_.override_active = true;
    } else if (status_.temp_warn_live) {
        status_.state = SafetyState::Warning;
        status_.effective_duty_per_mille = clamped_req;
        status_.override_active = false;
    } else {
        status_.state = SafetyState::Normal;
        status_.effective_duty_per_mille = clamped_req;
        status_.override_active = false;
    }

    if (status_.override_active && !prev_override_active_) {
        ++status_.override_activation_count;
    }
    prev_override_active_ = status_.override_active;

    status_.effective_duty_norm = static_cast<double>(status_.effective_duty_per_mille) / 1000.0;
    return status_;
}

double SafetySupervisorRef::next_timeout_time_s() const noexcept {
    double next_t = std::numeric_limits<double>::infinity();
    if (status_.state == SafetyState::Initialize && config_.initialize_settle_s > 0.0) {
        next_t = std::min(next_t, init_start_time_s_ + config_.initialize_settle_s);
    }
    if (config_.watchdog_enabled && !prev_wdt_expired_) {
        next_t = std::min(next_t, last_heartbeat_time_s_ + config_.watchdog_timeout_s);
    }
    if (config_.deadline_monitor_enabled && task_active_) {
        // Schedule first overdue tick (+1 ms) strictly past deadline_limit_s so evaluation sees > limit
        next_t = std::min(next_t, task_start_time_s_ + config_.deadline_limit_s + 0.001);
    }
    return next_t;
}

} // namespace chronos::models
