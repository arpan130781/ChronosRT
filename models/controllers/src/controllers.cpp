#include "chronos/models/controllers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::models {

namespace {

void require_finite_val(double v, const char* name) {
    if (!std::isfinite(v)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
    }
}

bool evaluate_packet_stream(double current_time_s,
                            const TemperatureReading& reading,
                            double stale_timeout_s,
                            PacketStreamState& stream,
                            ControllerHealth& out_health) {
    require_finite_val(current_time_s, "current_time_s");
    if (current_time_s < 0.0) {
        throw std::invalid_argument("current_time_s must be non-negative");
    }

    if (!reading.valid || !std::isfinite(reading.temperature_c) ||
        !std::isfinite(reading.timestamp_s) || reading.timestamp_s < 0.0 ||
        reading.timestamp_s > (current_time_s + 1e-12)) {
        ++stream.rejected_invalid;
        out_health = ControllerHealth::InvalidSensorFallback;
        return false;
    }

    constexpr std::uint64_t kWrapHalfSpace = (1ULL << 63);
    if (!stream.has_valid_sample) {
        if ((current_time_s - reading.timestamp_s) > stale_timeout_s) {
            ++stream.rejected_stale;
            out_health = ControllerHealth::StaleSensorFallback;
            return false;
        }
        stream.has_valid_sample = true;
        stream.last_fresh_time_s = reading.timestamp_s;
        stream.last_sequence = reading.sequence;
        out_health = ControllerHealth::Normal;
        return true;
    }

    if (reading.sequence == stream.last_sequence &&
        reading.timestamp_s <= (stream.last_fresh_time_s + 1e-12)) {
        if ((current_time_s - stream.last_fresh_time_s) > stale_timeout_s) {
            ++stream.rejected_stale;
            out_health = ControllerHealth::StaleSensorFallback;
        } else {
            ++stream.rejected_duplicate;
            out_health = ControllerHealth::DuplicatePacketRejected;
        }
        return false;
    }

    if ((reading.timestamp_s + 1e-12) < stream.last_fresh_time_s) {
        ++stream.rejected_out_of_order;
        out_health = ControllerHealth::OutOfOrderPacketRejected;
        return false;
    }

    const std::uint64_t seq_diff = reading.sequence - stream.last_sequence;
    const bool modular_forward = (seq_diff > 0ULL) && (seq_diff < kWrapHalfSpace);
    const bool valid_seq_reset =
        !modular_forward && (reading.sequence <= 1ULL) &&
        (reading.timestamp_s > (stream.last_fresh_time_s + 1e-12));

    if (!modular_forward && !valid_seq_reset) {
        ++stream.rejected_out_of_order;
        out_health = ControllerHealth::OutOfOrderPacketRejected;
        return false;
    }

    if ((current_time_s - reading.timestamp_s) > stale_timeout_s) {
        ++stream.rejected_stale;
        out_health = ControllerHealth::StaleSensorFallback;
        return false;
    }

    if (valid_seq_reset) {
        ++stream.sequence_resets;
    }
    stream.last_fresh_time_s = reading.timestamp_s;
    stream.last_sequence = reading.sequence;
    out_health = ControllerHealth::Normal;
    return true;
}

double fallback_or_hold_duty(double current_time_s,
                             double stale_timeout_s,
                             const PacketStreamState& stream,
                             ControllerHealth health,
                             double last_command,
                             double safe_fallback_duty) noexcept {
    if (health == ControllerHealth::DuplicatePacketRejected ||
        health == ControllerHealth::OutOfOrderPacketRejected) {
        if (stream.has_valid_sample &&
            (current_time_s - stream.last_fresh_time_s) <= stale_timeout_s) {
            return last_command;
        }
    }
    return safe_fallback_duty;
}

} // namespace

OpenLoopController::OpenLoopController(double fixed_duty) {
    set_duty(fixed_duty);
}

void OpenLoopController::set_duty(double fixed_duty) {
    require_finite_val(fixed_duty, "fixed_duty");
    fixed_duty_ = std::clamp(fixed_duty, 0.0, 1.0);
}

ControlDecision OpenLoopController::update(double current_time_s,
                                           const TemperatureReading& reading) const {
    require_finite_val(current_time_s, "current_time_s");
    ControlDecision dec;
    dec.duty_command = fixed_duty_;
    dec.filtered_temp_c = std::isfinite(reading.temperature_c) ? reading.temperature_c : 0.0;
    dec.health = reading.valid ? ControllerHealth::Normal : ControllerHealth::InvalidSensorFallback;
    return dec;
}

HysteresisController::HysteresisController(HysteresisParameters params) : params_(params) {
    validate_parameters(params_);
    reset();
}

void HysteresisController::validate_parameters(const HysteresisParameters& params) {
    require_finite_val(params.setpoint_c, "setpoint_c");
    require_finite_val(params.hysteresis_half_band_c, "hysteresis_half_band_c");
    require_finite_val(params.low_duty, "low_duty");
    require_finite_val(params.high_duty, "high_duty");
    require_finite_val(params.stale_timeout_s, "stale_timeout_s");
    require_finite_val(params.safe_fallback_duty, "safe_fallback_duty");

    if (params.hysteresis_half_band_c < 0.0) {
        throw std::invalid_argument("hysteresis_half_band_c must be non-negative");
    }
    if (params.low_duty < 0.0 || params.low_duty > 1.0 || params.high_duty < 0.0 ||
        params.high_duty > 1.0 || params.low_duty > params.high_duty) {
        throw std::invalid_argument("low_duty and high_duty must satisfy 0 <= low <= high <= 1");
    }
    if (params.stale_timeout_s <= 0.0) {
        throw std::invalid_argument("stale_timeout_s must be strictly positive");
    }
    if (params.safe_fallback_duty < 0.0 || params.safe_fallback_duty > 1.0) {
        throw std::invalid_argument("safe_fallback_duty must be in [0, 1]");
    }
}

void HysteresisController::reset() {
    cooling_on_ = false;
    last_duty_command_ = params_.low_duty;
    stream_state_ = PacketStreamState{};
}

void HysteresisController::set_setpoint_c(double setpoint_c) {
    require_finite_val(setpoint_c, "setpoint_c");
    params_.setpoint_c = setpoint_c;
}

ControlDecision HysteresisController::update(double current_time_s,
                                             const TemperatureReading& reading) {
    ControlDecision dec;
    if (!evaluate_packet_stream(current_time_s,
                                reading,
                                params_.stale_timeout_s,
                                stream_state_,
                                dec.health)) {
        dec.duty_command = fallback_or_hold_duty(current_time_s,
                                                 params_.stale_timeout_s,
                                                 stream_state_,
                                                 dec.health,
                                                 last_duty_command_,
                                                 params_.safe_fallback_duty);
        dec.filtered_temp_c = std::numeric_limits<double>::quiet_NaN();
        return dec;
    }

    const double upper = params_.setpoint_c + params_.hysteresis_half_band_c;
    const double lower = params_.setpoint_c - params_.hysteresis_half_band_c;
    if (reading.temperature_c >= upper) {
        cooling_on_ = true;
    } else if (reading.temperature_c <= lower) {
        cooling_on_ = false;
    }

    dec.filtered_temp_c = reading.temperature_c;
    dec.error_c = reading.temperature_c - params_.setpoint_c;
    dec.duty_command = cooling_on_ ? params_.high_duty : params_.low_duty;
    last_duty_command_ = dec.duty_command;
    return dec;
}

PIController::PIController(PIParameters params) : params_(params) {
    validate_parameters(params_);
    reset();
}

void PIController::validate_parameters(const PIParameters& params) {
    require_finite_val(params.setpoint_c, "setpoint_c");
    require_finite_val(params.kp, "kp");
    require_finite_val(params.ki, "ki");
    require_finite_val(params.sample_time_s, "sample_time_s");
    require_finite_val(params.min_duty, "min_duty");
    require_finite_val(params.max_duty, "max_duty");
    require_finite_val(params.ema_alpha, "ema_alpha");
    require_finite_val(params.stale_timeout_s, "stale_timeout_s");
    require_finite_val(params.safe_fallback_duty, "safe_fallback_duty");

    if (params.kp < 0.0 || params.ki < 0.0) {
        throw std::invalid_argument("kp and ki must be non-negative");
    }
    if (params.sample_time_s <= 0.0) {
        throw std::invalid_argument("sample_time_s must be strictly positive");
    }
    if (params.min_duty < 0.0 || params.max_duty > 1.0 || params.min_duty > params.max_duty) {
        throw std::invalid_argument("min_duty and max_duty must satisfy 0 <= min <= max <= 1");
    }
    if (params.ema_alpha <= 0.0 || params.ema_alpha > 1.0) {
        throw std::invalid_argument("ema_alpha must be in (0.0, 1.0]");
    }
    if (params.stale_timeout_s <= 0.0) {
        throw std::invalid_argument("stale_timeout_s must be strictly positive");
    }
    if (params.safe_fallback_duty < 0.0 || params.safe_fallback_duty > 1.0) {
        throw std::invalid_argument("safe_fallback_duty must be in [0, 1]");
    }
}

std::pair<double, double> PIController::tune_pole_placement(double tau_th_s,
                                                            double k_dc_c,
                                                            double damping_zeta,
                                                            double natural_freq_rad_s) {
    require_finite_val(tau_th_s, "tau_th_s");
    require_finite_val(k_dc_c, "k_dc_c");
    require_finite_val(damping_zeta, "damping_zeta");
    require_finite_val(natural_freq_rad_s, "natural_freq_rad_s");
    if (tau_th_s <= 0.0 || k_dc_c <= 0.0 || damping_zeta <= 0.0 || natural_freq_rad_s <= 0.0) {
        throw std::invalid_argument("pole-placement parameters must be strictly positive");
    }

    const double kp = (2.0 * damping_zeta * natural_freq_rad_s * tau_th_s - 1.0) / k_dc_c;
    const double ki = (natural_freq_rad_s * natural_freq_rad_s * tau_th_s) / k_dc_c;
    return {std::max(0.0, kp), ki};
}

void PIController::reset() {
    integral_state_ = 0.0;
    has_filter_state_ = false;
    filtered_temp_c_ = 25.0;
    has_last_update_time_ = false;
    last_update_time_s_ = 0.0;
    last_dt_s_ = 0.0;
    last_duty_command_ = params_.min_duty;
    stream_state_ = PacketStreamState{};
}

void PIController::set_setpoint_c(double setpoint_c) {
    require_finite_val(setpoint_c, "setpoint_c");
    params_.setpoint_c = setpoint_c;
}

void PIController::set_gains(double kp, double ki) {
    require_finite_val(kp, "kp");
    require_finite_val(ki, "ki");
    if (kp < 0.0 || ki < 0.0) {
        throw std::invalid_argument("kp and ki must be non-negative");
    }
    params_.kp = kp;
    params_.ki = ki;
}

ControlDecision PIController::update(double current_time_s, const TemperatureReading& reading) {
    ControlDecision dec;
    if (!evaluate_packet_stream(current_time_s,
                                reading,
                                params_.stale_timeout_s,
                                stream_state_,
                                dec.health)) {
        dec.duty_command = fallback_or_hold_duty(current_time_s,
                                                 params_.stale_timeout_s,
                                                 stream_state_,
                                                 dec.health,
                                                 last_duty_command_,
                                                 params_.safe_fallback_duty);
        dec.filtered_temp_c =
            has_filter_state_ ? filtered_temp_c_ : std::numeric_limits<double>::quiet_NaN();
        dec.integral_term = integral_state_;
        return dec;
    }

    double dt_s = params_.sample_time_s;
    if (params_.integration_policy == IntegrationDtPolicy::ElapsedTime) {
        if (!has_last_update_time_) {
            dt_s = 0.0;
            has_last_update_time_ = true;
        } else {
            dt_s = std::clamp(current_time_s - last_update_time_s_, 0.0, params_.stale_timeout_s);
        }
    }
    last_update_time_s_ = current_time_s;
    last_dt_s_ = dt_s;

    if (!has_filter_state_) {
        filtered_temp_c_ = reading.temperature_c;
        has_filter_state_ = true;
    } else {
        filtered_temp_c_ =
            params_.ema_alpha * reading.temperature_c + (1.0 - params_.ema_alpha) * filtered_temp_c_;
    }

    // Cooling polarity: positive error (T > T_set) drives positive cooling command u.
    const double error = filtered_temp_c_ - params_.setpoint_c;
    const double p_term = params_.kp * error;
    const double candidate_i = integral_state_ + params_.ki * error * dt_s;
    const double raw_u = p_term + candidate_i;
    const double sat_u = std::clamp(raw_u, params_.min_duty, params_.max_duty);
    const bool is_saturated = (sat_u != raw_u);

    if (params_.anti_windup_enabled) {
        const bool windup_upper = (raw_u > params_.max_duty) && (error > 0.0);
        const bool windup_lower = (raw_u < params_.min_duty) && (error < 0.0);
        if (!windup_upper && !windup_lower) {
            integral_state_ = std::clamp(candidate_i, params_.min_duty, params_.max_duty);
        }
        const double bounded_raw = p_term + integral_state_;
        dec.unsaturated_output = bounded_raw;
        dec.duty_command = std::clamp(bounded_raw, params_.min_duty, params_.max_duty);
        dec.saturated = (dec.duty_command != bounded_raw);
    } else {
        integral_state_ = candidate_i;
        dec.unsaturated_output = raw_u;
        dec.duty_command = sat_u;
        dec.saturated = is_saturated;
    }

    last_duty_command_ = dec.duty_command;
    dec.filtered_temp_c = filtered_temp_c_;
    dec.error_c = error;
    dec.proportional_term = p_term;
    dec.integral_term = integral_state_;
    return dec;
}

ControlPerformanceMetrics compute_control_metrics(
    const std::vector<ControlTrajectorySample>& samples,
    double settling_band_c,
    double steady_window_s) {
    if (samples.size() < 2U) {
        throw std::invalid_argument("compute_control_metrics requires at least 2 samples");
    }
    if (settling_band_c <= 0.0 || steady_window_s <= 0.0) {
        throw std::invalid_argument("settling_band_c and steady_window_s must be positive");
    }

    ControlPerformanceMetrics m;
    m.max_temp_c = samples.front().plant_temp_c;
    m.min_temp_c = samples.front().plant_temp_c;
    m.final_temp_c = samples.back().plant_temp_c;

    double total_duration = 0.0;
    double sat_duration = 0.0;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        m.max_temp_c = std::max(m.max_temp_c, s.plant_temp_c);
        m.min_temp_c = std::min(m.min_temp_c, s.plant_temp_c);
        m.overshoot_c = std::max(m.overshoot_c, s.plant_temp_c - s.setpoint_c);
        if (i > 0U) {
            const auto& prev = samples[i - 1U];
            const double dt = s.time_s - prev.time_s;
            if (dt < 0.0) {
                throw std::invalid_argument("trajectory timestamps must be non-decreasing");
            }
            const double err0 = std::abs(prev.plant_temp_c - prev.setpoint_c);
            const double err1 = std::abs(s.plant_temp_c - s.setpoint_c);
            m.iae_c_s += 0.5 * (err0 + err1) * dt;
            m.control_effort_s += prev.duty * dt;
            m.total_variation_u += std::abs(s.duty - prev.duty);
            total_duration += dt;
            if (prev.duty <= 1e-9 || prev.duty >= 1.0 - 1e-9) {
                sat_duration += dt;
            }
        }
    }
    if (total_duration > 0.0) {
        m.mean_duty = m.control_effort_s / total_duration;
        m.saturation_fraction = sat_duration / total_duration;
    }

    // Steady-state error averaged over trailing window.
    const double t_end = samples.back().time_s;
    const double t_ss_start = t_end - steady_window_s;
    double ss_err_sum = 0.0;
    std::size_t ss_count = 0U;
    for (const auto& s : samples) {
        if (s.time_s >= t_ss_start) {
            ss_err_sum += (s.plant_temp_c - s.setpoint_c);
            ++ss_count;
        }
    }
    if (ss_count > 0U) {
        m.steady_state_error_c = std::abs(ss_err_sum / static_cast<double>(ss_count));
    }

    // Settling time: earliest timestamp after which error stays within +/- settling_band_c.
    bool inside_at_end =
        std::abs(samples.back().plant_temp_c - samples.back().setpoint_c) <= settling_band_c;
    if (inside_at_end) {
        std::size_t idx = samples.size() - 1U;
        while (idx > 0U &&
               std::abs(samples[idx - 1U].plant_temp_c - samples[idx - 1U].setpoint_c) <=
                   settling_band_c) {
            --idx;
        }
        m.settling_time_s = samples[idx].time_s;
    } else {
        m.settling_time_s = -1.0;
    }

    return m;
}

} // namespace chronos::models
