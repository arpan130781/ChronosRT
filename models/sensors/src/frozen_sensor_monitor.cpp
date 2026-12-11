#include "chronos/models/frozen_sensor_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chronos::models {

FrozenSensorMonitor::FrozenSensorMonitor(FrozenMonitorConfig cfg) : cfg_(cfg) {
    ThermalPlant::validate_parameters(cfg_.plant_params);
    if (!std::isfinite(cfg_.dual_discrepancy_threshold_c) ||
        cfg_.dual_discrepancy_threshold_c <= 0.0) {
        throw std::invalid_argument("dual_discrepancy_threshold_c must be finite and positive");
    }
    if (cfg_.discrepancy_persist_count == 0U || cfg_.flat_persist_count == 0U) {
        throw std::invalid_argument("persistence counts must be positive");
    }
    if (!std::isfinite(cfg_.residual_threshold_c) || cfg_.residual_threshold_c <= 0.0 ||
        !std::isfinite(cfg_.excitation_min_delta_c) || cfg_.excitation_min_delta_c <= 0.0 ||
        !std::isfinite(cfg_.frozen_flat_band_c) || cfg_.frozen_flat_band_c < 0.0) {
        throw std::invalid_argument("residual/excitation thresholds must be finite and valid");
    }
    reset(cfg_.plant_params.initial_temp_c);
}

void FrozenSensorMonitor::reset(double initial_temp_c) {
    status_ = FrozenDetectionStatus{};
    status_.predicted_temp_c = initial_temp_c;
    dual_mismatch_streak_ = 0U;
    has_observer_ = false;
    last_obs_time_s_ = 0.0;
    obs_temp_c_ = initial_temp_c;
    ref_obs_temp_c_ = initial_temp_c;
    ref_meas_temp_c_ = initial_temp_c;
    flat_streak_ = 0U;
}

FrozenDetectionStatus FrozenSensorMonitor::update_dual(const TemperatureReading& primary,
                                                       const TemperatureReading& redundant) {
    if (!primary.valid || !redundant.valid ||
        !std::isfinite(primary.temperature_c) || !std::isfinite(redundant.temperature_c)) {
        return status_;
    }

    status_.dual_diff_c = std::abs(primary.temperature_c - redundant.temperature_c);
    if (status_.dual_diff_c > cfg_.dual_discrepancy_threshold_c) {
        ++dual_mismatch_streak_;
        if (dual_mismatch_streak_ >= cfg_.discrepancy_persist_count) {
            status_.dual_discrepancy_fault = true;
        }
    } else {
        dual_mismatch_streak_ = 0U;
        status_.dual_discrepancy_fault = false;
    }
    return status_;
}

FrozenDetectionStatus FrozenSensorMonitor::update_residual(double timestamp_s,
                                                           const TemperatureReading& primary,
                                                           double cooling_command_u) {
    if (!std::isfinite(timestamp_s) || !primary.valid || !std::isfinite(primary.temperature_c)) {
        return status_;
    }

    if (!has_observer_) {
        has_observer_ = true;
        last_obs_time_s_ = timestamp_s;
        obs_temp_c_ = primary.temperature_c;
        ref_obs_temp_c_ = obs_temp_c_;
        ref_meas_temp_c_ = primary.temperature_c;
        status_.predicted_temp_c = obs_temp_c_;
        status_.model_residual_c = 0.0;
        status_.predicted_excursion_c = 0.0;
        return status_;
    }

    const double dt_s = timestamp_s - last_obs_time_s_;
    if (dt_s <= 0.0) {
        return status_;
    }

    // Exact zero-order-hold thermal step matching nominal first-order plant physics.
    const double u_clamped = std::clamp(cooling_command_u, 0.0, 1.0);
    const double r_th = cfg_.plant_params.thermal_resistance_k_w;
    const double tau_s = r_th * cfg_.plant_params.thermal_capacitance_j_k;
    const double t_eq = cfg_.plant_params.ambient_temp_c +
                        r_th * (cfg_.plant_params.nominal_heat_power_w -
                                cfg_.plant_params.max_cooling_power_w * u_clamped);
    obs_temp_c_ = t_eq + (obs_temp_c_ - t_eq) * std::exp(-dt_s / tau_s);
    last_obs_time_s_ = timestamp_s;

    status_.predicted_temp_c = obs_temp_c_;
    status_.model_residual_c = primary.temperature_c - obs_temp_c_;
    status_.predicted_excursion_c = std::abs(obs_temp_c_ - ref_obs_temp_c_);

    const double meas_delta = std::abs(primary.temperature_c - ref_meas_temp_c_);
    if (meas_delta <= cfg_.frozen_flat_band_c) {
        ++flat_streak_;
    } else {
        flat_streak_ = 0U;
        ref_meas_temp_c_ = primary.temperature_c;
        ref_obs_temp_c_ = obs_temp_c_;
        status_.residual_frozen_fault = false;
    }

    // Flag single-sensor freeze only when observer predicts clear thermal excursion while
    // measurements remain nearly invariant and deviate meaningfully from predicted temperature.
    if (flat_streak_ >= cfg_.flat_persist_count &&
        status_.predicted_excursion_c >= cfg_.excitation_min_delta_c &&
        std::abs(status_.model_residual_c) >= cfg_.residual_threshold_c) {
        status_.residual_frozen_fault = true;
    }

    return status_;
}

} // namespace chronos::models
