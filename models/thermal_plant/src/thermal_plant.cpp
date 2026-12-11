#include "chronos/models/thermal_plant.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace chronos::models {

namespace {

void require_finite(double value, const char* name) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
    }
}

} // namespace

ThermalPlant::ThermalPlant(ThermalParameters params) : params_(params) {
    validate_parameters(params_);
    reset();
}

void ThermalPlant::validate_parameters(const ThermalParameters& params) {
    require_finite(params.ambient_temp_c, "ambient_temp_c");
    require_finite(params.initial_temp_c, "initial_temp_c");
    require_finite(params.setpoint_c, "setpoint_c");
    require_finite(params.thermal_resistance_k_w, "thermal_resistance_k_w");
    require_finite(params.thermal_capacitance_j_k, "thermal_capacitance_j_k");
    require_finite(params.nominal_heat_power_w, "nominal_heat_power_w");
    require_finite(params.max_cooling_power_w, "max_cooling_power_w");
    require_finite(params.warning_threshold_c, "warning_threshold_c");
    require_finite(params.critical_threshold_c, "critical_threshold_c");
    require_finite(params.fan_conductance_w_per_k, "fan_conductance_w_per_k");

    if (params.thermal_resistance_k_w <= 0.0) {
        throw std::invalid_argument("thermal_resistance_k_w must be strictly positive");
    }
    if (params.thermal_capacitance_j_k <= 0.0) {
        throw std::invalid_argument("thermal_capacitance_j_k must be strictly positive");
    }
    if (params.nominal_heat_power_w < 0.0) {
        throw std::invalid_argument("nominal_heat_power_w must be non-negative");
    }
    if (params.max_cooling_power_w < 0.0) {
        throw std::invalid_argument("max_cooling_power_w must be non-negative");
    }
    if (params.fan_conductance_w_per_k < 0.0) {
        throw std::invalid_argument("fan_conductance_w_per_k must be non-negative");
    }
    if (params.warning_threshold_c > params.critical_threshold_c) {
        throw std::invalid_argument("warning_threshold_c must not exceed critical_threshold_c");
    }
}

double ThermalPlant::clamp_command(double cooling_command) {
    require_finite(cooling_command, "cooling_command");
    return std::clamp(cooling_command, 0.0, 1.0);
}

void ThermalPlant::validate_inputs(const ThermalInputs& inputs) const {
    require_finite(inputs.ambient_temp_c, "inputs.ambient_temp_c");
    require_finite(inputs.heat_power_w, "inputs.heat_power_w");
    require_finite(inputs.cooling_command, "inputs.cooling_command");
    if (inputs.heat_power_w < 0.0) {
        throw std::invalid_argument("inputs.heat_power_w must be non-negative");
    }
}

void ThermalPlant::reset() {
    inputs_.ambient_temp_c = params_.ambient_temp_c;
    inputs_.heat_power_w = params_.nominal_heat_power_w;
    inputs_.cooling_command = 0.0;

    state_.time_s = 0.0;
    state_.temperature_c = params_.initial_temp_c;
    refresh_derived_state();
}

void ThermalPlant::set_inputs(const ThermalInputs& inputs) {
    validate_inputs(inputs);
    inputs_.ambient_temp_c = inputs.ambient_temp_c;
    inputs_.heat_power_w = inputs.heat_power_w;
    inputs_.cooling_command = clamp_command(inputs.cooling_command);
    refresh_derived_state();
}

const ThermalState& ThermalPlant::step(double dt_s, IntegrationMethod method) {
    require_finite(dt_s, "dt_s");
    if (dt_s < 0.0) {
        throw std::invalid_argument("dt_s must be non-negative");
    }
    if (dt_s == 0.0) {
        refresh_derived_state();
        return state_;
    }

    const double T0 = state_.temperature_c;
    double T1 = T0;

    switch (method) {
    case IntegrationMethod::ExactAnalytical:
        T1 = analytical_temperature_after(T0, dt_s, inputs_);
        break;
    case IntegrationMethod::ForwardEuler:
        T1 = T0 + dt_s * derivative_c_per_s(T0, inputs_);
        break;
    case IntegrationMethod::RK4: {
        const double k1 = derivative_c_per_s(T0, inputs_);
        const double k2 = derivative_c_per_s(T0 + 0.5 * dt_s * k1, inputs_);
        const double k3 = derivative_c_per_s(T0 + 0.5 * dt_s * k2, inputs_);
        const double k4 = derivative_c_per_s(T0 + dt_s * k3, inputs_);
        T1 = T0 + (dt_s / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        break;
    }
    }

    state_.time_s += dt_s;
    state_.temperature_c = T1;
    refresh_derived_state();
    return state_;
}

const ThermalState& ThermalPlant::step(double dt_s,
                                       const ThermalInputs& inputs,
                                       IntegrationMethod method) {
    set_inputs(inputs);
    return step(dt_s, method);
}

const ThermalState& ThermalPlant::advance_substepped(double dt_s,
                                                     double max_substep_s,
                                                     IntegrationMethod method) {
    require_finite(dt_s, "dt_s");
    require_finite(max_substep_s, "max_substep_s");
    if (dt_s < 0.0) {
        throw std::invalid_argument("dt_s must be non-negative");
    }
    if (max_substep_s <= 0.0) {
        throw std::invalid_argument("max_substep_s must be strictly positive");
    }
    if (method == IntegrationMethod::ExactAnalytical || dt_s <= max_substep_s) {
        return step(dt_s, method);
    }

    const std::int64_t full_steps = static_cast<std::int64_t>(std::floor(dt_s / max_substep_s));
    const double remainder = dt_s - static_cast<double>(full_steps) * max_substep_s;
    for (std::int64_t i = 0; i < full_steps; ++i) {
        step(max_substep_s, method);
    }
    if (remainder > 0.0) {
        step(remainder, method);
    }
    return state_;
}

double ThermalPlant::time_constant_s() const noexcept {
    return params_.thermal_resistance_k_w * params_.thermal_capacitance_j_k;
}

double ThermalPlant::equilibrium_temperature(double ambient_temp_c,
                                             double heat_power_w,
                                             double cooling_command) const {
    require_finite(ambient_temp_c, "ambient_temp_c");
    require_finite(heat_power_w, "heat_power_w");
    const double u = clamp_command(cooling_command);
    if (params_.cooling_mode == CoolingModelMode::ConvectiveAmbientLimited) {
        const double total_conductance =
            (1.0 / params_.thermal_resistance_k_w) + params_.fan_conductance_w_per_k * u;
        return ambient_temp_c + (heat_power_w / total_conductance);
    }
    return ambient_temp_c +
           params_.thermal_resistance_k_w * (heat_power_w - params_.max_cooling_power_w * u);
}

double ThermalPlant::analytical_temperature_after(double t0_temp_c,
                                                  double dt_s,
                                                  const ThermalInputs& inputs) const {
    require_finite(t0_temp_c, "t0_temp_c");
    require_finite(dt_s, "dt_s");
    if (dt_s < 0.0) {
        throw std::invalid_argument("dt_s must be non-negative");
    }
    validate_inputs(inputs);

    if (params_.cooling_mode == CoolingModelMode::ConvectiveAmbientLimited) {
        const double u = clamp_command(inputs.cooling_command);
        const double g_base = 1.0 / params_.thermal_resistance_k_w;
        const double g_tot =
            (t0_temp_c >= inputs.ambient_temp_c) ? (g_base + params_.fan_conductance_w_per_k * u)
                                                 : g_base;
        const double t_inf = inputs.ambient_temp_c + (inputs.heat_power_w / g_tot);
        const double tau_eff = params_.thermal_capacitance_j_k / g_tot;
        return t0_temp_c + (t_inf - t0_temp_c) * (-std::expm1(-dt_s / tau_eff));
    }

    const double t_inf =
        equilibrium_temperature(inputs.ambient_temp_c, inputs.heat_power_w, inputs.cooling_command);
    const double tau = time_constant_s();
    // Use -expm1(-dt / tau) to preserve full double precision when dt << tau.
    return t0_temp_c + (t_inf - t0_temp_c) * (-std::expm1(-dt_s / tau));
}

double ThermalPlant::derivative_c_per_s(double temp_c, const ThermalInputs& inputs) const {
    require_finite(temp_c, "temp_c");
    validate_inputs(inputs);
    const double u = clamp_command(inputs.cooling_command);
    const double heat_loss_w = (temp_c - inputs.ambient_temp_c) / params_.thermal_resistance_k_w;
    if (params_.cooling_mode == CoolingModelMode::ConvectiveAmbientLimited) {
        const double delta_t_pos = std::max(0.0, temp_c - inputs.ambient_temp_c);
        const double fan_w = params_.fan_conductance_w_per_k * u * delta_t_pos;
        return (inputs.heat_power_w - heat_loss_w - fan_w) / params_.thermal_capacitance_j_k;
    }
    const double cooling_w = params_.max_cooling_power_w * u;
    return (inputs.heat_power_w - heat_loss_w - cooling_w) / params_.thermal_capacitance_j_k;
}

double ThermalPlant::steady_state_cooling_command(double target_temp_c,
                                                  double ambient_temp_c,
                                                  double heat_power_w) const {
    require_finite(target_temp_c, "target_temp_c");
    require_finite(ambient_temp_c, "ambient_temp_c");
    require_finite(heat_power_w, "heat_power_w");
    if (params_.max_cooling_power_w <= 0.0) {
        throw std::domain_error("max_cooling_power_w must be positive to compute cooling command");
    }
    const double required_cooling_w =
        heat_power_w - (target_temp_c - ambient_temp_c) / params_.thermal_resistance_k_w;
    return required_cooling_w / params_.max_cooling_power_w;
}

void ThermalPlant::refresh_derived_state() {
    state_.ambient_temp_c = inputs_.ambient_temp_c;
    state_.heat_power_w = inputs_.heat_power_w;
    state_.cooling_command_clamped = clamp_command(inputs_.cooling_command);
    state_.dT_dt_c_per_s = derivative_c_per_s(state_.temperature_c, inputs_);
    state_.warning_active = state_.temperature_c >= params_.warning_threshold_c;
    state_.critical_active = state_.temperature_c >= params_.critical_threshold_c;
}

} // namespace chronos::models
