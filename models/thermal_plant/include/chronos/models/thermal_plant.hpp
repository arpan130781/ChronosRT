#ifndef CHRONOS_MODELS_THERMAL_PLANT_HPP
#define CHRONOS_MODELS_THERMAL_PLANT_HPP

#include <cstdint>

namespace chronos::models {

/**
 * @brief Physical parameters for the first-order lumped enclosure thermal model.
 *
 * Differential equation:
 *   C_th * dT/dt = P_heat - (T - T_amb) / R_th - P_cool * u
 * where u is clamped to [0, 1].
 *
 * Default values are initial educational simulation parameters, not measured
 * properties of physical industrial equipment.
 */
enum class CoolingModelMode : std::uint8_t {
    ActiveConstantPower = 0U,      ///< Idealized active refrigeration sink (-P_cool * u, can cool below T_amb)
    ConvectiveAmbientLimited = 1U  ///< Physical forced-air fan conductance (-G_fan * u * max(0, T - T_amb) >= T_amb)
};

struct ThermalParameters {
    double ambient_temp_c = 25.0;          ///< T_amb [degC]
    double initial_temp_c = 25.0;          ///< T(0) [degC]
    double setpoint_c = 35.0;              ///< Nominal target temperature [degC]
    double thermal_resistance_k_w = 0.5;   ///< R_th [K/W]
    double thermal_capacitance_j_k = 200.0; ///< C_th [J/K]
    double nominal_heat_power_w = 60.0;    ///< P_heat [W]
    double max_cooling_power_w = 100.0;    ///< P_cool [W] (used in ActiveConstantPower mode)
    double warning_threshold_c = 45.0;     ///< Warning threshold [degC]
    double critical_threshold_c = 55.0;    ///< Critical threshold [degC]
    double fan_conductance_w_per_k = 5.0;  ///< Max convective conductance G_fan [W/K] in ConvectiveAmbientLimited
    CoolingModelMode cooling_mode = CoolingModelMode::ActiveConstantPower;
};

/**
 * @brief Supported integration strategies for advancing the thermal ODE.
 */
enum class IntegrationMethod {
    ExactAnalytical, ///< Closed-form exponential integration for piecewise-constant inputs
    ForwardEuler,    ///< Explicit 1st-order Euler step (educational baseline)
    RK4              ///< Classical 4th-order Runge-Kutta step
};

/**
 * @brief Exogenous inputs held piecewise-constant across a simulation step.
 */
struct ThermalInputs {
    double ambient_temp_c = 25.0; ///< Ambient temperature T_amb [degC]
    double heat_power_w = 60.0;   ///< Internal thermal load P_heat [W]
    double cooling_command = 0.0; ///< Normalized cooling command u (saturated to [0, 1])
};

/**
 * @brief Observable state snapshot of the thermal enclosure plant.
 */
struct ThermalState {
    double time_s = 0.0;
    double temperature_c = 25.0;
    double ambient_temp_c = 25.0;
    double heat_power_w = 60.0;
    double cooling_command_clamped = 0.0;
    double dT_dt_c_per_s = 0.0;
    bool warning_active = false;
    bool critical_active = false;
};

/**
 * @brief First-order lumped thermal plant with analytical and numerical solvers.
 */
class ThermalPlant {
  public:
    explicit ThermalPlant(ThermalParameters params = ThermalParameters{});

    /// @brief Validate physical parameter invariants; throws std::invalid_argument on error.
    static void validate_parameters(const ThermalParameters& params);

    /// @brief Validate and saturate normalized actuator command into [0.0, 1.0].
    static double clamp_command(double cooling_command);

    /// @brief Reset plant temperature, clock, and inputs to configured initial conditions.
    void reset();

    /// @brief Update exogenous inputs without advancing simulation time.
    void set_inputs(const ThermalInputs& inputs);

    /// @brief Advance plant state by dt_s >= 0 using current inputs.
    const ThermalState& step(double dt_s,
                             IntegrationMethod method = IntegrationMethod::ExactAnalytical);

    /// @brief Update inputs and advance plant state by dt_s >= 0.
    const ThermalState& step(double dt_s,
                             const ThermalInputs& inputs,
                             IntegrationMethod method = IntegrationMethod::ExactAnalytical);

    /// @brief Advance by dt_s subdivided so each step is at most max_substep_s.
    const ThermalState& advance_substepped(double dt_s,
                                           double max_substep_s,
                                           IntegrationMethod method);

    /// @brief Thermal time constant tau = R_th * C_th [s].
    [[nodiscard]] double time_constant_s() const noexcept;

    /// @brief Steady-state equilibrium temperature for constant inputs [degC].
    [[nodiscard]] double equilibrium_temperature(double ambient_temp_c,
                                                 double heat_power_w,
                                                 double cooling_command) const;

    /// @brief Closed-form temperature evolution after dt_s from t0_temp_c under constant inputs.
    [[nodiscard]] double analytical_temperature_after(double t0_temp_c,
                                                      double dt_s,
                                                      const ThermalInputs& inputs) const;

    /// @brief Instantaneous derivative dT/dt [degC/s] at temperature temp_c and inputs.
    [[nodiscard]] double derivative_c_per_s(double temp_c, const ThermalInputs& inputs) const;

    /// @brief Required normalized cooling command u* to hold target_temp_c (unclamped if infeasible).
    [[nodiscard]] double steady_state_cooling_command(double target_temp_c,
                                                      double ambient_temp_c,
                                                      double heat_power_w) const;

    [[nodiscard]] const ThermalParameters& parameters() const noexcept { return params_; }
    [[nodiscard]] const ThermalState& state() const noexcept { return state_; }
    [[nodiscard]] const ThermalInputs& inputs() const noexcept { return inputs_; }

  private:
    void validate_inputs(const ThermalInputs& inputs) const;
    void refresh_derived_state();

    ThermalParameters params_;
    ThermalInputs inputs_;
    ThermalState state_;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_THERMAL_PLANT_HPP
