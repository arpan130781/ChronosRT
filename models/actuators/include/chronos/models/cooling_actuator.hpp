#ifndef CHRONOS_MODELS_COOLING_ACTUATOR_HPP
#define CHRONOS_MODELS_COOLING_ACTUATOR_HPP

#include <cstdint>

namespace chronos::models {

struct ActuatorParameters {
    std::uint16_t pwm_resolution_steps = 1000U; ///< 1000 steps => 0.1% duty resolution
    double safe_override_duty = 1.0;            ///< Duty applied when safety override active
};

struct ActuatorStatus {
    double requested_duty = 0.0;
    double effective_duty = 0.0;
    std::uint16_t pwm_per_mille = 0U;
    bool safety_override = false;
    double cumulative_effort_s = 0.0;
    double cumulative_variation = 0.0;
};

/**
 * @brief Cooling actuator converting effective commands into quantized plant duty cycles.
 */
class CoolingActuator {
  public:
    explicit CoolingActuator(ActuatorParameters params = ActuatorParameters{});

    static void validate_parameters(const ActuatorParameters& params);

    void reset();

    /// Apply controller duty with optional safety override and integrate effort over dt_s.
    ActuatorStatus apply(double requested_duty, bool safety_override, double dt_s);

    [[nodiscard]] const ActuatorStatus& status() const noexcept { return status_; }
    [[nodiscard]] const ActuatorParameters& parameters() const noexcept { return params_; }

  private:
    ActuatorParameters params_;
    ActuatorStatus status_;
    bool has_previous_ = false;
    double prev_effective_duty_ = 0.0;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_COOLING_ACTUATOR_HPP
