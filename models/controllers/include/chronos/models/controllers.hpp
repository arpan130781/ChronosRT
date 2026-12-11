#ifndef CHRONOS_MODELS_CONTROLLERS_HPP
#define CHRONOS_MODELS_CONTROLLERS_HPP

#include "chronos/models/temperature_sensor.hpp"

#include <cstdint>
#include <utility>
#include <vector>

namespace chronos::models {

enum class ControllerHealth {
    Normal,
    InvalidSensorFallback,
    StaleSensorFallback,
    DuplicatePacketRejected,
    OutOfOrderPacketRejected,
    FrozenSensorDetected
};

enum class IntegrationDtPolicy {
    ElapsedTime = 0,
    FixedSamplePeriod = 1
};

struct PacketStreamState {
    bool has_valid_sample = false;
    double last_fresh_time_s = 0.0;
    std::uint64_t last_sequence = 0U;
    std::uint64_t rejected_invalid = 0U;
    std::uint64_t rejected_stale = 0U;
    std::uint64_t rejected_duplicate = 0U;
    std::uint64_t rejected_out_of_order = 0U;
    std::uint64_t sequence_resets = 0U;
};

struct ControlDecision {
    double duty_command = 0.0;
    double filtered_temp_c = 25.0;
    double error_c = 0.0;
    double proportional_term = 0.0;
    double integral_term = 0.0;
    double unsaturated_output = 0.0;
    bool saturated = false;
    ControllerHealth health = ControllerHealth::Normal;
};

/**
 * @brief Fixed-command open-loop baseline controller.
 */
class OpenLoopController {
  public:
    explicit OpenLoopController(double fixed_duty = 0.0);

    void set_duty(double fixed_duty);
    void reset() noexcept {}

    [[nodiscard]] ControlDecision update(double current_time_s,
                                         const TemperatureReading& reading) const;

    [[nodiscard]] double fixed_duty() const noexcept { return fixed_duty_; }

  private:
    double fixed_duty_ = 0.0;
};

struct HysteresisParameters {
    double setpoint_c = 35.0;
    double hysteresis_half_band_c = 1.0; ///< Upper = setpoint + band, Lower = setpoint - band
    double low_duty = 0.0;
    double high_duty = 1.0;
    double stale_timeout_s = 1.0;
    double safe_fallback_duty = 1.0;
};

/**
 * @brief On/Off hysteresis cooling baseline controller with invalid/stale sensor protection.
 */
class HysteresisController {
  public:
    explicit HysteresisController(HysteresisParameters params = HysteresisParameters{});

    static void validate_parameters(const HysteresisParameters& params);

    void reset();
    void set_setpoint_c(double setpoint_c);

    ControlDecision update(double current_time_s, const TemperatureReading& reading);

    [[nodiscard]] const HysteresisParameters& parameters() const noexcept { return params_; }
    [[nodiscard]] bool output_active() const noexcept { return cooling_on_; }
    [[nodiscard]] const PacketStreamState& packet_stats() const noexcept { return stream_state_; }

  private:
    HysteresisParameters params_;
    bool cooling_on_ = false;
    double last_duty_command_ = 0.0;
    PacketStreamState stream_state_{};
};

struct PIParameters {
    double setpoint_c = 35.0;
    double kp = 0.252;              ///< Proportional gain [1/K]
    double ki = 0.0128;             ///< Integral gain [1/(K*s)]
    double sample_time_s = 0.020;   ///< Discrete control interval T_s [s]
    double min_duty = 0.0;          ///< Minimum actuator command [0, 1]
    double max_duty = 1.0;          ///< Maximum actuator command [0, 1]
    bool anti_windup_enabled = true;
    double ema_alpha = 1.0;         ///< Sensor EMA filter weight in (0, 1]; 1.0 disables filtering
    double stale_timeout_s = 1.0;   ///< Max allowed age of fresh sensor reading [s]
    double safe_fallback_duty = 1.0;///< Safe duty emitted when sensor invalid/stale
    IntegrationDtPolicy integration_policy = IntegrationDtPolicy::ElapsedTime;
};

/**
 * @brief Discrete-time PI cooling controller with conditional anti-windup & EMA filter.
 *
 * Cooling feedback polarity: error e = T_filt - T_set, so positive error (too hot)
 * increases cooling command u in [min_duty, max_duty].
 */
class PIController {
  public:
    explicit PIController(PIParameters params = PIParameters{});

    static void validate_parameters(const PIParameters& params);

    /// Analytical pole-placement tuning for G_p(s) = K_dc / (tau_th * s + 1).
    [[nodiscard]] static std::pair<double, double> tune_pole_placement(double tau_th_s,
                                                                       double k_dc_c,
                                                                       double damping_zeta,
                                                                       double natural_freq_rad_s);

    void reset();
    void set_setpoint_c(double setpoint_c);
    void set_gains(double kp, double ki);

    ControlDecision update(double current_time_s, const TemperatureReading& reading);

    [[nodiscard]] const PIParameters& parameters() const noexcept { return params_; }
    [[nodiscard]] double integral_state() const noexcept { return integral_state_; }
    [[nodiscard]] double last_dt_s() const noexcept { return last_dt_s_; }
    [[nodiscard]] const PacketStreamState& packet_stats() const noexcept { return stream_state_; }

  private:
    PIParameters params_;
    double integral_state_ = 0.0;
    bool has_filter_state_ = false;
    double filtered_temp_c_ = 25.0;
    bool has_last_update_time_ = false;
    double last_update_time_s_ = 0.0;
    double last_dt_s_ = 0.0;
    double last_duty_command_ = 0.0;
    PacketStreamState stream_state_{};
};

struct ControlTrajectorySample {
    double time_s = 0.0;
    double plant_temp_c = 25.0;
    double setpoint_c = 35.0;
    double duty = 0.0;
};

struct ControlPerformanceMetrics {
    double max_temp_c = 0.0;
    double min_temp_c = 0.0;
    double final_temp_c = 0.0;
    double steady_state_error_c = 0.0;
    double overshoot_c = 0.0;
    double settling_time_s = -1.0; ///< Negative if trajectory did not settle within tolerance band
    double iae_c_s = 0.0;          ///< Integral of |T - T_set| dt
    double mean_duty = 0.0;
    double control_effort_s = 0.0; ///< Integral of u(t) dt
    double total_variation_u = 0.0;
    double saturation_fraction = 0.0;
};

/**
 * @brief Compute quantitative closed-loop performance metrics over a trajectory.
 */
[[nodiscard]] ControlPerformanceMetrics compute_control_metrics(
    const std::vector<ControlTrajectorySample>& samples,
    double settling_band_c = 0.5,
    double steady_window_s = 60.0);

} // namespace chronos::models

#endif // CHRONOS_MODELS_CONTROLLERS_HPP
