#ifndef CHRONOS_MODELS_FROZEN_SENSOR_MONITOR_HPP
#define CHRONOS_MODELS_FROZEN_SENSOR_MONITOR_HPP

#include "chronos/models/temperature_sensor.hpp"
#include "chronos/models/thermal_plant.hpp"

#include <cstddef>
#include <cstdint>

namespace chronos::models {

struct FrozenMonitorConfig {
    ThermalParameters plant_params{};
    double dual_discrepancy_threshold_c = 1.0;
    std::size_t discrepancy_persist_count = 3U;
    double residual_threshold_c = 2.0;
    double excitation_min_delta_c = 1.5;
    double frozen_flat_band_c = 0.05;
    std::size_t flat_persist_count = 10U;
};

struct FrozenDetectionStatus {
    bool dual_discrepancy_fault = false;
    bool residual_frozen_fault = false;
    bool fault_detected() const noexcept {
        return dual_discrepancy_fault || residual_frozen_fault;
    }
    double dual_diff_c = 0.0;
    double predicted_temp_c = 25.0;
    double model_residual_c = 0.0;
    double predicted_excursion_c = 0.0;
};

/**
 * @brief Dual-sensor discrepancy and model-based thermal residual monitor for frozen-sensor detection.
 *
 * Single-sensor observability limitation: if a sensor freezes near steady-state equilibrium and an
 * unknown unmodeled heat disturbance simultaneously holds or shifts true plant temperature, a
 * single-sensor residual monitor cannot uniquely separate frozen measurements from unmodeled load
 * disturbances without redundant sensing or active actuator excitation.
 */
class FrozenSensorMonitor {
  public:
    explicit FrozenSensorMonitor(FrozenMonitorConfig cfg = FrozenMonitorConfig{});

    void reset(double initial_temp_c = 25.0);

    [[nodiscard]] FrozenDetectionStatus update_dual(const TemperatureReading& primary,
                                                    const TemperatureReading& redundant);

    [[nodiscard]] FrozenDetectionStatus update_residual(double timestamp_s,
                                                        const TemperatureReading& primary,
                                                        double cooling_command_u);

    [[nodiscard]] const FrozenDetectionStatus& status() const noexcept { return status_; }

  private:
    FrozenMonitorConfig cfg_;
    FrozenDetectionStatus status_{};
    std::size_t dual_mismatch_streak_ = 0U;

    bool has_observer_ = false;
    double last_obs_time_s_ = 0.0;
    double obs_temp_c_ = 25.0;
    double ref_obs_temp_c_ = 25.0;
    double ref_meas_temp_c_ = 25.0;
    std::size_t flat_streak_ = 0U;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_FROZEN_SENSOR_MONITOR_HPP
