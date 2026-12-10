#ifndef CHRONOS_MODELS_TEMPERATURE_SENSOR_HPP
#define CHRONOS_MODELS_TEMPERATURE_SENSOR_HPP

#include <cstdint>
#include <random>

namespace chronos::models {

/// Operating/fault mode for the virtual temperature sensor.
enum class SensorFaultMode {
    Healthy,      ///< Normal noisy/quantized sampling
    Disconnected, ///< Open circuit / missing sensor (valid=false, temp_q8_8=0x8000)
    Frozen,       ///< Value latched to last reading prior to fault activation
    OutOfRange    ///< Corrupt unphysical value outside valid measurement envelope
};

struct SensorParameters {
    double sampling_period_s = 0.020;       ///< Sampling period [s] (default 20 ms)
    double noise_stddev_c = 0.05;           ///< Zero-mean Gaussian noise sigma [degC]
    double quantization_step_c = 1.0 / 256.0; ///< Quantization LSB [degC] (default Q8.8 = 1/256 C)
    double bias_c = 0.0;                    ///< Additive calibration bias [degC]
    double min_valid_c = -20.0;             ///< Physical lower sanity bound [degC]
    double max_valid_c = 120.0;             ///< Physical upper sanity bound [degC]
    double out_of_range_fault_c = 180.0;    ///< Reading emitted during OutOfRange fault [degC]
    std::uint64_t seed = 1001ULL;           ///< Deterministic PRNG seed
};

struct TemperatureReading {
    double timestamp_s = 0.0;
    double temperature_c = 25.0;
    std::int16_t temperature_q8_8 = 0x1900;
    bool valid = true;
    std::uint64_t sequence = 0U;
};

/**
 * @brief Configurable virtual temperature sensor with noise, quantization, bias, and faults.
 */
class TemperatureSensor {
  public:
    explicit TemperatureSensor(SensorParameters params = SensorParameters{});

    static void validate_parameters(const SensorParameters& params);

    /// Convert degrees Celsius to signed Q8.8 fixed-point (clamped, or 0x8000 if invalid).
    [[nodiscard]] static std::int16_t to_q8_8(double temp_c, bool valid = true);

    /// Convert signed Q8.8 fixed-point back to degrees Celsius.
    [[nodiscard]] static double from_q8_8(std::int16_t raw_q8_8) noexcept;

    /// Reset sequence counter, frozen state, and deterministic PRNG to configured seed.
    void reset();

    /// Change sensor fault mode dynamically (used by tests and FaultInjector).
    void set_fault_mode(SensorFaultMode mode);

    /// Change bias dynamically without resetting PRNG stream.
    void set_bias_c(double bias_c);

    /// Sample true plant temperature at timestamp_s and produce a conditioned TemperatureReading.
    TemperatureReading sample(double timestamp_s, double true_temp_c);

    [[nodiscard]] SensorFaultMode fault_mode() const noexcept { return fault_mode_; }
    [[nodiscard]] const SensorParameters& parameters() const noexcept { return params_; }
    [[nodiscard]] const TemperatureReading& last_reading() const noexcept { return last_reading_; }

  private:
    SensorParameters params_;
    SensorFaultMode fault_mode_ = SensorFaultMode::Healthy;
    std::mt19937_64 rng_;
    std::uint64_t sequence_ = 0U;
    bool has_frozen_reading_ = false;
    double frozen_temp_c_ = 25.0;
    TemperatureReading last_reading_;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_TEMPERATURE_SENSOR_HPP
