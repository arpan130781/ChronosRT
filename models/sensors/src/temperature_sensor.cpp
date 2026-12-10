#include "chronos/models/temperature_sensor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::models {

namespace {

constexpr std::int16_t kInvalidQ88Sentinel = std::numeric_limits<std::int16_t>::min(); // 0x8000

double quantize_value(double value, double step) {
    if (step <= 0.0) {
        return value;
    }
    return std::round(value / step) * step;
}

} // namespace

TemperatureSensor::TemperatureSensor(SensorParameters params)
    : params_(params), rng_(params.seed) {
    validate_parameters(params_);
    reset();
}

void TemperatureSensor::validate_parameters(const SensorParameters& params) {
    if (!std::isfinite(params.sampling_period_s) || params.sampling_period_s <= 0.0) {
        throw std::invalid_argument("sampling_period_s must be finite and positive");
    }
    if (!std::isfinite(params.noise_stddev_c) || params.noise_stddev_c < 0.0) {
        throw std::invalid_argument("noise_stddev_c must be finite and non-negative");
    }
    if (!std::isfinite(params.quantization_step_c) || params.quantization_step_c < 0.0) {
        throw std::invalid_argument("quantization_step_c must be finite and non-negative");
    }
    if (!std::isfinite(params.bias_c)) {
        throw std::invalid_argument("bias_c must be finite");
    }
    if (!std::isfinite(params.min_valid_c) || !std::isfinite(params.max_valid_c) ||
        params.min_valid_c >= params.max_valid_c) {
        throw std::invalid_argument("valid temperature bounds must be finite with min < max");
    }
    if (!std::isfinite(params.out_of_range_fault_c)) {
        throw std::invalid_argument("out_of_range_fault_c must be finite");
    }
}

std::int16_t TemperatureSensor::to_q8_8(double temp_c, bool valid) {
    if (!valid || !std::isfinite(temp_c)) {
        return kInvalidQ88Sentinel;
    }
    const double scaled = std::round(temp_c * 256.0);
    // Reserve -32768 (0x8000) exclusively for the invalid sensor sentinel.
    const double clamped = std::clamp(scaled, -32767.0, 32767.0);
    return static_cast<std::int16_t>(clamped);
}

double TemperatureSensor::from_q8_8(std::int16_t raw_q8_8) noexcept {
    return static_cast<double>(raw_q8_8) / 256.0;
}

void TemperatureSensor::reset() {
    rng_.seed(params_.seed);
    fault_mode_ = SensorFaultMode::Healthy;
    sequence_ = 0U;
    has_frozen_reading_ = false;
    frozen_temp_c_ = 25.0;
    last_reading_ = TemperatureReading{0.0, 25.0, to_q8_8(25.0, true), true, 0U};
}

void TemperatureSensor::set_fault_mode(SensorFaultMode mode) {
    if (mode == SensorFaultMode::Frozen && fault_mode_ != SensorFaultMode::Frozen) {
        frozen_temp_c_ = last_reading_.temperature_c;
        has_frozen_reading_ = true;
    }
    fault_mode_ = mode;
}

void TemperatureSensor::set_bias_c(double bias_c) {
    if (!std::isfinite(bias_c)) {
        throw std::invalid_argument("bias_c must be finite");
    }
    params_.bias_c = bias_c;
}

TemperatureReading TemperatureSensor::sample(double timestamp_s, double true_temp_c) {
    if (!std::isfinite(timestamp_s) || timestamp_s < 0.0) {
        throw std::invalid_argument("timestamp_s must be finite and non-negative");
    }
    if (!std::isfinite(true_temp_c)) {
        throw std::invalid_argument("true_temp_c must be finite");
    }

    ++sequence_;
    TemperatureReading reading;
    reading.timestamp_s = timestamp_s;
    reading.sequence = sequence_;

    switch (fault_mode_) {
    case SensorFaultMode::Disconnected:
        reading.temperature_c = std::numeric_limits<double>::quiet_NaN();
        reading.temperature_q8_8 = kInvalidQ88Sentinel;
        reading.valid = false;
        break;

    case SensorFaultMode::OutOfRange: {
        const double corrupted = params_.out_of_range_fault_c;
        reading.temperature_c = corrupted;
        reading.temperature_q8_8 = to_q8_8(corrupted, false);
        reading.valid = false;
        break;
    }

    case SensorFaultMode::Frozen: {
        const double held = has_frozen_reading_ ? frozen_temp_c_ : last_reading_.temperature_c;
        reading.temperature_c = held;
        reading.valid = (held >= params_.min_valid_c && held <= params_.max_valid_c);
        reading.temperature_q8_8 = to_q8_8(held, reading.valid);
        break;
    }

    case SensorFaultMode::Healthy: {
        double noise = 0.0;
        if (params_.noise_stddev_c > 0.0) {
            std::normal_distribution<double> dist(0.0, params_.noise_stddev_c);
            noise = dist(rng_);
        }
        const double raw = true_temp_c + params_.bias_c + noise;
        const double quantized = quantize_value(raw, params_.quantization_step_c);
        const bool in_bounds =
            (quantized >= params_.min_valid_c && quantized <= params_.max_valid_c);
        reading.temperature_c = quantized;
        reading.valid = in_bounds;
        reading.temperature_q8_8 = to_q8_8(quantized, in_bounds);
        break;
    }
    }

    last_reading_ = reading;
    return reading;
}

} // namespace chronos::models
