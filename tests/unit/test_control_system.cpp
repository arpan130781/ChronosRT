#include "chronos/models/controllers.hpp"
#include "chronos/models/cooling_actuator.hpp"
#include "chronos/models/temperature_sensor.hpp"
#include "chronos/models/thermal_plant.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

using Catch::Approx;
using chronos::models::compute_control_metrics;
using chronos::models::ControllerHealth;
using chronos::models::ControlTrajectorySample;
using chronos::models::CoolingActuator;
using chronos::models::HysteresisController;
using chronos::models::HysteresisParameters;
using chronos::models::IntegrationMethod;
using chronos::models::OpenLoopController;
using chronos::models::PIController;
using chronos::models::PIParameters;
using chronos::models::SensorFaultMode;
using chronos::models::SensorParameters;
using chronos::models::TemperatureReading;
using chronos::models::TemperatureSensor;
using chronos::models::ThermalInputs;
using chronos::models::ThermalPlant;

TEST_CASE("TemperatureSensor encodes Q8.8, noise, bias, and fault modes deterministically", "[sensor]") {
    REQUIRE(TemperatureSensor::to_q8_8(25.0, true) == 0x1900);
    REQUIRE(TemperatureSensor::to_q8_8(45.0, true) == 0x2D00);
    REQUIRE(TemperatureSensor::to_q8_8(55.0, true) == 0x3700);
    REQUIRE(static_cast<std::uint16_t>(TemperatureSensor::to_q8_8(25.0, false)) == 0x8000U);
    REQUIRE(TemperatureSensor::from_q8_8(0x2300) == Approx(35.0));

    SensorParameters p;
    p.noise_stddev_c = 0.25;
    p.bias_c = 1.0;
    p.seed = 777ULL;
    TemperatureSensor s1(p);
    TemperatureSensor s2(p);

    const auto r1 = s1.sample(0.02, 30.0);
    const auto r2 = s2.sample(0.02, 30.0);
    REQUIRE(r1.valid);
    REQUIRE(r1.temperature_c == Approx(r2.temperature_c));
    REQUIRE(r1.temperature_q8_8 == r2.temperature_q8_8);

    // Frozen latches prior temperature
    s1.set_fault_mode(SensorFaultMode::Frozen);
    const auto frozen_r = s1.sample(0.04, 48.0);
    REQUIRE(frozen_r.valid);
    REQUIRE(frozen_r.temperature_c == Approx(r1.temperature_c));

    // Disconnected produces 0x8000 and valid=false
    s1.set_fault_mode(SensorFaultMode::Disconnected);
    const auto disc_r = s1.sample(0.06, 48.0);
    REQUIRE_FALSE(disc_r.valid);
    REQUIRE(static_cast<std::uint16_t>(disc_r.temperature_q8_8) == 0x8000U);

    // OutOfRange flags valid=false
    s1.set_fault_mode(SensorFaultMode::OutOfRange);
    const auto oor_r = s1.sample(0.08, 48.0);
    REQUIRE_FALSE(oor_r.valid);
    REQUIRE(oor_r.temperature_c > 120.0);
}

TEST_CASE("CoolingActuator clamps, quantizes, and applies safety override", "[actuator]") {
    CoolingActuator act;
    const auto st1 = act.apply(0.4004, false, 1.0);
    REQUIRE(st1.effective_duty == Approx(0.400));
    REQUIRE(st1.pwm_per_mille == 400U);
    REQUIRE_FALSE(st1.safety_override);

    const auto st2 = act.apply(0.25, true, 2.0);
    REQUIRE(st2.effective_duty == Approx(1.0));
    REQUIRE(st2.pwm_per_mille == 1000U);
    REQUIRE(st2.safety_override);
    REQUIRE(st2.cumulative_effort_s == Approx(0.400 * 1.0 + 1.0 * 2.0));
    REQUIRE(st2.cumulative_variation == Approx(0.600));
}

TEST_CASE("HysteresisController switches cleanly around band and handles stale data", "[controller][hysteresis]") {
    HysteresisParameters hp;
    hp.setpoint_c = 35.0;
    hp.hysteresis_half_band_c = 1.0;
    hp.stale_timeout_s = 0.5;
    HysteresisController ctrl(hp);

    // Below lower band -> OFF (0.0)
    REQUIRE(ctrl.update(0.0, TemperatureReading{0.0, 33.5, 0, true, 1}).duty_command == Approx(0.0));
    // Inside deadband -> holds OFF
    REQUIRE(ctrl.update(0.1, TemperatureReading{0.1, 35.5, 0, true, 2}).duty_command == Approx(0.0));
    // Crosses >= 36.0 -> turns ON (1.0)
    REQUIRE(ctrl.update(0.2, TemperatureReading{0.2, 36.1, 0, true, 3}).duty_command == Approx(1.0));
    // Inside deadband -> holds ON
    REQUIRE(ctrl.update(0.3, TemperatureReading{0.3, 34.5, 0, true, 4}).duty_command == Approx(1.0));
    // Drops <= 34.0 -> turns OFF
    REQUIRE(ctrl.update(0.4, TemperatureReading{0.4, 33.9, 0, true, 5}).duty_command == Approx(0.0));

    // Stale reading (same sequence past stale_timeout_s = 0.5 s) -> safe fallback 1.0
    const auto stale_dec = ctrl.update(1.1, TemperatureReading{0.4, 33.9, 0, true, 5});
    REQUIRE(stale_dec.health == ControllerHealth::StaleSensorFallback);
    REQUIRE(stale_dec.duty_command == Approx(1.0));
}

TEST_CASE("PIController pole placement, feedback polarity, steady state, and safe fallback", "[controller][pi]") {
    const auto [kp, ki] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    REQUIRE(kp == Approx(0.252).epsilon(1e-9));
    REQUIRE(ki == Approx(0.0128).epsilon(1e-9));

    PIParameters pp;
    pp.setpoint_c = 35.0;
    pp.kp = kp;
    pp.ki = ki;
    pp.sample_time_s = 0.1;
    pp.stale_timeout_s = 0.5;
    PIController pi(pp);

    ThermalPlant plant;
    CoolingActuator act;
    SensorParameters sp;
    sp.sampling_period_s = 0.1;
    sp.noise_stddev_c = 0.0;
    sp.quantization_step_c = 0.0;
    TemperatureSensor sensor(sp);

    std::vector<ControlTrajectorySample> traj;
    for (int k = 0; k <= 3000; ++k) {
        const double t = static_cast<double>(k) * 0.1;
        const auto reading = sensor.sample(t, plant.state().temperature_c);
        const auto dec = pi.update(t, reading);
        REQUIRE(dec.health == ControllerHealth::Normal);
        traj.push_back(ControlTrajectorySample{t, plant.state().temperature_c, pp.setpoint_c, dec.duty_command});
        if (k < 3000) {
            const auto act_st = act.apply(dec.duty_command, false, 0.1);
            plant.step(0.1, ThermalInputs{25.0, 60.0, act_st.effective_duty}, IntegrationMethod::ExactAnalytical);
        }
    }

    const auto metrics = compute_control_metrics(traj, 0.5, 50.0);
    REQUIRE(metrics.steady_state_error_c < 0.01);
    REQUIRE(metrics.overshoot_c < 1.5);
    REQUIRE(metrics.settling_time_s > 0.0);
    REQUIRE(metrics.settling_time_s < 160.0);
    REQUIRE(act.status().effective_duty == Approx(0.40).margin(0.005));

    // Invalid sensor triggers safe fallback without blowing up integral state
    const double saved_i = pi.integral_state();
    const auto inv_dec = pi.update(300.1, TemperatureReading{300.1, 0.0, static_cast<std::int16_t>(0x8000), false, 9999});
    REQUIRE(inv_dec.health == ControllerHealth::InvalidSensorFallback);
    REQUIRE(inv_dec.duty_command == Approx(1.0));
    REQUIRE(pi.integral_state() == Approx(saved_i));

    pi.reset();
    REQUIRE(pi.integral_state() == Approx(0.0));
}

TEST_CASE("PIController anti-windup substantially reduces overshoot/undershoot", "[controller][antiwindup]") {
    auto simulate_warmup = [](bool anti_windup) {
        PIParameters pp;
        pp.setpoint_c = 35.0;
        pp.kp = 0.252;
        pp.ki = 0.025; // Deliberately faster integral action to expose windup
        pp.sample_time_s = 0.1;
        pp.anti_windup_enabled = anti_windup;
        PIController pi(pp);
        ThermalPlant plant;

        std::vector<ControlTrajectorySample> traj;
        for (int k = 0; k <= 2500; ++k) {
            const double t = static_cast<double>(k) * 0.1;
            const auto dec = pi.update(t, TemperatureReading{t, plant.state().temperature_c, 0, true, static_cast<std::uint64_t>(k + 1)});
            traj.push_back(ControlTrajectorySample{t, plant.state().temperature_c, pp.setpoint_c, dec.duty_command});
            if (k < 2500) {
                plant.step(0.1, ThermalInputs{25.0, 60.0, dec.duty_command});
            }
        }
        return compute_control_metrics(traj);
    };

    const auto with_aw = simulate_warmup(true);
    const auto without_aw = simulate_warmup(false);
    REQUIRE(with_aw.overshoot_c < without_aw.overshoot_c);
    REQUIRE(with_aw.iae_c_s < without_aw.iae_c_s);
}

TEST_CASE("OpenLoopController rejects invalid duty NaN and clamps range", "[controller][openloop]") {
    OpenLoopController ol(-0.5);
    REQUIRE(ol.fixed_duty() == Approx(0.0));
    ol.set_duty(1.8);
    REQUIRE(ol.fixed_duty() == Approx(1.0));
    REQUIRE_THROWS_AS(OpenLoopController{NAN}, std::invalid_argument);
}
