#include "chronos/models/controllers.hpp"
#include "chronos/models/cooling_actuator.hpp"
#include "chronos/models/frozen_sensor_monitor.hpp"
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

TEST_CASE("PIController rejects duplicate/out-of-order packets while supporting reset & wraparound",
          "[controller][packets]") {
    PIParameters pp;
    pp.setpoint_c = 35.0;
    pp.kp = 0.20;
    pp.ki = 0.05;
    pp.sample_time_s = 0.05;
    pp.stale_timeout_s = 0.50;
    PIController pi(pp);

    // 1. Accept initial sample seq=UINT64_MAX-1 at t=0.05s
    const auto max_u64 = std::numeric_limits<std::uint64_t>::max();
    const auto d0 = pi.update(0.05, TemperatureReading{0.05, 36.0, 0, true, max_u64 - 1ULL});
    REQUIRE(d0.health == ControllerHealth::Normal);

    // 2. Accept forward 64-bit wraparound: UINT64_MAX -> 0 -> 1
    const auto d1 = pi.update(0.10, TemperatureReading{0.10, 36.2, 0, true, max_u64});
    REQUIRE(d1.health == ControllerHealth::Normal);
    const auto d2 = pi.update(0.15, TemperatureReading{0.15, 36.5, 0, true, 0ULL});
    REQUIRE(d2.health == ControllerHealth::Normal);
    const auto d3 = pi.update(0.20, TemperatureReading{0.20, 36.8, 0, true, 1ULL});
    REQUIRE(d3.health == ControllerHealth::Normal);
    const auto d4 = pi.update(0.25, TemperatureReading{0.25, 37.0, 0, true, 10ULL});
    REQUIRE(d4.health == ControllerHealth::Normal);
    const double saved_i = pi.integral_state();
    const double saved_duty = d4.duty_command;

    // 3. Reject duplicate within fresh window without perturbing integral or last_sequence
    const auto dup = pi.update(0.30, TemperatureReading{0.25, 42.0, 0, true, 10ULL});
    REQUIRE(dup.health == ControllerHealth::DuplicatePacketRejected);
    REQUIRE(dup.duty_command == Approx(saved_duty));
    REQUIRE(pi.integral_state() == Approx(saved_i));

    // 4. Reject out-of-order earlier sequence / timestamp
    const auto ooo = pi.update(0.35, TemperatureReading{0.20, 42.0, 0, true, 9ULL});
    REQUIRE(ooo.health == ControllerHealth::OutOfOrderPacketRejected);
    REQUIRE(ooo.duty_command == Approx(saved_duty));
    REQUIRE(pi.integral_state() == Approx(saved_i));

    // 5. Accept explicit sequence reset (seq=1 with strictly newer capture timestamp)
    const auto rst = pi.update(0.40, TemperatureReading{0.40, 37.2, 0, true, 1ULL});
    REQUIRE(rst.health == ControllerHealth::Normal);
    REQUIRE(pi.packet_stats().sequence_resets == 1ULL);

    // 6. Reject delayed pre-reset packet whose timestamp is older than post-reset epoch
    const auto old_epoch = pi.update(0.45, TemperatureReading{0.35, 39.0, 0, true, 200ULL});
    REQUIRE(old_epoch.health == ControllerHealth::OutOfOrderPacketRejected);

    // 7. Reject stale delayed first packet when age > stale_timeout_s even with forward sequence
    const auto stale = pi.update(1.20, TemperatureReading{0.45, 37.5, 0, true, 2ULL});
    REQUIRE(stale.health == ControllerHealth::StaleSensorFallback);
    REQUIRE(stale.duty_command == Approx(pp.safe_fallback_duty));
    REQUIRE(pi.packet_stats().rejected_duplicate == 1ULL);
    REQUIRE(pi.packet_stats().rejected_out_of_order == 2ULL);
    REQUIRE(pi.packet_stats().rejected_stale == 1ULL);
}

TEST_CASE("PIController integrates actual elapsed time under irregular arrivals", "[controller][dt]") {
    PIParameters pp;
    pp.setpoint_c = 35.0;
    pp.kp = 0.0;
    pp.ki = 0.20;
    pp.sample_time_s = 0.05;
    pp.stale_timeout_s = 1.0;
    PIController pi(pp);

    // Constant +2.0 K error over irregular timestamps: t = 0.0, 0.05, 0.25, 0.45 (total elapsed = 0.45 s)
    (void)pi.update(0.00, TemperatureReading{0.00, 37.0, 0, true, 1U});
    REQUIRE(pi.last_dt_s() == Approx(0.0));
    (void)pi.update(0.05, TemperatureReading{0.05, 37.0, 0, true, 2U});
    REQUIRE(pi.last_dt_s() == Approx(0.05));
    (void)pi.update(0.25, TemperatureReading{0.25, 37.0, 0, true, 3U});
    REQUIRE(pi.last_dt_s() == Approx(0.20));
    (void)pi.update(0.45, TemperatureReading{0.45, 37.0, 0, true, 4U});
    REQUIRE(pi.last_dt_s() == Approx(0.20));
    REQUIRE(pi.integral_state() == Approx(0.20 * 2.0 * 0.45).margin(1e-12));
}

TEST_CASE("FrozenSensorMonitor distinguishes frozen sensors from equilibrium via dual & residual checks",
          "[sensor][frozen]") {
    chronos::models::FrozenMonitorConfig cfg;
    cfg.discrepancy_persist_count = 3U;
    cfg.flat_persist_count = 5U;
    cfg.excitation_min_delta_c = 1.0;
    cfg.residual_threshold_c = 1.5;
    chronos::models::FrozenSensorMonitor mon(cfg);

    // Steady equilibrium (T=25C with cooling canceling heat? No, test quiet equilibrium at P_heat=60W, u=0.6 -> equilibrium 25C)
    cfg.plant_params.nominal_heat_power_w = 60.0;
    chronos::models::FrozenSensorMonitor mon_eq(cfg);
    for (int i = 0; i < 20; ++i) {
        const double t = 0.5 * i;
        const TemperatureReading r{t, 25.0, 0, true, static_cast<std::uint64_t>(i + 1)};
        const auto d_st = mon_eq.update_dual(r, r);
        const auto r_st = mon_eq.update_residual(t, r, 0.60);
        REQUIRE_FALSE(d_st.dual_discrepancy_fault);
        REQUIRE_FALSE(r_st.residual_frozen_fault);
    }

    // Now heat turns on (u=0.0): true plant warms > 29C while frozen sensor stays at 25.0C
    chronos::models::ThermalPlant plant(cfg.plant_params);
    bool dual_tripped = false;
    bool residual_tripped = false;
    for (int i = 0; i < 60; ++i) {
        const double t = 0.5 * i;
        const TemperatureReading frozen{t, 25.0, 0, true, static_cast<std::uint64_t>(i + 1)};
        const TemperatureReading healthy{t, plant.state().temperature_c, 0, true, static_cast<std::uint64_t>(i + 1)};
        dual_tripped = dual_tripped || mon.update_dual(frozen, healthy).dual_discrepancy_fault;
        residual_tripped = residual_tripped || mon.update_residual(t, frozen, 0.0).residual_frozen_fault;
        plant.step(0.5, chronos::models::ThermalInputs{25.0, 60.0, 0.0});
    }
    REQUIRE(dual_tripped);
    REQUIRE(residual_tripped);
}
