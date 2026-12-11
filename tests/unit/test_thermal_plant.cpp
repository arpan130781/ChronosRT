#include "chronos/models/thermal_plant.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

using Catch::Approx;
using chronos::models::IntegrationMethod;
using chronos::models::ThermalInputs;
using chronos::models::ThermalParameters;
using chronos::models::ThermalPlant;

TEST_CASE("ThermalPlant default derived properties match analytical derivations", "[thermal][math]") {
    ThermalPlant plant;

    REQUIRE(plant.time_constant_s() == Approx(100.0).epsilon(1e-12));
    REQUIRE(plant.equilibrium_temperature(25.0, 60.0, 0.0) == Approx(55.0).epsilon(1e-12));
    REQUIRE(plant.equilibrium_temperature(25.0, 60.0, 1.0) == Approx(5.0).epsilon(1e-12));
    REQUIRE(plant.steady_state_cooling_command(35.0, 25.0, 60.0) == Approx(0.40).epsilon(1e-12));

    // At T(0) = 25 C, u = 0, P_heat = 60 W => dT/dt = 60 / 200 = 0.30 C/s
    REQUIRE(plant.state().temperature_c == Approx(25.0));
    REQUIRE(plant.state().dT_dt_c_per_s == Approx(0.30).epsilon(1e-12));
    REQUIRE_FALSE(plant.state().warning_active);
    REQUIRE_FALSE(plant.state().critical_active);
}

TEST_CASE("ThermalPlant rejects non-physical parameters and invalid inputs", "[thermal][validation]") {
    ThermalParameters bad_r;
    bad_r.thermal_resistance_k_w = 0.0;
    REQUIRE_THROWS_AS(ThermalPlant{bad_r}, std::invalid_argument);

    ThermalParameters bad_c;
    bad_c.thermal_capacitance_j_k = -10.0;
    REQUIRE_THROWS_AS(ThermalPlant{bad_c}, std::invalid_argument);

    ThermalParameters bad_thresh;
    bad_thresh.warning_threshold_c = 60.0;
    bad_thresh.critical_threshold_c = 55.0;
    REQUIRE_THROWS_AS(ThermalPlant{bad_thresh}, std::invalid_argument);

    ThermalPlant plant;
    REQUIRE_THROWS_AS(plant.step(-0.1), std::invalid_argument);
    REQUIRE_THROWS_AS(plant.step(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
    REQUIRE_THROWS_AS(ThermalPlant::clamp_command(std::numeric_limits<double>::infinity()),
                      std::invalid_argument);

    ThermalInputs bad_heat;
    bad_heat.heat_power_w = -5.0;
    REQUIRE_THROWS_AS(plant.set_inputs(bad_heat), std::invalid_argument);
}

TEST_CASE("ThermalPlant actuator saturation clamps commands cleanly into [0, 1]", "[thermal][saturation]") {
    REQUIRE(ThermalPlant::clamp_command(-0.4) == Approx(0.0));
    REQUIRE(ThermalPlant::clamp_command(0.37) == Approx(0.37));
    REQUIRE(ThermalPlant::clamp_command(1.9) == Approx(1.0));

    ThermalPlant plant;
    ThermalInputs over_cool{25.0, 60.0, 2.5};
    plant.step(100.0, over_cool, IntegrationMethod::ExactAnalytical);
    REQUIRE(plant.state().cooling_command_clamped == Approx(1.0));
    // T(100) = 5 + (25 - 5)*exp(-1)
    const double expected = 5.0 + 20.0 * std::exp(-1.0);
    REQUIRE(plant.state().temperature_c == Approx(expected).margin(1e-11));
}

TEST_CASE("ExactAnalytical obeys semigroup property across multi-step vs single-step", "[thermal][math]") {
    ThermalPlant single_step;
    ThermalPlant multi_step;

    const ThermalInputs inputs{25.0, 60.0, 0.0};
    single_step.step(100.0, inputs, IntegrationMethod::ExactAnalytical);

    for (int i = 0; i < 1000; ++i) {
        multi_step.step(0.1, inputs, IntegrationMethod::ExactAnalytical);
    }

    // At t = tau = 100 s, T(tau) = 25 + 30 * (1 - exp(-1))
    const double exact = 25.0 + 30.0 * (1.0 - std::exp(-1.0));
    REQUIRE(single_step.state().temperature_c == Approx(exact).margin(1e-12));
    REQUIRE(multi_step.state().temperature_c == Approx(exact).margin(1e-11));
    REQUIRE(multi_step.state().time_s == Approx(100.0).margin(1e-11));
}

TEST_CASE("Numerical integrators match analytical solution with expected convergence order", "[thermal][numerical]") {
    auto max_error_for = [](IntegrationMethod method, double dt_s) {
        ThermalPlant num;
        ThermalPlant ref;
        const ThermalInputs inputs{25.0, 60.0, 0.0};
        const int steps = static_cast<int>(std::llround(300.0 / dt_s));
        double max_err = 0.0;
        for (int i = 0; i < steps; ++i) {
            num.step(dt_s, inputs, method);
            ref.step(dt_s, inputs, IntegrationMethod::ExactAnalytical);
            max_err = std::max(max_err, std::abs(num.state().temperature_c - ref.state().temperature_c));
        }
        return max_err;
    };

    const double rk4_1s = max_error_for(IntegrationMethod::RK4, 1.0);
    const double rk4_05s = max_error_for(IntegrationMethod::RK4, 0.5);
    REQUIRE(rk4_1s < 1e-8);
    REQUIRE(rk4_1s / rk4_05s > 14.0); // ~16x reduction for O(dt^4)

    const double euler_2s = max_error_for(IntegrationMethod::ForwardEuler, 2.0);
    const double euler_1s = max_error_for(IntegrationMethod::ForwardEuler, 1.0);
    REQUIRE(euler_1s < 0.06);
    REQUIRE(euler_2s / euler_1s == Approx(2.0).margin(0.05)); // O(dt) first-order scaling
}

TEST_CASE("ThermalPlant responds accurately to changing ambient temp and threshold crossings", "[thermal][thresholds]") {
    ThermalPlant plant;
    const ThermalInputs open_loop{25.0, 60.0, 0.0};

    // Crossing 45 C occurs analytically at t = 100 * ln(3) ~= 109.8612288668 s
    plant.step(109.86, open_loop);
    REQUIRE_FALSE(plant.state().warning_active);

    plant.step(0.01, open_loop);
    REQUIRE(plant.state().warning_active);
    REQUIRE_FALSE(plant.state().critical_active);

    // Raise ambient temperature to 35 C: new equilibrium = 35 + 0.5 * 60 = 65 C
    const ThermalInputs hot_ambient{35.0, 60.0, 0.0};
    plant.step(200.0, hot_ambient);
    REQUIRE(plant.state().critical_active);
    REQUIRE(plant.state().temperature_c > 55.0);

    plant.reset();
    REQUIRE(plant.state().time_s == Approx(0.0));
    REQUIRE(plant.state().temperature_c == Approx(25.0));
    REQUIRE_FALSE(plant.state().warning_active);
}

TEST_CASE("ConvectiveAmbientLimited fan cooling obeys thermodynamic ambient floor", "[thermal][convective]") {
    ThermalParameters fan_params;
    fan_params.ambient_temp_c = 25.0;
    fan_params.initial_temp_c = 40.0;
    fan_params.cooling_mode = chronos::models::CoolingModelMode::ConvectiveAmbientLimited;
    fan_params.fan_conductance_w_per_k = 5.0;

    ThermalPlant fan_plant(fan_params);
    // Even with zero internal heating and full cooling u=1.0, physical fan cannot cool below T_amb
    const ThermalInputs cool_to_amb{25.0, 0.0, 1.0};
    for (int i = 0; i < 600; ++i) {
        fan_plant.step(0.1, cool_to_amb, IntegrationMethod::ExactAnalytical);
    }
    REQUIRE(fan_plant.state().temperature_c >= 25.0 - 1e-12);
    REQUIRE(fan_plant.equilibrium_temperature(25.0, 0.0, 1.0) == Approx(25.0));

    // With 60 W heat and u=1.0, G_tot = 1/0.5 + 5.0 = 7.0 W/K => T_eq = 25 + 60/7 = 33.5714 C
    REQUIRE(fan_plant.equilibrium_temperature(25.0, 60.0, 1.0) ==
            Approx(25.0 + 60.0 / 7.0).margin(1e-9));
}
