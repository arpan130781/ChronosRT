#include "chronos/core/event_engine.hpp"
#include "chronos/models/thermal_plant.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

using chronos::core::EngineConfig;
using chronos::core::EngineContext;
using chronos::core::Event;
using chronos::core::EventEngine;
using chronos::core::ns_to_seconds;
using chronos::core::seconds_to_ns;
using chronos::core::SimModel;
using chronos::core::SimTimeNs;
using chronos::models::IntegrationMethod;
using chronos::models::ThermalInputs;
using chronos::models::ThermalParameters;
using chronos::models::ThermalPlant;

ThermalParameters load_parameters(const fs::path& config_path) {
    ThermalParameters params;
    if (!fs::exists(config_path)) {
        return params;
    }
    std::ifstream ifs(config_path);
    if (!ifs.is_open()) {
        throw std::runtime_error("failed to open config file: " + config_path.string());
    }
    const nlohmann::json j = nlohmann::json::parse(ifs);
    if (j.contains("ambient_temp_c")) {
        params.ambient_temp_c = j.at("ambient_temp_c").get<double>();
    }
    if (j.contains("initial_temp_c")) {
        params.initial_temp_c = j.at("initial_temp_c").get<double>();
    }
    if (j.contains("setpoint_c")) {
        params.setpoint_c = j.at("setpoint_c").get<double>();
    }
    if (j.contains("thermal_resistance_k_w")) {
        params.thermal_resistance_k_w = j.at("thermal_resistance_k_w").get<double>();
    }
    if (j.contains("thermal_capacitance_j_k")) {
        params.thermal_capacitance_j_k = j.at("thermal_capacitance_j_k").get<double>();
    }
    if (j.contains("nominal_heat_power_w")) {
        params.nominal_heat_power_w = j.at("nominal_heat_power_w").get<double>();
    }
    if (j.contains("max_cooling_power_w")) {
        params.max_cooling_power_w = j.at("max_cooling_power_w").get<double>();
    }
    if (j.contains("warning_threshold_c")) {
        params.warning_threshold_c = j.at("warning_threshold_c").get<double>();
    }
    if (j.contains("critical_threshold_c")) {
        params.critical_threshold_c = j.at("critical_threshold_c").get<double>();
    }
    ThermalPlant::validate_parameters(params);
    return params;
}

struct ConvergenceResult {
    std::string method_name;
    double dt_s = 0.0;
    double max_abs_error_c = 0.0;
    double rmse_c = 0.0;
    double final_abs_error_c = 0.0;
};

ConvergenceResult evaluate_convergence(const ThermalParameters& params,
                                       IntegrationMethod method,
                                       const std::string& method_name,
                                       double dt_s,
                                       double duration_s) {
    ThermalPlant plant(params);
    ThermalPlant exact(params);
    const ThermalInputs inputs{params.ambient_temp_c, params.nominal_heat_power_w, 0.0};
    plant.set_inputs(inputs);
    exact.set_inputs(inputs);

    const auto steps = static_cast<int>(std::llround(duration_s / dt_s));
    double max_err = 0.0;
    double sq_err_sum = 0.0;
    double final_err = 0.0;

    for (int i = 0; i < steps; ++i) {
        plant.step(dt_s, method);
        const double t = plant.state().time_s;
        const double ref_temp = exact.analytical_temperature_after(params.initial_temp_c, t, inputs);
        const double err = std::abs(plant.state().temperature_c - ref_temp);
        max_err = std::max(max_err, err);
        sq_err_sum += err * err;
        final_err = err;
    }

    return ConvergenceResult{
        method_name,
        dt_s,
        max_err,
        std::sqrt(sq_err_sum / static_cast<double>(steps)),
        final_err,
    };
}

void run_e01_analytical_validation(const ThermalParameters& params, const fs::path& out_dir) {
    constexpr double kDurationS = 500.0;
    constexpr double kSampleDtS = 1.0;
    const ThermalInputs inputs{params.ambient_temp_c, params.nominal_heat_power_w, 0.0};

    ThermalPlant plant_exact(params);
    ThermalPlant plant_rk4_1s(params);
    ThermalPlant plant_euler_1s(params);
    ThermalPlant plant_euler_10s(params);
    plant_exact.set_inputs(inputs);
    plant_rk4_1s.set_inputs(inputs);
    plant_euler_1s.set_inputs(inputs);
    plant_euler_10s.set_inputs(inputs);

    std::ofstream traj_csv(out_dir / "e01_trajectories.csv");
    traj_csv << std::setprecision(12);
    traj_csv << "time_s,analytical_closed_form_c,exact_step_c,rk4_1s_c,euler_1s_c,euler_10s_c,"
                "err_exact_step_c,err_rk4_1s_c,err_euler_1s_c,err_euler_10s_c\n";

    auto emit_row = [&](double t_s, double t_euler10) {
        const double closed = plant_exact.analytical_temperature_after(
            params.initial_temp_c, t_s, inputs);
        const double t_ex = plant_exact.state().temperature_c;
        const double t_rk4 = plant_rk4_1s.state().temperature_c;
        const double t_eu1 = plant_euler_1s.state().temperature_c;
        traj_csv << t_s << ',' << closed << ',' << t_ex << ',' << t_rk4 << ',' << t_eu1 << ','
                 << t_euler10 << ',' << std::abs(t_ex - closed) << ',' << std::abs(t_rk4 - closed)
                 << ',' << std::abs(t_eu1 - closed) << ',' << std::abs(t_euler10 - closed) << '\n';
    };

    emit_row(0.0, plant_euler_10s.state().temperature_c);

    double last_euler10 = plant_euler_10s.state().temperature_c;
    const int total_1s_steps = static_cast<int>(std::llround(kDurationS / kSampleDtS));
    for (int step = 1; step <= total_1s_steps; ++step) {
        plant_exact.step(kSampleDtS, IntegrationMethod::ExactAnalytical);
        plant_rk4_1s.step(kSampleDtS, IntegrationMethod::RK4);
        plant_euler_1s.step(kSampleDtS, IntegrationMethod::ForwardEuler);
        if (step % 10 == 0) {
            plant_euler_10s.step(10.0, IntegrationMethod::ForwardEuler);
            last_euler10 = plant_euler_10s.state().temperature_c;
        }
        emit_row(plant_exact.state().time_s, last_euler10);
    }

    const std::vector<double> step_sizes{0.1, 0.25, 0.5, 1.0, 2.5, 5.0, 10.0, 25.0};
    std::vector<ConvergenceResult> conv;
    for (const double dt : step_sizes) {
        conv.push_back(evaluate_convergence(
            params, IntegrationMethod::ExactAnalytical, "ExactAnalytical", dt, kDurationS));
        conv.push_back(evaluate_convergence(params, IntegrationMethod::RK4, "RK4", dt, kDurationS));
        conv.push_back(evaluate_convergence(
            params, IntegrationMethod::ForwardEuler, "ForwardEuler", dt, kDurationS));
    }

    std::ofstream conv_csv(out_dir / "e01_convergence.csv");
    conv_csv << std::setprecision(12);
    conv_csv << "method,dt_s,max_abs_error_c,rmse_c,final_abs_error_c\n";
    for (const auto& r : conv) {
        conv_csv << r.method_name << ',' << r.dt_s << ',' << r.max_abs_error_c << ',' << r.rmse_c
                 << ',' << r.final_abs_error_c << '\n';
    }

    const auto rk4_1s = evaluate_convergence(params, IntegrationMethod::RK4, "RK4", 1.0, kDurationS);
    const auto euler_1s = evaluate_convergence(
        params, IntegrationMethod::ForwardEuler, "ForwardEuler", 1.0, kDurationS);
    const auto exact_1s = evaluate_convergence(
        params, IntegrationMethod::ExactAnalytical, "ExactAnalytical", 1.0, kDurationS);

    nlohmann::json summary = {
        {"experiment_id", "E01"},
        {"title", "Analytical Thermal Plant Validation"},
        {"provenance", {
            {"analytical_closed_form", "Mathematical prediction"},
            {"integrator_runs", "Simulated result"}
        }},
        {"duration_s", kDurationS},
        {"tau_th_s", plant_exact.time_constant_s()},
        {"equilibrium_u0_c", plant_exact.equilibrium_temperature(params.ambient_temp_c, params.nominal_heat_power_w, 0.0)},
        {"equilibrium_u1_c", plant_exact.equilibrium_temperature(params.ambient_temp_c, params.nominal_heat_power_w, 1.0)},
        {"steady_state_u_for_setpoint", plant_exact.steady_state_cooling_command(params.setpoint_c, params.ambient_temp_c, params.nominal_heat_power_w)},
        {"dt_1s_errors_c", {
            {"exact_step_max_err", exact_1s.max_abs_error_c},
            {"rk4_max_err", rk4_1s.max_abs_error_c},
            {"forward_euler_max_err", euler_1s.max_abs_error_c}
        }}
    };

    std::ofstream sum_json(out_dir / "e01_summary.json");
    sum_json << std::setw(2) << summary << '\n';
}

struct EventDrivenSample {
    double time_s = 0.0;
    double temp_c = 25.0;
    double u_cmd = 0.0;
    double p_heat_w = 60.0;
    double t_amb_c = 25.0;
};

class ScheduledThermalModel final : public SimModel {
  public:
    ScheduledThermalModel(std::string id,
                          ThermalParameters params,
                          SimTimeNs sample_period_ns,
                          SimTimeNs horizon_ns)
        : SimModel(std::move(id)),
          plant_(params),
          sample_period_ns_(sample_period_ns),
          horizon_ns_(horizon_ns),
          current_inputs_{params.ambient_temp_c, params.nominal_heat_power_w, 0.0} {}

    void initialize(EngineContext& ctx) override {
        plant_.reset();
        plant_.set_inputs(current_inputs_);
        last_update_ns_ = 0;
        samples_.push_back(EventDrivenSample{0.0,
                                               plant_.state().temperature_c,
                                               current_inputs_.cooling_command,
                                               current_inputs_.heat_power_w,
                                               current_inputs_.ambient_temp_c});
        ctx.schedule_after(sample_period_ns_, id(), "tick", "SAMPLE_TICK");
    }

    void on_event(const Event& event, EngineContext& ctx) override {
        const SimTimeNs dt_ns = ctx.now_ns() - last_update_ns_;
        if (dt_ns > 0) {
            plant_.step(ns_to_seconds(dt_ns), current_inputs_, IntegrationMethod::ExactAnalytical);
            last_update_ns_ = ctx.now_ns();
        }

        if (event.event_type == "SET_COOLING") {
            current_inputs_.cooling_command = std::get<double>(event.payload);
            plant_.set_inputs(current_inputs_);
        } else if (event.event_type == "SET_HEAT") {
            current_inputs_.heat_power_w = std::get<double>(event.payload);
            plant_.set_inputs(current_inputs_);
        } else if (event.event_type == "SET_AMBIENT") {
            current_inputs_.ambient_temp_c = std::get<double>(event.payload);
            plant_.set_inputs(current_inputs_);
        } else if (event.event_type == "SAMPLE_TICK") {
            samples_.push_back(EventDrivenSample{ctx.now_seconds(),
                                                   plant_.state().temperature_c,
                                                   plant_.state().cooling_command_clamped,
                                                   plant_.state().heat_power_w,
                                                   plant_.state().ambient_temp_c});
            if (ctx.now_ns() + sample_period_ns_ <= horizon_ns_) {
                ctx.schedule_after(sample_period_ns_, id(), "tick", "SAMPLE_TICK");
            }
        }
    }

    [[nodiscard]] const std::vector<EventDrivenSample>& samples() const noexcept {
        return samples_;
    }

  private:
    ThermalPlant plant_;
    SimTimeNs sample_period_ns_;
    SimTimeNs horizon_ns_;
    ThermalInputs current_inputs_;
    SimTimeNs last_update_ns_ = 0;
    std::vector<EventDrivenSample> samples_;
};

void run_e02_open_loop_response(const ThermalParameters& params, const fs::path& out_dir) {
    constexpr double kDurationS = 600.0;
    constexpr double kDtS = 1.0;
    const int steps = static_cast<int>(std::llround(kDurationS / kDtS));

    ThermalPlant p_u0(params);
    ThermalPlant p_u04(params);
    ThermalPlant p_u1(params);

    // Event-driven stepped trajectory powered by Module A (EventEngine)
    EngineConfig eng_cfg;
    eng_cfg.horizon_ns = seconds_to_ns(kDurationS);
    eng_cfg.seed = 2026ULL;
    EventEngine engine(eng_cfg);
    auto stepped_plant = std::make_shared<ScheduledThermalModel>(
        "plant_stepped", params, seconds_to_ns(kDtS), eng_cfg.horizon_ns);
    engine.register_model(stepped_plant);
    engine.schedule_at(seconds_to_ns(200.0), "plant_stepped", "ctrl", "SET_COOLING", 0.50, 0);
    engine.schedule_at(seconds_to_ns(400.0), "plant_stepped", "env", "SET_HEAT", 90.0, 0);
    engine.schedule_at(seconds_to_ns(400.0), "plant_stepped", "env", "SET_AMBIENT", 30.0, 1);
    const auto des_stats = engine.run();

    std::ofstream csv(out_dir / "e02_open_loop.csv");
    csv << std::setprecision(10);
    csv << "time_s,temp_u0_c,temp_u04_c,temp_u1_c,temp_stepped_des_c,stepped_u,"
           "stepped_p_heat_w,stepped_t_amb_c\n";

    double t_warn_cross_s = -1.0;
    for (int i = 0; i <= steps; ++i) {
        if (i > 0) {
            p_u0.step(kDtS, ThermalInputs{params.ambient_temp_c, params.nominal_heat_power_w, 0.0});
            p_u04.step(kDtS, ThermalInputs{params.ambient_temp_c, params.nominal_heat_power_w, 0.4});
            p_u1.step(kDtS, ThermalInputs{params.ambient_temp_c, params.nominal_heat_power_w, 1.0});
        }
        if (t_warn_cross_s < 0.0 && p_u0.state().warning_active) {
            t_warn_cross_s = p_u0.state().time_s;
        }
        const auto& s_des = stepped_plant->samples().at(static_cast<std::size_t>(i));
        csv << p_u0.state().time_s << ',' << p_u0.state().temperature_c << ','
            << p_u04.state().temperature_c << ',' << p_u1.state().temperature_c << ','
            << s_des.temp_c << ',' << s_des.u_cmd << ',' << s_des.p_heat_w << ','
            << s_des.t_amb_c << '\n';
    }

    const double tau = p_u0.time_constant_s();
    const double exact_warn_s =
        -tau * std::log(1.0 - (params.warning_threshold_c - params.initial_temp_c) /
                                  (p_u0.equilibrium_temperature(
                                       params.ambient_temp_c, params.nominal_heat_power_w, 0.0) -
                                   params.initial_temp_c));

    nlohmann::json summary = {
        {"experiment_id", "E02"},
        {"title", "Open-Loop Thermal Response and DES Stepped Input Scenario"},
        {"provenance", {
            {"analytical_warning_crossing", "Mathematical prediction"},
            {"trajectories", "Simulated result"}
        }},
        {"duration_s", kDurationS},
        {"u0_final_temp_c", p_u0.state().temperature_c},
        {"u04_final_temp_c", p_u04.state().temperature_c},
        {"u1_final_temp_c", p_u1.state().temperature_c},
        {"u0_first_warning_sample_s", t_warn_cross_s},
        {"u0_analytical_warning_crossing_s", exact_warn_s},
        {"des_engine_events_dispatched", des_stats.events_dispatched},
        {"des_engine_final_time_ns", des_stats.final_time_ns}
    };

    std::ofstream sum_json(out_dir / "e02_summary.json");
    sum_json << std::setw(2) << summary << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        fs::path config_path = "configs/baseline/thermal_default.json";
        fs::path output_dir = "results/raw";

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--config" && i + 1 < argc) {
                config_path = argv[++i];
            } else if (arg == "--output-dir" && i + 1 < argc) {
                output_dir = argv[++i];
            } else {
                std::cerr << "Usage: chronos_exp_thermal [--config PATH] [--output-dir DIR]\n";
                return 2;
            }
        }

        fs::create_directories(output_dir);
        const ThermalParameters params = load_parameters(config_path);
        run_e01_analytical_validation(params, output_dir);
        run_e02_open_loop_response(params, output_dir);

        std::cout << "[OK] Completed E01 and E02 thermal experiments -> " << output_dir << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }
}
