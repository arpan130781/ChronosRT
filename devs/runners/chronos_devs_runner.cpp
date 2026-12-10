#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/logger/csv.hpp>
#include <cadmium/core/simulation/parallel_root_coordinator.hpp>
#include <cadmium/core/simulation/root_coordinator.hpp>

#include <iostream>
#include <memory>
#include <string>

int main(int argc, char* argv[]) {
    double duration_s = 300.0;
    bool flatten = false;
    bool parallel = false;
    std::string csv_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration" && i + 1 < argc) {
            duration_s = std::stod(argv[++i]);
        } else if (arg == "--flatten") {
            flatten = true;
        } else if (arg == "--parallel") {
            parallel = true;
        } else if (arg == "--csv" && i + 1 < argc) {
            csv_path = argv[++i];
        } else {
            std::cerr << "Usage: chronos_devs_runner [--duration S] [--flatten] [--parallel] [--csv PATH]\n";
            return 2;
        }
    }

    chronos::devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = chronos::core::ms_to_ns(50);
    cfg.sensor_params.sampling_period_s = 0.05;
    cfg.sensor_params.noise_stddev_c = 0.0;
    cfg.sensor_params.quantization_step_c = 0.0;

    const auto [kp, ki] = chronos::models::PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    cfg.controller_config.mode = chronos::devs::ControllerMode::PI;
    cfg.controller_config.pi_params.kp = kp;
    cfg.controller_config.pi_params.ki = ki;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;

    auto model = std::make_shared<chronos::devs::ChronosDevsSystem>("chronos_system", cfg);
    auto logger_comp = model->logger;

    if (parallel) {
        cadmium::ParallelRootCoordinator root(model);
        if (!csv_path.empty()) {
            root.setLogger(std::make_shared<cadmium::CSVLogger>(csv_path, ","));
        }
        root.start();
        root.simulate(duration_s + 1e-9);
        root.stop();
    } else {
        if (flatten) {
            model->flatten();
        }
        cadmium::RootCoordinator root(model);
        if (!csv_path.empty()) {
            root.setLogger(std::make_shared<cadmium::CSVLogger>(csv_path, ","));
        }
        root.start();
        root.simulate(duration_s + 1e-9);
        root.stop();
    }

    const auto& telem = logger_comp->current_state().telemetry_records;
    const auto& plant = logger_comp->current_state().plant_records;
    std::cout << "[OK] Cadmium DEVS simulation completed: plant_samples=" << plant.size()
              << ", telemetry_samples=" << telem.size()
              << ", final_temp_c=" << (plant.empty() ? 0.0 : plant.back().temperature_c) << '\n';
    return 0;
}
