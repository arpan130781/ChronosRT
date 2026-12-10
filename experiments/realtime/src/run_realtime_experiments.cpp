#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/realtime/wall_clock_pacer.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace chronos;

struct PacedRunOutcome {
    std::string scenario;
    realtime::WallClockRunMetrics metrics;
    std::vector<realtime::WallClockStepSample> steps;
    double final_temp_c = 0.0;
    std::size_t telemetry_count = 0U;
};

PacedRunOutcome run_paced_scenario(const std::string& scenario_name,
                                   double duration_s,
                                   double speed_factor,
                                   double synthetic_compute_overhead_ms) {
    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::ms_to_ns(50);
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;

    auto sys = std::make_shared<devs::ChronosDevsSystem>("e22_" + scenario_name, cfg);
    cadmium::RootCoordinator root(sys);

    realtime::WallClockPacer::Config pcfg;
    pcfg.speed_factor = speed_factor;
    pcfg.overrun_threshold_us = 2000.0; // +2.0 ms host lag threshold
    pcfg.record_step_samples = true;
    realtime::WallClockPacer pacer(pcfg);

    root.start();
    pacer.reset(0.0);

    auto top = root.getTopCoordinator();
    const double t_end = duration_s + 1e-9;
    double last_overload_sim_t = -1.0;
    while (top->getTimeNext() <= t_end) {
        const double t_next = top->getTimeNext();
        if (!pacer.wait_until_sim_time(t_next)) {
            break;
        }
        root.simulate(1L);
        if (synthetic_compute_overhead_ms > 0.0 && t_next > last_overload_sim_t + 0.049) {
            last_overload_sim_t = t_next;
            std::this_thread::sleep_for(
                std::chrono::duration<double, std::milli>(synthetic_compute_overhead_ms));
        }
        pacer.mark_step_completed(top->getTimeLast());
    }
    const double t_final = top->getTimeLast();
    root.stop();

    PacedRunOutcome out;
    out.scenario = scenario_name;
    out.metrics = pacer.finalize(t_final);
    out.steps = pacer.step_samples();
    out.final_temp_c = sys->plant_loop->plant->current_state().plant.state().temperature_c;
    out.telemetry_count = sys->logger->current_state().telemetry_records.size();
    return out;
}

} // namespace

int main(int argc, char** argv) {
    std::filesystem::path output_dir = "results/raw";
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--output-dir" && i + 1 < argc) {
            output_dir = argv[++i];
        }
    }
    std::filesystem::create_directories(output_dir);

    std::vector<PacedRunOutcome> runs;
    runs.push_back(run_paced_scenario("paced_1x", 2.0, 1.0, 0.0));
    runs.push_back(run_paced_scenario("paced_2x", 2.0, 2.0, 0.0));
    runs.push_back(run_paced_scenario("paced_5x", 2.5, 5.0, 0.0));
    runs.push_back(run_paced_scenario("paced_10x", 3.0, 10.0, 0.0));
    runs.push_back(run_paced_scenario("paced_1x_overload", 0.5, 1.0, 65.0));

    {
        std::ofstream steps_csv(output_dir / "e22_wall_clock_steps.csv");
        steps_csv << "scenario,step_index,sim_time_s,target_wall_s,actual_wall_s,"
                     "wake_error_us,sync_error_ms,overrun\n";
        for (const auto& r : runs) {
            for (const auto& s : r.steps) {
                steps_csv << r.scenario << "," << s.step_index << "," << s.sim_time_s << ","
                          << s.target_wall_elapsed_s << "," << s.actual_wall_elapsed_s << ","
                          << s.wake_error_us << "," << s.sync_error_ms << ","
                          << (s.overrun ? 1 : 0) << "\n";
            }
        }
    }

    nlohmann::json summary = nlohmann::json::array();
    for (const auto& r : runs) {
        summary.push_back({
            {"scenario", r.scenario},
            {"simulated_duration_s", r.metrics.simulated_duration_s},
            {"actual_wall_duration_s", r.metrics.actual_wall_duration_s},
            {"real_time_factor", r.metrics.real_time_factor},
            {"target_speed_factor", r.metrics.target_speed_factor},
            {"host_cpu_time_s", r.metrics.host_cpu_time_s},
            {"host_cpu_util_pct", r.metrics.host_cpu_util_pct},
            {"mean_wake_error_us", r.metrics.mean_wake_error_us},
            {"median_abs_jitter_us", r.metrics.median_abs_jitter_us},
            {"p95_abs_jitter_us", r.metrics.p95_abs_jitter_us},
            {"p99_abs_jitter_us", r.metrics.p99_abs_jitter_us},
            {"max_abs_jitter_us", r.metrics.max_abs_jitter_us},
            {"max_overrun_us", r.metrics.max_overrun_us},
            {"max_abs_sync_error_ms", r.metrics.max_abs_sync_error_ms},
            {"total_steps", r.metrics.total_steps},
            {"overrun_count", r.metrics.overrun_count},
            {"overrun_ratio", r.metrics.overrun_ratio},
            {"final_temp_c", r.final_temp_c},
            {"telemetry_count", r.telemetry_count},
        });
    }

    nlohmann::json report = {
        {"experiment_id", "E22"},
        {"host_platform_note", "General-purpose macOS arm64 (soft non-RT host timing)"},
        {"runs", summary},
    };

    const auto probe_path = output_dir / "e22_rt_cadmium_probe.json";
    if (std::filesystem::exists(probe_path)) {
        std::ifstream pfs(probe_path);
        report["rt_cadmium_dev_rt_probe"] = nlohmann::json::parse(pfs);
    }

    std::ofstream sum_json(output_dir / "e22_wall_clock_summary.json");
    sum_json << report.dump(2) << "\n";
    std::cout << report.dump(2) << "\n";
    return 0;
}
