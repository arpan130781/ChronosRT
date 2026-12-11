#include "chronos/models/thermal_plant.hpp"

#include <cadmium/modeling/devs/atomic.hpp>
#include <cadmium/modeling/devs/coupled.hpp>
#include <cadmium/simulation/rt_clock/chrono.hpp>
#include <cadmium/simulation/rt_root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <ostream>
#include <string>
#include <vector>

namespace {

double process_cpu_time_s() noexcept {
    struct rusage ru {};
    if (getrusage(RUSAGE_SELF, &ru) != 0) {
        return 0.0;
    }
    const double u =
        static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) * 1e-6;
    const double s =
        static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) * 1e-6;
    return u + s;
}

struct RtTickerState {
    double sim_t_s = 0.0;
    chronos::models::ThermalPlant plant{chronos::models::ThermalParameters{}};
    std::chrono::steady_clock::time_point t0{};
    std::vector<double> wake_errors_us{};
};

std::ostream& operator<<(std::ostream& os, const RtTickerState& s) {
    return os << "RtTicker(t=" << s.sim_t_s << ",T=" << s.plant.state().temperature_c << ")";
}

/**
 * @brief Minimal ARSLab RT-Cadmium (dev-rt) atomic model verifying ChronoClock + RealTimeRootCoordinator.
 */
class RtThermalTicker : public cadmium::Atomic<RtTickerState> {
  public:
    explicit RtThermalTicker(const std::string& component_id, std::chrono::steady_clock::time_point t0)
        : cadmium::Atomic<RtTickerState>(component_id, RtTickerState{}) {
        state.t0 = t0;
    }

    [[nodiscard]] const RtTickerState& current_state() const noexcept { return state; }

    void internalTransition(RtTickerState& s) const override {
        constexpr double kDt = 0.05;
        s.sim_t_s += kDt;
        const auto now = std::chrono::steady_clock::now();
        const double wall_s = std::chrono::duration<double>(now - s.t0).count();
        s.wake_errors_us.push_back((wall_s - s.sim_t_s) * 1.0e6);
        s.plant.step(kDt, chronos::models::ThermalInputs{25.0, 60.0, 0.0},
                     chronos::models::IntegrationMethod::ExactAnalytical);
    }

    void externalTransition(RtTickerState&, double) const override {}

    void output(const RtTickerState&) const override {}

    [[nodiscard]] double timeAdvance(const RtTickerState&) const override { return 0.05; }
};

class RtThermalTop : public cadmium::Coupled {
  public:
    std::shared_ptr<RtThermalTicker> ticker;

    explicit RtThermalTop(const std::string& component_id, std::chrono::steady_clock::time_point t0)
        : cadmium::Coupled(component_id) {
        ticker = addComponent<RtThermalTicker>("rt_thermal_ticker", t0);
    }
};

} // namespace

int main(int argc, char** argv) {
    std::filesystem::path output_path = "results/raw/e22_rt_cadmium_probe.json";
    double duration_s = 1.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--output" && i + 1 < argc) {
            output_path = argv[++i];
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_s = std::stod(argv[++i]);
        }
    }

    const auto wall_start = std::chrono::steady_clock::now();
    auto top = std::make_shared<RtThermalTop>("rt_cadmium_eval", wall_start);
    const double cpu_start = process_cpu_time_s();

    cadmium::ChronoClock<> clock;
    cadmium::RealTimeRootCoordinator<cadmium::ChronoClock<>> rc(top, clock);
    rc.start();
    rc.simulate(duration_s + 1e-6);
    rc.stop();

    const auto wall_end = std::chrono::steady_clock::now();
    const double cpu_end = process_cpu_time_s();

    const double actual_wall_s = std::chrono::duration<double>(wall_end - wall_start).count();
    const double cpu_used_s = std::max(0.0, cpu_end - cpu_start);
    const double cpu_util_pct = (actual_wall_s > 0.0) ? (100.0 * cpu_used_s / actual_wall_s) : 0.0;

    std::vector<double> errs = top->ticker->current_state().wake_errors_us;
    std::vector<double> abs_errs;
    abs_errs.reserve(errs.size());
    for (double e : errs) {
        abs_errs.push_back(std::abs(e));
    }
    std::sort(abs_errs.begin(), abs_errs.end());

    const double med_us = abs_errs.empty() ? 0.0 : abs_errs[abs_errs.size() / 2U];
    const double p95_us = abs_errs.empty() ? 0.0 : abs_errs[(abs_errs.size() * 95U) / 100U];
    const double max_us = abs_errs.empty() ? 0.0 : abs_errs.back();

    nlohmann::json out = {
        {"rt_cadmium_branch", "dev-rt"},
        {"rt_cadmium_commit", "f7d8409b8c8afb9e8d1a021cbe08501d84cc6e3b"},
        {"compiled_and_executed", true},
        {"simulated_duration_s", duration_s},
        {"actual_wall_duration_s", actual_wall_s},
        {"real_time_factor", duration_s / std::max(1e-9, actual_wall_s)},
        {"host_cpu_time_s", cpu_used_s},
        {"host_cpu_util_pct", cpu_util_pct},
        {"step_count", errs.size()},
        {"median_abs_jitter_us", med_us},
        {"p95_abs_jitter_us", p95_us},
        {"max_abs_jitter_us", max_us},
        {"final_temp_c", top->ticker->current_state().plant.state().temperature_c},
        {"note", "ChronoClock without InterruptHandler uses std::this_thread::yield() busy polling"},
    };

    if (!output_path.parent_path().empty()) {
        std::filesystem::create_directories(output_path.parent_path());
    }
    std::ofstream ofs(output_path);
    ofs << out.dump(2) << "\n";
    std::cout << out.dump(2) << "\n";
    return 0;
}
