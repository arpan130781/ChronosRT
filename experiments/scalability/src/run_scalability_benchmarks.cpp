#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/modeling/coupled.hpp>
#include <cadmium/core/simulation/parallel_root_coordinator.hpp>
#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#if defined(__APPLE__)
#include <mach/mach.h>
#include <sys/sysctl.h>
#endif
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace chronos;

double current_rss_mb() noexcept {
#if defined(__APPLE__)
    mach_task_basic_info info{};
    mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(),
                  MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&info),
                  &count) == KERN_SUCCESS) {
        return static_cast<double>(info.resident_size) / (1024.0 * 1024.0);
    }
    return 0.0;
#elif defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    long total_pages = 0;
    long rss_pages = 0;
    if (statm >> total_pages >> rss_pages) {
        const long page_sz = sysconf(_SC_PAGESIZE);
        return (static_cast<double>(rss_pages) * static_cast<double>(page_sz)) / (1024.0 * 1024.0);
    }
    return 0.0;
#else
    return 0.0;
#endif
}

double peak_rss_mb() noexcept {
    struct rusage ru {};
    if (getrusage(RUSAGE_SELF, &ru) != 0) {
        return 0.0;
    }
#if defined(__APPLE__)
    // macOS reports ru_maxrss in bytes
    return static_cast<double>(ru.ru_maxrss) / (1024.0 * 1024.0);
#else
    // Linux reports ru_maxrss in KiB
    return static_cast<double>(ru.ru_maxrss) / 1024.0;
#endif
}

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

std::string detect_cpu_brand() {
#if defined(__APPLE__)
    char buf[256] = {};
    std::size_t len = sizeof(buf);
    if (sysctlbyname("machdep.cpu.brand_string", buf, &len, nullptr, 0) == 0) {
        return std::string(buf);
    }
#endif
    return "Generic Host CPU";
}

struct StatsSummary {
    double mean = 0.0;
    double stddev = 0.0;
    double median = 0.0;
    double min = 0.0;
    double max = 0.0;
};

StatsSummary summarize(std::vector<double> vals) {
    StatsSummary st;
    if (vals.empty()) {
        return st;
    }
    std::sort(vals.begin(), vals.end());
    st.min = vals.front();
    st.max = vals.back();
    st.median = vals[vals.size() / 2U];
    const double sum = std::accumulate(vals.begin(), vals.end(), 0.0);
    st.mean = sum / static_cast<double>(vals.size());
    if (vals.size() > 1U) {
        double sq = 0.0;
        for (double v : vals) {
            const double d = v - st.mean;
            sq += d * d;
        }
        st.stddev = std::sqrt(sq / static_cast<double>(vals.size() - 1U));
    }
    return st;
}

class ScalableChronosEnsemble : public cadmium::Coupled {
  public:
    std::vector<std::shared_ptr<devs::ChronosDevsSystem>> systems;

    ScalableChronosEnsemble(const std::string& component_id,
                            std::size_t count,
                            std::size_t max_log_records,
                            bool with_async_jitter = false)
        : cadmium::Coupled(component_id) {
        systems.reserve(count);
        for (std::size_t i = 0U; i < count; ++i) {
            devs::ChronosDevsConfig cfg;
            cfg.enable_integrated_rt_can = false; // Isolate Level-2 model scaling cleanly to 10,000 instances
            cfg.sample_period_ns = core::ms_to_ns(50);
            cfg.plant_params.nominal_heat_power_w = 55.0 + static_cast<double>(i % 15U);
            cfg.sensor_params.noise_stddev_c = 0.05;
            cfg.sensor_params.seed = 1000ULL + i;
            cfg.network_config.base_delay_ns = core::ms_to_ns(1);
            cfg.network_config.max_jitter_ns = with_async_jitter ? core::ms_to_ns(1) : 0LL;
            cfg.network_config.seed = 9000ULL + i;
            cfg.controller_config.mode = devs::ControllerMode::PI;
            cfg.controller_config.pi_params.sample_time_s = 0.05;
            cfg.max_log_records = max_log_records;
            cfg.component_id_prefix = "s" + std::to_string(i) + "_";
            systems.push_back(
                addComponent<devs::ChronosDevsSystem>("sys_" + std::to_string(i), cfg));
        }
    }

    [[nodiscard]] std::uint64_t total_processed_events() const noexcept {
        std::uint64_t total = 0U;
        for (const auto& s : systems) {
            const auto& log = s->logger->current_state();
            // Count actual plant emissions, telemetry emissions, and network deliveries/drops
            total += log.total_plant_events + log.total_telemetry_events +
                     s->network_delivered_count() + s->network_dropped_count();
        }
        return total;
    }
};

struct E23SingleRun {
    double build_ms = 0.0;
    double sim_ms = 0.0;
    double log_write_ms = 0.0;
    double total_ms = 0.0;
    double delta_rss_mb = 0.0;
    double peak_rss_mb_val = 0.0;
    double cpu_util_pct = 0.0;
    double events_per_sec = 0.0;
    std::uint64_t events_total = 0U;
};

E23SingleRun run_e23_once(std::size_t model_count,
                          double horizon_s,
                          bool full_logging,
                          bool with_async_jitter,
                          const std::filesystem::path& scratch_csv) {
    E23SingleRun out;
    const double baseline_rss = current_rss_mb();
    const auto t0 = std::chrono::steady_clock::now();
    const double cpu0 = process_cpu_time_s();

    const std::size_t log_cap = full_logging ? 500'000U : 0U;
    auto top = std::make_shared<ScalableChronosEnsemble>(
        "scale_top", model_count, log_cap, with_async_jitter);
    cadmium::RootCoordinator root(top);
    root.start();
    const auto t_built = std::chrono::steady_clock::now();

    root.simulate(horizon_s + 1e-9);
    root.stop();
    const auto t_sim = std::chrono::steady_clock::now();

    if (full_logging && !scratch_csv.empty()) {
        std::ofstream ofs(scratch_csv);
        ofs << "model_idx,time_ns,plant_temp_c,eff_duty\n";
        for (std::size_t i = 0U; i < top->systems.size(); ++i) {
            for (const auto& rec : top->systems[i]->logger->current_state().telemetry_records) {
                ofs << i << "," << rec.time_ns << "," << rec.temperature_c << ","
                    << rec.effective_duty << "\n";
            }
        }
    }
    const auto t_logged = std::chrono::steady_clock::now();
    const double cpu1 = process_cpu_time_s();
    const double live_rss = current_rss_mb();

    out.events_total = top->total_processed_events();
    out.build_ms = std::chrono::duration<double, std::milli>(t_built - t0).count();
    out.sim_ms = std::chrono::duration<double, std::milli>(t_sim - t_built).count();
    out.log_write_ms = std::chrono::duration<double, std::milli>(t_logged - t_sim).count();
    out.total_ms = std::chrono::duration<double, std::milli>(t_logged - t0).count();
    out.delta_rss_mb = std::max(0.0, live_rss - baseline_rss);
    out.peak_rss_mb_val = peak_rss_mb();
    const double total_s = std::max(1e-9, out.total_ms * 1e-3);
    out.cpu_util_pct = (100.0 * std::max(0.0, cpu1 - cpu0)) / total_s;
    out.events_per_sec =
        static_cast<double>(out.events_total) / std::max(1e-9, out.sim_ms * 1e-3);
    return out;
}

double run_e24_replications(std::size_t num_reps, double rep_horizon_s, std::size_t workers) {
    std::atomic<std::size_t> next_idx{0U};
    std::vector<double> checksums(num_reps, 0.0);

    auto worker_fn = [&]() {
        for (;;) {
            const std::size_t i = next_idx.fetch_add(1U, std::memory_order_relaxed);
            if (i >= num_reps) {
                break;
            }
            devs::ChronosDevsConfig cfg;
            cfg.sample_period_ns = core::ms_to_ns(50);
            cfg.plant_params.nominal_heat_power_w = 50.0 + static_cast<double>(i % 20U);
            cfg.sensor_params.noise_stddev_c = 0.08;
            cfg.sensor_params.seed = 4000ULL + i;
            cfg.network_config.base_delay_ns = core::ms_to_ns(2);
            cfg.network_config.max_jitter_ns = core::ms_to_ns(3);
            cfg.network_config.seed = 7000ULL + i;
            cfg.controller_config.mode = devs::ControllerMode::PI;
            cfg.controller_config.pi_params.sample_time_s = 0.05;
            cfg.max_log_records = 0U;

            auto sys = std::make_shared<devs::ChronosDevsSystem>("rep_" + std::to_string(i), cfg);
            cadmium::RootCoordinator root(sys);
            root.start();
            root.simulate(rep_horizon_s + 1e-9);
            root.stop();
            checksums[i] = sys->plant_loop->plant->current_state().plant.state().temperature_c;
        }
    };

    const auto t0 = std::chrono::steady_clock::now();
    if (workers <= 1U) {
        worker_fn();
    } else {
        std::vector<std::thread> pool;
        pool.reserve(workers);
        for (std::size_t w = 0U; w < workers; ++w) {
            pool.emplace_back(worker_fn);
        }
        for (auto& th : pool) {
            th.join();
        }
    }
    const auto t1 = std::chrono::steady_clock::now();
    volatile double prevent_opt = 0.0;
    for (double v : checksums) {
        prevent_opt += v;
    }
    (void)prevent_opt;
    return std::chrono::duration<double>(t1 - t0).count();
}

double run_parallel_root_coordinator(std::size_t model_count, double horizon_s, int threads) {
    auto top = std::make_shared<ScalableChronosEnsemble>("omp_top", model_count, 0U, false);
    cadmium::ParallelRootCoordinator root(top);
    const auto t0 = std::chrono::steady_clock::now();
    root.start();
    root.simulate(horizon_s + 1e-9, static_cast<unsigned int>(threads));
    root.stop();
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
}

} // namespace

int main(int argc, char** argv) {
    std::filesystem::path output_dir = "results/raw";
    std::filesystem::path config_path = "configs/scalability/e23_e24_config.json";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--output-dir" && i + 1 < argc) {
            output_dir = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        }
    }
    std::filesystem::create_directories(output_dir);

    nlohmann::json cfg_json;
    {
        std::ifstream cfs(config_path);
        if (!cfs) {
            std::cerr << "Failed to open config: " << config_path << "\n";
            return 1;
        }
        cfg_json = nlohmann::json::parse(cfs);
    }

    const auto model_counts = cfg_json.at("e23_model_counts").get<std::vector<std::size_t>>();
    const auto log_counts = cfg_json.at("e23_log_overhead_counts").get<std::vector<std::size_t>>();
    const auto jitter_counts = cfg_json.at("e23_async_jitter_counts").get<std::vector<std::size_t>>();
    const double e23_horizon = cfg_json.at("e23_horizon_s").get<double>();
    const std::size_t e23_trials = cfg_json.at("e23_trials").get<std::size_t>();
    const std::size_t e23_trials_large = cfg_json.at("e23_trials_large").get<std::size_t>();

    const std::size_t e24_reps = cfg_json.at("e24_replications").get<std::size_t>();
    const double e24_horizon = cfg_json.at("e24_rep_horizon_s").get<double>();
    const auto worker_counts = cfg_json.at("e24_worker_counts").get<std::vector<std::size_t>>();
    const std::size_t e24_trials = cfg_json.at("e24_trials").get<std::size_t>();
    const std::size_t par_models = cfg_json.at("e24_parallel_devs_model_count").get<std::size_t>();
    const double par_horizon = cfg_json.at("e24_parallel_devs_horizon_s").get<double>();

    // --- E23: Model Scalability (summary_only + full_logging comparison) ---
    nlohmann::json e23_rows = nlohmann::json::array();
    std::ofstream e23_csv(output_dir / "e23_scalability.csv");
    e23_csv << "mode,model_count,trials,build_ms_mean,sim_ms_mean,sim_ms_std,log_write_ms_mean,"
               "total_ms_mean,events_total,events_per_sec_mean,delta_rss_mb_mean,peak_rss_mb_max,"
               "cpu_util_pct_mean\n";

    auto benchmark_e23_mode = [&](const std::string& mode_name,
                                  const std::vector<std::size_t>& counts,
                                  bool full_log,
                                  bool with_async_jitter) {
        const auto scratch_csv = output_dir / "_e23_scratch_log.csv";
        for (const std::size_t n : counts) {
            const std::size_t reps =
                (n >= 10000U || (with_async_jitter && n >= 500U)) ? e23_trials_large : e23_trials;
            std::vector<double> builds, sims, logs, totals, evps, drss, cpus;
            double max_peak_rss = 0.0;
            std::uint64_t ev_total = 0U;
            for (std::size_t r = 0U; r < reps; ++r) {
                const auto res =
                    run_e23_once(n, e23_horizon, full_log, with_async_jitter, scratch_csv);
                builds.push_back(res.build_ms);
                sims.push_back(res.sim_ms);
                logs.push_back(res.log_write_ms);
                totals.push_back(res.total_ms);
                evps.push_back(res.events_per_sec);
                drss.push_back(res.delta_rss_mb);
                cpus.push_back(res.cpu_util_pct);
                max_peak_rss = std::max(max_peak_rss, res.peak_rss_mb_val);
                ev_total = res.events_total;
            }
            const auto st_sim = summarize(sims);
            const auto st_bld = summarize(builds);
            const auto st_log = summarize(logs);
            const auto st_tot = summarize(totals);
            const auto st_evps = summarize(evps);
            const auto st_rss = summarize(drss);
            const auto st_cpu = summarize(cpus);

            e23_csv << mode_name << "," << n << "," << reps << "," << st_bld.mean << ","
                    << st_sim.mean << "," << st_sim.stddev << "," << st_log.mean << ","
                    << st_tot.mean << "," << ev_total << "," << st_evps.mean << ","
                    << st_rss.mean << "," << max_peak_rss << "," << st_cpu.mean << std::endl;

            e23_rows.push_back({
                {"mode", mode_name},
                {"model_count", n},
                {"trials", reps},
                {"build_ms_mean", st_bld.mean},
                {"sim_ms_mean", st_sim.mean},
                {"sim_ms_std", st_sim.stddev},
                {"log_write_ms_mean", st_log.mean},
                {"total_ms_mean", st_tot.mean},
                {"events_total", ev_total},
                {"events_per_sec_mean", st_evps.mean},
                {"delta_rss_mb_mean", st_rss.mean},
                {"peak_rss_mb_max", max_peak_rss},
                {"cpu_util_pct_mean", st_cpu.mean},
            });
        }
        std::error_code ec;
        std::filesystem::remove(scratch_csv, ec);
    };

    benchmark_e23_mode("summary_only", model_counts, false, false);
    benchmark_e23_mode("full_csv_logging", log_counts, true, false);
    benchmark_e23_mode("async_jitter_devs", jitter_counts, false, true);

    // --- E24: Parallel Experiment Replication Throughput ---
    // Warmup run (discarded so page cache / malloc steady-state is represented cleanly)
    (void)run_e24_replications(8U, 2.0, 2U);

    nlohmann::json e24_rows = nlohmann::json::array();
    std::ofstream e24_csv(output_dir / "e24_parallel_throughput.csv");
    e24_csv << "workers,replications,trials,runtime_s_mean,runtime_s_std,runtime_s_median,"
               "speedup_mean,efficiency_mean,reps_per_sec\n";

    double t_seq_mean = 0.0;
    for (const std::size_t w : worker_counts) {
        std::vector<double> times_s;
        for (std::size_t t = 0U; t < e24_trials; ++t) {
            times_s.push_back(run_e24_replications(e24_reps, e24_horizon, w));
        }
        const auto st = summarize(times_s);
        if (w == 1U || t_seq_mean <= 0.0) {
            t_seq_mean = st.mean;
        }
        const double speedup = t_seq_mean / std::max(1e-9, st.mean);
        const double eff = speedup / static_cast<double>(w);
        const double rps = static_cast<double>(e24_reps) / std::max(1e-9, st.mean);

        e24_csv << w << "," << e24_reps << "," << e24_trials << "," << st.mean << "," << st.stddev
                << "," << st.median << "," << speedup << "," << eff << "," << rps << std::endl;
        e24_rows.push_back({
            {"workers", w},
            {"replications", e24_reps},
            {"trials", e24_trials},
            {"runtime_s_mean", st.mean},
            {"runtime_s_std", st.stddev},
            {"runtime_s_median", st.median},
            {"speedup", speedup},
            {"efficiency", eff},
            {"reps_per_sec", rps},
        });
    }

    // Compare Cadmium ParallelRootCoordinator (OpenMP intra-step synchronization) at N = par_models
    nlohmann::json pdevs_omp_rows = nlohmann::json::array();
    double omp_base_ms = 0.0;
    for (const std::size_t w : worker_counts) {
        std::vector<double> ms_vals;
        for (std::size_t t = 0U; t < 2U; ++t) {
            ms_vals.push_back(run_parallel_root_coordinator(par_models, par_horizon, static_cast<int>(w)));
        }
        const auto st = summarize(ms_vals);
        if (w == 1U || omp_base_ms <= 0.0) {
            omp_base_ms = st.mean;
        }
        const double sp = omp_base_ms / std::max(1e-9, st.mean);
        pdevs_omp_rows.push_back({
            {"omp_threads", w},
            {"model_count", par_models},
            {"runtime_ms_mean", st.mean},
            {"speedup_vs_1t", sp},
            {"efficiency", sp / static_cast<double>(w)},
        });
    }

    nlohmann::json summary = {
        {"hardware", {
            {"cpu", detect_cpu_brand()},
            {"logical_cores", std::thread::hardware_concurrency()},
            {"note", "Local workstation execution (not an HPC cluster); OpenMP Parallel DEVS barrier vs independent replications"},
        }},
        {"e23_scalability", e23_rows},
        {"e24_parallel_replications", e24_rows},
        {"e24_parallel_devs_intra_step", pdevs_omp_rows},
    };

    std::ofstream sfs(output_dir / "e23_e24_scalability_summary.json");
    sfs << summary.dump(2) << "\n";
    std::cout << summary.dump(2) << "\n";
    return 0;
}
