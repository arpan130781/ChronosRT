#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/network/virtual_can_bus.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

using namespace chronos::core;
using namespace chronos::devs;
using namespace chronos::models;
using namespace chronos::network;

ChronosDevsConfig make_net_devs_config(SimTimeNs sample_period_ns,
                                        SimTimeNs base_delay_ns,
                                        double drop_prob,
                                        double stale_timeout_s) {
    ChronosDevsConfig cfg;
    cfg.enable_integrated_rt_can = false; // Isolate abstract CommunicationNetworkDevs sweep parameters
    cfg.sample_period_ns = sample_period_ns;
    cfg.sensor_params.sampling_period_s = ns_to_seconds(sample_period_ns);
    cfg.sensor_params.noise_stddev_c = 0.0;
    cfg.sensor_params.quantization_step_c = 0.0;

    cfg.network_config.base_delay_ns = base_delay_ns;
    cfg.network_config.drop_probability = drop_prob;
    cfg.network_config.seed = 9001ULL;

    const auto [kp, ki] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    cfg.controller_config.mode = ControllerMode::PI;
    cfg.controller_config.pi_params.setpoint_c = 35.0;
    cfg.controller_config.pi_params.kp = kp;
    cfg.controller_config.pi_params.ki = ki;
    cfg.controller_config.pi_params.sample_time_s = ns_to_seconds(sample_period_ns);
    cfg.controller_config.pi_params.stale_timeout_s = stale_timeout_s;

    // Set watchdog generously above network delay/loss sweeps when testing control loop sensitivity
    cfg.safety_config.watchdog_timeout_s = 60.0;
    cfg.safety_config.deadline_limit_s = 10.0;
    return cfg;
}

ControlPerformanceMetrics run_devs_control_sweep_case(const ChronosDevsConfig& cfg, double duration_s) {
    auto sys = std::make_shared<ChronosDevsSystem>("chronos_net", cfg);
    auto logger = sys->logger;
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(duration_s + 1e-9);
    root.stop();

    const auto& plants = logger->current_state().plant_records;
    const auto& telems = logger->current_state().telemetry_records;
    std::vector<ControlTrajectorySample> samples;
    samples.reserve(plants.size());

    std::size_t tidx = 0U;
    double last_u = 0.0;
    for (const auto& p : plants) {
        while (tidx < telems.size() && telems[tidx].time_ns <= p.time_ns) {
            last_u = telems[tidx].effective_duty;
            ++tidx;
        }
        samples.push_back(ControlTrajectorySample{ns_to_seconds(p.time_ns), p.temperature_c, 35.0, last_u});
    }
    return compute_control_metrics(samples, 0.5, 50.0);
}

void run_e09_delay_sensitivity(const fs::path& out_dir) {
    // Sweep transport delay [ms] using 250 ms sampling period over 300 s
    const std::vector<std::int64_t> delays_ms{0, 100, 500, 1000, 2000, 4000, 6000, 8000, 10000};
    std::ofstream csv(out_dir / "e09_delay_sweep.csv");
    csv << std::setprecision(9);
    csv << "delay_ms,iae_c_s,overshoot_c,settling_time_s,steady_state_error_c,max_temp_c\n";

    nlohmann::json pts = nlohmann::json::array();
    for (const auto d_ms : delays_ms) {
        const auto cfg = make_net_devs_config(ms_to_ns(250), ms_to_ns(d_ms), 0.0, 20.0);
        const auto m = run_devs_control_sweep_case(cfg, 300.0);
        csv << d_ms << ',' << m.iae_c_s << ',' << m.overshoot_c << ',' << m.settling_time_s << ','
            << m.steady_state_error_c << ',' << m.max_temp_c << '\n';
        pts.push_back({
            {"delay_ms", d_ms},
            {"iae_c_s", m.iae_c_s},
            {"overshoot_c", m.overshoot_c},
            {"settling_time_s", m.settling_time_s},
            {"steady_state_error_c", m.steady_state_error_c},
        });
    }

    nlohmann::json sum = {
        {"experiment_id", "E09"},
        {"title", "Communication Delay Sensitivity (Cadmium DEVS)"},
        {"provenance", "Simulated result"},
        {"points", pts},
    };
    std::ofstream jf(out_dir / "e09_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e10_packet_loss(const fs::path& out_dir) {
    const std::vector<double> losses{0.0, 0.1, 0.25, 0.5, 0.7, 0.85, 0.95};
    std::ofstream csv(out_dir / "e10_packet_loss_sweep.csv");
    csv << std::setprecision(9);
    csv << "drop_prob,delivered_count,dropped_count,iae_c_s,overshoot_c,final_temp_c,steady_state_error_c\n";

    nlohmann::json pts = nlohmann::json::array();
    for (const double p : losses) {
        auto cfg = make_net_devs_config(ms_to_ns(100), ms_to_ns(5), p, 1.0);
        cfg.enable_integrated_rt_can = false;
        auto sys = std::make_shared<ChronosDevsSystem>("chronos_loss", cfg);
        auto logger = sys->logger;
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(250.0 + 1e-9);
        root.stop();

        const auto& plants = logger->current_state().plant_records;
        const auto& telems = logger->current_state().telemetry_records;
        std::vector<ControlTrajectorySample> samples;
        samples.reserve(plants.size());
        std::size_t tidx = 0U;
        double last_u = 0.0;
        for (const auto& pl : plants) {
            while (tidx < telems.size() && telems[tidx].time_ns <= pl.time_ns) {
                last_u = telems[tidx].effective_duty;
                ++tidx;
            }
            samples.push_back(ControlTrajectorySample{ns_to_seconds(pl.time_ns), pl.temperature_c, 35.0, last_u});
        }
        const auto m = compute_control_metrics(samples, 0.5, 40.0);
        const std::uint64_t deliv = sys->network_delivered_count();
        const std::uint64_t drop = sys->network_dropped_count();
        csv << p << ',' << deliv << ',' << drop
            << ',' << m.iae_c_s << ',' << m.overshoot_c << ',' << m.final_temp_c << ','
            << m.steady_state_error_c << '\n';
        pts.push_back({
            {"drop_prob", p},
            {"delivered_count", deliv},
            {"dropped_count", drop},
            {"iae_c_s", m.iae_c_s},
            {"final_temp_c", m.final_temp_c},
            {"steady_state_error_c", m.steady_state_error_c},
        });
    }

    nlohmann::json sum = {
        {"experiment_id", "E10"},
        {"title", "Network Packet Loss Sensitivity (Cadmium DEVS)"},
        {"provenance", "Simulated result"},
        {"points", pts},
    };
    std::ofstream jf(out_dir / "e10_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e11_can_arbitration(const fs::path& out_dir) {
    CanBusConfig cfg;
    cfg.bitrate_bps = 500'000U;
    cfg.stuffing_model = BitStuffingModel::WorstCaseIso11898;
    cfg.seed = 5555ULL;

    // 4 primary ChronosRT flows + background bursts to inspect priority arbitration
    const std::vector<CanFlowSpec> flows{
        CanFlowSpec{0x100U, 8U, ms_to_ns(2), ms_to_ns(2), 0},  // Safety/Heartbeat
        CanFlowSpec{0x200U, 8U, ms_to_ns(4), ms_to_ns(4), 0},  // Sensor
        CanFlowSpec{0x300U, 8U, ms_to_ns(5), ms_to_ns(5), 0},  // Control
        CanFlowSpec{0x500U, 8U, ms_to_ns(2), ms_to_ns(2), 0},  // High-rate Telemetry load
        CanFlowSpec{0x600U, 8U, ms_to_ns(2), ms_to_ns(2), 0},  // Bulk Logging load
    };
    const auto davis_wcrt = VirtualCanBus::analyze_davis_wcrt(flows, cfg);

    VirtualCanBus bus(cfg);
    const SimTimeNs horizon_ns = ms_to_ns(200);
    // Asynchronous multi-node CAN contention with deterministic jittered release offsets
    std::mt19937_64 can_rng(5555ULL);
    std::uniform_int_distribution<SimTimeNs> jitter_dist(0, us_to_ns(350));
    struct ArrivalEvt {
        SimTimeNs t_ns;
        std::uint16_t cob_id;
    };
    std::vector<ArrivalEvt> events;
    for (SimTimeNs t = 0; t < horizon_ns; t += ms_to_ns(2)) {
        events.push_back(ArrivalEvt{t + jitter_dist(can_rng), 0x100U});
        events.push_back(ArrivalEvt{t + jitter_dist(can_rng), 0x500U});
        events.push_back(ArrivalEvt{t + jitter_dist(can_rng), 0x600U});
    }
    for (SimTimeNs t = 0; t < horizon_ns; t += ms_to_ns(4)) {
        events.push_back(ArrivalEvt{t + jitter_dist(can_rng), 0x200U});
    }
    for (SimTimeNs t = 0; t < horizon_ns; t += ms_to_ns(5)) {
        events.push_back(ArrivalEvt{t + jitter_dist(can_rng), 0x300U});
    }
    std::sort(events.begin(), events.end(), [](const ArrivalEvt& a, const ArrivalEvt& b) {
        if (a.t_ns != b.t_ns) {
            return a.t_ns < b.t_ns;
        }
        return a.cob_id < b.cob_id;
    });
    for (const auto& ev : events) {
        bus.enqueue(CanFrame{ev.cob_id, 8U}, ev.t_ns);
    }
    bus.advance_until(horizon_ns + ms_to_ns(10));
    const auto stats = bus.compute_stats(horizon_ns);

    std::ofstream lat_csv(out_dir / "e11_can_latencies.csv");
    lat_csv << std::setprecision(8);
    lat_csv << "cob_id_hex,enqueue_us,start_tx_us,deliver_us,latency_us,queue_wait_us\n";
    for (const auto& f : bus.delivered_history()) {
        lat_csv << "0x" << std::hex << f.cob_id << std::dec << ','
                << static_cast<double>(f.enqueue_time_ns) / 1e3 << ','
                << static_cast<double>(f.start_tx_time_ns) / 1e3 << ','
                << static_cast<double>(f.deliver_time_ns) / 1e3 << ','
                << static_cast<double>(f.deliver_time_ns - f.enqueue_time_ns) / 1e3 << ','
                << static_cast<double>(f.start_tx_time_ns - f.enqueue_time_ns) / 1e3 << '\n';
    }

    // Utilization sweep by varying homogeneous asynchronous background CAN frame rate
    std::ofstream sweep_csv(out_dir / "e11_can_contention_sweep.csv");
    sweep_csv << std::setprecision(8);
    sweep_csv << "bg_period_ms,bus_utilization,mean_latency_us,p95_latency_us,p99_latency_us,jitter_us,throughput_fps\n";
    for (const double rate_fps : {400.0, 900.0, 1400.0, 1900.0, 2400.0, 2900.0, 3400.0}) {
        VirtualCanBus sbus(cfg);
        std::mt19937_64 srng(7777ULL);
        const SimTimeNs shorizon = ms_to_ns(300);
        const double mean_interarrival_ns = 1e9 / rate_fps;
        std::exponential_distribution<double> exp_dist(1.0 / mean_interarrival_ns);
        std::uniform_int_distribution<std::size_t> prio_pick(0U, 4U);
        const std::array<std::uint16_t, 5> ids{0x100U, 0x200U, 0x300U, 0x500U, 0x600U};
        double t_cur = 0.0;
        while (true) {
            t_cur += exp_dist(srng);
            const auto t_ns = static_cast<SimTimeNs>(std::llround(t_cur));
            if (t_ns >= shorizon) {
                break;
            }
            sbus.enqueue(CanFrame{ids[prio_pick(srng)], 8U}, t_ns);
        }
        sbus.advance_until(shorizon + ms_to_ns(20));
        const auto st = sbus.compute_stats(shorizon);
        sweep_csv << (1000.0 / rate_fps) << ',' << st.bus_utilization << ','
                  << st.mean_latency_ns / 1e3 << ',' << st.p95_latency_ns / 1e3 << ','
                  << st.p99_latency_ns / 1e3 << ',' << st.jitter_stddev_ns / 1e3 << ','
                  << st.throughput_fps << '\n';
    }

    nlohmann::json wcrt_json = nlohmann::json::array();
    for (const auto& w : davis_wcrt) {
        wcrt_json.push_back({
            {"cob_id", w.cob_id},
            {"tx_duration_us", static_cast<double>(w.tx_duration_ns) / 1e3},
            {"davis_wcrt_us", static_cast<double>(w.worst_case_response_ns) / 1e3},
            {"schedulable", w.schedulable},
        });
    }

    nlohmann::json sum = {
        {"experiment_id", "E11"},
        {"title", "Virtual CAN Bus Priority Arbitration & Contention (500 kbps)"},
        {"provenance", {
            {"davis_wcrt", "Mathematical prediction"},
            {"can_traces", "Simulated result"}
        }},
        {"bitrate_bps", cfg.bitrate_bps},
        {"delivered_count", stats.delivered_count},
        {"bus_utilization", stats.bus_utilization},
        {"mean_latency_us", stats.mean_latency_ns / 1e3},
        {"median_latency_us", stats.median_latency_ns / 1e3},
        {"p95_latency_us", stats.p95_latency_ns / 1e3},
        {"p99_latency_us", stats.p99_latency_ns / 1e3},
        {"jitter_stddev_us", stats.jitter_stddev_ns / 1e3},
        {"throughput_fps", stats.throughput_fps},
        {"davis_wcrt_bounds", wcrt_json},
    };
    std::ofstream jf(out_dir / "e11_summary.json");
    jf << std::setw(2) << sum << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        fs::path out_dir = "results/raw";
        for (int i = 1; i < argc; ++i) {
            if (std::string(argv[i]) == "--output-dir" && i + 1 < argc) {
                out_dir = argv[++i];
            }
        }
        fs::create_directories(out_dir);
        run_e09_delay_sensitivity(out_dir);
        run_e10_packet_loss(out_dir);
        run_e11_can_arbitration(out_dir);
        std::cout << "[OK] Completed E09-E11 network experiments -> " << out_dir << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }
}
