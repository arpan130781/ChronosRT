#include "chronos/core/simulation_clock.hpp"
#include "chronos/cosim/chronos_system_cosim.hpp"
#include "chronos/cosim/equivalence_checker.hpp"
#include "chronos/cosim/rtl_register_map.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace cosim = chronos::cosim;
namespace models = chronos::models;
namespace devs = chronos::devs;
namespace core = chronos::core;

namespace {

std::vector<models::SafetyInputs> build_e20_trace() {
    std::vector<models::SafetyInputs> trace;
    // 20 ms control interval over 1.20 s covering normal operation, warning, critical overtemp,
    // blocked recovery, cooling recovery, sensor disconnect fault, WDT timeout, sw_fault, and clear.
    for (int step = 1; step <= 60; ++step) {
        const double t_s = static_cast<double>(step) * 0.020;
        models::SafetyInputs in;
        in.current_time_s = t_s;
        in.sensor_valid = true;
        in.requested_duty_per_mille = 350U;
        in.heartbeat_kick = true;

        if (step >= 1 && step <= 8) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(28.0 + 1.5 * step); // 29.5 .. 40.0 C
        } else if (step >= 9 && step <= 14) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(46.0); // WARNING threshold crossed
            in.requested_duty_per_mille = 600U;
        } else if (step >= 15 && step <= 18) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(56.5); // CRIT_OVERTEMP -> FAIL_SAFE
            in.clear_faults = (step == 18); // blocked clear while critical temp persists
        } else if (step >= 19 && step <= 23) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(32.0);
            in.clear_faults = (step == 19); // clean recovery on step 19
        } else if (step >= 24 && step <= 27) {
            in.temp_q8_8 = cosim::reg::kInvalidTempQ8_8;
            in.sensor_valid = false; // sensor disconnection -> FAIL_SAFE
        } else if (step >= 28 && step <= 31) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(30.0);
            in.clear_faults = (step == 28); // sensor restored -> NORMAL
        } else if (step >= 32 && step <= 46) {
            // Suppress heartbeat for 15 * 20ms = 300ms (> 250ms WDT_TIMEOUT)
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(34.0);
            in.heartbeat_kick = false;
        } else if (step >= 47 && step <= 52) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(34.0);
            in.clear_faults = (step == 47); // recover after WDT kick resumes
        } else if (step >= 53 && step <= 56) {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(35.0);
            in.sw_fault_inject = true;
        } else {
            in.temp_q8_8 = cosim::reg::float_c_to_q8_8(35.0);
            in.clear_faults = (step == 57);
        }

        trace.push_back(in);
    }
    return trace;
}

template <typename Fn>
double measure_ms(Fn&& fn) {
    const auto t0 = std::chrono::steady_clock::now();
    fn();
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count();
}

} // namespace

int main() {
    const std::filesystem::path out_dir = "results/raw";
    std::filesystem::create_directories(out_dir);

    // -------------------------------------------------------------------------
    // E20: Abstract Reference Model vs Verilator RTL Observable Equivalence
    // -------------------------------------------------------------------------
    const auto trace = build_e20_trace();

    cosim::CoSimConfig cyc_cfg;
    cyc_cfg.mode = cosim::CoSimMode::CycleAccurate;
    cyc_cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
    cyc_cfg.safety_config.watchdog_timeout_s = 0.250;

    cosim::CoSimConfig hyb_cfg;
    hyb_cfg.mode = cosim::CoSimMode::HybridScaledClock;
    hyb_cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
    hyb_cfg.safety_config.watchdog_timeout_s = 0.250;

    const auto cyc_summary = cosim::EquivalenceChecker::run_trace(trace, cyc_cfg);
    const auto hyb_summary = cosim::EquivalenceChecker::run_trace(trace, hyb_cfg);

    {
        std::ofstream csv(out_dir / "e20_abstract_vs_rtl_trace.csv");
        csv << "step,time_s,temp_c,req_duty_pm,ref_state,rtl_cyc_state,rtl_hyb_state,"
               "ref_ovr,rtl_cyc_ovr,ref_duty_pm,rtl_cyc_duty_pm,rtl_hyb_duty_pm,"
               "ref_faults,rtl_cyc_faults,rtl_cyc_cycles,rtl_cyc_time_ns,all_eq\n";
        for (std::size_t i = 0; i < trace.size(); ++i) {
            const auto& cs = cyc_summary.samples[i];
            const auto& hs = hyb_summary.samples[i];
            csv << i << ","
                << std::fixed << std::setprecision(6) << (static_cast<double>(cs.virtual_time_ns) * 1e-9) << ","
                << std::setprecision(4) << cs.temp_c << ","
                << cs.requested_duty_pm << ","
                << static_cast<int>(cs.ref_state) << ","
                << static_cast<int>(cs.rtl_state) << ","
                << static_cast<int>(hs.rtl_state) << ","
                << (cs.ref_override ? 1 : 0) << ","
                << (cs.rtl_override ? 1 : 0) << ","
                << cs.ref_eff_duty_pm << ","
                << cs.rtl_eff_duty_pm << ","
                << hs.rtl_eff_duty_pm << ","
                << cs.ref_fault_flags << ","
                << cs.rtl_fault_flags << ","
                << cs.rtl_cycles << ","
                << cs.rtl_time_ns << ","
                << ((cs.all_equivalent && hs.all_equivalent) ? 1 : 0) << "\n";
        }
    }

    // Closed-loop 10-second Cadmium DEVS system equivalence (Abstract vs Hybrid RTL)
    devs::ChronosDevsConfig devs_cfg;
    devs_cfg.sample_period_ns = core::ms_to_ns(50);
    devs_cfg.controller_config.mode = devs::ControllerMode::PI;
    devs_cfg.controller_config.pi_params.sample_time_s = 0.05;
    devs_cfg.safety_config.watchdog_timeout_s = 0.250;
    devs_cfg.faults = {
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(2.5), 1U, devs::FaultTarget::Sensor,
                                  devs::FaultAction::SensorDisconnect, 0.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(4.5), 1U, devs::FaultTarget::Sensor,
                                  devs::FaultAction::SensorHealthy, 0.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(4.6), 3U, devs::FaultTarget::SafetySupervisor,
                                  devs::FaultAction::SafetyClearFaults, 0.0},
            {},
            false},
    };

    auto abs_sys = std::make_shared<devs::ChronosDevsSystem>("abs_sys", devs_cfg);
    const double abs_devs_ms = measure_ms([&]() {
        cadmium::RootCoordinator root(abs_sys);
        root.start();
        root.simulate(10.0);
        root.stop();
    });

    auto rtl_sys = std::make_shared<cosim::ChronosDevsRtlSystem>("rtl_sys", devs_cfg, hyb_cfg);
    const double rtl_devs_ms = measure_ms([&]() {
        cadmium::RootCoordinator root(rtl_sys);
        root.start();
        root.simulate(10.0);
        root.stop();
    });

    const auto& abs_tele = abs_sys->logger->current_state().telemetry_records;
    const auto& rtl_tele = rtl_sys->logger->current_state().telemetry_records;
    std::size_t closed_loop_mismatches = 0U;
    double max_temp_diff_c = 0.0;
    {
        std::ofstream cl_csv(out_dir / "e20_closed_loop_devs_comparison.csv");
        cl_csv << "time_s,abs_temp_c,rtl_temp_c,abs_state,rtl_state,abs_duty_norm,rtl_duty_norm,abs_faults,rtl_faults\n";
        std::size_t ai = 0U, ri = 0U;
        for (core::SimTimeNs b = 0; b < core::seconds_to_ns(10.0); b += core::ms_to_ns(50)) {
            const core::SimTimeNs b_end = b + core::ms_to_ns(50);
            while (ai + 1U < abs_tele.size() && abs_tele[ai + 1U].time_ns < b_end) ++ai;
            while (ri + 1U < rtl_tele.size() && rtl_tele[ri + 1U].time_ns < b_end) ++ri;
            if (ai >= abs_tele.size() || ri >= rtl_tele.size() ||
                abs_tele[ai].time_ns < b || rtl_tele[ri].time_ns < b) {
                continue;
            }
            const auto& a = abs_tele[ai];
            const auto& r = rtl_tele[ri];
            const double diff_c = std::abs(a.temperature_c - r.temperature_c);
            max_temp_diff_c = std::max(max_temp_diff_c, diff_c);
            if (r.time_ns < a.time_ns || a.safety_state != r.safety_state ||
                a.override_active != r.override_active ||
                std::abs(a.effective_duty - r.effective_duty) > 1e-6) {
                ++closed_loop_mismatches;
            }
            cl_csv << std::fixed << std::setprecision(6) << core::ns_to_seconds(b) << ","
                   << a.temperature_c << "," << r.temperature_c << ","
                   << static_cast<int>(a.safety_state) << "," << static_cast<int>(r.safety_state) << ","
                   << a.effective_duty << "," << r.effective_duty << ","
                   << a.fault_flags << "," << r.fault_flags << "\n";
        }
    }

    {
        const auto& abs_plant = abs_sys->logger->current_state().plant_records;
        const auto& rtl_plant = rtl_sys->logger->current_state().plant_records;
        std::ofstream p_csv(out_dir / "e20_closed_loop_plant.csv");
        p_csv << "time_s,abs_plant_c,rtl_plant_c\n";
        const std::size_t np = std::min(abs_plant.size(), rtl_plant.size());
        for (std::size_t i = 0U; i < np; ++i) {
            const double diff_c = std::abs(abs_plant[i].temperature_c - rtl_plant[i].temperature_c);
            max_temp_diff_c = std::max(max_temp_diff_c, diff_c);
            p_csv << std::fixed << std::setprecision(6) << core::ns_to_seconds(abs_plant[i].time_ns) << ","
                  << abs_plant[i].temperature_c << "," << rtl_plant[i].temperature_c << "\n";
        }
    }

    // -------------------------------------------------------------------------
    // E21: Co-Simulation Modes, Timing Alignment & Fidelity-vs-Cost Benchmark
    // -------------------------------------------------------------------------
    std::ofstream align_csv(out_dir / "e21_timing_alignment.csv");
    align_csv << "step,target_ms,rtl_cycle_time_ms,alignment_err_ns,rtl_cycles,prop_cycles\n";

    cosim::VerilatorSafetyBridge align_bridge(cyc_cfg);
    align_bridge.reset(0);
    std::int64_t max_mmio_err_ns = 0;
    for (int k = 1; k <= 25; ++k) {
        const std::int64_t target_ns = static_cast<std::int64_t>(k) * 20'000'000LL; // every 20 ms
        models::SafetyInputs in;
        in.current_time_s = core::ns_to_seconds(target_ns);
        in.temp_q8_8 = cosim::reg::float_c_to_q8_8(30.0 + 0.5 * k);
        in.requested_duty_per_mille = static_cast<std::uint16_t>(200 + 10 * k);
        in.heartbeat_kick = true;
        (void)align_bridge.evaluate_at_ns(target_ns, in);
        const auto& st = align_bridge.time_sync().stats();
        const std::int64_t step_err = std::abs(st.rtl_time_ns - target_ns);
        max_mmio_err_ns = std::max(max_mmio_err_ns, step_err);
        align_csv << k << ","
                  << (static_cast<double>(target_ns) * 1e-6) << ","
                  << std::fixed << std::setprecision(6) << (static_cast<double>(st.rtl_time_ns) * 1e-6) << ","
                  << step_err << ","
                  << st.total_cycles << ","
                  << align_bridge.last_propagation_cycles() << "\n";
    }

    struct BenchRow {
        std::string mode;
        double sim_duration_s = 0.0;
        double wall_ms = 0.0;
        std::uint64_t rtl_cycles = 0U;
        double cycles_per_s = 0.0;
        double real_time_factor = 0.0;
        std::int64_t tick_resolution_ns = 0;
        int bus_latency_ns = 0;
    };
    std::vector<BenchRow> bench_rows;

    // Horizon sweep: Abstract DEVS vs Hybrid RTL (100 kHz) vs Cycle-Accurate MMIO (25 MHz) vs Cycle-Accurate SPI
    for (double horizon_s : {0.25, 0.50, 1.00, 2.00}) {
        const double sim_limit_s = horizon_s + 0.001; // Include event at exact t == horizon_s in Cadmium [0, limit)
        // 1. Abstract DEVS
        auto sys_abs = std::make_shared<devs::ChronosDevsSystem>("bench_abs", devs_cfg);
        const double ms_abs = measure_ms([&]() {
            cadmium::RootCoordinator root(sys_abs);
            root.start();
            root.simulate(sim_limit_s);
            root.stop();
        });
        bench_rows.push_back({"Abstract DEVS", horizon_s, ms_abs, 0ULL, 0.0,
                              horizon_s / (ms_abs * 1e-3), 1, 0});

        // 2. Hybrid Scaled-Clock RTL DEVS (100 kHz, 0 skipped cycles on scaled clock)
        auto sys_hyb = std::make_shared<cosim::ChronosDevsRtlSystem>("bench_hyb", devs_cfg, hyb_cfg);
        const double ms_hyb = measure_ms([&]() {
            cadmium::RootCoordinator root(sys_hyb);
            root.start();
            root.simulate(sim_limit_s);
            root.stop();
        });
        const auto cyc_hyb = sys_hyb->control_safety->safety->current_state().rtl->time_sync().stats().total_cycles;
        bench_rows.push_back({"Hybrid RTL DEVS (100 kHz)", horizon_s, ms_hyb, cyc_hyb,
                              static_cast<double>(cyc_hyb) / (ms_hyb * 1e-3),
                              horizon_s / (ms_hyb * 1e-3), 10'000, 30'000});

        // 3. Cycle-Accurate RTL MMIO DEVS (25 MHz, 0 skipped cycles)
        auto sys_cyc = std::make_shared<cosim::ChronosDevsRtlSystem>("bench_cyc", devs_cfg, cyc_cfg);
        const double ms_cyc = measure_ms([&]() {
            cadmium::RootCoordinator root(sys_cyc);
            root.start();
            root.simulate(sim_limit_s);
            root.stop();
        });
        const auto cyc_acc = sys_cyc->control_safety->safety->current_state().rtl->time_sync().stats().total_cycles;
        bench_rows.push_back({"Cycle-Accurate MMIO (25 MHz)", horizon_s, ms_cyc, cyc_acc,
                              static_cast<double>(cyc_acc) / (ms_cyc * 1e-3),
                              horizon_s / (ms_cyc * 1e-3), 40, 120});
    }

    // 4. Bit-level SPI Mode-0 co-simulation over 0.25 s and 0.50 s at 25 MHz
    cosim::CoSimConfig spi_cfg = cyc_cfg;
    spi_cfg.bus_mode = cosim::CoSimBusMode::SpiMode0;
    for (double horizon_s : {0.25, 0.50}) {
        const double sim_limit_s = horizon_s + 0.001;
        auto sys_spi = std::make_shared<cosim::ChronosDevsRtlSystem>("bench_spi", devs_cfg, spi_cfg);
        const double ms_spi = measure_ms([&]() {
            cadmium::RootCoordinator root(sys_spi);
            root.start();
            root.simulate(sim_limit_s);
            root.stop();
        });
        const auto cyc_spi = sys_spi->control_safety->safety->current_state().rtl->time_sync().stats().total_cycles;
        bench_rows.push_back({"Cycle-Accurate SPI Mode-0 (25 MHz)", horizon_s, ms_spi, cyc_spi,
                              static_cast<double>(cyc_spi) / (ms_spi * 1e-3),
                              horizon_s / (ms_spi * 1e-3), 40, 9600});
    }

    {
        std::ofstream bcsv(out_dir / "e21_cosim_modes_benchmark.csv");
        bcsv << "mode,sim_duration_s,wall_ms,rtl_cycles,cycles_per_s,real_time_factor,clk_resolution_ns,bus_latency_ns\n";
        for (const auto& r : bench_rows) {
            bcsv << r.mode << ","
                 << std::fixed << std::setprecision(4) << r.sim_duration_s << ","
                 << std::setprecision(4) << r.wall_ms << ","
                 << r.rtl_cycles << ","
                 << std::setprecision(2) << r.cycles_per_s << ","
                 << std::setprecision(4) << r.real_time_factor << ","
                 << r.tick_resolution_ns << ","
                 << r.bus_latency_ns << "\n";
        }
    }

    nlohmann::json summary = {
        {"e20_trace_steps", trace.size()},
        {"e20_cycle_accurate_eq_ratio", cyc_summary.equivalence_ratio},
        {"e20_cycle_accurate_mismatches", cyc_summary.state_mismatches + cyc_summary.override_mismatches + cyc_summary.duty_mismatches + cyc_summary.fault_flag_mismatches},
        {"e20_cycle_accurate_total_cycles", cyc_summary.total_rtl_cycles},
        {"e20_cycle_accurate_wall_ms", cyc_summary.wall_runtime_ms},
        {"e20_cycle_accurate_max_alignment_err_ns", cyc_summary.max_alignment_error_ns},
        {"e20_cycle_accurate_max_prop_cycles", cyc_summary.max_prop_cycles},
        {"e20_hybrid_eq_ratio", hyb_summary.equivalence_ratio},
        {"e20_hybrid_total_cycles", hyb_summary.total_rtl_cycles},
        {"e20_hybrid_wall_ms", hyb_summary.wall_runtime_ms},
        {"e20_closed_loop_10s_samples", abs_tele.size()},
        {"e20_closed_loop_mismatches", closed_loop_mismatches},
        {"e20_closed_loop_max_temp_diff_c", max_temp_diff_c},
        {"e20_closed_loop_abs_wall_ms", abs_devs_ms},
        {"e20_closed_loop_rtl_hybrid_wall_ms", rtl_devs_ms},
        {"e21_max_mmio_alignment_err_ns", max_mmio_err_ns},
        {"e21_benchmark_rows", bench_rows.size()}
    };
    {
        std::ofstream jout(out_dir / "e20_e21_cosim_summary.json");
        jout << summary.dump(2) << "\n";
    }

    std::cout << summary.dump(2) << "\n";
    return (cyc_summary.equivalence_ratio == 1.0 && hyb_summary.equivalence_ratio == 1.0 &&
            closed_loop_mismatches == 0U)
               ? 0
               : 1;
}
