#include "chronos/realtime/response_time_analysis.hpp"
#include "chronos/realtime/virtual_cpu_scheduler.hpp"

#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

using namespace chronos::core;
using namespace chronos::realtime;

const char* slice_kind_str(SliceKind k) noexcept {
    switch (k) {
    case SliceKind::Execution:
        return "EXEC";
    case SliceKind::ContextSwitch:
        return "CTX_SW";
    case SliceKind::Blocked:
        return "BLOCKED";
    }
    return "UNKNOWN";
}

void write_timeline_csv(const fs::path& path, const std::vector<ScheduleSlice>& timeline) {
    std::ofstream csv(path);
    csv << "task_id,task_name,job_seq,start_ms,end_ms,kind\n";
    csv << std::setprecision(9);
    for (const auto& s : timeline) {
        csv << s.task_id << ',' << s.task_name << ',' << s.job_seq << ','
            << static_cast<double>(s.start_ns) / 1e6 << ','
            << static_cast<double>(s.end_ns) / 1e6 << ',' << slice_kind_str(s.kind) << '\n';
    }
}

void run_e12_rms(const fs::path& out_dir) {
    const auto baseline = make_baseline_thermal_taskset();
    const auto theory = ResponseTimeAnalyzer::analyze_rms(baseline);
    const auto sim_res = VirtualCpuScheduler(
        baseline,
        SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(1000), 0, 1ULL, true})
                             .simulate();

    const auto gantt_res = VirtualCpuScheduler(
        baseline,
        SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(100), 0, 1ULL, true})
                               .simulate();
    write_timeline_csv(out_dir / "e12_rms_baseline_gantt.csv", gantt_res.timeline);

    std::ofstream rta_csv(out_dir / "e12_rms_rta.csv");
    rta_csv << "task_id,name,period_ms,wcet_ms,analytical_wcrt_ms,simulated_max_resp_ms,schedulable\n";
    for (std::size_t i = 0; i < baseline.size(); ++i) {
        rta_csv << baseline[i].task_id << ',' << baseline[i].name << ','
                << static_cast<double>(baseline[i].period_ns) / 1e6 << ','
                << static_cast<double>(baseline[i].wcet_ns) / 1e6 << ','
                << static_cast<double>(theory.rta_per_task[i].worst_case_response_ns) / 1e6 << ','
                << static_cast<double>(sim_res.per_task[i].max_response_ns) / 1e6 << ','
                << (theory.rta_per_task[i].schedulable ? 1 : 0) << '\n';
    }

    // Priority Inversion vs PIP Gantt demonstration
    const std::vector<TaskSpec> pip_tasks{
        TaskSpec{1U, "High", ms_to_ns(50), ms_to_ns(2), ms_to_ns(6), ms_to_ns(1), 0, true, 1U, ms_to_ns(0), ms_to_ns(1)},
        TaskSpec{2U, "Med", ms_to_ns(60), ms_to_ns(6), ms_to_ns(30), us_to_ns(1500), 0, false, 0U, 0, 0},
        TaskSpec{3U, "Low", ms_to_ns(100), ms_to_ns(4), ms_to_ns(50), 0, 0, true, 1U, ms_to_ns(0), ms_to_ns(3)},
    };
    const auto no_pip = VirtualCpuScheduler(
        pip_tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(16), 0, 1ULL, true})
                            .simulate();
    const auto with_pip = VirtualCpuScheduler(
        pip_tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::PriorityInheritance, ms_to_ns(16), 0, 1ULL, true})
                              .simulate();

    std::ofstream pip_csv(out_dir / "e12_pip_gantt.csv");
    pip_csv << "protocol,task_id,task_name,start_ms,end_ms\n";
    for (const auto& s : no_pip.timeline) {
        pip_csv << "NoPIP," << s.task_id << ',' << s.task_name << ','
                << static_cast<double>(s.start_ns) / 1e6 << ','
                << static_cast<double>(s.end_ns) / 1e6 << '\n';
    }
    for (const auto& s : with_pip.timeline) {
        pip_csv << "PIP," << s.task_id << ',' << s.task_name << ','
                << static_cast<double>(s.start_ns) / 1e6 << ','
                << static_cast<double>(s.end_ns) / 1e6 << '\n';
    }

    // Harmonic U=0.85 > U_LL(3)=0.7798 proof
    const std::vector<TaskSpec> harmonic_tasks{
        TaskSpec{1U, "H1", ms_to_ns(10), ms_to_ns(3), ms_to_ns(10), 0, 0},
        TaskSpec{2U, "H2", ms_to_ns(20), ms_to_ns(6), ms_to_ns(20), 0, 0},
        TaskSpec{3U, "H3", ms_to_ns(40), ms_to_ns(10), ms_to_ns(40), 0, 0},
    };
    const auto harmonic_theory = ResponseTimeAnalyzer::analyze_rms(harmonic_tasks);
    const auto harmonic_sim = VirtualCpuScheduler(
        harmonic_tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(200), 0, 1ULL, false})
                                  .simulate();

    nlohmann::json sum = {
        {"experiment_id", "E12"},
        {"title", "RMS Schedulability, RTA Verification, and Priority Inheritance"},
        {"provenance", {
            {"rta_and_bounds", "Mathematical prediction"},
            {"scheduler_traces", "Simulated result (assumed task execution times)"}
        }},
        {"baseline_utilization", theory.total_utilization},
        {"baseline_liu_layland_bound", theory.rms_liu_layland_bound},
        {"baseline_rms_misses", sim_res.total_deadline_misses},
        {"harmonic_u", harmonic_theory.total_utilization},
        {"harmonic_ll_bound", harmonic_theory.rms_liu_layland_bound},
        {"harmonic_passes_ll_sufficient", harmonic_theory.passes_rms_sufficient_bound},
        {"harmonic_passes_exact_rta", harmonic_theory.passes_rms_exact_rta},
        {"harmonic_sim_misses", harmonic_sim.total_deadline_misses},
        {"pip_high_task_misses_none", no_pip.per_task[0].deadline_misses},
        {"pip_high_task_misses_pip", with_pip.per_task[0].deadline_misses},
        {"pip_high_max_resp_none_ms", static_cast<double>(no_pip.per_task[0].max_response_ns) / 1e6},
        {"pip_high_max_resp_pip_ms", static_cast<double>(with_pip.per_task[0].max_response_ns) / 1e6},
    };
    std::ofstream jf(out_dir / "e12_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e13_edf(const fs::path& out_dir) {
    const std::vector<TaskSpec> tasks{
        TaskSpec{1U, "T1_4ms", ms_to_ns(4), ms_to_ns(2), ms_to_ns(4), 0, 0},
        TaskSpec{2U, "T2_6ms", ms_to_ns(6), us_to_ns(2500), ms_to_ns(6), 0, 0},
    };
    const auto theory = ResponseTimeAnalyzer::analyze_rms(tasks);
    const auto rms_res = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(24), 0, 1ULL, true})
                             .simulate();
    const auto edf_res = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::EarliestDeadlineFirst, ResourceProtocol::None, ms_to_ns(24), 0, 1ULL, true})
                             .simulate();

    std::ofstream csv(out_dir / "e13_edf_vs_rms_gantt.csv");
    csv << "policy,task_id,task_name,start_ms,end_ms\n";
    for (const auto& s : rms_res.timeline) {
        csv << "RMS," << s.task_id << ',' << s.task_name << ','
            << static_cast<double>(s.start_ns) / 1e6 << ',' << static_cast<double>(s.end_ns) / 1e6
            << '\n';
    }
    for (const auto& s : edf_res.timeline) {
        csv << "EDF," << s.task_id << ',' << s.task_name << ','
            << static_cast<double>(s.start_ns) / 1e6 << ',' << static_cast<double>(s.end_ns) / 1e6
            << '\n';
    }

    const auto rms_long = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(1200), 0, 1ULL, false})
                              .simulate();
    const auto edf_long = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::EarliestDeadlineFirst, ResourceProtocol::None, ms_to_ns(1200), 0, 1ULL, false})
                              .simulate();

    nlohmann::json sum = {
        {"experiment_id", "E13"},
        {"title", "EDF vs RMS Schedulability at U = 91.67%"},
        {"provenance", "Simulated result (assumed task execution times)"},
        {"utilization", theory.total_utilization},
        {"rms_exact_rta_schedulable", theory.passes_rms_exact_rta},
        {"edf_utilization_schedulable", theory.passes_edf_utilization_test},
        {"rms_misses_1200ms", rms_long.total_deadline_misses},
        {"edf_misses_1200ms", edf_long.total_deadline_misses},
        {"rms_miss_ratio", rms_long.overall_miss_ratio},
        {"edf_miss_ratio", edf_long.overall_miss_ratio},
    };
    std::ofstream jf(out_dir / "e13_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e14_overload_sweep(const fs::path& out_dir) {
    const auto base = make_baseline_thermal_taskset();
    const std::vector<double> scales{1.0, 1.5, 1.9, 2.1, 2.2, 2.35, 2.5, 2.65, 2.75, 2.9, 3.05, 3.2};

    std::ofstream csv(out_dir / "e14_overload_sweep.csv");
    csv << std::setprecision(8);
    csv << "scale,nominal_utilization,policy,achieved_cpu_util,overall_miss_ratio,"
           "safety_task_miss_ratio,logging_task_miss_ratio,total_misses\n";

    nlohmann::json points = nlohmann::json::array();
    for (const double scale : scales) {
        auto scaled = base;
        for (auto& t : scaled) {
            t.wcet_ns = static_cast<SimTimeNs>(std::llround(static_cast<double>(t.wcet_ns) * scale));
        }
        const double u_nom = ResponseTimeAnalyzer::total_utilization(scaled);

        for (const auto policy : {SchedulingPolicy::RateMonotonic, SchedulingPolicy::EarliestDeadlineFirst}) {
            const auto res = VirtualCpuScheduler(
                scaled, SchedulerConfig{policy, ResourceProtocol::None, ms_to_ns(2000), 0, 1ULL, false})
                                 .simulate();
            const std::string pname =
                (policy == SchedulingPolicy::RateMonotonic) ? "RMS" : "EDF";
            const double safety_mr = res.per_task.front().deadline_miss_ratio;
            const double log_mr = res.per_task.back().deadline_miss_ratio;

            csv << scale << ',' << u_nom << ',' << pname << ',' << res.cpu_utilization << ','
                << res.overall_miss_ratio << ',' << safety_mr << ',' << log_mr << ','
                << res.total_deadline_misses << '\n';

            points.push_back({
                {"scale", scale},
                {"nominal_utilization", u_nom},
                {"policy", pname},
                {"overall_miss_ratio", res.overall_miss_ratio},
                {"safety_task_miss_ratio", safety_mr},
                {"logging_task_miss_ratio", log_mr},
            });
        }
    }

    nlohmann::json sum = {
        {"experiment_id", "E14"},
        {"title", "Processor Overload Sweep: RMS Priority Protection vs EDF"},
        {"provenance", "Simulated result (assumed task execution times)"},
        {"horizon_ms", 2000},
        {"sweep_points", points},
    };
    std::ofstream jf(out_dir / "e14_summary.json");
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
        run_e12_rms(out_dir);
        run_e13_edf(out_dir);
        run_e14_overload_sweep(out_dir);
        std::cout << "[OK] Completed E12-E14 scheduling experiments -> " << out_dir << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }
}
