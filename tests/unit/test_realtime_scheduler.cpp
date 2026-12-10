#include "chronos/realtime/response_time_analysis.hpp"
#include "chronos/realtime/virtual_cpu_scheduler.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

using Catch::Approx;
using namespace chronos::core;
using namespace chronos::realtime;

TEST_CASE("Baseline 6-task thermal workload matches analytical utilization and RTA", "[rt][baseline]") {
    const auto tasks = make_baseline_thermal_taskset();
    const auto theory = ResponseTimeAnalyzer::analyze_rms(tasks);

    REQUIRE(theory.total_utilization == Approx(0.38).margin(1e-9));
    REQUIRE(theory.rms_liu_layland_bound == Approx(0.7348).margin(1e-3));
    REQUIRE(theory.passes_rms_sufficient_bound);
    REQUIRE(theory.passes_rms_exact_rta);
    REQUIRE(theory.passes_edf_utilization_test);

    // Worst-case response time for Logging (500 ms) at critical instant:
    // Verify analytical RTA <= deadline for all tasks and matches simulated max_response_ns
    for (const auto& r : theory.rta_per_task) {
        REQUIRE(r.schedulable);
        REQUIRE(r.worst_case_response_ns <= r.deadline_ns);
    }

    SchedulerConfig cfg;
    cfg.policy = SchedulingPolicy::RateMonotonic;
    cfg.horizon_ns = ms_to_ns(1000);
    VirtualCpuScheduler sim(tasks, cfg);
    const auto res = sim.simulate();

    REQUIRE(res.total_deadline_misses == 0U);
    REQUIRE(res.cpu_utilization == Approx(0.38).margin(1e-6));
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        REQUIRE(res.per_task[i].max_response_ns <= theory.rta_per_task[i].worst_case_response_ns);
        REQUIRE(res.per_task[i].max_response_ns == theory.rta_per_task[i].worst_case_response_ns);
    }
}

TEST_CASE("Task set above RMS sufficient bound can still pass exact RTA and simulation", "[rt][rta]") {
    // Harmonic task set: T={10, 20, 40} ms, C={3, 6, 10} ms -> U = 0.30 + 0.30 + 0.25 = 0.85 > 0.7798
    const std::vector<TaskSpec> tasks{
        TaskSpec{1U, "Fast", ms_to_ns(10), ms_to_ns(3), ms_to_ns(10), 0, 0},
        TaskSpec{2U, "Med", ms_to_ns(20), ms_to_ns(6), ms_to_ns(20), 0, 0},
        TaskSpec{3U, "Slow", ms_to_ns(40), ms_to_ns(10), ms_to_ns(40), 0, 0},
    };
    const auto theory = ResponseTimeAnalyzer::analyze_rms(tasks);
    REQUIRE(theory.total_utilization == Approx(0.85).margin(1e-9));
    REQUIRE_FALSE(theory.passes_rms_sufficient_bound);
    REQUIRE(theory.passes_rms_exact_rta); // Must NOT falsely classify as unschedulable

    SchedulerConfig cfg;
    cfg.policy = SchedulingPolicy::RateMonotonic;
    cfg.horizon_ns = ms_to_ns(200);
    VirtualCpuScheduler sim(tasks, cfg);
    const auto res = sim.simulate();
    REQUIRE(res.total_deadline_misses == 0U);
}

TEST_CASE("EDF schedules U=91.7% task set where fixed-priority RMS misses deadlines", "[rt][edf_vs_rms]") {
    const std::vector<TaskSpec> tasks{
        TaskSpec{1U, "T1", ms_to_ns(4), ms_to_ns(2), ms_to_ns(4), 0, 0},
        TaskSpec{2U, "T2", ms_to_ns(6), us_to_ns(2500), ms_to_ns(6), 0, 0},
    };
    const auto theory = ResponseTimeAnalyzer::analyze_rms(tasks);
    REQUIRE(theory.total_utilization == Approx(2.0 / 4.0 + 2.5 / 6.0).margin(1e-9));
    REQUIRE_FALSE(theory.passes_rms_exact_rta);
    REQUIRE(theory.passes_edf_utilization_test);

    SchedulerConfig rms_cfg{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(240), 0, 1ULL, true};
    const auto rms_res = VirtualCpuScheduler(tasks, rms_cfg).simulate();
    REQUIRE(rms_res.total_deadline_misses > 0U);

    SchedulerConfig edf_cfg{SchedulingPolicy::EarliestDeadlineFirst, ResourceProtocol::None, ms_to_ns(240), 0, 1ULL, true};
    const auto edf_res = VirtualCpuScheduler(tasks, edf_cfg).simulate();
    REQUIRE(edf_res.total_deadline_misses == 0U);
}

TEST_CASE("Priority Inheritance Protocol prevents unbounded priority inversion blocking", "[rt][pip]") {
    // Low task starts at t=0, locks resource for 3 ms; High releases at t=1 ms (D=6 ms, needs resource for 1 ms);
    // Medium releases at t=1.5 ms for 6 ms (does NOT use resource, preempts Low under None!)
    const std::vector<TaskSpec> tasks{
        TaskSpec{1U, "High", ms_to_ns(50), ms_to_ns(2), ms_to_ns(6), ms_to_ns(1), 0, true, 1U, ms_to_ns(0), ms_to_ns(1)},
        TaskSpec{2U, "Med", ms_to_ns(60), ms_to_ns(6), ms_to_ns(30), us_to_ns(1500), 0, false, 0U, 0, 0},
        TaskSpec{3U, "Low", ms_to_ns(100), ms_to_ns(4), ms_to_ns(50), 0, 0, true, 1U, ms_to_ns(0), ms_to_ns(3)},
    };

    const auto no_pip = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(20), 0, 1ULL, true})
                            .simulate();
    const auto with_pip = VirtualCpuScheduler(
        tasks, SchedulerConfig{SchedulingPolicy::RateMonotonic, ResourceProtocol::PriorityInheritance, ms_to_ns(20), 0, 1ULL, true})
                              .simulate();

    // Without PIP: High misses its 6 ms deadline because Med preempts Low!
    REQUIRE(no_pip.per_task[0].deadline_misses > 0U);
    REQUIRE(no_pip.per_task[0].max_response_ns > ms_to_ns(6));

    // With PIP: Low inherits High's priority, finishes lock at t=3 ms, High finishes at t=5 ms <= 6 ms!
    REQUIRE(with_pip.per_task[0].deadline_misses == 0U);
    REQUIRE(with_pip.per_task[0].max_response_ns <= ms_to_ns(6));
    REQUIRE(with_pip.per_task[0].max_blocking_ns < no_pip.per_task[0].max_blocking_ns);
}

TEST_CASE("Context-switch overhead slices are accounted accurately", "[rt][ctx]") {
    const std::vector<TaskSpec> tasks{
        TaskSpec{1U, "Fast", ms_to_ns(10), ms_to_ns(2), ms_to_ns(10), 0, 0},
        TaskSpec{2U, "Slow", ms_to_ns(20), ms_to_ns(4), ms_to_ns(20), 0, 0},
    };
    SchedulerConfig cfg{SchedulingPolicy::RateMonotonic, ResourceProtocol::None, ms_to_ns(40), us_to_ns(100), 1ULL, true};
    const auto res = VirtualCpuScheduler(tasks, cfg).simulate();
    REQUIRE(res.total_deadline_misses == 0U);
    REQUIRE(res.context_switches > 0U);
    REQUIRE(res.cpu_utilization > (2.0 / 10.0 + 4.0 / 20.0));
}
