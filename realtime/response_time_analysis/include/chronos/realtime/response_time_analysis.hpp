#ifndef CHRONOS_REALTIME_RESPONSE_TIME_ANALYSIS_HPP
#define CHRONOS_REALTIME_RESPONSE_TIME_ANALYSIS_HPP

#include "chronos/realtime/task_types.hpp"

#include <cstddef>
#include <vector>

namespace chronos::realtime {

struct TaskRtaResult {
    std::uint32_t task_id = 0U;
    std::string name;
    core::SimTimeNs period_ns = 0;
    core::SimTimeNs deadline_ns = 0;
    core::SimTimeNs wcet_ns = 0;
    core::SimTimeNs blocking_ns = 0;
    core::SimTimeNs worst_case_response_ns = 0;
    bool schedulable = false;
    std::size_t iterations = 0U;
};

struct TasksetTheoryReport {
    double total_utilization = 0.0;
    double rms_liu_layland_bound = 0.0;
    bool passes_rms_sufficient_bound = false;
    bool passes_rms_exact_rta = false;
    bool passes_edf_utilization_test = false; ///< Exact for D_i == T_i without blocking/overhead
    std::vector<TaskRtaResult> rta_per_task;
};

/**
 * @brief Fixed-priority Response-Time Analysis (Joseph & Pandya 1986) & Liu-Layland bounds.
 */
class ResponseTimeAnalyzer {
  public:
    /// Classic Liu & Layland sufficient RMS utilization bound: n * (2^(1/n) - 1).
    [[nodiscard]] static double liu_layland_bound(std::size_t n_tasks);

    /// Total processor utilization sum(C_i / T_i).
    [[nodiscard]] static double total_utilization(const std::vector<TaskSpec>& tasks);

    /// Run exact Rate-Monotonic RTA (optional explicit per-task blocking times B_i).
    [[nodiscard]] static TasksetTheoryReport analyze_rms(
        const std::vector<TaskSpec>& tasks,
        const std::vector<core::SimTimeNs>& blocking_ns = {});
};

} // namespace chronos::realtime

#endif // CHRONOS_REALTIME_RESPONSE_TIME_ANALYSIS_HPP
