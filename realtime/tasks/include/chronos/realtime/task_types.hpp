#ifndef CHRONOS_REALTIME_TASK_TYPES_HPP
#define CHRONOS_REALTIME_TASK_TYPES_HPP

#include "chronos/core/simulation_clock.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace chronos::realtime {

enum class SchedulingPolicy : std::uint8_t {
    RateMonotonic = 0U,
    EarliestDeadlineFirst = 1U
};

enum class ResourceProtocol : std::uint8_t {
    None = 0U,               ///< Unprotected mutex priority policy (allows priority inversion)
    PriorityInheritance = 1U ///< Priority Inheritance Protocol (PIP)
};

enum class SliceKind : std::uint8_t {
    Execution = 0U,
    ContextSwitch = 1U,
    Blocked = 2U
};

enum class TaskEventKind : std::uint8_t {
    TaskRelease = 0U,
    TaskStart = 1U,
    DeadlineBound = 2U,
    TaskCompletion = 3U
};

struct TaskLifecycleEvent {
    core::SimTimeNs time_ns = 0;
    std::uint32_t task_id = 0U;
    std::string task_name;
    std::uint64_t job_seq = 0U;
    TaskEventKind kind = TaskEventKind::TaskRelease;
    core::SimTimeNs absolute_deadline_ns = 0;
    core::SimTimeNs response_time_ns = 0;
    bool deadline_missed = false;
};

/**
 * @brief Periodic real-time task specification.
 *
 * Execution times represent assumed simulation parameters unless measured on target silicon.
 */
struct TaskSpec {
    std::uint32_t task_id = 0U;
    std::string name;
    core::SimTimeNs period_ns = 0;          ///< T_i [ns]
    core::SimTimeNs wcet_ns = 0;            ///< Assumed execution time C_i [ns]
    core::SimTimeNs deadline_ns = 0;        ///< Relative deadline D_i [ns] (0 => D_i = T_i)
    core::SimTimeNs phase_ns = 0;           ///< Initial release offset phi_i [ns]
    core::SimTimeNs max_release_jitter_ns = 0; ///< Bounded uniform release jitter [0, max]

    // Optional critical-section parameters for shared-resource blocking experiments
    bool uses_resource = false;
    std::uint32_t resource_id = 0U;
    core::SimTimeNs lock_acquire_offset_ns = 0; ///< Executed CPU offset before lock
    core::SimTimeNs lock_hold_duration_ns = 0;  ///< Executed CPU duration holding resource
    bool periodic_enabled = true;               ///< False for sensor-triggered aperiodic tasks
};

struct ScheduleSlice {
    std::uint32_t task_id = 0U;
    std::string task_name;
    std::uint64_t job_seq = 0U;
    core::SimTimeNs start_ns = 0;
    core::SimTimeNs end_ns = 0;
    SliceKind kind = SliceKind::Execution;
};

struct TaskMetrics {
    std::uint32_t task_id = 0U;
    std::string name;
    std::uint64_t jobs_released = 0U;
    std::uint64_t jobs_completed = 0U;
    std::uint64_t deadline_misses = 0U;
    std::uint64_t preemptions = 0U;
    std::uint64_t blocked_events = 0U;
    double deadline_miss_ratio = 0.0;
    double utilization = 0.0;
    core::SimTimeNs min_response_ns = 0;
    double mean_response_ns = 0.0;
    core::SimTimeNs max_response_ns = 0;
    core::SimTimeNs response_variation_ns = 0;
    core::SimTimeNs max_release_jitter_ns = 0;
    core::SimTimeNs max_start_jitter_ns = 0;
    core::SimTimeNs max_blocking_ns = 0;
};

struct SchedulerResult {
    SchedulingPolicy policy = SchedulingPolicy::RateMonotonic;
    ResourceProtocol resource_protocol = ResourceProtocol::None;
    core::SimTimeNs horizon_ns = 0;
    core::SimTimeNs busy_exec_ns = 0;
    core::SimTimeNs context_switch_overhead_ns = 0;
    std::uint64_t context_switches = 0U;
    std::uint64_t total_jobs_released = 0U;
    std::uint64_t total_jobs_completed = 0U;
    std::uint64_t total_deadline_misses = 0U;
    double cpu_utilization = 0.0;
    double overall_miss_ratio = 0.0;
    std::vector<TaskMetrics> per_task;
    std::vector<ScheduleSlice> timeline;
};

/// Construct the baseline 6-task thermal controller workload (Section 15 parameters).
[[nodiscard]] std::vector<TaskSpec> make_baseline_thermal_taskset();

} // namespace chronos::realtime

#endif // CHRONOS_REALTIME_TASK_TYPES_HPP
