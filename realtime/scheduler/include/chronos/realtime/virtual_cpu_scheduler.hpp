#ifndef CHRONOS_REALTIME_VIRTUAL_CPU_SCHEDULER_HPP
#define CHRONOS_REALTIME_VIRTUAL_CPU_SCHEDULER_HPP

#include "chronos/realtime/task_types.hpp"

#include <cstdint>
#include <limits>
#include <random>
#include <unordered_map>
#include <vector>

namespace chronos::realtime {

struct SchedulerConfig {
    SchedulingPolicy policy = SchedulingPolicy::RateMonotonic;
    ResourceProtocol resource_protocol = ResourceProtocol::None;
    core::SimTimeNs horizon_ns = core::ms_to_ns(1000);
    core::SimTimeNs context_switch_overhead_ns = 0;
    std::uint64_t seed = 2026ULL;
    bool record_timeline = true;
};

/**
 * @brief Incremental event-driven virtual CPU scheduler shared by batch RTA and DEVS adapters.
 *
 * Emits distinct TaskRelease, TaskStart, DeadlineBound, and TaskCompletion lifecycle events
 * while supporting both periodic background tasks and sensor-triggered aperiodic jobs.
 */
class OnlineCpuScheduler {
  public:
    explicit OnlineCpuScheduler(std::vector<TaskSpec> tasks, SchedulerConfig cfg = SchedulerConfig{});

    void reset();

    /// Trigger an explicit aperiodic release of task_id at release_ns (with optional extra WCET).
    void enqueue_aperiodic_job(std::uint32_t task_id,
                               core::SimTimeNs release_ns,
                               core::SimTimeNs extra_wcet_ns = 0);

    /// Adjust runtime overload extra WCET [ns] added to future releases of task_id.
    void set_task_extra_wcet(std::uint32_t task_id, core::SimTimeNs extra_wcet_ns);

    /// Earliest future scheduler event timestamp (release, deadline, switch, lock, completion),
    /// or -1 if completely idle with no periodic releases armed.
    [[nodiscard]] core::SimTimeNs next_event_time_ns() const;

    /// Advance virtual CPU state monotonically up to target_ns, returning lifecycle events.
    std::vector<TaskLifecycleEvent> advance_until(core::SimTimeNs target_ns);

    /// Build summary metrics over [0, end_ns].
    [[nodiscard]] SchedulerResult finalize(core::SimTimeNs end_ns) const;

    [[nodiscard]] const std::vector<TaskSpec>& tasks() const noexcept { return tasks_; }
    [[nodiscard]] const SchedulerConfig& config() const noexcept { return config_; }
    [[nodiscard]] core::SimTimeNs now_ns() const noexcept { return now_ns_; }

  private:
    struct ActiveJob {
        std::size_t task_idx = 0U;
        std::uint32_t task_id = 0U;
        std::uint64_t job_seq = 0U;
        core::SimTimeNs nominal_release_ns = 0;
        core::SimTimeNs actual_release_ns = 0;
        core::SimTimeNs absolute_deadline_ns = 0;
        core::SimTimeNs remaining_ns = 0;
        core::SimTimeNs executed_ns = 0;
        core::SimTimeNs first_start_ns = -1;
        core::SimTimeNs blocked_since_ns = -1;
        bool deadline_missed_recorded = false;
        bool deadline_event_emitted = false;
        bool holding_resource = false;
        bool started = false;
    };

    struct PendingRelease {
        core::SimTimeNs actual_ns = 0;
        core::SimTimeNs nominal_ns = 0;
        std::size_t task_idx = 0U;
        std::uint64_t job_seq = 0U;
        core::SimTimeNs extra_wcet_ns = 0;
    };

    struct JobKey {
        std::size_t task_idx = 0U;
        std::uint64_t job_seq = 0U;
        bool operator==(const JobKey& o) const noexcept {
            return task_idx == o.task_idx && job_seq == o.job_seq;
        }
    };

    std::vector<TaskSpec> tasks_;
    SchedulerConfig config_;
    std::mt19937_64 rng_{2026ULL};
    core::SimTimeNs now_ns_ = 0;

    std::vector<std::size_t> base_rms_rank_;
    std::vector<double> resp_sum_;
    std::vector<core::SimTimeNs> min_start_delay_;
    std::vector<core::SimTimeNs> max_start_delay_;
    std::vector<core::SimTimeNs> next_periodic_nom_ns_;
    std::vector<core::SimTimeNs> next_periodic_act_ns_;
    std::vector<std::uint64_t> next_periodic_seq_;
    std::vector<std::uint64_t> aperiodic_seq_;
    std::vector<core::SimTimeNs> task_extra_wcet_ns_;
    std::unordered_map<std::uint32_t, std::size_t> task_index_by_id_;

    std::vector<PendingRelease> pending_aperiodic_;
    std::vector<ActiveJob> active_jobs_;
    std::unordered_map<std::uint32_t, JobKey> resource_owner_;

    bool has_running_ = false;
    JobKey running_key_{0U, 0U};
    core::SimTimeNs switch_remaining_ns_ = 0;
    JobKey switch_target_key_{0U, 0U};
    std::uint32_t switch_target_id_ = 0U;
    std::string switch_target_name_;
    bool in_context_switch_ = false;

    SchedulerResult result_{};

    [[nodiscard]] std::size_t find_job_idx(const JobKey& k) const noexcept;
    [[nodiscard]] bool higher_priority(const ActiveJob& a,
                                       const ActiveJob& b,
                                       const std::vector<std::size_t>& eff_rms_rank,
                                       const std::vector<core::SimTimeNs>& eff_edf_dl) const noexcept;
    void record_slice(std::uint32_t tid,
                      const std::string& tname,
                      std::uint64_t jseq,
                      core::SimTimeNs s_ns,
                      core::SimTimeNs e_ns,
                      SliceKind kind);
    void schedule_next_periodic(std::size_t task_idx);
};

/**
 * @brief Event-driven single-core virtual RTOS scheduler (RMS, EDF, Context Switch, PIP).
 */
class VirtualCpuScheduler {
  public:
    explicit VirtualCpuScheduler(std::vector<TaskSpec> tasks, SchedulerConfig cfg = SchedulerConfig{});

    static void validate_tasks(const std::vector<TaskSpec>& tasks);

    /// Execute deterministic event-driven schedule from t = 0 to cfg.horizon_ns.
    [[nodiscard]] SchedulerResult simulate();

    [[nodiscard]] const std::vector<TaskSpec>& tasks() const noexcept { return tasks_; }
    [[nodiscard]] const SchedulerConfig& config() const noexcept { return config_; }

  private:
    std::vector<TaskSpec> tasks_;
    SchedulerConfig config_;
};

} // namespace chronos::realtime

#endif // CHRONOS_REALTIME_VIRTUAL_CPU_SCHEDULER_HPP
