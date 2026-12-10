#ifndef CHRONOS_REALTIME_VIRTUAL_CPU_SCHEDULER_HPP
#define CHRONOS_REALTIME_VIRTUAL_CPU_SCHEDULER_HPP

#include "chronos/realtime/task_types.hpp"

#include <cstdint>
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
