#ifndef CHRONOS_DEVS_ATOMIC_VIRTUAL_SCHEDULER_DEVS_HPP
#define CHRONOS_DEVS_ATOMIC_VIRTUAL_SCHEDULER_DEVS_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/realtime/virtual_cpu_scheduler.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <ostream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace chronos::devs {

struct VirtualSchedulerDevsConfig {
    std::vector<realtime::TaskSpec> tasks = realtime::make_baseline_thermal_taskset();
    realtime::SchedulerConfig scheduler_cfg{};
    std::uint32_t control_task_id = 4U;
    bool trigger_control_on_sensor = true;
};

struct VirtualSchedulerDevsState {
    VirtualSchedulerDevsConfig cfg;
    realtime::OnlineCpuScheduler scheduler;
    core::SimTimeNs now_ns = 0;

    std::deque<SensorSampleMsg> pending_sensor_jobs{};
    std::vector<SensorSampleMsg> out_triggers{};
    std::vector<HeartbeatMsg> out_heartbeats{};
    std::vector<TaskLifecycleMsg> out_events{};

    bool frozen_fault = false;
    bool suppress_heartbeat_fault = false;
    bool deadline_miss_fault = false;
    std::uint64_t msg_order_seq = 1U;
    core::SimTimeNs extra_overload_ns = 0;
    ActiveFaultSet active_freeze_ids{};
    ActiveFaultSet active_hb_suppress_ids{};
    ActiveFaultSet active_dl_miss_ids{};
    ActiveFaultParamMap active_compute_delay_ms{};
    std::array<bool, 256> active_hw_ids{};
    std::unordered_map<std::uint64_t, std::uint8_t> job_hw_ids{};
    std::uint8_t next_hw_id_cursor = 1U;
    std::size_t hw_id_exhausted_count = 0U;

    VirtualSchedulerDevsState(VirtualSchedulerDevsConfig c, realtime::OnlineCpuScheduler s)
        : cfg(std::move(c)), scheduler(std::move(s)) {}
};

inline std::ostream& operator<<(std::ostream& os, const VirtualSchedulerDevsState& s) {
    return os << "SchedState(t_ns=" << s.now_ns << ",q=" << s.pending_sensor_jobs.size()
              << ",frozen=" << (s.frozen_fault ? 1 : 0) << ")";
}

/**
 * @brief Cadmium PDEVS adapter embedding OnlineCpuScheduler (RMS/EDF) into closed-loop control.
 *
 * Releasing a control task emits TaskRelease (+ arming SafetySupervisor deadline monitor),
 * dispatch emits TaskStart, deadline crossings emit DeadlineBound, and genuine CPU completion
 * emits TaskCompletion + SensorSample trigger + watchdog heartbeat kick.
 */
class VirtualSchedulerDevs : public cadmium::Atomic<VirtualSchedulerDevsState> {
  public:
    cadmium::Port<SensorSampleMsg> in_sensor;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<SensorSampleMsg> out_control_trigger;
    cadmium::Port<HeartbeatMsg> out_heartbeat;
    cadmium::Port<TaskLifecycleMsg> out_task_events;

    explicit VirtualSchedulerDevs(const std::string& component_id,
                                  VirtualSchedulerDevsConfig cfg = VirtualSchedulerDevsConfig{})
        : cadmium::Atomic<VirtualSchedulerDevsState>(component_id, make_initial_state(cfg)) {
        in_sensor = addInPort<SensorSampleMsg>("in_sensor");
        in_fault = addInPort<FaultCommandMsg>("in_fault");
        out_control_trigger = addOutPort<SensorSampleMsg>("out_control_trigger");
        out_heartbeat = addOutPort<HeartbeatMsg>("out_heartbeat");
        out_task_events = addOutPort<TaskLifecycleMsg>("out_task_events");
    }

    [[nodiscard]] const VirtualSchedulerDevsState& current_state() const noexcept { return state; }

    void internalTransition(VirtualSchedulerDevsState& s) const override {
        if (has_pending_outputs(s)) {
            s.out_triggers.clear();
            s.out_heartbeats.clear();
            s.out_events.clear();
            return;
        }
        const core::SimTimeNs t_next = s.scheduler.next_event_time_ns();
        if (t_next < 0) {
            return;
        }
        s.now_ns = std::max(s.now_ns, t_next);
        dispatch_events(s, s.scheduler.advance_until(s.now_ns));
    }

    void externalTransition(VirtualSchedulerDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));
        dispatch_events(s, s.scheduler.advance_until(s.now_ns));

        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::Controller) {
                continue;
            }
            switch (f.action) {
            case FaultAction::ControllerFreeze:
                s.active_freeze_ids.activate(f.fault_id);
                break;
            case FaultAction::ControllerMissHeartbeat:
                s.active_hb_suppress_ids.activate(f.fault_id);
                break;
            case FaultAction::ControllerDeadlineMiss:
                s.active_dl_miss_ids.activate(f.fault_id);
                break;
            case FaultAction::ControllerComputeDelayMs:
                s.active_compute_delay_ms.set(f.fault_id, std::max(0.0, f.param));
                break;
            case FaultAction::ControllerRestore:
                s.active_freeze_ids.deactivate(f.fault_id);
                s.active_hb_suppress_ids.deactivate(f.fault_id);
                s.active_dl_miss_ids.deactivate(f.fault_id);
                s.active_compute_delay_ms.remove(f.fault_id);
                break;
            default:
                break;
            }
            s.frozen_fault = s.active_freeze_ids.active();
            s.suppress_heartbeat_fault = s.active_hb_suppress_ids.active();
            s.deadline_miss_fault = s.active_dl_miss_ids.active();
            core::SimTimeNs overload_ns =
                static_cast<core::SimTimeNs>(std::llround(s.active_compute_delay_ms.sum() * 1.0e6));
            if (s.deadline_miss_fault) {
                overload_ns = std::max(overload_ns, find_control_deadline_ns(s.cfg) + core::ms_to_ns(5));
            }
            s.extra_overload_ns = overload_ns;
            s.scheduler.set_task_extra_wcet(s.cfg.control_task_id, s.extra_overload_ns);
        }

        if (!s.frozen_fault && s.cfg.trigger_control_on_sensor) {
            for (const auto& sample : in_sensor->getBag()) {
                s.pending_sensor_jobs.push_back(sample);
                s.scheduler.enqueue_aperiodic_job(s.cfg.control_task_id, s.now_ns);
            }
            dispatch_events(s, s.scheduler.advance_until(s.now_ns));
        }
    }

    void confluentTransition(VirtualSchedulerDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const VirtualSchedulerDevsState& s) const override {
        for (const auto& msg : s.out_triggers) {
            out_control_trigger->addMessage(msg);
        }
        for (const auto& hb : s.out_heartbeats) {
            out_heartbeat->addMessage(hb);
        }
        for (const auto& ev : s.out_events) {
            out_task_events->addMessage(ev);
        }
    }

    [[nodiscard]] double timeAdvance(const VirtualSchedulerDevsState& s) const override {
        if (has_pending_outputs(s)) {
            return 0.0;
        }
        const core::SimTimeNs t_next = s.scheduler.next_event_time_ns();
        if (t_next < 0) {
            return std::numeric_limits<double>::infinity();
        }
        return core::ns_to_seconds(std::max<core::SimTimeNs>(0LL, t_next - s.now_ns));
    }

  private:
    [[nodiscard]] static core::SimTimeNs find_control_deadline_ns(
        const VirtualSchedulerDevsConfig& cfg) noexcept {
        for (const auto& t : cfg.tasks) {
            if (t.task_id == cfg.control_task_id) {
                return (t.deadline_ns > 0) ? t.deadline_ns : t.period_ns;
            }
        }
        return core::ms_to_ns(50);
    }

    [[nodiscard]] static VirtualSchedulerDevsState make_initial_state(
        VirtualSchedulerDevsConfig cfg) {
        if (cfg.trigger_control_on_sensor) {
            for (auto& t : cfg.tasks) {
                if (t.task_id == cfg.control_task_id) {
                    t.periodic_enabled = false;
                }
            }
        }
        realtime::OnlineCpuScheduler sched(cfg.tasks, cfg.scheduler_cfg);
        return VirtualSchedulerDevsState{std::move(cfg), std::move(sched)};
    }

    [[nodiscard]] static bool has_pending_outputs(const VirtualSchedulerDevsState& s) noexcept {
        return !s.out_triggers.empty() || !s.out_heartbeats.empty() || !s.out_events.empty();
    }

    static void dispatch_events(VirtualSchedulerDevsState& s,
                                const std::vector<realtime::TaskLifecycleEvent>& events) {
        for (const auto& ev : events) {
            s.out_events.push_back(TaskLifecycleMsg{ev.time_ns,
                                                    ev.task_id,
                                                    ev.task_name,
                                                    ev.job_seq,
                                                    ev.kind,
                                                    ev.absolute_deadline_ns,
                                                    ev.response_time_ns,
                                                    ev.deadline_missed});

            if (ev.task_id != s.cfg.control_task_id) {
                continue;
            }
            if (s.frozen_fault) {
                if (ev.kind == realtime::TaskEventKind::TaskCompletion &&
                    !s.pending_sensor_jobs.empty()) {
                    s.pending_sensor_jobs.pop_front();
                }
                continue;
            }

            if (ev.kind == realtime::TaskEventKind::TaskRelease) {
                const auto [hw_id, allocated] = allocate_hw_job_id(s, ev.job_seq);
                if (allocated) {
                    s.out_heartbeats.push_back(HeartbeatMsg{
                        ev.time_ns, static_cast<std::uint64_t>(hw_id), /*task_start=*/true,
                        /*task_done=*/false, /*heartbeat_kick=*/false, s.msg_order_seq++});
                }
            } else if (ev.kind == realtime::TaskEventKind::TaskCompletion) {
                if (!s.pending_sensor_jobs.empty()) {
                    s.out_triggers.push_back(s.pending_sensor_jobs.front());
                    s.pending_sensor_jobs.pop_front();
                }
                const auto [hw_id, found] = release_hw_job_id(s, ev.job_seq);
                const std::uint64_t emit_seq =
                    found ? static_cast<std::uint64_t>(hw_id) : (ev.job_seq & 0xFFU);
                s.out_heartbeats.push_back(HeartbeatMsg{
                    ev.time_ns, emit_seq, /*task_start=*/false, /*task_done=*/true,
                    /*heartbeat_kick=*/!s.suppress_heartbeat_fault, s.msg_order_seq++});
            }
        }
    }

  public:
    [[nodiscard]] static std::pair<std::uint8_t, bool> allocate_hw_job_id(
        VirtualSchedulerDevsState& s,
        std::uint64_t job_seq) {
        if (const auto it = s.job_hw_ids.find(job_seq); it != s.job_hw_ids.end()) {
            return {it->second, true};
        }
        for (std::size_t off = 0U; off < 256U; ++off) {
            const std::uint8_t cand = static_cast<std::uint8_t>(
                (static_cast<unsigned>(s.next_hw_id_cursor) + off) & 0xFFU);
            if (!s.active_hw_ids[cand]) {
                s.active_hw_ids[cand] = true;
                s.job_hw_ids[job_seq] = cand;
                s.next_hw_id_cursor = static_cast<std::uint8_t>(
                    (static_cast<unsigned>(cand) + 1U) & 0xFFU);
                return {cand, true};
            }
        }
        ++s.hw_id_exhausted_count;
        return {0U, false};
    }

    [[nodiscard]] static std::pair<std::uint8_t, bool> release_hw_job_id(
        VirtualSchedulerDevsState& s,
        std::uint64_t job_seq) {
        const auto it = s.job_hw_ids.find(job_seq);
        if (it == s.job_hw_ids.end()) {
            return {0U, false};
        }
        const std::uint8_t hw_id = it->second;
        s.active_hw_ids[hw_id] = false;
        s.job_hw_ids.erase(it);
        return {hw_id, true};
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_VIRTUAL_SCHEDULER_DEVS_HPP
