#include "chronos/realtime/virtual_cpu_scheduler.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace chronos::realtime {

OnlineCpuScheduler::OnlineCpuScheduler(std::vector<TaskSpec> tasks, SchedulerConfig cfg)
    : tasks_(std::move(tasks)), config_(cfg) {
    VirtualCpuScheduler::validate_tasks(tasks_);
    if (config_.horizon_ns < 0) {
        throw std::invalid_argument("SchedulerConfig.horizon_ns must be non-negative");
    }
    if (config_.context_switch_overhead_ns < 0) {
        throw std::invalid_argument("context_switch_overhead_ns must be non-negative");
    }
    reset();
}

void OnlineCpuScheduler::reset() {
    const std::size_t n = tasks_.size();
    rng_.seed(config_.seed);
    now_ns_ = 0;

    result_ = SchedulerResult{};
    result_.policy = config_.policy;
    result_.resource_protocol = config_.resource_protocol;
    result_.horizon_ns = config_.horizon_ns;
    result_.context_switch_overhead_ns = config_.context_switch_overhead_ns;
    result_.per_task.resize(n);

    std::vector<std::size_t> rms_rank_order(n);
    task_index_by_id_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        rms_rank_order[i] = i;
        task_index_by_id_[tasks_[i].task_id] = i;
        result_.per_task[i].task_id = tasks_[i].task_id;
        result_.per_task[i].name = tasks_[i].name;
        result_.per_task[i].min_response_ns = std::numeric_limits<core::SimTimeNs>::max();
    }
    std::sort(rms_rank_order.begin(), rms_rank_order.end(), [&](std::size_t a, std::size_t b) {
        if (tasks_[a].period_ns != tasks_[b].period_ns) {
            return tasks_[a].period_ns < tasks_[b].period_ns;
        }
        return tasks_[a].task_id < tasks_[b].task_id;
    });
    base_rms_rank_.assign(n, 0U);
    for (std::size_t rank = 0; rank < n; ++rank) {
        base_rms_rank_[rms_rank_order[rank]] = rank;
    }

    resp_sum_.assign(n, 0.0);
    min_start_delay_.assign(n, std::numeric_limits<core::SimTimeNs>::max());
    max_start_delay_.assign(n, 0);
    next_periodic_nom_ns_.assign(n, 0);
    next_periodic_act_ns_.assign(n, std::numeric_limits<core::SimTimeNs>::max());
    next_periodic_seq_.assign(n, 1U);
    aperiodic_seq_.assign(n, 1'000'000U);
    task_extra_wcet_ns_.assign(n, 0);

    for (std::size_t i = 0; i < n; ++i) {
        next_periodic_nom_ns_[i] = tasks_[i].phase_ns;
        if (tasks_[i].periodic_enabled) {
            core::SimTimeNs jitter = 0;
            if (tasks_[i].max_release_jitter_ns > 0) {
                std::uniform_int_distribution<core::SimTimeNs> jdist(0, tasks_[i].max_release_jitter_ns);
                jitter = jdist(rng_);
            }
            next_periodic_act_ns_[i] = next_periodic_nom_ns_[i] + jitter;
            result_.per_task[i].max_release_jitter_ns =
                std::max(result_.per_task[i].max_release_jitter_ns, jitter);
        }
    }

    pending_aperiodic_.clear();
    active_jobs_.clear();
    resource_owner_.clear();
    has_running_ = false;
    running_key_ = {0U, 0U};
    switch_remaining_ns_ = 0;
    switch_target_key_ = {0U, 0U};
    switch_target_id_ = 0U;
    switch_target_name_.clear();
    in_context_switch_ = false;
}

void OnlineCpuScheduler::schedule_next_periodic(std::size_t i) {
    if (!tasks_[i].periodic_enabled) {
        next_periodic_act_ns_[i] = std::numeric_limits<core::SimTimeNs>::max();
        return;
    }
    next_periodic_nom_ns_[i] += tasks_[i].period_ns;
    ++next_periodic_seq_[i];
    core::SimTimeNs jitter = 0;
    if (tasks_[i].max_release_jitter_ns > 0) {
        std::uniform_int_distribution<core::SimTimeNs> jdist(0, tasks_[i].max_release_jitter_ns);
        jitter = jdist(rng_);
    }
    next_periodic_act_ns_[i] = next_periodic_nom_ns_[i] + jitter;
    result_.per_task[i].max_release_jitter_ns =
        std::max(result_.per_task[i].max_release_jitter_ns, jitter);
}

void OnlineCpuScheduler::enqueue_aperiodic_job(std::uint32_t task_id,
                                               core::SimTimeNs release_ns,
                                               core::SimTimeNs extra_wcet_ns) {
    if (release_ns < now_ns_) {
        throw std::invalid_argument("aperiodic release_ns cannot precede current scheduler clock");
    }
    const auto it = task_index_by_id_.find(task_id);
    if (it == task_index_by_id_.end()) {
        throw std::invalid_argument("unknown task_id in enqueue_aperiodic_job");
    }
    const std::size_t ti = it->second;
    const std::uint64_t seq = aperiodic_seq_[ti]++;
    pending_aperiodic_.push_back(PendingRelease{
        release_ns, release_ns, ti, seq, std::max<core::SimTimeNs>(0LL, extra_wcet_ns)});
    std::stable_sort(pending_aperiodic_.begin(),
                     pending_aperiodic_.end(),
                     [](const PendingRelease& a, const PendingRelease& b) {
                         if (a.actual_ns != b.actual_ns) {
                             return a.actual_ns < b.actual_ns;
                         }
                         return a.task_idx < b.task_idx;
                     });
}

void OnlineCpuScheduler::set_task_extra_wcet(std::uint32_t task_id, core::SimTimeNs extra_wcet_ns) {
    const auto it = task_index_by_id_.find(task_id);
    if (it == task_index_by_id_.end()) {
        throw std::invalid_argument("unknown task_id in set_task_extra_wcet");
    }
    task_extra_wcet_ns_[it->second] = std::max<core::SimTimeNs>(0LL, extra_wcet_ns);
}

std::size_t OnlineCpuScheduler::find_job_idx(const JobKey& k) const noexcept {
    for (std::size_t i = 0; i < active_jobs_.size(); ++i) {
        if (active_jobs_[i].task_idx == k.task_idx && active_jobs_[i].job_seq == k.job_seq) {
            return i;
        }
    }
    return std::numeric_limits<std::size_t>::max();
}

bool OnlineCpuScheduler::higher_priority(const ActiveJob& a,
                                         const ActiveJob& b,
                                         const std::vector<std::size_t>& eff_rms_rank,
                                         const std::vector<core::SimTimeNs>& eff_edf_dl) const noexcept {
    if (config_.policy == SchedulingPolicy::RateMonotonic) {
        if (eff_rms_rank[a.task_idx] != eff_rms_rank[b.task_idx]) {
            return eff_rms_rank[a.task_idx] < eff_rms_rank[b.task_idx];
        }
    } else {
        const core::SimTimeNs da = std::min(a.absolute_deadline_ns, eff_edf_dl[a.task_idx]);
        const core::SimTimeNs db = std::min(b.absolute_deadline_ns, eff_edf_dl[b.task_idx]);
        if (da != db) {
            return da < db;
        }
    }
    if (a.actual_release_ns != b.actual_release_ns) {
        return a.actual_release_ns < b.actual_release_ns;
    }
    return a.task_id < b.task_id;
}

void OnlineCpuScheduler::record_slice(std::uint32_t tid,
                                      const std::string& tname,
                                      std::uint64_t jseq,
                                      core::SimTimeNs s_ns,
                                      core::SimTimeNs e_ns,
                                      SliceKind kind) {
    if (!config_.record_timeline || e_ns <= s_ns) {
        return;
    }
    if (!result_.timeline.empty()) {
        auto& back = result_.timeline.back();
        if (back.task_id == tid && back.job_seq == jseq && back.kind == kind &&
            back.end_ns == s_ns) {
            back.end_ns = e_ns;
            return;
        }
    }
    result_.timeline.push_back(ScheduleSlice{tid, tname, jseq, s_ns, e_ns, kind});
}

core::SimTimeNs OnlineCpuScheduler::next_event_time_ns() const {
    core::SimTimeNs next_ns = std::numeric_limits<core::SimTimeNs>::max();

    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        if (tasks_[i].periodic_enabled && next_periodic_act_ns_[i] < next_ns) {
            next_ns = next_periodic_act_ns_[i];
        }
    }
    if (!pending_aperiodic_.empty()) {
        next_ns = std::min(next_ns, pending_aperiodic_.front().actual_ns);
    }
    for (const auto& job : active_jobs_) {
        if (!job.deadline_event_emitted && job.absolute_deadline_ns >= now_ns_) {
            next_ns = std::min(next_ns, job.absolute_deadline_ns);
        }
    }
    if (in_context_switch_) {
        next_ns = std::min(next_ns, now_ns_ + switch_remaining_ns_);
    } else if (has_running_) {
        const std::size_t idx = find_job_idx(running_key_);
        if (idx != std::numeric_limits<std::size_t>::max()) {
            const auto& run_job = active_jobs_[idx];
            const auto& spec = tasks_[run_job.task_idx];
            next_ns = std::min(next_ns, now_ns_ + run_job.remaining_ns);
            if (spec.uses_resource) {
                if (!run_job.holding_resource && run_job.executed_ns < spec.lock_acquire_offset_ns) {
                    next_ns = std::min(
                        next_ns, now_ns_ + (spec.lock_acquire_offset_ns - run_job.executed_ns));
                } else if (run_job.holding_resource) {
                    const core::SimTimeNs unlock_at =
                        spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns;
                    if (run_job.executed_ns < unlock_at) {
                        next_ns = std::min(next_ns, now_ns_ + (unlock_at - run_job.executed_ns));
                    }
                }
            }
        }
    }

    if (next_ns == std::numeric_limits<core::SimTimeNs>::max()) {
        return -1;
    }
    return next_ns;
}

std::vector<TaskLifecycleEvent> OnlineCpuScheduler::advance_until(core::SimTimeNs target_ns) {
    if (target_ns < now_ns_) {
        throw std::invalid_argument("target_ns cannot precede current scheduler clock");
    }
    std::vector<TaskLifecycleEvent> events;
    const std::size_t n = tasks_.size();

    while (now_ns_ <= target_ns) {
        // 1. Release all periodic and aperiodic jobs due at or before now_ns_
        for (std::size_t i = 0; i < n; ++i) {
            while (tasks_[i].periodic_enabled && next_periodic_act_ns_[i] <= now_ns_) {
                const auto& spec = tasks_[i];
                const core::SimTimeNs d_rel =
                    (spec.deadline_ns > 0) ? spec.deadline_ns : spec.period_ns;
                ActiveJob job;
                job.task_idx = i;
                job.task_id = spec.task_id;
                job.job_seq = next_periodic_seq_[i];
                job.nominal_release_ns = next_periodic_nom_ns_[i];
                job.actual_release_ns = next_periodic_act_ns_[i];
                job.absolute_deadline_ns = next_periodic_nom_ns_[i] + d_rel;
                job.remaining_ns = spec.wcet_ns + task_extra_wcet_ns_[i];
                active_jobs_.push_back(job);
                ++result_.per_task[i].jobs_released;
                ++result_.total_jobs_released;
                events.push_back(TaskLifecycleEvent{
                    now_ns_, spec.task_id, spec.name, job.job_seq, TaskEventKind::TaskRelease,
                    job.absolute_deadline_ns, 0, false});
                schedule_next_periodic(i);
            }
        }
        while (!pending_aperiodic_.empty() && pending_aperiodic_.front().actual_ns <= now_ns_) {
            const PendingRelease rel = pending_aperiodic_.front();
            pending_aperiodic_.erase(pending_aperiodic_.begin());
            const auto& spec = tasks_[rel.task_idx];
            const core::SimTimeNs d_rel = (spec.deadline_ns > 0) ? spec.deadline_ns : spec.period_ns;
            ActiveJob job;
            job.task_idx = rel.task_idx;
            job.task_id = spec.task_id;
            job.job_seq = rel.job_seq;
            job.nominal_release_ns = rel.nominal_ns;
            job.actual_release_ns = rel.actual_ns;
            job.absolute_deadline_ns = rel.nominal_ns + d_rel;
            job.remaining_ns = spec.wcet_ns + task_extra_wcet_ns_[rel.task_idx] + rel.extra_wcet_ns;
            active_jobs_.push_back(job);
            ++result_.per_task[rel.task_idx].jobs_released;
            ++result_.total_jobs_released;
            events.push_back(TaskLifecycleEvent{
                now_ns_, spec.task_id, spec.name, job.job_seq, TaskEventKind::TaskRelease,
                job.absolute_deadline_ns, 0, false});
        }

        // 2. Check deadline boundaries reached at now_ns_
        for (auto& job : active_jobs_) {
            if (!job.deadline_event_emitted && job.remaining_ns > 0 &&
                now_ns_ >= job.absolute_deadline_ns) {
                job.deadline_event_emitted = true;
                if (!job.deadline_missed_recorded) {
                    job.deadline_missed_recorded = true;
                    ++result_.per_task[job.task_idx].deadline_misses;
                    ++result_.total_deadline_misses;
                }
                events.push_back(TaskLifecycleEvent{
                    now_ns_, job.task_id, tasks_[job.task_idx].name, job.job_seq,
                    TaskEventKind::DeadlineBound, job.absolute_deadline_ns,
                    now_ns_ - job.actual_release_ns, true});
            }
        }

        // 3. Release any held resource whose lock_hold_duration_ns completed
        for (auto& job : active_jobs_) {
            const auto& spec = tasks_[job.task_idx];
            if (spec.uses_resource && job.holding_resource &&
                job.executed_ns >= spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns) {
                job.holding_resource = false;
                const auto owner_it = resource_owner_.find(spec.resource_id);
                if (owner_it != resource_owner_.end() &&
                    owner_it->second == JobKey{job.task_idx, job.job_seq}) {
                    resource_owner_.erase(owner_it);
                }
            }
        }

        // 4. Priority arbitration (with optional PIP inheritance)
        std::vector<std::size_t> eff_rms_rank = base_rms_rank_;
        std::vector<core::SimTimeNs> eff_edf_dl(n, std::numeric_limits<core::SimTimeNs>::max());

        auto is_blocked = [&](const ActiveJob& job) -> bool {
            const auto& spec = tasks_[job.task_idx];
            if (!spec.uses_resource || job.holding_resource) {
                return false;
            }
            const bool wants_lock =
                (job.executed_ns >= spec.lock_acquire_offset_ns) &&
                (job.executed_ns < spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns);
            if (!wants_lock) {
                return false;
            }
            const auto it = resource_owner_.find(spec.resource_id);
            if (it == resource_owner_.end()) {
                return false;
            }
            return !(it->second == JobKey{job.task_idx, job.job_seq});
        };

        if (config_.resource_protocol == ResourceProtocol::PriorityInheritance) {
            for (const auto& job : active_jobs_) {
                if (is_blocked(job)) {
                    const auto res_id = tasks_[job.task_idx].resource_id;
                    const auto owner_key = resource_owner_.at(res_id);
                    const std::size_t owner_idx = find_job_idx(owner_key);
                    if (owner_idx != std::numeric_limits<std::size_t>::max()) {
                        const auto owner_ti = active_jobs_[owner_idx].task_idx;
                        eff_rms_rank[owner_ti] =
                            std::min(eff_rms_rank[owner_ti], base_rms_rank_[job.task_idx]);
                        eff_edf_dl[owner_ti] =
                            std::min(eff_edf_dl[owner_ti], job.absolute_deadline_ns);
                    }
                }
            }
        }

        for (auto& job : active_jobs_) {
            if (is_blocked(job)) {
                if (job.blocked_since_ns < 0) {
                    job.blocked_since_ns = now_ns_;
                    ++result_.per_task[job.task_idx].blocked_events;
                }
            } else if (job.blocked_since_ns >= 0) {
                const core::SimTimeNs blk = now_ns_ - job.blocked_since_ns;
                result_.per_task[job.task_idx].max_blocking_ns =
                    std::max(result_.per_task[job.task_idx].max_blocking_ns, blk);
                job.blocked_since_ns = -1;
            }
        }

        std::size_t best_idx = std::numeric_limits<std::size_t>::max();
        for (std::size_t i = 0; i < active_jobs_.size(); ++i) {
            if (is_blocked(active_jobs_[i])) {
                continue;
            }
            if (best_idx == std::numeric_limits<std::size_t>::max() ||
                higher_priority(active_jobs_[i], active_jobs_[best_idx], eff_rms_rank, eff_edf_dl)) {
                best_idx = i;
            }
        }

        if (best_idx != std::numeric_limits<std::size_t>::max()) {
            auto& winner = active_jobs_[best_idx];
            const auto& spec = tasks_[winner.task_idx];
            if (spec.uses_resource && !winner.holding_resource &&
                winner.executed_ns >= spec.lock_acquire_offset_ns &&
                winner.executed_ns < spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns) {
                if (resource_owner_.find(spec.resource_id) == resource_owner_.end()) {
                    resource_owner_[spec.resource_id] = JobKey{winner.task_idx, winner.job_seq};
                    winner.holding_resource = true;
                }
            }
        }

        if (best_idx == std::numeric_limits<std::size_t>::max()) {
            has_running_ = false;
            in_context_switch_ = false;
        } else {
            const auto& chosen = active_jobs_[best_idx];
            const JobKey chosen_key{chosen.task_idx, chosen.job_seq};

            if (!has_running_ || !(chosen_key == running_key_)) {
                if (has_running_) {
                    const std::size_t prev_idx = find_job_idx(running_key_);
                    if (prev_idx != std::numeric_limits<std::size_t>::max() &&
                        active_jobs_[prev_idx].remaining_ns > 0) {
                        ++result_.per_task[active_jobs_[prev_idx].task_idx].preemptions;
                    }
                }
                if (config_.context_switch_overhead_ns > 0) {
                    if (!in_context_switch_ || !(chosen_key == switch_target_key_)) {
                        in_context_switch_ = true;
                        switch_remaining_ns_ = config_.context_switch_overhead_ns;
                        switch_target_key_ = chosen_key;
                        switch_target_id_ = chosen.task_id;
                        switch_target_name_ = tasks_[chosen.task_idx].name;
                        ++result_.context_switches;
                    }
                } else {
                    if (has_running_) {
                        ++result_.context_switches;
                    }
                    has_running_ = true;
                    running_key_ = chosen_key;
                }
            }

            if (!in_context_switch_) {
                auto& run_job = active_jobs_[best_idx];
                if (!run_job.started) {
                    run_job.started = true;
                    run_job.first_start_ns = now_ns_;
                    const core::SimTimeNs start_delay = now_ns_ - run_job.actual_release_ns;
                    min_start_delay_[run_job.task_idx] =
                        std::min(min_start_delay_[run_job.task_idx], start_delay);
                    max_start_delay_[run_job.task_idx] =
                        std::max(max_start_delay_[run_job.task_idx], start_delay);
                    events.push_back(TaskLifecycleEvent{
                        now_ns_, run_job.task_id, tasks_[run_job.task_idx].name, run_job.job_seq,
                        TaskEventKind::TaskStart, run_job.absolute_deadline_ns,
                        start_delay, false});
                }
            }
        }

        const core::SimTimeNs sched_next = next_event_time_ns();
        core::SimTimeNs next_event_ns = target_ns;
        if (sched_next >= 0) {
            next_event_ns = std::min(next_event_ns, sched_next);
        }
        const core::SimTimeNs dt_ns = std::max<core::SimTimeNs>(0LL, next_event_ns - now_ns_);
        if (dt_ns == 0) {
            break;
        }

        if (in_context_switch_) {
            record_slice(switch_target_id_,
                         switch_target_name_,
                         switch_target_key_.job_seq,
                         now_ns_,
                         next_event_ns,
                         SliceKind::ContextSwitch);
            switch_remaining_ns_ -= dt_ns;
            result_.busy_exec_ns += dt_ns;
            if (switch_remaining_ns_ <= 0) {
                in_context_switch_ = false;
                has_running_ = true;
                running_key_ = switch_target_key_;
            }
        } else if (has_running_ && best_idx != std::numeric_limits<std::size_t>::max()) {
            auto& run_job = active_jobs_[best_idx];
            record_slice(run_job.task_id,
                         tasks_[run_job.task_idx].name,
                         run_job.job_seq,
                         now_ns_,
                         next_event_ns,
                         SliceKind::Execution);
            run_job.executed_ns += dt_ns;
            run_job.remaining_ns -= dt_ns;
            result_.busy_exec_ns += dt_ns;

            if (run_job.remaining_ns <= 0) {
                const core::SimTimeNs resp_ns = next_event_ns - run_job.actual_release_ns;
                const std::size_t ti = run_job.task_idx;
                auto& tm = result_.per_task[ti];
                ++tm.jobs_completed;
                ++result_.total_jobs_completed;
                tm.min_response_ns = std::min(tm.min_response_ns, resp_ns);
                tm.max_response_ns = std::max(tm.max_response_ns, resp_ns);
                resp_sum_[ti] += static_cast<double>(resp_ns);
                if (!run_job.deadline_missed_recorded && next_event_ns > run_job.absolute_deadline_ns) {
                    run_job.deadline_missed_recorded = true;
                    ++tm.deadline_misses;
                    ++result_.total_deadline_misses;
                }
                events.push_back(TaskLifecycleEvent{
                    next_event_ns, run_job.task_id, tasks_[ti].name, run_job.job_seq,
                    TaskEventKind::TaskCompletion, run_job.absolute_deadline_ns,
                    resp_ns, run_job.deadline_missed_recorded});
                if (run_job.holding_resource) {
                    resource_owner_.erase(tasks_[ti].resource_id);
                }
                active_jobs_.erase(active_jobs_.begin() + static_cast<std::ptrdiff_t>(best_idx));
                has_running_ = false;
            }
        }

        now_ns_ = next_event_ns;
    }

    return events;
}

SchedulerResult OnlineCpuScheduler::finalize(core::SimTimeNs end_ns) const {
    SchedulerResult out = result_;
    out.horizon_ns = end_ns;
    for (const auto& job : active_jobs_) {
        if (!job.deadline_missed_recorded && job.remaining_ns > 0 &&
            end_ns >= job.absolute_deadline_ns) {
            ++out.per_task[job.task_idx].deadline_misses;
            ++out.total_deadline_misses;
        }
        if (job.blocked_since_ns >= 0) {
            out.per_task[job.task_idx].max_blocking_ns = std::max(
                out.per_task[job.task_idx].max_blocking_ns, end_ns - job.blocked_since_ns);
        }
    }

    if (end_ns > 0) {
        out.cpu_utilization = static_cast<double>(out.busy_exec_ns) / static_cast<double>(end_ns);
    }
    if (out.total_jobs_released > 0U) {
        out.overall_miss_ratio = static_cast<double>(out.total_deadline_misses) /
                                 static_cast<double>(out.total_jobs_released);
    }

    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        auto& tm = out.per_task[i];
        tm.utilization = static_cast<double>(tasks_[i].wcet_ns) /
                         static_cast<double>(tasks_[i].period_ns);
        if (tm.jobs_released > 0U) {
            tm.deadline_miss_ratio =
                static_cast<double>(tm.deadline_misses) / static_cast<double>(tm.jobs_released);
        }
        if (tm.jobs_completed > 0U) {
            tm.mean_response_ns = resp_sum_[i] / static_cast<double>(tm.jobs_completed);
            tm.response_variation_ns = tm.max_response_ns - tm.min_response_ns;
        } else {
            tm.min_response_ns = 0;
        }
        if (max_start_delay_[i] >= min_start_delay_[i]) {
            tm.max_start_jitter_ns = max_start_delay_[i] - min_start_delay_[i];
        }
    }

    return out;
}

VirtualCpuScheduler::VirtualCpuScheduler(std::vector<TaskSpec> tasks, SchedulerConfig cfg)
    : tasks_(std::move(tasks)), config_(cfg) {
    validate_tasks(tasks_);
    if (config_.horizon_ns <= 0) {
        throw std::invalid_argument("SchedulerConfig.horizon_ns must be positive");
    }
    if (config_.context_switch_overhead_ns < 0) {
        throw std::invalid_argument("context_switch_overhead_ns must be non-negative");
    }
}

void VirtualCpuScheduler::validate_tasks(const std::vector<TaskSpec>& tasks) {
    if (tasks.empty()) {
        throw std::invalid_argument("task set cannot be empty");
    }
    std::unordered_set<std::uint32_t> seen_ids;
    for (const auto& t : tasks) {
        if (t.task_id == 0U || !seen_ids.insert(t.task_id).second) {
            throw std::invalid_argument("task_id must be positive and unique");
        }
        if (t.period_ns <= 0 || t.wcet_ns <= 0) {
            throw std::invalid_argument("period_ns and wcet_ns must be strictly positive");
        }
        if (t.phase_ns < 0 || t.max_release_jitter_ns < 0) {
            throw std::invalid_argument("phase_ns and max_release_jitter_ns must be non-negative");
        }
        if (t.uses_resource) {
            if (t.lock_acquire_offset_ns < 0 || t.lock_hold_duration_ns <= 0 ||
                t.lock_acquire_offset_ns + t.lock_hold_duration_ns > t.wcet_ns) {
                throw std::invalid_argument("invalid critical section bounds relative to wcet_ns");
            }
        }
    }
}

SchedulerResult VirtualCpuScheduler::simulate() {
    OnlineCpuScheduler kernel(tasks_, config_);
    (void)kernel.advance_until(config_.horizon_ns);
    return kernel.finalize(config_.horizon_ns);
}

} // namespace chronos::realtime
