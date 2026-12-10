#include "chronos/realtime/virtual_cpu_scheduler.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace chronos::realtime {

namespace {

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
    bool holding_resource = false;
    bool started = false;
};

} // namespace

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
    const std::size_t n = tasks_.size();
    std::mt19937_64 rng(config_.seed);

    SchedulerResult result;
    result.policy = config_.policy;
    result.resource_protocol = config_.resource_protocol;
    result.horizon_ns = config_.horizon_ns;
    result.context_switch_overhead_ns = config_.context_switch_overhead_ns;
    result.per_task.resize(n);

    // Assign base static RMS priority rank (0 = highest priority, smaller period first)
    std::vector<std::size_t> rms_rank_order(n);
    for (std::size_t i = 0; i < n; ++i) {
        rms_rank_order[i] = i;
        result.per_task[i].task_id = tasks_[i].task_id;
        result.per_task[i].name = tasks_[i].name;
        result.per_task[i].min_response_ns = std::numeric_limits<core::SimTimeNs>::max();
    }
    std::sort(rms_rank_order.begin(), rms_rank_order.end(), [&](std::size_t a, std::size_t b) {
        if (tasks_[a].period_ns != tasks_[b].period_ns) {
            return tasks_[a].period_ns < tasks_[b].period_ns;
        }
        return tasks_[a].task_id < tasks_[b].task_id;
    });
    std::vector<std::size_t> base_rms_rank(n, 0U);
    for (std::size_t rank = 0; rank < n; ++rank) {
        base_rms_rank[rms_rank_order[rank]] = rank;
    }

    // Track cumulative response time & baseline first start per task
    std::vector<double> resp_sum(n, 0.0);
    std::vector<core::SimTimeNs> min_start_delay(n, std::numeric_limits<core::SimTimeNs>::max());
    std::vector<core::SimTimeNs> max_start_delay(n, 0);

    // Pre-generate all release timestamps up to horizon_ns
    struct PlannedRelease {
        core::SimTimeNs actual_ns;
        core::SimTimeNs nominal_ns;
        std::size_t task_idx;
        std::uint64_t job_seq;
    };
    std::vector<PlannedRelease> releases;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& t = tasks_[i];
        std::uint64_t seq = 1U;
        for (core::SimTimeNs nom = t.phase_ns; nom < config_.horizon_ns; nom += t.period_ns, ++seq) {
            core::SimTimeNs jitter = 0;
            if (t.max_release_jitter_ns > 0) {
                std::uniform_int_distribution<core::SimTimeNs> jdist(0, t.max_release_jitter_ns);
                jitter = jdist(rng);
            }
            const core::SimTimeNs act = nom + jitter;
            if (act < config_.horizon_ns) {
                releases.push_back(PlannedRelease{act, nom, i, seq});
                result.per_task[i].max_release_jitter_ns =
                    std::max(result.per_task[i].max_release_jitter_ns, jitter);
            }
        }
    }
    std::sort(releases.begin(), releases.end(), [](const PlannedRelease& a, const PlannedRelease& b) {
        if (a.actual_ns != b.actual_ns) {
            return a.actual_ns < b.actual_ns;
        }
        return a.task_idx < b.task_idx;
    });

    std::size_t release_cursor = 0U;
    std::vector<ActiveJob> active_jobs;
    // Map resource_id -> index into active_jobs? Use stable (task_idx, job_seq) key!
    struct JobKey {
        std::size_t task_idx;
        std::uint64_t job_seq;
        bool operator==(const JobKey& o) const noexcept {
            return task_idx == o.task_idx && job_seq == o.job_seq;
        }
    };
    std::unordered_map<std::uint32_t, JobKey> resource_owner;

    auto find_job_idx = [&](const JobKey& k) -> std::size_t {
        for (std::size_t i = 0; i < active_jobs.size(); ++i) {
            if (active_jobs[i].task_idx == k.task_idx && active_jobs[i].job_seq == k.job_seq) {
                return i;
            }
        }
        return std::numeric_limits<std::size_t>::max();
    };

    // Priority comparison: returns true if job a has STRICTLY HIGHER priority than job b
    auto higher_priority = [&](const ActiveJob& a,
                               const ActiveJob& b,
                               const std::vector<std::size_t>& eff_rms_rank,
                               const std::vector<core::SimTimeNs>& inherited_edf_dl) {
        if (config_.policy == SchedulingPolicy::RateMonotonic) {
            if (eff_rms_rank[a.task_idx] != eff_rms_rank[b.task_idx]) {
                return eff_rms_rank[a.task_idx] < eff_rms_rank[b.task_idx];
            }
        } else {
            const core::SimTimeNs da =
                std::min(a.absolute_deadline_ns, inherited_edf_dl[a.task_idx]);
            const core::SimTimeNs db =
                std::min(b.absolute_deadline_ns, inherited_edf_dl[b.task_idx]);
            if (da != db) {
                return da < db;
            }
        }
        if (a.actual_release_ns != b.actual_release_ns) {
            return a.actual_release_ns < b.actual_release_ns;
        }
        return a.task_id < b.task_id;
    };

    core::SimTimeNs now_ns = 0;
    bool has_running = false;
    JobKey running_key{0U, 0U};
    core::SimTimeNs switch_remaining_ns = 0;
    JobKey switch_target_key{0U, 0U};
    std::uint32_t switch_target_id = 0U;
    std::string switch_target_name;
    bool in_context_switch = false;

    auto record_slice = [&](std::uint32_t tid,
                            const std::string& tname,
                            std::uint64_t jseq,
                            core::SimTimeNs s_ns,
                            core::SimTimeNs e_ns,
                            SliceKind kind) {
        if (!config_.record_timeline || e_ns <= s_ns) {
            return;
        }
        if (!result.timeline.empty()) {
            auto& back = result.timeline.back();
            if (back.task_id == tid && back.job_seq == jseq && back.kind == kind &&
                back.end_ns == s_ns) {
                back.end_ns = e_ns;
                return;
            }
        }
        result.timeline.push_back(ScheduleSlice{tid, tname, jseq, s_ns, e_ns, kind});
    };

    while (now_ns < config_.horizon_ns) {
        // 1. Release all jobs due at now_ns
        while (release_cursor < releases.size() && releases[release_cursor].actual_ns <= now_ns) {
            const auto& rel = releases[release_cursor++];
            const auto& spec = tasks_[rel.task_idx];
            const core::SimTimeNs d_rel = (spec.deadline_ns > 0) ? spec.deadline_ns : spec.period_ns;
            ActiveJob job;
            job.task_idx = rel.task_idx;
            job.task_id = spec.task_id;
            job.job_seq = rel.job_seq;
            job.nominal_release_ns = rel.nominal_ns;
            job.actual_release_ns = rel.actual_ns;
            job.absolute_deadline_ns = rel.nominal_ns + d_rel;
            job.remaining_ns = spec.wcet_ns;
            active_jobs.push_back(job);
            ++result.per_task[rel.task_idx].jobs_released;
            ++result.total_jobs_released;
        }

        // 2. Check deadline misses at now_ns
        for (auto& job : active_jobs) {
            if (!job.deadline_missed_recorded && job.remaining_ns > 0 &&
                now_ns >= job.absolute_deadline_ns) {
                job.deadline_missed_recorded = true;
                ++result.per_task[job.task_idx].deadline_misses;
                ++result.total_deadline_misses;
            }
        }

        // 3. Evaluate resource lock/unlock boundaries for jobs at exact offset
        // First release any held resource whose lock_hold_duration_ns just completed
        for (auto& job : active_jobs) {
            const auto& spec = tasks_[job.task_idx];
            if (spec.uses_resource && job.holding_resource &&
                job.executed_ns >= spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns) {
                job.holding_resource = false;
                const auto owner_it = resource_owner.find(spec.resource_id);
                if (owner_it != resource_owner.end() &&
                    owner_it->second == JobKey{job.task_idx, job.job_seq}) {
                    resource_owner.erase(owner_it);
                }
            }
        }

        // 4. Select highest-priority ready job (with optional PIP inheritance)
        // Compute effective priorities under PIP
        std::vector<std::size_t> eff_rms_rank = base_rms_rank;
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
            const auto it = resource_owner.find(spec.resource_id);
            if (it == resource_owner.end()) {
                return false;
            }
            return !(it->second == JobKey{job.task_idx, job.job_seq});
        };

        if (config_.resource_protocol == ResourceProtocol::PriorityInheritance) {
            // Propagate priority from blocked jobs to current resource owners
            for (const auto& job : active_jobs) {
                if (is_blocked(job)) {
                    const auto res_id = tasks_[job.task_idx].resource_id;
                    const auto owner_key = resource_owner.at(res_id);
                    const std::size_t owner_idx = find_job_idx(owner_key);
                    if (owner_idx != std::numeric_limits<std::size_t>::max()) {
                        const auto owner_ti = active_jobs[owner_idx].task_idx;
                        eff_rms_rank[owner_ti] =
                            std::min(eff_rms_rank[owner_ti], base_rms_rank[job.task_idx]);
                        eff_edf_dl[owner_ti] =
                            std::min(eff_edf_dl[owner_ti], job.absolute_deadline_ns);
                    }
                }
            }
        }

        // Update blocked timestamps for diagnostic metrics
        for (auto& job : active_jobs) {
            if (is_blocked(job)) {
                if (job.blocked_since_ns < 0) {
                    job.blocked_since_ns = now_ns;
                    ++result.per_task[job.task_idx].blocked_events;
                }
            } else if (job.blocked_since_ns >= 0) {
                const core::SimTimeNs blk = now_ns - job.blocked_since_ns;
                result.per_task[job.task_idx].max_blocking_ns =
                    std::max(result.per_task[job.task_idx].max_blocking_ns, blk);
                job.blocked_since_ns = -1;
            }
        }

        // Pick best non-blocked runnable job
        std::size_t best_idx = std::numeric_limits<std::size_t>::max();
        for (std::size_t i = 0; i < active_jobs.size(); ++i) {
            if (is_blocked(active_jobs[i])) {
                continue;
            }
            if (best_idx == std::numeric_limits<std::size_t>::max() ||
                higher_priority(active_jobs[i], active_jobs[best_idx], eff_rms_rank, eff_edf_dl)) {
                best_idx = i;
            }
        }

        // If winner needs an unowned resource right now, acquire it immediately
        while (best_idx != std::numeric_limits<std::size_t>::max()) {
            auto& winner = active_jobs[best_idx];
            const auto& spec = tasks_[winner.task_idx];
            if (spec.uses_resource && !winner.holding_resource &&
                winner.executed_ns >= spec.lock_acquire_offset_ns &&
                winner.executed_ns < spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns) {
                if (resource_owner.find(spec.resource_id) == resource_owner.end()) {
                    resource_owner[spec.resource_id] = JobKey{winner.task_idx, winner.job_seq};
                    winner.holding_resource = true;
                }
            }
            break;
        }

        // Handle preemption & context-switch overhead accounting
        if (best_idx == std::numeric_limits<std::size_t>::max()) {
            has_running = false;
            in_context_switch = false;
        } else {
            const auto& chosen = active_jobs[best_idx];
            const JobKey chosen_key{chosen.task_idx, chosen.job_seq};

            if (!has_running || !(chosen_key == running_key)) {
                if (has_running) {
                    const std::size_t prev_idx = find_job_idx(running_key);
                    if (prev_idx != std::numeric_limits<std::size_t>::max() &&
                        active_jobs[prev_idx].remaining_ns > 0) {
                        ++result.per_task[active_jobs[prev_idx].task_idx].preemptions;
                    }
                }
                if (config_.context_switch_overhead_ns > 0) {
                    if (!in_context_switch || !(chosen_key == switch_target_key)) {
                        in_context_switch = true;
                        switch_remaining_ns = config_.context_switch_overhead_ns;
                        switch_target_key = chosen_key;
                        switch_target_id = chosen.task_id;
                        switch_target_name = tasks_[chosen.task_idx].name;
                        ++result.context_switches;
                    }
                } else {
                    if (has_running) {
                        ++result.context_switches;
                    }
                    has_running = true;
                    running_key = chosen_key;
                }
            }

            if (!in_context_switch) {
                auto& run_job = active_jobs[best_idx];
                if (!run_job.started) {
                    run_job.started = true;
                    run_job.first_start_ns = now_ns;
                    const core::SimTimeNs start_delay = now_ns - run_job.actual_release_ns;
                    min_start_delay[run_job.task_idx] =
                        std::min(min_start_delay[run_job.task_idx], start_delay);
                    max_start_delay[run_job.task_idx] =
                        std::max(max_start_delay[run_job.task_idx], start_delay);
                }
            }
        }

        // 5. Determine time step to next interesting event
        core::SimTimeNs next_event_ns = config_.horizon_ns;
        if (release_cursor < releases.size()) {
            next_event_ns = std::min(next_event_ns, releases[release_cursor].actual_ns);
        }
        for (const auto& job : active_jobs) {
            if (!job.deadline_missed_recorded && job.absolute_deadline_ns > now_ns) {
                next_event_ns = std::min(next_event_ns, job.absolute_deadline_ns);
            }
        }

        if (in_context_switch) {
            next_event_ns = std::min(next_event_ns, now_ns + switch_remaining_ns);
        } else if (has_running && best_idx != std::numeric_limits<std::size_t>::max()) {
            const auto& run_job = active_jobs[best_idx];
            const auto& spec = tasks_[run_job.task_idx];
            next_event_ns = std::min(next_event_ns, now_ns + run_job.remaining_ns);
            if (spec.uses_resource) {
                if (!run_job.holding_resource && run_job.executed_ns < spec.lock_acquire_offset_ns) {
                    next_event_ns = std::min(
                        next_event_ns, now_ns + (spec.lock_acquire_offset_ns - run_job.executed_ns));
                } else if (run_job.holding_resource) {
                    const core::SimTimeNs unlock_at =
                        spec.lock_acquire_offset_ns + spec.lock_hold_duration_ns;
                    if (run_job.executed_ns < unlock_at) {
                        next_event_ns =
                            std::min(next_event_ns, now_ns + (unlock_at - run_job.executed_ns));
                    }
                }
            }
        }

        const core::SimTimeNs dt_ns = std::max<core::SimTimeNs>(0LL, next_event_ns - now_ns);
        if (dt_ns == 0) {
            // Safety break if horizon reached
            break;
        }

        // 6. Advance CPU over [now_ns, next_event_ns)
        if (in_context_switch) {
            record_slice(switch_target_id,
                         switch_target_name,
                         switch_target_key.job_seq,
                         now_ns,
                         next_event_ns,
                         SliceKind::ContextSwitch);
            switch_remaining_ns -= dt_ns;
            result.busy_exec_ns += dt_ns;
            if (switch_remaining_ns <= 0) {
                in_context_switch = false;
                has_running = true;
                running_key = switch_target_key;
            }
        } else if (has_running && best_idx != std::numeric_limits<std::size_t>::max()) {
            auto& run_job = active_jobs[best_idx];
            record_slice(run_job.task_id,
                         tasks_[run_job.task_idx].name,
                         run_job.job_seq,
                         now_ns,
                         next_event_ns,
                         SliceKind::Execution);
            run_job.executed_ns += dt_ns;
            run_job.remaining_ns -= dt_ns;
            result.busy_exec_ns += dt_ns;

            if (run_job.remaining_ns <= 0) {
                const core::SimTimeNs resp_ns = next_event_ns - run_job.actual_release_ns;
                const std::size_t ti = run_job.task_idx;
                auto& tm = result.per_task[ti];
                ++tm.jobs_completed;
                ++result.total_jobs_completed;
                tm.min_response_ns = std::min(tm.min_response_ns, resp_ns);
                tm.max_response_ns = std::max(tm.max_response_ns, resp_ns);
                resp_sum[ti] += static_cast<double>(resp_ns);
                if (!run_job.deadline_missed_recorded && next_event_ns > run_job.absolute_deadline_ns) {
                    run_job.deadline_missed_recorded = true;
                    ++tm.deadline_misses;
                    ++result.total_deadline_misses;
                }
                if (run_job.holding_resource) {
                    const auto res_id = tasks_[ti].resource_id;
                    resource_owner.erase(res_id);
                }
                active_jobs.erase(active_jobs.begin() + static_cast<std::ptrdiff_t>(best_idx));
                has_running = false;
            }
        }

        now_ns = next_event_ns;
    }

    // Finalize trailing deadline checks at exact horizon_ns
    for (auto& job : active_jobs) {
        if (!job.deadline_missed_recorded && job.remaining_ns > 0 &&
            now_ns >= job.absolute_deadline_ns) {
            ++result.per_task[job.task_idx].deadline_misses;
            ++result.total_deadline_misses;
        }
        if (job.blocked_since_ns >= 0) {
            result.per_task[job.task_idx].max_blocking_ns =
                std::max(result.per_task[job.task_idx].max_blocking_ns, now_ns - job.blocked_since_ns);
        }
    }

    // Populate summary metrics
    result.cpu_utilization =
        static_cast<double>(result.busy_exec_ns) / static_cast<double>(config_.horizon_ns);
    if (result.total_jobs_released > 0U) {
        result.overall_miss_ratio = static_cast<double>(result.total_deadline_misses) /
                                    static_cast<double>(result.total_jobs_released);
    }

    for (std::size_t i = 0; i < n; ++i) {
        auto& tm = result.per_task[i];
        tm.utilization = static_cast<double>(tasks_[i].wcet_ns) /
                         static_cast<double>(tasks_[i].period_ns);
        if (tm.jobs_released > 0U) {
            tm.deadline_miss_ratio =
                static_cast<double>(tm.deadline_misses) / static_cast<double>(tm.jobs_released);
        }
        if (tm.jobs_completed > 0U) {
            tm.mean_response_ns = resp_sum[i] / static_cast<double>(tm.jobs_completed);
            tm.response_variation_ns = tm.max_response_ns - tm.min_response_ns;
        } else {
            tm.min_response_ns = 0;
        }
        if (max_start_delay[i] >= min_start_delay[i]) {
            tm.max_start_jitter_ns = max_start_delay[i] - min_start_delay[i];
        }
    }

    return result;
}

} // namespace chronos::realtime
