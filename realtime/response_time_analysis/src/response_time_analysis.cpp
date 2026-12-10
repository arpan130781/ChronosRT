#include "chronos/realtime/response_time_analysis.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chronos::realtime {

namespace {

void validate_tasks_for_analysis(const std::vector<TaskSpec>& tasks) {
    if (tasks.empty()) {
        throw std::invalid_argument("task set must not be empty");
    }
    for (const auto& t : tasks) {
        if (t.period_ns <= 0 || t.wcet_ns < 0) {
            throw std::invalid_argument("task period_ns must be > 0 and wcet_ns >= 0");
        }
        const core::SimTimeNs d = (t.deadline_ns > 0) ? t.deadline_ns : t.period_ns;
        if (d <= 0 || d > t.period_ns) {
            throw std::invalid_argument("RTA requires 0 < deadline_ns <= period_ns");
        }
    }
}

} // namespace

double ResponseTimeAnalyzer::liu_layland_bound(std::size_t n_tasks) {
    if (n_tasks == 0U) {
        throw std::invalid_argument("n_tasks must be at least 1");
    }
    const double n = static_cast<double>(n_tasks);
    return n * (std::pow(2.0, 1.0 / n) - 1.0);
}

double ResponseTimeAnalyzer::total_utilization(const std::vector<TaskSpec>& tasks) {
    validate_tasks_for_analysis(tasks);
    double u = 0.0;
    for (const auto& t : tasks) {
        u += static_cast<double>(t.wcet_ns) / static_cast<double>(t.period_ns);
    }
    return u;
}

TasksetTheoryReport ResponseTimeAnalyzer::analyze_rms(
    const std::vector<TaskSpec>& tasks,
    const std::vector<core::SimTimeNs>& blocking_ns) {
    validate_tasks_for_analysis(tasks);
    if (!blocking_ns.empty() && blocking_ns.size() != tasks.size()) {
        throw std::invalid_argument("blocking_ns size must match tasks size when provided");
    }

    // Build index order sorted by Rate-Monotonic priority: shorter period first, then task_id.
    struct IndexedTask {
        std::size_t orig_idx;
        TaskSpec spec;
        core::SimTimeNs blk_ns;
    };
    std::vector<IndexedTask> ordered;
    ordered.reserve(tasks.size());
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        ordered.push_back(IndexedTask{i, tasks[i], blocking_ns.empty() ? 0 : blocking_ns[i]});
    }
    std::sort(ordered.begin(), ordered.end(), [](const IndexedTask& a, const IndexedTask& b) {
        if (a.spec.period_ns != b.spec.period_ns) {
            return a.spec.period_ns < b.spec.period_ns;
        }
        return a.spec.task_id < b.spec.task_id;
    });

    TasksetTheoryReport report;
    report.total_utilization = total_utilization(tasks);
    report.rms_liu_layland_bound = liu_layland_bound(tasks.size());
    report.passes_rms_sufficient_bound =
        blocking_ns.empty() && (report.total_utilization <= report.rms_liu_layland_bound + 1e-12);

    bool all_deadline_eq_period = true;
    bool all_rms_ok = true;

    for (std::size_t i = 0; i < ordered.size(); ++i) {
        const auto& ti = ordered[i].spec;
        const core::SimTimeNs d_i = (ti.deadline_ns > 0) ? ti.deadline_ns : ti.period_ns;
        if (d_i != ti.period_ns) {
            all_deadline_eq_period = false;
        }
        const core::SimTimeNs b_i = ordered[i].blk_ns;
        core::SimTimeNs r = ti.wcet_ns + b_i;
        std::size_t iters = 0U;
        bool ok = (r <= d_i);

        while (ok) {
            ++iters;
            core::SimTimeNs interference = 0;
            for (std::size_t j = 0; j < i; ++j) {
                const auto& tj = ordered[j].spec;
                // Integer ceiling division: ceil(r / T_j) = (r + T_j - 1) / T_j
                const core::SimTimeNs releases = (r + tj.period_ns - 1) / tj.period_ns;
                interference += releases * tj.wcet_ns;
            }
            const core::SimTimeNs r_next = ti.wcet_ns + b_i + interference;
            if (r_next > d_i) {
                r = r_next;
                ok = false;
                break;
            }
            if (r_next == r) {
                break;
            }
            r = r_next;
            if (iters > 10'000U) {
                ok = false;
                break;
            }
        }

        if (!ok) {
            all_rms_ok = false;
        }
        report.rta_per_task.push_back(TaskRtaResult{
            ti.task_id,
            ti.name,
            ti.period_ns,
            d_i,
            ti.wcet_ns,
            b_i,
            r,
            ok,
            iters,
        });
    }

    report.passes_rms_exact_rta = all_rms_ok;
    report.passes_edf_utilization_test =
        all_deadline_eq_period && blocking_ns.empty() && (report.total_utilization <= 1.0 + 1e-12);
    return report;
}

} // namespace chronos::realtime
