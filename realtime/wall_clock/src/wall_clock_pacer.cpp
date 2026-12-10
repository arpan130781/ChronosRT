#include "chronos/realtime/wall_clock_pacer.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace chronos::realtime {

namespace {

double percentile_sorted(const std::vector<double>& sorted_vals, double p) noexcept {
    if (sorted_vals.empty()) {
        return 0.0;
    }
    const double idx_f = std::clamp(p, 0.0, 1.0) * static_cast<double>(sorted_vals.size() - 1U);
    const auto lo = static_cast<std::size_t>(std::floor(idx_f));
    const auto hi = static_cast<std::size_t>(std::ceil(idx_f));
    if (lo == hi) {
        return sorted_vals[lo];
    }
    const double frac = idx_f - static_cast<double>(lo);
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac;
}

double elapsed_seconds(WallClockPacer::Clock::time_point from,
                       WallClockPacer::Clock::time_point to) noexcept {
    return std::chrono::duration<double>(to - from).count();
}

} // namespace

WallClockPacer::WallClockPacer(Config config)
    : cfg_(config), speed_factor_(config.speed_factor) {
    if (!std::isfinite(cfg_.speed_factor) || cfg_.speed_factor <= 0.0) {
        throw std::invalid_argument("speed_factor must be finite and positive");
    }
    if (!std::isfinite(cfg_.overrun_threshold_us) || cfg_.overrun_threshold_us < 0.0) {
        throw std::invalid_argument("overrun_threshold_us must be finite and non-negative");
    }
}

double WallClockPacer::current_process_cpu_time_s() noexcept {
    struct rusage ru {};
    if (getrusage(RUSAGE_SELF, &ru) != 0) {
        return 0.0;
    }
    const double user_s =
        static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) * 1e-6;
    const double sys_s =
        static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) * 1e-6;
    return user_s + sys_s;
}

void WallClockPacer::reset(double initial_sim_time_s) {
    if (!std::isfinite(initial_sim_time_s) || initial_sim_time_s < 0.0) {
        throw std::invalid_argument("initial_sim_time_s must be finite and non-negative");
    }
    std::lock_guard<std::mutex> lk(mtx_);
    started_ = true;
    paused_ = false;
    stop_requested_ = false;
    base_sim_time_s_ = initial_sim_time_s;
    prev_sim_time_s_ = initial_sim_time_s;
    accumulated_target_wall_s_ = 0.0;
    total_paused_wall_s_ = 0.0;
    anchor_wall_ = Clock::now();
    start_cpu_time_s_ = current_process_cpu_time_s();
    step_counter_ = 0U;
    samples_.clear();
}

void WallClockPacer::set_speed_factor(double speed_factor) {
    if (!std::isfinite(speed_factor) || speed_factor <= 0.0) {
        throw std::invalid_argument("speed_factor must be finite and positive");
    }
    {
        std::lock_guard<std::mutex> lk(mtx_);
        speed_factor_ = speed_factor;
    }
    cv_.notify_all();
}

double WallClockPacer::speed_factor() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return speed_factor_;
}

void WallClockPacer::set_paused(bool paused) {
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (paused == paused_) {
            return;
        }
        paused_ = paused;
        if (paused_) {
            pause_started_wall_ = Clock::now();
        } else {
            total_paused_wall_s_ += std::max(0.0, elapsed_seconds(pause_started_wall_, Clock::now()));
        }
    }
    cv_.notify_all();
}

bool WallClockPacer::paused() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return paused_;
}

void WallClockPacer::request_stop() {
    {
        std::lock_guard<std::mutex> lk(mtx_);
        stop_requested_ = true;
        paused_ = false;
    }
    cv_.notify_all();
}

bool WallClockPacer::stop_requested() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return stop_requested_;
}

bool WallClockPacer::wait_until_sim_time(double target_sim_time_s) {
    std::unique_lock<std::mutex> lk(mtx_);
    if (!started_) {
        started_ = true;
        base_sim_time_s_ = target_sim_time_s;
        prev_sim_time_s_ = target_sim_time_s;
        accumulated_target_wall_s_ = 0.0;
        total_paused_wall_s_ = 0.0;
        anchor_wall_ = Clock::now();
        start_cpu_time_s_ = current_process_cpu_time_s();
    }

    while (paused_ && !stop_requested_) {
        cv_.wait(lk, [&]() { return !paused_ || stop_requested_; });
    }
    if (stop_requested_) {
        return false;
    }

    const double dt_sim = std::max(0.0, target_sim_time_s - prev_sim_time_s_);
    const double step_base_target_wall_s = accumulated_target_wall_s_;
    prev_sim_time_s_ = std::max(prev_sim_time_s_, target_sim_time_s);

    // Recompute target wake time dynamically on notify in case speed_factor_ changed mid-wait
    for (;;) {
        if (stop_requested_) {
            return false;
        }
        while (paused_ && !stop_requested_) {
            cv_.wait(lk, [&]() { return !paused_ || stop_requested_; });
        }
        if (stop_requested_) {
            return false;
        }

        const double observed_speed = speed_factor_;
        const double current_target_wall_s = step_base_target_wall_s + dt_sim / observed_speed;
        const auto active_elapsed_target = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(current_target_wall_s + total_paused_wall_s_));
        const Clock::time_point target_wall = anchor_wall_ + active_elapsed_target;
        const Clock::time_point now = Clock::now();
        if (now >= target_wall) {
            accumulated_target_wall_s_ = current_target_wall_s;
            const double actual_active_s =
                elapsed_seconds(anchor_wall_, now) - total_paused_wall_s_;
            const double wake_error_us =
                (actual_active_s - accumulated_target_wall_s_) * 1.0e6;
            if (cfg_.record_step_samples) {
                const bool is_overrun = wake_error_us > cfg_.overrun_threshold_us;
                const double sync_err_ms =
                    (accumulated_target_wall_s_ - actual_active_s) * 1.0e3;
                samples_.push_back(WallClockStepSample{
                    step_counter_,
                    target_sim_time_s,
                    accumulated_target_wall_s_,
                    actual_active_s,
                    wake_error_us,
                    sync_err_ms,
                    is_overrun,
                });
            }
            ++step_counter_;
            return true;
        }

        const bool was_paused = paused_;
        cv_.wait_until(lk, target_wall, [&]() {
            return stop_requested_ || (paused_ != was_paused) ||
                   (speed_factor_ != observed_speed);
        });
    }
}

void WallClockPacer::mark_step_completed(double completed_sim_time_s) {
    std::lock_guard<std::mutex> lk(mtx_);
    prev_sim_time_s_ = std::max(prev_sim_time_s_, completed_sim_time_s);
}

WallClockRunMetrics WallClockPacer::finalize(double final_sim_time_s) const {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!started_) {
        return WallClockRunMetrics{};
    }
    const Clock::time_point end_wall = Clock::now();
    double pause_tail_s = 0.0;
    if (paused_) {
        pause_tail_s = std::max(0.0, elapsed_seconds(pause_started_wall_, end_wall));
    }
    const double actual_wall_s = std::max(
        1e-9, elapsed_seconds(anchor_wall_, end_wall) - total_paused_wall_s_ - pause_tail_s);
    const double sim_dur_s = std::max(0.0, final_sim_time_s - base_sim_time_s_);
    const double cpu_dur_s = std::max(0.0, current_process_cpu_time_s() - start_cpu_time_s_);
    return summarize_samples(samples_, sim_dur_s, actual_wall_s, speed_factor_, cpu_dur_s);
}

WallClockRunMetrics WallClockPacer::summarize_samples(
    const std::vector<WallClockStepSample>& samples,
    double simulated_duration_s,
    double actual_wall_duration_s,
    double target_speed_factor,
    double host_cpu_time_s) {
    WallClockRunMetrics m;
    m.simulated_duration_s = simulated_duration_s;
    m.actual_wall_duration_s = actual_wall_duration_s;
    m.real_time_factor =
        (actual_wall_duration_s > 0.0) ? (simulated_duration_s / actual_wall_duration_s) : 0.0;
    m.target_speed_factor = target_speed_factor;
    m.host_cpu_time_s = host_cpu_time_s;
    m.host_cpu_util_pct =
        (actual_wall_duration_s > 0.0) ? (100.0 * host_cpu_time_s / actual_wall_duration_s) : 0.0;
    m.total_steps = static_cast<std::uint64_t>(samples.size());

    if (samples.empty()) {
        return m;
    }

    std::vector<double> abs_jitter;
    abs_jitter.reserve(samples.size());
    double sum_err = 0.0;
    double max_ovr = 0.0;
    double max_sync = 0.0;
    std::uint64_t overruns = 0U;

    for (const auto& s : samples) {
        sum_err += s.wake_error_us;
        abs_jitter.push_back(std::abs(s.wake_error_us));
        if (s.wake_error_us > max_ovr) {
            max_ovr = s.wake_error_us;
        }
        max_sync = std::max(max_sync, std::abs(s.sync_error_ms));
        if (s.overrun) {
            ++overruns;
        }
    }

    std::sort(abs_jitter.begin(), abs_jitter.end());
    m.mean_wake_error_us = sum_err / static_cast<double>(samples.size());
    m.median_abs_jitter_us = percentile_sorted(abs_jitter, 0.50);
    m.p95_abs_jitter_us = percentile_sorted(abs_jitter, 0.95);
    m.p99_abs_jitter_us = percentile_sorted(abs_jitter, 0.99);
    m.max_abs_jitter_us = abs_jitter.back();
    m.max_overrun_us = max_ovr;
    m.max_abs_sync_error_ms = max_sync;
    m.overrun_count = overruns;
    m.overrun_ratio = static_cast<double>(overruns) / static_cast<double>(samples.size());
    return m;
}

} // namespace chronos::realtime
