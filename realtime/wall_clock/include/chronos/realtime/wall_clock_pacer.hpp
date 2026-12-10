#ifndef CHRONOS_REALTIME_WALL_CLOCK_PACER_HPP
#define CHRONOS_REALTIME_WALL_CLOCK_PACER_HPP

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <vector>

namespace chronos::realtime {

/**
 * @brief Telemetry sample for a single wall-clock-paced simulation step (Module L).
 */
struct WallClockStepSample {
    std::uint64_t step_index = 0U;
    double sim_time_s = 0.0;
    double target_wall_elapsed_s = 0.0;
    double actual_wall_elapsed_s = 0.0;
    double wake_error_us = 0.0;   ///< actual - target wake instant (+ = host late / overrun)
    double sync_error_ms = 0.0;   ///< (sim_time / speed) - actual_wall [ms]
    bool overrun = false;         ///< true if wake_error_us > overrun_threshold_us
};

/**
 * @brief Summary metrics for a wall-clock-paced simulation execution.
 *
 * Explicitly separates virtual simulation duration from actual host wall-clock duration
 * and measured host user/system CPU time. macOS is a soft/non-RT general-purpose host;
 * metrics document observed host pacing rather than hard real-time guarantees.
 */
struct WallClockRunMetrics {
    double simulated_duration_s = 0.0;
    double actual_wall_duration_s = 0.0;
    double real_time_factor = 0.0; ///< simulated_duration_s / actual_wall_duration_s
    double target_speed_factor = 1.0;
    double host_cpu_time_s = 0.0;
    double host_cpu_util_pct = 0.0;
    double mean_wake_error_us = 0.0;
    double median_abs_jitter_us = 0.0;
    double p95_abs_jitter_us = 0.0;
    double p99_abs_jitter_us = 0.0;
    double max_abs_jitter_us = 0.0;
    double max_overrun_us = 0.0;
    double max_abs_sync_error_ms = 0.0;
    std::uint64_t total_steps = 0U;
    std::uint64_t overrun_count = 0U;
    double overrun_ratio = 0.0;
};

/**
 * @brief Monotonic host-clock pacer supporting speed scaling, interruptible pause/resume,
 *        clean early stop, and per-step host scheduling jitter measurement.
 *
 * Unlike busy-spin polling loops (`std::this_thread::yield()`), uses
 * `std::condition_variable::wait_until` so idle time yields cleanly to the OS scheduler.
 */
class WallClockPacer {
  public:
    using Clock = std::chrono::steady_clock;

    struct Config {
        double speed_factor = 1.0;             ///< > 0.0 (e.g., 1.0 = real-time, 10.0 = 10x faster)
        double overrun_threshold_us = 2000.0;  ///< Overrun flag threshold (+2 ms host lag)
        bool record_step_samples = true;
    };

    explicit WallClockPacer(Config config);
    WallClockPacer() : WallClockPacer(Config{}) {}

    void reset(double initial_sim_time_s = 0.0);

    void set_speed_factor(double speed_factor);
    [[nodiscard]] double speed_factor() const;

    void set_paused(bool paused);
    [[nodiscard]] bool paused() const;

    void request_stop();
    [[nodiscard]] bool stop_requested() const;

    /**
     * @brief Block until host monotonic wall clock matches `target_sim_time_s`, unless
     *        stop is requested. If `paused`, suspends until resumed or stopped.
     * @return false if stopped before or during wait; true once ready to execute step.
     */
    bool wait_until_sim_time(double target_sim_time_s);

    /**
     * @brief Mark step execution completion after DEVS transition returns at `sim_time_s`,
     *        updating cumulative synchronization error if execution overran the next step.
     */
    void mark_step_completed(double completed_sim_time_s);

    /**
     * @brief Finalize timing run and return host CPU/wall-clock metrics.
     */
    [[nodiscard]] WallClockRunMetrics finalize(double final_sim_time_s) const;

    [[nodiscard]] const std::vector<WallClockStepSample>& step_samples() const noexcept {
        return samples_;
    }

    /**
     * @brief Summarize arbitrary vector of step samples (shared helper for external RT probes).
     */
    [[nodiscard]] static WallClockRunMetrics summarize_samples(
        const std::vector<WallClockStepSample>& samples,
        double simulated_duration_s,
        double actual_wall_duration_s,
        double target_speed_factor,
        double host_cpu_time_s);

    [[nodiscard]] static double current_process_cpu_time_s() noexcept;

  private:
    Config cfg_{};
    mutable std::mutex mtx_{};
    std::condition_variable cv_{};

    bool started_ = false;
    bool paused_ = false;
    bool stop_requested_ = false;

    double speed_factor_ = 1.0;
    double base_sim_time_s_ = 0.0;
    double accumulated_target_wall_s_ = 0.0;
    double prev_sim_time_s_ = 0.0;
    double start_cpu_time_s_ = 0.0;

    Clock::time_point anchor_wall_{};
    Clock::time_point pause_started_wall_{};
    double total_paused_wall_s_ = 0.0;
    std::uint64_t step_counter_ = 0U;

    std::vector<WallClockStepSample> samples_{};
};

} // namespace chronos::realtime

#endif // CHRONOS_REALTIME_WALL_CLOCK_PACER_HPP
