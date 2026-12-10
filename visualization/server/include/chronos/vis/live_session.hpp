#ifndef CHRONOS_VIS_LIVE_SESSION_HPP
#define CHRONOS_VIS_LIVE_SESSION_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/devs/live_control_mailbox.hpp"
#include "chronos/realtime/wall_clock_pacer.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace chronos::vis {

/**
 * @brief Snapshot of real simulation + host-timing state published to external viewers.
 */
struct LiveTelemetrySnapshot {
    double sim_time_s = 0.0;
    double wall_time_s = 0.0;
    double real_time_factor = 0.0;
    double speed_factor = 1.0;
    bool running = false;
    bool paused = false;

    double plant_temp_c = 25.0;
    double setpoint_c = 35.0;
    double ambient_c = 25.0;
    double heat_power_w = 60.0;
    double req_duty = 0.0;
    double eff_duty = 0.0;

    std::string controller_state = "Normal";
    std::string safety_state = "INITIALIZE";
    bool override_active = true;
    bool watchdog_ok = true;
    std::uint16_t fault_flags = 0U;
    std::vector<std::string> fault_names{};

    double cpu_load_ms = 0.0;
    double cpu_util_pct = 38.0;
    std::uint64_t deadline_misses = 0U;

    double net_latency_ms = 0.0;
    double net_jitter_ms = 0.0;
    double packet_loss = 0.0;
    std::uint64_t delivered_packets = 0U;
    std::uint64_t dropped_packets = 0U;

    std::vector<std::string> events{};

    [[nodiscard]] std::string to_json_line() const;
};

/**
 * @brief Thread-safe controller managing a live wall-clock-paced ChronosDevsSystem session.
 *
 * Headless-safe (zero GUI dependency): commands arrive asynchronously via handle_command_json()
 * and are dispatched deterministically through LiveCommandMailbox + WallClockPacer.
 */
class LiveSimulationSession {
  public:
    using TelemetryCallback = std::function<void(const LiveTelemetrySnapshot&)>;

    explicit LiveSimulationSession(double default_horizon_s = 3600.0);
    ~LiveSimulationSession();

    LiveSimulationSession(const LiveSimulationSession&) = delete;
    LiveSimulationSession& operator=(const LiveSimulationSession&) = delete;

    void set_telemetry_callback(TelemetryCallback cb);

    void start();
    void stop();
    void pause();
    void resume();

    /**
     * @brief Parse and apply a structured JSON command line from a TCP client or test harness.
     * @return true if valid JSON command handled cleanly; false on malformed command.
     */
    bool apply_command_json(const std::string& json_line);

    [[nodiscard]] LiveTelemetrySnapshot current_snapshot() const;
    [[nodiscard]] bool is_running() const noexcept { return running_.load(); }

  private:
    void simulation_worker();
    void schedule_delayed_clear(core::SimTimeNs delay_ns);

    double horizon_s_ = 3600.0;

    mutable std::mutex state_mtx_{};
    TelemetryCallback telemetry_cb_{};
    LiveTelemetrySnapshot latest_snapshot_{};

    std::shared_ptr<devs::LiveCommandMailbox> mailbox_;
    std::unique_ptr<realtime::WallClockPacer> pacer_;

    std::atomic<bool> running_{false};
    std::atomic<double> speed_factor_{1.0};
    std::thread worker_{};
    std::chrono::steady_clock::time_point wall_start_{};
    double wall_paused_acc_s_ = 0.0;
    std::chrono::steady_clock::time_point pause_t0_{};
    bool paused_flag_ = false;

    std::atomic<bool> pending_delayed_clear_{false};
    std::atomic<double> delayed_clear_sim_time_s_{0.0};
};

} // namespace chronos::vis

#endif // CHRONOS_VIS_LIVE_SESSION_HPP
