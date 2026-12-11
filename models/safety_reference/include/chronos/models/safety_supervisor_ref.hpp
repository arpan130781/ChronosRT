#ifndef CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP
#define CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP

#include <cstddef>
#include <cstdint>
#include <deque>

namespace chronos::models {

enum class SafetyState : std::uint8_t {
    Initialize = 0U,
    Normal = 1U,
    Warning = 2U,
    FailSafe = 3U
};

[[nodiscard]] const char* to_string(SafetyState state) noexcept;

namespace FaultFlagBit {
constexpr std::uint16_t kCritOvertemp = 1U << 0;
constexpr std::uint16_t kSensorInvalid = 1U << 1;
constexpr std::uint16_t kWdtTimeout = 1U << 2;
constexpr std::uint16_t kDeadlineMiss = 1U << 3;
constexpr std::uint16_t kWarnSeen = 1U << 4;
constexpr std::uint16_t kSwFault = 1U << 5;
constexpr std::uint16_t kBusErr = 1U << 6;
constexpr std::uint16_t kCriticalMask =
    kCritOvertemp | kSensorInvalid | kWdtTimeout | kDeadlineMiss | kSwFault;
} // namespace FaultFlagBit

struct SafetyConfig {
    std::int16_t warn_thresh_q8_8 = 0x2D00;   ///< 45.0 degC
    std::int16_t crit_thresh_q8_8 = 0x3700;   ///< 55.0 degC
    std::int16_t min_valid_q8_8 = static_cast<std::int16_t>(0xEC00); ///< -20.0 degC
    std::int16_t max_valid_q8_8 = 0x7800;   ///< +120.0 degC
    std::uint16_t safe_duty_per_mille = 1000U;
    double watchdog_timeout_s = 0.250;      ///< Default watchdog heartbeat timeout [s]
    double deadline_limit_s = 0.050;        ///< Default task deadline limit [s]
    double initialize_settle_s = 0.0;       ///< Optional startup hold in INITIALIZE [s]
    bool watchdog_enabled = true;
    bool deadline_monitor_enabled = true;
};

struct SafetyInputs {
    double current_time_s = 0.0;
    std::int16_t temp_q8_8 = 0x1900;
    bool sensor_valid = true;
    std::uint16_t requested_duty_per_mille = 0U;
    bool heartbeat_kick = false;
    bool task_start = false;
    bool task_done = false;
    std::uint8_t task_job_id = 0U; ///< 8-bit job identifier tying release & completion across overlaps
    bool sw_fault_inject = false;
    bool clear_faults = false;
    bool soft_reset = false;
};

struct DeadlineJobSlot {
    std::uint8_t job_id = 0U;
    std::int64_t release_ns = 0;
    bool expired = false;
};

struct SafetyStatus {
    SafetyState state = SafetyState::Initialize;
    std::uint16_t effective_duty_per_mille = 1000U;
    double effective_duty_norm = 1.0;
    bool override_active = true;
    bool temp_warn_live = false;
    bool temp_crit_live = false;
    bool sensor_invalid_live = false;
    bool wdt_expired_live = false;
    bool deadline_missed_live = false;
    std::uint16_t latched_faults = 0U;
    std::uint16_t watchdog_timeout_count = 0U;
    std::uint16_t override_activation_count = 0U;
};

/**
 * @brief Abstract behavioural reference model of the FPGA safety supervisor (Module D / Level 4).
 *
 * Implements the exact Q8.8 thresholds, watchdog/deadline expiration logic, sticky fault latching,
 * strict simultaneous fault priority, and override rules documented in docs/fpga_architecture.md
 * and docs/register_map.md.
 */
class SafetySupervisorRef {
  public:
    static constexpr std::size_t kHardwareDeadlineSlots = 8U;

    explicit SafetySupervisorRef(SafetyConfig config = SafetyConfig{});

    static void validate_config(const SafetyConfig& config);

    /// Reset to INITIALIZE state at start_time_s.
    void reset(double start_time_s = 0.0);

    /// Evaluate inputs at current_time_s, updating watchdog/deadline/latch/FSM state.
    const SafetyStatus& evaluate(const SafetyInputs& inputs);

    /// Exact integer-nanosecond evaluation overload eliminating floating-point boundary drift.
    const SafetyStatus& evaluate_at_ns(std::int64_t current_time_ns, const SafetyInputs& inputs);

    /// Time of next deterministic internal timeout (e.g. watchdog or deadline expiration), or +inf.
    [[nodiscard]] double next_timeout_time_s() const noexcept;
    [[nodiscard]] std::int64_t next_timeout_ns() const noexcept;

    [[nodiscard]] const SafetyConfig& config() const noexcept { return config_; }
    [[nodiscard]] const SafetyStatus& status() const noexcept { return status_; }
    [[nodiscard]] std::size_t active_deadline_slots() const noexcept {
        return active_task_slots_.size();
    }
    [[nodiscard]] std::size_t expired_deadline_slots() const noexcept;
    [[nodiscard]] std::uint64_t unmatched_completion_count() const noexcept {
        return unmatched_done_count_;
    }
    [[nodiscard]] std::uint64_t id_collision_count() const noexcept {
        return id_collision_count_;
    }

  private:
    SafetyConfig config_;
    SafetyStatus status_;
    std::int64_t wdt_timeout_ns_ = 0;
    std::int64_t dl_limit_ns_ = 0;
    std::int64_t init_settle_ns_ = 0;
    std::int64_t init_start_ns_ = 0;
    std::int64_t last_heartbeat_ns_ = 0;
    std::deque<DeadlineJobSlot> active_task_slots_{};
    std::uint64_t unmatched_done_count_ = 0U;
    std::uint64_t id_collision_count_ = 0U;
    bool prev_wdt_expired_ = false;
    bool prev_override_active_ = false;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP
