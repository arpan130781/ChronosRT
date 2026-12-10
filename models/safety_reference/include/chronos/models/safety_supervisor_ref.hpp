#ifndef CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP
#define CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP

#include <cstdint>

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
    bool sw_fault_inject = false;
    bool clear_faults = false;
    bool soft_reset = false;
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
    explicit SafetySupervisorRef(SafetyConfig config = SafetyConfig{});

    static void validate_config(const SafetyConfig& config);

    /// Reset to INITIALIZE state at start_time_s.
    void reset(double start_time_s = 0.0);

    /// Evaluate inputs at current_time_s, updating watchdog/deadline/latch/FSM state.
    const SafetyStatus& evaluate(const SafetyInputs& inputs);

    /// Time of next deterministic internal timeout (e.g. watchdog or deadline expiration), or +inf.
    [[nodiscard]] double next_timeout_time_s() const noexcept;

    [[nodiscard]] const SafetyConfig& config() const noexcept { return config_; }
    [[nodiscard]] const SafetyStatus& status() const noexcept { return status_; }

  private:
    SafetyConfig config_;
    SafetyStatus status_;
    double init_start_time_s_ = 0.0;
    double last_heartbeat_time_s_ = 0.0;
    bool task_active_ = false;
    double task_start_time_s_ = 0.0;
    bool prev_wdt_expired_ = false;
    bool prev_override_active_ = false;
};

} // namespace chronos::models

#endif // CHRONOS_MODELS_SAFETY_SUPERVISOR_REF_HPP
