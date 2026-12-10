#ifndef CHRONOS_FAULT_INJECTION_FAULT_FRAMEWORK_HPP
#define CHRONOS_FAULT_INJECTION_FAULT_FRAMEWORK_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/atomic/fault_injector_devs.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace chronos::fault_injection {

enum class FaultType : std::uint8_t {
    SensorDisconnect = 0U,
    SensorFreeze = 1U,
    SensorBias = 2U,
    SensorInvalidValue = 3U,
    ThermalDisturbance = 4U,
    CommunicationDelay = 5U,
    CommunicationJitter = 6U,
    CanFrameLoss = 7U,
    ProcessorOverload = 8U,
    ControllerDeadlineMiss = 9U,
    MissingHeartbeat = 10U,
    ControllerFailure = 11U,
    FpgaSwFault = 12U,
    ResetDuringOperation = 13U
};

enum class RecoveryPolicy : std::uint8_t {
    NonePersistent = 0U,
    AutoRestoreOnly = 1U,
    AutoRestoreAndClear = 2U,
    SoftResetRecovery = 3U
};

struct FaultExpectation {
    models::SafetyState expected_state = models::SafetyState::FailSafe;
    std::uint16_t expected_fault_mask = 0U;
    std::int64_t max_detection_latency_ns = core::seconds_to_ns(2.0);
    bool expect_recovery = true;
};

struct FaultSpec {
    std::uint32_t id = 1U;
    std::string name;
    FaultType type = FaultType::SensorDisconnect;
    std::int64_t activation_time_ns = 0;
    std::int64_t duration_ns = 0; ///< <= 0 means persistent until manually cleared
    double param = 0.0;           ///< Type-specific (heat W, bias C, delay ns, jitter ns)
    double secondary_param = 25.0;///< Optional ambient temperature C or secondary parameter
    RecoveryPolicy recovery = RecoveryPolicy::AutoRestoreAndClear;
    std::int64_t clear_guard_ns = core::ms_to_ns(150);
    std::uint64_t seed = 2026ULL;
    FaultExpectation expected{};
};

struct FaultCampaign {
    std::string experiment_id;
    std::string description;
    double duration_s = 60.0;
    double sample_period_s = 0.05;
    double setpoint_c = 35.0;
    double ambient_c = 25.0;
    double nominal_heat_w = 60.0;
    double watchdog_timeout_s = 0.250;
    double deadline_limit_s = 0.050;
    double network_base_delay_ms = 0.0;
    double network_jitter_ms = 0.0;
    double network_drop_prob = 0.0;
    std::uint64_t network_seed = 9001ULL;
    std::vector<FaultSpec> faults;
};

struct FaultTimelineEntry {
    std::uint32_t fault_id = 0U;
    std::string name;
    std::string type_name;
    double activation_s = 0.0;
    double duration_s = 0.0;
    double detected_s = -1.0;
    double override_s = -1.0;
    double recovered_s = -1.0;
    double detection_latency_s = -1.0;
    double override_latency_s = -1.0;
    double peak_plant_temp_c = 0.0;
    double min_plant_temp_c = 0.0;
    std::uint16_t observed_fault_bits = 0U;
    bool expectation_met = false;
    std::string notes;
};

[[nodiscard]] const char* to_string(FaultType type) noexcept;
[[nodiscard]] const char* to_string(RecoveryPolicy policy) noexcept;
[[nodiscard]] FaultType fault_type_from_string(const std::string& name);
[[nodiscard]] RecoveryPolicy recovery_policy_from_string(const std::string& name);

/**
 * @brief Standalone Fault Injection Orchestration & Timeline Analysis Engine (Module K).
 *
 * Strictly decoupled from the control, plant, network, and safety components under test:
 * compiles external JSON-configurable FaultCampaign definitions into DEVS FaultInjector bags
 * and evaluates detection, override, and recovery timing from logged simulation outputs.
 */
class FaultCampaignEngine {
  public:
    static void validate_campaign(const FaultCampaign& campaign);

    [[nodiscard]] static FaultCampaign load_from_json_file(const std::filesystem::path& path);
    static void save_to_json_file(const FaultCampaign& campaign, const std::filesystem::path& path);

    [[nodiscard]] static std::vector<devs::ScheduledFaultItem> compile_devs_schedule(
        const FaultCampaign& campaign);

    [[nodiscard]] static devs::ChronosDevsConfig build_devs_config(const FaultCampaign& campaign);

    [[nodiscard]] static std::vector<FaultTimelineEntry> analyze_timeline(
        const FaultCampaign& campaign,
        const std::vector<devs::TelemetryLogMsg>& telemetry,
        const std::vector<devs::PlantTemperatureMsg>& plant_records);
};

} // namespace chronos::fault_injection

#endif // CHRONOS_FAULT_INJECTION_FAULT_FRAMEWORK_HPP
