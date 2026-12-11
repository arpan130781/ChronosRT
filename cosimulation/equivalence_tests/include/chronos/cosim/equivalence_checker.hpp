#ifndef CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP
#define CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP

#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace chronos::cosim {

struct EquivalenceStepSample {
    std::size_t step_index = 0U;
    std::int64_t virtual_time_ns = 0;
    std::int64_t rtl_completion_ns = 0;
    std::int64_t bus_latency_ns = 0;
    std::int64_t rtl_time_ns = 0;
    std::uint64_t rtl_cycles = 0U;
    std::int64_t rtl_prop_cycles = 0;
    double temp_c = 25.0;
    std::uint16_t requested_duty_pm = 0U;

    models::SafetyState ref_state = models::SafetyState::Initialize;
    models::SafetyState rtl_state = models::SafetyState::Initialize;
    bool ref_override = false;
    bool rtl_override = false;
    std::uint16_t ref_eff_duty_pm = 0U;
    std::uint16_t rtl_eff_duty_pm = 0U;
    std::uint16_t ref_fault_flags = 0U;
    std::uint16_t rtl_fault_flags = 0U;
    std::uint16_t ref_wdt_cnt = 0U;
    std::uint16_t rtl_wdt_cnt = 0U;
    std::uint16_t ref_ovr_cnt = 0U;
    std::uint16_t rtl_ovr_cnt = 0U;

    bool state_match = true;
    bool override_match = true;
    bool duty_match = true;
    bool fault_flags_match = true;
    bool live_flags_match = true;
    bool counter_match = true;
    bool register_match = true;
    bool pwm_invariant_ok = true;
    bool causal_time_ok = true;
    bool all_equivalent = true;
};

struct EquivalenceSummary {
    std::size_t total_steps = 0U;
    std::size_t state_mismatches = 0U;
    std::size_t override_mismatches = 0U;
    std::size_t duty_mismatches = 0U;
    std::size_t fault_flag_mismatches = 0U;
    std::size_t live_flag_mismatches = 0U;
    std::size_t counter_mismatches = 0U;
    std::size_t register_mismatches = 0U;
    std::size_t pwm_invariant_failures = 0U;
    std::size_t causal_time_violations = 0U;
    std::size_t equivalent_steps = 0U;
    std::uint64_t total_rtl_cycles = 0U;
    std::int64_t max_alignment_error_ns = 0;
    std::int64_t max_prop_cycles = 0;
    double equivalence_ratio = 1.0;
    double wall_runtime_ms = 0.0;
    std::string excluded_observables_doc;
    std::vector<EquivalenceStepSample> samples;
    std::vector<std::string> discrepancy_notes;
};

struct EventTraceTolerance {
    std::int64_t max_causal_delay_ns = 1'000'000LL; ///< Bounded HW bus + pipeline + tick latency [ns]
    double duty_tolerance_norm = 0.002;
    std::uint16_t duty_tolerance_per_mille = 2U;
};

struct EventTransitionRecord {
    std::size_t index = 0U;
    std::int64_t abs_time_ns = 0;
    std::int64_t rtl_time_ns = 0;
    std::int64_t causal_skew_ns = 0;
    models::SafetyState abs_state = models::SafetyState::Initialize;
    models::SafetyState rtl_state = models::SafetyState::Initialize;
    std::uint16_t abs_faults = 0U;
    std::uint16_t rtl_faults = 0U;
    bool abs_override = false;
    bool rtl_override = false;
    double abs_eff_duty = 0.0;
    double rtl_eff_duty = 0.0;
    bool transition_equivalent = true;
};

struct EventTraceComparisonResult {
    std::size_t abs_transition_count = 0U;
    std::size_t rtl_transition_count = 0U;
    std::size_t matched_transitions = 0U;
    std::size_t missing_transitions = 0U;
    std::size_t unexpected_or_duplicate_transitions = 0U;
    std::size_t reordered_or_mismatched_transitions = 0U;
    std::size_t causal_violations = 0U;
    std::size_t timing_tolerance_violations = 0U;
    std::size_t register_or_counter_mismatches = 0U;
    std::int64_t max_causal_skew_ns = 0;
    bool bounded_temporal_equivalent = false;
    std::string verification_scope_note;
    std::vector<EventTransitionRecord> transitions;
    std::vector<std::string> discrepancy_notes;
};

/**
 * @brief Executes identical input traces across Abstract SafetySupervisorRef and Verilator RTL.
 *
 * Compares observable state, effective actuator command, override signal, fault flags,
 * watchdog/deadline response, and event-level transition timing alignment transparently.
 * Establishes bounded trace-level temporal agreement (not formal equivalence proof).
 */
class EquivalenceChecker {
  public:
    static EquivalenceSummary run_trace(const std::vector<models::SafetyInputs>& trace,
                                        const CoSimConfig& cosim_cfg);

    static EventTraceComparisonResult compare_event_transitions(
        const std::vector<devs::TelemetryLogMsg>& abs_log,
        const std::vector<devs::TelemetryLogMsg>& rtl_log,
        const EventTraceTolerance& tol = EventTraceTolerance{},
        const models::SafetyStatus* abs_final_status = nullptr,
        const VerilatorSafetyBridge* rtl_bridge = nullptr);
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP
