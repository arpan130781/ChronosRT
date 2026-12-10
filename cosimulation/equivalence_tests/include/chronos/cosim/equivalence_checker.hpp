#ifndef CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP
#define CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP

#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace chronos::cosim {

struct EquivalenceStepSample {
    std::size_t step_index = 0U;
    std::int64_t virtual_time_ns = 0;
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

    bool state_match = true;
    bool override_match = true;
    bool duty_match = true;
    bool fault_flags_match = true;
    bool all_equivalent = true;
};

struct EquivalenceSummary {
    std::size_t total_steps = 0U;
    std::size_t state_mismatches = 0U;
    std::size_t override_mismatches = 0U;
    std::size_t duty_mismatches = 0U;
    std::size_t fault_flag_mismatches = 0U;
    std::size_t equivalent_steps = 0U;
    std::uint64_t total_rtl_cycles = 0U;
    std::int64_t max_alignment_error_ns = 0;
    std::int64_t max_prop_cycles = 0;
    double equivalence_ratio = 1.0;
    double wall_runtime_ms = 0.0;
    std::vector<EquivalenceStepSample> samples;
    std::vector<std::string> discrepancy_notes;
};

/**
 * @brief Executes identical input traces across Abstract SafetySupervisorRef and Verilator RTL.
 *
 * Compares observable state, effective actuator command, override signal, fault flags,
 * watchdog/deadline response, and cycle-accurate time alignment transparently.
 */
class EquivalenceChecker {
  public:
    static EquivalenceSummary run_trace(const std::vector<models::SafetyInputs>& trace,
                                        const CoSimConfig& cosim_cfg);
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_EQUIVALENCE_CHECKER_HPP
