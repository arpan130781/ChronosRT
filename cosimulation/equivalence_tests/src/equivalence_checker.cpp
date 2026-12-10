#include "chronos/cosim/equivalence_checker.hpp"
#include "chronos/core/simulation_clock.hpp"
#include "chronos/cosim/rtl_register_map.hpp"

#include <chrono>
#include <sstream>

namespace chronos::cosim {

EquivalenceSummary EquivalenceChecker::run_trace(const std::vector<models::SafetyInputs>& trace,
                                                 const CoSimConfig& cosim_cfg) {
    EquivalenceSummary summary;
    summary.total_steps = trace.size();
    summary.samples.reserve(trace.size());

    models::SafetySupervisorRef ref_model(cosim_cfg.safety_config);
    VerilatorSafetyBridge rtl_bridge(cosim_cfg);

    // Initialize both models cleanly at t = 0 so initial transition time_ns advances strictly forward.
    ref_model.reset(0.0);
    rtl_bridge.reset(0);

    const auto wall_start = std::chrono::steady_clock::now();

    for (std::size_t i = 0U; i < trace.size(); ++i) {
        const auto& in = trace[i];
        const std::int64_t t_ns = core::seconds_to_ns(in.current_time_s);
        const auto ref_st = ref_model.evaluate(in);
        const auto rtl_st = rtl_bridge.evaluate_at_ns(t_ns, in);

        // Mask out hardware-only BUS_ERR bit [6] when comparing abstract vs RTL logic flags
        const std::uint16_t masked_rtl_flags =
            static_cast<std::uint16_t>(rtl_st.latched_faults & 0x3FU);
        const std::uint16_t masked_ref_flags =
            static_cast<std::uint16_t>(ref_st.latched_faults & 0x3FU);

        EquivalenceStepSample sample;
        sample.step_index = i;
        sample.virtual_time_ns = t_ns;
        sample.rtl_time_ns = rtl_bridge.time_sync().stats().rtl_time_ns;
        sample.rtl_cycles = rtl_bridge.time_sync().stats().total_cycles;
        sample.rtl_prop_cycles = rtl_bridge.last_propagation_cycles();
        sample.temp_c = reg::q8_8_to_float_c(in.temp_q8_8);
        sample.requested_duty_pm = in.requested_duty_per_mille;

        sample.ref_state = ref_st.state;
        sample.rtl_state = rtl_st.state;
        sample.ref_override = ref_st.override_active;
        sample.rtl_override = rtl_st.override_active;
        sample.ref_eff_duty_pm = ref_st.effective_duty_per_mille;
        sample.rtl_eff_duty_pm = rtl_st.effective_duty_per_mille;
        sample.ref_fault_flags = masked_ref_flags;
        sample.rtl_fault_flags = masked_rtl_flags;

        sample.state_match = (sample.ref_state == sample.rtl_state);
        sample.override_match = (sample.ref_override == sample.rtl_override);
        sample.duty_match = (sample.ref_eff_duty_pm == sample.rtl_eff_duty_pm);
        sample.fault_flags_match = (sample.ref_fault_flags == sample.rtl_fault_flags);
        sample.all_equivalent = sample.state_match && sample.override_match &&
                                sample.duty_match && sample.fault_flags_match;

        if (!sample.state_match) {
            ++summary.state_mismatches;
        }
        if (!sample.override_match) {
            ++summary.override_mismatches;
        }
        if (!sample.duty_match) {
            ++summary.duty_mismatches;
        }
        if (!sample.fault_flags_match) {
            ++summary.fault_flag_mismatches;
        }
        if (sample.all_equivalent) {
            ++summary.equivalent_steps;
        } else {
            std::ostringstream oss;
            oss << "Step " << i << " (t_ns=" << t_ns << "): ref=("
                << models::to_string(sample.ref_state) << ", duty=" << sample.ref_eff_duty_pm
                << ", flags=0x" << std::hex << sample.ref_fault_flags << ") vs rtl=("
                << models::to_string(sample.rtl_state) << ", duty=" << sample.rtl_eff_duty_pm
                << ", flags=0x" << sample.rtl_fault_flags << ")";
            summary.discrepancy_notes.push_back(oss.str());
        }

        summary.max_prop_cycles = std::max(summary.max_prop_cycles, sample.rtl_prop_cycles);
        summary.samples.push_back(sample);
    }

    const auto wall_end = std::chrono::steady_clock::now();
    summary.wall_runtime_ms =
        std::chrono::duration<double, std::milli>(wall_end - wall_start).count();
    summary.total_rtl_cycles = rtl_bridge.time_sync().stats().total_cycles;
    summary.max_alignment_error_ns = rtl_bridge.time_sync().stats().max_alignment_error_ns;
    summary.equivalence_ratio =
        summary.total_steps > 0U
            ? static_cast<double>(summary.equivalent_steps) / static_cast<double>(summary.total_steps)
            : 1.0;
    return summary;
}

} // namespace chronos::cosim
