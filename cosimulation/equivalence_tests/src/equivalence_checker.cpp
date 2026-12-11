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
    summary.excluded_observables_doc =
        "Excluded observables: (1) hardware-only BUS_ERR bit [6] in fault_flags; "
        "(2) sub-tick PWM instantaneous pin edges during multi-ms event jumps (0%/100%/duty invariants "
        "verified explicitly); (3) lifetime watchdog trip count across soft_reset (since RTL resets "
        "trip_count only on async hardware reset); causal output latency <= prop_cycles * clk_period.";

    models::SafetySupervisorRef ref_model(cosim_cfg.safety_config);
    VerilatorSafetyBridge rtl_bridge(cosim_cfg);

    ref_model.reset(0.0);
    rtl_bridge.reset(0);
    bool soft_reset_seen = false;

    const auto wall_start = std::chrono::steady_clock::now();

    for (std::size_t i = 0U; i < trace.size(); ++i) {
        const auto& in = trace[i];
        if (in.soft_reset) {
            soft_reset_seen = true;
        }
        const std::int64_t t_ns = core::seconds_to_ns(in.current_time_s);
        const auto ref_st = ref_model.evaluate(in);
        const auto rtl_st = rtl_bridge.evaluate_at_ns(t_ns, in);
        const auto snap = rtl_bridge.snapshot();

        const std::uint16_t masked_rtl_flags =
            static_cast<std::uint16_t>(rtl_st.latched_faults & 0x3FU);
        const std::uint16_t masked_ref_flags =
            static_cast<std::uint16_t>(ref_st.latched_faults & 0x3FU);

        EquivalenceStepSample sample;
        sample.step_index = i;
        sample.virtual_time_ns = t_ns;
        sample.rtl_completion_ns = rtl_bridge.last_completion_ns();
        sample.bus_latency_ns = sample.rtl_completion_ns - t_ns;
        sample.rtl_time_ns = snap.rtl_time_ns;
        sample.rtl_cycles = snap.rtl_cycles;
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
        sample.ref_wdt_cnt = ref_st.watchdog_timeout_count;
        sample.rtl_wdt_cnt = snap.watchdog_trip_count;
        sample.ref_ovr_cnt = ref_st.override_activation_count;
        sample.rtl_ovr_cnt = snap.override_count;

        sample.state_match = (sample.ref_state == sample.rtl_state);
        sample.override_match = (sample.ref_override == sample.rtl_override);
        sample.duty_match = (sample.ref_eff_duty_pm == sample.rtl_eff_duty_pm);
        sample.fault_flags_match = (sample.ref_fault_flags == sample.rtl_fault_flags);
        sample.live_flags_match = (ref_st.temp_warn_live == rtl_st.temp_warn_live) &&
                                  (ref_st.temp_crit_live == rtl_st.temp_crit_live) &&
                                  (ref_st.sensor_invalid_live == rtl_st.sensor_invalid_live) &&
                                  (ref_st.wdt_expired_live == rtl_st.wdt_expired_live);
        const bool wdt_cnt_ok = soft_reset_seen || (sample.ref_wdt_cnt == sample.rtl_wdt_cnt);
        sample.counter_match = wdt_cnt_ok && (sample.ref_ovr_cnt == sample.rtl_ovr_cnt);

        const std::uint16_t reg_eff_duty = rtl_bridge.peek_reg(reg::kAddrEffDuty);
        const std::uint16_t reg_faults =
            static_cast<std::uint16_t>(rtl_bridge.peek_reg(reg::kAddrFaultFlags) & 0x3FU);
        const auto reg_status = reg::decode_status_reg(rtl_bridge.peek_reg(reg::kAddrStatus));
        sample.register_match = (snap.id_version == reg::kExpectedIdVer) &&
                                (reg_eff_duty == rtl_st.effective_duty_per_mille) &&
                                (reg_faults == masked_rtl_flags) &&
                                (reg_status.state == rtl_st.state) &&
                                (reg_status.override_active == rtl_st.override_active);

        if (rtl_st.effective_duty_per_mille == 0U) {
            sample.pwm_invariant_ok = !snap.pwm_out;
        } else if (rtl_st.effective_duty_per_mille >= 1000U) {
            sample.pwm_invariant_ok = snap.pwm_out;
        } else {
            sample.pwm_invariant_ok = true;
        }
        sample.causal_time_ok = (sample.rtl_completion_ns >= t_ns) &&
                                (snap.virtual_time_ns == snap.rtl_time_ns);

        sample.all_equivalent = sample.state_match && sample.override_match &&
                                sample.duty_match && sample.fault_flags_match &&
                                sample.live_flags_match && sample.counter_match &&
                                sample.register_match && sample.pwm_invariant_ok &&
                                sample.causal_time_ok;

        if (!sample.state_match) ++summary.state_mismatches;
        if (!sample.override_match) ++summary.override_mismatches;
        if (!sample.duty_match) ++summary.duty_mismatches;
        if (!sample.fault_flags_match) ++summary.fault_flag_mismatches;
        if (!sample.live_flags_match) ++summary.live_flag_mismatches;
        if (!sample.counter_match) ++summary.counter_mismatches;
        if (!sample.register_match) ++summary.register_mismatches;
        if (!sample.pwm_invariant_ok) ++summary.pwm_invariant_failures;
        if (!sample.causal_time_ok) ++summary.causal_time_violations;

        if (sample.all_equivalent) {
            ++summary.equivalent_steps;
        } else {
            std::ostringstream oss;
            oss << "Step " << i << " (t_ns=" << t_ns << ", comp_ns=" << sample.rtl_completion_ns
                << "): ref=(" << models::to_string(sample.ref_state)
                << ", duty=" << sample.ref_eff_duty_pm
                << ", flags=0x" << std::hex << sample.ref_fault_flags << std::dec
                << ", wdt=" << sample.ref_wdt_cnt << ", ovr=" << sample.ref_ovr_cnt
                << ") vs rtl=(" << models::to_string(sample.rtl_state)
                << ", duty=" << sample.rtl_eff_duty_pm
                << ", flags=0x" << std::hex << sample.rtl_fault_flags << std::dec
                << ", wdt=" << sample.rtl_wdt_cnt << ", ovr=" << sample.rtl_ovr_cnt
                << ", reg_ok=" << sample.register_match
                << ", live_ok=" << sample.live_flags_match
                << ", causal_ok=" << sample.causal_time_ok << ")";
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

namespace {

struct ObservableTransition {
    std::int64_t time_ns = 0;
    models::SafetyState state = models::SafetyState::Initialize;
    std::uint16_t masked_faults = 0U;
    bool override_active = false;
    double eff_duty = 0.0;
};

std::vector<ObservableTransition> extract_discrete_transitions(
    const std::vector<devs::TelemetryLogMsg>& log,
    double duty_tol) {
    std::vector<ObservableTransition> out;
    bool has_prev = false;
    ObservableTransition prev{};
    for (const auto& m : log) {
        const std::uint16_t masked = static_cast<std::uint16_t>(m.fault_flags & 0x3FU);
        const bool changed = !has_prev ||
                             (m.safety_state != prev.state) ||
                             (masked != prev.masked_faults) ||
                             (m.override_active != prev.override_active) ||
                             (std::abs(m.effective_duty - prev.eff_duty) > duty_tol);
        if (changed) {
            ObservableTransition cur{
                m.time_ns, m.safety_state, masked, m.override_active, m.effective_duty};
            out.push_back(cur);
            prev = cur;
            has_prev = true;
        }
    }
    return out;
}

} // namespace

EventTraceComparisonResult EquivalenceChecker::compare_event_transitions(
    const std::vector<devs::TelemetryLogMsg>& abs_log,
    const std::vector<devs::TelemetryLogMsg>& rtl_log,
    const EventTraceTolerance& tol,
    const models::SafetyStatus* abs_final_status,
    const VerilatorSafetyBridge* rtl_bridge) {
    EventTraceComparisonResult res;
    res.verification_scope_note =
        "Event-level trace matching verifies ordered observable transitions (state, fault_flags, "
        "override, duty), register/counter/PWM invariants, and bounded causal completion delays "
        "[0, max_causal_delay_ns]; this establishes bounded trace-level temporal agreement and is "
        "NOT a mathematical formal equivalence proof across arbitrary untried inputs.";

    const auto abs_tr = extract_discrete_transitions(abs_log, tol.duty_tolerance_norm);
    const auto rtl_tr = extract_discrete_transitions(rtl_log, tol.duty_tolerance_norm);
    res.abs_transition_count = abs_tr.size();
    res.rtl_transition_count = rtl_tr.size();

    if (rtl_tr.size() < abs_tr.size()) {
        res.missing_transitions = abs_tr.size() - rtl_tr.size();
        std::ostringstream oss;
        oss << "Missing " << res.missing_transitions << " RTL transition(s) (abs=" << abs_tr.size()
            << ", rtl=" << rtl_tr.size() << ")";
        res.discrepancy_notes.push_back(oss.str());
    } else if (rtl_tr.size() > abs_tr.size()) {
        res.unexpected_or_duplicate_transitions = rtl_tr.size() - abs_tr.size();
        std::ostringstream oss;
        oss << "Unexpected/duplicate " << res.unexpected_or_duplicate_transitions
            << " RTL transition(s) (abs=" << abs_tr.size() << ", rtl=" << rtl_tr.size() << ")";
        res.discrepancy_notes.push_back(oss.str());
    }

    const std::size_t n = std::min(abs_tr.size(), rtl_tr.size());
    res.transitions.reserve(n);
    for (std::size_t i = 0U; i < n; ++i) {
        const auto& a = abs_tr[i];
        const auto& r = rtl_tr[i];
        const std::int64_t skew = r.time_ns - a.time_ns;
        res.max_causal_skew_ns = std::max(res.max_causal_skew_ns, skew);

        const bool obs_ok = (a.state == r.state) &&
                            (a.masked_faults == r.masked_faults) &&
                            (a.override_active == r.override_active) &&
                            (std::abs(a.eff_duty - r.eff_duty) <= tol.duty_tolerance_norm);
        const bool causal_ok = (skew >= 0LL);
        const bool bound_ok = causal_ok && (skew <= tol.max_causal_delay_ns);

        if (!obs_ok) {
            ++res.reordered_or_mismatched_transitions;
        }
        if (!causal_ok) {
            ++res.causal_violations;
        } else if (!bound_ok) {
            ++res.timing_tolerance_violations;
        }
        if (obs_ok && bound_ok) {
            ++res.matched_transitions;
        } else {
            std::ostringstream oss;
            oss << "Transition #" << i << " mismatch/skew (abs_ns=" << a.time_ns
                << ", rtl_ns=" << r.time_ns << ", skew=" << skew << "ns, abs="
                << models::to_string(a.state) << "/0x" << std::hex << a.masked_faults
                << ", rtl=" << models::to_string(r.state) << "/0x" << r.masked_faults << std::dec
                << ")";
            res.discrepancy_notes.push_back(oss.str());
        }

        res.transitions.push_back(EventTransitionRecord{
            i,
            a.time_ns,
            r.time_ns,
            skew,
            a.state,
            r.state,
            a.masked_faults,
            r.masked_faults,
            a.override_active,
            r.override_active,
            a.eff_duty,
            r.eff_duty,
            obs_ok && bound_ok,
        });
    }

    if (abs_final_status != nullptr && rtl_bridge != nullptr) {
        const auto snap = rtl_bridge->snapshot();
        const std::uint16_t reg_eff = rtl_bridge->peek_reg(reg::kAddrEffDuty);
        const std::uint16_t reg_faults =
            static_cast<std::uint16_t>(rtl_bridge->peek_reg(reg::kAddrFaultFlags) & 0x3FU);
        const std::uint16_t abs_faults =
            static_cast<std::uint16_t>(abs_final_status->latched_faults & 0x3FU);

        if (snap.id_version != reg::kExpectedIdVer) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("RTL ID_VERSION mismatch");
        }
        if (snap.bus_err_count != 0U) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("Unexpected RTL bus_err_count > 0");
        }
        if (reg_eff != snap.eff_duty_per_mille ||
            reg_eff != abs_final_status->effective_duty_per_mille) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("EFF_DUTY register mismatch against abstract ref");
        }
        if (reg_faults != abs_faults) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("FAULT_FLAGS register mismatch against abstract ref");
        }
        if (snap.override_count != abs_final_status->override_activation_count ||
            snap.watchdog_trip_count != abs_final_status->watchdog_timeout_count) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("Diagnostic counter mismatch (override/watchdog)");
        }
        if ((snap.eff_duty_per_mille == 0U && snap.pwm_out != 0U) ||
            (snap.eff_duty_per_mille >= 1000U && snap.pwm_out == 0U)) {
            ++res.register_or_counter_mismatches;
            res.discrepancy_notes.push_back("PWM output boundary pin mismatch");
        }
    }

    res.bounded_temporal_equivalent =
        (res.abs_transition_count > 0U) &&
        (res.missing_transitions == 0U) &&
        (res.unexpected_or_duplicate_transitions == 0U) &&
        (res.reordered_or_mismatched_transitions == 0U) &&
        (res.causal_violations == 0U) &&
        (res.timing_tolerance_violations == 0U) &&
        (res.register_or_counter_mismatches == 0U);
    return res;
}

} // namespace chronos::cosim
