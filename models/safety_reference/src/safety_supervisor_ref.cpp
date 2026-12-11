#include "chronos/models/safety_supervisor_ref.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::models {

namespace {

constexpr std::int16_t kInvalidTempSentinel = std::numeric_limits<std::int16_t>::min(); // 0x8000
constexpr std::int64_t kDefaultTickNs = 1'000'000LL;

[[nodiscard]] std::int64_t to_ns_checked(double t_s, const char* name) {
    if (!std::isfinite(t_s) || t_s < 0.0) {
        throw std::invalid_argument(std::string(name) + " must be finite and non-negative");
    }
    const double scaled = t_s * 1.0e9;
    if (scaled > static_cast<double>(std::numeric_limits<std::int64_t>::max() / 2LL)) {
        throw std::invalid_argument(std::string(name) + " exceeds signed 64-bit nanosecond range");
    }
    return static_cast<std::int64_t>(std::llround(scaled));
}

} // namespace

const char* to_string(SafetyState state) noexcept {
    switch (state) {
    case SafetyState::Initialize:
        return "INITIALIZE";
    case SafetyState::Normal:
        return "NORMAL";
    case SafetyState::Warning:
        return "WARNING";
    case SafetyState::FailSafe:
        return "FAIL_SAFE";
    }
    return "UNKNOWN";
}

SafetySupervisorRef::SafetySupervisorRef(SafetyConfig config) : config_(config) {
    validate_config(config_);
    wdt_timeout_ns_ = to_ns_checked(config_.watchdog_timeout_s, "watchdog_timeout_s");
    dl_limit_ns_ = to_ns_checked(config_.deadline_limit_s, "deadline_limit_s");
    init_settle_ns_ = to_ns_checked(config_.initialize_settle_s, "initialize_settle_s");
    reset(0.0);
}

void SafetySupervisorRef::validate_config(const SafetyConfig& config) {
    if (config.warn_thresh_q8_8 > config.crit_thresh_q8_8) {
        throw std::invalid_argument("warn_thresh_q8_8 must not exceed crit_thresh_q8_8");
    }
    if (config.min_valid_q8_8 >= config.max_valid_q8_8) {
        throw std::invalid_argument("min_valid_q8_8 must be less than max_valid_q8_8");
    }
    if (config.safe_duty_per_mille > 1000U) {
        throw std::invalid_argument("safe_duty_per_mille must be in [0, 1000]");
    }
    if (!std::isfinite(config.watchdog_timeout_s) || config.watchdog_timeout_s <= 0.0) {
        throw std::invalid_argument("watchdog_timeout_s must be finite and positive");
    }
    if (!std::isfinite(config.deadline_limit_s) || config.deadline_limit_s <= 0.0) {
        throw std::invalid_argument("deadline_limit_s must be finite and positive");
    }
    if (!std::isfinite(config.initialize_settle_s) || config.initialize_settle_s < 0.0) {
        throw std::invalid_argument("initialize_settle_s must be finite and non-negative");
    }
}

void SafetySupervisorRef::reset(double start_time_s) {
    const std::int64_t start_ns = to_ns_checked(start_time_s, "start_time_s");
    init_start_ns_ = start_ns;
    last_heartbeat_ns_ = start_ns;
    active_task_slots_.clear();
    unmatched_done_count_ = 0U;
    id_collision_count_ = 0U;
    prev_wdt_expired_ = false;
    prev_override_active_ = true;

    status_ = SafetyStatus{};
    status_.state = SafetyState::Initialize;
    status_.effective_duty_per_mille = config_.safe_duty_per_mille;
    status_.effective_duty_norm = static_cast<double>(config_.safe_duty_per_mille) / 1000.0;
    status_.override_active = true;
}

const SafetyStatus& SafetySupervisorRef::evaluate(const SafetyInputs& inputs) {
    return evaluate_at_ns(to_ns_checked(inputs.current_time_s, "current_time_s"), inputs);
}

const SafetyStatus& SafetySupervisorRef::evaluate_at_ns(std::int64_t current_time_ns,
                                                        const SafetyInputs& inputs) {
    if (current_time_ns < 0) {
        throw std::invalid_argument("current_time_ns must be non-negative");
    }
    if (inputs.soft_reset) {
        reset(static_cast<double>(current_time_ns) * 1.0e-9);
        return status_;
    }

    const std::int64_t t_ns = current_time_ns;

    // 1. Live sensor & threshold evaluation (signed Q8.8 arithmetic)
    const bool out_of_range = (inputs.temp_q8_8 == kInvalidTempSentinel) ||
                              (inputs.temp_q8_8 < config_.min_valid_q8_8) ||
                              (inputs.temp_q8_8 > config_.max_valid_q8_8);
    status_.sensor_invalid_live = (!inputs.sensor_valid) || out_of_range;
    status_.temp_crit_live =
        (!status_.sensor_invalid_live) && (inputs.temp_q8_8 >= config_.crit_thresh_q8_8);
    status_.temp_warn_live =
        (!status_.sensor_invalid_live) && (inputs.temp_q8_8 >= config_.warn_thresh_q8_8);

    // 2. Watchdog timer evaluation: exact integer-ns comparison across (last_hb, t]
    // before applying a coincident kick, matching clocked RTL fault_latch behavior.
    const bool interval_expired =
        config_.watchdog_enabled && ((t_ns - last_heartbeat_ns_) >= wdt_timeout_ns_);
    const bool new_wdt_trip = interval_expired && !prev_wdt_expired_;
    if (new_wdt_trip) {
        ++status_.watchdog_timeout_count;
    }
    if (inputs.heartbeat_kick) {
        last_heartbeat_ns_ = t_ns;
        status_.wdt_expired_live = false;
    } else {
        status_.wdt_expired_live = interval_expired;
    }
    prev_wdt_expired_ = status_.wdt_expired_live;

    // 3. Associative multi-slot deadline monitor (mirrors RTL deadline_monitor.sv).
    // Deadlines measure release-to-completion response time. Expired jobs are retained
    // in the slot table with `expired = true` until their matching `task_done` retires them,
    // preventing late completions from evicting unrelated subsequent jobs.
    bool deadline_missed_now = false;
    if (!config_.deadline_monitor_enabled) {
        active_task_slots_.clear();
    } else {
        auto find_oldest_match = [&](std::uint8_t job_id) {
            for (auto it = active_task_slots_.begin(); it != active_task_slots_.end(); ++it) {
                if (it->job_id == job_id) {
                    return it;
                }
            }
            return active_task_slots_.end();
        };

        auto match_it = inputs.task_done ? find_oldest_match(inputs.task_job_id)
                                         : active_task_slots_.end();
        const bool any_match = (match_it != active_task_slots_.end());
        const bool idle_self_complete = inputs.task_start && inputs.task_done && !any_match;

        if (inputs.task_done && !idle_self_complete) {
            if (any_match) {
                if (match_it->expired || (t_ns - match_it->release_ns) > dl_limit_ns_) {
                    deadline_missed_now = true;
                }
                active_task_slots_.erase(match_it);
            } else {
                // Unknown or duplicate completion leaves unrelated active jobs untouched.
                ++unmatched_done_count_;
            }
        }

        for (auto& slot : active_task_slots_) {
            if (!slot.expired && (t_ns - slot.release_ns) > dl_limit_ns_) {
                slot.expired = true;
                deadline_missed_now = true;
            }
        }

        if (inputs.task_start && !idle_self_complete) {
            const bool dup_alive = std::any_of(
                active_task_slots_.begin(),
                active_task_slots_.end(),
                [&](const DeadlineJobSlot& slot) { return slot.job_id == inputs.task_job_id; });
            if (dup_alive) {
                // Reject duplicate active/expired IDs to guarantee 1-to-1 slot identity.
                deadline_missed_now = true;
                ++id_collision_count_;
            } else if (active_task_slots_.size() < kHardwareDeadlineSlots) {
                active_task_slots_.push_back(DeadlineJobSlot{inputs.task_job_id, t_ns, false});
            } else {
                deadline_missed_now = true;
            }
        }
    }
    status_.deadline_missed_live = deadline_missed_now;

    // 4. Sticky fault latching (critical faults latch until cleared AND inactive)
    std::uint16_t live_fault_bits = 0U;
    if (status_.temp_crit_live) {
        live_fault_bits |= FaultFlagBit::kCritOvertemp;
    }
    if (status_.sensor_invalid_live) {
        live_fault_bits |= FaultFlagBit::kSensorInvalid;
    }
    if (status_.wdt_expired_live || (new_wdt_trip && !inputs.clear_faults)) {
        live_fault_bits |= FaultFlagBit::kWdtTimeout;
    }
    if (status_.deadline_missed_live) {
        live_fault_bits |= FaultFlagBit::kDeadlineMiss;
    }
    if (status_.temp_warn_live) {
        live_fault_bits |= FaultFlagBit::kWarnSeen;
    }
    if (inputs.sw_fault_inject) {
        live_fault_bits |= FaultFlagBit::kSwFault;
    }

    if (inputs.clear_faults) {
        // Only bits no longer active can clear; persistent live faults remain latched.
        status_.latched_faults = live_fault_bits;
    } else {
        status_.latched_faults |= live_fault_bits;
    }

    // 5. Strict FSM priority arbitration: FAIL_SAFE > INITIALIZE_SETTLE > WARNING > NORMAL
    const bool any_crit_latched =
        (status_.latched_faults & FaultFlagBit::kCriticalMask) != 0U;

    const std::uint16_t clamped_req = std::min<std::uint16_t>(inputs.requested_duty_per_mille, 1000U);

    if (any_crit_latched) {
        status_.state = SafetyState::FailSafe;
        status_.effective_duty_per_mille = config_.safe_duty_per_mille;
        status_.override_active = true;
    } else if (status_.state == SafetyState::Initialize &&
               (t_ns - init_start_ns_) < init_settle_ns_) {
        status_.state = SafetyState::Initialize;
        status_.effective_duty_per_mille = config_.safe_duty_per_mille;
        status_.override_active = true;
    } else if (status_.temp_warn_live) {
        status_.state = SafetyState::Warning;
        status_.effective_duty_per_mille = clamped_req;
        status_.override_active = false;
    } else {
        status_.state = SafetyState::Normal;
        status_.effective_duty_per_mille = clamped_req;
        status_.override_active = false;
    }

    if (status_.override_active && !prev_override_active_) {
        ++status_.override_activation_count;
    }
    prev_override_active_ = status_.override_active;

    status_.effective_duty_norm = static_cast<double>(status_.effective_duty_per_mille) / 1000.0;
    return status_;
}

std::size_t SafetySupervisorRef::expired_deadline_slots() const noexcept {
    std::size_t cnt = 0U;
    for (const auto& s : active_task_slots_) {
        if (s.expired) {
            ++cnt;
        }
    }
    return cnt;
}

std::int64_t SafetySupervisorRef::next_timeout_ns() const noexcept {
    std::int64_t next_ns = -1;
    const auto update_min = [&](std::int64_t cand) {
        if (cand >= 0 && (next_ns < 0 || cand < next_ns)) {
            next_ns = cand;
        }
    };
    if (status_.state == SafetyState::Initialize && init_settle_ns_ > 0) {
        update_min(init_start_ns_ + init_settle_ns_);
    }
    if (config_.watchdog_enabled && !prev_wdt_expired_) {
        update_min(last_heartbeat_ns_ + wdt_timeout_ns_);
    }
    if (config_.deadline_monitor_enabled) {
        std::int64_t earliest_rel = -1;
        for (const auto& s : active_task_slots_) {
            if (!s.expired && (earliest_rel < 0 || s.release_ns < earliest_rel)) {
                earliest_rel = s.release_ns;
            }
        }
        if (earliest_rel >= 0) {
            update_min(earliest_rel + dl_limit_ns_ + kDefaultTickNs);
        }
    }
    return next_ns;
}

double SafetySupervisorRef::next_timeout_time_s() const noexcept {
    const std::int64_t t_ns = next_timeout_ns();
    if (t_ns < 0) {
        return std::numeric_limits<double>::infinity();
    }
    return static_cast<double>(t_ns) * 1.0e-9;
}

} // namespace chronos::models
