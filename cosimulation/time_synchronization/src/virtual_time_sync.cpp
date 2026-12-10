#include "chronos/cosim/virtual_time_sync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::cosim {

namespace {
constexpr std::uint64_t kNsPerSecond = 1'000'000'000ULL;
} // namespace

VirtualTimeSync::VirtualTimeSync(TimeSyncConfig cfg) : config_(cfg) {
    validate_config(config_);
    reset();
}

void VirtualTimeSync::validate_config(const TimeSyncConfig& cfg) {
    if (cfg.clk_freq_hz == 0ULL) {
        throw std::invalid_argument("clk_freq_hz must be non-zero");
    }
    if (cfg.tick_ce_div == 0U) {
        throw std::invalid_argument("tick_ce_div must be non-zero");
    }
}

void VirtualTimeSync::reset() noexcept {
    stats_ = TimeSyncStats{};
}

std::uint64_t VirtualTimeSync::cycles_for_ns(std::int64_t t_ns) const {
    if (t_ns < 0) {
        throw std::invalid_argument("t_ns must be non-negative");
    }
    const unsigned __int128 num =
        static_cast<unsigned __int128>(static_cast<std::uint64_t>(t_ns)) *
        static_cast<unsigned __int128>(config_.clk_freq_hz);
    return static_cast<std::uint64_t>(num / kNsPerSecond);
}

std::int64_t VirtualTimeSync::ns_for_cycles(std::uint64_t cycles) const noexcept {
    const unsigned __int128 num =
        static_cast<unsigned __int128>(cycles) * static_cast<unsigned __int128>(kNsPerSecond);
    return static_cast<std::int64_t>(num / config_.clk_freq_hz);
}

std::int64_t VirtualTimeSync::tick_period_ns() const noexcept {
    const unsigned __int128 num =
        static_cast<unsigned __int128>(config_.tick_ce_div) * static_cast<unsigned __int128>(kNsPerSecond);
    return static_cast<std::int64_t>(num / config_.clk_freq_hz);
}

double VirtualTimeSync::clk_period_ns_exact() const noexcept {
    return 1.0e9 / static_cast<double>(config_.clk_freq_hz);
}

std::uint16_t VirtualTimeSync::seconds_to_ticks(double duration_s) const {
    if (!std::isfinite(duration_s) || duration_s < 0.0) {
        throw std::invalid_argument("duration_s must be finite and non-negative");
    }
    if (duration_s == 0.0) {
        return 0U;
    }
    const double tick_hz = static_cast<double>(config_.clk_freq_hz) /
                           static_cast<double>(config_.tick_ce_div);
    const double raw_ticks = std::round(duration_s * tick_hz);
    const auto clamped = std::clamp<double>(raw_ticks, 1.0, static_cast<double>(std::numeric_limits<std::uint16_t>::max()));
    return static_cast<std::uint16_t>(clamped);
}

std::uint64_t VirtualTimeSync::plan_cycles_to_ns(std::int64_t target_ns) {
    if (target_ns < stats_.virtual_time_ns) {
        throw std::invalid_argument("target_ns must not move backward relative to virtual_time_ns");
    }
    const std::uint64_t target_cycles = cycles_for_ns(target_ns);
    if (target_cycles <= stats_.total_cycles) {
        return 0ULL;
    }
    return target_cycles - stats_.total_cycles;
}

void VirtualTimeSync::record_rtl_cycles(std::uint64_t executed_cycles) noexcept {
    stats_.total_cycles += executed_cycles;
    stats_.rtl_time_ns = ns_for_cycles(stats_.total_cycles);
}

void VirtualTimeSync::commit_cycles(std::uint64_t executed_cycles, std::int64_t event_time_ns) noexcept {
    stats_.total_cycles += executed_cycles;
    stats_.virtual_time_ns = std::max(stats_.virtual_time_ns, event_time_ns);
    stats_.rtl_time_ns = ns_for_cycles(stats_.total_cycles);
    const std::int64_t err = std::abs(stats_.virtual_time_ns - stats_.rtl_time_ns);
    stats_.max_alignment_error_ns = std::max(stats_.max_alignment_error_ns, err);
    ++stats_.event_transitions;
}

} // namespace chronos::cosim
