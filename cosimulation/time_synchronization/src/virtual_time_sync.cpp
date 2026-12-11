#include "chronos/cosim/virtual_time_sync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::cosim {

namespace {
constexpr std::uint64_t kNsPerSecond = 1'000'000'000ULL;

// Portable ISO C++17 unsigned 128-bit accumulator replacing non-standard __int128.
struct Uint128 {
    std::uint64_t hi = 0U;
    std::uint64_t lo = 0U;
};

[[nodiscard]] Uint128 mul_u64(std::uint64_t a, std::uint64_t b) noexcept {
    const std::uint64_t a_lo = a & 0xFFFFFFFFULL;
    const std::uint64_t a_hi = a >> 32U;
    const std::uint64_t b_lo = b & 0xFFFFFFFFULL;
    const std::uint64_t b_hi = b >> 32U;

    const std::uint64_t p0 = a_lo * b_lo;
    const std::uint64_t p1 = a_lo * b_hi;
    const std::uint64_t p2 = a_hi * b_lo;
    const std::uint64_t p3 = a_hi * b_hi;

    const std::uint64_t mid = (p0 >> 32U) + (p1 & 0xFFFFFFFFULL) + (p2 & 0xFFFFFFFFULL);
    const std::uint64_t lo = (p0 & 0xFFFFFFFFULL) | ((mid & 0xFFFFFFFFULL) << 32U);
    const std::uint64_t hi = p3 + (p1 >> 32U) + (p2 >> 32U) + (mid >> 32U);
    return Uint128{hi, lo};
}

[[nodiscard]] std::optional<std::uint64_t> try_mul_div_u64(std::uint64_t a,
                                                       std::uint64_t b,
                                                       std::uint64_t denom) noexcept {
    if (denom == 0ULL) {
        return std::nullopt;
    }
    const Uint128 num = mul_u64(a, b);
    if (num.hi >= denom) {
        return std::nullopt;
    }
    if (num.hi == 0ULL) {
        return num.lo / denom;
    }

    std::uint64_t rem = num.hi;
    std::uint64_t quotient = 0ULL;
    for (int bit_idx = 63; bit_idx >= 0; --bit_idx) {
        const bool msb_set = (rem >> 63U) != 0ULL;
        const std::uint64_t next_bit = (num.lo >> static_cast<unsigned>(bit_idx)) & 1ULL;
        const std::uint64_t shifted = (rem << 1U) | next_bit;
        if (msb_set || shifted >= denom) {
            rem = shifted - denom;
            quotient |= (1ULL << static_cast<unsigned>(bit_idx));
        } else {
            rem = shifted;
        }
    }
    return quotient;
}

[[nodiscard]] std::uint64_t mul_div_u64(std::uint64_t a,
                                        std::uint64_t b,
                                        std::uint64_t denom) {
    if (denom == 0ULL) {
        throw std::invalid_argument("division by zero in rational clock conversion");
    }
    const auto q = try_mul_div_u64(a, b, denom);
    if (!q.has_value()) {
        throw std::overflow_error("64-bit integer overflow in rational clock conversion");
    }
    return *q;
}

[[nodiscard]] std::int64_t checked_u64_to_i64(std::uint64_t value) {
    constexpr auto kMaxI64 = static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
    if (value > kMaxI64) {
        throw std::overflow_error("nanosecond timestamp exceeds signed 64-bit range");
    }
    return static_cast<std::int64_t>(value);
}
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
    return mul_div_u64(static_cast<std::uint64_t>(t_ns), config_.clk_freq_hz, kNsPerSecond);
}

std::int64_t VirtualTimeSync::ns_for_cycles(std::uint64_t cycles) const {
    return checked_u64_to_i64(mul_div_u64(cycles, kNsPerSecond, config_.clk_freq_hz));
}

std::int64_t VirtualTimeSync::tick_period_ns() const noexcept {
    const auto q = try_mul_div_u64(
        static_cast<std::uint64_t>(config_.tick_ce_div), kNsPerSecond, config_.clk_freq_hz);
    constexpr auto kMaxI64 = static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
    if (!q.has_value() || *q > kMaxI64) {
        return std::numeric_limits<std::int64_t>::max();
    }
    return static_cast<std::int64_t>(*q);
}

double VirtualTimeSync::clk_period_ns_exact() const noexcept {
    return 1.0e9 / static_cast<double>(config_.clk_freq_hz);
}

std::optional<std::uint16_t> VirtualTimeSync::try_seconds_to_ticks(
    double duration_s, bool allow_zero) const noexcept {
    if (!std::isfinite(duration_s) || duration_s < 0.0) {
        return std::nullopt;
    }
    if (duration_s == 0.0) {
        return allow_zero ? std::optional<std::uint16_t>{0U} : std::nullopt;
    }
    const double tick_hz = static_cast<double>(config_.clk_freq_hz) /
                           static_cast<double>(config_.tick_ce_div);
    const double scaled = duration_s * tick_hz;
    if (!std::isfinite(scaled) ||
        scaled > static_cast<double>(std::numeric_limits<std::uint16_t>::max()) + 0.5) {
        return std::nullopt;
    }
    const long long raw_ticks = std::llround(scaled);
    if (raw_ticks < 0 || raw_ticks > static_cast<long long>(std::numeric_limits<std::uint16_t>::max())) {
        return std::nullopt;
    }
    if (!allow_zero && raw_ticks == 0LL) {
        return std::nullopt;
    }
    return static_cast<std::uint16_t>(raw_ticks);
}

std::uint16_t VirtualTimeSync::seconds_to_ticks(double duration_s, bool allow_zero) const {
    if (!std::isfinite(duration_s) || duration_s < 0.0) {
        throw std::invalid_argument("duration_s must be finite and non-negative");
    }
    const auto ticks = try_seconds_to_ticks(duration_s, allow_zero);
    if (!ticks.has_value()) {
        throw std::out_of_range("duration_s is outside representable 16-bit RTL tick range");
    }
    return *ticks;
}

double VirtualTimeSync::min_representable_timeout_s(bool allow_zero) const noexcept {
    if (allow_zero) {
        return 0.0;
    }
    return static_cast<double>(config_.tick_ce_div) / static_cast<double>(config_.clk_freq_hz);
}

double VirtualTimeSync::max_representable_timeout_s() const noexcept {
    return (static_cast<double>(std::numeric_limits<std::uint16_t>::max()) *
            static_cast<double>(config_.tick_ce_div)) /
           static_cast<double>(config_.clk_freq_hz);
}

std::uint64_t VirtualTimeSync::plan_cycles_to_ns(std::int64_t target_ns) const {
    if (target_ns < 0) {
        throw std::invalid_argument("target_ns must be non-negative");
    }
    const std::uint64_t target_cycles = cycles_for_ns(target_ns);
    if (target_cycles <= stats_.total_cycles) {
        return 0ULL;
    }
    return target_cycles - stats_.total_cycles;
}

void VirtualTimeSync::record_rtl_cycles(std::uint64_t executed_cycles) {
    if (executed_cycles > std::numeric_limits<std::uint64_t>::max() - stats_.total_cycles) {
        throw std::overflow_error("RTL cycle counter overflow");
    }
    stats_.total_cycles += executed_cycles;
    stats_.rtl_time_ns = ns_for_cycles(stats_.total_cycles);
}

void VirtualTimeSync::commit_transaction(std::int64_t arrival_time_ns) {
    if (arrival_time_ns < 0) {
        throw std::invalid_argument("arrival_time_ns must be non-negative");
    }
    stats_.rtl_time_ns = ns_for_cycles(stats_.total_cycles);
    stats_.virtual_time_ns = std::max(stats_.virtual_time_ns, stats_.rtl_time_ns);
    const std::int64_t skew = std::abs(stats_.rtl_time_ns - arrival_time_ns);
    stats_.max_alignment_error_ns = std::max(stats_.max_alignment_error_ns, skew);
    ++stats_.event_transitions;
}

} // namespace chronos::cosim
