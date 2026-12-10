#ifndef CHRONOS_CORE_SIMULATION_CLOCK_HPP
#define CHRONOS_CORE_SIMULATION_CLOCK_HPP

#include <cstdint>
#include <stdexcept>

namespace chronos::core {

/// Authoritative virtual simulation time in integer nanoseconds.
using SimTimeNs = std::int64_t;

/// Explicit conversions between physical units and integer nanosecond ticks.
constexpr SimTimeNs kNsPerMicrosecond = 1'000LL;
constexpr SimTimeNs kNsPerMillisecond = 1'000'000LL;
constexpr SimTimeNs kNsPerSecond = 1'000'000'000LL;

[[nodiscard]] SimTimeNs us_to_ns(std::int64_t microseconds);
[[nodiscard]] SimTimeNs ms_to_ns(std::int64_t milliseconds);
[[nodiscard]] SimTimeNs seconds_to_ns(double seconds);
[[nodiscard]] constexpr double ns_to_seconds(SimTimeNs time_ns) noexcept {
    return static_cast<double>(time_ns) / static_cast<double>(kNsPerSecond);
}

/**
 * @brief Exception thrown when invalid or non-monotonic timestamps are supplied.
 */
class InvalidTimestampException : public std::invalid_argument {
  public:
    using std::invalid_argument::invalid_argument;
};

/**
 * @brief Non-decreasing integer-nanosecond simulation clock.
 */
class SimulationClock {
  public:
    explicit SimulationClock(SimTimeNs initial_time_ns = 0);

    [[nodiscard]] SimTimeNs now_ns() const noexcept { return current_ns_; }
    [[nodiscard]] double now_seconds() const noexcept { return ns_to_seconds(current_ns_); }

    /// Advance monotonically to target_ns; throws InvalidTimestampException if target_ns < now.
    void advance_to(SimTimeNs target_ns);

    /// Reset clock back to start_ns >= 0 (used only when resetting a simulation run).
    void reset(SimTimeNs start_ns = 0);

  private:
    SimTimeNs current_ns_ = 0;
};

} // namespace chronos::core

#endif // CHRONOS_CORE_SIMULATION_CLOCK_HPP
