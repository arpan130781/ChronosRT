#include "chronos/core/simulation_clock.hpp"

#include <cmath>
#include <limits>
#include <string>

namespace chronos::core {

SimTimeNs us_to_ns(std::int64_t microseconds) {
    if (microseconds < 0 ||
        microseconds > std::numeric_limits<SimTimeNs>::max() / kNsPerMicrosecond) {
        throw InvalidTimestampException("microseconds out of valid non-negative SimTimeNs range");
    }
    return microseconds * kNsPerMicrosecond;
}

SimTimeNs ms_to_ns(std::int64_t milliseconds) {
    if (milliseconds < 0 ||
        milliseconds > std::numeric_limits<SimTimeNs>::max() / kNsPerMillisecond) {
        throw InvalidTimestampException("milliseconds out of valid non-negative SimTimeNs range");
    }
    return milliseconds * kNsPerMillisecond;
}

SimTimeNs seconds_to_ns(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0.0) {
        throw InvalidTimestampException("seconds must be finite and non-negative");
    }
    const double scaled = seconds * static_cast<double>(kNsPerSecond);
    if (scaled >= static_cast<double>(std::numeric_limits<SimTimeNs>::max())) {
        throw InvalidTimestampException("seconds exceeds SimTimeNs representable maximum");
    }
    return static_cast<SimTimeNs>(std::llround(scaled));
}

SimulationClock::SimulationClock(SimTimeNs initial_time_ns) {
    reset(initial_time_ns);
}

void SimulationClock::advance_to(SimTimeNs target_ns) {
    if (target_ns < 0) {
        throw InvalidTimestampException("target_ns must be non-negative");
    }
    if (target_ns < current_ns_) {
        throw InvalidTimestampException("cannot move simulation clock backwards from " +
                                        std::to_string(current_ns_) + " to " +
                                        std::to_string(target_ns));
    }
    current_ns_ = target_ns;
}

void SimulationClock::reset(SimTimeNs start_ns) {
    if (start_ns < 0) {
        throw InvalidTimestampException("initial simulation clock time must be non-negative");
    }
    current_ns_ = start_ns;
}

} // namespace chronos::core
