#include "chronos/realtime/task_types.hpp"

namespace chronos::realtime {

std::vector<TaskSpec> make_baseline_thermal_taskset() {
    using core::ms_to_ns;
    using core::us_to_ns;
    return {
        TaskSpec{1U, "SafetyMonitoring", ms_to_ns(5), us_to_ns(500), ms_to_ns(5), 0, 0},
        TaskSpec{2U, "CommProcessing", ms_to_ns(10), ms_to_ns(1), ms_to_ns(10), 0, 0},
        TaskSpec{3U, "TempSampling", ms_to_ns(20), ms_to_ns(1), ms_to_ns(20), 0, 0},
        TaskSpec{4U, "ControlCompute", ms_to_ns(50), ms_to_ns(3), ms_to_ns(50), 0, 0},
        TaskSpec{5U, "Telemetry", ms_to_ns(100), ms_to_ns(5), ms_to_ns(100), 0, 0},
        TaskSpec{6U, "Logging", ms_to_ns(500), ms_to_ns(10), ms_to_ns(500), 0, 0},
    };
}

} // namespace chronos::realtime
