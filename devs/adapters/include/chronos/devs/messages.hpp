#ifndef CHRONOS_DEVS_MESSAGES_HPP
#define CHRONOS_DEVS_MESSAGES_HPP

#include "chronos/models/safety_supervisor_ref.hpp"
#include "chronos/realtime/task_types.hpp"

#include <cstdint>
#include <ostream>
#include <string>

namespace chronos::devs {

struct PlantTemperatureMsg {
    std::int64_t time_ns = 0;
    double temperature_c = 25.0;
    double heat_power_w = 60.0;
    double ambient_temp_c = 25.0;
};

inline std::ostream& operator<<(std::ostream& os, const PlantTemperatureMsg& m) {
    return os << "PlantTemp(t_ns=" << m.time_ns << ",T=" << m.temperature_c
              << ",P=" << m.heat_power_w << ",Tamb=" << m.ambient_temp_c << ")";
}

struct SensorSampleMsg {
    std::int64_t time_ns = 0;
    double temperature_c = 25.0;
    std::int16_t temp_q8_8 = 0x1900;
    bool valid = true;
    std::uint64_t sequence = 0U;
};

inline std::ostream& operator<<(std::ostream& os, const SensorSampleMsg& m) {
    return os << "SensorSample(t_ns=" << m.time_ns << ",T=" << m.temperature_c
              << ",q8_8=" << m.temp_q8_8 << ",valid=" << (m.valid ? 1 : 0)
              << ",seq=" << m.sequence << ")";
}

struct ControlCommandMsg {
    std::int64_t time_ns = 0;
    double duty_norm = 0.0;
    std::uint16_t duty_per_mille = 0U;
    double setpoint_c = 35.0;
    bool healthy = true;
};

inline std::ostream& operator<<(std::ostream& os, const ControlCommandMsg& m) {
    return os << "CtrlCmd(t_ns=" << m.time_ns << ",u=" << m.duty_norm
              << ",pm=" << m.duty_per_mille << ",sp=" << m.setpoint_c
              << ",ok=" << (m.healthy ? 1 : 0) << ")";
}

struct HeartbeatMsg {
    std::int64_t time_ns = 0;
    std::uint64_t sequence = 0U;
    bool task_start = false;
    bool task_done = false;
    bool heartbeat_kick = true;
    std::uint64_t event_order = 0U;
};

struct TaskLifecycleMsg {
    std::int64_t time_ns = 0;
    std::uint32_t task_id = 0U;
    std::string task_name;
    std::uint64_t job_seq = 0U;
    realtime::TaskEventKind kind = realtime::TaskEventKind::TaskRelease;
    std::int64_t absolute_deadline_ns = 0;
    std::int64_t response_time_ns = 0;
    bool deadline_missed = false;
};

inline std::ostream& operator<<(std::ostream& os, const TaskLifecycleMsg& m) {
    return os << "TaskEvent(t_ns=" << m.time_ns << ",tid=" << m.task_id
              << ",kind=" << static_cast<int>(m.kind)
              << ",miss=" << (m.deadline_missed ? 1 : 0) << ")";
}

inline std::ostream& operator<<(std::ostream& os, const HeartbeatMsg& m) {
    return os << "Heartbeat(t_ns=" << m.time_ns << ",seq=" << m.sequence
              << ",start=" << (m.task_start ? 1 : 0) << ",done=" << (m.task_done ? 1 : 0) << ")";
}

struct ActuatorCommandMsg {
    std::int64_t time_ns = 0;
    std::uint16_t effective_duty_per_mille = 0U;
    double effective_duty_norm = 0.0;
    models::SafetyState safety_state = models::SafetyState::Initialize;
    std::uint16_t latched_faults = 0U;
    bool override_active = false;
};

inline std::ostream& operator<<(std::ostream& os, const ActuatorCommandMsg& m) {
    return os << "ActCmd(t_ns=" << m.time_ns << ",u=" << m.effective_duty_norm
              << ",state=" << models::to_string(m.safety_state)
              << ",faults=0x" << std::hex << m.latched_faults << std::dec
              << ",ovr=" << (m.override_active ? 1 : 0) << ")";
}

struct PlantActuationMsg {
    std::int64_t time_ns = 0;
    double effective_duty = 0.0;
    bool safety_override = false;
};

inline std::ostream& operator<<(std::ostream& os, const PlantActuationMsg& m) {
    return os << "PlantAct(t_ns=" << m.time_ns << ",u=" << m.effective_duty
              << ",ovr=" << (m.safety_override ? 1 : 0) << ")";
}

struct ThermalDisturbanceMsg {
    std::int64_t time_ns = 0;
    bool has_heat = false;
    double heat_power_w = 60.0;
    bool has_ambient = false;
    double ambient_temp_c = 25.0;
};

inline std::ostream& operator<<(std::ostream& os, const ThermalDisturbanceMsg& m) {
    return os << "ThermalDist(t_ns=" << m.time_ns << ",hasP=" << m.has_heat
              << ",P=" << m.heat_power_w << ",hasAmb=" << m.has_ambient
              << ",Tamb=" << m.ambient_temp_c << ")";
}

enum class FaultTarget : std::uint8_t {
    Sensor = 0U,
    Plant = 1U,
    Network = 2U,
    Controller = 3U,
    SafetySupervisor = 4U
};

enum class FaultAction : std::uint8_t {
    SensorHealthy = 0U,
    SensorDisconnect = 1U,
    SensorFreeze = 2U,
    SensorOutOfRange = 3U,
    SensorBias = 4U,
    NetworkDropAll = 5U,
    NetworkRestore = 6U,
    NetworkExtraDelayNs = 7U,
    ControllerFreeze = 8U,
    ControllerMissHeartbeat = 9U,
    ControllerRestore = 10U,
    SafetySwFault = 11U,
    SafetyClearFaults = 12U,
    SafetySoftReset = 13U,
    ControllerDeadlineMiss = 14U,
    NetworkJitterNs = 15U,
    NetworkDropProb = 16U,
    ControllerComputeDelayMs = 17U
};

struct FaultCommandMsg {
    std::int64_t time_ns = 0;
    std::uint32_t fault_id = 0U;
    FaultTarget target = FaultTarget::Sensor;
    FaultAction action = FaultAction::SensorHealthy;
    double param = 0.0;
};

inline std::ostream& operator<<(std::ostream& os, const FaultCommandMsg& m) {
    return os << "FaultCmd(id=" << m.fault_id << ",t_ns=" << m.time_ns
              << ",target=" << static_cast<int>(m.target)
              << ",action=" << static_cast<int>(m.action) << ",param=" << m.param << ")";
}

struct ExperimentCtrlMsg {
    std::int64_t time_ns = 0;
    bool has_setpoint = false;
    double setpoint_c = 35.0;
    bool clear_faults = false;
    bool soft_reset = false;
};

inline std::ostream& operator<<(std::ostream& os, const ExperimentCtrlMsg& m) {
    return os << "ExpCtrl(t_ns=" << m.time_ns << ",hasSp=" << m.has_setpoint
              << ",sp=" << m.setpoint_c << ",clr=" << m.clear_faults
              << ",rst=" << m.soft_reset << ")";
}

struct TelemetryLogMsg {
    std::int64_t time_ns = 0;
    std::string source;
    double temperature_c = 0.0;
    double setpoint_c = 35.0;
    double requested_duty = 0.0;
    double effective_duty = 0.0;
    models::SafetyState safety_state = models::SafetyState::Initialize;
    std::uint16_t fault_flags = 0U;
    bool override_active = false;
};

inline std::ostream& operator<<(std::ostream& os, const TelemetryLogMsg& m) {
    return os << "Telemetry(t_ns=" << m.time_ns << ",src=" << m.source
              << ",T=" << m.temperature_c << ",u_eff=" << m.effective_duty
              << ",state=" << models::to_string(m.safety_state) << ")";
}

} // namespace chronos::devs

#endif // CHRONOS_DEVS_MESSAGES_HPP
