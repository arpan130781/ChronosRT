#ifndef CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP
#define CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP

#include "chronos/devs/atomic/communication_network_devs.hpp"
#include "chronos/devs/atomic/controller_devs.hpp"
#include "chronos/devs/atomic/cooling_actuator_devs.hpp"
#include "chronos/devs/atomic/experiment_controller_devs.hpp"
#include "chronos/devs/atomic/fault_injector_devs.hpp"
#include "chronos/devs/atomic/live_control_devs.hpp"
#include "chronos/devs/atomic/logger_devs.hpp"
#include "chronos/devs/atomic/safety_supervisor_devs.hpp"
#include "chronos/devs/atomic/temperature_sensor_devs.hpp"
#include "chronos/devs/atomic/thermal_plant_devs.hpp"

#include <cadmium/core/modeling/coupled.hpp>

#include <memory>
#include <string>
#include <vector>

namespace chronos::devs {

/**
 * @brief Coupled subsystem combining ThermalPlant, TemperatureSensor, and CoolingActuator.
 */
class PlantLoopCoupled : public cadmium::Coupled {
  public:
    cadmium::Port<ActuatorCommandMsg> in_actuator_cmd;
    cadmium::Port<ThermalDisturbanceMsg> in_disturbance;
    cadmium::Port<FaultCommandMsg> in_sensor_fault;
    cadmium::Port<SensorSampleMsg> out_sensor_reading;
    cadmium::Port<PlantTemperatureMsg> out_plant_temp;

    std::shared_ptr<ThermalPlantDevs> plant;
    std::shared_ptr<TemperatureSensorDevs> sensor;
    std::shared_ptr<CoolingActuatorDevs> actuator;

    PlantLoopCoupled(const std::string& id,
                     models::ThermalParameters plant_params,
                     core::SimTimeNs plant_report_period_ns,
                     models::SensorParameters sensor_params,
                     models::ActuatorParameters actuator_params,
                     const std::string& prefix = {})
        : cadmium::Coupled(id) {
        in_actuator_cmd = addInPort<ActuatorCommandMsg>("in_actuator_cmd");
        in_disturbance = addInPort<ThermalDisturbanceMsg>("in_disturbance");
        in_sensor_fault = addInPort<FaultCommandMsg>("in_sensor_fault");
        out_sensor_reading = addOutPort<SensorSampleMsg>("out_sensor_reading");
        out_plant_temp = addOutPort<PlantTemperatureMsg>("out_plant_temp");

        plant = addComponent<ThermalPlantDevs>(prefix + "thermal_plant", plant_params, plant_report_period_ns);
        sensor = addComponent<TemperatureSensorDevs>(prefix + "temperature_sensor", sensor_params);
        actuator = addComponent<CoolingActuatorDevs>(prefix + "cooling_actuator", actuator_params);

        // External Input Couplings (EIC)
        addCoupling(in_actuator_cmd, actuator->in_command);
        addCoupling(in_disturbance, plant->in_disturbance);
        addCoupling(in_sensor_fault, sensor->in_fault);

        // Internal Couplings (IC)
        addCoupling(plant->out_temperature, sensor->in_plant_temp);
        addCoupling(actuator->out_plant_actuation, plant->in_actuator);

        // External Output Couplings (EOC)
        addCoupling(sensor->out_reading, out_sensor_reading);
        addCoupling(plant->out_temperature, out_plant_temp);
    }
};

/**
 * @brief Coupled subsystem pairing the software Controller with the SafetySupervisor.
 */
class ControlSafetyCoupled : public cadmium::Coupled {
  public:
    cadmium::Port<SensorSampleMsg> in_sensor;
    cadmium::Port<ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<FaultCommandMsg> in_controller_fault;
    cadmium::Port<FaultCommandMsg> in_safety_fault;
    cadmium::Port<ActuatorCommandMsg> out_actuator_cmd;
    cadmium::Port<TelemetryLogMsg> out_telemetry;

    std::shared_ptr<ControllerDevs> controller;
    std::shared_ptr<SafetySupervisorDevs> safety;

    ControlSafetyCoupled(const std::string& id,
                         const ControllerDevsConfig& ctrl_cfg,
                         const models::SafetyConfig& safety_cfg,
                         const std::string& prefix = {})
        : cadmium::Coupled(id) {
        in_sensor = addInPort<SensorSampleMsg>("in_sensor");
        in_ctrl = addInPort<ExperimentCtrlMsg>("in_ctrl");
        in_controller_fault = addInPort<FaultCommandMsg>("in_controller_fault");
        in_safety_fault = addInPort<FaultCommandMsg>("in_safety_fault");
        out_actuator_cmd = addOutPort<ActuatorCommandMsg>("out_actuator_cmd");
        out_telemetry = addOutPort<TelemetryLogMsg>("out_telemetry");

        controller = addComponent<ControllerDevs>(prefix + "controller", ctrl_cfg);
        safety = addComponent<SafetySupervisorDevs>(prefix + "safety_supervisor", safety_cfg);

        // EIC
        addCoupling(in_sensor, controller->in_sensor);
        addCoupling(in_sensor, safety->in_sensor);
        addCoupling(in_ctrl, controller->in_ctrl);
        addCoupling(in_ctrl, safety->in_ctrl);
        addCoupling(in_controller_fault, controller->in_fault);
        addCoupling(in_safety_fault, safety->in_fault);

        // IC
        addCoupling(controller->out_command, safety->in_command);
        addCoupling(controller->out_heartbeat, safety->in_heartbeat);

        // EOC
        addCoupling(safety->out_actuator, out_actuator_cmd);
        addCoupling(safety->out_telemetry, out_telemetry);
    }
};

struct ChronosDevsConfig {
    models::ThermalParameters plant_params{};
    core::SimTimeNs sample_period_ns = core::ms_to_ns(50);
    models::SensorParameters sensor_params{};
    models::ActuatorParameters actuator_params{};
    NetworkConfig network_config{};
    ControllerDevsConfig controller_config{};
    models::SafetyConfig safety_config{};
    std::vector<ScheduledFaultItem> faults{};
    std::vector<ExperimentCtrlMsg> experiment_commands{};
    std::shared_ptr<LiveCommandMailbox> live_mailbox = nullptr;
    core::SimTimeNs live_poll_period_ns = core::ms_to_ns(50);
    std::size_t max_log_records = 500'000U;
    std::string component_id_prefix{};
};

/**
 * @brief Top-level hierarchical Cadmium PDEVS system integrating all 9 atomic models.
 */
class ChronosDevsSystem : public cadmium::Coupled {
  public:
    std::shared_ptr<PlantLoopCoupled> plant_loop;
    std::shared_ptr<CommunicationNetworkDevs<SensorSampleMsg>> sensor_network;
    std::shared_ptr<ControlSafetyCoupled> control_safety;
    std::shared_ptr<FaultInjectorDevs> fault_injector;
    std::shared_ptr<ExperimentControllerDevs> experiment_controller;
    std::shared_ptr<LoggerDevs> logger;
    std::shared_ptr<LiveControlDevs> live_control;

    ChronosDevsSystem(const std::string& id, const ChronosDevsConfig& cfg) : cadmium::Coupled(id) {
        const std::string& pfx = cfg.component_id_prefix;
        plant_loop = addComponent<PlantLoopCoupled>(pfx + "plant_loop",
                                                    cfg.plant_params,
                                                    cfg.sample_period_ns,
                                                    cfg.sensor_params,
                                                    cfg.actuator_params,
                                                    pfx);
        sensor_network = addComponent<CommunicationNetworkDevs<SensorSampleMsg>>(
            pfx + "communication_network", cfg.network_config);
        auto effective_ctrl_cfg = cfg.controller_config;
        effective_ctrl_cfg.deadline_limit_ns = core::seconds_to_ns(cfg.safety_config.deadline_limit_s);
        control_safety = addComponent<ControlSafetyCoupled>(
            pfx + "control_safety", effective_ctrl_cfg, cfg.safety_config, pfx);
        fault_injector = addComponent<FaultInjectorDevs>(pfx + "fault_injector", cfg.faults);
        experiment_controller = addComponent<ExperimentControllerDevs>(
            pfx + "experiment_controller", cfg.experiment_commands);
        logger = addComponent<LoggerDevs>(pfx + "logger", cfg.max_log_records);

        // Primary closed-loop Internal Couplings (IC)
        addCoupling(plant_loop->out_sensor_reading, sensor_network->in_msg);
        addCoupling(sensor_network->out_msg, control_safety->in_sensor);
        addCoupling(control_safety->out_actuator_cmd, plant_loop->in_actuator_cmd);

        // Fault injection & experiment orchestration couplings
        addCoupling(fault_injector->out_sensor_fault, plant_loop->in_sensor_fault);
        addCoupling(fault_injector->out_plant_disturbance, plant_loop->in_disturbance);
        addCoupling(fault_injector->out_network_fault, sensor_network->in_fault);
        addCoupling(fault_injector->out_controller_fault, control_safety->in_controller_fault);
        addCoupling(fault_injector->out_safety_fault, control_safety->in_safety_fault);
        addCoupling(experiment_controller->out_ctrl, control_safety->in_ctrl);

        // Passive logging couplings
        addCoupling(control_safety->out_telemetry, logger->in_telemetry);
        addCoupling(plant_loop->out_plant_temp, logger->in_plant_temp);

        if (cfg.live_mailbox != nullptr) {
            live_control = addComponent<LiveControlDevs>(
                pfx + "live_control", cfg.live_mailbox, cfg.live_poll_period_ns);
            addCoupling(live_control->out_sensor_fault, plant_loop->in_sensor_fault);
            addCoupling(live_control->out_plant_disturbance, plant_loop->in_disturbance);
            addCoupling(live_control->out_network_fault, sensor_network->in_fault);
            addCoupling(live_control->out_controller_fault, control_safety->in_controller_fault);
            addCoupling(live_control->out_safety_fault, control_safety->in_safety_fault);
            addCoupling(live_control->out_ctrl, control_safety->in_ctrl);
        }
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP
