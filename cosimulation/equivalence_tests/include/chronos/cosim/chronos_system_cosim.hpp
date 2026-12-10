#ifndef CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP
#define CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP

#include "chronos/cosim/safety_supervisor_rtl_devs.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/modeling/coupled.hpp>

#include <memory>
#include <string>

namespace chronos::cosim {

/**
 * @brief Coupled control + RTL safety subsystem swapping SafetySupervisorRtlDevs in place of SafetySupervisorDevs.
 */
class ControlSafetyRtlCoupled : public cadmium::Coupled {
  public:
    cadmium::Port<devs::SensorSampleMsg> in_sensor;
    cadmium::Port<devs::ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<devs::FaultCommandMsg> in_controller_fault;
    cadmium::Port<devs::FaultCommandMsg> in_safety_fault;
    cadmium::Port<devs::ActuatorCommandMsg> out_actuator_cmd;
    cadmium::Port<devs::TelemetryLogMsg> out_telemetry;

    std::shared_ptr<devs::ControllerDevs> controller;
    std::shared_ptr<SafetySupervisorRtlDevs> safety_rtl;

    ControlSafetyRtlCoupled(const std::string& id,
                            const devs::ControllerDevsConfig& ctrl_cfg,
                            const CoSimConfig& cosim_cfg)
        : cadmium::Coupled(id) {
        in_sensor = addInPort<devs::SensorSampleMsg>("in_sensor");
        in_ctrl = addInPort<devs::ExperimentCtrlMsg>("in_ctrl");
        in_controller_fault = addInPort<devs::FaultCommandMsg>("in_controller_fault");
        in_safety_fault = addInPort<devs::FaultCommandMsg>("in_safety_fault");
        out_actuator_cmd = addOutPort<devs::ActuatorCommandMsg>("out_actuator_cmd");
        out_telemetry = addOutPort<devs::TelemetryLogMsg>("out_telemetry");

        controller = addComponent<devs::ControllerDevs>("controller", ctrl_cfg);
        safety_rtl = addComponent<SafetySupervisorRtlDevs>("safety_supervisor_rtl", cosim_cfg);

        addCoupling(in_sensor, controller->in_sensor);
        addCoupling(in_sensor, safety_rtl->in_sensor);
        addCoupling(in_ctrl, controller->in_ctrl);
        addCoupling(in_ctrl, safety_rtl->in_ctrl);
        addCoupling(in_controller_fault, controller->in_fault);
        addCoupling(in_safety_fault, safety_rtl->in_fault);

        addCoupling(controller->out_command, safety_rtl->in_command);
        addCoupling(controller->out_heartbeat, safety_rtl->in_heartbeat);

        addCoupling(safety_rtl->out_actuator, out_actuator_cmd);
        addCoupling(safety_rtl->out_telemetry, out_telemetry);
    }
};

/**
 * @brief Closed-loop Cadmium PDEVS system coupled to Verilator RTL Safety Supervisor (Level 6).
 */
class ChronosDevsRtlSystem : public cadmium::Coupled {
  public:
    std::shared_ptr<devs::PlantLoopCoupled> plant_loop;
    std::shared_ptr<devs::CommunicationNetworkDevs<devs::SensorSampleMsg>> sensor_network;
    std::shared_ptr<ControlSafetyRtlCoupled> control_safety;
    std::shared_ptr<devs::FaultInjectorDevs> fault_injector;
    std::shared_ptr<devs::ExperimentControllerDevs> experiment_controller;
    std::shared_ptr<devs::LoggerDevs> logger;

    ChronosDevsRtlSystem(const std::string& id,
                         const devs::ChronosDevsConfig& cfg,
                         CoSimConfig cosim_cfg)
        : cadmium::Coupled(id) {
        cosim_cfg.safety_config = cfg.safety_config;

        plant_loop = addComponent<devs::PlantLoopCoupled>("plant_loop",
                                                          cfg.plant_params,
                                                          cfg.sample_period_ns,
                                                          cfg.sensor_params,
                                                          cfg.actuator_params);
        sensor_network = addComponent<devs::CommunicationNetworkDevs<devs::SensorSampleMsg>>(
            "communication_network", cfg.network_config);
        control_safety = addComponent<ControlSafetyRtlCoupled>(
            "control_safety", cfg.controller_config, cosim_cfg);
        fault_injector = addComponent<devs::FaultInjectorDevs>("fault_injector", cfg.faults);
        experiment_controller =
            addComponent<devs::ExperimentControllerDevs>("experiment_controller", cfg.experiment_commands);
        logger = addComponent<devs::LoggerDevs>("logger");

        addCoupling(plant_loop->out_sensor_reading, sensor_network->in_msg);
        addCoupling(sensor_network->out_msg, control_safety->in_sensor);
        addCoupling(control_safety->out_actuator_cmd, plant_loop->in_actuator_cmd);

        addCoupling(fault_injector->out_sensor_fault, plant_loop->in_sensor_fault);
        addCoupling(fault_injector->out_plant_disturbance, plant_loop->in_disturbance);
        addCoupling(fault_injector->out_network_fault, sensor_network->in_fault);
        addCoupling(fault_injector->out_controller_fault, control_safety->in_controller_fault);
        addCoupling(fault_injector->out_safety_fault, control_safety->in_safety_fault);
        addCoupling(experiment_controller->out_ctrl, control_safety->in_ctrl);

        addCoupling(control_safety->out_telemetry, logger->in_telemetry);
        addCoupling(plant_loop->out_plant_temp, logger->in_plant_temp);
    }
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP
