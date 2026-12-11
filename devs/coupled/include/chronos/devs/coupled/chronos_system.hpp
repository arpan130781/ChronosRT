#ifndef CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP
#define CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP

#include "chronos/devs/atomic/can_network_devs.hpp"
#include "chronos/devs/atomic/communication_network_devs.hpp"
#include "chronos/devs/atomic/controller_devs.hpp"
#include "chronos/devs/atomic/cooling_actuator_devs.hpp"
#include "chronos/devs/atomic/experiment_controller_devs.hpp"
#include "chronos/devs/atomic/fault_injector_devs.hpp"
#include "chronos/devs/atomic/frozen_sensor_monitor_devs.hpp"
#include "chronos/devs/atomic/live_control_devs.hpp"
#include "chronos/devs/atomic/logger_devs.hpp"
#include "chronos/devs/atomic/safety_supervisor_devs.hpp"
#include "chronos/devs/atomic/temperature_sensor_devs.hpp"
#include "chronos/devs/atomic/thermal_plant_devs.hpp"
#include "chronos/devs/atomic/virtual_scheduler_devs.hpp"

#include <cadmium/core/modeling/coupled.hpp>

#include <algorithm>
#include <cstdint>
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
    cadmium::Port<FaultCommandMsg> in_redundant_sensor_fault;
    cadmium::Port<SensorSampleMsg> out_sensor_reading;
    cadmium::Port<SensorSampleMsg> out_redundant_reading;
    cadmium::Port<PlantTemperatureMsg> out_plant_temp;

    std::shared_ptr<ThermalPlantDevs> plant;
    std::shared_ptr<TemperatureSensorDevs> sensor;
    std::shared_ptr<TemperatureSensorDevs> redundant_sensor;
    std::shared_ptr<CoolingActuatorDevs> actuator;

    PlantLoopCoupled(const std::string& component_id,
                     models::ThermalParameters plant_params,
                     core::SimTimeNs plant_report_period_ns,
                     models::SensorParameters sensor_params,
                     models::ActuatorParameters actuator_params,
                     const std::string& prefix = {},
                     bool enable_redundant_sensor = false,
                     models::SensorParameters redundant_params = models::SensorParameters{})
        : cadmium::Coupled(component_id) {
        in_actuator_cmd = addInPort<ActuatorCommandMsg>("in_actuator_cmd");
        in_disturbance = addInPort<ThermalDisturbanceMsg>("in_disturbance");
        in_sensor_fault = addInPort<FaultCommandMsg>("in_sensor_fault");
        in_redundant_sensor_fault = addInPort<FaultCommandMsg>("in_redundant_sensor_fault");
        out_sensor_reading = addOutPort<SensorSampleMsg>("out_sensor_reading");
        out_redundant_reading = addOutPort<SensorSampleMsg>("out_redundant_reading");
        out_plant_temp = addOutPort<PlantTemperatureMsg>("out_plant_temp");

        plant = addComponent<ThermalPlantDevs>(prefix + "thermal_plant", plant_params, plant_report_period_ns);
        sensor = addComponent<TemperatureSensorDevs>(prefix + "temperature_sensor", sensor_params);
        actuator = addComponent<CoolingActuatorDevs>(prefix + "cooling_actuator", actuator_params);

        addCoupling(in_actuator_cmd, actuator->in_command);
        addCoupling(in_disturbance, plant->in_disturbance);
        addCoupling(in_sensor_fault, sensor->in_fault);

        addCoupling(plant->out_temperature, sensor->in_plant_temp);
        addCoupling(actuator->out_plant_actuation, plant->in_actuator);

        addCoupling(sensor->out_reading, out_sensor_reading);
        addCoupling(plant->out_temperature, out_plant_temp);

        if (enable_redundant_sensor) {
            redundant_sensor =
                addComponent<TemperatureSensorDevs>(prefix + "redundant_sensor", redundant_params);
            addCoupling(plant->out_temperature, redundant_sensor->in_plant_temp);
            addCoupling(in_redundant_sensor_fault, redundant_sensor->in_fault);
            addCoupling(redundant_sensor->out_reading, out_redundant_reading);
        }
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

    // Integrated Level 3+ Virtual CAN Bus + Virtual RMS/EDF Scheduler (default ON).
    // Set false only when isolating Level 2 mathematical zero-delay or pure statistical sweeps.
    bool enable_integrated_rt_can = true;
    network::CanBusConfig can_config{};
    std::uint16_t sensor_can_cob_id = 0x120U;
    std::vector<network::CanFlowSpec> can_background_flows{};
    realtime::SchedulingPolicy scheduling_policy = realtime::SchedulingPolicy::RateMonotonic;
    realtime::ResourceProtocol resource_protocol = realtime::ResourceProtocol::PriorityInheritance;
    std::vector<realtime::TaskSpec> scheduler_tasks = realtime::make_baseline_thermal_taskset();
    core::SimTimeNs context_switch_overhead_ns = 0;
    std::uint32_t control_task_id = 4U;
    bool record_scheduler_timeline = false;

    // Closed-loop FrozenSensorMonitor DEVS integration (Phase 10 Section 6).
    bool enable_frozen_sensor_monitor = true;
    bool enable_redundant_sensor = false;
    models::SensorParameters redundant_sensor_params{};
    FrozenMonitorDevsConfig frozen_monitor_config{};
    std::vector<ScheduledFaultItem> redundant_sensor_faults{};
};

[[nodiscard]] inline VirtualSchedulerDevsConfig make_scheduler_devs_cfg(const ChronosDevsConfig& cfg) {
    VirtualSchedulerDevsConfig scfg;
    scfg.tasks = cfg.scheduler_tasks;
    scfg.scheduler_cfg.policy = cfg.scheduling_policy;
    scfg.scheduler_cfg.resource_protocol = cfg.resource_protocol;
    scfg.scheduler_cfg.context_switch_overhead_ns = cfg.context_switch_overhead_ns;
    scfg.scheduler_cfg.record_timeline = cfg.record_scheduler_timeline;
    scfg.control_task_id = cfg.control_task_id;
    scfg.trigger_control_on_sensor = true;
    return scfg;
}

/**
 * @brief Coupled subsystem pairing virtual RTOS scheduler (when enabled), software controller, and safety supervisor.
 */
template <typename SafetyDevsT, typename SafetyArgT>
class BasicControlSafetyCoupled : public cadmium::Coupled {
  public:
    cadmium::Port<SensorSampleMsg> in_sensor;
    cadmium::Port<ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<FaultCommandMsg> in_controller_fault;
    cadmium::Port<FaultCommandMsg> in_safety_fault;
    cadmium::Port<ActuatorCommandMsg> out_actuator_cmd;
    cadmium::Port<TelemetryLogMsg> out_telemetry;
    cadmium::Port<TaskLifecycleMsg> out_task_events;

    std::shared_ptr<VirtualSchedulerDevs> scheduler;
    std::shared_ptr<ControllerDevs> controller;
    std::shared_ptr<SafetyDevsT> safety;

    BasicControlSafetyCoupled(const std::string& component_id,
                              const ChronosDevsConfig& sys_cfg,
                              const SafetyArgT& safety_arg,
                              const std::string& prefix = {})
        : cadmium::Coupled(component_id) {
        in_sensor = addInPort<SensorSampleMsg>("in_sensor");
        in_ctrl = addInPort<ExperimentCtrlMsg>("in_ctrl");
        in_controller_fault = addInPort<FaultCommandMsg>("in_controller_fault");
        in_safety_fault = addInPort<FaultCommandMsg>("in_safety_fault");
        out_actuator_cmd = addOutPort<ActuatorCommandMsg>("out_actuator_cmd");
        out_telemetry = addOutPort<TelemetryLogMsg>("out_telemetry");
        out_task_events = addOutPort<TaskLifecycleMsg>("out_task_events");

        auto effective_ctrl = sys_cfg.controller_config;
        effective_ctrl.deadline_limit_ns = core::seconds_to_ns(sys_cfg.safety_config.deadline_limit_s);
        if (sys_cfg.enable_integrated_rt_can) {
            // Latency comes solely from VirtualCpuScheduler, never a duplicate constant delay.
            effective_ctrl.compute_delay_ns = 0;
        }

        controller = addComponent<ControllerDevs>(prefix + "controller", effective_ctrl);
        safety = addComponent<SafetyDevsT>(prefix + "safety_supervisor", safety_arg);

        addCoupling(in_sensor, safety->in_sensor);
        addCoupling(in_ctrl, controller->in_ctrl);
        addCoupling(in_ctrl, safety->in_ctrl);
        addCoupling(in_controller_fault, controller->in_fault);
        addCoupling(in_safety_fault, safety->in_fault);
        addCoupling(controller->out_command, safety->in_command);

        if (sys_cfg.enable_integrated_rt_can) {
            scheduler = addComponent<VirtualSchedulerDevs>(
                prefix + "cpu_scheduler", make_scheduler_devs_cfg(sys_cfg));
            addCoupling(in_sensor, scheduler->in_sensor);
            addCoupling(in_controller_fault, scheduler->in_fault);
            addCoupling(scheduler->out_control_trigger, controller->in_sensor);
            addCoupling(scheduler->out_heartbeat, safety->in_heartbeat);
            addCoupling(scheduler->out_task_events, out_task_events);
        } else {
            addCoupling(in_sensor, controller->in_sensor);
            addCoupling(controller->out_heartbeat, safety->in_heartbeat);
        }

        addCoupling(safety->out_actuator, out_actuator_cmd);
        addCoupling(safety->out_telemetry, out_telemetry);
    }
};

using ControlSafetyCoupled = BasicControlSafetyCoupled<SafetySupervisorDevs, models::SafetyConfig>;

/**
 * @brief Top-level hierarchical Cadmium PDEVS system integrating CAN bus, RMS/EDF scheduler,
 *        plant, sensors, actuator, controller, safety supervisor, fault injector, and logger.
 */
template <typename ControlSafetyT>
class BasicChronosDevsSystem : public cadmium::Coupled {
  public:
    std::shared_ptr<PlantLoopCoupled> plant_loop;
    std::shared_ptr<CanNetworkDevs<SensorSampleMsg>> can_network;
    std::shared_ptr<CommunicationNetworkDevs<SensorSampleMsg>> sensor_network;
    std::shared_ptr<FrozenSensorMonitorDevs> frozen_monitor;
    std::shared_ptr<FaultInjectorDevs> redundant_fault_injector;
    std::shared_ptr<ControlSafetyT> control_safety;
    std::shared_ptr<FaultInjectorDevs> fault_injector;
    std::shared_ptr<ExperimentControllerDevs> experiment_controller;
    std::shared_ptr<LoggerDevs> logger;
    std::shared_ptr<LiveControlDevs> live_control;

    template <typename SafetyArgT>
    BasicChronosDevsSystem(const std::string& component_id,
                           const ChronosDevsConfig& cfg,
                           const SafetyArgT& safety_arg)
        : cadmium::Coupled(component_id), use_can_(cfg.enable_integrated_rt_can) {
        const std::string& pfx = cfg.component_id_prefix;
        plant_loop = addComponent<PlantLoopCoupled>(pfx + "plant_loop",
                                                    cfg.plant_params,
                                                    cfg.sample_period_ns,
                                                    cfg.sensor_params,
                                                    cfg.actuator_params,
                                                    pfx,
                                                    cfg.enable_redundant_sensor,
                                                    cfg.redundant_sensor_params);
        control_safety = addComponent<ControlSafetyT>(
            pfx + "control_safety", cfg, safety_arg, pfx);
        fault_injector = addComponent<FaultInjectorDevs>(pfx + "fault_injector", cfg.faults);
        experiment_controller = addComponent<ExperimentControllerDevs>(
            pfx + "experiment_controller", cfg.experiment_commands);
        logger = addComponent<LoggerDevs>(pfx + "logger", cfg.max_log_records);

        if (use_can_) {
            CanNetworkDevsConfig<SensorSampleMsg> can_net_cfg;
            can_net_cfg.bus_config = cfg.can_config;
            if (cfg.network_config.drop_probability > can_net_cfg.bus_config.frame_drop_probability) {
                can_net_cfg.bus_config.frame_drop_probability = cfg.network_config.drop_probability;
            }
            can_net_cfg.payload_cob_id = cfg.sensor_can_cob_id;
            can_net_cfg.background_flows = cfg.can_background_flows;
            can_network = addComponent<CanNetworkDevs<SensorSampleMsg>>(
                pfx + "can_bus", std::move(can_net_cfg));

            addCoupling(plant_loop->out_sensor_reading, can_network->in_msg);
            addCoupling(can_network->out_msg, control_safety->in_sensor);
            addCoupling(fault_injector->out_network_fault, can_network->in_fault);
        } else {
            sensor_network = addComponent<CommunicationNetworkDevs<SensorSampleMsg>>(
                pfx + "communication_network", cfg.network_config);

            addCoupling(plant_loop->out_sensor_reading, sensor_network->in_msg);
            addCoupling(sensor_network->out_msg, control_safety->in_sensor);
            addCoupling(fault_injector->out_network_fault, sensor_network->in_fault);
        }

        addCoupling(control_safety->out_actuator_cmd, plant_loop->in_actuator_cmd);
        addCoupling(fault_injector->out_sensor_fault, plant_loop->in_sensor_fault);
        addCoupling(fault_injector->out_plant_disturbance, plant_loop->in_disturbance);
        addCoupling(fault_injector->out_controller_fault, control_safety->in_controller_fault);
        addCoupling(fault_injector->out_safety_fault, control_safety->in_safety_fault);
        addCoupling(experiment_controller->out_ctrl, control_safety->in_ctrl);

        addCoupling(control_safety->out_telemetry, logger->in_telemetry);
        addCoupling(plant_loop->out_plant_temp, logger->in_plant_temp);
        addCoupling(control_safety->out_task_events, logger->in_task_event);

        if (cfg.enable_frozen_sensor_monitor) {
            FrozenMonitorDevsConfig fm_cfg = cfg.frozen_monitor_config;
            fm_cfg.monitor_cfg.plant_params = cfg.plant_params;
            frozen_monitor = addComponent<FrozenSensorMonitorDevs>(
                pfx + "frozen_sensor_monitor", fm_cfg);
            if (use_can_) {
                addCoupling(can_network->out_msg, frozen_monitor->in_primary);
            } else {
                addCoupling(sensor_network->out_msg, frozen_monitor->in_primary);
            }
            if (cfg.enable_redundant_sensor) {
                addCoupling(plant_loop->out_redundant_reading, frozen_monitor->in_redundant);
                if (!cfg.redundant_sensor_faults.empty()) {
                    redundant_fault_injector = addComponent<FaultInjectorDevs>(
                        pfx + "redundant_fault_injector", cfg.redundant_sensor_faults);
                    addCoupling(redundant_fault_injector->out_sensor_fault,
                                plant_loop->in_redundant_sensor_fault);
                }
            }
            addCoupling(control_safety->out_actuator_cmd, frozen_monitor->in_actuator);
            addCoupling(experiment_controller->out_ctrl, frozen_monitor->in_ctrl);
            addCoupling(frozen_monitor->out_fault, control_safety->in_safety_fault);
        }

        if (cfg.live_mailbox != nullptr) {
            live_control = addComponent<LiveControlDevs>(
                pfx + "live_control", cfg.live_mailbox, cfg.live_poll_period_ns);
            addCoupling(live_control->out_sensor_fault, plant_loop->in_sensor_fault);
            addCoupling(live_control->out_plant_disturbance, plant_loop->in_disturbance);
            if (use_can_) {
                addCoupling(live_control->out_network_fault, can_network->in_fault);
            } else {
                addCoupling(live_control->out_network_fault, sensor_network->in_fault);
            }
            addCoupling(live_control->out_controller_fault, control_safety->in_controller_fault);
            addCoupling(live_control->out_safety_fault, control_safety->in_safety_fault);
            addCoupling(live_control->out_ctrl, control_safety->in_ctrl);
        }
    }

    BasicChronosDevsSystem(const std::string& component_id, const ChronosDevsConfig& cfg)
        : BasicChronosDevsSystem(component_id, cfg, cfg.safety_config) {}

    [[nodiscard]] std::uint64_t network_delivered_count() const noexcept {
        return use_can_ ? can_network->current_state().bus.accum_stats().delivered_count
                        : sensor_network->current_state().delivered_count;
    }

    [[nodiscard]] std::uint64_t network_dropped_count() const noexcept {
        return use_can_ ? can_network->current_state().bus.accum_stats().dropped_count
                        : sensor_network->current_state().dropped_count;
    }

    [[nodiscard]] double network_latency_ms(core::SimTimeNs elapsed_ns) const noexcept {
        if (use_can_) {
            const auto stats = can_network->current_state().bus.compute_stats(elapsed_ns);
            return stats.mean_latency_ns * 1.0e-6;
        }
        const auto& net = sensor_network->current_state();
        return static_cast<double>(net.cfg.base_delay_ns + net.extra_delay_ns) * 1.0e-6;
    }

    [[nodiscard]] double network_jitter_ms(core::SimTimeNs elapsed_ns) const noexcept {
        if (use_can_) {
            return can_network->current_state().bus.compute_stats(elapsed_ns).jitter_stddev_ns * 1.0e-6;
        }
        return static_cast<double>(sensor_network->current_state().cfg.max_jitter_ns) * 1.0e-6;
    }

    [[nodiscard]] double network_drop_probability() const noexcept {
        if (use_can_) {
            const auto& cn = can_network->current_state();
            return cn.drop_all_fault ? 1.0 : cn.cfg.bus_config.frame_drop_probability;
        }
        const auto& net = sensor_network->current_state();
        return net.drop_all_fault ? 1.0 : net.cfg.drop_probability;
    }

    [[nodiscard]] core::SimTimeNs controller_overload_ns() const noexcept {
        return control_safety->scheduler
                   ? control_safety->scheduler->current_state().extra_overload_ns
                   : control_safety->controller->current_state().compute_delay_ns;
    }

  private:
    bool use_can_ = true;
};

using ChronosDevsSystem = BasicChronosDevsSystem<ControlSafetyCoupled>;

} // namespace chronos::devs

#endif // CHRONOS_DEVS_COUPLED_CHRONOS_SYSTEM_HPP
