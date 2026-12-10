#ifndef CHRONOS_DEVS_ATOMIC_TEMPERATURE_SENSOR_HPP
#define CHRONOS_DEVS_ATOMIC_TEMPERATURE_SENSOR_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/temperature_sensor.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <limits>
#include <ostream>
#include <string>
#include <vector>

namespace chronos::devs {

struct TemperatureSensorDevsState {
    models::TemperatureSensor sensor;
    bool has_pending_output = false;
    std::vector<SensorSampleMsg> pending_samples;
    ActiveFaultSet active_disconnect_ids{};
    ActiveFaultSet active_out_of_range_ids{};
    ActiveFaultSet active_freeze_ids{};
    ActiveFaultParamMap active_bias_map{};
};

inline std::ostream& operator<<(std::ostream& os, const TemperatureSensorDevsState& s) {
    return os << "SensorState(fault=" << static_cast<int>(s.sensor.fault_mode())
              << ",last_T=" << s.sensor.last_reading().temperature_c
              << ",valid=" << (s.sensor.last_reading().valid ? 1 : 0) << ")";
}

/**
 * @brief Formal PDEVS atomic model for virtual temperature sampling & fault injection.
 */
class TemperatureSensorDevs : public cadmium::Atomic<TemperatureSensorDevsState> {
  public:
    cadmium::Port<PlantTemperatureMsg> in_plant_temp;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<SensorSampleMsg> out_reading;

    explicit TemperatureSensorDevs(const std::string& id,
                                   models::SensorParameters params = models::SensorParameters{})
        : cadmium::Atomic<TemperatureSensorDevsState>(
              id, TemperatureSensorDevsState{models::TemperatureSensor(params), false, {}}) {
        in_plant_temp = addInPort<PlantTemperatureMsg>("in_plant_temp");
        in_fault = addInPort<FaultCommandMsg>("in_fault");
        out_reading = addOutPort<SensorSampleMsg>("out_reading");
    }

    void internalTransition(TemperatureSensorDevsState& s) const override {
        s.pending_samples.clear();
        s.has_pending_output = false;
    }

    void externalTransition(TemperatureSensorDevsState& s, double e) const override {
        (void)e;
        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::Sensor) {
                continue;
            }
            bool refresh_sensor = true;
            switch (f.action) {
            case FaultAction::SensorHealthy: {
                const bool matched = s.active_disconnect_ids.contains(f.fault_id) ||
                                     s.active_out_of_range_ids.contains(f.fault_id) ||
                                     s.active_freeze_ids.contains(f.fault_id) ||
                                     s.active_bias_map.contains(f.fault_id);
                const std::uint32_t target_id = matched ? f.fault_id : 0U;
                s.active_disconnect_ids.deactivate(target_id);
                s.active_out_of_range_ids.deactivate(target_id);
                s.active_freeze_ids.deactivate(target_id);
                s.active_bias_map.remove(target_id);
                break;
            }
            case FaultAction::SensorDisconnect:
                s.active_disconnect_ids.activate(f.fault_id);
                break;
            case FaultAction::SensorFreeze:
                s.active_freeze_ids.activate(f.fault_id);
                break;
            case FaultAction::SensorOutOfRange:
                s.active_out_of_range_ids.activate(f.fault_id);
                break;
            case FaultAction::SensorBias:
                s.active_bias_map.set(f.fault_id, f.param);
                break;
            default:
                refresh_sensor = false;
                break;
            }
            if (refresh_sensor) {
                if (s.active_disconnect_ids.active()) {
                    s.sensor.set_fault_mode(models::SensorFaultMode::Disconnected);
                } else if (s.active_out_of_range_ids.active()) {
                    s.sensor.set_fault_mode(models::SensorFaultMode::OutOfRange);
                } else if (s.active_freeze_ids.active()) {
                    s.sensor.set_fault_mode(models::SensorFaultMode::Frozen);
                } else {
                    s.sensor.set_fault_mode(models::SensorFaultMode::Healthy);
                }
                s.sensor.set_bias_c(s.active_bias_map.sum());
            }
        }

        for (const auto& msg : in_plant_temp->getBag()) {
            const auto r = s.sensor.sample(core::ns_to_seconds(msg.time_ns), msg.temperature_c);
            s.pending_samples.push_back(SensorSampleMsg{
                msg.time_ns,
                r.temperature_c,
                r.temperature_q8_8,
                r.valid,
                r.sequence,
            });
            s.has_pending_output = true;
        }
    }

    void confluentTransition(TemperatureSensorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const TemperatureSensorDevsState& s) const override {
        for (const auto& sample : s.pending_samples) {
            out_reading->addMessage(sample);
        }
    }

    [[nodiscard]] double timeAdvance(const TemperatureSensorDevsState& s) const override {
        return s.has_pending_output ? 0.0 : std::numeric_limits<double>::infinity();
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_TEMPERATURE_SENSOR_HPP
