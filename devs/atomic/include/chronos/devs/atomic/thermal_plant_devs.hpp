#ifndef CHRONOS_DEVS_ATOMIC_THERMAL_PLANT_HPP
#define CHRONOS_DEVS_ATOMIC_THERMAL_PLANT_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/thermal_plant.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstdint>
#include <ostream>
#include <string>

namespace chronos::devs {

struct ThermalPlantDevsState {
    core::SimTimeNs now_ns = 0;
    core::SimTimeNs report_period_ns = 50'000'000LL;
    core::SimTimeNs next_report_ns = 0;
    bool initial_emit_done = false;
    models::ThermalPlant plant;
};

inline std::ostream& operator<<(std::ostream& os, const ThermalPlantDevsState& s) {
    return os << "ThermalPlantState(t_ns=" << s.now_ns << ",T=" << s.plant.state().temperature_c
              << ",u=" << s.plant.state().cooling_command_clamped
              << ",P=" << s.plant.state().heat_power_w << ")";
}

/**
 * @brief Formal PDEVS atomic model wrapping the continuous-time first-order ThermalPlant.
 *
 * Ports:
 *   - in_actuator (PlantActuationMsg): updates cooling duty u in [0, 1].
 *   - in_disturbance (ThermalDisturbanceMsg): updates P_heat or T_amb.
 *   - out_temperature (PlantTemperatureMsg): emits exact plant state periodically.
 */
class ThermalPlantDevs : public cadmium::Atomic<ThermalPlantDevsState> {
  public:
    cadmium::Port<PlantActuationMsg> in_actuator;
    cadmium::Port<ThermalDisturbanceMsg> in_disturbance;
    cadmium::Port<PlantTemperatureMsg> out_temperature;

    ThermalPlantDevs(const std::string& component_id,
                     models::ThermalParameters params = models::ThermalParameters{},
                     core::SimTimeNs report_period_ns = core::ms_to_ns(50))
        : cadmium::Atomic<ThermalPlantDevsState>(
              component_id, ThermalPlantDevsState{0, report_period_ns, 0, false, models::ThermalPlant(params)}) {
        if (report_period_ns <= 0) {
            throw std::invalid_argument("report_period_ns must be positive");
        }
        in_actuator = addInPort<PlantActuationMsg>("in_actuator");
        in_disturbance = addInPort<ThermalDisturbanceMsg>("in_disturbance");
        out_temperature = addOutPort<PlantTemperatureMsg>("out_temperature");
    }

    [[nodiscard]] const ThermalPlantDevsState& current_state() const noexcept { return state; }

    void internalTransition(ThermalPlantDevsState& s) const override {
        if (!s.initial_emit_done) {
            s.initial_emit_done = true;
            s.next_report_ns = s.now_ns + s.report_period_ns;
            return;
        }
        const core::SimTimeNs dt_ns = std::max<core::SimTimeNs>(0LL, s.next_report_ns - s.now_ns);
        if (dt_ns > 0) {
            s.plant.step(core::ns_to_seconds(dt_ns), models::IntegrationMethod::ExactAnalytical);
            s.now_ns = s.next_report_ns;
        }
        s.next_report_ns = s.now_ns + s.report_period_ns;
    }

    void externalTransition(ThermalPlantDevsState& s, double e) const override {
        const core::SimTimeNs elapsed_ns = core::seconds_to_ns(std::max(0.0, e));
        if (elapsed_ns > 0) {
            s.plant.step(core::ns_to_seconds(elapsed_ns),
                         models::IntegrationMethod::ExactAnalytical);
            s.now_ns += elapsed_ns;
        }

        models::ThermalInputs next_inputs = s.plant.inputs();
        for (const auto& dist : in_disturbance->getBag()) {
            if (dist.has_heat) {
                next_inputs.heat_power_w = dist.heat_power_w;
            }
            if (dist.has_ambient) {
                next_inputs.ambient_temp_c = dist.ambient_temp_c;
            }
        }
        for (const auto& act : in_actuator->getBag()) {
            next_inputs.cooling_command = act.effective_duty;
        }
        s.plant.set_inputs(next_inputs);
    }

    void confluentTransition(ThermalPlantDevsState& s, double e) const override {
        // Output for current period already ran at s.next_report_ns; commit step then apply inputs.
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const ThermalPlantDevsState& s) const override {
        if (!s.initial_emit_done) {
            out_temperature->addMessage(PlantTemperatureMsg{
                s.now_ns,
                s.plant.state().temperature_c,
                s.plant.inputs().heat_power_w,
                s.plant.inputs().ambient_temp_c,
            });
            return;
        }
        const core::SimTimeNs dt_ns = std::max<core::SimTimeNs>(0LL, s.next_report_ns - s.now_ns);
        const double temp_at_emit = s.plant.analytical_temperature_after(
            s.plant.state().temperature_c, core::ns_to_seconds(dt_ns), s.plant.inputs());
        out_temperature->addMessage(PlantTemperatureMsg{
            s.next_report_ns,
            temp_at_emit,
            s.plant.inputs().heat_power_w,
            s.plant.inputs().ambient_temp_c,
        });
    }

    [[nodiscard]] double timeAdvance(const ThermalPlantDevsState& s) const override {
        if (!s.initial_emit_done) {
            return 0.0;
        }
        const core::SimTimeNs rem_ns = std::max<core::SimTimeNs>(0LL, s.next_report_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_THERMAL_PLANT_HPP
