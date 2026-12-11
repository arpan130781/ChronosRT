#ifndef CHRONOS_DEVS_ATOMIC_COOLING_ACTUATOR_HPP
#define CHRONOS_DEVS_ATOMIC_COOLING_ACTUATOR_HPP

#include "chronos/devs/messages.hpp"
#include "chronos/models/cooling_actuator.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <limits>
#include <ostream>
#include <string>

namespace chronos::devs {

struct CoolingActuatorDevsState {
    models::CoolingActuator actuator;
    bool has_pending = false;
    PlantActuationMsg pending_act{};
};

inline std::ostream& operator<<(std::ostream& os, const CoolingActuatorDevsState& s) {
    return os << "ActuatorState(u_eff=" << s.actuator.status().effective_duty
              << ",ovr=" << (s.actuator.status().safety_override ? 1 : 0) << ")";
}

/**
 * @brief Formal PDEVS atomic model converting safety-arbitrated duty commands to plant input.
 */
class CoolingActuatorDevs : public cadmium::Atomic<CoolingActuatorDevsState> {
  public:
    cadmium::Port<ActuatorCommandMsg> in_command;
    cadmium::Port<PlantActuationMsg> out_plant_actuation;

    explicit CoolingActuatorDevs(const std::string& component_id,
                                 models::ActuatorParameters params = models::ActuatorParameters{})
        : cadmium::Atomic<CoolingActuatorDevsState>(
              component_id, CoolingActuatorDevsState{models::CoolingActuator(params), false, {}}) {
        in_command = addInPort<ActuatorCommandMsg>("in_command");
        out_plant_actuation = addOutPort<PlantActuationMsg>("out_plant_actuation");
    }

    void internalTransition(CoolingActuatorDevsState& s) const override {
        s.has_pending = false;
    }

    void externalTransition(CoolingActuatorDevsState& s, double e) const override {
        (void)e;
        if (in_command->empty()) {
            return;
        }
        const auto& cmd = in_command->getBag().back();
        const auto st = s.actuator.apply(cmd.effective_duty_norm, cmd.override_active, 0.0);
        s.pending_act = PlantActuationMsg{cmd.time_ns, st.effective_duty, st.safety_override};
        s.has_pending = true;
    }

    void confluentTransition(CoolingActuatorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const CoolingActuatorDevsState& s) const override {
        if (s.has_pending) {
            out_plant_actuation->addMessage(s.pending_act);
        }
    }

    [[nodiscard]] double timeAdvance(const CoolingActuatorDevsState& s) const override {
        return s.has_pending ? 0.0 : std::numeric_limits<double>::infinity();
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_COOLING_ACTUATOR_HPP
