#ifndef CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP
#define CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP

#include "chronos/cosim/safety_supervisor_rtl_devs.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"

#include <string>

namespace chronos::cosim {

/**
 * @brief Coupled control + RTL safety subsystem swapping SafetySupervisorRtlDevs in place of SafetySupervisorDevs.
 */
using ControlSafetyRtlCoupled =
    devs::BasicControlSafetyCoupled<SafetySupervisorRtlDevs, CoSimConfig>;

/**
 * @brief Closed-loop Cadmium PDEVS system coupled to Verilator RTL Safety Supervisor (Level 6).
 */
class ChronosDevsRtlSystem : public devs::BasicChronosDevsSystem<ControlSafetyRtlCoupled> {
  public:
    ChronosDevsRtlSystem(const std::string& component_id,
                         const devs::ChronosDevsConfig& cfg,
                         CoSimConfig cosim_cfg)
        : devs::BasicChronosDevsSystem<ControlSafetyRtlCoupled>(
              component_id, cfg, with_safety_config(std::move(cosim_cfg), cfg.safety_config)) {}

  private:
    static CoSimConfig with_safety_config(CoSimConfig cosim_cfg,
                                           const models::SafetyConfig& safety_cfg) {
        cosim_cfg.safety_config = safety_cfg;
        return cosim_cfg;
    }
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_CHRONOS_SYSTEM_COSIM_HPP
