#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/fault_injection/fault_framework.hpp"

#if CHRONOS_HAS_VERILATOR
#include "chronos/cosim/chronos_system_cosim.hpp"
#endif

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace fi = chronos::fault_injection;
namespace devs = chronos::devs;
namespace models = chronos::models;
namespace core = chronos::core;

namespace {

struct RunResult {
    fi::FaultCampaign campaign;
    std::vector<devs::TelemetryLogMsg> telemetry;
    std::vector<devs::PlantTemperatureMsg> plant;
    std::vector<fi::FaultTimelineEntry> timeline;
    double max_plant_temp_c = 0.0;
    double min_plant_temp_c = 0.0;
    double final_plant_temp_c = 0.0;
    bool all_expectations_met = true;
};

RunResult run_abstract_campaign(const std::filesystem::path& config_path) {
    RunResult res;
    res.campaign = fi::FaultCampaignEngine::load_from_json_file(config_path);
    const auto cfg = fi::FaultCampaignEngine::build_devs_config(res.campaign);

    auto sys = std::make_shared<devs::ChronosDevsSystem>("sys_" + res.campaign.experiment_id, cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(res.campaign.duration_s + 0.001);
    root.stop();

    res.telemetry = sys->logger->current_state().telemetry_records;
    res.plant = sys->logger->current_state().plant_records;
    res.timeline = fi::FaultCampaignEngine::analyze_timeline(res.campaign, res.telemetry, res.plant);

    res.max_plant_temp_c = -1e9;
    res.min_plant_temp_c = 1e9;
    for (const auto& p : res.plant) {
        res.max_plant_temp_c = std::max(res.max_plant_temp_c, p.temperature_c);
        res.min_plant_temp_c = std::min(res.min_plant_temp_c, p.temperature_c);
        res.final_plant_temp_c = p.temperature_c;
    }
    for (const auto& t : res.timeline) {
        if (!t.expectation_met) {
            res.all_expectations_met = false;
        }
    }
    return res;
}

void write_trajectory_csv(const std::filesystem::path& path, const RunResult& res) {
    std::ofstream out(path);
    out << "time_s,plant_temp_c,measured_temp_c,setpoint_c,req_duty,eff_duty,safety_state,fault_flags,override_active\n";
    for (const auto& m : res.telemetry) {
        double true_t = m.temperature_c;
        // Find closest plant temperature record at or before m.time_ns for ground-truth comparison
        for (const auto& p : res.plant) {
            if (p.time_ns <= m.time_ns) {
                true_t = p.temperature_c;
            } else {
                break;
            }
        }
        out << std::fixed << std::setprecision(6) << core::ns_to_seconds(m.time_ns) << ","
            << true_t << ","
            << m.temperature_c << ","
            << m.setpoint_c << ","
            << m.requested_duty << ","
            << m.effective_duty << ","
            << static_cast<int>(m.safety_state) << ","
            << m.fault_flags << ","
            << (m.override_active ? 1 : 0) << "\n";
    }
}

void write_timeline_csv(const std::filesystem::path& path,
                        const std::vector<fi::FaultTimelineEntry>& timeline) {
    std::ofstream out(path);
    out << "fault_id,name,type,activation_s,duration_s,detected_s,override_s,recovered_s,"
           "detection_latency_s,override_latency_s,peak_temp_c,min_temp_c,observed_fault_bits,expectation_met,notes\n";
    for (const auto& e : timeline) {
        out << e.fault_id << ","
            << e.name << ","
            << e.type_name << ","
            << std::fixed << std::setprecision(6)
            << e.activation_s << ","
            << e.duration_s << ","
            << e.detected_s << ","
            << e.override_s << ","
            << e.recovered_s << ","
            << e.detection_latency_s << ","
            << e.override_latency_s << ","
            << e.peak_plant_temp_c << ","
            << e.min_plant_temp_c << ","
            << e.observed_fault_bits << ","
            << (e.expectation_met ? 1 : 0) << ","
            << e.notes << "\n";
    }
}

} // namespace

int main() {
    const std::filesystem::path cfg_dir = "configs/faults";
    const std::filesystem::path out_dir = "results/raw";
    std::filesystem::create_directories(out_dir);

    // E07: Sensor Disconnection
    const auto e07 = run_abstract_campaign(cfg_dir / "e07_sensor_disconnect.json");
    write_trajectory_csv(out_dir / "e07_sensor_disconnect.csv", e07);
    write_timeline_csv(out_dir / "e07_timeline.csv", e07.timeline);

    // E08: Frozen Sensor vs. Stale Lost-Packet Sensor (CAN Blackout)
    const auto e08_frozen = run_abstract_campaign(cfg_dir / "e08_frozen_stale_sensor.json");
    fi::FaultCampaign stale_camp = e08_frozen.campaign;
    stale_camp.experiment_id = "E08_STALE";
    stale_camp.faults[0].name = "stale_can_packet_stall";
    stale_camp.faults[0].type = fi::FaultType::CanFrameLoss;
    stale_camp.faults[0].expected.expected_state = models::SafetyState::FailSafe;
    stale_camp.faults[0].expected.expected_fault_mask = models::FaultFlagBit::kWdtTimeout;
    stale_camp.faults[0].expected.max_detection_latency_ns = core::ms_to_ns(350);
    stale_camp.faults[1].expected.expected_state = models::SafetyState::FailSafe;
    stale_camp.faults[1].expected.expected_fault_mask = models::FaultFlagBit::kWdtTimeout;
    const auto stale_cfg = fi::FaultCampaignEngine::build_devs_config(stale_camp);
    auto stale_sys = std::make_shared<devs::ChronosDevsSystem>("sys_e08_stale", stale_cfg);
    {
        cadmium::RootCoordinator root(stale_sys);
        root.start();
        root.simulate(stale_camp.duration_s + 0.001);
        root.stop();
    }
    RunResult e08_stale;
    e08_stale.campaign = stale_camp;
    e08_stale.telemetry = stale_sys->logger->current_state().telemetry_records;
    e08_stale.plant = stale_sys->logger->current_state().plant_records;
    e08_stale.timeline = fi::FaultCampaignEngine::analyze_timeline(stale_camp, e08_stale.telemetry, e08_stale.plant);
    e08_stale.max_plant_temp_c = -1e9;
    for (const auto& p : e08_stale.plant) {
        e08_stale.max_plant_temp_c = std::max(e08_stale.max_plant_temp_c, p.temperature_c);
    }
    write_trajectory_csv(out_dir / "e08_frozen_sensor.csv", e08_frozen);
    write_trajectory_csv(out_dir / "e08_stale_sensor.csv", e08_stale);

    // E15: Controller Heartbeat Failure
    const auto e15 = run_abstract_campaign(cfg_dir / "e15_heartbeat_failure.json");
    write_trajectory_csv(out_dir / "e15_heartbeat_failure.csv", e15);
    write_timeline_csv(out_dir / "e15_timeline.csv", e15.timeline);

    // E19: Multiple Simultaneous & Overlapping Faults
    const auto e19 = run_abstract_campaign(cfg_dir / "e19_simultaneous_faults.json");
    write_trajectory_csv(out_dir / "e19_simultaneous_faults.csv", e19);
    write_timeline_csv(out_dir / "e19_timeline.csv", e19.timeline);

    // E25: End-to-End Integrated Regression (using Verilator Hybrid RTL DEVS + deterministic replay check)
    const fi::FaultCampaign e25_camp =
        fi::FaultCampaignEngine::load_from_json_file(cfg_dir / "e25_end_to_end_regression.json");
    const auto e25_devs_cfg = fi::FaultCampaignEngine::build_devs_config(e25_camp);

    RunResult e25_res;
    e25_res.campaign = e25_camp;
    bool e25_deterministic = true;
    std::size_t e25_rtl_mismatches = 0U;

#if CHRONOS_HAS_VERILATOR
    chronos::cosim::CoSimConfig cosim_cfg;
    cosim_cfg.mode = chronos::cosim::CoSimMode::HybridScaledClock;
    cosim_cfg.bus_mode = chronos::cosim::CoSimBusMode::MmioDirect;
    cosim_cfg.safety_config = e25_devs_cfg.safety_config;

    auto rtl_a = std::make_shared<chronos::cosim::ChronosDevsRtlSystem>("e25_rtl_a", e25_devs_cfg, cosim_cfg);
    {
        cadmium::RootCoordinator root(rtl_a);
        root.start();
        root.simulate(e25_camp.duration_s + 0.001);
        root.stop();
    }
    auto rtl_b = std::make_shared<chronos::cosim::ChronosDevsRtlSystem>("e25_rtl_b", e25_devs_cfg, cosim_cfg);
    {
        cadmium::RootCoordinator root(rtl_b);
        root.start();
        root.simulate(e25_camp.duration_s + 0.001);
        root.stop();
    }
    auto abs_ref = std::make_shared<devs::ChronosDevsSystem>("e25_abs_ref", e25_devs_cfg);
    {
        cadmium::RootCoordinator root(abs_ref);
        root.start();
        root.simulate(e25_camp.duration_s + 0.001);
        root.stop();
    }

    const auto& ta = rtl_a->logger->current_state().telemetry_records;
    const auto& tb = rtl_b->logger->current_state().telemetry_records;
    const auto& tabs = abs_ref->logger->current_state().telemetry_records;
    if (ta.size() != tb.size()) {
        e25_deterministic = false;
    } else {
        for (std::size_t i = 0U; i < ta.size(); ++i) {
            if (ta[i].time_ns != tb[i].time_ns || ta[i].safety_state != tb[i].safety_state ||
                std::abs(ta[i].effective_duty - tb[i].effective_duty) > 1e-12 ||
                ta[i].fault_flags != tb[i].fault_flags) {
                e25_deterministic = false;
                break;
            }
        }
    }
    std::size_t ri = 0U, ai = 0U;
    const core::SimTimeNs end_ns = core::seconds_to_ns(e25_camp.duration_s);
    for (core::SimTimeNs b = 0; b < end_ns; b += e25_devs_cfg.sample_period_ns) {
        const core::SimTimeNs b_end = b + e25_devs_cfg.sample_period_ns;
        while (ri + 1U < ta.size() && ta[ri + 1U].time_ns < b_end) ++ri;
        while (ai + 1U < tabs.size() && tabs[ai + 1U].time_ns < b_end) ++ai;
        if (ri < ta.size() && ai < tabs.size() && ta[ri].time_ns >= b && tabs[ai].time_ns >= b) {
            if (ta[ri].safety_state != tabs[ai].safety_state ||
                std::abs(ta[ri].effective_duty - tabs[ai].effective_duty) > 1e-6) {
                ++e25_rtl_mismatches;
            }
        }
    }

    e25_res.telemetry = ta;
    e25_res.plant = rtl_a->logger->current_state().plant_records;
#else
    auto sys_a = std::make_shared<devs::ChronosDevsSystem>("e25_abs_a", e25_devs_cfg);
    {
        cadmium::RootCoordinator root(sys_a);
        root.start();
        root.simulate(e25_camp.duration_s + 0.001);
        root.stop();
    }
    e25_res.telemetry = sys_a->logger->current_state().telemetry_records;
    e25_res.plant = sys_a->logger->current_state().plant_records;
#endif

    e25_res.timeline = fi::FaultCampaignEngine::analyze_timeline(e25_camp, e25_res.telemetry, e25_res.plant);
    e25_res.max_plant_temp_c = -1e9;
    e25_res.min_plant_temp_c = 1e9;
    for (const auto& p : e25_res.plant) {
        e25_res.max_plant_temp_c = std::max(e25_res.max_plant_temp_c, p.temperature_c);
        e25_res.min_plant_temp_c = std::min(e25_res.min_plant_temp_c, p.temperature_c);
        e25_res.final_plant_temp_c = p.temperature_c;
    }
    for (const auto& t : e25_res.timeline) {
        if (!t.expectation_met) {
            e25_res.all_expectations_met = false;
        }
    }

    write_trajectory_csv(out_dir / "e25_end_to_end_regression.csv", e25_res);
    write_timeline_csv(out_dir / "e25_timeline.csv", e25_res.timeline);

    const nlohmann::json summary = {
        {"e07_passed", e07.all_expectations_met},
        {"e07_max_temp_c", e07.max_plant_temp_c},
        {"e07_min_temp_c", e07.min_plant_temp_c},
        {"e08_frozen_max_true_temp_c", e08_frozen.max_plant_temp_c},
        {"e08_stale_max_true_temp_c", e08_stale.max_plant_temp_c},
        {"e08_stale_override_detected", !e08_stale.timeline.empty() && e08_stale.timeline[0].expectation_met},
        {"e15_passed", e15.all_expectations_met},
        {"e15_max_temp_c", e15.max_plant_temp_c},
        {"e15_wdt_detection_latency_s", e15.timeline.empty() ? -1.0 : e15.timeline[0].detection_latency_s},
        {"e19_passed", e19.all_expectations_met},
        {"e19_max_temp_c", e19.max_plant_temp_c},
        {"e19_fault_count", e19.timeline.size()},
        {"e25_passed", e25_res.all_expectations_met && e25_deterministic && (e25_rtl_mismatches == 0U)},
        {"e25_deterministic_replay", e25_deterministic},
        {"e25_rtl_vs_abstract_mismatches", e25_rtl_mismatches},
        {"e25_max_temp_c", e25_res.max_plant_temp_c},
        {"e25_final_temp_c", e25_res.final_plant_temp_c},
        {"e25_fault_count", e25_res.timeline.size()}
    };
    {
        std::ofstream jout(out_dir / "e07_e25_fault_summary.json");
        jout << summary.dump(2) << "\n";
    }

    std::cout << summary.dump(2) << "\n";
    return (e07.all_expectations_met && e15.all_expectations_met && e19.all_expectations_met &&
            e25_res.all_expectations_met && e25_deterministic && e25_rtl_mismatches == 0U)
               ? 0
               : 1;
}
