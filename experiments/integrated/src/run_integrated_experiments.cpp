#include "chronos/core/provenance.hpp"
#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/models/controllers.hpp"
#include "chronos/models/thermal_plant.hpp"
#include "chronos/network/virtual_can_bus.hpp"
#include "chronos/realtime/task_types.hpp"

#if CHRONOS_HAS_VERILATOR
#include "chronos/cosim/chronos_system_cosim.hpp"
#include "chronos/cosim/equivalence_checker.hpp"
#include "chronos/cosim/safety_supervisor_rtl_devs.hpp"
#include "chronos/cosim/verilator_safety_bridge.hpp"
#endif

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace core = chronos::core;
namespace devs = chronos::devs;
namespace models = chronos::models;
namespace net = chronos::network;
namespace rt = chronos::realtime;
namespace fs = std::filesystem;

namespace {

devs::ChronosDevsConfig make_integrated_base(double sample_s = 0.05) {
    devs::ChronosDevsConfig cfg;
    cfg.enable_integrated_rt_can = true;
    cfg.sample_period_ns = core::seconds_to_ns(sample_s);
    cfg.sensor_params.sampling_period_s = sample_s;
    cfg.sensor_params.noise_stddev_c = 0.02;
    cfg.sensor_params.seed = 9101ULL;
    cfg.can_config.bitrate_bps = 500'000U;
    cfg.can_config.seed = 9201ULL;

    const auto [kp, ki] = models::PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.setpoint_c = 35.0;
    cfg.controller_config.pi_params.kp = kp;
    cfg.controller_config.pi_params.ki = ki;
    cfg.controller_config.pi_params.sample_time_s = sample_s;
    cfg.controller_config.pi_params.stale_timeout_s = 1.0;

    cfg.safety_config.watchdog_timeout_s = 0.250;
    cfg.safety_config.deadline_limit_s = 0.050;
    return cfg;
}

models::ControlPerformanceMetrics extract_control_metrics(
    const std::vector<devs::PlantTemperatureMsg>& plants,
    const std::vector<devs::TelemetryLogMsg>& telems,
    double settle_band_c = 0.5,
    double steady_win_s = 15.0) {
    std::vector<models::ControlTrajectorySample> traj;
    traj.reserve(plants.size());
    std::size_t tidx = 0U;
    double last_u = 0.0;
    for (const auto& p : plants) {
        while (tidx < telems.size() && telems[tidx].time_ns <= p.time_ns) {
            last_u = telems[tidx].effective_duty;
            ++tidx;
        }
        traj.push_back(models::ControlTrajectorySample{
            core::ns_to_seconds(p.time_ns), p.temperature_c, 35.0, last_u});
    }
    return models::compute_control_metrics(traj, settle_band_c, steady_win_s);
}

rt::TaskSpec make_task(std::uint32_t id,
                       const std::string& name,
                       core::SimTimeNs period_ns,
                       core::SimTimeNs wcet_ns,
                       core::SimTimeNs deadline_ns,
                       bool periodic) {
    rt::TaskSpec t;
    t.task_id = id;
    t.name = name;
    t.period_ns = period_ns;
    t.wcet_ns = wcet_ns;
    t.deadline_ns = deadline_ns;
    t.periodic_enabled = periodic;
    return t;
}

[[nodiscard]] nlohmann::json serialize_fault_list(const std::vector<devs::ScheduledFaultItem>& items) {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& item : items) {
        if (item.is_thermal_disturbance) {
            arr.push_back({
                {"kind", "thermal_disturbance"},
                {"time_ns", item.disturbance.time_ns},
                {"has_heat", item.disturbance.has_heat},
                {"heat_power_w", item.disturbance.heat_power_w},
                {"has_ambient", item.disturbance.has_ambient},
                {"ambient_temp_c", item.disturbance.ambient_temp_c},
            });
        } else {
            arr.push_back({
                {"kind", "fault_command"},
                {"time_ns", item.fault.time_ns},
                {"fault_id", item.fault.fault_id},
                {"target", static_cast<int>(item.fault.target)},
                {"action", static_cast<int>(item.fault.action)},
                {"param", item.fault.param},
            });
        }
    }
    return arr;
}

[[nodiscard]] nlohmann::json serialize_devs_config(const devs::ChronosDevsConfig& cfg) {
    nlohmann::json tasks = nlohmann::json::array();
    for (const auto& t : cfg.scheduler_tasks) {
        tasks.push_back({
            {"task_id", t.task_id},
            {"name", t.name},
            {"period_ns", t.period_ns},
            {"wcet_ns", t.wcet_ns},
            {"deadline_ns", t.deadline_ns},
            {"periodic_enabled", t.periodic_enabled},
        });
    }
    nlohmann::json bg_flows = nlohmann::json::array();
    for (const auto& fl : cfg.can_background_flows) {
        bg_flows.push_back({
            {"cob_id", fl.cob_id},
            {"dlc", fl.dlc},
            {"period_ns", fl.period_ns},
            {"deadline_ns", fl.deadline_ns},
            {"jitter_ns", fl.jitter_ns},
        });
    }
    nlohmann::json cmds = nlohmann::json::array();
    for (const auto& c : cfg.experiment_commands) {
        cmds.push_back({
            {"time_ns", c.time_ns},
            {"has_setpoint", c.has_setpoint},
            {"setpoint_c", c.setpoint_c},
            {"clear_faults", c.clear_faults},
            {"soft_reset", c.soft_reset},
        });
    }
    const auto& p = cfg.plant_params;
    const auto& s = cfg.sensor_params;
    const auto& pi = cfg.controller_config.pi_params;
    const auto& hy = cfg.controller_config.hyst_params;
    const auto& sc = cfg.safety_config;
    const auto& can = cfg.can_config;
    return {
        {"sample_period_ns", cfg.sample_period_ns},
        {"enable_integrated_rt_can", cfg.enable_integrated_rt_can},
        {"scheduling_policy", static_cast<int>(cfg.scheduling_policy)},
        {"resource_protocol", static_cast<int>(cfg.resource_protocol)},
        {"context_switch_overhead_ns", cfg.context_switch_overhead_ns},
        {"control_task_id", cfg.control_task_id},
        {"sensor_can_cob_id", cfg.sensor_can_cob_id},
        {"plant_params",
         {
             {"ambient_temp_c", p.ambient_temp_c},
             {"initial_temp_c", p.initial_temp_c},
             {"setpoint_c", p.setpoint_c},
             {"thermal_resistance_k_w", p.thermal_resistance_k_w},
             {"thermal_capacitance_j_k", p.thermal_capacitance_j_k},
             {"nominal_heat_power_w", p.nominal_heat_power_w},
             {"max_cooling_power_w", p.max_cooling_power_w},
             {"warning_threshold_c", p.warning_threshold_c},
             {"critical_threshold_c", p.critical_threshold_c},
             {"fan_conductance_w_per_k", p.fan_conductance_w_per_k},
             {"cooling_mode",
              p.cooling_mode == models::CoolingModelMode::ConvectiveAmbientLimited
                  ? "ConvectiveAmbientLimited"
                  : "ActiveConstantPower"},
         }},
        {"sensor_params",
         {
             {"sampling_period_s", s.sampling_period_s},
             {"noise_stddev_c", s.noise_stddev_c},
             {"quantization_step_c", s.quantization_step_c},
             {"bias_c", s.bias_c},
             {"min_valid_c", s.min_valid_c},
             {"max_valid_c", s.max_valid_c},
             {"seed", s.seed},
         }},
        {"controller_config",
         {
             {"mode", static_cast<int>(cfg.controller_config.mode)},
             {"compute_delay_ns", cfg.controller_config.compute_delay_ns},
             {"deadline_limit_ns", cfg.controller_config.deadline_limit_ns},
             {"pi_params",
              {
                  {"setpoint_c", pi.setpoint_c},
                  {"kp", pi.kp},
                  {"ki", pi.ki},
                  {"sample_time_s", pi.sample_time_s},
                  {"anti_windup_enabled", pi.anti_windup_enabled},
                  {"ema_alpha", pi.ema_alpha},
                  {"stale_timeout_s", pi.stale_timeout_s},
                  {"safe_fallback_duty", pi.safe_fallback_duty},
                  {"integration_policy", static_cast<int>(pi.integration_policy)},
              }},
             {"hyst_params",
              {
                  {"setpoint_c", hy.setpoint_c},
                  {"hysteresis_half_band_c", hy.hysteresis_half_band_c},
                  {"low_duty", hy.low_duty},
                  {"high_duty", hy.high_duty},
              }},
         }},
        {"can_config",
         {
             {"bitrate_bps", can.bitrate_bps},
             {"stuffing_model", static_cast<int>(can.stuffing_model)},
             {"frame_drop_probability", can.frame_drop_probability},
             {"frame_error_retry_probability", can.frame_error_retry_probability},
             {"max_retransmissions", can.max_retransmissions},
             {"max_tx_queue_frames", can.max_tx_queue_frames},
             {"seed", can.seed},
         }},
        {"can_background_flows", bg_flows},
        {"scheduler_tasks", tasks},
        {"safety_config",
         {
             {"warn_thresh_q8_8", sc.warn_thresh_q8_8},
             {"crit_thresh_q8_8", sc.crit_thresh_q8_8},
             {"min_valid_q8_8", sc.min_valid_q8_8},
             {"max_valid_q8_8", sc.max_valid_q8_8},
             {"safe_duty_per_mille", sc.safe_duty_per_mille},
             {"watchdog_timeout_s", sc.watchdog_timeout_s},
             {"deadline_limit_s", sc.deadline_limit_s},
             {"initialize_settle_s", sc.initialize_settle_s},
             {"watchdog_enabled", sc.watchdog_enabled},
             {"deadline_monitor_enabled", sc.deadline_monitor_enabled},
         }},
        {"enable_frozen_sensor_monitor", cfg.enable_frozen_sensor_monitor},
        {"enable_redundant_sensor", cfg.enable_redundant_sensor},
        {"redundant_sensor_seed", cfg.redundant_sensor_params.seed},
        {"frozen_monitor_mode", static_cast<int>(cfg.frozen_monitor_config.mode)},
        {"faults", serialize_fault_list(cfg.faults)},
        {"redundant_sensor_faults", serialize_fault_list(cfg.redundant_sensor_faults)},
        {"experiment_commands", cmds},
    };
}

#if CHRONOS_HAS_VERILATOR
[[nodiscard]] nlohmann::json serialize_cosim_config(const chronos::cosim::CoSimConfig& cc) {
    return {
        {"mode", cc.mode == chronos::cosim::CoSimMode::CycleAccurate ? "CycleAccurate" : "HybridScaledClock"},
        {"bus_mode", cc.bus_mode == chronos::cosim::CoSimBusMode::SpiMode0 ? "SpiMode0" : "MmioDirect"},
        {"cycle_accurate_clk_hz", cc.cycle_accurate_clk_hz},
        {"cycle_accurate_tick_div", cc.cycle_accurate_tick_div},
        {"hybrid_clk_hz", cc.hybrid_clk_hz},
        {"hybrid_tick_div", cc.hybrid_tick_div},
        {"spi_half_div_cycles", cc.spi_half_div_cycles},
        {"watchdog_timeout_s", cc.safety_config.watchdog_timeout_s},
        {"deadline_limit_s", cc.safety_config.deadline_limit_s},
    };
}
#endif

class ExperimentRunSession {
  public:
    ExperimentRunSession(fs::path out_dir,
                         std::string exp_id,
                         std::uint64_t seed,
                         nlohmann::json config_summary,
                         nlohmann::json full_resolved_config)
        : out_dir_(std::move(out_dir)),
          exp_id_(std::move(exp_id)),
          seed_(seed),
          config_summary_(std::move(config_summary)),
          full_resolved_config_(std::move(full_resolved_config)),
          resolved_rel_("resolved_configs/" + exp_id_ + "_resolved_config.json"),
          src_prov_(core::capture_source_provenance()) {
        full_resolved_config_["config_completeness"] = "full_resolved";
        config_summary_["config_completeness"] = "partial_human_summary";
        const fs::path resolved_dir = out_dir_ / "resolved_configs";
        fs::create_directories(resolved_dir);
        const fs::path resolved_path = out_dir_ / resolved_rel_;
        {
            std::ofstream rf(resolved_path);
            rf << std::setw(2) << full_resolved_config_ << '\n';
        }
        config_hash_ = core::Sha256::hash_file(resolved_path).substr(0U, 16U);
        run_id_ = core::make_experiment_run_id(exp_id_, config_hash_, seed_);
        start_utc_ = core::utc_timestamp_iso8601();
        write_manifest("running", "", nlohmann::json::object(), "", "", "");
    }

    ExperimentRunSession(const ExperimentRunSession&) = delete;
    ExperimentRunSession& operator=(const ExperimentRunSession&) = delete;

    ~ExperimentRunSession() {
        if (!finalized_) {
            write_manifest("incomplete", core::utc_timestamp_iso8601(),
                           nlohmann::json::object(), "", "", "");
        }
    }

    [[nodiscard]] nlohmann::json finalize(const std::vector<fs::path>& raw_files,
                                          bool criteria_passed,
                                          nlohmann::json payload) {
        finalized_ = true;
        const std::string end_utc = core::utc_timestamp_iso8601();

        nlohmann::json file_hashes = nlohmann::json::object();
        bool all_files_present = !raw_files.empty();
        for (const auto& p : raw_files) {
            if (fs::exists(p)) {
                file_hashes[p.filename().string()] = core::Sha256::hash_file(p).substr(0U, 16U);
            } else {
                all_files_present = false;
            }
        }
        const bool effective_passed = criteria_passed && all_files_present;
        const std::string status_str = effective_passed ? "passed" : "failed";

        const fs::path sum_dir = out_dir_ / "summaries";
        fs::create_directories(sum_dir);
        const std::string sum_rel = "summaries/" + exp_id_ + "_summary.json";
        const fs::path sum_path = out_dir_ / sum_rel;
        {
            std::ofstream sf(sum_path);
            sf << std::setw(2) << payload << '\n';
        }
        const std::string summary_file_hash = core::Sha256::hash_file(sum_path).substr(0U, 16U);
        const std::string files_bundle_hash = core::compute_file_bundle_hash(raw_files);
        const std::string result_hash =
            core::Sha256::hash_string(summary_file_hash + "|" + files_bundle_hash).substr(0U, 16U);

        write_manifest(status_str, end_utc, file_hashes, summary_file_hash, result_hash, sum_rel);

        payload["run_id"] = run_id_;
        payload["execution_start_utc"] = start_utc_;
        payload["execution_timestamp_utc"] = end_utc;
        payload["actual_seed"] = seed_;
        payload["config_completeness"] = "full_resolved";
        payload["resolved_config_file"] = resolved_rel_;
        payload["resolved_config_hash"] = config_hash_;
        payload["config_hash"] = config_hash_;
        payload["summary_hash"] = summary_file_hash;
        payload["summary_file"] = sum_rel;
        payload["result_hash"] = result_hash;
        payload["source_revision"] = src_prov_.source_revision;
        payload["source_tree_hash"] = src_prov_.source_tree_hash;
        payload["compiler_version"] = src_prov_.compiler_version;
        payload["simulator_version"] = src_prov_.simulator_version;
        payload["raw_result_files"] = file_hashes;
        payload["status"] = status_str;
        return payload;
    }

  private:
    void write_manifest(const std::string& status_str,
                        const std::string& end_utc,
                        const nlohmann::json& file_hashes,
                        const std::string& summary_hash,
                        const std::string& result_hash,
                        const std::string& summary_file) const {
        nlohmann::json manifest = {
            {"experiment_id", exp_id_},
            {"run_id", run_id_},
            {"execution_start_utc", start_utc_},
            {"execution_timestamp_utc", end_utc},
            {"actual_seed", seed_},
            {"config_completeness", "full_resolved"},
            {"resolved_config_file", resolved_rel_},
            {"resolved_config_hash", config_hash_},
            {"config_summary_scope", "partial_human_summary"},
            {"config_summary", config_summary_},
            {"canonical_config", full_resolved_config_},
            {"config_hash", config_hash_},
            {"summary_file", summary_file},
            {"summary_hash", summary_hash},
            {"result_hash", result_hash},
            {"raw_result_files", file_hashes},
            {"source_revision", src_prov_.source_revision},
            {"working_tree_dirty", src_prov_.working_tree_dirty},
            {"source_tree_hash", src_prov_.source_tree_hash},
            {"compiler_version", src_prov_.compiler_version},
            {"simulator_version", src_prov_.simulator_version},
            {"status", status_str},
        };
        const fs::path manifest_dir = out_dir_ / "execution_manifests";
        fs::create_directories(manifest_dir);
        std::ofstream mf(manifest_dir / (exp_id_ + "_manifest.json"));
        mf << std::setw(2) << manifest << '\n';
    }

    fs::path out_dir_;
    std::string exp_id_;
    std::uint64_t seed_;
    nlohmann::json config_summary_;
    nlohmann::json full_resolved_config_;
    std::string resolved_rel_;
    core::SourceProvenance src_prov_;
    std::string config_hash_;
    std::string run_id_;
    std::string start_utc_;
    bool finalized_ = false;
};

// E26: RMS vs EDF multi-taskset evaluation (feasible, constrained-deadline inversion, & overload)
nlohmann::json run_e26_rms_vs_edf(const fs::path& out_dir) {
    const nlohmann::json config_summary = {
        {"experiment_id", "E26"},
        {"duration_s", 120.0},
        {"sample_period_s", 0.05},
        {"seed", 9101ULL},
        {"taskset_ids", {"A_feasible_low_util", "B_constrained_ctrl_deadline", "C_overload_domino"}},
        {"cooling_modes_compared", {"ActiveConstantPower", "ConvectiveAmbientLimited"}},
    };
    nlohmann::json primary_policies = nlohmann::json::array();
    nlohmann::json taskset_results = nlohmann::json::array();

    struct TasksetCase {
        std::string id;
        std::string label;
        double dl_limit_s;
        std::vector<rt::TaskSpec> tasks;
        std::string note;
    };

    const std::vector<TasksetCase> cases = {
        {
            "A_feasible_low_util",
            "Harmonious low utilization (U=0.45 <= U_LL=0.780)",
            0.050,
            {
                make_task(1U, "safety_mon", core::ms_to_ns(10), core::ms_to_ns(1), core::ms_to_ns(10), true),
                make_task(2U, "comm_proc", core::ms_to_ns(20), core::ms_to_ns(3), core::ms_to_ns(20), true),
                make_task(4U, "control_pi", core::ms_to_ns(50), core::ms_to_ns(10), core::ms_to_ns(50), false),
            },
            "Both RMS and EDF schedule U <= Liu-Layland bound cleanly (0 misses).",
        },
        {
            "B_constrained_ctrl_deadline",
            "Tight control deadline inversion (D_ctrl=15ms < T_ctrl=50ms)",
            0.015,
            {
                make_task(1U, "safety_mon", core::ms_to_ns(10), core::ms_to_ns(4), core::ms_to_ns(10), true),
                make_task(2U, "comm_proc", core::ms_to_ns(12), core::ms_to_ns(4), core::ms_to_ns(12), true),
                make_task(4U, "control_pi", core::ms_to_ns(50), core::ms_to_ns(4), core::ms_to_ns(15), false),
            },
            "RMS assigns lowest priority to T=50ms ignoring D=15ms; EDF meets D=15ms.",
        },
        {
            "C_overload_domino",
            "Sustained CPU overload (U=1.16 > 1.0)",
            0.050,
            {
                make_task(1U, "safety_mon", core::ms_to_ns(10), core::ms_to_ns(4), core::ms_to_ns(10), true),
                make_task(2U, "comm_proc", core::ms_to_ns(12), core::ms_to_ns(5), core::ms_to_ns(12), true),
                make_task(4U, "control_pi", core::ms_to_ns(50), core::ms_to_ns(17), core::ms_to_ns(50), false),
            },
            "Under U>1 overload, RMS isolates misses to lowest-priority control while protecting safety_mon; EDF spreads domino misses across high-rate tasks.",
        },
    };

    nlohmann::json resolved_variants = nlohmann::json::array();
    for (const auto& tc : cases) {
        for (auto pol : {rt::SchedulingPolicy::RateMonotonic, rt::SchedulingPolicy::EarliestDeadlineFirst}) {
            auto cfg = make_integrated_base(0.05);
            cfg.safety_config.deadline_limit_s = tc.dl_limit_s;
            cfg.scheduler_tasks = tc.tasks;
            cfg.scheduling_policy = pol;
            resolved_variants.push_back({
                {"taskset_id", tc.id},
                {"policy", pol == rt::SchedulingPolicy::RateMonotonic ? "RMS" : "EDF"},
                {"horizon_s", 120.0},
                {"devs_config", serialize_devs_config(cfg)},
            });
        }
    }
    {
        auto phys_cfg = make_integrated_base(0.05);
        phys_cfg.plant_params.cooling_mode = models::CoolingModelMode::ConvectiveAmbientLimited;
        resolved_variants.push_back({
            {"variant", "physical_convective_fan_baseline"},
            {"horizon_s", 120.0},
            {"devs_config", serialize_devs_config(phys_cfg)},
        });
    }
    const nlohmann::json full_resolved = {
        {"experiment_id", "E26"},
        {"seed", 9101ULL},
        {"variants", resolved_variants},
    };
    ExperimentRunSession session(out_dir, "E26", 9101ULL, config_summary, full_resolved);
    std::ofstream csv(out_dir / "e26_rms_vs_edf_thermal.csv");
    csv << "taskset,policy,time_s,plant_temp_c,effective_duty,deadline_misses,failsafe_events\n";

    for (const auto& tc : cases) {
        for (auto pol : {rt::SchedulingPolicy::RateMonotonic, rt::SchedulingPolicy::EarliestDeadlineFirst}) {
            auto cfg = make_integrated_base(0.05);
            cfg.safety_config.deadline_limit_s = tc.dl_limit_s;
            cfg.scheduler_tasks = tc.tasks;
            cfg.scheduling_policy = pol;

            auto sys = std::make_shared<devs::ChronosDevsSystem>("e26_" + tc.id, cfg);
            cadmium::RootCoordinator root(sys);
            root.start();
            root.simulate(120.0 + 1e-9);
            root.stop();

            const auto& log = sys->logger->current_state();
            const auto m = extract_control_metrics(log.plant_records, log.telemetry_records);

            std::uint64_t ctrl_dl_misses = 0U;
            std::uint64_t safety_dl_misses = 0U;
            std::uint64_t comm_dl_misses = 0U;
            double sum_resp_ms = 0.0;
            std::uint64_t ctrl_comp = 0U;
            for (const auto& ev : log.task_records) {
                if (ev.kind == rt::TaskEventKind::DeadlineBound && ev.deadline_missed) {
                    if (ev.task_id == 4U) ++ctrl_dl_misses;
                    else if (ev.task_id == 1U) ++safety_dl_misses;
                    else if (ev.task_id == 2U) ++comm_dl_misses;
                }
                if (ev.task_id == 4U && ev.kind == rt::TaskEventKind::TaskCompletion) {
                    sum_resp_ms += static_cast<double>(ev.response_time_ns) * 1.0e-6;
                    ++ctrl_comp;
                }
            }
            std::uint64_t failsafe_entries = 0U;
            for (const auto& tm : log.telemetry_records) {
                if (tm.safety_state == models::SafetyState::FailSafe) {
                    ++failsafe_entries;
                }
            }

            const std::string p_name =
                (pol == rt::SchedulingPolicy::RateMonotonic) ? "RMS" : "EDF";
            if (tc.id == "B_constrained_ctrl_deadline") {
                std::size_t tidx = 0U;
                double last_u = 0.0;
                for (std::size_t k = 0U; k < log.plant_records.size(); k += 5U) {
                    const auto& pl = log.plant_records[k];
                    while (tidx < log.telemetry_records.size() &&
                           log.telemetry_records[tidx].time_ns <= pl.time_ns) {
                        last_u = log.telemetry_records[tidx].effective_duty;
                        ++tidx;
                    }
                    csv << tc.id << "," << p_name << "," << std::fixed << std::setprecision(4)
                        << core::ns_to_seconds(pl.time_ns) << "," << pl.temperature_c << "," << last_u
                        << "," << ctrl_dl_misses << "," << failsafe_entries << "\n";
                }
            }

            nlohmann::json row = {
                {"taskset", tc.id},
                {"policy", p_name},
                {"iae_c_s", m.iae_c_s},
                {"final_temp_c", m.final_temp_c},
                {"max_temp_c", m.max_temp_c},
                {"mean_control_response_ms", ctrl_comp > 0U ? (sum_resp_ms / static_cast<double>(ctrl_comp)) : 0.0},
                {"control_deadline_misses", ctrl_dl_misses},
                {"safety_mon_deadline_misses", safety_dl_misses},
                {"comm_proc_deadline_misses", comm_dl_misses},
                {"failsafe_records", failsafe_entries},
                {"rtl_or_ref_dl_latched",
                 (sys->control_safety->safety->current_state().last_status.latched_faults &
                  models::FaultFlagBit::kDeadlineMiss) != 0U},
            };
            taskset_results.push_back(row);
            if (tc.id == "B_constrained_ctrl_deadline") {
                primary_policies.push_back(row);
            }
        }
    }

    // Physical fan cooling contrast: ConvectiveAmbientLimited cannot cool below Tamb = 25.0C.
    models::ThermalParameters fan_params;
    fan_params.cooling_mode = models::CoolingModelMode::ConvectiveAmbientLimited;
    models::ThermalPlant fan_plant(fan_params);
    for (int step = 0; step < 2400; ++step) {
        fan_plant.step(0.05, models::ThermalInputs{25.0, 60.0, 1.0});
    }
    const double physical_fan_min_temp_c = fan_plant.state().temperature_c;

    const fs::path csv_path = out_dir / "e26_rms_vs_edf_thermal.csv";
    csv.close();

    bool e26_ok = (physical_fan_min_temp_c >= 25.0) && (taskset_results.size() == 6U);
    for (const auto& r : taskset_results) {
        const auto ts_name = r.at("taskset").get<std::string>();
        const auto pol_name = r.at("policy").get<std::string>();
        if (ts_name == "A_feasible_low_util" && r.at("control_deadline_misses").get<std::uint64_t>() != 0U) {
            e26_ok = false;
        }
        if (ts_name == "B_constrained_ctrl_deadline" && pol_name == "RMS" &&
            r.at("control_deadline_misses").get<std::uint64_t>() == 0U) {
            e26_ok = false;
        }
        if (ts_name == "B_constrained_ctrl_deadline" && pol_name == "EDF" &&
            r.at("control_deadline_misses").get<std::uint64_t>() != 0U) {
            e26_ok = false;
        }
        if (ts_name == "C_overload_domino" && pol_name == "RMS" &&
            r.at("safety_mon_deadline_misses").get<std::uint64_t>() != 0U) {
            e26_ok = false;
        }
        if (ts_name == "C_overload_domino" && pol_name == "EDF" &&
            r.at("safety_mon_deadline_misses").get<std::uint64_t>() == 0U) {
            e26_ok = false;
        }
    }

    return session.finalize(
        {csv_path},
        e26_ok,
        {
            {"experiment_id", "E26"},
            {"title", "RMS vs EDF Across Feasible, Constrained-Deadline, and Overload Workloads"},
            {"provenance_type", "Simulated result (Cadmium DEVS + OnlineCpuScheduler + VirtualCanBus)"},
            {"results", primary_policies},
            {"tasksets", taskset_results},
            {"physical_convective_fan_steady_temp_c", physical_fan_min_temp_c},
            {"thermal_abstraction_note",
             "Default E01-E33 plant uses ActiveConstantPower (refrigerated/active sink allowing T < Tamb during u=1 fail-safe); ConvectiveAmbientLimited confirms a physical air fan plateaus at " +
                 std::to_string(physical_fan_min_temp_c) + " C >= 25.0 C ambient."},
        });
}

// E27: High-priority CAN contention separating control traffic (0x120) from background (0x040)
nlohmann::json run_e27_can_contention(const fs::path& out_dir) {
    const nlohmann::json config_summary = {
        {"experiment_id", "E27"},
        {"bitrate_bps", 250'000U},
        {"duration_s", 80.0},
        {"seed", 9201ULL},
        {"bg_periods_us", {0, 1200, 600, 500, 280}},
    };
    nlohmann::json cases = nlohmann::json::array();

    struct Scenario {
        std::string name;
        int period_us;
    };
    const std::vector<Scenario> scenarios = {
        {"baseline_idle", 0},
        {"moderate_contention", 1200},
        {"heavy_sub_sat", 600},
        {"overload_500us", 500},
        {"saturated_280us", 280},
    };
    nlohmann::json resolved_variants = nlohmann::json::array();
    for (const auto& sc : scenarios) {
        auto cfg = make_integrated_base(0.05);
        cfg.can_config.bitrate_bps = 250'000U;
        if (sc.period_us > 0) {
            cfg.can_background_flows = {
                net::CanFlowSpec{0x040U, 8U, static_cast<core::SimTimeNs>(sc.period_us) * 1000LL,
                                 static_cast<core::SimTimeNs>(sc.period_us) * 1000LL, 0},
            };
        }
        resolved_variants.push_back({
            {"scenario", sc.name},
            {"horizon_s", 80.0},
            {"devs_config", serialize_devs_config(cfg)},
        });
    }
    const nlohmann::json full_resolved = {
        {"experiment_id", "E27"},
        {"seed", 9201ULL},
        {"variants", resolved_variants},
    };
    ExperimentRunSession session(out_dir, "E27", 9201ULL, config_summary, full_resolved);
    std::ofstream csv(out_dir / "e27_can_contention_thermal.csv");
    csv << "scenario,bg_period_us,can_util,ctrl_enq,ctrl_deliv,ctrl_drop,ctrl_loss_ratio,"
           "ctrl_mean_can_lat_ms,ctrl_p95_can_lat_ms,mean_can_lat_ms,p95_can_lat_ms,"
           "max_queue_occ,iae_c_s,final_temp_c\n";

    for (const auto& sc : scenarios) {
        auto cfg = make_integrated_base(0.05);
        cfg.can_config.bitrate_bps = 250'000U;
        if (sc.period_us > 0) {
            cfg.can_background_flows = {
                net::CanFlowSpec{0x040U, 8U, static_cast<core::SimTimeNs>(sc.period_us) * 1000LL,
                                 static_cast<core::SimTimeNs>(sc.period_us) * 1000LL, 0},
            };
        }
        auto sys = std::make_shared<devs::ChronosDevsSystem>("e27_" + sc.name, cfg);
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(80.0 + 1e-9);
        root.stop();

        const auto& log = sys->logger->current_state();
        const auto cm = extract_control_metrics(log.plant_records, log.telemetry_records);
        const core::SimTimeNs dur_ns = core::seconds_to_ns(80.0);
        const auto all_st = sys->can_network->current_state().bus.compute_stats(dur_ns);
        const auto ctrl_st =
            sys->can_network->current_state().bus.compute_stats_for_cob(cfg.sensor_can_cob_id, dur_ns);
        const auto bg_st = sys->can_network->current_state().bus.compute_stats_for_cob(0x040U, dur_ns);
        const bool survivor_bias = (all_st.dropped_count > 0U || ctrl_st.dropped_count > 0U);

        csv << sc.name << "," << sc.period_us << "," << all_st.bus_utilization << ","
            << ctrl_st.enqueued_count << "," << ctrl_st.delivered_count << "," << ctrl_st.dropped_count
            << "," << ctrl_st.loss_ratio << "," << ctrl_st.mean_latency_ns * 1e-6 << ","
            << ctrl_st.p95_latency_ns * 1e-6 << "," << all_st.mean_latency_ns * 1e-6 << ","
            << all_st.p95_latency_ns * 1e-6 << "," << all_st.max_queue_occupancy << ","
            << cm.iae_c_s << "," << cm.final_temp_c << "\n";

        cases.push_back({
            {"scenario", sc.name},
            {"bg_period_us", sc.period_us},
            {"bus_utilization", all_st.bus_utilization},
            {"mean_can_latency_ms", all_st.mean_latency_ns * 1e-6},
            {"p95_can_latency_ms", all_st.p95_latency_ns * 1e-6},
            {"ctrl_enqueued_frames", ctrl_st.enqueued_count},
            {"ctrl_delivered_frames", ctrl_st.delivered_count},
            {"ctrl_dropped_frames", ctrl_st.dropped_count},
            {"ctrl_loss_ratio", ctrl_st.loss_ratio},
            {"ctrl_mean_can_latency_ms", ctrl_st.mean_latency_ns * 1e-6},
            {"ctrl_p95_can_latency_ms", ctrl_st.p95_latency_ns * 1e-6},
            {"bg_delivered_frames", bg_st.delivered_count},
            {"bg_dropped_frames", bg_st.dropped_count},
            {"bg_mean_can_latency_ms", bg_st.mean_latency_ns * 1e-6},
            {"delivered_frames", all_st.delivered_count},
            {"dropped_frames", all_st.dropped_count},
            {"survivor_bias_present", survivor_bias},
            {"iae_c_s", cm.iae_c_s},
            {"final_temp_c", cm.final_temp_c},
        });
    }

    const fs::path csv_path = out_dir / "e27_can_contention_thermal.csv";
    csv.close();

    bool e27_ok = (cases.size() == 5U);
    if (e27_ok) {
        const auto& base = cases[0];
        const auto& heavy = cases[2];
        const auto& ov500 = cases[3];
        const auto& sat280 = cases[4];
        e27_ok = (heavy.at("ctrl_p95_can_latency_ms").get<double>() >
                  base.at("ctrl_p95_can_latency_ms").get<double>()) &&
                 (sat280.at("ctrl_delivered_frames").get<std::uint64_t>() == 0U) &&
                 (sat280.at("ctrl_loss_ratio").get<double>() > 0.7) &&
                 (sat280.at("survivor_bias_present").get<bool>()) &&
                 (sat280.at("dropped_frames").get<std::uint64_t>() >
                  ov500.at("dropped_frames").get<std::uint64_t>()) &&
                 (sat280.at("mean_can_latency_ms").get<double>() <
                  ov500.at("mean_can_latency_ms").get<double>());
    }

    return session.finalize(
        {csv_path},
        e27_ok,
        {
            {"experiment_id", "E27"},
            {"title", "CAN Contention Separating Control Sensor (0x120) vs Background Traffic"},
            {"provenance_type", "Simulated result (VirtualCanBus + OnlineCpuScheduler DEVS)"},
            {"cases", cases},
            {"survivor_bias_note",
             "Delivered latency averages condition on non-dropped frames; at saturated utilization when drops > 0, lower aggregate mean latency reflects dropped-frame censoring rather than improved QoS."},
        });
}

// E28: CPU overload triggering authentic Verilator FPGA RTL deadline violations
nlohmann::json run_e28_cpu_overload_rtl(const fs::path& out_dir) {
    nlohmann::json points = nlohmann::json::array();
    std::ofstream csv(out_dir / "e28_cpu_overload_rtl_deadline.csv");
    csv << "extra_wcet_ms,max_response_ms,scheduler_misses,rtl_dl_latched,rtl_state,eff_duty\n";

    for (double extra_ms : {0.0, 15.0, 30.0, 55.0}) {
        auto cfg = make_integrated_base(0.05);
        cfg.safety_config.deadline_limit_s = 0.050;
        cfg.faults.push_back(devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(1.0), 10U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerComputeDelayMs, extra_ms},
            {},
            false,
        });

#if CHRONOS_HAS_VERILATOR
        chronos::cosim::CoSimConfig cosim_cfg;
        cosim_cfg.mode = chronos::cosim::CoSimMode::HybridScaledClock;
        cosim_cfg.safety_config = cfg.safety_config;
        auto sys = std::make_shared<chronos::cosim::ChronosDevsRtlSystem>("e28_rtl", cfg, cosim_cfg);
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(4.0 + 1e-9);
        root.stop();

        const auto& log = sys->logger->current_state();
        double max_resp_ms = 0.0;
        std::uint64_t dl_misses = 0U;
        for (const auto& ev : log.task_records) {
            if (ev.task_id == 4U && ev.kind == rt::TaskEventKind::TaskCompletion) {
                max_resp_ms = std::max(max_resp_ms, static_cast<double>(ev.response_time_ns) * 1e-6);
            }
            if (ev.task_id == 4U && ev.kind == rt::TaskEventKind::DeadlineBound && ev.deadline_missed) {
                ++dl_misses;
            }
        }
        const auto rtl_snap = sys->control_safety->safety->current_state().rtl->snapshot();
        const bool rtl_dl = (rtl_snap.latched_faults & models::FaultFlagBit::kDeadlineMiss) != 0U;

        csv << extra_ms << "," << max_resp_ms << "," << dl_misses << ","
            << (rtl_dl ? 1 : 0) << "," << models::to_string(rtl_snap.safety_state) << ","
            << rtl_snap.eff_duty_per_mille << "\n";

        points.push_back({
            {"extra_wcet_ms", extra_ms},
            {"max_control_response_ms", max_resp_ms},
            {"scheduler_deadline_misses", dl_misses},
            {"rtl_deadline_latched", rtl_dl},
            {"rtl_final_state", models::to_string(rtl_snap.safety_state)},
            {"rtl_eff_duty_pm", rtl_snap.eff_duty_per_mille},
        });
#endif
    }

    return {
        {"experiment_id", "E28"},
        {"title", "CPU Overload Triggering Genuine Verilator FPGA Deadline Violations"},
        {"provenance_type", "RTL co-simulation result (Verilator + OnlineCpuScheduler + Cadmium DEVS)"},
        {"points", points},
    };
}

// E29: Combined packet loss, CPU overload, and watchdog suppression + recovery
nlohmann::json run_e29_combined_faults(const fs::path& out_dir) {
    auto cfg = make_integrated_base(0.05);
    cfg.faults = {
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::Network,
                                  devs::FaultAction::NetworkDropProb, 0.30},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(2.5), 2U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerComputeDelayMs, 55.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(3.0), 3U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerMissHeartbeat, 0.0},
            {},
            false},
        // Restore step-by-step and clear
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(4.5), 1U, devs::FaultTarget::Network,
                                  devs::FaultAction::NetworkRestore, 0.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(5.0), 2U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerRestore, 0.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(5.2), 3U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerRestore, 0.0},
            {},
            false},
        // Allow overloaded control queue backlog from [2.5s, 5.0s] to drain (~5.58s) before clearing faults.
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(6.0), 0U, devs::FaultTarget::SafetySupervisor,
                                  devs::FaultAction::SafetyClearFaults, 0.0},
            {},
            false},
    };

#if CHRONOS_HAS_VERILATOR
    chronos::cosim::CoSimConfig cosim_cfg;
    cosim_cfg.mode = chronos::cosim::CoSimMode::HybridScaledClock;
    cosim_cfg.safety_config = cfg.safety_config;
    auto sys = std::make_shared<chronos::cosim::ChronosDevsRtlSystem>("e29_rtl", cfg, cosim_cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(8.0 + 1e-9);
    root.stop();

    std::ofstream csv(out_dir / "e29_combined_faults_timeline.csv");
    csv << "time_s,plant_temp_c,eff_duty,safety_state,fault_flags\n";
    bool saw_dl = false, saw_wdt = false, recovered = false;
    for (const auto& t : sys->logger->current_state().telemetry_records) {
        if ((t.fault_flags & models::FaultFlagBit::kDeadlineMiss) != 0U) saw_dl = true;
        if ((t.fault_flags & models::FaultFlagBit::kWdtTimeout) != 0U) saw_wdt = true;
        if (t.time_ns >= core::seconds_to_ns(6.1) && t.safety_state == models::SafetyState::Normal &&
            !t.override_active) {
            recovered = true;
        }
        csv << core::ns_to_seconds(t.time_ns) << "," << t.temperature_c << ","
            << t.effective_duty << "," << models::to_string(t.safety_state) << ","
            << t.fault_flags << "\n";
    }

    return {
        {"experiment_id", "E29"},
        {"title", "Combined Packet Loss, CPU Overload, and Watchdog Suppression in RTL Co-Sim"},
        {"provenance_type", "RTL co-simulation result"},
        {"saw_deadline_miss", saw_dl},
        {"saw_watchdog_timeout", saw_wdt},
        {"dropped_can_frames", sys->network_dropped_count()},
        {"recovered_cleanly", recovered},
    };
#else
    return {{"experiment_id", "E29"}, {"status", "no_verilator"}};
#endif
}

// E30: Out-of-order, duplicate, stale, wraparound, and sequence-reset packet rejection
nlohmann::json run_e30_packet_rejection(const fs::path& out_dir) {
    models::PIParameters pp;
    pp.setpoint_c = 35.0;
    pp.kp = 0.25;
    pp.ki = 0.02;
    pp.sample_time_s = 0.05;
    pp.stale_timeout_s = 0.30;
    models::PIController pi(pp);

    std::ofstream csv(out_dir / "e30_packet_ordering_log.csv");
    csv << "step,arrival_s,sample_ts_s,seq,temperature_c,health,duty_command,integral_state\n";

    struct Stimulus {
        double arrival_s;
        double sample_ts_s;
        std::uint64_t seq;
        double temp_c;
        bool valid;
    };
    const auto u64max = std::numeric_limits<std::uint64_t>::max();
    const std::vector<Stimulus> stream = {
        {0.05, 0.05, u64max - 1ULL, 36.0, true},
        {0.10, 0.10, u64max, 36.2, true},
        {0.15, 0.15, 0ULL, 36.4, true},       // 64-bit wraparound -> accepted
        {0.20, 0.20, 1ULL, 36.6, true},
        {0.25, 0.25, 2ULL, 36.8, true},
        {0.27, 0.25, 2ULL, 48.0, true},       // duplicate seq -> rejected, hold
        {0.29, 0.20, 1ULL, 49.0, true},       // out-of-order past packet -> rejected, hold
        {0.35, 0.35, 50ULL, 37.0, true},      // forward jump -> accepted
        {0.40, 0.40, 1ULL, 37.2, true},       // sequence reset with newer ts -> accepted
        {0.42, 0.30, 49ULL, 52.0, true},      // delayed pre-reset epoch -> rejected
        {0.95, 0.40, 1ULL, 37.2, true},       // stale (>0.30s) -> StaleSensorFallback
    };

    for (std::size_t i = 0U; i < stream.size(); ++i) {
        const auto& s = stream[i];
        const auto dec = pi.update(s.arrival_s, models::TemperatureReading{
                                                    s.sample_ts_s, s.temp_c, 0, s.valid, s.seq});
        csv << i << "," << s.arrival_s << "," << s.sample_ts_s << "," << s.seq << ","
            << s.temp_c << "," << static_cast<int>(dec.health) << "," << dec.duty_command << ","
            << pi.integral_state() << "\n";
    }

    const auto& st = pi.packet_stats();
    return {
        {"experiment_id", "E30"},
        {"title", "Out-of-Order, Duplicate, Stale, Wraparound, and Reset Packet Verification"},
        {"provenance_type", "Mathematical/Unit execution result"},
        {"rejected_duplicates", st.rejected_duplicate},
        {"rejected_out_of_order", st.rejected_out_of_order},
        {"rejected_stale", st.rejected_stale},
        {"sequence_resets", st.sequence_resets},
    };
}

// E31: Multiple concurrent faults and strict ID-isolated independent recovery
nlohmann::json run_e31_fault_isolation(const fs::path& out_dir) {
    auto cfg = make_integrated_base(0.05);
    cfg.faults = {
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.0), 10U, devs::FaultTarget::Sensor, devs::FaultAction::SensorDisconnect, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.2), 11U, devs::FaultTarget::Sensor, devs::FaultAction::SensorOutOfRange, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.5), 999U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 10U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.0), 11U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.0), 20U, devs::FaultTarget::Controller, devs::FaultAction::ControllerComputeDelayMs, 12.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.2), 21U, devs::FaultTarget::Controller, devs::FaultAction::ControllerComputeDelayMs, 15.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 20U, devs::FaultTarget::Controller, devs::FaultAction::ControllerRestore, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.2), 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
    };

    auto sys = std::make_shared<devs::ChronosDevsSystem>("e31_iso", cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(5.0 + 1e-9);
    root.stop();

    std::ofstream csv(out_dir / "e31_concurrent_fault_isolation.csv");
    csv << "time_s,safety_state,fault_flags,eff_duty\n";
    bool stayed_isolated_at_2_5s = false;
    bool recovered_at_4_0s = false;
    for (const auto& t : sys->logger->current_state().telemetry_records) {
        csv << core::ns_to_seconds(t.time_ns) << "," << models::to_string(t.safety_state) << ","
            << t.fault_flags << "," << t.effective_duty << "\n";
        if (t.time_ns >= core::seconds_to_ns(2.4) && t.time_ns <= core::seconds_to_ns(2.8) &&
            t.safety_state == models::SafetyState::FailSafe) {
            stayed_isolated_at_2_5s = true;
        }
        if (t.time_ns >= core::seconds_to_ns(4.0) && t.safety_state == models::SafetyState::Normal) {
            recovered_at_4_0s = true;
        }
    }

    return {
        {"experiment_id", "E31"},
        {"title", "Concurrent Faults and Strict Fault-ID Isolated Recovery"},
        {"provenance_type", "Simulated result"},
        {"remaining_controller_overload_ms", static_cast<double>(sys->controller_overload_ns()) * 1e-6},
        {"sensor_11_isolated_until_3s", stayed_isolated_at_2_5s},
        {"recovered_after_all_cleared", recovered_at_4_0s},
    };
}

// E32: Dense simultaneous-event & fractional-clock RTL co-simulation verification
nlohmann::json run_e32_dense_cosim(const fs::path& out_dir) {
#if CHRONOS_HAS_VERILATOR
    chronos::cosim::CoSimConfig cfg;
    cfg.mode = chronos::cosim::CoSimMode::CycleAccurate;
    cfg.bus_mode = chronos::cosim::CoSimBusMode::SpiMode0;
    cfg.cycle_accurate_clk_hz = 27'000'000ULL;
    cfg.cycle_accurate_tick_div = 27'000U;
    cfg.safety_config.watchdog_timeout_s = 0.050;
    cfg.safety_config.deadline_limit_s = 0.020;

    chronos::cosim::VerilatorSafetyBridge bridge(cfg);
    std::ofstream csv(out_dir / "e32_dense_burst_cosim.csv");
    csv << "step,arrival_ns,completion_ns,latency_ns,rtl_cycles,safety_state,eff_duty_pm\n";

    std::int64_t max_latency_ns = 0;
    bool strictly_causal = true;
    for (int i = 0; i < 40; ++i) {
        const std::int64_t arr_ns = static_cast<std::int64_t>(i + 1) * 500LL; // 500 ns bursts
        models::SafetyInputs in;
        in.current_time_s = core::ns_to_seconds(arr_ns);
        in.temp_q8_8 = static_cast<std::int16_t>(0x1900 + i * 32);
        in.requested_duty_per_mille = static_cast<std::uint16_t>((i * 25) % 1001);
        in.heartbeat_kick = true;
        const auto& st = bridge.evaluate_at_ns(arr_ns, in);
        const std::int64_t comp_ns = bridge.last_completion_ns();
        const std::int64_t lat_ns = comp_ns - arr_ns;
        max_latency_ns = std::max(max_latency_ns, lat_ns);
        if (comp_ns < arr_ns) strictly_causal = false;
        csv << i << "," << arr_ns << "," << comp_ns << "," << lat_ns << ","
            << bridge.time_sync().stats().total_cycles << ","
            << models::to_string(st.state) << "," << st.effective_duty_per_mille << "\n";
    }

    return {
        {"experiment_id", "E32"},
        {"title", "Dense 500 ns Event Burst & 27 MHz Fractional-Clock SPI Co-Simulation"},
        {"provenance_type", "RTL co-simulation result (Verilator Vtop_cycle + SpiMode0)"},
        {"total_burst_events", 40},
        {"strictly_causal", strictly_causal},
        {"max_completion_latency_ns", max_latency_ns},
        {"total_rtl_cycles", bridge.time_sync().stats().total_cycles},
    };
#else
    (void)out_dir;
    return {{"experiment_id", "E32"}, {"status", "no_verilator"}};
#endif
}

// E33: End-to-end closed-loop temporal & functional equivalence (Abstract DEVS vs Verilator RTL)
nlohmann::json run_e33_e2e_temporal_equivalence(const fs::path& out_dir) {
#if CHRONOS_HAS_VERILATOR
    auto cfg = make_integrated_base(0.05);
    cfg.faults = {
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetySwFault, 1.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.5), 1U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(5.0), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorDisconnect, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(6.5), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
        devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(6.6), 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
    };

    auto abs_sys = std::make_shared<devs::ChronosDevsSystem>("e33_abs", cfg);
    {
        cadmium::RootCoordinator root(abs_sys);
        root.start();
        root.simulate(10.0 + 1e-9);
        root.stop();
    }

    chronos::cosim::CoSimConfig cosim_cfg;
    cosim_cfg.mode = chronos::cosim::CoSimMode::HybridScaledClock;
    cosim_cfg.safety_config = cfg.safety_config;
    auto rtl_sys = std::make_shared<chronos::cosim::ChronosDevsRtlSystem>("e33_rtl", cfg, cosim_cfg);
    {
        cadmium::RootCoordinator root(rtl_sys);
        root.start();
        root.simulate(10.0 + 1e-9);
        root.stop();
    }

    const auto& abs_p = abs_sys->logger->current_state().plant_records;
    const auto& rtl_p = rtl_sys->logger->current_state().plant_records;
    const auto& abs_t = abs_sys->logger->current_state().telemetry_records;
    const auto& rtl_t = rtl_sys->logger->current_state().telemetry_records;

    std::ofstream csv(out_dir / "e33_e2e_temporal_equivalence.csv");
    csv << "bucket_s,abs_time_ns,rtl_time_ns,causal_skew_ns,abs_temp_c,rtl_temp_c,abs_state,rtl_state,abs_duty,rtl_duty,state_match\n";

    std::size_t ai = 0U, ri = 0U;
    std::size_t matched_buckets = 0U, total_buckets = 0U;
    double max_temp_diff_c = 0.0;
    std::int64_t max_causal_skew_ns = 0;

    for (std::size_t k = 0U; k < abs_p.size() && k < rtl_p.size(); ++k) {
        max_temp_diff_c = std::max(max_temp_diff_c, std::abs(abs_p[k].temperature_c - rtl_p[k].temperature_c));
    }

    for (core::SimTimeNs b = 0; b < core::seconds_to_ns(10.0); b += core::ms_to_ns(50)) {
        const core::SimTimeNs b_end = b + core::ms_to_ns(50);
        while (ai + 1U < abs_t.size() && abs_t[ai + 1U].time_ns < b_end) ++ai;
        while (ri + 1U < rtl_t.size() && rtl_t[ri + 1U].time_ns < b_end) ++ri;
        if (ai < abs_t.size() && ri < rtl_t.size() &&
            abs_t[ai].time_ns >= b && abs_t[ai].time_ns < b_end &&
            rtl_t[ri].time_ns >= b && rtl_t[ri].time_ns < b_end) {
            ++total_buckets;
            const std::int64_t skew = rtl_t[ri].time_ns - abs_t[ai].time_ns;
            max_causal_skew_ns = std::max(max_causal_skew_ns, skew);
            const bool match = (abs_t[ai].safety_state == rtl_t[ri].safety_state) &&
                               (skew >= 0);
            if (match) ++matched_buckets;
            csv << core::ns_to_seconds(b) << "," << abs_t[ai].time_ns << "," << rtl_t[ri].time_ns
                << "," << skew << "," << abs_t[ai].temperature_c << "," << rtl_t[ri].temperature_c
                << "," << models::to_string(abs_t[ai].safety_state) << ","
                << models::to_string(rtl_t[ri].safety_state) << ","
                << abs_t[ai].effective_duty << "," << rtl_t[ri].effective_duty << ","
                << (match ? 1 : 0) << "\n";
        }
    }

    const auto& log = rtl_sys->logger->current_state();
    (void)log;
    const auto abs_status = abs_sys->control_safety->safety->current_state().last_status;
    const auto rtl_bridge = rtl_sys->control_safety->safety->current_state().rtl;
    const auto ev_cmp = chronos::cosim::EquivalenceChecker::compare_event_transitions(
        abs_t,
        rtl_t,
        chronos::cosim::EventTraceTolerance{core::ms_to_ns(1), 0.002, 2U},
        &abs_status,
        rtl_bridge.get());

    std::ofstream ev_csv(out_dir / "e33_e2e_event_transitions.csv");
    ev_csv << "index,abs_time_ns,rtl_time_ns,causal_skew_ns,abs_state,rtl_state,abs_faults,rtl_faults,abs_duty,rtl_duty,equivalent\n";
    for (const auto& tr : ev_cmp.transitions) {
        ev_csv << tr.index << "," << tr.abs_time_ns << "," << tr.rtl_time_ns << ","
               << tr.causal_skew_ns << "," << models::to_string(tr.abs_state) << ","
               << models::to_string(tr.rtl_state) << "," << tr.abs_faults << "," << tr.rtl_faults
               << "," << tr.abs_eff_duty << "," << tr.rtl_eff_duty << ","
               << (tr.transition_equivalent ? 1 : 0) << "\n";
    }

    return {
        {"experiment_id", "E33"},
        {"title", "End-to-End Integrated Closed-Loop Event-Level Temporal Equivalence (Abstract vs RTL)"},
        {"provenance_type", "Hybrid RTL Co-Simulation vs Abstract DEVS (Bounded Trace Equivalence)"},
        {"total_buckets", total_buckets},
        {"matched_buckets", matched_buckets},
        {"max_temp_diff_c", max_temp_diff_c},
        {"max_causal_skew_ns", std::max(max_causal_skew_ns, ev_cmp.max_causal_skew_ns)},
        {"abs_final_temp_c", abs_p.back().temperature_c},
        {"rtl_final_temp_c", rtl_p.back().temperature_c},
        {"abs_transition_count", ev_cmp.abs_transition_count},
        {"rtl_transition_count", ev_cmp.rtl_transition_count},
        {"matched_transitions", ev_cmp.matched_transitions},
        {"missing_transitions", ev_cmp.missing_transitions},
        {"unexpected_or_duplicate_transitions", ev_cmp.unexpected_or_duplicate_transitions},
        {"reordered_or_mismatched_transitions", ev_cmp.reordered_or_mismatched_transitions},
        {"causal_violations", ev_cmp.causal_violations},
        {"timing_tolerance_violations", ev_cmp.timing_tolerance_violations},
        {"register_or_counter_mismatches", ev_cmp.register_or_counter_mismatches},
        {"bounded_temporal_equivalent", ev_cmp.bounded_temporal_equivalent},
        {"verification_scope_note", ev_cmp.verification_scope_note},
    };
#else
    (void)out_dir;
    return {{"experiment_id", "E33"}, {"status", "no_verilator"}};
#endif
}

// E34: Closed-loop FrozenSensorMonitorDevs verification across healthy, frozen, bias, disturbance & redundant cases
nlohmann::json run_e34_frozen_sensor_integrated(const fs::path& out_dir) {
    nlohmann::json scenarios = nlohmann::json::array();
    std::ofstream csv(out_dir / "e34_frozen_sensor_monitor.csv");
    csv << "scenario,fault_detected,detection_latency_s,entered_failsafe,recovered_to_normal,max_plant_temp_c,final_temp_c\n";

    auto run_case = [&](const std::string& name,
                        bool redundant,
                        devs::FrozenMonitorMode mode,
                        const std::vector<devs::ScheduledFaultItem>& pri_faults,
                        const std::vector<devs::ScheduledFaultItem>& red_faults,
                        const std::vector<devs::ExperimentCtrlMsg>& ctrls,
                        double horizon_s,
                        double fault_t0_s) {
        auto cfg = make_integrated_base(0.05);
        cfg.enable_frozen_sensor_monitor = true;
        cfg.enable_redundant_sensor = redundant;
        cfg.redundant_sensor_params = cfg.sensor_params;
        cfg.redundant_sensor_params.seed = 9301ULL;
        cfg.frozen_monitor_config.mode = mode;
        cfg.frozen_monitor_config.auto_clear_on_recovery = false;
        cfg.faults = pri_faults;
        cfg.redundant_sensor_faults = red_faults;
        cfg.experiment_commands = ctrls;

        auto sys = std::make_shared<devs::ChronosDevsSystem>("e34_" + name, cfg);
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(horizon_s + 1e-9);
        root.stop();

        const auto& fm = sys->frozen_monitor->current_state();
        const auto& log = sys->logger->current_state();
        bool entered_fs = false;
        bool recovered = false;
        double max_t = -1e9;
        double fin_t = 0.0;
        for (const auto& p : log.plant_records) {
            max_t = std::max(max_t, p.temperature_c);
            fin_t = p.temperature_c;
        }
        for (const auto& t : log.telemetry_records) {
            if (t.safety_state == models::SafetyState::FailSafe) {
                entered_fs = true;
            }
            if (entered_fs && t.time_ns >= core::seconds_to_ns(horizon_s - 2.0) &&
                t.safety_state == models::SafetyState::Normal) {
                recovered = true;
            }
        }
        const double det_lat_s =
            (fm.first_detection_ns >= 0 && fault_t0_s >= 0.0)
                ? (core::ns_to_seconds(fm.first_detection_ns) - fault_t0_s)
                : -1.0;

        csv << name << "," << (fm.detection_count > 0U ? 1 : 0) << "," << det_lat_s << ","
            << (entered_fs ? 1 : 0) << "," << (recovered ? 1 : 0) << "," << max_t << "," << fin_t
            << "\n";
        scenarios.push_back({
            {"scenario", name},
            {"detection_count", fm.detection_count},
            {"detection_latency_s", det_lat_s},
            {"entered_failsafe", entered_fs},
            {"recovered_to_normal", recovered},
            {"max_plant_temp_c", max_t},
            {"final_temp_c", fin_t},
        });
    };

    // 1. Constant healthy operation at setpoint -> zero false alarms
    run_case("constant_healthy_steady",
             true,
             devs::FrozenMonitorMode::AutoDualOrResidual,
             {},
             {},
             {},
             30.0,
             -1.0);

    // 2. Frozen primary during plant ramp / heat spike -> residual monitor detects, overrides, & recovers
    run_case("frozen_during_ramp_and_recovery",
             false,
             devs::FrozenMonitorMode::ResidualOnly,
             {
                 devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::Sensor, devs::FaultAction::SensorFreeze, 0.0}, {}, false},
                 devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(12.0), 1U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
             },
             {},
             {devs::ExperimentCtrlMsg{core::seconds_to_ns(13.0), false, 35.0, true, false}},
             25.0,
             2.0);

    // 3. Sensor bias (+2.5 C) on varying plant -> dual detects discrepancy, residual does NOT confuse bias with freeze
    run_case("sensor_bias_residual_distinction",
             false,
             devs::FrozenMonitorMode::ResidualOnly,
             {devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorBias, 2.5}, {}, false}},
             {},
             {},
             20.0,
             -1.0);

    // 4. Unmodeled +50 W heat disturbance under dual redundant sensors -> zero false frozen alarm
    run_case("unmodeled_heat_disturbance_dual_immune",
             true,
             devs::FrozenMonitorMode::AutoDualOrResidual,
             {devs::ScheduledFaultItem{{}, devs::ThermalDisturbanceMsg{core::seconds_to_ns(2.0), true, 110.0, false, 25.0}, true}},
             {},
             {},
             25.0,
             -1.0);

    // 5. Redundant sensor disagreement (redundant sensor frozen while primary healthy) -> detects discrepancy, ambiguity documented
    run_case("redundant_disagreement_failsafe",
             true,
             devs::FrozenMonitorMode::DualOnly,
             {},
             {devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.0), 5U, devs::FaultTarget::Sensor, devs::FaultAction::SensorFreeze, 0.0}, {}, false}},
             {},
             15.0,
             3.0);

    return {
        {"experiment_id", "E34"},
        {"title", "Closed-Loop FrozenSensorMonitorDevs Validation & Observability Boundaries"},
        {"provenance_type", "Simulated result (Cadmium DEVS + FrozenSensorMonitorDevs)"},
        {"scenarios", scenarios},
        {"observability_limitation_note",
         "Two disagreeing sensors trigger discrepancy safety override reliably but cannot identify which sensor is faulty without model corroboration or a third voter."},
    };
}

} // namespace

int main(int argc, char** argv) {
    fs::path out_dir = "results/raw";
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--output-dir") {
            out_dir = argv[i + 1];
        }
    }
    fs::create_directories(out_dir);

    auto e26 = run_e26_rms_vs_edf(out_dir);
    auto e27 = run_e27_can_contention(out_dir);

    nlohmann::json e28;
    {
        nlohmann::json e28_variants = nlohmann::json::array();
        for (double extra_ms : {0.0, 15.0, 30.0, 55.0}) {
            auto cfg = make_integrated_base(0.05);
            cfg.safety_config.deadline_limit_s = 0.050;
            cfg.faults.push_back(devs::ScheduledFaultItem{
                devs::FaultCommandMsg{core::seconds_to_ns(1.0), 10U, devs::FaultTarget::Controller,
                                      devs::FaultAction::ControllerComputeDelayMs, extra_ms},
                {},
                false,
            });
            nlohmann::json v = {
                {"extra_wcet_ms", extra_ms},
                {"horizon_s", 4.0},
                {"devs_config", serialize_devs_config(cfg)},
            };
#if CHRONOS_HAS_VERILATOR
            chronos::cosim::CoSimConfig cc;
            cc.mode = chronos::cosim::CoSimMode::HybridScaledClock;
            cc.safety_config = cfg.safety_config;
            v["cosim_config"] = serialize_cosim_config(cc);
#endif
            e28_variants.push_back(std::move(v));
        }
        ExperimentRunSession s28(
            out_dir, "E28", 9101ULL,
            {{"experiment_id", "E28"}, {"extra_wcet_sweep_ms", {0.0, 15.0, 30.0, 55.0}}, {"deadline_limit_s", 0.050}, {"duration_s", 4.0}, {"seed", 9101ULL}},
            {{"experiment_id", "E28"}, {"seed", 9101ULL}, {"variants", e28_variants}});
        auto raw = run_e28_cpu_overload_rtl(out_dir);
        const auto& pts = raw.at("points");
        const bool ok = (pts.size() == 4U) && !pts.front().at("rtl_deadline_latched").get<bool>() &&
                        pts.back().at("rtl_deadline_latched").get<bool>() &&
                        (pts.back().at("rtl_final_state").get<std::string>() == "FAIL_SAFE");
        e28 = s28.finalize({out_dir / "e28_cpu_overload_rtl_deadline.csv"}, ok, std::move(raw));
    }

    nlohmann::json e29;
    {
        auto cfg29 = make_integrated_base(0.05);
        cfg29.faults = {
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::Network, devs::FaultAction::NetworkDropProb, 0.30}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.5), 2U, devs::FaultTarget::Controller, devs::FaultAction::ControllerComputeDelayMs, 55.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.0), 3U, devs::FaultTarget::Controller, devs::FaultAction::ControllerMissHeartbeat, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(4.5), 1U, devs::FaultTarget::Network, devs::FaultAction::NetworkRestore, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(5.0), 2U, devs::FaultTarget::Controller, devs::FaultAction::ControllerRestore, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(5.2), 3U, devs::FaultTarget::Controller, devs::FaultAction::ControllerRestore, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(6.0), 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
        };
        nlohmann::json e29_full = {
            {"experiment_id", "E29"},
            {"seed", 9201ULL},
            {"horizon_s", 8.0},
            {"devs_config", serialize_devs_config(cfg29)},
        };
#if CHRONOS_HAS_VERILATOR
        chronos::cosim::CoSimConfig cc29;
        cc29.mode = chronos::cosim::CoSimMode::HybridScaledClock;
        cc29.safety_config = cfg29.safety_config;
        e29_full["cosim_config"] = serialize_cosim_config(cc29);
#endif
        ExperimentRunSession s29(
            out_dir, "E29", 9201ULL,
            {{"experiment_id", "E29"}, {"can_drop_prob", 0.30}, {"overload_ms", 55.0}, {"duration_s", 8.0}, {"seed", 9201ULL}},
            e29_full);
        auto raw = run_e29_combined_faults(out_dir);
        const bool ok = raw.value("saw_deadline_miss", false) &&
                        raw.value("saw_watchdog_timeout", false) &&
                        (raw.value("dropped_can_frames", 0ULL) > 0ULL) &&
                        raw.value("recovered_cleanly", false);
        e29 = s29.finalize({out_dir / "e29_combined_faults_timeline.csv"}, ok, std::move(raw));
    }

    nlohmann::json e30;
    {
        models::PIParameters pp30;
        pp30.setpoint_c = 35.0;
        pp30.kp = 0.25;
        pp30.ki = 0.02;
        pp30.sample_time_s = 0.05;
        pp30.stale_timeout_s = 0.30;
        const auto u64max = std::numeric_limits<std::uint64_t>::max();
        const nlohmann::json e30_full = {
            {"experiment_id", "E30"},
            {"seed", 2026ULL},
            {"pi_params",
             {
                 {"setpoint_c", pp30.setpoint_c},
                 {"kp", pp30.kp},
                 {"ki", pp30.ki},
                 {"sample_time_s", pp30.sample_time_s},
                 {"stale_timeout_s", pp30.stale_timeout_s},
                 {"min_duty", pp30.min_duty},
                 {"max_duty", pp30.max_duty},
                 {"anti_windup_enabled", pp30.anti_windup_enabled},
                 {"ema_alpha", pp30.ema_alpha},
             }},
            {"stimulus_stream",
             nlohmann::json::array({
                 {{"arrival_s", 0.05}, {"sample_ts_s", 0.05}, {"seq", u64max - 1ULL}, {"temp_c", 36.0}, {"valid", true}},
                 {{"arrival_s", 0.10}, {"sample_ts_s", 0.10}, {"seq", u64max}, {"temp_c", 36.2}, {"valid", true}},
                 {{"arrival_s", 0.15}, {"sample_ts_s", 0.15}, {"seq", 0ULL}, {"temp_c", 36.4}, {"valid", true}},
                 {{"arrival_s", 0.20}, {"sample_ts_s", 0.20}, {"seq", 1ULL}, {"temp_c", 36.6}, {"valid", true}},
                 {{"arrival_s", 0.25}, {"sample_ts_s", 0.25}, {"seq", 2ULL}, {"temp_c", 36.8}, {"valid", true}},
                 {{"arrival_s", 0.27}, {"sample_ts_s", 0.25}, {"seq", 2ULL}, {"temp_c", 48.0}, {"valid", true}},
                 {{"arrival_s", 0.29}, {"sample_ts_s", 0.20}, {"seq", 1ULL}, {"temp_c", 49.0}, {"valid", true}},
                 {{"arrival_s", 0.35}, {"sample_ts_s", 0.35}, {"seq", 50ULL}, {"temp_c", 37.0}, {"valid", true}},
                 {{"arrival_s", 0.40}, {"sample_ts_s", 0.40}, {"seq", 1ULL}, {"temp_c", 37.2}, {"valid", true}},
                 {{"arrival_s", 0.42}, {"sample_ts_s", 0.30}, {"seq", 49ULL}, {"temp_c", 52.0}, {"valid", true}},
                 {{"arrival_s", 0.95}, {"sample_ts_s", 0.40}, {"seq", 1ULL}, {"temp_c", 37.2}, {"valid", true}},
             })},
        };
        ExperimentRunSession s30(
            out_dir, "E30", 2026ULL,
            {{"experiment_id", "E30"}, {"stale_timeout_s", 0.30}, {"stream_len", 11}, {"seed", 2026ULL}},
            e30_full);
        auto raw = run_e30_packet_rejection(out_dir);
        const bool ok = (raw.value("rejected_duplicates", 0ULL) >= 1ULL) &&
                        (raw.value("rejected_out_of_order", 0ULL) >= 2ULL) &&
                        (raw.value("rejected_stale", 0ULL) >= 1ULL) &&
                        (raw.value("sequence_resets", 0ULL) >= 1ULL);
        e30 = s30.finalize({out_dir / "e30_packet_ordering_log.csv"}, ok, std::move(raw));
    }

    nlohmann::json e31;
    {
        auto cfg31 = make_integrated_base(0.05);
        cfg31.faults = {
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.0), 10U, devs::FaultTarget::Sensor, devs::FaultAction::SensorDisconnect, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.2), 11U, devs::FaultTarget::Sensor, devs::FaultAction::SensorOutOfRange, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.5), 999U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 10U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.0), 11U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.0), 20U, devs::FaultTarget::Controller, devs::FaultAction::ControllerComputeDelayMs, 12.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(1.2), 21U, devs::FaultTarget::Controller, devs::FaultAction::ControllerComputeDelayMs, 15.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 20U, devs::FaultTarget::Controller, devs::FaultAction::ControllerRestore, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.2), 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
        };
        ExperimentRunSession s31(
            out_dir, "E31", 9101ULL,
            {{"experiment_id", "E31"}, {"sensor_fault_ids", {10U, 11U}}, {"controller_fault_ids", {20U, 21U}}, {"duration_s", 5.0}, {"seed", 9101ULL}},
            {{"experiment_id", "E31"}, {"seed", 9101ULL}, {"horizon_s", 5.0}, {"devs_config", serialize_devs_config(cfg31)}});
        auto raw = run_e31_fault_isolation(out_dir);
        const bool ok = raw.value("sensor_11_isolated_until_3s", false) &&
                        raw.value("recovered_after_all_cleared", false) &&
                        (std::abs(raw.value("remaining_controller_overload_ms", 0.0) - 15.0) < 1e-6);
        e31 = s31.finalize({out_dir / "e31_concurrent_fault_isolation.csv"}, ok, std::move(raw));
    }

    nlohmann::json e32;
    {
        nlohmann::json e32_full = {
            {"experiment_id", "E32"},
            {"seed", 2026ULL},
            {"burst_count", 40},
            {"burst_step_ns", 500LL},
        };
#if CHRONOS_HAS_VERILATOR
        chronos::cosim::CoSimConfig cc32;
        cc32.mode = chronos::cosim::CoSimMode::CycleAccurate;
        cc32.bus_mode = chronos::cosim::CoSimBusMode::SpiMode0;
        cc32.cycle_accurate_clk_hz = 27'000'000ULL;
        cc32.cycle_accurate_tick_div = 27'000U;
        cc32.safety_config.watchdog_timeout_s = 0.050;
        cc32.safety_config.deadline_limit_s = 0.020;
        e32_full["cosim_config"] = serialize_cosim_config(cc32);
#endif
        ExperimentRunSession s32(
            out_dir, "E32", 2026ULL,
            {{"experiment_id", "E32"}, {"clk_hz", 27000000ULL}, {"burst_count", 40}, {"burst_step_ns", 500LL}, {"seed", 2026ULL}},
            e32_full);
        auto raw = run_e32_dense_cosim(out_dir);
        const bool ok = (raw.value("total_burst_events", 0U) == 40U) &&
                        raw.value("strictly_causal", false) &&
                        (raw.value("max_completion_latency_ns", 0LL) > 0LL);
        e32 = s32.finalize({out_dir / "e32_dense_burst_cosim.csv"}, ok, std::move(raw));
    }

    nlohmann::json e33;
    {
        auto cfg33 = make_integrated_base(0.05);
        cfg33.faults = {
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetySwFault, 1.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.5), 1U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(5.0), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorDisconnect, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(6.5), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false},
            devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(6.6), 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetyClearFaults, 0.0}, {}, false},
        };
        nlohmann::json e33_full = {
            {"experiment_id", "E33"},
            {"seed", 9101ULL},
            {"horizon_s", 10.0},
            {"tolerance",
             {
                 {"max_causal_delay_ns", core::ms_to_ns(1)},
                 {"max_duty_diff", 0.002},
                 {"max_temp_step_diff", 2U},
             }},
            {"devs_config", serialize_devs_config(cfg33)},
        };
#if CHRONOS_HAS_VERILATOR
        chronos::cosim::CoSimConfig cc33;
        cc33.mode = chronos::cosim::CoSimMode::HybridScaledClock;
        cc33.safety_config = cfg33.safety_config;
        e33_full["cosim_config"] = serialize_cosim_config(cc33);
#endif
        ExperimentRunSession s33(
            out_dir, "E33", 9101ULL,
            {{"experiment_id", "E33"}, {"duration_s", 10.0}, {"max_causal_delay_ns", 1000000LL}, {"seed", 9101ULL}},
            e33_full);
        auto raw = run_e33_e2e_temporal_equivalence(out_dir);
        const bool ok = raw.value("bounded_temporal_equivalent", false) &&
                        (raw.value("matched_transitions", 0U) >= 5U);
        e33 = s33.finalize(
            {out_dir / "e33_e2e_temporal_equivalence.csv", out_dir / "e33_e2e_event_transitions.csv"},
            ok,
            std::move(raw));
    }

    nlohmann::json e34;
    {
        auto make_e34_cfg = [&](bool redundant,
                                devs::FrozenMonitorMode mode,
                                const std::vector<devs::ScheduledFaultItem>& pri_faults,
                                const std::vector<devs::ScheduledFaultItem>& red_faults,
                                const std::vector<devs::ExperimentCtrlMsg>& ctrls) {
            auto c = make_integrated_base(0.05);
            c.enable_frozen_sensor_monitor = true;
            c.enable_redundant_sensor = redundant;
            c.redundant_sensor_params = c.sensor_params;
            c.redundant_sensor_params.seed = 9301ULL;
            c.frozen_monitor_config.mode = mode;
            c.frozen_monitor_config.auto_clear_on_recovery = false;
            c.faults = pri_faults;
            c.redundant_sensor_faults = red_faults;
            c.experiment_commands = ctrls;
            return c;
        };
        const nlohmann::json e34_variants = nlohmann::json::array({
            {{"scenario", "constant_healthy_steady"}, {"horizon_s", 30.0},
             {"devs_config", serialize_devs_config(make_e34_cfg(true, devs::FrozenMonitorMode::AutoDualOrResidual, {}, {}, {}))}},
            {{"scenario", "frozen_during_ramp_and_recovery"}, {"horizon_s", 25.0},
             {"devs_config", serialize_devs_config(make_e34_cfg(
                 false, devs::FrozenMonitorMode::ResidualOnly,
                 {devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::Sensor, devs::FaultAction::SensorFreeze, 0.0}, {}, false},
                  devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(12.0), 1U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0}, {}, false}},
                 {}, {devs::ExperimentCtrlMsg{core::seconds_to_ns(13.0), false, 35.0, true, false}}))}},
            {{"scenario", "sensor_bias_residual_distinction"}, {"horizon_s", 20.0},
             {"devs_config", serialize_devs_config(make_e34_cfg(
                 false, devs::FrozenMonitorMode::ResidualOnly,
                 {devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(2.0), 2U, devs::FaultTarget::Sensor, devs::FaultAction::SensorBias, 2.5}, {}, false}},
                 {}, {}))}},
            {{"scenario", "unmodeled_heat_disturbance_dual_immune"}, {"horizon_s", 25.0},
             {"devs_config", serialize_devs_config(make_e34_cfg(
                 true, devs::FrozenMonitorMode::AutoDualOrResidual,
                 {devs::ScheduledFaultItem{{}, devs::ThermalDisturbanceMsg{core::seconds_to_ns(2.0), true, 110.0, false, 25.0}, true}},
                 {}, {}))}},
            {{"scenario", "redundant_disagreement_failsafe"}, {"horizon_s", 15.0},
             {"devs_config", serialize_devs_config(make_e34_cfg(
                 true, devs::FrozenMonitorMode::DualOnly, {},
                 {devs::ScheduledFaultItem{devs::FaultCommandMsg{core::seconds_to_ns(3.0), 5U, devs::FaultTarget::Sensor, devs::FaultAction::SensorFreeze, 0.0}, {}, false}},
                 {}))}},
        });
        ExperimentRunSession s34(
            out_dir, "E34", 9301ULL,
            {{"experiment_id", "E34"}, {"scenarios", 5}, {"seed", 9301ULL}},
            {{"experiment_id", "E34"}, {"seed", 9301ULL}, {"variants", e34_variants}});
        auto raw = run_e34_frozen_sensor_integrated(out_dir);
        bool ok = raw.contains("scenarios") && raw.at("scenarios").size() == 5U;
        if (ok) {
            std::map<std::string, nlohmann::json> by_sc;
            for (const auto& sc : raw.at("scenarios")) {
                by_sc[sc.at("scenario").get<std::string>()] = sc;
            }
            ok = by_sc.count("constant_healthy_steady") &&
                 by_sc.count("frozen_during_ramp_and_recovery") &&
                 by_sc.count("sensor_bias_residual_distinction") &&
                 by_sc.count("unmodeled_heat_disturbance_dual_immune") &&
                 by_sc.count("redundant_disagreement_failsafe") &&
                 (by_sc["constant_healthy_steady"].at("detection_count").get<std::uint64_t>() == 0U) &&
                 !by_sc["constant_healthy_steady"].at("entered_failsafe").get<bool>() &&
                 (by_sc["frozen_during_ramp_and_recovery"].at("detection_count").get<std::uint64_t>() > 0U) &&
                 by_sc["frozen_during_ramp_and_recovery"].at("entered_failsafe").get<bool>() &&
                 by_sc["frozen_during_ramp_and_recovery"].at("recovered_to_normal").get<bool>() &&
                 (by_sc["sensor_bias_residual_distinction"].at("detection_count").get<std::uint64_t>() == 0U) &&
                 (by_sc["unmodeled_heat_disturbance_dual_immune"].at("detection_count").get<std::uint64_t>() == 0U) &&
                 (by_sc["redundant_disagreement_failsafe"].at("detection_count").get<std::uint64_t>() > 0U) &&
                 by_sc["redundant_disagreement_failsafe"].at("entered_failsafe").get<bool>() &&
                 !by_sc["redundant_disagreement_failsafe"].at("recovered_to_normal").get<bool>();
        }
        e34 = s34.finalize({out_dir / "e34_frozen_sensor_monitor.csv"}, ok, std::move(raw));
    }

    const nlohmann::json exps = nlohmann::json::array({e26, e27, e28, e29, e30, e31, e32, e33, e34});
    bool all_passed = true;
    for (const auto& e : exps) {
        if (e.value("status", "failed") != "passed") {
            all_passed = false;
            std::cerr << "[ERROR] Mandatory experiment " << e.value("experiment_id", "?")
                      << " failed acceptance criteria.\n";
        }
    }

    nlohmann::json master = {
        {"suite", "ChronosRT Phase 11 Integrated Validation Suite (E26-E34)"},
        {"all_passed", all_passed},
        {"experiments", exps},
    };

    std::ofstream out(out_dir / "e26_e33_integrated_summary.json");
    out << std::setw(2) << master << '\n';
    out.close();
    std::cout << "Generated integrated experiments E26-E34 in " << out_dir << '\n';
    return all_passed ? 0 : 1;
}
