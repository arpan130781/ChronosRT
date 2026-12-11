#include "chronos/fault_injection/fault_framework.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace chronos::fault_injection {

namespace {

struct FaultTypeRule {
    FaultType type;
    const char* name;
    devs::FaultTarget target;
    devs::FaultAction activate_action;
    devs::FaultAction restore_action;
    bool is_thermal;
};

constexpr FaultTypeRule kFaultTable[] = {
    {FaultType::SensorDisconnect, "SensorDisconnect", devs::FaultTarget::Sensor,
     devs::FaultAction::SensorDisconnect, devs::FaultAction::SensorHealthy, false},
    {FaultType::SensorFreeze, "SensorFreeze", devs::FaultTarget::Sensor,
     devs::FaultAction::SensorFreeze, devs::FaultAction::SensorHealthy, false},
    {FaultType::SensorBias, "SensorBias", devs::FaultTarget::Sensor,
     devs::FaultAction::SensorBias, devs::FaultAction::SensorHealthy, false},
    {FaultType::SensorInvalidValue, "SensorInvalidValue", devs::FaultTarget::Sensor,
     devs::FaultAction::SensorOutOfRange, devs::FaultAction::SensorHealthy, false},
    {FaultType::ThermalDisturbance, "ThermalDisturbance", devs::FaultTarget::Plant,
     devs::FaultAction::SensorHealthy, devs::FaultAction::SensorHealthy, true},
    {FaultType::CommunicationDelay, "CommunicationDelay", devs::FaultTarget::Network,
     devs::FaultAction::NetworkExtraDelayNs, devs::FaultAction::NetworkRestore, false},
    {FaultType::CommunicationJitter, "CommunicationJitter", devs::FaultTarget::Network,
     devs::FaultAction::NetworkJitterNs, devs::FaultAction::NetworkRestore, false},
    {FaultType::CanFrameLoss, "CanFrameLoss", devs::FaultTarget::Network,
     devs::FaultAction::NetworkDropAll, devs::FaultAction::NetworkRestore, false},
    {FaultType::ProcessorOverload, "ProcessorOverload", devs::FaultTarget::Controller,
     devs::FaultAction::ControllerDeadlineMiss, devs::FaultAction::ControllerRestore, false},
    {FaultType::ControllerDeadlineMiss, "ControllerDeadlineMiss", devs::FaultTarget::Controller,
     devs::FaultAction::ControllerDeadlineMiss, devs::FaultAction::ControllerRestore, false},
    {FaultType::MissingHeartbeat, "MissingHeartbeat", devs::FaultTarget::Controller,
     devs::FaultAction::ControllerMissHeartbeat, devs::FaultAction::ControllerRestore, false},
    {FaultType::ControllerFailure, "ControllerFailure", devs::FaultTarget::Controller,
     devs::FaultAction::ControllerFreeze, devs::FaultAction::ControllerRestore, false},
    {FaultType::FpgaSwFault, "FpgaSwFault", devs::FaultTarget::SafetySupervisor,
     devs::FaultAction::SafetySwFault, devs::FaultAction::SafetySwFault, false},
    {FaultType::ResetDuringOperation, "ResetDuringOperation", devs::FaultTarget::SafetySupervisor,
     devs::FaultAction::SafetySoftReset, devs::FaultAction::SafetyClearFaults, false},
};

const FaultTypeRule& lookup_rule(FaultType type) {
    for (const auto& rule : kFaultTable) {
        if (rule.type == type) {
            return rule;
        }
    }
    throw std::invalid_argument("Unsupported FaultType enum value");
}

devs::ScheduledFaultItem make_fault_item(std::int64_t t_ns,
                                         std::uint32_t id,
                                         devs::FaultTarget target,
                                         devs::FaultAction action,
                                         double param) {
    devs::ScheduledFaultItem item;
    item.is_thermal_disturbance = false;
    item.fault = devs::FaultCommandMsg{t_ns, id, target, action, param};
    return item;
}

devs::ScheduledFaultItem make_thermal_item(std::int64_t t_ns, double heat_w, double amb_c) {
    devs::ScheduledFaultItem item;
    item.is_thermal_disturbance = true;
    item.disturbance = devs::ThermalDisturbanceMsg{t_ns, true, heat_w, true, amb_c};
    return item;
}

std::int64_t json_time_ns(const nlohmann::json& j, const char* ms_key, const char* s_key,
                          std::int64_t default_ns = 0) {
    if (j.contains(ms_key)) {
        return static_cast<std::int64_t>(std::llround(j.at(ms_key).get<double>() * 1.0e6));
    }
    if (j.contains(s_key)) {
        return core::seconds_to_ns(j.at(s_key).get<double>());
    }
    return default_ns;
}

} // namespace

const char* to_string(FaultType type) noexcept {
    for (const auto& rule : kFaultTable) {
        if (rule.type == type) {
            return rule.name;
        }
    }
    return "UnknownFault";
}

const char* to_string(RecoveryPolicy policy) noexcept {
    switch (policy) {
    case RecoveryPolicy::NonePersistent:
        return "NonePersistent";
    case RecoveryPolicy::AutoRestoreOnly:
        return "AutoRestoreOnly";
    case RecoveryPolicy::AutoRestoreAndClear:
        return "AutoRestoreAndClear";
    case RecoveryPolicy::SoftResetRecovery:
        return "SoftResetRecovery";
    }
    return "UnknownPolicy";
}

FaultType fault_type_from_string(const std::string& name) {
    for (const auto& rule : kFaultTable) {
        if (name == rule.name) {
            return rule.type;
        }
    }
    throw std::invalid_argument("Unknown FaultType string: " + name);
}

RecoveryPolicy recovery_policy_from_string(const std::string& name) {
    if (name == "NonePersistent") {
        return RecoveryPolicy::NonePersistent;
    }
    if (name == "AutoRestoreOnly") {
        return RecoveryPolicy::AutoRestoreOnly;
    }
    if (name == "AutoRestoreAndClear") {
        return RecoveryPolicy::AutoRestoreAndClear;
    }
    if (name == "SoftResetRecovery") {
        return RecoveryPolicy::SoftResetRecovery;
    }
    throw std::invalid_argument("Unknown RecoveryPolicy string: " + name);
}

void FaultCampaignEngine::validate_campaign(const FaultCampaign& campaign) {
    if (campaign.experiment_id.empty()) {
        throw std::invalid_argument("FaultCampaign::experiment_id must not be empty");
    }
    if (!std::isfinite(campaign.duration_s) || campaign.duration_s <= 0.0) {
        throw std::invalid_argument("FaultCampaign::duration_s must be positive");
    }
    if (!std::isfinite(campaign.sample_period_s) || campaign.sample_period_s <= 0.0) {
        throw std::invalid_argument("FaultCampaign::sample_period_s must be positive");
    }

    std::unordered_set<std::uint32_t> seen_ids;
    for (const auto& f : campaign.faults) {
        if (f.id == 0U || !seen_ids.insert(f.id).second) {
            throw std::invalid_argument("FaultSpec::id must be positive and unique across campaign");
        }
        if (f.name.empty()) {
            throw std::invalid_argument("FaultSpec::name must not be empty");
        }
        if (f.activation_time_ns < 0) {
            throw std::invalid_argument("FaultSpec::activation_time_ns must be non-negative");
        }
        if (f.duration_ns < 0) {
            throw std::invalid_argument("FaultSpec::duration_ns must be non-negative");
        }
        if (f.clear_guard_ns < 0) {
            throw std::invalid_argument("FaultSpec::clear_guard_ns must be non-negative");
        }
        (void)lookup_rule(f.type);
    }
}

FaultCampaign FaultCampaignEngine::load_from_json_file(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Failed to open fault campaign JSON: " + path.string());
    }
    const nlohmann::json root = nlohmann::json::parse(in);

    FaultCampaign c;
    c.experiment_id = root.at("experiment_id").get<std::string>();
    c.description = root.value("description", "");
    c.duration_s = root.value("duration_s", 60.0);
    c.sample_period_s = root.value("sample_period_s", 0.05);
    c.setpoint_c = root.value("setpoint_c", 35.0);
    c.ambient_c = root.value("ambient_c", 25.0);
    c.nominal_heat_w = root.value("nominal_heat_w", 60.0);
    c.watchdog_timeout_s = root.value("watchdog_timeout_s", 0.250);
    c.deadline_limit_s = root.value("deadline_limit_s", 0.050);
    c.network_base_delay_ms = root.value("network_base_delay_ms", 0.0);
    c.network_jitter_ms = root.value("network_jitter_ms", 0.0);
    c.network_drop_prob = root.value("network_drop_prob", 0.0);
    c.network_seed = root.value("network_seed", 9001ULL);

    for (const auto& fj : root.at("faults")) {
        FaultSpec f;
        f.id = fj.at("id").get<std::uint32_t>();
        f.name = fj.at("name").get<std::string>();
        f.type = fault_type_from_string(fj.at("type").get<std::string>());
        f.activation_time_ns = json_time_ns(fj, "activation_ms", "activation_s", 0);
        f.duration_ns = json_time_ns(fj, "duration_ms", "duration_s", 0);
        f.param = fj.value("param", 0.0);
        f.secondary_param = fj.value("secondary_param", c.ambient_c);
        f.recovery = recovery_policy_from_string(fj.value("recovery", "AutoRestoreAndClear"));
        f.clear_guard_ns = json_time_ns(fj, "clear_guard_ms", "clear_guard_s", core::ms_to_ns(150));
        f.seed = fj.value("seed", 2026ULL);

        if (fj.contains("expected")) {
            const auto& ej = fj.at("expected");
            const std::string st_str = ej.value("state", "FAIL_SAFE");
            if (st_str == "NORMAL") {
                f.expected.expected_state = models::SafetyState::Normal;
            } else if (st_str == "WARNING") {
                f.expected.expected_state = models::SafetyState::Warning;
            } else if (st_str == "INITIALIZE") {
                f.expected.expected_state = models::SafetyState::Initialize;
            } else {
                f.expected.expected_state = models::SafetyState::FailSafe;
            }
            f.expected.expected_fault_mask =
                static_cast<std::uint16_t>(ej.value("fault_mask", 0U));
            f.expected.max_detection_latency_ns =
                json_time_ns(ej, "max_detection_latency_ms", "max_detection_latency_s", core::seconds_to_ns(2.0));
            f.expected.expect_recovery = ej.value("expect_recovery", true);
        }
        c.faults.push_back(std::move(f));
    }

    validate_campaign(c);
    return c;
}

void FaultCampaignEngine::save_to_json_file(const FaultCampaign& campaign,
                                            const std::filesystem::path& path) {
    validate_campaign(campaign);
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }

    nlohmann::json root;
    root["experiment_id"] = campaign.experiment_id;
    root["description"] = campaign.description;
    root["duration_s"] = campaign.duration_s;
    root["sample_period_s"] = campaign.sample_period_s;
    root["setpoint_c"] = campaign.setpoint_c;
    root["ambient_c"] = campaign.ambient_c;
    root["nominal_heat_w"] = campaign.nominal_heat_w;
    root["watchdog_timeout_s"] = campaign.watchdog_timeout_s;
    root["deadline_limit_s"] = campaign.deadline_limit_s;
    root["network_base_delay_ms"] = campaign.network_base_delay_ms;
    root["network_jitter_ms"] = campaign.network_jitter_ms;
    root["network_drop_prob"] = campaign.network_drop_prob;
    root["network_seed"] = campaign.network_seed;

    nlohmann::json faults_arr = nlohmann::json::array();
    for (const auto& f : campaign.faults) {
        faults_arr.push_back({
            {"id", f.id},
            {"name", f.name},
            {"type", to_string(f.type)},
            {"activation_s", core::ns_to_seconds(f.activation_time_ns)},
            {"duration_s", core::ns_to_seconds(f.duration_ns)},
            {"param", f.param},
            {"secondary_param", f.secondary_param},
            {"recovery", to_string(f.recovery)},
            {"clear_guard_s", core::ns_to_seconds(f.clear_guard_ns)},
            {"seed", f.seed},
            {"expected", {
                {"state", models::to_string(f.expected.expected_state)},
                {"fault_mask", f.expected.expected_fault_mask},
                {"max_detection_latency_s", core::ns_to_seconds(f.expected.max_detection_latency_ns)},
                {"expect_recovery", f.expected.expect_recovery}
            }}
        });
    }
    root["faults"] = faults_arr;

    std::ofstream out(path);
    out << root.dump(2) << "\n";
}

std::vector<devs::ScheduledFaultItem> FaultCampaignEngine::compile_devs_schedule(
    const FaultCampaign& campaign) {
    validate_campaign(campaign);
    std::vector<devs::ScheduledFaultItem> items;

    for (const auto& f : campaign.faults) {
        const auto& rule = lookup_rule(f.type);

        // 1. Fault activation event(s)
        if (rule.is_thermal) {
            items.push_back(make_thermal_item(f.activation_time_ns, f.param, f.secondary_param));
        } else if (f.type == FaultType::ProcessorOverload) {
            // Stochastic seeded CPU overload bursts triggering controller freeze + deadline overrun
            std::mt19937_64 rng(f.seed);
            std::uniform_int_distribution<std::int64_t> burst_jitter_ms(0, 15);
            std::int64_t offset_ns = core::ms_to_ns(burst_jitter_ms(rng));
            if (f.duration_ns > 0) {
                offset_ns = std::min(offset_ns, f.duration_ns / 4);
            }
            items.push_back(make_fault_item(f.activation_time_ns + offset_ns,
                                            f.id,
                                            devs::FaultTarget::Controller,
                                            devs::FaultAction::ControllerDeadlineMiss,
                                            f.param));
        } else {
            const double param_val = (f.type == FaultType::FpgaSwFault) ? 1.0 : f.param;
            items.push_back(make_fault_item(
                f.activation_time_ns, f.id, rule.target, rule.activate_action, param_val));
        }

        // 2. Duration expiry + configured recovery sequence
        if (f.duration_ns > 0 && f.recovery != RecoveryPolicy::NonePersistent) {
            const std::int64_t t_end = f.activation_time_ns + f.duration_ns;
            if (rule.is_thermal) {
                items.push_back(
                    make_thermal_item(t_end, campaign.nominal_heat_w, campaign.ambient_c));
            } else {
                const double restore_param = (f.type == FaultType::FpgaSwFault) ? 0.0 : 0.0;
                items.push_back(
                    make_fault_item(t_end, f.id, rule.target, rule.restore_action, restore_param));
            }

            if (f.recovery == RecoveryPolicy::AutoRestoreAndClear) {
                items.push_back(make_fault_item(t_end + f.clear_guard_ns,
                                                f.id,
                                                devs::FaultTarget::SafetySupervisor,
                                                devs::FaultAction::SafetyClearFaults,
                                                0.0));
            } else if (f.recovery == RecoveryPolicy::SoftResetRecovery) {
                items.push_back(make_fault_item(t_end + f.clear_guard_ns,
                                                f.id,
                                                devs::FaultTarget::SafetySupervisor,
                                                devs::FaultAction::SafetySoftReset,
                                                0.0));
            }
        }
    }

    std::stable_sort(items.begin(),
                     items.end(),
                     [](const devs::ScheduledFaultItem& a, const devs::ScheduledFaultItem& b) {
                         return devs::FaultInjectorDevs::item_time_ns(a) <
                                devs::FaultInjectorDevs::item_time_ns(b);
                     });
    return items;
}

devs::ChronosDevsConfig FaultCampaignEngine::build_devs_config(const FaultCampaign& campaign) {
    validate_campaign(campaign);

    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::seconds_to_ns(campaign.sample_period_s);
    cfg.plant_params.ambient_temp_c = campaign.ambient_c;
    cfg.plant_params.nominal_heat_power_w = campaign.nominal_heat_w;

    cfg.sensor_params.sampling_period_s = campaign.sample_period_s;
    cfg.sensor_params.noise_stddev_c = 0.05;

    cfg.network_config.base_delay_ns =
        static_cast<core::SimTimeNs>(std::llround(campaign.network_base_delay_ms * 1.0e6));
    cfg.network_config.max_jitter_ns =
        static_cast<core::SimTimeNs>(std::llround(campaign.network_jitter_ms * 1.0e6));
    cfg.network_config.drop_probability = campaign.network_drop_prob;
    cfg.network_config.seed = campaign.network_seed;
    cfg.can_config.frame_drop_probability = campaign.network_drop_prob;
    cfg.can_config.seed = campaign.network_seed;
    if (campaign.network_base_delay_ms > 0.0 || campaign.network_jitter_ms > 0.0) {
        cfg.enable_integrated_rt_can = false;
    }
    if (campaign.experiment_id == "E08" || campaign.experiment_id == "E08_STALE") {
        // E08 intentionally compares unprotected frozen ADC against stale-packet detection.
        cfg.enable_frozen_sensor_monitor = false;
    }

    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.setpoint_c = campaign.setpoint_c;
    cfg.controller_config.pi_params.sample_time_s = campaign.sample_period_s;

    cfg.safety_config.watchdog_timeout_s = campaign.watchdog_timeout_s;
    cfg.safety_config.deadline_limit_s = campaign.deadline_limit_s;

    cfg.faults = compile_devs_schedule(campaign);
    return cfg;
}

std::vector<FaultTimelineEntry> FaultCampaignEngine::analyze_timeline(
    const FaultCampaign& campaign,
    const std::vector<devs::TelemetryLogMsg>& telemetry,
    const std::vector<devs::PlantTemperatureMsg>& plant_records) {
    validate_campaign(campaign);
    std::vector<FaultTimelineEntry> entries;
    entries.reserve(campaign.faults.size());

    const core::SimTimeNs campaign_end_ns = core::seconds_to_ns(campaign.duration_s);

    for (const auto& f : campaign.faults) {
        FaultTimelineEntry entry;
        entry.fault_id = f.id;
        entry.name = f.name;
        entry.type_name = to_string(f.type);
        entry.activation_s = core::ns_to_seconds(f.activation_time_ns);
        entry.duration_s = core::ns_to_seconds(f.duration_ns);

        const core::SimTimeNs t_end_ns =
            (f.duration_ns > 0)
                ? (f.activation_time_ns + f.duration_ns + f.clear_guard_ns)
                : ((f.type == FaultType::ResetDuringOperation)
                       ? std::min(campaign_end_ns, f.activation_time_ns + core::ms_to_ns(500))
                       : campaign_end_ns);
        const core::SimTimeNs t_restore_ns =
            (f.duration_ns > 0) ? (f.activation_time_ns + f.duration_ns) : campaign_end_ns;

        core::SimTimeNs det_ns = -1;
        core::SimTimeNs ovr_ns = -1;
        core::SimTimeNs rec_ns = -1;

        for (const auto& m : telemetry) {
            if (m.time_ns < f.activation_time_ns) {
                continue;
            }
            if (m.time_ns <= t_end_ns) {
                entry.observed_fault_bits |= m.fault_flags;
            }
            if (det_ns < 0 && m.time_ns <= t_end_ns) {
                const bool mask_hit =
                    (f.expected.expected_fault_mask != 0U) &&
                    ((m.fault_flags & f.expected.expected_fault_mask) == f.expected.expected_fault_mask);
                const bool state_hit =
                    (f.expected.expected_fault_mask == 0U) && (m.safety_state == f.expected.expected_state);
                if (mask_hit || state_hit) {
                    det_ns = m.time_ns;
                }
            }
            if (ovr_ns < 0 && m.time_ns <= t_end_ns && m.override_active) {
                ovr_ns = m.time_ns;
            }
            if (f.recovery != RecoveryPolicy::NonePersistent && m.time_ns >= t_restore_ns &&
                rec_ns < 0 && !m.override_active && m.safety_state == models::SafetyState::Normal) {
                rec_ns = m.time_ns;
            }
        }

        double max_t = -std::numeric_limits<double>::infinity();
        double min_t = std::numeric_limits<double>::infinity();
        for (const auto& p : plant_records) {
            if (p.time_ns >= f.activation_time_ns && p.time_ns <= t_end_ns) {
                max_t = std::max(max_t, p.temperature_c);
                min_t = std::min(min_t, p.temperature_c);
            }
        }
        entry.peak_plant_temp_c = std::isfinite(max_t) ? max_t : campaign.ambient_c;
        entry.min_plant_temp_c = std::isfinite(min_t) ? min_t : campaign.ambient_c;

        if (det_ns >= 0) {
            entry.detected_s = core::ns_to_seconds(det_ns);
            entry.detection_latency_s = core::ns_to_seconds(det_ns - f.activation_time_ns);
        }
        if (ovr_ns >= 0) {
            entry.override_s = core::ns_to_seconds(ovr_ns);
            entry.override_latency_s = core::ns_to_seconds(ovr_ns - f.activation_time_ns);
        }
        if (rec_ns >= 0) {
            entry.recovered_s = core::ns_to_seconds(rec_ns);
        }

        bool ok = true;
        std::ostringstream note;
        if (f.expected.expected_fault_mask != 0U) {
            if (det_ns < 0) {
                ok = false;
                note << "Missing expected fault bits 0x" << std::hex << f.expected.expected_fault_mask;
            } else if ((det_ns - f.activation_time_ns) > f.expected.max_detection_latency_ns) {
                ok = false;
                note << "Detection latency exceeded bound";
            }
        }
        if (f.expected.expected_state == models::SafetyState::FailSafe) {
            if (ovr_ns < 0) {
                ok = false;
                note << (note.tellp() > 0 ? "; " : "") << "Fail-safe override did not activate";
            }
        }
        if (f.expected.expect_recovery && f.duration_ns > 0 &&
            (f.recovery == RecoveryPolicy::AutoRestoreAndClear ||
             f.recovery == RecoveryPolicy::SoftResetRecovery)) {
            if (rec_ns < 0) {
                ok = false;
                note << (note.tellp() > 0 ? "; " : "") << "Expected recovery to NORMAL not observed";
            }
        }
        if (ok) {
            note << "OK";
        }
        entry.expectation_met = ok;
        entry.notes = note.str();
        entries.push_back(std::move(entry));
    }

    return entries;
}

} // namespace chronos::fault_injection
