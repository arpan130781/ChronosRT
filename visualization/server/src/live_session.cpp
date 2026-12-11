#include "chronos/vis/live_session.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace chronos::vis {

namespace {

std::vector<std::string> decode_fault_names(std::uint16_t flags) {
    std::vector<std::string> out;
    if ((flags & models::FaultFlagBit::kCritOvertemp) != 0U) {
        out.emplace_back("CRIT_OVERTEMP");
    }
    if ((flags & models::FaultFlagBit::kSensorInvalid) != 0U) {
        out.emplace_back("SENSOR_INVALID");
    }
    if ((flags & models::FaultFlagBit::kWdtTimeout) != 0U) {
        out.emplace_back("WDT_TIMEOUT");
    }
    if ((flags & models::FaultFlagBit::kDeadlineMiss) != 0U) {
        out.emplace_back("DEADLINE_MISS");
    }
    if ((flags & models::FaultFlagBit::kWarnSeen) != 0U) {
        out.emplace_back("TEMP_WARNING");
    }
    if ((flags & models::FaultFlagBit::kSwFault) != 0U) {
        out.emplace_back("FPGA_SW_FAULT");
    }
    return out;
}

std::string format_event(double t_s, const std::string& msg) {
    std::ostringstream oss;
    oss << "[" << std::fixed << std::setprecision(2) << t_s << "s] " << msg;
    return oss.str();
}

} // namespace

std::string LiveTelemetrySnapshot::to_json_line() const {
    nlohmann::json j = {
        {"type", "telemetry"},
        {"sim_time_s", sim_time_s},
        {"wall_time_s", wall_time_s},
        {"real_time_factor", real_time_factor},
        {"speed_factor", speed_factor},
        {"running", running},
        {"paused", paused},
        {"plant_temp_c", plant_temp_c},
        {"setpoint_c", setpoint_c},
        {"ambient_c", ambient_c},
        {"heat_power_w", heat_power_w},
        {"req_duty", req_duty},
        {"eff_duty", eff_duty},
        {"controller_state", controller_state},
        {"safety_state", safety_state},
        {"override_active", override_active},
        {"watchdog_ok", watchdog_ok},
        {"fault_flags", fault_flags},
        {"fault_names", fault_names},
        {"cpu_load_ms", cpu_load_ms},
        {"cpu_util_pct", cpu_util_pct},
        {"deadline_misses", deadline_misses},
        {"net_latency_ms", net_latency_ms},
        {"net_jitter_ms", net_jitter_ms},
        {"packet_loss", packet_loss},
        {"delivered_packets", delivered_packets},
        {"dropped_packets", dropped_packets},
        {"events", events},
    };
    return j.dump() + "\n";
}

LiveSimulationSession::LiveSimulationSession(double default_horizon_s)
    : horizon_s_(default_horizon_s),
      mailbox_(std::make_shared<devs::LiveCommandMailbox>()),
      pacer_(std::make_unique<realtime::WallClockPacer>(
          realtime::WallClockPacer::Config{1.0, 2000.0, false})) {
    latest_snapshot_.speed_factor = 1.0;
    latest_snapshot_.events.emplace_back("[0.00s] Simulation idle; click Start or send start");
}

LiveSimulationSession::~LiveSimulationSession() { stop(); }

void LiveSimulationSession::set_telemetry_callback(TelemetryCallback cb) {
    std::lock_guard<std::mutex> lk(state_mtx_);
    telemetry_cb_ = std::move(cb);
}

void LiveSimulationSession::start() {
    if (running_.load()) {
        resume();
        return;
    }
    if (worker_.joinable()) {
        worker_.join();
    }

    {
        std::lock_guard<std::mutex> lk(mailbox_->mtx);
        mailbox_->ctrl_queue.clear();
        mailbox_->fault_queue.clear();
        mailbox_->disturbance_queue.clear();
        mailbox_->event_notes.clear();
    }
    pacer_ = std::make_unique<realtime::WallClockPacer>(
        realtime::WallClockPacer::Config{speed_factor_.load(), 2000.0, false});
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        paused_flag_ = false;
        wall_paused_acc_s_ = 0.0;
        wall_start_ = std::chrono::steady_clock::now();
        pending_delayed_clear_.store(false);
        latest_snapshot_ = LiveTelemetrySnapshot{};
        latest_snapshot_.running = true;
        latest_snapshot_.speed_factor = speed_factor_.load();
        latest_snapshot_.events.emplace_back("[0.00s] Simulation started");
    }

    running_.store(true);
    worker_ = std::thread(&LiveSimulationSession::simulation_worker, this);
}

void LiveSimulationSession::stop() {
    const bool was_running = running_.exchange(false);
    if (pacer_) {
        pacer_->request_stop();
    }
    if (worker_.joinable()) {
        worker_.join();
    }
    LiveTelemetrySnapshot snap;
    TelemetryCallback cb;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        latest_snapshot_.running = false;
        latest_snapshot_.paused = false;
        if (was_running) {
            latest_snapshot_.events.push_back(
                format_event(latest_snapshot_.sim_time_s, "Simulation stopped"));
        }
        snap = latest_snapshot_;
        cb = telemetry_cb_;
    }
    if (cb) {
        cb(snap);
    }
}

void LiveSimulationSession::pause() {
    if (!running_.load()) {
        return;
    }
    pacer_->set_paused(true);
    LiveTelemetrySnapshot snap;
    TelemetryCallback cb;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        if (!paused_flag_) {
            paused_flag_ = true;
            pause_t0_ = std::chrono::steady_clock::now();
        }
        latest_snapshot_.paused = true;
        latest_snapshot_.events.push_back(
            format_event(latest_snapshot_.sim_time_s, "Simulation paused"));
        snap = latest_snapshot_;
        cb = telemetry_cb_;
    }
    if (cb) {
        cb(snap);
    }
}

void LiveSimulationSession::resume() {
    if (!running_.load()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        if (paused_flag_) {
            paused_flag_ = false;
            wall_paused_acc_s_ +=
                std::max(0.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - pause_t0_).count());
        }
        latest_snapshot_.paused = false;
        latest_snapshot_.events.push_back(
            format_event(latest_snapshot_.sim_time_s, "Simulation resumed"));
    }
    pacer_->set_paused(false);
}

void LiveSimulationSession::schedule_delayed_clear(core::SimTimeNs delay_ns) {
    double base_t = 0.0;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        base_t = latest_snapshot_.sim_time_s;
    }
    delayed_clear_sim_time_s_.store(base_t + static_cast<double>(delay_ns) * 1.0e-9);
    pending_delayed_clear_.store(true);
}

bool LiveSimulationSession::apply_command_json(const std::string& json_line) {
    nlohmann::json j;
    try {
        j = nlohmann::json::parse(json_line);
    } catch (const std::exception&) {
        return false;
    }
    if (!j.is_object() || !j.contains("cmd") || !j.at("cmd").is_string()) {
        return false;
    }
    const std::string cmd = j.at("cmd").get<std::string>();

    if (cmd == "start") {
        start();
        return true;
    }
    if (cmd == "pause") {
        pause();
        return true;
    }
    if (cmd == "resume") {
        resume();
        return true;
    }
    if (cmd == "stop") {
        stop();
        return true;
    }
    if (cmd == "set_speed") {
        const double spd = std::clamp(j.value("value", 1.0), 0.1, 100.0);
        speed_factor_.store(spd);
        if (pacer_) {
            pacer_->set_speed_factor(spd);
        }
        std::ostringstream oss;
        oss << "Speed set to " << std::fixed << std::setprecision(1) << spd << "x";
        mailbox_->push_ctrl(devs::ExperimentCtrlMsg{0, false, 35.0, false, false}, oss.str());
        return true;
    }
    if (cmd == "set_setpoint") {
        const double sp = std::clamp(j.value("value", 35.0), 15.0, 75.0);
        std::ostringstream oss;
        oss << "Setpoint -> " << std::fixed << std::setprecision(1) << sp << " degC";
        mailbox_->push_ctrl(devs::ExperimentCtrlMsg{0, true, sp, false, false}, oss.str());
        return true;
    }
    if (cmd == "set_heat_power") {
        const double p = std::clamp(j.value("value", 60.0), 0.0, 200.0);
        std::ostringstream oss;
        oss << "Heat load -> " << std::fixed << std::setprecision(1) << p << " W";
        mailbox_->push_disturbance(devs::ThermalDisturbanceMsg{0, true, p, false, 25.0}, oss.str());
        return true;
    }
    if (cmd == "set_net_latency_ms") {
        const double lat_ms = std::clamp(j.value("value", 0.0), 0.0, 500.0);
        const double jit_ms = std::clamp(j.value("jitter_ms", lat_ms * 0.2), 0.0, 200.0);
        std::ostringstream oss;
        oss << "Network delay -> " << std::fixed << std::setprecision(1) << lat_ms << " ms";
        mailbox_->push_fault(
            devs::FaultCommandMsg{0, 90001U, devs::FaultTarget::Network,
                                  devs::FaultAction::NetworkExtraDelayNs, lat_ms * 1.0e6},
            oss.str());
        mailbox_->push_fault(devs::FaultCommandMsg{
            0, 90002U, devs::FaultTarget::Network, devs::FaultAction::NetworkJitterNs, jit_ms * 1.0e6});
        return true;
    }
    if (cmd == "set_packet_loss") {
        double p = j.value("value", 0.0);
        if (p > 1.0) {
            p /= 100.0; // Allow percentage (0..100) or normalized probability (0..1)
        }
        p = std::clamp(p, 0.0, 0.99);
        std::ostringstream oss;
        oss << "Packet loss -> " << std::fixed << std::setprecision(1) << (p * 100.0) << "%";
        mailbox_->push_fault(
            devs::FaultCommandMsg{0, 90003U, devs::FaultTarget::Network,
                                  devs::FaultAction::NetworkDropProb, p},
            oss.str());
        return true;
    }
    if (cmd == "set_cpu_load_ms") {
        const double ms = std::clamp(j.value("value", 0.0), 0.0, 60.0);
        std::ostringstream oss;
        oss << "Controller extra CPU delay -> " << std::fixed << std::setprecision(1) << ms << " ms";
        mailbox_->push_fault(
            devs::FaultCommandMsg{0, 90004U, devs::FaultTarget::Controller,
                                  devs::FaultAction::ControllerComputeDelayMs, ms},
            oss.str());
        return true;
    }
    if (cmd == "controller_reset") {
        mailbox_->push_ctrl(devs::ExperimentCtrlMsg{0, false, 35.0, false, true},
                            "Controller & safety soft reset");
        return true;
    }
    if (cmd == "clear_faults") {
        mailbox_->push_fault(
            devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0},
            "Restoring sensor/controller/network faults");
        mailbox_->push_fault(devs::FaultCommandMsg{
            0, 0U, devs::FaultTarget::Controller, devs::FaultAction::ControllerRestore, 0.0});
        mailbox_->push_fault(devs::FaultCommandMsg{
            0, 0U, devs::FaultTarget::Network, devs::FaultAction::NetworkRestore, 0.0});
        mailbox_->push_fault(devs::FaultCommandMsg{
            0, 0U, devs::FaultTarget::SafetySupervisor, devs::FaultAction::SafetySwFault, 0.0});
        schedule_delayed_clear(core::ms_to_ns(120));
        return true;
    }
    if (cmd == "inject_fault") {
        const std::string fault = j.value("fault", std::string{});
        if (fault == "sensor_disconnect") {
            mailbox_->push_fault(devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor,
                                                       devs::FaultAction::SensorDisconnect, 0.0},
                                 "Injected SensorDisconnect");
        } else if (fault == "sensor_freeze") {
            mailbox_->push_fault(devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor,
                                                       devs::FaultAction::SensorFreeze, 0.0},
                                 "Injected SensorFreeze");
        } else if (fault == "sensor_out_of_range") {
            mailbox_->push_fault(devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor,
                                                       devs::FaultAction::SensorOutOfRange, 0.0},
                                 "Injected SensorOutOfRange");
        } else if (fault == "missing_heartbeat") {
            mailbox_->push_fault(
                devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Controller,
                                      devs::FaultAction::ControllerMissHeartbeat, 0.0},
                "Injected MissingHeartbeat");
        } else if (fault == "controller_freeze") {
            mailbox_->push_fault(devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Controller,
                                                       devs::FaultAction::ControllerFreeze, 0.0},
                                 "Injected ControllerFreeze");
        } else if (fault == "controller_deadline_miss") {
            mailbox_->push_fault(
                devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Controller,
                                      devs::FaultAction::ControllerDeadlineMiss, 0.0},
                "Injected ControllerDeadlineMiss");
        } else if (fault == "fpga_sw_fault") {
            mailbox_->push_fault(
                devs::FaultCommandMsg{0, 0U, devs::FaultTarget::SafetySupervisor,
                                      devs::FaultAction::SafetySwFault, 1.0},
                "Injected FPGA SW Fault");
        } else if (fault == "can_blackout") {
            mailbox_->push_fault(devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Network,
                                                       devs::FaultAction::NetworkDropAll, 0.0},
                                 "Injected CAN Blackout");
        } else if (fault == "clear_all") {
            return apply_command_json(R"({"cmd":"clear_faults"})");
        } else {
            return false;
        }
        return true;
    }

    return false;
}

LiveTelemetrySnapshot LiveSimulationSession::current_snapshot() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return latest_snapshot_;
}

void LiveSimulationSession::simulation_worker() {
    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::ms_to_ns(50);
    cfg.sensor_params.noise_stddev_c = 0.05;
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;
    cfg.safety_config.deadline_limit_s = 0.025;
    cfg.live_mailbox = mailbox_;
    cfg.live_poll_period_ns = core::ms_to_ns(25);

    auto sys = std::make_shared<devs::ChronosDevsSystem>("chronos_live", cfg);
    cadmium::RootCoordinator root(sys);

    root.start();
    pacer_->reset(0.0);

    auto top = root.getTopCoordinator();
    std::uint64_t deadline_misses = 0U;
    double last_published_sim_t = -1.0;
    std::string prev_safety_state = models::to_string(models::SafetyState::Initialize);

    while (running_.load() && top->getTimeNext() <= horizon_s_) {
        const double t_next = top->getTimeNext();
        if (pending_delayed_clear_.load() && t_next >= delayed_clear_sim_time_s_.load()) {
            pending_delayed_clear_.store(false);
            mailbox_->push_fault(
                devs::FaultCommandMsg{0, 0U, devs::FaultTarget::SafetySupervisor,
                                      devs::FaultAction::SafetyClearFaults, 0.0},
                "Clearing SafetySupervisor latched faults");
        }
        if (!pacer_->wait_until_sim_time(t_next)) {
            break;
        }
        if (!running_.load()) {
            break;
        }

        root.simulate(1L);
        const double t_last = top->getTimeLast();
        pacer_->mark_step_completed(t_last);

        const auto& safety_st = sys->control_safety->safety->current_state().last_status;
        if (safety_st.deadline_missed_live) {
            ++deadline_misses;
        }

        const std::string cur_safety = models::to_string(safety_st.state);
        const bool state_changed = (cur_safety != prev_safety_state);

        if (state_changed || (t_last - last_published_sim_t) >= 0.049) {
            last_published_sim_t = t_last;
            const auto& plant_st = sys->plant_loop->plant->current_state().plant.state();
            const auto& ctrl_st = sys->control_safety->controller->current_state();

            LiveTelemetrySnapshot snap;
            snap.sim_time_s = t_last;
            const core::SimTimeNs overload_ns = sys->controller_overload_ns();
            const double extra_cpu_ms = static_cast<double>(overload_ns) * 1.0e-6;
            // Baseline 6-task thermal workload utilization is 38.0% over 50 ms frame (Section 15)
            snap.cpu_load_ms = 19.0 + extra_cpu_ms;
            snap.cpu_util_pct = (snap.cpu_load_ms / 50.0) * 100.0;
            snap.deadline_misses = deadline_misses;

            snap.plant_temp_c = plant_st.temperature_c;
            snap.setpoint_c = ctrl_st.active_setpoint_c;
            snap.ambient_c = plant_st.ambient_temp_c;
            snap.heat_power_w = plant_st.heat_power_w;
            snap.req_duty = ctrl_st.pending_cmd.duty_norm;
            snap.eff_duty = safety_st.effective_duty_norm;

            const bool dl_fault = sys->control_safety->scheduler
                                      ? sys->control_safety->scheduler->current_state().deadline_miss_fault
                                      : ctrl_st.deadline_miss_fault;
            const bool hb_sup = sys->control_safety->scheduler
                                    ? sys->control_safety->scheduler->current_state().suppress_heartbeat_fault
                                    : ctrl_st.suppress_heartbeat_fault;
            const bool ctrl_frozen = sys->control_safety->scheduler
                                         ? sys->control_safety->scheduler->current_state().frozen_fault
                                         : ctrl_st.frozen_fault;

            if (ctrl_frozen) {
                snap.controller_state = "Frozen";
            } else if (dl_fault || overload_ns > ctrl_st.deadline_limit_ns) {
                snap.controller_state = "DeadlineOverrun";
            } else if (hb_sup) {
                snap.controller_state = "HB_Suppressed";
            } else {
                snap.controller_state = "Normal";
            }

            snap.safety_state = cur_safety;
            snap.override_active = safety_st.override_active;
            snap.watchdog_ok = !safety_st.wdt_expired_live;
            snap.fault_flags = safety_st.latched_faults;
            snap.fault_names = decode_fault_names(safety_st.latched_faults);

            const core::SimTimeNs elapsed_ns = core::seconds_to_ns(std::max(0.0, t_last));
            snap.net_latency_ms = sys->network_latency_ms(elapsed_ns);
            snap.net_jitter_ms = sys->network_jitter_ms(elapsed_ns);
            snap.packet_loss = sys->network_drop_probability();
            snap.delivered_packets = sys->network_delivered_count();
            snap.dropped_packets = sys->network_dropped_count();

            auto notes = mailbox_->take_notes();
            if (state_changed) {
                notes.push_back("Safety FSM: " + prev_safety_state + " -> " + cur_safety);
                prev_safety_state = cur_safety;
            }
            for (const auto& n : notes) {
                snap.events.push_back(format_event(t_last, n));
            }

            TelemetryCallback cb;
            {
                std::lock_guard<std::mutex> lk(state_mtx_);
                const double wall_raw =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start_)
                        .count();
                snap.wall_time_s = std::max(0.0, wall_raw - wall_paused_acc_s_);
                snap.real_time_factor =
                    (snap.wall_time_s > 1e-6) ? (snap.sim_time_s / snap.wall_time_s) : 0.0;
                snap.speed_factor = speed_factor_.load();
                snap.running = running_.load();
                snap.paused = paused_flag_;
                latest_snapshot_ = snap;
                cb = telemetry_cb_;
            }
            if (cb) {
                cb(snap);
            }
        }
    }

    root.stop();
    running_.store(false);
}

} // namespace chronos::vis
