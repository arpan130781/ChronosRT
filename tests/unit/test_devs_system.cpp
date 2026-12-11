#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/simulation/parallel_root_coordinator.hpp>
#include <cadmium/core/simulation/root_coordinator.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <vector>

using Catch::Approx;
using namespace chronos::core;
using namespace chronos::devs;
using namespace chronos::models;

namespace {

ChronosDevsConfig make_baseline_devs_config() {
    ChronosDevsConfig cfg;
    cfg.sample_period_ns = ms_to_ns(50);
    cfg.sensor_params.sampling_period_s = 0.05;
    cfg.sensor_params.noise_stddev_c = 0.0;
    cfg.sensor_params.quantization_step_c = 0.0;

    const auto [kp, ki] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    cfg.controller_config.mode = ControllerMode::PI;
    cfg.controller_config.pi_params.setpoint_c = 35.0;
    cfg.controller_config.pi_params.kp = kp;
    cfg.controller_config.pi_params.ki = ki;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;
    cfg.safety_config.deadline_limit_s = 0.050;
    return cfg;
}

} // namespace

TEST_CASE("Cadmium DEVS closed-loop matches Phase 2 direct reference to machine precision", "[devs][equivalence]") {
    auto cfg = make_baseline_devs_config();
    cfg.enable_integrated_rt_can = false; // Level-2 mathematical zero-delay parity reference
    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(400.0 + 1e-9);
    root.stop();

    // Direct Phase 2 loop reference
    ThermalPlant plant(cfg.plant_params);
    TemperatureSensor sensor(cfg.sensor_params);
    PIController pi(cfg.controller_config.pi_params);
    CoolingActuator act(cfg.actuator_params);

    const auto& devs_plant = logger->current_state().plant_records;
    REQUIRE(devs_plant.size() == 8001U);

    double max_temp_diff = 0.0;
    for (std::size_t k = 0; k <= 8000U; ++k) {
        const double t = static_cast<double>(k) * 0.05;
        max_temp_diff = std::max(max_temp_diff,
                                 std::abs(devs_plant[k].temperature_c - plant.state().temperature_c));
        const auto r = sensor.sample(t, plant.state().temperature_c);
        const auto dec = pi.update(t, r);
        const auto act_st = act.apply(dec.duty_command, false, 0.05);
        if (k < 8000U) {
            plant.step(0.05, ThermalInputs{25.0, 60.0, act_st.effective_duty}, IntegrationMethod::ExactAnalytical);
        }
    }

    REQUIRE(max_temp_diff < 1e-11);
    REQUIRE(devs_plant.back().temperature_c == Approx(35.0).margin(1e-4));
}

TEST_CASE("Cadmium DEVS hierarchical, flattened, and OpenMP parallel coordinators agree", "[devs][parallel]") {
    const auto cfg = make_baseline_devs_config();

    auto run_mode = [&](bool flatten, bool parallel) {
        auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
        auto logger = sys->logger;
        if (parallel) {
            cadmium::ParallelRootCoordinator root(sys);
            root.start();
            root.simulate(100.0 + 1e-9, 2U);
            root.stop();
        } else {
            if (flatten) {
                sys->flatten();
            }
            cadmium::RootCoordinator root(sys);
            root.start();
            root.simulate(100.0 + 1e-9);
            root.stop();
        }
        return logger->current_state().plant_records;
    };

    const auto hier = run_mode(false, false);
    const auto flat = run_mode(true, false);
    const auto omp = run_mode(true, true);

    REQUIRE(hier.size() == flat.size());
    REQUIRE(hier.size() == omp.size());
    REQUIRE(hier.back().temperature_c == Approx(flat.back().temperature_c).margin(1e-12));
    REQUIRE(hier.back().temperature_c == Approx(omp.back().temperature_c).margin(1e-12));
}

TEST_CASE("Cadmium DEVS simulation with stochastic noise, jitter, and packet drops is deterministic", "[devs][determinism]") {
    auto cfg = make_baseline_devs_config();
    cfg.enable_integrated_rt_can = false;
    cfg.sensor_params.noise_stddev_c = 0.25;
    cfg.sensor_params.seed = 4242ULL;
    cfg.network_config.base_delay_ns = ms_to_ns(5);
    cfg.network_config.max_jitter_ns = ms_to_ns(4);
    cfg.network_config.drop_probability = 0.1;
    cfg.network_config.seed = 9001ULL;

    auto run_once = [](const ChronosDevsConfig& c) {
        auto sys = std::make_shared<ChronosDevsSystem>("chronos", c);
        auto logger = sys->logger;
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(50.0 + 1e-9);
        root.stop();
        return logger->current_state().plant_records;
    };

    const auto r1 = run_once(cfg);
    const auto r2 = run_once(cfg);
    REQUIRE(r1.size() == r2.size());
    for (std::size_t i = 0; i < r1.size(); ++i) {
        REQUIRE(r1[i].time_ns == r2[i].time_ns);
        REQUIRE(r1[i].temperature_c == r2[i].temperature_c);
    }
}

TEST_CASE("ThermalPlantDevs handles confluent simultaneous internal and external events accurately", "[devs][confluent]") {
    // Schedule disturbance & actuator step at the exact internal report boundary t = 50 ms
    auto cfg = make_baseline_devs_config();
    cfg.faults.push_back(ScheduledFaultItem{
        {},
        ThermalDisturbanceMsg{ms_to_ns(50), true, 120.0, false, 25.0},
        true,
    });

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(0.100 + 1e-9);
    root.stop();

    const auto& recs = logger->current_state().plant_records;
    REQUIRE(recs.size() == 3U);
    REQUIRE(recs[0].time_ns == 0);
    REQUIRE(recs[1].time_ns == ms_to_ns(50));
    // At t = 50 ms, heat power was still 60 W during [0, 50 ms]
    REQUIRE(recs[1].heat_power_w == Approx(60.0));
    REQUIRE(recs[2].time_ns == ms_to_ns(100));
    // During [50 ms, 100 ms], confluent transition applied P_heat = 120 W
    REQUIRE(recs[2].heat_power_w == Approx(120.0));
}

TEST_CASE("Cadmium DEVS FaultInjector triggers SafetySupervisor FailSafe override and recovery", "[devs][faults]") {
    auto cfg = make_baseline_devs_config();
    // Disconnect sensor at t = 100 s, restore at t = 110 s, clear faults at t = 111 s
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(100.0), 1U, FaultTarget::Sensor, FaultAction::SensorDisconnect, 0.0},
        {},
        false,
    });
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(110.0), 1U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0},
        {},
        false,
    });
    cfg.experiment_commands.push_back(
        ExperimentCtrlMsg{seconds_to_ns(111.0), false, 35.0, true, false});

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;
    auto safety = sys->control_safety->safety;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(120.0 + 1e-9);
    root.stop();

    const auto& telem = logger->current_state().telemetry_records;
    bool saw_failsafe_during_fault = false;
    bool recovered_normal = false;
    for (const auto& t : telem) {
        if (t.time_ns >= seconds_to_ns(100.0) && t.time_ns < seconds_to_ns(111.0) &&
            t.safety_state == SafetyState::FailSafe && t.override_active &&
            t.effective_duty == Approx(1.0)) {
            saw_failsafe_during_fault = true;
        }
        if (t.time_ns >= seconds_to_ns(112.0) && t.safety_state == SafetyState::Normal &&
            !t.override_active) {
            recovered_normal = true;
        }
    }
    REQUIRE(saw_failsafe_during_fault);
    REQUIRE(recovered_normal);
    REQUIRE(safety->current_state().last_status.state == SafetyState::Normal);
}

TEST_CASE("Cadmium DEVS SafetySupervisor detects missed controller heartbeat within watchdog timeout", "[devs][watchdog]") {
    auto cfg = make_baseline_devs_config();
    cfg.safety_config.watchdog_timeout_s = 0.250;
    // Suppress controller heartbeats starting at t = 10.0 s
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(10.0), 1U, FaultTarget::Controller, FaultAction::ControllerMissHeartbeat, 0.0},
        {},
        false,
    });

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(12.0 + 1e-9);
    root.stop();

    const auto& telem = logger->current_state().telemetry_records;
    bool detected_within_bound = false;
    for (const auto& t : telem) {
        if (t.time_ns > seconds_to_ns(10.0) && t.safety_state == SafetyState::FailSafe &&
            (t.fault_flags & FaultFlagBit::kWdtTimeout) != 0U) {
            // Last heartbeat before 10.0 s was at 9.95 s, so timeout <= 10.20 s (<= 0.25 s after last hb)
            REQUIRE(t.time_ns <= seconds_to_ns(10.26));
            REQUIRE(t.effective_duty == Approx(1.0));
            detected_within_bound = true;
            break;
        }
    }
    REQUIRE(detected_within_bound);
}

TEST_CASE("ControllerDevs detects delayed packet staleness using actual sim time", "[devs][freshness]") {
    auto cfg = make_baseline_devs_config();
    cfg.enable_integrated_rt_can = false;
    cfg.network_config.base_delay_ns = ms_to_ns(800);
    cfg.controller_config.pi_params.stale_timeout_s = 0.400;

    auto sys = std::make_shared<ChronosDevsSystem>("chronos_stale", cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(2.0);
    root.stop();

    const auto& ctrl_state = sys->control_safety->controller->current_state();
    REQUIRE(ctrl_state.pi.packet_stats().rejected_stale > 0ULL);
    REQUIRE(ctrl_state.pending_cmd.healthy == false);
    REQUIRE(ctrl_state.pending_cmd.duty_norm == Approx(1.0));
}

TEST_CASE("Fault-ID isolation ignores unknown/repeated clear IDs and tracks concurrent compute delays",
          "[devs][faults][isolation]") {
    auto cfg = make_baseline_devs_config();
    cfg.faults = {
        // Two distinct concurrent sensor faults (#10 and #11)
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.0), 10U, FaultTarget::Sensor, FaultAction::SensorDisconnect, 0.0},
            {},
            false},
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.2), 11U, FaultTarget::Sensor, FaultAction::SensorOutOfRange, 0.0},
            {},
            false},
        // Unknown ID 999 must NOT clear #10 or #11
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.5), 999U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0},
            {},
            false},
        // Clear #10 cleanly, repeated #10 must NOT clear #11
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(2.0), 10U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0},
            {},
            false},
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(2.2), 10U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0},
            {},
            false},
        // Concurrent controller compute delay faults (#20 = +12 ms, #21 = +15 ms -> +27 ms total)
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.0), 20U, FaultTarget::Controller, FaultAction::ControllerComputeDelayMs, 12.0},
            {},
            false},
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.2), 21U, FaultTarget::Controller, FaultAction::ControllerComputeDelayMs, 15.0},
            {},
            false},
        // Unknown ID 888 must NOT clear controller compute delays; clearing #20 leaves +15 ms from #21
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(1.5), 888U, FaultTarget::Controller, FaultAction::ControllerRestore, 0.0},
            {},
            false},
        ScheduledFaultItem{
            FaultCommandMsg{seconds_to_ns(2.0), 20U, FaultTarget::Controller, FaultAction::ControllerRestore, 0.0},
            {},
            false},
    };

    auto sys = std::make_shared<ChronosDevsSystem>("chronos_iso", cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(3.0);
    root.stop();

    const auto& s_st = sys->plant_loop->sensor->current_state();
    REQUIRE(s_st.active_out_of_range_ids.contains(11U));
    REQUIRE_FALSE(s_st.active_disconnect_ids.contains(10U));

    const auto& c_st = sys->control_safety->controller->current_state();
    REQUIRE(c_st.compute_delay_ns == ms_to_ns(15));
    REQUIRE(c_st.active_compute_delay_ms.contains(21U));
    REQUIRE_FALSE(c_st.active_compute_delay_ms.contains(20U));
    REQUIRE(sys->control_safety->scheduler != nullptr);
    REQUIRE(sys->control_safety->scheduler->current_state().extra_overload_ns == ms_to_ns(15));
}

TEST_CASE("Integrated VirtualCanBus and VirtualCpuScheduler emit lifecycle events and trip FPGA deadline monitor",
          "[devs][integrated][can][scheduler]") {
    auto cfg = make_baseline_devs_config();
    cfg.enable_integrated_rt_can = true;
    cfg.safety_config.deadline_limit_s = 0.015;
    cfg.can_background_flows = {
        chronos::network::CanFlowSpec{0x040U, 8U, ms_to_ns(1), ms_to_ns(1), 0},
        chronos::network::CanFlowSpec{0x060U, 8U, ms_to_ns(2), ms_to_ns(2), 0},
    };
    // Build a workload where EDF meets 15ms control deadline while higher-rate blocking pushes RMS over!
    chronos::realtime::TaskSpec t_mon;
    t_mon.task_id = 1U;
    t_mon.name = "safety_mon";
    t_mon.period_ns = ms_to_ns(10);
    t_mon.wcet_ns = ms_to_ns(4);
    t_mon.deadline_ns = ms_to_ns(10);
    t_mon.periodic_enabled = true;

    chronos::realtime::TaskSpec t_comm;
    t_comm.task_id = 2U;
    t_comm.name = "comm_proc";
    t_comm.period_ns = ms_to_ns(12);
    t_comm.wcet_ns = ms_to_ns(4);
    t_comm.deadline_ns = ms_to_ns(12);
    t_comm.periodic_enabled = true;

    chronos::realtime::TaskSpec t_ctrl;
    t_ctrl.task_id = 4U;
    t_ctrl.name = "control_pi";
    t_ctrl.period_ns = ms_to_ns(50);
    t_ctrl.wcet_ns = ms_to_ns(4);
    t_ctrl.deadline_ns = ms_to_ns(15);
    t_ctrl.periodic_enabled = false;

    cfg.scheduler_tasks = {t_mon, t_comm, t_ctrl};

    // 1. Under EDF, control_pi (D=15ms) runs ahead of longer-deadline interfering jobs and passes cleanly
    cfg.scheduling_policy = chronos::realtime::SchedulingPolicy::EarliestDeadlineFirst;
    auto edf_sys = std::make_shared<ChronosDevsSystem>("edf_int", cfg);
    {
        cadmium::RootCoordinator root(edf_sys);
        root.start();
        root.simulate(2.0);
        root.stop();
    }

    const auto& edf_tasks = edf_sys->logger->current_state().task_records;
    bool saw_rel = false, saw_start = false, saw_comp = false;
    for (const auto& ev : edf_tasks) {
        if (ev.task_id == 4U) {
            if (ev.kind == chronos::realtime::TaskEventKind::TaskRelease) saw_rel = true;
            if (ev.kind == chronos::realtime::TaskEventKind::TaskStart) saw_start = true;
            if (ev.kind == chronos::realtime::TaskEventKind::TaskCompletion) saw_comp = true;
        }
    }
    REQUIRE(saw_rel);
    REQUIRE(saw_start);
    REQUIRE(saw_comp);
    REQUIRE(edf_sys->can_network->current_state().bus.accum_stats().delivered_count > 100U);
    REQUIRE((edf_sys->control_safety->safety->current_state().last_status.latched_faults &
             FaultFlagBit::kDeadlineMiss) == 0U);

    // 2. Under RMS with identical workload (safety_mon T=10 + comm_proc T=12 preempt control T=50),
    //    control response slips past 15 ms -> real scheduler DeadlineBound & SafetySupervisor kDeadlineMiss fire!
    cfg.scheduling_policy = chronos::realtime::SchedulingPolicy::RateMonotonic;
    auto rms_sys = std::make_shared<ChronosDevsSystem>("rms_int", cfg);
    {
        cadmium::RootCoordinator root(rms_sys);
        root.start();
        root.simulate(2.0);
        root.stop();
    }
    REQUIRE((rms_sys->control_safety->safety->current_state().last_status.latched_faults &
             FaultFlagBit::kDeadlineMiss) != 0U);
    REQUIRE(rms_sys->control_safety->safety->current_state().last_status.state ==
            SafetyState::FailSafe);
}

TEST_CASE("SafetySupervisorDevs preserves simultaneous job completions/releases and fault-clear ordering",
          "[devs][ordering]") {
    class SimultaneousDriver : public cadmium::Atomic<int> {
      public:
        cadmium::Port<HeartbeatMsg> out_hb;
        cadmium::Port<FaultCommandMsg> out_fault;
        cadmium::Port<SensorSampleMsg> out_sensor;

        explicit SimultaneousDriver(const std::string& component_id)
            : cadmium::Atomic<int>(component_id, 0) {
            out_hb = addOutPort<HeartbeatMsg>("out_hb");
            out_fault = addOutPort<FaultCommandMsg>("out_fault");
            out_sensor = addOutPort<SensorSampleMsg>("out_sensor");
        }
        void internalTransition(int& s) const override { ++s; }
        void externalTransition(int&, double) const override {}
        void output(const int& s) const override {
            if (s == 0) {
                out_sensor->addMessage(SensorSampleMsg{0, 25.0, 0x1900, true, 1U});
                out_hb->addMessage(HeartbeatMsg{0, 1U, true, false, true, 1U});  // Job 1 start
                out_hb->addMessage(HeartbeatMsg{0, 2U, true, false, false, 2U}); // Job 2 start same ts
            } else if (s == 1) {
                // At 10ms: Job 1 completes AND Job 3 releases, PLUS stale fault activated earlier
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(10), 1U, false, true, true, 3U});
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(10), 3U, true, false, false, 4U});
                out_fault->addMessage(FaultCommandMsg{
                    ms_to_ns(10), 77U, FaultTarget::SafetySupervisor, FaultAction::SafetySwFault, 1.0});
            } else if (s == 2) {
                // At 15ms: simultaneous clear of old fault 77 AND activation of new fault 88!
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(15), 2U, false, true, true, 5U});
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(15), 3U, false, true, true, 6U});
                out_fault->addMessage(FaultCommandMsg{
                    ms_to_ns(15), 77U, FaultTarget::SafetySupervisor, FaultAction::SafetyClearFaults, 0.0});
                out_fault->addMessage(FaultCommandMsg{
                    ms_to_ns(15), 88U, FaultTarget::SafetySupervisor, FaultAction::SafetySwFault, 1.0});
            }
        }
        [[nodiscard]] double timeAdvance(const int& s) const override {
            if (s == 0) return 0.0;
            if (s == 1) return 0.010;
            if (s == 2) return 0.005;
            return std::numeric_limits<double>::infinity();
        }
    };

    class SimTop : public cadmium::Coupled {
      public:
        std::shared_ptr<SimultaneousDriver> drv;
        std::shared_ptr<SafetySupervisorDevs> sup;
        explicit SimTop(const std::string& component_id) : cadmium::Coupled(component_id) {
            SafetyConfig sc;
            sc.watchdog_timeout_s = 0.100;
            sc.deadline_limit_s = 0.020;
            drv = addComponent<SimultaneousDriver>("drv");
            sup = addComponent<SafetySupervisorDevs>("sup", sc);
            addCoupling(drv->out_hb, sup->in_heartbeat);
            addCoupling(drv->out_fault, sup->in_fault);
            addCoupling(drv->out_sensor, sup->in_sensor);
        }
    };

    auto top = std::make_shared<SimTop>("sim_top");
    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(0.030);
    root.stop();

    const auto& st = top->sup->current_state();
    // All 3 jobs started & completed without slot loss, and fault 88 survived concurrent clear of fault 77!
    REQUIRE(st.ref.active_deadline_slots() == 0U);
    REQUIRE(st.last_status.state == SafetyState::FailSafe);
    REQUIRE((st.last_status.latched_faults & FaultFlagBit::kSwFault) != 0U);
    REQUIRE(st.latch.active_sw_fault_ids.contains(88U));
    REQUIRE_FALSE(st.latch.active_sw_fault_ids.contains(77U));
}

TEST_CASE("ChronosDevsSystem integrates FrozenSensorMonitorDevs across steady, frozen, disturbance, and dual-sensor modes",
          "[devs][frozen_monitor]") {
    auto base_cfg = make_baseline_devs_config();
    base_cfg.enable_frozen_sensor_monitor = true;
    base_cfg.frozen_monitor_config.mode = FrozenMonitorMode::ResidualOnly;

    // 1. Healthy steady operation produces zero false alarms
    auto healthy_sys = std::make_shared<ChronosDevsSystem>("fm_healthy", base_cfg);
    {
        cadmium::RootCoordinator root(healthy_sys);
        root.start();
        root.simulate(30.0);
        root.stop();
    }
    REQUIRE(healthy_sys->frozen_monitor->current_state().detection_count == 0U);
    REQUIRE(healthy_sys->control_safety->safety->current_state().last_status.state ==
            SafetyState::Normal);

    // 2. Frozen primary during heat surge triggers residual FrozenSensorMonitorDevs -> FAIL_SAFE -> recovery
    auto frozen_cfg = base_cfg;
    frozen_cfg.faults = {
        ScheduledFaultItem{FaultCommandMsg{seconds_to_ns(2.0), 1U, FaultTarget::Sensor, FaultAction::SensorFreeze, 0.0}, {}, false},
        ScheduledFaultItem{FaultCommandMsg{seconds_to_ns(12.0), 1U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0}, {}, false},
    };
    frozen_cfg.experiment_commands = {
        ExperimentCtrlMsg{seconds_to_ns(13.0), false, 35.0, true, false},
    };
    auto frozen_sys = std::make_shared<ChronosDevsSystem>("fm_frozen", frozen_cfg);
    {
        cadmium::RootCoordinator root(frozen_sys);
        root.start();
        root.simulate(20.0);
        root.stop();
    }
    REQUIRE(frozen_sys->frozen_monitor->current_state().detection_count >= 1U);
    bool saw_fs = false;
    bool rec_norm = false;
    for (const auto& t : frozen_sys->logger->current_state().telemetry_records) {
        if (t.safety_state == SafetyState::FailSafe &&
            (t.fault_flags & FaultFlagBit::kSwFault) != 0U) {
            saw_fs = true;
        }
        if (saw_fs && t.time_ns >= seconds_to_ns(15.0) && t.safety_state == SafetyState::Normal) {
            rec_norm = true;
        }
    }
    REQUIRE(saw_fs);
    REQUIRE(rec_norm);

    // 3. Dual-sensor mode stays immune to unmodeled heat disturbances and flags disagreement
    auto dual_cfg = base_cfg;
    dual_cfg.enable_redundant_sensor = true;
    dual_cfg.redundant_sensor_params = dual_cfg.sensor_params;
    dual_cfg.redundant_sensor_params.seed = 4242ULL;
    dual_cfg.frozen_monitor_config.mode = FrozenMonitorMode::AutoDualOrResidual;
    dual_cfg.faults = {
        ScheduledFaultItem{{}, ThermalDisturbanceMsg{seconds_to_ns(2.0), true, 110.0, false, 25.0}, true},
    };
    auto dist_sys = std::make_shared<ChronosDevsSystem>("fm_dist_dual", dual_cfg);
    {
        cadmium::RootCoordinator root(dist_sys);
        root.start();
        root.simulate(20.0);
        root.stop();
    }
    REQUIRE(dist_sys->frozen_monitor->current_state().detection_count == 0U);
}

TEST_CASE("SafetySupervisorDevs preserves job identity across late completion and autonomous B expiration",
          "[devs][phase11][deadline]") {
    class LateProbeDriver : public cadmium::Atomic<std::size_t> {
      public:
        cadmium::Port<HeartbeatMsg> out_hb;
        cadmium::Port<ExperimentCtrlMsg> out_ctrl;
        explicit LateProbeDriver(const std::string& component_id)
            : cadmium::Atomic<std::size_t>(component_id, 0U) {
            out_hb = addOutPort<HeartbeatMsg>("out_hb");
            out_ctrl = addOutPort<ExperimentCtrlMsg>("out_ctrl");
        }
        void internalTransition(std::size_t& s) const override { ++s; }
        void externalTransition(std::size_t&, double) const override {}
        void output(const std::size_t& s) const override {
            if (s == 0U) { // t=0ms: Release Job A (id=1)
                out_hb->addMessage(HeartbeatMsg{0, 1U, true, false, false, 1U});
            } else if (s == 1U) { // t=5ms: Release Job B (id=2)
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(5), 2U, true, false, false, 2U});
            } else if (s == 2U) { // t=12ms (after A expired at 11ms): A completes late
                out_hb->addMessage(HeartbeatMsg{ms_to_ns(12), 1U, false, true, false, 3U});
            } else if (s == 3U) { // t=13ms: clear latched fault -> Normal; B (rel=5) still open!
                out_ctrl->addMessage(ExperimentCtrlMsg{ms_to_ns(13), false, 35.0, true, false});
            }
        }
        [[nodiscard]] double timeAdvance(const std::size_t& s) const override {
            if (s == 0U) return 0.0;
            if (s == 1U) return 0.005;
            if (s == 2U) return 0.007;
            if (s == 3U) return 0.001;
            return std::numeric_limits<double>::infinity();
        }
    };

    class LateProbeTop : public cadmium::Coupled {
      public:
        std::shared_ptr<LateProbeDriver> drv;
        std::shared_ptr<SafetySupervisorDevs> sup;
        std::shared_ptr<LoggerDevs> log;
        explicit LateProbeTop(const std::string& component_id) : cadmium::Coupled(component_id) {
            SafetyConfig sc;
            sc.deadline_limit_s = 0.010;
            sc.watchdog_enabled = false;
            drv = addComponent<LateProbeDriver>("drv");
            sup = addComponent<SafetySupervisorDevs>("sup", sc);
            log = addComponent<LoggerDevs>("log");
            addCoupling(drv->out_hb, sup->in_heartbeat);
            addCoupling(drv->out_ctrl, sup->in_ctrl);
            addCoupling(sup->out_telemetry, log->in_telemetry);
        }
    };

    auto top = std::make_shared<LateProbeTop>("late_probe_top");
    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(0.020);
    root.stop();

    const auto& recs = top->log->current_state().telemetry_records;
    bool saw_a_expire = false;
    bool saw_clear_normal = false;
    bool saw_b_expire = false;
    for (const auto& r : recs) {
        if (r.time_ns >= ms_to_ns(11) && r.time_ns < ms_to_ns(13) &&
            r.safety_state == SafetyState::FailSafe &&
            (r.fault_flags & FaultFlagBit::kDeadlineMiss) != 0U) {
            saw_a_expire = true;
        }
        if (saw_a_expire && r.time_ns >= ms_to_ns(13) && r.time_ns < ms_to_ns(15) &&
            r.safety_state == SafetyState::Normal) {
            saw_clear_normal = true;
        }
        if (saw_clear_normal && r.time_ns >= ms_to_ns(16) &&
            r.safety_state == SafetyState::FailSafe &&
            (r.fault_flags & FaultFlagBit::kDeadlineMiss) != 0U) {
            saw_b_expire = true;
        }
    }
    REQUIRE(saw_a_expire);
    REQUIRE(saw_clear_normal);
    REQUIRE(saw_b_expire);
}

TEST_CASE("VirtualSchedulerDevs guarantees unique outstanding 8-bit hw job IDs while an expired job remains uncompleted",
          "[devs][scheduler][job_id_uniqueness]") {
    VirtualSchedulerDevsConfig scfg;
    scfg.control_task_id = 4U;
    scfg.trigger_control_on_sensor = true;
    auto sched = std::make_shared<VirtualSchedulerDevs>("sched_id_check", scfg);

    // 1. Direct allocator collision avoidance: stalled uncompleted job_seq=1 holds ID 1 across >300 cycles
    {
        VirtualSchedulerDevsState st = sched->current_state();
        const auto [id1, ok1] = VirtualSchedulerDevs::allocate_hw_job_id(st, 1U);
        REQUIRE(ok1);
        for (std::uint64_t seq = 2U; seq <= 320U; ++seq) {
            const auto [id_seq, ok_seq] = VirtualSchedulerDevs::allocate_hw_job_id(st, seq);
            REQUIRE(ok_seq);
            REQUIRE(id_seq != id1); // Must skip ID held by stalled job 1!
            const auto [rel_id, found] = VirtualSchedulerDevs::release_hw_job_id(st, seq);
            REQUIRE(found);
            REQUIRE(rel_id == id_seq);
        }
        const auto [rel1, found1] = VirtualSchedulerDevs::release_hw_job_id(st, 1U);
        REQUIRE(found1);
        REQUIRE(rel1 == id1);
    }

    // 2. End-to-end Cadmium execution across 270 periodic sensor arrivals (14s @ 50ms)
    class SensorBurstDriver : public cadmium::Atomic<std::size_t> {
      public:
        cadmium::Port<SensorSampleMsg> out_s;
        explicit SensorBurstDriver(const std::string& cid) : cadmium::Atomic<std::size_t>(cid, 0U) {
            out_s = addOutPort<SensorSampleMsg>("out_s");
        }
        void internalTransition(std::size_t& s) const override { ++s; }
        void externalTransition(std::size_t&, double) const override {}
        void output(const std::size_t& s) const override {
            out_s->addMessage(SensorSampleMsg{
                ms_to_ns(50) * static_cast<SimTimeNs>(s), 30.0, 0x1E00, true, s});
        }
        [[nodiscard]] double timeAdvance(const std::size_t& s) const override {
            return (s < 270U) ? 0.05 : std::numeric_limits<double>::infinity();
        }
    };

    class HbCapture : public cadmium::Atomic<std::size_t> {
      public:
        cadmium::Port<HeartbeatMsg> in_hb;
        std::shared_ptr<std::vector<HeartbeatMsg>> hbs;
        explicit HbCapture(const std::string& cid)
            : cadmium::Atomic<std::size_t>(cid, 0U),
              hbs(std::make_shared<std::vector<HeartbeatMsg>>()) {
            in_hb = addInPort<HeartbeatMsg>("in_hb");
        }
        void internalTransition(std::size_t&) const override {}
        void externalTransition(std::size_t& s, double) const override {
            for (const auto& m : in_hb->getBag()) {
                hbs->push_back(m);
                ++s;
            }
        }
        void output(const std::size_t&) const override {}
        [[nodiscard]] double timeAdvance(const std::size_t&) const override {
            return std::numeric_limits<double>::infinity();
        }
    };

    class UniqTop : public cadmium::Coupled {
      public:
        std::shared_ptr<SensorBurstDriver> drv;
        std::shared_ptr<VirtualSchedulerDevs> sch;
        std::shared_ptr<HbCapture> cap;
        explicit UniqTop(const std::string& cid, const VirtualSchedulerDevsConfig& c)
            : cadmium::Coupled(cid) {
            drv = addComponent<SensorBurstDriver>("drv");
            sch = addComponent<VirtualSchedulerDevs>("sch", c);
            cap = addComponent<HbCapture>("cap");
            addCoupling(drv->out_s, sch->in_sensor);
            addCoupling(sch->out_heartbeat, cap->in_hb);
        }
    };

    auto top = std::make_shared<UniqTop>("uniq_sched_top", scfg);
    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(14.0);
    root.stop();

    REQUIRE(top->sch->current_state().hw_id_exhausted_count == 0U);
    std::array<bool, 256> active_check{};
    std::size_t start_count = 0U;
    std::size_t done_count = 0U;
    for (const auto& hb : *(top->cap->hbs)) {
        const auto id = static_cast<std::uint8_t>(hb.sequence & 0xFFU);
        if (hb.task_start) {
            REQUIRE_FALSE(active_check[id]);
            active_check[id] = true;
            ++start_count;
        }
        if (hb.task_done) {
            REQUIRE(active_check[id]);
            active_check[id] = false;
            ++done_count;
        }
    }
    REQUIRE(start_count >= 260U);
    REQUIRE(done_count == start_count);
}
