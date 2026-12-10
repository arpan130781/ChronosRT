#include "chronos/models/controllers.hpp"
#include "chronos/models/cooling_actuator.hpp"
#include "chronos/models/temperature_sensor.hpp"
#include "chronos/models/thermal_plant.hpp"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

using chronos::models::compute_control_metrics;
using chronos::models::ControlPerformanceMetrics;
using chronos::models::ControlTrajectorySample;
using chronos::models::CoolingActuator;
using chronos::models::HysteresisController;
using chronos::models::HysteresisParameters;
using chronos::models::IntegrationMethod;
using chronos::models::OpenLoopController;
using chronos::models::PIController;
using chronos::models::PIParameters;
using chronos::models::SensorParameters;
using chronos::models::TemperatureReading;
using chronos::models::TemperatureSensor;
using chronos::models::ThermalInputs;
using chronos::models::ThermalParameters;
using chronos::models::ThermalPlant;

struct SimRow {
    double time_s = 0.0;
    double true_temp_c = 25.0;
    double measured_temp_c = 25.0;
    double filtered_temp_c = 25.0;
    double setpoint_c = 35.0;
    double duty = 0.0;
    double heat_w = 60.0;
    double ambient_c = 25.0;
};

struct ScenarioRun {
    std::vector<SimRow> rows;
    ControlPerformanceMetrics metrics;
    std::size_t switches = 0U;
};

template <typename ControllerT>
ScenarioRun simulate_loop(ThermalParameters plant_params,
                          SensorParameters sensor_params,
                          ControllerT& controller,
                          double duration_s,
                          double dt_s,
                          const std::function<double(double)>& setpoint_fn,
                          const std::function<double(double)>& heat_fn,
                          const std::function<double(double)>& ambient_fn,
                          std::size_t log_stride = 1U) {
    ThermalPlant plant(plant_params);
    TemperatureSensor sensor(sensor_params);
    CoolingActuator actuator;

    const auto total_steps = static_cast<std::size_t>(std::llround(duration_s / dt_s));
    ScenarioRun out;
    std::vector<ControlTrajectorySample> metric_samples;
    metric_samples.reserve(total_steps + 1U);

    double prev_duty = -1.0;
    for (std::size_t k = 0; k <= total_steps; ++k) {
        const double t = static_cast<double>(k) * dt_s;
        const double sp = setpoint_fn(t);
        const double q_heat = heat_fn(t);
        const double t_amb = ambient_fn(t);
        if constexpr (!std::is_same_v<ControllerT, OpenLoopController>) {
            controller.set_setpoint_c(sp);
        }

        const auto reading = sensor.sample(t, plant.state().temperature_c);
        const auto dec = controller.update(t, reading);
        const double step_dt = (k < total_steps) ? dt_s : 0.0;
        const auto act = actuator.apply(dec.duty_command, false, step_dt);

        if (prev_duty >= 0.0 && std::abs(act.effective_duty - prev_duty) > 0.25) {
            ++out.switches;
        }
        prev_duty = act.effective_duty;

        metric_samples.push_back(
            ControlTrajectorySample{t, plant.state().temperature_c, sp, act.effective_duty});
        if (k % log_stride == 0U || k == total_steps) {
            out.rows.push_back(SimRow{t,
                                      plant.state().temperature_c,
                                      reading.temperature_c,
                                      dec.filtered_temp_c,
                                      sp,
                                      act.effective_duty,
                                      q_heat,
                                      t_amb});
        }
        if (k < total_steps) {
            plant.step(dt_s,
                       ThermalInputs{t_amb, q_heat, act.effective_duty},
                       IntegrationMethod::ExactAnalytical);
        }
    }
    out.metrics = compute_control_metrics(metric_samples, 0.5, 60.0);
    return out;
}

nlohmann::json metrics_to_json(const ControlPerformanceMetrics& m, std::size_t switches = 0U) {
    return nlohmann::json{
        {"max_temp_c", m.max_temp_c},
        {"min_temp_c", m.min_temp_c},
        {"final_temp_c", m.final_temp_c},
        {"steady_state_error_c", m.steady_state_error_c},
        {"overshoot_c", m.overshoot_c},
        {"settling_time_s", m.settling_time_s},
        {"iae_c_s", m.iae_c_s},
        {"mean_duty", m.mean_duty},
        {"control_effort_s", m.control_effort_s},
        {"total_variation_u", m.total_variation_u},
        {"saturation_fraction", m.saturation_fraction},
        {"major_switches", switches},
    };
}

void run_e03_hysteresis(const fs::path& out_dir) {
    constexpr double kDurationS = 500.0;
    constexpr double kDtS = 0.05;
    constexpr std::size_t kStride = 4U; // log at 0.2 s

    ThermalParameters tp;
    SensorParameters sp;
    sp.sampling_period_s = kDtS;
    sp.noise_stddev_c = 0.0;
    sp.quantization_step_c = 0.0;

    auto const_sp = [](double) { return 35.0; };
    auto const_heat = [](double) { return 60.0; };
    auto const_amb = [](double) { return 25.0; };

    HysteresisController h05(HysteresisParameters{35.0, 0.5, 0.0, 1.0, 1.0, 1.0});
    HysteresisController h10(HysteresisParameters{35.0, 1.0, 0.0, 1.0, 1.0, 1.0});
    HysteresisController h20(HysteresisParameters{35.0, 2.0, 0.0, 1.0, 1.0, 1.0});

    const auto r05 = simulate_loop(tp, sp, h05, kDurationS, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto r10 = simulate_loop(tp, sp, h10, kDurationS, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto r20 = simulate_loop(tp, sp, h20, kDurationS, kDtS, const_sp, const_heat, const_amb, kStride);

    std::ofstream csv(out_dir / "e03_hysteresis.csv");
    csv << std::setprecision(10);
    csv << "time_s,temp_band_05_c,duty_band_05,temp_band_10_c,duty_band_10,temp_band_20_c,duty_band_20\n";
    for (std::size_t i = 0; i < r10.rows.size(); ++i) {
        csv << r10.rows[i].time_s << ',' << r05.rows[i].true_temp_c << ',' << r05.rows[i].duty << ','
            << r10.rows[i].true_temp_c << ',' << r10.rows[i].duty << ',' << r20.rows[i].true_temp_c
            << ',' << r20.rows[i].duty << '\n';
    }

    nlohmann::json sum = {
        {"experiment_id", "E03"},
        {"title", "Hysteresis On/Off Control Baseline"},
        {"provenance", "Simulated result"},
        {"band_05_c", metrics_to_json(r05.metrics, r05.switches)},
        {"band_10_c", metrics_to_json(r10.metrics, r10.switches)},
        {"band_20_c", metrics_to_json(r20.metrics, r20.switches)},
    };
    std::ofstream jf(out_dir / "e03_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e04_pi_and_tracking(const fs::path& out_dir) {
    constexpr double kDtS = 0.05;
    constexpr std::size_t kStride = 4U;

    ThermalParameters tp;
    SensorParameters sp;
    sp.sampling_period_s = kDtS;
    sp.noise_stddev_c = 0.0;
    sp.quantization_step_c = 0.0;

    auto const_sp = [](double) { return 35.0; };
    auto const_heat = [](double) { return 60.0; };
    auto const_amb = [](double) { return 25.0; };

    const auto [kp_cons, ki_cons] = PIController::tune_pole_placement(100.0, 50.0, 1.0, 0.04);
    const auto [kp_nom, ki_nom] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    const auto [kp_fast, ki_fast] = PIController::tune_pole_placement(100.0, 50.0, 0.65, 0.15);

    PIController pi_cons(PIParameters{35.0, kp_cons, ki_cons, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    PIController pi_nom(PIParameters{35.0, kp_nom, ki_nom, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    PIController pi_fast(PIParameters{35.0, kp_fast, ki_fast, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    HysteresisController hyst(HysteresisParameters{35.0, 1.0, 0.0, 1.0, 1.0, 1.0});
    OpenLoopController ol_04(0.40);

    constexpr double kDurTuning = 400.0;
    const auto rc = simulate_loop(tp, sp, pi_cons, kDurTuning, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto rn = simulate_loop(tp, sp, pi_nom, kDurTuning, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto rf = simulate_loop(tp, sp, pi_fast, kDurTuning, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto rh = simulate_loop(tp, sp, hyst, kDurTuning, kDtS, const_sp, const_heat, const_amb, kStride);
    const auto ro = simulate_loop(tp, sp, ol_04, kDurTuning, kDtS, const_sp, const_heat, const_amb, kStride);

    std::ofstream csv_tune(out_dir / "e04_pi_tuning.csv");
    csv_tune << std::setprecision(10);
    csv_tune << "time_s,temp_pi_cons_c,duty_pi_cons,temp_pi_nom_c,duty_pi_nom,"
                "temp_pi_fast_c,duty_pi_fast,temp_hyst_c,duty_hyst,temp_ol04_c,duty_ol04\n";
    for (std::size_t i = 0; i < rn.rows.size(); ++i) {
        csv_tune << rn.rows[i].time_s << ',' << rc.rows[i].true_temp_c << ',' << rc.rows[i].duty << ','
                 << rn.rows[i].true_temp_c << ',' << rn.rows[i].duty << ',' << rf.rows[i].true_temp_c
                 << ',' << rf.rows[i].duty << ',' << rh.rows[i].true_temp_c << ',' << rh.rows[i].duty
                 << ',' << ro.rows[i].true_temp_c << ',' << ro.rows[i].duty << '\n';
    }

    // Anti-windup comparison under faster integral gain + temporary overload heat pulse
    auto aw_heat = [](double t) { return (t >= 150.0 && t <= 200.0) ? 140.0 : 60.0; };
    PIController pi_aw_on(PIParameters{35.0, kp_nom, 0.025, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    PIController pi_aw_off(PIParameters{35.0, kp_nom, 0.025, kDtS, 0.0, 1.0, false, 1.0, 1.0, 1.0});
    const auto raw_on = simulate_loop(tp, sp, pi_aw_on, 450.0, kDtS, const_sp, aw_heat, const_amb, kStride);
    const auto raw_off = simulate_loop(tp, sp, pi_aw_off, 450.0, kDtS, const_sp, aw_heat, const_amb, kStride);

    std::ofstream csv_aw(out_dir / "e04_antiwindup.csv");
    csv_aw << std::setprecision(10);
    csv_aw << "time_s,temp_aw_on_c,duty_aw_on,temp_aw_off_c,duty_aw_off,heat_w\n";
    for (std::size_t i = 0; i < raw_on.rows.size(); ++i) {
        csv_aw << raw_on.rows[i].time_s << ',' << raw_on.rows[i].true_temp_c << ','
               << raw_on.rows[i].duty << ',' << raw_off.rows[i].true_temp_c << ','
               << raw_off.rows[i].duty << ',' << raw_on.rows[i].heat_w << '\n';
    }

    // Setpoint tracking: 35 C -> 40 C (@200s) -> 30 C (@400s)
    auto step_sp = [](double t) {
        if (t < 200.0) {
            return 35.0;
        }
        if (t < 400.0) {
            return 40.0;
        }
        return 30.0;
    };
    pi_nom.reset();
    hyst.reset();
    const auto trk_pi = simulate_loop(tp, sp, pi_nom, 600.0, kDtS, step_sp, const_heat, const_amb, kStride);
    const auto trk_hy = simulate_loop(tp, sp, hyst, 600.0, kDtS, step_sp, const_heat, const_amb, kStride);

    std::ofstream csv_trk(out_dir / "e04_setpoint_tracking.csv");
    csv_trk << std::setprecision(10);
    csv_trk << "time_s,setpoint_c,temp_pi_c,duty_pi,temp_hyst_c,duty_hyst\n";
    for (std::size_t i = 0; i < trk_pi.rows.size(); ++i) {
        csv_trk << trk_pi.rows[i].time_s << ',' << trk_pi.rows[i].setpoint_c << ','
                << trk_pi.rows[i].true_temp_c << ',' << trk_pi.rows[i].duty << ','
                << trk_hy.rows[i].true_temp_c << ',' << trk_hy.rows[i].duty << '\n';
    }

    nlohmann::json sum = {
        {"experiment_id", "E04"},
        {"title", "PI Tuning, Anti-Windup, and Setpoint Tracking"},
        {"provenance", "Simulated result"},
        {"gains", {
            {"conservative", {{"kp", kp_cons}, {"ki", ki_cons}}},
            {"nominal", {{"kp", kp_nom}, {"ki", ki_nom}}},
            {"aggressive", {{"kp", kp_fast}, {"ki", ki_fast}}}
        }},
        {"pi_conservative", metrics_to_json(rc.metrics)},
        {"pi_nominal", metrics_to_json(rn.metrics)},
        {"pi_aggressive", metrics_to_json(rf.metrics)},
        {"hysteresis_1c", metrics_to_json(rh.metrics, rh.switches)},
        {"open_loop_04", metrics_to_json(ro.metrics)},
        {"anti_windup_on", metrics_to_json(raw_on.metrics)},
        {"anti_windup_off", metrics_to_json(raw_off.metrics)},
        {"setpoint_tracking_pi", metrics_to_json(trk_pi.metrics)},
        {"setpoint_tracking_hyst", metrics_to_json(trk_hy.metrics, trk_hy.switches)},
    };
    std::ofstream jf(out_dir / "e04_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e05_disturbance_rejection(const fs::path& out_dir) {
    constexpr double kDurationS = 600.0;
    constexpr double kDtS = 0.05;
    constexpr std::size_t kStride = 4U;

    ThermalParameters tp;
    SensorParameters sp;
    sp.sampling_period_s = kDtS;
    sp.noise_stddev_c = 0.0;
    sp.quantization_step_c = 0.0;

    auto const_sp = [](double) { return 35.0; };
    auto dist_heat = [](double t) {
        if (t >= 450.0 && t < 500.0) {
            return 130.0; // Temporary saturation overload
        }
        if (t >= 180.0) {
            return 90.0; // Step heat increase
        }
        return 60.0;
    };
    auto dist_amb = [](double t) { return (t >= 320.0) ? 32.0 : 25.0; };

    const auto [kp_nom, ki_nom] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    const auto [kp_fast, ki_fast] = PIController::tune_pole_placement(100.0, 50.0, 0.65, 0.15);

    PIController pi_nom(PIParameters{35.0, kp_nom, ki_nom, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    PIController pi_fast(PIParameters{35.0, kp_fast, ki_fast, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
    HysteresisController hyst(HysteresisParameters{35.0, 1.0, 0.0, 1.0, 1.0, 1.0});

    const auto rn = simulate_loop(tp, sp, pi_nom, kDurationS, kDtS, const_sp, dist_heat, dist_amb, kStride);
    const auto rf = simulate_loop(tp, sp, pi_fast, kDurationS, kDtS, const_sp, dist_heat, dist_amb, kStride);
    const auto rh = simulate_loop(tp, sp, hyst, kDurationS, kDtS, const_sp, dist_heat, dist_amb, kStride);

    std::ofstream csv(out_dir / "e05_disturbance.csv");
    csv << std::setprecision(10);
    csv << "time_s,heat_w,ambient_c,temp_pi_nom_c,duty_pi_nom,temp_pi_fast_c,duty_pi_fast,temp_hyst_c,duty_hyst\n";
    for (std::size_t i = 0; i < rn.rows.size(); ++i) {
        csv << rn.rows[i].time_s << ',' << rn.rows[i].heat_w << ',' << rn.rows[i].ambient_c << ','
            << rn.rows[i].true_temp_c << ',' << rn.rows[i].duty << ',' << rf.rows[i].true_temp_c
            << ',' << rf.rows[i].duty << ',' << rh.rows[i].true_temp_c << ',' << rh.rows[i].duty
            << '\n';
    }

    nlohmann::json sum = {
        {"experiment_id", "E05"},
        {"title", "Thermal Disturbance Rejection"},
        {"provenance", "Simulated result"},
        {"pi_nominal", metrics_to_json(rn.metrics)},
        {"pi_aggressive", metrics_to_json(rf.metrics)},
        {"hysteresis_1c", metrics_to_json(rh.metrics, rh.switches)},
    };
    std::ofstream jf(out_dir / "e05_summary.json");
    jf << std::setw(2) << sum << '\n';
}

void run_e06_noise_sensitivity(const fs::path& out_dir) {
    constexpr double kDurationS = 300.0;
    constexpr double kDtS = 0.02; // 20 ms temperature sampling task period
    constexpr std::size_t kStride = 5U; // 0.1 s logging

    ThermalParameters tp;
    const auto [kp_nom, ki_nom] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    auto const_sp = [](double) { return 35.0; };
    auto const_heat = [](double) { return 60.0; };
    auto const_amb = [](double) { return 25.0; };

    const std::vector<double> sigmas{0.0, 0.05, 0.15, 0.35, 0.70};

    std::ofstream sweep_csv(out_dir / "e06_noise_sweep.csv");
    sweep_csv << std::setprecision(10);
    sweep_csv << "sigma_c,ema_alpha,iae_c_s,total_variation_u,steady_state_error_c,max_temp_c\n";

    ScenarioRun trace_unfiltered;
    ScenarioRun trace_filtered;

    for (const double sigma : sigmas) {
        SensorParameters sp;
        sp.sampling_period_s = kDtS;
        sp.noise_stddev_c = sigma;
        sp.quantization_step_c = 1.0 / 256.0;
        sp.seed = 4242ULL;

        PIController pi_raw(PIParameters{35.0, kp_nom, ki_nom, kDtS, 0.0, 1.0, true, 1.0, 1.0, 1.0});
        PIController pi_ema(PIParameters{35.0, kp_nom, ki_nom, kDtS, 0.0, 1.0, true, 0.12, 1.0, 1.0});

        const auto run_raw = simulate_loop(tp, sp, pi_raw, kDurationS, kDtS, const_sp, const_heat, const_amb, kStride);
        const auto run_ema = simulate_loop(tp, sp, pi_ema, kDurationS, kDtS, const_sp, const_heat, const_amb, kStride);

        sweep_csv << sigma << ",1.0," << run_raw.metrics.iae_c_s << ','
                  << run_raw.metrics.total_variation_u << ','
                  << run_raw.metrics.steady_state_error_c << ',' << run_raw.metrics.max_temp_c
                  << '\n';
        sweep_csv << sigma << ",0.12," << run_ema.metrics.iae_c_s << ','
                  << run_ema.metrics.total_variation_u << ','
                  << run_ema.metrics.steady_state_error_c << ',' << run_ema.metrics.max_temp_c
                  << '\n';

        if (std::abs(sigma - 0.35) < 1e-9) {
            trace_unfiltered = run_raw;
            trace_filtered = run_ema;
        }
    }

    std::ofstream trace_csv(out_dir / "e06_noise_traces.csv");
    trace_csv << std::setprecision(10);
    trace_csv << "time_s,true_temp_raw_c,measured_temp_c,duty_unfiltered,"
                 "true_temp_filt_c,filtered_temp_c,duty_filtered\n";
    for (std::size_t i = 0; i < trace_unfiltered.rows.size(); ++i) {
        const auto& ru = trace_unfiltered.rows[i];
        const auto& rf = trace_filtered.rows[i];
        trace_csv << ru.time_s << ',' << ru.true_temp_c << ',' << ru.measured_temp_c << ','
                  << ru.duty << ',' << rf.true_temp_c << ',' << rf.filtered_temp_c << ','
                  << rf.duty << '\n';
    }

    nlohmann::json sum = {
        {"experiment_id", "E06"},
        {"title", "Sensor Noise Sensitivity and EMA Filtering"},
        {"provenance", "Simulated result"},
        {"seed", 4242ULL},
        {"sample_time_s", kDtS},
        {"sigma_035_unfiltered", metrics_to_json(trace_unfiltered.metrics)},
        {"sigma_035_filtered", metrics_to_json(trace_filtered.metrics)},
    };
    std::ofstream jf(out_dir / "e06_summary.json");
    jf << std::setw(2) << sum << '\n';
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        fs::path out_dir = "results/raw";
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--output-dir" && i + 1 < argc) {
                out_dir = argv[++i];
            }
        }
        fs::create_directories(out_dir);
        run_e03_hysteresis(out_dir);
        run_e04_pi_and_tracking(out_dir);
        run_e05_disturbance_rejection(out_dir);
        run_e06_noise_sensitivity(out_dir);
        std::cout << "[OK] Completed E03-E06 control experiments -> " << out_dir << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }
}
