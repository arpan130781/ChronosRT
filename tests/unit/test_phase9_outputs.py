"""Verification checks for integrated experiments (E26-E34), provenance preservation, and plots."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / "results" / "raw"
PROC = ROOT / "results" / "processed"
PLOTS = ROOT / "results" / "plots"


def test_e26_e34_integrated_experiments_outputs() -> None:
    doc = json.loads((RAW / "e26_e33_integrated_summary.json").read_text(encoding="utf-8"))
    by_id = {e["experiment_id"]: e for e in doc["experiments"]}

    # E26: Multi-taskset RMS vs EDF comparison + physical convective fan note
    e26_b = {r["policy"]: r for r in by_id["E26"]["results"]}
    assert e26_b["RMS"]["control_deadline_misses"] > 0
    assert e26_b["EDF"]["control_deadline_misses"] == 0
    assert by_id["E26"]["physical_convective_fan_steady_temp_c"] >= 25.0
    ts = by_id["E26"]["tasksets"]
    a_rows = [r for r in ts if r["taskset"] == "A_feasible_low_util"]
    c_rows = {r["policy"]: r for r in ts if r["taskset"] == "C_overload_domino"}
    assert all(r["control_deadline_misses"] == 0 for r in a_rows)
    assert c_rows["RMS"]["safety_mon_deadline_misses"] == 0
    assert c_rows["EDF"]["safety_mon_deadline_misses"] > 0

    # E27: Control 0x120 traffic separated cleanly from background traffic + survivor bias at saturation
    e27 = by_id["E27"]["cases"]
    heavy = next(c for c in e27 if c["scenario"] == "heavy_sub_sat")
    assert heavy["ctrl_p95_can_latency_ms"] > e27[0]["ctrl_p95_can_latency_ms"]
    assert e27[-1]["ctrl_delivered_frames"] == 0
    assert e27[-1]["ctrl_loss_ratio"] > 0.7
    assert e27[-1]["survivor_bias_present"] is True
    assert e27[-1]["dropped_frames"] > e27[-2]["dropped_frames"]
    assert e27[-1]["mean_can_latency_ms"] < e27[-2]["mean_can_latency_ms"]

    # E28: CPU overload triggers genuine Verilator RTL deadline latch & FailSafe
    e28 = by_id["E28"]["points"]
    assert e28[0]["rtl_deadline_latched"] is False
    assert e28[-1]["rtl_deadline_latched"] is True
    assert e28[-1]["rtl_final_state"] == "FAIL_SAFE"

    # E29: Combined CAN loss, CPU overload, and watchdog suppression + recovery
    assert by_id["E29"]["saw_deadline_miss"] is True
    assert by_id["E29"]["saw_watchdog_timeout"] is True
    assert by_id["E29"]["dropped_can_frames"] > 0
    assert by_id["E29"]["recovered_cleanly"] is True

    # E30: Out-of-order, duplicate, stale, wraparound, and reset packet handling
    assert by_id["E30"]["rejected_duplicates"] >= 1
    assert by_id["E30"]["rejected_out_of_order"] >= 2
    assert by_id["E30"]["rejected_stale"] >= 1
    assert by_id["E30"]["sequence_resets"] >= 1

    # E31: Fault-ID isolation + concurrent overload tracking
    assert by_id["E31"]["sensor_11_isolated_until_3s"] is True
    assert by_id["E31"]["recovered_after_all_cleared"] is True
    assert by_id["E31"]["remaining_controller_overload_ms"] == 15.0

    # E32: Dense 500ns burst + fractional clock SPI co-sim causality
    assert by_id["E32"]["strictly_causal"] is True
    assert by_id["E32"]["max_completion_latency_ns"] > 0

    # E33: Event-level closed-loop temporal & register equivalence (Abstract vs RTL)
    e33 = by_id["E33"]
    assert e33["total_buckets"] >= 180
    assert e33["matched_buckets"] == e33["total_buckets"]
    assert e33["max_temp_diff_c"] < 1e-3
    assert e33["bounded_temporal_equivalent"] is True
    assert e33["abs_transition_count"] >= 4
    assert e33["missing_transitions"] == 0
    assert e33["unexpected_or_duplicate_transitions"] == 0
    assert e33["reordered_or_mismatched_transitions"] == 0
    assert e33["register_or_counter_mismatches"] == 0

    # E34: Closed-loop FrozenSensorMonitorDevs across healthy/frozen/bias/disturbance/redundant scenarios
    e34_sc = {s["scenario"]: s for s in by_id["E34"]["scenarios"]}
    assert e34_sc["constant_healthy_steady"]["detection_count"] == 0
    assert e34_sc["frozen_during_ramp_and_recovery"]["detection_count"] >= 1
    assert e34_sc["frozen_during_ramp_and_recovery"]["entered_failsafe"] is True
    assert e34_sc["frozen_during_ramp_and_recovery"]["recovered_to_normal"] is True
    assert e34_sc["sensor_bias_residual_distinction"]["detection_count"] == 0
    assert e34_sc["unmodeled_heat_disturbance_dual_immune"]["detection_count"] == 0
    assert e34_sc["redundant_disagreement_failsafe"]["detection_count"] >= 1
    assert e34_sc["redundant_disagreement_failsafe"]["entered_failsafe"] is True


def test_provenance_registry_preserves_manifests_and_plots() -> None:
    manifest_dir = RAW / "execution_manifests"
    assert manifest_dir.exists()
    for eid in ("E26", "E27", "E28", "E29", "E30", "E31", "E32", "E33", "E34"):
        mf = json.loads((manifest_dir / f"{eid}_manifest.json").read_text(encoding="utf-8"))
        assert mf["config_hash"] != mf["result_hash"]
        assert mf["status"] == "passed"
        assert mf["execution_start_utc"]
        assert mf["summary_hash"]
        assert len(mf["source_revision"]) >= 7

    reg_before = json.loads((PROC / "experiment_master_registry.json").read_text(encoding="utf-8"))
    subprocess.check_call(
        [sys.executable, str(ROOT / "analysis" / "python" / "generate_experiment_tables.py")],
        cwd=ROOT,
    )
    reg_after = json.loads((PROC / "experiment_master_registry.json").read_text(encoding="utf-8"))
    by_before = {e["experiment_id"]: e for e in reg_before["entries"]}
    by_after = {e["experiment_id"]: e for e in reg_after["entries"]}
    for eid in ("E26", "E27", "E28", "E29", "E30", "E31", "E32", "E33", "E34"):
        mf = json.loads((RAW / "execution_manifests" / f"{eid}_manifest.json").read_text(encoding="utf-8"))
        assert mf["config_completeness"] == "full_resolved"
        assert mf["config_summary_scope"] == "partial_human_summary"
        res_path = RAW / mf["resolved_config_file"]
        assert res_path.exists()
        resolved_cfg = json.loads(res_path.read_text(encoding="utf-8"))
        assert resolved_cfg["config_completeness"] == "full_resolved"
        assert resolved_cfg == mf["canonical_config"]
        assert by_after[eid]["run_id"] == by_before[eid]["run_id"]
        assert by_after[eid]["config_hash"] == by_before[eid]["config_hash"]
        assert by_after[eid]["raw_files_verified"] is True

    # Legacy E07-E24 bundles are explicitly distinguished as pre-manifest legacy artifacts.
    for leg_id in ("E07-E25", "E20-E21", "E22", "E23-E24"):
        assert by_after[leg_id]["status"] == "legacy_unverified_provenance"
        assert by_after[leg_id]["raw_files_verified"] is False

    assert (PROC / "generated_tables.md").exists()
    for name in (
        "fig26_rms_vs_edf_thermal.png",
        "fig27_can_contention_thermal.png",
        "fig28_cpu_overload_rtl_deadline.png",
        "fig29_dense_burst_cosim.png",
        "fig30_e2e_temporal_equivalence.png",
        "fig31_frozen_sensor_monitor.png",
    ):
        assert (PLOTS / name).exists(), f"Missing plot: {name}"


def test_provenance_tamper_detection(tmp_path: Path) -> None:
    """Intentionally tamper with raw CSV, summary metric, config param, manifest hash, filename, and status."""
    script = ROOT / "analysis" / "python" / "generate_experiment_tables.py"

    def run_tamper(mutator) -> dict:
        raw_cp = tmp_path / "raw"
        out_cp = tmp_path / "processed"
        if raw_cp.exists():
            shutil.rmtree(raw_cp)
        if out_cp.exists():
            shutil.rmtree(out_cp)
        shutil.copytree(RAW, raw_cp)
        mutator(raw_cp)
        proc = subprocess.run(
            [sys.executable, str(script), "--raw-dir", str(raw_cp), "--out-dir", str(out_cp)],
            cwd=ROOT,
            capture_output=True,
            text=True,
        )
        assert proc.returncode != 0, "Tampered artifact must cause nonzero provenance exit!"
        reg = json.loads((out_cp / "experiment_master_registry.json").read_text(encoding="utf-8"))
        return {e["experiment_id"]: e for e in reg["entries"]}

    # 1. Modify raw CSV file
    def mut_csv(r: Path) -> None:
        p = r / "e26_rms_vs_edf_thermal.csv"
        p.write_text(p.read_text(encoding="utf-8") + "#tamper\n", encoding="utf-8")

    assert run_tamper(mut_csv)["E26"]["raw_files_verified"] is False

    # 2. Modify summary metric in master JSON
    def mut_summary(r: Path) -> None:
        p = r / "e26_e33_integrated_summary.json"
        doc = json.loads(p.read_text(encoding="utf-8"))
        doc["experiments"][0]["physical_convective_fan_steady_temp_c"] = 99.9
        p.write_text(json.dumps(doc, indent=2), encoding="utf-8")

    assert run_tamper(mut_summary)["E26"]["raw_files_verified"] is False

    # 3. Modify configuration parameter inside manifest
    def mut_cfg(r: Path) -> None:
        p = r / "execution_manifests" / "E27_manifest.json"
        mf = json.loads(p.read_text(encoding="utf-8"))
        mf["canonical_config"]["seed"] = 999999
        p.write_text(json.dumps(mf, indent=2), encoding="utf-8")

    assert run_tamper(mut_cfg)["E27"]["raw_files_verified"] is False

    # 4. Modify manifest result_hash directly
    def mut_hash(r: Path) -> None:
        p = r / "execution_manifests" / "E28_manifest.json"
        mf = json.loads(p.read_text(encoding="utf-8"))
        mf["result_hash"] = "0000000000000000"
        p.write_text(json.dumps(mf, indent=2), encoding="utf-8")

    assert run_tamper(mut_hash)["E28"]["raw_files_verified"] is False

    # 5. Remove required filename from raw_result_files
    def mut_req_file(r: Path) -> None:
        p = r / "execution_manifests" / "E33_manifest.json"
        mf = json.loads(p.read_text(encoding="utf-8"))
        mf["raw_result_files"].pop("e33_e2e_event_transitions.csv", None)
        p.write_text(json.dumps(mf, indent=2), encoding="utf-8")

    assert run_tamper(mut_req_file)["E33"]["raw_files_verified"] is False

    # 6. Mark manifest incomplete ('running')
    def mut_incomplete(r: Path) -> None:
        p = r / "execution_manifests" / "E34_manifest.json"
        mf = json.loads(p.read_text(encoding="utf-8"))
        mf["status"] = "running"
        mf["execution_timestamp_utc"] = ""
        p.write_text(json.dumps(mf, indent=2), encoding="utf-8")

    assert run_tamper(mut_incomplete)["E34"]["raw_files_verified"] is False

    # 7. Mutate exported full resolved config file directly
    def mut_resolved_cfg(r: Path) -> None:
        p = r / "resolved_configs" / "E29_resolved_config.json"
        rc = json.loads(p.read_text(encoding="utf-8"))
        rc["devs_config"]["plant_params"]["ambient_temp_c"] = 99.0
        p.write_text(json.dumps(rc, indent=2), encoding="utf-8")

    assert run_tamper(mut_resolved_cfg)["E29"]["raw_files_verified"] is False
