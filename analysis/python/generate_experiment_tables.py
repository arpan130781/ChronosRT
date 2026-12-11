"""Generate provenance-preserving experiment registry and Markdown tables from execution manifests."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


def cmd_version(args: list[str]) -> str:
    try:
        out = subprocess.check_output(args, stderr=subprocess.STDOUT, text=True, timeout=5)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unavailable"


def sha256_file_full(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(8192):
            h.update(chunk)
    return h.hexdigest()


def sha256_file(path: Path) -> str:
    return sha256_file_full(path)[:16]


def sha256_str(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def sha256_json(obj: Any) -> str:
    payload = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()[:16]


def read_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def read_csv_rows(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


REQUIRED_RAW_FILES: dict[str, tuple[str, ...]] = {
    "E26": ("e26_rms_vs_edf_thermal.csv",),
    "E27": ("e27_can_contention_thermal.csv",),
    "E28": ("e28_cpu_overload_rtl_deadline.csv",),
    "E29": ("e29_combined_faults_timeline.csv",),
    "E30": ("e30_packet_ordering_log.csv",),
    "E31": ("e31_concurrent_fault_isolation.csv",),
    "E32": ("e32_dense_burst_cosim.csv",),
    "E33": ("e33_e2e_temporal_equivalence.csv", "e33_e2e_event_transitions.csv"),
    "E34": ("e34_frozen_sensor_monitor.csv",),
}


def verify_experiment_bundle(
    raw_dir: Path,
    eid: str,
    manifest: dict[str, Any],
    master_entry: dict[str, Any] | None,
) -> tuple[bool, list[str], dict[str, Any]]:
    """Verify two-stage manifest completeness, config_hash, raw CSVs, summary_hash, result_hash, and master match."""
    errors: list[str] = []
    if not manifest:
        return False, ["missing execution manifest"], {}

    required_keys = (
        "experiment_id",
        "run_id",
        "execution_start_utc",
        "execution_timestamp_utc",
        "actual_seed",
        "config_completeness",
        "resolved_config_file",
        "resolved_config_hash",
        "canonical_config",
        "config_hash",
        "summary_file",
        "summary_hash",
        "result_hash",
        "raw_result_files",
        "status",
    )
    for k in required_keys:
        if k not in manifest or manifest[k] in (None, ""):
            errors.append(f"incomplete manifest field: {k}")

    if manifest.get("status") != "passed":
        errors.append(f"manifest status={manifest.get('status')!r} != 'passed'")

    if manifest.get("config_completeness") != "full_resolved":
        errors.append(f"config_completeness={manifest.get('config_completeness')!r} != 'full_resolved'")

    res_rel = str(manifest.get("resolved_config_file", ""))
    res_path = raw_dir / res_rel if res_rel else raw_dir / "__missing_cfg__"
    if not res_rel or not res_path.exists():
        errors.append(f"missing full resolved config artifact: {res_rel}")
    else:
        actual_cfg_hash = sha256_file(res_path)
        if actual_cfg_hash != manifest.get("resolved_config_hash"):
            errors.append("resolved_config_hash mismatch against resolved config file")
        if actual_cfg_hash != manifest.get("config_hash"):
            errors.append("config_hash mismatch against resolved config file")
        resolved_obj = read_json(res_path)
        if resolved_obj != manifest.get("canonical_config"):
            errors.append("manifest canonical_config diverges from resolved_config_file")

    raw_map = manifest.get("raw_result_files") or {}
    if not isinstance(raw_map, dict) or not raw_map:
        errors.append("raw_result_files map empty")
    else:
        for req_name in REQUIRED_RAW_FILES.get(eid, ()):
            if req_name not in raw_map:
                errors.append(f"missing required raw filename: {req_name}")

        bundle_entries: list[str] = []
        for fname, expected_hash in raw_map.items():
            fpath = raw_dir / fname
            if not fpath.exists():
                errors.append(f"missing raw file on disk: {fname}")
                continue
            full_h = sha256_file_full(fpath)
            if full_h[:16] != expected_hash:
                errors.append(f"raw file hash mismatch: {fname}")
            bundle_entries.append(f"{fname}:{full_h}")

        bundle_entries.sort()
        bundle_hash = sha256_str("".join(f"{e}\n" for e in bundle_entries))
    if not raw_map or not isinstance(raw_map, dict):
        bundle_hash = ""

    sum_rel = str(manifest.get("summary_file", ""))
    sum_path = raw_dir / sum_rel if sum_rel else raw_dir / "__missing__"
    verified_summary: dict[str, Any] = {}
    if not sum_rel or not sum_path.exists():
        errors.append(f"missing summary artifact: {sum_rel}")
    else:
        actual_sum_hash = sha256_file(sum_path)
        if actual_sum_hash != manifest.get("summary_hash"):
            errors.append("summary file hash mismatch against manifest summary_hash")
        else:
            verified_summary = read_json(sum_path)

        expected_res_hash = sha256_str(f"{actual_sum_hash}|{bundle_hash}")
        if expected_res_hash != manifest.get("result_hash"):
            errors.append("result_hash mismatch across summary and raw file bundle")

    if verified_summary and master_entry is not None:
        for k, val in verified_summary.items():
            if k not in master_entry or master_entry[k] != val:
                errors.append(f"summary metric drift between verified {sum_rel} and master summary on key {k!r}")
    elif master_entry is None:
        errors.append("missing entry in e26_e33_integrated_summary.json")

    return len(errors) == 0, errors, verified_summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw-dir", type=Path, default=Path("results/raw"))
    parser.add_argument("--out-dir", type=Path, default=Path("results/processed"))
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[2]
    args.out_dir.mkdir(parents=True, exist_ok=True)
    report_ts = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    int_sum = read_json(args.raw_dir / "e26_e33_integrated_summary.json")
    master_by_id = {e.get("experiment_id", ""): e for e in int_sum.get("experiments", [])}
    manifest_dir = args.raw_dir / "execution_manifests"

    registry: list[dict[str, Any]] = []
    all_integrated_verified = True
    verification_failures: list[str] = []

    for eid in ("E26", "E27", "E28", "E29", "E30", "E31", "E32", "E33", "E34"):
        manifest_path = manifest_dir / f"{eid}_manifest.json"
        manifest = read_json(manifest_path)
        master_entry = master_by_id.get(eid)
        ok, errs, verified_summary = verify_experiment_bundle(args.raw_dir, eid, manifest, master_entry)
        if not ok:
            all_integrated_verified = False
            verification_failures.append(f"{eid}: {'; '.join(errs)}")

        entry = {
            "experiment_id": eid,
            "title": (verified_summary or (master_entry or {})).get("title", ""),
            "provenance_type": (verified_summary or (master_entry or {})).get("provenance_type", "Simulated result"),
            "provenance_policy": "two_stage_verified_manifest",
            "run_id": manifest.get("run_id", "missing_manifest"),
            "execution_start_utc": manifest.get("execution_start_utc", ""),
            "execution_timestamp_utc": manifest.get("execution_timestamp_utc", ""),
            "config_completeness": manifest.get("config_completeness", "missing"),
            "resolved_config_file": manifest.get("resolved_config_file", ""),
            "config_summary_scope": manifest.get("config_summary_scope", "unknown"),
            "config_summary": manifest.get("config_summary", {}),
            "config_hash": manifest.get("config_hash", "missing"),
            "summary_hash": manifest.get("summary_hash", "missing"),
            "result_hash": manifest.get("result_hash", "missing"),
            "actual_seed": manifest.get("actual_seed", 0),
            "source_revision": manifest.get("source_revision", "unknown"),
            "source_tree_hash": manifest.get("source_tree_hash", "unknown"),
            "compiler_version": manifest.get("compiler_version", "unknown"),
            "simulator_version": manifest.get("simulator_version", "unknown"),
            "raw_result_files": manifest.get("raw_result_files", {}),
            "raw_files_verified": ok,
            "verification_errors": errs,
            "status": manifest.get("status", "missing") if ok else "unverified_or_tampered",
            "summary": verified_summary if ok else {},
        }
        registry.append(entry)

    # Explicitly distinguish legacy pre-Phase-10 bundles whose full two-stage provenance was not captured.
    legacy_summaries = [
        ("E07-E25", "e07_e25_fault_summary.json", 2026),
        ("E20-E21", "e20_e21_cosim_summary.json", 2026),
        ("E22", "e22_wall_clock_summary.json", 2026),
        ("E23-E24", "e23_e24_scalability_summary.json", 2026),
    ]
    for eid, fname, seed in legacy_summaries:
        fpath = args.raw_dir / fname
        payload = read_json(fpath)
        if payload:
            cfg_meta = payload.get("canonical_config", {"summary_file": fname, "seed": seed})
            registry.append({
                "experiment_id": eid,
                "title": payload.get("title", eid),
                "provenance_type": payload.get("provenance", "Legacy artifact (no pre-run two-stage manifest)"),
                "provenance_policy": "legacy_pre_manifest_artifact",
                "run_id": payload.get("run_id", f"legacy-{eid.lower()}-{sha256_file(fpath)[:8]}"),
                "execution_timestamp_utc": payload.get("execution_timestamp_utc", "pre-manifest"),
                "config_hash": sha256_json(cfg_meta),
                "result_hash": sha256_file(fpath),
                "actual_seed": seed,
                "source_revision": cmd_version(["git", "-C", str(repo_root), "rev-parse", "--short=12", "HEAD"]),
                "source_tree_hash": "legacy_summary",
                "raw_files_verified": False,
                "status": "legacy_unverified_provenance",
                "summary": {"keys": list(payload.keys())},
            })

    reg_doc = {
        "report_rendered_at_utc": report_ts,
        "provenance": {
            "source_revision": cmd_version(["git", "-C", str(repo_root), "rev-parse", "--short=12", "HEAD"]),
            "report_generator": "analysis/python/generate_experiment_tables.py (preserves per-run manifests)",
        },
        "entries": registry,
    }
    (args.out_dir / "experiment_master_registry.json").write_text(
        json.dumps(reg_doc, indent=2) + "\n", encoding="utf-8"
    )

    md_lines = [
        "# Generated Experimental Tables (Phase 10 Provenance-Preserving Registry)",
        "",
        f"- **Report Rendered At**: `{report_ts}` (note: individual `Run ID` & `Executed UTC` come strictly from each experiment's execution manifest)",
        f"- **Repository Head Revision**: `{reg_doc['provenance']['source_revision']}`",
        "",
        "## 1. Integrated Experiments Registry (E26-E34)",
        "",
        "| ID | Run ID | Executed UTC | Seed | Full Config Hash (`resolved_configs/`) | Result Hash | Source Tree | Status | Key Outcome |",
        "|---|---|---|---:|---|---|---|---|---|",
    ]

    for entry in registry:
        eid = entry["experiment_id"]
        if not eid.startswith(("E26", "E27", "E28", "E29", "E30", "E31", "E32", "E33", "E34")):
            continue
        s = entry["summary"]
        outcome = ""
        if eid == "E26":
            ts = s.get("tasksets", [])
            b_rms = [x for x in ts if x["taskset"] == "B_constrained_ctrl_deadline" and x["policy"] == "RMS"]
            b_edf = [x for x in ts if x["taskset"] == "B_constrained_ctrl_deadline" and x["policy"] == "EDF"]
            c_rms = [x for x in ts if x["taskset"] == "C_overload_domino" and x["policy"] == "RMS"]
            c_edf = [x for x in ts if x["taskset"] == "C_overload_domino" and x["policy"] == "EDF"]
            if b_rms and b_edf and c_rms and c_edf:
                outcome = (
                    f"SetB RMS/EDF ctrl_miss={b_rms[0]['control_deadline_misses']}/{b_edf[0]['control_deadline_misses']}; "
                    f"SetC safety_mon_miss RMS={c_rms[0]['safety_mon_deadline_misses']} vs EDF={c_edf[0]['safety_mon_deadline_misses']}"
                )
        elif eid == "E27":
            c = s.get("cases", [])
            if c:
                outcome = (
                    f"ctrl_p95: {c[0]['ctrl_p95_can_latency_ms']:.3f}ms->{c[-1]['ctrl_p95_can_latency_ms']:.3f}ms, "
                    f"ctrl_drops={c[-1]['ctrl_dropped_frames']}"
                )
        elif eid == "E28":
            p = s.get("points", [])
            if p:
                outcome = f"overload {p[0]['extra_wcet_ms']}ms->{p[-1]['extra_wcet_ms']}ms tripped RTL DL={p[-1]['rtl_deadline_latched']}"
        elif eid == "E29":
            outcome = f"DL={s.get('saw_deadline_miss')}, WDT={s.get('saw_watchdog_timeout')}, recovered={s.get('recovered_cleanly')}"
        elif eid == "E30":
            outcome = f"dup_rej={s.get('rejected_duplicates')}, ooo_rej={s.get('rejected_out_of_order')}, resets={s.get('sequence_resets')}"
        elif eid == "E31":
            outcome = f"rem_overload={s.get('remaining_controller_overload_ms')}ms, isolated={s.get('sensor_11_isolated_until_3s')}"
        elif eid == "E32":
            outcome = f"bursts={s.get('total_burst_events')}, causal={s.get('strictly_causal')}, max_lat={s.get('max_completion_latency_ns')}ns"
        elif eid == "E33":
            outcome = (
                f"events={s.get('matched_transitions')}/{s.get('abs_transition_count')} "
                f"(bounded_eq={s.get('bounded_temporal_equivalent')}, max_skew={s.get('max_causal_skew_ns')}ns)"
            )
        elif eid == "E34":
            sc = s.get("scenarios", [])
            outcome = f"{len(sc)} frozen-sensor scenarios verified"

        md_lines.append(
            f"| {eid} | `{entry['run_id']}` | `{entry['execution_timestamp_utc']}` | {entry['actual_seed']} | "
            f"`{entry['config_hash']}` | `{entry['result_hash']}` | `{entry['source_tree_hash']}` | "
            f"{entry['status']} | {outcome} |"
        )

    e26_rows = [
        x for x in (next((e["summary"].get("tasksets", []) for e in registry if e["experiment_id"] == "E26"), []))
    ]
    if e26_rows:
        md_lines += [
            "",
            "## 2. E26: Multi-Taskset RMS vs EDF Comparison",
            "",
            "| Taskset | Policy | Ctrl Misses | SafetyMon Misses | Comm Misses | Mean Ctrl Resp [ms] | IAE [C*s] | Final Temp [C] |",
            "|---|---|---:|---:|---:|---:|---:|---:|",
        ]
        for r in e26_rows:
            md_lines.append(
                f"| {r['taskset']} | {r['policy']} | {r['control_deadline_misses']} | "
                f"{r['safety_mon_deadline_misses']} | {r['comm_proc_deadline_misses']} | "
                f"{r['mean_control_response_ms']:.3f} | {r['iae_c_s']:.2f} | {r['final_temp_c']:.3f} |"
            )

    e27_rows = read_csv_rows(args.raw_dir / "e27_can_contention_thermal.csv")
    if e27_rows:
        md_lines += [
            "",
            "## 3. E27: CAN Contention (Separated Control 0x120 vs Aggregate Bus Metrics)",
            "",
            "| Scenario | Bus Util | Ctrl Enq/Deliv/Drop | Ctrl Loss | Ctrl Mean [ms] | Ctrl p95 [ms] | Agg Mean [ms] | IAE [C*s] |",
            "|---|---:|---|---:|---:|---:|---:|---:|",
        ]
        for r in e27_rows:
            md_lines.append(
                f"| {r['scenario']} | {float(r['can_util']):.4f} | "
                f"{r['ctrl_enq']}/{r['ctrl_deliv']}/{r['ctrl_drop']} | {float(r['ctrl_loss_ratio']):.3f} | "
                f"{float(r['ctrl_mean_can_lat_ms']):.3f} | {float(r['ctrl_p95_can_lat_ms']):.3f} | "
                f"{float(r['mean_can_lat_ms']):.3f} | {float(r['iae_c_s']):.2f} |"
            )

    e28_rows = read_csv_rows(args.raw_dir / "e28_cpu_overload_rtl_deadline.csv")
    if e28_rows:
        md_lines += [
            "",
            "## 4. E28: CPU Overload Triggering Verilator FPGA Deadline Violations",
            "",
            "| Extra WCET [ms] | Max Control Resp [ms] | Scheduler Misses | RTL DL Latched | Final RTL State | Effective Duty [pm] |",
            "|---:|---:|---:|---|---|---:|",
        ]
        for r in e28_rows:
            md_lines.append(
                f"| {r['extra_wcet_ms']} | {float(r['max_response_ms']):.3f} | {r['scheduler_misses']} | "
                f"{r['rtl_dl_latched']} | {r['rtl_state']} | {r['eff_duty']} |"
            )

    e34_rows = read_csv_rows(args.raw_dir / "e34_frozen_sensor_monitor.csv")
    if e34_rows:
        md_lines += [
            "",
            "## 5. E34: Closed-Loop FrozenSensorMonitorDevs Verification",
            "",
            "| Scenario | Detected | Latency [s] | FailSafe Entered | Recovered | Max Plant [C] | Final [C] |",
            "|---|---:|---:|---:|---:|---:|---:|",
        ]
        for r in e34_rows:
            md_lines.append(
                f"| {r['scenario']} | {r['fault_detected']} | {float(r['detection_latency_s']):.3f} | "
                f"{r['entered_failsafe']} | {r['recovered_to_normal']} | {float(r['max_plant_temp_c']):.3f} | {float(r['final_temp_c']):.3f} |"
            )

    md_lines += [
        "",
        "## 6. Legacy Baseline Bundles (E01-E25 Pre-Manifest Policy)",
        "",
        "- **Legacy Policy:** Experiments `E01–E25` originate from Phases 1–8 prior to two-stage pre/post execution manifests and are marked `legacy_unverified_provenance` (`raw_files_verified=false`) in `experiment_master_registry.json`. Schema and physics assertions remain verified via `tests/unit/test_phase1..8_outputs.py`, while full pre-run cryptographic config/summary/raw-bundle verification applies strictly to `E26–E34`.",
    ]

    if not all_integrated_verified:
        for msg in verification_failures:
            print(f"[PROVENANCE ERROR] {msg}", file=sys.stderr)
        sys.exit(2)

    (args.out_dir / "generated_tables.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(f"Generated {args.out_dir / 'experiment_master_registry.json'} and generated_tables.md")


if __name__ == "__main__":
    main()
