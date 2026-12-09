"""Prepare the finite fixed-base matrix and provenance; never starts simulation."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

from perception_mpc.paths import CONFIG_DIR, ROOT


METHODS = ("deterministic", "gaussian_cc", "joint_belief", "cc_vpsto")
TASKS = ("conveyor", "information_placement")
CONDITIONS = ("nominal", "noise", "delay", "dropout", "combined")
STREAMS = ("initial_state", "sensor", "fault", "obstacle", "planner")


def protocol_digest(settings):
    return hashlib.sha256(json.dumps(settings, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def validate_protocol(settings):
    """Fail on accidental expansion or changes needing a new study version."""
    if settings["study"] != "fixed_base_comparison_v1" or settings["schema_version"] != 1:
        raise ValueError("This preparer accepts only fixed_base_comparison_v1")
    for key, expected in (("methods", METHODS), ("tasks", TASKS), ("conditions", CONDITIONS)):
        if tuple(settings[key]) != expected:
            raise ValueError(f"Version-1 {key} must remain {expected}; create a new protocol for a scope change")
    if settings["platform"] != "fixed_base_franka":
        raise ValueError("Mobile platforms require a separate protocol")
    if settings["pairs_per_cell"] != 20:
        raise ValueError("Version 1 has exactly 20 pairs per cell; no outcome-driven extension")
    expected = len(METHODS) * len(TASKS) * len(CONDITIONS) * settings["pairs_per_cell"]
    if settings["expected_evaluation_episodes"] != expected:
        raise ValueError("Episode count does not match the declared matrix")
    dev = settings["development_budget"]
    if (dev["maximum_rounds"], dev["episodes_per_round"], dev["maximum_development_episodes"]) != (2, 16, 32):
        raise ValueError("The bounded development budget is two rounds of 16")
    if sum(dev[k] for k in ("reference_checks_per_round", "common_nominal_checks_per_round",
                            "placement_combined_checks_per_round")) != dev["episodes_per_round"]:
        raise ValueError("Development sub-blocks do not match the round limit")
    execution = settings["execution"]
    if execution["threads"] != 1 or execution["render_during_timing"]:
        raise ValueError("Use one numeric thread and separate rendering")
    if execution["mode"] != "offline_paused_physics":
        raise ValueError("Wall-paced execution requires a separate protocol")
    if execution["horizon_steps"] * execution["prediction_step_s"] <= settings["sensing"]["camera_delay_s"]:
        raise ValueError("This sensing-choice study requires a horizon longer than the known delay")
    if set(settings["seed_bases"]) != set(STREAMS):
        raise ValueError("Declare all independent random streams")
    for stream, base in settings["seed_bases"].items():
        if type(base) is not int or base < 0:
            raise ValueError(f"Invalid seed base: {stream}")
    if settings["analysis"]["retry_failed_evaluation_episodes"] or settings["analysis"]["increase_sample_size_after_seeing_results"]:
        raise ValueError("Do not retry evaluation failures or increase sample size after outcomes")
    protocol_digest(settings)  # Also reject nonfinite JSON values.


def build_cases(settings):
    """Pair exogenous streams, separate optimizer draws, and balance method order."""
    validate_protocol(settings)
    cases = []
    block_number = 0
    for task_index, task in enumerate(TASKS):
        for condition_index, condition in enumerate(CONDITIONS):
            for pair_index in range(settings["pairs_per_cell"]):
                pair_id = f"{task}__{condition}__p{pair_index + 1:02d}"
                shared = {stream: settings["seed_bases"][stream] + block_number + 1
                          for stream in STREAMS if stream != "planner"}
                shift = (pair_index + condition_index + task_index) % len(METHODS)
                order = METHODS[shift:] + METHODS[:shift]
                for position, method in enumerate(order):
                    planner_seed = settings["seed_bases"]["planner"] + block_number * len(METHODS) + METHODS.index(method) + 1
                    cases.append({"case_id": f"{pair_id}__{method}", "pair_id": pair_id,
                                  "task": task, "condition": condition, "method": method,
                                  "pair_index": pair_index + 1, "order_in_block": position + 1,
                                  "seeds": {**shared, "planner": planner_seed}, "status": "unattempted"})
                block_number += 1
    owners = {}
    development = set(settings["development_seeds"])
    for case in cases:
        for stream, seed in case["seeds"].items():
            owner = (stream, case["case_id"] if stream == "planner" else case["pair_id"])
            if seed in development or (seed in owners and owners[seed] != owner):
                raise ValueError(f"Random-stream overlap at seed {seed}")
            owners[seed] = owner
    return cases


def seed_values(value, seed_context=False):
    """Extract historical seed fields without treating every integer as a seed."""
    found = set()
    if isinstance(value, dict):
        for key, item in value.items():
            found.update(seed_values(item, seed_context or "seed" in key.lower()))
    elif isinstance(value, list):
        for item in value:
            found.update(seed_values(item, seed_context))
    elif seed_context and type(value) is int:
        found.add(value)
    return found


def audit_seed_history(root, cases, protocol_path):
    candidates = {seed for case in cases for seed in case["seeds"].values()}
    overlaps, unreadable = [], []
    checked = 0
    for directory in ("configs", "results", "outputs/runs"):
        for path in sorted((root / directory).rglob("*.json")):
            if path.resolve() == protocol_path.resolve():
                continue
            try:
                old = json.loads(path.read_text())
            except (OSError, ValueError, UnicodeError) as error:
                unreadable.append({"path": str(path.relative_to(root)), "error": str(error)})
                continue
            checked += 1
            overlap = sorted(candidates & seed_values(old))
            if overlap:
                overlaps.append({"path": str(path.relative_to(root)), "seeds": overlap})
    return {"json_files_checked": checked, "overlaps": overlaps,
            "unreadable_files": unreadable,
            "scope": ["configs/**/*.json", "results/**/*.json", "outputs/runs/**/*.json"],
            "limitation": "Does not prove freshness against unrecorded external runs or non-JSON seed records"}


def prepare(settings_path, output, root=ROOT):
    settings_path, output, root = Path(settings_path), Path(output), Path(root)
    settings = json.loads(settings_path.read_text())
    cases = build_cases(settings)
    if output.exists():
        raise FileExistsError(f"Keep prepared protocols immutable: {output}")
    resolved, hashes = {}, {}
    for name, relative in settings["files"].items():
        path = (root / relative).resolve()
        if not path.is_relative_to(root.resolve()) or not path.is_file():
            raise ValueError(f"Missing or out-of-project input: {relative}")
        content = path.read_bytes()
        hashes[relative] = hashlib.sha256(content).hexdigest()
        if path.suffix == ".json":
            resolved[name] = json.loads(content)
    # Freeze the actual existing Python implementation, including pending work's
    # absence. This is a preparation snapshot, not an executable admission lock.
    for directory in ("perception_mpc", "tests"):
        for path in sorted((root / directory).rglob("*.py")):
            hashes[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
    for relative in ("docs/FIXED_BASE_STUDY_V1.md", "configs/fixed_base_study_v1.json"):
        path = root / relative
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
    audit = audit_seed_history(root, cases, settings_path)
    report = {
        "status": "prepared_implementation_pending",
        "protocol_sha256": protocol_digest(settings),
        "evaluation_cases": len(cases), "environment_blocks": len(cases) // len(METHODS),
        "maximum_development_episodes": settings["development_budget"]["maximum_development_episodes"],
        "simulations_started": 0, "execution_admitted": False,
        "seed_audit": audit,
        "remaining_admission_requirements": [
            "Full CC-VPSTO optimizer, trajectory representation and common-task adapter",
            "Conveyor plant, causal particle estimator and shared obstacle forecasting",
            "Gaussian and joint obstacle belief/future-observation implementations",
            "Shared mean-cost, geometry, warmup/fault timing, watchdog and recording adapters",
            "Formula/interface checks, physical task feasibility and useful sensing actions",
            "At most two development rounds with retained results and resource estimates",
            "Execution lock binding admitted source, model, runtime and resolved solver settings"
        ]
    }
    if audit["overlaps"] or audit["unreadable_files"]:
        report["status"] = "preparation_audit_failed"
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_text(json.dumps(copy.deepcopy(settings), indent=2) + "\n")
    (output / "resolved_inputs.json").write_text(json.dumps(resolved, indent=2) + "\n")
    (output / "input_source_sha256.json").write_text(json.dumps(hashes, indent=2, sort_keys=True) + "\n")
    (output / "cases.jsonl").write_text("".join(json.dumps(case, sort_keys=True) + "\n" for case in cases))
    (output / "preparation_report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=CONFIG_DIR / "fixed_base_study_v1.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = prepare(args.settings, args.output)
    print(json.dumps({key: report[key] for key in ("status", "evaluation_cases", "environment_blocks",
                                                  "maximum_development_episodes", "simulations_started",
                                                  "execution_admitted")}, indent=2))
    if report["status"] == "preparation_audit_failed":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
