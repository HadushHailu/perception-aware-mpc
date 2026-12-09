"""Independently check admission accounting, saved errors and outage propagation."""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np

from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_admission import verify_frozen, verify_prior
from perception_mpc.paths import ROOT
from perception_mpc.simulation.recording import sha256
from perception_mpc.simulation.replay import RecordedEpisode


def audit(directory):
    directory = Path(directory)
    frozen = verify_frozen(directory)
    report = json.loads((directory / "report.json").read_text())
    ledger = json.loads((directory / "ledger.json").read_text())
    assert report["status"] == "admission_passed"
    assert [[r["condition"], r["pipeline"]] for r in report["runs"]] == frozen["config"]["case_order"]
    assert len(ledger) == 12 and all(r["status"] == "completed" for r in ledger)
    maximum_nees_error = maximum_error_vector_error = maximum_outage_covariance_error = maximum_outage_mean_change = 0.
    counts = dict(robot_episodes=12, optimizer_calls=0, optimizer_rejections=0, calibration_updates=0,
                  replay_physics_transitions=0, clearance_state_samples=0, fresh_evaluation_episodes=0)
    cases = []
    for result in report["runs"]:
        condition, pipeline = result["condition"], result["pipeline"]
        case = directory / condition / pipeline
        load = lambda name: json.loads((case / name).read_text())
        raw_result, pause = load("result.json"), load("pause.json")
        assert raw_result["comparison_mode"] == frozen["effective"]["pipelines"][pipeline]["comparison_mode"]
        assert raw_result["feedback_gains_optimized"] is False and raw_result["covariance_coupled_inside_solve"] is False
        assert raw_result["invalid_capture_motion"] == 0 and raw_result["expected_camera_delay_s"] == 0
        assert result["audit"]["replay"]["source_recording_sha256"] == sha256(case / "recording/recording.json")
        assert load("motion_covariance_model.json") == frozen["motion_model"]
        assert load("grasp_prediction_config.json") == frozen["effective"]["pipelines"][pipeline]["predictor"]
        with gzip.open(case / "calibration_updates.json.gz", "rt") as stream:
            rows = json.load(stream)
        for row in rows:
            error = np.asarray(row["posterior_position_m"]) - row["truth_position_m_evaluator_only"]
            covariance = np.asarray(row["posterior_covariance_m2"])
            maximum_error_vector_error = max(maximum_error_vector_error, float(np.max(np.abs(error - row["error_m"]))))
            maximum_nees_error = max(maximum_nees_error, abs(float(error @ np.linalg.inv(covariance) @ error) - row["nees"]))
        if condition == "S2":
            held = [r for r in pause if r["paused"]]
            assert len(held) == 14 and abs(held[0]["time_s"] - 5.) < 1e-8 and abs(held[-1]["time_s"] - 6.3) < 1e-8
            assert next(r for r in pause if abs(r["time_s"] - 6.4) < 1e-8)["paused"] is False
            episode = RecordedEpisode(case / "recording")
            site = episode.model.site("grasp_site").id
            prior = None
            for row in rows:
                if not 4.9 - 1e-8 <= row["time_s"] < 6.2 - 1e-8:
                    continue
                index = int(np.searchsorted(episode.times, row["time_s"] + 1e-9, side="right") - 1)
                data = episode.restore(index)
                rotation = data.site_xmat[site].reshape(3, 3)
                mean = rotation.T @ (np.asarray(row["posterior_position_m"]) - data.site_xpos[site])
                floor = frozen["effective"]["pipelines"][pipeline]["predictor"]["encoder_position_std_m"]**2
                covariance = rotation.T @ (np.asarray(row["posterior_covariance_m2"]) - floor * np.eye(3)) @ rotation
                if prior is not None:
                    dt = row["time_s"] - prior[0]
                    diffusion = frozen["effective"]["pipelines"][pipeline]["predictor"]["offset_diffusion_m_sqrt_s"]
                    maximum_outage_covariance_error = max(maximum_outage_covariance_error,
                        float(np.max(np.abs(covariance - prior[2] - np.eye(3) * diffusion**2 * dt))))
                    maximum_outage_mean_change = max(maximum_outage_mean_change, float(np.max(np.abs(mean - prior[1]))))
                    assert row["observations"] == 0
                prior = row["time_s"], mean, covariance
        counts["optimizer_calls"] += result["optimizer_calls"]
        counts["optimizer_rejections"] += result["optimizer_rejections"]
        counts["calibration_updates"] += len(rows)
        counts["replay_physics_transitions"] += result["audit"]["replay"]["physics_transitions"]
        counts["clearance_state_samples"] += load("clearance/summary.json")["samples"]
        cases.append(dict(condition=condition, pipeline=pipeline,
                          passage_crossings=raw_result["passage"]["crossings"],
                          outage_after_passage_exit=bool(condition == "S2" and max(c["time_s"] for c in raw_result["passage"]["crossings"]) < 5.),
                          independent_replay_passed=result["audit"]["replay"]["passed"]))
    assert maximum_nees_error < 1e-10 and maximum_error_vector_error < 1e-12
    assert maximum_outage_covariance_error < 1e-16 and maximum_outage_mean_change < 1e-10
    result = dict(passed=True, counts=counts, cases=cases,
                  maximum_independent_nees_error=maximum_nees_error, maximum_error_vector_error_m=maximum_error_vector_error,
                  maximum_outage_local_covariance_error_m2=maximum_outage_covariance_error,
                  maximum_outage_local_mean_change_m=maximum_outage_mean_change,
                  prior_estimator_integrity=verify_prior(ROOT / frozen["config"]["prior_estimator_results"]),
                  frozen_input_integrity_verified=True, source_sha256=sha256(Path(__file__)),
                  scope="Accounting, independent posterior scores, recorded physics audits and local Q propagation; one retired seed")
    write_json(directory / "independent_audit.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    result = audit(parser.parse_args().directory)
    print(json.dumps({k: v for k, v in result.items() if k != "cases"}, indent=2))
