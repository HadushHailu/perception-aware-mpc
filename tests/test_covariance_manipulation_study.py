"""Protocol, seed freshness, paired statistics and zero-episode preparation."""
import copy
import gzip
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from perception_mpc.analysis.analyze_covariance_manipulation import analyze_rows
from perception_mpc.analysis.manipulation_statistics import binomial_interval, bootstrap_weights, case_diagnostics, paired_binary, paired_continuous, summarize_positions
from perception_mpc.experiments.run_covariance_manipulation_study import admission_edges, audit_seeds, build_cases, execute, load_frozen, prepare, validate_protocol
from perception_mpc.paths import CONFIG_DIR, ROOT


class ManipulationStudyChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = CONFIG_DIR / "covariance_manipulation_study_v1.json"
        cls.config = json.loads(cls.path.read_text())

    def test_finite_matrix_and_balanced_order(self):
        pairs, cases = build_cases(self.config)
        self.assertEqual((len(pairs), len(cases), len({c["case_id"] for c in cases})), (20, 240, 240))
        for condition in self.config["conditions"]:
            for pipeline in self.config["pipelines"]:
                for position in range(4):
                    self.assertEqual(sum(c["condition"] == condition and c["pipeline"] == pipeline and c["order_in_block"] == position for c in cases), 5)

    def test_pairs_are_shared_across_twelve_cases_and_roles_disjoint(self):
        pairs, cases = build_cases(self.config)
        self.assertFalse({p["grasp_seed"] for p in pairs} & {p["sensor_seed"] for p in pairs})
        for pair in pairs:
            group = [c for c in cases if c["pair_index"] == pair["pair_index"]]
            self.assertEqual(len(group), 12)
            self.assertTrue(all((c["grasp_seed"], c["sensor_seed"]) == (pair["grasp_seed"], pair["sensor_seed"]) for c in group))

    def test_scope_expansion_or_failure_replacement_is_rejected(self):
        for key, value in (("maximum_robot_episodes", 241), ("independent_seed_pairs", 21), ("changes_allowed_after_freeze", True)):
            changed = copy.deepcopy(self.config)
            changed[key] = value
            with self.assertRaises(ValueError):
                validate_protocol(changed)
        changed = copy.deepcopy(self.config)
        changed["execution"]["retry_scientific_failures"] = True
        with self.assertRaises(ValueError):
            validate_protocol(changed)

    def test_history_search_covers_ignored_outputs_and_compressed_seed_fields(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "configs").mkdir()
            (root / "outputs").mkdir()
            own = root / "configs/protocol.json"
            own.write_text(json.dumps(self.config))
            (root / ".gitignore").write_text("outputs/\n")
            with gzip.open(root / "outputs/old.json.gz", "wt") as stream:
                json.dump(dict(sensor_seed=770000107), stream)
            audit = audit_seeds(self.config, own, root)
            self.assertFalse(audit["passed"])
            self.assertEqual(audit["overlaps"][0]["seeds"], [770000107])

    def test_incidental_numbers_are_not_seed_overlap(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "configs").mkdir()
            own = root / "configs/protocol.json"
            own.write_text(json.dumps(self.config))
            (root / "configs/incidental.json").write_text(json.dumps(dict(score=770000107)))
            audit = audit_seeds(self.config, own, root)
            self.assertTrue(audit["passed"])
            self.assertEqual(len(audit["matched_history_files_sha256"]), 1)

    def test_unreadable_matching_seed_history_stops_freeze(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "configs").mkdir()
            own = root / "configs/protocol.json"
            own.write_text(json.dumps(self.config))
            (root / "configs/bad.json").write_text('{"sensor_seed":770000107,')
            self.assertFalse(audit_seeds(self.config, own, root)["passed"])

    def test_all_success_retains_marginal_and_paired_uncertainty(self):
        low, high = binomial_interval(20, 20)
        self.assertLess(low, .9)
        self.assertEqual(high, 1.)
        result = paired_binary([True] * 20, [True] * 20)
        self.assertEqual(result["estimate"], 0.)
        self.assertLess(result["interval95"][0], 0.)
        self.assertGreater(result["interval95"][1], 0.)
        self.assertEqual(result["pairs"], 20)

    def test_paired_binary_orientation_and_invalid_input(self):
        a = [1] * 10 + [0] * 10
        b = [0] * 20
        forward, reverse = paired_binary(a, b), paired_binary(b, a)
        self.assertEqual(forward["estimate"], .5)
        self.assertAlmostEqual(forward["interval95"][0], -reverse["interval95"][1])
        with self.assertRaises(ValueError):
            paired_binary([1, 1], [1])

    def test_RMSE_is_recomputed_inside_paired_bootstrap(self):
        weights = bootstrap_weights(2, 1000, 90123)
        result = paired_continuous([[1e-6, 9e-6], [4e-6, 4e-6]], [1., -1.], weights, rmse=True)
        self.assertAlmostEqual(result["estimate"], np.sqrt(5.) - 2.)
        self.assertEqual(result["eligible_seed_blocks"], 2)

    def test_missing_pairs_keep_denominators_and_do_not_fill_zero(self):
        weights = bootstrap_weights(2, 1000, 90123)
        result = paired_continuous([[10., np.nan], [3., 100.]], [1., -1.], weights)
        self.assertEqual(result["estimate"], 7.)
        self.assertEqual(result["eligible_seed_blocks"], 1)
        self.assertLess(result["usable_bootstrap_draws"], 1000)
        empty = paired_continuous([[np.nan, np.nan], [3., 100.]], [1., -1.], weights)
        self.assertIsNone(empty["estimate"])

    def test_complete_window_requires_all_ticks_and_held_object(self):
        rows = [dict(time_s=4. + i * .1, held=True, phase="transfer", observations=2,
                     posterior_position_m=[.001, 0., 0.], truth_position_m_evaluator_only=[0., 0., 0.],
                     posterior_covariance_m2=(np.eye(3) * 1e-6).tolist()) for i in range(30)]
        edges = [[.5e-6, .8e-6, 1.1e-6, 1.5e-6]] * 3
        result = summarize_positions(rows, edges, window=[4., 7.])
        self.assertTrue(result["complete_window"])
        self.assertAlmostEqual(result["metrics"]["mean_squared_error_m2"], 1e-6)
        self.assertFalse(summarize_positions(rows[:-1], edges, window=[4., 7.])["complete_window"])
        rows[-1]["held"] = False
        self.assertEqual(summarize_positions(rows, edges, window=[4., 7.])["updates"], 29)

    def test_full_analysis_fixture_preserves_twenty_seed_units(self):
        # Reuse old values in memory only; these are hypothetical test outcomes,
        # without drawing any prospective seed's noise or grasp offset.
        archive = ROOT / "results/covariance_manipulation_admission_v1"
        edges, _ = admission_edges(archive)
        with gzip.open(archive / "S0/D-F/calibration_updates.json.gz", "rt") as stream:
            diagnostics = case_diagnostics(json.load(stream), self.config, edges)
        template = json.loads((archive / "S0/D-F/admission_analysis.json").read_text())
        _, cases = build_cases(self.config)
        rows = []
        for case in cases:
            row = copy.deepcopy(template)
            row.update(case)
            row["diagnostics"] = diagnostics
            rows.append(row)
        result = analyze_rows(dict(config=self.config, cases=cases), rows)
        primary = result["application_primary_S2_GA_minus_GF"]
        self.assertEqual(primary["matched_counts"]["both_success"], 20)
        self.assertLess(primary["interval95"][0], 0.)
        self.assertEqual(len(result["cells"]), 12)
        self.assertEqual(len(result["reliability"]), 180)
        with self.assertRaises(ValueError):
            analyze_rows(dict(config=self.config, cases=cases), rows[:-1])

    def test_prepare_freezes_without_robot_or_MPC_calls(self):
        with tempfile.TemporaryDirectory() as temp, patch("perception_mpc.experiments.run_covariance_manipulation_study.run_episode") as simulation, \
                patch("perception_mpc.experiments.run_covariance_manipulation_study.audit_seeds", return_value=dict(passed=True, fixture_only=True)):
            output = Path(temp) / "freeze"
            frozen = prepare(self.path, output)
            simulation.assert_not_called()
            self.assertEqual(len(load_frozen(output)["cases"]), 240)
            status = json.loads((output / "STATUS.json").read_text())
            self.assertEqual(status["robot_episodes_started"], 0)
            self.assertEqual(status["MPC_calls"], 0)
            self.assertEqual(frozen["retired_admission_bin_updates"], 1016)
            self.assertFalse((output / "execution_started.json").exists())
            with self.assertRaises(FileExistsError):
                prepare(self.path, output)
            (output / "frozen.json").write_text("{}")
            with self.assertRaisesRegex(ValueError, "checksum"):
                load_frozen(output)

    def execution_fixture(self, output):
        pairs, cases = build_cases(self.config)
        admitted = json.loads((ROOT / "results/covariance_manipulation_admission_v1/frozen.json").read_text())
        frozen = dict(config=self.config, seed_pairs=pairs, cases=cases, effective=admitted["effective"],
                      motion_model=admitted["motion_model"], variance_bin_internal_edges_world_axes=[[1, 2, 3, 4]] * 3)
        (output / "frozen.json").write_text(json.dumps(frozen))
        (output / "STATUS.json").write_text(json.dumps(dict(status="prepared_not_run")))
        return frozen

    def test_scientific_failures_do_not_change_budget_or_get_replaced(self):
        module = "perception_mpc.experiments.run_covariance_manipulation_study."
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            frozen = self.execution_fixture(output)
            def fake_episode(task, directory, **settings):
                directory.mkdir(parents=True)
                with gzip.open(directory / "calibration_updates.json.gz", "wt") as stream:
                    json.dump([], stream)
                (directory / "result.json").write_text(json.dumps(dict(passage={})))
                (directory / "belief.json").write_text("[]")
            # Do not draw any prospective grasp offset, camera noise, or physics.
            fake_rng = type("FixtureRNG", (), {"normal": lambda self, *args: np.zeros(3)})()
            with patch(module + "load_frozen", return_value=frozen), patch(module + "storage_check"), \
                    patch(module + "run_episode", side_effect=fake_episode) as simulation, \
                    patch(module + "analyze_episode", side_effect=lambda *a: dict(strict_physical_success=False, optimizer_rejections=3)), \
                    patch(module + "case_diagnostics", return_value={}), \
                    patch(module + "np.random.default_rng", return_value=fake_rng), patch("builtins.print"):
                result = execute(output)
                self.assertEqual(simulation.call_count, 240)
                self.assertEqual(len(result["runs"]), 240)
                self.assertEqual(result["status"], "evaluation_collected_analysis_pending")
                with self.assertRaises(ValueError):
                    execute(output)
                self.assertEqual(simulation.call_count, 240)

    def test_infrastructure_failure_preserves_one_attempt_and_stops(self):
        module = "perception_mpc.experiments.run_covariance_manipulation_study."
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            frozen = self.execution_fixture(output)
            fake_rng = type("FixtureRNG", (), {"normal": lambda self, *args: np.zeros(3)})()
            with patch(module + "load_frozen", return_value=frozen), patch(module + "storage_check"), \
                    patch(module + "run_episode", side_effect=RuntimeError("fixture infrastructure interruption")) as simulation, \
                    patch(module + "np.random.default_rng", return_value=fake_rng), patch("builtins.print"):
                result = execute(output)
            self.assertEqual(simulation.call_count, 1)
            self.assertEqual(result["robot_episodes_started"], 1)
            ledger = json.loads((output / "ledger.json").read_text())
            self.assertEqual(sum(r["status"] == "unattempted" for r in ledger), 239)
            self.assertEqual(result["status"], "infrastructure_or_integrity_failure")


if __name__ == "__main__":
    unittest.main()
