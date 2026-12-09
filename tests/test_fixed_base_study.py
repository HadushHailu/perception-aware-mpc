import copy
import json
from collections import Counter, defaultdict
from pathlib import Path
import unittest

from perception_mpc.experiments.prepare_fixed_base_study import build_cases, seed_values, validate_protocol


class FixedBaseStudyTests(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.settings = json.loads((root / "configs/fixed_base_study_v1.json").read_text())

    def test_complete_pairing_balanced_order_and_disjoint_streams(self):
        before = copy.deepcopy(self.settings)
        cases = build_cases(self.settings)
        self.assertEqual(self.settings, before)
        self.assertEqual(len(cases), 800)
        self.assertEqual(len({case["case_id"] for case in cases}), 800)
        blocks, orders, owners = defaultdict(list), defaultdict(Counter), {}
        for case in cases:
            blocks[case["pair_id"]].append(case)
            orders[(case["task"], case["condition"], case["method"])][case["order_in_block"]] += 1
            for stream, seed in case["seeds"].items():
                owner = (stream, case["case_id"] if stream == "planner" else case["pair_id"])
                self.assertEqual(owners.setdefault(seed, owner), owner)
        self.assertEqual(len(blocks), 200)
        for block in blocks.values():
            self.assertEqual(len(block), 4)
            for stream in ("initial_state", "sensor", "fault", "obstacle"):
                self.assertEqual(len({case["seeds"][stream] for case in block}), 1)
            self.assertEqual(len({case["seeds"]["planner"] for case in block}), 4)
        self.assertTrue(all(order == Counter({1: 5, 2: 5, 3: 5, 4: 5}) for order in orders.values()))
        self.assertEqual(build_cases(self.settings), cases)

    def test_random_stream_overlap_is_rejected(self):
        self.settings["seed_bases"]["sensor"] = self.settings["seed_bases"]["initial_state"]
        with self.assertRaisesRegex(ValueError, "overlap"):
            build_cases(self.settings)

    def test_scope_expansion_and_automatic_retries_are_rejected(self):
        for mutation in (lambda s: s.update(pairs_per_cell=21),
                         lambda s: s["methods"].append("extra_reference"),
                         lambda s: s["development_budget"].update(maximum_rounds=3),
                         lambda s: s["analysis"].update(retry_failed_evaluation_episodes=True)):
            settings = copy.deepcopy(self.settings)
            mutation(settings)
            with self.assertRaises(ValueError):
                validate_protocol(settings)

    def test_seed_audit_reads_only_seed_context(self):
        document = {"duration": 1600001, "sensor_seed": 1700001,
                    "seeds": {"initial_state": 1600002}, "history": [{"grasp_seeds": [901, 902]}]}
        self.assertEqual(seed_values(document), {1700001, 1600002, 901, 902})


if __name__ == "__main__":
    unittest.main()
