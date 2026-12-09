import unittest
import numpy as np
from perception_mpc.experiments.prepare_covariance_payload_evaluation import cases,missing_coverage_error_bounds
from perception_mpc.experiments.run_covariance_safety_setup import read
from perception_mpc.paths import ROOT
from perception_mpc.analysis.manipulation_statistics import paired_binary

class EvaluationPreparation(unittest.TestCase):
    def test_pairing_budget_and_balanced_order(self):
        config=read(ROOT/'configs/covariance_payload_evaluation_v1.json');pairs,rows=cases(config)
        self.assertEqual(len(rows),120);self.assertEqual(len({r['case_id'] for r in rows}),120)
        self.assertEqual(len({s for p in pairs for k,s in p.items() if k.endswith('seed')}),60)
        for p in pairs:
            block=[r for r in rows if r['pair_index']==p['pair_index']]
            self.assertEqual({(r['condition'],r['pipeline']) for r in block},{(c,m) for c in ['S0','S2'] for m in ['G-F','G-A']})
            self.assertTrue(all((r['grasp_seed'],r['sensor_seed'])==(p['grasp_seed'],p['sensor_seed']) for r in block))
        for c in ['S0','S2']:
            for m in ['G-F','G-A']:
                self.assertEqual(sum(r['condition']==c and r['pipeline']==m and r['order_in_block']==0 for r in rows),15)

    def test_missing_bounds_retain_known_values(self):
        r=missing_coverage_error_bounds([.05,np.nan],[.30,.10])
        self.assertAlmostEqual(r['lower'],(-.25-.10)/2)
        self.assertAlmostEqual(r['upper'],(-.25+.85)/2)
        self.assertEqual(r['complete_pairs'],1)
        r=missing_coverage_error_bounds([np.nan],[np.nan])
        self.assertEqual((r['lower'],r['upper']),(-.95,.95))
        with self.assertRaises(ValueError):missing_coverage_error_bounds([1.],[0.])

    def test_no_discordance_is_not_equivalence(self):
        r=paired_binary(np.ones(30,dtype=int),np.ones(30,dtype=int))
        self.assertEqual(r['estimate'],0.)
        self.assertLess(r['interval95'][0],-.1)
        self.assertGreater(r['interval95'][1],.1)

if __name__=='__main__':unittest.main()
