import unittest
import numpy as np
from perception_mpc.analysis.multitask_statistics import contrast
from perception_mpc.analysis.manipulation_statistics import paired_binary

class MultitaskInferenceTests(unittest.TestCase):
    def test_direction_and_constant_effect(self):
        weights=np.array([[1,0,0],[0,1,0],[0,0,1],[1/3]*3])
        r=contrast([2,5,8],[3,6,9],weights=weights)
        self.assertEqual(r['difference_A_minus_F'],-1)
        np.testing.assert_allclose(r['interval'],[-1,-1])
    def test_missing_pair_excludes_both_and_empty_draw(self):
        weights=np.eye(3)
        r=contrast([2,np.nan,8],[3,999,9],weights=weights)
        self.assertEqual(r['pairs'],2)
        self.assertEqual(r['mean_G_F'],6)
        np.testing.assert_allclose(r['interval'],[-1,-1])
    def test_all_missing(self):
        r=contrast([np.nan],[1],weights=np.ones((2,1)))
        self.assertIsNone(r['interval'])
        self.assertEqual(r['pairs'],0)
    def test_zero_discordance_retains_uncertainty(self):
        r=paired_binary([1]*30,[1]*30)
        self.assertLess(r['interval95'][0],0)
        self.assertGreater(r['interval95'][1],0)
    def test_binary_direction(self):
        r=paired_binary([1,1,1,0],[1,0,0,1])
        self.assertEqual(r['estimate'],.25)
        self.assertEqual(r['matched_counts']['first_only_success'],2)
