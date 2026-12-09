import math
import unittest

import numpy as np

from perception_mpc.benchmarks.cc_vpsto_statistics import confidence_violation_limit, joint_path_violation_count


class CCVPSTOStatisticsTests(unittest.TestCase):
    def test_threshold_satisfies_exact_fixed_candidate_rejection_bound(self):
        for count, eta, beta in ((100, .05, .05), (20, .2, .1), (10, .5, .05), (1, .05, .05)):
            limit = confidence_violation_limit(count, eta, beta)
            def cdf(k):
                return sum(math.comb(count, j) * eta**j * (1-eta)**(count-j) for j in range(k+1))
            self.assertLessEqual(cdf(limit), beta)
            self.assertGreater(cdf(limit + 1), beta)
            for true_risk in (eta + (1-eta)/4, eta + (1-eta)/2):
                false_accept = sum(math.comb(count, j) * true_risk**j * (1-true_risk)**(count-j)
                                   for j in range(limit+1))
                self.assertLessEqual(false_accept, beta)
        self.assertEqual(confidence_violation_limit(100, .05, .05), 1)
        self.assertEqual(confidence_violation_limit(1, .05, .05), -1)

    def test_horizon_is_one_trial_per_sample_and_nan_is_rejected(self):
        clearances = np.ones((3, 4, 2))
        clearances[0, :, :] = -1
        clearances[1, 0, 0] = 0
        self.assertEqual(joint_path_violation_count(clearances), 1)
        clearances[2, 2, 1] = -1
        self.assertEqual(joint_path_violation_count(clearances), 2)
        clearances[1, 0, 0] = np.nan
        with self.assertRaises(ValueError):
            joint_path_violation_count(clearances)

    def test_invalid_probability_and_sample_inputs(self):
        for args in ((0, .05, .05), (True, .05, .05), (10, 0., .05),
                     (10, .05, 1.), (10, float("nan"), .05)):
            with self.assertRaises(ValueError):
                confidence_violation_limit(*args)


if __name__ == "__main__":
    unittest.main()
