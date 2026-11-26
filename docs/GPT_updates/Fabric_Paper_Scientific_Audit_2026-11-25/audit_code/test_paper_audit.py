"""Regression checks for statistical failure modes found in the paper audit."""
import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np
from scipy.stats import mannwhitneyu, permutation_test

SPEC = importlib.util.spec_from_file_location('paper_audit', Path(__file__).with_name('audit_fabric_paper.py'))
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


class ScientificChecks(unittest.TestCase):
    def test_tied_exact_permutation_matches_scipy(self):
        on, off = [0., 0., 1.], [1., 2., 2.]
        expected = permutation_test((on, off), lambda a, b: mannwhitneyu(a, b).statistic,
                                    n_resamples=np.inf, alternative='two-sided').pvalue
        self.assertAlmostEqual(audit.exact_rank_test([(on, off)])['p'], expected)

    def test_all_ties_give_one(self):
        self.assertEqual(audit.exact_rank_test([([0, 0], [0, 0])])['p'], 1.)

    def test_strata_preserve_allocations(self):
        result = audit.exact_rank_test([([0, 1], [2, 3]), ([0], [1])])
        self.assertEqual(result['allocations'], 12)
        self.assertAlmostEqual(result['p'], 2/12)

    def test_small_conformal_sample_is_unbounded(self):
        self.assertTrue(math.isinf(audit.conformal_order_stat(np.arange(10), .05)))

    def test_conformal_uses_order_statistic_without_interpolation(self):
        self.assertEqual(audit.conformal_order_stat(np.arange(19), .05), 18.)
        self.assertEqual(audit.conformal_order_stat(np.arange(10), .10), 9.)

    def test_time_weighting_excludes_gap(self):
        actual = audit.weighted_share(np.array([0., .1, .15, 4.]), np.array([True, False, True, True]), np.ones(4, bool))
        self.assertAlmostEqual(actual, 2/3)

    def test_zero_signed_bias_is_not_absolute_error(self):
        rows = [dict(run='a', hypothesis='F', distortion='D1', median_mm='-4'),
                dict(run='a', hypothesis='D', distortion='D1', median_mm='2')]
        differences, _ = audit.pairs_summary(rows, 'median_mm')
        self.assertEqual(differences[0]['fitted_minus_distorted_mm'], 2.)


if __name__ == '__main__':
    unittest.main()
