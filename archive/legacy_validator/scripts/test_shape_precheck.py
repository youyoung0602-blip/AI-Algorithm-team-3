"""Analytic checks for precheck diagnostics and layer coverage."""
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
from shapely.geometry import box
from shape_precheck import interval_diagnostics, load_config, compute_shape_metrics
from waam_validator.constants import MODE_D, MODE_T, MODE_W


class ShapePrecheckTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(Path(__file__).resolve().parents[1] /
                                  "waam_sb3_baseline/validator_job_01/config.yaml")

    def test_inside_centerline_can_overfill_and_travel_is_excluded(self):
        robot = SimpleNamespace(
            robot_id=1, time_s=np.array([0., 1., 2., 3.]),
            xyz_mm=np.array([[0., 0., 1.], [8., 0., 1.], [20., 0., 1.], [20., 0., 1.]]),
            mode=np.array([MODE_D, MODE_T, MODE_W, MODE_W]),
        )
        rows = list(interval_diagnostics(SimpleNamespace(robots=[robot]),
                                         {0: box(-1, -1, 9, 1)}, self.config))
        self.assertEqual(len(rows), 1)
        self.assertTrue(rows[0]["has_overfill"])
        self.assertGreater(rows[0]["outside_target_area_mm2"], 0)
        self.assertEqual(rows[0]["interval_index"], 0)

    def test_exact_match_passes(self):
        target = {0: box(0, 0, 10, 10)}
        shape, layers = compute_shape_metrics(target, target, self.config)
        self.assertTrue(shape.passed)
        self.assertEqual(shape.iou, 1)
        self.assertEqual(shape.overfill_ratio, 0)

    def test_missing_and_extra_layers_fail(self):
        polygon = box(0, 0, 10, 10)
        shape, layers = compute_shape_metrics({0: polygon, 2: polygon},
                                              {0: polygon, 1: polygon}, self.config)
        self.assertFalse(shape.passed)
        self.assertEqual(shape.failed_layer_count, 2)
        self.assertEqual(shape.evaluated_layer_count, 3)
        self.assertEqual(shape.coverage, 0.5)


if __name__ == "__main__":
    unittest.main()
