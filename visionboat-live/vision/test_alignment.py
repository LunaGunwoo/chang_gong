import math
import unittest

from alignment import Alignment, fit


class AlignmentTest(unittest.TestCase):
    def test_metric_alignment_recovers_translation_rotation_and_optional_scale(self):
        reference = Alignment(rotation_deg=9, scale=1.03, tx_m=0.021, ty_m=-0.035)
        pairs = [{"camera_xy_m": p, "reference_xy_m": reference.point(*p)}
                 for p in [(-.23, .14), (.12, -.28), (.33, .27), (-.2, -.24)]]
        correction, report = fit(pairs, allow_scale=True)
        fitted = Alignment.from_dict(correction)
        self.assertAlmostEqual(fitted.yaw(178), -173)
        for x, y in [(.14, .14), (-.29, .23)]:
            self.assertLess(math.dist(fitted.point(x, y), reference.point(x, y)), 1e-9)
        self.assertLess(report["after_rms_m"], 1e-10)

    def test_collinear_validation_points_do_not_set_alignment(self):
        with self.assertRaisesRegex(ValueError, "span both axes"):
            fit([{"camera_xy_m": (x, 0), "reference_xy_m": (x, 0)} for x in (-.2, 0, .2)])
