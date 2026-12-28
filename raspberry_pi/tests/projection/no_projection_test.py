import unittest

import numpy as np

from app.projection.no_projection import NoProjection


class NoProjectionTest(unittest.TestCase):
    def test_raw(self) -> None:

        proj = NoProjection(1456, 1088)

        cov = proj.cov(np.array([[1, 0], [0, 1]]), np.array([[[0, 0]]]))[0]
        self.assertAlmostEqual(1, cov[0, 0])

        fix = proj.fix(0, (0, 0))
        self.assertAlmostEqual(-0.669, fix.x, delta=1e-3)
        self.assertAlmostEqual(-0.5, fix.y, delta=1e-3)
        self.assertAlmostEqual(1e-6, fix.c11, delta=1e-6)
        self.assertAlmostEqual(0, fix.c12, delta=1e-6)
        self.assertAlmostEqual(0, fix.c21, delta=1e-6)
        self.assertAlmostEqual(1e-6, fix.c22, delta=1e-6)
