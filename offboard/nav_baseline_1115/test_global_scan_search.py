"""Recovery on a synthetic asymmetric room from a non-default position and heading."""
import unittest

import numpy as np
from scipy.spatial import cKDTree

from global_scan_search import qualify_far_structure, qualify_local_global_far, search, transform, wrap


class GlobalScanSearchTest(unittest.TestCase):
    def test_local_and_global_far_structure_must_agree(self):
        local = dict(pose=[2.42, -1.96, 2.98], unique_hypothesis=True,
                     p50=.035, holdout_pose_pp=[.01, .02, .004],
                     fixed_pose_support=[dict(inliers=340, agreement=.69, supported_sectors=12)]*10)
        far = dict(local, pose=[2.43, -1.96, 2.98])
        self.assertTrue(qualify_local_global_far(local, far))
        self.assertFalse(qualify_local_global_far(local, dict(far, unique_hypothesis=False)))
        self.assertFalse(qualify_local_global_far(local, dict(far, pose=[0, 0, 0])))
        self.assertFalse(qualify_local_global_far(local, dict(far, p50=.08)))

    def test_unique_far_view_can_resolve_repetitive_near_view(self):
        near = dict(pose=[2.136, -1.745, 1.124], unique_hypothesis=False,
                    p50=.031, holdout_pose_pp=[.019, .021, .012],
                    fixed_pose_support=[dict(inliers=171, agreement=.74, supported_sectors=7)]*10)
        far = dict(pose=[2.124, -1.726, 1.112], unique_hypothesis=True,
                   p50=.025, holdout_pose_pp=[.016, .021, .006],
                   fixed_pose_support=[dict(inliers=355, agreement=.847, supported_sectors=11)]*10)
        self.assertTrue(qualify_far_structure(near, far))
        self.assertFalse(qualify_far_structure(near, dict(far, unique_hypothesis=False)))
        self.assertFalse(qualify_far_structure(near, dict(far, pose=[2.4, -1.726, 1.112])))
        self.assertFalse(qualify_far_structure(near, dict(far, holdout_pose_pp=[.09, .02, .01])))

    def test_pose_transform_and_angle_wrap(self):
        actual = transform(np.array([[1., 0.], [0., 1.]]), [2., 3., np.pi/2])
        np.testing.assert_allclose(actual, [[2., 4.], [1., 3.]], atol=1e-12)
        self.assertAlmostEqual(wrap(2*np.pi+.2), .2)

    def test_recover_without_old_pose_prior(self):
        resolution = .06
        occupancy = np.zeros((80, 95), dtype=np.int16)
        occupancy[[0, -1], :] = 100
        occupancy[:, [0, -1]] = 100
        occupancy[7:21, 18:26] = 100
        occupancy[37:45, 65:91] = 100
        occupancy[61:75, 37:46] = 100
        occupancy[48:56, 10:18] = 100
        expected = np.array([2.85, 1.83, 1.34])
        points = []
        for angle in np.linspace(-np.pi, np.pi, 200, endpoint=False):
            direction = np.array([np.cos(angle+expected[2]), np.sin(angle+expected[2])])
            for distance in np.arange(.3, 8., .015):
                cell = np.floor((expected[:2]+distance*direction)/resolution).astype(int)
                if not (0 <= cell[0] < 95 and 0 <= cell[1] < 80):
                    break
                if occupancy[cell[1], cell[0]] >= 65:
                    points.append([distance*np.cos(angle), distance*np.sin(angle)])
                    break
        yy, xx = np.where(occupancy >= 65)
        tree = cKDTree(np.column_stack((xx+.5, yy+.5))*resolution)
        grid = dict(data=occupancy.ravel().tolist(), height=80, width=95,
                    resolution=resolution, origin=[0., 0.])
        result = search(grid, np.array(points), tree)
        self.assertTrue(result)
        pose = result[0][1]
        self.assertLess(np.linalg.norm(pose[:2]-expected[:2]), .08)
        self.assertLess(abs(wrap(pose[2]-expected[2])), .04)


if __name__ == '__main__':
    unittest.main()
