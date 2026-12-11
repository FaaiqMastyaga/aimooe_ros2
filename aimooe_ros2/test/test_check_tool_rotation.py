"""Tests for scripts/check_tool_rotation.py's pure functions.

Run: python3 test/test_check_tool_rotation.py (from this package directory)
"""

import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np

_SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_tool_rotation.py"
_spec = importlib.util.spec_from_file_location("check_tool_rotation", _SCRIPT)
ctr = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ctr)

# end_effector_comply.aimtool as on the robot PC.
AIMTOOL = """end_effector_comply
T
5
77.099777 0.003198 18.184118 31
33.100395 -76.449333 -20.486731 31
-55.689289 -33.124191 18.838060 31
34.490063 72.380104 -9.282331 31
-89.000931 37.190205 -7.253148 31
2
0.000000 0.000000 0.000000
0.000000 0.000000 0.000000
"""


def random_pose(rng):
    """A random rotation (as unit quaternion x, y, z, w) and translation (m)."""
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    t = rng.uniform(-0.3, 0.3, size=3) + np.array([0.0, 0.0, 1.5])
    return q, t


def frame(q_xyzw, t, spheres, rng, noise_m=0.0001, drop=None):
    """What the SDK would report: Rto row-major, Tto, matched markers."""
    r = ctr.quat_to_matrix(*q_xyzw)
    markers = spheres @ r.T + t + rng.normal(scale=noise_m, size=spheres.shape)
    if drop is not None:
        markers[drop] = 0.0
    return r.flatten(), markers


class CheckToolRotationTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(7)
        self.spheres = ctr.parse_aimtool(AIMTOOL)

    def test_parse_aimtool_reads_spheres_in_metres(self):
        self.assertEqual(self.spheres.shape, (5, 3))
        self.assertAlmostEqual(self.spheres[0, 0], 0.077099777)

    def score(self, packed_quat):
        """Median residual (mm) per candidate over 50 random poses, with the
        quaternion packed into the message by `packed_quat(q_xyzw)`."""
        per = {c: [] for c in ctr.CANDIDATES}
        for _ in range(50):
            q, t = random_pose(self.rng)
            rto, markers = frame(q, t, self.spheres, self.rng, drop=2)
            rotations = ctr.candidate_rotations(packed_quat(q), rto)
            for c in ctr.CANDIDATES:
                per[c].append(ctr.residual_rms(rotations[c], t, self.spheres, markers) * 1000)
        return {c: float(np.median(v)) for c, v in per.items()}

    def test_xyzw_packing_is_recognised(self):
        medians = self.score(lambda q: tuple(q))
        self.assertLess(medians["quat_xyzw"], 0.5)
        self.assertLess(medians["rto"], 0.5)
        self.assertGreater(medians["quat_wxyz"], 10)
        self.assertGreater(medians["rto_T"], 10)
        self.assertIn("TF is correct", ctr.verdict(medians))

    def test_wxyz_packing_is_flagged(self):
        medians = self.score(lambda q: (q[3], q[0], q[1], q[2]))
        self.assertLess(medians["quat_wxyz"], 0.5)
        self.assertGreater(medians["quat_xyzw"], 10)
        self.assertIn("TF IS WRONG", ctr.verdict(medians))

    def test_unmatched_markers_are_skipped(self):
        q, t = random_pose(self.rng)
        rto, markers = frame(q, t, self.spheres, self.rng, noise_m=0.0, drop=[0, 1])
        r = rto.reshape(3, 3)
        self.assertAlmostEqual(ctr.residual_rms(r, t, self.spheres, markers), 0.0, places=9)
        markers[2] = 0.0
        self.assertIsNone(ctr.residual_rms(r, t, self.spheres, markers))

    def test_rotation_angle(self):
        a = np.eye(3)
        c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
        b = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.assertAlmostEqual(ctr.rotation_angle_deg(a, b), 30.0, places=6)


if __name__ == "__main__":
    unittest.main()
