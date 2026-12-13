import math
import unittest

from jog_geometry import jog_progress


class JogGeometryTests(unittest.TestCase):
    def test_joint_progress_in_both_directions(self):
        origin = (10.0, -2.0, 88.0, -223.0, 0.0, 71.0)
        for direction in (-1, 1):
            measured = list(origin)
            measured[3] += direction * 0.35
            self.assertAlmostEqual(
                jog_progress("joint", 4, direction, 0.5, origin, measured), 0.35
            )
            measured[1] -= 0.09
            with self.assertRaisesRegex(RuntimeError, "J2"):
                jog_progress("joint", 4, direction, 0.5, origin, measured)

    def test_linear_travel_requires_correct_direction_and_constant_orientation(self):
        origin = (30.0, 100.0, 150.0, 10.0, 90.0, 20.0)
        # Equivalent RPY at pitch 90° and a 0.7 mm move along minus Y.
        measured = (30.0, 99.3, 150.0, 160.0, 90.0, 170.0)
        self.assertAlmostEqual(jog_progress("base", 2, -1, 1.0, origin, measured), 0.7)
        for pose in (
            (30.0, 100.4, 150.0, 10.0, 90.0, 20.0),
            (30.0, 98.8, 150.0, 10.0, 90.0, 20.0),
            (30.08, 99.3, 150.08, 10.0, 90.0, 20.0),
            (30.0, 99.3, 150.0, 10.0, 90.0, 20.2),
        ):
            with self.subTest(pose=pose), self.assertRaises(RuntimeError):
                jog_progress("base", 2, -1, 1.0, origin, pose)

    def test_nontrivial_fixed_base_turns_match_independent_reference(self):
        # Pre-multiply this tilted pose by a 0.4° rotation about each base axis.
        # Numerical reference was computed with scipy.spatial.transform.Rotation.
        origin = (41.0, 72.0, -108.0, 22.0, 52.0, 138.0)
        for axis, direction, orientation in (
            (4, 1, (21.52004629, 51.73136785, 137.62248318)),
            (5, -1, (21.56235586, 52.29645133, 137.65443403)),
            (6, 1, (22.0, 52.0, 138.4)),
        ):
            with self.subTest(axis=axis):
                measured = (*origin[:3], *orientation)
                self.assertAlmostEqual(
                    jog_progress("base", axis, direction, 0.5, origin, measured), 0.4
                )
                with self.assertRaises(RuntimeError):
                    jog_progress("base", axis, -direction, 0.5, origin, measured)
        with self.assertRaises(RuntimeError):
            # Changing the displayed roll by 0.4° here rotates around tool X.
            jog_progress("base", 4, 1, 0.5, origin, (*origin[:3], 22.4, 52.0, 138.0))

    def test_rotation_preserves_tcp_position_and_handles_angle_wrap(self):
        origin = (0.0, 0.0, 0.0, 0.0, 0.0, 179.85)
        measured = (0.0, 0.0, 0.0, 0.0, 0.0, -179.85)
        self.assertAlmostEqual(jog_progress("base", 6, 1, 0.5, origin, measured), 0.30)
        for pose in ((0.11, 0.0, 0.0, *measured[3:]), (0.0, 0.0, 0.0, 0.0, 0.0, -0.15)):
            with self.assertRaises(RuntimeError):
                jog_progress("base", 6, 1, 0.5, origin, pose)

    def test_invalid_measurements_fail(self):
        for pose in (
            (0.0,) * 5,
            (0.0, 0.0, 0.0, 0.0, 0.0, math.nan),
            (math.inf, 0.0, 0.0, 0.0, 0.0, 0.0),
        ):
            with self.assertRaises(RuntimeError):
                jog_progress("base", 1, 1, 1.0, (0.0,) * 6, pose)
