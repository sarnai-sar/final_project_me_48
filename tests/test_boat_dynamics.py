import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from boat_dynamics import nomoto_coefficients, velocity_step, forward_speed_command


class BoatDynamicsTests(unittest.TestCase):
    def test_nomoto_at_low_cruise_and_reverse_speed(self):
        for speed, k_ref, t_ref in [(0., .06, 8.1), (3., .06, 8.1),
                                    (6., .12, 4.05), (12., .24, 2.025), (-3., -.06, 8.1)]:
            with self.subTest(speed=speed):
                k, t = nomoto_coefficients(speed)
                self.assertAlmostEqual(k, k_ref)
                self.assertAlmostEqual(t, t_ref)

    def test_velocity_step_matches_friend_formula(self):
        u, r, target, delta, dt = 6., .03, 12., .4, .2
        expected_u = u + (target-u)/1.5*dt
        speed = max(abs(expected_u), 3.)
        expected_r = r + (.36*speed/18*delta-r)/(1.35*18/speed)*dt
        actual_u, actual_r = velocity_step(u, r, target, delta, dt)
        self.assertAlmostEqual(actual_u, expected_u)
        self.assertAlmostEqual(actual_r, expected_r)

    def test_noise_seed_and_disable(self):
        def series(seed):
            rng = random.Random(seed)
            u, r = 5., 0.
            result = []
            for _ in range(10):
                u, r = velocity_step(u, r, 6., .2, .2, rng=rng)
                result.append((u, r))
            return result
        self.assertEqual(series('48:pilot_boat_1'), series('48:pilot_boat_1'))
        self.assertNotEqual(series('48:pilot_boat_1'), series('48:pilot_boat_2'))
        self.assertEqual(velocity_step(0, 0, 0, 0, .2), (0, 0))

    def test_minimum_speed_respects_throttle_and_disable(self):
        self.assertAlmostEqual(forward_speed_command(12, math.pi, 2, True), 2.)
        self.assertEqual(forward_speed_command(12, math.pi, 2, False), 0.)
        self.assertEqual(forward_speed_command(1, math.pi, 2, True), 1.)
        self.assertEqual(forward_speed_command(0, math.pi, 2, True), 0.)
        self.assertAlmostEqual(forward_speed_command(12, 0., 2, True), 12.)


if __name__ == '__main__':
    unittest.main()
