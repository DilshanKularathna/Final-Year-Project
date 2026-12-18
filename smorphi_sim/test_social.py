import unittest
from math import pi

from social import (ACTIVITY_RADII, activity_scaled_space, activity_space, avoidable_crossing, intersects, length_inside, occupancy,
                    budget_cost, assignment_cost, select_responder)
from readiness import readiness
from motion_baseline import motion_cost


class SocialTests(unittest.TestCase):
    def setUp(self):
        self.zone = activity_space((0, 0), 0.0, "working")   # facing +x

    def test_shape_front_side_back(self):
        self.assertTrue(intersects((-1.7, 0), self.zone))    # behind: 1.8
        self.assertFalse(intersects((1.7, 0), self.zone))    # front: 1.4
        self.assertTrue(intersects((0, 1.5), self.zone))     # side: 1.6

    def test_shape_turns_with_heading(self):
        turned = activity_space((0, 0), pi / 2, "working")   # facing +y
        self.assertTrue(intersects((0, -1.7), turned))
        self.assertFalse(intersects((0, 1.7), turned))

    def test_footprint_and_occupancy(self):
        self.assertEqual(occupancy([(1.45, 0), (3, 0)], self.zone), 1)

    def test_length_inside(self):
        self.assertAlmostEqual(length_inside([(-3, 0), (3, 0)], self.zone), 3.2, delta=0.05)

    def test_budget(self):
        self.assertEqual(budget_cost(0, 1), 0)
        self.assertEqual(budget_cost(1, 1), 5)
        self.assertEqual(budget_cost(2, 1), 10)

    def test_farther_free_robot_beats_near_busy_one(self):
        near_busy = [(-3.0, 0.0), (0.0, -1.1)]       # crosses the space, mid-delivery
        far_free = [(0.0, -4.0), (0.0, -1.1)]        # comes from the side
        costs = {
            "near": assignment_cost(near_busy, 0.45, 10.0, self.zone, [], "working"),
            "far": assignment_cost(far_free, 0.45, 0.0, self.zone, [], "working"),
        }
        self.assertEqual(select_responder(costs), "far")

    def test_avoidable_crossing_allows_direct_final_approach(self):
        square = [(0, 0), (2, 0), (2, 2), (0, 2)]
        goal = (1, 1)
        path = [(3, 1), (2, 1), goal]
        self.assertEqual(avoidable_crossing(path, square, (0, 1), goal), 0.0)
        self.assertAlmostEqual(avoidable_crossing(
            path, square, (0, 1), goal, mode="length"), 0.0)

    def test_avoidable_crossing_flags_wrong_side_entry_and_detour(self):
        square = [(0, 0), (2, 0), (2, 2), (0, 2)]
        goal = (1, 1)
        wrong_side = [(-1, 1), (0, 1), goal]
        detour = [(3, 1), (2, 1), (0.5, 1), goal]
        self.assertEqual(avoidable_crossing(wrong_side, square, (0, 1), goal), 1.0)
        self.assertGreater(avoidable_crossing(
            wrong_side, square, (0, 1), goal, mode="length"), 0.0)
        self.assertEqual(avoidable_crossing(detour, square, (0, 1), goal), 1.0)

    def test_readiness_is_monotone_in_dwell_and_orientation(self):
        for activity, gesture in (("IDLE", 0.0), ("SHELF_PICKING", 0.2)):
            dwell_values = [readiness(i * 0.4, 0.55, activity, gesture) for i in range(21)]
            orient_values = [readiness(4.0, i / 20, activity, gesture) for i in range(21)]
            self.assertTrue(all(a <= b + 1e-9 for a, b in zip(dwell_values, dwell_values[1:])))
            self.assertTrue(all(a <= b + 1e-9 for a, b in zip(orient_values, orient_values[1:])))

    def test_activity_scaled_space_sizes(self):
        for activity, radius in ACTIVITY_RADII.items():
            points = activity_scaled_space((0.0, 0.0), activity)
            self.assertEqual(len(points), 32)
            self.assertAlmostEqual(max((x * x + y * y) ** 0.5 for x, y in points), radius)

    def test_motion_baseline_prefers_path_near_predicted_worker(self):
        near = motion_cost([(0, 0), (2, 0)], (0, 0), (0, 0.25))
        far = motion_cost([(0, 3), (2, 3)], (0, 0), (0, 0.25))
        self.assertLess(near, far)


if __name__ == "__main__":
    unittest.main()
